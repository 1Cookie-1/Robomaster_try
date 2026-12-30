#include "bsp_can_port.h"

// 当前 STM32F407 工程的 bxCAN 驱动与 hcan1。
#include "can.h"

#include <string.h>

struct BspCanOpaque {
    CAN_HandleTypeDef* hcan;

    // 固定容量的多订阅者列表，不使用堆。
    static constexpr uint8_t kMaxRxCallbacks = 6U;
    BspCanRxCallback cbs[kMaxRxCallbacks];
    uint8_t cb_count;
    bool started;
};

// 只实现本工程实际接出的 CAN1。
static BspCanOpaque s_can1{&hcan1, {nullptr}, 0U, false};

static inline BspCanOpaque* to_impl(BspCanHandle h)
{
    if (h == reinterpret_cast<BspCanHandle>(&s_can1)) {
        return &s_can1;
    }
    return nullptr;
}

static inline BspCanOpaque* from_hal(CAN_HandleTypeDef* hcan)
{
    if (hcan == &hcan1) {
        return &s_can1;
    }
    return nullptr;
}

BspCanHandle bsp_can_get(BspCanBus bus)
{
    if (bus == BSP_CAN_BUS1) {
        return reinterpret_cast<BspCanHandle>(&s_can1);
    }
    return nullptr;
}

static inline uint32_t can_lock(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void can_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

// 首次使用时配置 CAN1：接收全部帧到 FIFO0，然后启动并使能接收中断。
static bool ensure_started(BspCanOpaque* impl)
{
    if (!impl || !impl->hcan) {
        return false;
    }
    if (impl->started) {
        return true;
    }

    CAN_FilterTypeDef filter{};
    filter.FilterBank = 0U;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0U;
    filter.FilterIdLow = 0U;
    filter.FilterMaskIdHigh = 0U;
    filter.FilterMaskIdLow = 0U;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(impl->hcan, &filter) != HAL_OK) {
        return false;
    }
    if (HAL_CAN_Start(impl->hcan) != HAL_OK) {
        return false;
    }
    if (HAL_CAN_ActivateNotification(
            impl->hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK) {
        (void)HAL_CAN_Stop(impl->hcan);
        return false;
    }

    impl->started = true;
    return true;
}

static void dispatch_rx(CAN_HandleTypeDef* hcan, uint32_t fifo)
{
    auto* impl = from_hal(hcan);
    if (!impl || !impl->started) {
        return;
    }

    // 先复制一份回调表，回调中重新注册不会影响本批帧。
    BspCanRxCallback callbacks[BspCanOpaque::kMaxRxCallbacks];
    const uint32_t primask = can_lock();
    const uint8_t count = impl->cb_count;
    for (uint8_t i = 0U; i < count; ++i) {
        callbacks[i] = impl->cbs[i];
    }
    can_unlock(primask);

    // 即使没有订阅者也读出并释放 FIFO，避免它一直占满。
    while (HAL_CAN_GetRxFifoFillLevel(hcan, fifo) > 0U) {
        CAN_RxHeaderTypeDef hdr{};
        uint8_t raw[8]{};

        if (HAL_CAN_GetRxMessage(hcan, fifo, &hdr, raw) != HAL_OK) {
            break;
        }

        BspCanFrame f{};
        f.id = (hdr.IDE == CAN_ID_STD) ? hdr.StdId : hdr.ExtId;
        f.id_type = (hdr.IDE == CAN_ID_STD) ? BSP_CAN_ID_STD : BSP_CAN_ID_EXT;
        f.frame_type = (hdr.RTR == CAN_RTR_DATA) ? BSP_CAN_FRAME_DATA
                                                  : BSP_CAN_FRAME_REMOTE;
        f.len = static_cast<uint8_t>(hdr.DLC);  // F4 HAL 已限制到 0..8
        if ((f.frame_type == BSP_CAN_FRAME_DATA) && (f.len > 0U)) {
            memcpy(f.data, raw, f.len);
        }


        for (uint8_t i = 0U; i < count; ++i) {
            if (callbacks[i]) {
                callbacks[i](&f);
            }
        }
    }
}

extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    dispatch_rx(hcan, CAN_RX_FIFO0);
}

extern "C" void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    dispatch_rx(hcan, CAN_RX_FIFO1);
}

void bsp_can_init(BspCanHandle h, BspCanRxCallback cb)
{
    auto* impl = to_impl(h);
    if (!impl) {
        return;
    }

    // legacy 规则：覆盖所有已注册回调。
    const uint32_t primask = can_lock();
    impl->cb_count = 0U;
    if (cb) {
        impl->cbs[0] = cb;
        impl->cb_count = 1U;
    }
    can_unlock(primask);

    (void)ensure_started(impl);  // void 接口无法返回启动失败
}

bool bsp_can_add_rx_callback(BspCanHandle h, BspCanRxCallback cb)
{
    auto* impl = to_impl(h);
    if (!impl || !cb) {
        return false;
    }

    bool duplicate = false;
    const uint32_t primask = can_lock();
    for (uint8_t i = 0U; i < impl->cb_count; ++i) {
        if (impl->cbs[i] == cb) {
            duplicate = true;
            break;
        }
    }
    if (!duplicate) {
        if (impl->cb_count >= BspCanOpaque::kMaxRxCallbacks) {
            can_unlock(primask);
            return false;
        }
        impl->cbs[impl->cb_count++] = cb;
    }
    can_unlock(primask);

    return ensure_started(impl);
}

bool bsp_can_send(BspCanHandle h, const BspCanFrame* tx)
{
    auto* impl = to_impl(h);
    if (!impl || !tx) {
        return false;
    }

    // F407 bxCAN 只支持经典 CAN：标准/扩展帧，数据最多 8 字节。
    if ((tx->id_type != BSP_CAN_ID_STD) && (tx->id_type != BSP_CAN_ID_EXT)) {
        return false;
    }
    if ((tx->frame_type != BSP_CAN_FRAME_DATA) &&
        (tx->frame_type != BSP_CAN_FRAME_REMOTE)) {
        return false;
    }
    if (tx->len > 8U) {
        return false;
    }
    if ((tx->id_type == BSP_CAN_ID_STD) && (tx->id > 0x7FFUL)) {
        return false;
    }
    if ((tx->id_type == BSP_CAN_ID_EXT) && (tx->id > 0x1FFFFFFFUL)) {
        return false;
    }

    if (!ensure_started(impl)) {
        return false;
    }

    uint8_t payload[8]{};
    if ((tx->frame_type == BSP_CAN_FRAME_DATA) && (tx->len > 0U)) {
        memcpy(payload, tx->data, tx->len);
    }

    CAN_TxHeaderTypeDef th{};
    th.IDE = (tx->id_type == BSP_CAN_ID_STD) ? CAN_ID_STD : CAN_ID_EXT;
    if (th.IDE == CAN_ID_STD) {
        th.StdId = tx->id;
    } else {
        th.ExtId = tx->id;
    }
    th.RTR = (tx->frame_type == BSP_CAN_FRAME_DATA) ? CAN_RTR_DATA
                                                     : CAN_RTR_REMOTE;
    th.DLC = tx->len;
    th.TransmitGlobalTime = DISABLE;

    uint32_t mailbox = 0U;
    const uint32_t send_primask = can_lock();
    const HAL_StatusTypeDef status =
        HAL_CAN_AddTxMessage(impl->hcan, &th, payload, &mailbox);
    can_unlock(send_primask);

    // true 仅表示已装入硬件发送邮箱，不表示对方已经收到。
    return status == HAL_OK;
}