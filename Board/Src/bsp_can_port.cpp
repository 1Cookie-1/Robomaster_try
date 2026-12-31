#include "bsp_can_port.h"

// 当前 STM32F407 工程的 bxCAN 驱动与 hcan1。
#include "can.h"

#include <string.h>

struct BspCanOpaque {
    struct Subscription {
        BspCanRxCallback callback;
        void* user;
    };

    enum class State : uint8_t {
        Stopped,
        Starting,
        Started,
        Faulted,  // 启动失败且未能干净地回滚，需要重新初始化硬件。
    };

    // 固定容量的多订阅者列表，不使用堆。
    static constexpr uint8_t kMaxRxCallbacks = 6U;

    CAN_HandleTypeDef* hcan;
    Subscription subscriptions[kMaxRxCallbacks]{};
    uint8_t subscription_count = 0U;
    State state = State::Stopped;
};

// 只实现本工程实际接出的 CAN1。
static BspCanOpaque s_can1{&hcan1};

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

static BspCanStatus state_to_status(BspCanOpaque::State state)
{
    switch (state) {
    case BspCanOpaque::State::Started:
        return BSP_CAN_OK;
    case BspCanOpaque::State::Starting:
        return BSP_CAN_BUSY;
    case BspCanOpaque::State::Faulted:
        return BSP_CAN_DRIVER_ERROR;
    case BspCanOpaque::State::Stopped:
        return BSP_CAN_NOT_STARTED;
    }
    return BSP_CAN_DRIVER_ERROR;
}

// 启动失败时只回滚已经执行的硬件步骤，最终状态必须是 Stopped 或 Faulted。
static BspCanStatus fail_start(BspCanOpaque* impl, bool hardware_started)
{
    bool cleaned = true;

    if (hardware_started) {
        if (HAL_CAN_DeactivateNotification(
                impl->hcan,
                CAN_IT_RX_FIFO0_MSG_PENDING |
                    CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK) {
            cleaned = false;
        }
        if (HAL_CAN_Stop(impl->hcan) != HAL_OK) {
            cleaned = false;
        }
    }

    const uint32_t primask = can_lock();
    // 只有硬件回到 READY 才能认为失败已清理干净，允许下一次重新启动。
    if (impl->hcan->State != HAL_CAN_STATE_READY) {
        cleaned = false;
    }
    impl->state = cleaned ? BspCanOpaque::State::Stopped
                          : BspCanOpaque::State::Faulted;
    can_unlock(primask);

    return BSP_CAN_DRIVER_ERROR;
}

BspCanStatus bsp_can_start(BspCanHandle h)
{
    auto* impl = to_impl(h);
    if (!impl || !impl->hcan) {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    const uint32_t primask = can_lock();
    if (impl->state == BspCanOpaque::State::Started) {
        can_unlock(primask);
        return BSP_CAN_OK;
    }
    if (impl->state == BspCanOpaque::State::Starting) {
        can_unlock(primask);
        return BSP_CAN_BUSY;
    }
    if (impl->state == BspCanOpaque::State::Faulted) {
        can_unlock(primask);
        return BSP_CAN_DRIVER_ERROR;
    }
    // 先占有启动权，再在锁外执行可能等待的 HAL 调用。
    impl->state = BspCanOpaque::State::Starting;
    can_unlock(primask);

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
        return fail_start(impl, false);
    }
    if (HAL_CAN_Start(impl->hcan) != HAL_OK) {
        return fail_start(impl, false);
    }

    // HAL_CAN_ActivateNotification 只写中断使能位，不等待。
    // 在同一临界区内开中断并发布 STARTED，避免接收中断在 STARTING 时反复空转。
    constexpr uint32_t kReceiveInterrupts =
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING;
    const uint32_t start_primask = can_lock();
    if (HAL_CAN_ActivateNotification(impl->hcan, kReceiveInterrupts) ==
        HAL_OK) {
        impl->state = BspCanOpaque::State::Started;
        can_unlock(start_primask);
        return BSP_CAN_OK;
    }
    can_unlock(start_primask);

    return fail_start(impl, true);
}

static void dispatch_rx(CAN_HandleTypeDef* hcan, uint32_t fifo)
{
    auto* impl = from_hal(hcan);
    if (!impl || !impl->hcan) {
        return;
    }

    // 先复制一份（回调, user）快照，调用期间不持有临界区。
    BspCanOpaque::Subscription callbacks[BspCanOpaque::kMaxRxCallbacks]{};
    uint8_t count = 0U;
    bool started = false;

    const uint32_t primask = can_lock();
    if (impl->state == BspCanOpaque::State::Started) {
        started = true;
        count = impl->subscription_count;
        for (uint8_t i = 0U; i < count; ++i) {
            callbacks[i] = impl->subscriptions[i];
        }
    }
    can_unlock(primask);

    // 启动未完成时不能取走 FIFO；保持 pending，等 STARTED 后再处理。
    if (!started) {
        return;
    }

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
            if (callbacks[i].callback) {
                callbacks[i].callback(callbacks[i].user, &f);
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

BspCanStatus bsp_can_subscribe(BspCanHandle h, BspCanRxCallback cb, void* user)
{
    auto* impl = to_impl(h);
    if (!impl || !cb) {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    const uint32_t primask = can_lock();
    const BspCanStatus status = state_to_status(impl->state);
    if (status != BSP_CAN_OK) {
        can_unlock(primask);
        return status;
    }

    for (uint8_t i = 0U; i < impl->subscription_count; ++i) {
        if ((impl->subscriptions[i].callback == cb) &&
            (impl->subscriptions[i].user == user)) {
            can_unlock(primask);
            return BSP_CAN_OK;
        }
    }

    if (impl->subscription_count >= BspCanOpaque::kMaxRxCallbacks) {
        can_unlock(primask);
        return BSP_CAN_NO_SLOT;
    }

    impl->subscriptions[impl->subscription_count].callback = cb;
    impl->subscriptions[impl->subscription_count].user = user;
    ++impl->subscription_count;
    can_unlock(primask);

    return BSP_CAN_OK;
}

BspCanStatus bsp_can_send(BspCanHandle h, const BspCanFrame* tx)
{
    auto* impl = to_impl(h);
    if (!impl || !impl->hcan || !tx) {
        return BSP_CAN_INVALID_ARGUMENT;
    }

    // F407 bxCAN 只支持经典 CAN：标准/扩展帧，数据最多 8 字节。
    if ((tx->id_type != BSP_CAN_ID_STD) && (tx->id_type != BSP_CAN_ID_EXT)) {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if ((tx->frame_type != BSP_CAN_FRAME_DATA) &&
        (tx->frame_type != BSP_CAN_FRAME_REMOTE)) {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if (tx->len > 8U) {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if ((tx->id_type == BSP_CAN_ID_STD) && (tx->id > 0x7FFUL)) {
        return BSP_CAN_INVALID_ARGUMENT;
    }
    if ((tx->id_type == BSP_CAN_ID_EXT) && (tx->id > 0x1FFFFFFFUL)) {
        return BSP_CAN_INVALID_ARGUMENT;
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
    const uint32_t primask = can_lock();

    const BspCanStatus status = state_to_status(impl->state);
    if (status != BSP_CAN_OK) {
        can_unlock(primask);
        return status;
    }

    // 三个邮箱都有发送请求时，HAL 会把“无空邮箱”和驱动错误都报成 HAL_ERROR。
    // 先按硬件状态区分正常的暂时拥塞，避免调用者把它当成总线故障。
    if ((impl->hcan->Instance->TSR &
         (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) {
        can_unlock(primask);
        return BSP_CAN_NO_MAILBOX;
    }

    const HAL_StatusTypeDef hal_status =
        HAL_CAN_AddTxMessage(impl->hcan, &th, payload, &mailbox);
    can_unlock(primask);

    if (hal_status == HAL_OK) {
        // 仅表示已装入硬件发送邮箱，不表示对方已经收到。
        return BSP_CAN_OK;
    }
    if (hal_status == HAL_BUSY) {
        return BSP_CAN_BUSY;
    }
    return BSP_CAN_DRIVER_ERROR;
}
