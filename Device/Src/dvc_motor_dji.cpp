/**
 * @file dvc_motor_dji.cpp
 * @brief 两台 GM6020 的 CAN 电流控制设备层实现
 *
 * 数据流：
 *   CAN 接收中断 -> CanRxTrampoline -> ReceiveFromIsr
 *       -> 仅保存最新原始帧（带发布序号）
 *
 *   应用周期调用 Update(now_ms)
 *       -> 取一致反馈并解析 -> 用 now_ms 判在线/超时 -> 清离线目标
 *       -> 编码两台电机目标 -> 向 Board 提交一条 0x1FE
 *
 * 本文件不调用 HAL，不依赖 PID 或旧工程的全局 CAN 管理器。
 */

#include "dvc_motor_dji.h"

#include <cfloat>

namespace {

constexpr uint8_t kMotorCount = 2U;

// GM6020 电流控制协议：ID1/ID2 的反馈帧和共用的电流命令帧。
constexpr uint32_t kFeedbackIdId1 = 0x205UL;
constexpr uint32_t kFeedbackIdId2 = 0x206UL;
constexpr uint32_t kCurrentCommandId = 0x1FEUL;

// 机械角度每圈 8192 格；给定电流满量程 16384 对应 3 A。
constexpr uint16_t kEncoderMax = 8191U;
constexpr int32_t kCommandRawMax = 16384L;
constexpr float kCurrentMaxA = 3.0f;
constexpr float kTwoPi = 6.28318530717958647692f;

// 不使用标准数学库，避免为了符号、常量和有限性检查额外引入 arm_math 或 libm。
// NaN 不等于自身；正负无穷必然超出 FLT_MAX，因此这三种非法值都会被拒绝。
bool IsFinite(float value)
{
    return (value == value) && (value <= FLT_MAX) && (value >= -FLT_MAX);
}

// 枚举值本身可能被上层强转成非法值，统一在入口转换为数组下标。
int MotorIndex(MotorDjiGM6020Id id)
{
    if (id == MotorDjiGM6020Id::Id1) {
        return 0;
    }
    if (id == MotorDjiGM6020Id::Id2) {
        return 1;
    }
    return -1;
}

// 把 Board 的底层状态映射成 Device 的对外状态，不让驱动细节泄漏到上层。
MotorDjiGM6020Result MapBoardStatus(BspCanStatus status)
{
    switch (status) {
    case BSP_CAN_OK:
        return MotorDjiGM6020Result::Ok;
    case BSP_CAN_INVALID_ARGUMENT:
        return MotorDjiGM6020Result::InvalidArgument;
    case BSP_CAN_NOT_STARTED:
        return MotorDjiGM6020Result::NotReady;
    case BSP_CAN_BUSY:
        return MotorDjiGM6020Result::Busy;
    case BSP_CAN_NO_SLOT:
        return MotorDjiGM6020Result::NoSlot;
    case BSP_CAN_NO_MAILBOX:
        return MotorDjiGM6020Result::NoMailbox;
    case BSP_CAN_DRIVER_ERROR:
        return MotorDjiGM6020Result::DriverError;
    }
    return MotorDjiGM6020Result::DriverError;
}

// CAN 是多字节大端协议：高字节在前。以下两个函数只做原始位模式解释；
// 角度、转速、电流的物理单位换算在 Update() 中完成。
uint16_t ReadU16BigEndian(const uint8_t* bytes)
{
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(bytes[0]) << 8U) |
        static_cast<uint16_t>(bytes[1]));
}

// 按二进制补码把无符号位模式解释成有符号 16 位，不依赖编译器对负数
// 直接强转的行为。例如 0xFC18 -> -1000，0x8000 -> -32768。
int16_t ReadI16BigEndian(const uint8_t* bytes)
{
    const uint16_t raw = ReadU16BigEndian(bytes);
    if (raw <= 0x7FFFU) {
        return static_cast<int16_t>(raw);
    }
    return static_cast<int16_t>(static_cast<int32_t>(raw) - 65536L);
}

// index 固定为 0（ID1）或 1（ID2）；调用前已由 Init 校验配置范围。
float LimitFor(MotorDjiGM6020Config const& config, uint8_t index)
{
    return (index == 0U) ? config.id1_current_limit_a
                         : config.id2_current_limit_a;
}

// 只用于发送目标。反馈电流由 Update() 直接换算，不能套用此发送限幅。
float ClampCurrent(float current_a, float limit_a)
{
    if (limit_a > kCurrentMaxA) {
        limit_a = kCurrentMaxA;
    }
    if (current_a > limit_a) {
        return limit_a;
    }
    if (current_a < -limit_a) {
        return -limit_a;
    }
    return current_a;
}

// 将安培目标量化为协议原始值：
//   1. 先按配置限幅，配置上限不超过协议绝对上限 3 A；
//   2. 乘以 16384/3，把 ±3 A 映射到 ±16384；
//   3. 向远离零的方向加 0.5 后截断，实现对称四舍五入；
//   4. 再钳到 ±16384，防止浮点误差越过协议允许范围。
// 仅用于发送；返回值不是 int16 的完整范围，而是协议受限范围。
int16_t EncodeCurrent(float current_a, float limit_a)
{
    const float limited = ClampCurrent(current_a, limit_a);
    const float scaled = limited * (static_cast<float>(kCommandRawMax) /
                                    kCurrentMaxA);
    int32_t raw = 0;
    if (scaled >= 0.0f) {
        raw = static_cast<int32_t>(scaled + 0.5f);
    } else {
        raw = static_cast<int32_t>(scaled - 0.5f);
    }

    if (raw > kCommandRawMax) {
        raw = kCommandRawMax;
    }
    if (raw < -kCommandRawMax) {
        raw = -kCommandRawMax;
    }
    return static_cast<int16_t>(raw);
}

}  // namespace

// Board 回调入口：它只通过无类型 user 传入对象地址，这里转回 Group 指针。
// 该函数由 CAN1 接收中断调用，因此后续 ReceiveFromIsr 也必须保持轻量。
void MotorDjiGM6020Group::CanRxTrampoline(void* user, const BspCanFrame* frame)
{
    if ((user == nullptr) || (frame == nullptr)) {
        return;
    }
    static_cast<MotorDjiGM6020Group*>(user)->ReceiveFromIsr(*frame);
}

// 在 CAN 中断上下文中做最后一道协议筛选，然后发布最新原始帧。
// 不在这里转浮点或调用 Board 的发送接口，避免延长中断执行时间。
void MotorDjiGM6020Group::ReceiveFromIsr(const BspCanFrame& frame)
{
    // 只接受标准帧、数据帧、DLC 为 8 的反馈；NACK/远程帧等直接忽略。
    if ((frame.id_type != BSP_CAN_ID_STD) ||
        (frame.frame_type != BSP_CAN_FRAME_DATA) || (frame.len != 8U)) {
        return;
    }

    uint8_t index = 0U;
    if (frame.id == kFeedbackIdId1) {
        index = 0U;
    } else if (frame.id == kFeedbackIdId2) {
        index = 1U;
    } else {
        return;
    }

    // 手册规定角度为 0..8191；越界说明帧内容不符合协议，不更新在线时间。
    if (ReadU16BigEndian(frame.data) > kEncoderMax) {
        return;
    }

    // 单生产者（CAN 中断）/单消费者（Update）的序号发布：
    // 奇数表示写入中，偶数表示数据稳定。Update 读取前后序号必须一致。
    // 这里只保留“最新一帧”，不排队：电机控制应使用新鲜反馈，若主循环
    // 来迟，旧反馈已被新反馈覆盖也不会积压发送迟到的命令。
    RawMailbox& mailbox = rx_[index];
    const uint32_t sequence = mailbox.sequence;
    mailbox.sequence = sequence + 1U;
    for (uint8_t i = 0U; i < 8U; ++i) {
        mailbox.bytes[i] = frame.data[i];
    }
    mailbox.sequence = sequence + 2U;
}

MotorDjiGM6020Result MotorDjiGM6020Group::Init(
    BspCanHandle bus,
    const MotorDjiGM6020Config& config)
{
    // 只允许一次性初始化；对象与 Board 的订阅绑定到运行结束。
    if (initialized_) {
        return MotorDjiGM6020Result::AlreadyInitialized;
    }
    if (bus == nullptr) {
        return MotorDjiGM6020Result::InvalidArgument;
    }
    if ((config.feedback_timeout_ms == 0U) ||
        (!IsFinite(config.id1_current_limit_a)) ||
        (!IsFinite(config.id2_current_limit_a)) ||
        (config.id1_current_limit_a < 0.0f) ||
        (config.id1_current_limit_a > kCurrentMaxA) ||
        (config.id2_current_limit_a < 0.0f) ||
        (config.id2_current_limit_a > kCurrentMaxA)) {
        return MotorDjiGM6020Result::InvalidArgument;
    }

    // 先保存配置并清空两块收件区及两台电机状态。
    // 此时尚未订阅，Board 中断不可能写到旧状态上。
    bus_ = bus;
    config_ = config;
    initialized_ = false;

    for (uint8_t i = 0U; i < kMotorCount; ++i) {
        rx_[i].sequence = 0U;
        for (uint8_t j = 0U; j < 8U; ++j) {
            rx_[i].bytes[j] = 0U;
        }
        motors_[i].snapshot = MotorDjiGM6020Snapshot{};
        motors_[i].target_current_a = 0.0f;
        motors_[i].observed_sequence = 0U;
        motors_[i].last_seen_ms = 0U;
    }

    // 订阅是最后一个可能失败的步骤；成功后不再有任何会失败的初始化动作。
    // 因此失败时 initialized_ 保持 false；成功以后立即标记为可对外服务。
    // 回调不会读取 initialized_，即使在标记 true 前中断已到达也能安全写入
    // 收件区，等第一次 Update() 再消费。
    const BspCanStatus status =
        bsp_can_subscribe(bus_, &MotorDjiGM6020Group::CanRxTrampoline, this);
    if (status != BSP_CAN_OK) {
        return MapBoardStatus(status);
    }

    initialized_ = true;
    return MotorDjiGM6020Result::Ok;
}

MotorDjiGM6020Result MotorDjiGM6020Group::SetCurrent(
    MotorDjiGM6020Id id,
    float current_a)
{
    if (!initialized_) {
        return MotorDjiGM6020Result::NotInitialized;
    }

    const int index = MotorIndex(id);
    if (index < 0) {
        return MotorDjiGM6020Result::InvalidArgument;
    }
    if (!IsFinite(current_a)) {
        return MotorDjiGM6020Result::InvalidArgument;
    }

    MotorState& motor = motors_[static_cast<uint8_t>(index)];
    // online 是最近一次 Update() 的结论；不在这里访问中断收件区。
    if (!motor.snapshot.online) {
        return MotorDjiGM6020Result::NotOnline;
    }

    // 限幅后返回成功；调用者如需知道是否达到上限，可对比配置与目标量。
    motor.target_current_a =
        ClampCurrent(current_a,
                     LimitFor(config_, static_cast<uint8_t>(index)));
    return MotorDjiGM6020Result::Ok;
}

MotorDjiGM6020Result MotorDjiGM6020Group::Update(uint32_t now_ms)
{
    if (!initialized_) {
        return MotorDjiGM6020Result::NotInitialized;
    }

    for (uint8_t i = 0U; i < kMotorCount; ++i) {
        // 取走一份一致的原始帧。中断可能在复制期间写入新帧，所以复制前后
        // 都要检查偶数序号；不一致就重试，绝不能用半帧更新角度或电流。
        uint8_t raw[8]{};
        uint32_t sequence = 0U;
        for (;;) {
            sequence = rx_[i].sequence;
            if ((sequence & 1U) != 0U) {
                continue;
            }
            for (uint8_t j = 0U; j < 8U; ++j) {
                raw[j] = rx_[i].bytes[j];
            }
            if (rx_[i].sequence == sequence) {
                break;
            }
        }

        MotorState& motor = motors_[i];
        // 序号每收一帧加 2。序号没变化说明还是上次的数据，维持原快照，
        // 但下面仍会重新计算数据年龄，所以不会把旧数据当新鲜反馈。
        // 主循环落后时只解析最新一帧（旧帧被覆盖不影响协议正确性）。
        if (sequence != motor.observed_sequence) {
            MotorDjiGM6020Snapshot next{};

            // DATA[0..1]：无符号机械角度 0..8191，单圈换算成 0..2π rad。
            next.encoder_raw = ReadU16BigEndian(raw);
            next.angle_rad = static_cast<float>(next.encoder_raw) *
                             (kTwoPi / 8192.0f);

            // DATA[2..3]：有符号转速，rpm -> rad/s（乘 2π/60）。
            next.speed_rpm_raw = ReadI16BigEndian(&raw[2]);
            next.omega_rad_s = static_cast<float>(next.speed_rpm_raw) *
                               (kTwoPi / 60.0f);

            // DATA[4..5]：有符号实际转矩电流，与发送命令同换算比例：
            // raw * 3 / 16384 A。反馈不做发送量程限幅，可能大于 ±3 A。
            next.torque_current_raw = ReadI16BigEndian(&raw[4]);
            next.torque_current_a =
                static_cast<float>(next.torque_current_raw) *
                (kCurrentMaxA / static_cast<float>(kCommandRawMax));

            // DATA[6]：原始温度字节按 ℃；DATA[7] 为保留字节，忽略。
            next.temperature_c = raw[6];
            next.has_feedback = true;
            next.online = false;
            next.age_ms = 0U;

            motor.snapshot = next;
            motor.observed_sequence = sequence;
            motor.last_seen_ms = now_ms;
        }

        MotorDjiGM6020Snapshot& snapshot = motor.snapshot;
        if (snapshot.has_feedback) {
            // 无符号减法允许 now_ms 跨越 32 位回绕；数据年龄达到阈值即离线。
            const uint32_t age_ms = now_ms - motor.last_seen_ms;
            snapshot.age_ms = age_ms;
            snapshot.online = age_ms < config_.feedback_timeout_ms;
        } else {
            snapshot.age_ms = 0U;
            snapshot.online = false;
        }

        // 离线时清除目标，恢复上线后保持零输出，直到应用重新设置电流。
        if (!snapshot.online) {
            motor.target_current_a = 0.0f;
        }
    }

    // 每次 Update 都将两路当前目标合成一帧 0x1FE：
    //   DATA[0..1] = ID1，DATA[2..3] = ID2，DATA[4..7] = 0（没有 ID3/4）。
    // 每路是有符号 16 位大端；两路共享一次发送，防止分开发送产生新旧混合组。
    BspCanFrame tx{};
    tx.id = kCurrentCommandId;
    tx.len = 8U;
    tx.id_type = BSP_CAN_ID_STD;
    tx.frame_type = BSP_CAN_FRAME_DATA;

    for (uint8_t i = 0U; i < kMotorCount; ++i) {
        // 非法参数和离线目标已在前面的入口/在线处理中消除并清零，这里只
        // 做编码。每路使用自己的限流，最高 3 A。
        const int16_t raw =
            EncodeCurrent(motors_[i].target_current_a,
                          LimitFor(config_, i));
        const uint16_t bits = static_cast<uint16_t>(raw);
        tx.data[(2U * i)] = static_cast<uint8_t>(bits >> 8U);
        tx.data[(2U * i) + 1U] = static_cast<uint8_t>(bits & 0xFFU);
    }

    // 只尝试一次 Board 的非阻塞发送；没有邮箱就返回 NoMailbox，让调用者
    // 下一周期用当前目标重试，不在模块内部排队旧命令。
    return MapBoardStatus(bsp_can_send(bus_, &tx));
}

MotorDjiGM6020Result MotorDjiGM6020Group::GetSnapshot(
    MotorDjiGM6020Id id,
    MotorDjiGM6020Snapshot& out) const
{
    if (!initialized_) {
        return MotorDjiGM6020Result::NotInitialized;
    }

    const int index = MotorIndex(id);
    if (index < 0) {
        return MotorDjiGM6020Result::InvalidArgument;
    }

    // 只读主循环维护的快照，因此 GetSnapshot 不关中断也不访问 CAN。
    out = motors_[static_cast<uint8_t>(index)].snapshot;
    return MotorDjiGM6020Result::Ok;
}
