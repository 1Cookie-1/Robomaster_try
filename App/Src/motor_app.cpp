/**
 * @file motor_app.cpp
 * @brief 电机应用层实现：保存目标电流，调用现有 GM6020 Device 层
 *
 * 依赖方向只有：应用层 -> Device -> Board。CAN 中断仍然由现有 Device
 * 层接收回调处理，本文件不注册中断，也不直接发送或编码 CAN 帧。
 */

#include "motor_app.h"

#include "dvc_motor_dji.h"

#include <cfloat>

namespace {

// GM6020 电流控制报文范围：±16384 对应 ±3 A。
constexpr float kMaxCurrentA = 3.0f;

// 仅用于当前没有上层输入时的首次验证；正式接入控制前可改为 0。
constexpr float kInitialCurrentA = 0.5f;

// Device 层要求反馈 1 kHz，连续 20 ms 没有新反馈即判为离线。
constexpr uint32_t kFeedbackTimeoutMs = 20U;

struct AxisState {
    MotorDjiGM6020Snapshot snapshot;
    float target_current_a;
    bool ever_online;
};

struct AppState {
    bool initialized;
    bool has_step;
    uint32_t last_step_ms;
    AxisState axes[2];
};

MotorDjiGM6020Group s_motors;
AppState s_app{};

bool IsFinite(float value)
{
    return (value == value) && (value <= FLT_MAX) && (value >= -FLT_MAX);
}

float ClampCurrent(float current_a)
{
    if (current_a > kMaxCurrentA) {
        return kMaxCurrentA;
    }
    if (current_a < -kMaxCurrentA) {
        return -kMaxCurrentA;
    }
    return current_a;
}

int AxisIndex(MotorAppId id)
{
    if (id == MOTOR_APP_ID1) {
        return 0;
    }
    if (id == MOTOR_APP_ID2) {
        return 1;
    }
    return -1;
}

MotorDjiGM6020Id DeviceId(int index)
{
    return (index == 0) ? MotorDjiGM6020Id::Id1 : MotorDjiGM6020Id::Id2;
}

MotorAppResult MapResult(MotorDjiGM6020Result result)
{
    switch (result) {
    case MotorDjiGM6020Result::Ok:
        return MOTOR_APP_OK;
    case MotorDjiGM6020Result::InvalidArgument:
        return MOTOR_APP_INVALID_ARGUMENT;
    case MotorDjiGM6020Result::NotInitialized:
        return MOTOR_APP_NOT_INITIALIZED;
    case MotorDjiGM6020Result::NotOnline:
        return MOTOR_APP_NOT_ONLINE;
    case MotorDjiGM6020Result::NoMailbox:
        return MOTOR_APP_NO_MAILBOX;
    default:
        return MOTOR_APP_DEVICE_ERROR;
    }
}

// 按上一周期反馈提交本周期目标。离线时不提交，让 Device 自行发送零电流；
// 初始 0.5 A 会一直保留到第一次看到 online，掉线后由 RefreshFeedback
// 清零，之后不会再次自动恢复。
void StageCurrentTargets()
{
    for (int i = 0; i < 2; ++i) {
        AxisState& axis = s_app.axes[i];
        if (axis.snapshot.online) {
            (void)s_motors.SetCurrent(
                DeviceId(i),
                axis.target_current_a);
        }
    }
}

// 每次 Update 后刷新应用层快照。只有已经上线过的电机掉线时才清目标，
// 以免首次上线前把初始测试目标误清掉。
void RefreshFeedback()
{
    for (int i = 0; i < 2; ++i) {
        AxisState& axis = s_app.axes[i];
        MotorDjiGM6020Snapshot snapshot{};
        if (s_motors.GetSnapshot(DeviceId(i), snapshot) !=
            MotorDjiGM6020Result::Ok) {
            continue;
        }

        if (snapshot.online) {
            axis.ever_online = true;
        } else if (axis.ever_online) {
            axis.target_current_a = 0.0f;
        }
        axis.snapshot = snapshot;
    }
}

}  // namespace

extern "C" MotorAppResult motor_app_init(BspCanHandle bus)
{
    if ((bus == nullptr) || s_app.initialized) {
        return MOTOR_APP_INVALID_ARGUMENT;
    }

    MotorDjiGM6020Config config{};
    config.feedback_timeout_ms = kFeedbackTimeoutMs;
    config.id1_current_limit_a = kMaxCurrentA;
    config.id2_current_limit_a = kMaxCurrentA;

    const MotorAppResult result =
        MapResult(s_motors.Init(bus, config));
    if (result != MOTOR_APP_OK) {
        return result;
    }

    s_app = AppState{};
    for (AxisState& axis : s_app.axes) {
        axis.target_current_a = kInitialCurrentA;
    }
    s_app.initialized = true;
    return MOTOR_APP_OK;
}

extern "C" MotorAppResult motor_app_step(uint32_t now_ms)
{
    if (!s_app.initialized) {
        return MOTOR_APP_NOT_INITIALIZED;
    }

    if (s_app.has_step && (now_ms == s_app.last_step_ms)) {
        return MOTOR_APP_OK;
    }

    StageCurrentTargets();

    // 先提交本周期目标，再由 Update 统一发送并获取最新反馈。
    const MotorAppResult result = MapResult(s_motors.Update(now_ms));
    RefreshFeedback();

    s_app.last_step_ms = now_ms;
    s_app.has_step = true;
    return result;
}

extern "C" MotorAppResult motor_app_set_target_current(
    MotorAppId id,
    float target_current_a)
{
    if (!s_app.initialized) {
        return MOTOR_APP_NOT_INITIALIZED;
    }

    const int index = AxisIndex(id);
    if ((index < 0) || !IsFinite(target_current_a)) {
        return MOTOR_APP_INVALID_ARGUMENT;
    }

    AxisState& axis = s_app.axes[index];
    if (!axis.snapshot.online) {
        return MOTOR_APP_NOT_ONLINE;
    }

    // 目标到下一次 step 才进入 Device，并最终随 Update 发送。
    axis.target_current_a = ClampCurrent(target_current_a);
    return MOTOR_APP_OK;
}

extern "C" MotorAppResult motor_app_stop_all(void)
{
    if (!s_app.initialized) {
        return MOTOR_APP_NOT_INITIALIZED;
    }

    for (int i = 0; i < 2; ++i) {
        AxisState& axis = s_app.axes[i];
        axis.target_current_a = 0.0f;
        if (axis.snapshot.online) {
            // 立即提交零目标；下一次 step 的 Update 会发送零电流帧。
            (void)s_motors.SetCurrent(DeviceId(i), 0.0f);
        }
    }
    return MOTOR_APP_OK;
}

extern "C" MotorAppResult motor_app_get_status(
    MotorAppId id,
    MotorAppStatus* out)
{
    if (!s_app.initialized) {
        return MOTOR_APP_NOT_INITIALIZED;
    }

    const int index = AxisIndex(id);
    if ((index < 0) || (out == nullptr)) {
        return MOTOR_APP_INVALID_ARGUMENT;
    }

    const AxisState& axis = s_app.axes[index];
    MotorAppStatus status{};
    status.online = axis.snapshot.online ? 1U : 0U;
    status.target_current_a = axis.target_current_a;
    status.measured_current_a = axis.snapshot.torque_current_a;
    status.angle_rad = axis.snapshot.angle_rad;
    status.omega_rad_s = axis.snapshot.omega_rad_s;
    status.temperature_c = static_cast<float>(axis.snapshot.temperature_c);
    *out = status;
    return MOTOR_APP_OK;
}
