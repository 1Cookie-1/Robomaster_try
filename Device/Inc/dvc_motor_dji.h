/**
 * @file dvc_motor_dji.h
 * @brief 两台 GM6020 的 CAN 电流控制设备层（固定 ID1、ID2）
 *
 * 一、模块定位
 * 上层控制/应用 -> 本模块 -> Board -> HAL/STM32 bxCAN
 *
 * - 本模块把“多少安培的目标电流”转换为两台 GM6020 的 CAN 命令，
 *   并把收到的反馈解析成角度、转速、电流和温度。
 * - 本模块不包含 PID、定时器或闭环算法。上层读取快照、计算目标电流，
 *   再调用 SetCurrent()；算法文件不应该被本模块包含。
 * - 本模块只调用 Board 的公开接口，不直接访问 HAL、CAN 句柄或邮箱。
 *
 * 二、固定的硬件协议
 * - 电机拨码 ID1、ID2 的反馈帧标识符分别是 0x205、0x206。
 * - 两台电机共用电流命令帧 0x1FE：ID1 占 DATA[0..1]，ID2 占 DATA[2..3]。
 * - 命令为有符号 16 位整数、高字节在前，-16384..+16384 对应 -3..+3 A。
 * - 反馈帧为 1 kHz 标准数据帧；各字段定义见 MotorDjiGM6020Snapshot。
 * - 正向约定暂定“正电流对应正转”，实测确认不一致时只需改符号换算。
 *
 * 三、推荐的调用顺序
 *   // 1. 板级初始化一次
 *   MX_CAN1_Init();
 *   BspCanHandle bus = bsp_can_get(BSP_CAN_BUS1);
 *   bsp_can_start(bus);
 *
 *   // 2. 长期存在的电机组对象（不得是局部临时对象）
 *   MotorDjiGM6020Group motors;
 *   motors.Init(bus, config);
 *
 *   // 3. 主循环/周期任务中，下面的顺序由应用的调度器负责
 *   motors.Update(now_ms);                 // 处理反馈、超时，并发送
 *   motors.GetSnapshot(Id1, snapshot);     // 给上层读取
 *   if (snapshot.online) {
 *       motors.SetCurrent(Id1, pid_output_a);  // 下一次 Update 才发送
 *   }
 *
 *   第一次 Update 收到对应反馈后才会变为在线；SetCurrent() 只接受在线
 *   电机。掉线后目标清零，重新上线也不会自动恢复旧目标。
 *
 * 四、线程和生命周期
 * - Init/SetCurrent/Update/GetSnapshot 只在主循环上下文调用。
 * - Board 会在 CAN1 接收中断里调用本模块的私有转发函数；应用不接触它。
 * - Board 保存了本对象的回调地址，且当前不支持取消订阅，所以对象必须
 *   长期存在、不能复制或移动，也不能在运行中被销毁。
 * - 一条总线只创建一个控制 ID1、ID2 的组对象；不需要动态内存。
 */

#pragma once

#include "bsp_can_port.h"

#include <cstdint>

// 软件侧的电机编号，与电机拨码开关设置的 ID 一致。
enum class MotorDjiGM6020Id : uint8_t {
    Id1 = 1,
    Id2 = 2,
};

// 对外接口的返回状态。失败时不会把半完成的操作当成成功。
enum class MotorDjiGM6020Result : uint8_t {
    Ok = 0,
    InvalidArgument,    // 配置、电机编号或数值无效
    NotInitialized,     // 尚未成功调用 Init()
    AlreadyInitialized, // 当前对象已经初始化
    NotReady,           // Board 尚未启动
    Busy,               // Board 正在启动或暂时忙
    NotOnline,          // 电机没有有效反馈或已经超时离线
    NoSlot,             // Board 的订阅槽位已满
    NoMailbox,          // 本周期没有空闲发送邮箱，可下一次重试
    DriverError,        // Board/HAL 错误，或无法恢复的启动状态
};

// Init 的配置。所有值只在 Init 时校验并保存，运行中不动态修改。
struct MotorDjiGM6020Config {
    // 最近一次 Update 时，反馈年龄达到该值即判为离线。
    uint32_t feedback_timeout_ms = 20U;

    // 应用限流，必须在 0..3 A 内；0 表示只允许输出零电流。
    float id1_current_limit_a = 3.0f;
    float id2_current_limit_a = 3.0f;
};

// 由 Update() 生成的一致快照。GetSnapshot() 只复制这份数据。
// 原始值和换算值同时保留：原始值用于核对协议，换算值供上层控制使用。
struct MotorDjiGM6020Snapshot {
    uint16_t encoder_raw;       // 0..8191，单圈机械角度原始值
    float angle_rad;            // 单圈机械角度，0..2*pi

    int16_t speed_rpm_raw;      // 有符号，rpm
    float omega_rad_s;          // 有符号，rad/s

    int16_t torque_current_raw; // 有符号，raw * 3 / 16384 A
    float torque_current_a;     // 有符号，A；反馈不做发送量程限幅

    uint8_t temperature_c;      // 按原始反馈字节直接作为摄氏度

    bool has_feedback;          // 是否收到过有效反馈
    bool online;                // 最近一次 Update 时是否仍在超时窗口内
    uint32_t age_ms;            // 最近一次 Update 时距离上次收到反馈的毫秒数
};

/**
 * 两台 GM6020 组成的设备对象。
 *
 * 对象自己保存配置、两个最新反馈收件区和两个电机状态，不使用堆。
 * 发送接口固定把 ID1 放在 0x1FE 的数据槽 0，ID2 放在槽 1，槽 2、3 填零。
 * 应用只设置“目标电流”，不需要也不允许自己拼 CAN 帧。
 */
class MotorDjiGM6020Group {
public:
    MotorDjiGM6020Group() = default;

    MotorDjiGM6020Group(const MotorDjiGM6020Group&) = delete;
    MotorDjiGM6020Group& operator=(const MotorDjiGM6020Group&) = delete;
    MotorDjiGM6020Group(MotorDjiGM6020Group&&) = delete;
    MotorDjiGM6020Group& operator=(MotorDjiGM6020Group&&) = delete;

    /**
     * 绑定一条已经启动的 Board 总线，并订阅接收回调。
     *
     * 先校验参数并清空本对象状态，再把内部转发函数注册到 Board。
     * 订阅是最后可能失败的步骤：订阅失败时 initialized_ 保持 false，
     * Board 也不会保留半条订阅；成功后才允许使用其他接口。
     * 需要返回的状态：Ok、InvalidArgument、AlreadyInitialized、
     * NotReady、Busy、NoSlot、DriverError。
     */
    MotorDjiGM6020Result Init(
        BspCanHandle bus,
        const MotorDjiGM6020Config& config);

    /**
     * 设置指定电机的目标转矩电流，A。
     *
     * 只接受有限数值和在线电机；超过配置上限（最高 3 A）的值会被限幅，
     * 限幅本身不算错误。离线判断使用最近一次 Update() 的结果，因此应先
     * Update() 再读取在线状态，再调用本方法。此方法只修改目标，不访问
     * CAN；下一次 Update() 才把当前目标装入命令帧。
     * 可能返回 Ok、InvalidArgument、NotInitialized、NotOnline。
     */
    MotorDjiGM6020Result SetCurrent(
        MotorDjiGM6020Id id,
        float current_a);

    /**
     * 主循环周期入口，建议约每 1 ms 调用一次。
     *
     * 每次调用完成以下顺序，不创建定时器、不阻塞等待：
     *   1. 取走中断保存的最新反馈，并解析发生变化的数据；
     *   2. 根据 now_ms 更新数据年龄和在线状态，离线电机清除目标；
     *   3. 把两台电机的当前目标编码成一条两路共用的 0x1FE 并提交发送。
     *
     * now_ms 必须来自同一递增的毫秒时钟；内部用无符号差值处理计时回绕，
     * 反馈时间以 Update() 观察到的时刻计。即使两台都离线也会发送零帧。
     * 返回的是发送尝试的结果；无论发送是否成功，反馈和在线状态都已更新。
     * 可能返回 Ok、InvalidArgument、NotInitialized、NotReady、Busy、
     * NoMailbox、DriverError。
     */
    MotorDjiGM6020Result Update(uint32_t now_ms);

    /**
     * 读取最近一次 Update() 整理好的反馈副本，不访问 CAN。
     * 只把值复制给调用者，不暴露内部对象或可变引用，也不改变在线状态。
     * 失败时 out 保持调用前的内容。可能返回 Ok、InvalidArgument、
     * NotInitialized。
     */
    MotorDjiGM6020Result GetSnapshot(
        MotorDjiGM6020Id id,
        MotorDjiGM6020Snapshot& out) const;

private:
    // 每台电机一份“最新反馈”收件区。CAN 中断只写，Update 只读，
    // 单核上天然是单生产者/单消费者，不需要互斥锁或动态队列。
    struct RawMailbox {
        // 奇数表示中断正在写入；偶数表示 bytes 稳定。每收到一帧加 2。
        volatile uint32_t sequence;
        volatile uint8_t bytes[8];
    };

    // 只由主循环修改的电机状态。snapshot 是上层唯一可见的反馈来源。
    struct MotorState {
        MotorDjiGM6020Snapshot snapshot;
        float target_current_a;
        uint32_t observed_sequence;
        uint32_t last_seen_ms;
    };

    // 与 BspCanRxCallback 签名一致；user 指向本 Group 对象。
    static void CanRxTrampoline(void* user, const BspCanFrame* frame);
    // 在 CAN 中断中运行：只校验并抄下原始帧，不做浮点、PID 或发送。
    void ReceiveFromIsr(const BspCanFrame& frame);

    BspCanHandle bus_ = nullptr;
    MotorDjiGM6020Config config_{};
    bool initialized_ = false;
    // 下标 0 对应 ID1，下标 1 对应 ID2；固定两路，不做通用映射。
    RawMailbox rx_[2]{};
    MotorState motors_[2]{};
};
