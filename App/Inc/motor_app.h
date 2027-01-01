/**
 * @file motor_app.h
 * @brief 两台 GM6020 的电机应用层：直接目标电流
 *
 * 应用层只保存目标、调用现有 Device 层并整理状态。本阶段不包含 PID、
 * 速度环或角度环；以后加入算法层时，仍由本应用层调用算法并将输出作为
 * 目标电流交给 Device 层。
 *
 * 调用顺序：
 *   1. 由 main 完成 CAN1 初始化和 bsp_can_start()。
 *   2. 调用 motor_app_init(bus)。
 *   3. 在主循环中周期调用 motor_app_step()。
 *   4. 需要修改目标或读取反馈时，再调用本头的其它接口。
 *
 * 初始目标为两台各 0.5 A。电机首次被 Device 层判定在线后，应用层自动
 * 提交该初始目标。掉线后应用层目标清零，重新上线不会自动恢复旧目标。
 *
 * 本层不直接访问 HAL/CAN 发送接口，所有接口都只在主循环上下文调用，
 * 不可在 CAN 接收中断里调用，也不提供线程间同步。
 */

#pragma once

#include <stdint.h>

#include "bsp_can_port.h"

#ifdef __cplusplus
extern "C" {
#endif

// 电机编号，与 GM6020 拨码开关设置的 ID 对应。
typedef enum {
    MOTOR_APP_ID1 = 1,
    MOTOR_APP_ID2 = 2,
} MotorAppId;

typedef enum {
    MOTOR_APP_OK = 0,
    MOTOR_APP_INVALID_ARGUMENT,
    MOTOR_APP_NOT_INITIALIZED,
    MOTOR_APP_NOT_ONLINE,
    MOTOR_APP_NO_MAILBOX,   // 本周期没有空闲发送邮箱，下一周期重试
    MOTOR_APP_DEVICE_ERROR, // Device/Board 返回除 NO_MAILBOX 以外的错误
} MotorAppResult;

// motor_app_get_status() 返回的快照。失败时不修改 out。
typedef struct {
    uint8_t online;          // 最近一次电机数据更新时是否在线
    float target_current_a;  // 应用层当前目标，掉线后为 0
    float measured_current_a;
    float angle_rad;         // 电机单圈机械角度，0..2*pi
    float omega_rad_s;
    float temperature_c;
} MotorAppStatus;

/**
 * @brief 初始化电机应用层
 *
 * bus 必须已经由 bsp_can_start() 启动，本函数不启动 CAN。初始化成功后
 * 两台电机的目标均为 0.5 A，最大限幅按 GM6020 手册取 3 A。重复初始化
 * 和空句柄返回 MOTOR_APP_INVALID_ARGUMENT。
 */
MotorAppResult motor_app_init(BspCanHandle bus);

/**
 * @brief 电机应用周期入口，建议约每 1 ms 调用一次
 *
 * 同一个 now_ms 重复调用时直接返回 OK，不重复发送。每个新周期按上一
 * 周期状态调用 Device 层：在线电机提交目标，然后统一接收反馈并发送。
 * 返回值来自 Device 的 Update()：Ok 表示已装入发送邮箱，NoMailbox 表示
 * 本周期没有空闲邮箱，下一周期可重试。即使电机离线也会发送零帧。
 */
MotorAppResult motor_app_step(uint32_t now_ms);

/**
 * @brief 设置某台电机的目标转矩电流，单位 A
 *
 * 只接受有限数值，超过 ±3 A 时限幅。电机当前不在线时返回
 * MOTOR_APP_NOT_ONLINE 且不保存目标。本函数不改 Device 目标，也不发送
 * CAN；下一次 motor_app_step() 才提交并发送。
 */
MotorAppResult motor_app_set_target_current(
    MotorAppId id,
    float target_current_a);

/**
 * @brief 两路目标清零，并取消尚未生效的初始测试目标
 *
 * 对在线电机立即向 Device 提交 0 A，下一次 step 发送。本函数不直接
 * 发送 CAN，也不切断供电。
 */
MotorAppResult motor_app_stop_all(void);

/**
 * @brief 复制最近一次周期更新后的状态，不访问 CAN
 */
MotorAppResult motor_app_get_status(
    MotorAppId id,
    MotorAppStatus* out);

#ifdef __cplusplus
}
#endif
