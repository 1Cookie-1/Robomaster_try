/**
 * @file bsp_can_port.h
 * @brief 上层可用的 CAN 端口抽象（HAL-free，C ABI）
 *
 * 设计思路：
 * =========
 * - 以 `BspCanHandle` 隐藏具体 HAL/驱动实现，向上提供稳定的发送与回调注册接口。
 * - 描述经典 CAN 的标准/扩展帧、数据/远程帧。
 * - 回调带 user 上下文，使多个 Device 实例可以共用同一个转发函数。
 *
 * 使用顺序：
 * =========
 * 1. 由 CubeMX 生成的外设初始化代码完成 CAN1 初始化。
 * 2. 调用 bsp_can_start()，启动成功后再调用 bsp_can_subscribe()。
 * 3. 主循环调用 bsp_can_send()；接收数据通过已订阅的回调交付。
 *
 * 线程模型与约束：
 * ===============
 * - 当前为无 RTOS 的裸机实现。start/subscribe 只能在任务上下文调用，不能从 RX 回调调用。
 * - RX 回调在 CAN1 接收中断中执行，必须轻量、不可阻塞，也不得发送或等待。
 * - 发送只在主循环调用。BSP_CAN_OK 仅表示帧已装入硬件发送邮箱，不保证对端收到。
 *
 * 订阅生命周期：
 * =============
 * - subscribe 成功后立即生效，只允许在 STARTED 状态登记。
 * - 当前不提供取消注册；user 指向的对象必须比订阅和总线活得更久。
 * - 相同 (回调, user) 重复登记视为成功，不会占用新槽位。
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 应用层 CAN 抽象（不依赖 HAL）

typedef struct BspCanOpaque* BspCanHandle;

typedef enum {
    BSP_CAN_BUS1 = 1,
} BspCanBus;

typedef enum {
    BSP_CAN_ID_STD = 0,
    BSP_CAN_ID_EXT = 1,
} BspCanIdType;

typedef enum {
    BSP_CAN_FRAME_DATA = 0,
    BSP_CAN_FRAME_REMOTE = 1,
} BspCanFrameType;

typedef struct {
    uint32_t id;           // 11 位标准帧 ID 或 29 位扩展帧 ID
    uint8_t  len;          // 数据长度，范围为 0..8
    uint8_t  data[8];      // CAN 帧数据，最多 8 字节

    // 标志位
    BspCanIdType id_type;
    BspCanFrameType frame_type;
} BspCanFrame;

typedef enum {
    BSP_CAN_OK = 0,
    BSP_CAN_INVALID_ARGUMENT,  // 句柄、回调或待发送帧无效
    BSP_CAN_NOT_STARTED,       // 总线尚未启动
    BSP_CAN_BUSY,              // 正在启动，或传输层暂时忙
    BSP_CAN_NO_SLOT,           // 固定容量的订阅表已满
    BSP_CAN_NO_MAILBOX,        // 当前没有空闲发送邮箱，可下个控制周期重试
    BSP_CAN_DRIVER_ERROR,      // HAL 调用失败，或启动失败后需重新初始化硬件
} BspCanStatus;

typedef void (*BspCanRxCallback)(void* user, const BspCanFrame* frame);

// 获取总线句柄。句柄归平台所有，由平台统一管理生命周期。
BspCanHandle bsp_can_get(BspCanBus bus);

// 启动 CAN1 的接收并使能中断。成功后再次调用直接返回 BSP_CAN_OK。
// 正在由另一上下文启动时返回 BSP_CAN_BUSY；启动失败不会发布 STARTED 状态。
BspCanStatus bsp_can_start(BspCanHandle h);

// 在已启动的总线上追加订阅；回调按成功注册的顺序依次调用。
// 句柄无效或回调为空返回 BSP_CAN_INVALID_ARGUMENT；
// 未启动返回 BSP_CAN_NOT_STARTED，正在启动返回 BSP_CAN_BUSY；
// 槽位已满返回 BSP_CAN_NO_SLOT，且不修改已有订阅。
BspCanStatus bsp_can_subscribe(BspCanHandle h, BspCanRxCallback cb, void* user);

// 发送一帧。需先成功调用 bsp_can_start()，本函数不会隐式启动总线。
// 返回 BSP_CAN_NO_MAILBOX 时未发送该帧，可由调用者在合适时机重试。
// 返回 BSP_CAN_OK 只表示已装入硬件发送邮箱，不表示接收设备已经收到。
BspCanStatus bsp_can_send(BspCanHandle h, const BspCanFrame* tx);

#ifdef __cplusplus
}
#endif
