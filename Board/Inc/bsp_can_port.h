/**
 * @file bsp_can_port.h
 * @brief 上层可用的 CAN 端口抽象（HAL-free，C ABI）
 *
 * 设计思路：
 * =========
 * - 以 `BspCanHandle` 隐藏具体 HAL/驱动实现，向上提供稳定的发送与回调注册接口。
 * - 描述经典 CAN 的标准/扩展帧、数据/远程帧。
 *
 * 线程模型与约束：
 * ===============
 * - RX 回调在 CAN1 接收中断中执行，必须轻量、不可阻塞：回调必须轻量、不可阻塞。
 * 当前为裸机实现：业务在主循环中调用 bsp_can_send()，不要在 RX 回调中发送或等待。
 *
 * 回调注册：
 * =========
 * - `bsp_can_init()` 是覆盖式单回调接口（legacy）。
 * - `bsp_can_add_rx_callback()` 为追加式多回调接口（按注册顺序调用），适合分布式模块订阅。
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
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

typedef void (*BspCanRxCallback)(const BspCanFrame* frame);

// 获取总线句柄。句柄归平台所有，由平台统一管理生命周期。
BspCanHandle bsp_can_get(BspCanBus bus);

// 启动接收并注册接收回调（旧版单回调接口），启动失败无法通知调用者。
// 注意：该接口会覆盖之前注册的回调。
void bsp_can_init(BspCanHandle h, BspCanRxCallback cb);

// 启动接收（尚未启动时）并追加接收回调，多个回调按注册顺序依次调用。
// 返回 false：句柄无效、回调为空、回调表已满，或启动 CAN 失败。
// 同一个回调重复注册不会重复加入；启动成功时返回 true。
bool bsp_can_add_rx_callback(BspCanHandle h, BspCanRxCallback cb);

// 发送一帧。
// 返回 true 只表示已装入硬件发送邮箱，不表示接收设备已经收到。
bool bsp_can_send(BspCanHandle h, const BspCanFrame* tx);

#ifdef __cplusplus
}
#endif
