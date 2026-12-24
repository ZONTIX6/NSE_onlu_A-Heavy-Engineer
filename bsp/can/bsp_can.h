#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>
#include <string.h>
#include "can.h"

// 最多能够支持的CAN设备数 (重装共12台DJI + 1台DM4310 = 13台)
#define CAN_MX_REGISTER_CNT 16
#define MX_CAN_FILTER_CNT (2 * 14)
#define DEVICE_CAN_CNT 2

/* 单路CAN总线运行状态诊断 */
typedef struct
{
    uint32_t rx_cnt;
    uint32_t tx_ok_cnt;
    uint32_t tx_fail_cnt;
    uint32_t tx_timeout_cnt;
    uint32_t fifo_ovf_cnt;
    uint32_t esr;
    uint8_t tec;
    uint8_t rec;
    uint8_t bus_off;
    uint8_t error_passive;
} CAN_Bus_Status_s;

/* can instance typedef, every module registered to CAN should have this variable */
#pragma pack(1)
typedef struct _
{
    CAN_HandleTypeDef *can_handle; // can句柄
    CAN_TxHeaderTypeDef txconf;    // CAN报文发送配置
    uint32_t tx_id;                // 发送id
    uint32_t tx_mailbox;           // CAN消息填入的邮箱号
    uint8_t tx_buff[8];            // 发送缓存,最大为8
    uint8_t rx_buff[8];            // 接收缓存,最大为8
    uint32_t rx_id;                // 接收id
    uint8_t rx_len;                // 接收长度,可能为0-8
    uint32_t last_rx_ms;           // 最近一次收到匹配帧的系统时间(ms)
    uint32_t rx_cnt;               // 累计收到有效帧计数
    // 接收的回调函数,用于解析接收到的数据
    void (*can_module_callback)(struct _ *);
    void *id; // 使用can外设的模块指针(父子关系)
} CANInstance;
#pragma pack()

/* 异常 DLC 仍记作总线活动，长度 0 令上层丢弃当前数据并中断连续验帧。 */
static inline void CANDispatchRx(CANInstance *can, const uint8_t data[8], uint32_t dlc, uint32_t now)
{
    can->last_rx_ms = now;
    can->rx_len = dlc <= sizeof(can->rx_buff) ? (uint8_t)dlc : 0u;
    memset(can->rx_buff, 0, sizeof(can->rx_buff));
    if (can->rx_len)
    {
        memcpy(can->rx_buff, data, can->rx_len);
        ++can->rx_cnt;
    }
    if (can->can_module_callback)
        can->can_module_callback(can);
}

/* CAN实例初始化结构体,将此结构体指针传入注册函数 */
typedef struct
{
    CAN_HandleTypeDef *can_handle;              // can句柄
    uint32_t tx_id;                             // 发送id
    uint32_t rx_id;                             // 接收id
    void (*can_module_callback)(CANInstance *); // 处理接收数据的回调函数
    void *id;                                   // 拥有can实例的模块地址
} CAN_Init_Config_s;

/**
 * @brief 注册(初始化)一个CAN实例
 * @param config 初始化配置
 * @return CANInstance* CAN实例指针
 */
CANInstance *CANRegister(CAN_Init_Config_s *config);

/**
 * @brief 修改CAN发送报文的数据帧长度(1~8)
 */
void CANSetDLC(CANInstance *_instance, uint8_t length);

/**
 * @brief 通过CAN实例发送消息(毫秒超时,兼容旧接口)
 */
uint8_t CANTransmit(CANInstance *_instance, uint8_t timeout);

/**
 * @brief 通过CAN实例发送消息(微秒超时,防止一路总线阻塞另一路)
 * @param _instance CAN实例指针
 * @param timeout_us 等待空闲邮箱的最大微秒数
 * @return uint8_t 1:成功入队, 0:超时/Bus-Off/发送失败
 */
uint8_t CANTransmitUs(CANInstance *_instance, uint32_t timeout_us);

/**
 * @brief 取消指定CAN外设所有待发送邮箱,用于分阶段切换前清理过期报文
 */
void CANAbortTxMailboxes(CAN_HandleTypeDef *hcan);

/**
 * @brief 获取指定CAN总线实时健康状态(TEC/REC/Bus-Off/发送失败计数)
 */
const CAN_Bus_Status_s *CANGetBusStatus(CAN_HandleTypeDef *hcan);

/**
 * @brief 尝试从Bus-Off状态恢复指定CAN总线
 * @return uint8_t 1:已恢复或无需恢复, 0:恢复失败
 */
uint8_t CANBusRecover(CAN_HandleTypeDef *hcan);

#endif
