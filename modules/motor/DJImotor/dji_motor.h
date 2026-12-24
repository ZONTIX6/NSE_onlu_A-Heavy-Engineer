/**
 * @file dji_motor.h
 * @author neozng
 * @brief DJI智能电机头文件 (适配 RMUL 2027 重装 CAN 分阶段调度与单发送者功率限制)
 * @version 0.3
 * @date 2026-12-21
 *
 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"

#define DJI_MOTOR_CNT 12

/* 滤波系数设置为1的时候即关闭滤波 */
#define SPEED_SMOOTH_COEF 0.85f
#define CURRENT_SMOOTH_COEF 0.9f
#define ECD_ANGLE_COEF_DJI 0.0439453125f // (360.0f / 8192.0f)

/* DJI 6个发送分组索引 (2路CAN * 3帧ID), 严格一一对应 sender_assignment[] */
typedef enum
{
    DJI_GROUP_CAN1_1FF = 0, // CAN1 0x1FF: 可拆云台 (3508 ID 5/6/7 + GM6020 ID 4)
    DJI_GROUP_CAN1_200 = 1, // CAN1 0x200: 龙门架 (3508 ID 1/2/3/4)
    DJI_GROUP_CAN1_2FF = 2, // CAN1 0x2FF: 未使用
    DJI_GROUP_CAN2_1FF = 3, // CAN2 0x1FF: 未使用
    DJI_GROUP_CAN2_200 = 4, // CAN2 0x200: 底盘四轮 (3508 ID 1/2/3/4)
    DJI_GROUP_CAN2_2FF = 5, // CAN2 0x2FF: 未使用
    DJI_GROUP_CNT = 6,
} DJI_Sender_Group_e;

/* DJI电机CAN反馈信息 */
typedef struct
{
    uint16_t last_ecd;        // 上一次读取的编码器值
    uint16_t ecd;             // 0-8191
    float angle_single_round; // 单圈角度 (deg)
    float speed_aps;          // 角速度 (deg/s)
    int16_t real_current;     // 实际电流
    uint8_t temperature;      // 温度 (Celsius)

    float total_angle;        // 总角度 (deg)
    int32_t total_round;      // 总圈数
    uint8_t first_frame_flag; // 本次上电会话首帧标志
} DJI_Motor_Measure_s;

typedef struct
{
    DJI_Motor_Measure_s measure;            // 电机测量值
    Motor_Control_Setting_s motor_settings; // 电机设置
    Motor_Controller_s motor_controller;    // 电机控制器

    CANInstance *motor_can_instance; // 电机CAN实例
    uint8_t sender_group;            // 发送分组索引 (DJI_Sender_Group_e)
    uint8_t message_num;             // 组内槽位 (0~3)

    Motor_Type_e motor_type;        // 电机类型
    Motor_Working_Type_e stop_flag; // 启停标志
    uint8_t expected_online;        // 当前阶段是否预期在线(未上电支路置0以屏蔽误报)

    DaemonInstance *daemon;
    uint32_t feed_cnt;
    volatile uint8_t position_lost; // 断流后不能沿用旧多圈目标
    volatile uint32_t session_rx_cnt; // 当前连续有效帧数
    volatile uint32_t last_activity_ms; // 会话开始或最近一次收到该 ID (含无效帧)
    volatile uint32_t last_rx_ms;     // 当前会话最近有效帧时间戳(ms)
    float dt;
} DJIMotorInstance;

DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config);

void DJIMotorSetRef(DJIMotorInstance *motor, float ref);
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type);
void DJIMotorStop(DJIMotorInstance *motor);
void DJIMotorEnable(DJIMotorInstance *motor);
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop);

/* ---- 分阶段调度、会话管理与统一功率控制接口 ---- */

/**
 * @brief 设置指定发送组的分阶段发送许可(未许可时停发该帧并清零缓存)
 */
void DJIMotorSetGroupTxPermit(DJI_Sender_Group_e group, uint8_t permit);

/**
 * @brief 查询指定发送组当前是否允许发送
 */
uint8_t DJIMotorGetGroupTxPermit(DJI_Sender_Group_e group);

/**
 * @brief 设置单个电机当前阶段是否预期在线(用于抑制未上电支路的掉线刷屏)
 */
void DJIMotorSetExpectedOnline(DJIMotorInstance *motor, uint8_t expected);

/**
 * @brief 清除电机旧会话状态(首帧标志、帧计数、时间戳、PID历史与目标值)
 */
void DJIMotorResetSession(DJIMotorInstance *motor);

/**
 * @brief 判断电机反馈是否新鲜且达到最少连续有效帧数
 */
uint8_t DJIMotorIsOnline(DJIMotorInstance *motor, uint32_t max_age_ms, uint32_t min_valid_cnt);

/**
 * @brief 判断电机反馈是否已持续消失(用于交接确认验证下电退出)
 */
uint8_t DJIMotorIsAbsent(DJIMotorInstance *motor, uint32_t absent_ms);

/**
 * @brief 为指定发送组设置统一功率上限(W); 设为 <= 0 则关闭功率限制
 *        用于 CAN2 底盘四轮在唯一发送者内完成统一限功率, 禁止再独立发包
 */
void DJIMotorSetGroupPowerLimit(DJI_Sender_Group_e group, float max_power_w);

/**
 * @brief 电机控制核心任务(由 MotorControlTask 以 500 Hz 调用)
 */
void DJIMotorControl(void);

#endif // !DJI_MOTOR_H
