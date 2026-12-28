/**
 * @file auto_mount.h
 * @brief RMUL 2027 重装机器人 S5 混合柔顺闭环自动装头状态机 (MuJoCo 仿真最优策略移植)
 *        - 严格遵循跃鹿框架 Pub/Sub 解耦规范, 仅通过 robot_def.h 消息结构输出控制指令
 *        - 完整保留既有 CAN 分阶段调度与硬件互锁, 绝不绕过 STAGE_CHECK_RELEASE / ReleaseAllowed()
 */
#ifndef AUTO_MOUNT_H
#define AUTO_MOUNT_H

#include "robot_def.h"
#include <stdint.h>

typedef struct
{
    uint32_t now_ms;
    Heavy_Stage_e current_stage;
    const Gantry_Upload_Data_s *gantry;
    const Gripper_Upload_Data_s *gripper;
    uint8_t chassis_stationary;
    uint8_t load_secured;
    uint8_t release_allowed;
    uint8_t open_confirmed;
    uint8_t gripper_ready;
    uint8_t motion_armed;
    uint8_t gantry_motion_clear;
    uint8_t raw_gantry_off;
    uint8_t raw_stowed;
    uint8_t dock_detected;
} AutoMount_Input_s;

typedef struct
{
    uint8_t request_check_release; // 1=请求切入 STAGE_CHECK_RELEASE(仍受 UpdateStageMachine 全部互锁检验)
} AutoMount_Action_s;

/**
 * @brief 初始化 S5 自动装头状态机
 */
void AutoMountInit(void);

/**
 * @brief 启动 S5 自动装头流程(通过全部前置安全检查后进入 AUTO_MOUNT_ALIGN_OPEN)
 * @return 1=启动成功, 0=前置检查未通过(原因可通过 AutoMountGetFault() 查询)
 */
uint8_t AutoMountStart(const AutoMount_Input_s *in);

/**
 * @brief 立即安全中止自动装头(保持已有夹持状态不坠落, 龙门架交由外层切回 HOLD/手动)
 */
void AutoMountAbort(Heavy_AutoMount_Fault_e reason);

/**
 * @brief 将 DONE/FAULT 复位回 IDLE (如离开检查阶段或重新待机时)
 */
void AutoMountResetToIdle(void);

/**
 * @brief 查询状态机是否处于自动接管执行中(ALIGN_OPEN ~ RETRACT_CLEAR)
 */
uint8_t AutoMountIsActive(void);

/**
 * @brief 查询当前自动装头状态
 */
Heavy_AutoMount_State_e AutoMountGetState(void);

/**
 * @brief 查询最近一次中止/故障原因码
 */
Heavy_AutoMount_Fault_e AutoMountGetFault(void);

/**
 * @brief 200Hz 步进执行 S5 自动装头控制律, 填充底盘/龙门架/夹爪控制消息
 * @return 1=本拍由自动装头接管输出, 0=未激活(外层按正常手动/阶段逻辑输出)
 */
uint8_t AutoMountStep(const AutoMount_Input_s *in,
                      Chassis_Ctrl_Cmd_s *chassis_cmd,
                      Gantry_Ctrl_Cmd_s *gantry_cmd,
                      Gripper_Ctrl_Cmd_s *gripper_cmd,
                      gripper_mode_e *desired_hold_mode,
                      AutoMount_Action_s *action);

#endif // !AUTO_MOUNT_H
