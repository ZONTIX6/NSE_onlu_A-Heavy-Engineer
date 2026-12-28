#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

#include "robot_def.h"

/**
 * @brief 机器人核心控制与分阶段调度初始化, 由 RobotInit() 调用
 */
void RobotCMDInit(void);

/**
 * @brief 机器人核心控制任务 (200Hz), 由 RobotTask() 调用
 */
void RobotCMDTask(void);

/**
 * @brief 查询当前 RMUL 2027 重装 CAN 分阶段调度状态
 */
Heavy_Stage_e RobotCMDGetStage(void);

/**
 * @brief 请求切换分阶段状态(仍受各阶段安全互锁条件约束)
 */
void RobotCMDRequestStage(Heavy_Stage_e target_stage);

/**
 * @brief 获取硬件互锁输入结构体指针(只读，采样请实现下方钩子)
 */
const Heavy_Interlock_Input_s *RobotCMDGetInterlockInput(void);

/**
 * @brief 弱定义硬件互锁采样钩子: 接入落座/锁扣/先导/支路检测 GPIO 或 ADC 后可在板级文件重载
 */
void HeavyHardwareInterlockUpdate(Heavy_Interlock_Input_s *in);

/**
 * @brief 启动 S5 混合柔顺闭环自动装头(仅在 STAGE_GRAB_CARRY 且满足安全前检时生效)
 * @return 1=启动成功, 0=前检未通过
 */
uint8_t RobotCMDStartAutoMount(void);

/**
 * @brief 安全中止 S5 自动装头并返回手动接管(保留当前抓持状态)
 */
void RobotCMDAbortAutoMount(void);

/**
 * @brief 查询 S5 自动装头当前状态与最近故障/中止原因码
 */
Heavy_AutoMount_State_e RobotCMDGetAutoMountState(void);
Heavy_AutoMount_Fault_e RobotCMDGetAutoMountFault(void);

#endif // !ROBOT_CMD_H
