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

#endif // !ROBOT_CMD_H
