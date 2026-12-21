#ifndef GANTRY_H
#define GANTRY_H

/**
 * @brief 初始化龙门架应用 (CAN1 固定段 4x M3508: 1=左X, 2=右X, 3=左Z, 4=右Z), 由 RobotInit() 调用
 */
void GantryInit(void);

/**
 * @brief 龙门架控制任务 (200Hz, 由 RobotTask() 调用)
 */
void GantryTask(void);

#endif // !GANTRY_H
