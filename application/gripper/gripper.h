#ifndef GRIPPER_H
#define GRIPPER_H

/**
 * @brief 初始化 DM4310 夹爪应用 (CAN2, TX=0x001, RX=0x011, MIT 模式), 由 RobotInit() 调用
 */
void GripperInit(void);

/**
 * @brief 夹爪控制任务 (200Hz, 由 RobotTask() 调用)
 */
void GripperTask(void);

#endif // !GRIPPER_H
