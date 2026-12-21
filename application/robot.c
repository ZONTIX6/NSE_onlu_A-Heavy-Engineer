#include "main.h"
#include "bsp_init.h"
#include "robot.h"
#include "robot_def.h"

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "robot_cmd.h"
#include "gantry.h"
#include "gripper.h"
#include "gimbal.h"
#include "shoot.h"
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis.h"
#endif

void RobotInit(void)
{
    /* 关闭中断, 防止在初始化过程中发生中断; 初始化内仅允许使用 DWT_Delay() */
    __disable_irq();

    BSPInit();

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCMDInit();
#if HEAVY_ENABLE_GANTRY
    GantryInit();
#endif
#if HEAVY_ENABLE_GRIPPER
    GripperInit();
#endif
#if HEAVY_ENABLE_GIMBAL
    GimbalInit();
#endif
#if HEAVY_ENABLE_SHOOT
    ShootInit();
#endif
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#if HEAVY_ENABLE_CHASSIS
    ChassisInit();
#endif
#endif

    __enable_irq();
}

void RobotTask(void)
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCMDTask();
#if HEAVY_ENABLE_GANTRY
    GantryTask();
#endif
#if HEAVY_ENABLE_GRIPPER
    GripperTask();
#endif
#if HEAVY_ENABLE_GIMBAL
    GimbalTask();
#endif
#if HEAVY_ENABLE_SHOOT
    ShootTask();
#endif
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#if HEAVY_ENABLE_CHASSIS
    ChassisTask();
#endif
#endif
}
