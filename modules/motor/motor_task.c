#include "motor_task.h"
#include "dji_motor.h"
#include "dmmotor.h"

void MotorControlTask(void)
{
    /* 500 Hz 调度: 先处理已许可的 DJI 分组(优先 CAN2 固定底盘), 再处理 CAN2 夹爪 DM4310 */
    DJIMotorControl();
    DMMotorControl();
}
