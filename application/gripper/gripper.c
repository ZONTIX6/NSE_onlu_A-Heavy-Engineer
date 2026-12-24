/**
 * @file gripper.c
 * @brief RMUL 2027 重装末端夹爪应用 (CAN2 固定段 DM4310, MIT 模式, TX=0x001, RX=0x011)
 *        严格区分:
 *        - GRIPPER_TX_OFF:      驱动器禁能 (0xFD) 并停止周期 CAN2 发包 (装好运行期释放约 1000 帧/秒带宽)
 *        - GRIPPER_ZERO_TORQUE: 驱动器使能但发零力矩 MIT 帧 (卸载/保持在线监测)
 *        - GRIPPER_OPEN/CLOSE/MANUAL: MIT 阻抗/力矩控制
 *        初始化严禁自动标零。
 */

#include "gripper.h"
#include "robot_def.h"
#include "dmmotor.h"
#include "message_center.h"
#include <string.h>

static DMMotorInstance *gripper_dm = NULL;

static Publisher_t *gripper_pub;
static Subscriber_t *gripper_sub;
static Gripper_Ctrl_Cmd_s gripper_cmd_recv;
static Gripper_Upload_Data_s gripper_feedback_data;

void GripperInit(void)
{
    memset(&gripper_cmd_recv, 0, sizeof(gripper_cmd_recv));
    memset(&gripper_feedback_data, 0, sizeof(gripper_feedback_data));

    Motor_Init_Config_s dm_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = GRIPPER_DM_TX_ID,
            .rx_id = GRIPPER_DM_RX_ID,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = DM4310,
    };

    /* DMMotorInit 仅注册 CAN 与 Daemon, 不自动使能, 不自动写零 */
    gripper_dm = DMMotorInit(&dm_config);
    DMMotorStopTx(gripper_dm);

    gripper_sub = SubRegister("gripper_cmd", sizeof(Gripper_Ctrl_Cmd_s));
    gripper_pub = PubRegister("gripper_feed", sizeof(Gripper_Upload_Data_s));
}

void GripperTask(void)
{
    SubGetMessage(gripper_sub, &gripper_cmd_recv);

    if (gripper_cmd_recv.reset_session)
    {
        DMMotorResetSession(gripper_dm);
    }

    if (gripper_cmd_recv.clear_error_req)
    {
        DMMotorClearError(gripper_dm);
    }

    switch (gripper_cmd_recv.gripper_mode)
    {
    case GRIPPER_TX_OFF:
        DMMotorDriverDisable(gripper_dm);
        break;

    case GRIPPER_ZERO_TORQUE:
        DMMotorSetZeroTorque(gripper_dm);
        if (gripper_cmd_recv.reset_enable_fault)
            gripper_dm->enable_fault = 0;
        break;

    case GRIPPER_OPEN:
    {
        float kp = (gripper_cmd_recv.kp > 0.0f) ? gripper_cmd_recv.kp : GRIPPER_DEFAULT_KP;
        float kd = (gripper_cmd_recv.kd > 0.0f) ? gripper_cmd_recv.kd : GRIPPER_DEFAULT_KD;
        DMMotorSetMIT(gripper_dm, GRIPPER_OPEN_POS_RAD, 0.0f, kp, kd, 0.0f);
        DMMotorEnable(gripper_dm);
        break;
    }

    case GRIPPER_CLOSE:
    {
        float kp = (gripper_cmd_recv.kp > 0.0f) ? gripper_cmd_recv.kp : GRIPPER_DEFAULT_KP;
        float kd = (gripper_cmd_recv.kd > 0.0f) ? gripper_cmd_recv.kd : GRIPPER_DEFAULT_KD;
        float tq = gripper_cmd_recv.target_torque_nm;
        LIMIT_MIN_MAX(tq, -GRIPPER_MAX_TORQUE_NM, GRIPPER_MAX_TORQUE_NM);
        DMMotorSetMIT(gripper_dm, GRIPPER_CLOSE_POS_RAD, 0.0f, kp, kd, tq);
        DMMotorEnable(gripper_dm);
        break;
    }

    case GRIPPER_MANUAL:
    {
        float kp = gripper_cmd_recv.kp;
        float kd = gripper_cmd_recv.kd;
        float tq = gripper_cmd_recv.target_torque_nm;
        LIMIT_MIN_MAX(kp, 0.0f, 100.0f);
        LIMIT_MIN_MAX(kd, 0.0f, 5.0f);
        LIMIT_MIN_MAX(tq, -GRIPPER_MAX_TORQUE_NM, GRIPPER_MAX_TORQUE_NM);
        DMMotorSetMIT(gripper_dm, gripper_cmd_recv.target_pos_rad, 0.0f, kp, kd, tq);
        DMMotorEnable(gripper_dm);
        break;
    }

    default:
        DMMotorSetZeroTorque(gripper_dm);
        break;
    }

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    gripper_feedback_data.online = DMMotorIsOnline(gripper_dm, 50u, 3u);
    gripper_feedback_data.driver_enabled = gripper_dm->driver_enabled;
    gripper_feedback_data.disable_confirmed = gripper_dm->disable_confirmed &&
                                                gripper_dm->work_state == DM_WORK_TX_OFF;
    gripper_feedback_data.enable_fault = gripper_dm->enable_fault;
    gripper_feedback_data.disable_fault = gripper_dm->disable_fault;
    gripper_feedback_data.error_state = gripper_dm->measure.state;
    gripper_feedback_data.position_rad = gripper_dm->measure.position;
    gripper_feedback_data.velocity_rad_s = gripper_dm->measure.velocity;
    gripper_feedback_data.torque_nm = gripper_dm->measure.torque;
    __set_PRIMASK(mask);

    PubPushMessage(gripper_pub, (void *)&gripper_feedback_data);
}
