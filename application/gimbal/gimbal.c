/**
 * @file gimbal.c
 * @brief RMUL 2027 重装可拆卸云台应用
 *        - CAN1 可拆段 GM6020 俯仰电机 (ID 4 -> 0x1FF 槽4 电压指令, RX 0x208)
 *        - 独立 PWM 20KG 图传/云台舵机 (TIM4_CH1 -> PD12, 不占电机 CAN)
 *        - 移除原步兵 Yaw 电机、测试用 motor_lf、板载 IMU 强绑定与 RTT 刷屏
 */

#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "message_center.h"
#include "general_def.h"
#include "bsp_pwm.h"
#include <string.h>

static DJIMotorInstance *pitch_motor = NULL;
#if HEAVY_ENABLE_CAM_SERVO
static PWMInstance *cam_servo_pwm = NULL;
#endif

static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;

static gimbal_mode_e last_gimbal_mode = GIMBAL_OFFLINE;
static float pitch_target_deg = 0.0f;

static float CalcPitchRelativeDeg(uint16_t ecd)
{
    int32_t delta = ((int32_t)ecd - (int32_t)PITCH_HORIZON_ECD + 12288) % 8192 - 4096;
    return (float)delta * ECD_ANGLE_COEF_DJI;
}

#if HEAVY_ENABLE_CAM_SERVO
static float CamServoAngleToDuty(float angle_deg)
{
    LIMIT_MIN_MAX(angle_deg, CAM_SERVO_MIN_ANGLE_DEG, CAM_SERVO_MAX_ANGLE_DEG);
    float ratio = (angle_deg - CAM_SERVO_MIN_ANGLE_DEG) / (CAM_SERVO_MAX_ANGLE_DEG - CAM_SERVO_MIN_ANGLE_DEG);
    float pulse_us = CAM_SERVO_MIN_PULSE_US + ratio * (CAM_SERVO_MAX_PULSE_US - CAM_SERVO_MIN_PULSE_US);
    return pulse_us / (CAM_SERVO_PWM_PERIOD_MS * 1000.0f) * 100.0f;
}
#endif

void GimbalInit(void)
{
    memset(&gimbal_cmd_recv, 0, sizeof(gimbal_cmd_recv));
    memset(&gimbal_feedback_data, 0, sizeof(gimbal_feedback_data));
    last_gimbal_mode = GIMBAL_OFFLINE;
    gimbal_cmd_recv.cam_servo_deg = CAM_SERVO_DEFAULT_ANGLE_DEG;

    /* CAN1 可拆段 GM6020 ID 4 (0x1FF 槽4 电压指令, 反馈 0x208), 使用编码器自身闭环 */
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = GIMBAL_PITCH_CAN_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 12.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.1f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100.0f,
                .MaxOut = 400.0f,
            },
            .speed_PID = {
                .Kp = 40.0f,
                .Ki = 100.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500.0f,
                .MaxOut = 18000.0f,
            },
            .other_angle_feedback_ptr = &gimbal_feedback_data.pitch_angle_deg,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, // 使用相对水平零点的单圈角度(deg)
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };

    pitch_motor = DJIMotorInit(&pitch_config);
    DJIMotorStop(pitch_motor);
    DJIMotorSetExpectedOnline(pitch_motor, 0);

#if HEAVY_ENABLE_CAM_SERVO
    PWM_Init_Config_s servo_cfg = {
        .htim = CAM_SERVO_PWM_TIMER,
        .channel = CAM_SERVO_PWM_CHANNEL,
        .period = CAM_SERVO_PWM_PERIOD_MS,
        .dutyratio = CamServoAngleToDuty(CAM_SERVO_DEFAULT_ANGLE_DEG),
    };
    cam_servo_pwm = PWMRegister(&servo_cfg);
#endif

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

void GimbalTask(void)
{
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    if (gimbal_cmd_recv.reset_session)
    {
        DJIMotorResetSession(pitch_motor);
        last_gimbal_mode = GIMBAL_OFFLINE;
    }

    /* 更新 20KG 图传/云台 PWM 舵机(独立于 CAN1 可拆段, 抓取期即可调整视野) */
#if HEAVY_ENABLE_CAM_SERVO
    if (cam_servo_pwm != NULL)
    {
        PWMSetDutyRatio(cam_servo_pwm, CamServoAngleToDuty(gimbal_cmd_recv.cam_servo_deg));
    }
#endif

    gimbal_feedback_data.pitch_online = DJIMotorIsOnline(pitch_motor, MOTOR_ONLINE_MAX_AGE_MS, MOTOR_ONLINE_MIN_FRAMES);
    gimbal_feedback_data.pitch_absent = DJIMotorIsAbsent(pitch_motor, MOTOR_ABSENT_CONFIRM_MS);
    gimbal_feedback_data.pitch_angle_deg = CalcPitchRelativeDeg(pitch_motor->measure.ecd);

    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_OFFLINE:
        DJIMotorSetExpectedOnline(pitch_motor, 0);
        DJIMotorStop(pitch_motor);
        pitch_target_deg = gimbal_feedback_data.pitch_angle_deg;
        break;

    case GIMBAL_ZERO_FORCE:
        /* 接口检查与交接确认阶段: 保持 0x1FF 槽4 零输出并持续校验 0x208 新鲜度 */
        DJIMotorSetExpectedOnline(pitch_motor, 1);
        DJIMotorStop(pitch_motor);
        pitch_target_deg = gimbal_feedback_data.pitch_angle_deg;
        break;

    case GIMBAL_ACTIVE:
        DJIMotorSetExpectedOnline(pitch_motor, 1);
        if (!gimbal_feedback_data.pitch_online)
        {
            DJIMotorStop(pitch_motor);
            break;
        }
        /* 从非激活态切入时以当前角度无缝接管, 防止上电突跳 */
        if (last_gimbal_mode != GIMBAL_ACTIVE)
        {
            pitch_target_deg = gimbal_feedback_data.pitch_angle_deg;
        }
        else
        {
            pitch_target_deg = gimbal_cmd_recv.pitch_ref_deg;
        }
        LIMIT_MIN_MAX(pitch_target_deg, PITCH_MIN_ANGLE_DEG, PITCH_MAX_ANGLE_DEG);
        DJIMotorEnable(pitch_motor);
        DJIMotorSetRef(pitch_motor, pitch_target_deg);
        break;

    default:
        DJIMotorStop(pitch_motor);
        break;
    }

    last_gimbal_mode = gimbal_cmd_recv.gimbal_mode;
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
