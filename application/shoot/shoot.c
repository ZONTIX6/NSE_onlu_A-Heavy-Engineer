/**
 * @file shoot.c
 * @brief RMUL 2027 重装可拆卸 42mm 发射应用
 *        - CAN1 可拆段 3x M3508 (ID 5=左摩擦轮, 6=右摩擦轮, 7=拨弹)
 *        - 与 Gimbal GM6020(ID 4) 共用 CAN1 0x1FF (Group 0) 唯一发送者, 不重复发包
 */

#include "shoot.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <string.h>

static DJIMotorInstance *friction_l, *friction_r, *loader;
static DJIMotorInstance *shoot_motors[3];

static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Shoot_Upload_Data_s shoot_feedback_data;

static float hibernate_time_ms = 0.0f;
static float dead_time_ms = 0.0f;
static loader_mode_e last_load_mode = LOAD_STOP;

static void StopShootMotors(void)
{
    hibernate_time_ms = dead_time_ms = 0.0f;
    DJIMotorOuterLoop(loader, SPEED_LOOP);
    for (uint8_t i = 0; i < 3; ++i)
    {
        DJIMotorStop(shoot_motors[i]);
    }
}

static void SetShootExpectedOnline(uint8_t expected)
{
    for (uint8_t i = 0; i < 3; ++i)
    {
        DJIMotorSetExpectedOnline(shoot_motors[i], expected);
    }
}

void ShootInit(void)
{
    memset(&shoot_cmd_recv, 0, sizeof(shoot_cmd_recv));
    memset(&shoot_feedback_data, 0, sizeof(shoot_feedback_data));
    last_load_mode = LOAD_STOP;

    /* 左右摩擦轮: CAN1 M3508 ID 5 / 6 */
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 8.0f,
                .Ki = 0.5f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 6000.0f,
                .MaxOut = 15000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };

    friction_config.can_init_config.tx_id = SHOOT_FRIC_L_CAN_ID;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = SHOOT_FRIC_R_CAN_ID;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    /* 42mm 拨弹电机: CAN1 M3508 ID 7 */
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = SHOOT_LOADER_CAN_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 200.0f,
                .MaxOut = 3600.0f,
            },
            .speed_PID = {
                .Kp = 6.0f,
                .Ki = 0.5f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 4000.0f,
                .MaxOut = 10000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };
    loader = DJIMotorInit(&loader_config);

    shoot_motors[0] = friction_l;
    shoot_motors[1] = friction_r;
    shoot_motors[2] = loader;

    StopShootMotors();
    SetShootExpectedOnline(0);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

void ShootTask(void)
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    if (shoot_cmd_recv.reset_session)
    {
        for (uint8_t i = 0; i < 3; ++i)
            DJIMotorResetSession(shoot_motors[i]);
        last_load_mode = LOAD_STOP;
    }

    uint8_t online_mask = 0;
    uint8_t absent_cnt = 0;
    for (uint8_t i = 0; i < 3; ++i)
    {
        if (DJIMotorIsOnline(shoot_motors[i], MOTOR_ONLINE_MAX_AGE_MS, MOTOR_ONLINE_MIN_FRAMES))
            online_mask |= (uint8_t)(1u << i);
        if (DJIMotorIsAbsent(shoot_motors[i], MOTOR_ABSENT_CONFIRM_MS))
            absent_cnt++;
    }

    // 失去连续性后先发布离线，待上层撤销运行命令再重建相对位置会话。
    if (loader->position_lost)
    {
        online_mask &= ~4u;
        if (shoot_cmd_recv.shoot_mode == SHOOT_STANDBY)
            DJIMotorResetSession(loader);
    }
    shoot_feedback_data.online_mask = online_mask;
    shoot_feedback_data.all_online = (online_mask == 0x07u) ? 1u : 0u;
    shoot_feedback_data.all_absent = (absent_cnt == 3u) ? 1u : 0u;
    shoot_feedback_data.shoot_ready = (shoot_cmd_recv.shoot_mode == SHOOT_ON && shoot_feedback_data.all_online) ? 1u : 0u;

    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        SetShootExpectedOnline(0);
        StopShootMotors();
        last_load_mode = LOAD_STOP;
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
        return;
    }

    if (shoot_cmd_recv.shoot_mode == SHOOT_STANDBY || !shoot_feedback_data.all_online)
    {
        /* F 支路上电先保持零输出, 等待三台 C620 各自连续新鲜反馈 */
        SetShootExpectedOnline(1);
        StopShootMotors();
        last_load_mode = LOAD_STOP;
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
        return;
    }

    /* SHOOT_ON 且三台电机全部新鲜在线 */
    SetShootExpectedOnline(1);
    DJIMotorEnable(friction_l);
    DJIMotorEnable(friction_r);
    DJIMotorEnable(loader);

    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        DJIMotorSetRef(friction_l, SHOOT_FRIC_TARGET_APS);
        DJIMotorSetRef(friction_r, SHOOT_FRIC_TARGET_APS);
    }
    else
    {
        DJIMotorSetRef(friction_l, 0.0f);
        DJIMotorSetRef(friction_r, 0.0f);
    }

    /* 摩擦轮未开启时禁止拨弹, 防止卡弹 */
    loader_mode_e eff_load_mode = (shoot_cmd_recv.friction_mode == FRICTION_ON ||
                                   shoot_cmd_recv.load_mode == LOAD_REVERSE)
                                      ? shoot_cmd_recv.load_mode
                                      : LOAD_STOP;

    float now_ms = DWT_GetTimeline_ms();
    if (now_ms >= (hibernate_time_ms + dead_time_ms))
    {
        switch (eff_load_mode)
        {
        case LOAD_STOP:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0.0f);
            break;

        case LOAD_1_BULLET:
            if (last_load_mode != LOAD_1_BULLET)
            {
                DJIMotorOuterLoop(loader, ANGLE_LOOP);
                DJIMotorSetRef(loader, loader->measure.total_angle + ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER);
                hibernate_time_ms = now_ms;
                dead_time_ms = 250.0f;
            }
            break;

        case LOAD_BURSTFIRE:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER);
            break;

        case LOAD_REVERSE:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, SHOOT_LOADER_REV_APS);
            break;

        default:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0.0f);
            break;
        }
    }

    last_load_mode = eff_load_mode;
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
