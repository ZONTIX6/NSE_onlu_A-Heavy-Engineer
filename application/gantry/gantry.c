/**
 * @file gantry.c
 * @brief RMUL 2027 重装龙门架应用
 *        - CAN1 固定段 4x M3508: 1=左X, 2=右X, 3=左Z, 4=右Z, 共用 TX 0x200 (Group 1), RX 0x201~0x204
 *        - 同轴双驱任一侧失联时自动双侧联停, 禁止单侧独走
 *        - 下电阶段 (GANTRY_POWER_OFF) 关闭预期在线报警并由 CMD 撤销 Group 1 发送许可
 *        - 双侧同步纠偏由 HEAVY_ENABLE_GANTRY_SYNC 控制, 标定方向与回零基准前默认关闭
 */

#include "gantry.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "message_center.h"
#include <math.h>
#include <string.h>

static DJIMotorInstance *gantry_xl, *gantry_xr, *gantry_zl, *gantry_zr;
static DJIMotorInstance *gantry_motors[4];

static Publisher_t *gantry_pub;
static Subscriber_t *gantry_sub;
static Gantry_Ctrl_Cmd_s gantry_cmd_recv;
static Gantry_Upload_Data_s gantry_feedback_data;

static uint8_t sync_fault_latched = 0;
static uint8_t reference_armed;
static float x_origin, z_origin;

static void StopAllGantry(void)
{
    for (uint8_t i = 0; i < 4; ++i)
    {
        DJIMotorStop(gantry_motors[i]);
    }
}

static void SetGantryExpectedOnline(uint8_t expected)
{
    for (uint8_t i = 0; i < 4; ++i)
    {
        DJIMotorSetExpectedOnline(gantry_motors[i], expected);
    }
}

void GantryInit(void)
{
    memset(&gantry_cmd_recv, 0, sizeof(gantry_cmd_recv));
    memset(&gantry_feedback_data, 0, sizeof(gantry_feedback_data));
    sync_fault_latched = 0;

    /* X 轴双驱配置 (CAN1 ID 1=左X, 2=右X) */
    Motor_Init_Config_s x_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 1.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .IntegralLimit = 2000.0f,
                .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 10000.0f,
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

    x_config.can_init_config.tx_id = GANTRY_XL_CAN_ID;
    x_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    gantry_xl = DJIMotorInit(&x_config);

    x_config.can_init_config.tx_id = GANTRY_XR_CAN_ID;
    x_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    gantry_xr = DJIMotorInit(&x_config);

    /* Z 轴双驱配置 (CAN1 ID 3=左Z, 4=右Z) */
    Motor_Init_Config_s z_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 1.5f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .IntegralLimit = 2500.0f,
                .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 10000.0f,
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

    z_config.can_init_config.tx_id = GANTRY_ZL_CAN_ID;
    z_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    gantry_zl = DJIMotorInit(&z_config);

    z_config.can_init_config.tx_id = GANTRY_ZR_CAN_ID;
    z_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    gantry_zr = DJIMotorInit(&z_config);

    gantry_motors[0] = gantry_xl;
    gantry_motors[1] = gantry_xr;
    gantry_motors[2] = gantry_zl;
    gantry_motors[3] = gantry_zr;

    StopAllGantry();
    SetGantryExpectedOnline(0);

    gantry_sub = SubRegister("gantry_cmd", sizeof(Gantry_Ctrl_Cmd_s));
    gantry_pub = PubRegister("gantry_feed", sizeof(Gantry_Upload_Data_s));
}

void GantryTask(void)
{
    SubGetMessage(gantry_sub, &gantry_cmd_recv);

    if (gantry_cmd_recv.reset_session)
    {
        for (uint8_t i = 0; i < 4; ++i)
            DJIMotorResetSession(gantry_motors[i]);
        sync_fault_latched = 0;
        reference_armed = gantry_feedback_data.referenced = 0;
    }

    uint8_t online_mask = 0;
    uint8_t lost = 0;
    uint8_t stationary = 1;
    uint8_t absent_cnt = 0;
    for (uint8_t i = 0; i < 4; ++i)
    {
        lost |= gantry_motors[i]->position_lost;
        if (fabsf(gantry_motors[i]->measure.speed_aps) > GANTRY_REFERENCE_MAX_APS)
            stationary = 0;
        if (DJIMotorIsOnline(gantry_motors[i], MOTOR_ONLINE_MAX_AGE_MS, MOTOR_ONLINE_MIN_FRAMES))
            online_mask |= (uint8_t)(1u << i);
        if (DJIMotorIsAbsent(gantry_motors[i], MOTOR_ABSENT_CONFIRM_MS))
            absent_cnt++;
    }

    /* 双侧对称反装下, 左正右负, 同向位移之和反映偏斜 */
    float x_skew = gantry_xl->measure.total_angle + gantry_xr->measure.total_angle;
    float z_skew = gantry_zl->measure.total_angle + gantry_zr->measure.total_angle;

    gantry_feedback_data.online_mask = online_mask;
    gantry_feedback_data.all_online = (online_mask == 0x0Fu) ? 1u : 0u;
    gantry_feedback_data.all_absent = (absent_cnt == 4u) ? 1u : 0u;
    // 不从断流前角度推断位置。回零信号需在新会话中先低后高，静止时成对取基准。
    if (!gantry_cmd_recv.reference_valid || lost || online_mask != 0x0fu ||
        gantry_cmd_recv.gantry_mode == GANTRY_POWER_OFF)
    {
        gantry_feedback_data.referenced = 0;
        reference_armed = !gantry_cmd_recv.reference_valid && online_mask == 0x0fu &&
                          gantry_cmd_recv.gantry_mode != GANTRY_POWER_OFF;
        if (lost && reference_armed)
        {
            for (uint8_t i = 0; i < 4; ++i)
                gantry_motors[i]->position_lost = 0;
        }
    }
    else if (reference_armed && stationary && gantry_cmd_recv.gantry_mode != GANTRY_MANUAL)
    {
        x_origin = x_skew;
        z_origin = z_skew;
        reference_armed = 0;
        gantry_feedback_data.referenced = 1;
        sync_fault_latched = 0;
    }
    x_skew -= x_origin;
    z_skew -= z_origin;
    gantry_feedback_data.x_skew_deg = x_skew;
    gantry_feedback_data.z_skew_deg = z_skew;

#if HEAVY_ENABLE_GANTRY_SYNC
    if (gantry_feedback_data.referenced &&
        (gantry_cmd_recv.gantry_mode == GANTRY_HOLD || gantry_cmd_recv.gantry_mode == GANTRY_MANUAL))
    {
        if (fabsf(x_skew) > GANTRY_X_MAX_SKEW_DEG || fabsf(z_skew) > GANTRY_Z_MAX_SKEW_DEG)
            sync_fault_latched = 1;
    }
#endif
    gantry_feedback_data.sync_fault = sync_fault_latched;

    if (gantry_cmd_recv.gantry_mode == GANTRY_POWER_OFF)
    {
        SetGantryExpectedOnline(0);
        StopAllGantry();
        sync_fault_latched = 0;
        PubPushMessage(gantry_pub, (void *)&gantry_feedback_data);
        return;
    }

    SetGantryExpectedOnline(1);

    if (gantry_cmd_recv.gantry_mode == GANTRY_ZERO_FORCE || sync_fault_latched ||
        (HEAVY_ENABLE_GANTRY_SYNC && !gantry_feedback_data.referenced))
    {
        StopAllGantry();
        PubPushMessage(gantry_pub, (void *)&gantry_feedback_data);
        return;
    }

    float x_ref = (gantry_cmd_recv.gantry_mode == GANTRY_MANUAL) ? gantry_cmd_recv.x_vel_aps : 0.0f;
    float z_ref = (gantry_cmd_recv.gantry_mode == GANTRY_MANUAL) ? gantry_cmd_recv.z_vel_aps : 0.0f;
    LIMIT_MIN_MAX(x_ref, -GANTRY_X_MAX_APS, GANTRY_X_MAX_APS);
    LIMIT_MIN_MAX(z_ref, -GANTRY_Z_MAX_APS, GANTRY_Z_MAX_APS);

    /* X 轴双驱联停保护: 任一侧不在线则两侧同时停机 */
    if ((online_mask & 0x03u) == 0x03u)
    {
        DJIMotorEnable(gantry_xl);
        DJIMotorEnable(gantry_xr);
        DJIMotorSetRef(gantry_xl, x_ref);
        DJIMotorSetRef(gantry_xr, x_ref);
    }
    else
    {
        DJIMotorStop(gantry_xl);
        DJIMotorStop(gantry_xr);
    }

    /* Z 轴双驱联停保护: 任一侧不在线则两侧同时停机 */
    if ((online_mask & 0x0Cu) == 0x0Cu)
    {
        DJIMotorEnable(gantry_zl);
        DJIMotorEnable(gantry_zr);
        DJIMotorSetRef(gantry_zl, z_ref);
        DJIMotorSetRef(gantry_zr, z_ref);
    }
    else
    {
        DJIMotorStop(gantry_zl);
        DJIMotorStop(gantry_zr);
    }

    PubPushMessage(gantry_pub, (void *)&gantry_feedback_data);
}
