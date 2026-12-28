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

_Static_assert(sizeof(Gantry_Ctrl_Cmd_s) <= 255u, "Gantry_Ctrl_Cmd_s exceeds message_center uint8_t limit");
_Static_assert(sizeof(Gantry_Upload_Data_s) <= 255u, "Gantry_Upload_Data_s exceeds message_center uint8_t limit");

static DJIMotorInstance *gantry_xl, *gantry_xr, *gantry_zl, *gantry_zr;
static DJIMotorInstance *gantry_motors[4];

static Publisher_t *gantry_pub;
static Subscriber_t *gantry_sub;
static Gantry_Ctrl_Cmd_s gantry_cmd_recv;
static Gantry_Upload_Data_s gantry_feedback_data;

static uint8_t sync_fault_latched = 0;
static uint8_t reference_armed = 0;
static uint8_t pos_origin_valid = 0;
static float x_origin = 0.0f, z_origin = 0.0f;
static float x_pos_origin_deg = 0.0f, z_pos_origin_deg = 0.0f;
static float z_ff_left_current = 0.0f, z_ff_right_current = 0.0f;

static float SetXCompliance(float scale)
{
    if (!isfinite(scale) || scale <= 0.0f || scale > 1.0f)
        scale = 1.0f;
    if (scale < GANTRY_X_MIN_COMPLIANCE)
        scale = GANTRY_X_MIN_COMPLIANCE;

    float max_out = GANTRY_X_SPEED_MAX_OUT * scale;
    float int_lim = GANTRY_X_SPEED_INT_LIMIT * scale;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    gantry_xl->motor_controller.speed_PID.MaxOut = max_out;
    gantry_xr->motor_controller.speed_PID.MaxOut = max_out;
    gantry_xl->motor_controller.speed_PID.IntegralLimit = int_lim;
    gantry_xr->motor_controller.speed_PID.IntegralLimit = int_lim;
    __set_PRIMASK(mask);
    return scale;
}

static void SetZGravityFF(uint8_t enable, uint8_t loaded)
{
    float ff = 0.0f;
    if (enable)
    {
        ff = (loaded ? GANTRY_Z_FF_LOADED_CURRENT : GANTRY_Z_FF_EMPTY_CURRENT) * GANTRY_Z_FF_SIGN;
        LIMIT_MIN_MAX(ff, -GANTRY_Z_FF_MAX_CURRENT, GANTRY_Z_FF_MAX_CURRENT);
    }

    /* CURRENT_FEEDFORWARD 在 dji_motor.c 中叠加于 speed_PID 之后(不受 motor_reverse_flag 取反),
     * 因 ZR 为对称反装(MOTOR_DIRECTION_REVERSE), 两侧前馈必须互为相反数以同向托举 Z 轴。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    z_ff_left_current = ff;
    z_ff_right_current = -ff;
    __set_PRIMASK(mask);
}

static void StopAllGantry(void)
{
    SetZGravityFF(0u, 0u);
    SetXCompliance(1.0f);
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
    reference_armed = 0;
    pos_origin_valid = 0;
    x_origin = z_origin = 0.0f;
    x_pos_origin_deg = z_pos_origin_deg = 0.0f;
    z_ff_left_current = z_ff_right_current = 0.0f;

    /* X 轴双驱配置 (CAN1 ID 1=左X, 2=右X) */
    Motor_Init_Config_s x_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 1.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .IntegralLimit = GANTRY_X_SPEED_INT_LIMIT,
                .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = GANTRY_X_SPEED_MAX_OUT,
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

    /* Z 轴双驱配置 (CAN1 ID 3=左Z, 4=右Z, 带两档重力电流前馈) */
    Motor_Init_Config_s z_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 1.5f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .IntegralLimit = 2500.0f,
                .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = GANTRY_Z_SPEED_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };

    z_config.can_init_config.tx_id = GANTRY_ZL_CAN_ID;
    z_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    z_config.controller_param_init_config.current_feedforward_ptr = &z_ff_left_current;
    gantry_zl = DJIMotorInit(&z_config);

    z_config.can_init_config.tx_id = GANTRY_ZR_CAN_ID;
    z_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    z_config.controller_param_init_config.current_feedforward_ptr = &z_ff_right_current;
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
        pos_origin_valid = 0;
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

    /* 双侧对称反装下, 左正右负: 之和反映偏斜, 之差一半反映同向平均位移/转速 */
    float x_skew = gantry_xl->measure.total_angle + gantry_xr->measure.total_angle;
    float z_skew = gantry_zl->measure.total_angle + gantry_zr->measure.total_angle;
    float x_avg_deg = 0.5f * (gantry_xl->measure.total_angle - gantry_xr->measure.total_angle);
    float z_avg_deg = 0.5f * (gantry_zl->measure.total_angle - gantry_zr->measure.total_angle);
    float x_avg_aps = 0.5f * (gantry_xl->measure.speed_aps - gantry_xr->measure.speed_aps);
    float z_avg_aps = 0.5f * (gantry_zl->measure.speed_aps - gantry_zr->measure.speed_aps);

    if (lost || online_mask != 0x0Fu || gantry_cmd_recv.gantry_mode == GANTRY_POWER_OFF)
    {
        pos_origin_valid = 0;
    }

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
    else if (reference_armed && stationary &&
             gantry_cmd_recv.gantry_mode != GANTRY_MANUAL &&
             gantry_cmd_recv.gantry_mode != GANTRY_AUTO_POS)
    {
        x_origin = x_skew;
        z_origin = z_skew;
        x_pos_origin_deg = x_avg_deg;
        z_pos_origin_deg = z_avg_deg;
        pos_origin_valid = 1u;
        reference_armed = 0;
        gantry_feedback_data.referenced = 1;
        sync_fault_latched = 0;
    }

    /* 四电机首次连续上线时建立相对观测零点(物理回零完成时会被绝对基准覆盖) */
    if (!pos_origin_valid && !lost && online_mask == 0x0Fu &&
        gantry_cmd_recv.gantry_mode != GANTRY_POWER_OFF)
    {
        x_pos_origin_deg = x_avg_deg;
        z_pos_origin_deg = z_avg_deg;
        pos_origin_valid = 1u;
    }

    x_skew -= x_origin;
    z_skew -= z_origin;
    gantry_feedback_data.x_skew_deg = x_skew;
    gantry_feedback_data.z_skew_deg = z_skew;
    gantry_feedback_data.x_pos_mm = pos_origin_valid ? ((x_avg_deg - x_pos_origin_deg) / GANTRY_X_DEG_PER_MM) : 0.0f;
    gantry_feedback_data.z_pos_mm = pos_origin_valid ? ((z_avg_deg - z_pos_origin_deg) / GANTRY_Z_DEG_PER_MM) : 0.0f;
    gantry_feedback_data.x_vel_aps = x_avg_aps;
    gantry_feedback_data.z_vel_aps = z_avg_aps;

#if HEAVY_ENABLE_GANTRY_SYNC
    if (gantry_feedback_data.referenced &&
        (gantry_cmd_recv.gantry_mode == GANTRY_HOLD ||
         gantry_cmd_recv.gantry_mode == GANTRY_MANUAL ||
         gantry_cmd_recv.gantry_mode == GANTRY_AUTO_POS))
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

    float x_ref = 0.0f;
    float z_ref = 0.0f;

    if (gantry_cmd_recv.gantry_mode == GANTRY_AUTO_POS)
    {
        if (!gantry_feedback_data.all_online || !pos_origin_valid ||
            (HEAVY_AUTO_MOUNT_REQUIRE_REF && !gantry_feedback_data.referenced))
        {
            StopAllGantry();
            PubPushMessage(gantry_pub, (void *)&gantry_feedback_data);
            return;
        }

        float x_target = gantry_cmd_recv.x_target_mm;
        float z_target = gantry_cmd_recv.z_target_mm;
        if (!isfinite(x_target))
            x_target = gantry_feedback_data.x_pos_mm;
        if (!isfinite(z_target))
            z_target = gantry_feedback_data.z_pos_mm;
        LIMIT_MIN_MAX(x_target, GANTRY_X_MIN_MM, GANTRY_X_MAX_MM);
        LIMIT_MIN_MAX(z_target, GANTRY_Z_MIN_MM, GANTRY_Z_MAX_MM);

        /* S5 核心: X 轴按阶段动态柔顺限流, Z 轴全程满刚度并叠加空载/满载两档重力前馈 */
        float comp_scale = SetXCompliance(gantry_cmd_recv.x_compliance_scale);
        SetZGravityFF(1u, gantry_cmd_recv.z_load_state);

        float x_kp_eff = GANTRY_X_POS_KP * (0.35f + 0.65f * comp_scale);
        x_ref = (x_target - gantry_feedback_data.x_pos_mm) * x_kp_eff * GANTRY_X_DEG_PER_MM;
        z_ref = (z_target - gantry_feedback_data.z_pos_mm) * GANTRY_Z_POS_KP * GANTRY_Z_DEG_PER_MM;
        LIMIT_MIN_MAX(x_ref, -GANTRY_AUTO_X_MAX_APS, GANTRY_AUTO_X_MAX_APS);
        LIMIT_MIN_MAX(z_ref, -GANTRY_AUTO_Z_MAX_APS, GANTRY_AUTO_Z_MAX_APS);
    }
    else
    {
        SetXCompliance(1.0f);
        SetZGravityFF(gantry_cmd_recv.z_ff_enable, gantry_cmd_recv.z_load_state);
        x_ref = (gantry_cmd_recv.gantry_mode == GANTRY_MANUAL) ? gantry_cmd_recv.x_vel_aps : 0.0f;
        z_ref = (gantry_cmd_recv.gantry_mode == GANTRY_MANUAL) ? gantry_cmd_recv.z_vel_aps : 0.0f;
        LIMIT_MIN_MAX(x_ref, -GANTRY_X_MAX_APS, GANTRY_X_MAX_APS);
        LIMIT_MIN_MAX(z_ref, -GANTRY_Z_MAX_APS, GANTRY_Z_MAX_APS);
    }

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
        SetZGravityFF(0u, 0u);
        DJIMotorStop(gantry_zl);
        DJIMotorStop(gantry_zr);
    }

    PubPushMessage(gantry_pub, (void *)&gantry_feedback_data);
}
