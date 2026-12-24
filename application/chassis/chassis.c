/**
 * @file chassis.c
 * @brief RMUL 2027 重装底盘应用 (单 A 板, CAN2 同总线四轮 M3508: 1=LF, 2=LB, 3=RB, 4=RF)
 *        特性:
 *        - 唯一发送者 DJI_GROUP_CAN2_200 (0x200), 统一读取四轮反馈、麦轮解算与 50W 限功率
 *        - 四轮联停: 任一轮失联或 CAN2 Bus-Off 立刻全停并锁存, 四轮恢复且回安全态后解锁
 */

#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "message_center.h"
#include "general_def.h"
#include "bsp_can.h"
#include "arm_math.h"
#include <math.h>
#include <string.h>

#if HEAVY_ENABLE_REFEREE
#include "rm_referee.h"
#endif

#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)
#define MECANUM_L ((HALF_TRACK_WIDTH + HALF_WHEEL_BASE) * DEGREE_2_RAD)

#ifdef CHASSIS_BOARD
#include "can_comm.h"
static CANCommInstance *chassis_can_comm;
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
#endif
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
static Chassis_Upload_Data_s chassis_feedback_data;

#if HEAVY_ENABLE_REFEREE
static referee_info_t *referee_data;
#endif

/* 轮位与 CAN2 ID 严格对齐方案: 1=LF, 2=LB, 3=RB, 4=RF */
static DJIMotorInstance *motor_lf, *motor_lb, *motor_rb, *motor_rf;
static DJIMotorInstance *wheel_motors[4];

static float chassis_vx, chassis_vy;
static float vt_lf, vt_lb, vt_rb, vt_rf;
static uint8_t chassis_fault_latched = 0;

static void StopAllWheels(void)
{
    for (uint8_t i = 0; i < 4; ++i)
    {
        DJIMotorStop(wheel_motors[i]);
    }
}

static void EnableAllWheels(void)
{
    for (uint8_t i = 0; i < 4; ++i)
    {
        DJIMotorEnable(wheel_motors[i]);
    }
}

void ChassisInit(void)
{
    memset(&chassis_cmd_recv, 0, sizeof(chassis_cmd_recv));
    memset(&chassis_feedback_data, 0, sizeof(chassis_feedback_data));
    chassis_fault_latched = 0;

    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 4.5f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .IntegralLimit = 3000.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000.0f,
                .Output_LPF_RC = 0.3f,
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

    chassis_motor_config.can_init_config.tx_id = CHASSIS_LF_CAN_ID;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_LB_CAN_ID;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_RB_CAN_ID;
    motor_rb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = CHASSIS_RF_CAN_ID;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    wheel_motors[0] = motor_lf;
    wheel_motors[1] = motor_lb;
    wheel_motors[2] = motor_rb;
    wheel_motors[3] = motor_rf;

    for (uint8_t i = 0; i < 4; ++i)
    {
        DJIMotorStop(wheel_motors[i]);
        DJIMotorSetExpectedOnline(wheel_motors[i], 1);
    }

    /* CAN2 底盘四轮在所有阶段始终在线并拥有发送许可 */
    DJIMotorSetGroupTxPermit(DJI_GROUP_CAN2_200, 1);

#if HEAVY_ENABLE_POWER_LIMIT
    DJIMotorSetGroupPowerLimit(DJI_GROUP_CAN2_200, CHASSIS_POWER_LIMIT_DEFAULT);
#else
    DJIMotorSetGroupPowerLimit(DJI_GROUP_CAN2_200, 0.0f);
#endif

#if HEAVY_ENABLE_REFEREE
    referee_data = RefereeInit(&huart6);
#endif

#ifdef CHASSIS_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = BOARD_LINK_CHASSIS_CAN,
            .tx_id = BOARD_CAN_COMM_CHASSIS_TX_ID,
            .rx_id = BOARD_CAN_COMM_GIMBAL_TX_ID,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
        .daemon_count = 10,
    };
    chassis_can_comm = CANCommInit(&comm_conf);
#endif

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

/**
 * @brief 麦克纳姆轮正运动学解算与同比例轮速限幅
 *        坐标系: +vx 前进, +vy 左移, +wz 逆时针; 四轮外装 MOTOR_DIRECTION_NORMAL
 *        标准 O-top/X-着地麦轮排布; 若实车辊子反向安装, 将 vy 项符号取反
 */
static void MecanumCalculate(float vx, float vy, float wz)
{
    vt_lf = -vx + vy + wz * MECANUM_L;
    vt_rf = vx + vy + wz * MECANUM_L;
    vt_lb = -vx - vy + wz * MECANUM_L;
    vt_rb = vx - vy + wz * MECANUM_L;

    float peak = fmaxf(fmaxf(fabsf(vt_lf), fabsf(vt_lb)), fmaxf(fabsf(vt_rb), fabsf(vt_rf)));
    if (peak > CHASSIS_MAX_WHEEL_APS && peak > 1e-3f)
    {
        float scale = CHASSIS_MAX_WHEEL_APS / peak;
        vt_lf *= scale;
        vt_lb *= scale;
        vt_rb *= scale;
        vt_rf *= scale;
    }
}

static void UpdateChassisHealthAndReferee(void)
{
    const CAN_Bus_Status_s *can2_st = CANGetBusStatus(&hcan2);
    uint8_t mask = 0;
    uint8_t stationary = 1;

    for (uint8_t i = 0; i < 4; ++i)
    {
        if (DJIMotorIsOnline(wheel_motors[i], MOTOR_ONLINE_MAX_AGE_MS, MOTOR_ONLINE_MIN_FRAMES))
            mask |= (uint8_t)(1u << i);
        if (fabsf(wheel_motors[i]->measure.speed_aps) > CHASSIS_STATIONARY_APS)
            stationary = 0;
    }

    chassis_feedback_data.wheel_online_mask = mask;
    chassis_feedback_data.all_wheels_online = (mask == 0x0Fu) ? 1u : 0u;
    chassis_feedback_data.can2_bus_off = can2_st->bus_off;
    chassis_feedback_data.is_stationary = (chassis_feedback_data.all_wheels_online && stationary) ? 1u : 0u;

    float power_limit = CHASSIS_POWER_LIMIT_DEFAULT;
#if HEAVY_ENABLE_REFEREE
    ext_game_robot_state_t state;
    if (referee_data && RefereeReadRobotState(&state))
    {
        chassis_feedback_data.referee_online = 1;
        chassis_feedback_data.power_mgmt_gimbal_out = state.power_management_gimbal_output;
        chassis_feedback_data.power_mgmt_chassis_out = state.power_management_chassis_output;
        chassis_feedback_data.power_mgmt_shooter_out = state.power_management_shooter_output;
        if (state.chassis_power_limit > 0u)
            power_limit = fminf(power_limit, (float)state.chassis_power_limit);
    }
    else
    {
        chassis_feedback_data.referee_online = 0;
        chassis_feedback_data.power_mgmt_gimbal_out = 0;
        chassis_feedback_data.power_mgmt_chassis_out = 0;
        chassis_feedback_data.power_mgmt_shooter_out = 0;
    }
#else
    chassis_feedback_data.referee_online = 0;
    chassis_feedback_data.power_mgmt_gimbal_out = 0;
    chassis_feedback_data.power_mgmt_chassis_out = 0;
    chassis_feedback_data.power_mgmt_shooter_out = 0;
#endif

    chassis_feedback_data.chassis_power_limit = power_limit;
#if HEAVY_ENABLE_POWER_LIMIT
    DJIMotorSetGroupPowerLimit(DJI_GROUP_CAN2_200, power_limit);
#endif
}

void ChassisTask(void)
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    const CAN_Bus_Status_s *link = CANGetBusStatus(BOARD_LINK_CHASSIS_CAN);
    if (link->bus_off || link->error_passive ||
        !CANCommRead(chassis_can_comm, &chassis_cmd_recv, BOARD_LINK_MAX_AGE_MS))
    {
        memset(&chassis_cmd_recv, 0, sizeof(chassis_cmd_recv));
        chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_fault_latched = 1;
        if (link->bus_off)
            CANBusRecover(BOARD_LINK_CHASSIS_CAN);
    }
#endif
    UpdateChassisHealthAndReferee();

    /* CAN2 Bus-Off 时尝试受控恢复并保持故障锁存 */
    if (chassis_feedback_data.can2_bus_off)
    {
        chassis_fault_latched = 1;
        CANBusRecover(&hcan2);
    }

    /* 四轮联停: 主动驱动/驻车期间任一轮反馈超时立即锁存故障并全停 */
    if (chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE && !chassis_feedback_data.all_wheels_online)
    {
        chassis_fault_latched = 1;
    }

    /* 恢复解锁条件: 四轮全部新鲜在线 + CAN2 健康 + CMD 显式清故障且处于 ZERO_FORCE */
    if (chassis_fault_latched &&
        chassis_feedback_data.all_wheels_online &&
        !chassis_feedback_data.can2_bus_off &&
        chassis_cmd_recv.clear_fault_req && chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        chassis_fault_latched = 0;
    }

#if HEAVY_ENABLE_REFEREE
    if (!chassis_feedback_data.referee_online || !chassis_feedback_data.power_mgmt_chassis_out)
        chassis_fault_latched = 1;
#endif
    chassis_feedback_data.fault_latched = chassis_fault_latched;

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE || chassis_fault_latched)
    {
        StopAllWheels();
        DJIMotorSetRef(motor_lf, 0.0f);
        DJIMotorSetRef(motor_lb, 0.0f);
        DJIMotorSetRef(motor_rb, 0.0f);
        DJIMotorSetRef(motor_rf, 0.0f);
    }
    else if (chassis_cmd_recv.chassis_mode == CHASSIS_STOP_HOLD)
    {
        EnableAllWheels();
        DJIMotorSetRef(motor_lf, 0.0f);
        DJIMotorSetRef(motor_lb, 0.0f);
        DJIMotorSetRef(motor_rb, 0.0f);
        DJIMotorSetRef(motor_rf, 0.0f);
    }
    else
    {
        EnableAllWheels();
        float scale = (chassis_cmd_recv.chassis_mode == CHASSIS_FINE_ALIGN) ? CHASSIS_FINE_ALIGN_SCALE : 1.0f;
        float cmd_vx = chassis_cmd_recv.vx * scale;
        float cmd_vy = chassis_cmd_recv.vy * scale;
        float cmd_wz = chassis_cmd_recv.wz * scale;

        float theta = CHASSIS_CMD_DIR_TRIM_DEG * DEGREE_2_RAD;
        float cos_theta = arm_cos_f32(theta);
        float sin_theta = arm_sin_f32(theta);
        chassis_vx = cmd_vx * cos_theta - cmd_vy * sin_theta;
        chassis_vy = cmd_vx * sin_theta + cmd_vy * cos_theta;

        MecanumCalculate(chassis_vx, chassis_vy, cmd_wz);

        DJIMotorSetRef(motor_lf, vt_lf);
        DJIMotorSetRef(motor_lb, vt_lb);
        DJIMotorSetRef(motor_rb, vt_rb);
        DJIMotorSetRef(motor_rf, vt_rf);
    }

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chassis_can_comm, (uint8_t *)&chassis_feedback_data);
#endif
}
