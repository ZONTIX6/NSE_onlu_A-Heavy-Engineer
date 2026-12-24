#include "dji_motor.h"
#include "general_def.h"
#include "robot_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#define DJI_TX_TIMEOUT_US 200u
#define DJI_M3508_MAX_CMD 16384.0f
#define DJI_GM6020_MAX_CMD 30000.0f

/* M3508 四轮底盘统一功率模型参数 (P = k1*I^2 + k2*w^2 + k3*w*I + c) */
#define DJI_POWER_TORQUE_COEF 0.0003662109375f           // (20/16384)*0.3
#define DJI_POWER_MECH_COEF (187.0f / 3591.0f / 9.55f)   // 减速比与rpm->rad/s折算
#define DJI_POWER_K1 1.23e-7f
#define DJI_POWER_K2 1.453e-7f
#define DJI_POWER_CONST 4.081f

static uint8_t idx = 0;
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL};

/**
 * @brief 6个分组发送对象 (唯一发送者, 避免重复发送)
 *        can1: [0]:0x1FF (可拆云台), [1]:0x200 (龙门架), [2]:0x2FF
 *        can2: [3]:0x1FF,           [4]:0x200 (底盘四轮), [5]:0x2FF
 */
static CANInstance sender_assignment[DJI_GROUP_CNT] = {
    [DJI_GROUP_CAN1_1FF] = {.can_handle = &hcan1, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [DJI_GROUP_CAN1_200] = {.can_handle = &hcan1, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [DJI_GROUP_CAN1_2FF] = {.can_handle = &hcan1, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [DJI_GROUP_CAN2_1FF] = {.can_handle = &hcan2, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [DJI_GROUP_CAN2_200] = {.can_handle = &hcan2, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [DJI_GROUP_CAN2_2FF] = {.can_handle = &hcan2, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
};

/* 静态注册标记 vs 分阶段运行发送许可 */
static uint8_t sender_registered_flag[DJI_GROUP_CNT] = {0};
static uint8_t sender_tx_permit[DJI_GROUP_CNT] = {0};
static float group_power_limit_w[DJI_GROUP_CNT] = {0};

static float MotorMaxCmd(Motor_Type_e type)
{
    if (type == GM6020)
        return DJI_GM6020_MAX_CMD;
    return DJI_M3508_MAX_CMD;
}

static void MotorSenderGrouping(DJIMotorInstance *motor, CAN_Init_Config_s *config)
{
    uint8_t motor_id = config->tx_id - 1;
    uint8_t motor_send_num;
    uint8_t motor_grouping;

    switch (motor->motor_type)
    {
    case M2006:
    case M3508:
        if (motor_id < 4)
        {
            motor_send_num = motor_id;
            motor_grouping = (config->can_handle == &hcan1) ? DJI_GROUP_CAN1_200 : DJI_GROUP_CAN2_200;
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = (config->can_handle == &hcan1) ? DJI_GROUP_CAN1_1FF : DJI_GROUP_CAN2_1FF;
        }
        config->rx_id = 0x200u + motor_id + 1u;
        break;

    case GM6020:
        if (motor_id < 4)
        {
            motor_send_num = motor_id;
            motor_grouping = (config->can_handle == &hcan1) ? DJI_GROUP_CAN1_1FF : DJI_GROUP_CAN2_1FF;
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = (config->can_handle == &hcan1) ? DJI_GROUP_CAN1_2FF : DJI_GROUP_CAN2_2FF;
        }
        config->rx_id = 0x204u + motor_id + 1u;
        break;

    default:
        LOGERROR("[dji_motor] unsupported motor type %d", (int)motor->motor_type);
        while (1)
            ;
    }

    sender_registered_flag[motor_grouping] = 1;
    motor->message_num = motor_send_num;
    motor->sender_group = motor_grouping;

    for (size_t i = 0; i < idx; ++i)
    {
        if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle &&
            dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
        {
            uint16_t can_bus = (config->can_handle == &hcan1) ? 1 : 2;
            LOGERROR("[dji_motor] ID crash: bus [%u], rx_id [0x%lx]", can_bus, config->rx_id);
            while (1)
                ;
        }
    }
}

static void DecodeDJIMotor(CANInstance *_instance)
{
    DJIMotorInstance *motor = (DJIMotorInstance *)_instance->id;
    motor->last_activity_ms = _instance->last_rx_ms;
    uint8_t *rxbuff = _instance->rx_buff;
    DJI_Motor_Measure_s *measure = &motor->measure;
    uint8_t invalid = _instance->rx_len != 8u || rxbuff[0] >= 0x20u;
    if (invalid || _instance->last_rx_ms - motor->last_rx_ms > MOTOR_ONLINE_MAX_AGE_MS)
    {
        if (measure->first_frame_flag)
            motor->position_lost = 1;
        measure->first_frame_flag = 0;
        measure->total_round = 0;
        measure->total_angle = measure->speed_aps = 0.0f;
        measure->real_current = 0;
        motor->session_rx_cnt = 0;
        if (invalid)
            return;
    }
    uint16_t raw_ecd = (uint16_t)(((uint16_t)rxbuff[0] << 8) | rxbuff[1]);
    DaemonReload(motor->daemon);
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);
    motor->last_rx_ms = _instance->last_rx_ms;
    if (motor->session_rx_cnt < UINT32_MAX)
        ++motor->session_rx_cnt;

    if (!measure->first_frame_flag)
    {
        measure->last_ecd = raw_ecd;
        measure->ecd = raw_ecd;
        measure->total_round = 0;
        measure->first_frame_flag = 1;
    }
    else
    {
        measure->last_ecd = measure->ecd;
        measure->ecd = raw_ecd;
        if ((int32_t)measure->ecd - (int32_t)measure->last_ecd > 4096)
            measure->total_round--;
        else if ((int32_t)measure->ecd - (int32_t)measure->last_ecd < -4096)
            measure->total_round++;
    }

    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF * (float)((int16_t)((rxbuff[2] << 8) | rxbuff[3]));
    measure->real_current = (int16_t)((1.0f - CURRENT_SMOOTH_COEF) * (float)measure->real_current +
                                      CURRENT_SMOOTH_COEF * (float)((int16_t)((rxbuff[4] << 8) | rxbuff[5])));
    measure->temperature = rxbuff[6];
    measure->total_angle = (float)measure->total_round * 360.0f + measure->angle_single_round;
}

static void DJIMotorLostCallback(void *motor_ptr)
{
    DJIMotorInstance *motor = (DJIMotorInstance *)motor_ptr;
    if (!motor->expected_online)
        return;
    uint16_t can_bus = (motor->motor_can_instance->can_handle == &hcan1) ? 1 : 2;
    LOGWARNING("[dji_motor] Motor lost, can bus [%u], rx_id [0x%lx]", can_bus, motor->motor_can_instance->rx_id);
}

DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    if (idx >= DJI_MOTOR_CNT)
    {
        LOGERROR("[dji_motor] instance count overflow");
        while (1)
            ;
    }

    DJIMotorInstance *instance = (DJIMotorInstance *)malloc(sizeof(DJIMotorInstance));
    memset(instance, 0, sizeof(DJIMotorInstance));

    instance->last_activity_ms = HAL_GetTick();
    instance->motor_type = config->motor_type;
    instance->motor_settings = config->controller_setting_init_config;

    PIDInit(&instance->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&instance->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&instance->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    instance->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    instance->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    instance->motor_controller.current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    instance->motor_controller.speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;

    MotorSenderGrouping(instance, &config->can_init_config);

    config->can_init_config.can_module_callback = DecodeDJIMotor;
    config->can_init_config.id = instance;
    instance->motor_can_instance = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s daemon_config = {
        .callback = DJIMotorLostCallback,
        .owner_id = instance,
        .reload_count = 3, // 30ms未收到数据判离线
    };
    instance->daemon = DaemonRegister(&daemon_config);

    /* 默认安全停止, 由各应用与分阶段调度器显式使能 */
    instance->stop_flag = MOTOR_STOP;
    instance->expected_online = 0;

    dji_motor_instance[idx++] = instance;
    return instance;
}

void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type)
{
    if (motor == NULL)
        return;
    if (loop == ANGLE_LOOP)
        motor->motor_settings.angle_feedback_source = type;
    else if (loop == SPEED_LOOP)
        motor->motor_settings.speed_feedback_source = type;
    else
        LOGERROR("[dji_motor] loop type error");
}

void DJIMotorStop(DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;
    if (motor->stop_flag != MOTOR_STOP)
    {
        motor->stop_flag = MOTOR_STOP;
        motor->motor_controller.pid_ref = 0.0f;
        PIDReset(&motor->motor_controller.angle_PID);
        PIDReset(&motor->motor_controller.speed_PID);
        PIDReset(&motor->motor_controller.current_PID);
    }
}

void DJIMotorEnable(DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;
    if (motor->stop_flag == MOTOR_STOP)
    {
        PIDReset(&motor->motor_controller.angle_PID);
        PIDReset(&motor->motor_controller.speed_PID);
        PIDReset(&motor->motor_controller.current_PID);
        motor->stop_flag = MOTOR_ENALBED;
    }
}

void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop)
{
    if (motor == NULL)
        return;
    motor->motor_settings.outer_loop_type = outer_loop;
}

void DJIMotorSetRef(DJIMotorInstance *motor, float ref)
{
    if (motor == NULL)
        return;
    motor->motor_controller.pid_ref = ref;
}

void DJIMotorSetGroupTxPermit(DJI_Sender_Group_e group, uint8_t permit)
{
    if (group >= DJI_GROUP_CNT)
        return;
    sender_tx_permit[group] = permit ? 1u : 0u;
    if (!sender_tx_permit[group])
    {
        memset(sender_assignment[group].tx_buff, 0, sizeof(sender_assignment[group].tx_buff));
    }
}

uint8_t DJIMotorGetGroupTxPermit(DJI_Sender_Group_e group)
{
    if (group >= DJI_GROUP_CNT)
        return 0;
    return sender_tx_permit[group];
}

void DJIMotorSetExpectedOnline(DJIMotorInstance *motor, uint8_t expected)
{
    if (motor == NULL)
        return;
    motor->expected_online = expected ? 1u : 0u;
}

void DJIMotorResetSession(DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_STOP;
    motor->motor_controller.pid_ref = 0.0f;
    PIDReset(&motor->motor_controller.angle_PID);
    PIDReset(&motor->motor_controller.speed_PID);
    PIDReset(&motor->motor_controller.current_PID);

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    motor->position_lost = 0;
    motor->measure.first_frame_flag = 0;
    motor->measure.total_round = 0;
    motor->measure.total_angle = 0.0f;
    motor->measure.speed_aps = 0.0f;
    motor->measure.real_current = 0;
    motor->session_rx_cnt = 0;
    motor->last_rx_ms = 0;
    motor->last_activity_ms = HAL_GetTick();
    __set_PRIMASK(mask);
}

uint8_t DJIMotorIsOnline(DJIMotorInstance *motor, uint32_t max_age_ms, uint32_t min_valid_cnt)
{
    if (motor == NULL)
        return 0;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t rx_cnt = motor->session_rx_cnt;
    uint32_t age = HAL_GetTick() - motor->last_rx_ms;
    __set_PRIMASK(mask);
    return rx_cnt && rx_cnt >= min_valid_cnt && age <= max_age_ms;
}

uint8_t DJIMotorIsAbsent(DJIMotorInstance *motor, uint32_t absent_ms)
{
    if (!motor)
        return 0;
    uint32_t last = motor->last_activity_ms;
    uint32_t elapsed = HAL_GetTick() - last;
    return elapsed >= absent_ms && last == motor->last_activity_ms;
}

void DJIMotorSetGroupPowerLimit(DJI_Sender_Group_e group, float max_power_w)
{
    if (group >= DJI_GROUP_CNT)
        return;
    group_power_limit_w[group] = (max_power_w > 0.0f) ? max_power_w : 0.0f;
}

/* 按最终发往 CAN 的整数指令估算总功率，制动回馈不抵扣其他轮的消耗。 */
static float GroupPowerAtScale(const float cmd[4], const float rpm[4], uint8_t active, float scale)
{
    float total = 0.0f;
    for (unsigned i = 0; i < 4; ++i)
    {
        if (!(active & (1u << i)))
            continue;
        float current = (float)(int16_t)(cmd[i] * scale);
        float power = DJI_POWER_K1 * current * current + DJI_POWER_K2 * rpm[i] * rpm[i] +
                      DJI_POWER_TORQUE_COEF * DJI_POWER_MECH_COEF * rpm[i] * current + DJI_POWER_CONST;
        if (!isfinite(power))
            return INFINITY;
        if (power > 0.0f)
            total += power;
    }
    return total;
}

static void ApplyGroupPowerLimit(DJI_Sender_Group_e group, float cmd[4], DJIMotorInstance *motors[4])
{
    float limit = group_power_limit_w[group];
    if (limit <= 0.0f)
        return;

    /* 固定本次迭代的轮速，避免接收中断改变二分搜索的功率曲线。 */
    float rpm[4] = {0};
    uint8_t active = 0;
    for (unsigned i = 0; i < 4; ++i)
    {
        if (motors[i] && motors[i]->stop_flag != MOTOR_STOP)
        {
            active |= (uint8_t)(1u << i);
            rpm[i] = motors[i]->measure.speed_aps / RPM_2_ANGLE_PER_SEC;
        }
        else
            cmd[i] = 0.0f;
    }
    if (GroupPowerAtScale(cmd, rpm, active, 1.0f) <= limit)
        return;

    /* 只缩小原指令。保留功率模型校验通过的比例，不对单轮方程单独选根。
       若零电流损耗已超预算，保守撤销驱动，不为凑功率反向施力。 */
    float low = 0.0f, high = 1.0f;
    if (GroupPowerAtScale(cmd, rpm, active, 0.0f) <= limit)
    {
        for (unsigned step = 0; step < 12; ++step)
        {
            float mid = (low + high) * 0.5f;
            if (GroupPowerAtScale(cmd, rpm, active, mid) <= limit)
                low = mid;
            else
                high = mid;
        }
    }
    for (unsigned i = 0; i < 4; ++i)
        cmd[i] *= low;
}

void DJIMotorControl(void)
{
    float group_slot_cmd[DJI_GROUP_CNT][4] = {{0}};
    DJIMotorInstance *group_slot_motor[DJI_GROUP_CNT][4] = {{NULL}};

    for (size_t i = 0; i < idx; ++i)
    {
        DJIMotorInstance *motor = dji_motor_instance[i];
        uint8_t group = motor->sender_group;
        uint8_t num = motor->message_num;
        group_slot_motor[group][num] = motor;

        /* 停止或所属分组未获分阶段发送许可时, 跳过 PID 计算并直接清槽 */
        if (motor->stop_flag == MOTOR_STOP || !sender_tx_permit[group] ||
            !DJIMotorIsOnline(motor, MOTOR_ONLINE_MAX_AGE_MS, MOTOR_ONLINE_MIN_FRAMES) ||
            (motor->position_lost && motor->motor_settings.outer_loop_type == ANGLE_LOOP &&
             motor->motor_settings.angle_feedback_source == MOTOR_FEED))
        {
            group_slot_cmd[group][num] = 0.0f;
            continue;
        }

        Motor_Control_Setting_s *motor_setting = &motor->motor_settings;
        Motor_Controller_s *motor_controller = &motor->motor_controller;
        DJI_Motor_Measure_s *measure = &motor->measure;
        float pid_measure = 0.0f;
        float pid_ref = motor_controller->pid_ref;

        if (!isfinite(pid_ref))
            pid_ref = 0.0f;

        if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref = -pid_ref;

        if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP)
        {
            if (motor_setting->angle_feedback_source == OTHER_FEED && motor_controller->other_angle_feedback_ptr != NULL)
                pid_measure = *motor_controller->other_angle_feedback_ptr;
            else
                pid_measure = measure->total_angle;
            pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
        }

        if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if ((motor_setting->feedforward_flag & SPEED_FEEDFORWARD) && motor_controller->speed_feedforward_ptr != NULL)
                pid_ref += *motor_controller->speed_feedforward_ptr;

            if (motor_setting->speed_feedback_source == OTHER_FEED && motor_controller->other_speed_feedback_ptr != NULL)
                pid_measure = *motor_controller->other_speed_feedback_ptr;
            else
                pid_measure = measure->speed_aps;
            pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
        }

        if ((motor_setting->feedforward_flag & CURRENT_FEEDFORWARD) && motor_controller->current_feedforward_ptr != NULL)
            pid_ref += *motor_controller->current_feedforward_ptr;

        if (motor_setting->close_loop_type & CURRENT_LOOP)
        {
            pid_ref = PIDCalculate(&motor_controller->current_PID, (float)measure->real_current, pid_ref);
        }

        if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref = -pid_ref;

        if (!isfinite(pid_ref))
            pid_ref = 0.0f;

        float max_cmd = MotorMaxCmd(motor->motor_type);
        LIMIT_MIN_MAX(pid_ref, -max_cmd, max_cmd);
        group_slot_cmd[group][num] = pid_ref;
    }

    /* 发送顺序: 优先保障 CAN2 固定底盘 (组4), 再发送 CAN1 龙门架 (组1) 与 CAN1 可拆上装 (组0) */
    static const DJI_Sender_Group_e tx_order[DJI_GROUP_CNT] = {
        DJI_GROUP_CAN2_200,
        DJI_GROUP_CAN2_1FF,
        DJI_GROUP_CAN2_2FF,
        DJI_GROUP_CAN1_200,
        DJI_GROUP_CAN1_1FF,
        DJI_GROUP_CAN1_2FF,
    };

    for (size_t k = 0; k < DJI_GROUP_CNT; ++k)
    {
        DJI_Sender_Group_e group = tx_order[k];
        if (!sender_registered_flag[group] || !sender_tx_permit[group])
            continue;

        ApplyGroupPowerLimit(group, group_slot_cmd[group], group_slot_motor[group]);

        for (uint8_t n = 0; n < 4; ++n)
        {
            int16_t set = (int16_t)group_slot_cmd[group][n];
            sender_assignment[group].tx_buff[2 * n] = (uint8_t)((uint16_t)set >> 8);
            sender_assignment[group].tx_buff[2 * n + 1] = (uint8_t)((uint16_t)set & 0x00ffu);
        }

        CANTransmitUs(&sender_assignment[group], DJI_TX_TIMEOUT_US);
    }
}
