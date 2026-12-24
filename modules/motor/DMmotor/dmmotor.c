#include "dmmotor.h"
#include "general_def.h"
#include "user_lib.h"
#include "bsp_log.h"
#include "bsp_dwt.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#define DM_TX_TIMEOUT_US 200u
#define DM_COMMAND_RETRY_MS 20u
#define DM_COMMAND_ATTEMPTS 5u
#define DM_FEEDBACK_TIMEOUT_MS 50u

static uint8_t idx = 0;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT] = {NULL};

static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    LIMIT_MIN_MAX(x, x_min, x_max);
    float span = x_max - x_min;
    return (uint16_t)((x - x_min) * (float)((1u << bits) - 1u) / span);
}

static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    return ((float)x_int) * span / (float)((1u << bits) - 1u) + x_min;
}

static uint8_t DMMotorSendSpecialCmd(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd;
    return CANTransmitUs(motor->motor_can_instace, DM_TX_TIMEOUT_US);
}

static void DMMotorDecode(CANInstance *motor_can)
{

    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    DM_Motor_Measure_s *measure = &motor->measure;

    uint8_t invalid = motor_can->rx_len != 8u || (rxbuff[0] & 0x0fu) != (motor_can->tx_id & 0x0fu);
    if (invalid || motor_can->last_rx_ms - motor->last_rx_ms > DM_FEEDBACK_TIMEOUT_MS)
    {
        if (motor->work_state == DM_WORK_ACTIVE && !motor->driver_enable_pending)
            motor->enable_fault = 1;
        motor->session_rx_cnt = 0;
        motor->driver_enabled = 0;
        if (invalid)
        {
            motor->disable_confirmed = 0;
            return;
        }
    }
    DaemonReload(motor->daemon);
    motor->last_rx_ms = motor_can->last_rx_ms;
    if (measure->state != (rxbuff[0] >> 4))
        motor->session_rx_cnt = 0;
    if (motor->session_rx_cnt < UINT32_MAX)
        motor->session_rx_cnt++;

    measure->id = rxbuff[0] & 0x0Fu;
    measure->state = (rxbuff[0] >> 4) & 0x0Fu;

    motor->driver_enabled = (measure->state == 1u);
    if (motor->driver_enable_pending && measure->state == 1u)
    {
        if (motor->enable_attempts >= DM_COMMAND_ATTEMPTS &&
            motor->last_rx_ms - motor->enable_attempt_ms >= DM_COMMAND_RETRY_MS)
            motor->enable_fault = 1;
        motor->driver_enable_pending = 0;
    }
    if (motor->work_state == DM_WORK_ACTIVE && !motor->driver_enabled &&
        (!motor->driver_enable_pending || measure->state > 1u))
        motor->enable_fault = 1;
    if (measure->state != 0u)
        motor->disable_confirmed = 0;
    else if (motor->work_state == DM_WORK_DISABLE && motor->disable_sent)
        motor->disable_confirmed = 1;

    measure->last_position = measure->position;
    uint16_t p_int = (uint16_t)(((uint16_t)rxbuff[1] << 8) | rxbuff[2]);
    measure->position = uint_to_float(p_int, DM_P_MIN, DM_P_MAX, 16);

    uint16_t v_int = (uint16_t)(((uint16_t)rxbuff[3] << 4) | (rxbuff[4] >> 4));
    measure->velocity = uint_to_float(v_int, DM_V_MIN, DM_V_MAX, 12);

    uint16_t t_int = (uint16_t)(((uint16_t)(rxbuff[4] & 0x0Fu) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(t_int, DM_T_MIN, DM_T_MAX, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
}

static void DMMotorLostCallback(void *motor_ptr)
{
    DMMotorInstance *motor = (DMMotorInstance *)motor_ptr;
    /* 停发阶段(如装好运行期)不刷屏误报 */
    if (motor->work_state == DM_WORK_TX_OFF || motor->work_state == DM_WORK_DISABLE)
        return;
    LOGWARNING("[dm_motor] DM4310 lost, rx_id [0x%lx]", motor->motor_can_instace->rx_id);
}

void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    DMMotorSendSpecialCmd(DM_CMD_ZERO_POSITION, motor);
}

DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    if (idx >= DM_MOTOR_CNT)
    {
        LOGERROR("[dm_motor] instance count overflow");
        while (1)
            ;
    }

    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    memset(motor, 0, sizeof(DMMotorInstance));

    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s daemon_config = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 5, // 50ms未收到应答判离线
    };
    motor->daemon = DaemonRegister(&daemon_config);

    /* 安全初态: 严禁在初始化时自动发 0xFC 或 0xFE(写零) */
    motor->stop_flag = MOTOR_STOP;
    motor->work_state = DM_WORK_TX_OFF;
    motor->driver_enabled = 0;

    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    if (motor == NULL)
        return;
    motor->pid_ref = ref;
    motor->mit_cmd.position_des = 0.0f;
    motor->mit_cmd.velocity_des = 0.0f;
    motor->mit_cmd.kp = 0.0f;
    motor->mit_cmd.kd = 0.0f;
    motor->mit_cmd.torque_des = ref;
}

void DMMotorSetMIT(DMMotorInstance *motor, float pos, float vel, float kp, float kd, float torque)
{
    if (motor == NULL)
        return;
    motor->mit_cmd.position_des = pos;
    motor->mit_cmd.velocity_des = vel;
    motor->mit_cmd.kp = kp;
    motor->mit_cmd.kd = kd;
    motor->mit_cmd.torque_des = torque;
    motor->pid_ref = torque;
}

void DMMotorDriverEnable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    if (motor->enable_fault || motor->work_state == DM_WORK_DISABLE || motor->driver_enable_pending)
        return;
    motor->disable_confirmed = 0;
    motor->enable_attempts = 0;
    motor->driver_enable_pending = !motor->driver_enabled || !DMMotorIsOnline(motor, DM_FEEDBACK_TIMEOUT_MS, 1u);
    motor->stop_flag = MOTOR_STOP;
    motor->work_state = DM_WORK_ZERO_TORQUE;
}

void DMMotorDriverDisable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    if (motor->work_state == DM_WORK_DISABLE || motor->disable_confirmed)
        return;
    motor->disable_attempts = 0;
    motor->disable_sent = 0;
    motor->disable_fault = 0;
    motor->driver_enable_pending = 0;
    motor->stop_flag = MOTOR_STOP;
    motor->mit_cmd.kp = 0.0f;
    motor->mit_cmd.kd = 0.0f;
    motor->mit_cmd.torque_des = 0.0f;
    motor->work_state = DM_WORK_DISABLE;
}

void DMMotorClearError(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->clear_error_pending = 1;
}

void DMMotorStopTx(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->driver_enable_pending = 0;
    motor->stop_flag = MOTOR_STOP;
    motor->work_state = DM_WORK_TX_OFF;
}

void DMMotorSetZeroTorque(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->driver_enable_pending = 0;
    motor->stop_flag = MOTOR_STOP;
    motor->work_state = DM_WORK_ZERO_TORQUE;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    if (motor->enable_fault || motor->work_state == DM_WORK_DISABLE || motor->work_state == DM_WORK_ACTIVE)
        return;
    DMMotorDriverEnable(motor);
    motor->stop_flag = MOTOR_ENALBED;
    motor->work_state = DM_WORK_ACTIVE;
}

void DMMotorStop(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_STOP;
    if (motor->work_state == DM_WORK_ACTIVE || motor->driver_enable_pending)
        DMMotorSetZeroTorque(motor);
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    if (motor == NULL)
        return;
    motor->motor_settings.outer_loop_type = type;
}

void DMMotorResetSession(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    DMMotorStopTx(motor);
    motor->driver_enabled = 0;
    motor->disable_confirmed = 0;
    motor->disable_sent = 0;
    motor->disable_fault = 0;
    motor->session_rx_cnt = 0;
    motor->last_rx_ms = 0;
    __set_PRIMASK(mask);
}

uint8_t DMMotorIsOnline(DMMotorInstance *motor, uint32_t max_age_ms, uint32_t min_valid_cnt)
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

static void PackAndSendMIT(DMMotorInstance *motor, float pos, float vel, float kp, float kd, float torque)
{
    if (!isfinite(pos)) pos = 0.0f;
    if (!isfinite(vel)) vel = 0.0f;
    if (!isfinite(kp)) kp = 0.0f;
    if (!isfinite(kd)) kd = 0.0f;
    if (!isfinite(torque)) torque = 0.0f;

    uint16_t p_des = float_to_uint(pos, DM_P_MIN, DM_P_MAX, 16);
    uint16_t v_des = float_to_uint(vel, DM_V_MIN, DM_V_MAX, 12);
    uint16_t kp_u = float_to_uint(kp, DM_KP_MIN, DM_KP_MAX, 12);
    uint16_t kd_u = float_to_uint(kd, DM_KD_MIN, DM_KD_MAX, 12);
    uint16_t t_des = float_to_uint(torque, DM_T_MIN, DM_T_MAX, 12);

    uint8_t *tx = motor->motor_can_instace->tx_buff;
    tx[0] = (uint8_t)(p_des >> 8);
    tx[1] = (uint8_t)(p_des & 0xffu);
    tx[2] = (uint8_t)(v_des >> 4);
    tx[3] = (uint8_t)(((v_des & 0x0fu) << 4) | (kp_u >> 8));
    tx[4] = (uint8_t)(kp_u & 0xffu);
    tx[5] = (uint8_t)(kd_u >> 4);
    tx[6] = (uint8_t)(((kd_u & 0x0fu) << 4) | (t_des >> 8));
    tx[7] = (uint8_t)(t_des & 0xffu);

    CANTransmitUs(motor->motor_can_instace, DM_TX_TIMEOUT_US);
}

void DMMotorControl(void)
{
    for (size_t i = 0; i < idx; ++i)
    {
        DMMotorInstance *motor = dm_motor_instance[i];
        if (motor == NULL)
            continue;

        if (motor->clear_error_pending)
        {
            motor->clear_error_pending = 0;
            DMMotorSendSpecialCmd(DM_CMD_CLEAR_ERROR, motor);
            continue;
        }

        if (motor->work_state == DM_WORK_TX_OFF)
        {
            /* 完全停发, 不占用 CAN2 带宽 */
            continue;
        }

        if (motor->work_state == DM_WORK_DISABLE)
        {
            if (motor->disable_confirmed)
            {
                motor->disable_fault = 0;
                motor->work_state = DM_WORK_TX_OFF;
                continue;
            }
            uint32_t now = HAL_GetTick();
            if (motor->disable_attempts && now - motor->disable_attempt_ms < DM_COMMAND_RETRY_MS)
                continue;
            if (motor->disable_attempts >= DM_COMMAND_ATTEMPTS)
                motor->disable_fault = 1;
            else
                ++motor->disable_attempts;
            motor->disable_attempt_ms = now;
            if (DMMotorSendSpecialCmd(DM_CMD_RESET_MODE, motor))
                motor->disable_sent = 1; // 入队后等待新的、ID 匹配的禁能反馈
            continue;
        }

        uint32_t now = HAL_GetTick();
        if (motor->driver_enable_pending && !motor->enable_fault)
        {
            if (motor->enable_attempts && now - motor->enable_attempt_ms < DM_COMMAND_RETRY_MS)
                continue;
            if (motor->enable_attempts < DM_COMMAND_ATTEMPTS)
            {
                ++motor->enable_attempts;
                motor->enable_attempt_ms = now;
                DMMotorSendSpecialCmd(DM_CMD_MOTOR_MODE, motor);
                continue;
            }
            motor->enable_fault = 1;
        }
        if (motor->work_state == DM_WORK_ACTIVE &&
            (!motor->driver_enabled || !DMMotorIsOnline(motor, DM_FEEDBACK_TIMEOUT_MS, 1u)))
            motor->enable_fault = 1;
        if (motor->enable_fault)
            DMMotorSetZeroTorque(motor);
        if (motor->work_state == DM_WORK_ZERO_TORQUE || motor->stop_flag == MOTOR_STOP ||
            !motor->driver_enabled || !DMMotorIsOnline(motor, DM_FEEDBACK_TIMEOUT_MS, 3u))
        {
            PackAndSendMIT(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            continue;
        }

        /* DM_WORK_ACTIVE */
        float sign = (motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE) ? -1.0f : 1.0f;
        PackAndSendMIT(motor,
                       motor->mit_cmd.position_des * sign,
                       motor->mit_cmd.velocity_des * sign,
                       motor->mit_cmd.kp,
                       motor->mit_cmd.kd,
                       motor->mit_cmd.torque_des * sign);
    }
}
