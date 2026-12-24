#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"

#define DM_MOTOR_CNT 2

/* DM4310 默认 MIT 量程, 须与达妙调试助手实际参数一致 */
#define DM_P_MIN (-12.5f)
#define DM_P_MAX 12.5f
#define DM_V_MIN (-45.0f)
#define DM_V_MAX 45.0f
#define DM_T_MIN (-18.0f)
#define DM_T_MAX 18.0f
#define DM_KP_MIN 0.0f
#define DM_KP_MAX 500.0f
#define DM_KD_MIN 0.0f
#define DM_KD_MAX 5.0f

typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,
    DM_CMD_RESET_MODE = 0xfd,
    DM_CMD_ZERO_POSITION = 0xfe,
    DM_CMD_CLEAR_ERROR = 0xfb,
} DMMotor_Mode_e;

/* 明确区分: 停止周期交互 / 驱动器禁能 / 零力矩保持通信 / 正常MIT控制 */
typedef enum
{
    DM_WORK_TX_OFF = 0,  // 停止周期发包(装好运行期释放 CAN2 约 1000 帧/秒带宽)
    DM_WORK_DISABLE,     // 重试 0xFD，收到禁能反馈才停发
    DM_WORK_ZERO_TORQUE, // 保持通信但发送零力矩/零刚度 MIT 帧
    DM_WORK_ACTIVE,      // 按 MIT 目标参数周期发送
} DMMotor_Work_State_e;

typedef struct
{
    uint8_t id;
    uint8_t state; // 高4位错误/状态码 (0=失能, 1=使能, 8+=故障)
    float velocity;
    float last_position;
    float position;
    float torque;
    float T_Mos;
    float T_Rotor;
    int32_t total_round;
} DM_Motor_Measure_s;

typedef struct
{
    float position_des;
    float velocity_des;
    float kp;
    float kd;
    float torque_des;
} DMMotor_MIT_Cmd_s;

typedef struct
{
    DM_Motor_Measure_s measure;
    Motor_Control_Setting_s motor_settings;
    PIDInstance current_PID;
    PIDInstance speed_PID;
    PIDInstance angle_PID;
    float *other_angle_feedback_ptr;
    float *other_speed_feedback_ptr;
    float *speed_feedforward_ptr;
    float *current_feedforward_ptr;

    DMMotor_MIT_Cmd_s mit_cmd;
    float pid_ref;
    Motor_Working_Type_e stop_flag;
    DMMotor_Work_State_e work_state;
    volatile uint8_t driver_enabled; // 仅由反馈确认
    volatile uint8_t disable_confirmed;
    volatile uint8_t disable_sent;
    uint8_t disable_attempts;
    uint8_t disable_fault;
    uint32_t disable_attempt_ms;
    volatile uint8_t driver_enable_pending;
    volatile uint8_t enable_fault;
    uint8_t enable_attempts;
    uint32_t enable_attempt_ms;
    uint8_t clear_error_pending;

    CANInstance *motor_can_instace;
    DaemonInstance *daemon;
    volatile uint32_t session_rx_cnt;
    volatile uint32_t last_rx_ms;
} DMMotorInstance;

/**
 * @brief 初始化 DM4310 电机实例(仅注册 CAN 与 Daemon, 严禁自动标零或上电自动使能)
 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);

/**
 * @brief 设置纯力矩目标(MIT Kp=0, Kd=0)
 */
void DMMotorSetRef(DMMotorInstance *motor, float ref);

/**
 * @brief 设置完整 MIT 目标(位置/速度/刚度/阻尼/前馈力矩)
 */
void DMMotorSetMIT(DMMotorInstance *motor, float pos, float vel, float kp, float kd, float torque);

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e closeloop_type);

/**
 * @brief 请求驱动器使能(0xFC)并先进入零力矩待命
 */
void DMMotorDriverEnable(DMMotorInstance *motor);

/**
 * @brief 请求驱动器禁能(0xFD)，等待发送后的状态 0 反馈
 */
void DMMotorDriverDisable(DMMotorInstance *motor);

/**
 * @brief 请求清除驱动器故障码(0xFB)
 */
void DMMotorClearError(DMMotorInstance *motor);

/**
 * @brief 立即停止周期发包(不发送0xFD, 适用于已下电或已禁能阶段)
 */
void DMMotorStopTx(DMMotorInstance *motor);

/**
 * @brief 进入零力矩周期交互状态(保持在线检测)
 */
void DMMotorSetZeroTorque(DMMotorInstance *motor);

/**
 * @brief 启用 MIT 正常输出(若驱动器尚未使能会自动先发一次 0xFC)
 */
void DMMotorEnable(DMMotorInstance *motor);

/**
 * @brief 停止输出(切入零力矩, 与驱动器禁能/停发严格区分)
 */
void DMMotorStop(DMMotorInstance *motor);

/**
 * @brief 显式标定编码器零位(仅允许人工受控调试调用, 绝不在初始化自动执行)
 */
void DMMotorCaliEncoder(DMMotorInstance *motor);

/**
 * @brief 清除旧会话在线统计
 */
void DMMotorResetSession(DMMotorInstance *motor);

/**
 * @brief 判断 DM4310 反馈是否新鲜
 */
uint8_t DMMotorIsOnline(DMMotorInstance *motor, uint32_t max_age_ms, uint32_t min_valid_cnt);

/**
 * @brief 500 Hz 控制任务
 */
void DMMotorControl(void);

#endif // !DMMOTOR_H
