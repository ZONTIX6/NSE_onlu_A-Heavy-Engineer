/* Native regression harness. Include production sources to exercise internal functions. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "robot_def.h"
#undef HEAVY_ENABLE_MOUSE_KEY
#define HEAVY_ENABLE_MOUSE_KEY 1
#undef HEAVY_MOUSE_KEY_VIDEO
#define HEAVY_MOUSE_KEY_VIDEO TEST_VIDEO
#undef HEAVY_ENABLE_REFEREE
#define HEAVY_ENABLE_REFEREE TEST_VIDEO

typedef int UART_HandleTypeDef, CAN_HandleTypeDef, GPIO_TypeDef, GPIO_PinState;
typedef struct { unsigned StdId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
enum { GPIO_PIN_RESET, CAN_ID_STD, CAN_RTR_DATA };
static int hcan1, hcan2, huart1, huart2, huart6;
static uint32_t tick;
#define HAL_GetTick() (tick)
#define __get_PRIMASK() 0
#define __set_PRIMASK(x) ((void)(x))
#define __disable_irq() ((void)0)
#define HAL_GPIO_ReadPin(port, pin) 0
#define DWT_GetDeltaT(ptr) 0.001f
#define LOGERROR(...) ((void)0)
#define LOGINFO(...) ((void)0)
#define LOGWARNING(...) ((void)0)
#define osDelay(t) ((void)0)
#include "bsp_can.h"
#include "bsp_usart.h"
#include "controller.h"
#include "dmmotor.h"
#include "message_center.h"
#include "daemon.h"
#include "interlock_gpio.h"

static Heavy_Interlock_Input_s sample;
#define ReadInterlockPins(out) (*(out) = sample)
static CAN_Bus_Status_s fake_bus;
static int tx_ok, attempts;
uint8_t CANTransmitUs(CANInstance *can, uint32_t timeout)
{
    assert(can->tx_buff[7] == DM_CMD_RESET_MODE);
    ++attempts;
    return tx_ok;
}
#define CANRegister(conf) NULL
#define CANAbortTxMailboxes(can) ((void)0)
#define CANBusRecover(can) ((void)0)
#define CANGetBusStatus(can) (&fake_bus)
#define USARTRegister(conf) ((void)(conf), (USARTInstance *)0)
#define USARTServiceInit(port) ((void)0)
#define USARTSend(...) ((void)0)
#define PIDInit(...) ((void)0)
#define PIDCalculate(pid, m, r) ((void)(m), (r))
#define PIDReset(pid) ((void)0)
#define DaemonRegister(conf) ((void)(conf), (DaemonInstance *)0)
#define DaemonReload(d) do { if (d) (d)->temp_count = 10; } while (0)
#define DaemonIsOnline(d) ((d)->temp_count != 0)
#define PubRegister(...) NULL
#define SubRegister(...) NULL
#define PubPushMessage(...) ((void)0)
#define SubGetMessage(...) ((void)0)
#include "dji_motor.c"
#define idx dm_count
#include "dmmotor.c"
#undef idx
#include "rm_referee.c"
#include "remote_control.c"
#include "robot_cmd.c"
#define arm_cos_f32 cosf
#define arm_sin_f32 sinf
#include "application/chassis/chassis.c"
#include "application/gripper/gripper.c"

static void test_power(void)
{
    DJIMotorInstance wheels[4] = {0};
    DJIMotorInstance *slots[4];
    const DJI_Sender_Group_e group = DJI_GROUP_CAN2_200;
    DJIMotorSetGroupPowerLimit(group, 50);
    for (int i = 0; i < 4; ++i)
    {
        slots[i] = &wheels[i];
        wheels[i].stop_flag = MOTOR_ENALBED;
    }
    float cmd[] = {0, -15000, 15000, 15000};
    wheels[0].measure.speed_aps = -6000;
    ApplyGroupPowerLimit(group, cmd, slots);
    assert(cmd[0] == 0 && cmd[1] < 0 && cmd[2] > 0);
    printf("50 W regression: %.1f %.1f %.1f %.1f\n", cmd[0], cmd[1], cmd[2], cmd[3]);
    uint32_t seed = 42;
    for (int n = 0; n < 10000; ++n)
    {
        float original[4];
        for (int i = 0; i < 4; ++i)
        {
            seed = seed * 1664525u + 1013904223u;
            wheels[i].measure.speed_aps = (int)(seed % 48001u) - 24000;
            seed = seed * 1664525u + 1013904223u;
            original[i] = cmd[i] = (int)(seed % 30001u) - 15000;
        }
        ApplyGroupPowerLimit(group, cmd, slots);
        for (int i = 0; i < 4; ++i)
            assert(cmd[i] * original[i] >= 0 && fabsf(cmd[i]) <= fabsf(original[i]));
        double total = 0;
        for (int i = 0; i < 4; ++i)
        {
            double rpm = wheels[i].measure.speed_aps / 6.0;
            double current = (int16_t)cmd[i];
            total += fmax(0, DJI_POWER_K1 * current * current + DJI_POWER_K2 * rpm * rpm +
                             DJI_POWER_TORQUE_COEF * DJI_POWER_MECH_COEF * rpm * current + DJI_POWER_CONST);
        }
        assert(total <= 50.0001);
    }
}

static void test_feedback(void)
{
    DJIMotorInstance motor = {0};
    CANInstance can = {.rx_len = 8, .id = &motor};
    tick = UINT32_MAX - 40;
    DJIMotorResetSession(&motor);
    tick += 99;
    assert(!DJIMotorIsAbsent(&motor, 100));
    ++tick;
    assert(DJIMotorIsAbsent(&motor, 100));
    for (int pass = 0; pass < 2; ++pass)
    {
        for (int i = 1; i <= 10; ++i)
        {
            can.last_rx_ms = ++tick;
            DecodeDJIMotor(&can);
            assert(DJIMotorIsOnline(&motor, 20, 10) == (i == 10));
        }
        tick += 200;
        assert(!DJIMotorIsOnline(&motor, 20, 10));
    }
    can.rx_len = 1;
    can.last_rx_ms = tick;
    DecodeDJIMotor(&can);
    assert(!motor.session_rx_cnt && !DJIMotorIsAbsent(&motor, 100));
}

static void test_disable(void)
{
    CANInstance can = {.rx_len = 8, .tx_id = 1};
    DMMotorInstance motor = {.motor_can_instace = &can, .driver_enabled = 1};
    dm_motor_instance[0] = can.id = &motor;
    dm_count = 1;
    gripper_dm = &motor;
    gripper_cmd_recv.gripper_mode = GRIPPER_TX_OFF;
    for (int i = 0; i < 6; ++i)
    {
        GripperTask();
        DMMotorControl();
        tick += DM_DISABLE_RETRY_MS;
    }
    assert(attempts == 6 && motor.disable_fault && motor.driver_enabled);
    can.rx_buff[0] = 1;
    DMMotorDecode(&can);
    assert(!motor.disable_confirmed);
    tx_ok = 1;
    DMMotorControl();
    assert(motor.work_state == DM_WORK_DISABLE && !motor.disable_confirmed);
    can.rx_buff[0] = 2;
    DMMotorDecode(&can);
    assert(!motor.disable_confirmed);
    can.rx_buff[0] = 1;
    DMMotorDecode(&can);
    DMMotorControl();
    assert(motor.work_state == DM_WORK_TX_OFF && motor.disable_confirmed && !motor.disable_fault);
    GripperTask();
    assert(gripper_feedback_data.disable_confirmed && !gripper_feedback_data.driver_enabled);
    DMMotorResetSession(&motor);
    assert(!motor.disable_confirmed);
    gripper_dm = NULL;
    dm_motor_instance[0] = NULL;
    dm_count = 0;
}

static void checksum(uint8_t *frame)
{
    Append_CRC8_Check_Sum(frame, LEN_HEADER);
    Append_CRC16_Check_Sum(frame, frame[1] + DATA_Offset + LEN_TAIL);
}

static void test_input(void)
{
    static DaemonInstance daemon;
    static USARTInstance uart;
    rc_init_flag = 1;
    rc_daemon_instance = &daemon;
    rc_usart_instance = &uart;
    uint8_t dbus[18] = {0, 4, 32, 0, 1, 0x68, 255, 255, 255, 255, 1, 0, 0, 0, 4, 0, 0, 4};
    memcpy(uart.recv_buff, dbus, sizeof(dbus));
    uart.received_size = 17;
    RemoteControlRxCallback();
    assert(!RemoteControlIsOnline());
    uart.received_size = 18;
    RemoteControlRxCallback();
    assert(RemoteControlIsOnline() && rc_ctrl[0].mouse.x == -1 && rc_ctrl[0].mouse.z == 1);
#if TEST_VIDEO
    uint8_t video[21] = {0xa5, 12, 0, 2, 0, 4, 3};
    memcpy(video + 7, dbus + 6, 10);
    checksum(video);
    video[20] ^= 1;
    RefereeStreamFeed(&video_stream, video, 21, VideoFrame);
    assert(!video_seen);
    video[20] ^= 1;
    RefereeStreamFeed(&video_stream, video, 8, VideoFrame);
    assert(!video_seen);
    RefereeStreamFeed(&video_stream, video + 8, 13, VideoFrame);
    assert(video_seen);
#endif
    assert(RemoteControlRead(&rc_data));
    assert(rc_data.mouse.x == -1 && rc_data.mouse.y == -1 && rc_data.mouse.z == 1);
    assert(rc_data.key[0].a && !rc_data.key[0].d);
    assert(RemoteControlRead(&rc_data) && rc_data.mouse.x == 0 && rc_data.mouse.z == 0);
#if TEST_VIDEO
    tick += 100;
    assert(!RemoteControlRead(&rc_data));
#endif
    uint8_t state_frame[22] = {0xa5, 13, 0, 0, 0, 1, 2, 1};
    ext_game_robot_state_t state;
    checksum(state_frame);
    RefereeStreamFeed(&judge_stream, state_frame, 22, JudgeReadData);
    assert(RefereeReadRobotState(&state) && state.robot_id == 1);
    tick += 300;
    assert(!RefereeReadRobotState(&state));
}

static void test_chassis(void)
{
    static DJIMotorInstance motors[4];
    motor_lf = &motors[0];
    motor_lb = &motors[1];
    motor_rb = &motors[2];
    motor_rf = &motors[3];
    for (int i = 0; i < 4; ++i)
    {
        wheel_motors[i] = &motors[i];
        motors[i].last_rx_ms = tick;
        motors[i].session_rx_cnt = 10;
    }
#if TEST_VIDEO
    referee_data = &referee_info;
    robot_state_ms = tick;
    referee_info.GameRobotState.chassis_power_limit = 100;
    referee_info.GameRobotState.power_management_chassis_output = 1;
#endif
    chassis_cmd_recv.chassis_mode = CHASSIS_DRIVE;
    chassis_cmd_recv.vx = 6000;
    ChassisTask();
    assert(motor_lf->motor_controller.pid_ref == -6000 && motor_rf->motor_controller.pid_ref == 6000);
    assert(group_power_limit_w[DJI_GROUP_CAN2_200] == 50);
    motors[1].session_rx_cnt = 9;
    ChassisTask();
    assert(chassis_fault_latched);
    for (int i = 0; i < 4; ++i)
        assert(motors[i].stop_flag == MOTOR_STOP);
    motors[1].session_rx_cnt = 10;
    chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
    ChassisTask();
    assert(chassis_fault_latched);
    chassis_cmd_recv.clear_fault_req = 1;
    ChassisTask();
    assert(!chassis_fault_latched);
#if TEST_VIDEO
    robot_state_ms = tick - 301;
    ChassisTask();
    assert(chassis_fault_latched);
#endif
}

static void sample_cycles(int count)
{
    while (count--)
    {
        tick += 5;
        UpdateStageMachine();
    }
}

static void test_handover(void)
{
    chassis_fetch_data.all_wheels_online = chassis_fetch_data.is_stationary = 1;
    chassis_fetch_data.referee_online = chassis_fetch_data.power_mgmt_gimbal_out = 1;
    chassis_fetch_data.power_mgmt_shooter_out = 1;
    gripper_desired_hold_mode = GRIPPER_CLOSE;
    gantry_fetch_data.all_online = shoot_fetch_data.all_absent = 1;
    gripper_fetch_data.online = gripper_fetch_data.driver_enabled = gripper_fetch_data.error_state = 1;
    rc_data.rc.switch_left = RC_SW_UP;
    input_valid = 1;
    RobotCMDRequestStage(STAGE_CHECK_RELEASE);
    sample_cycles(4);
    assert(current_stage == STAGE_GRAB_CARRY);
    sample.seat_left = sample.seat_right = sample.lock_closed = sample.pilot_valid = 1;
    sample.load_transferred = sample.f_power_off_confirmed = sample.operator_stage_advance = 1;
    sample_cycles(3);
    assert(current_stage == STAGE_GRAB_CARRY);
    sample_cycles(1);
    assert(current_stage == STAGE_CHECK_RELEASE && !ReleaseAllowed());
    sample.g_branch_ok = sample.operator_release_permit = sample.gantry_stowed_locked = 1;
    gimbal_fetch_data.pitch_online = 1;
    sample_cycles(5);
    assert(ReleaseAllowed());
    gripper_desired_hold_mode = GRIPPER_OPEN;
    gripper_fetch_data.position_rad = GRIPPER_CLOSE_POS_RAD;
    RobotCMDRequestStage(STAGE_HANDOVER_CONFIRM);
    sample_cycles(1);
    assert(current_stage == STAGE_CHECK_RELEASE);
    gripper_fetch_data.position_rad = GRIPPER_OPEN_POS_RAD;
    RobotCMDRequestStage(STAGE_HANDOVER_CONFIRM);
    sample_cycles(1);
    assert(current_stage == STAGE_HANDOVER_CONFIRM);
    sample.gantry_power_off_confirmed = 1;
    gantry_fetch_data.all_online = gripper_fetch_data.driver_enabled = 0;
    gantry_fetch_data.all_absent = 1;
    sample_cycles(25);
    assert(current_stage == STAGE_HANDOVER_CONFIRM);
    gripper_fetch_data.disable_confirmed = 1;
    sample.lock_closed = 0;
    sample_cycles(1);
    assert(current_stage == STAGE_HANDOVER_CONFIRM);
    sample.lock_closed = 1;
    sample_cycles(4);
    assert(current_stage == STAGE_MOUNTED_RUN);
    sample.f_power_off_confirmed = shoot_fetch_data.all_absent = 0;
    sample.f_branch_ok = sample.speed_module_online = sample.operator_turret_arm = 1;
    shoot_fetch_data.all_online = 1;
    sample_cycles(4);
    rc_data.key[0].g = 0;
    MouseKeySet();
    rc_data.key[0].g = 1;
    MouseKeySet();
    assert(shoot_cmd_send.friction_mode == FRICTION_ON);
    rc_data.rc.switch_left = RC_SW_DOWN;
    RemoteControlSet();
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    rc_data.rc.switch_left = RC_SW_UP;
    MouseKeySet();
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    rc_data.key[0].g = 0;
    MouseKeySet();
    rc_data.key[0].g = 1;
    MouseKeySet();
    assert(shoot_cmd_send.friction_mode == FRICTION_ON);
    sample.speed_module_online = 0;
    sample_cycles(1);
    MouseKeySet();
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
    sample.speed_module_online = 1;
    sample_cycles(4);
    MouseKeySet();
    assert(shoot_cmd_send.friction_mode == FRICTION_OFF);
#if TEST_VIDEO
    chassis_fetch_data.referee_online = 0;
    assert(!MountedSafe());
    chassis_fetch_data.referee_online = 1;
#endif
    RobotCMDRequestStage(STAGE_UNMOUNT_PREP);
    sample_cycles(25);
    assert(current_stage == STAGE_UNMOUNT_PREP);
    sample.f_branch_ok = 0;
    sample.f_power_off_confirmed = shoot_fetch_data.all_absent = 1;
    sample_cycles(4);
    assert(current_stage == STAGE_GRAB_CARRY && pending_reset_gantry && pending_reset_gripper);
}

int main(void)
{
    test_power();
    test_feedback();
    test_disable();
    test_input();
    test_chassis();
    test_handover();
    printf("PASS: power, CAN, DM, serial, interlocks, rearm (video=%d)\n", TEST_VIDEO);
    return 0;
}
