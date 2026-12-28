/* Native regression harness. Include production sources to exercise internal functions. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "robot_def.h"
#undef HEAVY_ENABLE_MOUSE_KEY
#define HEAVY_ENABLE_MOUSE_KEY TEST_MOUSE
#undef HEAVY_ENABLE_SHOOT
#define HEAVY_ENABLE_SHOOT TEST_SHOOT
#undef HEAVY_ENABLE_GANTRY_SYNC
#define HEAVY_ENABLE_GANTRY_SYNC TEST_SYNC
#undef HEAVY_MOUSE_KEY_VIDEO
#define HEAVY_MOUSE_KEY_VIDEO TEST_VIDEO
#undef HEAVY_ENABLE_REFEREE
#define HEAVY_ENABLE_REFEREE TEST_VIDEO
#undef HEAVY_ENABLE_AUTO_HANDOVER
#define HEAVY_ENABLE_AUTO_HANDOVER TEST_VIDEO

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
static int tx_ok, attempts, enable_packets;
uint8_t CANTransmitUs(CANInstance *can, uint32_t timeout)
{
    if (can->tx_buff[7] == DM_CMD_RESET_MODE)
        ++attempts;
    if (can->tx_buff[7] == DM_CMD_MOTOR_MODE)
        ++enable_packets;
    return tx_ok;
}
static CANInstance mock_can[16];
static unsigned registered;
static CANInstance *register_can(CAN_Init_Config_s *config)
{
    assert(registered < 16);
    CANInstance *can = &mock_can[registered++];
    can->id = config->id;
    can->can_handle = config->can_handle;
    can->rx_id = config->rx_id;
    can->tx_id = config->tx_id;
    can->can_module_callback = config->can_module_callback;
    return can;
}
#define CANRegister(conf) register_can(conf)
#define CANSetDLC(can, n) ((can)->txconf.DLC = (n))
#if TEST_DUAL
static void relay_board_frame(CANInstance *can)
{
    for (unsigned i = 0; i < registered; ++i)
        if (mock_can[i].rx_id == can->tx_id && mock_can[i].can_handle != can->can_handle)
            CANDispatchRx(&mock_can[i], can->tx_buff, can->txconf.DLC, tick);
}
#define CANTransmit(can, timeout) relay_board_frame(can)
#else
#define CANTransmit(can, timeout) ((void)0)
#endif
#define DWT_GetTimeline_ms() ((float)tick)
#define CANAbortTxMailboxes(can) ((void)0)
#define CANBusRecover(can) ((void)0)
#define CANGetBusStatus(can) (&fake_bus)
static USARTInstance test_uart;
#define USARTRegister(conf) ((void)(conf), &test_uart)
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
#include "crc8.c"
#include "can_comm.c"
#include "dji_motor.c"
#define idx dm_count
#include "dmmotor.c"
#undef idx
#include "rm_referee.c"
#include "remote_control.c"
#if TEST_DUAL
#undef ONE_BOARD
#define GIMBAL_BOARD
#endif
#include "auto_mount.c"
#include "robot_cmd.c"
#if TEST_DUAL
#undef GIMBAL_BOARD
#define CHASSIS_BOARD
#endif
#define arm_cos_f32 cosf
#define arm_sin_f32 sinf
#include "application/chassis/chassis.c"
#include "application/gripper/gripper.c"
#include "application/gantry/gantry.c"
#include "application/shoot/shoot.c"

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
    uint8_t data[8] = {0x1f};
    can.can_module_callback = DecodeDJIMotor;
    CANDispatchRx(&can, data, 8, ++tick);
    data[0] = 1;
    tick += 200;
    for (int i = 0; i < 10; ++i)
        CANDispatchRx(&can, data, 8, ++tick);
    assert(DJIMotorIsOnline(&motor, 20, 10) && motor.position_lost);
    assert(fabsf(motor.measure.total_angle - 11.25f) < 0.001f);
    can.rx_id = 0x201;
    for (int dlc = 9; dlc <= 15; ++dlc)
    {
        CANDispatchRx(&can, data, dlc, ++tick);
        assert(!can.rx_len && can.rx_id == 0x201 && !motor.session_rx_cnt);
        assert(!DJIMotorIsAbsent(&motor, 100) && !motor.measure.first_frame_flag);
    }
    DJIMotorResetSession(&motor);
    assert(!motor.position_lost);
    can.rx_len = 1;
    can.last_rx_ms = tick;
    DecodeDJIMotor(&can);
    assert(!motor.session_rx_cnt && !DJIMotorIsAbsent(&motor, 100));
}

static void test_position_recovery(void)
{
    static DJIMotorInstance motors[7];
    for (int i = 0; i < 7; ++i)
    {
        motors[i].session_rx_cnt = 10;
        motors[i].last_rx_ms = tick;
        motors[i].measure.total_angle = 300;
        if (i < 4)
            gantry_motors[i] = &motors[i];
        else
            shoot_motors[i - 4] = &motors[i];
    }
    gantry_xl = gantry_motors[0];
    gantry_xr = gantry_motors[1];
    gantry_zl = gantry_motors[2];
    gantry_zr = gantry_motors[3];
    gantry_cmd_recv.gantry_mode = GANTRY_HOLD;
    gantry_cmd_recv.reference_valid = 1;
    GantryTask();
    assert(!gantry_feedback_data.referenced);
    gantry_cmd_recv.reference_valid = 0;
    GantryTask();
    gantry_xl->measure.speed_aps = 200;
    gantry_cmd_recv.reference_valid = 1;
    GantryTask();
    assert(!gantry_feedback_data.referenced);
    gantry_xl->measure.speed_aps = 0;
    GantryTask();
    assert(gantry_feedback_data.referenced && !gantry_feedback_data.x_skew_deg);
    gantry_xr->position_lost = 1;
    GantryTask();
    assert(!gantry_feedback_data.referenced);
#if TEST_SYNC
    assert(gantry_xl->stop_flag == MOTOR_STOP && gantry_xr->stop_flag == MOTOR_STOP);
#endif
    gantry_cmd_recv.reference_valid = 0;
    GantryTask();
    gantry_cmd_recv.reference_valid = 1;
    GantryTask();
    assert(gantry_feedback_data.referenced);
#if TEST_SYNC
    gantry_zr->measure.total_angle += GANTRY_Z_MAX_SKEW_DEG + 1;
    GantryTask();
    assert(gantry_feedback_data.sync_fault && gantry_zr->stop_flag == MOTOR_STOP);
#endif
    friction_l = shoot_motors[0];
    friction_r = shoot_motors[1];
    loader = shoot_motors[2];
    loader->position_lost = 1;
    loader->motor_controller.pid_ref = 720;
    loader->stop_flag = MOTOR_ENALBED;
    loader->motor_settings.outer_loop_type = ANGLE_LOOP;
    shoot_cmd_recv.shoot_mode = SHOOT_ON;
    ShootTask();
    assert(!shoot_feedback_data.all_online && !loader->motor_controller.pid_ref &&
           loader->stop_flag == MOTOR_STOP && loader->motor_settings.outer_loop_type == SPEED_LOOP);
    shoot_cmd_recv.shoot_mode = SHOOT_STANDBY;
    ShootTask();
    assert(!loader->position_lost && !loader->session_rx_cnt);
}

static void test_link(void)
{
    assert(BOARD_LINK_GIMBAL_CAN == &hcan2 && BOARD_LINK_CHASSIS_CAN == &hcan1);
    DaemonInstance alive = {.temp_count = 1};
    CANComm_Init_Config_s cfg = {.recv_data_len = sizeof(Chassis_Ctrl_Cmd_s)};
    CANCommInstance *comm = CANCommInit(&cfg);
    comm->comm_daemon = &alive;
    Chassis_Ctrl_Cmd_s in = {.clear_fault_req = 1}, out = {0};
    assert(!CANCommRead(comm, &out, BOARD_LINK_MAX_AGE_MS));
    uint8_t data[sizeof(in) + 4] = {CAN_COMM_HEADER, sizeof(in)};
    memcpy(data + 2, &in, sizeof(in));
    data[sizeof(in) + 2] = crc_8(data + 2, sizeof(in));
    data[sizeof(in) + 3] = CAN_COMM_TAIL;
    CANDispatchRx(comm->can_ins, data, 1, ++tick);
    assert(!comm->recv_state);
    CANDispatchRx(comm->can_ins, data, 8, ++tick);
    CANDispatchRx(comm->can_ins, data, 15, ++tick);
    assert(!comm->recv_state && !comm->received);
    for (size_t i = 0; i < sizeof(data); i += 8)
        CANDispatchRx(comm->can_ins, data + i, sizeof(data) - i > 8 ? 8 : sizeof(data) - i, ++tick);
    assert(CANCommRead(comm, &out, BOARD_LINK_MAX_AGE_MS) && out.clear_fault_req);
    tick += BOARD_LINK_MAX_AGE_MS + 1;
    assert(!CANCommRead(comm, &out, BOARD_LINK_MAX_AGE_MS) && !out.clear_fault_req);
    free(comm);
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
        tick += DM_COMMAND_RETRY_MS;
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
    gripper_cmd_recv.gripper_mode = GRIPPER_ZERO_TORQUE;
    GripperTask();
    for (int i = 0; i < 10; ++i)
        DMMotorControl();
    assert(!enable_packets);
    gripper_cmd_recv.gripper_mode = GRIPPER_CLOSE;
    GripperTask();
    DMMotorControl();
    assert(enable_packets == 1 && motor.driver_enable_pending);
    gripper_cmd_recv.gripper_mode = GRIPPER_ZERO_TORQUE;
    GripperTask();
    tick += 40;
    DMMotorControl();
    assert(enable_packets == 1 && !motor.driver_enable_pending);
    enable_packets = 0;
    gripper_cmd_recv.gripper_mode = GRIPPER_CLOSE;
    for (int i = 0; i < 60; ++i)
    {
        GripperTask();
        DMMotorControl();
        tick += 2;
        assert(enable_packets <= 1 + i / 10);
    }
    assert(enable_packets == 5 && gripper_feedback_data.enable_fault);
    can.rx_buff[0] = 0x11;
    for (int i = 0; i < 3; ++i)
    {
        can.last_rx_ms = ++tick;
        DMMotorDecode(&can);
    }
    GripperTask();
    DMMotorControl();
    assert(motor.enable_fault && motor.work_state == DM_WORK_ZERO_TORQUE);
    gripper_cmd_recv.gripper_mode = GRIPPER_ZERO_TORQUE;
    gripper_cmd_recv.reset_enable_fault = 1;
    GripperTask();
    gripper_cmd_recv.gripper_mode = GRIPPER_CLOSE;
    GripperTask();
    DMMotorControl();
    assert(!motor.enable_fault && motor.work_state == DM_WORK_ACTIVE);
    tick += 51;
    DMMotorControl();
    assert(motor.enable_fault && motor.work_state == DM_WORK_ZERO_TORQUE);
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
    RC_ctrl_t invalid;
    assert(!RemoteControlRead(&invalid));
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

static void dbus(uint8_t left, uint8_t right, int y, int dial)
{
    y += 1024;
    dial += 1024;
    uint8_t packet[18] = {0, 4 | ((y & 31) << 3), (y >> 5) & 63, 0, 1,
                          8 | (left << 6) | (right << 4)};
    packet[16] = (uint8_t)dial;
    packet[17] = dial >> 8;
    memcpy(rc_usart_instance->recv_buff, packet, sizeof(packet));
    rc_usart_instance->received_size = sizeof(packet);
    RemoteControlRxCallback();
}

static void cycle(void)
{
    tick += 5;
    RobotCMDTask();
}

static void reset_operator(void)
{
    dbus(RC_SW_DOWN, RC_SW_MID, 0, 0);
    cycle();
    assert(robot_state == ROBOT_STOP && chassis_cmd_send.clear_fault_req);
    dbus(RC_SW_MID, RC_SW_MID, 0, 0);
    cycle();
    assert(robot_state == ROBOT_READY);
}

static void test_command_faults(void)
{
    chassis_fetch_data.all_wheels_online = chassis_fetch_data.is_stationary = 1;
    chassis_fetch_data.referee_online = chassis_fetch_data.power_mgmt_gimbal_out = 1;
    chassis_fetch_data.power_mgmt_chassis_out = 1;
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    assert(robot_state == ROBOT_STOP);
    reset_operator();
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    assert(chassis_cmd_send.vx == 5000);
    RejectControlInput();
    cycle();
    assert(robot_state == ROBOT_STOP && !chassis_cmd_send.clear_fault_req);
    reset_operator();
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    assert(chassis_cmd_send.vx == 5000);
    dbus(RC_SW_DOWN, RC_SW_MID, 661, 0);
    cycle();
    assert(robot_state == ROBOT_STOP && chassis_cmd_send.vx == 0 && !chassis_cmd_send.clear_fault_req);
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    assert(robot_state == ROBOT_STOP);
    reset_operator();
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    rc_usart_instance->received_size = 12;
    RemoteControlRxCallback();
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    assert(robot_state == ROBOT_STOP && chassis_cmd_send.vx == 0);
    reset_operator();
    dbus(RC_SW_UP, RC_SW_MID, 0, 400);
    cycle();
    assert(gripper_cmd_send.gripper_mode == GRIPPER_CLOSE);
    rc_daemon_instance->temp_count = 0;
    cycle();
    dbus(RC_SW_MID, RC_SW_MID, 0, 0);
    cycle();
    assert(robot_state == ROBOT_STOP && gripper_cmd_send.gripper_mode != GRIPPER_CLOSE);
    reset_operator();
    assert(gripper_cmd_send.gripper_mode != GRIPPER_CLOSE);
}

static void test_dock(void)
{
    dbus(RC_SW_DOWN, RC_SW_MID, 0, 0);
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    assert(robot_state == ROBOT_STOP);
    dbus(RC_SW_DOWN, 0, 0, 0);
    cycle();
    assert(!chassis_cmd_send.clear_fault_req);
    dbus(RC_SW_DOWN, RC_SW_MID, 0, 661);
    cycle();
    assert(!chassis_cmd_send.clear_fault_req);
    dbus(RC_SW_DOWN, RC_SW_MID, 0, 0);
    cycle();
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    assert(robot_state == ROBOT_STOP);
    reset_operator();
    dbus(RC_SW_UP, RC_SW_MID, 0, 400);
    cycle();
    sample.seat_left = 1;
    dbus(RC_SW_UP, RC_SW_MID, 0, -400);
    cycle();
    assert(DockDetected() && gripper_cmd_send.gripper_mode == GRIPPER_CLOSE);
    sample.seat_left = 0;
    for (int i = 0; i < 5; ++i)
        cycle();
    assert(DockDetected() && gripper_cmd_send.gripper_mode == GRIPPER_CLOSE);
    sample.dock_clear = 1;
    for (int i = 0; i < 4; ++i)
        cycle();
    assert(!DockDetected() && gripper_cmd_send.gripper_mode == GRIPPER_CLOSE);
    dbus(RC_SW_UP, RC_SW_MID, 0, 0);
    cycle();
    dbus(RC_SW_UP, RC_SW_MID, 0, -400);
    cycle();
    assert(gripper_cmd_send.gripper_mode == GRIPPER_OPEN);
    dbus(RC_SW_UP, RC_SW_MID, 0, 0);
    sample.lock_closed = 1;
    cycle();
    assert(gripper_cmd_send.gripper_mode == GRIPPER_ZERO_TORQUE);
    sample = (Heavy_Interlock_Input_s){0};
    gripper_fetch_data.enable_fault = 1;
    cycle();
    assert(robot_state == ROBOT_STOP && !gripper_cmd_send.reset_enable_fault);
    gripper_fetch_data.enable_fault = 0;
    reset_operator();
}

static void sample_cycles(int count)
{
    while (count--)
    {
        cycle();
    }
}

static void test_handover(void)
{
    chassis_fetch_data.all_wheels_online = chassis_fetch_data.is_stationary = 1;
    chassis_fetch_data.referee_online = chassis_fetch_data.power_mgmt_gimbal_out = 1;
    chassis_fetch_data.power_mgmt_shooter_out = 1;
    gripper_desired_hold_mode = GRIPPER_CLOSE;
    gantry_fetch_data.referenced = gantry_fetch_data.all_online = shoot_fetch_data.all_absent = 1;
    gripper_fetch_data.online = gripper_fetch_data.driver_enabled = gripper_fetch_data.error_state = 1;
    rc_data.rc.switch_left = RC_SW_UP;
    input_valid = 1;
#if !TEST_SHOOT
    unsigned start = registered;
    MonitorFBranch();
    assert(registered == start + 3);
    for (unsigned i = 0; i < 3; ++i)
    {
        CANInstance *can = &mock_can[start + i];
        assert(can->can_handle == &hcan1 && can->rx_id == 0x205 + i);
        CANDispatchRx(can, (uint8_t[8]){0}, 8, tick);
        sample_cycles(19);
        assert(!shoot_fetch_data.all_absent);
    }
    cycle();
    assert(shoot_fetch_data.all_absent);
#endif
    RobotCMDRequestStage(STAGE_CHECK_RELEASE);
    sample_cycles(4);
    assert(current_stage == STAGE_GRAB_CARRY);
    sample.seat_left = sample.seat_right = sample.lock_closed = sample.pilot_valid = 1;
    sample.load_transferred = sample.f_power_off_confirmed = sample.operator_stage_advance = 1;
    sample_cycles(3);
    assert(current_stage == STAGE_GRAB_CARRY);
    sample_cycles(1);
    assert(current_stage == STAGE_CHECK_RELEASE && !ReleaseAllowed());
    sample.gantry_motion_clear = 0;
    sample.g_branch_ok = sample.operator_release_permit = 1;
    gimbal_fetch_data.pitch_online = 1;
    sample_cycles(5);
    assert(ReleaseAllowed());
    gripper_fetch_data.position_rad = GRIPPER_CLOSE_POS_RAD;
    dbus(RC_SW_UP, RC_SW_MID, 500, 0);
    cycle();
    assert(gantry_cmd_send.gantry_mode == GANTRY_HOLD && !gantry_cmd_send.x_vel_aps);
#if TEST_MOUSE
    dbus(RC_SW_UP, RC_SW_DOWN, 0, 0);
#if TEST_VIDEO
    video_ms = tick;
    video_input[0].key[0].q = 1;
#else
    rc_ctrl[0].key[0].q = 1;
#endif
    cycle();
    assert(robot_state == ROBOT_READY && gantry_cmd_send.gantry_mode == GANTRY_HOLD && !gantry_cmd_send.x_vel_aps);
#endif
    dbus(RC_SW_UP, RC_SW_MID, 500, -400);
    cycle();
    assert(gripper_cmd_send.gripper_mode == GRIPPER_OPEN && !gantry_cmd_send.x_vel_aps);
    RobotCMDRequestStage(STAGE_HANDOVER_CONFIRM);
    sample_cycles(1);
    assert(current_stage == STAGE_CHECK_RELEASE);
    gripper_fetch_data.position_rad = GRIPPER_OPEN_POS_RAD;
    cycle();
    assert(!gantry_cmd_send.x_vel_aps);
    sample.gantry_motion_clear = 1;
    sample_cycles(4);
    assert(!gantry_cmd_send.x_vel_aps);
    dbus(RC_SW_UP, RC_SW_MID, 0, 0);
    cycle();
    dbus(RC_SW_UP, RC_SW_MID, 500, 0);
    cycle();
    assert(gantry_cmd_send.gantry_mode == GANTRY_MANUAL && gantry_cmd_send.x_vel_aps > 0);
    sample.gantry_motion_clear = 0;
    cycle();
    assert(!gantry_cmd_send.x_vel_aps);
    sample.operator_release_permit = 0;
    cycle();
    assert(robot_state == ROBOT_STOP && gripper_cmd_send.gripper_mode == GRIPPER_ZERO_TORQUE);
    sample.operator_release_permit = 1;
    sample_cycles(4);
    assert(robot_state == ROBOT_STOP);
    reset_operator();
    dbus(RC_SW_UP, RC_SW_MID, 0, -400);
    cycle();
    assert(gripper_cmd_send.gripper_mode == GRIPPER_OPEN);
    sample.gantry_stowed_locked = sample.gantry_motion_clear = 1;
    dbus(RC_SW_UP, RC_SW_MID, 0, 0);
    sample_cycles(4);
    RobotCMDRequestStage(STAGE_HANDOVER_CONFIRM);
    sample_cycles(1);
    assert(current_stage == STAGE_HANDOVER_CONFIRM);
    sample.operator_release_permit = 0;
    cycle();
    assert(robot_state == ROBOT_STOP && current_stage == STAGE_HANDOVER_CONFIRM);
    sample.operator_release_permit = 1;
    sample_cycles(4);
    reset_operator();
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
    sample.operator_release_permit = 0;
    sample_cycles(4);
    assert(current_stage == STAGE_HANDOVER_CONFIRM && robot_state == ROBOT_STOP);
    sample.operator_release_permit = 1;
    sample_cycles(4);
    assert(current_stage == STAGE_HANDOVER_CONFIRM);
    reset_operator();
    assert(current_stage == STAGE_MOUNTED_RUN);
    dbus(RC_SW_MID, RC_SW_MID, 550, 0);
    cycle();
    assert(chassis_cmd_send.vx == 5500);
    sample.gantry_power_off_confirmed = 0;
    cycle();
    sample.gantry_power_off_confirmed = 1;
    sample_cycles(4);
    assert(robot_state == ROBOT_STOP && chassis_cmd_send.vx == 0);
    reset_operator();
    sample.f_power_off_confirmed = shoot_fetch_data.all_absent = 0;
    sample.f_branch_ok = sample.speed_module_online = sample.operator_turret_arm = 1;
    shoot_fetch_data.all_online = 1;
    sample_cycles(4);
#if TEST_MOUSE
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
#endif
#if TEST_VIDEO
    chassis_fetch_data.referee_online = 0;
    assert(!MountedSafe());
    chassis_fetch_data.referee_online = 1;
#endif
#if !TEST_SHOOT
    assert(!FrictionRequested(0, 1));
#endif
    RobotCMDRequestStage(STAGE_UNMOUNT_PREP);
    sample_cycles(25);
    assert(current_stage == STAGE_UNMOUNT_PREP);
    sample.f_power_off_confirmed = shoot_fetch_data.all_absent = 1;
    sample_cycles(5);
    assert(!FBranchOff() && current_stage == STAGE_UNMOUNT_PREP);
    sample.f_branch_ok = 0;
    sample_cycles(4);
    assert(current_stage == STAGE_REACQUIRE && gantry_cmd_send.reset_session && gripper_cmd_send.reset_session);
    sample.gantry_stowed_locked = sample.gantry_power_off_confirmed = 0;
    gantry_fetch_data.all_absent = gripper_fetch_data.disable_confirmed = 0;
    gantry_fetch_data.all_online = 1;
    dbus(RC_SW_UP, RC_SW_MID, 500, -400);
    cycle();
    assert(gripper_cmd_send.gripper_mode != GRIPPER_OPEN && !gantry_cmd_send.x_vel_aps);
    sample.gantry_reference_valid = gantry_fetch_data.referenced = 1;
    sample_cycles(4);
    assert(gripper_cmd_send.gripper_mode != GRIPPER_OPEN);
    dbus(RC_SW_UP, RC_SW_MID, 0, 0);
    cycle();
    dbus(RC_SW_UP, RC_SW_MID, 500, -400);
    cycle();
    assert(gripper_cmd_send.gripper_mode == GRIPPER_OPEN && !gantry_cmd_send.x_vel_aps);
    gripper_fetch_data.driver_enabled = 1;
    dbus(RC_SW_UP, RC_SW_MID, 0, 0);
    cycle();
    dbus(RC_SW_UP, RC_SW_MID, 500, 0);
    cycle();
    assert(gantry_cmd_send.x_vel_aps > 0);
    dbus(RC_SW_UP, RC_SW_MID, 0, 400);
    cycle();
    assert(gripper_cmd_send.gripper_mode == GRIPPER_CLOSE && !gantry_cmd_send.x_vel_aps);
    dbus(RC_SW_MID, RC_SW_MID, 0, 0);
    RobotCMDRequestStage(STAGE_GRAB_CARRY);
    cycle();
    assert(current_stage == STAGE_REACQUIRE);
    sample.pickup_grip_confirmed = 1;
    sample_cycles(4);
    assert(current_stage == STAGE_REACQUIRE);
    RobotCMDRequestStage(STAGE_GRAB_CARRY);
    cycle();
    assert(current_stage == STAGE_GRAB_CARRY && !gantry_cmd_send.reset_session &&
           gripper_cmd_send.gripper_mode == GRIPPER_CLOSE);
    RobotCMDRequestStage(STAGE_CHECK_RELEASE);
    cycle();
    assert(current_stage == STAGE_GRAB_CARRY);
}

static void test_auto_mount(void)
{
    /* 验证 gantry.c 的 GANTRY_AUTO_POS 柔顺限流与 Z 两档对称反号前馈 */
    static DJIMotorInstance m[4];
    memset(m, 0, sizeof(m));
    for (int i = 0; i < 4; ++i)
    {
        m[i].session_rx_cnt = 10;
        m[i].last_rx_ms = tick;
        gantry_motors[i] = &m[i];
    }
    gantry_xl = &m[0];
    gantry_xr = &m[1];
    gantry_zl = &m[2];
    gantry_zr = &m[3];
    gantry_cmd_recv = (Gantry_Ctrl_Cmd_s){0};
    gantry_cmd_recv.gantry_mode = GANTRY_HOLD;
    gantry_cmd_recv.reference_valid = 0;
    GantryTask();
    gantry_cmd_recv.reference_valid = 1;
    GantryTask();
    assert(gantry_feedback_data.referenced);

    gantry_cmd_recv.gantry_mode = GANTRY_AUTO_POS;
    gantry_cmd_recv.x_target_mm = 100.0f;
    gantry_cmd_recv.z_target_mm = 50.0f;
    gantry_cmd_recv.x_compliance_scale = MOUNT_X_COMPLIANCE_SOFT;
    gantry_cmd_recv.z_load_state = 0;
    GantryTask();
    assert(fabsf(gantry_xl->motor_controller.speed_PID.MaxOut - GANTRY_X_SPEED_MAX_OUT * MOUNT_X_COMPLIANCE_SOFT) < 1e-2f);
    assert(fabsf(gantry_xr->motor_controller.speed_PID.MaxOut - gantry_xl->motor_controller.speed_PID.MaxOut) < 1e-2f);
    assert(fabsf(z_ff_left_current - GANTRY_Z_FF_EMPTY_CURRENT * GANTRY_Z_FF_SIGN) < 1e-2f);
    assert(fabsf(z_ff_right_current + z_ff_left_current) < 1e-2f);

    gantry_cmd_recv.z_load_state = 1;
    GantryTask();
    assert(fabsf(z_ff_left_current - GANTRY_Z_FF_LOADED_CURRENT * GANTRY_Z_FF_SIGN) < 1e-2f);
    assert(fabsf(z_ff_right_current + z_ff_left_current) < 1e-2f);

    /* 验证 S5 全流程与 RobotCMDTask / STAGE_CHECK_RELEASE 互锁协同 */
    AutoMountInit();
    current_stage = STAGE_GRAB_CARRY;
    returning_with_load = 0;
    dock_latched = 0;
    sample = (Heavy_Interlock_Input_s){0};
    sample.f_power_off_confirmed = 1;
    sample.g_branch_ok = 1;
    sample.operator_release_permit = 1;
    sample.gantry_motion_clear = 1;
    sample.gantry_reference_valid = 1;
    chassis_fetch_data.all_wheels_online = chassis_fetch_data.is_stationary = 1;
    chassis_fetch_data.referee_online = chassis_fetch_data.power_mgmt_gimbal_out = 1;
    chassis_fetch_data.power_mgmt_chassis_out = 1;
    gantry_fetch_data = (Gantry_Upload_Data_s){.online_mask = 0x0Fu, .all_online = 1, .referenced = 0};
    gripper_fetch_data = (Gripper_Upload_Data_s){.online = 1, .driver_enabled = 1, .error_state = 1, .position_rad = 0.5f};
    gimbal_fetch_data.pitch_online = 1;
    shoot_fetch_data.all_absent = 1;

    reset_operator();
    sample_cycles(4);
    assert(!RobotCMDStartAutoMount() && RobotCMDGetAutoMountFault() == AUTO_MOUNT_FAULT_PRECHECK);

    gantry_fetch_data.referenced = 1;
    dbus(RC_SW_UP, RC_SW_DOWN, 0, 0);
#if TEST_VIDEO
    video_ms = tick;
    memset(&video_input[0], 0, sizeof(video_input[0]));
#endif
    memset(&rc_ctrl[0].key[0], 0, sizeof(rc_ctrl[0].key[0]));
    cycle();
    assert(RobotCMDStartAutoMount() == 1u && AutoMountGetState() == AUTO_MOUNT_ALIGN_OPEN);

    uint8_t seen_spiral = 0, seen_overpress = 0, seen_release = 0, seen_retract = 0;
    uint8_t pocket_unpinned = 0, gimbal_locked = 0;
    for (int step = 0; step < 3500 && AutoMountIsActive(); ++step)
    {
#if TEST_VIDEO
        video_ms = tick;
#endif
        dbus(RC_SW_UP, RC_SW_DOWN, 0, 0);
        if (gimbal_locked)
        {
            sample.seat_left = sample.seat_right = sample.lock_closed = 1;
            sample.pilot_valid = sample.load_transferred = 1;
        }
        cycle();
        Heavy_AutoMount_State_e st = AutoMountGetState();
        if (st == AUTO_MOUNT_SPIRAL_SEARCH)
            seen_spiral = 1;
        if (st == AUTO_MOUNT_OVERPRESS_LOCK)
            seen_overpress = 1;
        if (st == AUTO_MOUNT_RELEASE_OPEN)
            seen_release = 1;
        if (st == AUTO_MOUNT_RETRACT_CLEAR)
            seen_retract = 1;

        if (gantry_cmd_send.gantry_mode == GANTRY_AUTO_POS)
        {
            gantry_fetch_data.x_pos_mm += (gantry_cmd_send.x_target_mm - gantry_fetch_data.x_pos_mm) * 0.035f;
            gantry_fetch_data.z_pos_mm += (gantry_cmd_send.z_target_mm - gantry_fetch_data.z_pos_mm) * 0.035f;
        }
        float gr_target = gripper_fetch_data.position_rad;
        if (gripper_cmd_send.gripper_mode == GRIPPER_OPEN)
            gr_target = GRIPPER_OPEN_POS_RAD;
        else if (gripper_cmd_send.gripper_mode == GRIPPER_CLOSE)
            gr_target = GRIPPER_CLOSE_POS_RAD;
        else if (gripper_cmd_send.gripper_mode == GRIPPER_MANUAL)
            gr_target = gripper_cmd_send.target_pos_rad;

        if (!pocket_unpinned)
        {
            if (gantry_fetch_data.x_pos_mm > MOUNT_X_STAND_MM + 6.0f &&
                gantry_fetch_data.z_pos_mm > MOUNT_Z_STAND_MM + 4.0f)
                pocket_unpinned = 1;
            else if (gr_target > 0.72f)
                gr_target = 0.72f;
        }
        float prev_gr = gripper_fetch_data.position_rad;
        gripper_fetch_data.position_rad += (gr_target - gripper_fetch_data.position_rad) * 0.08f;
        gripper_fetch_data.velocity_rad_s = (gripper_fetch_data.position_rad - prev_gr) / 0.005f;

        if (!gimbal_locked && gripper_desired_hold_mode == GRIPPER_CLOSE &&
            gantry_fetch_data.z_pos_mm <= MOUNT_Z_DOCK_MM - 2.0f &&
            fabsf(gantry_fetch_data.x_pos_mm - MOUNT_X_DOCK_MM) <= 10.0f)
            gimbal_locked = 1;
    }

    assert(RobotCMDGetAutoMountState() == AUTO_MOUNT_DONE);
    assert(RobotCMDGetAutoMountFault() == AUTO_MOUNT_FAULT_NONE);
    assert(current_stage == STAGE_CHECK_RELEASE);
    assert(seen_spiral && seen_overpress && seen_release && seen_retract);
    assert(fabsf(gantry_fetch_data.x_pos_mm - MOUNT_X_CLEAR_MM) <= MOUNT_POS_TOL_MM);
    assert(fabsf(gantry_fetch_data.z_pos_mm - MOUNT_Z_CLEAR_MM) <= MOUNT_POS_TOL_MM);

    /* 验证搬运期操作手手动拨杆/摇杆接管立即中止且维持 GRIPPER_CLOSE 不坠落 */
    current_stage = STAGE_GRAB_CARRY;
    returning_with_load = 0;
    dock_latched = 0;
    sample.seat_left = sample.seat_right = sample.lock_closed = sample.pilot_valid = sample.load_transferred = 0;
    sample.dock_clear = 1;
    sample_cycles(4);
    AutoMountResetToIdle();
    gantry_fetch_data.x_pos_mm = 0.0f;
    gantry_fetch_data.z_pos_mm = 0.0f;
    gripper_fetch_data.position_rad = GRIPPER_OPEN_POS_RAD;
    dbus(RC_SW_UP, RC_SW_DOWN, 0, 0);
#if TEST_VIDEO
    video_ms = tick;
#endif
    cycle();
    assert(RobotCMDStartAutoMount() == 1u);
    while (AutoMountGetState() != AUTO_MOUNT_CARRY_TO_DOCK)
    {
#if TEST_VIDEO
        video_ms = tick;
#endif
        dbus(RC_SW_UP, RC_SW_DOWN, 0, 0);
        cycle();
        if (gantry_cmd_send.gantry_mode == GANTRY_AUTO_POS)
        {
            gantry_fetch_data.x_pos_mm += (gantry_cmd_send.x_target_mm - gantry_fetch_data.x_pos_mm) * 0.04f;
            gantry_fetch_data.z_pos_mm += (gantry_cmd_send.z_target_mm - gantry_fetch_data.z_pos_mm) * 0.04f;
        }
        float gr_target = gripper_fetch_data.position_rad;
        if (gripper_cmd_send.gripper_mode == GRIPPER_OPEN)
            gr_target = GRIPPER_OPEN_POS_RAD;
        else if (gripper_cmd_send.gripper_mode == GRIPPER_CLOSE)
            gr_target = GRIPPER_CLOSE_POS_RAD;
        else if (gripper_cmd_send.gripper_mode == GRIPPER_MANUAL)
            gr_target = gripper_cmd_send.target_pos_rad;
        float prev_gr = gripper_fetch_data.position_rad;
        gripper_fetch_data.position_rad += (gr_target - gripper_fetch_data.position_rad) * 0.1f;
        gripper_fetch_data.velocity_rad_s = (gripper_fetch_data.position_rad - prev_gr) / 0.005f;
    }
    dbus(RC_SW_UP, RC_SW_MID, 300, 0);
    cycle();
    assert(RobotCMDGetAutoMountState() == AUTO_MOUNT_FAULT);
    assert(RobotCMDGetAutoMountFault() == AUTO_MOUNT_FAULT_OPERATOR_ABORT);
    assert(gripper_desired_hold_mode == GRIPPER_CLOSE && gripper_cmd_send.gripper_mode == GRIPPER_CLOSE);
}

#if TEST_DUAL
static void test_dual(void)
{
    static DaemonInstance feedback, command;
    RobotCMDInit();
    ChassisInit();
    test_input();
    cmd_can_comm->comm_daemon = &feedback;
    chassis_can_comm->comm_daemon = &command;
    assert(cmd_can_comm->can_ins->can_handle == &hcan2 && chassis_can_comm->can_ins->can_handle == &hcan1);
    for (int i = 0; i < 4; ++i)
    {
        wheel_motors[i]->session_rx_cnt = 10;
        wheel_motors[i]->last_rx_ms = tick;
    }
    ChassisTask();
    assert(chassis_fault_latched);
    dbus(RC_SW_DOWN, RC_SW_MID, 0, 0);
    cycle();
    ChassisTask();
    assert(!chassis_fault_latched && chassis_cmd_recv.clear_fault_req);
    dbus(RC_SW_MID, RC_SW_MID, 0, 0);
    cycle();
    ChassisTask();
    assert(robot_state == ROBOT_READY);
    dbus(RC_SW_MID, RC_SW_MID, 500, 0);
    cycle();
    ChassisTask();
    assert(chassis_cmd_recv.vx == 5000 && motor_rf->stop_flag == MOTOR_ENALBED);
    tick += BOARD_LINK_MAX_AGE_MS + 1;
    for (int i = 0; i < 4; ++i)
        wheel_motors[i]->last_rx_ms = tick;
    chassis_cmd_recv.clear_fault_req = 1;
    ChassisTask();
    assert(!chassis_cmd_recv.clear_fault_req && chassis_fault_latched && motor_rf->stop_flag == MOTOR_STOP);
    cycle();
    assert(robot_state == ROBOT_STOP && !chassis_cmd_send.vx);
    puts("PASS: dual-board CAN round trip, stale commands and fault latch");
}
#endif

int main(void)
{
#if TEST_DUAL
    test_dual();
    return 0;
#endif
    test_power();
    test_feedback();
    test_position_recovery();
    test_link();
    test_disable();
    test_input();
    test_chassis();
    test_command_faults();
    test_dock();
    test_handover();
    test_auto_mount();
    printf("PASS: power, CAN, DM, serial, interlocks, rearm, S5-auto-mount (mouse=%d video=%d shoot=%d sync=%d)\n", TEST_MOUSE, TEST_VIDEO, TEST_SHOOT, TEST_SYNC);
    return 0;
}
