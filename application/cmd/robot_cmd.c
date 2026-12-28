/**
 * @file robot_cmd.c
 * @brief RMUL 2027 重装机器人核心决策与 CAN 分阶段调度应用 (单 A 板 ONE_BOARD)
 *        - 严格遵循跃鹿框架 Pub/Sub 解耦规范, 不直接包含其他 app 头文件
 *        - 按《RMUL2027重装_CAN分阶段调度与四轮同总线方案.md》管理分阶段 CAN 发送许可与安全互锁
 *        - 遥控器映射清晰安全: 离线或左拨杆下强制进入 ROBOT_STOP
 */

#include "robot_def.h"
#include "robot_cmd.h"
#include "auto_mount.h"
#include "interlock_gpio.h"
#include <math.h>
#include <stdlib.h>
#include "remote_control.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bsp_can.h"
#include "bsp_log.h"
#include <string.h>

#if HEAVY_ENABLE_VISION
#include "master_process.h"
static Vision_Recv_s *vision_recv_data;
#endif

#define RC_STICK_DEADBAND 20
#define RC_MAX_VALUE 660.0f

static RC_ctrl_t rc_data;
static uint8_t input_valid;
static uint8_t reset_required = 1;
static uint8_t reset_held;
static uint8_t can1_recovering;
static uint8_t friction_enabled;
static uint8_t trigger_released;
static uint8_t stage_advance_edge, unmount_edge;
static uint32_t stage_started_ms;

/* Pub/Sub 及双板 CANComm 句柄 */
#ifdef GIMBAL_BOARD
#include "can_comm.h"
static CANCommInstance *cmd_can_comm;
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;
static Subscriber_t *chassis_feed_sub;
#endif
static Publisher_t *gantry_cmd_pub;
static Subscriber_t *gantry_feed_sub;
static Publisher_t *gripper_cmd_pub;
static Subscriber_t *gripper_feed_sub;
static Publisher_t *gimbal_cmd_pub;
static Subscriber_t *gimbal_feed_sub;
static Publisher_t *shoot_cmd_pub;
static Subscriber_t *shoot_feed_sub;

/* 控制命令与反馈缓存 */
static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static Chassis_Upload_Data_s chassis_fetch_data;

static Gantry_Ctrl_Cmd_s gantry_cmd_send;
static Gantry_Upload_Data_s gantry_fetch_data;

static Gripper_Ctrl_Cmd_s gripper_cmd_send;
static Gripper_Upload_Data_s gripper_fetch_data;

static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;

static Shoot_Ctrl_Cmd_s shoot_cmd_send;
static Shoot_Upload_Data_s shoot_fetch_data;

/* 整车状态、阶段状态机与独立互锁量 */
static Robot_Status_e robot_state = ROBOT_STOP;
static Heavy_Stage_e current_stage = STAGE_GRAB_CARRY;
static Heavy_Stage_e requested_stage = STAGE_GRAB_CARRY;
static uint8_t stage_request_pending = 0;

static Heavy_Interlock_Input_s interlock_in;
static uint8_t dock_latched, returning_with_load, raw_gantry_off;
static uint8_t raw_stowed, raw_gripped;
static uint8_t motion_armed, pickup_opened, pickup_closed;
static uint8_t open_held, close_held;
#if HEAVY_ENABLE_AUTO_MOUNT && !HEAVY_ENABLE_MOUSE_KEY
static uint32_t auto_mount_rc_hold_start_ms = 0;
static uint8_t auto_mount_rc_trigger_latched = 0;
#endif
#if HEAVY_ENABLE_AUTO_MOUNT && HEAVY_ENABLE_MOUSE_KEY
static uint8_t auto_mount_key_trigger_latched = 0;
#endif
#if !HEAVY_ENABLE_SHOOT
static volatile uint32_t last_f_activity_ms;
static void ObserveFBranch(CANInstance *can)
{
    last_f_activity_ms = can->last_rx_ms;
}

static void MonitorFBranch(void)
{
    const uint8_t ids[] = {SHOOT_FRIC_L_CAN_ID, SHOOT_FRIC_R_CAN_ID, SHOOT_LOADER_CAN_ID};
    last_f_activity_ms = HAL_GetTick();
    for (size_t i = 0; i < sizeof(ids); ++i)
    {
        CAN_Init_Config_s config = {.can_handle = &hcan1, .rx_id = 0x200u + ids[i],
                                    .can_module_callback = ObserveFBranch};
        CANRegister(&config);
    }
}
#endif
static gripper_mode_e gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;

/* 会话重置一次性标志(由阶段切换触发, 推完一帧即清零) */
static uint8_t pending_reset_gantry = 0;
static uint8_t pending_reset_gripper = 0;
static uint8_t pending_reset_gimbal = 0;
static uint8_t pending_reset_shoot = 0;

__attribute__((weak)) void HeavyHardwareInterlockUpdate(Heavy_Interlock_Input_s *in)
{
    ReadInterlockPins(in);
}

/* 许可连续四个控制周期为真才生效，失效立即撤销。每次从全零样本开始。 */
static void SampleInterlocks(void)
{
    static uint8_t stable[sizeof(Heavy_Interlock_Input_s)];
    Heavy_Interlock_Input_s raw = {0};
    HeavyHardwareInterlockUpdate(&raw);
    uint8_t was_advance = interlock_in.operator_stage_advance;
    uint8_t was_unmount = interlock_in.operator_unmount_req;
    for (size_t i = 0; i < sizeof(raw); ++i)
    {
        if (((const uint8_t *)&raw)[i] != 1u)
            stable[i] = 0;
        else if (stable[i] < 4u)
            ++stable[i];
        ((uint8_t *)&interlock_in)[i] = stable[i] >= 4u;
    }
    // 危险输入立即生效，解除必须有独立稳定的正向确认。
    if (raw.seat_left || raw.seat_right || raw.lock_closed || raw.pilot_valid || raw.load_transferred)
    {
        dock_latched = 1;
        stable[offsetof(Heavy_Interlock_Input_s, dock_clear)] = interlock_in.dock_clear = 0;
    }
    else if (interlock_in.dock_clear)
        dock_latched = returning_with_load = 0;
    if (raw.f_branch_ok)
        stable[offsetof(Heavy_Interlock_Input_s, f_power_off_confirmed)] = interlock_in.f_power_off_confirmed = 0;
    if (raw.f_power_off_confirmed)
        stable[offsetof(Heavy_Interlock_Input_s, f_branch_ok)] = interlock_in.f_branch_ok = 0;
    raw_gantry_off = raw.gantry_power_off_confirmed;
    raw_stowed = raw.gantry_stowed_locked;
    raw_gripped = raw.pickup_grip_confirmed;
    stage_advance_edge = interlock_in.operator_stage_advance && !was_advance;
    unmount_edge = interlock_in.operator_unmount_req && !was_unmount;
}

static void DisarmFriction(void)
{
    friction_enabled = 0;
    trigger_released = 0;
}

static uint8_t OperatorReady(void)
{
    return input_valid && !reset_required && (switch_is_mid(rc_data.rc.switch_left) || switch_is_up(rc_data.rc.switch_left));
}

static uint8_t ControlsNeutral(void)
{
    uint16_t keys;
    memcpy(&keys, &rc_data.key[KEY_PRESS], sizeof(keys));
    return abs(rc_data.rc.rocker_l_) <= RC_STICK_DEADBAND &&
           abs(rc_data.rc.rocker_l1) <= RC_STICK_DEADBAND &&
           abs(rc_data.rc.rocker_r_) <= RC_STICK_DEADBAND &&
           abs(rc_data.rc.rocker_r1) <= RC_STICK_DEADBAND &&
           abs(rc_data.rc.dial) <= RC_STICK_DEADBAND && !keys &&
           !rc_data.mouse.press_l && !rc_data.mouse.press_r &&
           !rc_data.mouse.x && !rc_data.mouse.y && !rc_data.mouse.z;
}

static void RequireReset(void)
{
    reset_required = 1;
    motion_armed = pickup_opened = pickup_closed = 0;
    open_held = close_held = 0;
    reset_held = 0;
#if HEAVY_ENABLE_AUTO_MOUNT && !HEAVY_ENABLE_MOUSE_KEY
    auto_mount_rc_hold_start_ms = 0;
    auto_mount_rc_trigger_latched = 0;
#endif
#if HEAVY_ENABLE_AUTO_MOUNT && HEAVY_ENABLE_MOUSE_KEY
    auto_mount_key_trigger_latched = 0;
#endif
    AutoMountAbort(AUTO_MOUNT_FAULT_SAFETY_STOP);
    gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;
    DisarmFriction();
}

/* 急停立即生效。恢复必须先有有效下档，再以中档、操纵量归零重新接管。 */
static void UpdateOperatorReset(void)
{
    if (!input_valid)
        RequireReset();
    else if (switch_is_down(rc_data.rc.switch_left))
    {
        RequireReset();
        reset_held = ControlsNeutral();
    }
    else if (reset_required)
    {
        if (reset_held && switch_is_mid(rc_data.rc.switch_left) && ControlsNeutral())
            reset_required = 0;
        reset_held = 0;
    }
}

static uint8_t LoadSecured(void)
{
    return interlock_in.seat_left && interlock_in.seat_right && interlock_in.lock_closed &&
           interlock_in.pilot_valid && interlock_in.load_transferred;
}

static uint8_t BusHealthy(void)
{
    const CAN_Bus_Status_s *bus = CANGetBusStatus(&hcan1);
    return !can1_recovering && !bus->bus_off && !bus->error_passive && !chassis_fetch_data.can2_bus_off &&
           !chassis_fetch_data.fault_latched && chassis_fetch_data.all_wheels_online;
}

static uint8_t GimbalAuthorized(void)
{
    return interlock_in.g_branch_ok && (!HEAVY_ENABLE_REFEREE ||
           (chassis_fetch_data.referee_online && chassis_fetch_data.power_mgmt_gimbal_out));
}

static uint8_t FBranchOff(void)
{
    return interlock_in.f_power_off_confirmed && !interlock_in.f_branch_ok && shoot_fetch_data.all_absent;
}

/* 出现对接迹象后只能通过检查阶段松爪，避免留在抓取阶段绕过许可。 */
static uint8_t DockDetected(void)
{
    return dock_latched;
}

static uint8_t GripperReady(void)
{
    return gripper_fetch_data.online && gripper_fetch_data.driver_enabled &&
           gripper_fetch_data.error_state == 1u && !gripper_fetch_data.enable_fault;
}

static uint8_t TransferPermitted(void)
{
    if (!LoadSecured() || !BusHealthy() || !FBranchOff() || !chassis_fetch_data.is_stationary ||
        !interlock_in.operator_release_permit || raw_gantry_off ||
        !gantry_fetch_data.all_online || gantry_fetch_data.sync_fault ||
        (HEAVY_ENABLE_GANTRY_SYNC && !gantry_fetch_data.referenced))
        return 0;
    if (current_stage == STAGE_REACQUIRE)
        return !pending_reset_gantry && gantry_fetch_data.referenced && interlock_in.gantry_reference_valid;
    return current_stage == STAGE_CHECK_RELEASE && !pending_reset_gimbal &&
           GimbalAuthorized() && gimbal_fetch_data.pitch_online;
}

static uint8_t ReleaseAllowed(void)
{
    // 反向接取时驱动器已禁能，显式开爪允许启动限次使能；接近仍需新的位置反馈。
    return TransferPermitted() && (current_stage == STAGE_REACQUIRE || GripperReady());
}

static uint8_t OpenConfirmed(void)
{
    return gripper_desired_hold_mode == GRIPPER_OPEN && GripperReady() &&
           fabsf(gripper_fetch_data.position_rad - GRIPPER_OPEN_POS_RAD) <= GRIPPER_OPEN_TOLERANCE_RAD;
}

static void FillAutoMountInput(AutoMount_Input_s *in)
{
    in->now_ms = HAL_GetTick();
    in->current_stage = current_stage;
    in->gantry = &gantry_fetch_data;
    in->gripper = &gripper_fetch_data;
    in->chassis_stationary = chassis_fetch_data.is_stationary;
    in->load_secured = LoadSecured();
    in->release_allowed = ReleaseAllowed();
    in->open_confirmed = OpenConfirmed();
    in->gripper_ready = GripperReady();
    in->motion_armed = motion_armed;
    in->gantry_motion_clear = interlock_in.gantry_motion_clear;
    in->raw_gantry_off = raw_gantry_off;
    in->raw_stowed = raw_stowed;
    in->dock_detected = DockDetected();
}

static uint8_t RunAutoMountStep(void)
{
    AutoMount_Input_s am_in;
    AutoMount_Action_s am_action;
    FillAutoMountInput(&am_in);
    if (!AutoMountStep(&am_in, &chassis_cmd_send, &gantry_cmd_send, &gripper_cmd_send,
                       &gripper_desired_hold_mode, &am_action))
        return 0u;
    if (am_action.request_check_release)
        RobotCMDRequestStage(STAGE_CHECK_RELEASE);
    return 1u;
}

static uint8_t MountedSafe(void)
{
    return LoadSecured() && BusHealthy() && GimbalAuthorized() && gimbal_fetch_data.pitch_online &&
           interlock_in.gantry_stowed_locked && interlock_in.gantry_power_off_confirmed &&
           gantry_fetch_data.all_absent && gripper_fetch_data.disable_confirmed &&
           !gripper_fetch_data.driver_enabled && !gripper_fetch_data.disable_fault;
}

/* 切换输入源、失联、撤销许可和阶段切换后均要求先释放再操作。 */
static uint8_t FrictionRequested(uint8_t mouse, uint8_t pressed)
{
    static uint8_t last_source;
    if (mouse != last_source)
        DisarmFriction();
    last_source = mouse;
    if (!HEAVY_ENABLE_SHOOT || !MountedSafe() || !interlock_in.f_branch_ok || interlock_in.f_power_off_confirmed ||
        !interlock_in.speed_module_online || !interlock_in.operator_turret_arm ||
        !shoot_fetch_data.all_online || (HEAVY_ENABLE_REFEREE &&
        (!chassis_fetch_data.referee_online || !chassis_fetch_data.power_mgmt_shooter_out)))
    {
        DisarmFriction();
        return 0;
    }
    if (!pressed)
    {
        trigger_released = 1;
        if (!mouse)
            friction_enabled = 0;
    }
    else if (trigger_released)
    {
        trigger_released = 0;
        friction_enabled = !friction_enabled;
    }
    return friction_enabled;
}

static int16_t ApplyStickDeadband(int16_t raw)
{
    if (raw > RC_STICK_DEADBAND || raw < -RC_STICK_DEADBAND)
        return raw;
    return 0;
}

/**
 * @brief 根据当前阶段下发 CAN 分组发送许可 (先断后合, 防止 CAN1 八台同发拥堵)
 */
static void ApplyCanStagePolicy(Heavy_Stage_e stage)
{
    /* CAN2 固定段四轮始终在线 */
    DJIMotorSetGroupTxPermit(DJI_GROUP_CAN2_200, HEAVY_ENABLE_CHASSIS ? 1u : 0u);

    switch (stage)
    {
    case STAGE_REACQUIRE:
    case STAGE_GRAB_CARRY:
        /* CAN1: 仅龙门架 0x200; 禁止发上装 0x1FF */
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_1FF, 0u);
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_200, HEAVY_ENABLE_GANTRY ? 1u : 0u);
        break;

    case STAGE_CHECK_RELEASE:
        /* CAN1: 龙门架 0x200 + 上装 0x1FF (四槽零输出, 仅校验 GM6020 0x208) */
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_200, HEAVY_ENABLE_GANTRY ? 1u : 0u);
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_1FF, HEAVY_ENABLE_GIMBAL ? 1u : 0u);
        break;

    case STAGE_HANDOVER_CONFIRM:
        /* CAN1: 停发龙门架 0x200 并等待 0x201~0x204 消失; 保留 0x1FF 零输出保活 0x208 */
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_200, 0u);
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_1FF, HEAVY_ENABLE_GIMBAL ? 1u : 0u);
        break;

    case STAGE_MOUNTED_RUN:
        /* CAN1: 仅发上装 0x1FF 控 U5/U6/U7 + GM6020; 严禁发龙门架 0x200 */
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_200, 0u);
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_1FF, (HEAVY_ENABLE_GIMBAL || HEAVY_ENABLE_SHOOT) ? 1u : 0u);
        break;

    case STAGE_UNMOUNT_PREP:
        /* 反向拆卸: 停上装输出、等待三台云台 C620 退网后再切回抓取阶段 */
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_200, 0u);
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_1FF, HEAVY_ENABLE_GIMBAL ? 1u : 0u);
        break;

    default:
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_200, 0u);
        DJIMotorSetGroupTxPermit(DJI_GROUP_CAN1_1FF, 0u);
        break;
    }
}

static void EnterStage(Heavy_Stage_e next_stage)
{
    if (next_stage == current_stage)
        return;

    /* 切换前清理 CAN1 过期发送邮箱与旧目标 */
    CANAbortTxMailboxes(&hcan1);

    motion_armed = 0;
    if (next_stage == STAGE_GRAB_CARRY)
        returning_with_load = 1;
    else if (next_stage == STAGE_REACQUIRE)
    {
        pickup_opened = pickup_closed = 0;
        pending_reset_gantry = 1;
        pending_reset_gripper = 1;
        gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;
    }
    else if (next_stage == STAGE_CHECK_RELEASE)
    {
        pending_reset_gimbal = 1;
    }
    else if (next_stage == STAGE_MOUNTED_RUN)
    {
        pending_reset_shoot = 1;
        gimbal_cmd_send.pitch_ref_deg = gimbal_fetch_data.pitch_angle_deg;
    }

    if (next_stage != STAGE_CHECK_RELEASE)
    {
        if (AutoMountIsActive())
            AutoMountAbort(AUTO_MOUNT_FAULT_SAFETY_STOP);
        else if (AutoMountGetState() == AUTO_MOUNT_DONE)
            AutoMountResetToIdle();
    }

    DisarmFriction();
    stage_started_ms = HAL_GetTick();
    current_stage = next_stage;
    ApplyCanStagePolicy(current_stage);
    LOGINFO("[cmd] stage -> %d", (int)current_stage);
}

/**
 * @brief 分阶段状态机与独立互锁判定 (对齐方案第 2 节转移条件)
 */
static void UpdateStageMachine(void)
{
    uint8_t advance = stage_advance_edge || HEAVY_ENABLE_AUTO_HANDOVER;
    uint8_t unmount = unmount_edge;
    uint8_t finish_pickup = stage_advance_edge;
    if (stage_request_pending)
    {
        stage_request_pending = 0;
        if ((current_stage == STAGE_GRAB_CARRY && requested_stage == STAGE_CHECK_RELEASE) ||
            (current_stage == STAGE_CHECK_RELEASE && requested_stage == STAGE_HANDOVER_CONFIRM))
            advance = 1;
        if (current_stage == STAGE_REACQUIRE && requested_stage == STAGE_GRAB_CARRY)
            finish_pickup = 1;
        if (current_stage == STAGE_MOUNTED_RUN && requested_stage == STAGE_UNMOUNT_PREP)
            unmount = 1;
    }

    if (!OperatorReady() || !BusHealthy() || !chassis_fetch_data.is_stationary)
        return;

    uint8_t observed = HAL_GetTick() - stage_started_ms >= MOTOR_ABSENT_CONFIRM_MS;
    switch (current_stage)
    {
    case STAGE_GRAB_CARRY:
        if (advance && !returning_with_load && LoadSecured() && FBranchOff() && !raw_gantry_off &&
            gantry_fetch_data.all_online && !gantry_fetch_data.sync_fault && GripperReady() &&
            (!HEAVY_ENABLE_GANTRY_SYNC || gantry_fetch_data.referenced) &&
            gripper_desired_hold_mode == GRIPPER_CLOSE)
            EnterStage(STAGE_CHECK_RELEASE);
        break;

    case STAGE_CHECK_RELEASE:
        if (advance && ReleaseAllowed() && OpenConfirmed() && interlock_in.gantry_stowed_locked &&
            interlock_in.gantry_motion_clear)
            EnterStage(STAGE_HANDOVER_CONFIRM);
        break;

    case STAGE_HANDOVER_CONFIRM:
        if (observed && MountedSafe() && FBranchOff() && interlock_in.operator_release_permit && ControlsNeutral())
            EnterStage(STAGE_MOUNTED_RUN);
        break;

    case STAGE_MOUNTED_RUN:
        if (unmount)
            EnterStage(STAGE_UNMOUNT_PREP);
        break;

    case STAGE_UNMOUNT_PREP:
        if (observed && FBranchOff() && LoadSecured() && gripper_fetch_data.disable_confirmed &&
            !gripper_fetch_data.driver_enabled && !gripper_fetch_data.disable_fault)
            EnterStage(STAGE_REACQUIRE);
        break;

    case STAGE_REACQUIRE:
        if (finish_pickup && TransferPermitted() && pickup_closed && GripperReady() &&
            gripper_desired_hold_mode == GRIPPER_CLOSE && interlock_in.pickup_grip_confirmed &&
            ControlsNeutral())
            EnterStage(STAGE_GRAB_CARRY);
        break;

    default:
        input_valid = 0;
        break;
    }
}

static void SetSafeStopOutputs(void)
{
    robot_state = ROBOT_STOP;
    DisarmFriction();

    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    /* 故障或掉线造成的被动停机不能代替操作手主动复位。 */
    chassis_cmd_send.clear_fault_req = input_valid && reset_held && switch_is_down(rc_data.rc.switch_left);
    gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;

    gantry_cmd_send.x_vel_aps = 0.0f;
    gantry_cmd_send.z_vel_aps = 0.0f;
    gantry_cmd_send.x_compliance_scale = 1.0f;
    gantry_cmd_send.z_ff_enable = 0u;
    gantry_cmd_send.z_load_state = 0u;
    uint8_t handling = current_stage == STAGE_GRAB_CARRY || current_stage == STAGE_CHECK_RELEASE ||
                       current_stage == STAGE_REACQUIRE;
    gantry_cmd_send.gantry_mode = handling ? GANTRY_ZERO_FORCE : GANTRY_POWER_OFF;

    gripper_cmd_send.gripper_mode = handling ? GRIPPER_ZERO_TORQUE : GRIPPER_TX_OFF;
    gripper_cmd_send.kp = GRIPPER_DEFAULT_KP;
    gripper_cmd_send.kd = GRIPPER_DEFAULT_KD;
    gripper_cmd_send.target_torque_nm = 0.0f;
    AutoMountAbort(AUTO_MOUNT_FAULT_SAFETY_STOP);

    gimbal_cmd_send.gimbal_mode = (current_stage == STAGE_GRAB_CARRY) ? GIMBAL_OFFLINE : GIMBAL_ZERO_FORCE;

    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
}

static void RequestGripper(uint8_t open, uint8_t close)
{
    // 许可恢复后不补执行此前被拒绝的动作。
    if (open && !close && !open_held &&
        (current_stage == STAGE_GRAB_CARRY ? !DockDetected() : ReleaseAllowed()))
        gripper_desired_hold_mode = GRIPPER_OPEN;
    if (close && !open && !close_held &&
        (current_stage != STAGE_REACQUIRE || (TransferPermitted() && pickup_opened && OpenConfirmed())))
        gripper_desired_hold_mode = GRIPPER_CLOSE;
    open_held = open;
    close_held = close;
}

/**
 * @brief 遥控器输入映射 (左拨杆为主安全/模式开关, 右拨杆为子模式)
 *        左下或遥控离线 -> 全车急停安全态
 *        左中           -> 底盘常规驾驶 (交接/检查期强制驻车保持) + 图传舵机调节
 *        左上           -> 按当前阶段控制机构:
 *                          抓取/检查期: 右上=精对位行驶, 右中=龙门架X/Z(右竖/左竖)+DM夹爪(拨轮),
 *                                       右下(未开键鼠)=S5自动装头模式(摇杆回中+拨轮上推0.5s启动; 拨轮下拉或动摇杆立即中止接管)
 *                          装好运行期:   底盘行驶 + 云台俯仰(左竖) + 发射(右中开摩擦轮, 拨轮上拨发弹)
 */
static void RemoteControlSet(void)
{
    if (!OperatorReady())
    {
        SetSafeStopOutputs();
        return;
    }

    robot_state = ROBOT_READY;
    chassis_cmd_send.clear_fault_req = 0u;

    int16_t rx = ApplyStickDeadband(rc_data.rc.rocker_r_);
    int16_t ry = ApplyStickDeadband(rc_data.rc.rocker_r1);
    int16_t lx = ApplyStickDeadband(rc_data.rc.rocker_l_);
    int16_t ly = ApplyStickDeadband(rc_data.rc.rocker_l1);
    int16_t dial = ApplyStickDeadband(rc_data.rc.dial);

    /* 默认安全清零, 再按阶段与拨杆赋予许可 */
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    gantry_cmd_send.x_vel_aps = 0.0f;
    gantry_cmd_send.z_vel_aps = 0.0f;
    gantry_cmd_send.x_compliance_scale = 1.0f;
    gantry_cmd_send.z_ff_enable = 0u;
    gantry_cmd_send.z_load_state = 0u;
    gripper_cmd_send.kp = GRIPPER_DEFAULT_KP;
    gripper_cmd_send.kd = GRIPPER_DEFAULT_KD;
    gripper_cmd_send.target_torque_nm = 0.0f;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 2.0f;

    uint8_t sticks_neutral = (rx == 0 && ry == 0 && lx == 0 && ly == 0);
#if HEAVY_ENABLE_AUTO_MOUNT && !HEAVY_ENABLE_MOUSE_KEY
    if (!(switch_is_up(rc_data.rc.switch_left) && switch_is_down(rc_data.rc.switch_right)) || dial <= 200)
    {
        auto_mount_rc_hold_start_ms = 0u;
        if (dial <= 200)
            auto_mount_rc_trigger_latched = 0u;
    }
#endif
    if (AutoMountIsActive())
    {
        uint8_t allow_auto_switch = switch_is_up(rc_data.rc.switch_left) && switch_is_down(rc_data.rc.switch_right);
        if (!allow_auto_switch || !sticks_neutral || dial < -300)
        {
            AutoMountAbort(AUTO_MOUNT_FAULT_OPERATOR_ABORT);
        }
    }

    /* 图传/云台 20KG PWM 舵机在左中档由侧边拨轮微调俯仰视角 */
    if (switch_is_mid(rc_data.rc.switch_left) && dial != 0)
    {
        gimbal_cmd_send.cam_servo_deg += (float)dial * 0.0005f;
        LIMIT_MIN_MAX(gimbal_cmd_send.cam_servo_deg, CAM_SERVO_MIN_ANGLE_DEG, CAM_SERVO_MAX_ANGLE_DEG);
    }

    switch (current_stage)
    {
    case STAGE_GRAB_CARRY:
        gimbal_cmd_send.gimbal_mode = GIMBAL_OFFLINE;
        if (switch_is_mid(rc_data.rc.switch_left))
        {
            /* 常规搬运驾驶: 龙门架保持零速, 夹爪维持当前抓持状态 */
            chassis_cmd_send.chassis_mode = CHASSIS_DRIVE;
            chassis_cmd_send.vx = 10.0f * (float)ry;
            chassis_cmd_send.vy = -10.0f * (float)rx;
            chassis_cmd_send.wz = -10.0f * (float)lx;
            gantry_cmd_send.gantry_mode = GANTRY_HOLD;
            gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
        }
        else if (switch_is_up(rc_data.rc.switch_left))
        {
            if (switch_is_up(rc_data.rc.switch_right))
            {
                /* 工作台低速精对位 */
                chassis_cmd_send.chassis_mode = CHASSIS_FINE_ALIGN;
                chassis_cmd_send.vx = 10.0f * (float)ry;
                chassis_cmd_send.vy = -10.0f * (float)rx;
                chassis_cmd_send.wz = -10.0f * (float)lx;
                gantry_cmd_send.gantry_mode = GANTRY_HOLD;
                gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
            }
#if HEAVY_ENABLE_AUTO_MOUNT && !HEAVY_ENABLE_MOUSE_KEY
            else if (switch_is_down(rc_data.rc.switch_right))
            {
                /* S5 自动装头挡位: 摇杆回中并长推拨轮 0.5s 启动, 运行中任意摇杆/下拉拨轮/拨离挡位立即安全中止 */
                chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
                if (!AutoMountIsActive() && sticks_neutral && dial > 450 && !auto_mount_rc_trigger_latched)
                {
                    uint32_t now = HAL_GetTick();
                    if (auto_mount_rc_hold_start_ms == 0u)
                        auto_mount_rc_hold_start_ms = now;
                    else if (now - auto_mount_rc_hold_start_ms >= MOUNT_RC_TRIGGER_HOLD_MS)
                    {
                        auto_mount_rc_trigger_latched = 1u;
                        RobotCMDStartAutoMount();
                    }
                }
                if (!RunAutoMountStep())
                {
                    gantry_cmd_send.gantry_mode = GANTRY_HOLD;
                    gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
                }
            }
#endif
            else
            {
                /* 底盘停车保持, 操作龙门架 X/Z 与 DM4310 夹爪 */
                chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
                gantry_cmd_send.gantry_mode = GANTRY_MANUAL;
                gantry_cmd_send.x_vel_aps = ((float)ry / RC_MAX_VALUE) * GANTRY_X_MAX_APS;
                gantry_cmd_send.z_vel_aps = ((float)ly / RC_MAX_VALUE) * GANTRY_Z_MAX_APS;

                RequestGripper(dial < -200, dial > 200);
                gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
            }
        }
        break;

    case STAGE_REACQUIRE:
    case STAGE_CHECK_RELEASE:
    {
        /* 接口检查/松爪/收回: 四轮维持停车控制, 0x1FF 四槽保持零输出检查 0x208 */
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;

        if (current_stage == STAGE_CHECK_RELEASE && AutoMountIsActive() && RunAutoMountStep())
            break;

        if (switch_is_up(rc_data.rc.switch_left))
        {
            gantry_cmd_send.gantry_mode = GANTRY_MANUAL;
            gantry_cmd_send.x_vel_aps = ((float)ry / RC_MAX_VALUE) * GANTRY_X_MAX_APS;
            gantry_cmd_send.z_vel_aps = ((float)ly / RC_MAX_VALUE) * GANTRY_Z_MAX_APS;

            RequestGripper(dial < -200, dial > 200);
        }
        else
        {
            gantry_cmd_send.gantry_mode = GANTRY_HOLD;
        }
        gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
        break;
    }

    case STAGE_HANDOVER_CONFIRM:
        /* 交接确认: 四轮停车, 龙门架已下电停发 0x200, DM 禁能停发, 仅 0x1FF 零输出保活 0x208 */
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gantry_cmd_send.gantry_mode = GANTRY_POWER_OFF;
        gripper_cmd_send.gripper_mode = GRIPPER_TX_OFF;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        break;

    case STAGE_MOUNTED_RUN:
    {
        /* 装好运行: CAN1 仅发 0x1FF 控四台, CAN2 仅发四轮 0x200, 龙门架与 DM 完全退出 */
        gantry_cmd_send.gantry_mode = GANTRY_POWER_OFF;
        gripper_cmd_send.gripper_mode = GRIPPER_TX_OFF;

        chassis_cmd_send.chassis_mode = CHASSIS_DRIVE;
        chassis_cmd_send.vx = 10.0f * (float)ry;
        chassis_cmd_send.vy = -10.0f * (float)rx;
        chassis_cmd_send.wz = -10.0f * (float)lx;

        if (MountedSafe() && interlock_in.operator_turret_arm)
        {
            gimbal_cmd_send.gimbal_mode = GIMBAL_ACTIVE;
            gimbal_cmd_send.pitch_ref_deg += 0.0008f * (float)ly;
            LIMIT_MIN_MAX(gimbal_cmd_send.pitch_ref_deg, PITCH_MIN_ANGLE_DEG, PITCH_MAX_ANGLE_DEG);
        }
        else
        {
            gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        }

        uint8_t requested = switch_is_up(rc_data.rc.switch_left) && !switch_is_down(rc_data.rc.switch_right);
        if (!FrictionRequested(0, requested))
        {
            shoot_cmd_send.shoot_mode = SHOOT_STANDBY;
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.load_mode = LOAD_STOP;
        }
        else
        {
            shoot_cmd_send.shoot_mode = SHOOT_ON;
            shoot_cmd_send.friction_mode = FRICTION_ON;
            if (dial > 300)
                shoot_cmd_send.load_mode = LOAD_REVERSE;
            else if (dial < -300)
                shoot_cmd_send.load_mode = switch_is_up(rc_data.rc.switch_right) ? LOAD_BURSTFIRE : LOAD_1_BULLET;
            else
                shoot_cmd_send.load_mode = LOAD_STOP;
        }
        break;
    }

    case STAGE_UNMOUNT_PREP:
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gantry_cmd_send.gantry_mode = GANTRY_POWER_OFF;
        gripper_cmd_send.gripper_mode = GRIPPER_TX_OFF;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        break;

    default:
        SetSafeStopOutputs();
        break;
    }
}

#if HEAVY_ENABLE_MOUSE_KEY
/**
 * @brief 图传/键鼠控制入口 (HEAVY_ENABLE_MOUSE_KEY == 1 时启用, 遵循同一分阶段互锁状态机)
 *        WASD=底盘平动, Shift=精对位, 鼠标X=底盘旋转, 鼠标滚轮Z=图传舵机俯仰
 *        抓取/检查期: Q/E=龙门架X, R/F=龙门架Z, Z=夹爪闭合, X=夹爪松开(检查期受互锁约束)
 *        装好运行期:   鼠标Y=云台俯仰, G=摩擦轮开关, 左键=单发(Ctrl+左键连发), V=拨弹反转
 */
static void MouseKeySet(void)
{
    if (!OperatorReady())
    {
        SetSafeStopOutputs();
        return;
    }

    robot_state = ROBOT_READY;
    chassis_cmd_send.clear_fault_req = 0u;

    const Key_t key = rc_data.key[KEY_PRESS];
    float vx_cmd = (float)((int)key.w - (int)key.s) * 6000.0f;
    float vy_cmd = (float)((int)key.a - (int)key.d) * 6000.0f;
    float wz_cmd = -(float)rc_data.mouse.x * 20.0f;

    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    gantry_cmd_send.x_vel_aps = 0.0f;
    gantry_cmd_send.z_vel_aps = 0.0f;
    gantry_cmd_send.x_compliance_scale = 1.0f;
    gantry_cmd_send.z_ff_enable = 0u;
    gantry_cmd_send.z_load_state = 0u;
    gripper_cmd_send.kp = GRIPPER_DEFAULT_KP;
    gripper_cmd_send.kd = GRIPPER_DEFAULT_KD;
    gripper_cmd_send.target_torque_nm = 0.0f;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 2.0f;

#if HEAVY_ENABLE_AUTO_MOUNT
    uint8_t manual_key_override = key.w || key.s || key.a || key.d || key.q || key.e || key.r || key.f || key.z || key.x;
    if (key.ctrl && key.b)
    {
        if (!auto_mount_key_trigger_latched && !manual_key_override)
        {
            auto_mount_key_trigger_latched = 1u;
            RobotCMDStartAutoMount();
        }
    }
    else
    {
        auto_mount_key_trigger_latched = 0u;
    }
    if (AutoMountIsActive() && (manual_key_override || (key.ctrl && key.c)))
    {
        AutoMountAbort(AUTO_MOUNT_FAULT_OPERATOR_ABORT);
    }
#endif

    if (rc_data.mouse.z != 0)
    {
        gimbal_cmd_send.cam_servo_deg += (float)rc_data.mouse.z * 0.05f;
        LIMIT_MIN_MAX(gimbal_cmd_send.cam_servo_deg, CAM_SERVO_MIN_ANGLE_DEG, CAM_SERVO_MAX_ANGLE_DEG);
    }

    switch (current_stage)
    {
    case STAGE_GRAB_CARRY:
        gimbal_cmd_send.gimbal_mode = GIMBAL_OFFLINE;
        if (AutoMountIsActive() && RunAutoMountStep())
            break;
        chassis_cmd_send.chassis_mode = key.shift ? CHASSIS_FINE_ALIGN : CHASSIS_DRIVE;
        chassis_cmd_send.vx = vx_cmd;
        chassis_cmd_send.vy = vy_cmd;
        chassis_cmd_send.wz = wz_cmd;

        if (key.q || key.e || key.r || key.f)
        {
            gantry_cmd_send.gantry_mode = GANTRY_MANUAL;
            gantry_cmd_send.x_vel_aps = (float)((int)key.q - (int)key.e) * (GANTRY_X_MAX_APS * 0.5f);
            gantry_cmd_send.z_vel_aps = (float)((int)key.r - (int)key.f) * (GANTRY_Z_MAX_APS * 0.5f);
        }
        else
        {
            gantry_cmd_send.gantry_mode = GANTRY_HOLD;
        }

        RequestGripper(key.x, key.z);
        gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
        break;

    case STAGE_REACQUIRE:
    case STAGE_CHECK_RELEASE:
    {
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;

        if (current_stage == STAGE_CHECK_RELEASE && AutoMountIsActive() && RunAutoMountStep())
            break;

        if (key.q || key.e || key.r || key.f)
        {
            gantry_cmd_send.gantry_mode = GANTRY_MANUAL;
            gantry_cmd_send.x_vel_aps = (float)((int)key.q - (int)key.e) * (GANTRY_X_MAX_APS * 0.5f);
            gantry_cmd_send.z_vel_aps = (float)((int)key.r - (int)key.f) * (GANTRY_Z_MAX_APS * 0.5f);
        }
        else
        {
            gantry_cmd_send.gantry_mode = GANTRY_HOLD;
        }

        RequestGripper(key.x, key.z);
        gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
        break;
    }

    case STAGE_HANDOVER_CONFIRM:
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gantry_cmd_send.gantry_mode = GANTRY_POWER_OFF;
        gripper_cmd_send.gripper_mode = GRIPPER_TX_OFF;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        break;

    case STAGE_MOUNTED_RUN:
    {
        gantry_cmd_send.gantry_mode = GANTRY_POWER_OFF;
        gripper_cmd_send.gripper_mode = GRIPPER_TX_OFF;

        chassis_cmd_send.chassis_mode = key.shift ? CHASSIS_FINE_ALIGN : CHASSIS_DRIVE;
        chassis_cmd_send.vx = vx_cmd;
        chassis_cmd_send.vy = vy_cmd;
        chassis_cmd_send.wz = wz_cmd;

        if (MountedSafe() && interlock_in.operator_turret_arm)
        {
            gimbal_cmd_send.gimbal_mode = GIMBAL_ACTIVE;
            gimbal_cmd_send.pitch_ref_deg -= (float)rc_data.mouse.y * 0.01f;
            LIMIT_MIN_MAX(gimbal_cmd_send.pitch_ref_deg, PITCH_MIN_ANGLE_DEG, PITCH_MAX_ANGLE_DEG);
        }
        else
        {
            gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        }

        if (!FrictionRequested(1, key.g))
        {
            shoot_cmd_send.shoot_mode = SHOOT_STANDBY;
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.load_mode = LOAD_STOP;
        }
        else
        {
            shoot_cmd_send.shoot_mode = SHOOT_ON;
            shoot_cmd_send.friction_mode = FRICTION_ON;
            if (key.v)
                shoot_cmd_send.load_mode = LOAD_REVERSE;
            else if (rc_data.mouse.press_l)
                shoot_cmd_send.load_mode = key.ctrl ? LOAD_BURSTFIRE : LOAD_1_BULLET;
            else
                shoot_cmd_send.load_mode = LOAD_STOP;
        }
        break;
    }

    case STAGE_UNMOUNT_PREP:
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gantry_cmd_send.gantry_mode = GANTRY_POWER_OFF;
        gripper_cmd_send.gripper_mode = GRIPPER_TX_OFF;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        break;

    default:
        SetSafeStopOutputs();
        break;
    }
}
#endif

static uint8_t StageFault(void)
{
    uint8_t gantry_moving = (gantry_cmd_send.gantry_mode == GANTRY_MANUAL &&
                             (gantry_cmd_send.x_vel_aps || gantry_cmd_send.z_vel_aps)) ||
                            gantry_cmd_send.gantry_mode == GANTRY_AUTO_POS;
    if (gripper_fetch_data.enable_fault || gripper_fetch_data.disable_fault ||
        gantry_fetch_data.sync_fault ||
        (gantry_moving &&
         (!gantry_fetch_data.all_online || (HEAVY_ENABLE_GANTRY_SYNC && !gantry_fetch_data.referenced))) ||
        (HEAVY_ENABLE_CHASSIS && !BusHealthy()))
        return 1;
    switch (current_stage)
    {
    case STAGE_MOUNTED_RUN:
        return !MountedSafe();
    case STAGE_HANDOVER_CONFIRM:
        return !LoadSecured() || !FBranchOff() || !interlock_in.operator_release_permit ||
               !interlock_in.gantry_stowed_locked || !GimbalAuthorized() ||
               !gimbal_fetch_data.pitch_online || !chassis_fetch_data.is_stationary;
    case STAGE_UNMOUNT_PREP:
        return !LoadSecured();
    case STAGE_CHECK_RELEASE:
    case STAGE_REACQUIRE:
        return !LoadSecured() || !FBranchOff() ||
               (gripper_desired_hold_mode == GRIPPER_OPEN && !ReleaseAllowed()) ||
               (current_stage == STAGE_REACQUIRE && (pickup_opened || pickup_closed) &&
                (!TransferPermitted() || !GripperReady()));
    default:
        return 0;
    }
}

// 两种输入共享末级约束，包含上一拍已经锁存的目标。
static void FilterTransferOutputs(void)
{
    if (!OperatorReady())
        return;
    if (current_stage == STAGE_GRAB_CARRY &&
        (raw_gantry_off || raw_stowed || !gantry_fetch_data.all_online ||
         (HEAVY_ENABLE_GANTRY_SYNC && !gantry_fetch_data.referenced)))
    {
        gantry_cmd_send.gantry_mode = GANTRY_ZERO_FORCE;
        gantry_cmd_send.x_vel_aps = gantry_cmd_send.z_vel_aps = 0.0f;
        gantry_cmd_send.x_compliance_scale = 1.0f;
        gantry_cmd_send.z_ff_enable = 0u;
    }
    if (current_stage == STAGE_GRAB_CARRY && DockDetected() && gripper_desired_hold_mode == GRIPPER_OPEN)
        gripper_cmd_send.gripper_mode = gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;
    if (current_stage != STAGE_CHECK_RELEASE && current_stage != STAGE_REACQUIRE)
        return;

    uint8_t permitted = TransferPermitted();
    uint8_t opened = permitted && OpenConfirmed();
    if (current_stage == STAGE_REACQUIRE)
    {
        if (!permitted)
            pickup_opened = pickup_closed = 0;
        if (opened)
            pickup_opened = 1;
        if (gripper_desired_hold_mode == GRIPPER_OPEN)
            pickup_closed = 0;
        else if (pickup_opened && gripper_desired_hold_mode == GRIPPER_CLOSE && !raw_gripped)
            pickup_closed = 1;
        if (!permitted || (gripper_desired_hold_mode == GRIPPER_CLOSE && !pickup_opened))
            gripper_cmd_send.gripper_mode = gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;
    }
    if (!opened || !interlock_in.gantry_motion_clear || raw_stowed)
        motion_armed = 0;
    else if (gantry_cmd_send.gantry_mode != GANTRY_AUTO_POS &&
             !gantry_cmd_send.x_vel_aps && !gantry_cmd_send.z_vel_aps)
        motion_armed = 1;
    if (!motion_armed)
    {
        gantry_cmd_send.gantry_mode = raw_gantry_off ? GANTRY_ZERO_FORCE : GANTRY_HOLD;
        gantry_cmd_send.x_vel_aps = gantry_cmd_send.z_vel_aps = 0.0f;
        gantry_cmd_send.x_compliance_scale = 1.0f;
        if (raw_gantry_off)
            gantry_cmd_send.z_ff_enable = 0u;
    }
}

void RobotCMDInit(void)
{
    memset(&chassis_cmd_send, 0, sizeof(chassis_cmd_send));
    memset(&chassis_fetch_data, 0, sizeof(chassis_fetch_data));
    memset(&gantry_cmd_send, 0, sizeof(gantry_cmd_send));
    memset(&gantry_fetch_data, 0, sizeof(gantry_fetch_data));
    memset(&gripper_cmd_send, 0, sizeof(gripper_cmd_send));
    memset(&gripper_fetch_data, 0, sizeof(gripper_fetch_data));
    memset(&gimbal_cmd_send, 0, sizeof(gimbal_cmd_send));
    memset(&gimbal_fetch_data, 0, sizeof(gimbal_fetch_data));
    memset(&shoot_cmd_send, 0, sizeof(shoot_cmd_send));
    memset(&shoot_fetch_data, 0, sizeof(shoot_fetch_data));
    memset(&interlock_in, 0, sizeof(interlock_in));

#if !HEAVY_ENABLE_SHOOT
    MonitorFBranch();
#endif
    RemoteControlInit(&huart1);
    DisarmFriction();
#if HEAVY_ENABLE_VISION
    vision_recv_data = VisionInit(&huart8);
#endif

#ifdef ONE_BOARD
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = BOARD_LINK_GIMBAL_CAN,
            .tx_id = BOARD_CAN_COMM_GIMBAL_TX_ID,
            .rx_id = BOARD_CAN_COMM_CHASSIS_TX_ID,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .daemon_count = 10,
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif

    gantry_cmd_pub = PubRegister("gantry_cmd", sizeof(Gantry_Ctrl_Cmd_s));
    gantry_feed_sub = SubRegister("gantry_feed", sizeof(Gantry_Upload_Data_s));

    gripper_cmd_pub = PubRegister("gripper_cmd", sizeof(Gripper_Ctrl_Cmd_s));
    gripper_feed_sub = SubRegister("gripper_feed", sizeof(Gripper_Upload_Data_s));

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));

    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

    gimbal_cmd_send.cam_servo_deg = CAM_SERVO_DEFAULT_ANGLE_DEG;
    robot_state = ROBOT_STOP;
    current_stage = STAGE_GRAB_CARRY;
    AutoMountInit();
    ApplyCanStagePolicy(current_stage);
}

void RobotCMDTask(void)
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, &chassis_fetch_data);
#endif
#ifdef GIMBAL_BOARD
    const CAN_Bus_Status_s *link = CANGetBusStatus(BOARD_LINK_GIMBAL_CAN);
    if (link->bus_off || link->error_passive ||
        !CANCommRead(cmd_can_comm, &chassis_fetch_data, BOARD_LINK_MAX_AGE_MS))
    {
        memset(&chassis_fetch_data, 0, sizeof(chassis_fetch_data));
        if (link->bus_off)
            CANBusRecover(BOARD_LINK_GIMBAL_CAN);
    }
#endif
    SubGetMessage(gantry_feed_sub, &gantry_fetch_data);
    SubGetMessage(gripper_feed_sub, &gripper_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
#if HEAVY_ENABLE_SHOOT
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
#else
    shoot_fetch_data.all_absent = HAL_GetTick() - last_f_activity_ms >= MOTOR_ABSENT_CONFIRM_MS;
#endif

    /* CAN1 Bus-Off 保护性恢复 */
    can1_recovering = CANGetBusStatus(&hcan1)->bus_off;
    if (can1_recovering)
    {
        CANBusRecover(&hcan1);
    }

    input_valid = RemoteControlRead(&rc_data);
    SampleInterlocks();
    UpdateOperatorReset();
    if (ControlsNeutral())
        open_held = close_held = 0;
    if (OperatorReady() && StageFault())
        RequireReset();
    UpdateStageMachine();
#if HEAVY_ENABLE_VISION
    (void)vision_recv_data;
#endif
#if HEAVY_ENABLE_MOUSE_KEY
    if (switch_is_up(rc_data.rc.switch_left) && switch_is_down(rc_data.rc.switch_right))
        MouseKeySet();
    else
        RemoteControlSet();
#else
    RemoteControlSet();
#endif

    /* 互锁撤销时，禁止继续下发先前锁存的松爪和运动目标。 */
    FilterTransferOutputs();
    gripper_cmd_send.reset_enable_fault = chassis_cmd_send.clear_fault_req;
    gantry_cmd_send.reference_valid = interlock_in.gantry_reference_valid;
    if (gimbal_cmd_send.gimbal_mode != GIMBAL_ACTIVE)
        gimbal_cmd_send.pitch_ref_deg = gimbal_fetch_data.pitch_angle_deg;

    /* 写入并消费一次性会话重置标志 */
    gantry_cmd_send.reset_session = pending_reset_gantry;
    gripper_cmd_send.reset_session = pending_reset_gripper;
    gimbal_cmd_send.reset_session = pending_reset_gimbal;
    shoot_cmd_send.reset_session = pending_reset_shoot;
    pending_reset_gantry = 0;
    pending_reset_gripper = 0;
    pending_reset_gimbal = 0;
    pending_reset_shoot = 0;

#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (uint8_t *)&chassis_cmd_send);
#endif
    PubPushMessage(gantry_cmd_pub, (void *)&gantry_cmd_send);
    PubPushMessage(gripper_cmd_pub, (void *)&gripper_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
}

Heavy_Stage_e RobotCMDGetStage(void)
{
    return current_stage;
}

void RobotCMDRequestStage(Heavy_Stage_e target_stage)
{
    requested_stage = target_stage;
    stage_request_pending = 1u;
}

const Heavy_Interlock_Input_s *RobotCMDGetInterlockInput(void)
{
    return &interlock_in;
}

uint8_t RobotCMDStartAutoMount(void)
{
    if (!OperatorReady() || !BusHealthy())
        return 0u;
    AutoMount_Input_s am_in;
    FillAutoMountInput(&am_in);
    return AutoMountStart(&am_in);
}

void RobotCMDAbortAutoMount(void)
{
    AutoMountAbort(AUTO_MOUNT_FAULT_OPERATOR_ABORT);
}

Heavy_AutoMount_State_e RobotCMDGetAutoMountState(void)
{
    return AutoMountGetState();
}

Heavy_AutoMount_Fault_e RobotCMDGetAutoMountFault(void)
{
    return AutoMountGetFault();
}
