/**
 * @file robot_cmd.c
 * @brief RMUL 2027 重装机器人核心决策与 CAN 分阶段调度应用 (单 A 板 ONE_BOARD)
 *        - 严格遵循跃鹿框架 Pub/Sub 解耦规范, 不直接包含其他 app 头文件
 *        - 按《RMUL2027重装_CAN分阶段调度与四轮同总线方案.md》管理四阶段 CAN 发送许可与安全互锁
 *        - 遥控器映射清晰安全: 离线或左拨杆下强制进入 ROBOT_STOP
 */

#include "robot_def.h"
#include "robot_cmd.h"
#include "interlock_gpio.h"
#include <math.h>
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
    return input_valid && (switch_is_mid(rc_data.rc.switch_left) || switch_is_up(rc_data.rc.switch_left));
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
    return interlock_in.seat_left || interlock_in.seat_right || interlock_in.pilot_valid ||
           interlock_in.load_transferred;
}

static uint8_t ReleaseAllowed(void)
{
    return LoadSecured() && BusHealthy() && GimbalAuthorized() && FBranchOff() &&
           chassis_fetch_data.is_stationary && gimbal_fetch_data.pitch_online &&
           gripper_fetch_data.online && gripper_fetch_data.driver_enabled &&
           gripper_fetch_data.error_state == 1u && interlock_in.operator_release_permit;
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
    if (!MountedSafe() || !interlock_in.f_branch_ok || interlock_in.f_power_off_confirmed ||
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

    if (next_stage == STAGE_GRAB_CARRY)
    {
        /* 重新进入抓取阶段时清龙门架与夹爪旧会话, 禁止沿用断电前多圈位置 */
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
    SampleInterlocks();
    uint8_t advance = stage_advance_edge || HEAVY_ENABLE_AUTO_HANDOVER;
    uint8_t unmount = unmount_edge;
    if (stage_request_pending)
    {
        stage_request_pending = 0;
        if ((current_stage == STAGE_GRAB_CARRY && requested_stage == STAGE_CHECK_RELEASE) ||
            (current_stage == STAGE_CHECK_RELEASE && requested_stage == STAGE_HANDOVER_CONFIRM))
            advance = 1;
        if (current_stage == STAGE_MOUNTED_RUN && requested_stage == STAGE_UNMOUNT_PREP)
            unmount = 1;
    }

    if (!OperatorReady() || !BusHealthy() || !chassis_fetch_data.is_stationary)
        return;

    uint8_t observed = HAL_GetTick() - stage_started_ms >= MOTOR_ABSENT_CONFIRM_MS;
    switch (current_stage)
    {
    case STAGE_GRAB_CARRY:
        if (advance && LoadSecured() && FBranchOff() && gantry_fetch_data.all_online &&
            !gantry_fetch_data.sync_fault && gripper_fetch_data.online && gripper_fetch_data.driver_enabled &&
            gripper_desired_hold_mode == GRIPPER_CLOSE)
            EnterStage(STAGE_CHECK_RELEASE);
        break;

    case STAGE_CHECK_RELEASE:
        if (advance && ReleaseAllowed() && interlock_in.gantry_stowed_locked &&
            gantry_fetch_data.all_online && !gantry_fetch_data.sync_fault &&
            gripper_desired_hold_mode == GRIPPER_OPEN &&
            fabsf(gripper_fetch_data.position_rad - GRIPPER_OPEN_POS_RAD) <= GRIPPER_OPEN_TOLERANCE_RAD)
            EnterStage(STAGE_HANDOVER_CONFIRM);
        break;

    case STAGE_HANDOVER_CONFIRM:
        if (observed && MountedSafe() && FBranchOff())
            EnterStage(STAGE_MOUNTED_RUN);
        break;

    case STAGE_MOUNTED_RUN:
        if (unmount)
            EnterStage(STAGE_UNMOUNT_PREP);
        break;

    case STAGE_UNMOUNT_PREP:
        if (observed && FBranchOff() && LoadSecured())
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
    chassis_cmd_send.clear_fault_req = input_valid && switch_is_down(rc_data.rc.switch_left);
    if (gripper_desired_hold_mode == GRIPPER_OPEN)
        gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;

    gantry_cmd_send.x_vel_aps = 0.0f;
    gantry_cmd_send.z_vel_aps = 0.0f;
    gantry_cmd_send.gantry_mode = (current_stage == STAGE_GRAB_CARRY || current_stage == STAGE_CHECK_RELEASE)
                                      ? GANTRY_ZERO_FORCE
                                      : GANTRY_POWER_OFF;

    gripper_cmd_send.gripper_mode = (current_stage == STAGE_GRAB_CARRY || current_stage == STAGE_CHECK_RELEASE)
                                        ? GRIPPER_ZERO_TORQUE
                                        : GRIPPER_TX_OFF;
    gripper_cmd_send.target_torque_nm = 0.0f;

    gimbal_cmd_send.gimbal_mode = (current_stage == STAGE_GRAB_CARRY) ? GIMBAL_OFFLINE : GIMBAL_ZERO_FORCE;

    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
}

/**
 * @brief 遥控器输入映射 (左拨杆为主安全/模式开关, 右拨杆为子模式)
 *        左下或遥控离线 -> 全车急停安全态
 *        左中           -> 底盘常规驾驶 (交接/检查期强制驻车保持) + 图传舵机调节
 *        左上           -> 按当前阶段控制机构:
 *                          抓取/检查期: 右上=精对位行驶, 右中/右下=龙门架X/Z(右竖/左竖) + DM夹爪(拨轮)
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
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 2.0f;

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
            else
            {
                /* 底盘停车保持, 操作龙门架 X/Z 与 DM4310 夹爪 */
                chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
                gantry_cmd_send.gantry_mode = GANTRY_MANUAL;
                gantry_cmd_send.x_vel_aps = ((float)ry / RC_MAX_VALUE) * GANTRY_X_MAX_APS;
                gantry_cmd_send.z_vel_aps = ((float)ly / RC_MAX_VALUE) * GANTRY_Z_MAX_APS;

                if (dial > 200)
                    gripper_desired_hold_mode = GRIPPER_CLOSE;
                else if (dial < -200 && !DockDetected())
                    gripper_desired_hold_mode = GRIPPER_OPEN;
                gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
                gripper_cmd_send.kp = GRIPPER_DEFAULT_KP;
                gripper_cmd_send.kd = GRIPPER_DEFAULT_KD;
                gripper_cmd_send.target_torque_nm = 0.0f;
            }
        }
        break;

    case STAGE_CHECK_RELEASE:
    {
        /* 接口检查/松爪/收回: 四轮维持停车控制, 0x1FF 四槽保持零输出检查 0x208 */
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;

        uint8_t release_allowed = ReleaseAllowed();

        if (switch_is_up(rc_data.rc.switch_left))
        {
            gantry_cmd_send.gantry_mode = GANTRY_MANUAL;
            gantry_cmd_send.x_vel_aps = ((float)ry / RC_MAX_VALUE) * GANTRY_X_MAX_APS;
            gantry_cmd_send.z_vel_aps = ((float)ly / RC_MAX_VALUE) * GANTRY_Z_MAX_APS;

            if (dial < -200 && release_allowed)
                gripper_desired_hold_mode = GRIPPER_OPEN;
            else if (dial > 200)
                gripper_desired_hold_mode = GRIPPER_CLOSE;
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
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 2.0f;

    if (rc_data.mouse.z != 0)
    {
        gimbal_cmd_send.cam_servo_deg += (float)rc_data.mouse.z * 0.05f;
        LIMIT_MIN_MAX(gimbal_cmd_send.cam_servo_deg, CAM_SERVO_MIN_ANGLE_DEG, CAM_SERVO_MAX_ANGLE_DEG);
    }

    switch (current_stage)
    {
    case STAGE_GRAB_CARRY:
        gimbal_cmd_send.gimbal_mode = GIMBAL_OFFLINE;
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

        if (key.z)
            gripper_desired_hold_mode = GRIPPER_CLOSE;
        else if (key.x && !DockDetected())
            gripper_desired_hold_mode = GRIPPER_OPEN;
        gripper_cmd_send.gripper_mode = gripper_desired_hold_mode;
        gripper_cmd_send.kp = GRIPPER_DEFAULT_KP;
        gripper_cmd_send.kd = GRIPPER_DEFAULT_KD;
        gripper_cmd_send.target_torque_nm = 0.0f;
        break;

    case STAGE_CHECK_RELEASE:
    {
        chassis_cmd_send.chassis_mode = CHASSIS_STOP_HOLD;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;

        uint8_t release_allowed = ReleaseAllowed();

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

        if (key.x && release_allowed)
            gripper_desired_hold_mode = GRIPPER_OPEN;
        else if (key.z)
            gripper_desired_hold_mode = GRIPPER_CLOSE;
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
            .can_handle = &hcan1,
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
    ApplyCanStagePolicy(current_stage);
}

void RobotCMDTask(void)
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, &chassis_fetch_data);
#endif
#ifdef GIMBAL_BOARD
    if (CANCommIsOnline(cmd_can_comm))
    {
        chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
    }
    else
    {
        memset(&chassis_fetch_data, 0, sizeof(chassis_fetch_data));
    }
#endif
    SubGetMessage(gantry_feed_sub, &gantry_fetch_data);
    SubGetMessage(gripper_feed_sub, &gripper_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);

    /* CAN1 Bus-Off 保护性恢复 */
    can1_recovering = CANGetBusStatus(&hcan1)->bus_off;
    if (can1_recovering)
    {
        CANBusRecover(&hcan1);
    }

    input_valid = RemoteControlRead(&rc_data);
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
    if (current_stage == STAGE_CHECK_RELEASE && !ReleaseAllowed())
    {
        if (gripper_desired_hold_mode == GRIPPER_OPEN)
        {
            gripper_desired_hold_mode = GRIPPER_ZERO_TORQUE;
            gripper_cmd_send.gripper_mode = GRIPPER_ZERO_TORQUE;
        }
        if (gantry_cmd_send.gantry_mode == GANTRY_MANUAL)
            gantry_cmd_send.gantry_mode = GANTRY_HOLD;
    }
    if (current_stage == STAGE_MOUNTED_RUN && !MountedSafe())
        SetSafeStopOutputs();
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
