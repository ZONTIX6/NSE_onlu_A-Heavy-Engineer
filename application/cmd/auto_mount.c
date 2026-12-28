/**
 * @file auto_mount.c
 * @brief RMUL 2027 重装机器人 S5 混合柔顺闭环自动装头状态机实现
 *
 * 对应 MuJoCo 高保真仿真验证的最优策略 S5_HybridOptimal (4D 蒙特卡洛 92.0% vs 基准 24.0%):
 *   1. Z 轴全程满刚度 + 空载/满载两档重力前馈(禁止降 Z 刚度以免下沉卡底缘);
 *   2. 一阶段 X 柔顺卸荷(12%) + DM4310 轻柔合爪利用 21.3° 斜面自定心;
 *   3. DM4310 编码器闭环入槽监测: 检出卡缘立即触发 X-Z 螺旋微摆寻槽(±14mm/0.9Hz, ±10mm/0.45Hz),
 *      一旦编码器越过入槽阈值即锁存当前实际 X/Z 并升至满力锁死;
 *   4. 切满载重力前馈平滑抬升并横移至底盘 42mm 弹口上方;
 *   5. 盲插下压期 X 降为 12% 柔顺浮动利用四面 45° 漏斗自对正, 挂缘触发 X 微抖(±7mm/2.5Hz),
 *      并执行向下过行程预压克服最高 20N Pogo-Pin 弹力;
 *   6. 严格等待硬件落座/锁扣互锁 LoadSecured() 并经由 STAGE_CHECK_RELEASE + ReleaseAllowed()
 *      后才松爪, 确认 OpenConfirmed() 与 motion_armed 后依次 X 退让、Z 抬升完成交接。
 */

#include "auto_mount.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>

#define AUTO_MOUNT_PI 3.14159265358979323846f
#define AUTO_MOUNT_TWO_PI 6.28318530717958647692f

typedef struct
{
    Heavy_AutoMount_State_e state;
    Heavy_AutoMount_Fault_e fault;
    uint32_t state_enter_ms;
    uint32_t last_step_ms;
    uint32_t seat_confirm_ms;
    uint8_t carrying_load;
    float traj_start_x_mm;
    float traj_start_z_mm;
    float locked_x_mm;
    float locked_z_mm;
} AutoMount_Ctx_s;

static AutoMount_Ctx_s ctx;

static float SmoothRamp(uint32_t elapsed_ms, uint32_t duration_ms, float start_val, float end_val)
{
    if (duration_ms == 0u || elapsed_ms >= duration_ms)
        return end_val;
    float s = (float)elapsed_ms / (float)duration_ms;
    float u = 0.5f * (1.0f - cosf(AUTO_MOUNT_PI * s));
    return start_val + (end_val - start_val) * u;
}

static float GripperCloseDir(void)
{
    return (GRIPPER_CLOSE_POS_RAD >= GRIPPER_OPEN_POS_RAD) ? 1.0f : -1.0f;
}

static uint8_t IsGripperSeated(float pos_rad)
{
    if (GRIPPER_CLOSE_POS_RAD >= GRIPPER_OPEN_POS_RAD)
        return pos_rad >= MOUNT_GRIPPER_SEATED_POS_RAD;
    return pos_rad <= MOUNT_GRIPPER_SEATED_POS_RAD;
}

static void EnterState(Heavy_AutoMount_State_e next, const AutoMount_Input_s *in)
{
    ctx.state = next;
    ctx.state_enter_ms = in ? in->now_ms : 0u;
    ctx.seat_confirm_ms = 0u;
    if (in && in->gantry)
    {
        ctx.traj_start_x_mm = in->gantry->x_pos_mm;
        ctx.traj_start_z_mm = in->gantry->z_pos_mm;
    }
    LOGINFO("[auto_mount] state -> %d", (int)next);
}

static void TriggerFault(Heavy_AutoMount_Fault_e reason)
{
    ctx.state = AUTO_MOUNT_FAULT;
    ctx.fault = reason;
    ctx.seat_confirm_ms = 0u;
    LOGWARNING("[auto_mount] fault/abort reason=%d", (int)reason);
}

static void ResetSafeOutputsOnFault(Gantry_Ctrl_Cmd_s *gantry_cmd,
                                    Gripper_Ctrl_Cmd_s *gripper_cmd,
                                    const gripper_mode_e *desired_hold_mode)
{
    if (gantry_cmd)
    {
        gantry_cmd->gantry_mode = GANTRY_HOLD;
        gantry_cmd->x_vel_aps = 0.0f;
        gantry_cmd->z_vel_aps = 0.0f;
        gantry_cmd->x_compliance_scale = 1.0f;
        gantry_cmd->z_ff_enable = 0u;
        gantry_cmd->z_load_state = 0u;
    }
    if (gripper_cmd)
    {
        gripper_cmd->gripper_mode = desired_hold_mode ? *desired_hold_mode : GRIPPER_ZERO_TORQUE;
        gripper_cmd->kp = GRIPPER_DEFAULT_KP;
        gripper_cmd->kd = GRIPPER_DEFAULT_KD;
        gripper_cmd->target_torque_nm = 0.0f;
    }
}

void AutoMountInit(void)
{
    memset(&ctx, 0, sizeof(ctx));
    ctx.state = AUTO_MOUNT_IDLE;
    ctx.fault = AUTO_MOUNT_FAULT_NONE;
    ctx.locked_x_mm = MOUNT_X_STAND_MM;
    ctx.locked_z_mm = MOUNT_Z_STAND_MM;
}

uint8_t AutoMountStart(const AutoMount_Input_s *in)
{
#if !HEAVY_ENABLE_AUTO_MOUNT
    (void)in;
    return 0u;
#else
    if (!in || !in->gantry || !in->gripper)
    {
        ctx.fault = AUTO_MOUNT_FAULT_PRECHECK;
        return 0u;
    }

    if (AutoMountIsActive())
        return 1u;

    /* 启动前置安全检查: 必须在抓取阶段、底盘停稳、龙门架全在线且满足回零要求、无故障、未触发对接迹象 */
    if (in->current_stage != STAGE_GRAB_CARRY ||
        !in->chassis_stationary ||
        in->raw_gantry_off ||
        in->raw_stowed ||
        in->dock_detected ||
        !in->gantry->all_online ||
        in->gantry->sync_fault ||
        (HEAVY_AUTO_MOUNT_REQUIRE_REF && !in->gantry->referenced) ||
        in->gripper->enable_fault ||
        in->gripper->disable_fault)
    {
        ctx.fault = AUTO_MOUNT_FAULT_PRECHECK;
        LOGWARNING("[auto_mount] precheck failed (stage=%d stat=%u online=%u ref=%u dock=%u)",
                   (int)in->current_stage,
                   (unsigned)in->chassis_stationary,
                   (unsigned)in->gantry->all_online,
                   (unsigned)in->gantry->referenced,
                   (unsigned)in->dock_detected);
        return 0u;
    }

    ctx.fault = AUTO_MOUNT_FAULT_NONE;
    ctx.last_step_ms = in->now_ms;
    ctx.carrying_load = 0u;
    ctx.locked_x_mm = MOUNT_X_STAND_MM;
    ctx.locked_z_mm = MOUNT_Z_STAND_MM;
    EnterState(AUTO_MOUNT_ALIGN_OPEN, in);
    return 1u;
#endif
}

void AutoMountAbort(Heavy_AutoMount_Fault_e reason)
{
    if (ctx.state == AUTO_MOUNT_IDLE)
        return;
    if (ctx.state == AUTO_MOUNT_DONE)
    {
        ctx.state = AUTO_MOUNT_IDLE;
        return;
    }
    TriggerFault(reason);
}

void AutoMountResetToIdle(void)
{
    ctx.state = AUTO_MOUNT_IDLE;
    ctx.seat_confirm_ms = 0u;
    ctx.carrying_load = 0u;
}

uint8_t AutoMountIsActive(void)
{
    return (ctx.state >= AUTO_MOUNT_ALIGN_OPEN && ctx.state <= AUTO_MOUNT_RETRACT_CLEAR) ? 1u : 0u;
}

Heavy_AutoMount_State_e AutoMountGetState(void)
{
    return ctx.state;
}

Heavy_AutoMount_Fault_e AutoMountGetFault(void)
{
    return ctx.fault;
}

uint8_t AutoMountStep(const AutoMount_Input_s *in,
                      Chassis_Ctrl_Cmd_s *chassis_cmd,
                      Gantry_Ctrl_Cmd_s *gantry_cmd,
                      Gripper_Ctrl_Cmd_s *gripper_cmd,
                      gripper_mode_e *desired_hold_mode,
                      AutoMount_Action_s *action)
{
    if (action)
        memset(action, 0, sizeof(*action));

#if !HEAVY_ENABLE_AUTO_MOUNT
    (void)in;
    (void)chassis_cmd;
    (void)gantry_cmd;
    (void)gripper_cmd;
    (void)desired_hold_mode;
    return 0u;
#else
    if (!AutoMountIsActive())
        return 0u;

    if (!in || !in->gantry || !in->gripper || !chassis_cmd || !gantry_cmd || !gripper_cmd || !desired_hold_mode)
    {
        TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
        return 0u;
    }

    /* 运行期连续安全监护: 龙门架掉线/超差/下电/底盘移动立即安全中止 */
    if (!in->chassis_stationary ||
        in->raw_gantry_off ||
        in->raw_stowed ||
        !in->gantry->all_online ||
        in->gantry->sync_fault ||
        (HEAVY_AUTO_MOUNT_REQUIRE_REF && !in->gantry->referenced) ||
        in->gripper->enable_fault ||
        in->gripper->disable_fault)
    {
        TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
        return 0u;
    }

    uint32_t dt_ms = in->now_ms - ctx.last_step_ms;
    if (dt_ms > 50u)
        dt_ms = 5u;
    ctx.last_step_ms = in->now_ms;
    uint32_t elapsed_ms = in->now_ms - ctx.state_enter_ms;
    float close_dir = GripperCloseDir();

    /* 自动装头全过程强制底盘主动零速驻车 */
    chassis_cmd->chassis_mode = CHASSIS_STOP_HOLD;
    chassis_cmd->vx = 0.0f;
    chassis_cmd->vy = 0.0f;
    chassis_cmd->wz = 0.0f;

    /* 默认安全填充, 各阶段按 S5 策略覆盖 */
    gantry_cmd->x_vel_aps = 0.0f;
    gantry_cmd->z_vel_aps = 0.0f;
    gantry_cmd->x_target_mm = in->gantry->x_pos_mm;
    gantry_cmd->z_target_mm = in->gantry->z_pos_mm;
    gantry_cmd->x_compliance_scale = 1.0f;
    gantry_cmd->z_ff_enable = 1u;
    gantry_cmd->z_load_state = ctx.carrying_load;

    switch (ctx.state)
    {
    case AUTO_MOUNT_ALIGN_OPEN:
        if (in->current_stage != STAGE_GRAB_CARRY)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = ctx.traj_start_x_mm;
        gantry_cmd->z_target_mm = SmoothRamp(elapsed_ms, MOUNT_ALIGN_TIME_MS, ctx.traj_start_z_mm, MOUNT_Z_STAND_MM);
        gantry_cmd->x_compliance_scale = 1.0f;
        gantry_cmd->z_load_state = 0u;

        *desired_hold_mode = GRIPPER_OPEN;
        gripper_cmd->gripper_mode = GRIPPER_OPEN;
        gripper_cmd->kp = GRIPPER_DEFAULT_KP;
        gripper_cmd->kd = GRIPPER_DEFAULT_KD;
        gripper_cmd->target_torque_nm = 0.0f;

        if (elapsed_ms >= MOUNT_ALIGN_TIME_MS &&
            fabsf(in->gantry->z_pos_mm - MOUNT_Z_STAND_MM) <= MOUNT_POS_TOL_MM &&
            in->open_confirmed)
        {
            EnterState(AUTO_MOUNT_EXTEND_STAND, in);
        }
        else if (elapsed_ms >= MOUNT_MOVE_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;

    case AUTO_MOUNT_EXTEND_STAND:
        if (in->current_stage != STAGE_GRAB_CARRY)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = SmoothRamp(elapsed_ms, MOUNT_EXTEND_TIME_MS, ctx.traj_start_x_mm, MOUNT_X_STAND_MM);
        gantry_cmd->z_target_mm = MOUNT_Z_STAND_MM;
        gantry_cmd->x_compliance_scale = 1.0f;
        gantry_cmd->z_load_state = 0u;

        *desired_hold_mode = GRIPPER_OPEN;
        gripper_cmd->gripper_mode = GRIPPER_OPEN;
        gripper_cmd->kp = GRIPPER_DEFAULT_KP;
        gripper_cmd->kd = GRIPPER_DEFAULT_KD;
        gripper_cmd->target_torque_nm = 0.0f;

        if (elapsed_ms >= MOUNT_EXTEND_TIME_MS &&
            fabsf(in->gantry->x_pos_mm - MOUNT_X_STAND_MM) <= MOUNT_POS_TOL_MM)
        {
            EnterState(AUTO_MOUNT_SOFT_CLAMP, in);
        }
        else if (elapsed_ms >= MOUNT_MOVE_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;

    case AUTO_MOUNT_SOFT_CLAMP:
        if (in->current_stage != STAGE_GRAB_CARRY)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        /* S5 一阶段: Z 全刚度+空载FF保高, X 降为 12% 柔顺让位, DM4310 轻柔闭爪利用 21.3° 斜面自定心 */
        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = MOUNT_X_STAND_MM;
        gantry_cmd->z_target_mm = MOUNT_Z_STAND_MM;
        gantry_cmd->x_compliance_scale = MOUNT_X_COMPLIANCE_SOFT;
        gantry_cmd->z_load_state = 0u;

        gripper_cmd->gripper_mode = GRIPPER_MANUAL;
        gripper_cmd->target_pos_rad = SmoothRamp(elapsed_ms, MOUNT_GRIPPER_RAMP_MS,
                                                 GRIPPER_OPEN_POS_RAD, MOUNT_GRIPPER_SOFT_POS_RAD);
        gripper_cmd->kp = MOUNT_GRIPPER_SOFT_KP;
        gripper_cmd->kd = MOUNT_GRIPPER_SOFT_KD;
        gripper_cmd->target_torque_nm = close_dir * MOUNT_GRIPPER_SOFT_TORQUE_NM;

        /* DM4310 编码器闭环入槽检测 */
        if (elapsed_ms >= MOUNT_GRIPPER_RAMP_MS &&
            in->gripper_ready &&
            IsGripperSeated(in->gripper->position_rad) &&
            fabsf(in->gripper->velocity_rad_s) <= MOUNT_GRIPPER_STALL_VEL_RAD_S)
        {
            ctx.seat_confirm_ms += dt_ms;
            if (ctx.seat_confirm_ms >= MOUNT_SEAT_CONFIRM_MS)
            {
                ctx.locked_x_mm = in->gantry->x_pos_mm;
                ctx.locked_z_mm = in->gantry->z_pos_mm;
                *desired_hold_mode = GRIPPER_CLOSE;
                EnterState(AUTO_MOUNT_FULL_LOCK, in);
                break;
            }
        }
        else
        {
            ctx.seat_confirm_ms = 0u;
        }

        /* 超过一阶段窗口仍未达到入槽深度 -> 判定卡缘, 立即进入 X-Z 螺旋微摆寻槽 */
        if (elapsed_ms >= MOUNT_SOFT_CLAMP_TIME_MS)
        {
            EnterState(AUTO_MOUNT_SPIRAL_SEARCH, in);
        }
        break;

    case AUTO_MOUNT_SPIRAL_SEARCH:
    {
        if (in->current_stage != STAGE_GRAB_CARRY)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        /* S5 闭环寻槽: 保持 Z 满刚度+空载FF, X 中等柔顺(35%), 叠加双频 X-Z 正弦摆动直至编码器入槽 */
        float t_s = (float)elapsed_ms * 0.001f;
        float x_off = MOUNT_SEARCH_X_AMP_MM * sinf(AUTO_MOUNT_TWO_PI * MOUNT_SEARCH_X_FREQ_HZ * t_s);
        float z_off = MOUNT_SEARCH_Z_AMP_MM * sinf(AUTO_MOUNT_TWO_PI * MOUNT_SEARCH_Z_FREQ_HZ * t_s);

        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = MOUNT_X_STAND_MM + x_off;
        gantry_cmd->z_target_mm = MOUNT_Z_STAND_MM + z_off;
        gantry_cmd->x_compliance_scale = MOUNT_X_COMPLIANCE_SEARCH;
        gantry_cmd->z_load_state = 0u;

        gripper_cmd->gripper_mode = GRIPPER_MANUAL;
        gripper_cmd->target_pos_rad = MOUNT_GRIPPER_SOFT_POS_RAD;
        gripper_cmd->kp = MOUNT_GRIPPER_SEARCH_KP;
        gripper_cmd->kd = MOUNT_GRIPPER_SOFT_KD;
        gripper_cmd->target_torque_nm = close_dir * MOUNT_GRIPPER_SEARCH_TORQUE_NM;

        if (in->gripper_ready &&
            IsGripperSeated(in->gripper->position_rad) &&
            fabsf(in->gripper->velocity_rad_s) <= MOUNT_GRIPPER_STALL_VEL_RAD_S)
        {
            ctx.seat_confirm_ms += dt_ms;
            if (ctx.seat_confirm_ms >= MOUNT_SEAT_CONFIRM_MS)
            {
                ctx.locked_x_mm = in->gantry->x_pos_mm;
                ctx.locked_z_mm = in->gantry->z_pos_mm;
                *desired_hold_mode = GRIPPER_CLOSE;
                EnterState(AUTO_MOUNT_FULL_LOCK, in);
                break;
            }
        }
        else
        {
            ctx.seat_confirm_ms = 0u;
        }

        if (elapsed_ms >= MOUNT_SEARCH_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SEARCH_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;
    }

    case AUTO_MOUNT_FULL_LOCK:
        if (in->current_stage != STAGE_GRAB_CARRY)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        /* S5 二阶段: 锁定当前实际 X/Z 坐标, DM4310 升至满力锁死并确认形封闭稳态 */
        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = ctx.locked_x_mm;
        gantry_cmd->z_target_mm = ctx.locked_z_mm;
        gantry_cmd->x_compliance_scale = MOUNT_X_COMPLIANCE_LOCK;
        gantry_cmd->z_load_state = 0u;

        *desired_hold_mode = GRIPPER_CLOSE;
        gripper_cmd->gripper_mode = GRIPPER_CLOSE;
        gripper_cmd->kp = MOUNT_GRIPPER_LOCK_KP;
        gripper_cmd->kd = MOUNT_GRIPPER_LOCK_KD;
        gripper_cmd->target_torque_nm = close_dir * MOUNT_GRIPPER_LOCK_TORQUE_NM;

        if (elapsed_ms >= MOUNT_LOCK_DWELL_MS)
        {
            if (in->gripper_ready && IsGripperSeated(in->gripper->position_rad))
            {
                ctx.carrying_load = 1u;
                EnterState(AUTO_MOUNT_LIFT_OFF, in);
            }
            else
            {
                /* 满力锁死阶段弹出凹槽, 安全中止不强行起吊 */
                TriggerFault(AUTO_MOUNT_FAULT_SEARCH_TIMEOUT);
                ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
                return 0u;
            }
        }
        break;

    case AUTO_MOUNT_LIFT_OFF:
        if (in->current_stage != STAGE_GRAB_CARRY || !in->gripper_ready)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        /* S5 阶段3a: 切至满载(4.06+1.60kg) 重力前馈, 平滑抬升脱离置物台 */
        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = ctx.locked_x_mm;
        gantry_cmd->z_target_mm = SmoothRamp(elapsed_ms, MOUNT_LIFT_TIME_MS, ctx.traj_start_z_mm, MOUNT_Z_CARRY_HIGH_MM);
        gantry_cmd->x_compliance_scale = 1.0f;
        gantry_cmd->z_load_state = 1u;

        *desired_hold_mode = GRIPPER_CLOSE;
        gripper_cmd->gripper_mode = GRIPPER_CLOSE;
        gripper_cmd->kp = MOUNT_GRIPPER_LOCK_KP;
        gripper_cmd->kd = MOUNT_GRIPPER_LOCK_KD;
        gripper_cmd->target_torque_nm = close_dir * MOUNT_GRIPPER_LOCK_TORQUE_NM;

        if (elapsed_ms >= MOUNT_LIFT_TIME_MS &&
            fabsf(in->gantry->z_pos_mm - MOUNT_Z_CARRY_HIGH_MM) <= MOUNT_POS_TOL_MM)
        {
            EnterState(AUTO_MOUNT_CARRY_TO_DOCK, in);
        }
        else if (elapsed_ms >= MOUNT_MOVE_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;

    case AUTO_MOUNT_CARRY_TO_DOCK:
        if (in->current_stage != STAGE_GRAB_CARRY || !in->gripper_ready)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = SmoothRamp(elapsed_ms, MOUNT_CARRY_TIME_MS, ctx.traj_start_x_mm, MOUNT_X_DOCK_MM);
        gantry_cmd->z_target_mm = MOUNT_Z_CARRY_HIGH_MM;
        gantry_cmd->x_compliance_scale = 1.0f;
        gantry_cmd->z_load_state = 1u;

        *desired_hold_mode = GRIPPER_CLOSE;
        gripper_cmd->gripper_mode = GRIPPER_CLOSE;
        gripper_cmd->kp = MOUNT_GRIPPER_LOCK_KP;
        gripper_cmd->kd = MOUNT_GRIPPER_LOCK_KD;
        gripper_cmd->target_torque_nm = close_dir * MOUNT_GRIPPER_LOCK_TORQUE_NM;

        if (elapsed_ms >= MOUNT_CARRY_TIME_MS &&
            fabsf(in->gantry->x_pos_mm - MOUNT_X_DOCK_MM) <= MOUNT_POS_TOL_MM)
        {
            EnterState(AUTO_MOUNT_COMPLIANT_DESCEND, in);
        }
        else if (elapsed_ms >= MOUNT_MOVE_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;

    case AUTO_MOUNT_COMPLIANT_DESCEND:
    {
        if (in->current_stage != STAGE_GRAB_CARRY || !in->gripper_ready)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            return 0u;
        }
        /* S5 阶段4a: X 降为 12% 柔顺浮动配合四面 45° 漏斗自对正, Z 高刚度平滑下压至过行程深度 */
        float z_goal = MOUNT_Z_DOCK_MM - MOUNT_Z_OVERPRESS_MM;
        float x_dither = 0.0f;
        if (elapsed_ms >= MOUNT_DOCK_DITHER_START_MS &&
            in->gantry->z_pos_mm > (MOUNT_Z_DOCK_MM + MOUNT_DOCK_HANGUP_Z_MM))
        {
            float dt_dither_s = (float)(elapsed_ms - MOUNT_DOCK_DITHER_START_MS) * 0.001f;
            x_dither = MOUNT_DOCK_DITHER_X_MM * sinf(AUTO_MOUNT_TWO_PI * MOUNT_DOCK_DITHER_FREQ_HZ * dt_dither_s);
        }

        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_target_mm = MOUNT_X_DOCK_MM + x_dither;
        gantry_cmd->z_target_mm = SmoothRamp(elapsed_ms, MOUNT_DESCEND_TIME_MS, ctx.traj_start_z_mm, z_goal);
        gantry_cmd->x_compliance_scale = MOUNT_X_COMPLIANCE_DOCK;
        gantry_cmd->z_load_state = 1u;

        *desired_hold_mode = GRIPPER_CLOSE;
        gripper_cmd->gripper_mode = GRIPPER_CLOSE;
        gripper_cmd->kp = MOUNT_GRIPPER_DOCK_KP;
        gripper_cmd->kd = MOUNT_GRIPPER_LOCK_KD;
        gripper_cmd->target_torque_nm = close_dir * MOUNT_GRIPPER_DOCK_TORQUE_NM;

        if (elapsed_ms >= MOUNT_DESCEND_TIME_MS &&
            (in->gantry->z_pos_mm <= (MOUNT_Z_DOCK_MM + MOUNT_DOCK_HANGUP_Z_MM) || in->load_secured))
        {
            EnterState(AUTO_MOUNT_OVERPRESS_LOCK, in);
        }
        else if (elapsed_ms >= MOUNT_DOCK_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_DOCK_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;
    }

    case AUTO_MOUNT_OVERPRESS_LOCK:
        if ((in->current_stage != STAGE_GRAB_CARRY && in->current_stage != STAGE_CHECK_RELEASE) ||
            !in->gripper_ready)
        {
            TriggerFault(AUTO_MOUNT_FAULT_SAFETY_STOP);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        /* S5 阶段4b: 在抓取阶段维持 Z 过行程下压克服 20N Pogo-Pin; 切入检查阶段后保持零速静待 ReleaseAllowed */
        if (in->current_stage == STAGE_GRAB_CARRY)
        {
            gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
            gantry_cmd->x_target_mm = MOUNT_X_DOCK_MM;
            gantry_cmd->z_target_mm = MOUNT_Z_DOCK_MM - MOUNT_Z_OVERPRESS_MM;
            gantry_cmd->x_compliance_scale = MOUNT_X_COMPLIANCE_OVERPRESS;
            gantry_cmd->z_load_state = 1u;
        }
        else
        {
            gantry_cmd->gantry_mode = GANTRY_HOLD;
            gantry_cmd->x_compliance_scale = 1.0f;
            gantry_cmd->z_load_state = 1u;
        }

        *desired_hold_mode = GRIPPER_CLOSE;
        gripper_cmd->gripper_mode = GRIPPER_CLOSE;
        gripper_cmd->kp = MOUNT_GRIPPER_DOCK_KP;
        gripper_cmd->kd = MOUNT_GRIPPER_LOCK_KD;
        gripper_cmd->target_torque_nm = close_dir * MOUNT_GRIPPER_DOCK_TORQUE_NM;

        /* 满足过行程稳态且硬件落座锁扣全部就绪后, 持续请求 STAGE_CHECK_RELEASE (兼容 F 支路退网耗时) */
        if (in->current_stage == STAGE_GRAB_CARRY &&
            elapsed_ms >= MOUNT_OVERPRESS_MIN_MS &&
            in->load_secured)
        {
            if (action)
                action->request_check_release = 1u;
        }
        else if (in->current_stage == STAGE_CHECK_RELEASE && in->release_allowed)
        {
            /* 严格经由 STAGE_CHECK_RELEASE + ReleaseAllowed() 验签后才允许松爪 */
            ctx.carrying_load = 0u;
            EnterState(AUTO_MOUNT_RELEASE_OPEN, in);
            break;
        }

        if (elapsed_ms >= MOUNT_WAIT_LOCK_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_DOCK_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;

    case AUTO_MOUNT_RELEASE_OPEN:
        if (in->current_stage != STAGE_CHECK_RELEASE || !in->release_allowed)
        {
            TriggerFault(AUTO_MOUNT_FAULT_INTERLOCK_LOST);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        /* 松爪期间龙门架保持静止 HOLD, 等 OpenConfirmed() 后由 FilterTransferOutputs 置位 motion_armed */
        gantry_cmd->gantry_mode = GANTRY_HOLD;
        gantry_cmd->x_compliance_scale = 1.0f;
        gantry_cmd->z_load_state = 0u;

        *desired_hold_mode = GRIPPER_OPEN;
        gripper_cmd->gripper_mode = GRIPPER_OPEN;
        gripper_cmd->kp = GRIPPER_DEFAULT_KP;
        gripper_cmd->kd = GRIPPER_DEFAULT_KD;
        gripper_cmd->target_torque_nm = 0.0f;

        if (in->open_confirmed && in->motion_armed && in->gantry_motion_clear && !in->raw_stowed)
        {
            EnterState(AUTO_MOUNT_RETRACT_CLEAR, in);
        }
        else if (elapsed_ms >= MOUNT_RELEASE_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;

    case AUTO_MOUNT_RETRACT_CLEAR:
    {
        if (in->current_stage != STAGE_CHECK_RELEASE ||
            !in->release_allowed ||
            !in->open_confirmed ||
            !in->motion_armed)
        {
            TriggerFault(AUTO_MOUNT_FAULT_INTERLOCK_LOST);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        /* S5 阶段5b: 先 X 向后退让避开已装好云台, 再 Z 抬升至停泊高度 */
        gantry_cmd->gantry_mode = GANTRY_AUTO_POS;
        gantry_cmd->x_compliance_scale = 1.0f;
        gantry_cmd->z_load_state = 0u;

        if (elapsed_ms < MOUNT_RETRACT_X_TIME_MS)
        {
            gantry_cmd->x_target_mm = SmoothRamp(elapsed_ms, MOUNT_RETRACT_X_TIME_MS,
                                                 ctx.traj_start_x_mm, MOUNT_X_CLEAR_MM);
            gantry_cmd->z_target_mm = ctx.traj_start_z_mm;
        }
        else
        {
            uint32_t z_elapsed = elapsed_ms - MOUNT_RETRACT_X_TIME_MS;
            gantry_cmd->x_target_mm = MOUNT_X_CLEAR_MM;
            gantry_cmd->z_target_mm = SmoothRamp(z_elapsed, MOUNT_RETRACT_Z_TIME_MS,
                                                 ctx.traj_start_z_mm, MOUNT_Z_CLEAR_MM);
        }

        *desired_hold_mode = GRIPPER_OPEN;
        gripper_cmd->gripper_mode = GRIPPER_OPEN;
        gripper_cmd->kp = GRIPPER_DEFAULT_KP;
        gripper_cmd->kd = GRIPPER_DEFAULT_KD;
        gripper_cmd->target_torque_nm = 0.0f;

        uint32_t total_retract_ms = MOUNT_RETRACT_X_TIME_MS + MOUNT_RETRACT_Z_TIME_MS;
        if (elapsed_ms >= total_retract_ms &&
            fabsf(in->gantry->x_pos_mm - MOUNT_X_CLEAR_MM) <= MOUNT_POS_TOL_MM &&
            fabsf(in->gantry->z_pos_mm - MOUNT_Z_CLEAR_MM) <= MOUNT_POS_TOL_MM)
        {
            EnterState(AUTO_MOUNT_DONE, in);
        }
        else if (elapsed_ms >= MOUNT_MOVE_TIMEOUT_MS)
        {
            TriggerFault(AUTO_MOUNT_FAULT_TIMEOUT);
            ResetSafeOutputsOnFault(gantry_cmd, gripper_cmd, desired_hold_mode);
            return 0u;
        }
        break;
    }

    default:
        return 0u;
    }

    return 1u;
#endif
}
