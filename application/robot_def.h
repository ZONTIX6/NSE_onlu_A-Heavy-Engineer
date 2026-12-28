/**
 * @file robot_def.h
 * @brief RMUL 2027 重装机器人单 A 板配置与跨应用 Pub/Sub 数据结构定义
 *        严格对齐《RMUL2027重装_CAN分阶段调度与四轮同总线方案.md》与跃鹿框架规范
 *
 * CAN1 固定段: 龙门架 4x M3508 (ID 1=左X, 2=右X, 3=左Z, 4=右Z), TX 0x200 (Group 1), RX 0x201~0x204
 * CAN1 可拆段: 云台 3x M3508 (ID 5=左摩擦轮, 6=右摩擦轮, 7=拨弹) + 1x GM6020 (ID 4=俯仰),
 *              共用 TX 0x1FF (Group 0), RX 0x205~0x208
 * CAN2 固定段: 底盘 4x M3508 (ID 1=LF, 2=LB, 3=RB, 4=RF), TX 0x200 (Group 4), RX 0x201~0x204
 * CAN2 固定段: 夹爪 1x DM4310 (MIT, TX 0x001, RX 0x011)
 * PWM 独立段: 20KG 图传/云台舵机 (TIM4_CH1 -> PD12, 不占电机 CAN)
 */
#pragma once
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "stdint.h"

/* ========================== 主控与功能开关 ========================== */
/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD // 底盘板
// #define GIMBAL_BOARD  // 云台板

/* 检查主控板定义冲突,只允许一个开发板定义存在 */
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif
#if !defined(ONE_BOARD) && !defined(CHASSIS_BOARD) && !defined(GIMBAL_BOARD)
#error You must define one board type: ONE_BOARD, CHASSIS_BOARD, or GIMBAL_BOARD.
#endif

/* 双板仅连接云台板 CAN2 与底盘板 CAN1，隔离两组 0x200 电机。 */
#define BOARD_LINK_MAX_AGE_MS 20u
#define BOARD_LINK_GIMBAL_CAN (&hcan2)
#define BOARD_LINK_CHASSIS_CAN (&hcan1)
/* 双板 CANComm 通信 ID (不与 DJI 0x201~0x208 及 DM 0x001/0x011 冲突) */
#define BOARD_CAN_COMM_CHASSIS_TX_ID 0x311u
#define BOARD_CAN_COMM_GIMBAL_TX_ID 0x312u

/* 子系统与可选控制方案开关: 1=启用, 0=暂时关闭(便于台架分步调试) */
#define HEAVY_ENABLE_CHASSIS 1      // CAN2 四轮底盘 (M3508 ID 1~4)
#define HEAVY_ENABLE_GANTRY 1       // CAN1 龙门架 X/Z 双驱 (M3508 ID 1~4)
#define HEAVY_ENABLE_GRIPPER 1      // CAN2 夹爪 (DM4310 TX 0x001 / RX 0x011)
#define HEAVY_ENABLE_GIMBAL 1       // CAN1 可拆云台俯仰 (GM6020 ID 4, RX 0x208)
#define HEAVY_ENABLE_SHOOT 1        // CAN1 可拆发射 (M3508 ID 5/6/7, RX 0x205~0x207)
#define HEAVY_ENABLE_CAM_SERVO 1    // TIM4_CH1 (PD12) 20KG 图传/云台 PWM 舵机
#define HEAVY_ENABLE_POWER_LIMIT 1  // CAN2 四轮 50W 统一功率限制
#define HEAVY_ENABLE_REFEREE 0       // 暂时关闭: 接入 USART6 裁判串口并校验协议后改为 1
#define HEAVY_ENABLE_VISION 0        // 暂时关闭: 接入 UART8 视觉自瞄后改为 1
#define HEAVY_ENABLE_MOUSE_KEY 0     // 暂时关闭: 接入图传键鼠并确认按键映射后改为 1
#define HEAVY_MOUSE_KEY_VIDEO 0      // 0=遥控器 DBUS 键鼠，1=独立图传 0x0304；都要求 DBUS 安全开关
#define HEAVY_VIDEO_UART (&huart2)   // 仅在上面两个键鼠开关都开启时注册，需核实板端接线
#define HEAVY_ENABLE_GANTRY_SYNC 0     // 暂时关闭: 标定双侧方向与回零基准后再开启双驱同步闭环
#define HEAVY_ENABLE_AUTO_HANDOVER 0   // 暂时关闭: 硬件落座/锁扣/支路采样就绪后再开启自动交接
#define HEAVY_ENABLE_AUTO_MOUNT 1      // 启用 MuJoCo 验证的 S5 混合柔顺闭环装头状态机(默认待机, 需显式触发)
#define HEAVY_AUTO_MOUNT_REQUIRE_REF 1 // 1=自动装头要求完成物理回零(实车推荐); 0=仅限台架联调(以上电初值作相对零点)

/* ========================== 硬件 ID 与通道映射 ========================== */
/* CAN1 固定段: 龙门架 (0x200 / RX 0x201~0x204) */
#define GANTRY_XL_CAN_ID 1u
#define GANTRY_XR_CAN_ID 2u
#define GANTRY_ZL_CAN_ID 3u
#define GANTRY_ZR_CAN_ID 4u

/* CAN1 可拆段: 云台与发射 (0x1FF / RX 0x205~0x208) */
#define SHOOT_FRIC_L_CAN_ID 5u
#define SHOOT_FRIC_R_CAN_ID 6u
#define SHOOT_LOADER_CAN_ID 7u
#define GIMBAL_PITCH_CAN_ID 4u // GM6020 拨码4 -> 0x1FF槽4, 反馈0x208, 不与Z轴C620的0x204冲突

/* CAN2 固定段: 底盘四轮 (0x200 / RX 0x201~0x204) */
#define CHASSIS_LF_CAN_ID 1u
#define CHASSIS_LB_CAN_ID 2u
#define CHASSIS_RB_CAN_ID 3u
#define CHASSIS_RF_CAN_ID 4u

/* CAN2 固定段: DM4310 夹爪 */
#define GRIPPER_DM_TX_ID 0x001u
#define GRIPPER_DM_RX_ID 0x011u

/* PWM 独立段: 20KG 图传/云台舵机 */
#define CAM_SERVO_PWM_TIMER (&htim4)
#define CAM_SERVO_PWM_CHANNEL TIM_CHANNEL_1
#define CAM_SERVO_PWM_PERIOD_MS 20.0f
#define CAM_SERVO_MIN_PULSE_US 500.0f
#define CAM_SERVO_MAX_PULSE_US 2500.0f
#define CAM_SERVO_MIN_ANGLE_DEG 0.0f
#define CAM_SERVO_MAX_ANGLE_DEG 180.0f
#define CAM_SERVO_DEFAULT_ANGLE_DEG 90.0f

/* ========================== 机械与控制参数 ========================== */
/* 底盘几何与运动学 (麦克纳姆轮) */
#define CHASSIS_CMD_DIR_TRIM_DEG 0.0f     // 平动命令方向零偏修正 (deg, 麦轮默认 0)
#define WHEEL_BASE 350.0f                 // 纵向轴距 (mm)
#define TRACK_WIDTH 300.0f                // 横向轮距 (mm)
#define CHASSIS_POWER_LIMIT_DEFAULT 50.0f // RMUL 2027 重装装配前后底盘均限 50 W
#define CHASSIS_MAX_WHEEL_APS 24000.0f    // 单轮最大目标角速度 (deg/s, 约 4000 rpm)
#define CHASSIS_FINE_ALIGN_SCALE 0.35f    // 工作台精对位降速系数
#define CHASSIS_STATIONARY_APS 120.0f     // 判定底盘停稳的轮速阈值 (deg/s)

/* 龙门架参数 (左右对称反装时可在对应反转宏调整) */
#define GANTRY_X_MAX_APS 18000.0f  // X 轴最大目标转速 (deg/s, 约 3000 rpm)
#define GANTRY_Z_MAX_APS 9000.0f   // Z 轴最大目标转速 (deg/s, 约 1500 rpm)
#define GANTRY_X_MAX_SKEW_DEG 360.0f
#define GANTRY_Z_MAX_SKEW_DEG 180.0f
#define GANTRY_REFERENCE_MAX_APS 30.0f // 回零确认时四台转子的静止阈值，需标定

/* 龙门架自动装头运动学、柔顺控制与两档重力前馈 (需实车标定, 当前为 MuJoCo 仿真默认值) */
#define GANTRY_X_DEG_PER_MM 54.4f        // X 轴转子角与位移换算 (deg/mm, 19:1 配合 ~20mm 半径同步轮估算, 需实车标定)
#define GANTRY_Z_DEG_PER_MM 54.4f        // Z 轴转子角与位移换算 (deg/mm, 需实车标定)
#define GANTRY_X_MIN_MM (-160.0f)        // X 轴软件行程下限 (mm, 避让位 -148mm)
#define GANTRY_X_MAX_MM 280.0f           // X 轴软件行程上限 (mm, 置物台 +237.5mm)
#define GANTRY_Z_MIN_MM (-25.0f)         // Z 轴软件行程下限 (mm, 允许过行程预压)
#define GANTRY_Z_MAX_MM 260.0f           // Z 轴软件行程上限 (mm, 搬运位 +185mm)
#define GANTRY_X_SPEED_MAX_OUT 10000.0f  // X 轴速度环满刚度输出限幅 (C620 指令量纲)
#define GANTRY_X_SPEED_INT_LIMIT 2000.0f // X 轴速度环满刚度积分限幅
#define GANTRY_Z_SPEED_MAX_OUT 10000.0f  // Z 轴速度环满刚度输出限幅 (S5 方案 Z 轴全程保持高刚度)
#define GANTRY_X_POS_KP 4.5f             // X 轴位置外环比例增益 ((mm/s)/mm, 需实车整定)
#define GANTRY_Z_POS_KP 5.0f             // Z 轴位置外环比例增益 ((mm/s)/mm, 需实车整定)
#define GANTRY_AUTO_X_MAX_APS 12000.0f   // 自动装头 X 轴安全限速 (deg/s)
#define GANTRY_AUTO_Z_MAX_APS 7200.0f    // 自动装头 Z 轴安全限速 (deg/s)
#define GANTRY_X_MIN_COMPLIANCE 0.08f    // X 轴柔顺限流比例安全下限
#define GANTRY_Z_FF_SIGN (1.0f)          // Z 重力前馈方向符号: +1.0=ZL 正电流向上托举; 实车若反向改 -1.0
#define GANTRY_Z_FF_EMPTY_CURRENT 1090.0f  // 空载(4.06kg) 单侧 M3508 重力前馈指令 (~1.33A, 需台架空载悬停标定)
#define GANTRY_Z_FF_LOADED_CURRENT 1520.0f // 满载(+1.60kg 云台) 单侧 M3508 重力前馈指令 (~1.85A, 需带载悬停标定)
#define GANTRY_Z_FF_MAX_CURRENT 4000.0f    // Z 重力前馈安全幅值上限

/* 夹爪 DM4310 MIT 参数 (实车标定后修改) */
#define GRIPPER_OPEN_POS_RAD 0.0f
#define GRIPPER_OPEN_TOLERANCE_RAD 0.05f // 需台架标定
#define GRIPPER_CLOSE_POS_RAD 1.2f
#define GRIPPER_DEFAULT_KP 15.0f
#define GRIPPER_DEFAULT_KD 0.8f
#define GRIPPER_MAX_TORQUE_NM 4.0f

/* S5 最优装头航点与闭环寻槽/盲插参数 (需实车标定, 当前为 MuJoCo 仿真验证默认值) */
#define MOUNT_X_STAND_MM 237.5f         // 置物台抓取标称 X 位 (mm)
#define MOUNT_X_DOCK_MM (-61.5f)        // 底盘 42mm 弹口盲插对正 X 位 (mm)
#define MOUNT_X_CLEAR_MM (-148.0f)      // 松爪后退让避让 X 位 (mm)
#define MOUNT_Z_STAND_MM 5.5f           // 置物台凹槽标称 Z 位 (mm, 重力下沉已由空载 FF 补偿)
#define MOUNT_Z_CARRY_HIGH_MM 185.0f    // 安全搬运净空 Z 位 (mm)
#define MOUNT_Z_DOCK_MM 1.3f            // 底盘盲插底座标称落座 Z 位 (mm, 重力下沉已由满载 FF 补偿)
#define MOUNT_Z_OVERPRESS_MM 7.0f       // 对抗 20N Pogo-Pin 的 Z 向下过行程预压深度 (mm)
#define MOUNT_Z_CLEAR_MM 45.0f          // 退让完成后的停泊高度 Z 位 (mm)
#define MOUNT_POS_TOL_MM 4.0f           // 自动装头各航点到位判据容差 (mm)

/* S5 DM4310 编码器闭环入槽判据与两阶段夹紧参数 (需实车标定) */
#define MOUNT_GRIPPER_SOFT_POS_RAD 1.12f    // 一阶段柔顺自定心合爪目标位 (rad)
#define MOUNT_GRIPPER_SEATED_POS_RAD 1.02f  // 判定双侧凸耳深嵌凹槽的编码器阈值 (rad, 对应仿真 85% 闭合深度)
#define MOUNT_GRIPPER_STALL_VEL_RAD_S 0.35f // 判定入槽稳态的速度阈值 (rad/s)
#define MOUNT_GRIPPER_SOFT_KP 7.5f          // 一阶段自定心刚度 (~50%)
#define MOUNT_GRIPPER_SOFT_KD 0.8f          // 一阶段/寻槽期阻尼
#define MOUNT_GRIPPER_SOFT_TORQUE_NM 1.2f   // 一阶段柔顺合爪偏置力矩幅值 (Nm, 自动按闭合方向取号)
#define MOUNT_GRIPPER_SEARCH_KP 6.8f        // 螺旋寻槽期夹爪刚度 (~45%)
#define MOUNT_GRIPPER_SEARCH_TORQUE_NM 1.0f // 螺旋寻槽期轻柔偏置力矩幅值 (Nm)
#define MOUNT_GRIPPER_LOCK_KP 18.0f         // 入槽后二阶段满力锁死刚度
#define MOUNT_GRIPPER_LOCK_KD 1.0f          // 锁死/搬运期阻尼
#define MOUNT_GRIPPER_LOCK_TORQUE_NM 2.5f   // 入槽后满力锁死偏置力矩幅值 (Nm, <= GRIPPER_MAX_TORQUE_NM)
#define MOUNT_GRIPPER_DOCK_KP 14.0f         // 漏斗下压插入期夹爪刚度 (~80% 减少过约束)
#define MOUNT_GRIPPER_DOCK_TORQUE_NM 2.2f   // 漏斗下压插入期偏置力矩幅值 (Nm)

/* S5 X 轴分阶段柔顺比例与 X-Z 螺旋寻槽 / 挂缘微抖参数 */
#define MOUNT_X_COMPLIANCE_SOFT 0.12f       // 一阶段自定心 X 轴柔顺限流比例 (12%)
#define MOUNT_X_COMPLIANCE_SEARCH 0.35f     // 螺旋寻槽期 X 轴柔顺限流比例 (35%)
#define MOUNT_X_COMPLIANCE_LOCK 0.60f       // 锁死过渡期 X 轴限流比例 (60%)
#define MOUNT_X_COMPLIANCE_DOCK 0.12f       // 漏斗下压插入期 X 轴柔顺限流比例 (12%)
#define MOUNT_X_COMPLIANCE_OVERPRESS 0.15f  // 过行程预压等待锁扣期 X 轴柔顺限流比例 (15%)
#define MOUNT_SEARCH_X_AMP_MM 14.0f         // X-Z 螺旋寻槽 X 振幅 (mm)
#define MOUNT_SEARCH_X_FREQ_HZ 0.90f        // X-Z 螺旋寻槽 X 频率 (Hz)
#define MOUNT_SEARCH_Z_AMP_MM 10.0f         // X-Z 螺旋寻槽 Z 振幅 (mm)
#define MOUNT_SEARCH_Z_FREQ_HZ 0.45f        // X-Z 螺旋寻槽 Z 频率 (Hz)
#define MOUNT_DOCK_DITHER_X_MM 7.0f         // 漏斗挂缘时 X 轴微抖振幅 (mm)
#define MOUNT_DOCK_DITHER_FREQ_HZ 2.50f     // 漏斗挂缘时 X 轴微抖频率 (Hz)
#define MOUNT_DOCK_HANGUP_Z_MM 3.0f         // 下压尾段 Z 仍高于底座该高度时触发微抖 (mm)

/* S5 各阶段轨迹时长与安全超时 (ms) */
#define MOUNT_ALIGN_TIME_MS 500u
#define MOUNT_EXTEND_TIME_MS 1100u
#define MOUNT_GRIPPER_RAMP_MS 350u
#define MOUNT_SOFT_CLAMP_TIME_MS 700u
#define MOUNT_SEAT_CONFIRM_MS 100u
#define MOUNT_SEARCH_TIMEOUT_MS 3000u
#define MOUNT_LOCK_DWELL_MS 350u
#define MOUNT_LIFT_TIME_MS 1200u
#define MOUNT_CARRY_TIME_MS 1800u
#define MOUNT_DESCEND_TIME_MS 1600u
#define MOUNT_DOCK_DITHER_START_MS 1200u
#define MOUNT_OVERPRESS_MIN_MS 600u
#define MOUNT_RETRACT_X_TIME_MS 850u
#define MOUNT_RETRACT_Z_TIME_MS 750u
#define MOUNT_MOVE_TIMEOUT_MS 4500u
#define MOUNT_DOCK_TIMEOUT_MS 4500u
#define MOUNT_WAIT_LOCK_TIMEOUT_MS 10000u
#define MOUNT_RELEASE_TIMEOUT_MS 3000u
#define MOUNT_RC_TRIGGER_HOLD_MS 500u       // 遥控器触发 S5 自动装头长按防误触时长 (ms)

/* 云台俯仰与 42mm 发射参数 */
#define PITCH_HORIZON_ECD 3412u
#define PITCH_MIN_ANGLE_DEG (-20.0f)
#define PITCH_MAX_ANGLE_DEG 35.0f
#define REDUCTION_RATIO_LOADER 19.0f   // 42mm 拨弹 M3508 减速比
#define ONE_BULLET_DELTA_ANGLE 60.0f   // 单发 42mm 弹丸拨盘输出轴转角 (deg, 实车核定)
#define SHOOT_FRIC_TARGET_APS 28000.0f // 摩擦轮目标转子角速度 (deg/s, 实车测速标定)
#define SHOOT_LOADER_REV_APS (-3600.0f)

/* 在线与退网判据 (对齐方案第 2 节与第 5.3 节) */
#define MOTOR_ONLINE_MAX_AGE_MS 20u     // 最新帧龄上限 (ms)
#define MOTOR_ONLINE_MIN_FRAMES 10u     // 上电验帧最少连续有效帧数
#define MOTOR_ABSENT_CONFIRM_MS 100u    // 判定支路已退网的无帧持续时间 (ms)

#pragma pack(1)
/* ========================== 控制模式与阶段枚举 ========================== */

typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

/**
 * @brief RMUL 2027 重装 CAN 分阶段调度状态 (严格对应方案第 2 节状态转移表)
 */
typedef enum
{
    STAGE_GRAB_CARRY = 0,   // 阶段0: 抓取/搬运 (CAN1: 龙门架0x200; CAN2: 四轮0x200 + DM4310)
    STAGE_CHECK_RELEASE,    // 阶段1: 接口检查/松爪/收回 (CAN1: 0x200 + 0x1FF零输出检0x208; CAN2: 停车 + DM)
    STAGE_HANDOVER_CONFIRM, // 阶段2: 交接确认 (CAN1: 停0x200等龙门架退网, 保0x1FF零输出; CAN2: 四轮 + DM禁能停发)
    STAGE_MOUNTED_RUN,      // 阶段3: 装好运行 (CAN1: 仅0x1FF控U5/U6/U7+GM6020; CAN2: 仅四轮0x200)
    STAGE_UNMOUNT_PREP,     // 阶段4: 反向拆卸准备 (停上装、验证U5/U6/U7退网)
    STAGE_REACQUIRE,        // 阶段5: 重建基准，张爪接近，确认抓牢
} Heavy_Stage_e;

/* 底盘模式 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0, // 电流零输入/急停/联停
    CHASSIS_STOP_HOLD,      // 主动零速驻车(对接/检查阶段维持停车控制)
    CHASSIS_DRIVE,          // 正常全向行驶
    CHASSIS_FINE_ALIGN,     // 工作台低速精对位
} chassis_mode_e;

/* 龙门架模式 */
typedef enum
{
    GANTRY_POWER_OFF = 0, // 龙门架已下电退出 CAN1, 停发 0x200
    GANTRY_ZERO_FORCE,    // 失能零输出(通电但清槽)
    GANTRY_HOLD,          // 零速保持
    GANTRY_MANUAL,        // 遥控手动速度控制
    GANTRY_AUTO_POS,      // S5 自动装头闭环位置控制(Z 高刚度+两档重力前馈, X 动态柔顺限流)
} gantry_mode_e;

/* S5 混合柔顺闭环自动装头状态机 */
typedef enum
{
    AUTO_MOUNT_IDLE = 0,          // 待机(正常手动模式)
    AUTO_MOUNT_ALIGN_OPEN,        // 阶段1a: Z 到置物台标称高度 + DM4310 张爪确认
    AUTO_MOUNT_EXTEND_STAND,      // 阶段1b: X 平滑前伸至置物台标称位
    AUTO_MOUNT_SOFT_CLAMP,        // 阶段2a: X 柔顺卸荷(12%) + Z 刚性保高 + DM 轻柔合爪自定心
    AUTO_MOUNT_SPIRAL_SEARCH,     // 阶段2b: 编码器检出卡缘 -> X-Z 螺旋微摆寻槽直到入槽
    AUTO_MOUNT_FULL_LOCK,         // 阶段2c: 锁定当前实际 X/Z 坐标 + DM 满力锁死确认
    AUTO_MOUNT_LIFT_OFF,          // 阶段3a: 切满载重力前馈 + Z 平滑抬升至安全搬运高度
    AUTO_MOUNT_CARRY_TO_DOCK,     // 阶段3b: X 平滑回撤至底盘 42mm 弹口盲插中心
    AUTO_MOUNT_COMPLIANT_DESCEND, // 阶段4a: X 柔顺浮动(12%) + Z 平滑下压入漏斗(挂缘触发 X 微抖)
    AUTO_MOUNT_OVERPRESS_LOCK,    // 阶段4b: Z 过行程预压对抗 20N Pogo-Pin + 等硬件落座/锁扣与检查阶段
    AUTO_MOUNT_RELEASE_OPEN,      // 阶段5a: 仅在 STAGE_CHECK_RELEASE 且 ReleaseAllowed 后松爪确认
    AUTO_MOUNT_RETRACT_CLEAR,     // 阶段5b: 确认 motion_armed 后 X 退让避让 + Z 抬升至停泊位
    AUTO_MOUNT_DONE,              // 自动装头完成(待原状态机推进至 STAGE_HANDOVER_CONFIRM)
    AUTO_MOUNT_FAULT,             // 异常或人工中止(龙门架安全 HOLD, 保持已有抓持不坠落)
} Heavy_AutoMount_State_e;

/* S5 自动装头中止/故障原因码(供 RTT 日志与调试观测) */
typedef enum
{
    AUTO_MOUNT_FAULT_NONE = 0,
    AUTO_MOUNT_FAULT_PRECHECK,       // 启动前检未通过(非抓取阶段/底盘未停稳/未回零/电机离线等)
    AUTO_MOUNT_FAULT_OPERATOR_ABORT, // 操作手拨杆或摇杆主动接管中止
    AUTO_MOUNT_FAULT_SAFETY_STOP,    // 急停/遥控失联/CAN 异常/阶段故障触发中止
    AUTO_MOUNT_FAULT_TIMEOUT,        // 运动或松爪阶段超时
    AUTO_MOUNT_FAULT_SEARCH_TIMEOUT, // 螺旋寻槽超时未检测到 DM4310 编码器入槽
    AUTO_MOUNT_FAULT_DOCK_TIMEOUT,   // 盲插下压或等待硬件落座锁扣超时
    AUTO_MOUNT_FAULT_INTERLOCK_LOST, // 检查释放阶段互锁信号丢失
} Heavy_AutoMount_Fault_e;

/* DM4310 夹爪模式 */
typedef enum
{
    GRIPPER_TX_OFF = 0,  // 驱动器禁能并停止周期 CAN2 交互
    GRIPPER_ZERO_TORQUE, // 取消待使能，仅发零力矩 MIT 帧
    GRIPPER_OPEN,        // 松爪/张开目标位
    GRIPPER_CLOSE,       // 闭合抓取目标位
    GRIPPER_MANUAL,      // 手动控制目标位/力矩
} gripper_mode_e;

/* 可拆云台俯仰模式 */
typedef enum
{
    GIMBAL_OFFLINE = 0, // 未对接/停发 0x1FF
    GIMBAL_ZERO_FORCE,  // 0x1FF 零输出(接口检查与交接确认期保持 0x208 在线监测)
    GIMBAL_ACTIVE,      // 装好运行, 俯仰闭环接管
} gimbal_mode_e;

/* 可拆发射机构模式 */
typedef enum
{
    SHOOT_OFF = 0, // F 支路未上电或禁止
    SHOOT_STANDBY, // F 支路上电零输出自检
    SHOOT_ON,      // 允许发射
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0,
    FRICTION_ON,
} friction_mode_e;

typedef enum
{
    LOAD_STOP = 0,
    LOAD_REVERSE,
    LOAD_1_BULLET,
    LOAD_BURSTFIRE,
} loader_mode_e;

typedef struct
{
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ========================== 硬件互锁与交接输入(独立布尔, 严禁合并) ========================== */
typedef struct
{
    uint8_t seat_left;                  // 左侧落座开关
    uint8_t seat_right;                 // 右侧落座开关
    uint8_t lock_closed;                // 机械锁扣闭合检测
    uint8_t pilot_valid;                // 先导识别电阻有效
    uint8_t load_transferred;           // 锁扣已承重且卸载完成
    uint8_t g_branch_ok;                // G 支路实际电气正常
    uint8_t f_power_off_confirmed;     // F 支路已断电，独立于电压正常信号
    uint8_t f_branch_ok;                // F 支路实际电气正常
    uint8_t speed_module_online;        // 官方 42mm 测速模块在线
    uint8_t gantry_power_off_confirmed; // 龙门架专用支路已断电且电压下降确认
    uint8_t gantry_stowed_locked;       // 龙门架已退让收妥并机械锁止
    uint8_t dock_clear;               // 独立确认完全脱离接口
    uint8_t gantry_motion_clear;       // 退让/接近安全间隙
    uint8_t gantry_reference_valid;    // 本次上电已完成物理回零，基准持续可信
    uint8_t pickup_grip_confirmed;     // 独立确认反向接取抓牢
    uint8_t operator_release_permit;    // 操作手允许松爪
    uint8_t operator_turret_arm;        // 操作手人工使能上装
    uint8_t operator_stage_advance;     // 操作手触发阶段推进
    uint8_t operator_unmount_req;       // 操作手请求反向拆卸
} Heavy_Interlock_Input_s;

/* ========================== CMD -> 各应用 控制消息 ========================== */

typedef struct
{
    float vx; // 前进速度命令 (deg/s 轮速量纲基准)
    float vy; // 横移速度命令
    float wz; // 旋转速度命令
    chassis_mode_e chassis_mode;
    uint8_t clear_fault_req; // 左拨杆下且遥控在线才清除四轮联停锁存
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float x_vel_aps;          // X 轴目标转子角速度 (deg/s, GANTRY_MANUAL 使用)
    float z_vel_aps;          // Z 轴目标转子角速度 (deg/s, GANTRY_MANUAL 使用)
    float x_target_mm;        // X 轴目标位移 (mm, GANTRY_AUTO_POS 使用)
    float z_target_mm;        // Z 轴目标位移 (mm, GANTRY_AUTO_POS 使用)
    float x_compliance_scale; // X 轴柔顺限流比例 (0~1, <=0 按 1.0 处理)
    gantry_mode_e gantry_mode;
    uint8_t z_ff_enable;      // Z 轴重力前馈使能 (GANTRY_AUTO_POS 默认开启, 带载 HOLD 亦可置 1)
    uint8_t z_load_state;     // Z 轴负载档位: 0=空载前馈, 1=满载(带云台)前馈
    uint8_t reference_valid;
    uint8_t reset_session;    // 重新上电时清除旧会话多圈与 PID 历史
} Gantry_Ctrl_Cmd_s;

typedef struct
{
    gripper_mode_e gripper_mode;
    float target_pos_rad;
    float target_torque_nm;
    float kp;
    float kd;
    uint8_t reset_session;
    uint8_t reset_enable_fault;
    uint8_t clear_error_req;
} Gripper_Ctrl_Cmd_s;

typedef struct
{
    float pitch_ref_deg; // 俯仰目标角度 (deg)
    float cam_servo_deg; // 20KG PWM 图传/云台舵机目标角度 (deg)
    gimbal_mode_e gimbal_mode;
    uint8_t reset_session;
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    shoot_mode_e shoot_mode;
    friction_mode_e friction_mode;
    loader_mode_e load_mode;
    float shoot_rate; // 连发射频 (发/秒)
    uint8_t reset_session;
} Shoot_Ctrl_Cmd_s;

/* ========================== 各应用 -> CMD 反馈消息 ========================== */

typedef struct
{
    uint8_t wheel_online_mask; // bit0=LF, bit1=LB, bit2=RB, bit3=RF
    uint8_t all_wheels_online;
    uint8_t fault_latched; // 四轮联停故障锁存
    uint8_t can2_bus_off;
    uint8_t is_stationary; // 四轮均已停稳
    uint8_t referee_online;
    uint8_t power_mgmt_gimbal_out;
    uint8_t power_mgmt_chassis_out;
    uint8_t power_mgmt_shooter_out;
    float chassis_power_limit;
} Chassis_Upload_Data_s;

typedef struct
{
    uint8_t online_mask; // bit0=XL, bit1=XR, bit2=ZL, bit3=ZR
    uint8_t all_online;  // 四台均满足新鲜度与帧数要求
    uint8_t all_absent;  // 四台均已持续消失(交接确认必需)
    uint8_t referenced;
    uint8_t sync_fault;  // 双侧超差故障
    float x_skew_deg;
    float z_skew_deg;
    float x_pos_mm;      // 相对零点的双侧平均 X 位移 (mm)
    float z_pos_mm;      // 相对零点的双侧平均 Z 位移 (mm)
    float x_vel_aps;     // 双侧平均 X 转速 (deg/s)
    float z_vel_aps;     // 双侧平均 Z 转速 (deg/s)
} Gantry_Upload_Data_s;

typedef struct
{
    uint8_t online;
    uint8_t driver_enabled;
    uint8_t disable_confirmed;
    uint8_t enable_fault;
    uint8_t disable_fault;
    uint8_t error_state;
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
} Gripper_Upload_Data_s;

typedef struct
{
    uint8_t pitch_online; // CAN1 0x208 连续新鲜
    uint8_t pitch_absent; // CAN1 0x208 持续消失
    float pitch_angle_deg;
} Gimbal_Upload_Data_s;

typedef struct
{
    uint8_t online_mask; // bit0=U5(左摩擦), bit1=U6(右摩擦), bit2=U7(拨弹)
    uint8_t all_online;  // 三台 C620 均连续新鲜
    uint8_t all_absent;  // 三台 C620 均已持续消失(反向拆卸必需)
    uint8_t shoot_ready;
} Shoot_Upload_Data_s;

#pragma pack()

#endif // !ROBOT_DEF_H
