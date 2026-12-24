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
#define HEAVY_ENABLE_GANTRY_SYNC 0   // 暂时关闭: 标定双侧方向与回零基准后再开启双驱同步闭环
#define HEAVY_ENABLE_AUTO_HANDOVER 0 // 暂时关闭: 硬件落座/锁扣/支路采样就绪后再开启自动交接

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

/* 夹爪 DM4310 MIT 参数 (实车标定后修改) */
#define GRIPPER_OPEN_POS_RAD 0.0f
#define GRIPPER_OPEN_TOLERANCE_RAD 0.05f // 需台架标定
#define GRIPPER_CLOSE_POS_RAD 1.2f
#define GRIPPER_DEFAULT_KP 15.0f
#define GRIPPER_DEFAULT_KD 0.8f
#define GRIPPER_MAX_TORQUE_NM 4.0f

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
} gantry_mode_e;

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
    float x_vel_aps; // X 轴目标转子角速度 (deg/s)
    float z_vel_aps; // Z 轴目标转子角速度 (deg/s)
    gantry_mode_e gantry_mode;
    uint8_t reference_valid;
    uint8_t reset_session; // 重新上电时清除旧会话多圈与 PID 历史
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
