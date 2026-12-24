#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"

#include "robot_def.h"
#if HEAVY_ENABLE_MOUSE_KEY && HEAVY_MOUSE_KEY_VIDEO
#include "rm_referee.h"
static USARTInstance *video_uart;
static RefereeStream video_stream;
static RC_ctrl_t video_input[2];
static volatile uint32_t video_ms;
static volatile uint8_t video_seen;
#endif
#define REMOTE_CONTROL_FRAME_SIZE 18u // 遥控器接收的buffer大小
// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
/* 即使两个控制周期之间又来了好帧，也不能吞掉坏帧或短暂的急停。 */
static volatile uint8_t rc_invalid, stop_pending;
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;
static int16_t ReadSignedLE(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void DecodeMouseKeys(RC_ctrl_t input[2], const uint8_t *p)
{
    RC_ctrl_t *curr = &input[TEMP];
    curr->mouse.x = ReadSignedLE(p);
    curr->mouse.y = ReadSignedLE(p + 2);
    curr->mouse.z = ReadSignedLE(p + 4);
    curr->mouse.press_l = p[6];
    curr->mouse.press_r = p[7];

    uint16_t keys = p[8] | ((uint16_t)p[9] << 8);
    uint16_t masks[3] = { keys, (keys & (1u << Key_Ctrl)) ? keys : 0,
                          (keys & (1u << Key_Shift)) ? keys : 0 };
    _Static_assert(sizeof(Key_t) == sizeof(uint16_t), "DBUS key layout");
    for (unsigned mode = 0; mode < 3; ++mode)
    {
        uint16_t last;
        memcpy(&last, &input[LAST].key[mode], sizeof(last));
        memcpy(&curr->key[mode], &masks[mode], sizeof(keys));
        if (mode == KEY_PRESS && (masks[1] || masks[2]))
            continue;
        uint16_t rising = masks[mode] & ~last;
        for (unsigned bit = 0; bit < 16; ++bit)
            if ((rising & (1u << bit)) && ++curr->key_count[mode][bit] >= 240u)
                curr->key_count[mode][bit] = 0;
    }
    input[LAST] = *curr;
}

#if HEAVY_ENABLE_MOUSE_KEY && HEAVY_MOUSE_KEY_VIDEO
static void VideoFrame(uint8_t *frame, uint16_t payload_len)
{
    const uint8_t *p = frame + DATA_Offset;
    if (frame[5] != 0x04 || frame[6] != 0x03 || payload_len != 12u || p[6] > 1 || p[7] > 1)
        return;
    DecodeMouseKeys(video_input, p);
    video_ms = HAL_GetTick();
    video_seen = 1;
}

static void RejectVideoInput(void)
{
    video_seen = 0;
    memset(&video_stream, 0, sizeof(video_stream));
    if (switch_is_up(rc_ctrl[TEMP].rc.switch_left) && switch_is_down(rc_ctrl[TEMP].rc.switch_right))
        stop_pending = 1;
}

static void VideoRxCallback(void)
{
    RefereeStreamFeed(&video_stream, video_uart->recv_buff, video_uart->received_size, VideoFrame);
}
#endif

static uint8_t sbus_to_rc(const uint8_t *sbus_buf)
{
    uint8_t left = sbus_buf[5] >> 6;
    uint8_t right = (sbus_buf[5] >> 4) & 3u;
    if (!left || !right || sbus_buf[12] > 1 || sbus_buf[13] > 1)
        return 0;
    // 摇杆,直接解算时减去偏置
    rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;                                 // 左侧拨轮
    if (abs(rc_ctrl[TEMP].rc.rocker_l_) > 660 || abs(rc_ctrl[TEMP].rc.rocker_l1) > 660 ||
        abs(rc_ctrl[TEMP].rc.rocker_r_) > 660 || abs(rc_ctrl[TEMP].rc.rocker_r1) > 660 ||
        abs(rc_ctrl[TEMP].rc.dial) > 660 || (sbus_buf[17] & 0xf8u))
        return 0;
    rc_ctrl[TEMP].rc.switch_left = left;
    rc_ctrl[TEMP].rc.switch_right = right;
    DecodeMouseKeys(rc_ctrl, sbus_buf + 6);
    return 1;
}

static void RejectControlInput(void)
{
    rc_invalid = 1;
    stop_pending = 1;
    memset(rc_ctrl, 0, sizeof(rc_ctrl));
}

static void RemoteControlRxCallback(void)
{
    if (rc_usart_instance->received_size != REMOTE_CONTROL_FRAME_SIZE ||
        !sbus_to_rc(rc_usart_instance->recv_buff))
    {
        RejectControlInput();
        return;
    }
    rc_invalid = 0;
    if (switch_is_down(rc_ctrl[TEMP].rc.switch_left))
        stop_pending = 1;
    DaemonReload(rc_daemon_instance);
}

uint8_t RemoteControlRead(RC_ctrl_t *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = rc_ctrl[TEMP];
    uint8_t valid = RemoteControlIsOnline();
    if (stop_pending && !switch_is_down(out->rc.switch_left))
        valid = 0;
    stop_pending = 0;
#if HEAVY_ENABLE_MOUSE_KEY && HEAVY_MOUSE_KEY_VIDEO
    if (switch_is_up(out->rc.switch_left) && switch_is_down(out->rc.switch_right))
    {
        valid = valid && video_seen && HAL_GetTick() - video_ms < 100u;
        out->mouse = video_input[TEMP].mouse;
        memcpy(out->key, video_input[TEMP].key, sizeof(out->key));
        memcpy(out->key_count, video_input[TEMP].key_count, sizeof(out->key_count));
    }
    video_input[TEMP].mouse.x = video_input[TEMP].mouse.y = video_input[TEMP].mouse.z = 0;
#endif
    rc_ctrl[TEMP].mouse.x = rc_ctrl[TEMP].mouse.y = rc_ctrl[TEMP].mouse.z = 0;
    if (!valid)
        memset(out, 0, sizeof(*out));
    __set_PRIMASK(mask);
    return valid;
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    stop_pending = 1;
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);
    rc_usart_instance->error_callback = RejectControlInput;

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    // @todo 当前守护进程直接在这里注册,后续考虑将其封装到遥控器的初始化函数中,即可以让用户决定reload_count的值(是否有必要?)
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

#if HEAVY_ENABLE_MOUSE_KEY && HEAVY_MOUSE_KEY_VIDEO
    USART_Init_Config_s video = {
        .usart_handle = HEAVY_VIDEO_UART,
        .recv_buff_size = 255,
        .module_callback = VideoRxCallback,
    };
    video_uart = USARTRegister(&video);
    video_uart->error_callback = RejectVideoInput;
#endif
    rc_init_flag = 1;
    return (RC_ctrl_t *)&rc_ctrl;
}

uint8_t RemoteControlIsOnline(void)
{
    if (rc_init_flag && !rc_invalid)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}
