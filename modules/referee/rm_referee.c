/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;		  // 裁判系统守护进程
static referee_info_t referee_info;			  // 裁判系统数据

static RefereeStream judge_stream;
static volatile uint32_t robot_state_ms;
static volatile uint8_t robot_state_seen;

/* 裁判和图传分别保留半帧。仅在长度和两级 CRC 均通过后分派，错误时重新搜索帧头。 */
void RefereeStreamFeed(RefereeStream *stream, const uint8_t *data, uint16_t size, RefereeFrameHandler handler)
{
    while (size--)
    {
        uint8_t byte = *data++;
        if (!stream->used && byte != REFEREE_SOF)
            continue;
        stream->data[stream->used++] = byte;
        while (stream->used >= LEN_HEADER)
        {
            uint8_t *frame = stream->data;
            uint16_t payload = frame[1] | ((uint16_t)frame[2] << 8);
            uint32_t total = DATA_Offset + (uint32_t)payload + LEN_TAIL;
            uint16_t consume = 1;
            if (frame[0] == REFEREE_SOF && total <= sizeof(stream->data) &&
                Verify_CRC8_Check_Sum(frame, LEN_HEADER))
            {
                if (stream->used < total)
                    break;
                if (Verify_CRC16_Check_Sum(frame, total))
                {
                    handler(frame, payload);
                    consume = (uint16_t)total;
                }
            }
            stream->used -= consume;
            memmove(frame, frame + consume, stream->used);
        }
    }
}

static void JudgeReadData(uint8_t *frame, uint16_t payload_len)
{
    memcpy(&referee_info.FrameHeader, frame, LEN_HEADER);
    referee_info.CmdID = frame[5] | ((uint16_t)frame[6] << 8);
    uint8_t *payload = frame + DATA_Offset;
    DaemonReload(referee_daemon);

#define COPY_FIELD(id, field) case id: \
    if (payload_len == sizeof(referee_info.field)) \
        memcpy(&referee_info.field, payload, sizeof(referee_info.field)); \
    break
    switch (referee_info.CmdID)
    {
    case ID_game_robot_state:
        if (payload_len == sizeof(referee_info.GameRobotState))
        {
            memcpy(&referee_info.GameRobotState, payload, payload_len);
            robot_state_ms = HAL_GetTick();
            robot_state_seen = referee_info.GameRobotState.robot_id != 0;
        }
        break;
    COPY_FIELD(ID_game_state, GameState);
    COPY_FIELD(ID_game_result, GameResult);
    COPY_FIELD(ID_game_robot_survivors, GameRobotHP);
    COPY_FIELD(ID_event_data, EventData);
    COPY_FIELD(ID_supply_projectile_action, SupplyProjectileAction);
    COPY_FIELD(ID_power_heat_data, PowerHeatData);
    COPY_FIELD(ID_game_robot_pos, GameRobotPos);
    COPY_FIELD(ID_buff_musk, BuffMusk);
    COPY_FIELD(ID_aerial_robot_energy, AerialRobotEnergy);
    COPY_FIELD(ID_robot_hurt, RobotHurt);
    COPY_FIELD(ID_shoot_data, ShootData);
    COPY_FIELD(ID_student_interactive, ReceiveData);
    }
#undef COPY_FIELD
}

/* 其他命令的心跳不能续期 0x0201 供电许可。 */
uint8_t RefereeReadRobotState(ext_game_robot_state_t *state)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t fresh = robot_state_seen && HAL_GetTick() - robot_state_ms < 300u;
    if (fresh)
        *state = referee_info.GameRobotState;
    __set_PRIMASK(mask);
    return fresh;
}

static void RefereeRxCallback(void)
{
    RefereeStreamFeed(&judge_stream, referee_usart_instance->recv_buff,
                      referee_usart_instance->received_size, JudgeReadData);
}
// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	robot_state_seen = 0;
	USARTServiceInit(referee_usart_instance);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
	USART_Init_Config_s conf;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(115);
}
