#include "bsp_can.h"
#include "main.h"
#include "memory.h"
#include "stdlib.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

/* can instance ptrs storage, used for recv callback */
static CANInstance *can_instance[CAN_MX_REGISTER_CNT] = {NULL};
static uint8_t idx = 0; // 全局CAN实例索引,每次有新的模块注册会自增

static CAN_Bus_Status_s can_bus_status[DEVICE_CAN_CNT] = {0};

static CAN_Bus_Status_s *CANGetBusStatusMutable(CAN_HandleTypeDef *hcan)
{
    if (hcan == &hcan1)
        return &can_bus_status[0];
    return &can_bus_status[1];
}

static void CANRefreshBusErrorRegs(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL || hcan->Instance == NULL)
        return;

    CAN_Bus_Status_s *st = CANGetBusStatusMutable(hcan);
    uint32_t esr = hcan->Instance->ESR;
    st->esr = esr;
    st->tec = (uint8_t)((esr & CAN_ESR_TEC_Msk) >> CAN_ESR_TEC_Pos);
    st->rec = (uint8_t)((esr & CAN_ESR_REC_Msk) >> CAN_ESR_REC_Pos);
    st->bus_off = (esr & CAN_ESR_BOFF) ? 1u : 0u;
    st->error_passive = (esr & CAN_ESR_EPVF) ? 1u : 0u;
}

/* ----------------two static function called by CANRegister()-------------------- */

/**
 * @brief 添加过滤器以实现对特定标准ID报文的接收,会被CANRegister()调用
 *        前14个过滤器(0~13)给CAN1,后14个(14~27)给CAN2
 */
static void CANAddFilter(CANInstance *_instance)
{
    CAN_FilterTypeDef can_filter_conf = {0};
    static uint8_t can1_filter_idx = 0, can2_filter_idx = 14;
    uint16_t std_id_filter = (uint16_t)(_instance->rx_id << 5);

    can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;
    can_filter_conf.FilterFIFOAssignment = (_instance->rx_id & 1u) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    can_filter_conf.SlaveStartFilterBank = 14;
    /* 16-bit IDLIST 模式下四个槽位均填入相同标准ID,避免未初始化槽位误匹配0x000 */
    can_filter_conf.FilterIdLow = std_id_filter;
    can_filter_conf.FilterIdHigh = std_id_filter;
    can_filter_conf.FilterMaskIdLow = std_id_filter;
    can_filter_conf.FilterMaskIdHigh = std_id_filter;
    can_filter_conf.FilterBank = (_instance->can_handle == &hcan1) ? (can1_filter_idx++) : (can2_filter_idx++);
    can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;

    HAL_CAN_ConfigFilter(_instance->can_handle, &can_filter_conf);
}

/**
 * @brief 在第一个CAN实例初始化的时候自动调用,启动CAN1与CAN2接收中断
 */
static void CANServiceInit(void)
{
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING |
                                         CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_RX_FIFO1_OVERRUN);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING |
                                         CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_RX_FIFO1_OVERRUN);
}

/* ----------------------- extern callable functions -----------------------*/

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    if (!idx)
    {
        CANServiceInit();
    }
    if (idx >= CAN_MX_REGISTER_CNT)
    {
        LOGERROR("[bsp_can] register count overflow");
        while (1)
            ;
    }
    for (size_t i = 0; i < idx; i++)
    {
        if (can_instance[i]->rx_id == config->rx_id && can_instance[i]->can_handle == config->can_handle)
        {
            LOGERROR("[bsp_can] duplicate rx_id 0x%lx", config->rx_id);
            while (1)
                ;
        }
    }

    CANInstance *instance = (CANInstance *)malloc(sizeof(CANInstance));
    memset(instance, 0, sizeof(CANInstance));

    instance->txconf.StdId = config->tx_id;
    instance->txconf.IDE = CAN_ID_STD;
    instance->txconf.RTR = CAN_RTR_DATA;
    instance->txconf.DLC = 0x08;

    instance->can_handle = config->can_handle;
    instance->tx_id = config->tx_id;
    instance->rx_id = config->rx_id;
    instance->can_module_callback = config->can_module_callback;
    instance->id = config->id;

    CANAddFilter(instance);
    can_instance[idx++] = instance;

    return instance;
}

uint8_t CANTransmitUs(CANInstance *_instance, uint32_t timeout_us)
{
    if (_instance == NULL || _instance->can_handle == NULL)
        return 0;

    CAN_Bus_Status_s *st = CANGetBusStatusMutable(_instance->can_handle);
    CANRefreshBusErrorRegs(_instance->can_handle);

    /* Bus-Off 时立刻返回,严禁阻塞另一路固定总线 */
    if (st->bus_off)
    {
        st->tx_fail_cnt++;
        return 0;
    }

    uint64_t start_us = DWT_GetTimeline_us();
    while (HAL_CAN_GetTxMailboxesFreeLevel(_instance->can_handle) == 0)
    {
        if ((DWT_GetTimeline_us() - start_us) >= timeout_us)
        {
            st->tx_timeout_cnt++;
            st->tx_fail_cnt++;
            return 0;
        }
    }

    if (HAL_CAN_AddTxMessage(_instance->can_handle, &_instance->txconf, _instance->tx_buff, &_instance->tx_mailbox) != HAL_OK)
    {
        st->tx_fail_cnt++;
        CANRefreshBusErrorRegs(_instance->can_handle);
        return 0;
    }

    st->tx_ok_cnt++;
    return 1;
}

uint8_t CANTransmit(CANInstance *_instance, uint8_t timeout)
{
    uint32_t timeout_us = (timeout == 0) ? 100u : ((uint32_t)timeout * 1000u);
    return CANTransmitUs(_instance, timeout_us);
}

void CANSetDLC(CANInstance *_instance, uint8_t length)
{
    if (length > 8 || length == 0)
    {
        LOGERROR("[bsp_can] invalid DLC %u", length);
        while (1)
            ;
    }
    _instance->txconf.DLC = length;
}

void CANAbortTxMailboxes(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL)
        return;
    HAL_CAN_AbortTxRequest(hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}

const CAN_Bus_Status_s *CANGetBusStatus(CAN_HandleTypeDef *hcan)
{
    CANRefreshBusErrorRegs(hcan);
    return CANGetBusStatusMutable(hcan);
}

uint8_t CANBusRecover(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL)
        return 0;

    CANRefreshBusErrorRegs(hcan);
    CAN_Bus_Status_s *st = CANGetBusStatusMutable(hcan);
    if (!st->bus_off)
        return 1;

    CANAbortTxMailboxes(hcan);
    HAL_CAN_Stop(hcan);
    HAL_CAN_ResetError(hcan);
    if (HAL_CAN_Start(hcan) != HAL_OK)
        return 0;

    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING |
                                       CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_RX_FIFO1_OVERRUN);
    CANRefreshBusErrorRegs(hcan);
    return st->bus_off ? 0u : 1u;
}

/* ----------------------- callback definitions --------------------------*/

static void CANFIFOxCallback(CAN_HandleTypeDef *_hcan, uint32_t fifox)
{
    CAN_RxHeaderTypeDef rxconf;
    uint8_t can_rx_buff[8];

    while (HAL_CAN_GetRxFifoFillLevel(_hcan, fifox) > 0)
    {
        if (HAL_CAN_GetRxMessage(_hcan, fifox, &rxconf, can_rx_buff) != HAL_OK)
            break;

        CAN_Bus_Status_s *st = CANGetBusStatusMutable(_hcan);
        st->rx_cnt++;

        /* 仅接受标准数据帧 */
        if (rxconf.IDE != CAN_ID_STD || rxconf.RTR != CAN_RTR_DATA)
            continue;

        uint32_t now_ms = HAL_GetTick();
        for (size_t i = 0; i < idx; ++i)
        {
            if (_hcan == can_instance[i]->can_handle && rxconf.StdId == can_instance[i]->rx_id)
            {
                can_instance[i]->rx_len = (uint8_t)rxconf.DLC;
                can_instance[i]->last_rx_ms = now_ms;
                can_instance[i]->rx_cnt++;
                memcpy(can_instance[i]->rx_buff, can_rx_buff, rxconf.DLC);
                if (can_instance[i]->can_module_callback != NULL)
                {
                    can_instance[i]->can_module_callback(can_instance[i]);
                }
                break;
            }
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    CAN_Bus_Status_s *st = CANGetBusStatusMutable(hcan);
    uint32_t err = HAL_CAN_GetError(hcan);
    if (err & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1))
    {
        st->fifo_ovf_cnt++;
    }
    CANRefreshBusErrorRegs(hcan);
}
