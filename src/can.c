#include "can.h"

/**
  * @brief  Initialize the elements of CAN utilized by the motor controllers
  * 		communication protocol.
  * @note   CAN must be base initialized before utilizing this in order for can to be
  * 		successfully utilized.
  * @param  hcan, the CAN_HandleTypeDef that has already been initialized with the
  * 		pregenerated stm initialization function.
  * @retval none
  */
void initCan(CANObj* obj, uint8_t id, DEVICE_TYPE d, void (*rxCallback)(PACKET_TYPE))
{
	obj->deviceType = d;
	obj->rxCallback = rxCallback;
	obj->writePerms = WRITE_PERMS[d];
	obj->id = id;

	initPacketOrg(obj);//this is needed to write the data from the packets.

#if CAN_MODE == CAN_MODE_FD
	FDCAN_FilterTypeDef filter;

	filter.IdType = FDCAN_STANDARD_ID;
	filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	filter.FilterIndex = 0;
	filter.FilterID1 = 0;//disable filtering for now.
	filter.FilterID2 = 0;
	filter.FilterType = FDCAN_FILTER_MASK;

	HAL_FDCAN_ConfigFilter(obj->hcan, &filter);
	HAL_FDCAN_ConfigGlobalFilter(obj->hcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_FILTER_REJECT, FDCAN_FILTER_REJECT);
	HAL_FDCAN_Start(obj->hcan);//Restart/Start CAN.
	HAL_FDCAN_ActivateNotification(obj->hcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U);
	HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
#else
	CAN_FilterTypeDef filter;

	filter.FilterActivation = CAN_FILTER_ENABLE;
	filter.FilterBank = 0;
	filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
	filter.FilterIdHigh = 0;//disable filtering for now.
	filter.FilterMaskIdHigh = 0;
	filter.FilterIdLow = 0;
	filter.FilterMaskIdLow = 0;
	filter.FilterMode = CAN_FILTERMODE_IDMASK;
	filter.FilterScale = CAN_FILTERSCALE_32BIT;
	filter.SlaveStartFilterBank = 14;

	HAL_CAN_ConfigFilter(obj->hcan, &filter);
	HAL_CAN_Start(obj->hcan);//Restart/Start CAN.
#endif

	receiversCount++;
	CANObj** temp = receivers;
	receivers = malloc(sizeof(CANObj*) * receiversCount);

	for (uint8_t i = 0; i < receiversCount - 1; i++)
	{
		receivers[i] = temp[i];
	}

	receivers[receiversCount - 1] = obj;

	if (temp != NULL)
		free(temp);
}


void setRXCallback(CANObj* obj, void (*rxCallback)(PACKET_TYPE))
{
	obj->rxCallback = rxCallback;
}


/**
  * @brief  Interrupt triggered on packet recieve.
  * @note   This will check for a valid packet and if it is valid will store
  * 		the value in the respective parameter area.
  * @param  hcan, this is automatically passed on interrupt.
  * @retval none.
  */
#if CAN_MODE == CAN_MODE_FD
void HAL_FDCAN_RxFifo0Callback(CAN_HANDLER *hcan, uint32_t fifo)
{
	uint8_t data[8];
	FDCAN_RxHeaderTypeDef header;

	if (HAL_FDCAN_GetRxMessage(hcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
		return;
#else
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HANDLER *hcan)
{
	uint8_t data[8];
	CAN_RxHeaderTypeDef header;

	if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
		return;
#endif

	int16_t currentReceiver = -1;
	for (uint8_t i = 0; i < receiversCount && currentReceiver == -1; i++)
	{
		if (
#if CAN_MODE == CAN_MODE_FD
			header.Identifier >= receivers[i]->id && header.Identifier <= receivers[i]->id + PARAM_SIZE)
#elif CAN_MODE == CAN_MODE_COMMON
			header.StdId >= receivers[i]->id && header.StdId <= receivers[i]->id + PARAM_SIZE)
#endif
			currentReceiver = i;
	}

	if (currentReceiver != -1)
	{
#if CAN_MODE == CAN_MODE_FD
		uint8_t packetNum = header.Identifier - receivers[currentReceiver]->id;
#elif CAN_MODE == CAN_MODE_COMMON
		uint8_t packetNum = header.StdId - receivers[currentReceiver]->id;
#endif
		if (currentReceiver != -1 && ((1 << packetNum) & receivers[currentReceiver]->writePerms))
			memcpy(receivers[currentReceiver]->packets[packetNum], data, CAN_PACKETS_SIZE[packetNum]);
		else if (currentReceiver != -1)
			smocoPushTXBuffer(receivers[currentReceiver], packetNum);

		if (receivers[currentReceiver]->rxCallback != NULL)
			receivers[currentReceiver]->rxCallback(packetNum);
	}
}

/**
  * @brief  Add a packet type to the tx maibox to be send.
  * @note   SMOCO can must be initialized before use.
  * @param  hcan, preinitialize CAN handle type def.
  * @param  p, SMOCO_PACKET_TYPE containing the packet you want to send.
  * @retval none.
  */
void smocoPushTXBuffer(CANObj* can, PACKET_TYPE p)
{
#if CAN_MODE == CAN_MODE_FD
	FDCAN_TxHeaderTypeDef header;
	uint8_t data[8] = {0};

	header.IdType = FDCAN_STANDARD_ID;
	header.Identifier = can->id + p;
	header.BitRateSwitch = FDCAN_BRS_OFF;
	header.TxFrameType = FDCAN_DATA_FRAME;
	header.DataLength = CAN_PACKETS_SIZE[p];
	header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	header.FDFormat = FDCAN_CLASSIC_CAN;
	header.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
	header.MessageMarker = 0;

	memcpy(data, can->packets[p], CAN_PACKETS_SIZE[p]);

	while(HAL_FDCAN_GetTxFifoFreeLevel(can->hcan) == 0);
	HAL_FDCAN_AddMessageToTxFifoQ(can->hcan, &header, data);
#else
	CAN_TxHeaderTypeDef header;
	uint8_t data[8] = {0};
	uint32_t mailbox;

	header.IDE = CAN_ID_STD;
	header.StdId = CAN_ID + p;
	header.RTR = CAN_RTR_DATA;
	header.DLC = CAN_PACKETS_SIZE[p];

	memcpy(data, can->packets[p], CAN_PACKETS_SIZE[p]);

	HAL_CAN_AddTxMessage(can->hcan, &header, data, &mailbox);
#endif
}


void initPacketOrg(CANObj* can)
{
	if (can->deviceType == BLOJO || can->deviceType == BLOJO_CONTROLLER)
	{

	}
	else
	{
		can->packets[SMOCO_PVC] = (uint8_t*)&(can->params.rPosition);
		can->packets[SMOCO_TARGET_POSITION] = (uint8_t*)&(can->params.feedForwardP);
		can->packets[SMOCO_TARGET_VELOCITY] = (uint8_t*)&(can->params.feedForwardV);
		can->packets[SMOCO_TARGET_CURRENT] = (uint8_t*)&(can->params.feedForwardC);

		can->packets[SMOCO_PI] = (uint8_t*)&(can->params.p);
		can->packets[SMOCO_D] = (uint8_t*)&(can->params.d);

		can->packets[SMOCO_LIMIT_ENABLE] = (uint8_t*)&(can->params.le);
		can->packets[SMOCO_LIMIT_POSITIONS] = (uint8_t*)&(can->params.alim);

		can->packets[SMOCO_RAMP] = (uint8_t*)&(can->params.rampRate);
		can->packets[SMOCO_DUTY_RANGE] = (uint8_t*)&(can->params.fwdMax);
		can->packets[SMOCO_DUTY] = (uint8_t*)&(can->params.dutyCycle);

		can->packets[SMOCO_CALIBRATE] = (uint8_t*)&(can->params.calibrationDutyCycle);
		
		can->packets[SMOCO_PING] = (uint8_t*)&(can->params.ping);
	}
}
