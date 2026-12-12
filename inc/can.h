#ifndef CAN_H_
#define CAN_H_
#include "main.h"
#include <memory.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define CAN_MODE_COMMON 0
#define CAN_MODE_FD 1

#define CAN_MODE CAN_MODE_FD//change this to set canmode
#if CAN_MODE == CAN_MODE_FD
#define CAN_HANDLER FDCAN_HandleTypeDef
#else
#define CAN_HANDLER CAN_HandleTypeDef
#endif

#define ON_SMOCO_PERMS 0b011111111111
#define OFF_SMOCO_PERMS 0b100000000000

#define WRITE_PERMS OFF_SMOCO_PERMS

#define CAN_ID 0
#define PARAM_SIZE 12

typedef struct __attribute__((__packed__))
{
	int32_t rPosition;
	int16_t rVelocity;
	uint8_t rCurrent;

	float p;
	float i;

	float d;

	uint8_t le;

	int32_t alim;
	int32_t blim;

	float rampRate;

	uint16_t calibrationDutyCycle;
	uint32_t calibrationPosition;

	int16_t fwdMax;
	int16_t fwdMin;
	int16_t revMin;
	int16_t revMax;

	uint16_t dutyCycle;

	int16_t feedForwardP;
	int32_t tPosition;

	int16_t feedForwardV;
	float tVelocity;

	int16_t feedForwardC;
	int16_t tCurrent;
} CANd;

typedef struct __attribute__((__packed__))
{
	uint8_t id;
	CANd params;
	CAN_HANDLER* hcan;
	uint8_t* packets[PARAM_SIZE];
} CANObj;

static uint8_t receiversCount = 0;
static CANObj** receivers;

typedef enum {
	SMOCO_PVC,
	SMOCO_TARGET_POSITION,
	SMOCO_TARGET_VELOCITY,
	SMOCO_TARGET_CURRENT,
	SMOCO_PI,
	SMOCO_D,
	SMOCO_LIMIT_ENABLE,
	SMOCO_LIMIT_POSITIONS,
	SMOCO_RAMP,
	SMOCO_DUTY_RANGE,
	SMOCO_DUTY,
	SMOCO_CALIBRATE
} SMOCO_PACKET_TYPE;

static const uint8_t CAN_PACKETS_SIZE[PARAM_SIZE] =
{
	7,
	6,
	6,
	4,

	8,
	4,

	4,
	8,

	4,
	8,
	2,

	6
};

void INIT_PACKET_ORG(CANObj* can);
void initCan(CANObj* obj);
void HAL_CAN_RxFifo0MsgPendingCallback();
void smocoPushTXBuffer(CANObj* can, SMOCO_PACKET_TYPE p);

#endif
