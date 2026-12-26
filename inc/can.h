#ifndef CAN_H_
#define CAN_H_
#include "main.h"
#include <memory.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define CAN_MODE_COMMON 0
#define CAN_MODE_FD 1

#define CAN_MODE CAN_MODE_COMMON//change this to set canmode
#if CAN_MODE == CAN_MODE_FD
#define CAN_HANDLER FDCAN_HandleTypeDef
#else
#define CAN_HANDLER CAN_HandleTypeDef
#endif

#define ON_SMOCO_PERMS 0b011111111111
#define OFF_SMOCO_PERMS 0b100000000000
#define ON_BLOJO_PERMS 0b0
#define OFF_BLOJO_PERMS 0b0

#define CAN_ID 0
#define PARAM_SIZE 12

typedef union __attribute__((__packed__))
{
	struct __attribute__((__packed__))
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

		uint32_t ping;
	};
	struct __attribute__((__packed__))
	{
		//TODO: add blojo packets.
	};
} CANd;


typedef enum {
	SMOCO,
	SMOCO_CONTROLLER,
	BLOJO,
	BLOJO_CONTROLLER
} DEVICE_TYPE;


typedef enum {
	SMOCO_PVC = 0,
	BLOJO_PVC = 0,
	SMOCO_TARGET_POSITION = 1,
	BLOJO_TARGET_POSITION = 1,
	SMOCO_TARGET_VELOCITY = 2,
	SMOCO_TARGET_VELOCTY = 2,
	SMOCO_TARGET_CURRENT = 3,
	BLOJO_TARGET_CURRENT = 3,
	SMOCO_PI = 4,
	BLOJO_PI = 4,
	SMOCO_D = 5,
	BLOJO_D = 5,
	SMOCO_LIMIT_ENABLE = 6,
	BLOJO_LIMIT_ENABLE = 6,
	SMOCO_LIMIT_POSITIONS = 7,
	BLOJO_LIMIT_POSITIONS = 7,
	SMOCO_RAMP = 8,
	BLOJO_RAMP = 8,
	SMOCO_DUTY_RANGE = 9,
	BLOJO_DUTY_RANGE = 9,
	SMOCO_DUTY = 10,
	BLOJO_DUTY = 10,
	SMOCO_CALIBRATE = 11,
	BLOJO_CALIBRATE = 11,
	SMOCO_PING = 12
} PACKET_TYPE;


typedef struct __attribute__((__packed__))
{
	DEVICE_TYPE deviceType;
	uint32_t writePerms;
	uint8_t id;
	CANd params;
	CAN_HANDLER* hcan;
	uint8_t* packets[PARAM_SIZE];
	void (*rxCallback)(PACKET_TYPE);
} CANObj;

static uint8_t receiversCount = 0;
static CANObj** receivers;

static const uint32_t WRITE_PERMS[4] = 
{
	0b011111111111,
	0b100000000000,
	0b0,
	0b0
};

const static uint8_t CAN_PACKETS_SIZE[PARAM_SIZE] =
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

	6, 
	
	8
};

void initPacketOrg(CANObj* can);
void initCan(CANObj* obj, DEVICE_TYPE d, void (*rxCallback)(PACKET_TYPE));
void setRXCallback(CANObj* obj, void (*rxCallback)(PACKET_TYPE));
void HAL_CAN_RxFifo0MsgPendingCallback();
void smocoPushTXBuffer(CANObj* can, PACKET_TYPE p);

#endif
