# 2027 SMoCo CAN Communication 

## Overview of Implementation:

The SMoCo CAN protocol essentially attempts to create a shared table between the SMoCo and its controller board containing all necessary parameters and telemetry for operation and control of the SMoCo. This method does require higher CAN line traffic in order to synchronize, but does so with the trade off of simplified and faster packet sending and receiving.

<img src="SMoCoDiagram.png" style="border-radius: 20px;"/>

## General Use Guidelines : 

### CAN Mode

The packet format the the SMoCo communication system is purely common mode. However,  it does support implementation with STM32 CANFD peripheral. Inorder to switch between support for normal CAN and CANFD you must change the CAN_MODE definition in the can.h header file.

*Set mode, CANFD:*
```c++
#define CAN_MODE CAN_MODE_FD//change this to set canmode
```
*Set mode, CAN:*
```c++
#define CAN_MODE CAN_MODE_COMMON//change this to set canmode
```

### Setup and Initialization:

All operations and data are handled through the CANObj data type. In order to utilize any of the CAN communication architecture you must allocate and initialize it utilizing the initCan function.

*e.g.*
```c++
CANObj canObj;
initCan(&canObj)
```

### CAN ID

All CAN packet ID's are defined in relation to the predetermined CAN ID of the SMOCO. This is set as a member of the CANObj variable.

*e.g.*
```c++
canObj.id = 0xF0;
```

### Write Perms

In many instances you do not want a parameter to be able to be overwritten. For example, on a controller board, such as armboard the SMOCO should not be able to set the PID of the arm board. To prevent issues such as these, all received packages are put through a write table check, which determines weather or not a given packet should be able to be written to from an external source. You can set this manually, with each bit corresponding to the corresponding packet in a mask format, however there are presets for on and off SMOCO boards that should be sufficient. This parameter is, similarly to the CAN mode set in the can.h folder:

```c++
#define ON_SMOCO_PERMS 0b111111111110
#define OFF_SMOCO_PERMS 0b000000000001

#define WRITE_PERMS OFF_SMOCO_PERMS
```

### Sending Packet Data

The SMoCo CAN library will automatically package and queue parameter data using the smocoPushTXBuffer function. The packet that it sends is determined by the SMOCO_PACKET_TYPE enum that is passed, the forms of this enum are defined in the Packet Lookup Table defined below.
```c++
/**
  * @brief  Add a packet type to the tx maibox to be send.
  * @note   SMOCO can must be initialized before use.
  * @param  hcan, preinitialize CAN handle type def.
  * @param  p, SMOCO_PACKET_TYPE containing the packet you want to send.
  * @retval none.
  */
void smocoPushTXBuffer(CANObj* can, SMOCO_PACKET_TYPE p)
```
*e.g. Sending Telemetry Position, Velocity, and Current*
```c++
smocoPushTXBuffer(&canObj, SMOCO_PVC);
```

### Recieving Packet Data

The CAN library automatically processes and receives packet information. It automatically loads it into the params member of the CANObj 

*e.g. Get PID proportion parameter*
```c++
float proportion = canObj.params.P
```

## Packet Info

### CAN Packet Data
As this is built to support CAN classic, the expected packet size is 8 bytes which are partitioned variously throughout the packets. Not all packets utilize the full 8 bytes used by CAN, any remaining bytes can be filled with 0s and will not be processed.
### Packet Lookup
|ID|Name|Description|Data|SMOCO_PACKET_TYPE
|---|---|---|---|---|
|CAN_ID + 0x00|Position, Velocity, Current|Returns the current position velocity and current status of the motor.|[rPos(int32), rVel(int16), rCur(uint8)]|SMOCO_PVC
|CAN_ID + 0x01|Target Position|Sets the mode to position driving and sets the target position.|[feedForward(int16), targetPosition(int32)]|SMOCO_TARGET_POSITION
|CAN_ID + 0x02|Target Velocity|Sets the mode to velocity driving and sets the target velocity.|[feedForward(int16), targetVelocity(int32)]|SMOCO_TARGET_VELOCITY
|CAN_ID + 0x03|Target Current|Sets the mode to current driving and sets the target current.|[feedForward(int16), targetCurrent(int32)]|SMOCO_TARGET_CURRENT
|CAN_ID + 0x04|PI|Sets the proportion and integral scalar values.|[p(float), i(float)]|SMOCO_PI
|CAN_ID + 0x05|D|Sets the derivative scalar value.|[d(float)]|SMOCO_D
|CAN_ID + 0x06|Soft Limit Enable|Enables or disables the soft limits.|[en(uint8)]|SMOCO_LIMIT_ENABLE
|CAN_ID + 0x07|Soft Limit|Sets the position of the high and low soft limits.|[alim(int32), blim(int32)]|SMOCO_LIMIT_POSITIONS
|CAN_ID + 0x08|Ramp Rate|Sets the ramp rate.|[ramp(float)]|SMOCO_RAMP
|CAN_ID + 0x09|Duty Cycle Range|Sets the lower and upper limits of the duty cycle input.|[fwdMax(int16), fwdMin(int16), revMax(int16), revMin(int16)]|SMOCO_DUTY_RANGE
|CAN_ID + 0x0A|Duty Cycle|Sets the duty cycle of the driver.|[dutyCycle(uint16)]|SMOCO_DUTY
|CAN_ID + 0x0B|Calibrate|Begins calibration setting the speed and the set position.|[cDutyCycle(uint16), cPos(uint32)]|SMOCO_CALIBRATE
