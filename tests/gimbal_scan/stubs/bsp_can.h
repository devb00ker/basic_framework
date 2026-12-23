#ifndef SCAN_TEST_CAN_H
#define SCAN_TEST_CAN_H
#include "stm32f4xx_hal.h"
typedef struct { int bus; } CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan1, hcan2;
typedef struct { CAN_HandleTypeDef *can_handle; uint8_t tx_id; } CAN_Init_Config_s;
typedef struct { int unused; } CANInstance;
#endif
