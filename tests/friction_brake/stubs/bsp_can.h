#ifndef FRICTION_TEST_CAN_H
#define FRICTION_TEST_CAN_H
#include "stm32f4xx_hal.h"
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
typedef struct { int bus; } CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan1,hcan2;
typedef struct { uint32_t StdId,IDE,RTR,DLC; } CAN_TxHeaderTypeDef;
typedef struct CANInstance {
    CAN_HandleTypeDef *can_handle;
    CAN_TxHeaderTypeDef txconf;
    uint8_t tx_buff[8],rx_buff[8];
    uint32_t tx_id,rx_id;
    void *id;
} CANInstance;
typedef struct {
    CAN_HandleTypeDef *can_handle;
    uint32_t tx_id,rx_id;
    void *id;
    void (*can_module_callback)(CANInstance *);
} CAN_Init_Config_s;
CANInstance *CANRegister(CAN_Init_Config_s *config);
void CANTransmit(CANInstance *instance,float timeout);
#endif
