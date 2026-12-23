#ifndef SCAN_TEST_INS_H
#define SCAN_TEST_INS_H
#include <stdint.h>
typedef struct { float Gyro[3], Accel[3], Roll, Pitch, Yaw, YawTotalAngle; } attitude_t;
attitude_t *INS_Init(void);
uint8_t INS_ReadYaw(float *yaw, uint32_t max_age);
#endif
