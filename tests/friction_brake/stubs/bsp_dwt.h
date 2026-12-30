#ifndef FRICTION_TEST_DWT_H
#define FRICTION_TEST_DWT_H
#include <stdint.h>
float DWT_GetDeltaT(uint32_t *counter);
float DWT_GetTimeline_ms(void);
#endif
