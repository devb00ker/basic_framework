#ifndef SCAN_TEST_HAL_H
#define SCAN_TEST_HAL_H
#include <stdint.h>
uint32_t HAL_GetTick(void);
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t x) { (void)x; }
#endif
