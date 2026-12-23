#ifndef SCAN_TEST_USB_DEVICE_H
#define SCAN_TEST_USB_DEVICE_H
#include <stdint.h>
#define USBD_STATE_CONFIGURED 3u
#define USBD_OK 0u
typedef struct { uint8_t dev_state; void *pClassData; } USBD_HandleTypeDef;
#endif
