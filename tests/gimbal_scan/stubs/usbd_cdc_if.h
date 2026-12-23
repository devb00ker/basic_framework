#ifndef SCAN_TEST_USB_CDC_IF_H
#define SCAN_TEST_USB_CDC_IF_H
#include <stdint.h>
typedef void (*USBCallback)(uint16_t length);
uint8_t *CDCInitRxbufferNcallback(USBCallback tx, USBCallback rx);
uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t length);
#endif
