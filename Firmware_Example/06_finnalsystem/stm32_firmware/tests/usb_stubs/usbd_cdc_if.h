#pragma once
#include <stdint.h>
enum { USBD_OK = 0, USBD_BUSY = 1, USBD_FAIL = 2 };
uint8_t CDC_Transmit_FS(uint8_t *bytes, uint16_t length);
