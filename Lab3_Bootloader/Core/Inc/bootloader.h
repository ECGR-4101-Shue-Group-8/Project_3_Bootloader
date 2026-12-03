#ifndef LAB3_BOOTLOADER_H
#define LAB3_BOOTLOADER_H
#include <stdint.h>
/* Initialize button and status LED, then call Poll continuously in main. */
void Bootloader_Init(void);
void Bootloader_Poll(void);
/* USB RX interrupt callback: copy bytes only, never erase/program here. */
void Bootloader_Receive(const uint8_t *buf, uint32_t len);
#endif
