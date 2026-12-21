#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void AppUsb_OnConfigFromIsr(void);
void AppUsb_OnDeconfigFromIsr(void);
void AppUsb_OnControlLineStateFromIsr(uint16_t state);
size_t AppUsb_OnReceiveFromIsr(uint8_t* data, size_t size);
void AppUsb_OnTransmitCompleteFromIsr(void);

#ifdef __cplusplus
}
#endif
