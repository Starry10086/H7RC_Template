#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void AppRtos_Init(void);
void AppRtos_ControlTask(void);
void AppRtos_SensorTask(void);
void AppRtos_LinkTask(void);
void AppRtos_DiagnosticTask(void);

void AppRtos_ControlTickFromIsr(void);
void AppRtos_NotifySensorFromIsr(uint32_t flags);
void AppRtos_NotifyLinkFromIsr(uint32_t flags);

uint32_t AppRtos_ControlMissedTicks(void);
uint32_t AppRtos_ControlStackHighWaterMark(void);
uint32_t AppRtos_SensorStackHighWaterMark(void);
uint32_t AppRtos_LinkStackHighWaterMark(void);

#ifdef __cplusplus
}
#endif
