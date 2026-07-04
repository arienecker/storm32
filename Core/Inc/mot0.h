#ifndef MOT0_H
#define MOT0_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint8_t Mot0_Init(void);
void Mot0_Task(void);
void Mot0_Disable(void);
uint8_t Mot0_IsRunning(void);

uint8_t Mot0_InitOk(void);
const char *Mot0_StateText(void);
uint32_t Mot0_PwmFrequencyHz(void);
uint16_t Mot0_VoltageLimitMillivolts(void);

#ifdef __cplusplus
}
#endif

#endif /* MOT0_H */
