#ifndef DIAG_H
#define DIAG_H

#include <stdint.h>

void Diag_Init(void);
int Diag_Write(const uint8_t *data, uint16_t length);
int Diag_Printf(const char *format, ...);

#endif /* DIAG_H */
