#include "diag.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "usbd_cdc_if.h"

static uint8_t diag_tx_buffer[256];

void Diag_Init(void)
{
}

int Diag_Write(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0U))
  {
    return 0;
  }

  uint16_t write_length = (length <= sizeof(diag_tx_buffer)) ? length : (uint16_t)sizeof(diag_tx_buffer);
  memcpy(diag_tx_buffer, data, write_length);

  for (uint32_t attempt = 0U; attempt < 5U; attempt++)
  {
    uint8_t result = CDC_Transmit_FS(diag_tx_buffer, write_length);
    if (result == USBD_OK)
    {
      return (int)write_length;
    }

    if (result != USBD_BUSY)
    {
      return -1;
    }

    HAL_Delay(1U);
  }

  return -1;
}

int Diag_Printf(const char *format, ...)
{
  char buffer[192];
  va_list args;

  va_start(args, format);
  int length = vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);

  if (length <= 0)
  {
    return length;
  }

  uint16_t write_length = (length < (int)sizeof(buffer)) ? (uint16_t)length : (uint16_t)(sizeof(buffer) - 1U);
  return Diag_Write((const uint8_t *)buffer, write_length);
}
