#ifndef USBD_CONF_H
#define USBD_CONF_H

#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USBD_MAX_NUM_INTERFACES     1U
#define USBD_MAX_NUM_CONFIGURATION  1U
#define USBD_MAX_STR_DESC_SIZ       0x100U
#define USBD_SUPPORT_USER_STRING_DESC 0U
#define USBD_SELF_POWERED           1U
#define USBD_DEBUG_LEVEL            0U
#define MAX_STATIC_ALLOC_SIZE       140U

void *USBD_static_malloc(uint32_t size);
void USBD_static_free(void *p);

#define USBD_malloc                 (uint32_t *)USBD_static_malloc
#define USBD_free                   USBD_static_free
#define USBD_memset                 memset
#define USBD_memcpy                 memcpy

#if (USBD_DEBUG_LEVEL > 0)
#define USBD_UsrLog(...)            printf(__VA_ARGS__); printf("\n")
#else
#define USBD_UsrLog(...)
#endif

#if (USBD_DEBUG_LEVEL > 1)
#define USBD_ErrLog(...)            printf("ERROR: "); printf(__VA_ARGS__); printf("\n")
#else
#define USBD_ErrLog(...)
#endif

#if (USBD_DEBUG_LEVEL > 2)
#define USBD_DbgLog(...)            printf("DEBUG: "); printf(__VA_ARGS__); printf("\n")
#else
#define USBD_DbgLog(...)
#endif

#endif /* USBD_CONF_H */
