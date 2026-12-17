
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "tx_api.h"

#define APP_SUCCESS 0x00
#define APP_ERROR   0x01

UINT robot_controller_wifi_init(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif
