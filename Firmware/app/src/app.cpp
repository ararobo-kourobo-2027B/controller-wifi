#include "app.hpp"
#include "app_azure_rtos_config.h"
#include "main.h"
#include <cstdint>
#include <cstdio>

TX_THREAD robot_controller_wifi_thread;
void robot_controller_wifi(ULONG thread_input);

// constexpr
constexpr uint32_t robot_controller_wifi_stack_size      = 2048;
constexpr uint32_t robot_controller_wifi_app_thread_prio = 9;
constexpr uint32_t robot_controller_wifi_app_thread_preemption_threshold =
    robot_controller_wifi_app_thread_prio;
constexpr uint32_t robot_controller_wifi_app_thread_time_slice = TX_NO_TIME_SLICE;
constexpr uint32_t robot_controller_wifi_app_thread_auto_start = TX_AUTO_START;
constexpr uint32_t robot_controller_wifi_app_thread_dont_start = TX_DONT_START;

// create thread
UINT robot_controller_wifi_init(VOID *memory_ptr) {
  TX_BYTE_POOL *byte_pool = (TX_BYTE_POOL *)memory_ptr;
  CHAR *pointer;
  if (tx_byte_allocate(
          byte_pool, (VOID **)&pointer, robot_controller_wifi_stack_size, TX_NO_WAIT
      ) != TX_SUCCESS) {
    printf("byte pool allocate error\n");
    return APP_ERROR;
  }

  if (tx_thread_create(
          &robot_controller_wifi_thread,
          (CHAR *)"robot_controller_wifi_thread",
          robot_controller_wifi,
          0,
          pointer,
          robot_controller_wifi_stack_size,
          robot_controller_wifi_app_thread_prio,
          robot_controller_wifi_app_thread_preemption_threshold,
          robot_controller_wifi_app_thread_time_slice,
          robot_controller_wifi_app_thread_auto_start
      ) != TX_SUCCESS) {

    printf("thread happen initalizing error\n");
    return APP_ERROR;
  }
  return APP_SUCCESS;
}

void robot_controller_wifi(ULONG thread_input) {
  while (1) {
    tx_thread_sleep(100);
    HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
  }
}
