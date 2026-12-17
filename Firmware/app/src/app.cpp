#include "app.hpp"
#include "app_azure_rtos_config.h"
#include "main.h"
#include "stm32h7xx_ll_sdmmc.h"
#include <cstdint>

// Cortex-Debug の Watch に "g_sdio_dbg" を追加して確認する
struct SdioDebugInfo {
  bool wl_on_high;      // PC6 の実入力レベルが High か
  uint32_t sdmmc_power; // SDMMC1->POWER (下位2bitが 3 なら Power ON)
  uint32_t sdmmc_clkcr; // SDMMC1->CLKCR
  uint32_t cmd0_sta;    // CMD0 送信後の SDMMC1->STA (0x80 = CMDSENT)
  bool cmd0_ok;         // CMD0 送信成功
  uint32_t cmd5_sta;    // CMD5 送信後の SDMMC1->STA (0x04 = CTIMEOUT, 0x01 = CCRCFAIL)
  uint32_t cmd5_resp1;  // CMD5 応答値 (0 以外なら Type 2FY から応答あり)
  bool cmd5_ok;         // モジュール疎通成功
};

volatile SdioDebugInfo g_sdio_dbg{};

TX_THREAD robot_controller_wifi_thread;
void robot_controller_wifi(ULONG thread_input);

constexpr uint32_t robot_controller_wifi_stack_size      = 4096;
constexpr uint32_t robot_controller_wifi_app_thread_prio = 9;
constexpr uint32_t robot_controller_wifi_app_thread_preemption_threshold =
    robot_controller_wifi_app_thread_prio;
constexpr uint32_t robot_controller_wifi_app_thread_time_slice = TX_NO_TIME_SLICE;
constexpr uint32_t robot_controller_wifi_app_thread_auto_start = TX_AUTO_START;

// .ioc の RCC.SDMMCFreq_Value = 20 MHz 基準で 400 kHz 以下に設定 (ClockDiv = 25)
constexpr uint32_t sdmmc_kernel_clk_hz = 20000000U;
constexpr uint32_t sdio_init_clk_hz    = 100000U;
constexpr uint32_t sdio_init_clk_div =
    (sdmmc_kernel_clk_hz + (2U * sdio_init_clk_hz) - 1U) / (2U * sdio_init_clk_hz);

// LED0〜2 はオープンドレイン Active-Low (RESET で点灯 / SET で消灯)
static void set_led(GPIO_TypeDef *port, uint16_t pin, bool on) {
  HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void sleep_ms(uint32_t ms) {
  const ULONG ticks = (ms * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U;
  tx_thread_sleep(ticks > 0U ? ticks : 1U);
}

static void init_sdio_peripheral() {
  __HAL_RCC_SDMMC1_CLK_ENABLE();

  GPIO_InitTypeDef gpio{};
  gpio.Mode      = GPIO_MODE_AF_PP;
  gpio.Pull      = GPIO_NOPULL;
  gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF12_SDMMC1;

  gpio.Pin = GPIO_PIN_13;
  HAL_GPIO_Init(GPIOB, &gpio);

  gpio.Pin = GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
  HAL_GPIO_Init(GPIOC, &gpio);

  gpio.Pin = GPIO_PIN_2;
  HAL_GPIO_Init(GPIOD, &gpio);
}

static void run_sdio_probe() {
  // 1. WL_ON (PC6) を一度 Low に落としてから High へ立ち上げ
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
  sleep_ms(100);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
  sleep_ms(200);

  g_sdio_dbg.wl_on_high = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET);
  set_led(LED0_GPIO_Port, LED0_Pin, g_sdio_dbg.wl_on_high);

  // 2. SDMMC1 のクロックとピン設定を有効化 (HAL_SD_Init は呼ばない)
  init_sdio_peripheral();

  SDMMC_InitTypeDef init{};
  init.ClockEdge           = SDMMC_CLOCK_EDGE_RISING;
  init.ClockPowerSave      = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  init.BusWide             = SDMMC_BUS_WIDE_1B;
  init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;
  init.ClockDiv            = sdio_init_clk_div;

  SDMMC_Init(SDMMC1, init);
  SDMMC_PowerState_ON(SDMMC1);
  sleep_ms(20);

  g_sdio_dbg.sdmmc_power = SDMMC1->POWER;
  g_sdio_dbg.sdmmc_clkcr = SDMMC1->CLKCR;

  const ULONG timeout_ticks = (TX_TIMER_TICKS_PER_SECOND / 20U) + 1U; // 約 50 ms

  // 3. CMD0 (GO_IDLE_STATE) 送信
  __SDMMC_CLEAR_FLAG(SDMMC1, SDMMC_STATIC_CMD_FLAGS);
  SDMMC_CmdInitTypeDef cmd{};
  cmd.Argument         = 0U;
  cmd.CmdIndex         = 0U;
  cmd.Response         = SDMMC_RESPONSE_NO;
  cmd.WaitForInterrupt = SDMMC_WAIT_NO;
  cmd.CPSM             = SDMMC_CPSM_ENABLE;
  SDMMC_SendCommand(SDMMC1, &cmd);

  ULONG start  = tx_time_get();
  uint32_t sta = 0U;
  do {
    sta = SDMMC1->STA;
    if ((tx_time_get() - start) >= timeout_ticks) {
      break;
    }
  } while ((sta & SDMMC_FLAG_CMDSENT) == 0U);

  g_sdio_dbg.cmd0_sta = sta;
  g_sdio_dbg.cmd0_ok  = ((sta & SDMMC_FLAG_CMDSENT) != 0U);
  set_led(LED1_GPIO_Port, LED1_Pin, g_sdio_dbg.cmd0_ok);

  __SDMMC_CLEAR_FLAG(SDMMC1, SDMMC_STATIC_CMD_FLAGS);
  sleep_ms(10);

  // 4. CMD5 (IO_SEND_OP_COND, 引数 0) 送信
  cmd.Argument = 0U;
  cmd.CmdIndex = 5U;
  cmd.Response = SDMMC_RESPONSE_SHORT;
  SDMMC_SendCommand(SDMMC1, &cmd);

  constexpr uint32_t done_flags = SDMMC_FLAG_CTIMEOUT | SDMMC_FLAG_CCRCFAIL | SDMMC_FLAG_CMDREND;
  start                         = tx_time_get();
  do {
    sta = SDMMC1->STA;
    if ((tx_time_get() - start) >= timeout_ticks) {
      break;
    }
  } while ((sta & done_flags) == 0U);

  const uint32_t resp1 = SDMMC_GetResponse(SDMMC1, SDMMC_RESP1);
  __SDMMC_CLEAR_FLAG(SDMMC1, SDMMC_STATIC_CMD_FLAGS);

  g_sdio_dbg.cmd5_sta   = sta;
  g_sdio_dbg.cmd5_resp1 = resp1;
  // R4 応答には CRC が無いため、正常時も CCRCFAIL (0x01) が立つ
  g_sdio_dbg.cmd5_ok = ((sta & SDMMC_FLAG_CTIMEOUT) == 0U) &&
                       ((sta & (SDMMC_FLAG_CCRCFAIL | SDMMC_FLAG_CMDREND)) != 0U) && (resp1 != 0U);
}

UINT robot_controller_wifi_init(VOID *memory_ptr) {
  TX_BYTE_POOL *byte_pool = static_cast<TX_BYTE_POOL *>(memory_ptr);
  CHAR *pointer           = nullptr;
  if (tx_byte_allocate(
          byte_pool,
          reinterpret_cast<VOID **>(&pointer),
          robot_controller_wifi_stack_size,
          TX_NO_WAIT
      ) != TX_SUCCESS) {
    return APP_ERROR;
  }

  if (tx_thread_create(
          &robot_controller_wifi_thread,
          const_cast<CHAR *>("robot_controller_wifi_thread"),
          robot_controller_wifi,
          0,
          pointer,
          robot_controller_wifi_stack_size,
          robot_controller_wifi_app_thread_prio,
          robot_controller_wifi_app_thread_preemption_threshold,
          robot_controller_wifi_app_thread_time_slice,
          robot_controller_wifi_app_thread_auto_start
      ) != TX_SUCCESS) {
    return APP_ERROR;
  }
  return APP_SUCCESS;
}

void robot_controller_wifi(ULONG thread_input) {

  // 開始前に全消灯
  set_led(LED0_GPIO_Port, LED0_Pin, false);
  set_led(LED1_GPIO_Port, LED1_Pin, false);
  set_led(LED2_GPIO_Port, LED2_Pin, false);

  run_sdio_probe();

  while (1) {
    if (g_sdio_dbg.cmd5_ok) {
      // 疎通成功: LED2 を 200 ms ごとに点滅
      HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
      sleep_ms(200);
    } else {
      // 疎通失敗: LED0/LED1 の点灯状態を残したまま待機 (ここで Pause して確認)
      sleep_ms(500);
    }
  }
}