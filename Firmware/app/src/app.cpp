#include "app.hpp"
#include "app_azure_rtos_config.h"
#include "main.h"
#include "stm32h7xx_ll_sdmmc.h"
#include <cstdint>

// Cortex-Debug の Watch に "g_sdio_dbg" を追加して確認する
struct SdioDebugInfo {
  bool wl_on_high;          // PC6 の実入力レベルが High か
  uint32_t sdmmc_power;     // SDMMC1->POWER (下位2bitが 3 なら Power ON)
  uint32_t sdmmc_clkcr;     // SDMMC1->CLKCR
  uint32_t cmd0_sta;        // CMD0 送信後の SDMMC1->STA (0x80 = CMDSENT)
  bool cmd0_ok;             // CMD0 送信成功
  uint32_t cmd5_sta;        // CMD5(arg=0) 後の STA
  uint32_t cmd5_resp1;      // CMD5(arg=0) 応答値
  uint32_t cmd5_ready_resp; // CMD5(OCR指定) 応答値 (bit31 = 1 で Ready)
  uint32_t cmd3_sta;        // CMD3 応答ステータス (0x40 = CMDREND)
  uint32_t cmd3_rca;        // 取得した RCA (上位 16 bit)
  uint32_t cmd7_sta;        // CMD7 応答ステータス (0x40 = CMDREND)
  uint32_t cmd52_sta;       // CMD52 応答ステータス (0x40 = CMDREND)
  uint32_t cmd52_resp1;     // CMD52 R5 応答全体
  uint8_t cccr_rev;         // CCCR/SDIO リビジョン (下位 8 bit: 0x43 等なら正常)
  bool cmd5_ok;             // CMD52 まで含めた完全疎通成功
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

// .ioc の RCC.SDMMCFreq_Value = 20 MHz 基準 (100 kHz -> ClockDiv = 100)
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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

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

static uint32_t send_cmd_short(uint32_t idx, uint32_t arg, uint32_t &resp1) {
  const ULONG timeout_ticks = (TX_TIMER_TICKS_PER_SECOND / 20U) + 1U;
  __SDMMC_CLEAR_FLAG(SDMMC1, SDMMC_STATIC_CMD_FLAGS);

  SDMMC_CmdInitTypeDef cmd{};
  cmd.Argument         = arg;
  cmd.CmdIndex         = idx;
  cmd.Response         = SDMMC_RESPONSE_SHORT;
  cmd.WaitForInterrupt = SDMMC_WAIT_NO;
  cmd.CPSM             = SDMMC_CPSM_ENABLE;
  SDMMC_SendCommand(SDMMC1, &cmd);

  constexpr uint32_t done_flags = SDMMC_FLAG_CTIMEOUT | SDMMC_FLAG_CCRCFAIL | SDMMC_FLAG_CMDREND;
  ULONG start                   = tx_time_get();
  uint32_t sta                  = 0U;
  do {
    sta = SDMMC1->STA;
    if ((tx_time_get() - start) >= timeout_ticks) {
      break;
    }
  } while ((sta & done_flags) == 0U);

  resp1 = SDMMC_GetResponse(SDMMC1, SDMMC_RESP1);
  __SDMMC_CLEAR_FLAG(SDMMC1, SDMMC_STATIC_CMD_FLAGS);
  return sta;
}

static void run_sdio_probe() {
  // 1. WL_ON (PC6) を一度 Low に落としてから High へ立ち上げ
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
  sleep_ms(100);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
  sleep_ms(200);

  g_sdio_dbg.wl_on_high = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET);
  set_led(LED0_GPIO_Port, LED0_Pin, g_sdio_dbg.wl_on_high);

  // 2. SDMMC1 のクロックとピン設定を有効化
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

  const ULONG timeout_ticks = (TX_TIMER_TICKS_PER_SECOND / 20U) + 1U;

  // 3. CMD0 (GO_IDLE_STATE) 送信
  __SDMMC_CLEAR_FLAG(SDMMC1, SDMMC_STATIC_CMD_FLAGS);
  SDMMC_CmdInitTypeDef cmd0{};
  cmd0.Argument         = 0U;
  cmd0.CmdIndex         = 0U;
  cmd0.Response         = SDMMC_RESPONSE_NO;
  cmd0.WaitForInterrupt = SDMMC_WAIT_NO;
  cmd0.CPSM             = SDMMC_CPSM_ENABLE;
  SDMMC_SendCommand(SDMMC1, &cmd0);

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

  // 4. CMD5 (arg = 0) 初回問い合わせ
  uint32_t resp         = 0U;
  g_sdio_dbg.cmd5_sta   = send_cmd_short(5U, 0U, resp);
  g_sdio_dbg.cmd5_resp1 = resp;

  // 5. CMD5 (OCR 指定) で Ready (bit 31) が立つまで最大 20 回リトライ
  uint32_t ocr = (resp & 0x00FFFFFFU);
  if (ocr == 0U) {
    ocr = 0x00300000U;
  }
  for (int i = 0; i < 20; ++i) {
    send_cmd_short(5U, ocr, resp);
    g_sdio_dbg.cmd5_ready_resp = resp;
    if ((resp & 0x80000000U) != 0U) {
      break;
    }
    sleep_ms(10);
  }

  // 6. CMD3 (SEND_RELATIVE_ADDR) で RCA 取得
  g_sdio_dbg.cmd3_sta = send_cmd_short(3U, 0U, resp);
  g_sdio_dbg.cmd3_rca = (resp & 0xFFFF0000U);

  // 7. CMD7 (SELECT_CARD) でカード選択
  g_sdio_dbg.cmd7_sta = send_cmd_short(7U, g_sdio_dbg.cmd3_rca, resp);

  // 8. CMD52 (Function 0, Addr 0x00 = CCCR/SDIO Revision 読出し)
  g_sdio_dbg.cmd52_sta   = send_cmd_short(52U, 0x00000000U, resp);
  g_sdio_dbg.cmd52_resp1 = resp;
  g_sdio_dbg.cccr_rev    = static_cast<uint8_t>(resp & 0xFFU);

  // CRC ありの CMD52 が CMDREND (0x40) で成功し、CCCR 値が取れれば完全疎通
  g_sdio_dbg.cmd5_ok = ((g_sdio_dbg.cmd52_sta & SDMMC_FLAG_CMDREND) != 0U) &&
                       (g_sdio_dbg.cccr_rev != 0U) && (g_sdio_dbg.cccr_rev != 0xFFU);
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
  (void)thread_input;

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