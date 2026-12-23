#include "app.hpp"
#include "app_azure_rtos_config.h"
#include "cy_result.h"
#include "cy_wcm.h"
#include "main.h"
#include "wifi_bt_if.h" // extern 宣言の代わり
#include <cstdint>
#include <cstring>

SD_HandleTypeDef hsd1{}; // SDIO 用ハンドル

// ---------------------------------------------------------------------------
// デバッグ情報 (Watch に g_wifi_dbg を追加して確認)
// ---------------------------------------------------------------------------
enum DbgStage : uint32_t {
  STAGE_START     = 0,
  STAGE_SDIO_INIT = 1, // stm32_cypal_wifi_sdio_init() 完了
  STAGE_WCM_INIT  = 2, // cy_wcm_init() 成功
  STAGE_SCAN_DONE = 3, // スキャン完了
};

struct WifiDebugInfo {
  uint32_t stage;
  uint32_t sdio_init_rslt;
  uint32_t wcm_init_rslt; // 0x82e000b = CY_RSLT_WCM_BSP_INIT_ERROR
  uint32_t scan_rslt;
  uint32_t scan_count;
  int32_t best_rssi;
  char ssid[8][33]; // 見つかった SSID (先頭 8 件)

  // SDMMC1 レジスタのスナップショット (app_dbg_snapshot() で更新)
  uint32_t sd_power;  // 0x00
  uint32_t sd_clkcr;  // 0x04  bit15:14 WIDBUS (00=1bit, 01=4bit)
  uint32_t sd_arg;    // 0x08
  uint32_t sd_cmd;    // 0x0C
  uint32_t sd_resp1;  // 0x14
  uint32_t sd_dlen;   // 0x28
  uint32_t sd_dctrl;  // 0x2C
  uint32_t sd_dcount; // 0x30
  uint32_t sd_sta;    // 0x34  bit1 DCRCFAIL, bit6 CMDREND

  // GPIO 設定のスナップショット
  uint32_t gpiob_moder; // PB13: bit27:26 = 10 (AF)
  uint32_t gpiob_afrh;  // PB13: bit23:20 = 0xC (AF12)
  uint32_t gpioc_moder; // PC9-12: bit25:18 = 10 10 10 10
  uint32_t gpioc_afrh;  // PC9-12: 0xC が並ぶ
  uint32_t gpiod_moder; // PD2: bit5:4 = 10
  uint32_t gpiod_afrl;  // PD2: bit11:8 = 0xC
  uint32_t gpioc_idr;   // PC6 (WL_ON) は bit6
};

volatile WifiDebugInfo g_wifi_dbg{};

static inline uint32_t sdmmc_reg(uint32_t offset) {
  return *reinterpret_cast<volatile uint32_t *>(0x52007000UL + offset);
}

// 外部 (GDB の call) からも呼べるようにしておく
extern "C" void app_dbg_snapshot(void) {
  g_wifi_dbg.sd_power  = sdmmc_reg(0x00);
  g_wifi_dbg.sd_clkcr  = sdmmc_reg(0x04);
  g_wifi_dbg.sd_arg    = sdmmc_reg(0x08);
  g_wifi_dbg.sd_cmd    = sdmmc_reg(0x0C);
  g_wifi_dbg.sd_resp1  = sdmmc_reg(0x14);
  g_wifi_dbg.sd_dlen   = sdmmc_reg(0x28);
  g_wifi_dbg.sd_dctrl  = sdmmc_reg(0x2C);
  g_wifi_dbg.sd_dcount = sdmmc_reg(0x30);
  g_wifi_dbg.sd_sta    = sdmmc_reg(0x34);

  g_wifi_dbg.gpiob_moder = GPIOB->MODER;
  g_wifi_dbg.gpiob_afrh  = GPIOB->AFR[1];
  g_wifi_dbg.gpioc_moder = GPIOC->MODER;
  g_wifi_dbg.gpioc_afrh  = GPIOC->AFR[1];
  g_wifi_dbg.gpiod_moder = GPIOD->MODER;
  g_wifi_dbg.gpiod_afrl  = GPIOD->AFR[0];
  g_wifi_dbg.gpioc_idr   = GPIOC->IDR;
}

// ---------------------------------------------------------------------------
// ThreadX スレッド
// ---------------------------------------------------------------------------
TX_THREAD robot_controller_wifi_thread;
void robot_controller_wifi(ULONG thread_input);

// WHD / WCM は深く呼ぶので 4096 では足りない可能性が高い。
// tx_byte_allocate が失敗する場合は app_azure_rtos_config.h の
// TX_APP_MEM_POOL_SIZE を増やすこと。
constexpr uint32_t robot_controller_wifi_stack_size      = 8192;
constexpr uint32_t robot_controller_wifi_app_thread_prio = 9;
constexpr uint32_t robot_controller_wifi_app_thread_preemption_threshold =
    robot_controller_wifi_app_thread_prio;
constexpr uint32_t robot_controller_wifi_app_thread_time_slice = TX_NO_TIME_SLICE;
constexpr uint32_t robot_controller_wifi_app_thread_auto_start = TX_AUTO_START;

// LED0〜2 はオープンドレイン Active-Low (RESET で点灯 / SET で消灯)
static void set_led(GPIO_TypeDef *port, uint16_t pin, bool on) {
  HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void sleep_ms(uint32_t ms) {
  const ULONG ticks = (ms * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U;
  tx_thread_sleep(ticks > 0U ? ticks : 1U);
}

// ---------------------------------------------------------------------------
// AP スキャン
// ---------------------------------------------------------------------------
static volatile bool s_scan_done = false;

static void
scan_callback(cy_wcm_scan_result_t *result, void *user_data, cy_wcm_scan_status_t status) {
  (void)user_data;
  if (status == CY_WCM_SCAN_INCOMPLETE && result != nullptr) {
    const uint32_t idx = g_wifi_dbg.scan_count;
    if (idx < 8U) {
      std::strncpy(
          const_cast<char *>(g_wifi_dbg.ssid[idx]), reinterpret_cast<const char *>(result->SSID), 32
      );
    }
    if (g_wifi_dbg.scan_count == 0U || result->signal_strength > g_wifi_dbg.best_rssi) {
      g_wifi_dbg.best_rssi = result->signal_strength;
    }
    g_wifi_dbg.scan_count = g_wifi_dbg.scan_count + 1U;
  } else if (status == CY_WCM_SCAN_COMPLETE) {
    s_scan_done = true;
  }
}

extern "C" void HAL_SD_MspInit(SD_HandleTypeDef *hsd) {
  if (hsd->Instance != SDMMC1) {
    return;
  }

  __HAL_RCC_SDMMC1_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  GPIO_InitTypeDef gpio{};
  gpio.Mode      = GPIO_MODE_AF_PP;
  gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF12_SDMMC1;

  // D0 (PB13)
  gpio.Pin  = GPIO_PIN_13;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &gpio);

  // D1-D3 (PC9-11)
  gpio.Pin  = GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &gpio);

  // CK (PC12): プルなし
  gpio.Pin  = GPIO_PIN_12;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &gpio);

  // CMD (PD2)
  gpio.Pin  = GPIO_PIN_2;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOD, &gpio);

  HAL_NVIC_SetPriority(SDMMC1_IRQn, 7, 0);
  HAL_NVIC_EnableIRQ(SDMMC1_IRQn);
}

// ---------------------------------------------------------------------------
// メインの流れ
//   LED0 点灯: SDMMC1 初期化 OK
//   LED1 点灯: cy_wcm_init() 成功
//   LED2 点灯: AP が 1 件以上見えた
// ---------------------------------------------------------------------------
static void run_wifi_bringup() {
  g_wifi_dbg.stage = STAGE_START;

  // 1. SDMMC1 初期化 (WL_ON 制御などもこの中で行われる想定)
  hsd1.Instance                 = SDMMC1;
  hsd1.Init.ClockEdge           = SDMMC_CLOCK_EDGE_RISING;
  hsd1.Init.ClockPowerSave      = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd1.Init.BusWide             = SDMMC_BUS_WIDE_1B;
  hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;
  hsd1.Init.ClockDiv            = 0;

  g_wifi_dbg.sdio_init_rslt = stm32_cypal_wifi_sdio_init(&hsd1);
  g_wifi_dbg.stage          = STAGE_SDIO_INIT;
  app_dbg_snapshot();
  if (g_wifi_dbg.sdio_init_rslt != 0U) {
    return;
  }
  set_led(LED0_GPIO_Port, LED0_Pin, true);

  // 2. WCM 初期化 (ここで内部的にファームウェア転送 = CMD53 が走る)
  //    DCRCFAIL が出る場合は stm32_cyhal_sdio.c:676 で止まるので、
  //    その状態で app_dbg_snapshot() 相当の値を Debug Console から確認する
  cy_wcm_config_t cfg{};
  cfg.interface = CY_WCM_INTERFACE_TYPE_STA;

  const cy_rslt_t wcm_rslt = cy_wcm_init(&cfg);
  g_wifi_dbg.wcm_init_rslt = wcm_rslt;
  app_dbg_snapshot();
  if (wcm_rslt != CY_RSLT_SUCCESS) {
    return;
  }
  g_wifi_dbg.stage = STAGE_WCM_INIT;
  set_led(LED1_GPIO_Port, LED1_Pin, true);

  // 3. AP スキャン (最大 10 秒待つ)
  s_scan_done           = false;
  g_wifi_dbg.scan_count = 0U;
  g_wifi_dbg.scan_rslt  = cy_wcm_start_scan(scan_callback, nullptr, nullptr);
  if (g_wifi_dbg.scan_rslt == CY_RSLT_SUCCESS) {
    for (int i = 0; i < 100 && !s_scan_done; ++i) {
      sleep_ms(100);
    }
  }
  g_wifi_dbg.stage = STAGE_SCAN_DONE;
  app_dbg_snapshot();
  set_led(LED2_GPIO_Port, LED2_Pin, g_wifi_dbg.scan_count > 0U);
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

  run_wifi_bringup();

  // ここで Pause して g_wifi_dbg を確認する
  while (1) {
    sleep_ms(500);
  }
}