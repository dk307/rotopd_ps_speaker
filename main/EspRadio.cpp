#include "EspRadio.h"
#include <cstdint>
#include "esp_log.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/syscon_reg.h"

static const char *TAG = "ESP_RADIO";

void EspRadio::disableAll() noexcept
{
    // Exact inverse of ESP32-S3 modem power-up sequence:
    // 1. Gate off ONLY Wi-Fi & Bluetooth Baseband/MAC clocks.
    //    MUST preserve non-modem bits in SYSTEM_WIFI_CLK_EN_REG:
    //    - SYSTEM_WIFI_CLK_I2C_CLK_EN (BIT 5): internal REGI2C clock used by PLL/XTAL freq switching
    //    - SYSTEM_WIFI_CLK_RNG_EN     (BIT 15): hardware RNG
    constexpr uint32_t kPreserveClockMask =
        SYSTEM_WIFI_CLK_I2C_CLK_EN | SYSTEM_WIFI_CLK_RNG_EN;
    constexpr uint32_t kWifiBtClockMask =
        (SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M | SYSTEM_BT_BASEBAND_EN | SYSTEM_BT_LC_EN) &
        ~kPreserveClockMask;
    CLEAR_PERI_REG_MASK(SYSTEM_WIFI_CLK_EN_REG, kWifiBtClockMask);

    // 2. Hold ONLY modem hardware blocks in reset (do NOT write UINT32_MAX to SYSTEM_CORE_RST_EN_REG).
    constexpr uint32_t kWifiBtResetMask =
        MODEM_RESET_FIELD_WHEN_PU | SYSTEM_RW_BTLP_RST | SYSTEM_RW_BTLP_REG_RST;
    SET_PERI_REG_MASK(SYSTEM_WIFI_RST_EN_REG, kWifiBtResetMask);

    // 3. Isolate and force power down the Wi-Fi and Bluetooth modem power domain.
    SET_PERI_REG_MASK(RTC_CNTL_DIG_ISO_REG, RTC_CNTL_WIFI_FORCE_ISO);
    CLEAR_PERI_REG_MASK(RTC_CNTL_DIG_PWC_REG, RTC_CNTL_WIFI_FORCE_PU);
    SET_PERI_REG_MASK(RTC_CNTL_DIG_PWC_REG, RTC_CNTL_WIFI_FORCE_PD);

    ESP_LOGI(TAG, "Wi-Fi and Bluetooth hardware clocks gated, reset asserted & power domain isolated.");
}
