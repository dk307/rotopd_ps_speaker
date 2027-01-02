#include "esp_log.h"
#include "EspRadio.h"
#include "RotoPDController.h"
#include "StatusLed.h"
#include "StatusLedPolicy.h"
#include "UartControlService.h"

static const char *TAG = "MAIN";

// =============================================================================
// Application Entry Point
// =============================================================================
extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "CentyLab RotoPD 150W USB-PD 3.1 Controller");

    // 1. Platform hardware initialization: Disable wireless radio peripherals (SRP)
    EspRadio::disableAll();

    // Deferred status LED instance (GPIO 2 red LED, normally OFF).
    // Initialized AFTER boot lockout so CMD_SYSTEM=0x11 and VSELMIN=9000 mV run first.
    static StatusLed status_led;
    const auto ensure_status_led = []() {
        if (!status_led.isInitialized()) {
            if (const esp_err_t led_err = status_led.begin(); led_err != ESP_OK) {
                ESP_LOGW(TAG, "Status LED unavailable: %s", esp_err_to_name(led_err));
            }
        }
    };

    // 2. Bus hardware initialization: Initialize shared TwoWire I2C bus
    // This bus is shared between RotoPD (0x52) and future peripherals (e.g. screen at 0x3C)
    ESP_LOGI(TAG, "Initializing shared TwoWire I2C bus (SDA=GPIO%d, SCL=GPIO%d @ %lu Hz)...",
             ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, static_cast<unsigned long>(ROTOPD_I2C_FREQ_HZ));
    if (!Wire.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ)) {
        ESP_LOGE(TAG, "Failed to initialize shared TwoWire I2C bus!");
        ensure_status_led();
        status_led.setState(StatusLedState::InitError);
        return;
    }

    // 3. Peripheral controller initialization: Start RotoPD controller on shared bus
    const RotoPDConfig config;

    // Static instance ensures lifetime persists for FreeRTOS tasks
    static RotoPDController controller(Wire, config);
    controller.setTelemetryCallback([](const RotoPDTelemetry &t) {
        status_led.setState(evaluateStatusLedState(t));
    });

    const esp_err_t err = controller.begin();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start RotoPD Controller: %s", esp_err_to_name(err));
        controller.stop();
        ensure_status_led();
        status_led.setState(StatusLedState::InitError);
        return;
    }

    // Initialize status LED now that boot safety lockout has been programmed and verified
    ensure_status_led();

    // 4. Host UART1 control & telemetry service (Raspberry Pi 4)
    const UartControlConfig uart_config{};
    UartControlCallbacks uart_callbacks{
        .get_telemetry = []() { return controller.getTelemetry(); },
        .get_uptime_ms = []() { return esp_log_timestamp(); },
        .power_off     = []() { return controller.latchPowerOff(); },
        .power_on      = []() { return controller.restorePower(); },
    };
    static UartControlService uart_service(uart_config, std::move(uart_callbacks));
    const esp_err_t uart_err = uart_service.begin();
    if (uart_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start UART Control Service: %s", esp_err_to_name(uart_err));
        controller.stop();
        ensure_status_led();
        status_led.setState(StatusLedState::InitError);
        return;
    }

    ESP_LOGI(TAG, "RotoPD Controller started successfully.");
}
