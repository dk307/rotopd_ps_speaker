#pragma once

#include <atomic>
#include <mutex>
#include "driver/gpio.h"
#include "esp_err.h"
#include "led_indicator.h"

#include "StatusLedPolicy.h"
#include "rotopd_config.h"

/**
 * @brief Configuration for the red status LED driven via espressif/led_indicator.
 */
struct StatusLedConfig {
    gpio_num_t gpio_num    = ROTOPD_STATUS_LED_GPIO;
    bool is_active_high    = ROTOPD_STATUS_LED_ACTIVE_HIGH;
};

/**
 * @brief Thin RAII C++23 wrapper around espressif/led_indicator for a single GPIO red LED.
 *
 * Starts OFF and only starts/stops blink patterns on state transitions (non-blocking,
 * driven internally by the component's esp_timer).
 */
class StatusLed {
public:
    explicit StatusLed(const StatusLedConfig &config = {}) noexcept;
    ~StatusLed();

    StatusLed(const StatusLed &) = delete;
    StatusLed &operator=(const StatusLed &) = delete;

    esp_err_t begin();
    void stop();

    /**
     * @brief Transition the LED to the requested semantic state.
     *        Safe and idempotent when called repeatedly with the same state.
     */
    void setState(StatusLedState state) noexcept;

    [[nodiscard]] StatusLedState getState() const noexcept {
        return _state.load(std::memory_order_acquire);
    }

    [[nodiscard]] bool isInitialized() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _handle != nullptr;
    }

private:
    StatusLedConfig _config;
    mutable std::mutex _mutex;
    led_indicator_handle_t _handle = nullptr;
    std::atomic<StatusLedState> _state{StatusLedState::Off};
    bool _state_known = true;

    static constexpr int kBlinkFastBlink   = 0;
    static constexpr int kBlinkDoubleBlink = 1;

    [[nodiscard]] static int patternForState(StatusLedState state) noexcept;
};
