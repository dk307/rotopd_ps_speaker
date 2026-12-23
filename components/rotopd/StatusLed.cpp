#include "StatusLed.h"

#include <array>
#include "esp_log.h"
#include "led_indicator_blink_default.h"
#include "led_indicator_gpio.h"

static const char *TAG = "ROTOPD_LED";

namespace {

constexpr uint32_t kDoubleBlinkOnMs     = 150;
constexpr uint32_t kDoubleBlinkGapMs    = 150;
constexpr uint32_t kDoubleBlinkPeriodMs = 1'550;
constexpr uint32_t kFastBlinkHalfMs     = 150;

// Lockout: double-blink (150ms ON, 150ms OFF, 150ms ON, 1550ms OFF)
constexpr std::array<blink_step_t, 5> kDoubleBlinkSteps = {{
    {LED_BLINK_HOLD, LED_STATE_ON,  kDoubleBlinkOnMs},
    {LED_BLINK_HOLD, LED_STATE_OFF, kDoubleBlinkGapMs},
    {LED_BLINK_HOLD, LED_STATE_ON,  kDoubleBlinkOnMs},
    {LED_BLINK_HOLD, LED_STATE_OFF, kDoubleBlinkPeriodMs},
    {LED_BLINK_LOOP, 0,             0},
}};

// Fault: fast blink (150ms ON / 150ms OFF)
constexpr std::array<blink_step_t, 3> kFastBlinkSteps = {{
    {LED_BLINK_HOLD, LED_STATE_ON,  kFastBlinkHalfMs},
    {LED_BLINK_HOLD, LED_STATE_OFF, kFastBlinkHalfMs},
    {LED_BLINK_LOOP, 0,             0},
}};

// Init error: solid ON
constexpr std::array<blink_step_t, 2> kSolidOnSteps = {{
    {LED_BLINK_HOLD, LED_STATE_ON, 0},
    {LED_BLINK_STOP, 0,            0},
}};

// Priority order matches blink type indices (higher index = higher priority in led_indicator)
std::array<const blink_step_t *, 3> kBlinkLists = {{
    kDoubleBlinkSteps.data(), // 0: Lockout
    kFastBlinkSteps.data(),   // 1: Fault
    kSolidOnSteps.data(),     // 2: InitError
}};

} // namespace

StatusLed::StatusLed(const StatusLedConfig &config) noexcept
    : _config(config)
{
}

StatusLed::~StatusLed()
{
    stop();
}

int StatusLed::patternForState(const StatusLedState state) noexcept
{
    switch (state) {
        case StatusLedState::Lockout:   return kBlinkDoubleBlink;
        case StatusLedState::Fault:     return kBlinkFastBlink;
        case StatusLedState::InitError: return kBlinkSolidOn;
        case StatusLedState::Off:       return -1;
    }
    return -1;
}

esp_err_t StatusLed::begin()
{
    std::lock_guard<std::mutex> lock(_mutex);
    if (_handle != nullptr) {
        return ESP_OK;
    }

    led_indicator_gpio_config_t gpio_cfg{};
    gpio_cfg.gpio_num             = _config.gpio_num;
    gpio_cfg.is_active_level_high = _config.is_active_high ? 1 : 0;

    led_indicator_config_t cfg{};
    cfg.blink_lists    = kBlinkLists.data();
    cfg.blink_list_num = static_cast<uint16_t>(kBlinkLists.size());

    const esp_err_t err = led_indicator_new_gpio_device(&cfg, &gpio_cfg, &_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize status LED on GPIO%d: %s",
                 static_cast<int>(_config.gpio_num), esp_err_to_name(err));
        _handle = nullptr;
        return err;
    }

    _state.store(StatusLedState::Off, std::memory_order_release);
    (void)led_indicator_set_on_off(_handle, false);

    ESP_LOGI(TAG, "Status LED initialized on GPIO%d (active-%s, default OFF).",
             static_cast<int>(_config.gpio_num),
             _config.is_active_high ? "HIGH" : "LOW");
    return ESP_OK;
}

void StatusLed::stop()
{
    std::lock_guard<std::mutex> lock(_mutex);
    if (_handle == nullptr) {
        return;
    }

    (void)led_indicator_set_on_off(_handle, false);
    (void)led_indicator_delete(_handle);
    _handle = nullptr;
    _state.store(StatusLedState::Off, std::memory_order_release);
}

void StatusLed::setState(const StatusLedState state) noexcept
{
    std::lock_guard<std::mutex> lock(_mutex);
    if (_handle == nullptr) {
        return;
    }

    const StatusLedState prev = _state.load(std::memory_order_acquire);
    if (prev == state) {
        return;
    }

    const int prev_pattern = patternForState(prev);
    if (prev_pattern >= 0) {
        (void)led_indicator_stop(_handle, prev_pattern);
    }

    const int next_pattern = patternForState(state);
    if (next_pattern >= 0) {
        (void)led_indicator_start(_handle, next_pattern);
    } else {
        (void)led_indicator_set_on_off(_handle, false);
    }
    _state.store(state, std::memory_order_release);
}
