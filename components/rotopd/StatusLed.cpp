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

// Priority order matches blink type indices (lower index = higher priority in led_indicator)
// InitError (solid ON) is driven directly via led_indicator_set_on_off(_handle, true).
std::array<const blink_step_t *, 2> kBlinkLists = {{
    kFastBlinkSteps.data(),   // 0: Fault (highest priority)
    kDoubleBlinkSteps.data(), // 1: Lockout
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
        case StatusLedState::InitError: return -1;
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

    const esp_err_t off_err = led_indicator_set_on_off(_handle, false);
    if (off_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to force status LED OFF on init: %s", esp_err_to_name(off_err));
        (void)led_indicator_delete(_handle);
        _handle = nullptr;
        return off_err;
    }
    _state.store(StatusLedState::Off, std::memory_order_release);
    _state_known = true;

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
    _state_known = true;
}

void StatusLed::setState(const StatusLedState state) noexcept
{
    std::lock_guard<std::mutex> lock(_mutex);
    if (_handle == nullptr) {
        return;
    }

    const StatusLedState prev = _state.load(std::memory_order_acquire);
    if (_state_known && prev == state) {
        return;
    }

    const int prev_pattern = patternForState(prev);
    bool prev_stopped = true;
    if (prev_pattern >= 0) {
        prev_stopped = (led_indicator_stop(_handle, prev_pattern) == ESP_OK);
        if (!prev_stopped) {
            ESP_LOGW(TAG, "Failed to stop previous LED pattern %d; state will be re-verified.", prev_pattern);
        }
    }

    const int next_pattern = patternForState(state);
    const esp_err_t err = (next_pattern >= 0)
        ? led_indicator_start(_handle, next_pattern)
        : led_indicator_set_on_off(_handle, state == StatusLedState::InitError);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LED transition to %u failed: %s",
                 static_cast<unsigned>(state), esp_err_to_name(err));
        if (prev_pattern >= 0) {
            _state_known = false;
        }
        return;
    }
    _state.store(state, std::memory_order_release);
    _state_known = prev_stopped;
}
