#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "hal/i2c_types.h"
#include "esp_err.h"

#include "rotopd_config.h"
#include "ap33772s/Wire.h"
#include "ap33772s/AP33772S.h"
#include "PowerNegotiator.h"

/**
 * @brief Top-level system configuration for the RotoPD controller board.
 */
struct RotoPDConfig {
    gpio_num_t int_gpio = static_cast<gpio_num_t>(ROTOPD_INT_GPIO);

    NegotiationConfig negotiation = {};

    BaseType_t safety_core_id = ROTOPD_SAFETY_CORE_ID;     // Core 0
    BaseType_t app_core_id    = ROTOPD_APP_CORE_ID;        // Core 1
    UBaseType_t safety_prio   = ROTOPD_SAFETY_TASK_PRIO;    // 10
    UBaseType_t app_prio      = ROTOPD_APP_TASK_PRIO;       // 5
    uint32_t safety_stack_size = ROTOPD_SAFETY_STACK_SIZE; // 4096
    uint32_t app_stack_size    = ROTOPD_APP_STACK_SIZE;    // 4096

    uint32_t keepalive_ms      = ROTOPD_AVS_KEEPALIVE_MS;  // 350
    uint32_t telemetry_ms      = ROTOPD_TELEMETRY_MS;      // 1000
    uint32_t epr_wave2_wait_ms = ROTOPD_EPR_WAVE2_WAIT_MS; // 600
};

/**
 * @brief Thread-safe telemetry snapshot representing the real-time electrical state.
 */
struct RotoPDTelemetry {
    uint32_t voltage_mv = 0;
    uint32_t current_ma = 0;
    int temperature_c = 0;
    float power_w = 0.0f;
    bool output_enabled = false;
    bool fault_active = false;
    bool power_off_latched = false;
    bool avs_active = false;
    bool pps_active = false;
    bool negotiation_ready = false;
};

/**
 * @brief Dedicated Core 0 Safety Task notification bits.
 */
enum class SafetyEvent : uint32_t {
    IrqFired        = 1u << 0, // Active-HIGH PD_INT rising edge from AP33772S
    ScheduleChanged = 1u << 1, // Wake Core 0 immediately when AVS/PPS keep-alive activates
    Shutdown        = 1u << 2  // Stop task cleanly
};

/**
 * @brief Primary controller class for CentyLab RotoPD (150W USB-C PD 3.1 Sink Board).
 */
class RotoPDController {
public:
    explicit RotoPDController(TwoWire &wire = Wire, const RotoPDConfig &config = {});
    ~RotoPDController();

    // Non-copyable
    RotoPDController(const RotoPDController &) = delete;
    RotoPDController &operator=(const RotoPDController &) = delete;

    /**
     * @brief Initialize hardware, I2C bus, interrupt ISR, and start dual-core tasks.
     */
    esp_err_t begin();

    /**
     * @brief Safely de-energize output switch and stop background tasks.
     */
    void stop();

    /**
     * @brief Manually command the back-to-back N-MOSFET power switch ON or OFF.
     *        Will refuse to turn ON if a fault is active, host power-off is latched,
     *        or voltage is outside safe bounds.
     */
    bool setOutput(bool enable);

    /**
     * @brief Latch host-requested power-off and isolate VOUT.
     *        Prevents subsequent NEWPDO events or retry paths from re-energizing VOUT
     *        until restorePower() is called or the controller is restarted.
     *        Preserves deferred isolation retries if I2C NACKs.
     */
    [[nodiscard]] bool latchPowerOff();

    /**
     * @brief Clear the host power-off latch and re-energize VOUT (used after PWR_CYCLE hold-off).
     *        Refuses to restore if a hardware fault is latched or voltage is outside [9V, 24V].
     */
    [[nodiscard]] bool restorePower();

    /**
     * @brief Event-driven wait for the AP33772S NEWPDO hardware interrupt.
     */
    bool waitForSourceCapabilities(uint32_t timeout_ms = 1'500);

    [[nodiscard]] bool isOutputEnabled() const noexcept { return _output_enabled.load(); }
    [[nodiscard]] bool hasFault() const noexcept { return _fault_active.load(); }
    [[nodiscard]] bool isPowerOffLatched() const noexcept { return _power_off_latched.load(); }
    [[nodiscard]] bool isNegotiationReady() const noexcept { return _negotiation_ready.load(); }
    [[nodiscard]] bool isNewPdoReceived() const noexcept { return _new_pdo_received.load(); }
    [[nodiscard]] bool isWaitingForEprWave2() const noexcept { return _waiting_for_epr_wave2.load(); }
    [[nodiscard]] bool isAVSActive() const noexcept { return _avs_active.load(); }

    /**
     * @brief Fetch an atomic snapshot of current board metrics.
     */
    [[nodiscard]] RotoPDTelemetry getTelemetry() const noexcept;

    using TelemetryCallback = std::function<void(const RotoPDTelemetry &)>;
    void setTelemetryCallback(const TelemetryCallback &cb) {
        std::lock_guard<std::mutex> lock(_cb_mutex);
        _telemetry_cb = cb;
    }

    [[nodiscard]] AP33772S &getDriver() noexcept { return _pd; }
    [[nodiscard]] const AP33772S &getDriver() const noexcept { return _pd; }
    [[nodiscard]] PowerNegotiator &getNegotiator() noexcept { return _negotiator; }
    [[nodiscard]] const PowerNegotiator &getNegotiator() const noexcept { return _negotiator; }
    [[nodiscard]] const RotoPDConfig &getConfig() const noexcept { return _config; }

private:
    static constexpr EventBits_t kSafetyExitedBit    = (1u << 0);
    static constexpr EventBits_t kAppExitedBit       = (1u << 1);
    static constexpr EventBits_t kNegotiationIdleBit = (1u << 2);
    static constexpr EventBits_t kRestoreAbortBit    = (1u << 3);
    static constexpr EventBits_t kStartupReadyBit    = (1u << 4);

    RotoPDConfig _config;
    TwoWire &_wire;
    AP33772S _pd;
    PowerNegotiator _negotiator;

    std::atomic<TaskHandle_t> _safety_task_handle{nullptr};
    std::atomic<TaskHandle_t> _app_task_handle{nullptr};
    StaticEventGroup_t _exit_event_group_buf{};
    EventGroupHandle_t _exit_event_group = nullptr;

    std::atomic<bool> _running{false};
    std::atomic<bool> _shutdown_requested{false};
    std::atomic<bool> _fault_active{false};
    std::atomic<bool> _power_off_latched{false};
    std::atomic<bool> _isolation_pending{false};
    std::atomic<bool> _enable_retry_pending{false};
    std::atomic<bool> _negotiation_ready{false};
    std::atomic<bool> _negotiation_in_progress{false};
    std::atomic<bool> _new_pdo_received{false};
    std::atomic<bool> _waiting_for_epr_wave2{false};
    std::atomic<bool> _avs_active{false};
    std::atomic<bool> _output_enabled{false};

    mutable std::mutex _lifecycle_mutex;
    mutable std::mutex _output_state_mutex;
    mutable std::mutex _telemetry_mutex;
    uint32_t _vbus_mv = 0;
    uint32_t _current_ma = 0;
    int _temperature_c = 0;

    mutable std::mutex _cb_mutex;
    TelemetryCallback _telemetry_cb = nullptr;

    static void safetyTaskTrampoline(void *arg);
    static void appTaskTrampoline(void *arg);
    static void isrTrampoline(void *arg);

    void safetyTaskLoop();
    void appTaskLoop();
    void handleGpioInterrupt();

    [[nodiscard]] bool serviceStatusRegister();
    [[nodiscard]] bool hasEprPdo() const noexcept;
    [[nodiscard]] std::optional<uint32_t> waitAbortableEvents(uint32_t clear_on_exit_mask, TickType_t timeout_ticks) const noexcept;
    [[nodiscard]] bool waitForEprWave2IfNeeded();
    [[nodiscard]] bool isolateOutput();
    [[nodiscard]] bool isEnergizationBlocked(bool include_isolation_pending = false) const noexcept {
        return _fault_active.load() ||
               _power_off_latched.load() ||
               (include_isolation_pending && _isolation_pending.load()) ||
               !_running.load() ||
               _shutdown_requested.load();
    }
    [[nodiscard]] bool tryEnableWithRetry();
    void resetSessionState() noexcept;
    void stopLocked();
    void latchFaultAndIsolate();
    void setNegotiationInProgress(bool active) noexcept;
    void invokeTelemetryCallback() const;
    void notifySafetyScheduleChanged() noexcept;
    esp_err_t configureIntGpioPin();
    esp_err_t initGpioInterrupt();
};
