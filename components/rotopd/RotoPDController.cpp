#include "RotoPDController.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include <algorithm>
#include <array>
#include <utility>

static const char *TAG = "ROTOPD_CTL";

namespace {

template <typename EnumT>
[[nodiscard]] constexpr bool hasFlag(const uint32_t mask, const EnumT flag) noexcept
{
    return (mask & std::to_underlying(flag)) != 0;
}

} // namespace

RotoPDController::RotoPDController(TwoWire &wire, const RotoPDConfig &config)
    : _config(config),
      _wire(wire),
      _pd(wire),
      _negotiator(_pd, config.negotiation)
{
    constexpr uint32_t kMinAvsKeepaliveMs = 250;
    constexpr uint32_t kMaxAvsKeepaliveMs = 450;
    constexpr uint32_t kMinTelemetryMs    = 100;
    _config.negotiation  = _negotiator.getConfig();
    _config.keepalive_ms = std::clamp(_config.keepalive_ms, kMinAvsKeepaliveMs, kMaxAvsKeepaliveMs);
    _config.telemetry_ms = std::max(_config.telemetry_ms, kMinTelemetryMs);
    _exit_event_group = xEventGroupCreateStatic(&_exit_event_group_buf);
    xEventGroupSetBits(_exit_event_group, kNegotiationIdleBit);
}

RotoPDController::~RotoPDController()
{
    stop();
}

esp_err_t RotoPDController::configureIntGpioPin()
{
    if (_config.int_gpio < GPIO_NUM_0 || _config.int_gpio >= GPIO_NUM_MAX) {
        ESP_LOGE(TAG, "Invalid PD_INT GPIO number: %d", static_cast<int>(_config.int_gpio));
        return ESP_ERR_INVALID_ARG;
    }

    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_POSEDGE;        // Rising edge trigger (Active-HIGH)
    io_conf.pin_bit_mask = (1ULL << static_cast<uint32_t>(_config.int_gpio));
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;  // Keep peak pin voltage <= 3.28V and prevent float
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;

    const esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure GPIO %d: %s", _config.int_gpio, esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

esp_err_t RotoPDController::initGpioInterrupt()
{
    // Install IRAM-safe ISR service if not already installed
    esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Failed to install GPIO ISR service: %s", esp_err_to_name(err));
        return err;
    }

    err = gpio_isr_handler_add(_config.int_gpio, isrTrampoline, this);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR handler for GPIO %d: %s", _config.int_gpio, esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "Hardware interrupt configured on GPIO %d (Active-HIGH, Rising Edge).", _config.int_gpio);
    return ESP_OK;
}

void IRAM_ATTR RotoPDController::isrTrampoline(void *arg)
{
    auto *self = static_cast<RotoPDController *>(arg);
    self->handleGpioInterrupt();
}

void IRAM_ATTR RotoPDController::handleGpioInterrupt()
{
    BaseType_t high_task_wakeup = pdFALSE;
    if (TaskHandle_t h = _safety_task_handle.load(std::memory_order_acquire); h != nullptr) {
        xTaskNotifyFromISR(h, std::to_underlying(SafetyEvent::IrqFired), eSetBits, &high_task_wakeup);
        portYIELD_FROM_ISR(high_task_wakeup);
    }
}

void RotoPDController::invokeTelemetryCallback() const
{
    TelemetryCallback cb_copy;
    {
        std::lock_guard<std::mutex> lock(_cb_mutex);
        cb_copy = _telemetry_cb;
    }
    if (cb_copy) {
        cb_copy(getTelemetry());
    }
}

void RotoPDController::notifySafetyScheduleChanged() noexcept
{
    if (TaskHandle_t h = _safety_task_handle.load(std::memory_order_acquire); h != nullptr) {
        xTaskNotify(h, std::to_underlying(SafetyEvent::ScheduleChanged), eSetBits);
    }
}

void RotoPDController::safetyTaskTrampoline(void *arg)
{
    auto *self = static_cast<RotoPDController *>(arg);
    self->safetyTaskLoop();
}

void RotoPDController::appTaskTrampoline(void *arg)
{
    auto *self = static_cast<RotoPDController *>(arg);
    self->appTaskLoop();
}

esp_err_t RotoPDController::begin()
{
    std::lock_guard<std::mutex> lifecycle_lock(_lifecycle_mutex);
    if (_running.load(std::memory_order_acquire)) {
        return ESP_OK;
    }

    // Verify shared TwoWire I2C bus was initialized externally
    if (!_wire.isInitialized()) {
        ESP_LOGE(TAG, "TwoWire bus is not initialized! Initialize Wire.begin(...) before calling RotoPDController::begin().");
        return ESP_ERR_INVALID_STATE;
    }

    // Non-destructive I2C presence check with 100ms retries up to 2s while AP33772S powers up
    constexpr int      kProbeTimeoutMs          = 50;
    constexpr uint32_t kI2cReadyTimeoutMs       = 2'000;
    constexpr uint32_t kI2cProbeRetryIntervalMs = 100;

    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t deadline_ticks = pdMS_TO_TICKS(kI2cReadyTimeoutMs);
    uint32_t attempt = 0;
    bool detected = false;

    while (true) {
        ++attempt;
        if (_wire.probe(AP33772S_ADDRESS, kProbeTimeoutMs)) {
            detected = true;
            break;
        }

        const TickType_t elapsed_ticks = xTaskGetTickCount() - start_tick;
        if (elapsed_ticks >= deadline_ticks) {
            break;
        }

        const uint32_t elapsed_ms = static_cast<uint32_t>(pdTICKS_TO_MS(elapsed_ticks));
        ESP_LOGW(TAG, "AP33772S (0x%02X) not ready yet (attempt %lu, elapsed %lu ms / %lu ms). Retrying in %lu ms...",
                 AP33772S_ADDRESS,
                 static_cast<unsigned long>(attempt),
                 static_cast<unsigned long>(elapsed_ms),
                 static_cast<unsigned long>(kI2cReadyTimeoutMs),
                 static_cast<unsigned long>(kI2cProbeRetryIntervalMs));
        vTaskDelay(pdMS_TO_TICKS(kI2cProbeRetryIntervalMs));
    }

    if (!detected) {
        ESP_LOGE(TAG, "AP33772S not detected at 0x%02X after %lu attempt(s) (%lu ms)! Running bus scan...",
                 AP33772S_ADDRESS,
                 static_cast<unsigned long>(attempt),
                 static_cast<unsigned long>(kI2cReadyTimeoutMs));
        _wire.scanBus();
        return ESP_ERR_NOT_FOUND;
    }

    // IMMEDIATE HARDWARE STARTUP SAFETY LOCKOUT (ahead of startup banners):
    // 1. Force VOUT switch OFF immediately (CMD_SYSTEM = 0x11).
    // 2. Set VSELMIN = 9000mV (0x2D) and verify silicon readback.
    if (!_pd.setOutput(0)) {
        ESP_LOGE(TAG, "Failed to command initial VOUT OFF (CMD_SYSTEM=0x11)!");
        return ESP_FAIL;
    }
    if (const auto sys_rb = _pd.tryReadSystem(); !sys_rb.has_value() || ((*sys_rb & 0x03u) != 0x01u)) {
        ESP_LOGE(TAG, "CMD_SYSTEM readback verification failed (0x%02X) — VOUT OFF (VOUTCTL=01) not confirmed!",
                 sys_rb.value_or(0));
        return ESP_FAIL;
    }
    _output_enabled.store(false);
    ESP_LOGI(TAG, "Startup safety: VOUT switched OFF (CMD_SYSTEM=0x11, elapsed %lu ms).",
             static_cast<unsigned long>(pdTICKS_TO_MS(xTaskGetTickCount() - start_tick)));

    if (!_pd.setVSELMIN(_config.negotiation.min_voltage_mv)) {
        ESP_LOGE(TAG, "Failed to program initial VSELMIN safety lockout!");
        return ESP_FAIL;
    }

    const auto vselmin_rb = _pd.tryReadVSELMIN();
    // VSELMIN register has 200 mV granularity clamped to [9'000, 24'000] mV
    constexpr uint32_t kVselminStepMv = 200;
    const uint32_t clamped_min_mv =
        (_config.negotiation.min_voltage_mv < ROTOPD_MIN_VOLTAGE_MV) ? ROTOPD_MIN_VOLTAGE_MV :
        (_config.negotiation.min_voltage_mv > ROTOPD_MAX_VOLTAGE_MV) ? ROTOPD_MAX_VOLTAGE_MV :
        _config.negotiation.min_voltage_mv;
    const uint32_t vselmin_expected = (clamped_min_mv / kVselminStepMv) * kVselminStepMv;
    if (!vselmin_rb.has_value() || *vselmin_rb != vselmin_expected) {
        ESP_LOGE(TAG, "VSELMIN readback verification failed (%lu mV, expected %lu mV)!",
                 static_cast<unsigned long>(vselmin_rb.value_or(0)),
                 static_cast<unsigned long>(vselmin_expected));
        return ESP_FAIL;
    }

    // Ensure EPR & PPS/AVS capability bits remain enabled across warm resets.
    // Skip redundant write on cold boot if already set (power-on default is 0x03)
    // to avoid disturbing an in-progress AP33772S EPR entry handshake.
    constexpr uint8_t kRequiredPdCfg =
        std::to_underlying(Ap33772PdConfig::EprModeEn | Ap33772PdConfig::PpsAvsEn);
    auto pdcfg_rb = _pd.tryReadPdConfig();
    if (!pdcfg_rb.has_value() || ((*pdcfg_rb & kRequiredPdCfg) != kRequiredPdCfg)) {
        if (!_pd.setPdConfig(Ap33772PdConfig::EprModeEn | Ap33772PdConfig::PpsAvsEn)) {
            ESP_LOGE(TAG, "Failed to configure CMD_PDCONFIG!");
            return ESP_FAIL;
        }
        pdcfg_rb = _pd.tryReadPdConfig();
        if (!pdcfg_rb.has_value() || ((*pdcfg_rb & kRequiredPdCfg) != kRequiredPdCfg)) {
            ESP_LOGE(TAG, "CMD_PDCONFIG readback verification failed (0x%02X)!", pdcfg_rb.value_or(0));
            return ESP_FAIL;
        }
    }

    // Calibrate silicon UVP (80%), OVP (+1440 mV -> 25.44V at 24V) & OTP (85 C) before enabling protections
    constexpr uint32_t kCalibratedUvpPercent  = 80;
    constexpr uint32_t kCalibratedOvpOffsetMv = 1'440;
    constexpr uint32_t kSafeOtpCeilingC       = 85;
    if (!_pd.setUVPTHR(kCalibratedUvpPercent) ||
        !_pd.setOVPTHR(kCalibratedOvpOffsetMv) ||
        !_pd.setOTPTHR(kSafeOtpCeilingC)) {
        ESP_LOGE(TAG, "Failed to program silicon UVPTHR/OVPTHR/OTPTHR thresholds!");
        return ESP_FAIL;
    }
    const auto uvp_rb = _pd.tryReadUVPTHR();
    const auto ovp_rb = _pd.tryReadOVPTHR();
    const auto otp_rb = _pd.tryReadOTPTHR();
    if (!uvp_rb.has_value() || *uvp_rb != static_cast<int>(kCalibratedUvpPercent) ||
        !ovp_rb.has_value() || *ovp_rb != static_cast<int>(kCalibratedOvpOffsetMv) ||
        !otp_rb.has_value() || *otp_rb != static_cast<int>(kSafeOtpCeilingC)) {
        ESP_LOGE(TAG, "Threshold readback verification failed (UVPTHR=%d%%, OVPTHR=%d mV, OTPTHR=%d C)!",
                 uvp_rb.value_or(-1), ovp_rb.value_or(-1), otp_rb.value_or(-1));
        return ESP_FAIL;
    }

    // Enable hardware protection engines (OVP, OCP, OTP, UVP) and arm interrupt mask
    constexpr Ap33772Config kRequiredConfig =
        Ap33772Config::OvpEn | Ap33772Config::OcpEn | Ap33772Config::OtpEn | Ap33772Config::UvpEn;
    constexpr Ap33772Mask kRequiredMask =
        Ap33772Mask::Started | Ap33772Mask::Ready | Ap33772Mask::NewPdo |
        Ap33772Mask::Ocp | Ap33772Mask::Ovp | Ap33772Mask::Otp | Ap33772Mask::Uvp;

    if (!_pd.setConfig(kRequiredConfig) || !_pd.setMask(kRequiredMask)) {
        ESP_LOGE(TAG, "Failed to arm CMD_CONFIG / CMD_MASK!");
        return ESP_FAIL;
    }

    const auto cfg_rb  = _pd.tryReadConfig();
    const auto mask_rb = _pd.tryReadMask();
    if (!cfg_rb.has_value() || ((*cfg_rb & std::to_underlying(kRequiredConfig)) != std::to_underlying(kRequiredConfig)) ||
        !mask_rb.has_value() || ((*mask_rb & std::to_underlying(kRequiredMask)) != std::to_underlying(kRequiredMask))) {
        ESP_LOGE(TAG, "Protection register readback verification failed (CONFIG=0x%02X, MASK=0x%02X)!",
                 cfg_rb.value_or(0), mask_rb.value_or(0));
        return ESP_FAIL;
    }

    // Configure PD_INT input pin (with pull-down) BEFORE launching tasks so gpio_get_level() is valid
    if (const esp_err_t gpio_err = configureIntGpioPin(); gpio_err != ESP_OK) {
        return gpio_err;
    }

    // Clear any pre-boot latched STATUS flags before starting tasks & ISR
    std::array<uint8_t, 1> init_status{ 0 };
    const std::array<uint8_t, 1> status_cmd{ CMD_STATUS };
    if (!_wire.writeRead(AP33772S_ADDRESS, status_cmd, init_status, /*allow_retry=*/false)) {
        ESP_LOGE(TAG, "Failed to clear latched STATUS before task startup!");
        return ESP_FAIL;
    }

    const uint32_t detect_ms = static_cast<uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount() - start_tick));
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, " RotoPD 150W USB-PD 3.1 Controller Ready (0x%02X in %lu ms)", AP33772S_ADDRESS, static_cast<unsigned long>(detect_ms));
    ESP_LOGI(TAG, " Target: %.1fV | Contract Min: %.1fV | Live UVP: %.1fV | Max: %luW",
             static_cast<float>(_config.negotiation.target_voltage_mv) / 1000.0f,
             static_cast<float>(_config.negotiation.min_voltage_mv) / 1000.0f,
             static_cast<float>(ROTOPD_VBUS_UVP_CUTOFF_MV) / 1000.0f,
             static_cast<unsigned long>(_config.negotiation.max_power_w));
    ESP_LOGI(TAG, " Silicon Locked: VOUT=OFF, VSELMIN=%lu mV, UVPTHR=80%%, OVPTHR=+1440mV, OTPTHR=85C, MASK=0x%02X, CONFIG=0x%02X",
             static_cast<unsigned long>(*vselmin_rb), *mask_rb, *cfg_rb);
    ESP_LOGI(TAG, "==================================================");

    xEventGroupClearBits(_exit_event_group, kSafetyExitedBit | kAppExitedBit | kRestoreAbortBit | kStartupReadyBit);
    xEventGroupSetBits(_exit_event_group, kNegotiationIdleBit);
    resetSessionState();
    _running.store(true, std::memory_order_release);

    // 1. Launch Core 1 Application Task first (gated on kStartupReadyBit) so _app_task_handle is valid before Safety Task drains PD_INT
    TaskHandle_t app_h = nullptr;
    const BaseType_t res_app = xTaskCreatePinnedToCore(
        appTaskTrampoline,
        "rotopd_app",
        _config.app_stack_size,
        this,
        _config.app_prio,
        &app_h,
        _config.app_core_id
    );
    if (res_app != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Application Task on Core %d", _config.app_core_id);
        _running.store(false, std::memory_order_release);
        xEventGroupSetBits(_exit_event_group, kSafetyExitedBit | kAppExitedBit | kRestoreAbortBit);
        return ESP_FAIL;
    }
    _app_task_handle.store(app_h, std::memory_order_release);

    // 2. Launch Core 0 Safety Task BEFORE enabling GPIO ISR so handles are valid
    TaskHandle_t safety_h = nullptr;
    const BaseType_t res_safety = xTaskCreatePinnedToCore(
        safetyTaskTrampoline,
        "rotopd_safety",
        _config.safety_stack_size,
        this,
        _config.safety_prio,
        &safety_h,
        _config.safety_core_id
    );
    if (res_safety != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Safety Task on Core %d", _config.safety_core_id);
        xEventGroupSetBits(_exit_event_group, kSafetyExitedBit);
        stopLocked();
        return ESP_FAIL;
    }
    _safety_task_handle.store(safety_h, std::memory_order_release);

    // 3. Register Active-HIGH PD_INT ISR after both tasks exist
    const esp_err_t err = initGpioInterrupt();
    if (err != ESP_OK) {
        stopLocked();
        return err;
    }

    // Wake Core 0 once in case PD_INT asserted while tasks were starting
    if (gpio_get_level(_config.int_gpio) == 1) {
        xTaskNotify(safety_h, std::to_underlying(SafetyEvent::IrqFired), eSetBits);
    }

    // Release Core 1 Application Task now that Core 0 Safety Task and GPIO ISR are fully armed
    xEventGroupSetBits(_exit_event_group, kStartupReadyBit);

    ESP_LOGI(TAG, "RotoPD Controller started successfully on dual cores (Core 0 Safety, Core 1 App).");
    return ESP_OK;
}

void RotoPDController::resetSessionState() noexcept
{
    _shutdown_requested.store(false);
    _power_off_latched.store(false);
    _isolation_pending.store(false);
    _enable_retry_pending.store(false);
    _negotiation_ready.store(false);
    _negotiation_in_progress.store(false);
    _new_pdo_received.store(false);
    _waiting_for_epr_wave2.store(false);
    _avs_active.store(false);
    _pd.clearActiveApdo();
    _negotiator.clearActiveContract();
}

void RotoPDController::stop()
{
    std::lock_guard<std::mutex> lifecycle_lock(_lifecycle_mutex);
    stopLocked();
}

void RotoPDController::stopLocked()
{
    if (!_running.exchange(false)) return;
    _shutdown_requested.store(true);
    xEventGroupSetBits(_exit_event_group, kRestoreAbortBit);

    gpio_isr_handler_remove(_config.int_gpio);

    // Isolate VOUT BEFORE waiting for worker exits so a hung callback cannot block isolation
    constexpr uint32_t kStopIsolationRetries = 3;
    constexpr uint32_t kStopRetryDelayMs     = 20;
    bool isolated = false;
    for (uint32_t retry = 0; retry < kStopIsolationRetries; ++retry) {
        if (setOutput(false)) {
            isolated = true;
            break;
        }
        if (retry + 1 < kStopIsolationRetries) {
            vTaskDelay(pdMS_TO_TICKS(kStopRetryDelayMs));
        }
    }
    if (!isolated) {
        ESP_LOGE(TAG, "Failed to isolate VOUT during stop() after %lu attempts; latching fault state.",
                 static_cast<unsigned long>(kStopIsolationRetries));
        _fault_active.store(true);
    }

    if (TaskHandle_t h = _safety_task_handle.load(std::memory_order_acquire); h != nullptr) {
        xTaskNotify(h, std::to_underlying(SafetyEvent::Shutdown), eSetBits);
    }
    if (TaskHandle_t h = _app_task_handle.load(std::memory_order_acquire); h != nullptr) {
        xTaskNotify(h, std::to_underlying(RotoEvent::Shutdown), eSetBits);
    }

    // Confirm BOTH worker exit bits before clearing handles or finishing teardown
    constexpr uint32_t kShutdownWaitTimeoutMs = 500;
    constexpr EventBits_t kBothExitedBits = kSafetyExitedBit | kAppExitedBit;
    while ((xEventGroupWaitBits(
                _exit_event_group,
                kBothExitedBits,
                pdFALSE,
                pdTRUE,
                pdMS_TO_TICKS(kShutdownWaitTimeoutMs)) & kBothExitedBits) != kBothExitedBits) {
        ESP_LOGW(TAG, "Waiting for worker tasks to finish before completing teardown...");
    }

    _safety_task_handle.store(nullptr, std::memory_order_release);
    _app_task_handle.store(nullptr, std::memory_order_release);

    if (isolated) {
        ESP_LOGI(TAG, "RotoPD Controller stopped safely.");
    }
}

bool RotoPDController::isolateOutput()
{
    std::lock_guard<std::mutex> lock(_output_state_mutex);
    if (_pd.setOutput(0)) {
        _output_enabled.store(false);
        _isolation_pending.store(false);
        return true;
    }
    _isolation_pending.store(true);
    return false;
}

void RotoPDController::latchFaultAndIsolate()
{
    // Publish fault atomically BEFORE acquiring _output_state_mutex so readers observe it immediately
    _fault_active.store(true);
    _avs_active.store(false);
    _enable_retry_pending.store(false);
    xEventGroupSetBits(_exit_event_group, kRestoreAbortBit);
    {
        std::lock_guard<std::mutex> lock(_output_state_mutex);
        _pd.clearActiveApdo();
        if (_pd.setOutput(0)) {
            _output_enabled.store(false);
            _isolation_pending.store(false);
        } else {
            _isolation_pending.store(true);
            ESP_LOGE(TAG, "CRITICAL: Failed to isolate VOUT over I2C during fault! Keeping isolation pending for retry.");
        }
    }
    if (TaskHandle_t h = _app_task_handle.load(std::memory_order_acquire); h != nullptr) {
        xTaskNotify(h, std::to_underlying(RotoEvent::Fault), eSetBits);
    }
}

void RotoPDController::setNegotiationInProgress(const bool active) noexcept
{
    std::lock_guard<std::mutex> lock(_output_state_mutex);
    _negotiation_in_progress.store(active, std::memory_order_release);
    if (active) {
        xEventGroupClearBits(_exit_event_group, kNegotiationIdleBit);
    } else {
        xEventGroupSetBits(_exit_event_group, kNegotiationIdleBit);
    }
}

bool RotoPDController::latchPowerOff()
{
    {
        std::lock_guard<std::mutex> lock(_output_state_mutex);
        _power_off_latched.store(true);
        _enable_retry_pending.store(false);
    }
    const bool ok = isolateOutput();
    if (ok) {
        ESP_LOGI(TAG, "Host power-off latched: VOUT isolated and re-enable blocked.");
    } else {
        ESP_LOGE(TAG, "Host power-off latched, but I2C OFF failed; isolation remains pending for retry.");
    }
    return ok;
}

bool RotoPDController::restorePower()
{
    // Event-driven bounded wait for any in-flight NEWPDO negotiation to settle (0 ms wakeup on completion or abort)
    constexpr uint32_t kRestoreNegoWaitMs = 1'500;
    if (_negotiation_in_progress.load(std::memory_order_acquire)) {
        const EventBits_t bits = xEventGroupWaitBits(
            _exit_event_group,
            kNegotiationIdleBit | kRestoreAbortBit,
            pdFALSE,
            pdFALSE,
            pdMS_TO_TICKS(kRestoreNegoWaitMs)
        );
        if ((bits & kRestoreAbortBit) != 0) {
            ESP_LOGE(TAG, "Refusing to restore VOUT: fault, shutdown, or stopped state active!");
            return false;
        }
        if ((bits & kNegotiationIdleBit) == 0) {
            ESP_LOGE(TAG, "Refusing to restore VOUT: timed out waiting for active negotiation to settle!");
            return false;
        }
    }

    {
        std::lock_guard<std::mutex> lock(_output_state_mutex);
        if (_fault_active.load() || !_running.load() || _shutdown_requested.load() ||
            _negotiation_in_progress.load(std::memory_order_acquire)) {
            ESP_LOGE(TAG, "Refusing to restore VOUT: fault, shutdown, stopped, or active negotiation!");
            return false;
        }
        _power_off_latched.store(false);
    }

    if (!setOutput(true)) {
        const bool relatched = latchPowerOff();
        ESP_LOGE(TAG, "Failed to restore VOUT after PWR_CYCLE; re-latch %s.",
                 relatched ? "succeeded" : "failed (I2C OFF pending retry)");
        return false;
    }

    ESP_LOGI(TAG, "Power restored after PWR_CYCLE hold-off.");
    return true;
}

bool RotoPDController::setOutput(const bool enable)
{
    if (enable) {
        if (isEnergizationBlocked(/*include_isolation_pending=*/false) ||
            _negotiation_in_progress.load(std::memory_order_acquire)) {
            ESP_LOGE(TAG, "Refusing to enable VOUT: fault, power-off latch, shutdown, stopped, or active negotiation!");
            return false;
        }

        const auto v_req_opt = _pd.tryReadVREQ();
        if (!v_req_opt.has_value()) {
            ESP_LOGE(TAG, "Refusing to enable VOUT: Failed to read VREQ over I2C.");
            return false;
        }
        const uint32_t v_req = *v_req_opt;

        // HARD CONTRACT FLOOR: Negotiated contract VREQ must NEVER be < 9.0V or > 24.0V
        if (v_req < ROTOPD_MIN_VOLTAGE_MV || v_req > ROTOPD_MAX_VOLTAGE_MV) {
            ESP_LOGE(TAG, "Refusing to enable VOUT: Negotiated VREQ (%lu mV) outside [%lu mV, %lu mV]!",
                     static_cast<unsigned long>(v_req),
                     static_cast<unsigned long>(ROTOPD_MIN_VOLTAGE_MV),
                     static_cast<unsigned long>(ROTOPD_MAX_VOLTAGE_MV));
            return false;
        }

        ESP_LOGI(TAG, "Enabling VOUT switch (negotiated VREQ = %lu mV within [%lu mV, %lu mV])...",
                 static_cast<unsigned long>(v_req),
                 static_cast<unsigned long>(ROTOPD_MIN_VOLTAGE_MV),
                 static_cast<unsigned long>(ROTOPD_MAX_VOLTAGE_MV));
        // Serialize the final fault/shutdown/negotiation check and ON write under _output_state_mutex
        {
            std::lock_guard<std::mutex> lock(_output_state_mutex);
            if (isEnergizationBlocked(/*include_isolation_pending=*/true) ||
                _negotiation_in_progress.load(std::memory_order_acquire)) {
                ESP_LOGE(TAG, "Aborting VOUT enable: fault, power-off latch, shutdown, or negotiation active before ON write!");
                return false;
            }
            if (!_pd.setOutput(1)) {
                ESP_LOGE(TAG, "Driver refused to enable VOUT switch.");
                return false;
            }
        }

        // Verify live output voltage immediately first (0 ms mandatory sleep), polling only if still ramping
        constexpr uint32_t kMaxEnablePollAttempts = 20;
        constexpr uint32_t kEnablePollIntervalMs  = 10; // 1 tick at 100 Hz
        uint32_t v_after = 0;
        bool verified = false;
        bool aborted_by_control = false;
        for (uint32_t attempt = 0; attempt <= kMaxEnablePollAttempts; ++attempt) {
            if (_fault_active.load()) {
                break;
            }
            if (_power_off_latched.load() || !_running.load() || _shutdown_requested.load() ||
                _negotiation_in_progress.load(std::memory_order_acquire)) {
                aborted_by_control = true;
                break;
            }
            if (const auto v_opt = _pd.tryReadVoltage(); v_opt.has_value()) {
                v_after = *v_opt;
                if (v_after >= ROTOPD_VBUS_UVP_CUTOFF_MV && v_after <= ROTOPD_VBUS_OVP_CUTOFF_MV) {
                    verified = true;
                    break;
                }
                if (v_after > ROTOPD_VBUS_OVP_CUTOFF_MV) {
                    break;
                }
            }
            if (attempt < kMaxEnablePollAttempts) {
                vTaskDelay(pdMS_TO_TICKS(kEnablePollIntervalMs));
            }
        }

        if (aborted_by_control && !_fault_active.load()) {
            ESP_LOGI(TAG, "Aborting VOUT enable: host power-off or shutdown requested during ramp verification.");
            (void)isolateOutput();
            return false;
        }

        if (!verified) {
            ESP_LOGE(TAG, "POST-ENABLE TRIP: VOUT (%lu mV) outside safe window [%lu mV, %lu mV]! Forcing VOUT OFF.",
                     static_cast<unsigned long>(v_after),
                     static_cast<unsigned long>(ROTOPD_VBUS_UVP_CUTOFF_MV),
                     static_cast<unsigned long>(ROTOPD_VBUS_OVP_CUTOFF_MV));
            latchFaultAndIsolate();
            return false;
        }

        // Serialize enable completion with fault isolation so a fault always wins
        bool enabled = false;
        {
            std::lock_guard<std::mutex> lock(_output_state_mutex);
            if (isEnergizationBlocked(/*include_isolation_pending=*/true)) {
                if (_pd.setOutput(0)) {
                    _output_enabled.store(false);
                    _isolation_pending.store(false);
                } else {
                    _isolation_pending.store(true);
                }
            } else {
                _output_enabled.store(true);
                enabled = true;
            }
        }
        if (!enabled) {
            ESP_LOGE(TAG, "Aborting VOUT enable: fault latched during post-enable verification!");
            return false;
        }

        _enable_retry_pending.store(false);
        notifySafetyScheduleChanged();
        ESP_LOGI(TAG, ">>> VOUT IS NOW ENERGIZED (%lu mV)! <<<", static_cast<unsigned long>(v_after));
        return true;
    } else {
        _enable_retry_pending.store(false);
        const bool ok = isolateOutput();
        if (ok) {
            ESP_LOGI(TAG, "VOUT power switch turned OFF (isolated).");
        } else {
            ESP_LOGE(TAG, "Failed to command VOUT OFF over I2C (bus unavailable); isolation remains pending!");
        }
        return ok;
    }
}

RotoPDTelemetry RotoPDController::getTelemetry() const noexcept
{
    RotoPDTelemetry t;
    {
        std::lock_guard<std::mutex> lock(_telemetry_mutex);
        t.voltage_mv = _vbus_mv;
        t.current_ma = _current_ma;
        t.temperature_c = _temperature_c;
    }
    t.power_w = (static_cast<float>(t.voltage_mv) * static_cast<float>(t.current_ma)) / 1'000'000.0f;
    t.output_enabled = _output_enabled.load();
    t.fault_active = _fault_active.load();
    t.power_off_latched = _power_off_latched.load();
    t.avs_active = _avs_active.load();
    t.pps_active = _pd.isPPSActive();
    t.negotiation_ready = _negotiation_ready.load();
    return t;
}

bool RotoPDController::hasEprPdo() const noexcept
{
    constexpr int kFirstEprPdoIndex = 8;
    for (int i = kFirstEprPdoIndex; i <= static_cast<int>(AP33772S::kMaxPdoEntries); ++i) {
        if (const auto entry = _pd.getPDOEntry(i); entry.has_value() && entry->is_epr) {
            return true;
        }
    }
    return false;
}

bool RotoPDController::waitForEprWave2IfNeeded()
{
    constexpr uint32_t kSprMaxFixedVoltageMv = 20'000;
    constexpr uint32_t kCapsReadAttempts     = 2;

    const auto aborted = [&]() noexcept {
        return _fault_active.load() || _shutdown_requested.load();
    };

    if (aborted()) {
        return false;
    }
    const uint32_t effective_ceiling_mv = std::min({
        _config.negotiation.target_voltage_mv,
        _config.negotiation.max_voltage_mv,
        PowerNegotiator::kAbsoluteMaxVoltageMv,
    });
    if (_config.epr_wave2_wait_ms == 0 ||
        effective_ceiling_mv <= kSprMaxFixedVoltageMv ||
        hasEprPdo()) {
        return true;
    }

    const TickType_t start_tick     = xTaskGetTickCount();
    const TickType_t deadline_ticks = pdMS_TO_TICKS(_config.epr_wave2_wait_ms);

    const auto read_caps = [&]() {
        for (uint32_t attempt = 0; attempt < kCapsReadAttempts; ++attempt) {
            if (_pd.readSourceCapabilities()) {
                return true;
            }
        }
        return false;
    };

    const auto elapsed_ms = [&]() noexcept {
        return static_cast<uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount() - start_tick));
    };

    enum class EprRefreshResult : uint8_t {
        Aborted,
        ReadFailed,
        NoEpr,
        EprFound,
    };

    // Refresh capabilities with bounded retry and report explicit status (no out-parameters)
    const auto refresh_and_check_epr = [&](const char *source_label) -> EprRefreshResult {
        const bool ok = read_caps();
        if (aborted()) {
            return EprRefreshResult::Aborted;
        }
        if (!ok) {
            return EprRefreshResult::ReadFailed;
        }
        if (hasEprPdo()) {
            ESP_LOGI(TAG, "Wave 2 EPR capabilities %s in %lu ms (%d PDOs total).",
                     source_label, static_cast<unsigned long>(elapsed_ms()), _pd.getNumPDO());
            return EprRefreshResult::EprFound;
        }
        return EprRefreshResult::NoEpr;
    };

    struct WaitFlagGuard {
        std::atomic<bool> &flag;
        explicit WaitFlagGuard(std::atomic<bool> &f) noexcept : flag(f) { flag.store(true); }
        ~WaitFlagGuard() noexcept { flag.store(false); }
    } wait_guard(_waiting_for_epr_wave2);

    ESP_LOGI(TAG, "Only SPR PDOs detected (%d PDOs); waiting up to %lu ms for Wave 2 EPR NEWPDO...",
             _pd.getNumPDO(), static_cast<unsigned long>(_config.epr_wave2_wait_ms));

    while (true) {
        if (esp_task_wdt_status(nullptr) == ESP_OK) {
            (void)esp_task_wdt_reset();
        }
        if (aborted()) {
            return false;
        }

        const TickType_t elapsed_ticks = xTaskGetTickCount() - start_tick;
        if (elapsed_ticks >= deadline_ticks) {
            break;
        }
        const TickType_t remaining_ticks = deadline_ticks - elapsed_ticks;

        const auto notified = waitAbortableEvents(std::to_underlying(RotoEvent::NewPdo), remaining_ticks);
        if (!notified.has_value()) {
            return false;
        }
        if (*notified == 0) {
            break;
        }

        if (hasFlag(*notified, RotoEvent::NewPdo)) {
            const EprRefreshResult r = refresh_and_check_epr("received via NEWPDO");
            if (r == EprRefreshResult::EprFound) {
                return true;
            }
            if (r == EprRefreshResult::Aborted) {
                return false;
            }
        }
    }

    // Final register check in case SRC_EPR_PDOx populated while NEWPDO was cleared during begin()
    const EprRefreshResult final_res = refresh_and_check_epr("confirmed at end of wait");
    if (final_res == EprRefreshResult::EprFound) {
        return true;
    }
    if (final_res == EprRefreshResult::Aborted) {
        return false;
    }
    if (final_res == EprRefreshResult::ReadFailed) {
        ESP_LOGE(TAG, "Failed to read source capabilities after Wave 2 wait (%lu ms); refusing SPR fallback.",
                 static_cast<unsigned long>(elapsed_ms()));
        return false;
    }
    if (_pd.getNumPDO() == 0) {
        ESP_LOGW(TAG, "Source capabilities withdrawn during Wave 2 wait (%lu ms); refusing SPR fallback.",
                 static_cast<unsigned long>(elapsed_ms()));
        return false;
    }

    const uint8_t opmode_val = _pd.tryReadOpMode().value_or(0);
    const uint8_t pdcfg_val  = _pd.tryReadPdConfig().value_or(0);
    if (aborted()) {
        return false;
    }
    ESP_LOGI(TAG, "No EPR PDOs received within %lu ms (OPMODE=0x%02X, PDCONFIG=0x%02X); proceeding with SPR capabilities (%d PDOs).",
             static_cast<unsigned long>(elapsed_ms()),
             opmode_val,
             pdcfg_val,
             _pd.getNumPDO());
    return true;
}

std::optional<uint32_t> RotoPDController::waitAbortableEvents(
    const uint32_t clear_on_exit_mask,
    const TickType_t timeout_ticks) const noexcept
{
    constexpr uint32_t kAbortMask =
        std::to_underlying(RotoEvent::Fault) | std::to_underlying(RotoEvent::Shutdown);
    constexpr uint32_t kStaleBits = std::to_underlying(RotoEvent::Ready);

    uint32_t notified_bits = 0;
    const BaseType_t res = xTaskNotifyWait(
        kStaleBits,
        clear_on_exit_mask | kStaleBits,
        &notified_bits,
        timeout_ticks
    );

    // xTaskNotifyWait consumes the task's pending state even for uncleared bits; re-post Fault/Shutdown
    if ((notified_bits & kAbortMask) != 0) {
        xTaskNotify(xTaskGetCurrentTaskHandle(), notified_bits & kAbortMask, eSetBits);
        return std::nullopt;
    }
    if (_fault_active.load() || _shutdown_requested.load()) {
        return std::nullopt;
    }
    if (res != pdTRUE) {
        return 0u;
    }
    return notified_bits;
}

bool RotoPDController::waitForSourceCapabilities(const uint32_t timeout_ms)
{
    if (_fault_active.load() || _shutdown_requested.load()) {
        return false;
    }

    // 0. Fast-fail on non-PD legacy 5V sources via CMD_OPMODE (0 ms delay)
    if (const auto opmode = _pd.tryReadOpMode(); opmode.has_value()) {
        const bool is_legacy = (*opmode & std::to_underlying(Ap33772OpMode::LgcyMod)) != 0;
        const bool is_pd     = (*opmode & std::to_underlying(Ap33772OpMode::PdMod)) != 0;
        if (is_legacy && !is_pd) {
            ESP_LOGW(TAG, "Legacy non-PD 5V source detected (OPMODE=0x%02X). Skipping wait; will react if PD NEWPDO arrives.",
                     *opmode);
            return false;
        }
    }

    const auto try_confirm_caps = [&](const char *label) {
        if (_pd.readSourceCapabilities() && _pd.getNumPDO() > 0) {
            _new_pdo_received.store(true);
            ESP_LOGI(TAG, "Source capabilities %s (%d PDOs detected).", label, _pd.getNumPDO());
            return true;
        }
        return false;
    };

    // 1. Fast path: check if source capabilities are already loaded in AP33772S registers
    bool caps_found = try_confirm_caps("already present");

    // 2. Event-driven wait for NEWPDO hardware interrupt from Core 0 safety task
    if (!caps_found) {
        ESP_LOGI(TAG, "Waiting for Source Capabilities via NEWPDO hardware interrupt (timeout %lu ms)...",
                 static_cast<unsigned long>(timeout_ms));
        const TickType_t start_tick     = xTaskGetTickCount();
        const TickType_t deadline_ticks = pdMS_TO_TICKS(timeout_ms);

        while (!caps_found) {
            if (_fault_active.load() || _shutdown_requested.load()) {
                return false;
            }
            const TickType_t elapsed_ticks = xTaskGetTickCount() - start_tick;
            if (elapsed_ticks >= deadline_ticks) {
                break;
            }
            const TickType_t remaining_ticks = deadline_ticks - elapsed_ticks;

            const auto notified = waitAbortableEvents(std::to_underlying(RotoEvent::NewPdo), remaining_ticks);
            if (!notified.has_value()) {
                return false;
            }
            if (*notified == 0) {
                break;
            }
            if (hasFlag(*notified, RotoEvent::NewPdo)) {
                caps_found = try_confirm_caps("received via NEWPDO interrupt");
            }
        }
    }

    // 3. Final register check in case interrupt fired during setup window
    if (!caps_found && !_fault_active.load() && !_shutdown_requested.load()) {
        caps_found = try_confirm_caps("confirmed after wait");
    }

    if (!caps_found) {
        ESP_LOGE(TAG, "Timed out waiting for Source Capabilities from charger!");
        return false;
    }

    return waitForEprWave2IfNeeded();
}

bool RotoPDController::serviceStatusRegister()
{
    std::array<uint8_t, 1> status_buf{ 0 };
    const std::array<uint8_t, 1> status_cmd{ CMD_STATUS };
    // Clear-on-read register: do not blindly retry on timeout
    if (!_wire.writeRead(AP33772S_ADDRESS, status_cmd, status_buf, /*allow_retry=*/false)) {
        return false;
    }
    const uint8_t status = status_buf[0];

    ESP_LOGD(TAG, "PD_INT serviced (INT GPIO%d=%d): STATUS = 0x%02X",
             _config.int_gpio, gpio_get_level(_config.int_gpio), status);

    // 1. Hardware Protection Flags (OCP, OVP, OTP always fatal; UVP fatal when VOUT is ON)
    constexpr uint32_t kHardFaultMask = std::to_underlying(Ap33772Mask::Ocp | Ap33772Mask::Ovp | Ap33772Mask::Otp);
    const bool hard_fault = (status & kHardFaultMask) != 0;
    const bool uvp_fault  = hasFlag(status, Ap33772Mask::Uvp) && _output_enabled.load();
    if (hard_fault || uvp_fault) {
        if (hasFlag(status, Ap33772Mask::Ocp)) ESP_LOGE(TAG, "HARDWARE FAULT: Over-Current Protection (OCP) tripped! VOUT turned OFF.");
        if (hasFlag(status, Ap33772Mask::Ovp)) ESP_LOGE(TAG, "HARDWARE FAULT: Over-Voltage Protection (OVP) tripped! VOUT turned OFF.");
        if (hasFlag(status, Ap33772Mask::Otp)) ESP_LOGE(TAG, "HARDWARE FAULT: Over-Temperature Protection (OTP) tripped! VOUT turned OFF.");
        if (uvp_fault)                         ESP_LOGE(TAG, "HARDWARE FAULT: Under-Voltage Protection (UVP) tripped while VOUT ON! VOUT turned OFF.");
        latchFaultAndIsolate();
    } else if (hasFlag(status, Ap33772Mask::Uvp)) {
        ESP_LOGW(TAG, "WARNING: Under-Voltage Protection (UVP) observed while VOUT is OFF.");
    }

    // 2. Negotiation Ready Flag: forward to App Task ONLY during active negotiation
    if (hasFlag(status, Ap33772Mask::Ready)) {
        ESP_LOGD(TAG, "STATUS: Contract negotiation ready and voltage stable.");
        _negotiation_ready.store(true);
        if (_negotiation_in_progress.load()) {
            if (TaskHandle_t h = _app_task_handle.load(std::memory_order_acquire); h != nullptr) {
                xTaskNotify(h, std::to_underlying(RotoEvent::Ready), eSetBits);
            }
        }
    }

    // 3. New PDO Flag (Charger Attached / EPR Mode Entered / Re-advertised)
    if (hasFlag(status, Ap33772Mask::NewPdo)) {
        ESP_LOGI(TAG, "STATUS: New Source Capabilities (PDOs) received from charger.");
        _new_pdo_received.store(true);
        if (TaskHandle_t h = _app_task_handle.load(std::memory_order_acquire); h != nullptr) {
            xTaskNotify(h, std::to_underlying(RotoEvent::NewPdo), eSetBits);
        }
    }

    return true;
}

void RotoPDController::safetyTaskLoop()
{
    ESP_LOGI(TAG, "Safety Task active on Core %d (Priority %u)",
             xPortGetCoreID(), static_cast<unsigned>(uxTaskPriorityGet(nullptr)));

    constexpr uint32_t kMaxConsecutiveIrqDrains      = 8;
    constexpr uint32_t kMaxConsecutiveKeepaliveFails = 3;
    constexpr uint32_t kPpsKeepaliveMs               = 3'000;
    constexpr uint32_t kI2cFailureBackoffMs          = 100;
    TickType_t last_keepalive_tick = xTaskGetTickCount();
    uint32_t consecutive_keepalive_fails = 0;
    bool keepalive_armed = false;

    enum class KeepAliveMode : uint8_t { None, Avs, Pps };
    const auto evalKeepAliveMode = [&]() noexcept -> KeepAliveMode {
        if (_fault_active.load() || _negotiation_in_progress.load(std::memory_order_acquire)) {
            return KeepAliveMode::None;
        }
        if (_avs_active.load()) {
            return KeepAliveMode::Avs;
        }
        if (_pd.isPPSActive()) {
            return KeepAliveMode::Pps;
        }
        return KeepAliveMode::None;
    };

    while (_running.load(std::memory_order_acquire)) {
        // 1. Drain active-HIGH PD_INT BEFORE sleeping so no pre-boot edge stays latched
        bool i2c_ok = true;
        for (uint32_t drain = 0; drain < kMaxConsecutiveIrqDrains && gpio_get_level(_config.int_gpio) == 1; ++drain) {
            if (!serviceStatusRegister()) {
                i2c_ok = false;
                break;
            }
        }
        if (!i2c_ok) {
            vTaskDelay(pdMS_TO_TICKS(kI2cFailureBackoffMs));
            continue;
        }

        // Do not sleep on edge-triggered ISR while PD_INT remains latched HIGH, and yield with backoff
        // to feed IDLE0 WDT without starving AVS/PPS keep-alive refreshes.
        if (gpio_get_level(_config.int_gpio) == 1) {
            ESP_LOGW(TAG, "PD_INT remains HIGH after %lu drains; backing off %lu ms to avoid IDLE0 starvation.",
                     static_cast<unsigned long>(kMaxConsecutiveIrqDrains),
                     static_cast<unsigned long>(kI2cFailureBackoffMs));
            vTaskDelay(pdMS_TO_TICKS(kI2cFailureBackoffMs));
            if (!_running.load(std::memory_order_acquire)) {
                break;
            }
        } else {
            // 2. Compute exact sleep duration; reset timer and failure counter cleanly on inactive -> active edge
            const KeepAliveMode mode_before = evalKeepAliveMode();
            const bool active_now = (mode_before != KeepAliveMode::None);
            if (!active_now) {
                consecutive_keepalive_fails = 0;
            } else if (!keepalive_armed) {
                last_keepalive_tick = xTaskGetTickCount();
                consecutive_keepalive_fails = 0;
            }
            keepalive_armed = active_now;

            TickType_t wait_ticks = portMAX_DELAY;
            if (keepalive_armed) {
                const TickType_t interval = pdMS_TO_TICKS(
                    (mode_before == KeepAliveMode::Avs) ? _config.keepalive_ms : kPpsKeepaliveMs);
                const TickType_t elapsed  = xTaskGetTickCount() - last_keepalive_tick;
                wait_ticks = (elapsed >= interval) ? 0 : (interval - elapsed);
            }

            uint32_t events = 0;
            (void)xTaskNotifyWait(0, UINT32_MAX, &events, wait_ticks);
            if (!_running.load(std::memory_order_acquire) || hasFlag(events, SafetyEvent::Shutdown)) {
                break;
            }

            // 3. Service any hardware interrupt immediately
            if (hasFlag(events, SafetyEvent::IrqFired) || gpio_get_level(_config.int_gpio) == 1) {
                if (!serviceStatusRegister()) {
                    vTaskDelay(pdMS_TO_TICKS(kI2cFailureBackoffMs));
                    continue;
                }
            }
        }

        // 4. Arm keep-alive timer cleanly without firing early on ScheduleChanged
        const KeepAliveMode mode_after = evalKeepAliveMode();
        if (mode_after == KeepAliveMode::None) {
            keepalive_armed = false;
            consecutive_keepalive_fails = 0;
            continue;
        }
        if (!keepalive_armed) {
            last_keepalive_tick = xTaskGetTickCount();
            consecutive_keepalive_fails = 0;
            keepalive_armed = true;
            continue;
        }

        // 5. Transmit keep-alive once the interval elapses
        const bool avs_after = (mode_after == KeepAliveMode::Avs);
        const TickType_t now = xTaskGetTickCount();
        const TickType_t interval = pdMS_TO_TICKS(avs_after ? _config.keepalive_ms : kPpsKeepaliveMs);
        if ((now - last_keepalive_tick) >= interval) {
            last_keepalive_tick = now;
            if (_fault_active.load() || _negotiation_in_progress.load(std::memory_order_acquire)) {
                keepalive_armed = false;
                consecutive_keepalive_fails = 0;
                continue;
            }
            const bool refreshed = avs_after ? _pd.refreshAVS() : _pd.refreshPPS();
            if (refreshed) {
                consecutive_keepalive_fails = 0;
            } else {
                const bool still_active =
                    !_fault_active.load() &&
                    !_negotiation_in_progress.load(std::memory_order_acquire) &&
                    (avs_after ? _avs_active.load() : _pd.isPPSActive());
                if (!still_active) {
                    // Keep-alive was intentionally disarmed mid-flight by Core 1 (e.g. NEWPDO transition)
                    consecutive_keepalive_fails = 0;
                    keepalive_armed = false;
                } else {
                    ++consecutive_keepalive_fails;
                    // Allow 1 retry (2 * 350 ms = 700 ms < 750-1000 ms tSourceEPRKeepAlive) before isolating AVS
                    constexpr uint32_t kMaxConsecutiveAvsFails = 2;
                    const uint32_t max_fails = avs_after ? kMaxConsecutiveAvsFails : kMaxConsecutiveKeepaliveFails;
                    ESP_LOGE(TAG, "Keep-alive refresh failed (%lu/%lu)!",
                             static_cast<unsigned long>(consecutive_keepalive_fails),
                             static_cast<unsigned long>(max_fails));
                    if (consecutive_keepalive_fails >= max_fails) {
                        _pd.clearActiveApdo();
                        _avs_active.store(false);
                        latchFaultAndIsolate();
                    }
                }
            }
        }
    }

    xEventGroupSetBits(_exit_event_group, kSafetyExitedBit);
    vTaskDelete(nullptr);
}

bool RotoPDController::tryEnableWithRetry()
{
    if (!setOutput(true) && !isEnergizationBlocked() && _negotiator.getActiveContract().valid) {
        _enable_retry_pending.store(true);
        return true;
    }
    return false;
}

void RotoPDController::appTaskLoop()
{
    // Wait until Core 0 Safety Task and PD_INT GPIO ISR are fully armed (or begin() rolls back)
    const EventBits_t start_bits = xEventGroupWaitBits(
        _exit_event_group,
        kStartupReadyBit | kRestoreAbortBit,
        pdFALSE,
        pdFALSE,
        portMAX_DELAY
    );
    if ((start_bits & kRestoreAbortBit) != 0 || !_running.load(std::memory_order_acquire)) {
        xEventGroupSetBits(_exit_event_group, kAppExitedBit);
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "Application Task active on Core %d (Priority %u)",
             xPortGetCoreID(), static_cast<unsigned>(uxTaskPriorityGet(nullptr)));

    (void)esp_task_wdt_add(nullptr);

    // Phase 1: Wait for USB-PD Source Capabilities (event-driven via NEWPDO interrupt)
    ESP_LOGI(TAG, "=== Phase 1: Detecting USB-PD Source Capabilities ===");
    constexpr uint32_t kSourceCapabilitiesWaitTimeoutMs = 1'500;
    const bool caps_ready = waitForSourceCapabilities(kSourceCapabilitiesWaitTimeoutMs);
    if (!caps_ready) {
        ESP_LOGW(TAG, "Initial USB-PD Source Capabilities unavailable; monitoring reactively for NEWPDO.");
    }
    (void)esp_task_wdt_reset();

    // Phase 2: Voltage Negotiation (Target 24V, Min 9V)
    bool negotiated = false;
    if (caps_ready && _pd.getNumPDO() > 0 && !_fault_active.load() && !_shutdown_requested.load()) {
        setNegotiationInProgress(true);
        negotiated = _negotiator.negotiate(
            _avs_active,
            _negotiation_ready,
            _fault_active,
            !_output_enabled.load(),
            true,
            &_shutdown_requested);
        setNegotiationInProgress(false);
        notifySafetyScheduleChanged();
    }

    uint32_t enable_retry_count       = 0;
    if (negotiated && !isEnergizationBlocked()) {
        if (tryEnableWithRetry()) {
            enable_retry_count = 0;
            ESP_LOGW(TAG, "Initial VOUT enable failed transiently; scheduling bounded retry.");
        }
    } else {
        ESP_LOGW(TAG, "Negotiation incomplete, fault active, or power-off latched. VOUT remains OFF.");
    }

    // Telemetry & reactive NEWPDO loop
    constexpr uint32_t kMaxConsecutiveI2cFailures = 3;
    constexpr uint32_t kMaxEnableRetries         = 3;
    constexpr uint32_t kMaxBootNegoRetries       = 3;
    constexpr uint32_t kAppWaitMask =
        std::to_underlying(RotoEvent::NewPdo) |
        std::to_underlying(RotoEvent::Fault) |
        std::to_underlying(RotoEvent::Shutdown) |
        std::to_underlying(RotoEvent::Ready); // Consume any latched Ready to prevent busy-spin
    uint32_t consecutive_i2c_failures = 0;
    uint32_t boot_nego_retries        = 0;
    uint32_t boot_nego_cooldown       = 1; // telemetry cycles until next retry (1, 2, 4)
    uint32_t boot_nego_backoff        = 1;

    while (_running.load(std::memory_order_acquire)) {
        (void)esp_task_wdt_reset();

        uint32_t events = 0;
        const BaseType_t woken = xTaskNotifyWait(
            0,
            kAppWaitMask,
            &events,
            pdMS_TO_TICKS(_config.telemetry_ms)
        );

        if (!_running.load(std::memory_order_acquire) || hasFlag(events, RotoEvent::Shutdown)) {
            break;
        }

        // Retry any pending VOUT isolation even when _fault_active is false (e.g. manual setOutput(false) NACK)
        if (_isolation_pending.load()) {
            if (isolateOutput()) {
                ESP_LOGI(TAG, "Deferred VOUT isolation succeeded.");
            } else {
                ESP_LOGE(TAG, "VOUT isolation still pending (I2C OFF command failed); will retry.");
                if (_fault_active.load()) {
                    invokeTelemetryCallback();
                }
                continue;
            }
        }

        if (hasFlag(events, RotoEvent::Fault) || _fault_active.load()) {
            ESP_LOGE(TAG, "[FAULT STATE] System in safe shutdown. Output is isolated.");
            invokeTelemetryCallback();
            continue;
        }

        // Reactive NEWPDO handling (EPR Wave 2, multi-port reallocation, or slow powerbanks)
        if (woken == pdTRUE && hasFlag(events, RotoEvent::NewPdo)) {
            const bool caps_ok = _pd.readSourceCapabilities() || _pd.readSourceCapabilities();
            if (!caps_ok) {
                ESP_LOGE(TAG, "NEWPDO source capabilities read failed after retry; isolating VOUT.");
                latchFaultAndIsolate();
                continue;
            }
            {
                const auto best = _negotiator.selectBestCandidate();
                if (!best.has_value()) {
                    ESP_LOGE(TAG, "Re-advertised capabilities no longer support >= 9.0V! Isolating VOUT.");
                    if (!setOutput(false)) {
                        latchFaultAndIsolate();
                    }
                    _avs_active.store(false);
                    _pd.clearActiveApdo();
                    _negotiator.clearActiveContract();
                    notifySafetyScheduleChanged();
                    invokeTelemetryCallback();
                    continue;
                }

                // Also re-negotiate if silicon VREQ drifted (e.g. reset to 5 V on Soft Reset with identical PDO table)
                const auto live_vreq = _pd.tryReadVREQ();
                const bool vreq_mismatch =
                    !live_vreq.has_value() ||
                    (*live_vreq + PowerNegotiator::kVreqToleranceMv < best->target_voltage_mv) ||
                    (*live_vreq > best->target_voltage_mv + PowerNegotiator::kVreqToleranceMv);

                if (_negotiator.shouldRenegotiate(*best) || vreq_mismatch) {
                    ESP_LOGI(TAG, "NEWPDO triggered seamless contract update -> %.1fV @ %lu mA (PDO #%d)",
                             static_cast<float>(best->target_voltage_mv) / 1000.0f,
                             static_cast<unsigned long>(best->target_current_ma),
                             best->entry.index);
                    // Keep VOUT ON during valid in-envelope [9V, 24V] transitions per policy
                    setNegotiationInProgress(true);
                    const bool ok = _negotiator.negotiate(
                        _avs_active,
                        _negotiation_ready,
                        _fault_active,
                        !_output_enabled.load(),
                        true,
                        &_shutdown_requested
                    );
                    setNegotiationInProgress(false);
                    notifySafetyScheduleChanged();

                    if (ok && !isEnergizationBlocked()) {
                        boot_nego_retries = 0;
                        boot_nego_backoff = 1;
                        boot_nego_cooldown = 1;
                        if (!_output_enabled.load()) {
                            if (tryEnableWithRetry()) {
                                enable_retry_count = 0;
                            }
                        }
                    } else if (_output_enabled.load()) {
                        ESP_LOGE(TAG, "Runtime re-negotiation failed! Isolating VOUT for safety.");
                        if (!setOutput(false)) {
                            latchFaultAndIsolate();
                        }
                        invokeTelemetryCallback();
                    }
                }
            }
            continue;
        }

        // Bounded backoff retry if initial negotiation failed transiently on a static wall charger
        if (_pd.getNumPDO() > 0 && _negotiator.selectBestCandidate().has_value() &&
            !_negotiator.getActiveContract().valid &&
            !_output_enabled.load() && !isEnergizationBlocked() && boot_nego_retries < kMaxBootNegoRetries) {
            if (--boot_nego_cooldown == 0) {
                ++boot_nego_retries;
                ESP_LOGI(TAG, "Retrying initial USB-PD negotiation (attempt %lu/%lu)...",
                         static_cast<unsigned long>(boot_nego_retries),
                         static_cast<unsigned long>(kMaxBootNegoRetries));
                setNegotiationInProgress(true);
                const bool ok = _negotiator.negotiate(
                    _avs_active,
                    _negotiation_ready,
                    _fault_active,
                    true,
                    true,
                    &_shutdown_requested
                );
                setNegotiationInProgress(false);
                notifySafetyScheduleChanged();
                if (ok && !isEnergizationBlocked()) {
                    boot_nego_retries = 0;
                    boot_nego_backoff = 1;
                    boot_nego_cooldown = 1;
                    if (tryEnableWithRetry()) {
                        enable_retry_count = 0;
                    }
                } else {
                    boot_nego_backoff *= 2u;
                    boot_nego_cooldown = boot_nego_backoff;
                }
                continue;
            }
        }

        // Bounded retry for transient pre-enable I2C read failure under a valid contract
        if (_enable_retry_pending.load() && !_output_enabled.load() && !isEnergizationBlocked() && _negotiator.getActiveContract().valid) {
            if (enable_retry_count < kMaxEnableRetries) {
                ++enable_retry_count;
                ESP_LOGI(TAG, "Retrying VOUT enable (attempt %lu/%lu)...",
                         static_cast<unsigned long>(enable_retry_count),
                         static_cast<unsigned long>(kMaxEnableRetries));
                if (setOutput(true)) {
                    enable_retry_count = 0;
                }
            } else {
                ESP_LOGE(TAG, "VOUT enable retry limit (%lu) exhausted; leaving output OFF.",
                         static_cast<unsigned long>(kMaxEnableRetries));
                _enable_retry_pending.store(false);
            }
        }

        const auto v_opt = _pd.tryReadVoltage();
        if (!v_opt.has_value()) {
            ++consecutive_i2c_failures;
            if (consecutive_i2c_failures < kMaxConsecutiveI2cFailures) {
                ESP_LOGW(TAG, "I2C read transient failure (%lu/%lu) from AP33772S (0x%02X). Retrying next cycle...",
                         static_cast<unsigned long>(consecutive_i2c_failures),
                         static_cast<unsigned long>(kMaxConsecutiveI2cFailures),
                         AP33772S_ADDRESS);
                continue;
            }
            ESP_LOGE(TAG, "I2C BUS LOST [Core 1]: %lu consecutive voltage read failures from AP33772S (0x%02X)! Isolating VOUT.",
                     static_cast<unsigned long>(consecutive_i2c_failures),
                     AP33772S_ADDRESS);
            latchFaultAndIsolate();
            continue;
        }
        consecutive_i2c_failures = 0;

        const uint32_t v_mv = *v_opt;
        const auto i_opt    = _pd.tryReadCurrent();
        const auto t_opt    = _pd.tryReadTemp();
        uint32_t prev_i_ma  = 0;
        int prev_temp_c     = 0;
        {
            std::lock_guard<std::mutex> lock(_telemetry_mutex);
            prev_i_ma   = _current_ma;
            prev_temp_c = _temperature_c;
        }
        const uint32_t i_ma = i_opt.value_or(prev_i_ma);
        const int temp_c    = t_opt.value_or(prev_temp_c);
        const float power_w = (static_cast<float>(v_mv) * static_cast<float>(i_ma)) / 1'000'000.0f;

        if (_output_enabled.load()) {
            if (v_mv < ROTOPD_VBUS_UVP_CUTOFF_MV || v_mv > ROTOPD_VBUS_OVP_CUTOFF_MV) {
                ESP_LOGE(TAG, "EMERGENCY SHUTDOWN [Core 1]: VBUS out of bounds (%lu mV)! Safe window [%lu mV, %lu mV]. Isolating VOUT!",
                         static_cast<unsigned long>(v_mv),
                         static_cast<unsigned long>(ROTOPD_VBUS_UVP_CUTOFF_MV),
                         static_cast<unsigned long>(ROTOPD_VBUS_OVP_CUTOFF_MV));
                latchFaultAndIsolate();
                continue;
            }
        }

        {
            std::lock_guard<std::mutex> lock(_telemetry_mutex);
            _vbus_mv = v_mv;
            _current_ma = i_ma;
            _temperature_c = temp_c;
        }

        ESP_LOGI(TAG, "Telemetry: VBUS = %5.2f V | Load = %5.2f A | Power = %6.2f W | Temp = %2d C | Switch = %s",
                 static_cast<float>(v_mv) / 1000.0f,
                 static_cast<float>(i_ma) / 1000.0f,
                 power_w,
                 temp_c,
                 _output_enabled.load() ? "ON" : "OFF");

        invokeTelemetryCallback();
    }

    (void)esp_task_wdt_delete(nullptr);
    xEventGroupSetBits(_exit_event_group, kAppExitedBit);
    vTaskDelete(nullptr);
}
