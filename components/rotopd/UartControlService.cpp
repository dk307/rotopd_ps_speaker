#include "UartControlService.h"

#include <array>
#include <cstdint>
#include "esp_log.h"

static const char *TAG = "ROTOPD_UART";

UartControlService::UartControlService(const UartControlConfig &config,
                                       UartControlCallbacks callbacks)
    : _config(config),
      _callbacks(std::move(callbacks))
{
    _exit_event_group = xEventGroupCreateStatic(&_exit_event_group_buf);
}

UartControlService::~UartControlService()
{
    stop();
}

void UartControlService::taskTrampoline(void *arg)
{
    auto *self = static_cast<UartControlService *>(arg);
    self->taskLoop();
}

void UartControlService::postWakeEvent() noexcept
{
    std::lock_guard<std::mutex> lock(_queue_mutex);
    if (_uart_queue != nullptr) {
        // UART ISR only emits events < UART_EVENT_MAX; use UART_EVENT_MAX as a shutdown wake sentinel.
        const uart_event_t wake_event{ .type = UART_EVENT_MAX, .size = 0, .timeout_flag = false };
        (void)xQueueSendToFront(_uart_queue, &wake_event, 0);
    }
}

bool UartControlService::cancelPowerOff() noexcept
{
    if (_power_off_state.load(std::memory_order_acquire) == PowerOffState::Armed) {
        _power_off_state.store(PowerOffState::Idle, std::memory_order_release);
        _power_off_deadline_tick = 0;
        _power_cycle_off_s = 0;
        return true;
    }
    return false;
}

esp_err_t UartControlService::initUartHardware()
{
    uart_config_t uart_cfg{};
    uart_cfg.baud_rate = _config.baud_rate;
    uart_cfg.data_bits = UART_DATA_8_BITS;
    uart_cfg.parity    = UART_PARITY_DISABLE;
    uart_cfg.stop_bits = UART_STOP_BITS_1;
    uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_cfg.rx_flow_ctrl_thresh = 0;
    uart_cfg.source_clk = UART_SCLK_DEFAULT;

    QueueHandle_t new_queue = nullptr;
    esp_err_t err = uart_driver_install(
        _config.port,
        _config.rx_buffer_size,
        _config.tx_buffer_size,
        _config.event_queue_size,
        &new_queue,
        0
    );
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install(UART%d) failed: %s", _config.port, esp_err_to_name(err));
        return err;
    }

    err = uart_param_config(_config.port, &uart_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        (void)uart_driver_delete(_config.port);
        return err;
    }

    // Clear _pins_isolated BEFORE uart_set_pin() so partial pin setup is always floated on failure
    _pins_isolated.store(false);
    err = uart_set_pin(_config.port, _config.tx_gpio, _config.rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin(TX=%d, RX=%d) failed: %s",
                 _config.tx_gpio, _config.rx_gpio, esp_err_to_name(err));
        (void)uart_driver_delete(_config.port);
        (void)deinitUartAndFloatPins();
        return err;
    }

    {
        std::lock_guard<std::mutex> lock(_queue_mutex);
        _uart_queue = new_queue;
    }
    _framer.reset();
    _uart_active.store(true);
    return ESP_OK;
}

esp_err_t UartControlService::begin()
{
    std::lock_guard<std::mutex> lifecycle_lock(_lifecycle_mutex);
    if (_running.load(std::memory_order_acquire)) {
        return ESP_OK;
    }
    if (!_callbacks.power_off) {
        ESP_LOGE(TAG, "Refusing to start without a VOUT power-off callback!");
        return ESP_ERR_INVALID_ARG;
    }
    if (_config.port == UART_NUM_0) {
        ESP_LOGE(TAG, "Refusing to start protocol service on UART0 (reserved for logs)!");
        return ESP_ERR_INVALID_ARG;
    }

    const esp_err_t err = initUartHardware();
    if (err != ESP_OK) {
        return err;
    }

    _shutdown_requested.store(false);
    _power_off_state.store(PowerOffState::Idle, std::memory_order_release);
    _power_off_deadline_tick = 0;
    _power_cycle_off_s = 0;
    xEventGroupClearBits(_exit_event_group, kTaskExitedBit | kStopRequestedBit);
    _running.store(true, std::memory_order_release);

    const BaseType_t created = xTaskCreatePinnedToCore(
        taskTrampoline,
        "rotopd_uart",
        _config.stack_size,
        this,
        _config.task_prio,
        nullptr,
        _config.core_id
    );
    if (created != pdPASS) {
        ESP_LOGE(TAG, "Failed to create rotopd_uart task!");
        _running.store(false, std::memory_order_release);
        (void)deinitUartAndFloatPins();
        return ESP_ERR_NO_MEM;
    }
    _task_created.store(true, std::memory_order_release);

    ESP_LOGI(TAG, "UART%d protocol service started (%d 8N1, TX=GPIO%d, RX=GPIO%d, Core %d).",
             _config.port, _config.baud_rate, _config.tx_gpio, _config.rx_gpio, _config.core_id);
    return ESP_OK;
}

void UartControlService::stop()
{
    std::lock_guard<std::mutex> lifecycle_lock(_lifecycle_mutex);
    _running.store(false, std::memory_order_release);
    if (!_task_created.exchange(false, std::memory_order_acq_rel)) {
        return;
    }

    _shutdown_requested.store(true, std::memory_order_release);
    xEventGroupSetBits(_exit_event_group, kStopRequestedBit);
    postWakeEvent();

    constexpr uint32_t kShutdownWaitTimeoutMs = 500;
    while ((xEventGroupWaitBits(
                _exit_event_group,
                kTaskExitedBit,
                pdFALSE,
                pdTRUE,
                pdMS_TO_TICKS(kShutdownWaitTimeoutMs)) & kTaskExitedBit) == 0) {
        ESP_LOGW(TAG, "Waiting for rotopd_uart task to exit...");
        postWakeEvent();
    }

    (void)deinitUartAndFloatPins();
}

void UartControlService::sendFrame(const std::span<const char> frame)
{
    if (frame.empty() || !_uart_active.load()) {
        return;
    }
    const int written = uart_write_bytes(_config.port, frame.data(), frame.size());
    if (written != static_cast<int>(frame.size())) {
        ESP_LOGW(TAG, "Short/failed UART write on UART%d (%d/%u bytes).",
                 _config.port, written, static_cast<unsigned>(frame.size()));
    }
}

void UartControlService::handleCommand(const UartProtocol::UartCommand &cmd)
{
    std::array<char, ROTOPD_UART_MAX_LINE_LEN> tx_buf{};
    size_t tx_len = 0;

    switch (cmd.type) {
        case UartProtocol::UartCommandType::TelReq: {
            const RotoPDTelemetry t = _callbacks.get_telemetry ? _callbacks.get_telemetry() : RotoPDTelemetry{};
            const uint32_t ms = _callbacks.get_uptime_ms ? _callbacks.get_uptime_ms() : esp_log_timestamp();
            const int32_t vbus_mv = static_cast<int32_t>(t.voltage_mv);
            const int32_t load_ma = static_cast<int32_t>(t.current_ma);
            const int32_t pwr_mw = static_cast<int32_t>((static_cast<int64_t>(vbus_mv) * load_ma) / 1'000);
            const int16_t temp_c = static_cast<int16_t>(t.temperature_c);
            tx_len = UartProtocol::formatTelemetry(ms, vbus_mv, load_ma, pwr_mw, temp_c, tx_buf);
            break;
        }

        case UartProtocol::UartCommandType::PwrOff: {
            if (_power_off_state.load(std::memory_order_acquire) != PowerOffState::Idle) {
                tx_len = UartProtocol::formatError(UartProtocol::UartError::Busy, tx_buf);
                break;
            }
            const TickType_t delay_ticks = pdMS_TO_TICKS(cmd.delay_s * 1'000u);
            _power_cycle_off_s = 0;
            _power_off_deadline_tick = xTaskGetTickCount() + delay_ticks;
            _power_off_state.store(PowerOffState::Armed, std::memory_order_release);
            ESP_LOGW(TAG, "PWR_OFF armed for %lu s.", static_cast<unsigned long>(cmd.delay_s));
            tx_len = UartProtocol::formatAckPwrOff(cmd.delay_s, tx_buf);
            break;
        }

        case UartProtocol::UartCommandType::PwrCycle: {
            if (!_callbacks.power_on) {
                tx_len = UartProtocol::formatError(UartProtocol::UartError::BadCmd, tx_buf);
                break;
            }
            if (_power_off_state.load(std::memory_order_acquire) != PowerOffState::Idle) {
                tx_len = UartProtocol::formatError(UartProtocol::UartError::Busy, tx_buf);
                break;
            }
            const TickType_t delay_ticks = pdMS_TO_TICKS(cmd.delay_s * 1'000u);
            _power_cycle_off_s = cmd.off_s;
            _power_off_deadline_tick = xTaskGetTickCount() + delay_ticks;
            _power_off_state.store(PowerOffState::Armed, std::memory_order_release);
            ESP_LOGW(TAG, "PWR_CYCLE armed: cut in %lu s, hold off %lu s.",
                     static_cast<unsigned long>(cmd.delay_s),
                     static_cast<unsigned long>(cmd.off_s));
            tx_len = UartProtocol::formatAckPwrCycle(cmd.delay_s, cmd.off_s, tx_buf);
            break;
        }

        case UartProtocol::UartCommandType::PwrAbort: {
            if (cancelPowerOff()) {
                ESP_LOGI(TAG, "PWR_OFF/PWR_CYCLE countdown canceled by host.");
            }
            tx_len = UartProtocol::formatAckPwrAbort(tx_buf);
            break;
        }

        case UartProtocol::UartCommandType::PwrStatus: {
            const PowerOffState state = _power_off_state.load(std::memory_order_acquire);
            UartProtocol::PowerOffStatus status = UartProtocol::PowerOffStatus::Idle;
            uint32_t remaining_ms = 0;
            switch (state) {
                case PowerOffState::Idle:
                    status = UartProtocol::PowerOffStatus::Idle;
                    break;
                case PowerOffState::Armed: {
                    status = UartProtocol::PowerOffStatus::Armed;
                    const int32_t remaining_ticks =
                        static_cast<int32_t>(_power_off_deadline_tick - xTaskGetTickCount());
                    remaining_ms = (remaining_ticks > 0)
                        ? static_cast<uint32_t>(pdTICKS_TO_MS(remaining_ticks))
                        : 0u;
                    break;
                }
                case PowerOffState::HoldingOff:
                    status = UartProtocol::PowerOffStatus::HoldingOff;
                    break;
                case PowerOffState::IsolationPending:
                    status = UartProtocol::PowerOffStatus::Armed;
                    break;
                case PowerOffState::Executed:
                    status = UartProtocol::PowerOffStatus::Executed;
                    break;
            }
            tx_len = UartProtocol::formatPwrStatus(status, remaining_ms, tx_buf);
            break;
        }
    }

    if (tx_len > 0) {
        sendFrame(std::span<const char>{ tx_buf.data(), tx_len });
    }
}

bool UartControlService::deinitUartAndFloatPins()
{
    if (_uart_active.exchange(false)) {
        constexpr uint32_t kTxFlushTimeoutMs = 100;
        (void)uart_wait_tx_done(_config.port, pdMS_TO_TICKS(kTxFlushTimeoutMs));
        {
            std::lock_guard<std::mutex> lock(_queue_mutex);
            (void)uart_driver_delete(_config.port);
            _uart_queue = nullptr;
        }
    }

    if (_pins_isolated.load()) {
        return true;
    }

    if (_config.tx_gpio < GPIO_NUM_0 || _config.tx_gpio >= GPIO_NUM_MAX ||
        _config.rx_gpio < GPIO_NUM_0 || _config.rx_gpio >= GPIO_NUM_MAX) {
        ESP_LOGE(TAG, "Invalid UART GPIOs (%d, %d); cannot configure high-Z.",
                 static_cast<int>(_config.tx_gpio), static_cast<int>(_config.rx_gpio));
        return false;
    }

    // Strict back-power prevention: float both TX and RX as high-Z inputs with no pulls
    const gpio_config_t pin_cfg{
        .pin_bit_mask = (1ULL << static_cast<uint32_t>(_config.tx_gpio)) |
                        (1ULL << static_cast<uint32_t>(_config.rx_gpio)),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const esp_err_t err = gpio_config(&pin_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to float UART GPIOs (%d, %d): %s",
                 _config.tx_gpio, _config.rx_gpio, esp_err_to_name(err));
        return false;
    }
    _pins_isolated.store(true);
    ESP_LOGI(TAG, "UART%d de-initialized; GPIO%d (TX) and GPIO%d (RX) set high-Z.",
             _config.port, _config.tx_gpio, _config.rx_gpio);
    return true;
}

bool UartControlService::executePowerOffSequence()
{
    const uint32_t off_s = _power_cycle_off_s;
    const bool is_cycle = (off_s > 0);
    ESP_LOGW(TAG, "%s countdown expired! Executing strict isolation sequence.",
             is_cycle ? "PWR_CYCLE" : "PWR_OFF");

    // Step 1: De-init UART and configure TX/RX as high-Z inputs (prevents back-powering Pi 4).
    // Never let a pin-isolation failure skip the safety-critical VOUT cut.
    if (!deinitUartAndFloatPins()) {
        ESP_LOGE(TAG, "UART GPIO high-Z isolation failed; cutting VOUT anyway.");
    }

    // Step 2: Open the 24V power switch (latched off so NEWPDO cannot re-energize).
    const bool cut_ok = _callbacks.power_off && _callbacks.power_off();
    if (!cut_ok) {
        ESP_LOGE(TAG, "Immediate VOUT isolation failed during %s; controller keeps isolation pending for retry.",
                 is_cycle ? "PWR_CYCLE" : "PWR_OFF");
        _power_off_state.store(PowerOffState::IsolationPending, std::memory_order_release);
        return false;
    }

    if (!is_cycle) {
        _power_off_state.store(PowerOffState::Executed, std::memory_order_release);
        return false;
    }

    // Step 3 (PWR_CYCLE only): Hold power OFF for off_s seconds (event-driven wake on stop()).
    _power_off_state.store(PowerOffState::HoldingOff, std::memory_order_release);
    ESP_LOGW(TAG, "PWR_CYCLE: holding VOUT OFF for %lu s...", static_cast<unsigned long>(off_s));
    const EventBits_t stop_bits = xEventGroupWaitBits(
        _exit_event_group,
        kStopRequestedBit,
        pdFALSE,
        pdTRUE,
        pdMS_TO_TICKS(off_s * 1'000u)
    );
    if ((stop_bits & kStopRequestedBit) != 0 || _shutdown_requested.load(std::memory_order_acquire)) {
        ESP_LOGI(TAG, "PWR_CYCLE hold-off interrupted by stop(); leaving VOUT OFF.");
        _power_off_state.store(PowerOffState::Executed, std::memory_order_release);
        return false;
    }

    // Step 4: Restore VOUT (still gated by fault latch & [9V, 24V] envelope) and restart UART1.
    if (_shutdown_requested.load(std::memory_order_acquire)) {
        ESP_LOGI(TAG, "PWR_CYCLE aborted by stop() before restore; leaving VOUT OFF.");
        _power_off_state.store(PowerOffState::Executed, std::memory_order_release);
        return false;
    }
    if (!_callbacks.power_on || !_callbacks.power_on()) {
        ESP_LOGE(TAG, "PWR_CYCLE: failed to restore VOUT! Leaving power OFF and UART pins high-Z.");
        _power_off_state.store(PowerOffState::Executed, std::memory_order_release);
        return false;
    }
    if (_shutdown_requested.load(std::memory_order_acquire)) {
        const bool isolated = _callbacks.power_off && _callbacks.power_off();
        ESP_LOGW(TAG, "PWR_CYCLE: stop() arrived during restore; re-isolation %s.",
                 isolated ? "ok" : "FAILED (retry pending)");
        _power_off_state.store(PowerOffState::Executed, std::memory_order_release);
        return false;
    }

    constexpr uint32_t kMaxUartRestartAttempts = 3;
    constexpr uint32_t kUartRestartBackoffMs   = 100;
    esp_err_t uart_err = ESP_FAIL;
    for (uint32_t attempt = 1; attempt <= kMaxUartRestartAttempts; ++attempt) {
        uart_err = initUartHardware();
        if (uart_err == ESP_OK) {
            break;
        }
        ESP_LOGW(TAG, "PWR_CYCLE: UART%d restart attempt %lu/%lu failed: %s",
                 _config.port,
                 static_cast<unsigned long>(attempt),
                 static_cast<unsigned long>(kMaxUartRestartAttempts),
                 esp_err_to_name(uart_err));
        if (attempt < kMaxUartRestartAttempts) {
            const EventBits_t b = xEventGroupWaitBits(
                _exit_event_group,
                kStopRequestedBit,
                pdFALSE,
                pdTRUE,
                pdMS_TO_TICKS(kUartRestartBackoffMs)
            );
            if ((b & kStopRequestedBit) != 0 || _shutdown_requested.load(std::memory_order_acquire)) {
                break;
            }
        }
    }
    if (_shutdown_requested.load(std::memory_order_acquire) ||
        (xEventGroupGetBits(_exit_event_group) & kStopRequestedBit) != 0) {
        (void)deinitUartAndFloatPins();
        const bool isolated = _callbacks.power_off && _callbacks.power_off();
        ESP_LOGW(TAG, "PWR_CYCLE: stop() arrived during UART%d restart; re-isolation %s.",
                 _config.port, isolated ? "ok" : "FAILED (retry pending)");
        _power_cycle_off_s = 0;
        _power_off_deadline_tick = 0;
        _power_off_state.store(PowerOffState::Executed, std::memory_order_release);
        return false;
    }
    if (uart_err != ESP_OK) {
        ESP_LOGE(TAG, "PWR_CYCLE: VOUT restored but UART%d restart failed after %lu attempts: %s",
                 _config.port,
                 static_cast<unsigned long>(kMaxUartRestartAttempts),
                 esp_err_to_name(uart_err));
        _power_cycle_off_s = 0;
        _power_off_deadline_tick = 0;
        _power_off_state.store(PowerOffState::Executed, std::memory_order_release);
        return false;
    }

    _power_cycle_off_s = 0;
    _power_off_deadline_tick = 0;
    _power_off_state.store(PowerOffState::Idle, std::memory_order_release);
    ESP_LOGI(TAG, "PWR_CYCLE complete: VOUT restored and UART%d active.", _config.port);
    return true;
}

void UartControlService::taskLoop()
{
    constexpr size_t kRxChunkSize = 64;
    std::array<uint8_t, kRxChunkSize> rx_buf{};

    const auto processEvent = [&](const uart_event_t &event) {
        switch (event.type) {
            case UART_DATA: {
                size_t remaining = event.size;
                while (remaining > 0 && !_shutdown_requested.load(std::memory_order_acquire)) {
                    const size_t to_read = (remaining < rx_buf.size()) ? remaining : rx_buf.size();
                    const int n = uart_read_bytes(_config.port, rx_buf.data(), to_read, 0);
                    if (n <= 0) {
                        break;
                    }
                    remaining -= static_cast<size_t>(n);

                    for (int i = 0; i < n; ++i) {
                        const auto res = _framer.feedByte(rx_buf[static_cast<size_t>(i)]);
                        if (!res.has_value()) {
                            continue;
                        }
                        if (res->error.has_value()) {
                            std::array<char, ROTOPD_UART_MAX_LINE_LEN> err_buf{};
                            const size_t len = UartProtocol::formatError(*res->error, err_buf);
                            sendFrame(std::span<const char>{ err_buf.data(), len });
                        } else if (res->command.has_value()) {
                            handleCommand(*res->command);
                        }
                    }
                }
                break;
            }

            case UART_FIFO_OVF:
            case UART_BUFFER_FULL:
                ESP_LOGW(TAG, "UART%d RX overflow/full; flushing input and resetting framer.", _config.port);
                (void)uart_flush_input(_config.port);
                xQueueReset(_uart_queue);
                _framer.reset();
                break;

            case UART_FRAME_ERR:
            case UART_PARITY_ERR:
                ESP_LOGD(TAG, "UART%d line error (type=%d); resetting framer.", _config.port, event.type);
                _framer.reset();
                break;

            default:
                break;
        }
    };

    while (!_shutdown_requested.load(std::memory_order_acquire)) {
        if (_uart_queue == nullptr) {
            break;
        }

        // Timed queue receive driven directly by _power_off_deadline_tick.
        // At expiry, drain a finite snapshot of already-queued events so a queued
        // PWR_ABORT is honored while continuous new traffic cannot starve the cut.
        TickType_t wait_ticks = portMAX_DELAY;
        if (_power_off_state.load(std::memory_order_acquire) == PowerOffState::Armed) {
            const int32_t remaining = static_cast<int32_t>(_power_off_deadline_tick - xTaskGetTickCount());
            if (remaining <= 0) {
                const UBaseType_t snapshot = uxQueueMessagesWaiting(_uart_queue);
                for (UBaseType_t i = 0; i < snapshot && !_shutdown_requested.load(std::memory_order_acquire); ++i) {
                    uart_event_t queued{};
                    if (xQueueReceive(_uart_queue, &queued, 0) != pdTRUE) {
                        break;
                    }
                    processEvent(queued);
                    if (_power_off_state.load(std::memory_order_acquire) != PowerOffState::Armed) {
                        break;
                    }
                }
                if (_shutdown_requested.load(std::memory_order_acquire)) {
                    break;
                }
                if (_power_off_state.load(std::memory_order_acquire) == PowerOffState::Armed) {
                    if (executePowerOffSequence()) {
                        continue; // PWR_CYCLE completed and UART1 was re-initialized
                    }
                    break;
                }
                continue;
            }
            wait_ticks = static_cast<TickType_t>(remaining);
        }

        uart_event_t event{};
        if (xQueueReceive(_uart_queue, &event, wait_ticks) != pdTRUE) {
            if (_shutdown_requested.load(std::memory_order_acquire)) {
                break;
            }
            continue;
        }

        if (_shutdown_requested.load(std::memory_order_acquire)) {
            break;
        }

        processEvent(event);
    }

    (void)cancelPowerOff();
    // Signal exit bit BEFORE clearing _running so stop() never races teardown
    xEventGroupSetBits(_exit_event_group, kTaskExitedBit);
    _running.store(false);
    vTaskDelete(nullptr);
}
