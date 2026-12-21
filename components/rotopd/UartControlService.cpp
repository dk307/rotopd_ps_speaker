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
    _pwr_off_timer = xTimerCreateStatic(
        "rotopd_pwroff",
        pdMS_TO_TICKS(ROTOPD_UART_PWR_OFF_MIN_S * 1'000u),
        pdFALSE, // One-shot
        this,
        timerTrampoline,
        &_timer_buf
    );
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

void UartControlService::timerTrampoline(TimerHandle_t timer)
{
    auto *self = static_cast<UartControlService *>(pvTimerGetTimerID(timer));
    if (self != nullptr) {
        self->onPowerOffTimerFired();
    }
}

void UartControlService::postWakeEvent() noexcept
{
    std::lock_guard<std::mutex> lock(_queue_mutex);
    if (_uart_queue != nullptr) {
        // UART ISR only emits events < UART_EVENT_MAX; use UART_EVENT_MAX as an internal wake sentinel.
        // Send to front so shutdown/power-off wakes preempt queued UART_DATA noise.
        const uart_event_t wake_event{ .type = UART_EVENT_MAX, .size = 0, .timeout_flag = false };
        (void)xQueueSendToFront(_uart_queue, &wake_event, 0);
    }
}

void UartControlService::onPowerOffTimerFired()
{
    PowerOffState expected = PowerOffState::Armed;
    if (_power_off_state.compare_exchange_strong(expected, PowerOffState::Due, std::memory_order_acq_rel)) {
        postWakeEvent();
    }
}

esp_err_t UartControlService::begin()
{
    if (_running.load()) {
        return ESP_OK;
    }
    if (_config.port == UART_NUM_0) {
        ESP_LOGE(TAG, "Refusing to start protocol service on UART0 (reserved for logs)!");
        return ESP_ERR_INVALID_ARG;
    }

    uart_config_t uart_cfg{};
    uart_cfg.baud_rate = _config.baud_rate;
    uart_cfg.data_bits = UART_DATA_8_BITS;
    uart_cfg.parity    = UART_PARITY_DISABLE;
    uart_cfg.stop_bits = UART_STOP_BITS_1;
    uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_cfg.rx_flow_ctrl_thresh = 0;
    uart_cfg.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(
        _config.port,
        _config.rx_buffer_size,
        _config.tx_buffer_size,
        _config.event_queue_size,
        &_uart_queue,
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
        _uart_queue = nullptr;
        return err;
    }

    err = uart_set_pin(_config.port, _config.tx_gpio, _config.rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin(TX=%d, RX=%d) failed: %s",
                 _config.tx_gpio, _config.rx_gpio, esp_err_to_name(err));
        (void)uart_driver_delete(_config.port);
        _uart_queue = nullptr;
        return err;
    }

    _framer.reset();
    _uart_active.store(true);
    _pins_isolated.store(false);
    _shutdown_requested.store(false);
    _power_off_state.store(PowerOffState::Idle, std::memory_order_release);
    xEventGroupClearBits(_exit_event_group, kTaskExitedBit);
    _running.store(true);

    TaskHandle_t h = nullptr;
    const BaseType_t created = xTaskCreatePinnedToCore(
        taskTrampoline,
        "rotopd_uart",
        _config.stack_size,
        this,
        _config.task_prio,
        &h,
        _config.core_id
    );
    if (created != pdPASS) {
        ESP_LOGE(TAG, "Failed to create rotopd_uart task!");
        _running.store(false);
        deinitUartAndFloatPins();
        return ESP_ERR_NO_MEM;
    }
    _task_handle.store(h, std::memory_order_release);

    ESP_LOGI(TAG, "UART%d protocol service started (%d 8N1, TX=GPIO%d, RX=GPIO%d, Core %d).",
             _config.port, _config.baud_rate, _config.tx_gpio, _config.rx_gpio, _config.core_id);
    return ESP_OK;
}

void UartControlService::stop()
{
    if (!_running.exchange(false)) {
        return;
    }

    _shutdown_requested.store(true);
    if (_pwr_off_timer != nullptr) {
        constexpr uint32_t kTimerCmdTimeoutMs = 100;
        (void)xTimerStop(_pwr_off_timer, pdMS_TO_TICKS(kTimerCmdTimeoutMs));
    }
    PowerOffState state = _power_off_state.load(std::memory_order_acquire);
    while (state == PowerOffState::Armed || state == PowerOffState::Due) {
        if (_power_off_state.compare_exchange_weak(state, PowerOffState::Idle, std::memory_order_acq_rel)) {
            break;
        }
    }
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

    _task_handle.store(nullptr, std::memory_order_release);
    deinitUartAndFloatPins();
}

void UartControlService::sendFrame(const std::span<const char> frame)
{
    if (frame.empty() || !_uart_active.load()) {
        return;
    }
    const int written = uart_write_bytes(_config.port, frame.data(), frame.size());
    if (written < 0) {
        ESP_LOGW(TAG, "uart_write_bytes failed on UART%d.", _config.port);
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
            PowerOffState expected = PowerOffState::Idle;
            if (!_power_off_state.compare_exchange_strong(expected, PowerOffState::Armed, std::memory_order_acq_rel)) {
                tx_len = UartProtocol::formatError(UartProtocol::UartError::Busy, tx_buf);
                break;
            }
            const TickType_t delay_ticks = pdMS_TO_TICKS(cmd.delay_s * 1'000u);
            constexpr uint32_t kTimerCmdTimeoutMs = 50;
            if (_pwr_off_timer == nullptr ||
                xTimerChangePeriod(_pwr_off_timer, delay_ticks, pdMS_TO_TICKS(kTimerCmdTimeoutMs)) != pdPASS) {
                PowerOffState revert = PowerOffState::Armed;
                (void)_power_off_state.compare_exchange_strong(revert, PowerOffState::Idle, std::memory_order_acq_rel);
                tx_len = UartProtocol::formatError(UartProtocol::UartError::Busy, tx_buf);
                break;
            }
            ESP_LOGW(TAG, "PWR_OFF armed for %lu s.", static_cast<unsigned long>(cmd.delay_s));
            tx_len = UartProtocol::formatAckPwrOff(cmd.delay_s, tx_buf);
            break;
        }

        case UartProtocol::UartCommandType::PwrAbort: {
            // Atomically cancel either Armed or Due via CAS so an ACKed PWR_ABORT
            // can never race with timer expiry and still cut power.
            bool canceled = false;
            PowerOffState state = _power_off_state.load(std::memory_order_acquire);
            while (state == PowerOffState::Armed || state == PowerOffState::Due) {
                if (_power_off_state.compare_exchange_weak(state, PowerOffState::Idle, std::memory_order_acq_rel)) {
                    canceled = true;
                    break;
                }
            }
            if (_pwr_off_timer != nullptr) {
                constexpr uint32_t kTimerCmdTimeoutMs = 50;
                (void)xTimerStop(_pwr_off_timer, pdMS_TO_TICKS(kTimerCmdTimeoutMs));
            }
            if (canceled) {
                ESP_LOGI(TAG, "PWR_OFF countdown canceled by host.");
            }
            tx_len = UartProtocol::formatAckPwrAbort(tx_buf);
            break;
        }
    }

    if (tx_len > 0) {
        sendFrame(std::span<const char>{ tx_buf.data(), tx_len });
    }
}

void UartControlService::deinitUartAndFloatPins()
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

    if (_pins_isolated.exchange(true)) {
        return;
    }

    // Strict back-power prevention: float both TX and RX as high-Z inputs with no pulls
    const gpio_config_t pin_cfg{
        .pin_bit_mask = (1ULL << _config.tx_gpio) | (1ULL << _config.rx_gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const esp_err_t err = gpio_config(&pin_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to float UART GPIOs (%d, %d): %s",
                 _config.tx_gpio, _config.rx_gpio, esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "UART%d de-initialized; GPIO%d (TX) and GPIO%d (RX) set high-Z.",
                 _config.port, _config.tx_gpio, _config.rx_gpio);
    }
}

void UartControlService::executePowerOffSequence()
{
    PowerOffState expected = PowerOffState::Due;
    if (!_power_off_state.compare_exchange_strong(expected, PowerOffState::Executed, std::memory_order_acq_rel)) {
        return;
    }
    ESP_LOGW(TAG, "PWR_OFF countdown expired! Executing strict isolation sequence.");

    // Step 1: De-init UART and configure TX/RX as high-Z inputs (prevents back-powering Pi 4)
    deinitUartAndFloatPins();

    // Step 2: Open the 24V power switch (latched off so NEWPDO cannot re-energize)
    if (_callbacks.power_off && !_callbacks.power_off()) {
        ESP_LOGE(TAG, "Immediate VOUT isolation failed during PWR_OFF; controller keeps isolation pending for retry.");
    }
}

void UartControlService::taskLoop()
{
    constexpr size_t kRxChunkSize = 64;
    std::array<uint8_t, kRxChunkSize> rx_buf{};
    std::array<char, ROTOPD_UART_MAX_LINE_LEN> tx_buf{};

    while (!_shutdown_requested.load(std::memory_order_acquire)) {
        if (_power_off_state.load(std::memory_order_acquire) == PowerOffState::Due) {
            executePowerOffSequence();
            break;
        }

        if (_uart_queue == nullptr) {
            break;
        }

        uart_event_t event{};
        if (xQueueReceive(_uart_queue, &event, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (_shutdown_requested.load(std::memory_order_acquire)) {
            break;
        }
        if (_power_off_state.load(std::memory_order_acquire) == PowerOffState::Due) {
            executePowerOffSequence();
            break;
        }

        switch (event.type) {
            case UART_DATA: {
                size_t remaining = event.size;
                while (remaining > 0 && !_shutdown_requested.load() &&
                       _power_off_state.load(std::memory_order_acquire) != PowerOffState::Due) {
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
                            const size_t len = UartProtocol::formatError(*res->error, tx_buf);
                            sendFrame(std::span<const char>{ tx_buf.data(), len });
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
    }

    _running.store(false);
    xEventGroupSetBits(_exit_event_group, kTaskExitedBit);
    vTaskDelete(nullptr);
}
