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
    bool due = false;
    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        if (_power_off_state == PowerOffState::Armed) {
            // Wrap-safe deadline check discards stale callbacks from a previously aborted arm
            // even if a new PWR_OFF re-armed the timer before Tmr Svc drained the old event.
            const TickType_t now = xTaskGetTickCount();
            if (static_cast<int32_t>(now - _power_off_deadline_tick) >= 0) {
                _power_off_state = PowerOffState::Due;
                due = true;
            }
        }
    }
    if (due) {
        postWakeEvent();
    }
}

bool UartControlService::cancelPowerOff(const uint32_t timer_timeout_ms)
{
    bool canceled = false;
    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        if (_power_off_state == PowerOffState::Armed || _power_off_state == PowerOffState::Due) {
            _power_off_state = PowerOffState::Idle;
            _power_off_deadline_tick = 0;
            canceled = true;
        }
    }
    if (_pwr_off_timer != nullptr) {
        (void)xTimerStop(_pwr_off_timer, pdMS_TO_TICKS(timer_timeout_ms));
    }
    return canceled;
}

esp_err_t UartControlService::begin()
{
    if (_running.load()) {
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
    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        _power_off_state = PowerOffState::Idle;
        _power_off_deadline_tick = 0;
    }
    xEventGroupClearBits(_exit_event_group, kTaskExitedBit);
    _running.store(true);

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
        _running.store(false);
        (void)deinitUartAndFloatPins();
        return ESP_ERR_NO_MEM;
    }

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
    constexpr uint32_t kTimerStopTimeoutMs = 100;
    (void)cancelPowerOff(kTimerStopTimeoutMs);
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

    // Loop to handle short positive returns under TX ring-buffer backpressure.
    constexpr uint32_t kMaxTxRetries = 5;
    constexpr uint32_t kTxRetryDelayMs = 10;
    size_t sent = 0;
    uint32_t retries = 0;
    while (sent < frame.size() && _uart_active.load()) {
        const int written = uart_write_bytes(_config.port, frame.data() + sent, frame.size() - sent);
        if (written < 0) {
            ESP_LOGW(TAG, "uart_write_bytes failed on UART%d.", _config.port);
            return;
        }
        if (written == 0) {
            if (++retries > kMaxTxRetries) {
                ESP_LOGW(TAG, "TX backpressure timeout on UART%d (%u/%u bytes written).",
                         _config.port, static_cast<unsigned>(sent), static_cast<unsigned>(frame.size()));
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(kTxRetryDelayMs));
            continue;
        }
        sent += static_cast<size_t>(written);
        retries = 0;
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
            const TickType_t delay_ticks = pdMS_TO_TICKS(cmd.delay_s * 1'000u);
            {
                std::lock_guard<std::mutex> lock(_state_mutex);
                if (_power_off_state != PowerOffState::Idle) {
                    tx_len = UartProtocol::formatError(UartProtocol::UartError::Busy, tx_buf);
                    break;
                }
                _power_off_state = PowerOffState::Armed;
                _power_off_deadline_tick = xTaskGetTickCount() + delay_ticks;
            }
            constexpr uint32_t kTimerCmdTimeoutMs = 50;
            if (_pwr_off_timer == nullptr ||
                xTimerChangePeriod(_pwr_off_timer, delay_ticks, pdMS_TO_TICKS(kTimerCmdTimeoutMs)) != pdPASS) {
                std::lock_guard<std::mutex> lock(_state_mutex);
                if (_power_off_state == PowerOffState::Armed) {
                    _power_off_state = PowerOffState::Idle;
                    _power_off_deadline_tick = 0;
                }
                tx_len = UartProtocol::formatError(UartProtocol::UartError::Busy, tx_buf);
                break;
            }
            ESP_LOGW(TAG, "PWR_OFF armed for %lu s.", static_cast<unsigned long>(cmd.delay_s));
            tx_len = UartProtocol::formatAckPwrOff(cmd.delay_s, tx_buf);
            break;
        }

        case UartProtocol::UartCommandType::PwrAbort: {
            constexpr uint32_t kTimerCmdTimeoutMs = 50;
            if (cancelPowerOff(kTimerCmdTimeoutMs)) {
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
        return false;
    }
    _pins_isolated.store(true);
    ESP_LOGI(TAG, "UART%d de-initialized; GPIO%d (TX) and GPIO%d (RX) set high-Z.",
             _config.port, _config.tx_gpio, _config.rx_gpio);
    return true;
}

void UartControlService::executePowerOffSequence()
{
    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        if (_power_off_state != PowerOffState::Due) {
            return;
        }
        _power_off_state = PowerOffState::Executed;
    }
    ESP_LOGW(TAG, "PWR_OFF countdown expired! Executing strict isolation sequence.");

    // Step 1: De-init UART and confirm TX/RX are high-Z inputs (prevents back-powering Pi 4)
    if (!deinitUartAndFloatPins()) {
        ESP_LOGE(TAG, "Aborting VOUT cut: UART GPIO high-Z isolation failed!");
        return;
    }

    // Step 2: Open the 24V power switch (latched off so NEWPDO cannot re-energize)
    if (_callbacks.power_off && !_callbacks.power_off()) {
        ESP_LOGE(TAG, "Immediate VOUT isolation failed during PWR_OFF; controller keeps isolation pending for retry.");
    }
}

void UartControlService::taskLoop()
{
    constexpr size_t kRxChunkSize = 64;
    std::array<uint8_t, kRxChunkSize> rx_buf{};

    const auto isDue = [this]() {
        std::lock_guard<std::mutex> lock(_state_mutex);
        return _power_off_state == PowerOffState::Due;
    };

    while (!_shutdown_requested.load(std::memory_order_acquire)) {
        if (isDue()) {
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
        if (isDue()) {
            executePowerOffSequence();
            break;
        }

        switch (event.type) {
            case UART_DATA: {
                size_t remaining = event.size;
                while (remaining > 0 && !_shutdown_requested.load() && !isDue()) {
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
    }

    // Signal exit bit BEFORE clearing _running so stop() never races teardown
    xEventGroupSetBits(_exit_event_group, kTaskExitedBit);
    _running.store(false);
    vTaskDelete(nullptr);
}
