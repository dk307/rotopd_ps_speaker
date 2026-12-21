#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"

#include "RotoPDController.h"
#include "UartProtocol.h"
#include "rotopd_config.h"

/**
 * @brief Configuration for the dedicated UART1 Raspberry Pi control service.
 */
struct UartControlConfig {
    static constexpr int kRxBufferSize   = 512;
    static constexpr int kTxBufferSize   = 512;
    static constexpr int kEventQueueSize = 16;

    uart_port_t port       = static_cast<uart_port_t>(ROTOPD_UART_PORT_NUM); // UART_NUM_1 (never UART_NUM_0)
    gpio_num_t tx_gpio     = static_cast<gpio_num_t>(ROTOPD_UART_TX_PIN);    // GPIO_NUM_44 (ESP32 TX -> Pi RX)
    gpio_num_t rx_gpio     = static_cast<gpio_num_t>(ROTOPD_UART_RX_PIN);    // GPIO_NUM_35 (ESP32 RX <- Pi TX)
    int baud_rate          = ROTOPD_UART_BAUD_RATE;                          // 19200 8N1
    BaseType_t core_id     = ROTOPD_UART_CORE_ID;       // Core 1
    UBaseType_t task_prio  = ROTOPD_UART_TASK_PRIO;     // 4
    uint32_t stack_size    = ROTOPD_UART_STACK_SIZE;    // 4096
    int rx_buffer_size     = kRxBufferSize;
    int tx_buffer_size     = kTxBufferSize;
    int event_queue_size   = kEventQueueSize;
};

/**
 * @brief Injected hooks decoupling UART protocol handling from controller hardware.
 */
struct UartControlCallbacks {
    std::function<RotoPDTelemetry()> get_telemetry;
    std::function<uint32_t()> get_uptime_ms;
    std::function<bool()> power_off;
};

/**
 * @brief Event-driven UART1 request-response service for host telemetry and safe power-off.
 *        Enforces strict de-init + high-Z GPIO isolation BEFORE opening the 24V power switch
 *        to prevent back-powering the Raspberry Pi 4 through GPIO protection diodes.
 */
class UartControlService {
public:
    explicit UartControlService(const UartControlConfig &config = {},
                                UartControlCallbacks callbacks = {});
    ~UartControlService();

    UartControlService(const UartControlService &) = delete;
    UartControlService &operator=(const UartControlService &) = delete;

    esp_err_t begin();
    void stop();

    [[nodiscard]] bool isRunning() const noexcept { return _running.load(); }
    [[nodiscard]] bool isPowerOffArmed() const noexcept {
        std::lock_guard<std::mutex> lock(_state_mutex);
        return _power_off_state == PowerOffState::Armed;
    }
    [[nodiscard]] bool isPowerOffExecuted() const noexcept {
        std::lock_guard<std::mutex> lock(_state_mutex);
        return _power_off_state == PowerOffState::Executed;
    }

private:
    enum class PowerOffState : uint8_t {
        Idle,
        Armed,
        Due,
        Executed,
    };

    static constexpr EventBits_t kTaskExitedBit = (1u << 0);
    static constexpr uint32_t kTimerCmdTimeoutMs = 50;

    UartControlConfig _config;
    UartControlCallbacks _callbacks;

    UartProtocol::UartLineFramer _framer{};
    mutable std::mutex _queue_mutex;
    QueueHandle_t _uart_queue = nullptr;
    StaticTimer_t _timer_buf{};
    TimerHandle_t _pwr_off_timer = nullptr;
    StaticEventGroup_t _exit_event_group_buf{};
    EventGroupHandle_t _exit_event_group = nullptr;

    mutable std::mutex _state_mutex;
    PowerOffState _power_off_state = PowerOffState::Idle;
    TickType_t _power_off_deadline_tick = 0;

    std::atomic<bool> _running{false};
    std::atomic<bool> _uart_active{false};
    std::atomic<bool> _pins_isolated{false};
    std::atomic<bool> _shutdown_requested{false};

    static void taskTrampoline(void *arg);
    static void timerTrampoline(TimerHandle_t timer);

    void taskLoop();
    void onPowerOffTimerFired();
    void postWakeEvent(bool to_front) noexcept;
    void resetPowerOffStateLocked() noexcept {
        _power_off_state = PowerOffState::Idle;
        _power_off_deadline_tick = 0;
    }
    bool cancelPowerOff(uint32_t timer_timeout_ms);
    void handleCommand(const UartProtocol::UartCommand &cmd);
    void sendFrame(std::span<const char> frame);
    [[nodiscard]] bool deinitUartAndFloatPins();
    void executePowerOffSequence();
};
