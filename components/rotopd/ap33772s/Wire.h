#pragma once

#include <cstdint>
#include <cstddef>
#include <array>
#include <atomic>
#include <span>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"

// TwoWire implementation backed by ESP-IDF v6.1 driver/i2c_master.h
class TwoWire {
public:
    static constexpr size_t kBufferSize = 128;
    static constexpr size_t kMaxDeviceHandles = 128;

    TwoWire();
    ~TwoWire();

    // Non-copyable
    TwoWire(const TwoWire &) = delete;
    TwoWire &operator=(const TwoWire &) = delete;

    bool begin(int sda = -1, int scl = -1, uint32_t frequency = 100'000, i2c_port_t port = I2C_NUM_0);
    void beginTransmission(uint8_t address);
    size_t write(uint8_t data);
    size_t write(const uint8_t *data, size_t quantity);
    size_t write(std::span<const uint8_t> data);
    uint8_t endTransmission(bool sendStop = true);
    uint8_t requestFrom(uint8_t address, size_t quantity, bool sendStop = true);
    [[nodiscard]] int read();
    [[nodiscard]] int available() const noexcept;

    // Atomic write & Repeated-START write-then-read using ESP-IDF i2c_master
    [[nodiscard]] bool writeBytes(uint8_t address, std::span<const uint8_t> tx_data);
    [[nodiscard]] bool writeRead(uint8_t address, std::span<const uint8_t> tx_data, std::span<uint8_t> rx_data, bool allow_retry = true);

    // Direct thread-safe access to I2C bus lock for multi-command atomic sequences
    void lockBus();
    void unlockBus();
    [[nodiscard]] bool isInitialized() const noexcept { return _initialized.load(std::memory_order_acquire); }

    // Non-destructive I2C diagnostics (no bus reset)
    [[nodiscard]] bool probe(uint8_t address, int timeout_ms = 50);
    void scanBus();

private:
    [[nodiscard]] i2c_master_dev_handle_t getDeviceHandle(uint8_t address);
    [[nodiscard]] esp_err_t recoverBusLocked(); // Caller must hold _mutex

    template <typename Op>
    [[nodiscard]] esp_err_t transmitWithRecovery(Op &&op, const bool allow_retry = true) {
        esp_err_t err = op();
        // ESP-IDF v6.1 s_i2c_transaction_start() returns ESP_ERR_INVALID_RESPONSE on transfer timeout
        const bool recoverable =
            (err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_STATE || err == ESP_ERR_INVALID_RESPONSE);
        if (recoverable && recoverBusLocked() == ESP_OK && allow_retry) {
            err = op();
        }
        return err;
    }

    i2c_master_bus_handle_t _bus_handle = nullptr;
    std::array<i2c_master_dev_handle_t, kMaxDeviceHandles> _dev_handles{};
    StaticSemaphore_t _mutex_buf{};
    SemaphoreHandle_t _mutex = nullptr;
    bool _in_tx = false;

    uint8_t _tx_address = 0;
    std::array<uint8_t, kBufferSize> _tx_buf{};
    size_t _tx_len = 0;

    std::array<uint8_t, kBufferSize> _rx_buf{};
    size_t _rx_len = 0;
    size_t _rx_index = 0;

    i2c_port_t _port = I2C_NUM_0;
    int _sda_pin;
    int _scl_pin;
    uint32_t _frequency;
    std::atomic<bool> _initialized{false};
};

extern TwoWire Wire;
