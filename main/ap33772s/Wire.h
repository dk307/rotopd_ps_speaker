#pragma once

#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <array>
#include <span>
#include <string_view>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"

// Modern C++ type alias for Arduino compatibility
using byte = uint8_t;

inline void delay(const uint32_t ms) noexcept {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

[[nodiscard]] inline uint32_t millis() noexcept {
    return static_cast<uint32_t>(esp_timer_get_time() / 1'000ULL);
}

// Minimal modern Arduino Serial emulator for library debug logs
class HardwareSerial {
public:
    void print(const std::string_view s) { std::printf("%.*s", static_cast<int>(s.size()), s.data()); }
    void print(const int val) { std::printf("%d", val); }
    void print(const unsigned int val) { std::printf("%u", val); }
    void print(const long val) { std::printf("%ld", val); }
    void print(const unsigned long val) { std::printf("%lu", val); }
    void print(const float val, const int prec = 2) { std::printf("%.*f", prec, val); }
    void println(const std::string_view s) { std::printf("%.*s\n", static_cast<int>(s.size()), s.data()); }
    void println(const int val) { std::printf("%d\n", val); }
    void println(const unsigned int val) { std::printf("%u\n", val); }
    void println(const long val) { std::printf("%ld\n", val); }
    void println(const unsigned long val) { std::printf("%lu\n", val); }
    void println(const float val, const int prec = 2) { std::printf("%.*f\n", prec, val); }
    void println() { std::printf("\n"); }

    size_t write(const char c) { std::putchar(c); return 1; }
    size_t write(const uint8_t c) { std::putchar(static_cast<char>(c)); return 1; }
    size_t write(const uint8_t *buffer, const size_t size) {
        if (!buffer) return 0;
        for (size_t i = 0; i < size; ++i) {
            std::putchar(static_cast<char>(buffer[i]));
        }
        return size;
    }
    size_t write(const std::span<const uint8_t> buffer) {
        for (const uint8_t b : buffer) {
            std::putchar(static_cast<char>(b));
        }
        return buffer.size();
    }

    template<typename... Args>
    void printf(const char *fmt, Args&&... args) {
        std::printf(fmt, std::forward<Args>(args)...);
    }
};

extern HardwareSerial Serial;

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
    [[nodiscard]] bool isInitialized() const noexcept { return _initialized; }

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
    bool _initialized = false;
};

extern TwoWire Wire;
