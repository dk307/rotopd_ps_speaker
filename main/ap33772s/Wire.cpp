#include "Wire.h"
#include <cstring>
#include "driver/gpio.h"
#include "esp_log.h"
#include "../rotopd_config.h"

static const char *TAG = "WIRE";

HardwareSerial Serial;
TwoWire Wire;

TwoWire::TwoWire()
    : _port(ROTOPD_I2C_PORT),
      _sda_pin(ROTOPD_I2C_SDA_GPIO),
      _scl_pin(ROTOPD_I2C_SCL_GPIO),
      _frequency(ROTOPD_I2C_FREQ_HZ),
      _initialized(false)
{
    _dev_handles.fill(nullptr);
    _tx_buf.fill(0);
    _rx_buf.fill(0);
    _mutex = xSemaphoreCreateRecursiveMutexStatic(&_mutex_buf);
}

TwoWire::~TwoWire()
{
    lockBus();
    for (auto &handle : _dev_handles) {
        if (handle != nullptr) {
            i2c_master_bus_rm_device(handle);
            handle = nullptr;
        }
    }
    if (_bus_handle != nullptr) {
        i2c_del_master_bus(_bus_handle);
        _bus_handle = nullptr;
    }
    _initialized = false;
    unlockBus();

    if (_mutex) {
        vSemaphoreDelete(_mutex);
        _mutex = nullptr;
    }
}

void TwoWire::lockBus()
{
    if (_mutex) {
        xSemaphoreTakeRecursive(_mutex, portMAX_DELAY);
    }
}

void TwoWire::unlockBus()
{
    if (_mutex) {
        xSemaphoreGiveRecursive(_mutex);
    }
}

bool TwoWire::begin(const int sda, const int scl, const uint32_t frequency, const i2c_port_t port)
{
    lockBus();

    if (_initialized) {
        unlockBus();
        return true;
    }

    _port = port;
    if (sda >= 0) _sda_pin = sda;
    if (scl >= 0) _scl_pin = scl;
    if (frequency > 0) _frequency = frequency;

    i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port = _port;
    bus_config.sda_io_num = static_cast<gpio_num_t>(_sda_pin);
    bus_config.scl_io_num = static_cast<gpio_num_t>(_scl_pin);
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.intr_priority = 0;
    bus_config.trans_queue_depth = 0;
    bus_config.flags.enable_internal_pullup = 0; // External pull-ups installed on bus

    esp_err_t err = i2c_new_master_bus(&bus_config, &_bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C master bus: %s", esp_err_to_name(err));
        unlockBus();
        return false;
    }

    _initialized = true;
    ESP_LOGI(TAG, "I2C Master initialized: SDA=GPIO%d, SCL=GPIO%d @ %lu Hz", _sda_pin, _scl_pin, (unsigned long)_frequency);
    unlockBus();
    return true;
}

i2c_master_dev_handle_t TwoWire::getDeviceHandle(uint8_t address)
{
    uint8_t addr7 = address & 0x7F;
    if (_dev_handles[addr7] != nullptr) {
        return _dev_handles[addr7];
    }

    if (!_bus_handle) {
        ESP_LOGE(TAG, "I2C bus not initialized when adding device 0x%02X", address);
        return nullptr;
    }

    // AP33772S internal 8051 MCU stretches SCL during Type-C PD packet processing
    // and internal register/OTP operations (typically up to 10-15ms).
    constexpr uint32_t kI2cClockStretchTimeoutUs = 20000; // 20ms timeout

    i2c_device_config_t dev_config = {};
    dev_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_config.device_address = addr7;
    dev_config.scl_speed_hz = _frequency;
    dev_config.scl_wait_us = kI2cClockStretchTimeoutUs;

    esp_err_t err = i2c_master_bus_add_device(_bus_handle, &dev_config, &_dev_handles[addr7]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device 0x%02X: %s", address, esp_err_to_name(err));
        return nullptr;
    }

    return _dev_handles[addr7];
}

esp_err_t TwoWire::recoverBusLocked()
{
    if (!_bus_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    const esp_err_t err = i2c_master_bus_reset(_bus_handle);
    ESP_LOGW(TAG, "Executed i2c_master_bus_reset(): %s", esp_err_to_name(err));
    return err;
}

void TwoWire::beginTransmission(uint8_t address)
{
    lockBus();
    if (_in_tx) {
        // Avoid leaking an extra recursive lock level if called twice without endTransmission()
        unlockBus();
    }
    _in_tx = true;
    _tx_address = address;
    _tx_len = 0;
}

size_t TwoWire::write(uint8_t data)
{
    if (_tx_len < _tx_buf.size()) {
        _tx_buf[_tx_len++] = data;
        return 1;
    }
    return 0;
}

size_t TwoWire::write(const uint8_t *data, size_t quantity)
{
    if (!data) return 0;
    return write(std::span<const uint8_t>(data, quantity));
}

size_t TwoWire::write(std::span<const uint8_t> data)
{
    size_t written = 0;
    for (const uint8_t byte_val : data) {
        if (_tx_len >= _tx_buf.size()) break;
        _tx_buf[_tx_len++] = byte_val;
        ++written;
    }
    return written;
}

uint8_t TwoWire::endTransmission(bool sendStop)
{
    (void)sendStop;
    lockBus();

    if (!_initialized) {
        begin();
    }

    i2c_master_dev_handle_t dev = getDeviceHandle(_tx_address);
    if (!dev) {
        if (_in_tx) {
            _in_tx = false;
            unlockBus();
        }
        unlockBus();
        return 2; // Address NACK / Device error
    }

    // Standard I2C transaction timeout waiting for transfer completion
    constexpr int kI2cTransactionTimeoutMs = 100;

    esp_err_t err = ESP_OK;
    if (_tx_len > 0) {
        err = i2c_master_transmit(dev, _tx_buf.data(), _tx_len, kI2cTransactionTimeoutMs);
        if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_STATE) {
            if (recoverBusLocked() == ESP_OK) {
                err = i2c_master_transmit(dev, _tx_buf.data(), _tx_len, kI2cTransactionTimeoutMs);
            }
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "I2C write to 0x%02X failed (%zu byte(s)): %s",
                     _tx_address & 0x7F, _tx_len, esp_err_to_name(err));
        }
    }

    if (_in_tx) {
        _in_tx = false;
        unlockBus();
    }
    unlockBus();
    return (err == ESP_OK) ? 0 : 4; // 0 = Success, 4 = Other error
}

uint8_t TwoWire::requestFrom(uint8_t address, size_t quantity, bool sendStop)
{
    (void)sendStop;
    lockBus();

    if (!_initialized) {
        begin();
    }

    _rx_index = 0;
    _rx_len = 0;

    i2c_master_dev_handle_t dev = getDeviceHandle(address);
    if (!dev) {
        unlockBus();
        return 0;
    }

    if (quantity > _rx_buf.size()) {
        quantity = _rx_buf.size();
    }

    // Standard I2C transaction timeout waiting for transfer completion
    constexpr int kI2cTransactionTimeoutMs = 100;

    esp_err_t err = i2c_master_receive(dev, _rx_buf.data(), quantity, kI2cTransactionTimeoutMs);
    if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_STATE) {
        if (recoverBusLocked() == ESP_OK) {
            err = i2c_master_receive(dev, _rx_buf.data(), quantity, kI2cTransactionTimeoutMs);
        }
    }
    if (err == ESP_OK) {
        _rx_len = quantity;
    } else {
        ESP_LOGE(TAG, "I2C read from 0x%02X failed (%zu byte(s)): %s",
                 address & 0x7F, quantity, esp_err_to_name(err));
    }

    unlockBus();
    return static_cast<uint8_t>(_rx_len);
}

int TwoWire::read()
{
    if (_rx_index < _rx_len) {
        return _rx_buf[_rx_index++];
    }
    return -1;
}

int TwoWire::available() const noexcept
{
    return static_cast<int>(_rx_len - _rx_index);
}

bool TwoWire::writeBytes(const uint8_t address, const std::span<const uint8_t> tx_data)
{
    if (tx_data.empty()) {
        return false;
    }

    lockBus();
    if (!_initialized) {
        begin();
    }

    const i2c_master_dev_handle_t dev = getDeviceHandle(address);
    if (!dev) {
        unlockBus();
        return false;
    }

    constexpr int kI2cTransactionTimeoutMs = 100;
    esp_err_t err = i2c_master_transmit(dev, tx_data.data(), tx_data.size(), kI2cTransactionTimeoutMs);
    if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_STATE) {
        if (recoverBusLocked() == ESP_OK) {
            err = i2c_master_transmit(dev, tx_data.data(), tx_data.size(), kI2cTransactionTimeoutMs);
        }
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C writeBytes to 0x%02X failed (%zu byte(s)): %s",
                 address & 0x7F, tx_data.size(), esp_err_to_name(err));
    }

    unlockBus();
    return (err == ESP_OK);
}

bool TwoWire::writeRead(const uint8_t address, const std::span<const uint8_t> tx_data, const std::span<uint8_t> rx_data)
{
    if (tx_data.empty() || rx_data.empty()) {
        return false;
    }

    lockBus();
    if (!_initialized) {
        begin();
    }

    const i2c_master_dev_handle_t dev = getDeviceHandle(address);
    if (!dev) {
        unlockBus();
        return false;
    }

    constexpr int kI2cTransactionTimeoutMs = 100;
    esp_err_t err = i2c_master_transmit_receive(
        dev,
        tx_data.data(), tx_data.size(),
        rx_data.data(), rx_data.size(),
        kI2cTransactionTimeoutMs
    );
    if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_STATE) {
        if (recoverBusLocked() == ESP_OK) {
            err = i2c_master_transmit_receive(
                dev,
                tx_data.data(), tx_data.size(),
                rx_data.data(), rx_data.size(),
                kI2cTransactionTimeoutMs
            );
        }
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C writeRead to 0x%02X failed (tx=%zu, rx=%zu): %s",
                 address & 0x7F, tx_data.size(), rx_data.size(), esp_err_to_name(err));
    }

    unlockBus();
    return (err == ESP_OK);
}

bool TwoWire::probe(const uint8_t address, const int timeout_ms)
{
    lockBus();
    if (!_initialized || !_bus_handle) {
        unlockBus();
        return false;
    }

    const uint8_t addr7 = address & 0x7F;
    const esp_err_t err = i2c_master_probe(_bus_handle, addr7, timeout_ms);
    if (err != ESP_OK) {
        const int sda_lvl = gpio_get_level(static_cast<gpio_num_t>(_sda_pin));
        const int scl_lvl = gpio_get_level(static_cast<gpio_num_t>(_scl_pin));
        ESP_LOGW(TAG, "I2C probe 0x%02X failed: %s (SDA GPIO%d=%d, SCL GPIO%d=%d)",
                 addr7, esp_err_to_name(err), _sda_pin, sda_lvl, _scl_pin, scl_lvl);
    }

    unlockBus();
    return (err == ESP_OK);
}

void TwoWire::scanBus()
{
    lockBus();
    if (!_initialized || !_bus_handle) {
        ESP_LOGW(TAG, "I2C scan skipped: bus not initialized.");
        unlockBus();
        return;
    }

    constexpr uint8_t kFirstValidAddr = 0x08;
    constexpr uint8_t kLastValidAddr  = 0x77;
    constexpr int kProbeTimeoutMs     = 20;

    const int sda_lvl = gpio_get_level(static_cast<gpio_num_t>(_sda_pin));
    const int scl_lvl = gpio_get_level(static_cast<gpio_num_t>(_scl_pin));
    ESP_LOGI(TAG, "Scanning I2C bus (SDA GPIO%d=%d, SCL GPIO%d=%d)...",
             _sda_pin, sda_lvl, _scl_pin, scl_lvl);

    int found = 0;
    for (uint8_t addr = kFirstValidAddr; addr <= kLastValidAddr; ++addr) {
        if (i2c_master_probe(_bus_handle, addr, kProbeTimeoutMs) == ESP_OK) {
            ESP_LOGI(TAG, "  -> Found I2C device at 0x%02X", addr);
            ++found;
        }
    }

    if (found == 0) {
        ESP_LOGW(TAG, "I2C scan complete: 0 devices found. Check wiring, pull-ups, +3.3V ref (J4 Pin 6), and board power.");
    } else {
        ESP_LOGI(TAG, "I2C scan complete: %d device(s) found.", found);
    }

    unlockBus();
}
