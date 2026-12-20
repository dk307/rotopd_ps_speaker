#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <span>

#include "AP33772S.h"
#include "driver/gpio.h"

/**
 * @brief Lightweight AP33772S register-map simulator attached to CMock callbacks
 *        for esp_driver_i2c (i2c_master.h) and esp_driver_gpio (gpio.h).
 *
 * Models the ~80 lines of real AP33772S hardware behavior:
 *   - 256-byte register bank with CMD_STATUS auto-clear-on-read
 *   - 13 little-endian 16-bit PDO entries at CMD_SRCPDO (0x20..0x39)
 *   - Voltage (80 mV/LSB), Current (24 mA/LSB), VREQ (50 mV/LSB), IREQ (10 mA/LSB)
 *   - Active-HIGH GPIO ISR capture & injection
 *   - I2C error & bus-reset tracking
 */
class Ap33772sMock {
public:
    using WriteCallback = std::function<void(uint8_t reg, std::span<const uint8_t> data)>;

    static Ap33772sMock &instance() noexcept;

    /** @brief Reset register bank, counters, and install CMock stub callbacks. */
    void reset();

    // --- Raw register helpers ---
    void setReg8(uint8_t reg, uint8_t val) noexcept;
    [[nodiscard]] uint8_t getReg8(uint8_t reg) const noexcept;
    void setReg16(uint8_t reg, uint16_t val) noexcept;
    [[nodiscard]] uint16_t getReg16(uint8_t reg) const noexcept;

    // --- AP33772S semantic helpers ---
    static constexpr uint16_t makePdo(
        bool detect,
        bool is_apdo,
        uint8_t cur_idx,
        uint8_t vmin_or_peak,
        uint8_t vmax) noexcept
    {
        return static_cast<uint16_t>(
            ((detect ? 1u : 0u) << 15) |
            ((is_apdo ? 1u : 0u) << 14) |
            ((cur_idx & 0x0Fu) << 10) |
            ((vmin_or_peak & 0x03u) << 8) |
            (vmax & 0xFFu)
        );
    }

    void setPdoRaw(int pdo_index, uint16_t raw) noexcept;
    void clearPdos() noexcept;
    void setVoltageMv(uint32_t mv) noexcept;
    void setVreqMv(uint32_t mv) noexcept;
    void setCurrentMa(uint32_t ma) noexcept;
    void setIreqMa(uint32_t ma) noexcept;
    void setTempC(uint8_t temp_c) noexcept;
    void setMsgResult(uint8_t rlt) noexcept;
    void setStatus(uint8_t status_bits) noexcept;
    void setOpMode(uint8_t opmode) noexcept;
    void loadStandardCharger() noexcept;

    // --- Hardware interrupt simulation ---
    void raiseInterrupt(uint8_t status_bits);

    // --- Fault & error injection ---
    void setWriteCallback(WriteCallback cb);
    void setFailNextTransmit(int count) noexcept { _fail_tx_remaining.store(count); }
    void setFailNextWrite(int count) noexcept { _fail_write_remaining.store(count); }
    void setFailNextReceive(int count) noexcept { _fail_rx_remaining.store(count); }
    void setFailProbe(bool fail) noexcept { _fail_probe.store(fail); }
    void setFailBusReset(bool fail) noexcept { _fail_reset.store(fail); }
    void setFailNewBus(bool fail) noexcept { _fail_new_bus.store(fail); }
    void setFailAddDev(bool fail) noexcept { _fail_add_dev.store(fail); }
    void setFailGpioConfig(bool fail) noexcept { _fail_gpio_cfg.store(fail); }
    void setFailGpioInstallIsr(bool fail) noexcept { _fail_gpio_install_isr.store(fail); }
    void setFailGpioIsrAdd(bool fail) noexcept { _fail_gpio_isr_add.store(fail); }
    void setGpioLevel(int level) noexcept { _gpio_level.store(level); }
    void setIgnoreWriteReg(int reg) noexcept { _ignore_write_reg.store(reg); }

    // --- Observability ---
    [[nodiscard]] int busResetCount() const noexcept { return _bus_reset_count.load(); }
    [[nodiscard]] int transmitCount() const noexcept { return _tx_count.load(); }
    [[nodiscard]] int receiveCount() const noexcept { return _rx_count.load(); }
    [[nodiscard]] int gpioIsrConfigured() const noexcept;
    [[nodiscard]] gpio_num_t gpioIsrPin() const noexcept;
    [[nodiscard]] gpio_config_t lastGpioConfig() const noexcept;
    [[nodiscard]] uint32_t systemWriteCount() const noexcept { return _system_write_count.load(); }
    [[nodiscard]] uint8_t lastSystemWrite() const noexcept { return _last_system_write.load(); }
    [[nodiscard]] uint16_t lastReqMsg() const noexcept { return _last_req_msg.load(); }

    // --- CMock callback trampolines (internal) ---
    esp_err_t handleNewBus(const i2c_master_bus_config_t *cfg, i2c_master_bus_handle_t *ret_handle);
    esp_err_t handleDelBus(i2c_master_bus_handle_t handle);
    esp_err_t handleAddDev(i2c_master_bus_handle_t bus, const i2c_device_config_t *cfg, i2c_master_dev_handle_t *ret_dev);
    esp_err_t handleRmDev(i2c_master_dev_handle_t dev);
    esp_err_t handleBusReset(i2c_master_bus_handle_t bus);
    esp_err_t handleProbe(i2c_master_bus_handle_t bus, uint16_t addr, int timeout_ms);
    esp_err_t handleTransmit(i2c_master_dev_handle_t dev, const uint8_t *buf, size_t size, int timeout_ms);
    esp_err_t handleReceive(i2c_master_dev_handle_t dev, uint8_t *buf, size_t size, int timeout_ms);
    esp_err_t handleTransmitReceive(i2c_master_dev_handle_t dev, const uint8_t *wbuf, size_t wsize, uint8_t *rbuf, size_t rsize, int timeout_ms);
    esp_err_t handleGpioConfig(const gpio_config_t *cfg);
    esp_err_t handleGpioInstallIsr(int intr_alloc_flags);
    esp_err_t handleGpioIsrAdd(gpio_num_t gpio_num, gpio_isr_t isr_handler, void *args);
    esp_err_t handleGpioIsrRemove(gpio_num_t gpio_num);
    int handleGpioGetLevel(gpio_num_t gpio_num);

private:
    Ap33772sMock() = default;
    void installCallbacks();
    void applyRegisterWrite(uint8_t reg, std::span<const uint8_t> data);
    void readRegisters(uint8_t reg, std::span<uint8_t> out);

    mutable std::mutex _mutex;
    mutable std::mutex _cb_mutex; // Serializes callback replacement with in-flight invocation
    std::array<uint8_t, 256> _regs{};
    // AP33772S multi-byte command registers share adjacent command IDs (e.g. 0x11 VOLTAGE, 0x12 CURRENT)
    // and therefore occupy distinct logical storage, not overlapping byte offsets.
    uint16_t _voltage_raw = 0;
    uint16_t _vreq_raw = 0;
    uint16_t _ireq_raw = 0;
    uint16_t _req_msg_raw = 0;
    std::array<uint16_t, 4> _ntc_raw{}; // Separate 16-bit registers: CMD_TR25 (0x0C)..CMD_TR100 (0x0F)
    std::array<uint16_t, MAX_PDO_ENTRIES> _src_pdos{};
    std::atomic<uint8_t> _active_reg{0};

    std::atomic<int> _bus_reset_count{0};
    std::atomic<int> _tx_count{0};
    std::atomic<int> _rx_count{0};
    std::atomic<int> _fail_tx_remaining{0};
    std::atomic<int> _fail_write_remaining{0};
    std::atomic<int> _fail_rx_remaining{0};
    std::atomic<bool> _fail_probe{false};
    std::atomic<bool> _fail_reset{false};
    std::atomic<bool> _fail_new_bus{false};
    std::atomic<bool> _fail_add_dev{false};
    std::atomic<bool> _fail_gpio_cfg{false};
    std::atomic<bool> _fail_gpio_install_isr{false};
    std::atomic<bool> _fail_gpio_isr_add{false};
    std::atomic<int> _gpio_level{0};
    std::atomic<int> _ignore_write_reg{-1};
    std::atomic<uint32_t> _system_write_count{0};
    std::atomic<uint8_t> _last_system_write{0};
    std::atomic<uint16_t> _last_req_msg{0};

    gpio_config_t _last_gpio_cfg{};
    gpio_num_t _isr_pin = GPIO_NUM_NC;
    gpio_isr_t _isr_handler = nullptr;
    void *_isr_arg = nullptr;

    WriteCallback _on_write;
};
