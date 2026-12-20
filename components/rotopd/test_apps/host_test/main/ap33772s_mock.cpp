#include "ap33772s_mock.h"

#include <cstring>

extern "C" {
#include "Mocki2c_master.h"
#include "Mockgpio.h"
}

namespace {

int s_dummy_bus = 0x1234;
int s_dummy_dev = 0x5678;

esp_err_t cb_new_bus(const i2c_master_bus_config_t *cfg, i2c_master_bus_handle_t *ret_handle, int) {
    return Ap33772sMock::instance().handleNewBus(cfg, ret_handle);
}
esp_err_t cb_del_bus(i2c_master_bus_handle_t handle, int) {
    return Ap33772sMock::instance().handleDelBus(handle);
}
esp_err_t cb_add_dev(i2c_master_bus_handle_t bus, const i2c_device_config_t *cfg, i2c_master_dev_handle_t *ret_dev, int) {
    return Ap33772sMock::instance().handleAddDev(bus, cfg, ret_dev);
}
esp_err_t cb_rm_dev(i2c_master_dev_handle_t dev, int) {
    return Ap33772sMock::instance().handleRmDev(dev);
}
esp_err_t cb_bus_reset(i2c_master_bus_handle_t bus, int) {
    return Ap33772sMock::instance().handleBusReset(bus);
}
esp_err_t cb_probe(i2c_master_bus_handle_t bus, uint16_t addr, int timeout_ms, int) {
    return Ap33772sMock::instance().handleProbe(bus, addr, timeout_ms);
}
esp_err_t cb_transmit(i2c_master_dev_handle_t dev, const uint8_t *buf, size_t size, int timeout_ms, int) {
    return Ap33772sMock::instance().handleTransmit(dev, buf, size, timeout_ms);
}
esp_err_t cb_receive(i2c_master_dev_handle_t dev, uint8_t *buf, size_t size, int timeout_ms, int) {
    return Ap33772sMock::instance().handleReceive(dev, buf, size, timeout_ms);
}
esp_err_t cb_txrx(i2c_master_dev_handle_t dev, const uint8_t *wbuf, size_t wsize, uint8_t *rbuf, size_t rsize, int timeout_ms, int) {
    return Ap33772sMock::instance().handleTransmitReceive(dev, wbuf, wsize, rbuf, rsize, timeout_ms);
}
esp_err_t cb_gpio_config(const gpio_config_t *cfg, int) {
    return Ap33772sMock::instance().handleGpioConfig(cfg);
}
esp_err_t cb_gpio_install_isr(int flags, int) {
    return Ap33772sMock::instance().handleGpioInstallIsr(flags);
}
esp_err_t cb_gpio_isr_add(gpio_num_t pin, gpio_isr_t handler, void *arg, int) {
    return Ap33772sMock::instance().handleGpioIsrAdd(pin, handler, arg);
}
esp_err_t cb_gpio_isr_rm(gpio_num_t pin, int) {
    return Ap33772sMock::instance().handleGpioIsrRemove(pin);
}
int cb_gpio_get_level(gpio_num_t pin, int) {
    return Ap33772sMock::instance().handleGpioGetLevel(pin);
}

} // namespace

Ap33772sMock &Ap33772sMock::instance() noexcept {
    static Ap33772sMock mock;
    return mock;
}

void Ap33772sMock::reset() {
    {
        std::lock_guard<std::mutex> lock(_mutex);
        _regs.fill(0);
        _voltage_raw = 0;
        _vreq_raw = 0;
        _ireq_raw = 0;
        _req_msg_raw = 0;
        _ntc_raw.fill(0);
        _src_pdos.fill(0);
        _active_reg = 0;
        _last_gpio_cfg = {};
        _isr_pin = GPIO_NUM_NC;
        _isr_handler = nullptr;
        _isr_arg = nullptr;
        _on_write = nullptr;

        // Default AP33772S power-on state: VOUT auto-connected at 5V (VSELMIN = 5000 mV)
        _regs[CMD_VSELMIN] = 25; // 5000 mV / 200 mV = 25
        _regs[CMD_SYSTEM]  = 0x12; // VOUT_CTL=ON (bit 1)
        _regs[CMD_OPMODE]  = std::to_underlying(Ap33772OpMode::PdMod);
    }
    _bus_reset_count.store(0);
    _tx_count.store(0);
    _rx_count.store(0);
    _fail_tx_remaining.store(0);
    _fail_write_remaining.store(0);
    _fail_rx_remaining.store(0);
    _fail_probe.store(false);
    _fail_reset.store(false);
    _fail_new_bus.store(false);
    _fail_add_dev.store(false);
    _fail_gpio_cfg.store(false);
    _fail_gpio_install_isr.store(false);
    _fail_gpio_isr_add.store(false);
    _gpio_level.store(0);
    _ignore_write_reg.store(-1);
    _system_write_count.store(0);
    _last_system_write.store(0);
    _last_req_msg.store(0);

    Mocki2c_master_Init();
    Mockgpio_Init();
    installCallbacks();
}

void Ap33772sMock::installCallbacks() {
    i2c_new_master_bus_StubWithCallback(cb_new_bus);
    i2c_del_master_bus_StubWithCallback(cb_del_bus);
    i2c_master_bus_add_device_StubWithCallback(cb_add_dev);
    i2c_master_bus_rm_device_StubWithCallback(cb_rm_dev);
    i2c_master_bus_reset_StubWithCallback(cb_bus_reset);
    i2c_master_probe_StubWithCallback(cb_probe);
    i2c_master_transmit_StubWithCallback(cb_transmit);
    i2c_master_receive_StubWithCallback(cb_receive);
    i2c_master_transmit_receive_StubWithCallback(cb_txrx);

    gpio_config_StubWithCallback(cb_gpio_config);
    gpio_install_isr_service_StubWithCallback(cb_gpio_install_isr);
    gpio_isr_handler_add_StubWithCallback(cb_gpio_isr_add);
    gpio_isr_handler_remove_StubWithCallback(cb_gpio_isr_rm);
    gpio_get_level_StubWithCallback(cb_gpio_get_level);
}

void Ap33772sMock::setWriteCallback(WriteCallback cb) {
    std::lock_guard<std::mutex> lock(_mutex);
    _on_write = std::move(cb);
}

int Ap33772sMock::gpioIsrConfigured() const noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    return _isr_handler != nullptr ? 1 : 0;
}

gpio_num_t Ap33772sMock::gpioIsrPin() const noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    return _isr_pin;
}

gpio_config_t Ap33772sMock::lastGpioConfig() const noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    return _last_gpio_cfg;
}

void Ap33772sMock::setReg8(uint8_t reg, uint8_t val) noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    _regs[reg] = val;
}
uint8_t Ap33772sMock::getReg8(uint8_t reg) const noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    return _regs[reg];
}

void Ap33772sMock::setReg16(uint8_t reg, uint16_t val) noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    _regs[reg] = static_cast<uint8_t>(val & 0xFFu);
    _regs[static_cast<uint8_t>(reg + 1u)] = static_cast<uint8_t>((val >> 8) & 0xFFu);
}

uint16_t Ap33772sMock::getReg16(uint8_t reg) const noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    return static_cast<uint16_t>(_regs[reg]) |
           (static_cast<uint16_t>(_regs[static_cast<uint8_t>(reg + 1u)]) << 8);
}

void Ap33772sMock::setPdoRaw(int pdo_index, uint16_t raw) noexcept {
    if (pdo_index < 1 || pdo_index > static_cast<int>(MAX_PDO_ENTRIES)) return;
    std::lock_guard<std::mutex> lock(_mutex);
    _src_pdos[static_cast<size_t>(pdo_index - 1)] = raw;
}

void Ap33772sMock::clearPdos() noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    _src_pdos.fill(0);
}

void Ap33772sMock::setVoltageMv(uint32_t mv) noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    _voltage_raw = static_cast<uint16_t>(mv / 80u);
}
void Ap33772sMock::setVreqMv(uint32_t mv) noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    _vreq_raw = static_cast<uint16_t>(mv / 50u);
}
void Ap33772sMock::setCurrentMa(uint32_t ma) noexcept { setReg8(CMD_CURRENT, static_cast<uint8_t>(ma / 24u)); }
void Ap33772sMock::setIreqMa(uint32_t ma) noexcept {
    std::lock_guard<std::mutex> lock(_mutex);
    _ireq_raw = static_cast<uint16_t>(ma / 10u);
}
void Ap33772sMock::setTempC(uint8_t temp_c) noexcept   { setReg8(CMD_TEMP, temp_c); }
void Ap33772sMock::setMsgResult(uint8_t rlt) noexcept  { setReg8(CMD_PD_MSGRLT, rlt); }
void Ap33772sMock::setStatus(uint8_t bits) noexcept    { setReg8(CMD_STATUS, bits); }
void Ap33772sMock::setOpMode(uint8_t opmode) noexcept  { setReg8(CMD_OPMODE, opmode); }

void Ap33772sMock::loadStandardCharger() noexcept {
    clearPdos();
    setPdoRaw(1, makePdo(true, false, 8,  0, 50));   // 5V @ 3A Fixed
    setPdoRaw(2, makePdo(true, false, 8,  0, 90));   // 9V @ 3A Fixed
    setPdoRaw(3, makePdo(true, false, 8,  0, 150));  // 15V @ 3A Fixed
    setPdoRaw(4, makePdo(true, false, 15, 0, 200));  // 20V @ 5A Fixed
    setPdoRaw(5, makePdo(true, true,  8,  1, 210));  // 3.3-21V @ 3A PPS
    setPdoRaw(8, makePdo(true, true,  15, 1, 140));  // 15-28V @ 5A EPR AVS
}

void Ap33772sMock::raiseInterrupt(uint8_t status_bits) {
    gpio_isr_t handler = nullptr;
    void *arg = nullptr;
    {
        std::lock_guard<std::mutex> lock(_mutex);
        _regs[CMD_STATUS] |= status_bits;
        handler = _isr_handler;
        arg = _isr_arg;
    }
    if (handler != nullptr) {
        handler(arg);
    }
}

void Ap33772sMock::applyRegisterWrite(uint8_t reg, std::span<const uint8_t> data) {
    WriteCallback cb_copy;
    {
        std::lock_guard<std::mutex> lock(_mutex);
        if (_ignore_write_reg.load() == static_cast<int>(reg)) {
            return; // Simulate corrupted/ignored write for readback verification tests
        }
        if (reg == CMD_PD_REQMSG && data.size() >= 2) {
            _req_msg_raw = static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8);
            _last_req_msg.store(_req_msg_raw);
        } else if (reg >= CMD_TR25 && reg <= CMD_TR100 && data.size() >= 2) {
            _ntc_raw[static_cast<size_t>(reg - CMD_TR25)] =
                static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8);
        } else {
            for (size_t i = 0; i < data.size(); ++i) {
                _regs[static_cast<uint8_t>(reg + i)] = data[i];
            }
        }
        if (reg == CMD_SYSTEM && !data.empty()) {
            _system_write_count.fetch_add(1);
            _last_system_write.store(data[0]);
        }
        cb_copy = _on_write;
    }
    if (cb_copy) {
        cb_copy(reg, data);
    }
}

void Ap33772sMock::readRegisters(uint8_t reg, std::span<uint8_t> out) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (reg == CMD_SRCPDO) {
        for (size_t i = 0; i < MAX_PDO_ENTRIES && (i * 2 + 1) < out.size(); ++i) {
            out[i * 2] = static_cast<uint8_t>(_src_pdos[i] & 0xFFu);
            out[i * 2 + 1] = static_cast<uint8_t>((_src_pdos[i] >> 8) & 0xFFu);
        }
        return;
    }
    if (reg == CMD_VOLTAGE && out.size() >= 2) {
        out[0] = static_cast<uint8_t>(_voltage_raw & 0xFFu);
        out[1] = static_cast<uint8_t>((_voltage_raw >> 8) & 0xFFu);
        return;
    }
    if (reg == CMD_VREQ && out.size() >= 2) {
        out[0] = static_cast<uint8_t>(_vreq_raw & 0xFFu);
        out[1] = static_cast<uint8_t>((_vreq_raw >> 8) & 0xFFu);
        return;
    }
    if (reg == CMD_IREQ && out.size() >= 2) {
        out[0] = static_cast<uint8_t>(_ireq_raw & 0xFFu);
        out[1] = static_cast<uint8_t>((_ireq_raw >> 8) & 0xFFu);
        return;
    }
    if (reg == CMD_PD_REQMSG && out.size() >= 2) {
        out[0] = static_cast<uint8_t>(_req_msg_raw & 0xFFu);
        out[1] = static_cast<uint8_t>((_req_msg_raw >> 8) & 0xFFu);
        return;
    }
    if (reg >= CMD_TR25 && reg <= CMD_TR100 && out.size() >= 2) {
        const uint16_t ntc = _ntc_raw[static_cast<size_t>(reg - CMD_TR25)];
        out[0] = static_cast<uint8_t>(ntc & 0xFFu);
        out[1] = static_cast<uint8_t>((ntc >> 8) & 0xFFu);
        return;
    }
    for (size_t i = 0; i < out.size(); ++i) {
        const uint8_t addr = static_cast<uint8_t>(reg + i);
        out[i] = _regs[addr];
        // AP33772S STATUS register is clear-on-read
        if (addr == CMD_STATUS) {
            _regs[CMD_STATUS] = 0;
        }
    }
}

esp_err_t Ap33772sMock::handleNewBus(const i2c_master_bus_config_t *, i2c_master_bus_handle_t *ret_handle) {
    if (_fail_new_bus.load()) return ESP_FAIL;
    *ret_handle = reinterpret_cast<i2c_master_bus_handle_t>(&s_dummy_bus);
    return ESP_OK;
}
esp_err_t Ap33772sMock::handleDelBus(i2c_master_bus_handle_t) { return ESP_OK; }
esp_err_t Ap33772sMock::handleAddDev(i2c_master_bus_handle_t, const i2c_device_config_t *, i2c_master_dev_handle_t *ret_dev) {
    if (_fail_add_dev.load()) return ESP_FAIL;
    *ret_dev = reinterpret_cast<i2c_master_dev_handle_t>(&s_dummy_dev);
    return ESP_OK;
}
esp_err_t Ap33772sMock::handleRmDev(i2c_master_dev_handle_t) { return ESP_OK; }
esp_err_t Ap33772sMock::handleBusReset(i2c_master_bus_handle_t) {
    _bus_reset_count.fetch_add(1);
    return _fail_reset.load() ? ESP_FAIL : ESP_OK;
}
esp_err_t Ap33772sMock::handleProbe(i2c_master_bus_handle_t, uint16_t addr, int) {
    if (_fail_probe.load()) return ESP_ERR_NOT_FOUND;
    return (addr == AP33772S_ADDRESS) ? ESP_OK : ESP_ERR_NOT_FOUND;
}
esp_err_t Ap33772sMock::handleTransmit(i2c_master_dev_handle_t, const uint8_t *buf, size_t size, int) {
    _tx_count.fetch_add(1);
    int tx_rem = _fail_tx_remaining.load();
    while (tx_rem > 0) {
        if (_fail_tx_remaining.compare_exchange_weak(tx_rem, tx_rem - 1)) {
            return ESP_ERR_TIMEOUT;
        }
    }
    int wr_rem = _fail_write_remaining.load();
    while (wr_rem > 0) {
        if (_fail_write_remaining.compare_exchange_weak(wr_rem, wr_rem - 1)) {
            return ESP_ERR_TIMEOUT;
        }
    }
    if (size >= 1) {
        _active_reg = buf[0];
        if (size > 1) {
            applyRegisterWrite(buf[0], std::span<const uint8_t>(buf + 1, size - 1));
        }
    }
    return ESP_OK;
}
esp_err_t Ap33772sMock::handleReceive(i2c_master_dev_handle_t, uint8_t *buf, size_t size, int) {
    _rx_count.fetch_add(1);
    int rx_rem = _fail_rx_remaining.load();
    while (rx_rem > 0) {
        if (_fail_rx_remaining.compare_exchange_weak(rx_rem, rx_rem - 1)) {
            return ESP_ERR_TIMEOUT;
        }
    }
    readRegisters(_active_reg, std::span<uint8_t>(buf, size));
    return ESP_OK;
}
esp_err_t Ap33772sMock::handleTransmitReceive(i2c_master_dev_handle_t, const uint8_t *wbuf, size_t wsize, uint8_t *rbuf, size_t rsize, int) {
    _tx_count.fetch_add(1);
    _rx_count.fetch_add(1);
    int tx_rem = _fail_tx_remaining.load();
    while (tx_rem > 0) {
        if (_fail_tx_remaining.compare_exchange_weak(tx_rem, tx_rem - 1)) {
            return ESP_ERR_TIMEOUT;
        }
    }
    int rx_rem = _fail_rx_remaining.load();
    while (rx_rem > 0) {
        if (_fail_rx_remaining.compare_exchange_weak(rx_rem, rx_rem - 1)) {
            return ESP_ERR_TIMEOUT;
        }
    }
    if (wsize >= 1) {
        _active_reg = wbuf[0];
    }
    readRegisters(_active_reg, std::span<uint8_t>(rbuf, rsize));
    return ESP_OK;
}
esp_err_t Ap33772sMock::handleGpioConfig(const gpio_config_t *cfg) {
    if (_fail_gpio_cfg.load()) return ESP_FAIL;
    std::lock_guard<std::mutex> lock(_mutex);
    if (cfg) _last_gpio_cfg = *cfg;
    return ESP_OK;
}
esp_err_t Ap33772sMock::handleGpioInstallIsr(int) {
    return _fail_gpio_install_isr.load() ? ESP_FAIL : ESP_OK;
}
esp_err_t Ap33772sMock::handleGpioIsrAdd(gpio_num_t gpio_num, gpio_isr_t isr_handler, void *args) {
    if (_fail_gpio_isr_add.load()) return ESP_FAIL;
    std::lock_guard<std::mutex> lock(_mutex);
    _isr_pin = gpio_num;
    _isr_handler = isr_handler;
    _isr_arg = args;
    return ESP_OK;
}
esp_err_t Ap33772sMock::handleGpioIsrRemove(gpio_num_t) {
    std::lock_guard<std::mutex> lock(_mutex);
    _isr_handler = nullptr;
    _isr_arg = nullptr;
    return ESP_OK;
}
int Ap33772sMock::handleGpioGetLevel(gpio_num_t) { return _gpio_level.load(); }

// ESP-IDF's linux target does not compile task_wdt.c into esp_system.
extern "C" {
#include "esp_task_wdt.h"
esp_err_t esp_task_wdt_add(TaskHandle_t) { return ESP_OK; }
esp_err_t esp_task_wdt_delete(TaskHandle_t) { return ESP_OK; }
esp_err_t esp_task_wdt_reset(void) { return ESP_OK; }
esp_err_t esp_task_wdt_status(TaskHandle_t) { return ESP_OK; }
}
