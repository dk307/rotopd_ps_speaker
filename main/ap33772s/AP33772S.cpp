#include "AP33772S.h"
#include <algorithm>
#include <array>
#include <span>
#include <utility>
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "AP33772S";

namespace {

[[nodiscard]] constexpr uint32_t packRdo(const uint8_t index, const uint8_t v_sel, const uint8_t i_sel) noexcept
{
    return (static_cast<uint32_t>(index) << 16) |
           (static_cast<uint32_t>(v_sel) << 8) |
           static_cast<uint32_t>(i_sel);
}

[[nodiscard]] constexpr std::array<uint8_t, 2> encodeRdoPayload(
    const uint8_t index,
    const uint8_t v_sel,
    const uint8_t i_sel) noexcept
{
    return {
        v_sel,
        static_cast<uint8_t>(((index & 0x0Fu) << 4) | (i_sel & 0x0Fu))
    };
}

[[nodiscard]] constexpr bool pdoDetected(const uint16_t raw) noexcept
{
    return ((raw >> 15) & 0x01u) != 0;
}

[[nodiscard]] constexpr bool pdoIsApdo(const uint16_t raw) noexcept
{
    return ((raw >> 14) & 0x01u) != 0;
}

[[nodiscard]] constexpr uint8_t pdoCurrentIndex(const uint16_t raw) noexcept
{
    return static_cast<uint8_t>((raw >> 10) & 0x0Fu);
}

[[nodiscard]] constexpr uint8_t pdoVminRaw(const uint16_t raw) noexcept
{
    return static_cast<uint8_t>((raw >> 8) & 0x03u);
}

[[nodiscard]] constexpr uint8_t pdoVmaxRaw(const uint16_t raw) noexcept
{
    return static_cast<uint8_t>(raw & 0xFFu);
}

[[nodiscard]] constexpr uint32_t decodeCurrentMa(const uint8_t cur_idx) noexcept
{
    if (cur_idx == 0) {
        return 1'000u;
    }
    if (cur_idx >= 15) {
        return 5'000u;
    }
    return static_cast<uint32_t>(1'250u + (cur_idx - 1u) * 250u);
}

} // namespace

AP33772S::AP33772S(TwoWire &wire) noexcept
    : _i2cPort(&wire)
{
}

void AP33772S::begin()
{
    (void)readSourceCapabilities();
}

bool AP33772S::readSourceCapabilities()
{
    std::array<uint8_t, 26> raw{};
    if (!i2c_read(AP33772S_ADDRESS, CMD_SRCPDO, raw)) {
        return false;
    }

    for (size_t i = 0; i < raw.size(); i += 2) {
        const size_t pdoIndex = i / 2;
        if (pdoIndex < _raw_pdos.size()) {
            _raw_pdos[pdoIndex] = static_cast<uint16_t>(raw[i]) |
                                  (static_cast<uint16_t>(raw[i + 1]) << 8);
        }
    }

    mapPPSAVSInfo();
    return true;
}

void AP33772S::displayProfiles() const
{
    ESP_LOGI(TAG, "Profile list detected:");
    for (size_t i = 0; i < _raw_pdos.size(); ++i) {
        displayPDOInfo(static_cast<int>(i + 1));
    }
}

bool AP33772S::reset()
{
    // Direct write to write-only CMD_PD_CMDMSG (0x32): 0x01 triggers USB-PD Hard Reset.
    // Note: Hard Reset cuts VBUS and power-cycles a VBUS-powered ESP32-S3.
    const std::array<uint8_t, 1> payload{ 0x01u };
    return i2c_write(AP33772S_ADDRESS, CMD_PD_CMDMSG, payload);
}

void AP33772S::displayPDOInfo(const int pdoIndex) const
{
    const auto entry = getPDOEntry(pdoIndex);
    if (!entry.has_value()) {
        return;
    }

    if (!entry->is_apdo) {
        ESP_LOGI(TAG, "  SRC_%s_PDO%d: Fixed %lu mV @ %lu mA",
                 entry->is_epr ? "EPR" : "SPR",
                 entry->index,
                 static_cast<unsigned long>(entry->max_mv),
                 static_cast<unsigned long>(entry->max_ma));
    } else {
        ESP_LOGI(TAG, "  SRC_%s_PDO%d: %s %lu - %lu mV @ %lu mA",
                 entry->is_epr ? "EPR" : "SPR",
                 entry->index,
                 entry->is_epr ? "AVS" : "PPS",
                 static_cast<unsigned long>(entry->min_mv),
                 static_cast<unsigned long>(entry->max_mv),
                 static_cast<unsigned long>(entry->max_ma));
    }
}

void AP33772S::mapPPSAVSInfo()
{
    _indexPPSUser = -1;
    _indexAVSUser = -1;
    for (int pdoNum = 1; pdoNum <= static_cast<int>(kMaxPdoEntries); ++pdoNum) {
        const auto entry = getPDOEntry(pdoNum);
        if (!entry.has_value() || !entry->is_apdo) {
            continue;
        }
        if (!entry->is_epr) {
            ESP_LOGD(TAG, "Found PPS profile at PDO #%d", pdoNum);
            _indexPPSUser = pdoNum;
        } else {
            ESP_LOGD(TAG, "Found AVS profile at PDO #%d", pdoNum);
            _indexAVSUser = pdoNum;
        }
    }
}

bool AP33772S::setFixPDO(const int pdoIndex, const uint32_t max_current_ma)
{
    const auto entry = getPDOEntry(pdoIndex);
    if (!entry.has_value() || entry->is_apdo || max_current_ma == 0) {
        return false;
    }

    // HARD SAFETY ENVELOPE: Never request a fixed PDO outside [9.0V, 24.0V]
    if (entry->max_mv < kSafeMinVoltageMv || entry->max_mv > kSafeMaxVoltageMv) {
        ESP_LOGW(TAG, "Fixed PDO voltage (%lu mV) out of safe bounds [9V, 24V]. Request rejected.",
                 static_cast<unsigned long>(entry->max_mv));
        return false;
    }

    const int cur_mapped = currentMap(max_current_ma);
    const uint8_t max_cur_idx = pdoCurrentIndex(_raw_pdos[static_cast<size_t>(pdoIndex - 1)]);
    if (cur_mapped < 0 || static_cast<uint8_t>(cur_mapped) > max_cur_idx) {
        ESP_LOGW(TAG, "Fixed PDO current (%lu mA) not in range.", static_cast<unsigned long>(max_current_ma));
        return false;
    }

    const auto payload = encodeRdoPayload(
        static_cast<uint8_t>(pdoIndex),
        0u,
        static_cast<uint8_t>(cur_mapped)
    );
    if (!i2c_write(AP33772S_ADDRESS, CMD_PD_REQMSG, payload)) {
        return false;
    }

    _active_avs_rdo.store(0);
    _active_pps_rdo.store(0);
    return true;
}

bool AP33772S::setPPSPDO(const int pdoIndex, const uint32_t target_voltage_mv, const uint32_t max_current_ma)
{
    const auto entry = getPDOEntry(pdoIndex);
    if (!entry.has_value() || entry->is_epr || !entry->is_apdo || max_current_ma == 0) {
        return false;
    }

    // HARD SAFETY ENVELOPE: Never request a PPS voltage outside [9.0V, 24.0V]
    if (target_voltage_mv < kSafeMinVoltageMv || target_voltage_mv > kSafeMaxVoltageMv) {
        ESP_LOGW(TAG, "PPS voltage (%lu mV) out of safe bounds [9V, 24V]. Request rejected.",
                 static_cast<unsigned long>(target_voltage_mv));
        return false;
    }

    if (target_voltage_mv < entry->min_mv || target_voltage_mv > entry->max_mv) {
        ESP_LOGW(TAG, "PPS voltage (%lu mV) outside PDO range [%lu, %lu].",
                 static_cast<unsigned long>(target_voltage_mv),
                 static_cast<unsigned long>(entry->min_mv),
                 static_cast<unsigned long>(entry->max_mv));
        return false;
    }

    const int cur_mapped = currentMap(max_current_ma);
    const uint8_t max_cur_idx = pdoCurrentIndex(_raw_pdos[static_cast<size_t>(pdoIndex - 1)]);
    if (cur_mapped < 0 || static_cast<uint8_t>(cur_mapped) > max_cur_idx) {
        ESP_LOGW(TAG, "PPS current (%lu mA) not in range.", static_cast<unsigned long>(max_current_ma));
        return false;
    }

    const uint8_t v_sel = static_cast<uint8_t>(target_voltage_mv / 100u);
    const uint8_t i_sel = static_cast<uint8_t>(cur_mapped);
    const auto payload = encodeRdoPayload(static_cast<uint8_t>(pdoIndex), v_sel, i_sel);
    if (!i2c_write(AP33772S_ADDRESS, CMD_PD_REQMSG, payload)) {
        return false;
    }

    _active_avs_rdo.store(0);
    _active_pps_rdo.store(packRdo(static_cast<uint8_t>(pdoIndex), v_sel, i_sel));
    return true;
}

bool AP33772S::setAVSPDO(const int pdoIndex, const uint32_t target_voltage_mv, const uint32_t max_current_ma)
{
    const auto entry = getPDOEntry(pdoIndex);
    if (!entry.has_value() || !entry->is_epr || !entry->is_apdo || max_current_ma == 0) {
        return false;
    }

    // HARD SAFETY ENVELOPE: Never request an AVS voltage outside [9.0V, 24.0V]
    if (target_voltage_mv < kSafeMinVoltageMv || target_voltage_mv > kSafeMaxVoltageMv) {
        ESP_LOGW(TAG, "AVS voltage (%lu mV) out of safe bounds [9V, 24V]. Request rejected.",
                 static_cast<unsigned long>(target_voltage_mv));
        return false;
    }

    // Enforce decoded PDO minimum (15,000 mV or 20,000 mV) and maximum
    if (target_voltage_mv < entry->min_mv || target_voltage_mv > entry->max_mv) {
        ESP_LOGW(TAG, "AVS voltage (%lu mV) not in PDO range [%lu, %lu].",
                 static_cast<unsigned long>(target_voltage_mv),
                 static_cast<unsigned long>(entry->min_mv),
                 static_cast<unsigned long>(entry->max_mv));
        return false;
    }

    const int cur_mapped = currentMap(max_current_ma);
    const uint8_t max_cur_idx = pdoCurrentIndex(_raw_pdos[static_cast<size_t>(pdoIndex - 1)]);
    if (cur_mapped < 0 || static_cast<uint8_t>(cur_mapped) > max_cur_idx) {
        ESP_LOGW(TAG, "AVS current (%lu mA) not in range.", static_cast<unsigned long>(max_current_ma));
        return false;
    }

    const uint8_t v_sel = static_cast<uint8_t>(target_voltage_mv / 200u);
    const uint8_t i_sel = static_cast<uint8_t>(cur_mapped);
    const auto payload = encodeRdoPayload(static_cast<uint8_t>(pdoIndex), v_sel, i_sel);
    if (!i2c_write(AP33772S_ADDRESS, CMD_PD_REQMSG, payload)) {
        return false;
    }

    _active_pps_rdo.store(0);
    _active_avs_rdo.store(packRdo(static_cast<uint8_t>(pdoIndex), v_sel, i_sel));
    return true;
}

bool AP33772S::setNTC(const uint16_t tr25, const uint16_t tr50, const uint16_t tr75, const uint16_t tr100)
{
    constexpr uint32_t kNtcWriteDelayUs = 5'000;

    const auto read_u16 = [this](const uint8_t reg) -> std::optional<uint16_t> {
        std::array<uint8_t, 2> raw{};
        if (!i2c_read(AP33772S_ADDRESS, reg, raw)) {
            return std::nullopt;
        }
        return static_cast<uint16_t>(raw[0]) | (static_cast<uint16_t>(raw[1]) << 8);
    };

    const auto write_if_needed = [&](const uint8_t reg, const uint16_t target, const bool wait_after) -> bool {
        if (const auto cur = read_u16(reg); cur.has_value() && *cur == target) {
            return true;
        }
        const std::array<uint8_t, 2> payload{
            static_cast<uint8_t>(target & 0xFFu),
            static_cast<uint8_t>((target >> 8) & 0xFFu)
        };
        if (!i2c_write(AP33772S_ADDRESS, reg, payload)) {
            return false;
        }
        if (wait_after) {
            // Exact 5 ms datasheet programming cycle (avoids 0-tick truncation at 100 Hz)
            esp_rom_delay_us(kNtcWriteDelayUs);
        }
        return true;
    };

    return write_if_needed(CMD_TR25, tr25, true) &&
           write_if_needed(CMD_TR50, tr50, true) &&
           write_if_needed(CMD_TR75, tr75, true) &&
           write_if_needed(CMD_TR100, tr100, false);
}

std::optional<int> AP33772S::tryReadTemp()
{
    return tryReadU8(CMD_TEMP).transform([](const uint8_t v) { return static_cast<int>(v); });
}

int AP33772S::readTemp()
{
    return tryReadTemp().value_or(0);
}

std::optional<uint32_t> AP33772S::tryReadVoltage()
{
    return tryReadU16(CMD_VOLTAGE).transform([](const uint16_t v) { return static_cast<uint32_t>(v) * 80u; });
}

int AP33772S::readVoltage()
{
    return static_cast<int>(tryReadVoltage().value_or(0));
}

std::optional<uint32_t> AP33772S::tryReadCurrent()
{
    return tryReadU8(CMD_CURRENT).transform([](const uint8_t v) { return static_cast<uint32_t>(v) * 24u; });
}

int AP33772S::readCurrent()
{
    return static_cast<int>(tryReadCurrent().value_or(0));
}

std::optional<uint32_t> AP33772S::tryReadVREQ()
{
    return tryReadU16(CMD_VREQ).transform([](const uint16_t v) { return static_cast<uint32_t>(v) * 50u; });
}

int AP33772S::readVREQ()
{
    return static_cast<int>(tryReadVREQ().value_or(0));
}

std::optional<uint32_t> AP33772S::tryReadIREQ()
{
    return tryReadU16(CMD_IREQ).transform([](const uint16_t v) { return static_cast<uint32_t>(v) * 10u; });
}

int AP33772S::readIREQ()
{
    return static_cast<int>(tryReadIREQ().value_or(0));
}

std::optional<uint32_t> AP33772S::tryReadVSELMIN()
{
    return tryReadU8(CMD_VSELMIN).transform([](const uint8_t v) { return static_cast<uint32_t>(v) * 200u; });
}

int AP33772S::readVSELMIN()
{
    return static_cast<int>(tryReadVSELMIN().value_or(0));
}

bool AP33772S::setVSELMIN(const uint32_t voltage_mv)
{
    // HARD SILICON GUARD: VSELMIN can NEVER be set below 9.0V (9000 mV) or above 24.0V
    const uint32_t clamped = std::clamp(voltage_mv, kSafeMinVoltageMv, kSafeMaxVoltageMv);
    const uint8_t reg_val = static_cast<uint8_t>(std::clamp<uint32_t>(clamped / 200u, 1u, 255u));
    const std::array<uint8_t, 1> payload{ reg_val };
    return i2c_write(AP33772S_ADDRESS, CMD_VSELMIN, payload);
}

int AP33772S::readUVPTHR()
{
    std::array<uint8_t, 1> raw{};
    if (!i2c_read(AP33772S_ADDRESS, CMD_UVPTHR, raw)) {
        return -1;
    }
    switch (raw[0]) {
        case 1: return 80;
        case 2: return 75;
        case 3: return 70;
        default: return -1;
    }
}

bool AP33772S::setUVPTHR(const uint32_t percent)
{
    uint8_t code = 0;
    switch (percent) {
        case 80: code = 1; break;
        case 75: code = 2; break;
        case 70: code = 3; break;
        default: return false;
    }
    const std::array<uint8_t, 1> payload{ code };
    return i2c_write(AP33772S_ADDRESS, CMD_UVPTHR, payload);
}

int AP33772S::readOVPTHR()
{
    std::array<uint8_t, 1> raw{};
    if (!i2c_read(AP33772S_ADDRESS, CMD_OVPTHR, raw)) {
        return 0;
    }
    return static_cast<int>(raw[0] * 80);
}

bool AP33772S::setOVPTHR(const uint32_t offset_mv)
{
    // OVPTHR is an offset above VREQ in 80 mV steps (not an absolute voltage)
    constexpr uint32_t kMinOffsetMv = 800;
    constexpr uint32_t kMaxOffsetMv = 3'200;
    const uint32_t clamped = std::clamp(offset_mv, kMinOffsetMv, kMaxOffsetMv);
    const std::array<uint8_t, 1> payload{ static_cast<uint8_t>(clamped / 80u) };
    return i2c_write(AP33772S_ADDRESS, CMD_OVPTHR, payload);
}

int AP33772S::readOCPTHR()
{
    std::array<uint8_t, 1> raw{};
    if (!i2c_read(AP33772S_ADDRESS, CMD_OCPTHR, raw)) {
        return 0;
    }
    return static_cast<int>(raw[0] * 50);
}

bool AP33772S::setOCPTHR(const uint32_t current_ma)
{
    constexpr uint32_t kMaxOcpMa = 5'500;
    const uint32_t clamped = std::min(current_ma, kMaxOcpMa);
    const std::array<uint8_t, 1> payload{ static_cast<uint8_t>(std::clamp<uint32_t>(clamped / 50u, 0u, 255u)) };
    return i2c_write(AP33772S_ADDRESS, CMD_OCPTHR, payload);
}

int AP33772S::readOTPTHR()
{
    std::array<uint8_t, 1> raw{};
    if (!i2c_read(AP33772S_ADDRESS, CMD_OTPTHR, raw)) {
        return 0;
    }
    return static_cast<int>(raw[0]);
}

bool AP33772S::setOTPTHR(const uint32_t temp_c)
{
    constexpr uint32_t kMinOtpC = 40;
    constexpr uint32_t kMaxOtpC = 125;
    const uint32_t clamped = std::clamp(temp_c, kMinOtpC, kMaxOtpC);
    const std::array<uint8_t, 1> payload{ static_cast<uint8_t>(clamped) };
    return i2c_write(AP33772S_ADDRESS, CMD_OTPTHR, payload);
}

int AP33772S::readDRTHR()
{
    std::array<uint8_t, 1> raw{};
    if (!i2c_read(AP33772S_ADDRESS, CMD_DRTHR, raw)) {
        return 0;
    }
    return static_cast<int>(raw[0]);
}

bool AP33772S::setDRTHR(const uint32_t temp_c)
{
    constexpr uint32_t kMinDrC = 40;
    constexpr uint32_t kMaxDrC = 125;
    const uint32_t clamped = std::clamp(temp_c, kMinDrC, kMaxDrC);
    const std::array<uint8_t, 1> payload{ static_cast<uint8_t>(clamped) };
    return i2c_write(AP33772S_ADDRESS, CMD_DRTHR, payload);
}

int AP33772S::getPPSIndex() const noexcept
{
    return _indexPPSUser;
}

int AP33772S::getAVSIndex() const noexcept
{
    return _indexAVSUser;
}

int AP33772S::getNumPDO() const noexcept
{
    return static_cast<int>(std::ranges::count_if(_raw_pdos, [](const uint16_t raw) {
        return pdoDetected(raw);
    }));
}

std::optional<PDO_Entry> AP33772S::getPDOEntry(const int index) const noexcept
{
    if (index < 1 || index > static_cast<int>(_raw_pdos.size())) {
        return std::nullopt;
    }
    const uint16_t raw = _raw_pdos[static_cast<size_t>(index - 1)];
    if (!pdoDetected(raw)) {
        return std::nullopt;
    }

    const bool is_apdo = pdoIsApdo(raw);
    const uint8_t cur_idx = pdoCurrentIndex(raw);
    const uint8_t vmin_raw = pdoVminRaw(raw);
    const uint8_t vmax_raw = pdoVmaxRaw(raw);

    PDO_Entry entry{};
    entry.index = index;
    entry.is_epr = (index >= 8);
    entry.is_apdo = is_apdo;
    entry.max_ma = decodeCurrentMa(cur_idx);

    const uint32_t step_mv = entry.is_epr ? 200u : 100u;
    entry.max_mv = static_cast<uint32_t>(vmax_raw) * step_mv;

    if (!is_apdo) {
        entry.min_mv = entry.max_mv;
    } else if (entry.is_epr) {
        // EPR AVS: only 2-bit codes 1 (15 V) and 2 (20 V) are defined
        if (vmin_raw != 1 && vmin_raw != 2) {
            return std::nullopt;
        }
        entry.min_mv = (vmin_raw == 2) ? 20'000u : 15'000u;
    } else {
        // SPR PPS: only 2-bit codes 1 (3.3 V) and 2 (5.0 V) are defined
        if (vmin_raw != 1 && vmin_raw != 2) {
            return std::nullopt;
        }
        entry.min_mv = (vmin_raw == 2) ? 5'000u : 3'300u;
    }

    if (entry.max_mv == 0 || entry.max_mv < entry.min_mv) {
        return std::nullopt;
    }
    return entry;
}

bool AP33772S::getPDOEntry(const int index, PDO_Entry &entry) const noexcept
{
    const auto opt = getPDOEntry(index);
    if (!opt.has_value()) {
        return false;
    }
    entry = *opt;
    return true;
}

std::optional<uint8_t> AP33772S::tryReadMsgResult()
{
    return tryReadU8(CMD_PD_MSGRLT).transform([](const uint8_t v) { return static_cast<uint8_t>(v & 0x07u); });
}

uint8_t AP33772S::readMsgResult()
{
    return tryReadMsgResult().value_or(0);
}

bool AP33772S::refreshAVS()
{
    const uint32_t packed = _active_avs_rdo.load();
    const uint8_t index   = static_cast<uint8_t>((packed >> 16) & 0xFFu);
    const uint8_t v_sel   = static_cast<uint8_t>((packed >> 8) & 0xFFu);
    const uint8_t i_sel   = static_cast<uint8_t>(packed & 0xFFu);

    if (index < 8) {
        return false;
    }

    const uint32_t v_mv = static_cast<uint32_t>(v_sel) * 200u;
    // HARD SAFETY ENVELOPE: Never refresh an AVS voltage outside [9.0V, 24.0V]
    if (v_mv < kSafeMinVoltageMv || v_mv > kSafeMaxVoltageMv) {
        return false;
    }

    const auto payload = encodeRdoPayload(index, v_sel, i_sel);
    return i2c_write(AP33772S_ADDRESS, CMD_PD_REQMSG, payload);
}

bool AP33772S::refreshPPS()
{
    const uint32_t packed = _active_pps_rdo.load();
    const uint8_t index   = static_cast<uint8_t>((packed >> 16) & 0xFFu);
    const uint8_t v_sel   = static_cast<uint8_t>((packed >> 8) & 0xFFu);
    const uint8_t i_sel   = static_cast<uint8_t>(packed & 0xFFu);

    if (index < 1 || index >= 8) {
        return false;
    }

    const uint32_t v_mv = static_cast<uint32_t>(v_sel) * 100u;
    // HARD SAFETY ENVELOPE: Never refresh a PPS voltage outside [9.0V, 24.0V]
    if (v_mv < kSafeMinVoltageMv || v_mv > kSafeMaxVoltageMv) {
        return false;
    }

    const auto payload = encodeRdoPayload(index, v_sel, i_sel);
    return i2c_write(AP33772S_ADDRESS, CMD_PD_REQMSG, payload);
}

bool AP33772S::setOutput(const uint8_t flag)
{
    if (flag == 0) {
        const std::array<uint8_t, 1> off_cmd{ 0b00010001 }; // Force VOUT switch OFF
        return i2c_write(AP33772S_ADDRESS, CMD_SYSTEM, off_cmd);
    }
    if (flag == 1) {
        const auto v_req = tryReadVREQ();
        const auto v_out = tryReadVoltage();
        if (!v_req.has_value() || !v_out.has_value()) {
            ESP_LOGE(TAG, "Refusing VOUT ON: I2C read failed during pre-enable check.");
            return false;
        }

        const bool vreq_safe = (*v_req >= kSafeMinVoltageMv) && (*v_req <= kSafeMaxVoltageMv);
        const bool no_ovp    = (*v_out <= kSafeMaxVoltageMv + 1'500u);
        if (!vreq_safe || !no_ovp) {
            ESP_LOGE(TAG, "Refusing VOUT ON: VREQ=%lu mV or VOLTAGE=%lu mV violates [9V, 24V] envelope!",
                     static_cast<unsigned long>(*v_req),
                     static_cast<unsigned long>(*v_out));
            return false;
        }

        const std::array<uint8_t, 1> on_cmd{ 0b00010010 }; // Force VOUT switch ON
        return i2c_write(AP33772S_ADDRESS, CMD_SYSTEM, on_cmd);
    }
    return false;
}

bool AP33772S::setMask(const Ap33772Mask flag)
{
    return modifyRegisterBits(CMD_MASK, std::to_underlying(flag), 0);
}

bool AP33772S::clearMask(const Ap33772Mask flag)
{
    return modifyRegisterBits(CMD_MASK, 0, std::to_underlying(flag));
}

bool AP33772S::setConfig(const Ap33772Config flag)
{
    return modifyRegisterBits(CMD_CONFIG, std::to_underlying(flag), 0);
}

bool AP33772S::clearConfig(const Ap33772Config flag)
{
    return modifyRegisterBits(CMD_CONFIG, 0, std::to_underlying(flag));
}

bool AP33772S::setPdConfig(const Ap33772PdConfig flag)
{
    return modifyRegisterBits(CMD_PDCONFIG, std::to_underlying(flag), 0);
}

std::optional<uint8_t> AP33772S::tryReadMask()
{
    return tryReadU8(CMD_MASK);
}

uint8_t AP33772S::readMask()
{
    return tryReadMask().value_or(0);
}

std::optional<uint8_t> AP33772S::tryReadConfig()
{
    return tryReadU8(CMD_CONFIG);
}

std::optional<uint8_t> AP33772S::tryReadPdConfig()
{
    return tryReadU8(CMD_PDCONFIG);
}

std::optional<uint8_t> AP33772S::tryReadOpMode()
{
    return tryReadU8(CMD_OPMODE);
}

int AP33772S::currentMap(const uint32_t current_ma) const noexcept
{
    if (current_ma > 5'000u) {
        return -1;
    }
    if (current_ma < 1'250u) {
        return 0;
    }
    if (current_ma == 5'000u) {
        return 15;
    }
    if (current_ma >= 4'500u) {
        return 14; // Bin 14 covers 4.50A - 4.99A (500 mA step)
    }
    const uint32_t mapped = ((current_ma - 1'250u) / 250u) + 1u;
    return static_cast<int>(std::clamp<uint32_t>(mapped, 0u, 13u));
}

std::optional<uint8_t> AP33772S::tryReadU8(const uint8_t cmdAddr)
{
    std::array<uint8_t, 1> raw{};
    if (!i2c_read(AP33772S_ADDRESS, cmdAddr, raw)) {
        return std::nullopt;
    }
    return raw[0];
}

std::optional<uint16_t> AP33772S::tryReadU16(const uint8_t cmdAddr)
{
    std::array<uint8_t, 2> raw{};
    if (!i2c_read(AP33772S_ADDRESS, cmdAddr, raw)) {
        return std::nullopt;
    }
    return static_cast<uint16_t>(raw[0]) | (static_cast<uint16_t>(raw[1]) << 8);
}

bool AP33772S::modifyRegisterBits(const uint8_t cmdAddr, const uint8_t set_mask, const uint8_t clear_mask)
{
    if (!_i2cPort) return false;
    _i2cPort->lockBus();
    std::array<uint8_t, 1> val{};
    bool ok = false;
    if (i2c_read(AP33772S_ADDRESS, cmdAddr, val)) {
        val[0] = static_cast<uint8_t>((val[0] & ~clear_mask) | set_mask);
        ok = i2c_write(AP33772S_ADDRESS, cmdAddr, val);
    }
    _i2cPort->unlockBus();
    return ok;
}

bool AP33772S::i2c_read(const uint8_t slvAddr, const uint8_t cmdAddr, std::span<uint8_t> rx)
{
    if (!_i2cPort || rx.empty()) return false;
    std::ranges::fill(rx, 0);
    const std::array<uint8_t, 1> tx{ cmdAddr };
    return _i2cPort->writeRead(slvAddr, tx, rx);
}

bool AP33772S::i2c_write(const uint8_t slvAddr, const uint8_t cmdAddr, std::span<const uint8_t> tx)
{
    if (!_i2cPort || tx.size() > 4) return false;
    std::array<uint8_t, 5> frame{};
    frame[0] = cmdAddr;
    std::ranges::copy(tx, frame.begin() + 1);
    return _i2cPort->writeBytes(slvAddr, std::span<const uint8_t>(frame.data(), 1 + tx.size()));
}
