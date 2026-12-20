#pragma once

#include <cstdint>
#include <cstddef>
#include <array>
#include <atomic>
#include <span>
#include <optional>
#include <utility>
#include <algorithm>
#include <string_view>
#include "Wire.h"

// =============================================================================
// AP33772S Register & Protocol Constants (C++23 Typed Inlines)
// =============================================================================
inline constexpr uint8_t AP33772S_ADDRESS     = 0x52;
inline constexpr size_t  MAX_PDO_ENTRIES      = 13;

inline constexpr uint8_t CMD_STATUS           = 0x01; // Resets to 0 upon reading
inline constexpr uint8_t CMD_MASK             = 0x02;
inline constexpr uint8_t CMD_OPMODE           = 0x03;
inline constexpr uint8_t CMD_CONFIG           = 0x04;
inline constexpr uint8_t CMD_PDCONFIG         = 0x05;
inline constexpr uint8_t CMD_SYSTEM           = 0x06;

// Temperature setting registers
inline constexpr uint8_t CMD_TR25             = 0x0C;
inline constexpr uint8_t CMD_TR50             = 0x0D;
inline constexpr uint8_t CMD_TR75             = 0x0E;
inline constexpr uint8_t CMD_TR100            = 0x0F;

// Power reading registers
inline constexpr uint8_t CMD_VOLTAGE          = 0x11;
inline constexpr uint8_t CMD_CURRENT          = 0x12;
inline constexpr uint8_t CMD_TEMP             = 0x13;
inline constexpr uint8_t CMD_VREQ             = 0x14;
inline constexpr uint8_t CMD_IREQ             = 0x15;

// Safety & Threshold registers
inline constexpr uint8_t CMD_VSELMIN          = 0x16; // Minimum Selection Voltage
inline constexpr uint8_t CMD_UVPTHR           = 0x17;
inline constexpr uint8_t CMD_OVPTHR           = 0x18;
inline constexpr uint8_t CMD_OCPTHR           = 0x19;
inline constexpr uint8_t CMD_OTPTHR           = 0x1A;
inline constexpr uint8_t CMD_DRTHR            = 0x1B;

// Source Capabilities & Request registers
inline constexpr uint8_t CMD_SRCPDO           = 0x20;
inline constexpr uint8_t CMD_PD_REQMSG        = 0x31;
inline constexpr uint8_t CMD_PD_CMDMSG        = 0x32;
inline constexpr uint8_t CMD_PD_MSGRLT        = 0x33;

// =============================================================================
// Strongly-Typed Bitmask Enums (C++23)
// =============================================================================
enum class Ap33772Mask : uint8_t {
    Started = 1 << 0,     // 0000 0001
    Ready   = 1 << 1,     // 0000 0010
    NewPdo  = 1 << 2,     // 0000 0100
    Uvp     = 1 << 3,     // 0000 1000
    Ovp     = 1 << 4,     // 0001 0000
    Ocp     = 1 << 5,     // 0010 0000
    Otp     = 1 << 6      // 0100 0000
};

[[nodiscard]] constexpr Ap33772Mask operator|(const Ap33772Mask a, const Ap33772Mask b) noexcept {
    return static_cast<Ap33772Mask>(std::to_underlying(a) | std::to_underlying(b));
}
[[nodiscard]] constexpr Ap33772Mask operator&(const Ap33772Mask a, const Ap33772Mask b) noexcept {
    return static_cast<Ap33772Mask>(std::to_underlying(a) & std::to_underlying(b));
}
[[nodiscard]] constexpr Ap33772Mask operator~(const Ap33772Mask a) noexcept {
    return static_cast<Ap33772Mask>(~std::to_underlying(a));
}

// Backward compatibility constants
inline constexpr uint8_t STARTED_MSK = 1 << 0;
inline constexpr uint8_t READY_MSK   = 1 << 1;
inline constexpr uint8_t NEWPDO_MSK  = 1 << 2;
inline constexpr uint8_t UVP_MSK     = 1 << 3;
inline constexpr uint8_t OVP_MSK     = 1 << 4;
inline constexpr uint8_t OCP_MSK     = 1 << 5;
inline constexpr uint8_t OTP_MSK     = 1 << 6;
using AP33772_MASK = Ap33772Mask;

enum class Ap33772Config : uint8_t {
    UvpEn = 1 << 3,     // 0000 1000
    OvpEn = 1 << 4,     // 0001 0000
    OcpEn = 1 << 5,     // 0010 0000
    OtpEn = 1 << 6,     // 0100 0000
    DrEn  = 1 << 7      // 1000 0000
};

[[nodiscard]] constexpr Ap33772Config operator|(const Ap33772Config a, const Ap33772Config b) noexcept {
    return static_cast<Ap33772Config>(std::to_underlying(a) | std::to_underlying(b));
}
[[nodiscard]] constexpr Ap33772Config operator&(const Ap33772Config a, const Ap33772Config b) noexcept {
    return static_cast<Ap33772Config>(std::to_underlying(a) & std::to_underlying(b));
}
[[nodiscard]] constexpr Ap33772Config operator~(const Ap33772Config a) noexcept {
    return static_cast<Ap33772Config>(~std::to_underlying(a));
}

inline constexpr uint8_t UVP_EN = 1 << 3;
inline constexpr uint8_t OVP_EN = 1 << 4;
inline constexpr uint8_t OCP_EN = 1 << 5;
inline constexpr uint8_t OTP_EN = 1 << 6;
inline constexpr uint8_t DR_EN  = 1 << 7;
using AP33772_CONFIG = Ap33772Config;

enum class Ap33772OpMode : uint8_t {
    LgcyMod = 1 << 0,
    PdMod   = 1 << 1,
    QcMod   = 1 << 2,
    PwrMod  = 1 << 6,
    CcFlp   = 1 << 7
};

[[nodiscard]] constexpr Ap33772OpMode operator|(const Ap33772OpMode a, const Ap33772OpMode b) noexcept {
    return static_cast<Ap33772OpMode>(std::to_underlying(a) | std::to_underlying(b));
}
[[nodiscard]] constexpr Ap33772OpMode operator&(const Ap33772OpMode a, const Ap33772OpMode b) noexcept {
    return static_cast<Ap33772OpMode>(std::to_underlying(a) & std::to_underlying(b));
}

enum class Ap33772PdConfig : uint8_t {
    EprModeEn = 1 << 0,
    PpsAvsEn  = 1 << 1
};

[[nodiscard]] constexpr Ap33772PdConfig operator|(const Ap33772PdConfig a, const Ap33772PdConfig b) noexcept {
    return static_cast<Ap33772PdConfig>(std::to_underlying(a) | std::to_underlying(b));
}
[[nodiscard]] constexpr Ap33772PdConfig operator&(const Ap33772PdConfig a, const Ap33772PdConfig b) noexcept {
    return static_cast<Ap33772PdConfig>(std::to_underlying(a) & std::to_underlying(b));
}

// =============================================================================
// Decoded PDO Structure
// =============================================================================
struct PDO_Entry {
    int index = 0;              // 1 to 13
    bool is_epr = false;        // true if index >= 8
    bool is_apdo = false;       // false = Fixed, true = PPS (SPR) or AVS (EPR)
    uint32_t min_mv = 0;        // Minimum voltage in mV
    uint32_t max_mv = 0;        // Maximum voltage in mV (equal to min_mv for fixed)
    uint32_t max_ma = 0;        // Maximum advertised current in mA
};

// =============================================================================
// Primary Driver Class: AP33772S (C++23 Modernized)
// =============================================================================
class AP33772S {
public:
    static constexpr uint8_t kI2cAddress    = AP33772S_ADDRESS;
    static constexpr size_t  kMaxPdoEntries = MAX_PDO_ENTRIES;

    // Hard safety envelope for commanded PDO voltages: strictly between 9.0V and 24.0V
    static constexpr uint32_t kSafeMinVoltageMv = 9'000;
    static constexpr uint32_t kSafeMaxVoltageMv = 24'000;

    explicit AP33772S(TwoWire &wire = Wire) noexcept;

    void begin();
    [[nodiscard]] bool readSourceCapabilities();
    /**
     * @brief Issue a USB-PD Hard Reset via CMD_PD_CMDMSG (0x32 = 0x01).
     * @warning Cuts VBUS and power-cycles a VBUS-powered ESP32-S3; never invoke automatically on fault.
     */
    [[nodiscard]] bool reset();
    void displayPDOInfo(int pdoIndex) const;
    void displayProfiles() const;
    void mapPPSAVSInfo();
    [[nodiscard]] bool setFixPDO(int pdoIndex, uint32_t max_current_ma);
    [[nodiscard]] bool setPPSPDO(int pdoIndex, uint32_t target_voltage_mv, uint32_t max_current_ma);
    [[nodiscard]] bool setAVSPDO(int pdoIndex, uint32_t target_voltage_mv, uint32_t max_current_ma);

    [[nodiscard]] bool setNTC(uint16_t tr25, uint16_t tr50, uint16_t tr75, uint16_t tr100);
    [[nodiscard]] bool setOutput(uint8_t flag);

    // Mask / Config / PDConfig methods
    [[nodiscard]] bool setMask(Ap33772Mask flag);
    [[nodiscard]] bool setMask(uint8_t flag) { return setMask(static_cast<Ap33772Mask>(flag)); }
    [[nodiscard]] bool clearMask(Ap33772Mask flag);
    [[nodiscard]] bool clearMask(uint8_t flag) { return clearMask(static_cast<Ap33772Mask>(flag)); }

    [[nodiscard]] bool setConfig(Ap33772Config flag);
    [[nodiscard]] bool setConfig(uint8_t flag) { return setConfig(static_cast<Ap33772Config>(flag)); }
    [[nodiscard]] bool clearConfig(Ap33772Config flag);
    [[nodiscard]] bool clearConfig(uint8_t flag) { return clearConfig(static_cast<Ap33772Config>(flag)); }

    [[nodiscard]] bool setPdConfig(Ap33772PdConfig flag);

    [[nodiscard]] uint8_t readMask();
    [[nodiscard]] std::optional<uint8_t> tryReadMask();
    [[nodiscard]] std::optional<uint8_t> tryReadConfig();
    [[nodiscard]] std::optional<uint8_t> tryReadPdConfig();
    [[nodiscard]] std::optional<uint8_t> tryReadOpMode();
    [[nodiscard]] std::optional<uint8_t> tryReadSystem();

    // Measurement queries (std::optional differentiates I2C failure from 0 reading)
    [[nodiscard]] std::optional<int> tryReadTemp();
    [[nodiscard]] std::optional<uint32_t> tryReadVoltage();
    [[nodiscard]] std::optional<uint32_t> tryReadCurrent();
    [[nodiscard]] int readTemp();
    [[nodiscard]] int readVoltage();
    [[nodiscard]] int readCurrent();

    // Voltage & Threshold queries / mutators
    [[nodiscard]] std::optional<uint32_t> tryReadVREQ();
    [[nodiscard]] std::optional<uint32_t> tryReadIREQ();
    [[nodiscard]] std::optional<uint32_t> tryReadVSELMIN();
    [[nodiscard]] int readVREQ();
    [[nodiscard]] int readIREQ();
    [[nodiscard]] int readVSELMIN();
    [[nodiscard]] bool setVSELMIN(uint32_t voltage_mv);

    [[nodiscard]] std::optional<int> tryReadUVPTHR();
    [[nodiscard]] int readUVPTHR();
    [[nodiscard]] bool setUVPTHR(uint32_t percent);
    [[nodiscard]] std::optional<int> tryReadOVPTHR();
    [[nodiscard]] int readOVPTHR();
    [[nodiscard]] bool setOVPTHR(uint32_t offset_mv);
    [[nodiscard]] std::optional<int> tryReadOCPTHR();
    [[nodiscard]] int readOCPTHR();
    [[nodiscard]] bool setOCPTHR(uint32_t current_ma);
    [[nodiscard]] std::optional<int> tryReadOTPTHR();
    [[nodiscard]] int readOTPTHR();
    [[nodiscard]] bool setOTPTHR(uint32_t temp_c);
    [[nodiscard]] std::optional<int> tryReadDRTHR();
    [[nodiscard]] int readDRTHR();
    [[nodiscard]] bool setDRTHR(uint32_t temp_c);

    // High-level profile evaluation
    [[nodiscard]] int getNumPDO() const noexcept;
    [[nodiscard]] int getPPSIndex() const noexcept;
    [[nodiscard]] int getAVSIndex() const noexcept;

    // Modern C++23 std::optional accessor
    [[nodiscard]] std::optional<PDO_Entry> getPDOEntry(int index) const noexcept;
    // Compatibility pass-by-reference overload
    bool getPDOEntry(int index, PDO_Entry &entry) const noexcept;

    [[nodiscard]] std::optional<uint8_t> tryReadMsgResult();
    [[nodiscard]] uint8_t readMsgResult();
    [[nodiscard]] bool refreshAVS();
    [[nodiscard]] bool refreshPPS();
    void clearActiveApdo() noexcept;
    [[nodiscard]] bool isPPSActive() const noexcept { return _active_pps_rdo.load() != 0; }
    [[nodiscard]] bool isAVSActive() const noexcept { return _active_avs_rdo.load() != 0; }

    /**
     * @brief Quantize requested current (mA) to the exact AP33772S 4-bit CURRENT_SEL bin value (mA).
     */
    /**
     * @brief Quantize requested current (mA) to the exact AP33772S 4-bit CURRENT_SEL bin value (mA).
     */
    [[nodiscard]] static constexpr uint32_t quantizeCurrentMa(const uint32_t current_ma) noexcept {
        if (current_ma < 1'250u) return 1'000u;
        if (current_ma >= 5'000u) return 5'000u;
        if (current_ma >= 4'500u) return 4'500u;
        const uint32_t bin = ((current_ma - 1'250u) / 250u) + 1u;
        return 1'250u + (bin - 1u) * 250u;
    }

    /**
     * @brief Verify measured CMD_IREQ (10 mA LSB) falls within the AP33772S 4-bit CURRENT_SEL bin span.
     */
    [[nodiscard]] static constexpr bool isIreqInBin(const uint32_t i_req_ma, const uint32_t target_current_ma) noexcept {
        const uint32_t expected = quantizeCurrentMa(target_current_ma);
        if (expected == 1'000u) {
            return (i_req_ma > 0u) && (i_req_ma <= 1'240u);
        }
        if (expected == 4'500u) {
            return (i_req_ma + 50u >= 4'500u) && (i_req_ma <= 4'990u);
        }
        if (expected == 5'000u) {
            return (i_req_ma + 50u >= 5'000u) && (i_req_ma <= 5'050u);
        }
        return (i_req_ma + 50u >= expected) && (i_req_ma <= expected + 240u);
    }

private:
    [[nodiscard]] bool i2c_read(uint8_t slvAddr, uint8_t cmdAddr, std::span<uint8_t> rx);
    [[nodiscard]] bool i2c_write(uint8_t slvAddr, uint8_t cmdAddr, std::span<const uint8_t> tx);
    [[nodiscard]] std::optional<uint8_t> tryReadU8(uint8_t cmdAddr);
    [[nodiscard]] std::optional<uint16_t> tryReadU16(uint8_t cmdAddr);
    [[nodiscard]] bool modifyRegisterBits(uint8_t cmdAddr, uint8_t set_mask, uint8_t clear_mask);
    [[nodiscard]] bool sendPdoRequest(int pdoIndex, uint32_t target_voltage_mv, uint32_t max_current_ma, uint32_t v_step_mv);

    TwoWire *_i2cPort = &Wire;

    int _indexPPSUser = -1;
    int _indexAVSUser = -1;

    // Atomic packed RDOs: (pdo_index << 16) | (voltage_sel << 8) | current_sel
    std::atomic<uint32_t> _active_avs_rdo{0};
    std::atomic<uint32_t> _active_pps_rdo{0};

    std::array<uint16_t, kMaxPdoEntries> _raw_pdos{};

    [[nodiscard]] int currentMap(uint32_t current_ma) const noexcept;
};
