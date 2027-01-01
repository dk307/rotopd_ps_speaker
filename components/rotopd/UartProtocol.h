#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "rotopd_config.h"

namespace UartProtocol {

enum class UartError : uint8_t {
    BadCrc,
    BadCmd,
    BadArg,
    Busy,
};

enum class UartCommandType : uint8_t {
    TelReq,
    PwrOff,
    PwrCycle,
    PwrAbort,
    PwrStatus,
};

enum class PowerOffStatus : uint8_t {
    Idle,
    Armed,
    HoldingOff,
    Executed,
};

struct UartCommand {
    UartCommandType type = UartCommandType::TelReq;
    uint32_t delay_s = 0;
    uint32_t off_s = 0;
};

struct UartFrameResult {
    std::optional<UartCommand> command{};
    std::optional<UartError> error{};
};

/**
 * @brief Compute CRC-8-CCITT / SMBus (poly=0x07, init=0x00, refin=false, refout=false, xorout=0x00)
 *        using ESP-IDF's esp_rom_crc8_be lookup table (hardware ROM on ESP32-S3, native on host).
 */
[[nodiscard]] uint8_t crc8Ccitt(std::span<const uint8_t> data) noexcept;

/**
 * @brief Parse a validated payload (bytes strictly between '$' and '*').
 */
[[nodiscard]] UartFrameResult parsePayload(std::string_view payload) noexcept;

/**
 * @brief Convert a protocol error code to its wire token (e.g. "BAD_CRC").
 */
[[nodiscard]] constexpr std::string_view errorToString(const UartError err) noexcept {
    switch (err) {
        case UartError::BadCrc: return "BAD_CRC";
        case UartError::BadCmd: return "BAD_CMD";
        case UartError::BadArg: return "BAD_ARG";
        case UartError::Busy:   return "BUSY";
    }
    return "BAD_CMD";
}

/**
 * @brief Format "$<payload>*<CRC8>\n" into caller buffer with uppercase 2-digit hex CRC.
 * @return Number of bytes written (excluding any NUL), or 0 if buffer is too small.
 */
[[nodiscard]] size_t formatFrame(std::string_view payload, std::span<char> out) noexcept;

/**
 * @brief Format "$TEL,<ms>,<vbus_mV>,<load_mA>,<pwr_mW>,<temp_C>*<CRC8>\n".
 */
[[nodiscard]] size_t formatTelemetry(uint32_t ms,
                                     int32_t vbus_mv,
                                     int32_t load_ma,
                                     int32_t pwr_mw,
                                     int16_t temp_c,
                                     std::span<char> out) noexcept;

/**
 * @brief Format "$ACK,PWR_OFF,<delay_s>*<CRC8>\n".
 */
[[nodiscard]] size_t formatAckPwrOff(uint32_t delay_s, std::span<char> out) noexcept;

/**
 * @brief Format "$ACK,PWR_CYCLE,<delay_s>,<off_s>*<CRC8>\n".
 */
[[nodiscard]] size_t formatAckPwrCycle(uint32_t delay_s, uint32_t off_s, std::span<char> out) noexcept;

/**
 * @brief Convert a power-off status enum to its wire token ("IDLE", "ARMED", "HOLDING_OFF", "EXECUTED").
 */
[[nodiscard]] constexpr std::string_view powerOffStatusToString(const PowerOffStatus status) noexcept {
    switch (status) {
        case PowerOffStatus::Idle:       return "IDLE";
        case PowerOffStatus::Armed:      return "ARMED";
        case PowerOffStatus::HoldingOff: return "HOLDING_OFF";
        case PowerOffStatus::Executed:   return "EXECUTED";
    }
    return "IDLE";
}

/**
 * @brief Format "$ACK,PWR_ABORT*<CRC8>\n".
 */
[[nodiscard]] size_t formatAckPwrAbort(std::span<char> out) noexcept;

/**
 * @brief Format "$PWR_STATUS,<IDLE|ARMED|HOLDING_OFF|EXECUTED>,<remaining_ms>*<CRC8>\n".
 */
[[nodiscard]] size_t formatPwrStatus(PowerOffStatus status,
                                     uint32_t remaining_ms,
                                     std::span<char> out) noexcept;

/**
 * @brief Format "$ERR,<CODE>*<CRC8>\n".
 */
[[nodiscard]] size_t formatError(UartError err, std::span<char> out) noexcept;

/**
 * @brief Zero-heap stateful line framer for "$<PAYLOAD>*<CRC8>\n" ASCII frames.
 *        Discards noise before '$', lines exceeding ROTOPD_UART_MAX_LINE_LEN, and
 *        lines missing '*<2-hex-uppercase>\n'. Emits BadCrc on valid frame with bad CRC.
 */
class UartLineFramer {
public:
    UartLineFramer() noexcept = default;

    /**
     * @brief Reset framer state, discarding any partial line.
     */
    void reset() noexcept {
        _in_frame = false;
        _saw_cr = false;
        _len = 0;
    }

    /**
     * @brief Feed one received byte into the framer.
     * @return Result when a syntactically valid "$...*XX\n" frame completes, else std::nullopt.
     */
    [[nodiscard]] std::optional<UartFrameResult> feedByte(uint8_t byte) noexcept;

private:
    std::array<char, ROTOPD_UART_MAX_LINE_LEN> _buf{};
    size_t _len = 0;
    bool _in_frame = false;
    bool _saw_cr = false;
};

} // namespace UartProtocol
