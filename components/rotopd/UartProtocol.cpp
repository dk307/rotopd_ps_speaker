#include "UartProtocol.h"

#include <charconv>
#include <concepts>
#include <cstring>
#include "esp_rom_crc.h"

namespace UartProtocol {

namespace {

constexpr std::string_view kHexDigits = "0123456789ABCDEF";
constexpr uint8_t kCrc8Init = 0x00u;

[[nodiscard]] constexpr std::optional<uint8_t> parseUpperHexNibble(const char ch) noexcept {
    if (ch >= '0' && ch <= '9') {
        return static_cast<uint8_t>(ch - '0');
    }
    if (ch >= 'A' && ch <= 'F') {
        return static_cast<uint8_t>(ch - 'A' + 10);
    }
    return std::nullopt;
}

[[nodiscard]] std::optional<uint32_t> parseStrictUint32(const std::string_view token) noexcept {
    if (token.empty()) {
        return std::nullopt;
    }
    for (const char ch : token) {
        if (ch < '0' || ch > '9') {
            return std::nullopt;
        }
    }
    uint32_t value = 0;
    const char *begin = token.data();
    const char *end = begin + token.size();
    const auto res = std::from_chars(begin, end, value, 10);
    if (res.ec != std::errc{} || res.ptr != end) {
        return std::nullopt;
    }
    return value;
}

template <std::integral IntT>
[[nodiscard]] bool appendField(char *&cursor, char *end, const IntT value) noexcept {
    const auto res = std::to_chars(cursor, end, value, 10);
    if (res.ec != std::errc{}) {
        return false;
    }
    cursor = res.ptr;
    return true;
}

[[nodiscard]] bool appendField(char *&cursor, char *end, const std::string_view lit) noexcept {
    if (static_cast<size_t>(end - cursor) < lit.size()) {
        return false;
    }
    std::memcpy(cursor, lit.data(), lit.size());
    cursor += lit.size();
    return true;
}

template <typename... Args>
[[nodiscard]] size_t formatPayloadFrame(const std::span<char> out, const Args... fields) noexcept {
    std::array<char, ROTOPD_UART_MAX_LINE_LEN> payload{};
    char *cursor = payload.data();
    char *end = payload.data() + payload.size();
    if (!(appendField(cursor, end, fields) && ...)) {
        return 0;
    }
    const std::string_view view{ payload.data(), static_cast<size_t>(cursor - payload.data()) };
    return formatFrame(view, out);
}

} // namespace

uint8_t crc8Ccitt(const std::span<const uint8_t> data) noexcept {
    if (data.empty()) {
        return kCrc8Init;
    }
    // esp_rom_crc8_be wraps the table lookup with bitwise inversion on entry and exit.
    // Inverting init (0x00) and the return value yields standard CRC-8-CCITT / SMBus (poly 0x07).
    const uint8_t raw = esp_rom_crc8_be(
        static_cast<uint8_t>(~kCrc8Init),
        data.data(),
        static_cast<uint32_t>(data.size())
    );
    return static_cast<uint8_t>(~raw);
}

UartFrameResult parsePayload(const std::string_view payload) noexcept {
    if (payload == "TEL_REQ") {
        return UartFrameResult{ .command = UartCommand{ .type = UartCommandType::TelReq } };
    }
    if (payload == "PWR_ABORT") {
        return UartFrameResult{ .command = UartCommand{ .type = UartCommandType::PwrAbort } };
    }
    if (payload == "PWR_STATUS") {
        return UartFrameResult{ .command = UartCommand{ .type = UartCommandType::PwrStatus } };
    }

    constexpr std::string_view kPwrOffPrefix = "PWR_OFF,";
    constexpr std::string_view kConfirmSuffix = ",CONFIRM";
    if (payload == "PWR_OFF") {
        return UartFrameResult{ .error = UartError::BadArg };
    }
    if (payload.starts_with(kPwrOffPrefix)) {
        const std::string_view rest = payload.substr(kPwrOffPrefix.size());
        if (!rest.ends_with(kConfirmSuffix)) {
            return UartFrameResult{ .error = UartError::BadArg };
        }
        const std::string_view delay_tok = rest.substr(0, rest.size() - kConfirmSuffix.size());
        const auto delay_opt = parseStrictUint32(delay_tok);
        if (!delay_opt.has_value() ||
            *delay_opt < ROTOPD_UART_PWR_OFF_MIN_S ||
            *delay_opt > ROTOPD_UART_PWR_OFF_MAX_S) {
            return UartFrameResult{ .error = UartError::BadArg };
        }
        return UartFrameResult{
            .command = UartCommand{ .type = UartCommandType::PwrOff, .delay_s = *delay_opt }
        };
    }

    constexpr std::string_view kPwrCyclePrefix = "PWR_CYCLE,";
    if (payload == "PWR_CYCLE") {
        return UartFrameResult{ .error = UartError::BadArg };
    }
    if (payload.starts_with(kPwrCyclePrefix)) {
        const std::string_view rest = payload.substr(kPwrCyclePrefix.size());
        if (!rest.ends_with(kConfirmSuffix)) {
            return UartFrameResult{ .error = UartError::BadArg };
        }
        const std::string_view args = rest.substr(0, rest.size() - kConfirmSuffix.size());
        const size_t comma_pos = args.find(',');
        if (comma_pos == std::string_view::npos) {
            return UartFrameResult{ .error = UartError::BadArg };
        }
        const auto delay_opt = parseStrictUint32(args.substr(0, comma_pos));
        const auto off_opt   = parseStrictUint32(args.substr(comma_pos + 1));
        if (!delay_opt.has_value() || !off_opt.has_value() ||
            *delay_opt < ROTOPD_UART_PWR_OFF_MIN_S ||
            *delay_opt > ROTOPD_UART_PWR_OFF_MAX_S ||
            *off_opt < ROTOPD_UART_PWR_CYCLE_OFF_MIN_S ||
            *off_opt > ROTOPD_UART_PWR_CYCLE_OFF_MAX_S) {
            return UartFrameResult{ .error = UartError::BadArg };
        }
        return UartFrameResult{
            .command = UartCommand{
                .type = UartCommandType::PwrCycle,
                .delay_s = *delay_opt,
                .off_s = *off_opt,
            }
        };
    }

    return UartFrameResult{ .error = UartError::BadCmd };
}

size_t formatFrame(const std::string_view payload, const std::span<char> out) noexcept {
    // Frame format: '$' + payload + '*' + 2 hex chars + '\n'
    constexpr size_t kOverheadBytes = 5;
    const size_t total_len = payload.size() + kOverheadBytes;
    if (total_len > ROTOPD_UART_MAX_LINE_LEN || out.size() < total_len) {
        return 0;
    }

    const std::span<const uint8_t> bytes{
        reinterpret_cast<const uint8_t *>(payload.data()),
        payload.size()
    };
    const uint8_t crc = crc8Ccitt(bytes);

    out[0] = '$';
    if (!payload.empty()) {
        std::memcpy(out.data() + 1, payload.data(), payload.size());
    }
    const size_t star_pos = 1 + payload.size();
    out[star_pos]     = '*';
    out[star_pos + 1] = kHexDigits[(crc >> 4) & 0x0Fu];
    out[star_pos + 2] = kHexDigits[crc & 0x0Fu];
    out[star_pos + 3] = '\n';
    return total_len;
}

size_t formatTelemetry(const uint32_t ms,
                       const int32_t vbus_mv,
                       const int32_t load_ma,
                       const int32_t pwr_mw,
                       const int16_t temp_c,
                       const std::span<char> out) noexcept {
    return formatPayloadFrame(out, "TEL,", ms, ",", vbus_mv, ",", load_ma, ",", pwr_mw, ",", temp_c);
}

size_t formatAckPwrOff(const uint32_t delay_s, const std::span<char> out) noexcept {
    return formatPayloadFrame(out, "ACK,PWR_OFF,", delay_s);
}

size_t formatAckPwrCycle(const uint32_t delay_s, const uint32_t off_s, const std::span<char> out) noexcept {
    return formatPayloadFrame(out, "ACK,PWR_CYCLE,", delay_s, ",", off_s);
}

size_t formatAckPwrAbort(const std::span<char> out) noexcept {
    return formatFrame("ACK,PWR_ABORT", out);
}

size_t formatPwrStatus(const PowerOffStatus status,
                       const uint32_t remaining_ms,
                       const std::span<char> out) noexcept {
    return formatPayloadFrame(out, "PWR_STATUS,", powerOffStatusToString(status), ",", remaining_ms);
}

size_t formatError(const UartError err, const std::span<char> out) noexcept {
    return formatPayloadFrame(out, "ERR,", errorToString(err));
}

std::optional<UartFrameResult> UartLineFramer::feedByte(const uint8_t byte) noexcept {
    const char ch = static_cast<char>(byte);

    if (ch == '$') {
        // Start (or restart) frame capture on '$' so truncated frames recover immediately
        _in_frame = true;
        _saw_cr = false;
        _len = 0;
        return std::nullopt;
    }

    if (!_in_frame) {
        return std::nullopt;
    }

    if (ch == '\r') {
        if (_saw_cr) {
            reset();
            return std::nullopt;
        }
        _saw_cr = true; // Tolerate a single '\r' immediately preceding '\n' (CRLF)
        return std::nullopt;
    }

    if (ch == '\n') {
        // Need at least "*XX" (3 bytes) inside buffer before '\n'
        constexpr size_t kCrcTrailerLen = 3;
        const size_t line_len = _len;
        reset();

        if (line_len < kCrcTrailerLen) {
            return std::nullopt;
        }
        const size_t star_pos = line_len - kCrcTrailerLen;
        if (_buf[star_pos] != '*') {
            return std::nullopt;
        }

        const auto hi = parseUpperHexNibble(_buf[star_pos + 1]);
        const auto lo = parseUpperHexNibble(_buf[star_pos + 2]);
        if (!hi.has_value() || !lo.has_value()) {
            return std::nullopt;
        }

        const uint8_t expected_crc = static_cast<uint8_t>((*hi << 4) | *lo);
        const std::span<const uint8_t> payload_bytes{
            reinterpret_cast<const uint8_t *>(_buf.data()),
            star_pos
        };
        const uint8_t actual_crc = crc8Ccitt(payload_bytes);
        if (actual_crc != expected_crc) {
            return UartFrameResult{ .error = UartError::BadCrc };
        }

        const std::string_view payload{ _buf.data(), star_pos };
        return parsePayload(payload);
    }

    // Any non-'\n' byte after '\r' indicates a corrupted or CR-only line; discard it
    if (_saw_cr) {
        reset();
        return std::nullopt;
    }

    // Reserve 2 bytes for leading '$' and trailing '\n' in the 128-byte max wire line
    constexpr size_t kMaxInnerLen = ROTOPD_UART_MAX_LINE_LEN - 2;
    if (_len >= kMaxInnerLen) {
        reset();
        return std::nullopt;
    }

    _buf[_len++] = ch;
    return std::nullopt;
}

} // namespace UartProtocol
