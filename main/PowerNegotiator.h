#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rotopd_config.h"
#include "ap33772s/AP33772S.h"

/**
 * @brief Configuration parameters for USB-PD contract negotiation.
 */
struct NegotiationConfig {
    uint32_t target_voltage_mv = ROTOPD_TARGET_VOLTAGE_MV; // 24000 mV (24.0V)
    uint32_t min_voltage_mv    = ROTOPD_MIN_VOLTAGE_MV;    // 9000 mV (9.0V)
    uint32_t max_voltage_mv    = ROTOPD_MAX_VOLTAGE_MV;    // 24000 mV (24.0V hard ceiling)
    uint32_t max_current_ma    = ROTOPD_MAX_CURRENT_MA;    // 5000 mA (5.0A)
    uint32_t max_power_w       = ROTOPD_MAX_POWER_W;       // 150 W
};

/**
 * @brief Represents a candidate negotiation target derived from an advertised PDO.
 */
struct NegotiationCandidate {
    PDO_Entry entry{};
    uint32_t target_voltage_mv = 0;
    uint32_t target_current_ma = 0;
};

/**
 * @brief Fixed-capacity, zero-heap candidate list for up to 13 PDO entries.
 */
struct CandidateList {
    std::array<NegotiationCandidate, AP33772S::kMaxPdoEntries> items{};
    size_t count = 0;

    [[nodiscard]] constexpr bool empty() const noexcept { return count == 0; }
    [[nodiscard]] constexpr std::span<NegotiationCandidate> active() noexcept { return { items.data(), count }; }
    [[nodiscard]] constexpr std::span<const NegotiationCandidate> active() const noexcept { return { items.data(), count }; }
};

/**
 * @brief Tracks the currently negotiated USB-PD contract.
 */
struct ActiveContract {
    int pdo_index = 0;
    uint32_t voltage_mv = 0;
    uint32_t current_ma = 0;
    bool is_epr = false;
    bool is_apdo = false;
    bool valid = false;
};

/**
 * @brief Encapsulates USB-PD 3.1 profile evaluation, contract negotiation, and safety verification.
 *        Guarantees negotiation of the HIGHEST possible voltage up to 24.0V across all protocols
 *        (EPR AVS, Fixed, and SPR PPS) honoring a strict [9.0V, 24.0V] contract envelope.
 */
class PowerNegotiator {
public:
    // Hard safety envelope boundaries for USB-PD contract requests: strictly [9.0V, 24.0V]
    static constexpr uint32_t kAbsoluteMinVoltageMv = ROTOPD_MIN_VOLTAGE_MV;    // 9000 mV (9.0V)
    static constexpr uint32_t kAbsoluteMaxVoltageMv = ROTOPD_MAX_VOLTAGE_MV;    // 24000 mV (24.0V)

    // USB-PD 3.1 tPSTransition deadlines: SPR <= 550ms (1000ms margin), EPR <= 1020ms (1250ms margin)
    static constexpr uint32_t kSprContractTimeoutMs = 1'000;
    static constexpr uint32_t kEprContractTimeoutMs = 1'250;

    // Digital VREQ (50 mV LSB) tolerance vs noisy ADC VOLTAGE tolerance (±5% + 240 mV)
    static constexpr uint32_t kVreqToleranceMv      = 200;
    static constexpr uint32_t kSettlePollIntervalMs = 50;

    explicit PowerNegotiator(AP33772S &pd, const NegotiationConfig &config = {});

    /**
     * @brief Scan and print all advertised Source Capabilities (SPR & EPR PDOs) to log.
     */
    void logDetectedProfiles() const;

    /**
     * @brief Build a ranked list of eligible candidates across all advertised PDOs (zero heap).
     */
    [[nodiscard]] CandidateList buildCandidateList() const noexcept;

    /**
     * @brief Return the highest-ranked eligible candidate without allocating.
     */
    [[nodiscard]] std::optional<NegotiationCandidate> selectBestCandidate() const noexcept;

    /**
     * @brief Execute contract negotiation across ranked candidates (highest voltage <= target down to 9.0V).
     */
    [[nodiscard]] bool negotiate(
        std::atomic<bool> &avs_active,
        std::atomic<bool> &negotiation_ready,
        const std::atomic<bool> &fault_active,
        bool vout_isolated,
        bool use_interrupts = true,
        const std::atomic<bool> *shutdown_requested = nullptr);

    /**
     * @brief Calculate safe operating current honoring both max current and max power.
     */
    [[nodiscard]] uint32_t calculateSafeCurrent(uint32_t voltage_mv, uint32_t advertised_max_ma) const noexcept;

    [[nodiscard]] const NegotiationConfig &getConfig() const noexcept { return _config; }
    void setConfig(const NegotiationConfig &cfg) noexcept;

    [[nodiscard]] const ActiveContract &getActiveContract() const noexcept { return _active_contract; }
    [[nodiscard]] bool shouldRenegotiate(const NegotiationCandidate &best) const noexcept;
    void clearActiveContract() noexcept { _active_contract = {}; }

private:
    AP33772S &_pd;
    NegotiationConfig _config;
    ActiveContract _active_contract{};

    void prepareForNegotiation(bool use_interrupts, std::atomic<bool> &negotiation_ready) const noexcept;
    [[nodiscard]] bool waitForContractSettling(
        bool use_interrupts,
        uint32_t target_voltage_mv,
        uint32_t target_current_ma,
        bool vout_isolated,
        const std::atomic<bool> &fault_active,
        uint32_t timeout_ms,
        const std::atomic<bool> *shutdown_requested = nullptr);

    [[nodiscard]] bool attemptCandidate(
        const NegotiationCandidate &cand,
        bool use_interrupts,
        bool vout_isolated,
        std::atomic<bool> &avs_active,
        std::atomic<bool> &negotiation_ready,
        const std::atomic<bool> &fault_active,
        const std::atomic<bool> *shutdown_requested = nullptr);
};
