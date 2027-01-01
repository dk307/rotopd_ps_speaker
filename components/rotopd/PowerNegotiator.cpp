#include "PowerNegotiator.h"
#include <algorithm>
#include <utility>
#include "esp_log.h"
#include "esp_task_wdt.h"

static const char *TAG = "PWR_NEGO";

PowerNegotiator::PowerNegotiator(AP33772S &pd, const NegotiationConfig &config)
    : _pd(pd), _config(config)
{
    setConfig(config);
}

void PowerNegotiator::setConfig(const NegotiationConfig &cfg) noexcept
{
    _config = cfg;
    _config.min_voltage_mv    = std::clamp(_config.min_voltage_mv, kAbsoluteMinVoltageMv, kAbsoluteMaxVoltageMv);
    _config.max_voltage_mv    = std::clamp(_config.max_voltage_mv, kAbsoluteMinVoltageMv, kAbsoluteMaxVoltageMv);
    if (_config.min_voltage_mv > _config.max_voltage_mv) {
        _config.max_voltage_mv = _config.min_voltage_mv;
    }
    _config.target_voltage_mv = std::clamp(_config.target_voltage_mv, _config.min_voltage_mv, _config.max_voltage_mv);
}

uint32_t PowerNegotiator::calculateSafeCurrent(const uint32_t voltage_mv, const uint32_t advertised_max_ma) const noexcept
{
    uint32_t target_ma = std::min(advertised_max_ma, _config.max_current_ma);
    if (voltage_mv > 0) {
        const uint64_t max_ma_by_power = (static_cast<uint64_t>(_config.max_power_w) * 1'000'000ULL) / voltage_mv;
        target_ma = static_cast<uint32_t>(std::min<uint64_t>(target_ma, max_ma_by_power));
    }
    return target_ma;
}

void PowerNegotiator::logDetectedProfiles() const
{
    ESP_LOGI(TAG, "=== Scanning Connected USB-PD Source Capabilities ===");
    const int pdo_count = _pd.getNumPDO();
    ESP_LOGI(TAG, "Total Advertised PDOs Detected: %d", pdo_count);

    for (int i = 1; i <= static_cast<int>(AP33772S::kMaxPdoEntries); ++i) {
        if (const auto entry = _pd.getPDOEntry(i)) {
            if (entry->is_apdo) {
                ESP_LOGI(TAG, "  PDO #%2d: [%s %s] Range: %5lu mV - %5lu mV | Max Current: %4lu mA",
                         i,
                         entry->is_epr ? "EPR" : "SPR",
                         entry->is_epr ? "AVS" : "PPS",
                         static_cast<unsigned long>(entry->min_mv),
                         static_cast<unsigned long>(entry->max_mv),
                         static_cast<unsigned long>(entry->max_ma));
            } else {
                ESP_LOGI(TAG, "  PDO #%2d: [%s Fixed] Voltage: %5lu mV | Max Current: %4lu mA",
                         i,
                         entry->is_epr ? "EPR" : "SPR",
                         static_cast<unsigned long>(entry->max_mv),
                         static_cast<unsigned long>(entry->max_ma));
            }
        }
    }
}

void PowerNegotiator::prepareForNegotiation(const bool use_interrupts, std::atomic<bool> &negotiation_ready) const noexcept
{
    negotiation_ready.store(false);
    if (use_interrupts) {
        uint32_t cleared_bits = 0;
        const BaseType_t res = xTaskNotifyWait(0, std::to_underlying(RotoEvent::Ready), &cleared_bits, 0);
        // xTaskNotifyWait consumes pending state even for uncleared bits; re-post non-Ready events
        const uint32_t preserve_mask =
            std::to_underlying(RotoEvent::NewPdo) |
            std::to_underlying(RotoEvent::Fault) |
            std::to_underlying(RotoEvent::Shutdown);
        if (res == pdTRUE && (cleared_bits & preserve_mask) != 0) {
            xTaskNotify(xTaskGetCurrentTaskHandle(), cleared_bits & preserve_mask, eSetBits);
        }
    }
}

bool PowerNegotiator::waitForContractSettling(
    const bool use_interrupts,
    const uint32_t target_voltage_mv,
    const uint32_t target_current_ma,
    const bool vout_isolated,
    const std::atomic<bool> &fault_active,
    const uint32_t timeout_ms,
    const std::atomic<bool> *const shutdown_requested)
{
    const TickType_t start_tick     = xTaskGetTickCount();
    const TickType_t deadline_ticks = pdMS_TO_TICKS(timeout_ms);
    const uint32_t live_tol_mv      = (target_voltage_mv / 20u) + 240u; // ±5% USB-PD + 3 ADC LSBs
    const uint32_t ceiling_mv       = std::min({_config.target_voltage_mv, _config.max_voltage_mv, kAbsoluteMaxVoltageMv});
    const uint32_t expected_ireq_ma = AP33772S::quantizeCurrentMa(target_current_ma);
    const bool same_voltage_update  = _active_contract.valid && (target_voltage_mv == _active_contract.voltage_mv);
    bool ready_seen = false;
    uint32_t saved_events = 0;
    uint32_t attempt = 0;
    constexpr uint32_t kPreserveMask =
        std::to_underlying(RotoEvent::NewPdo) |
        std::to_underlying(RotoEvent::Fault) |
        std::to_underlying(RotoEvent::Shutdown);
    const auto restore_saved_events = [&]() {
        if (use_interrupts && saved_events != 0) {
            xTaskNotify(xTaskGetCurrentTaskHandle(), saved_events, eSetBits);
            saved_events = 0;
        }
    };

    while (true) {
        if (esp_task_wdt_status(nullptr) == ESP_OK) {
            (void)esp_task_wdt_reset();
        }
        if (fault_active.load() || (shutdown_requested != nullptr && shutdown_requested->load())) {
            ESP_LOGE(TAG, "Aborting contract settling: fault or shutdown active.");
            restore_saved_events();
            return false;
        }

        if (use_interrupts) {
            const TickType_t poll_start = xTaskGetTickCount();
            const TickType_t poll_ticks = pdMS_TO_TICKS(kSettlePollIntervalMs);
            while (true) {
                const TickType_t poll_elapsed = xTaskGetTickCount() - poll_start;
                const TickType_t remaining_poll = (poll_elapsed >= poll_ticks) ? 0 : (poll_ticks - poll_elapsed);
                uint32_t notified_bits = 0;
                // Clear all observed bits so NewPdo does not cause a busy-spin; re-post once on return
                const BaseType_t res = xTaskNotifyWait(
                    0,
                    std::to_underlying(RotoEvent::Ready) | kPreserveMask,
                    &notified_bits,
                    remaining_poll
                );
                if (res != pdTRUE) {
                    break;
                }
                saved_events |= (notified_bits & kPreserveMask);
                if (notified_bits & (std::to_underlying(RotoEvent::Fault) | std::to_underlying(RotoEvent::Shutdown))) {
                    ESP_LOGE(TAG, "Aborting contract settling: Fault/Shutdown notification received.");
                    restore_saved_events();
                    return false;
                }
                if (notified_bits & std::to_underlying(RotoEvent::Ready)) {
                    ready_seen = true;
                    ESP_LOGD(TAG, "Hardware READY interrupt received for target %lu mV.",
                             static_cast<unsigned long>(target_voltage_mv));
                    break;
                }
                if (remaining_poll == 0) {
                    break;
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(kSettlePollIntervalMs));
        }

        if (fault_active.load() || (shutdown_requested != nullptr && shutdown_requested->load())) {
            ESP_LOGE(TAG, "Aborting contract settling: fault or shutdown active.");
            restore_saved_events();
            return false;
        }

        ++attempt;
        const auto msg_res_opt = _pd.tryReadMsgResult();
        if (!msg_res_opt.has_value()) {
            if ((xTaskGetTickCount() - start_tick) >= deadline_ticks) {
                break;
            }
            continue;
        }
        const uint8_t msg_res = *msg_res_opt;

        // Fast-abort on any non-success terminal code (>= 2: REJECT / INVALID / UNSUPPORTED / FAILED)
        if (msg_res >= 2) {
            ESP_LOGW(TAG, "Charger rejected/failed PDO request (CMD_PD_MSGRLT = %u).", msg_res);
            restore_saved_events();
            return false;
        }

        const auto v_req_opt    = _pd.tryReadVREQ();
        const auto i_req_opt    = _pd.tryReadIREQ();
        const auto v_actual_opt = _pd.tryReadVoltage();
        if (!v_req_opt.has_value() || !i_req_opt.has_value() || !v_actual_opt.has_value()) {
            if ((xTaskGetTickCount() - start_tick) >= deadline_ticks) {
                break;
            }
            continue;
        }

        const uint32_t v_req    = *v_req_opt;
        const uint32_t i_req    = *i_req_opt;
        const uint32_t v_actual = *v_actual_opt;

        // Digital CMD_VREQ (50 mV LSB) must match target tightly (±200 mV) within [9V, ceiling]
        const bool vreq_in_window =
            (v_req >= kAbsoluteMinVoltageMv) &&
            (v_req <= ceiling_mv) &&
            (v_req >= _config.min_voltage_mv) &&
            (v_req + kVreqToleranceMv >= target_voltage_mv) &&
            (v_req <= target_voltage_mv + kVreqToleranceMv);

        // Digital CMD_IREQ (10 mA LSB) must match the actual AP33772S 4-bit CURRENT_SEL bin span
        const bool ireq_in_window = AP33772S::isIreqInBin(i_req, target_current_ma);

        // On same-voltage seamless transitions, always require a fresh READY event when interrupts are enabled
        const bool transition_confirmed = !same_voltage_update || !use_interrupts || ready_seen;

        // Live ADC CMD_VOLTAGE (80 mV LSB) must sit within [UVP_CUTOFF, OVP_CUTOFF] and ±(5% + 240 mV)
        const bool voltage_in_window =
            (v_actual >= ROTOPD_VBUS_UVP_CUTOFF_MV) &&
            (v_actual <= ROTOPD_VBUS_OVP_CUTOFF_MV) &&
            (v_actual + live_tol_mv >= target_voltage_mv) &&
            (v_actual <= target_voltage_mv + live_tol_mv);

        if (msg_res == 1 && vreq_in_window && ireq_in_window && transition_confirmed && voltage_in_window) {
            ESP_LOGI(TAG, "Contract verified! VOLTAGE = %lu mV, VREQ = %lu mV, IREQ = %lu mA (Target: %lu mV @ %lu mA, attempt %lu, msg_res = 1).",
                     static_cast<unsigned long>(v_actual),
                     static_cast<unsigned long>(v_req),
                     static_cast<unsigned long>(i_req),
                     static_cast<unsigned long>(target_voltage_mv),
                     static_cast<unsigned long>(target_current_ma),
                     static_cast<unsigned long>(attempt));
            restore_saved_events();
            return true;
        }

        if (msg_res == 1 && vreq_in_window && ireq_in_window && transition_confirmed &&
            vout_isolated && v_actual < ROTOPD_VBUS_UVP_CUTOFF_MV) {
            ESP_LOGI(TAG, "Contract accepted while VOUT isolated! VREQ = %lu mV, IREQ = %lu mA (VOLTAGE = %lu mV, Target: %lu mV, attempt %lu, msg_res = 1).",
                     static_cast<unsigned long>(v_req),
                     static_cast<unsigned long>(i_req),
                     static_cast<unsigned long>(v_actual),
                     static_cast<unsigned long>(target_voltage_mv),
                     static_cast<unsigned long>(attempt));
            restore_saved_events();
            return true;
        }

        ESP_LOGD(TAG, "Settle attempt %lu: VOLTAGE = %lu mV, VREQ = %lu mV, IREQ = %lu mA (target %lu mV @ %lu mA, msg_res=%u)...",
                 static_cast<unsigned long>(attempt),
                 static_cast<unsigned long>(v_actual),
                 static_cast<unsigned long>(v_req),
                 static_cast<unsigned long>(i_req),
                 static_cast<unsigned long>(target_voltage_mv),
                 static_cast<unsigned long>(expected_ireq_ma),
                 msg_res);

        if ((xTaskGetTickCount() - start_tick) >= deadline_ticks) {
            break;
        }
    }

    const uint32_t v_final    = _pd.tryReadVoltage().value_or(0);
    const uint32_t vreq_final = _pd.tryReadVREQ().value_or(0);
    const uint32_t ireq_final = _pd.tryReadIREQ().value_or(0);
    const uint8_t  final_res  = _pd.tryReadMsgResult().value_or(0);
    ESP_LOGW(TAG, "Voltage settling timed out (%lu ms) for target %lu mV: final VOLTAGE = %lu mV, VREQ = %lu mV, IREQ = %lu mA, msg_res = %u.",
             static_cast<unsigned long>(timeout_ms),
             static_cast<unsigned long>(target_voltage_mv),
             static_cast<unsigned long>(v_final),
             static_cast<unsigned long>(vreq_final),
             static_cast<unsigned long>(ireq_final),
             final_res);
    restore_saved_events();
    return false;
}

CandidateList PowerNegotiator::buildCandidateList() const noexcept
{
    CandidateList list{};
    const uint32_t ceiling_mv = std::min({_config.target_voltage_mv, _config.max_voltage_mv, kAbsoluteMaxVoltageMv});
    const uint32_t floor_mv   = std::max(_config.min_voltage_mv, kAbsoluteMinVoltageMv);

    for (int i = 1; i <= static_cast<int>(AP33772S::kMaxPdoEntries); ++i) {
        const auto opt = _pd.getPDOEntry(i);
        if (!opt.has_value()) continue;
        const auto &entry = *opt;

        uint32_t achievable_mv = 0;
        if (!entry.is_apdo) {
            achievable_mv = entry.max_mv;
        } else if (entry.is_epr) {
            const uint32_t max_v = std::min(entry.max_mv, ceiling_mv);
            achievable_mv = (max_v / 200u) * 200u;
        } else {
            const uint32_t max_v = std::min(entry.max_mv, ceiling_mv);
            achievable_mv = (max_v / 100u) * 100u;
        }

        if (achievable_mv >= floor_mv && achievable_mv <= ceiling_mv &&
            achievable_mv >= entry.min_mv && list.count < list.items.size()) {
            const uint32_t safe_ma = calculateSafeCurrent(achievable_mv, entry.max_ma);
            // AP33772S Bin 0 encodes 1'000 mA minimum; safe_ma already enforces max_current_ma and max_power_w
            constexpr uint32_t kMinRepresentableCurrentMa = 1'000u;
            if (safe_ma >= kMinRepresentableCurrentMa) {
                list.items[list.count++] = { entry, achievable_mv, safe_ma };
            }
        }
    }

    std::ranges::sort(list.active(), [](const NegotiationCandidate &a, const NegotiationCandidate &b) {
        if (a.target_voltage_mv != b.target_voltage_mv) {
            return a.target_voltage_mv > b.target_voltage_mv;
        }
        if (a.target_current_ma != b.target_current_ma) {
            return a.target_current_ma > b.target_current_ma;
        }
        if (!a.entry.is_apdo && b.entry.is_apdo) {
            return true;
        }
        if (a.entry.is_apdo && !b.entry.is_apdo) {
            return false;
        }
        return a.entry.is_epr && !b.entry.is_epr;
    });

    return list;
}

std::optional<NegotiationCandidate> PowerNegotiator::selectBestCandidate() const noexcept
{
    const CandidateList list = buildCandidateList();
    if (list.empty()) {
        return std::nullopt;
    }
    return list.items[0];
}

bool PowerNegotiator::shouldRenegotiate(const NegotiationCandidate &best) const noexcept
{
    if (!_active_contract.valid) {
        return true;
    }
    return (_active_contract.pdo_index != best.entry.index) ||
           (_active_contract.voltage_mv != best.target_voltage_mv) ||
           (_active_contract.current_ma != best.target_current_ma) ||
           (_active_contract.is_epr != best.entry.is_epr) ||
           (_active_contract.is_apdo != best.entry.is_apdo);
}

bool PowerNegotiator::attemptCandidate(
    const NegotiationCandidate &cand,
    const bool use_interrupts,
    const bool vout_isolated,
    std::atomic<bool> &avs_active,
    std::atomic<bool> &negotiation_ready,
    const std::atomic<bool> &fault_active,
    const std::atomic<bool> *const shutdown_requested)
{
    const auto &entry = cand.entry;
    const uint32_t req_mv = cand.target_voltage_mv;
    const uint32_t req_ma = cand.target_current_ma;

    ESP_LOGI(TAG, "Attempting PDO #%d: %.1fV (%lu mV) @ %lu mA (Type: %s %s)...",
             entry.index,
             static_cast<float>(req_mv) / 1000.0f,
             static_cast<unsigned long>(req_mv),
             static_cast<unsigned long>(req_ma),
             entry.is_epr ? "EPR" : "SPR",
             entry.is_apdo ? (entry.is_epr ? "AVS" : "PPS") : "Fixed");

    prepareForNegotiation(use_interrupts, negotiation_ready);

    bool tx_ok = false;
    if (!entry.is_apdo) {
        avs_active.store(false);
        tx_ok = _pd.setFixPDO(entry.index, req_ma);
    } else if (entry.is_epr) {
        tx_ok = _pd.setAVSPDO(entry.index, req_mv, req_ma);
    } else {
        avs_active.store(false);
        tx_ok = _pd.setPPSPDO(entry.index, req_mv, req_ma);
    }

    if (!tx_ok) {
        avs_active.store(false);
        _pd.clearActiveApdo();
        ESP_LOGW(TAG, "PDO #%d I2C transmit failed. Trying next candidate...", entry.index);
        return false;
    }

    const uint32_t deadline_ms = entry.is_epr ? kEprContractTimeoutMs : kSprContractTimeoutMs;
    if (waitForContractSettling(use_interrupts, req_mv, req_ma, vout_isolated, fault_active, deadline_ms, shutdown_requested)) {
        if (entry.is_apdo && entry.is_epr) {
            avs_active.store(true);
        }
        _active_contract = {
            entry.index,
            req_mv,
            req_ma,
            entry.is_epr,
            entry.is_apdo,
            true
        };
        ESP_LOGI(TAG, "SUCCESS: Contract established: %.1fV (%lu mV) @ %lu mA (PDO #%d).",
                 static_cast<float>(req_mv) / 1000.0f,
                 static_cast<unsigned long>(req_mv),
                 static_cast<unsigned long>(req_ma),
                 entry.index);
        return true;
    }

    avs_active.store(false);
    _pd.clearActiveApdo();
    ESP_LOGW(TAG, "PDO #%d (%.1fV) failed to establish contract. Trying next highest candidate...",
             entry.index, static_cast<float>(req_mv) / 1000.0f);
    return false;
}

bool PowerNegotiator::negotiate(
    std::atomic<bool> &avs_active,
    std::atomic<bool> &negotiation_ready,
    const std::atomic<bool> &fault_active,
    const bool vout_isolated,
    const bool use_interrupts,
    const std::atomic<bool> *const shutdown_requested)
{
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, " USB-PD Contract Negotiation Starting");
    ESP_LOGI(TAG, " Target Ceiling: %.1fV | Min Lockout: %.1fV | Max Power: %luW",
             static_cast<float>(std::min(_config.target_voltage_mv, _config.max_voltage_mv)) / 1000.0f,
             static_cast<float>(_config.min_voltage_mv) / 1000.0f,
             static_cast<unsigned long>(_config.max_power_w));
    ESP_LOGI(TAG, " HIGHEST VOLTAGE FIRST POLICY: Exhaustively seeking highest voltage <= target.");
    ESP_LOGI(TAG, "==================================================");

    constexpr uint32_t kMaxNewPdoRestarts = 2;
    for (uint32_t pass = 0; pass <= kMaxNewPdoRestarts; ++pass) {
        logDetectedProfiles();

        const CandidateList candidates = buildCandidateList();
        if (candidates.empty()) {
            const uint32_t v_current = _pd.tryReadVoltage().value_or(0);
            avs_active.store(false);
            _pd.clearActiveApdo();
            clearActiveContract();
            ESP_LOGE(TAG, "FATAL: No advertised PDO meets minimum requirement (>= %.1fV). Current VBUS: %lu mV. VOUT switch will remain OFF.",
                     static_cast<float>(_config.min_voltage_mv) / 1000.0f,
                     static_cast<unsigned long>(v_current));
            return false;
        }

        ESP_LOGI(TAG, "Found %zu eligible candidates. Ranked order (Highest Voltage First):", candidates.count);
        for (size_t i = 0; i < candidates.count; ++i) {
            const auto &c = candidates.items[i];
            ESP_LOGI(TAG, "  Rank #%zu: PDO #%d -> %.1fV (%lu mV) @ %lu mA (%s %s)",
                     i + 1,
                     c.entry.index,
                     static_cast<float>(c.target_voltage_mv) / 1000.0f,
                     static_cast<unsigned long>(c.target_voltage_mv),
                     static_cast<unsigned long>(c.target_current_ma),
                     c.entry.is_epr ? "EPR" : "SPR",
                     c.entry.is_apdo ? (c.entry.is_epr ? "AVS" : "PPS") : "Fixed");
        }

        bool restart_for_newpdo = false;
        for (const auto &cand : candidates.active()) {
            if (esp_task_wdt_status(nullptr) == ESP_OK) {
                (void)esp_task_wdt_reset();
            }
            if (fault_active.load() || (shutdown_requested != nullptr && shutdown_requested->load())) {
                break;
            }
            if (attemptCandidate(cand, use_interrupts, vout_isolated, avs_active, negotiation_ready, fault_active, shutdown_requested)) {
                return true;
            }

            // Never fall through to a stale PDO index if the charger re-advertised capabilities mid-negotiation
            if (use_interrupts) {
                uint32_t pending_bits = 0;
                const BaseType_t has_pending = xTaskNotifyWait(0, std::to_underlying(RotoEvent::NewPdo), &pending_bits, 0);
                const uint32_t non_newpdo_bits = pending_bits & ~std::to_underlying(RotoEvent::NewPdo);
                if (has_pending == pdTRUE && non_newpdo_bits != 0) {
                    xTaskNotify(xTaskGetCurrentTaskHandle(), non_newpdo_bits, eSetBits);
                }
                if (has_pending == pdTRUE && (pending_bits & std::to_underlying(RotoEvent::NewPdo)) != 0) {
                    if (pass < kMaxNewPdoRestarts && _pd.readSourceCapabilities()) {
                        ESP_LOGI(TAG, "NEWPDO arrived during negotiation; refreshing PDO table (pass %lu/%lu).",
                                 static_cast<unsigned long>(pass + 1),
                                 static_cast<unsigned long>(kMaxNewPdoRestarts));
                        restart_for_newpdo = true;
                    } else {
                        xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::NewPdo), eSetBits);
                    }
                    break;
                }
            }
        }

        if (!restart_for_newpdo) {
            break;
        }
    }

    const uint32_t v_final = _pd.tryReadVoltage().value_or(0);
    ESP_LOGE(TAG, "FATAL: All eligible PDO negotiations failed. Current VBUS: %lu mV. VOUT switch will remain OFF.",
             static_cast<unsigned long>(v_final));
    avs_active.store(false);
    _pd.clearActiveApdo();
    clearActiveContract();
    return false;
}
