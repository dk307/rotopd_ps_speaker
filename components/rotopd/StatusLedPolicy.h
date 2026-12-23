#pragma once

#include <cstdint>

#include "RotoPDController.h"

/**
 * @brief High-level semantic states for the GPIO 2 red status LED.
 *
 * The LED remains OFF during normal healthy operation and intentional host
 * power-off (PWR_OFF / PWR_CYCLE). It double-blinks Lockout whenever VOUT is
 * OFF without a fault or power-off latch (including during initial boot
 * negotiation before the first contract settles).
 */
enum class StatusLedState : uint8_t {
    Off,       // Healthy (VOUT ON) or intentional host power-off
    Lockout,   // No valid PD contract / < 9.0 V lockout (VOUT OFF, no fault)
    Fault,     // Latched hardware fault (OCP, OVP, OTP, UVP, keep-alive/I2C loss)
    InitError, // Fatal boot/initialization failure (Wire / controller / UART)
};

/**
 * @brief Pure mapping from a controller telemetry snapshot to the target LED state.
 *
 * Priority order:
 *   1. fault_active       -> Fault (always shown, even if power_off_latched is also set)
 *   2. power_off_latched  -> Off   (intentional host PWR_OFF / PWR_CYCLE)
 *   3. output_enabled     -> Off   (healthy energized output)
 *   4. otherwise          -> Lockout (VOUT held OFF due to missing/invalid PD contract)
 */
[[nodiscard]] constexpr StatusLedState evaluateStatusLedState(const RotoPDTelemetry &t) noexcept
{
    if (t.fault_active) {
        return StatusLedState::Fault;
    }
    if (t.power_off_latched || t.output_enabled) {
        return StatusLedState::Off;
    }
    return StatusLedState::Lockout;
}
