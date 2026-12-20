#pragma once

/**
 * @brief Platform hardware utility for managing ESP32-S3 wireless radio subsystems.
 * 
 * Enforces the Single Responsibility Principle (SRP) by isolating ESP32-specific
 * radio power domain controls, clock gating, and hardware isolation away from
 * application and peripheral controller logic.
 */
class EspRadio final {
public:
    EspRadio() = delete;

    /**
     * @brief Completely disable, isolate, and gate off all Wi-Fi and Bluetooth radio hardware.
     * 
     * Performs silicon-level shutdown:
     * 1. Forces power-down and isolation on the digital modem power domain (RTC_CNTL).
     * 2. Gates off all Wi-Fi MAC, Wi-Fi baseband, and Bluetooth baseband clocks (SYSCON).
     * 3. Holds wireless modem hardware blocks in reset to eliminate idle power draw.
     */
    static void disableAll() noexcept;
};
