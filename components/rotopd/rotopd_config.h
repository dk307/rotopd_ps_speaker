#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "hal/i2c_types.h"
#include "freertos/FreeRTOS.h"

// =============================================================================
// RotoPD 150W - Pin Configuration
// Adjust these GPIO numbers to match your board wiring as needed
// =============================================================================
inline constexpr i2c_port_t ROTOPD_I2C_PORT          = I2C_NUM_0;
inline constexpr gpio_num_t ROTOPD_I2C_SDA_GPIO      = GPIO_NUM_10;    // J4 Pin 4 (SDA_3V3)
inline constexpr gpio_num_t ROTOPD_I2C_SCL_GPIO      = GPIO_NUM_11;    // J4 Pin 5 (SCL_3V3)
inline constexpr gpio_num_t ROTOPD_INT_GPIO          = GPIO_NUM_12;    // J4 Pin 3 (PD_INT_3V - Active HIGH)
inline constexpr gpio_num_t ROTOPD_STATUS_LED_GPIO   = GPIO_NUM_2;     // Red status LED (normally OFF)
inline constexpr bool       ROTOPD_STATUS_LED_ACTIVE_HIGH = true;      // Active-HIGH GPIO drive
inline constexpr uint32_t   ROTOPD_I2C_FREQ_HZ       = 100'000;        // 100 kHz

// =============================================================================
// Voltage & Power Negotiation Parameters (Phase 2)
// Strict Safety Envelope: Output voltage must NEVER exceed 24.0V or be below 9.0V
// =============================================================================
inline constexpr uint32_t   ROTOPD_TARGET_VOLTAGE_MV   = 24'000;         // 24.0V target
inline constexpr uint32_t   ROTOPD_MIN_VOLTAGE_MV      = 9'000;          // 9.0V minimum required
inline constexpr uint32_t   ROTOPD_MAX_VOLTAGE_MV      = 24'000;         // 24.0V maximum allowed (hard ceiling)
inline constexpr uint32_t   ROTOPD_MAX_CURRENT_MA      = 5'000;          // 5000 mA (5.0A)
inline constexpr uint32_t   ROTOPD_MAX_POWER_W         = 150;            // 150W board rating

// Hard envelope cutoffs for output switch pre-energization and continuous runtime monitoring
// Contract floor & VSELMIN remain >= 9000 mV; live ADC UVP (8300 mV) allows 9.0V ±5% (8.55V) minus drop/ADC step
inline constexpr uint32_t   ROTOPD_VBUS_UVP_CUTOFF_MV  = 8'300;          // Live ADC UVP cutoff: 9.0V -5% - margin
inline constexpr uint32_t   ROTOPD_VBUS_OVP_CUTOFF_MV  = 25'500;         // Hard OVP cutoff: 24.0V + 1.5V max regulation/ADC margin

// =============================================================================
// Dual-Core Task Configuration
// =============================================================================
inline constexpr BaseType_t  ROTOPD_SAFETY_CORE_ID    = 0;              // Core 0: High-Priority Safety & Keep-Alive
inline constexpr BaseType_t  ROTOPD_APP_CORE_ID       = 1;              // Core 1: Telemetry & Application Logic

inline constexpr UBaseType_t ROTOPD_SAFETY_TASK_PRIO  = 10;             // High priority for instant fault response
inline constexpr UBaseType_t ROTOPD_APP_TASK_PRIO     = 5;              // Normal priority for telemetry/logging

inline constexpr uint32_t    ROTOPD_SAFETY_STACK_SIZE = 4'096;
inline constexpr uint32_t    ROTOPD_APP_STACK_SIZE    = 4'096;

// Interval for USB-PD 3.1 Extended Power Range (AVS) keep-alive packet (milliseconds)
// Centered cleanly inside USB-PD 3.1 tSinkEPRKeepAlive (250-500 ms)
inline constexpr uint32_t    ROTOPD_AVS_KEEPALIVE_MS  = 350;

// Interval for telemetry logging on Core 1 (milliseconds)
inline constexpr uint32_t    ROTOPD_TELEMETRY_MS      = 1'000;

// Bounded event-driven wait for Wave 2 EPR_Source_Capabilities (NEWPDO) when only SPR PDOs
// are present on cold boot and target_voltage_mv > 20V. Wakes immediately on NEWPDO (0 ms
// extra delay once EPR arrives); falls back to SPR on SPR-only chargers after this window.
inline constexpr uint32_t    ROTOPD_EPR_WAVE2_WAIT_MS = 600;

// =============================================================================
// Host UART Telemetry & Power Control Protocol (Raspberry Pi 4)
// Dedicated UART1 — never share with UART0 log output
// =============================================================================
inline constexpr int         ROTOPD_UART_PORT_NUM      = 1;              // UART_NUM_1
inline constexpr int         ROTOPD_UART_TX_PIN        = 44;             // GPIO_NUM_44 (default U0RXD input on boot; ESP32 TX -> Pi RX)
inline constexpr int         ROTOPD_UART_RX_PIN        = 35;             // GPIO_NUM_35 (ESP32 RX <- Pi TX; avoid if Octal PSRAM/Flash enabled)
#if defined(CONFIG_SPIRAM_MODE_OCTAL) || defined(CONFIG_ESPTOOLPY_OCT_FLASH)
static_assert(ROTOPD_UART_RX_PIN < 33 || ROTOPD_UART_RX_PIN > 37,
              "ROTOPD_UART_RX_PIN conflicts with ESP32-S3 Octal Flash/PSRAM pins (GPIO33-37)");
#endif
inline constexpr int         ROTOPD_UART_BAUD_RATE     = 19'200;
inline constexpr BaseType_t  ROTOPD_UART_CORE_ID       = 1;              // Core 1: below PD app/safety priorities
inline constexpr UBaseType_t ROTOPD_UART_TASK_PRIO     = 4;
inline constexpr uint32_t    ROTOPD_UART_STACK_SIZE    = 4'096;
inline constexpr size_t      ROTOPD_UART_MAX_LINE_LEN  = 128;
inline constexpr uint32_t    ROTOPD_UART_PWR_OFF_MIN_S      = 10;
inline constexpr uint32_t    ROTOPD_UART_PWR_OFF_MAX_S      = 300;
inline constexpr uint32_t    ROTOPD_UART_PWR_CYCLE_OFF_MIN_S = 1;
inline constexpr uint32_t    ROTOPD_UART_PWR_CYCLE_OFF_MAX_S = 300;

// =============================================================================
// Inter-Task Real-Time Event Notification Bits (Event-Driven Architecture)
// Eliminates all arbitrary wait delays in favor of hardware interrupt events
// =============================================================================
enum class RotoEvent : uint32_t {
    NewPdo   = 1u << 0, // AP33772S received Source Capabilities from USB-PD charger
    Ready    = 1u << 1, // AP33772S contract negotiation complete & voltage stable
    Fault    = 1u << 2, // Hardware protection fault triggered (OCP, OVP, OTP, UVP)
    Shutdown = 1u << 3  // Controller stopping cleanly
};
