# AGENTS.md — AI Agent Guidance & Repository Architecture

Welcome, AI Agent! This file is your operational manual, architectural blueprint, and safety checklist for working in the **CentyLab RotoPD (150W USB-C PD 3.1) ESP32-S3 Controller** repository.

---

## 1. Project Mission & Hardware Overview

The goal of this project is to safely and reliably control a **CentyLab RotoPD 150W USB-C PD 3.1 Sink breakout board** using an **ESP32-S3** microcontroller over **I2C** and a dedicated **active-HIGH hardware interrupt (`PD_INT_3V`)**.

### Hardware Block Diagram
```
       ESP32-S3 Board                                 RotoPD (150W Version)
 ┌─────────────────────────┐                        ┌───────────────────────────────┐
 │                         │ ◄── +5V ───────────────┤ J4 Pin 7: +5V (TPS62933 2A)   │
 │                         │ ─── GND ──────────────►│ J4 Pin 8: GND                 │
 │                         │ ─── +3.3V ────────────►│ J4 Pin 6: +3.3V Ref (BSS138)  │
 │  GPIO_NUM_11 (SCL)      │ ─── SCL ──────────────►│ J4 Pin 5: SCL_3V3             │
 │  GPIO_NUM_10 (SDA)      │ ◄── SDA ──────────────►│ J4 Pin 4: SDA_3V3             │
 │  GPIO_NUM_12 (INT)      │ ◄── INT (HIGH) ────────┤ J4 Pin 3: PD_INT_3V           │
 └─────────────────────────┘                        └───────────────────────────────┘
                                                                    │
                                                            TPS62933 Buck Converter
                                                            (Tapped BEFORE MOSFETs)
                                                                    │
                                                            Back-to-Back NMOS
                                                            Power Switch (AON7262E)
                                                                    │
                                                                    ▼
                                                            Screw Terminal J3 (VOUT)
                                                            150W Switched Output
```

### Key Hardware Facts
- **Sink Controller**: Diodes Incorporated **AP33772S** (I2C address `0x52`).
- **Power Architecture**: The on-board buck converter (TPS62933) is tapped **upstream** of the back-to-back load MOSFETs. The ESP32 receives steady 5V continuously upon USB-C plug-in, even when the load output switch is completely de-energized.
- **Power Ratings**: Target voltage is **24.0V**; minimum lockout threshold is **9.0V**; absolute maximum board rating is **30.0V / 5.0A / 150W**.

---

## 2. Critical Safety Invariants (DO NOT VIOLATE)

When making code modifications, you **must strictly adhere** to the following safety invariants to prevent catastrophic hardware damage to connected loads or the board:

1. **5V Auto-ON Pass-Through Prevention**:
   - The AP33772S hardware state machine auto-connects 5V to VOUT on initial boot because default `VSELMIN` is 5V.
   - **Invariant**: On boot, the firmware MUST immediately write `CMD_SYSTEM (0x06) = 0x11` (Force VOUT OFF) and configure `CMD_VSELMIN (0x16) = 9000 mV (0x2D)`. VOUT must NEVER be turned ON until negotiation has verified $V_{BUS} \ge 9000\,\text{mV}$.

2. **Active-HIGH Hardware Interrupt**:
   - The AP33772S `PD_INT` line is **Active-HIGH** (logic 1 when interrupt fires, logic 0 idle).
   - Routed to ESP32 via a resistive divider ($5.1\,\text{k}\Omega / 10\,\text{k}\Omega$) to `GPIO_NUM_12` (`ROTOPD_INT_GPIO`).
   - **Invariant**: Must configure `GPIO_INTR_POSEDGE` (rising edge) with an internal pull-down enabled (`GPIO_PULLDOWN_ENABLE`, keeping peak pin voltage $\le 3.28\,\text{V}$). Never configure as active-low or level-triggered without re-arming.

3. **5.0A Clamping (CentyLab Vendor Bug)**:
   - In standard AP33772S driver implementations, `((5000 - 1250) / 250) + 1 = 16`. Storing 16 into the 4-bit `CURRENT_SEL` field overflows to 0 ($1.00\text{A}$).
   - **Invariant**: Always clamp `currentMap()` to maximum 15 (`0x0F` = 5.0A) and map `4500–4999 mA` to bin 14.

4. **USB-PD 3.1 EPR AVS & SPR PPS Keep-Alive Refresh**:
   - USB-PD 3.1 Extended Power Range (AVS) profiles ($>20\text{V}$, e.g. 24V) require periodic keep-alive refresh packets (`CMD_PD_REQMSG`) within `tSinkEPRKeepAlive` (`250–500 ms`). SPR PPS profiles require keep-alive within `tPPSRequest` (`10 s`).
   - **Invariant**: Core 0 safety task must execute `_pd.refreshAVS()` every `350 ms` (`ROTOPD_AVS_KEEPALIVE_MS`) when AVS is active, and `_pd.refreshPPS()` every `3'000 ms` when PPS is active.

5. **Hardware Fault Immediate Isolation**:
   - The moment an OCP, OVP, OTP, or UVP (when `VOUT` is ON) flag is read in the `STATUS` register (`0x01`), the firmware MUST immediately force the load switch OFF (`_pd.setOutput(0)`), latch atomic fault state, and refuse to re-energize until power cycle.

6. **Unified Highest Voltage First (Up to 24.0V) Negotiation Engine**:
   - The primary objective is to obtain the **highest achievable voltage up to `min(target_voltage_mv, max_voltage_mv, 24'000 mV)`** that the connected USB-PD source can safely supply, strictly bounded by the $[9\,000\,\text{mV}, 24\,000\,\text{mV}]$ contract envelope.
   - **Candidate Evaluation**: Evaluates all 13 PDO entries in a fixed stack `CandidateList` (zero heap allocation), enforcing `DETECT == 1` and valid `voltage_min` codes (`1` or `2`).
   - **Strict Ranking Order**:
     1. Voltage descending (24V > 21V > 20V > 15V > 9V)
     2. Current descending (higher power delivery capacity)
     3. Fixed PDO preferred over variable APDO when voltage and current are equal
     4. EPR AVS preferred over SPR PPS when voltage and current are equal
   - **Stale Notification Prevention**: Always call `prepareForNegotiation` to drain pending FreeRTOS task notifications (`xTaskNotifyWait(0, RotoEvent::Ready, ...)` with 0 timeout) *prior* to transmitting each PDO request over I2C.
   - **Digital VREQ + Analog ADC Verification Loop**: Never evaluate negotiation success from a single unverified read. Use `waitForContractSettling` (`1'250 ms` EPR deadline, `1'000 ms` SPR deadline), verifying digital `CMD_VREQ` to `±200 mV` and live ADC `CMD_VOLTAGE` to `±(5% + 240 mV)` (or `vout_isolated` when `VOUT` is intentionally open). Fail fast on `CMD_PD_MSGRLT >= 2` or `RotoEvent::Fault`.
   - **Seamless Downward Step & Runtime `NEWPDO` Upgrades**: If candidate #1 fails or is rejected, the engine attempts candidate #2 down the ranked list. At runtime, Wave 2 `EPR_Source_Capabilities` or multi-port reallocations within `[9.0V, 24.0V]` re-negotiate seamlessly without isolating `VOUT` (isolating `VOUT` only if capabilities drop `< 9.0V`, re-negotiation fails, or a fault occurs).

7. **Strict Output Voltage Safety Envelope [9.0V – 24.0V]**:
   - **Configuration Clamping**: `ROTOPD_MAX_VOLTAGE_MV` is capped at $24'000\,\text{mV}$, and `ROTOPD_MIN_VOLTAGE_MV` is strictly $9'000\,\text{mV}$. Live ADC UVP (`ROTOPD_VBUS_UVP_CUTOFF_MV`) is `8'300 mV` (covering `9.0 V ± 5%` regulation minus cable/shunt drop), and live ADC OVP (`ROTOPD_VBUS_OVP_CUTOFF_MV`) is `25'500 mV`.
   - **Driver-Level Safety Guards**: `AP33772S::setFixPDO`, `setPPSPDO`, `setAVSPDO`, `refreshAVS`, and `refreshPPS` reject any request outside $[9'000, 24'000]\,\text{mV}$ before transmitting I2C packets.
   - **Synchronous Startup Safety**: `RotoPDController::begin()` synchronously programs and verifies `CMD_SYSTEM = 0x11` (VOUT OFF), `CMD_VSELMIN = 9000 mV`, `OVPTHR = +1440 mV`, `OTPTHR = 85 °C`, `CMD_PDCONFIG`, `CMD_CONFIG`, and `CMD_MASK` before launching FreeRTOS tasks or enabling the GPIO ISR.
   - **Pre-Energization Dual Gate**: `RotoPDController::setOutput(true)` verifies `VREQ` in $[9'000\,\text{mV}, 24'000\,\text{mV}]$ and live `VOLTAGE` in $[8'300\,\text{mV}, 25'500\,\text{mV}]$.
   - **Dual-Core Continuous Safety Monitoring**: Core 0 (`safetyTaskLoop`) reacts in $<10\,\mu\text{s}$ to silicon `PD_INT` protection flags (OCP, OVP, OTP, UVP) and Core 1 (`appTaskLoop`, every `1'000 ms` with `esp_task_wdt`) verifies live $V_{BUS} \in [8'300\,\text{mV}, 25'500\,\text{mV}]$.

8. **100% Event-Driven Architecture (Zero Arbitrary Waits)**:
   - The RotoPD board connects `PD_INT_3V` to `GPIO_NUM_12`. The AP33772S controller asserts `NEWPDO_MSK` the microsecond `Source_Capabilities` arrive, and `READY_MSK` the microsecond the power supply establishes the negotiated voltage (`PS_RDY`).
   - **Invariant**: Never introduce blind sleeps or arbitrary `delay()`/`vTaskDelay()` in startup or negotiation loops. Synchronize tasks event-driven via FreeRTOS `xTaskNotifyWait` (`SafetyEvent`, `RotoEvent`), use `TwoWire::recoverBusLocked()` (`i2c_master_bus_reset`) for `0 ms` I2C error recovery, and use `StaticEventGroup_t` in `stop()` for `0 ms` race-free teardown.

---

## 3. Architecture & Separation of Concerns (SRP)

The codebase strictly enforces the Single Responsibility Principle across dedicated classes:

| Class | Location | Primary Responsibility |
| :--- | :--- | :--- |
| `EspRadio` | [`main/EspRadio.h`](main/EspRadio.h) | Platform hardware radio isolation. Forces power-down of Wi-Fi/BT modems, gates baseband/MAC clocks, and holds modem in reset. |
| `TwoWire` | [`components/rotopd/ap33772s/Wire.h`](components/rotopd/ap33772s/Wire.h) | ESP-IDF `driver/i2c_master.h` driver bridge with recursive FreeRTOS mutex. Shared across all bus devices. |
| `AP33772S` | [`components/rotopd/ap33772s/AP33772S.h`](components/rotopd/ap33772s/AP33772S.h) | Low-level driver for AP33772S. Manages I2C registers, ADC voltage/current readings, and raw PDO parsing. |
| `PowerNegotiator` | [`components/rotopd/PowerNegotiator.h`](components/rotopd/PowerNegotiator.h) | USB-PD 3.1 negotiation engine. Evaluates EPR AVS, Fixed, and PPS PDOs. Target: 24V; Min: 9V; Fallback search. |
| `RotoPDController`| [`components/rotopd/RotoPDController.h`](components/rotopd/RotoPDController.h) | Dual-core FreeRTOS task coordinator (Core 0 safety ISR, Core 1 telemetry), fault latching, atomic state snapshot. |
| `StatusLed` | [`components/rotopd/StatusLed.h`](components/rotopd/StatusLed.h) | Red status LED on `GPIO_NUM_2` driven via `espressif/led_indicator` (OFF in normal operation; signals lockout, fault, and init error). |
| `app_main` | [`main/main.cpp`](main/main.cpp) | Lean application composition root. Powers down radios, initializes status LED & shared `Wire`, and launches controller. |

### Core Pinning & Task Model
- **Core 0 (`rotopd_safety`, Priority 10)**: Real-time safety engine. Triggered by `PD_INT_3V` (`GPIO12`) ISR via `xTaskNotifyFromISR(SafetyEvent::IrqFired)`. Wakes in $<10\,\mu\text{s}$ to read `STATUS` register. Performs `350 ms` AVS and `3'000 ms` PPS keep-alive refreshes.
- **Core 1 (`rotopd_app`, Priority 5)**: Application state machine, Phase 1/Phase 2 contract negotiation, reactive `NEWPDO` handling, and `1'000 ms` telemetry sampling loop supervised by `esp_task_wdt`.

---

## 4. Modern C++ Coding Standards & Rules

The project compiles with **GCC 15.2.0** targeting **C++23** (`-std=gnu++26` / `cxx_std_23`):

1. **Strictly Zero `#define` Macros**:
   - Use `inline constexpr` variables or scoped `enum class`. Do not introduce `#define` for constants or configuration.
2. **Strictly No Magic Numbers**:
   - Delays, timeouts, margins, and thresholds must be declared as localized `constexpr` variables scoped inside the method or class where used.
3. **No Out-Parameters**:
   - Prefer returning `std::optional<T>` for fallible lookups (e.g. `std::optional<PDO_Entry> getPDOEntry(int index)`).
4. **Buffer & Memory Safety**:
   - Use `std::array` instead of raw C-style arrays.
   - Use `std::span<const uint8_t>` for zero-copy read-only byte views in I2C operations.
5. **Bitmask Handling**:
   - Use strongly typed `enum class` with `std::to_underlying` (from `<utility>`) for bitwise register operations.
6. **Const Correctness & Attributes**:
   - Qualify all non-mutating methods with `const` and `noexcept` where applicable.
   - Mark non-discardable queries and getters with `[[nodiscard]]`.
7. **Digit Separators**:
   - Use standard C++ digit separators for clarity: `24'000`, `9'000`, `400'000`, `1'000'000ULL`.

---

## 5. Build, Flash, and Development Runbook

### Environment Setup
ESP-IDF v6.1 is installed in `/root/.espressif/v6.1/esp-idf`. Every shell session must be activated:
```bash
source /root/.espressif/tools/activate_idf_v6.1.sh
```

### Essential Commands
- **Build**:
  ```bash
  idf.py build
  ```
- **Clean**:
  ```bash
  idf.py fullclean
  ```
- **Flash** (adjust port if needed):
  ```bash
  idf.py -p /dev/ttyUSB0 flash
  ```
- **Monitor Serial Output**:
  ```bash
  idf.py -p /dev/ttyUSB0 monitor
  ```
- **Inspect Binary Size**:
  ```bash
  idf.py size
  ```

### Configuration Management (`sdkconfig.defaults`)
- **Never commit `sdkconfig` or `sdkconfig.old`** (both are gitignored).
- **Always commit [`sdkconfig.defaults`](sdkconfig.defaults)** containing only non-default overrides.
- After any `idf.py menuconfig` / Kconfig change, regenerate and commit it:
  ```bash
  idf.py save-defconfig
  ```
- Fresh clones automatically seed `sdkconfig` from `sdkconfig.defaults`. To re-apply updated defaults locally, back up any local overrides, delete `sdkconfig`, and run `idf.py reconfigure` (`reconfigure` alone only applies defaults to symbols not already present in `sdkconfig`).

---

## 6. Extending the Codebase (Future Work)

### Adding an I2C Screen (e.g. SSD1306/SH1106 OLED)
- The I2C bus initialization is intentionally decoupled from `RotoPDController` and executed in [`main.cpp`](main/main.cpp#L17-L24).
- Both RotoPD (`0x52`) and a display (`0x3C`) share `TwoWire Wire`.
- `Wire` provides thread-safe access via `Wire.lockBus()` and `Wire.unlockBus()` through an internal FreeRTOS recursive mutex.
- To display real-time metrics, register a listener with `controller.setTelemetryCallback([&](const RotoPDTelemetry &t) { ... });` or spawn a display task on Core 1 reading `controller.getTelemetry()`.
