# CentyLab RotoPD (150W) ESP32-S3 Controller Architecture & Findings

## 1. Executive Summary & Verified Hardware Schematic

This document specifies the software architecture, hardware findings, and implementation plan for controlling the **CentyLab RotoPD (150W USB-C PD 3.1 breakout board)** using an **ESP32-S3** microcontroller over **I2C** and a dedicated **hardware interrupt (`INT`)** line.

### Verified Connector Pinouts (from `RotoPD.kicad_sch` & `BOM.csv`):

```
       ESP32-S3 Board                                 RotoPD (150W Version)
 ┌─────────────────────────┐                        ┌───────────────────────────────┐
 │                         │ ◄── +5V ───────────────┤ J4 Pin 7: +5V (TPS62933 2A)   │
 │                         │ ─── GND ──────────────►│ J4 Pin 8: GND                 │
 │                         │ ─── +3.3V ────────────►│ J4 Pin 6: +3.3V Ref (BSS138)  │
 │  GPIO_NUM_11 (SCL)      │ ─── SCL ──────────────►│ J4 Pin 5: SCL_3V3             │
 │  GPIO_NUM_10 (SDA)      │ ◄── SDA ──────────────►│ J4 Pin 4: SDA_3V3             │
 │  GPIO_NUM_12 (INT)      │ ◄── INT (HIGH) ────────┤ J4 Pin 3: PD_INT_3V           │
 │                         │                        │ J4 Pin 2: USB_P (D+)          │
 │  (Optional QWIIC: J2)   │                        │ J4 Pin 1: USB_N (D-)          │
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
                                                            150W Switched Load
```

#### Pin Header `J4` (2.54mm Pitch, Rev V1.0 Schematic):
* **Pin 1 (`USB_N`) & Pin 2 (`USB_P`)**: USB 2.0 D-/D+ passthrough from USB-C connector.
* **Pin 3 (`PD_INT_3V`)**: **Active-HIGH** interrupt signal from AP33772S (divided by $R_{13}=5.1\text{k}\Omega / R_{14}=10\text{k}\Omega$ to $3.3\text{V}$).
* **Pin 4 (`SDA_3V3`)**: I2C Data ($3.3\text{V}$ logic, level-shifted via $Q_2$ BSS138).
* **Pin 5 (`SCL_3V3`)**: I2C Clock ($3.3\text{V}$ logic, level-shifted via $Q_1$ BSS138).
* **Pin 6 (`+3.3V`)**: Logic reference supply from ESP32 to power the $3.3\text{V}$ side of the BSS138 level shifter.
* **Pin 7 (`+5V`)**: Direct output from on-board TPS62933 buck regulator. Connects to ESP32 **5V/VIN**.
* **Pin 8 (`GND`)**: Common Ground.

#### Power Independence:
The schematic confirms that **buck converter $U_3$ (TPS62933) is powered directly from `VBUS_SENSED` (upstream of the power MOSFETs $U_4 / U_6$)**. 
* The ESP32 receives stable $5\text{V}$ power **at all times** when USB-C is connected, regardless of whether the VOUT MOSFET switch is ON or OFF.
* This allows the ESP32 to safely keep the power switch completely OFF while negotiating, and only engage it when the target voltage is locked.

---

## 2. Key Findings from Official Diodes AP33772S EVB Specification & GitHub Repositories

### Finding 1: `INT` Pin Polarity is Active-HIGH (Not Active-Low)
* **Datasheet Specification (Table 13, Pin 9 & Section 6.5)**:
  > *"Interrupt pin is used to inform external MCU. **LOW: normal; HIGH: interrupt occurred**."*  
  > *"When an interruptible event occurs, the AP33772S will set the INT level high (1)."*
* **Board Hardware**: `PD_INT` routes through a non-inverting 5V-to-3.3V resistor divider ($R_{13}=5.1\text{k}\Omega, R_{14}=10\text{k}\Omega$).
* **Firmware Requirement**: The ESP32 GPIO interrupt must be configured as **Rising Edge (`GPIO_INTR_POSEDGE`)** with an internal pull-down resistor enabled.

### Finding 2: Power-On Output Default Behavior (Auto-ON at 5V)
* **Datasheet Specification (Section 6.3 & Page 27)**:
  > *"During the 1st negotiation, the AP33772S requests the default PDO1@5V. Since VREQ voltage (5V) is equal to VSELMIN voltage (5V default), **the VOUT MOS switches turn 'ON' and VBUS is connected to VOUT.** Therefore, the default output of the AP33772S is 5V when connected to the PD source, which may damage this host appliance."*
* **Required Firmware Action**: To ensure the load stays completely disconnected until the negotiated voltage (e.g. 20V or 28V) is established, the MCU must write `0b00010001` to `CMD_SYSTEM` (`0x06`) to **Force VOUT OFF (`VOUTCTL = 1`)** immediately on boot, or increase `VSELMIN` (`0x16`) above 5V.

### Finding 3: CentyLab Library Bug — 5.0A Request Overflow
* **The Bug in `AP33772S.cpp`**:
  ```cpp
  int AP33772S::currentMap(int current) {
      if (current < 1250) return 0;
      return ((current - 1250) / 250) + 1;
  }
  ```
  When requesting $5000\text{mA}$ ($5.0\text{A}$ max for 150W):
  $$\frac{5000 - 1250}{250} + 1 = 15 + 1 = 16$$
  `CURRENT_SEL` is a 4-bit field in `PD_REQMSG` (bits 11:8, range $0\text{ to }15$). Storing `16` (`0b10000`) into a 4-bit field overflows and truncates to **`0`** (`0b0000`), commanding the power supply to deliver only **$1.00\text{A}$**! Furthermore, the range check `if (16 > pdo.current_max)` rejects the call before sending the I2C packet.
* **Correction**: Clamp `currentMap()` so that any current $\ge 5000\text{mA}$ returns `15` (`0x0F` = 5.00A max current).

### Finding 4: Uninitialized Stack Structs in Library
* In `setFixPDO()`, `RDO_DATA_T rdoData` is declared on the stack without initialization, leaving `VOLTAGE_SEL` with random stack memory.
* In `setAVSPDO()` and `setPPSPDO()`, `voltage_min_decoded` is only set conditionally, causing comparisons against garbage memory if `voltage_min == 0`.
* **Correction**: All structs must be explicitly value-initialized (`RDO_DATA_T rdoData = {};`) with safe fallback defaults ($15000\text{mV}$ for AVS, $3300\text{mV}$ for PPS).

### Finding 5: Back-Powering Prevention via Self-Powering
* GitHub issue `CentyLab/RotoPD #7` notes that powering the MCU from an external PC can back-feed 3.3V into RotoPD, holding VBUS at ~1.7V and preventing USB-C chargers from negotiating.
* In this project, **the ESP32 is powered exclusively from the RotoPD 5V buck**. When USB-C is unplugged, the entire system de-energizes to 0V ($vSafe0V$), eliminating this issue completely.

### Finding 6: Elimination of Arbitrary Vendor Delays (Pure Event-Driven Architecture)
* **Root Cause of Vendor Delays**: Generic vendor examples (Arduino/CentyLab/RP2040) insert arbitrary `delay(100)` to `delay(1000)` calls to wait blindly for USB Type-C CC line debounce ($t_{CCDebounce} = 100-200\,\text{ms}$) and AP33772S power-on reset. They do this because generic 4-pin breakout wiring lacks an interrupt connection.
* **Hardware Interrupt Solution**: RotoPD wires the active-HIGH `PD_INT_3V` line to `GPIO_NUM_12`. The AP33772S hardware state machine fires `PD_INT_3V`:
  1. `NEWPDO_MSK (1 << 2)`: The instant the charger sends its `Source_Capabilities` message and the PDO registers are populated.
  2. `READY_MSK (1 << 1)`: The instant power supply transition completes and the negotiated rail stabilizes (`PS_RDY`).
  3. `Protection Faults`: Instantly on OCP, OVP, OTP, or UVP.
* **Implementation**: Eliminated arbitrary startup delays (`kPowerOnCcDetectDelayMs`, `kDriverPostInitDelayMs`, `kStartupDelayMs`, `kVoltageRailSettleDelayMs`). The system uses FreeRTOS task notification bits (`RotoEvent::NewPdo`, `RotoEvent::Ready`, `RotoEvent::Fault`, `RotoEvent::Shutdown`) and `SafetyEvent` bits synchronized between Core 0 and Core 1. `TwoWire` uses `i2c_master_bus_reset()` for `0 ms` bus recovery, and `stop()` uses `StaticEventGroup_t` for `0 ms` teardown. If capabilities are already cached upon boot, initialization proceeds with **0 ms wait time**.

---

## 3. Dual-Core Task Allocation & Real-Time Architecture

The ESP32-S3 dual Xtensa LX7 cores are optimized to decouple safety from telemetry:

```mermaid
flowchart TB
    subgraph Core0["Core 0: Safety & Real-Time Protocol Engine"]
        direction TB
        ISR["PD_INT GPIO ISR (Rising Edge)"] -->|"xTaskNotifyFromISR(IrqFired)"| SafetyTask["rotopd_safety_task (Priority 10)"]
        SafetyTask -->|"Immediate Action"| SafeAction["Parse STATUS (0x01)<br/>If OCP/OVP/OTP/UVP -> setOutput(0)"]
        SafetyTask -->|"350ms AVS / 3s PPS"| KeepAlive["Send AVS / PPS Keep-Alive Refresh"]
    end

    subgraph Core1["Core 1: Application & Telemetry Engine"]
        direction TB
        AppTask["rotopd_app_task (Priority 5)"]
        AppTask --> Measure["Read Voltage (mV), Current (mA), Temp (C)"]
        AppTask --> PowerCalc["Calculate Power: P = V * I (Watts)"]
        AppTask --> Controller["Control State Machine & Target Setpoint"]
    end

    subgraph Sync["Thread Synchronization"]
        Mutex["FreeRTOS Recursive Mutex on I2C Bus"]
        Atomics["Lock-Free State: std::atomic<uint32_t> V, I, P, Fault"]
    end

    SafetyTask -.-> Mutex
    AppTask -.-> Mutex
    SafetyTask -.-> Atomics
    AppTask -.-> Atomics
```

### Core 0 — Safety & Real-Time Protocol Engine (Priority 10)
* **ISR Handler**: Listens on `ROTOPD_INT_IO` (`GPIO_INTR_POSEDGE`). Wakes `rotopd_safety_task` in $< 10\,\mu\text{s}$.
* **Fault Interception**:
  * **OCP (Over-Current)**: Immediately forces MOSFET switch OFF (`setOutput(0)`), updates atomic fault state.
  * **OVP / UVP**: Immediately forces MOSFET switch OFF.
  * **OTP (Over-Temperature)**: Reads on-board NTC. If above trip threshold, forces switch OFF.
  * **READY**: Unblocks Core 1 to signal that voltage is locked and stable.
* **AVS / PPS Keep-Alive Timer**: Executes every `350 ms` (`ROTOPD_AVS_KEEPALIVE_MS`) for EPR AVS contracts (centered inside `tSinkEPRKeepAlive` `250–500 ms`) and every `3'000 ms` for SPR PPS contracts so the power supply never drops the contract.

### Core 1 — Application & Telemetry Engine (Priority 5)
* Periodically reads:
  * Voltage via `CMD_VOLTAGE` (`0x11`): LSB $80\text{mV}$.
  * Current via `CMD_CURRENT` (`0x12`): LSB $24\text{mA}$.
  * Temperature via `CMD_TEMP` (`0x13`): $1^\circ\text{C}$ / LSB.
  * Calculates real-time wattage ($P = V \times I$).
* Manages voltage setpoints and sequencing.

---

## 4. Power-On Sequencing & State Machine

```mermaid
sequenceDiagram
    autonumber
    participant USB as USB-C Cable Plugged In
    participant Roto as RotoPD Board (AP33772S)
    participant ESP as ESP32-S3 (Booting)
    participant MOS as VBUS MOSFET Switch

    USB->>Roto: 5V power arrives
    Note over MOS: MOSFETs physically OFF (gate grounded)
    Roto->>ESP: Buck generates 5V -> ESP32 boots up
    ESP->>ESP: Initialize I2C Master & GPIO ISR (Core 0 & 1)
    
    rect rgb(240, 220, 220)
    Note over ESP,Roto: SAFETY STEP: Prevent default 5V pass-through
    ESP->>Roto: Write CMD_SYSTEM (0x06) = 0x11 (VOUT Force OFF)
    end

    Roto->>Roto: 1st Negotiation with Charger (PDO1 @ 5V)
    Roto->>ESP: PD_INT pulses HIGH (NEWPDO_MSK set)
    ESP->>Roto: Read SRC_SPR_PDO / SRC_EPR_PDO (26 bytes)
    ESP->>ESP: Parse available profiles (Fixed, PPS, AVS up to 30V/5A)
    
    rect rgb(220, 240, 220)
    Note over ESP,Roto: CONTRACT NEGOTIATION (Up to 150W max)
    ESP->>Roto: Write CMD_PD_REQMSG (0x31) -> Target V & I
    end

    Roto->>USB: Negotiates target contract with Charger
    USB->>Roto: Contract Accepted, voltage ramps to target
    Roto->>ESP: PD_INT pulses HIGH (READY_MSK set)
    
    ESP->>Roto: Read CMD_VOLTAGE (0x11) & verify VBUS matches target
    ESP->>Roto: Write CMD_SYSTEM (0x06) = 0x12 (VOUT Force ON)
    Note over MOS: MOSFETs Turn ON -> Target power delivered to load!
    
    loop Runtime Event-Driven Loop
        ESP->>Roto: Core 0: Refresh AVS (350ms) / PPS (3000ms) Keep-Alive
        ESP->>Roto: Core 1: Telemetry & Bounds Check (1000ms) + Reactive NEWPDO
    end
```

---

## 5. File Structure & Component Layout

```
rotopd_ps/
├── CMakeLists.txt                         # Strips WiFi/BT (MINIMAL_BUILD ON)
├── sdkconfig.defaults                     # Committed minimal Kconfig overrides (run `idf.py save-defconfig`)
└── main/
    ├── CMakeLists.txt                     # Sources main.cpp, classes & ap33772s driver
    ├── rotopd_config.h                    # Pinouts, 150W limits, priorities, core IDs
    ├── main.cpp                           # Lean application entry point (app_main)
    ├── EspRadio.h                         # Platform wireless isolation class (SRP)
    ├── EspRadio.cpp                       # ESP32-S3 radio power domain & clock gating
    ├── RotoPDController.h                 # High-level RotoPD board controller class
    ├── RotoPDController.cpp               # FreeRTOS dual-core tasks, safety & telemetry
    ├── PowerNegotiator.h                  # USB-PD 3.1 profile evaluation & negotiation class
    ├── PowerNegotiator.cpp                # Unified Highest Voltage First (up to 24V), 9V lockout
    └── ap33772s/
        ├── AP33772S.h                     # Prebuilt CentyLab header (with struct fixes)
        ├── AP33772S.cpp                   # Prebuilt CentyLab driver (with 5A clamp & safety fixes)
        ├── Wire.h                         # Native TwoWire shim for ESP-IDF
        └── Wire.cpp                       # TwoWire backed by driver/i2c_master.h with FreeRTOS Mutex
```

---

## 6. Implementation Checklist & Verification Gates

1. [x] Analyze RotoPD 150W schematic and determine on-board ICs (AP33772S alone, no INA238).
2. [x] Verify WiFi and Bluetooth are excluded from compilation and memory (Flash binary: 183 KB).
3. [x] Cross-reference Diodes AP33772S EVB User Guide with third-party driver.
4. [x] Identify and correct `INT` pin polarity (Active-HIGH / Rising Edge).
5. [x] Identify and correct the `currentMap(5000)` 16-to-0 truncation bug.
6. [x] Establish power-on sequence to hold VBUS MOSFETs OFF until negotiation settles.
7. [x] Architect dual-core FreeRTOS engine (Core 0 safety, Core 1 telemetry).
8. [x] Implement `Wire.h` / `Wire.cpp` native I2C bridge with recursive mutex.
9. [x] Implement corrected `AP33772S.h` / `AP33772S.cpp` (5A clamp, AVS keep-alive, PDO query, `readMsgResult`).
10. [x] Implement `rotopd_config.h` and clean modular C++ classes enforcing Single Responsibility Principle (SRP):
    * `EspRadio`: Isolated platform hardware utility for ESP32-S3 radio power-down, clock gating, and reset.
    * `RotoPDController`: Board-level manager, dual-core tasks, safety state machine, telemetry.
    * `PowerNegotiator`: USB-PD 3.1 negotiation engine, 24V target, 9V min lockout, fallback selection.
11. [x] Refactor `main.cpp` into a lean application entry point instantiating `EspRadio` and `RotoPDController`.
12. [x] Compile cleanly using `idf.py build` with zero compiler warnings or errors.
13. [x] Implement Phase 2 negotiation logic:
    * Primary Target: 24.0V via USB-PD 3.1 EPR AVS (15V-28V range).
    * Secondary Target: Fixed 24.0V PDO or PPS 24.0V if advertised.
    * Safety Lockout: 9.0V absolute minimum (`VSELMIN = 0x2D` + software VBUS ADC verification).
    * Fallback Strategy: Highest available voltage $\ge 9\text{V}$ (20V, 15V, 12V, 9V) capped at 150W / 5.0A.
    * Safety Guarantee: VOUT MOSFET power switch remains forced OFF if negotiated voltage < 9V.
14. [x] Explicitly disable Wi-Fi and Bluetooth hardware at runtime:
    * Build Level: Stripped from compilation via `MINIMAL_BUILD ON` (no `esp_wifi` or `bt` libraries linked).
    * Silicon Power Domain: Forced power-down and isolated via `RTC_CNTL_WIFI_FORCE_PD` and `RTC_CNTL_WIFI_FORCE_ISO`.
    * Clock Gating: Baseband & MAC clocks shut down via `CLEAR_PERI_REG_MASK(SYSTEM_WIFI_CLK_EN_REG, ...)` (preserving `BIT(5)` `REGI2C` & `BIT(15)` `RNG`).
    * Hardware Reset: Modem blocks held in reset via `SET_PERI_REG_MASK(SYSTEM_WIFI_RST_EN_REG, ...)` before power-domain isolation (`FORCE_ISO` → `FORCE_PD`).
15. [x] Decouple I2C bus initialization from `RotoPDController` to application level:
    * `Wire.begin(...)` is called in `app_main` as a shared system resource.
    * Injected by reference (`TwoWire &`) into `RotoPDController`.
    * Prepares architecture for future display screen (e.g. SSD1306/SH1106 at `0x3C`) sharing the same mutex-protected bus.
16. [x] Enforce comprehensive `const` and `constexpr` correctness:
    * Configuration parameters converted to typed `inline constexpr` in `rotopd_config.h`.
    * Member function `const` qualifiers on `TwoWire::available()`, `TwoWire::isInitialized()`, `AP33772S::getNumPDO()`, `AP33772S::getPDOEntry()`, `AP33772S::displayProfiles()`, `PowerNegotiator::logDetectedProfiles()`, `PowerNegotiator::calculateSafeCurrent()`, and `RotoPDController::getTelemetry()`.
    * `const` qualification on immutable local variables across all tasks and methods.
17. [x] Eliminate magic wait times & conduct comprehensive timing audit:
    * Scoped localized `constexpr` near where they are used (strictly no globals).
    * Replaced all arbitrary timeouts and delays with hardware/protocol-verified constants.
    * Complete timing audit and datasheet rationale documented in Section 8.
18. [x] Modernize codebase to latest C++ standard (C++23 / C++26):
    * Configured `target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)` with GCC 15 `-std=gnu++26`.
    * Replaced all C preprocessor `#define`s with `inline constexpr` typed constants and scoped `enum class`.
    * Implemented `std::to_underlying` (C++23) for type-safe bitmask manipulation.
    * Converted out-parameter `getPDOEntry(int, PDO_Entry &)` to modern `std::optional<PDO_Entry>` return.
    * Replaced C-style arrays with `std::array` and passed buffers via zero-overhead `std::span` (C++20).
    * Used `std::ranges::count_if` and `std::clamp` from `<algorithm>`.
    * Added `[[nodiscard]]` and `noexcept` specifications to all accessors, state queries, and math helpers.
    * Converted raw static buffers in `AP33772S` to instance-owned members with proper dependency injection.
19. [x] Create dedicated AI Agent guidance file (`AGENTS.md`):
    * Provides hardware pinout maps, electrical invariants, and critical safety rules.
    * Documents modern C++23 standards, separation of concerns (SRP), and dual-core FreeRTOS architecture.
    * Details build, flash, and serial monitor runbook commands.
    * Outlines I2C bus sharing and telemetry callback mechanisms for future display integration.
20. [x] Audit negotiation logic to guarantee 24.0V-first policy over 21.0V:
    * Eliminated stale FreeRTOS notification race condition (`prepareForNegotiation`) where the initial 5V boot interrupt caused premature unblocking.
    * Implemented multi-cycle ADC settling and slew verification loop (`waitForContractSettling`, up to 15 attempts × 50ms) with fast reject termination.
    * Tightened voltage tolerance margin to ±1500mV to cleanly discriminate 24.0V [22.5V–25.5V] from 21.0V [19.5V–22.5V].
    * Restricted fallback negotiation strictly to candidate profiles < 24.0V and ≥ 9.0V, sorted in descending priority order.
21. [x] Enforce strict output voltage safety envelope [9.0V – 24.0V]:
    * Synchronously programmed `CMD_VSELMIN = 9000 mV` and forced `CMD_SYSTEM = 0x11` (VOUT OFF) in `RotoPDController::begin()`.
    * Implemented low-level driver guards in `AP33772S::setFixPDO`, `setPPSPDO`, `setAVSPDO`, and `refreshAVS` rejecting any request outside [9.0V, 24.0V].
    * Capped `ROTOPD_MAX_VOLTAGE_MV = 24'000` and set `ROTOPD_MIN_VOLTAGE_MV = 9'000`, `ROTOPD_VBUS_UVP_CUTOFF_MV = 8'300`, and `ROTOPD_VBUS_OVP_CUTOFF_MV = 25'500`.
    * Enforced dual pre-energization threshold checks in `RotoPDController::setOutput(true)` requiring contract `VREQ` in $[9'000\,\text{mV}, 24'000\,\text{mV}]$ and live `VOLTAGE` in $[8'300\,\text{mV}, 25'500\,\text{mV}]$ (Option A: accommodates `9.0 V ± 5%` legal supplies down to `8.55 V` minus cable/shunt drop).
    * Added Core 0 silicon `PD_INT` fault reaction + Core 1 (`1'000 ms` with `esp_task_wdt`) continuous bounds check, `OVPTHR = +1'440 mV`, and `OTPTHR = 85 °C`.

---

## 7. References & Documentation Links

### Hardware Design & Repositories
* **[CentyLab RotoPD (150W Version)](https://github.com/CentyLab/RotoPD)**: Official open-source hardware repository including KiCad schematics (`RotoPD.kicad_sch`), PCB layout, and BOM.
* **[CentyLab RotoPD Pro (240W Version)](https://github.com/CentyLab/RotoPD_Pro)**: 240W variant featuring INA238 power monitor and level-shifted I2C.
* **[CentyLab RotoPD on Hackaday](https://hackaday.io/project/204943-rotopd-pro-usb-c-240w-breakout-i2c)**: Project design notes, revisions, and community demos.

### Software Libraries & Third-Party Drivers
* **[CentyLab AP33772S Arduino Library](https://github.com/CentyLab/AP33772S-CentyLab)**: Official C++ driver for AP33772S sink controller.
* **[CentyLab AP33772S C++ (RP2040)](https://github.com/CentyLab/AP33772S-Cpp)**: C++ implementation for Raspberry Pi RP2040.
* **[CentyLab AP33772S PicoSDK Driver](https://github.com/CentyLab/AP33772S-PicoSDK)**: Native C driver using Raspberry Pi Pico SDK.
* **[ScottGibb AP33772S-rs (Rust Driver)](https://github.com/ScottGibb/AP33772S-rs)**: Independent Rust implementation on Crates.io featuring discrete enum current mapping.
* **[hansendc CircuitPython Driver for AP33772S](https://github.com/hansendc/CircuitPython_AP33772s)**: CircuitPython implementation with raw `_pd_reqmsg` register access.
* **[Rob Tillaart INA238 Library](https://github.com/RobTillaart/INA238)**: Arduino library for the TI INA238 current/power monitor.

### IC Datasheets & Technical Manuals
* **[Diodes Incorporated AP33772S EVB User Guide](https://www.diodes.com/assets/Evaluation-Boards/AP33772S-Sink-Controller-EVB-User-Guide.pdf)**: Official Evaluation Board Guide detailing register map, I2C commands, INT pin timing, and state definitions.
* **[Diodes Incorporated AP33772S Product Datasheet](https://www.diodes.com/assets/Datasheets/AP33772S.pdf)**: Electrical specifications, absolute maximum ratings, and pin descriptions.
* **[Texas Instruments TPS62933 Synchronous Buck Converter Datasheet](https://www.ti.com/lit/ds/symlink/tps62933.pdf)**: Specifications for the on-board 30V 3A regulator powering the MCU via the `+5V` rail.
* **[Alpha & Omega Semiconductor AON7262E MOSFET Datasheet](http://www.aosmd.com/res/data_sheets/AON7262E.pdf)**: Specifications for the 60V 34A back-to-back load switch MOSFETs.
* **[USB Power Delivery Specification Revision 3.1, Version 1.6](https://www.usb.org/document-library/usb-power-delivery)**: Official USB-IF standard defining SPR, PPS, EPR, and AVS protocols.

### Key GitHub Issues Investigated
* **[CentyLab/RotoPD #7: Boot issue w/ Sparkfun esp32c3, Anker c300 DC 140W port](https://github.com/CentyLab/RotoPD/issues/7)**: Analysis of 3.3V I2C back-powering preventing USB-C attach detection.
* **[CentyLab/AP33772S-CentyLab #1: Back powered through resistors](https://github.com/CentyLab/AP33772S-CentyLab/issues/1)**: Workarounds for MCU back-feeding through level shifters when externally powered.
* **[CentyLab/AP33772S-CentyLab #2: Always on external power through V5V?](https://github.com/CentyLab/AP33772S-CentyLab/issues/2)**: Discussion on powering external microcontrollers from the on-board buck converter.
* **[CentyLab/AP33772S-Cpp #1: readVREQ and readIREQ reporting incorrect values](https://github.com/CentyLab/AP33772S-Cpp/issues/1)**: Clarification on 2-byte read length requirement for VREQ and IREQ registers.
* **[CentyLab/RotoPD_Pro #2: Dual-Role powerbanks timeout](https://github.com/CentyLab/RotoPD_Pro/issues/2)**: Analysis of 6-second port timeouts on dual-role USB-PD powerbanks.

---

## 8. Hardware Timing & Wait Time Audit

All magic numbers and arbitrary wait times across the codebase have been eliminated in favor of locally scoped, class- or function-level `constexpr` constants. Below is the technical and specification-backed audit for each constant:

| Constant | Value | Scope / Location | Datasheet / Protocol Specification & Technical Rationale |
| :--- | :--- | :--- | :--- |
| `ROTOPD_AVS_KEEPALIVE_MS` | 350 ms | `rotopd_config.h` | **USB-PD 3.1 `tSinkEPRKeepAlive` (`250–500 ms`)**: Centered keep-alive cadence for EPR AVS contracts with `150 ms` margin before the sink window edge and `400+ ms` before `tSourceEPRKeepAlive` Hard Reset. |
| `kPpsKeepaliveMs` | 3'000 ms | `RotoPDController::safetyTaskLoop` | **USB-PD 3.0/3.1 `tPPSRequest` (max `10 s`)**: Refreshes active SPR PPS contracts well within the `10 s` watchdog while avoiding unnecessary bus traffic. |
| `kSprContractTimeoutMs` / `kEprContractTimeoutMs` | 1'000 ms / 1'250 ms | `PowerNegotiator` | **USB-PD 3.1 `tPSTransition` (`450–550 ms` SPR, `830–1'020 ms` EPR)**: Event-driven settling deadlines (`0 ms` added on `READY_MSK` completion); fast-fails on `CMD_PD_MSGRLT >= 2` or `RotoEvent::Fault`. |
| `kVreqToleranceMv` / `isIreqInBin()` | ±200 mV / `CURRENT_SEL` bin span | `PowerNegotiator` / `AP33772S` | **Digital Contract Verification**: Tight digital verification on `CMD_VREQ` (`50 mV` LSB) and exact 4-bit `CURRENT_SEL` bin-span check on `CMD_IREQ` (`10 mA` LSB), paired with live ADC `CMD_VOLTAGE` tolerance `±(5% + 240 mV)`. |
| `kI2cClockStretchTimeoutUs` | 20'000 µs (20 ms) | `TwoWire::getDeviceHandle` | **I2C Clock Stretching & AP33772S 8051 MCU**: Accommodates up to `10–15 ms` SCL stretching during Type-C PD packet handling (well within ESP32-S3's `53.68 s` hardware timeout ceiling). |
| `kI2cTransactionTimeoutMs` | 100 ms | `TwoWire` | **FreeRTOS I2C Master Transaction**: Transaction timeout with `0 ms` `i2c_master_bus_reset()` recovery and immediate retry on `ESP_ERR_TIMEOUT` / `ESP_ERR_INVALID_STATE`. |
| `kNtcWriteDelayUs` | 5'000 µs (5 ms) | `AP33772S::setNTC` | **AP33772S Temperature Configuration Timing**: Datasheet-mandated `5 ms` programming cycle via `esp_rom_delay_us` (immune to `CONFIG_FREERTOS_HZ=100` tick truncation), skipped when readback already matches. |

