# CentyLab RotoPD (150W USB-C PD 3.1) ESP32-S3 Controller

Safety-critical C++23 firmware for controlling the **CentyLab RotoPD 150W USB-C PD 3.1 Sink breakout board** using an **ESP32-S3** microcontroller over **I2C** (`0x52`, `GPIO10` SDA / `GPIO11` SCL @ `100 kHz`) and an active-HIGH hardware interrupt (`PD_INT_3V` on `GPIO12`).

---

## Strict Output Voltage Safety Envelope: [9.0V – 24.0V]

The firmware enforces a multi-layer defense-in-depth architecture to ensure the switched load output (`VOUT` screw terminal `J3`) only operates on contracts within **[9.0V – 24.0V]**:

1. **Synchronous Hardware Boot Lockout**:
   - Immediately upon first I2C ACK (ahead of startup logs), `CMD_SYSTEM (0x06) = 0x11` (Force VOUT OFF) and `CMD_VSELMIN (0x16) = 9000 mV (0x2D)` are programmed and verified via readback before launching FreeRTOS tasks.
   - Silicon protections are calibrated on boot: `OVPTHR = +1440 mV` (`25.44 V` at `24.0 V`), `OTPTHR = 85 °C`, `PDCONFIG = EPR_MODE_EN | PPS_AVS_EN`, `CONFIG = OvpEn | OcpEn | OtpEn | UvpEn`, and `MASK = 0x7F`.
2. **Driver-Level Parameter Guards (`AP33772S`)**:
   - `setFixPDO()`, `setPPSPDO()`, `setAVSPDO()`, `refreshAVS()`, and `refreshPPS()` unconditionally reject any voltage command outside `[9'000 mV, 24'000 mV]` before any I2C transaction occurs, and all register mutators return `[[nodiscard]] bool`.
3. **Highest-Voltage-First Negotiation & Clamped Fallback (`PowerNegotiator`)**:
   - Evaluates all 13 SPR/EPR PDOs in a fixed stack array (zero heap allocation) up to `min(target_voltage_mv, max_voltage_mv, 24'000 mV)` and down to `9'000 mV`.
   - Verifies digital `CMD_VREQ` to `±200 mV` and live ADC `CMD_VOLTAGE` to `±(5% + 240 mV)` with `1'250 ms` EPR / `1'000 ms` SPR deadlines.
4. **Pre-Energization Dual-Threshold Gate (`setOutput(true)`)**:
   - Checks `VREQ` in `[9'000 mV, 24'000 mV]` before enabling `U4/U6` (`AON7262E`) and verifies live `VBUS` enters `[8'300 mV, 25'500 mV]` (allowing compliant `9.0 V ± 5%` supplies down to `8.55 V` minus cable/shunt drop).
5. **Event-Driven Dual-Core Safety Architecture**:
   - **Core 0 (`rotopd_safety`, Priority 10)**: Wakes in `<10 µs` on `PD_INT` rising edge (`GPIO12`), clears `CMD_STATUS`, isolates `VOUT` immediately on OCP/OVP/OTP/UVP, forwards `NEWPDO` reactively to Core 1 (so Wave 2 EPR `24.0 V` capabilities and multi-port reallocations upgrade/adapt seamlessly without isolating `VOUT` unless capabilities drop `< 9.0 V`), and sends `350 ms` AVS / `3'000 ms` PPS keep-alive refreshes.
   - **Core 1 (`rotopd_app`, Priority 5)**: Runs negotiation, reactive `NEWPDO` handling, and `1'000 ms` telemetry sampling with `esp_task_wdt` supervision and `[8'300 mV, 25'500 mV]` runtime bounds checking.

---

## Host UART Telemetry & Power Control (Raspberry Pi 4)

Dedicated `UART1` (`19200 8N1`, `GPIO44` TX → Pi4 Pin 21 / `GPIO35` RX ← Pi4 Pin 24) request–response protocol for telemetry polling (`TEL_REQ`), safe power-off countdown (`PWR_OFF` / `PWR_ABORT`), hard power-cycling (`PWR_CYCLE`), and shutdown progress (`PWR_STATUS`). See [`docs/UART_PROTOCOL.md`](docs/UART_PROTOCOL.md) for the full specification and verified CRC-8-CCITT frames.

---

## Configuration Management (`sdkconfig.defaults`)

Do **not** commit `sdkconfig` or `sdkconfig.old` (both are gitignored). Instead, commit [`sdkconfig.defaults`](sdkconfig.defaults) with non-default overrides only. After changing Kconfig settings, run:

```bash
source /root/.espressif/tools/activate_idf_v6.1.sh
idf.py save-defconfig
```
