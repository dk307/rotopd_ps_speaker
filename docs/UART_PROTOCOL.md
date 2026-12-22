# UART Telemetry & Power Control Protocol Specification

**Nodes:** ESP32-S3 (`ROTOPD_CTL`, power controller & telemetry source) ↔ Raspberry Pi 4 (host, powered by ESP32-S3's controlled 24V switch)

---

## 1. Physical & UART Layer

* **Parameters:** `19200` baud, `8N1`, no hardware/software flow control.
* **Cable:** ~20 cm unshielded, dedicated signal `GND` paired with `TX`/`RX`.
* **ESP32-S3:** Dedicated `UART1` (`UART_NUM_1`).
  * `TX`: `GPIO44` (`ROTOPD_UART_TX_PIN`, default `U0RXD` input on boot) → Pi RX.
  * `RX`: `GPIO35` (`ROTOPD_UART_RX_PIN`, avoid if Octal Flash/PSRAM `CONFIG_SPIRAM_MODE_OCTAL` / `CONFIG_ESPTOOLPY_OCT_FLASH` is enabled — enforced by compile-time `static_assert`) ← Pi TX.
  * **Never use `UART0`:** ESP-IDF log output interleaves mid-frame and breaks framing/CRC.
* **Raspberry Pi 4:** Hardware PL011 UART (e.g. `dtoverlay=uart4` → TXD4 `GPIO8` / Pin 24, RXD4 `GPIO9` / Pin 21; or `/dev/ttyAMA0` with `dtoverlay=disable-bt`).
  * **Avoid mini-UART (`/dev/ttyS0`):** Pi VPU clock scaling causes baud drift and silent framing/CRC errors.
  * Disable SPI0 (`dtparam=spi=on`) when using `uart4`, as SPI0 shares Pins 21 & 24.
* **Grounding:** Do not share the high-current 24V power return as the UART signal ground. Load spikes induce ground bounce and bit corruption.

---

## 2. Framing & Checksum

* **Format:** `$<PAYLOAD>*<CRC8>\n` (ASCII, LF `\n` terminated; `\r\n` also tolerated on RX; max line length `128` bytes).
* **CRC-8 Algorithm:** CRC-8-CCITT / SMBus (`poly=0x07`, `init=0x00`, `refin=false`, `refout=false`, `xorout=0x00`), computed over all ASCII bytes strictly between `$` and `*`, encoded as 2 uppercase hex chars (`00`–`FF`).
* **Parser Rules:**
  * Discard any bytes before `$` and any line missing `*<2-HEX>\n` (filters boot noise and stray logs).
  * Validate CRC before parsing command/arguments.
  * On invalid CRC for a syntactically valid `$...*XX\n` frame, ESP32-S3 responds with `$ERR,BAD_CRC*7C\n`.

---

## 3. Message Set (Request–Response Only)

**No unsolicited streaming.** Push streaming saturates the Pi UART RX buffer during boot and collides with shutdown ACKs.

All numeric values are integers to avoid MCU float formatting overhead:

* `ms`: uptime milliseconds (`uint32`)
* `vbus_mV`: bus voltage in millivolts (`int32`, e.g. `24.16 V` → `24160`)
* `load_mA`: load current in milliamps (`int32`, e.g. `0.07 A` → `70`)
* `pwr_mW`: power in milliwatts (`int32`, e.g. `1.74 W` → `1740`)
* `temp_C`: temperature in whole °C (`int16`, e.g. `28 C` → `28`)
* `delay_s`: power-off countdown in seconds (`uint32`, bounds `10`–`300`)
* `off_s`: hold-off duration in seconds for `PWR_CYCLE` (`uint32`, bounds `1`–`300`; recommended `5`–`10` s so bulk caps bleed down)
* `state`: shutdown state token (`IDLE`, `ARMED`, `HOLDING_OFF`, or `EXECUTED`)
* `remaining_ms`: milliseconds remaining until the 24V cut (`uint32`; `0` when `IDLE`, `HOLDING_OFF`, or `EXECUTED`)

| Direction | Command | Verified Example Frame | Description |
| :--- | :--- | :--- | :--- |
| **Pi → ESP** | `$TEL_REQ*<CRC>\n` | `$TEL_REQ*30\n` | Poll latest telemetry snapshot. |
| **ESP → Pi** | `$TEL,<ms>,<vbus_mV>,<load_mA>,<pwr_mW>,<temp_C>*<CRC>\n` | `$TEL,330467,24160,70,1740,28*AB\n` | Telemetry response. |
| **Pi → ESP** | `$PWR_OFF,<delay_s>,CONFIRM*<CRC>\n` | `$PWR_OFF,30,CONFIRM*35\n` | Arm power-cut countdown (`10`–`300` s). |
| **ESP → Pi** | `$ACK,PWR_OFF,<delay_s>*<CRC>\n` | `$ACK,PWR_OFF,30*E7\n` | Confirms countdown armed. |
| **Pi → ESP** | `$PWR_CYCLE,<delay_s>,<off_s>,CONFIRM*<CRC>\n` | `$PWR_CYCLE,30,5,CONFIRM*27\n` | Arm hard power-cycle: cut after `delay_s` (`10`–`300` s), hold off for `off_s` (`1`–`300` s), then restore power and restart `UART1`. |
| **ESP → Pi** | `$ACK,PWR_CYCLE,<delay_s>,<off_s>*<CRC>\n` | `$ACK,PWR_CYCLE,30,5*55\n` | Confirms hard power-cycle armed. |
| **Pi → ESP** | `$PWR_ABORT*<CRC>\n` | `$PWR_ABORT*0B\n` | Cancel active `PWR_OFF` or `PWR_CYCLE` countdown (idempotent). |
| **ESP → Pi** | `$ACK,PWR_ABORT*<CRC>\n` | `$ACK,PWR_ABORT*67\n` | Confirms countdown canceled. |
| **Pi → ESP** | `$PWR_STATUS*<CRC>\n` | `$PWR_STATUS*96\n` | Query current shutdown progress/state. |
| **ESP → Pi** | `$PWR_STATUS,<state>,<remaining_ms>*<CRC>\n` | `$PWR_STATUS,IDLE,0*0B\n`<br>`$PWR_STATUS,ARMED,24500*8B\n`<br>`$PWR_STATUS,HOLDING_OFF,0*8B\n`<br>`$PWR_STATUS,EXECUTED,0*28\n` | Current power-off/cycle state and remaining countdown in ms. |
| **ESP → Pi** | `$ERR,<CODE>*<CRC>\n` | `$ERR,BAD_CRC*7C\n` | Error codes: `BAD_CRC`, `BAD_CMD`, `BAD_ARG`, `BUSY`. |

### `PWR_STATUS` Details

* **Purpose:** Allows the Pi host to check whether a shutdown countdown is armed, verify how many milliseconds remain before the 24V cut, or confirm `PWR_ABORT` returned the controller to `IDLE`.
* **State Values:**
  * `IDLE`: No shutdown countdown is armed (`remaining_ms` = `0`).
  * `ARMED`: Countdown is active; `remaining_ms` counts down monotonically toward `0` (clamped at `0` once expired while draining already-queued events).
  * `HOLDING_OFF`: `PWR_CYCLE` has cut VOUT and is holding power OFF for `off_s` (`remaining_ms` = `0`; `UART1` is de-initialized during this phase).
  * `EXECUTED`: Power-off isolation sequence completed and VOUT was latched OFF (`remaining_ms` = `0`). Note: on the ESP32-S3, `UART1` is de-initialized immediately before opening the 24V switch, so `EXECUTED` is typically only observed via internal state/tests or if the host queries before teardown.
* **Errors:** `PWR_STATUS` takes no arguments; malformed variants (e.g. `PWR_STATUS,1`) return `$ERR,BAD_CMD*<CRC>\n`.

---

## 4. Timing & Retry Rules

* **Wire time:** At `19200` baud (~1.92 bytes/ms), a 40-byte frame takes ~21 ms.
* **Pi Client Timeout:** Wait `500 ms` for a response; retry up to `3` times on timeout or `BAD_CRC`.
* **Poll Interval:** Recommended `≥ 1 s`.

---

## 5. Safe Power-Off & Hard Power-Cycle Sequence

1. Pi sends `$PWR_OFF,<delay_s>,CONFIRM*<CRC>\n` or `$PWR_CYCLE,<delay_s>,<off_s>,CONFIRM*<CRC>\n` (recommended `delay_s = 30`, `off_s = 5–10`; out-of-range args return `BAD_ARG`).
2. ESP32-S3 validates CRC, `CONFIRM` token, and bounds (`10 <= delay_s <= 300`, `1 <= off_s <= 300`), replies `$ACK,PWR_OFF,<delay_s>*<CRC>\n` or `$ACK,PWR_CYCLE,<delay_s>,<off_s>*<CRC>\n`, and sets `_power_off_deadline_tick`. (If already armed, replies `$ERR,BUSY*<CRC>\n` unless `PWR_ABORT` is sent first.)
3. Pi waits for the matching ACK before executing `sudo shutdown -h now`.
4. While shutting down, the Pi may optionally poll `$PWR_STATUS*96\n` to observe `$PWR_STATUS,ARMED,<remaining_ms>*<CRC>\n` or send `$PWR_ABORT*0B\n` to cancel.
5. When the countdown expires, the ESP32-S3 drains a finite snapshot of already-queued UART events (so any queued `PWR_ABORT` is honored without continuous traffic starving the deadline), then executes in strict order:
   1. Wait for TX flush (`uart_wait_tx_done`), delete `UART1` (`uart_driver_delete`), and configure `GPIO44` (TX) and `GPIO35` (RX) as **high-Z inputs** (no pulls) to prevent back-powering the Pi 4 through GPIO protection diodes.
   2. Open and latch OFF the 24V power switch (`RotoPDController::latchPowerOff()`), preventing `NEWPDO` or retries from re-energizing VOUT.
6. **For `PWR_CYCLE` only:**
   1. Hold VOUT OFF for `off_s` seconds (event-driven wait; wakes immediately on `stop()`, leaving VOUT OFF).
   2. Call `RotoPDController::restorePower()` (clears the host latch and runs the full `[9V, 24V]` `VREQ` + live `VBUS` dual gate; refuses to restore if a hardware fault is latched).
   3. Re-initialize `UART1` (`GPIO44` TX / `GPIO35` RX) and return state to `IDLE` so the freshly booted Pi can communicate immediately.

---

## 6. Reference CRC-8-CCITT Implementation

```python
def crc8_ccitt(data: bytes) -> int:
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (((crc << 1) ^ 0x07) & 0xFF) if (crc & 0x80) else ((crc << 1) & 0xFF)
    return crc
```

```c
uint8_t crc8_ccitt(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}
```
