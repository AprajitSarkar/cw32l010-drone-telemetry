# CW32L010F8 Drone Telemetry & Bidirectional Control Bridge (ESP32-S3)

Reverse-engineered persistent **50 Hz real-time telemetry** and **bidirectional UART1 control** for a toy brushless quadcopter flight controller based on the **CW32L010F8 / CS32L010F8U6** (ARM Cortex-M0+ @ 24 MHz, 64 KB Flash, 4 KB RAM), bridged to Wi-Fi and USB via an **ESP32-S3**.

## Features

- **Persistent Flash Hook (`0x0000C800`, 2,392 bytes):** Survives power cycles and restarts cleanly without breaking stock flight control, RF link, motors, or standby SWD access.
- **Restart-Safe Auto-Reinit (`ensure_uart1`):** Re-verifies `UART1` APB clocks, `PA07`/`PA08` alternate functions (`AF1`), `460800` baud configuration, and masks the stock `UART1` IRQ (`NVIC` IRQ 27) on every pass.
- **96-Byte Real-Time Telemetry Frame (`460800` baud, 50 Hz):**
  - Gyroscope (`gx`, `gy`, `gz` in °/s) & Accelerometer (`ax`, `ay`, `az` in m/s²)
  - Stock AHRS Euler angles (`roll`, `pitch`, `yaw` in °)
  - Full Barometer (`SPL06` / `WF100DP`): Pressure (`Pa` / `hPa`), Baro Temperature (`0.01 °C`), Raw `Traw`, Chip ID, MCU Altitude (`m`), plus browser relative altitude & climb variometer (`m/s`)
  - 1S LiPo Battery voltage (`V`), `12-bit` ADC raw value, and % estimate
  - Motor PWM channels `M1..M4` (`CW_GTIM1->CCR1..CCR4`)
  - RC sticks (`Throttle`, `Yaw`, `Pitch`, `Roll`) + latched 16-bit RF buttons (`btn_now`, `btn_latch`)
  - Flight flags (`Armed`, `Flying`, `RF`, `IMU`, `Baro`, `LowBat`, `Headless`, `FlipReady`, `Speed`, `AltHold`, `OptFlow`, `Takeoff`, `EStop`, `Calib`) + Power State
- **Bidirectional Control from ESP32-S3 Web UI / API:**
  - **LED Brightness Control (`0x4C` `'L'`):** `AUTO` (stock blink), `OFF` (`0%`), `ON` (`100%`), or smooth `0–100%` hardware PWM dimmer on `PA02` via `ATIM_CH1N` (`PA02_AFx_ATIMCH1N`).
  - **Soft Standby Power Toggle (`0x50` `'P'`):** Disarms/zeroes motors & LEDs while keeping `UART1` alive (`power=off`), or wakes back to active mode (`power=on`, with SWD standby wake fallback).
- **Zero-Install ESP32-S3 Live Web UI (`v17`):**
  - Served directly by the ESP32-S3 over Wi-Fi (`http://<IP>/` and `http://drone.local/`) using a low-latency **port 81 SSE stream** (`EventSource`) + `/api/telemetry` JSON fallback.
- **Complete Recovery & Flashing Tools:** Stock 64 KB backup (`L010F8_flash_dump.bin`), pre-built patched image (`L010F8_patched_uart_tele.bin`), SWD host CLI (`tools/swd_tool.py`), and USB-serial Python GUI (`tools/telemetry_gui.py`).

---

## Hardware Wiring (2 Signal Wires + GND)

| Drone FC (`CW32L010F8`) | Function (Standby / Flight) | ESP32-S3 Pin | Notes |
| :--- | :--- | :--- | :--- |
| `PA08` (QFN20 Pin 18 / `SWCLK`) | `SWCLK` (Standby) / `UART1_TX` (Flight, `AF1`) | `GPIO 18` | Shared clock & FC telemetry TX (`460800` baud) |
| `PA07` (QFN20 Pin 17 / `SWDIO`) | `SWDIO` (Standby) / `UART1_RX` (Flight, `AF1`) | `GPIO 17` | Shared SWD IO & FC command RX (`Serial2` TX, `6 ms`-paced, auto-HiZ on disconnect) |
| `GND` (`VSS`) | Common Ground | `GND` | Required |
| `NRST` | — | **DO NOT CONNECT** | Intentionally left disconnected for safe SWD + boot behavior |

> **Important:** Power the ESP32-S3 via USB separately rather than pulling 3.3 V from the drone's onboard regulator during motor spin-ups.

Reference PCB macro photos, pin-beep continuity guide, and hand-drawn diagrams are stored in [`docs/`](docs/) and [`docs/images/`](docs/images/).

---

## Repository Structure

```text
cw32l010-drone-telemetry/
├── esp32_bridge/
│   ├── swd_dump/                # Main ESP32-S3 SWD + 460800 UART1 + 50Hz SSE Web UI (v17)
│   │   ├── swd_dump.ino
│   │   └── wifi_config.example.h
│   ├── uart_bridge/             # Early UART bridge test sketch
│   ├── uart_probe_sniffer/      # Early serial sniffer sketch
│   ├── i2c_probe/               # Early I2C discovery sketch
│   └── esc_probe/               # Early ESC signal probe sketch
├── firmware/
│   ├── hook/
│   │   ├── uart_tele_hook.c     # CW32L010F8 C telemetry + control hook v3 (linked at 0xC800)
│   │   ├── CW32L010_HOOK.ld     # Linker script (FLASH ORIGIN=0x0000C800, LENGTH=0x3600)
│   │   ├── hook.bin             # Compiled 2392-byte hook binary
│   │   └── hook.elf             # Compiled ELF binary
│   ├── images/
│   │   ├── L010F8_flash_dump.bin        # Stock 64 KB firmware backup
│   │   └── L010F8_patched_uart_tele.bin # Ready-to-flash 64 KB patched firmware
│   ├── sdk/                     # CW32L010 CMSIS + peripheral headers & drivers
│   └── patch_firmware.py        # Compiles hook/uart_tele_hook.c and patches stock binary
├── tools/
│   ├── swd_tool.py              # CLI SWD programmer/dumper via ESP32-S3 USB serial
│   ├── telemetry_gui.py         # Local Python desktop/web telemetry GUI (USB serial mode)
│   └── reverse_engineering/     # Python firmware disassembly/pin/sensor helper scripts
└── docs/
    ├── CW32L010_datasheet.pdf
    ├── CS32L010_datasheet.pdf
    ├── pin_beep_guide.md
    ├── handoff/
    └── images/
```

---

## Quick Start

### 1. Configure & Flash the ESP32-S3 Bridge

1. Copy [`esp32_bridge/swd_dump/wifi_config.example.h`](esp32_bridge/swd_dump/wifi_config.example.h) to `esp32_bridge/swd_dump/wifi_config.h` (`wifi_config.h` is gitignored so your credentials stay private).
2. Edit `WIFI_SSID` and `WIFI_PASS` inside `wifi_config.h`.
3. Open `esp32_bridge/swd_dump/swd_dump.ino` in Arduino IDE (or `arduino-cli` targeting ESP32-S3 with USB CDC on boot enabled) and flash it to your ESP32-S3.
4. Once connected to Wi-Fi, open **`http://drone.local/`** (or the IP printed on the ESP32-S3 USB serial console at `115200` baud).

### 2. Flash the CW32L010F8 Flight Controller (Optional — uses pre-built image)

> Always keep [`firmware/images/L010F8_flash_dump.bin`](firmware/images/L010F8_flash_dump.bin) as your stock backup before flashing!

Put the drone board in standby (battery connected, power button not pressed so SWD pins are active), connect the ESP32-S3 over USB (e.g. `COM6`), and run from the repo root:

```bash
pip install pyserial
python tools/swd_tool.py --port COM6 probe
python tools/swd_tool.py --port COM6 flash firmware/images/L010F8_patched_uart_tele.bin --diff-base firmware/images/L010F8_flash_dump.bin --boot
```

To restore 100% stock factory firmware at any time:

```bash
python tools/swd_tool.py --port COM6 flash firmware/images/L010F8_flash_dump.bin --diff-base firmware/images/L010F8_patched_uart_tele.bin --boot
```

### 3. Rebuild the Firmware Hook from Source (Optional)

Requires `arm-none-eabi-gcc` and `arm-none-eabi-objcopy` on `PATH` (or placed under `firmware/toolchain/`):

```bash
python firmware/patch_firmware.py
```

How [`firmware/patch_firmware.py`](firmware/patch_firmware.py) patches the stock 64 KB image:
- `0xA638`: replaces `BL 0xBF68` (Wi-Fi pin shutoff) with `BL 0x6EF8` (battery float update only).
- `0xA64E`: replaces `BL 0x8898` with `BL 0xC800` (runs original `0x8898` first, then `tele_hook_entry()`).
- `0xC800`: embeds the compiled `hook.bin` (2,392 bytes in blank flash region `0xC800..0xFDFF`).

---

## Telemetry & Control Protocol (`v3`)

### Telemetry Frame (`FC -> ESP32-S3` @ `460800` baud, 8N1, 96 bytes total)

- **Header (`4B`):** `0xAA 0x55 0x54 0x5A` (`type='T'`, `len=90`)
- **Payload (`90B`):** Little-endian packed `DroneUartPktV3_t` (see [`firmware/hook/uart_tele_hook.c`](firmware/hook/uart_tele_hook.c)):
  - `seq` (`u32`), `uptime_us` (`u32`)
  - `gx, gy, gz`, `ax, ay, az`, `roll, pitch, yaw`, `baro_pa`, `alt_m`, `vbat_v` (`f32` each)
  - `adc_raw` (`u16`), `m1..m4` (`u16` x4)
  - `rc_thr, rc_yaw, rc_pit, rc_rol` (`u8` x4)
  - `btn_now` (`u16`), `btn_latch` (`u16`)
  - `flags`, `flags2`, `power_st`, `imu_type`, `aux_mode`, `flow_st` (`u8` x6)
  - `baro_temp_x100` (`i16`), `baro_traw` (`i32`), `baro_chip` (`u8`), `led_mode` (`u8`), `led_pct` (`u8`), `cmd_ack` (`u8`)
- **Footer (`2B`):** Modbus CRC-16 (`0xA001`) over bytes `2..93`.

### Command Frame (`ESP32-S3 -> FC` @ `460800` baud, 4 bytes)

| Command | Bytes | Effect |
| :--- | :--- | :--- |
| LED Auto (Stock Blink) | `AA 55 4C FF` | Returns `PA02` to stock LED blink |
| LED Off / Brightness `0..100%` | `AA 55 4C <0..100>` | Drives `PA02` via `ATIM_CH1N` hardware PWM |
| Soft Standby Off | `AA 55 50 00` | Disarms, zeroes `M1..M4`, turns off LED, keeps `UART1` alive (`power_st = 2`) |
| Wake / Turn On | `AA 55 50 01` | Clears soft standby and resumes normal operation |

### ESP32-S3 HTTP Endpoints

- `GET /` — Live responsive telemetry & control dashboard
- `GET http://<host>:81/` — Server-Sent Events (`text/event-stream`) 50 Hz telemetry push
- `GET /api/telemetry` — Single JSON snapshot fallback
- `GET/POST /api/cmd?led=auto|off|on|<0..100>` — LED mode/brightness control
- `GET/POST /api/cmd?power=on|off` — Soft standby / SWD wake control
