# NIDAR Quad-X Flight Controller (C-DAC ARIES v3)

Custom bare-metal C flight controller firmware for the **C-DAC VEGA ARIES v3.0** (`THEJAS32` / `VEGA ET1031`, `RV32IM` @ 100 MHz) with **MAVLink v1** support for **Mission Planner**, **Altitude Hold**, **GPS Waypoint Navigation**, and a native **macOS Apple Silicon** build + flash workflow.

---

## Hardware Stack

| Component | Part | Notes |
|---|---|---|
| Flight Controller | C-DAC ARIES v3 (`THEJAS32`) | 256 KB IRAM (249 KB binary limit), no FPU (`-march=rv32im_zicsr`) |
| Frame | Quad-X | M1=FR CCW (`PWM0`), M2=RR CW (`PWM1`), M3=RL CCW (`PWM2`), M4=FL CW (`PWM3`) |
| PDB | RD PDB 150A Advanced | BEC1 `5V/3A` powers ARIES v3 (do not feed raw 4S voltage) |
| Battery | Bonka 14.8V 4200mAh 35C 4S | Max 16.8V full charge |
| Motors | RD3110 900KV (×4) | Peak ~55.8A — see ESC safety cap note below |
| ESCs | RD S-Series ESC 25A (×4) | 50 Hz PWM (`1100–1900 µs`), no BEC; soft-capped at `1450 µs` in `config.h` |
| RC Receiver | REC BT-101 (Recnaile) | 867.5 MHz LoRa, 8-ch, **SBUS `100000 8E2`** on `UART1 RX` (use external inverter if idle LOW; FlySky iBUS selectable via `RC_PROTOCOL` in `config.h`) |
| IMU | MPU-6050 (GY-521) | Auto-probed on `I2C1` / `I2C0` (`0x68` / `0x69`) |
| Barometer | BMP280 / BME280 | Auto-probed on `I2C1` / `I2C0` (`0x76` / `0x77`) for `ALT_HOLD` |
| GNSS + Compass | BotNavigator GNSS V1 | u-blox M10 (`115200` baud on `UART2`) + onboard `LIS3MDLTR` compass (I2C) |
| Telemetry | Tarang Tele 86520 | 865–867 MHz FHSS, 100 mW, half-duplex, **`57600` baud** on `UART0` |

---

## Project Structure

```text
.
├── aries_upload.py          # Native macOS XMODEM-CRC uploader (Flash & RAM modes)
└── nidar_fc/
    ├── Makefile             # Builds Flash (0x202000) & RAM (0x200000) binaries
    ├── linker/              # crt0.S, link1.lds (Flash), link.lds (RAM)
    └── src/
        ├── config.h         # Central config (pins, baud, ESC cap, PID gains)
        ├── platform.h       # THEJAS32 register map
        ├── main.c           # 250 Hz control loop + MAVLink scheduler
        ├── drivers/         # time, gpio, uart, i2c, pwm
        ├── sensors/         # mpu6050, bmp280, gps, sbus, ibus
        ├── fc/              # attitude, pid, althold, nav, mixer
        └── mavlink/         # Lightweight MAVLink v1 engine for Mission Planner
```

---

## Build & Flash (macOS Apple Silicon)

C-DAC's official Arduino package only ships Linux/Windows `x86_64` binaries. To build natively on macOS ARM64:

1. Download **`xpack-riscv-none-elf-gcc` (15.2.0-1 `darwin-arm64`)** from the xPack GitHub releases and extract it into `.tools/` so the compiler is at:
   `.tools/xpack-riscv-none-elf-gcc-15.2.0-1/bin/riscv-none-elf-gcc`
2. Compile (~31 KB binary):
   ```bash
   cd nidar_fc
   make
   ```
3. Upload (then tap the **`RESET`** button on the ARIES v3 board when prompted):
   ```bash
   make upload
   ```
4. Connect **Mission Planner** to the **Tarang Tele 86520 ground module** USB COM port at **`57600` baud** (set `MAVLINK_BAUD 115200UL` in `nidar_fc/src/config.h` for direct USB-C connection; unplug the air module's `TX`/`RX` while flashing).

---

## Safety Notes

- **RF coexistence:** `REC BT-101` (`867.5 MHz` LoRa) and `Tarang Tele 86520` (`865–867 MHz`) share adjacent bands. Keep their antennas separated and range-test both radios active together before flying.
- **SBUS inversion:** Standard SBUS is inverted logic (idle LOW). Since `THEJAS32` UARTs have no software RX inverter, add an external hardware inverter (e.g., NPN transistor + 2 resistors or 74HC14 gate) between the receiver `SBUS` pin and `UART1 RX` if the pin idles LOW.
- **Always remove propellers** during bench testing, IMU sign checks, RC failsafe checks, and motor direction checks.
- **ESC current rating:** `RD3110 900KV` can draw more than `RD S-Series 25A` at full throttle. Keep `ESC_SOFT_CAP_US` at `1450` in `nidar_fc/src/config.h` until you verify current draw and ESC temperatures.
- **Tune PIDs on the final frame:** Default `RP_KP/I/D`, `YAW_KP/I`, `ALT_KP/I/D`, and `ESC_HOVER_EST_US` values are conservative starting points. You can adjust them live via Mission Planner's parameter list and copy the final values into `nidar_fc/src/config.h`.
