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
| RC Receiver | FlySky iBUS | `115200 8N1` on `UART1 RX` (`0.5 s` failsafe disarm) |
| IMU | MPU-6050 (GY-521) | Auto-probed on `I2C1` / `I2C0` (`0x68` / `0x69`) |
| Barometer | BMP280 / BME280 | Auto-probed on `I2C1` / `I2C0` (`0x76` / `0x77`) for `ALT_HOLD` |
| GNSS + Compass | BotNavigator GNSS V1 | u-blox M10 (`115200` baud on `UART2`) + onboard `LIS3MDLTR` compass (I2C) |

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
        ├── sensors/         # mpu6050, bmp280, gps, ibus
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
4. Connect **Mission Planner** to `/dev/cu.usbserial-10` (or telemetry radio COM port) at **`115200` baud** (`57600` for SiK radio — adjust `MAVLINK_BAUD` in `nidar_fc/src/config.h`).

---

## Safety Notes

- **Always remove propellers** during bench testing, IMU sign checks, RC failsafe checks, and motor direction checks.
- **ESC current rating:** `RD3110 900KV` can draw more than `RD S-Series 25A` at full throttle. Keep `ESC_SOFT_CAP_US` at `1450` in `nidar_fc/src/config.h` until you verify current draw and ESC temperatures.
- **Tune PIDs on the final frame:** Default `RP_KP/I/D`, `YAW_KP/I`, `ALT_KP/I/D`, and `ESC_HOVER_EST_US` values are conservative starting points. You can adjust them live via Mission Planner's parameter list and copy the final values into `nidar_fc/src/config.h`.
