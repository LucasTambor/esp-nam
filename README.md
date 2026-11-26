# esp-nam (ESP32-P4)

Real-time Neural Amp Modeler (`NAM Core`) firmware for the **ESP32-P4X-Function-EV-Board** (ESP32-P4 rev v3.2, 400 MHz) paired with the **M5Stack Module Audio** (`SKU: M144`, `ES8388` codec + `STM32G030F6P6` jack controller).

Audio runs full-duplex at **48 kHz** in **64-frame blocks** (`1.333 ms` period, `2.67 ms` I2S DMA latency per direction at 2 descriptors).

## Hardware Setup

### 1. M5Stack Module Audio (`M144`) Switch

Set the internal slide switch **`S1`** on the M5Stack Module Audio to **Config B** (CoreS3 position):

- `M-Bus Pin 22` -> `ES8388 MCLK`
- `M-Bus Pin 24` -> `ES8388 SCLK`

### 2. Jumper Connections (`ESP32-P4X J1` <-> `M144 M-Bus`)

Use 9 female-to-male (or female-to-female depending on header side) DuPont jumper wires between the **J1** 2x20 header on the `ESP32-P4X-Function-EV-Board` and the **M-Bus** 2x15 header on the `M5Stack Module Audio` (odd pins = left column `1..29`, even pins = right column `2..30`):

| Signal | ESP32-P4X `J1` Pin | ESP32-P4 GPIO / Rail | `M144` M-Bus Pin | `M144` M-Bus Position | Notes |
| --- | --- | --- | --- | --- | --- |
| **3.3 V Power** | Pin 1 | `3V3` | Pin 12 | Right row 6 (`3V3`) | Powers `ES8388` and `STM32G030`. Leave M-Bus Pin 28 (`5V`) disconnected. |
| **Ground** | Pin 6 | `GND` | Pin 1 | Left row 1 (`GND`) | M-Bus Pins 3 and 5 are also `GND`. |
| **I2C SDA** | Pin 3 | `GPIO7` (`BSP_I2C_SDA`) | Pin 17 | Left row 9 (`SDA`) | Shared `I2C_NUM_1` (`0x10` ES8388, `0x33` STM32). |
| **I2C SCL** | Pin 5 | `GPIO8` (`BSP_I2C_SCL`) | Pin 18 | Right row 9 (`SCL`) | Onboard pull-ups present on both boards. |
| **I2S MCLK** | Pin 7 | `GPIO23` | Pin 22 | Right row 11 | `12.288 MHz` (`256 * Fs`), requires Switch `S1` = Config B. |
| **I2S BCK** | Pin 11 | `GPIO21` | Pin 24 | Right row 12 | `1.536 MHz` bit clock, requires Switch `S1` = Config B. |
| **I2S WS (LRCK)** | Pin 12 | `GPIO22` | Pin 21 | Left row 11 | `48 kHz` word select. |
| **I2S DOUT** | Pin 26 | `GPIO32` | Pin 23 | Left row 12 (`I2S_OUT`) | ESP32-P4 TX -> `ES8388 DSDIN` (DAC playback). |
| **I2S DIN** | Pin 29 | `GPIO33` | Pin 26 | Right row 13 (`I2S_IN`) | `ES8388 ASDOUT` -> ESP32-P4 RX (ADC capture). |

> Note: `J1` Pin 31 (`GPIO26` PWM) and `J1` Pin 38 (`GPIO27` RST_LCD) remain free for the 7-inch `1024x600` MIPI-DSI LCD adapter board (`J6`).

### 3. Audio & USB Connections

1. Connect guitar / mono instrument source (3.5 mm TRS) to the **TRS input jack** on `M144`.
2. Connect stereo headphones (3.5 mm stereo TRS plug) to the **TRRS headphone/headset jack** on `M144`. Firmware configures `STM32G030` register `0x10 = 1` (National/OMTP ring ground) so a 3-pole stereo TRS plug grounds cleanly.
3. Connect the host computer via USB Type-C to the **USB Serial/JTAG** port on the `ESP32-P4X-Function-EV-Board` (`/dev/ttyACM0`) and toggle the board **Power Switch** to `ON`.

## Build, Flash, and Monitor

From `/home/tambor/projects/esp-nam` with ESP-IDF (`>= 5.5.3` / `6.x`) exported in the shell:

```bash
cd /home/tambor/projects/esp-nam
idf.py fullclean
idf.py set-target esp32p4
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Exit `idf.py monitor` with `Ctrl+]`.

## Serial Console (`nam>`)

Firmware boots in live **bypass** (`bypass 1`) over USB Serial/JTAG (`nam> ` prompt):

- `bypass` / `bypass <0|1>`: Query or set CPU digital I2S passthrough (`1` = raw ADC-to-DAC copy over `I2S_NUM_0`; `0` = active input-gain + noise-gate path).
- `hw_bypass` / `hw_bypass <0|1>`: Query or set `ES8388` internal analog mixer loopback (`1` = routes post-PGA analog input directly to headphone mixer via `DACCONTROL16=0x1B`, `DACCONTROL17/20=0x50`, muting I2S DAC; `0` = restores normal I2S DAC output `DACCONTROL16=0x00`, `DACCONTROL17/20=0x90`).
- `gain` / `gain <dB>`: Query or set input gain (`-20.0` to `20.0` dB).
- `gate` / `gate <dB> [release_ms]` / `gate on` / `gate off`: Query or configure the input noise gate (`-80.0` to `-20.0` dB threshold, `6` dB close hysteresis, `30` ms hold, `20` to `500` ms release).
- `stats`: Print CPU frequency (`400000000` Hz), processed block count, missed deadlines, I2S I/O errors, latency, per-core CPU load, and current gain/gate/bypass state.
