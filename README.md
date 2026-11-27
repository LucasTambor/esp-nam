# esp-nam (ESP32-P4)

Real-time Neural Amp Modeler (`NAM Core`) firmware for the **ESP32-P4X-Function-EV-Board** (ESP32-P4 rev v3.2, 400 MHz) paired with the **M5Stack Module Audio** (`SKU: M144`, `ES8388` codec + `STM32G030F6P6` jack controller) and the **7-inch 1024x600 MIPI-DSI Capacitive Touchscreen** (`EK79007` + `GT911`).

Audio runs full-duplex at **48 kHz** in **64-frame blocks** (`1.333 ms` period, `2.67 ms` I2S DMA latency per direction at 2 descriptors).

## Hardware Setup

### 1. M5Stack Module Audio (`M144`) Switch

Set the internal slide switch **`S1`** on the M5Stack Module Audio to **Config B** (CoreS3 position):

- `M-Bus Pin 22` -> `ES8388 MCLK`
- `M-Bus Pin 24` -> `ES8388 SCLK`

### 2. Audio Jumper Connections (`ESP32-P4X J1` <-> `M144 M-Bus`)

Use 9 DuPont jumper wires between the **J1** 2x20 header on the `ESP32-P4X-Function-EV-Board` and the **M-Bus** 2x15 header on the `M5Stack Module Audio` (odd pins = left column `1..29`, even pins = right column `2..30`):

| Signal | ESP32-P4X `J1` Pin | ESP32-P4 GPIO / Rail | `M144` M-Bus Pin | `M144` M-Bus Position | Notes |
| --- | --- | --- | --- | --- | --- |
| **3.3 V Power** | Pin 1 | `3V3` | Pin 12 | Right row 6 (`3V3`) | Powers `ES8388` and `STM32G030`. Leave M-Bus Pin 28 (`5V`) disconnected. |
| **Ground** | Pin 6 | `GND` | Pin 1 | Left row 1 (`GND`) | Add optional second GND (`J1` Pin 9 -> `M144` Pin 3) alongside `MCLK` to minimize loop area. |
| **I2C SDA** | Pin 3 | `GPIO7` (`BSP_I2C_SDA`) | Pin 17 | Left row 9 (`SDA`) | Shared `I2C_NUM_1` (`50 kHz` external audio + `175 ns` HW glitch filter + 4-try retry). |
| **I2C SCL** | Pin 5 | `GPIO8` (`BSP_I2C_SCL`) | Pin 18 | Right row 9 (`SCL`) | Route `SDA`/`SCL` wires physically separate from `MCLK`. |
| **I2S MCLK** | Pin 7 | `GPIO23` | Pin 22 | Right row 11 | `12.288 MHz` (`256 * Fs`, `5 mA` `GPIO_DRIVE_CAP_0` source-damped), Switch `S1` = Config B. |
| **I2S BCK** | Pin 11 | `GPIO21` | Pin 24 | Right row 12 | `1.536 MHz` bit clock, requires Switch `S1` = Config B. |
| **I2S WS (LRCK)** | Pin 12 | `GPIO22` | Pin 21 | Left row 11 | `48 kHz` word select. |
| **I2S DOUT** | Pin 26 | `GPIO32` | Pin 23 | Left row 12 (`I2S_OUT`) | ESP32-P4 TX -> `ES8388 DSDIN` (DAC playback). |
| **I2S DIN** | Pin 29 | `GPIO33` | Pin 26 | Right row 13 (`I2S_IN`) | `ES8388 ASDOUT` -> ESP32-P4 RX (ADC capture). |

### 3. 7-Inch 1024x600 MIPI-DSI Touchscreen Connections

| ESP32-P4X-Function-EV-Board | LCD Adapter Board | Notes |
| --- | --- | --- |
| **MIPI DSI FPC** | `J3` FPC | Use the **reverse-direction** 15-pin ribbon cable (blue/contact strips on opposite sides). |
| `J1` Pin 38 (`GPIO27`) | `J6` `RST_LCD` | Panel reset (`BSP_LCD_RST`). |
| `J1` Pin 31 (`GPIO26`) | `J6` `PWM` | Backlight LEDC PWM (`BSP_LCD_BACKLIGHT`). |
| External 5 V USB on LCD `J1` *(or `J1` Pin 2 `5V` + Pin 39 `GND`)* | LCD `J1` USB *(or `J6` `5V` + `GND`)* | Dedicated USB power on LCD `J1` is recommended. |

### 4. MicroSD, Audio & USB Connections

1. Copy one or more `.nam` (standard Neural Amp Modeler v0.5–v0.7 JSON, including Tone3000 `SlimmableContainer` A2 files) or `.namb` amp model files — plus optional `.wav` Cabinet Impulse Response (`IR`) files (`16/24/32-bit PCM` or `32-bit IEEE float`, mono or stereo, e.g. `44.1 kHz` / `48 kHz` / `88.2 kHz` / `96 kHz`) — into the **root directory** of a FAT32-formatted **microSD card**, then insert the card into the onboard **MicroSD Card Slot** (back of the `ESP32-P4X-Function-EV-Board`, 4-bit SDMMC Slot 0 on `GPIO39..44` powered via `LDO_VO4`).
2. Connect guitar / mono instrument source (3.5 mm TRS) to the **TRS input jack** on `M144`.
3. Connect stereo headphones (3.5 mm stereo TRS plug) to the **TRRS headphone/headset jack** on `M144`.
4. Connect the host computer via USB Type-C to the **USB Serial/JTAG** port (`/dev/ttyACM0`) and switch board power **ON**.

## Build, Flash, and Monitor

```bash
cd /home/tambor/projects/esp-nam
idf.py fullclean
idf.py set-target esp32p4
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Exit `idf.py monitor` with `Ctrl+]`.

## ESP-NAM Touchscreen HMI (M7 — Complete)

- **Top-Right Settings Gear Modal**: Displays active DSP engine (`NAM-P4 PIE` vs `NAM Core Float`), boot `nam_p4_self_test()` and `cab_ir_self_test()` results, `.p4cache` status, measured float-vs-PIE `RMS Error` (`< 1e-3`), active Cabinet IR (`taps`, sample-rate conversion, `ir_ms`), 3-band EQ status (`ON`/`OFF` + `Bass`/`Mid`/`Treble` dials and dB gains), live `process_ms`, silicon cycles, `CPU0`/`CPU1` load, `NAM Played` / `Missed` / `IO Errors` counters, free internal SRAM / PSRAM, and a **`Reset Stats`** button.
- **Left `IN` & Right `OUT` Peak Meters**: 24-segment vertical LED bar meters (`-60 dBFS` to `0 dBFS`) with live dBFS readout updated at 30 Hz.
- **6 Rotary Arc Knobs** (double-tap any knob cap or label to reset to default, persisted in NVS):
  - **`Input`** (`-20.0` to `+20.0` dB, `0.5 dB` steps, default `0.0` dB): Pre-model input drive.
  - **`Threshold`** (`-80.0` to `-20.0` dB, `0.5 dB` steps, default `-60.0` dB): Input noise gate open threshold (`6 dB` close hysteresis).
  - **`Bass`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0` dB): Post-Cab `100 Hz` Low-Shelf (`-12.0` to `+12.0` dB, `Q = 0.707`).
  - **`Middle`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0` dB): Post-Cab `800 Hz` Peaking (`-12.0` to `+12.0` dB, `Q = 0.707`).
  - **`Treble`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0` dB): Post-Cab `3200 Hz` High-Shelf (`-12.0` to `+12.0` dB, `Q = 0.707`).
  - **`Output`** (`-20.0` to `+20.0` dB, `0.5 dB` steps, default `0.0` dB): Post-EQ output trim added on top of automatic `-18 dBFS` loudness normalization.
- **`Noise Gate` Switch & State Badge**: Enables/disables the pre-NAM envelope noise gate (`OPEN` / `MUTED` / `OFF`) and persists in NVS.
- **`EQ` Switch & State Badge**: Enables/disables the 3-band tone stack (`esp_ae_eq`, `ON` / `OFF`) and persists in NVS.
- **`ACTIVE CHAIN` / `BYPASS` Button**: Toggles between dry `I2S_NUM_0` passthrough (`BYPASS: ON`) and the live Gate + NAM + Cabinet IR + 3-Band EQ + Output Gain chain (`ACTIVE CHAIN`).
- **NAM Model Selector Bar** (top footer row):
  - **Folder Button / Filename Field**: Opens a touch-scrollable modal browser listing `/sdcard/*.nam` and `*.namb` files with `Rescan`.
  - **`<` / `>` / `X` Buttons**: Step prev/next or unload the active model (`nam/model` in NVS).
  - **Right `P4 PIE 8ch` / `A2 3ch LITE` Toggle Button**: Switches `SlimmableContainer` v0.7.0 models between real-time 8-channel `NAM-P4 PIE` mode (`slim 1.0`, default) and 3-channel float mode (`slim 0.0`).
- **Cabinet IR Selector Bar** (bottom footer row):
  - **Folder Button / `Select IR...` Field**: Opens the touch-scrollable modal browser listing `/sdcard/*.wav` Cabinet IR files with `Rescan`.
  - **`<` / `>` / `X` Buttons**: Step prev/next or unload the active `.wav` Cabinet IR (`nam/ir` in NVS).
  - **Right `TAPS` / `IR ON` (`IR MUTED`) Button**: Displays active FIR tap count (`<= 1024` taps = `21.33 ms`) and sample-rate conversion status; tap to A/B toggle Cabinet IR `ON` <-> `MUTED` without unloading (`nam/ir_en` in NVS).
- **`SD` Status Badge** (top-left): Shows mounted card capacity and root file count; tap to re-probe `/sdcard`.

## Serial Console (`nam>`)

- `models`: Mount `/sdcard` and list sorted `.nam` and `.namb` files with `[1..N]` indices and file sizes.
- `model` / `model <file.nam|index|none>`: Query active model metadata (`engine`, `p4cache`, `rms_error`), load a `.nam`/`.namb` model live (auto-calibrating and writing `/sdcard/<file>.p4cache` on first 8-channel A2-Full load), or pass `none` to unload.
- `irs`: Mount `/sdcard` and list sorted `.wav` Cabinet IR files with `[1..N]` indices and file sizes.
- `ir` / `ir <file.wav|index|on|off|none>`: Query active Cabinet IR metadata (`taps`, `wav_sr`, `esp_ae_rate_cvt` resampling, `passband_norm`), load a `.wav` IR from `/sdcard`, toggle `on`/`off`, or pass `none` to unload (`nam/ir` in NVS).
- `slim` / `slim <lite|full|0.0..1.0>`: Query or switch `SlimmableContainer` submodel size (`full` = `1.0` 8ch `NAM-P4 PIE`, `lite` = `0.0` 3ch float), persisted in NVS.
- `gain` / `gain <dB>`: Query or set input gain (`-20.0` to `20.0` dB, persisted in NVS).
- `outgain` / `outgain <dB>`: Query or set user output trim (`-20.0` to `20.0` dB added to loudness normalization, persisted in NVS).
- `gate` / `gate <dB> [release_ms]` / `gate on` / `gate off`: Query or configure the input noise gate (`-80.0` to `-20.0` dB threshold, `6` dB hysteresis, `30` ms hold, `20` to `500` ms release, persisted in NVS).
- `eq` / `eq <bass> <mid> <treble>` / `eq flat` / `eq on` / `eq off`: Query or configure the 3-band EQ (`0.0` to `10.0` dials -> `-12.0` to `+12.0` dB at `100 Hz` / `800 Hz` / `3200 Hz`, `5.0` = `0.0` dB flat, persisted in NVS).
- `bypass` / `bypass <0|1>`: Query or set CPU digital I2S passthrough (`1` = dry copy; `0` = active Gate + NAM + Cab IR + EQ + Gain chain).
- `hw_bypass` / `hw_bypass <0|1>`: Query or set `ES8388` internal post-PGA analog mixer loopback.
- `sd`: Mount microSD card at `/sdcard` and print capacity, free space, and root directory files.
- `stats` / `stats reset`: Print (or reset) cycle counters, `process_ms`, `nam_played`, `missed`, latency, CPU load, `in_peak_db` / `out_peak_db`, gain/gate/bypass state, and active model metadata.
