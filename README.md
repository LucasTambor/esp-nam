# ESP-NAM

Standalone real-time [Neural Amp Modeler](https://www.neuralampmodeler.com/) guitar amplifier, cabinet impulse response (`IR`) convolver, and three-band tone stack running on the **ESP32-P4X-Function-EV-Board** (`ESP32-P4` rev `v3.2`, `400 MHz` dual-core RISC-V, `32 MB` `250 MHz` Hex PSRAM) with the **M5Stack Module Audio** (`SKU: M144`, `ES8388` stereo codec + `STM32G030F6P6` jack controller), **USB Host UAC 1.0 & UAC 2.0 Audio** (`Full-Speed 12 Mbps` & `High-Speed 480 Mbps`, `48 kHz`, `16/24/32-bit` PCM over the onboard `USB 2.0 Type-A` and `USB 2.0 Type-C` `OTG_HS` ports), and the **7-inch `1024x600` MIPI-DSI Capacitive Touchscreen** (`EK79007` + `GT911`).

Audio runs full-duplex at **48 kHz** in **64-frame blocks** (`1.333 ms` period) at **`3.27 ms` end-to-end hardware latency** on `I2S -> I2S`, with dynamic runtime **`I2S` / `USB`** selection per direction (`IN`, `OUT`) and automatic fallback to `USB` when no `ES8388` codec is connected.

- **Zero-dependency RISC-V PIE (`Xesppie`) NAM engine (`components/nam_riscv`).** Both 8-channel `A2-Full` (`12,146` weights, `1.01 ms` / `402k` cycles) and 3-channel `A2-Lite` (`1,871` weights, `0.37 ms` / `149k` cycles, `57 KiB` `L2MEM`) WaveNet models execute via 128-bit RISC-V PIE (`Xesppie`) SIMD assembly in internal `L2MEM` SRAM + `IRAM` across all `SOC_CPU_HAS_PIE` SoCs, with `< 2e-4` (`8ch`) and `6.7e-5` (`3ch`) RMS error vs IEEE `float32` and **zero** external git submodules (`-865.6 KiB` smaller flash image).
- **Dynamic `I2S` and `USB Host UAC 1.0 / UAC 2.0` audio routing.** Connect any class-compliant `48 kHz` `16/24/32-bit` Full-Speed or High-Speed USB guitar interface, multi-channel studio interface, USB-C headset/DAC dongle, companion `esp-audio-link` (`M5Stack CoreS3`), or USB 2.0 hub to the onboard `OTG_HS` USB 2.0 ports. Supports `UAC 2.0` `Clock Source` / `Clock Selector` / `Clock Multiplier` `48 kHz` negotiation and explicit/implicit asynchronous feedback. Route Input and Output independently (`I2S->I2S`, `USB->USB`, `USB->I2S`, `I2S->USB`) live from the touchscreen or `nam>` CLI, or boot standalone with no `M144` codec attached.
- **Direct `.nam` and `.namb` loading from microSD.** Copy standard WaveNet A2 `.nam` JSON captures (v0.5–v0.7, including Tone3000 `SlimmableContainer` files) or binary `.namb` files onto a FAT32 microSD card. Built-in zero-AST streaming JSON and binary loaders calibrate per-layer scales on device and persist `608`-byte `.p4cache` (`8ch`) and `.lite.p4cache` (`3ch`) files so cached loads complete in `~0.30–0.43 s`.
- **Zero-latency `1,024`-tap `.wav` Cabinet IR convolution.** Standalone RIFF/WAVE decoder loads `16/24/32-bit PCM` and `32-bit float` cabinet IRs (`21.3 ms` at `48 kHz`), automatically resamples non-`48 kHz` files (`44.1 / 88.2 / 96 kHz`) via `esp_ae_rate_cvt` with group-delay stripping, and normalizes guitar passband loudness (`120..3200 Hz`) to `0 dB`.
- **Complete studio signal chain.** Pre-amp envelope **Noise Gate** + **Input Gain** -> **NAM-RISCV PIE Amp** -> **Cabinet IR** -> **3-Band `esp_ae_eq` Tone Stack** (`Bass` `100 Hz`, `Middle` `800 Hz`, `Treble` `3.2 kHz`) -> `-18 dBFS` loudness normalization + **Output Trim**, with automatic debounced NVS persistence.
- **`1024x600` `ESP-NAM` Touchscreen HMI & USB Serial/JTAG CLI.** Six blue-halo rotary arc knobs with cap/halo drag and double-tap reset, 24-segment `IN`/`OUT` peak meters, outer `IN`/`OUT` route toggles with live `FPS` / dual-core CPU load and latency pills, circular-scrolling model/IR selector bars with touch-scrollable `/sdcard` browsers, instant `PIE 8ch FULL` / `PIE 3ch LITE` and `IR ON` / `IR MUTED` A/B toggles, and a live silicon telemetry modal.
- **Modular Kconfig feature gating (`main/Kconfig.projbuild`).** Every peripheral (`UI`, `Console`, `ES8388 Codec`, `M144 Ctrl`, `USB Audio`, `SD Card`) and DSP stage (`Noise Gate`, `Cabinet IR` + max taps, `3-Band EQ`) can be toggled at compile time for headless pedals, USB-only rigs, or custom RISC-V boards.

---

## Hardware

### System Components

| Component | Part / Specification | Role |
| --- | --- | --- |
| **Main Board** | `ESP32-P4X-Function-EV-Board` (`ESP32-P4` rev `v3.2`) | Dual-core `400 MHz` RISC-V (`Xesppie` + FPU), `768 KB` HP `L2MEM`, `32 MB` Hex PSRAM, `16 MB` QIO Flash |
| **Audio Codec Module** | `M5Stack Module Audio` (`SKU: M144`, *optional*) | External `ES8388` stereo 24-bit codec (`0x10`) + `STM32G030F6P6` TRRS/jack controller (`0x33`) |
| **USB Audio Host** | Onboard `USB 2.0 Type-A` (`500 mA` VBUS) / `Type-C` (`OTG_HS`) | UAC 1.0 & UAC 2.0 host (`FS` `12 Mbps` / `HS` `480 Mbps`, `48 kHz`, `16/24/32-bit` PCM, up to `8ch` FS / `16ch` HS, hub support) |
| **Display & Touch** | `7-inch 1024x600 MIPI-DSI` (`EK79007` + `GT911`) | 2-lane MIPI-DSI RGB565 panel (`60 Hz`, `DMA2D`) + capacitive touch (`0x5D` / `0x14`) |
| **Storage** | Onboard MicroSD Slot (`SDMMC` Slot 0, 4-bit) | High-speed FAT32 storage mounted at `/sdcard` (`GPIO39..44`, `LDO_VO4`) for `.nam`, `.namb`, `.p4cache`, `.wav` |
| **Console / Flash** | Onboard `USB Serial/JTAG` (`Type-C`, `/dev/ttyACM0`) | Flashing, structured boot/telemetry logs, and interactive `nam>` shell |

### 1. M5Stack Module Audio (`M144`) Switch

Set the internal slide switch **`S1`** on the `M5Stack Module Audio` to **Config B**:

- `M-Bus Pin 22` -> `ES8388 MCLK`
- `M-Bus Pin 24` -> `ES8388 SCLK`

### 2. Audio Jumper Wiring (`ESP32-P4X J1` <-> `M144 M-Bus`)

Connect 9 DuPont jumper wires between the **J1** `2x20` header on the `ESP32-P4X-Function-EV-Board` and the **M-Bus** `2x15` header on the `M5Stack Module Audio` (odd pins = left column `1..29`, even pins = right column `2..30`):

| Signal | ESP32-P4X `J1` Pin | ESP32-P4 GPIO / Rail | `M144` M-Bus Pin | `M144` M-Bus Position | Notes |
| --- | --- | --- | --- | --- | --- |
| **3.3 V Power** | Pin 1 | `3V3` | Pin 12 | Right row 6 (`3V3`) | Powers `ES8388` and `STM32G030`. Leave M-Bus Pin 28 (`5V`) disconnected. |
| **Ground** | Pin 6 | `GND` | Pin 1 | Left row 1 (`GND`) | Optional second `GND` (`J1` Pin 9 -> `M144` Pin 3) beside `MCLK` minimizes loop area. |
| **I2C SDA** | Pin 3 | `GPIO7` (`BSP_I2C_SDA`) | Pin 17 | Left row 9 (`SDA`) | Shared `I2C_NUM_1` (`50 kHz` audio + `175 ns` HW glitch filter + 4x retry). |
| **I2C SCL** | Pin 5 | `GPIO8` (`BSP_I2C_SCL`) | Pin 18 | Right row 9 (`SCL`) | Route `SDA`/`SCL` wires physically separate from `MCLK`. |
| **I2S MCLK** | Pin 7 | `GPIO23` | Pin 22 | Right row 11 | `12.288 MHz` (`256 * Fs`, `5 mA` `GPIO_DRIVE_CAP_0` source-damped), Switch `S1` = Config B. |
| **I2S BCK** | Pin 11 | `GPIO21` | Pin 24 | Right row 12 | `1.536 MHz` bit clock, Switch `S1` = Config B. |
| **I2S WS (LRCK)** | Pin 12 | `GPIO22` | Pin 21 | Left row 11 | `48 kHz` word select. |
| **I2S DOUT** | Pin 26 | `GPIO32` | Pin 23 | Left row 12 (`I2S_OUT`) | ESP32-P4 TX -> `ES8388 DSDIN` (DAC playback). |
| **I2S DIN** | Pin 29 | `GPIO33` | Pin 26 | Right row 13 (`I2S_IN`) | `ES8388 ASDOUT` -> ESP32-P4 RX (ADC capture). |

```mermaid
flowchart LR
    subgraph p4Board ["ESP32-P4X-Function-EV-Board (J1)"]
        j1_3v3["Pin 1: 3V3"]
        j1_gnd["Pin 6: GND"]
        j1_sda["Pin 3: GPIO7 (I2C1 SDA)"]
        j1_scl["Pin 5: GPIO8 (I2C1 SCL)"]
        j1_mclk["Pin 7: GPIO23 (I2S0 MCLK)"]
        j1_bck["Pin 11: GPIO21 (I2S0 BCK)"]
        j1_ws["Pin 12: GPIO22 (I2S0 WS)"]
        j1_dout["Pin 26: GPIO32 (I2S0 DOUT)"]
        j1_din["Pin 29: GPIO33 (I2S0 DIN)"]
        j1_pwm["Pin 31: GPIO26 (LCD PWM)"]
        j1_rst["Pin 38: GPIO27 (LCD RST)"]
    end

    subgraph m144 ["M5Stack Module Audio M144 (Switch S1 = Config B)"]
        mb_3v3["M-Bus Pin 12: 3V3"]
        mb_gnd["M-Bus Pin 1: GND"]
        mb_sda["M-Bus Pin 17: SDA (0x10, 0x33)"]
        mb_scl["M-Bus Pin 18: SCL"]
        mb_mclk["M-Bus Pin 22: I2S_MCLK"]
        mb_bck["M-Bus Pin 24: I2S_SCLK"]
        mb_ws["M-Bus Pin 21: I2S_LRCK"]
        mb_dout["M-Bus Pin 23: I2S_OUT"]
        mb_din["M-Bus Pin 26: I2S_IN"]
    end

    subgraph lcdSub ["7-inch 1024x600 MIPI-DSI LCD Adapter"]
        j6_pwm["J6: PWM"]
        j6_rst["J6: RST_LCD"]
    end

    j1_3v3 --> mb_3v3
    j1_gnd --> mb_gnd
    j1_sda <--> mb_sda
    j1_scl --> mb_scl
    j1_mclk -->|"12.288 MHz"| mb_mclk
    j1_bck -->|"1.536 MHz"| mb_bck
    j1_ws -->|"48 kHz"| mb_ws
    j1_dout -->|"Dual-Mono PCM"| mb_dout
    mb_din -->|"ADC PCM"| j1_din
    j1_pwm --> j6_pwm
    j1_rst --> j6_rst
```

### 3. 7-Inch `1024x600` MIPI-DSI Touchscreen Connections

| ESP32-P4X-Function-EV-Board | LCD Adapter Board | Notes |
| --- | --- | --- |
| **MIPI DSI FPC** | `J3` FPC | Use the **reverse-direction** 15-pin ribbon cable (blue/contact strips on opposite sides). |
| `J1` Pin 38 (`GPIO27`) | `J6` `RST_LCD` | Panel hardware reset (`BSP_LCD_RST`). |
| `J1` Pin 31 (`GPIO26`) | `J6` `PWM` | Backlight LEDC PWM (`BSP_LCD_BACKLIGHT`). |
| External 5 V USB on LCD `J1` *(or `J1` Pin 2 `5V` + Pin 39 `GND`)* | LCD `J1` USB *(or `J6` `5V` + `GND`)* | Dedicated USB power on LCD `J1` is recommended. |

### 4. Audio Jacks, USB Host Audio & MicroSD Card Preparation

1. Format a microSD card as **FAT32** and copy `.nam` / `.namb` amp captures and `.wav` cabinet impulse responses into the **root directory** (`/sdcard` on device), then insert the card into the onboard **MicroSD slot**.
2. **Analog I2S (`M144`, optional)**: Connect a mono guitar cable (`3.5 mm` TRS) to the **TRS input jack** on `M144` and stereo headphones (`3.5 mm` TRS) to the **TRRS headphone jack** on `M144`. If `M144` is omitted, disconnect it completely from `J1` (do not leave `SDA`/`SCL` attached to an unpowered `M144`); firmware automatically falls back to USB audio.
3. **USB Host UAC 1.0 / UAC 2.0 (`USB 2.0 Type-A` or `USB 2.0 Type-C`, optional or standalone)**:
   - **Bus-powered USB interfaces, dongles & hubs (`Port #18 USB 2.0 Type-A`)**: Plug any class-compliant **UAC 1.0** or **UAC 2.0** (`Full-Speed 12 Mbps` or `High-Speed 480 Mbps`) audio interface, USB guitar link cable, USB-C DAC/headset adapter, or USB 2.0 hub into the onboard **USB 2.0 Type-A** port (`500 mA` `5 V` VBUS via `TPS2051C`, `48 kHz`, `16-bit` `2B`, `24-bit` `3B`/`4B`, or `32-bit` `4B` PCM; `Ch 1` or `Ch 2` selectable for 2-input mic/Hi-Z interfaces).
   - **Self-powered USB-C interfaces (`Port #17 USB 2.0 Type-C`)**: Connect a USB-C-to-USB-C cable directly to a self-powered `UAC 1.0` / `UAC 2.0` interface. `Port #17` has an input-only VBUS blocking diode and does not source `5 V`.
   - Connect only **one** of `USB 2.0 Type-A` or `USB 2.0 Type-C` at a time (both connectors share the `OTG_HS` `pin49/50` UTMI `D+/D-` lines).
4. Connect the host PC to the **USB Serial/JTAG** Type-C port (`/dev/ttyACM0`) and switch board power **ON**.

---

## Using ESP-NAM

### Touchscreen Interface (`1024x600`)

- **Header Bar**:
  - **Outer `IN: I2S / USB` & `OUT: I2S / USB` Route Pills**: 1-tap dynamic input and output routing toggles (persisted in NVS), positioned adjacent to the `IN` and `OUT` peak meters. Color-coded blue for `I2S`, green for active streaming `USB` (including `C1`/`C2` channel badge on stereo USB inputs), and amber (`USB --`) while waiting for a USB audio device.
  - **Inner `xx fps | xx% | xx%` & `48k | xx ms` Telemetry Pills**: Display live LVGL rendered frame rate and dual-core CPU load (`xx fps | xx% | xx%` for `CPU0` and `CPU1`) on the left and live round-trip latency for the active route (`3.27 ms` on `I2S->I2S`) on the right, flanking the center `ESP-NAM` title.
  - **Top-Right Settings Gear**: Opens the **Engine & Telemetry Modal**, showing active I/O routing, enumerated `UAC 1.0` / `UAC 2.0` (`FS`/`HS`) RX/TX devices (`VID:PID`, protocol & speed badge, bit depth, channels, ring fill, underruns/overruns), a **`USB In: Ch 1 / Ch 2`** toggle button, active `NAM-RISCV PIE` engine (`3ch` / `8ch`), `.p4cache` / `.lite.p4cache` status, Cabinet IR taps, EQ gains, silicon cycle/time telemetry, free `L2MEM` DMA / Hex PSRAM, and **`Reset Stats`**.
- **24-Segment `IN` and `OUT` Peak Meters**: Left and right vertical LED bar meters (`-60.0` to `0.0 dBFS`) with live numeric dBFS readouts updated at `30 Hz`.
- **Six Rotary Halo Knobs** (drag vertically on the center cap or circularly around the outer halo; **double-tap** any knob cap, halo, or label to reset to default; automatically saved to NVS after `400 ms` idle):
  - **`Input`** (`-20.0` to `+20.0 dB`, `0.5 dB` steps, default `0.0 dB`): Pre-amp input drive.
  - **`Threshold`** (`-80.0` to `-20.0 dB`, `0.5 dB` steps, default `-60.0 dB`): Pre-amp noise gate open threshold (`6 dB` close hysteresis, `30 ms` hold, `120 ms` exponential release).
  - **`Bass`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0 dB`): `100 Hz` Low-Shelf (`-12.0` to `+12.0 dB`, `Q = 0.707`).
  - **`Middle`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0 dB`): `800 Hz` Peaking (`-12.0` to `+12.0 dB`, `Q = 0.707`).
  - **`Treble`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0 dB`): `3200 Hz` High-Shelf (`-12.0` to `+12.0 dB`, `Q = 0.707`).
  - **`Output`** (`-20.0` to `+20.0 dB`, `0.5 dB` steps, default `0.0 dB`): Master output trim added to automatic `-18 dBFS` model loudness normalization.
- **Mode & Bypass Row**:
  - **`Noise Gate` Switch**: Enables/disables the input noise gate with live `OPEN` / `MUTED` / `OFF` indicator.
  - **`EQ` Switch**: Enables/disables the post-cabinet 3-band `esp_ae_eq` tone stack (`ON` / `OFF`) with click-free biquad state reset.
  - **`ACTIVE CHAIN` / `BYPASS: ON (DRY)` Button**: Toggles between dry digital passthrough and the active `Gate -> NAM -> Cab IR -> EQ -> Output` chain. Automatically engages `ACTIVE CHAIN` when a model is loaded.
- **`NAM` Model Selector Bar** (upper footer bar):
  - **Folder Button / Model Name**: Circularly scrolls long capture names and opens a touch-scrollable `/sdcard` browser for `.nam` and `.namb` files with `Rescan`.
  - **`<` / `>` / `X` Buttons**: Step previous/next across sorted `/sdcard` captures or unload the active model (`nam/model` in NVS).
  - **Right `PIE 8ch FULL` / `PIE 3ch LITE` Pill**: On Tone3000 v0.7 `SlimmableContainer` captures, tap to switch live between 8-channel `NAM-RISCV PIE` (`slim 1.0`, default) and 3-channel `NAM-RISCV PIE` (`slim 0.0`).
- **`CAB` Impulse Response Selector Bar** (lower footer bar):
  - **Folder Button / `Select IR...` Field**: Circularly scrolls long IR filenames and opens the touch-scrollable `/sdcard` browser for `.wav` cabinet IR files with `Rescan`.
  - **`<` / `>` / `X` Buttons**: Step previous/next across sorted `.wav` files or unload the active IR (`nam/ir` in NVS).
  - **Right `TAPS` / `IR ON` (`IR MUTED`) Pill**: Shows active tap count (`<= 1,024` taps) and sample-rate conversion badge (e.g. `44k->48k` or `96k->48k`); tap to A/B mute or enable the cabinet IR without unloading it (`nam/ir_en` in NVS).

### Supported Captures & Cabinet IRs

- **Amp Captures (`.nam` and `.namb`)**:
  - WaveNet A2 (`8ch A2-Full` `12,146` weights and `3ch A2-Lite` `1,871` weights) in `.nam` v0.5–v0.7 JSON (`WaveNet` and `SlimmableContainer`) and `.namb` v1 binary format at `48 kHz`.
  - Both `8ch` and `3ch` models run natively on `NAM-RISCV PIE` (`Xesppie`). On first load, the board calibrates per-layer scales (`~4 s` for `8ch`, `~1.5 s` for `3ch`) and saves `<model>.p4cache` (`8ch`) or `<model>.lite.p4cache` (`3ch`, `608` bytes, CRC32-verified) on `/sdcard`. Original `.nam` files are never modified.
  - If an amp capture already bakes in a speaker cabinet ("full-rig" capture), clear or mute the `CAB` bar (`X` or tap `IR ON` -> `IR MUTED`). Pair "amp-only" / DI captures with a `.wav` Cabinet IR.
- **Cabinet Impulse Responses (`.wav`)**:
  - Mono or stereo RIFF/WAVE in `16/24/32-bit PCM` or `32-bit IEEE float` (including `WAVE_FORMAT_EXTENSIBLE`).
  - Stereo WAVs use channel 0 (`Left`) rather than summing `L + R`, avoiding dual-microphone phase comb filtering.
  - Non-`48 kHz` files (`44.1 kHz`, `88.2 kHz`, `96 kHz`, etc.) are resampled on load via `esp_ae_rate_cvt` (`32-bit`, `complexity = 3`) with automatic polyphase group-delay stripping and tap-density gain compensation.
  - The first `1,024` taps at `48 kHz` (`21.33 ms`, with a 64-tap raised-cosine fade-out when truncating longer files) are normalized across `120..3200 Hz` to `0 dB` passband unity so switching IRs preserves volume.

### Serial Console (`nam>`)

Connect over USB Serial/JTAG (`115200` / native USB CDC via `idf.py -p /dev/ttyACM0 monitor`):

| Command | Arguments | Description |
| --- | --- | --- |
| `audio` | `[in <i2s\|usb> \| out <i2s\|usb> \| ch <1\|2> \| vol <0..100>]` | Query `ES8388` & `UAC 1.0 / 2.0` (`FS`/`HS`) device/ring status, switch `IN`/`OUT` routes live, select USB input `Ch 1`/`2`, or set USB TX volume (`0..100%`). |
| `models` | — | Mount `/sdcard` and list sorted `.nam` and `.namb` captures with `[1..N]` indices and sizes. |
| `model` | `[<file.nam\|index\|none>]` | Print active model telemetry, load by filename or `[1..N]` index, or pass `none` to unload. |
| `irs` | — | Mount `/sdcard` and list sorted `.wav` Cabinet IR files with `[1..N]` indices and sizes. |
| `ir` | `[<file.wav\|index\|on\|off\|none>]` | Print active IR summary, load by filename or index, A/B toggle `on`/`off`, or `none` to unload. |
| `slim` | `[lite\|full\|0.0..1.0]` | Query or select `SlimmableContainer` submodel (`full` = `1.0` `8ch` PIE, `lite` = `0.0` `3ch` PIE). |
| `gain` | `[<dB>]` | Query or set pre-amp input gain (`-20.0` to `+20.0 dB`, saved in NVS). |
| `outgain` | `[<dB>]` | Query or set post-EQ output trim (`-20.0` to `+20.0 dB`, saved in NVS). |
| `gate` | `[<dB> [release_ms] \| on \| off]` | Query or configure input noise gate (`-80.0` to `-20.0 dB` open threshold, `20..500 ms` release). |
| `eq` | `[<bass> <mid> <treble> \| flat \| on \| off]` | Query or set 3-band EQ dials (`0.0..10.0` -> `-12..+12 dB`, `5.0` = `0.0 dB` flat, saved in NVS). |
| `bypass` | `[<0\|1>]` | `1` = dry CPU digital passthrough; `0` = active `Gate -> NAM -> Cab IR -> EQ -> Output` chain. |
| `hw_bypass` | `[<0\|1>]` | `1` = `ES8388` internal post-PGA analog mixer loopback; `0` = normal ADC/DAC DSP path. |
| `sd` | — | Mount `/sdcard` on 4-bit SDMMC Slot 0 and print capacity, free space, and root files. |
| `stats` | `[reset]` | Print (or reset) cycle counts, `process_ms`, `ir_ms`, `missed`, `io_errors`, latency, CPU%, peak dBFS, and active NAM/IR state. |

---

## Building and Flashing

### Requirements

- **ESP-IDF** `>= 5.5.3` (`v6.2-dev` tested) with the `riscv32-esp-elf` toolchain installed (target SoC must provide `CONFIG_SOC_CPU_HAS_PIE`, e.g. `esp32p4`). Zero external git submodules are required.

### Build, Flash, and Monitor

```bash
cd /home/tambor/projects/esp-nam
idf.py set-target esp32p4
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

If `sdkconfig.defaults` was modified, run `idf.py fullclean` before `idf.py set-target esp32p4` so Kconfig defaults regenerate cleanly. Exit `idf.py monitor` with `Ctrl+]`.

### Compile-Time Feature Configuration (`idf.py menuconfig`)

Under **`ESP-NAM Configuration`** (`main/Kconfig.projbuild`), peripherals and DSP stages can be enabled, disabled, or sized for custom hardware targets (all enabled by default on `esp32p4`):

| Kconfig Option | Default | Scope | Description |
| --- | --- | --- | --- |
| `CONFIG_ESP_NAM_UI` | `y` | `esp32p4` | `1024x600` MIPI-DSI LVGL v9 HMI (`main/hmi/*`) and `GT911` touch poller (`~3.6 MB` PSRAM, `28 KiB` `L2MEM`). |
| `CONFIG_ESP_NAM_CONSOLE` | `y` | Any | Interactive `nam>` serial REPL (`main/console.cpp`, `8 KiB` internal stack). |
| `CONFIG_ESP_NAM_CODEC` | `y` | `esp32p4` | `ES8388` full-duplex `I2S0` codec driver and `hw_bypass` (disable for USB-only builds). |
| `CONFIG_ESP_NAM_M144_CTRL` | `y` | `ESP_NAM_CODEC` | `M144` `STM32G030` (`0x33`) mic bias & headphone jack controller (disable on bare `ES8388` PCBs). |
| `CONFIG_ESP_NAM_USB_AUDIO` | `y` | `SOC_USB_OTG_SUPPORTED` | `OTG_HS` `UAC 1.0` & `UAC 2.0` (`FS`/`HS`) host streaming (`6` PSRAM-stacked tasks + `8 KiB` `L2MEM` rings). |
| `CONFIG_ESP_NAM_SDCARD` | `y` | `esp32p4` | Background 4-bit `SDMMC` Slot 0 mounting and `/sdcard` file cataloging. |
| `CONFIG_ESP_NAM_NOISE_GATE` | `y` | Any | Pre-amp input envelope noise gate (`Threshold` knob and `Noise Gate` switch). |
| `CONFIG_ESP_NAM_CAB_IR` | `y` | Any | `.wav` Cabinet IR loader/resampler (`ir_store`) and zero-latency dual-core FIR (`cab_ir`). |
| `CONFIG_ESP_NAM_CAB_IR_MAX_TAPS` | `1024` | `ESP_NAM_CAB_IR` | Maximum Cabinet IR tap length (`128..2048`, `1,024` = `21.33 ms` at `48 kHz`). |
| `CONFIG_ESP_NAM_TONE_EQ` | `y` | Any | Post-cabinet 3-band `esp_ae_eq` tone stack (`Bass`, `Middle`, `Treble`, `EQ` switch). |

---

## Repository Layout

```text
main/
  Kconfig.projbuild     Compile-time peripheral and DSP capability toggles (ESP-NAM Configuration)
  main.cpp              Boot sequence, NVS + M144 + audio + HMI + SD + console startup
  board_audio.{h,c}     J1 I2S_NUM_0 pin map, I2C_NUM_1 175 ns HW glitch filter, hw_bypass
  audio_task.{h,cpp}    Dual-core real-time pipeline (Core 0 prio 19 + Core 1 prio 22), Gate, EQ, Trim
  model_store.{h,cpp}   Async .nam/.namb loader, NAM-RISCV PIE 3ch/8ch dispatch, .p4cache/.lite.p4cache I/O, NVS nam/model
  ir_store.{h,cpp}      Async .wav Cabinet IR scanner/loader, self-test, NVS nam/ir
  dsp_settings.{h,c}    Debounced (400 ms) NVS persistence for Gain, Gate, EQ, IR enable, Slim, Routes
  sdcard.{h,c}          Mutex-guarded 4-bit SDMMC Slot 0 mount/unmount recovery + sd_worker
  usb_audio.{h,c}       USB Host OTG_HS + UAC 1.0 / UAC 2.0 FreeRTOS event and streaming worker tasks (Core 0, PSRAM stacks)
  console.{h,cpp}       USB Serial/JTAG REPL commands and telemetry formatting
  hmi/
    display_init.{h,c}  EK79007 1024x600 MIPI-DSI TRIPLE_PARTIAL + 100 Hz async GT911 touch poller (0x5D/0x14)
    ui.{h,cpp}          ESP-NAM LVGL v9 interface, I/O route & FPS/CPU/latency pills, /sdcard modals, and Telemetry modal
components/
  nam_riscv/            Standalone RISC-V PIE (Xesppie, SOC_CPU_HAS_PIE) 8ch & 3ch WaveNet A2 engine + .nam/.namb loaders
  nam_amp/              Sole caller of nam_riscv_process, reset, and -18 dBFS loudness normalization
  cab_ir/               Standalone .wav loader, esp_ae_rate_cvt resampler, passband normalizer, 1024-tap float FIR
  tone_eq/              3-band post-cabinet biquad equalizer wrapping esp_ae_eq (Q27 32-bit headroom)
  es8388_audio/         Board-agnostic ES8388 + full-duplex I2S driver, 5 mA pad damping, sleeve cancellation
  audio_module/         M5Stack Module Audio STM32G030F6P6 (0x33) mic bias and jack control
  uac_audio/            Taskless OTG_HS UAC 1.0 & UAC 2.0 (FS/HS, 48 kHz, 16/24/32-bit) engine, async feedback, L2MEM SPSC rings, PI resampler
ARCHITECTURE.md         Signal chain, dual-core pipeline, PIE kernels, memory map, and benchmarks
JOURNAL.md              Chronological engineering log of hardware and firmware root-cause fixes
```

See [ARCHITECTURE.md](ARCHITECTURE.md) for the complete system design, dual-core scheduling model, `Xesppie` kernel equations, `.p4cache` binary specification, memory map, and silicon benchmarks.

## Sharp Edges

- **HP `L2MEM` vs LP `RTCRAM` on ESP32-P4**: `MALLOC_CAP_INTERNAL` includes `31 KiB` of LP `RTCRAM` (`0x50108xxx`) and `7 KiB` of `SPM` (`0x30100xxx`), which cannot service 128-bit HP PIE vector loads (`esp.vld.128.ip`) and cannot be used by `SDMMC` DMA. Hot DSP buffers must request `MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT` while preserving at least `24 KiB` of free DMA-capable `L2MEM` for `/sdcard` transfers.
- **External DuPont `MCLK` -> `I2C` Crosstalk**: On `ES8388` (QFN-28), Pin 1 (`MCLK`, `12.288 MHz`) sits immediately adjacent to Pin 28 (`SDA`) and Pin 27 (`SCL`). Keep `SDA`/`SCL` jumpers physically separated from `MCLK`, and keep `board_audio_init_i2c()`'s `175 ns` hardware glitch filter and `GPIO_DRIVE_CAP_0` (`5 mA`) pad termination intact.
- **Shared `OTG_HS` `USB 2.0 Type-A` (`Port #18`) & `USB 2.0 Type-C` (`Port #17`)**: Both connectors wire directly in parallel to the same `pin49/50` High-Speed UTMI `D+/D-` pair. Plug into only one port at a time. `Port #18` (`Type-A`) supplies `500 mA` `5 V` VBUS for bus-powered USB audio devices, whereas `Port #17` (`Type-C`) sits behind an input-only VBUS blocking diode and requires self-powered USB-C devices.

## License & Third-Party Notices

- Managed ESP-IDF / Espressif components (`esp32_p4_function_ev_board_noglib`, `esp_codec_dev`, `esp-dsp`, `esp_audio_effects`, `esp_lvgl_adapter`, `usb`, `usb_host_uac`, `lvgl`) retain their respective Apache-2.0 / MIT licenses.
