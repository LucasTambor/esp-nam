# ESP-NAM

Standalone real-time [Neural Amp Modeler](https://github.com/sdatkinson/NeuralAmpModelerCore) guitar amplifier, cabinet impulse response (`IR`) convolver, and three-band tone stack firmware for **Espressif RISC-V SoCs with Processor Instruction Extensions (`Xesppie`)**.

ESP-NAM provides a modular, digital audio platform designed for custom guitar pedals, rack units, headless embedded processors, and touchscreen desktop rigs. It features dual primary audio transports with equal capability: **Digital USB Host Audio (`UAC 1.0` / `UAC 2.0`)** supporting class-compliant audio interfaces and DACs, and **Analog I2S Codecs** (`ES8388` and compatible hardware), with independent runtime routing per direction (`IN`, `OUT`).

Audio runs full-duplex at **48 kHz** in **64-frame blocks** (`1.333 ms` period) at **`3.27 ms` end-to-end hardware latency** on `I2S -> I2S`, with dynamic runtime **`I2S` / `USB`** selection and automatic fallback to `USB` when no analog codec is present. Reference hardware validation is performed on the **ESP32-P4X-Function-EV-Board** (`ESP32-P4` rev `v3.2`, `32 MB` Hex PSRAM) paired with the **M5Stack Module Audio** (`ES8388`) and an optional **7-inch `1024x600` MIPI-DSI Touchscreen** (`EK79007` + `GT911`).

![ESP-NAM 1024x600 Touchscreen HMI](docs/images/01_main_rack.png)

- **Zero-dependency RISC-V PIE (`Xesppie`) NAM engine (`components/nam_riscv`).** Both 8-channel `A2-Full` (`12,146` weights, `1.01 ms` / `402k` cycles) and 3-channel `A2-Lite` (`1,871` weights, `0.37 ms` / `149k` cycles, `57 KiB` `L2MEM`) WaveNet models execute via 128-bit RISC-V PIE (`Xesppie`) SIMD assembly in internal `L2MEM` SRAM + `IRAM` across all `SOC_CPU_HAS_PIE` SoCs, with `< 2e-4` (`8ch`) and `6.7e-5` (`3ch`) RMS error vs IEEE `float32` and **zero** external git submodules (`-865.6 KiB` smaller flash image).
- **Dual primary audio interfaces with live dynamic routing.** Equal first-class support for low-latency analog I2S audio (`ES8388` codec) and class-compliant digital USB Host audio (`UAC 1.0` and `UAC 2.0`). Route Input and Output independently (`I2S->I2S`, `USB->USB`, `USB->I2S`, `I2S->USB`) from the touchscreen or serial console, with automatic fallback to USB when the analog codec is absent.
- **Direct `.nam` and `.namb` loading from microSD.** Copy standard WaveNet A2 `.nam` JSON captures (v0.5–v0.7, including Tone3000 `SlimmableContainer` files) or binary `.namb` files onto a FAT32 microSD card. Built-in zero-AST streaming JSON and binary loaders calibrate per-layer scales on device and persist `608`-byte `.p4cache` (`8ch`) and `.lite.p4cache` (`3ch`) files so cached loads complete in `~0.30–0.43 s`.
- **On-demand Web SoftAP Remote Model & IR Loader (`components/web_loader`, `main/remote_load`).** Serves an embedded responsive drag-and-drop web uploader (`http://192.168.4.1`) over the companion `ESP32-C6` SoftAP (`esp_wifi_remote` + `esp_hosted` on `SDMMC Slot 1`). Entering `Load State` from the Gear screen or console pauses NAM DSP to output click-free dry audio, frees `157.6 KiB` `L2MEM` for network buffers, stages uploads in `32 MB` Hex PSRAM (`<= 4 MiB`), validates headers in RAM, commits atomically to `/sdcard`, pre-calibrates `.p4cache` sidecars in the background, and leaves zero CPU, `L2MEM`, or RF rail impact during Play Mode.
- **Zero-latency `1,024`-tap `.wav` Cabinet IR convolution.** Standalone RIFF/WAVE decoder loads `16/24/32-bit PCM` and `32-bit float` cabinet IRs (`21.3 ms` at `48 kHz`), automatically resamples non-`48 kHz` files (`44.1 / 88.2 / 96 kHz`) via `esp_ae_rate_cvt` with group-delay stripping, and normalizes guitar passband loudness (`120..3200 Hz`) to `0 dB`.
- **Complete studio signal chain.** Pre-amp envelope **Noise Gate** + **Input Gain** -> **NAM-RISCV PIE Amp** -> **Cabinet IR** -> **3-Band `esp_ae_eq` Tone Stack** (`Bass` `100 Hz`, `Middle` `800 Hz`, `Treble` `3.2 kHz`) -> `-18 dBFS` loudness normalization + **Output Trim**, with automatic debounced NVS persistence.
- **`1024x600` `ESP-NAM` Touchscreen HMI & USB Serial/JTAG CLI.** Six blue-halo rotary arc knobs with cap/halo drag and double-tap reset, 24-segment `IN`/`OUT` peak meters, outer `IN`/`OUT` route toggles with live `FPS` / dual-core CPU load and latency pills, circular-scrolling model/IR selector bars with touch-scrollable `/sdcard` browsers, instant `PIE 8ch FULL` / `PIE 3ch LITE` and `IR ON` / `IR MUTED` A/B toggles, and a live silicon telemetry modal.
- **Modular compile-time architecture (`main/Kconfig.projbuild`).** Every peripheral interface (`UI`, `Console`, `ES8388 Codec`, `M144 Ctrl`, `USB Audio`, `SD Card`) and DSP stage (`Noise Gate`, `Cabinet IR` + max taps, `3-Band EQ`) can be enabled or disabled via Kconfig for headless guitar pedals, USB-only audio rigs, or resource-constrained boards.

---

## Contents

- [Supported SoCs and Silicon Requirements](#supported-socs-and-silicon-requirements)
  - [Target SoC: ESP32-P4](#target-soc-esp32-p4)
  - [Silicon Hardware Requirements](#silicon-hardware-requirements)
- [Modular Hardware Profiles](#modular-hardware-profiles)
  - [1. Desktop Touchscreen Rig (Default Reference)](#1-desktop-touchscreen-rig-default-reference)
  - [2. Headless Guitar Pedal / Stompbox](#2-headless-guitar-pedal--stompbox)
  - [3. USB-Only Audio Rig (Zero Analog Wiring)](#3-usb-only-audio-rig-zero-analog-wiring)
  - [4. Headless USB-Only Minimalist Unit](#4-headless-usb-only-minimalist-unit)
  - [5. DSP Resource Scaling](#5-dsp-resource-scaling)
- [Audio Connectivity and Interfacing](#audio-connectivity-and-interfacing)
  - [Option A: Analog Audio via I2S (M144 / ES8388)](#option-a-analog-audio-via-i2s-m5stack-module-audio-m144--es8388)
  - [Option B: Digital Audio via USB Host (UAC 1.0 / UAC 2.0)](#option-b-digital-audio-via-usb-host-uac-10--uac-20)
  - [Audio Routing Matrix and Fallback Logic](#audio-routing-matrix-and-fallback-logic)
- [Display, Storage and System Wiring](#display-storage-and-system-wiring)
  - [1. 7-Inch 1024x600 MIPI-DSI Touchscreen Connections](#1-7-inch-1024x600-mipi-dsi-touchscreen-connections)
  - [2. MicroSD Card Storage Preparation](#2-microsd-card-storage-preparation)
  - [3. Serial Console and Flashing](#3-serial-console-and-flashing)
- [Using ESP-NAM](#using-esp-nam)
  - [Touchscreen Interface (1024x600)](#touchscreen-interface-1024x600)
  - [Supported Captures and Cabinet IRs](#supported-captures-and-cabinet-irs)
  - [Serial Console (nam>)](#serial-console-nam)
  - [Remote Web Model & IR Loading (SoftAP)](#remote-web-model--ir-loading-softap)
- [Building, Previewing, and Flashing](#building-previewing-and-flashing)
  - [Requirements](#requirements)
  - [Build, Flash, and Monitor](#build-flash-and-monitor)
  - [ESP-GSP PC Simulator Preview (pc/)](#esp-gsp-pc-simulator-preview-pc)
  - [Compile-Time Feature Configuration (idf.py menuconfig)](#compile-time-feature-configuration-idfpy-menuconfig)
- [Repository Layout](#repository-layout)
- [Hardware Invariants and Sharp Edges](#hardware-invariants-and-sharp-edges)
- [License and Third-Party Notices](#license-and-third-party-notices)

---

## Supported SoCs and Silicon Requirements

ESP-NAM is architected around Espressif RISC-V silicon featuring custom vector extensions.

### Target SoC: ESP32-P4

The primary target platform is the **ESP32-P4** (chip revision `v3.1+`, `v3.2` on the `ESP32-P4X-Function-EV-Board`).

| Parameter | Specification | Architectural Role in ESP-NAM |
| --- | --- | --- |
| **CPU Architecture** | Dual-core 32-bit RISC-V HP cores @ `400 MHz` | Core 0 executes I/O routing, Noise Gate, Tone EQ, USB host, and UI; Core 1 executes Stage B DSP (NAM forward pass + Cab IR) |
| **Vector Extension** | Espressif Processor Instruction Extensions (`Xesppie`) | 128-bit SIMD vector execution for `nam_riscv` WaveNet A2 kernels (`CONFIG_SOC_CPU_HAS_PIE=y`) |
| **Internal SRAM** | `768 KB` High-Performance `L2MEM` SRAM | Low-latency DMA-capable memory (`MALLOC_CAP_INTERNAL \| MALLOC_CAP_DMA`) for NAM history rings, weights, IR FIR buffers, and SPSC rings |
| **External Memory** | `32 MB` Hex PSRAM @ `250 MHz` (X16 mode, 128 B cache line) | Stores UI framebuffers (`3 x 1.2 MB`), `ESP-GSP` scene/glyph pools, file catalogs, JSON buffers, and FreeRTOS task stacks |
| **USB Host Controller** | On-chip `OTG_HS` controller with UTMI High-Speed PHY | Full-duplex `UAC 1.0` and `UAC 2.0` host streaming across Full-Speed (`12 Mbps`) and High-Speed (`480 Mbps`) |
| **Display Controller** | 2-lane MIPI-DSI Host Controller + `DMA2D` accelerator | Drives `1024x600` RGB565 panel at `60 Hz` using triple partial buffers with zero CPU blit overhead |
| **Storage Controller** | 4-bit `SDMMC` Slot 0 Host Controller | High-speed FAT32 access for `.nam`, `.namb`, `.wav`, and `.p4cache` storage |

### Silicon Hardware Requirements

The DSP engine enforces strict hardware prerequisites at compile time:

1. **`CONFIG_SOC_CPU_HAS_PIE` (`SOC_CPU_HAS_PIE == 1`)**:
   `components/nam_riscv` is implemented in 128-bit RISC-V PIE assembly (`pie_a2_kernels.S`). It uses hardware vector registers (`q0..q7`), 64-bit accumulator (`QACC`), saturating shifts (`esp.srcmb.s16.qacc`), and vector MAC instructions (`esp.vmulas.s16.qacc.ldbc.incp`). Zero scalar fallback exists; target SoCs without PIE hardware are intentionally disallowed.
2. **Internal DMA-Capable `L2MEM`**:
   Vector instructions and DMA engines require HP `L2MEM`. Allocations strictly require `MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT`. LP `RTCRAM` (`0x50108xxx`) and `SPM` (`0x30100xxx`) cannot service 128-bit HP PIE vector loads and are excluded from DSP buffers.
3. **Dedicated Core Scheduling**:
   Real-time `1.333 ms` deadline processing requires symmetric dual-core execution with prioritized interrupt dispatch and detached idle task watchdogs.

---

## Modular Hardware Profiles

ESP-NAM features a modular Kconfig architecture (`main/Kconfig.projbuild`). Features and peripheral drivers can be selectively compiled in or out to match different enclosure form factors, peripheral availability, and compute budgets.

```mermaid
flowchart TD
    subgraph profiles ["Hardware Deployment Profiles"]
        desktopProfile["1. Desktop Touchscreen Rig<br/>(Full Reference EV-Board)"]
        pedalProfile["2. Headless Guitar Pedal<br/>(Stompbox Enclosure)"]
        usbProfile["3. USB-Only Audio Rig<br/>(Zero Analog Wiring)"]
        compactProfile["4. Headless USB-Only Unit<br/>(Minimalist DSP Processor)"]
    end

    subgraph kconfigFlags ["Key Kconfig Gating Flags"]
        uiFlag["CONFIG_ESP_NAM_UI"]
        codecFlag["CONFIG_ESP_NAM_CODEC"]
        usbFlag["CONFIG_ESP_NAM_USB_AUDIO"]
        sdFlag["CONFIG_ESP_NAM_SDCARD"]
        tapsFlag["CONFIG_ESP_NAM_CAB_IR_MAX_TAPS"]
    end

    desktopProfile -->|"UI=y, CODEC=y, USB=y, SDCARD=y"| kconfigFlags
    pedalProfile -->|"UI=n, CODEC=y, USB=y, SDCARD=y"| kconfigFlags
    usbProfile -->|"UI=y, CODEC=n, USB=y, SDCARD=y"| kconfigFlags
    compactProfile -->|"UI=n, CODEC=n, USB=y, SDCARD=n"| kconfigFlags
```

### 1. Desktop Touchscreen Rig (Default Reference)
- **Configuration**: `CONFIG_ESP_NAM_UI=y`, `CONFIG_ESP_NAM_CODEC=y`, `CONFIG_ESP_NAM_USB_AUDIO=y`, `CONFIG_ESP_NAM_SDCARD=y`, `CONFIG_ESP_NAM_CONSOLE=y`.
- **Target Hardware**: `ESP32-P4X-Function-EV-Board` + 7-inch MIPI-DSI LCD (`EK79007` + `GT911`) + `M5Stack Module Audio` (`M144`) + USB audio interface.
- **Use Case**: Complete benchtop development, testing, preset authoring, and dual-transport performance rig.

### 2. Headless Guitar Pedal / Stompbox
- **Configuration**: `CONFIG_ESP_NAM_UI=n`, `CONFIG_ESP_NAM_CODEC=y`, `CONFIG_ESP_NAM_USB_AUDIO=y` (or `n`), `CONFIG_ESP_NAM_SDCARD=y`.
- **Resource Savings**: Omits the MIPI-DSI display subsystem and `ESP-GSP` bundle/tasks. Frees `~3.6 MB` of PSRAM framebuffers, `28 KiB` of internal `L2MEM` draw buffers, and eliminates the `esp_gsp`, `hmi_worker`, and `gt911_poll` tasks.
- **Use Case**: Compact guitar pedal enclosure with physical hardware potentiometers, footswitches, or direct boot into saved NVS captures.

### 3. USB-Only Audio Rig (Zero Analog Wiring)
- **Configuration**: `CONFIG_ESP_NAM_CODEC=n`, `CONFIG_ESP_NAM_M144_CTRL=n`, `CONFIG_ESP_NAM_USB_AUDIO=y`.
- **Resource Savings**: Disables `es8388_audio` and `audio_module`. Locks audio pipeline to digital USB audio or internal `48 kHz` `esp_timer` pacer.
- **Use Case**: Eliminates the 9-pin DuPont harness, I2C/MCLK noise coupling, and external analog board. Connects directly to class-compliant USB guitar interfaces, multi-channel sound cards, or companion USB audio devices.

### 4. Headless USB-Only Minimalist Unit
- **Configuration**: `CONFIG_ESP_NAM_UI=n`, `CONFIG_ESP_NAM_CODEC=n`, `CONFIG_ESP_NAM_M144_CTRL=n`, `CONFIG_ESP_NAM_USB_AUDIO=y`.
- **Resource Savings**: Minimal memory and task footprint. Operates solely over USB Host Audio with control via serial console (`nam>`) or USB MIDI.
- **Use Case**: Rackmount neural amp modeling unit or standalone USB digital audio processor.

### 5. DSP Resource Scaling
- **Cabinet IR FIR Length**: `CONFIG_ESP_NAM_CAB_IR_MAX_TAPS` (range `128` to `2048`, default `1024` = `21.33 ms` at `48 kHz`). Lowering to `256` or `512` taps reduces `L2MEM` memory footprint and CPU cycles on constrained setups.
- **DSP Stage Gating**: `CONFIG_ESP_NAM_NOISE_GATE=n`, `CONFIG_ESP_NAM_CAB_IR=n`, or `CONFIG_ESP_NAM_TONE_EQ=n` can bypass specific stages at compile time to maximize CPU headroom.

---

## Audio Connectivity and Interfacing

ESP-NAM provides two distinct, first-class audio paths: **Analog Audio via I2S** (`M5Stack Module Audio M144` / `ES8388`) and **Digital Audio via USB Host** (`UAC 1.0` / `UAC 2.0`). Both interfaces feed the same synchronous 64-frame `48 kHz` dual-core DSP engine and can be routed independently.

```mermaid
flowchart LR
    subgraph audioInputs ["Audio Input Options"]
        trsIn["Analog TRS Guitar In (3.5 mm)"] --> m144In["ES8388 ADC (LIN1)"]
        usbIn["Digital USB Interface / Dongle"] --> uacIn["USB Host RX (OTG_HS UAC 1.0/2.0)"]
    end

    subgraph dspCore ["ESP-NAM DSP Pipeline (Core 0 + Core 1)"]
        stageA["Noise Gate + Input Gain"] --> namAmp["NAM-RISCV PIE Engine (3ch / 8ch)"]
        namAmp --> cabIr["Cabinet IR Convolver (1,024 taps)"]
        cabIr --> toneEq["3-Band EQ + Output Trim"]
    end

    subgraph audioOutputs ["Audio Output Options"]
        m144Out["ES8388 DAC (Differential LOUT1/ROUT1)"] --> trrsOut["Analog TRRS Headphones (3.5 mm)"]
        uacOut["USB Host TX (OTG_HS UAC 1.0/2.0)"] --> usbOut["Digital USB Playback (L=R Stereo)"]
    end

    m144In -->|"I2S0 RX (48 kHz 16-bit)"| stageA
    uacIn -->|"UAC RX (48 kHz float32)"| stageA
    toneEq -->|"I2S0 TX Dual-Mono"| m144Out
    toneEq -->|"UAC TX Stereo"| uacOut
```

---

### Option A: Analog Audio via I2S (`M5Stack Module Audio M144` / `ES8388`)

Analog audio capture and playback is provided by the external **M5Stack Module Audio** (`SKU: M144`), integrating an Everest `ES8388` 24-bit stereo audio codec (`0x10`) and an `STM32G030F6P6` jack controller (`0x33`).

#### 1. M144 Hardware Switch Setting
Set the internal slide switch **`S1`** on the `M5Stack Module Audio` to **Config B**:
- `M-Bus Pin 22` -> `ES8388 MCLK`
- `M-Bus Pin 24` -> `ES8388 SCLK`

#### 2. J1 Header Wiring (`ESP32-P4X J1` <-> `M144 M-Bus`)
Connect 9 DuPont jumper wires between header **`J1`** (`2x20`) on the `ESP32-P4X-Function-EV-Board` and the **`M-Bus`** (`2x15`) header on `M144` (odd pins = left column `1..29`, even pins = right column `2..30`):

| Signal | ESP32-P4X `J1` Pin | ESP32-P4 GPIO / Rail | `M144` M-Bus Pin | `M144` M-Bus Position | Notes |
| --- | --- | --- | --- | --- | --- |
| **3.3 V Power** | Pin 1 | `3V3` | Pin 12 | Right row 6 (`3V3`) | Powers `ES8388` and `STM32G030`. Leave Pin 28 (`5V`) disconnected. |
| **Ground** | Pin 6 | `GND` | Pin 1 | Left row 1 (`GND`) | Optional second `GND` (`J1` Pin 9 -> `M144` Pin 3) minimizes `MCLK` loop area. |
| **I2C SDA** | Pin 3 | `GPIO7` (`BSP_I2C_SDA`) | Pin 17 | Left row 9 (`SDA`) | Shared `I2C_NUM_1` (`50 kHz`, `175 ns` glitch filter, 4x retry). |
| **I2C SCL** | Pin 5 | `GPIO8` (`BSP_I2C_SCL`) | Pin 18 | Right row 9 (`SCL`) | Route `SDA`/`SCL` jumpers physically separated from `MCLK`. |
| **I2S MCLK** | Pin 7 | `GPIO23` | Pin 22 | Right row 11 | `12.288 MHz` (`256 * Fs`, `5 mA` `GPIO_DRIVE_CAP_0` source-damped), `S1` = Config B. |
| **I2S BCK** | Pin 11 | `GPIO21` | Pin 24 | Right row 12 | `1.536 MHz` bit clock, `S1` = Config B. |
| **I2S WS (LRCK)** | Pin 12 | `GPIO22` | Pin 21 | Left row 11 | `48 kHz` word select. |
| **I2S DOUT** | Pin 26 | `GPIO32` | Pin 23 | Left row 12 (`I2S_OUT`) | ESP32-P4 TX -> `ES8388 DSDIN` (DAC playback). |
| **I2S DIN** | Pin 29 | `GPIO33` | Pin 26 | Right row 13 (`I2S_IN`) | `ES8388 ASDOUT` -> ESP32-P4 RX (ADC capture). |

```mermaid
flowchart LR
    subgraph p4Board ["ESP32-P4X-Function-EV-Board (J1 Header)"]
        j1_3v3["Pin 1: 3V3"]
        j1_gnd["Pin 6: GND"]
        j1_sda["Pin 3: GPIO7 (I2C1 SDA)"]
        j1_scl["Pin 5: GPIO8 (I2C1 SCL)"]
        j1_mclk["Pin 7: GPIO23 (I2S0 MCLK)"]
        j1_bck["Pin 11: GPIO21 (I2S0 BCK)"]
        j1_ws["Pin 12: GPIO22 (I2S0 WS)"]
        j1_dout["Pin 26: GPIO32 (I2S0 DOUT)"]
        j1_din["Pin 29: GPIO33 (I2S0 DIN)"]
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

    j1_3v3 --> mb_3v3
    j1_gnd --> mb_gnd
    j1_sda <--> mb_sda
    j1_scl --> mb_scl
    j1_mclk -->|"12.288 MHz"| mb_mclk
    j1_bck -->|"1.536 MHz"| mb_bck
    j1_ws -->|"48 kHz"| mb_ws
    j1_dout -->|"Dual-Mono PCM"| mb_dout
    mb_din -->|"ADC PCM"| j1_din
```

#### 3. Analog Jack Usage & Microphonic Feedback Cancellation
- **Guitar Input (`J1` TRS 3.5 mm)**: Connect a mono instrument cable (`3.5 mm TRS` or `6.35 mm -> 3.5 mm` adapter). High-impedance guitar signals feed `ES8388` Left ADC (`LIN1`) AC-coupled via `R9`/`C14`.
- **Headphone Output (`J2` TRRS 3.5 mm)**: Connect stereo headphones (`3.5 mm TRS` or `CTIA TRRS`).
- **Differential Sleeve Feedback Cancellation**: High-gain amp models (+40 to +60 dB gain) will oscillate through sleeve return ground coupling across `U6` (`FSUSB42MUX`) unless mitigated. Firmware automatically inverts `ROUT1` analog polarity by `180°` (`ES8388` `DACCONTROL6 = 0x18`) while driving identical dual-mono PCM on Left and Right I2S slots. Headphone transducers receive equal differential amplitude while sleeve currents cancel (`I_L + I_R = 0`), eliminating microphonic feedback.

---

### Option B: Digital Audio via USB Host (`UAC 1.0` / `UAC 2.0`)

ESP-NAM includes a native, taskless USB Audio Class host stack (`components/uac_audio`) leveraging the ESP32-P4 High-Speed UTMI PHY (`OTG_HS`). It connects directly to USB audio interfaces, guitar links, digital sound cards, DAC dongles, or multi-port USB hubs.

#### 1. Onboard Port Selection & VBUS Power
The ESP32-P4X-Function-EV-Board features two physical USB Host connectors wired in parallel to the `pin49/50` High-Speed UTMI lines:

| Port | Connector | VBUS Power Delivery | Compatible Audio Devices | Usage Note |
| --- | --- | --- | --- | --- |
| **Port #18** | **USB 2.0 Type-A** | Sourced via onboard `TPS2051C` (`5.0 V`, `500 mA` current limit) | Bus-powered USB audio interfaces, USB guitar cables, USB-C headset dongles (via adapter), companion `esp-audio-link` boards, USB 2.0 hubs | Primary host port for bus-powered gear |
| **Port #17** | **USB 2.0 Type-C** | Input-only VBUS blocking diode (**does not source 5 V**) | Self-powered USB-C audio interfaces, AC-powered studio sound cards | Requires external device power |

> **IMPORTANT**: Connect only **one** device to either `Port #18` (Type-A) or `Port #17` (Type-C) at any time. Both ports share the same physical UTMI D+/D- lines.

#### 2. USB Host Engine Capabilities
- **Class Compliance**: Full support for both **UAC 1.0** (standard isochronous collection) and **UAC 2.0** (`IAD` + `bcdADC == 0x0200`). Walks `Terminal -> Clock Multiplier / Clock Selector -> Clock Source` entity trees, verifies `SAM_FREQ` ranges, and configures `48,000 Hz` clock valid before activating alternate interfaces.
- **Bus Speeds**: Supports Full-Speed (`12 Mbps`, `1 ms` isochronous frames) and High-Speed (`480 Mbps`, `125 us` microframes with up to 16 packets per `2.0 ms` URB).
- **Supported Formats**: `48,000 Hz` Type-I PCM in `16-bit` (2 bytes), `24-bit` (packed 3 bytes or 4 bytes MSB-aligned), and `32-bit` (4 bytes).
- **Channel Routing**: Automatically enumerates multi-channel interfaces (up to 8 channels on FS, 16 channels on HS). For 2-channel interfaces (e.g. Mic 1 / Hi-Z 2), input channels can be selected dynamically (`Ch 1` or `Ch 2`) via UI or CLI.
- **Cross-Clock Drift Locking**: Decodes explicit feedback IN endpoints (`Q16.16` on HS, `Q10.14` or `Q16.16` on FS) and companion implicit feedback. Lock-free `1,024`-frame (`4 KiB`) `L2MEM` SPSC rings absorb USB burst jitter using a fractional PI drift resampler (`256`-frame target fill, `+/- 2500 ppm` lock range).

#### 3. Tested USB Audio Devices

The following USB audio devices and sound cards have been tested and verified with ESP-NAM:

| Device Name | Platform / Hardware | USB Class | Bus Speed | Negotiated Audio Format | Endpoints | Test Status | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **[esp-audio-link](https://github.com/LucasTambor/esp-audio-link)** | `M5Stack CoreS3` (`ESP32-S3`) + `M5Stack Module Audio` (`M144`) | `UAC 1.0` & `UAC 2.0` (UI selectable) | Full-Speed (`12 Mbps`) | `48,000 Hz`, `16-bit` & `24-bit` (packed 3B), `2ch` Stereo Full-Duplex | Adaptive OUT (`0x01`), Asynchronous IN (`0x81`) | **Verified / Pass** | Companion open-source firmware. Tested in both UAC 1.0 (`303A:4010`) and UAC 2.0 (`303A:4020`) modes with live dual-core NAM modeling |

---

### Audio Routing Matrix and Fallback Logic

Input and Output directions are completely decoupled. The active route can be switched dynamically at runtime without rebooting:

| Mode | Input Transport | Output Transport | Total Latency | Notes |
| --- | --- | --- | ---: | --- |
| **`I2S -> I2S`** | Analog `ES8388` (`LIN1`) | Analog `ES8388` (`LOUT1/ROUT1`) | **`3.27 ms`** | Lowest latency; synchronous same-period dual-core execution |
| **`USB -> USB`** | USB Host RX (`UAC 1.0/2.0`) | USB Host TX (`UAC 1.0/2.0`) | **`~9.0 .. 19.3 ms`** | Digital end-to-end; `2 ms` URBs + `5.33 ms` drift ringbuffer |
| **`USB -> I2S`** | USB Host RX (`UAC 1.0/2.0`) | Analog `ES8388` (`LOUT1/ROUT1`) | **`~6.2 .. 11.5 ms`** | USB backing track or digital guitar input to analog headphones |
| **`I2S -> USB`** | Analog `ES8388` (`LIN1`) | USB Host TX (`UAC 1.0/2.0`) | **`~6.2 .. 11.5 ms`** | Analog guitar input recorded over USB to a computer/interface |

#### Automatic Fallback
When booting without an `M144` board attached, or if `ES8388` is not detected at I2C `0x10`:
- Firmware automatically falls back to `USB` audio routing (`active = usb (fallback)`).
- If neither I2S nor USB is actively streaming, an internal `48 kHz` `esp_timer` pacer (`1333 + 1333 + 1334 = 4000 us` per 192 frames) maintains deterministic DSP execution.

---

## Display, Storage and System Wiring

### 1. 7-Inch `1024x600` MIPI-DSI Touchscreen Connections
The display assembly connects via a 15-pin FPC ribbon cable and two GPIO control jumpers from `J1`:

| ESP32-P4X-Function-EV-Board | LCD Adapter Board | Notes |
| --- | --- | --- |
| **MIPI DSI FPC** | `J3` FPC | Use the **reverse-direction** 15-pin ribbon cable (blue/contact strips on opposite sides). |
| `J1` Pin 38 (`GPIO27`) | `J6` `RST_LCD` | Panel hardware reset (`BSP_LCD_RST`). |
| `J1` Pin 31 (`GPIO26`) | `J6` `PWM` | Backlight LEDC PWM control (`BSP_LCD_BACKLIGHT`). |
| External 5 V USB on LCD `J1` *(or `J1` Pin 2 `5V` + Pin 39 `GND`)* | LCD `J1` USB *(or `J6` `5V` + `GND`)* | Dedicated USB power on LCD `J1` is strongly recommended to eliminate backlight ripple. |

```mermaid
flowchart LR
    subgraph p4EVB ["ESP32-P4X-Function-EV-Board"]
        fpcDsi["Onboard 15-Pin MIPI-DSI FPC"]
        j1_pin38["J1 Pin 38: GPIO27 (LCD RST)"]
        j1_pin31["J1 Pin 31: GPIO26 (LCD PWM)"]
    end

    subgraph lcdAdapter ["7-inch 1024x600 LCD Adapter Board"]
        j3Dsi["J3: MIPI-DSI 15-Pin FPC (Reverse Cable)"]
        j6Rst["J6: RST_LCD"]
        j6Pwm["J6: PWM"]
        j1Pwr["J1: External 5V USB Power"]
    end

    fpcDsi <-->|"15-pin reverse FPC"| j3Dsi
    j1_pin38 --> j6Rst
    j1_pin31 --> j6Pwm
```

### 2. MicroSD Card Storage Preparation
1. Format a microSD card as **FAT32** (allocation unit `32 KB` recommended).
2. Copy standard `.nam` / `.namb` amp captures and `.wav` cabinet impulse responses into the **root directory** of the card (`/sdcard` on device).
3. Insert the card into the onboard **MicroSD Slot** (driven by 4-bit `SDMMC` Slot 0 via `GPIO39..44`).
4. On first load, ESP-NAM generates a `<model>.p4cache` (`8ch`) or `<model>.lite.p4cache` (`3ch`) file (`608` bytes, CRC32-verified) directly in the root directory. Original files are never modified.

### 3. Serial Console and Flashing
Connect a USB Type-C cable from the development PC to the onboard **USB Serial/JTAG** port (`/dev/ttyACM0`). This dedicated CDC port provides firmware flashing, bootloader logs, and the interactive `nam>` shell.

---

## Using ESP-NAM

### Touchscreen Interface (`1024x600`)

| Main Rack & Live Peak Meters | Engine & Telemetry Modal |
| :---: | :---: |
| ![Main Rack](docs/images/01_main_rack.png) | ![Engine & Telemetry Modal](docs/images/04_settings_telemetry.png) |
| **NAM Model Browser (`/sdcard`)** | **Cabinet IR Browser (`/sdcard/*.wav`)** |
| ![NAM Model Browser](docs/images/02_nam_browser.png) | ![Cabinet IR Browser](docs/images/03_ir_browser.png) |

- **Header Bar**:
  - **Outer `IN: I2S / USB` & `OUT: I2S / USB` Route Pills**: Tap to toggle input and output routes live (saved to NVS). Color-coded blue for `I2S`, green for streaming `USB` (with `C1`/`C2` channel badge), and amber (`USB --`) when awaiting device enumeration.
  - **Telemetry Pills**: Left pill shows `ESP-GSP` rendered frame rate and dual-core CPU load (`xx fps | CPU0% | CPU1%`). Right pill shows active round-trip latency (`48k | 3.3 ms`).
  - **Settings Gear (`*`)**: Opens the **Engine & Telemetry Modal** displaying enumerated USB device descriptors (`VID:PID`, UAC version, speed, bit resolution, channels), USB Input Channel selector (`Ch 1` / `Ch 2`), buffer underruns/overruns, free `L2MEM` DMA, and a `Reset Stats` button.
- **Peak Meters**: 24-segment LED bar meters (`-60.0` to `0.0 dBFS`) with numeric dBFS readouts updated at `30 Hz`.
- **Rotary Halo Knobs**: Drag vertically on the center cap or circularly around the halo. **Double-tap** any knob to reset to default. Auto-persisted to NVS after `400 ms` idle:
  - **`Input`** (`-20.0` to `+20.0 dB`, `0.5 dB` steps, default `0.0 dB`): Pre-amp drive.
  - **`Threshold`** (`-80.0` to `-20.0 dB`, `0.5 dB` steps, default `-60.0 dB`): Pre-amp noise gate threshold (`6 dB` hysteresis, `30 ms` hold, `120 ms` exponential release).
  - **`Bass`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0 dB`): `100 Hz` Low-Shelf (`-12.0` to `+12.0 dB`, `Q = 0.707`).
  - **`Middle`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0 dB`): `800 Hz` Peaking (`-12.0` to `+12.0 dB`, `Q = 0.707`).
  - **`Treble`** (`0.0` to `10.0`, `0.1` steps, default `5.0` = `0.0 dB`): `3200 Hz` High-Shelf (`-12.0` to `+12.0 dB`, `Q = 0.707`).
  - **`Output`** (`-20.0` to `+20.0 dB`, `0.5 dB` steps, default `0.0 dB`): Master trim added to automatic `-18 dBFS` model normalization.
- **Mode & Bypass Controls**:
  - **`Noise Gate` Switch**: Toggles noise gate (`OPEN` / `MUTED` / `OFF`).
  - **`EQ` Switch**: Toggles post-cabinet 3-band biquad tone stack (`ON` / `OFF`).
  - **`ACTIVE CHAIN` / `BYPASS: ON (DRY)`**: Toggles between dry digital passthrough and the active DSP chain.
- **Model and IR Footers**:
  - **NAM Bar**: Shows active capture name with circular scrolling. Tap folder button to open the touch-scrollable `/sdcard` model browser. Tap `PIE 8ch FULL` / `PIE 3ch LITE` to switch between full and lite WaveNet submodels on `SlimmableContainer` files.
  - **CAB Bar**: Shows active IR name and tap count. Tap folder button to open the `/sdcard` IR browser. Tap `IR ON` (`IR MUTED`) to A/B toggle cabinet convolution.

---

### Supported Captures and Cabinet IRs

- **Amp Captures (`.nam` and `.namb`)**:
  - WaveNet A2 models: `8ch A2-Full` (`12,146` weights) and `3ch A2-Lite` (`1,871` weights) in `.nam` JSON (v0.5–v0.7, including `WaveNet` and `SlimmableContainer`) and `.namb` v1 binary formats at `48 kHz`.
  - Calibrates dynamic layer scales on initial load (`~4 s` for `8ch`, `~1.5 s` for `3ch`) and saves `<model>.p4cache` or `<model>.lite.p4cache` (`608` bytes) for instant subsequent loads (`0.30–0.43 s`).
  - DI captures should be paired with a Cabinet IR. For full-rig captures (baking in a cab), tap `IR ON` to mute the cabinet stage.
- **Cabinet Impulse Responses (`.wav`)**:
  - Mono or stereo RIFF/WAVE in `16/24/32-bit PCM` or `32-bit IEEE float`.
  - Stereo files automatically select Left (Channel 0) to avoid multi-mic comb filtering.
  - Non-`48 kHz` files (`44.1 / 88.2 / 96 kHz`) are resampled on load via `esp_ae_rate_cvt` with group-delay stripping (`0.00 ms` added latency).
  - Taps are truncated to `1,024` samples (`21.33 ms` at `48 kHz`) with a raised-cosine fade-out and passband loudness normalized across `120..3200 Hz` to `0 dB`.

---

### Serial Console (`nam>`)

Connect over USB Serial/JTAG (`115200` / native USB CDC via `idf.py -p /dev/ttyACM0 monitor`):

| Command | Arguments | Description |
| --- | --- | --- |
| `audio` | `[in <i2s\|usb> \| out <i2s\|usb> \| ch <1\|2> \| vol <0..100>]` | Query codec & USB status, switch `IN`/`OUT` routes live, select USB input `Ch 1`/`2`, or adjust USB TX volume. |
| `models` | — | List sorted `.nam` and `.namb` captures on `/sdcard` with index numbers and sizes. |
| `model` | `[<file.nam\|index\|none>]` | Print active model telemetry, load by filename or index, or pass `none` to unload. |
| `irs` | — | List sorted `.wav` Cabinet IR files on `/sdcard` with index numbers and sizes. |
| `ir` | `[<file.wav\|index\|on\|off\|none>]` | Print active IR summary, load by filename or index, toggle `on`/`off`, or unload. |
| `slim` | `[lite\|full\|0.0..1.0]` | Query or switch `SlimmableContainer` submodel (`full` = `8ch`, `lite` = `3ch`). |
| `gain` | `[<dB>]` | Query or set pre-amp input gain (`-20.0` to `+20.0 dB`, saved in NVS). |
| `outgain` | `[<dB>]` | Query or set post-EQ output trim (`-20.0` to `+20.0 dB`, saved in NVS). |
| `gate` | `[<dB> [release_ms] \| on \| off]` | Query or configure input noise gate (`-80.0` to `-20.0 dB`, `20..500 ms` release). |
| `eq` | `[<bass> <mid> <treble> \| flat \| on \| off]` | Query or set 3-band EQ dials (`0.0..10.0` -> `-12..+12 dB`, saved in NVS). |
| `bypass` | `[<0\|1>]` | `1` = dry CPU digital passthrough; `0` = active DSP chain. |
| `hw_bypass` | `[<0\|1>]` | `1` = `ES8388` internal post-PGA analog mixer loopback; `0` = normal DSP path. |
| `sd` | — | Mount `/sdcard` and print capacity, free space, and root files. |
| `remote` | `[on\|off\|status]` | Enter or exit Web SoftAP Remote Load State (`http://192.168.4.1`), or print live client/upload status. |
| `stats` | `[reset]` | Print cycle counts, `process_ms`, `ir_ms`, missed blocks, latency, CPU load, and peak dBFS. |

---

### Remote Web Model & IR Loading (SoftAP)

ESP-NAM provides a zero-installation, browser-based remote loader over Wi-Fi SoftAP hosted by the onboard companion ESP32-C6 (`SDMMC Slot 1`).

- **Triggering Load State**:
  - **Touchscreen**: Tap the **Gear** button in the header, then tap **`Web Load`**. The Gear screen switches to the *ESP-NAM Remote Web Loader* console displaying Step 1/Step 2 connection instructions and a live 5-line event log.
  - **Serial Console**: Run `remote on` at the `nam>` prompt.
- **Connection**:
  - Connect your phone, tablet, or laptop Wi-Fi to network **`ESP-NAM`** (channel 6, open by default or WPA2 password configured via `CONFIG_ESP_NAM_WIFI_PASS`).
  - Open **`http://192.168.4.1`** in any browser (iOS Safari, Android Chrome, desktop browsers, or `curl`). SoftAP DHCP omits default router options so mobile phones retain 4G/5G cellular data.
- **Uploading & Managing Files**:
  - Drag and drop `.nam` WaveNet models, `.namb` binary captures, or `.wav` Cabinet IR files (up to `4,096 KiB` per file staged in Hex PSRAM).
  - Check **Set uploaded model / IR active on resume** to automatically queue and activate the new upload when exiting Load State.
  - In the background, idle `model_worker` automatically pre-computes `.p4cache` and `.lite.p4cache` calibration blobs so models load in `~300 ms` when selected.
- **Exiting & Resuming Audio**:
  - Tap **`Stop Web Load`** in the Gear screen, close the Gear modal (`X` / backdrop), click **Exit & Resume Audio** in the browser UI, or run `remote off`.
  - SoftAP stops immediately, restoring full dual-core `3.27 ms` DSP playback with zero residual radio, `L2MEM`, or CPU overhead.

---

## Building, Previewing, and Flashing

### Requirements
- **ESP-IDF** `>= 6.0` (`v6.2-dev` tested) with the `riscv32-esp-elf` toolchain installed.
- **`esp-gsp-tools`** installed in the active ESP-IDF Python environment (`python -m pip install -U esp-gsp-tools`).
- Target SoC must support `CONFIG_SOC_CPU_HAS_PIE` (e.g. `esp32p4`). Zero external git submodules are required.

### Build, Flash, and Monitor
```bash
cd /home/tambor/projects/esp-nam
python -m pip install -U esp-gsp-tools
idf.py set-target esp32p4
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

If `sdkconfig.defaults` is modified, run `idf.py fullclean` before building so Kconfig symbols regenerate cleanly. Exit monitor with `Ctrl+]`.

### ESP-GSP PC Simulator Preview (`pc/`)
Preview the `1024x600` UI and portable C11 HMI logic (`main/hmi/ui_core.c`) on the host without hardware attached:
```bash
./scripts/preview_ui.sh --browser          # Interactive browser preview at http://127.0.0.1:3222/
./scripts/preview_ui.sh --screenshots      # Headless 4-screen PNG capture into .sim_build/preview/latest/
./scripts/preview_ui.sh --firmware-bundle  # Smoke-test the ESP-IDF compiled bundle.gspb directly
```

---

### Compile-Time Feature Configuration (`idf.py menuconfig`)

Under **`ESP-NAM Configuration`** (`main/Kconfig.projbuild`), features can be toggled to scale across different deployment profiles:

| Kconfig Symbol | Default | Scope | Description & Resource Impact When Disabled |
| --- | --- | --- | --- |
| `CONFIG_ESP_NAM_UI` | `y` | `esp32p4` | `1024x600` MIPI-DSI `ESP-GSP` RGB565 HMI and `GT911` touch poller. Disable for headless pedals to save `~3.6 MB` PSRAM, `28 KiB` `L2MEM`, and 3 UI tasks. |
| `CONFIG_ESP_NAM_CONSOLE` | `y` | Any | Interactive `nam>` serial REPL. Disable in sealed builds to save an `8 KiB` internal SRAM task stack. |
| `CONFIG_ESP_NAM_CODEC` | `y` | `esp32p4` | `ES8388` full-duplex `I2S0` driver and `hw_bypass`. Disable for USB-only rigs or timer-paced builds. |
| `CONFIG_ESP_NAM_M144_CTRL` | `y` | `ESP_NAM_CODEC` | `M144` `STM32G030` (`0x33`) jack controller. Disable when using standalone `ES8388` boards without the M144 MCU. |
| `CONFIG_ESP_NAM_USB_AUDIO` | `y` | `SOC_USB_OTG_SUPPORTED` | `OTG_HS` `UAC 1.0` and `UAC 2.0` host streaming. Disable to save 6 USB tasks (`30 KiB` PSRAM) and `8 KiB` `L2MEM` rings. |
| `CONFIG_ESP_NAM_SDCARD` | `y` | `esp32p4` | 4-bit `SDMMC` Slot 0 mounting and cataloging at `/sdcard`. |
| `CONFIG_ESP_NAM_REMOTE_LOAD` | `y` | `esp32p4` | On-demand Web SoftAP Remote Model & IR Loader (`http://192.168.4.1`) over companion `ESP32-C6`. Disable to omit `components/web_loader`, `main/remote_load.cpp`, and SoftAP dependencies. |
| `CONFIG_ESP_NAM_NOISE_GATE` | `y` | Any | Input envelope noise gate ahead of the NAM stage. |
| `CONFIG_ESP_NAM_CAB_IR` | `y` | Any | `.wav` Cabinet IR convolver. Disable to save `~8.5 KiB` `L2MEM` and the background `ir_worker` task. |
| `CONFIG_ESP_NAM_CAB_IR_MAX_TAPS` | `1024` | `ESP_NAM_CAB_IR` | Maximum Cabinet IR FIR tap count (`128..2048`, `1024` = `21.33 ms` at `48 kHz`). Lower to `256` or `512` to save CPU cycles. |
| `CONFIG_ESP_NAM_TONE_EQ` | `y` | Any | Post-cabinet 3-band `esp_ae_eq` tone stack (`Bass`, `Middle`, `Treble`). |

---

## Repository Layout

```text
main/
  Kconfig.projbuild     Compile-time feature and DSP capability toggles (ESP-NAM Configuration)
  main.cpp              System boot sequence, NVS + audio + UI + SD + console initialization
  board_audio.{h,c}     J1 I2S0 pin map, I2C1 175 ns hardware glitch filter, analog hw_bypass
  audio_task.{h,cpp}    Dual-core real-time DSP pipeline (Core 0 prio 19 + Core 1 prio 22), Gate, EQ, Trim
  model_store.{h,cpp}   Async .nam/.namb loader, NAM-RISCV PIE dispatch, .p4cache persistence
  ir_store.{h,cpp}      Async .wav Cabinet IR scanner/loader, esp_ae_rate_cvt resampler, NVS nam/ir
  remote_load.{h,cpp}   On-demand Load State coordinator, lazy SoftAP (192.168.4.1), PSRAM-to-SD commits
  dsp_settings.{h,c}    Debounced (400 ms) NVS persistence for Gain, Gate, EQ, IR enable, Routes
  sdcard.{h,c}          Mutex-guarded 4-bit SDMMC Slot 0 mount/unmount recovery + sd_worker
  usb_audio.{h,c}       USB Host OTG_HS + UAC 1.0 / UAC 2.0 FreeRTOS worker tasks (Core 0, PSRAM stacks)
  console.{h,cpp}       USB Serial/JTAG REPL commands and telemetry formatting
  hmi/
    display_init.{h,c}  EK79007 1024x600 MIPI-DSI esp_display_present + 100 Hz async GT911 logical mapper
    ui_backend.h        Platform-agnostic C11 backend contract shared by ESP32-P4 and PC simulator
    ui_core.{h,c}       Portable C11 ESP-GSP HMI controller, RGB565 Canvas meters, marquee, list binder
    ui.{h,cpp}          ESP32-P4 hmi_worker task, audio/store bindings, and orderly ui_stop() teardown
scenes/
  main.json             Declarative 1024x600 RGB565 ESP-GSP scene, dynamic themes, and modal layers
  components/           Parameterized Knob, SelectorBar, and IconButton JSON components
  assets/               Montserrat-Medium TTF, lossless meter Canvas placeholders, compiled vector SVGs
pc/
  CMakeLists.txt        Native CMake sim_bridge target compiling scenes/main.json + main/hmi/ui_core.c
  platform_pc.c         Host mock DSP/meter/UAC/SD backend for interactive and headless simulation
  scenarios/            Repeatable headless verification and screenshot capture scenarios
docs/
  images/               1024x600 ESP-GSP UI screenshots (rack, NAM browser, IR browser, telemetry)
components/
  nam_riscv/            Standalone RISC-V PIE (Xesppie, SOC_CPU_HAS_PIE) 8ch & 3ch WaveNet A2 engine
  nam_amp/              Sole caller of nam_riscv_process, reset, and -18 dBFS loudness normalization
  cab_ir/               Standalone .wav loader, rate converter, passband normalizer, 1024-tap float FIR
  tone_eq/              3-band post-cabinet biquad equalizer wrapping esp_ae_eq (Q27 32-bit headroom)
  es8388_audio/         Board-agnostic ES8388 + full-duplex I2S driver, 5 mA pad damping, sleeve cancellation
  audio_module/         M5Stack Module Audio STM32G030F6P6 (0x33) mic bias and jack control
  uac_audio/            Taskless OTG_HS UAC 1.0 & UAC 2.0 (FS/HS, 48 kHz, 16/24/32-bit) engine, SPSC rings
  web_loader/           Callback-driven esp_http_server + embedded drag-and-drop HTML/JS SPA uploader
ARCHITECTURE.md         Signal chain, dual-core pipeline, PIE kernels, memory map, and benchmarks
JOURNAL.md              Chronological engineering log of hardware and firmware root-cause fixes
```

See [ARCHITECTURE.md](ARCHITECTURE.md) for complete mathematical derivations, dual-core scheduling, `Xesppie` kernel equations, `.p4cache` specification, memory map, and silicon benchmarks.

---

## Hardware Invariants and Sharp Edges

- **HP `L2MEM` vs LP `RTCRAM` on ESP32-P4**: `MALLOC_CAP_INTERNAL` includes `31 KiB` of LP `RTCRAM` (`0x50108xxx`) and `7 KiB` of `SPM` (`0x30100xxx`), which cannot service 128-bit HP PIE vector loads (`esp.vld.128.ip`) and cannot be used by `SDMMC` DMA. Hot DSP buffers must request `MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT` while preserving at least `24 KiB` of free DMA-capable `L2MEM` for `/sdcard` transfers.
- **External DuPont `MCLK` -> `I2C` Crosstalk**: On `ES8388` (QFN-28), Pin 1 (`MCLK`, `12.288 MHz`) sits immediately adjacent to Pin 28 (`SDA`) and Pin 27 (`SCL`). Keep `SDA`/`SCL` jumpers physically separated from `MCLK`, and keep `board_audio_init_i2c()`'s `175 ns` hardware glitch filter and `GPIO_DRIVE_CAP_0` (`5 mA`) pad termination intact.
- **Shared `OTG_HS` `USB 2.0 Type-A` (`Port #18`) & `USB 2.0 Type-C` (`Port #17`)**: Both connectors wire directly in parallel to the same `pin49/50` High-Speed UTMI `D+/D-` pair. Plug into only one port at a time. `Port #18` (`Type-A`) supplies `500 mA` `5 V` VBUS for bus-powered USB audio devices, whereas `Port #17` (`Type-C`) sits behind an input-only VBUS blocking diode and requires self-powered USB-C devices.
- **Unpowered M144 Jumper Warning**: If the `M144` board is not powered (`J1` Pin 1 `3V3` disconnected), do not leave `SDA` or `SCL` jumper wires attached; ESD protection diodes on the unpowered chip will clamp the shared `I2C1` bus low and prevent capacitive touch operation.

---

## License and Third-Party Notices

- Managed ESP-IDF / Espressif components (`esp32_p4_function_ev_board_noglib`, `esp_codec_dev`, `esp-dsp`, `esp_audio_effects`, `esp-gsp`, `esp_display_present`, `usb`, `usb_host_uac`) retain their respective Apache-2.0 / Modified-MIT licenses.
