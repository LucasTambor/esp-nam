# Architecture

This document describes how **ESP-NAM** works as a complete system: the hardware and analog/digital electrical integration, the guitar signal chain, the dual-core real-time scheduling pipeline, the standalone `NAM-RISCV PIE` (`Xesppie`) DSP engine, the zero-latency Cabinet IR convolver and 3-band tone stack, the ESP32-P4 memory layout, module layering, touchscreen HMI synchronization, and measured silicon benchmarks.

Engineering bug investigations and hardware bring-up root causes are recorded separately in [JOURNAL.md](JOURNAL.md).

---

## System Overview

ESP-NAM turns an **ESP32-P4X-Function-EV-Board** (`ESP32-P4` chip revision `v3.2`, two `400 MHz` 32-bit RISC-V HP cores with single-precision FPU and 128-bit `Xesppie` SIMD, `768 KB` internal HP `L2MEM` SRAM with `256 KB` L2 cache, `32 MB` `250 MHz` Hex PSRAM), an optional external **M5Stack Module Audio** (`SKU: M144`, Everest `ES8388` codec + `STM32G030F6P6` MCU), any class-compliant **USB Audio Class 1.0 or 2.0 (`UAC 1.0` / `UAC 2.0`, Full-Speed or High-Speed) Interface** on the onboard **USB 2.0 Type-C / Type-A (`OTG_HS`)** port, and a **7-inch `1024x600` MIPI-DSI Touchscreen** (`EK79007` + `GT911`) into a self-contained real-time neural guitar amp and cabinet processor.

Audio runs full-duplex at **48 kHz** in **64-frame blocks** (`1.333 ms` = `533,333` CPU cycles per block at `400 MHz`). Input and Output can be routed independently and dynamically at runtime between **`I2S` (`ES8388`)** and **`USB` (`UAC 1.0` / `UAC 2.0`, `16/24/32-bit` PCM)**, falling back automatically to `USB` when `ES8388` is absent. Every DSP stage — Noise Gate, 8-channel `A2-Full` or 3-channel `A2-Lite` `NAM-RISCV PIE` WaveNet, `1,024`-tap Cabinet IR FIR, and 3-band biquad EQ — completes synchronously within the **same** 64-frame period, achieving **`3.27 ms` total round-trip latency** on `I2S -> I2S` with zero external repository dependencies.

```mermaid
flowchart LR
    guitar[TRS Guitar In] --> es8388["M144 ES8388 (0x10)"]
    usbRx["USB UAC 1.0 / 2.0 RX (OTG_HS FS/HS)"] --> uacLib["uac_audio: 16/24/32b + PI SPSC Rings"]
    es8388 -->|"I2S0 RX 64f @ 48kHz"| stageA["audio_task: Router + Noise Gate (Core 0, prio 19)"]
    uacLib -->|"float32[64] @ 48kHz"| stageA
    stageA -->|"Same-period handoff"| stageB["nam_stage_b: NAM + Cab IR (Core 1 prio 22 + Core 0 slice)"]
    stageB -->|"float32[64]"| postChain["audio_task: esp_ae_eq + Trim + Out Router (Core 0, prio 19)"]
    postChain -->|"I2S0 TX Dual-Mono"| es8388
    postChain -->|"float32[64]"| uacLib
    es8388 --> phones["TRRS Headphones (180° sleeve-cancelled)"]
    uacLib --> usbTx["USB UAC 1.0 / 2.0 TX (In-Phase L=R)"]

    sdSlot["SDMMC Slot 0 (/sdcard)"] <-->|".nam / .namb / .p4cache"| modelWorker["model_worker (Core 0, prio 3)"]
    sdSlot <-->|".wav"| irWorker["ir_worker (Core 0, prio 3)"]
    nvs["NVS (nam/*)"] <--> modelWorker
    nvs <--> irWorker
    nvs <--> nvsFlush["nvs_flush (Core 0, prio 1)"]

    gt911["GT911 Touch (I2C1)"] -->|"100 Hz poll"| touchPoll["gt911_poll (Core 0, prio 6)"]
    touchPoll -->|"Logical 1024x600 map"| gspTask["ESP-GSP Render Task (prio 6, PSRAM)"]
    gspTask -->|"Short non-blocking callbacks"| hmiWorker["hmi_worker (Core 0, prio 5, PSRAM)"]
    hmiWorker -->|"Async generated setters + Canvas"| gspTask
    gspTask -->|"esp_display_present TRIPLE_PARTIAL"| lcd["7-inch 1024x600 LCD"]
    hmiWorker <-->|"Lock-free atomics"| stageA
    hmiWorker <-->|"Lock-free atomics"| postChain
    hmiWorker -.->|"400 ms debounce"| nvsFlush
    hmiWorker -.->|"Async requests"| modelWorker
    hmiWorker -.->|"Async requests"| irWorker
    modelWorker -->|"s_swap_mutex"| stageB
    irWorker -->|"s_swap_mutex"| stageB
```

---

## Hardware & Electrical Integration

| Signal | Header / Bus | ESP32-P4 GPIO / Domain | Peripheral Connection | Role |
| --- | --- | --- | --- | --- |
| Audio 3.3 V | `J1` Pin 1 | `3V3` | `M144` M-Bus Pin 12 | Powers `ES8388` (`AUDIO_VDD`) and `STM32G030` |
| Audio GND | `J1` Pin 6 | `GND` | `M144` M-Bus Pin 1 | Common ground return |
| I2C SDA | `J1` Pin 3 | `GPIO7` (`VDD_IO_0`) | `M144` Pin 17 + DSI Touch | Shared `I2C_NUM_1`: `ES8388` `0x10`, `STM32G030` `0x33`, `GT911` `0x5D`/`0x14` |
| I2C SCL | `J1` Pin 5 | `GPIO8` (`VDD_IO_0`) | `M144` Pin 18 + DSI Touch | Shared `I2C_NUM_1` clock |
| I2S MCLK | `J1` Pin 7 | `GPIO23` (`VDD_IO_0`) | `M144` M-Bus Pin 22 | `I2S_NUM_0` master clock, `12.288 MHz` (`S1` = Config B) |
| I2S BCK | `J1` Pin 11 | `GPIO21` (`VDD_IO_0`) | `M144` M-Bus Pin 24 | `1.536 MHz` bit clock (`S1` = Config B) |
| I2S WS | `J1` Pin 12 | `GPIO22` (`VDD_IO_0`) | `M144` M-Bus Pin 21 | `48 kHz` word select (`LRCK`) |
| I2S DOUT | `J1` Pin 26 | `GPIO32` (`VDD_IO_4`) | `M144` M-Bus Pin 23 | ESP32-P4 TX -> `ES8388 DSDIN` |
| I2S DIN | `J1` Pin 29 | `GPIO33` (`VDD_IO_4`) | `M144` M-Bus Pin 26 | `ES8388 ASDOUT` -> ESP32-P4 RX |
| LCD PWM | `J1` Pin 31 | `GPIO26` (`VDD_IO_0`) | LCD Adapter `J6` `PWM` | `EK79007` LEDC backlight |
| LCD RST | `J1` Pin 38 | `GPIO27` (`VDD_IO_0`) | LCD Adapter `J6` `RST_LCD` | `EK79007` panel reset |
| MIPI-DSI | Onboard FPC | 2-lane DSI + `LDO_VO3` | LCD Adapter `J3` | `1024x600` @ 60 Hz RGB565 (`DMA2D`) |
| MicroSD | Onboard Slot | `GPIO39..44` (`VDD_IO_5` / `LDO_VO4`) | SDMMC Slot 0 (4-bit) | FATFS mounted at `/sdcard` |
| USB Host Audio | USB 2.0 Type-C / A | `pin49..50` (`OTG_HS` UTMI PHY) | Shared `D+/D-` (`Type-A` has `500 mA` `TPS2051C` VBUS) | UAC 1.0 & UAC 2.0 full-duplex audio (`FS`/`HS`, `48 kHz`, `16/24/32-bit`, hub-capable) |
| Console | USB Type-C | `GPIO24..25` (`FS_PHY1`) | USB Serial/JTAG | `/dev/ttyACM0` flash, logs, and `nam>` REPL |

### Pin Selection, Signal Integrity & Analog Feedback Cancellation

Sources: `ESP32-P4X-Function-EV-Board` User Guide, `esp32_p4_function_ev_board.c`, ESP32-P4 Technical Reference Manual & Datasheet, `M144_sch_moduleaudio_v10.pdf`, and Everest `ES8388` Datasheet.

1. **Conflict-Free GPIO Allocation**: `GPIO21..23` (`VDD_IO_0`, fixed `3.3 V`) and `GPIO32..33` (`VDD_IO_4`, fixed `3.3 V`) avoid strapping pins (`GPIO34..38`), UART0 (`GPIO37..38`), Pad JTAG (`GPIO2..5`), USB (`GPIO19..20`, `GPIO24..25`), ESP32-C6 SDIO/control (`GPIO6`, `GPIO14..18`, `GPIO54`), Ethernet RMII/MDIO (`GPIO28..31`, `GPIO34..35`, `GPIO49..52`), `LDO_VO4`-switched `VDD_IO_5` (`GPIO39..48`), onboard `ES8311` (`GPIO9..13`, `GPIO53`), and LCD control lines (`GPIO26..27`).
2. **External DuPont I2C/MCLK Crosstalk Mitigation**: On the `ES8388` QFN-28 package, Pin 1 (`MCLK`, `12.288 MHz`) is immediately adjacent to Pin 28 (`SDA`) and Pin 27 (`SCL`). Across jumper wires:
   - `board_audio_init_i2c()` enables internal pull-ups on `GPIO7/8` plus the 7-cycle (`175 ns` at `40 MHz` XTAL) hardware digital glitch filter on `I2C_NUM_1` via `i2c_ll_master_set_filter` (`bsp_i2c_init()` leaves `enable_internal_pullup = false` and `glitch_ignore_cnt = 0`). `display_init.c` probes `GT911` across both `0x5D` and backup `0x14` at `40 kHz` so capacitive touch operates reliably whether `M144`'s external `4.7 kOhm` pull-ups are attached or absent.
   - `es8388_audio` programs all initial `ES8388` registers *before* enabling `I2S_NUM_0` `MCLK`, configures `GPIO_DRIVE_CAP_0` (`5 mA`, `~75–85 ohm` on-die source termination) on `mclk`, `bclk`, `ws`, and `dout` to damp transmission-line ringing, and runs external audio I2C (`0x10`, `0x33`) at `50 kHz` with bounded 4-attempt retries.
3. **TRRS Sleeve-Return Microphonic Feedback Cancellation**: On `M144`, the 4-pole TRRS headset jack (`J2`) routes headphone sleeve return current (`I_L + I_R`) through `U6` (`FSUSB42MUX`, `~6.5 ohm` `R_ON`), which is AC-coupled via `C9` into `MIC_MONO_IN` (`ES8388 LIN1`). High-gain amp models (+40 to +60 dB gain) will oscillate through this electrical ground-return coupling unless mitigated:
   - `audio_module_set_mic_enabled(false)` (`0x00 = 0x00`) disconnects the `3.3 kOhm` `AUDIO_VDD` electret bias pull-up while keeping the `J1` TRS guitar input AC-coupled via `R9`/`C14` to `LIN1`.
   - `ES8388` input PGA runs at `0.0 dB` unity (`0x09 = 0x00`) with ALC disabled (`0x12 = 0x00`), `LOUT2`/`ROUT2` powered down (`0x04 = 0x30`), and `LOUT1`/`ROUT1` matched at `-9 dB` (`0x2E/0x2F = 0x18`).
   - `ES8388` `DACCONTROL6` (`0x1C = 0x18`, `DAC_INVR` + `ClickFree`) inverts `ROUT1` analog polarity by `180 deg` while ESP32-P4 transmits identical dual-mono PCM on Left and Right I2S slots in all modes (`active`, `bypass`, fallback). Stereo headphone drivers receive equal differential amplitude while sleeve currents cancel (`I_L + I_R = 0`), eliminating common-impedance feedback across `U6`.
4. **On-Chip LDO Lifecycle**: `LDO_VO3` (`2.5 V`) powers the MIPI-DSI D-PHY. `LDO_VO4` powers `SDMMC` Slot 0 (`VDD_IO_5`). `main/sdcard.c` calls `bsp_sdcard_unmount()` whenever `bsp_sdcard_mount()` fails so `LDO_VO4` is cleanly released and hot-inserted cards mount without requiring a reset.

---

## Signal Chain

Audio is captured from the left `ES8388` ADC channel (`LIN1`), processed in mono `float32` (`[-1.0, +1.0]` nominal) with `int16` `Xesppie` acceleration inside both 8-channel (`A2-Full`) and 3-channel (`A2-Lite`) WaveNets, and packed as dual-mono `int16` PCM to both `ES8388` DAC channels:

```text
ES8388 ADC (LIN1, 16-bit @ 48 kHz)
  -> Envelope Noise Gate (-80..-20 dB open threshold, -6 dB close hysteresis, 30 ms hold, exp release)
  -> Input Gain (-20..+20 dB)
  -> NAM Amplifier Engine (NAM-RISCV PIE int16: 8ch AoS A2-Full OR 3ch 8-frame SoA A2-Lite)
  -> Automatic Model Loudness Normalization (target -18.0 dBFS)
  -> Cabinet Impulse Response FIR (up to 1,024 taps = 21.33 ms, 0 dB passband normalized)
  -> 3-Band Tone Stack (esp_ae_eq: 100 Hz Low-Shelf, 800 Hz Peak Q=0.707, 3.2 kHz High-Shelf, Q27 32-bit)
  -> Output Trim (-20..+20 dB)
  -> Hard-Clip & Round-to-Nearest-Even (fcvt.w.s rne) -> Dual-Mono I2S TX -> ES8388 DAC
```

| Stage | Bypassable | Numeric Precision | Execution Core |
| --- | --- | --- | --- |
| **Noise Gate** | Yes (`gate on\|off`) | `float32` envelope + gain slew | Core 0 (`audio_task`) |
| **Input Gain** | `0.0 dB` unity default | `float32` (`noflash` inline FPU in `nam_amp_rt`) | Core 1 |
| **NAM Amp** | Unload (`model none`) or Master Bypass | `int16` + `64-bit QACC` (`NAM-RISCV PIE` `8ch` / `3ch`) + `float32` head | Core 1 `[0..32)` + Core 0 `[32..64)` |
| **Cabinet IR** | Yes (`ir on\|off` or `ir none`) | `float32` (`8x8` register-blocked FPU + `dsps_dotprod_f32_arp4`) | Core 1 `[0..32)` + Core 0 `[32..64)` |
| **3-Band EQ** | Yes (`eq on\|off`) | `int32` `Q27` (`+24 dB` internal headroom via `esp_ae_eq`) | Core 0 (`audio_task`) |
| **Output Trim** | `0.0 dB` unity default | `float32` -> `int16` (`fcvt.w.s rne`) | Core 0 (`audio_task`) |

Two full-chain bypass paths are supported:
- **CPU Digital Bypass (`bypass 1`)**: Copies captured left ADC samples directly to dual-mono I2S TX on Core 0 while keeping `IN`/`OUT` peak meters active.
- **Codec Analog Bypass (`hw_bypass 1`)**: Routes `ES8388` post-PGA analog input directly to the analog output mixer (`DACCONTROL17`/`DACCONTROL20`) for zero-conversion hardware verification.

---

## Dual-Core Real-Time Pipeline & Latency

### Task Topology

| Task | Core | Priority | Stack | Role |
| --- | --- | ---: | --- | --- |
| `nam_stage_b` | Core 1 | `22` | `12 KiB` Internal | Primary DSP worker: `NAM` forward pass + `Cabinet IR` convolution (`[0..32)` slice + orchestration) |
| `audio_task` | Core 0 | `19` | `8 KiB` Internal | `I2S_NUM_0` / `esp_timer` `48 kHz` block pacer, I/O router, Noise Gate, `[32..64)` slice helper, EQ, Trim |
| `usb_lib` / `uac_cls` / `uac2_cls` | Core 0 | `17` | `3 x 4 KiB` PSRAM | `OTG_HS` USB Host Library, UAC 1.0 & UAC 2.0 (`FS`/`HS`) isochronous URB completion/resubmission loops |
| `uac_rx` / `uac_tx` | Core 0 | `16` | `2 x 6 KiB` PSRAM | `16/24/32-bit` PCM pack/unpack + `TX_DONE`/`RX_DONE` streaming pumps feeding `L2MEM` SPSC rings |
| `esp_gsp` | Any (`-1`) | `6` | `32 KiB` PSRAM | AOT-compiled `ESP-GSP` RGB565 renderer (`Xesppie` + `PPA` + `esp_display_present` `TRIPLE_PARTIAL`) |
| `gt911_poll` | Core 0 | `6` | `3 KiB` PSRAM | `100 Hz` (`10 ms`) `GT911` `I2C1` poller with sub-frame tap latch and `1024x600` logical coordinate map |
| `hmi_worker` | Core 0 | `5` | `8 KiB` PSRAM | Application UI worker draining non-blocking GSP events, `30 Hz` telemetry/meters/marquee, and async setters |
| `uac_mgr` | Core 0 | `4` | `6 KiB` PSRAM | Async UAC 1.0 / 2.0 enumeration, `48 kHz` clock & alt selection, EP0 volume/mute, hot-unplug teardown |
| `model_worker` | Core 0 | `3` | `32 KiB` PSRAM | Async `.nam`/`.namb` parsing, `NAM-P4` scale calibration, `.p4cache` I/O, cooperative prewarm |
| `ir_worker` | Core 0 | `3` | `16 KiB` PSRAM | Async `.wav` decoding, `esp_ae_rate_cvt` resampling, passband normalization |
| `sd_worker` | Core 0 | `3` | `6 KiB` PSRAM | Background SDMMC Slot 0 mount, capacity probe, and `O(N)` RAM file-catalog refresh |
| `remote_worker` / `httpd` | Core 0 | `3` / `4` | `16 + 16 KiB` PSRAM | On-demand `Load State` coordinator & HTTP SoftAP uploader (`ESP32-C6` stopped during Play Mode) |
| `console_repl` | Core 0 | `2` | `8 KiB` Internal | Interactive `nam>` shell over USB Serial/JTAG |
| `nvs_flush` | Core 0 | `1` | `3 KiB` Internal | `400 ms` coalesced NVS writer for knob and switch changes |

Both FreeRTOS idle tasks are detached from the task watchdog (`idle_core_mask = 0`) so sustained DSP + 60 Hz UI rendering never triggers interrupt-context watchdog prints.

### Same-Period Dual-Core Work Stealing

Unlike multi-slot pipelines that introduce an extra `1.33 ms` block hop between cores, ESP-NAM completes the entire 64-frame DSP graph **within the same I2S block period**:

1. `audio_task` (Core 0) wakes from `esp_codec_dev_read`, runs the Noise Gate (`~0.01 ms`), posts the 64-frame buffer to `nam_stage_b` (Core 1), and immediately enters `wait_stage_b_and_help(s_wait_budget)`.
2. For every layer of `nam_riscv` (`23` layers + head, across both `8ch` and `3ch` PIE kernels) and the `1,024`-tap `cab_ir` convolver, `p4_parallel_runner` publishes the upper half-block `[32..64)` via a lock-free atomic state machine (`kSliceIdle -> kSliceReady -> kSliceClaimed -> kSliceIdle`) **before** Core 1 executes `[0..32)`, so Core 1 and Core 0 compute their 32-frame halves simultaneously.
3. If Core 0 is briefly preempted, Core 1 reclaims `[32..64)` via `compare_exchange_strong` if unclaimed so forward progress never deadlocks.
4. `s_wait_budget` is bounded to `15/16` of the block period (`500,000` cycles = `1.250 ms`), reserving `83 us` on Core 0 for `tone_eq` (`~20 us`), output trim, and `esp_codec_dev_write`. If a block ever exceeds `1.250 ms`, Core 0 falls back cleanly to gated dry audio for that block, increments `missed`, and Core 1 yields `2 ms` afterward so `ESP-GSP` (`prio 6`) and `hmi_worker` (`prio 5`) always stay responsive.

### End-to-End Latency Breakdown

| Contributor | Frames | Time @ 48 kHz | Notes |
| --- | --- | --- | --- |
| I2S RX + TX DMA (`BOARD_AUDIO_DMA_DESC = 2`) | `2 x 64` | `2.67 ms` | Synchronous same-period read -> DSP -> write (`0` extra pipeline hops) |
| `ES8388` ADC + DAC delta-sigma filters | `~29` | `0.60 ms` | Combined converter group delay |
| Cabinet IR & 3-Band EQ | `0` | `0.00 ms` | Causal direct-form FIR (`group_delay` stripped on resampled IRs) + minimum-phase biquads |
| **Total `I2S -> I2S` Latency** | — | **`3.27 ms`** | Verified in `stats` (`total_latency_ms 3.27`) |
| **Hybrid / `USB -> USB` Latency** | — | **`~9.0 .. 19.3 ms`** | `2 ms` USB ISOC URBs (`CONFIG_UAC_NUM_PACKETS_PER_URB=2`) + `5.33 ms` (`256f`) PI drift-locked SPSC rings |

### USB Host UAC 1.0 / UAC 2.0 & Cross-Clock Synchronization (`components/uac_audio`)

- **Dedicated `OTG_HS` PHY & Custom `DFIFO`**: Uses ESP32-P4's High-Speed UTMI controller (`pin49/50`, `1,024`-line = `4 KiB` hardware FIFO) with custom FIFO allocation (`rx = 384`, `nptx = 128`, `ptx = 384` lines -> `1,536 B` RX + `1,536 B` Periodic TX MPS capacity, exceeding both the `1,023 B` Full-Speed and `1,024 B` single-transaction High-Speed isochronous maximums in both directions simultaneously) while `USB Serial/JTAG` (`GPIO24/25`) and `EK79007` LCD (`GPIO26/27`) operate without conflict.
- **Dual-Standard Enumeration (`UAC 1.0` & `UAC 2.0`, `FS` & `HS`)**: Pre-filters `bInterfaceProtocol` (`0x00` vs `0x20`), dispatching `UAC 1.0` interfaces to `espressif/usb_host_uac` and `UAC 2.0` interfaces (`IAD` + `bcdADC == 0x0200`) to the taskless `uac2_host` client across both Full-Speed (`1 ms` frames) and High-Speed (`125 us` microframes, `16 / interval` packets per `2.0 ms` URB within HCD's `61`-QTD limit). For `UAC 2.0`, `uac2_host` walks `Terminal -> Clock Multiplier / Clock Selector -> Clock Source` (`0x0A`), verifies `SAM_FREQ` `RANGE`, configures `48,000 Hz` (`SET_CUR`) + `CLK_VALID` before `SET_INTERFACE`, and negotiates `32-bit` Feature Unit `VOLUME`/`MUTE` `RANGE`/`CUR`.
- **Format Negotiation & Full `float32` Precision**: Walks all alternate settings (hub-capable via `CONFIG_USB_HOST_HUBS_SUPPORTED=y`, up to `8ch` on FS and `16ch` on HS), selecting `48,000 Hz` Type-I PCM ranked `24-bit` (`3 B` packed or `4 B` MSB-aligned) -> `32-bit` (`4 B`) -> `16-bit` (`2 B`). `audio_task` feeds decoded `float32[64]` directly into `nam_amp_process_mono_f32`, preserving full `24/32-bit` ADC dynamic range ahead of high-gain amp models.
- **Async Feedback & PI Drift Resampler**: Decodes `UAC 2.0` explicit feedback IN endpoints (`4 B` `Q16.16` on HS, `3 B` `Q10.14` or `4 B` `Q16.16` on FS, clamping `bInterval <= 6`) and companion RX implicit feedback to pace variable TX packet sizes. When `I2S` (`ES8388`) is online and active on `IN` or `OUT`, `I2S_NUM_0` DMA paces `audio_task` (writing `0` to `ES8388` DAC when `OUT = USB`). When `I2S` is absent or both routes are `USB`, an `ESP_TIMER_ISR` pacer (`1333 + 1333 + 1334 = 4000 us` per `192` frames = exact `48,000.000 Hz`) drives `audio_task`. `1,024`-frame (`4 KiB`) `L2MEM` lock-free SPSC `float32` RX/TX rings absorb USB vs `1.333 ms` (`64f`) DSP framing with a PI fractional linear interpolator (`256`-frame = `5.33 ms` target fill, `+/- 2500 ppm` lock range).

---

## DSP Engines

### 1. Standalone `NAM-RISCV PIE` Engine (`components/nam_riscv`, `components/nam_amp`)

A self-contained ESP-IDF component (`CONFIG_SOC_CPU_HAS_PIE` / `SOC_CPU_HAS_PIE == 1` required, zero scalar fallback, zero external repository dependencies) implementing WaveNet A2 (`23` dilated `1D` convolution layers, kernel sizes `[6 x 14, 15, 15, 6 x 7]`, dilations `[1..239, 1..239, 1, 13, 1..239]`, `1x1` residual projections, `LeakyReLU(0.01)` activations, and a `16`-tap linear head) on 128-bit RISC-V **Processor Instruction Extensions (`Xesppie`)**:

- **Dual SIMD Data Layouts (`pie_a2_kernels.S`, `1,544` B in `.iram1`)**:
  - **`8ch A2-Full` (`12,146` weights, AoS 8-Channel SIMD)**: Packs all `8` channels of frame $t$ across `q0..q7` and `QACC` (`nam_riscv_a2_full_conv_leaky_slice` / `nam_riscv_a2_full_l1x1_residual_slice`), streaming dilated `8x8` taps and `1x1` matrices through `esp.vmulas.s16.qacc.ldbc.incp` (`100%` 8-lane utilization).
  - **`3ch A2-Lite` (`1,871` weights, SoA 8-Frame Planar SIMD)**: Stores layer history as `3` contiguous `int16` planes (`hist_plane[0..2][max_lookback + 64]`, `45.7 KiB` total) and batches `8` consecutive time frames `[f..f+7]` across all `8` lanes of `QACC` (`nam_riscv_a2_lite_conv_leaky_slice` / `nam_riscv_a2_lite_l1x1_residual_slice`, `4` groups per `32`-frame core slice, `100%` 8-lane utilization, avoiding `esp.lp.setup` due to `SOC_CPU_HAS_HWLOOP_STATE_BUG`).
- **Contiguous Cache-Aligned `L2MEM` Arenas & `linker.lf` (`noflash`)**:
  - **`param_arena` (`1` allocation, `128 B` aligned in `HP L2MEM`)**: Places `nam_riscv_model` (`alignas(128)`, with a dedicated `128 B` mutable `NamRiscvRtState` line isolated from `23 x 64 B` read-only `NamRiscvLayerParams` lines embedding `16 B`-aligned `mixin_w[8]` at `+48`) immediately ahead of all `64 B`-aligned quantized layer/head tensors in forward execution order (`28.0 KiB` total for `8ch`, `15.8 KiB` for `3ch`, `0` PSRAM bytes, `0` TLSF stride gaps).
  - **`state_arena` (`1` allocation, `128 B` aligned in `HP L2MEM`, with 3-stack fragmentation fallback)**: Packs all dual-core slice buffers (`full_lin_q`, `full_a_q`, `head_sum`, `head_out` `128 B` aligned; `lite_lin_q[0..2]`, `lite_a_q[0..2]` `64 B` aligned so frame `32` never shares an L1 cache line across cores) and `23` layer history rings (`129.6 KiB` for `8ch`, `51.6 KiB` for `3ch`).
  - **`linker.lf` `noflash` Isolation**: `components/nam_riscv/linker.lf` and `components/nam_amp/linker.lf` map `nam_riscv_rt` and `nam_amp_rt` (`noflash`) so 100% of hot `.text` (`.iram0.text`) and compiler-emitted `.rodata`/`.srodata` float literal pools (`.dram0.data`) reside in `HP L2MEM` while cold JSON/NAMB parsers and calibration stay in PSRAM XIP.
- **Per-Layer Dynamic Block Scaling**: Each layer $l \in [0, 22]$ calibrates independent `int16` scales $S_x[l]$ and $S_z[l]$ over a `6,400`-frame silence prewarm + `1,536`-frame multi-tone sweep (`0.04 .. 1.50` peak), targeting `28,000` peak `int16` utilization. Forward non-clipping shift bounds enforce `shift_z >= 2` and `shift_1x1 >= 2` when `LeakyReLU(0.01)` compresses negative biases.
- **`QACC` Bias & Residual Folding + Branchless `LeakyReLU(0.01)`**: Precomputed `64-bit` constants fold `bias + (1 << (shift - 1))` directly into `esp.ld.qacc.{l,h}.{l,h}.128.ip`, followed by hardware rounded saturating right-shift `esp.srcmb.s16.qacc` and 4-instruction vector `LeakyReLU(0.01)` (`esp.vmax.s16`, `esp.vmin.s16`, `esp.vmul.s16` with `2621 / 2^18` at `SAR = 18`, `esp.vadd.s16`).
- **Register-Blocked IEEE `float32` Output Head**: The 23 layer activations accumulate in `float32` (`head_sum`), and `run_head_slice_fixed<C>` in `nam_riscv_rt.cpp` (`noflash`) computes `8` output frames x `16` taps per channel using rotating FPU registers with zero `esp.lp.setup` loops and `8x` fewer `head_w_ch` loads.
- **Zero-Dependency Streaming `.nam` & `.namb` Loaders**: `nam_riscv_json.cpp` parses `.nam` v0.5–v0.7 (`WaveNet` and `SlimmableContainer`) directly from a PSRAM buffer, streaming `"weights"` via `strtof` with zero AST heap allocations (`~2.3x` faster than `nlohmann::json`). `nam_riscv_namb.cpp` parses `.namb` v1 binary A2 captures (`3ch` and `8ch`).
- **Boot Self-Test (`nam_riscv_self_test`)**: Verifies all four `8ch` and `3ch` `Xesppie` kernels (`max_lsb_diff = 0`), single-arena parameter contiguity, `128 B`/`64 B`/`16 B` cache/SIMD alignments, frame-`32` dual-core L1 isolation, and register-blocked head accuracy (`max_abs_err < 1e-5`) on silicon at boot.
- **Loudness Adapter (`components/nam_amp`)**: Sole caller of `nam_riscv_process`, applying `-18.0 dBFS` loudness normalization (`powf(10, (-18.0 - loudness_db) / 20)`).

#### `.p4cache` / `.lite.p4cache` Binary Format (`608` bytes, v4, little-endian)

Stored at `/sdcard/<model>.p4cache` (`8ch`) and `/sdcard/<model>.lite.p4cache` (`3ch`), allowing `SlimmableContainer` captures to switch `slim full` <-> `slim lite` in `~300–400 ms` without overwriting each other. Invalidated automatically if `magic`, `version`, `channels`, or IEEE 802.3 `CRC32` differs:

| Offset | Size (B) | Field | Description |
| ---: | ---: | --- | --- |
| `0` | `4` | `magic` | `0x4334504E` (`"NP4C"`) |
| `4` | `4` | `version` | Format version (`4`) |
| `8` | `4` | `channels` | Active A2 channel count (`3` or `8`) |
| `12` | `4` | `weights_crc32` | IEEE 802.3 CRC32 over raw `float32` weights (`1,871` or `12,146` floats) |
| `16` | `4` | `rms_error` | Measured float-vs-PIE RMS error over validation sweep (`< 1e-3`) |
| `20` | `92` | `mx[23]` | Calibrated peak input excursion per layer (`float32[23]`) |
| `112` | `92` | `mz[23]` | Calibrated peak pre-activation excursion per layer (`float32[23]`) |
| `204` | `368` | `prewarm_hist[23][8]` | Settled zero-input `int16` history vector per layer (`[0..channels-1]`) |
| `572` | `32` | `prewarm_head[8]` | Settled zero-input `float32` head history vector (`[0..channels-1]`) |
| `604` | `4` | `reserved` | Explicit reserved field (`0`, total `608` bytes) |

### 2. Zero-Latency `.wav` Cabinet IR Convolver (`components/cab_ir`)

- **Standalone WAV Decoding & Stereo Policy**: Built-in `load_wav_ir_mono` decodes RIFF/WAVE `16/24/32-bit PCM` and `32-bit IEEE float` (including `WAVE_FORMAT_EXTENSIBLE`), reading only the prefix frames needed for `CAB_IR_MAX_TAPS` and selecting channel 0 (`Left`) on stereo IRs to avoid multi-mic comb filtering.
- **Anti-Aliased Resampling (`esp_ae_rate_cvt`)**: When `wav_sample_rate_hz != 48000`, `cab_ir` opens `esp_ae_rate_cvt` (`ESP_AE_BIT32`, `complexity = 3`), probes a `128`-sample unit impulse to measure and strip the exact polyphase filter group delay (preserving `0.00 ms` added latency), and scales taps by `src_rate / dst_rate` to compensate for changed convolution tap density. Exotic non-standard rates fall back to Catmull-Rom cubic interpolation.
- **Truncation & Passband Unity Normalization**: Taps beyond `1,024` (`21.33 ms`) receive a smooth `64`-tap (`1.33 ms`) raised-cosine fade-out. Before reversing taps, `cab_ir` evaluates $|H(e^{j\omega})|$ across `32` log-spaced guitar passband frequencies (`120 Hz .. 3200 Hz`) and normalizes RMS passband gain to `0.0 dB` (clamped to `[-24, +24 dB]`), preventing volume jumps or clipping across disparate IR packs.
- **Dual-Core `8x8` Rotating-Register Float Kernel**: In `IRAM`, `cab_ir_convolve_slice` computes `8` consecutive output frames x `8` taps per inner iteration using `17` hardware FPU registers (`acc0..acc7`, rotating `x0..x7`, `h`) with zero stack spills and zero `fmv.s` register moves (`1.28` instructions/MAC), split across Core 1 (`[0..32)`) and Core 0 (`[32..64)`) on separate `128`-byte L2 cache lines (`dsps_dotprod_f32_arp4` handles any non-multiple-of-8 tail). Verified at boot by `cab_ir_self_test()` (`max_abs_err < 1e-4`).

### 3. 3-Band Tone Stack (`components/tone_eq`)

Wraps `espressif/esp_audio_effects` `esp_ae_eq` (`48 kHz`, mono, `ESP_AE_BIT32`):
- **Bands**: `Bass` = `100 Hz` `ESP_AE_EQ_FILTER_LOW_SHELF` (`Q = 0.707`), `Middle` = `800 Hz` `ESP_AE_EQ_FILTER_PEAK` (`Q = 0.707`), `Treble` = `3200 Hz` `ESP_AE_EQ_FILTER_HIGH_SHELF` (`Q = 0.707`). Dials `0.0 .. 10.0` map linearly to `-12.0 .. +12.0 dB` (`5.0` = `0.0 dB` flat).
- **`+24 dB` Internal Headroom**: Samples enter `esp_ae_eq_process` at `Q27` (`134,217,728.0f` inside signed `int32_t`), providing `16x` (`+24 dB`) headroom above `0 dBFS` so simultaneous `+12 dB` boosts across bands never clip intermediate biquad stages.
- **Lock-Free Updates**: UI/CLI threads write atomic dial values and bump `s_eq_gen`; Core 0 applies `esp_ae_eq_set_filter_para` synchronously at block boundaries so `esp_ae_eq` state is never mutated concurrently across cores.

---

## Memory Architecture & Configuration

### ESP32-P4 Memory Hierarchy

| Region | Address / Size | Usage & Hardware Constraints |
| --- | --- | --- |
| **HP `L2MEM` SRAM** | `0x4FF00000` (`768 KB` total, `256 KB` L2 cache + `~512 KB` SRAM) | `.iram1` hot kernels, FreeRTOS/ISR/audio stacks, `NAM-P4 PIE` histories & weights, `cab_ir` buffers, `esp_display_present` `TRIPLE_PARTIAL` partition buffer, `I2S` & `SDMMC` DMA. Accessible to 128-bit `Xesppie` vector loads and GDMA. |
| **LP `RTCRAM` & `SPM`** | `0x50108000` (`32 KB`), `0x30100000` (`8 KB`) | Tagged `MALLOC_CAP_INTERNAL` by ESP-IDF **without** `MALLOC_CAP_DMA`. **Inaccessible** to 128-bit HP PIE vector loads and `SDMMC` DMA. Excluded from all DSP allocations by requiring `MALLOC_CAP_INTERNAL \| MALLOC_CAP_DMA \| MALLOC_CAP_8BIT`. |
| **Hex PSRAM (`32 MB`)** | External `250 MHz` (`128 B` L2 cache line) | Application `.text`/`.rodata` (`XIP`, including AOT `bundle.gspb`), `3 x 1.2 MB` MIPI-DSI DPI framebuffers (`73.7 MB/s` scanout), `ESP-GSP` scene/glyph/image pools, `/sdcard` filename catalogs, `.nam` JSON buffers & temporary float calibration arrays, NVS cache, `esp_gsp` / `hmi_worker` / `gt911_poll` / `model_worker` / `ir_worker` / `sd_worker` stacks. |

### Internal `L2MEM` Allocation Budget (`NAM-RISCV PIE` + `1,024`-Tap Cab IR)

| Consumer | Size (approx.) | Notes |
| --- | ---: | --- |
| `nam_riscv` `8ch` (`A2-Full`) `param_arena` + `state_arena` | `157.6 KiB` | `28.0 KiB` contiguous `64 B`-aligned params + `129.6 KiB` `128 B`-aligned state (`2` blocks, `0` PSRAM spill) |
| *(or)* `nam_riscv` `3ch` (`A2-Lite`) `param_arena` + `state_arena` | `67.4 KiB` | `15.8 KiB` contiguous `64 B`-aligned params + `51.6 KiB` `128 B`-aligned state (`2` blocks, `0` PSRAM spill) |
| `esp_display_present` `TRIPLE_PARTIAL` strip (`1024 x 14 x 2 B`) | `28.0 KiB` | Single `L2MEM` partition buffer blitted via `DMA2D` across `3` PSRAM DPI buffers |
| `audio_task` (`8 KiB`) + `nam_stage_b` (`12 KiB`) stacks | `20.0 KiB` | Internal SRAM for deterministic interrupt/context latency |
| `cab_ir` `1,024`-tap `h_rev` + `x_hist` + `y_work` | `8.5 KiB` | `128`-byte cache-line aligned (`[0..31]` / `[32..64)` false-sharing free) |
| `uac_audio` RX + TX `float32` SPSC rings (`2 x 1,024f`) | `8.0 KiB` | Lock-free cross-clock `L2MEM` rings (`+ ~14 KiB` HCD/UAC DMA URBs when active) |
| Enforced `SDMMC` DMA reserve (`kDmaReserveBytes`) | `>= 24.0 KiB` | Guarantees 512-byte DMA bounce buffers for `/sdcard` reads/writes |
| Remaining free `L2MEM` DMA headroom (`8ch` / `3ch`) | `~83 KiB` / `~173 KiB` | Verified on silicon (`121.3 KiB` / `211.1 KiB` total internal free) |

When switching models or IRs, `model_store` and `ir_store` hold the audio pipeline via `s_swap_mutex` and **free the previous instance before allocating the next**, preventing peak `L2MEM` overlap.

### Flash Partitions (`partitions.csv` at offset `0x10000`) & NVS Keys

| Partition / Namespace | Offset / Key | Size / Type | Purpose |
| --- | --- | --- | --- |
| `nvs` | `0x11000` | `24 KiB` | Persistent user state (`nam` namespace) |
| `phy_init` | `0x17000` | `4 KiB` | RF/PHY calibration data |
| `factory` | `0x20000` | `8 MiB` | Application image (`esp-nam.bin` `~1.48 MiB`, `82%` free; `-865.6 KiB` vs `NAM Core` build) |
| NVS `nam/model`, `nam/ir` | string | `<= 127 B` | Active `.nam`/`.namb` model and `.wav` Cabinet IR filenames |
| NVS `in_gain_t`, `out_trim_t`, `gate_*`, `eq_*`, `ir_en`, `slim_v5` | `i32` / `u8` | Coalesced | Persisted `400 ms` after the last knob/switch touch by `nvs_flush` |
| NVS `in_route`, `out_route`, `usb_in_ch`, `usb_vol` | `u8` | Coalesced | Persisted `I2S`/`USB` routing preferences, USB input channel (`1`/`2`), and USB volume (`0..100`) |

### Pinned `sdkconfig.defaults` Settings

| Setting | Value | Rationale |
| --- | --- | --- |
| `CONFIG_ESP32P4_REV_MIN_301` | `y` | Targets ESP32-P4 silicon revision `v3.1+` (`v3.2` on EV-Board) |
| `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_400` | `y` | Full `400 MHz` HP RISC-V clock (`533,333` cycles per `1.333 ms` block) |
| `CONFIG_SPIRAM_SPEED_250M` & `CONFIG_SPIRAM_XIP_FROM_PSRAM` | `y` | Executes cold `.text`/`.rodata` from `250 MHz` Hex PSRAM so NVS flash commits never stall instruction fetch |
| `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL` | `64` | Routes `ESP-GSP` pools, JSON buffers, and STL containers (> 64 B) to `32 MB` PSRAM while preserving `L2MEM` DMA for DSP |
| `CONFIG_ESP_GSP_RENDER_TASK_STACK_PSRAM` | `y` | Allocates `ESP-GSP` render and decode worker stacks in Hex PSRAM, saving `32 KiB` internal `L2MEM` |
| `CONFIG_CACHE_L2_CACHE_256KB` & `LINE_128B` | `y` | Maximizes L2 hit rate and burst throughput for Hex PSRAM + DPI DMA |
| `CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM` | `y` | Places `esp_gsp`, `hmi_worker`, `gt911_poll`, `usb_audio`, `model_worker`, `ir_worker`, and `sd_worker` stacks in PSRAM |
| `CONFIG_ESP_SYSTEM_MEMPROT` | `n` | Disabled to avoid an ESP-IDF `v6.2-dev` `cpu_region_protect.c` PMP entry OR-mask fault on `SW_CPU_RESET` |
| `CONFIG_BSP_LCD_DPI_BUFFER_NUMS` & `USE_DMA2D` | `3`, `y` | Tear-free MIPI-DSI scanout with hardware `DMA2D` asynchronous copy |
| `CONFIG_USB_HOST_CONTROL_TRANSFER_MAX_SIZE` & `HUBS_SUPPORTED` | `1024`, `y` | Enumerates composite USB audio/MIDI/HID descriptors and external/internal USB 2.0 hubs |
| `CONFIG_UAC_FREQ_NUM_MAX` & `NUM_PACKETS_PER_URB` | `10`, `2` | Retains up to 10 discrete UAC alt sample rates (`48 kHz`) and runs `2 ms` low-latency ISOC URBs |

### Compile-Time Feature & DSP Capability Kconfigs (`main/Kconfig.projbuild`)

Under `ESP-NAM Configuration`, every peripheral interface and DSP stage can be enabled, disabled, or capped at compile time to scale across custom boards and future ESP32 SoCs while keeping full `ESP32-P4` functionality enabled by default:

| Kconfig Symbol | Default | Depends On | Resource / Architectural Impact When Disabled |
| --- | --- | --- | --- |
| `CONFIG_ESP_NAM_UI` | `y` | `IDF_TARGET_ESP32P4` | Omits `main/hmi/*` and `gsp_add_bundle()`, freeing `~3.6 MB` PSRAM DPI buffers, `28 KiB` `L2MEM` strip, and `esp_gsp` + `hmi_worker` + `gt911_poll` tasks |
| `CONFIG_ESP_NAM_CONSOLE` | `y` | — | Omits `main/console.cpp` and the `8 KiB` internal SRAM `console_repl` task |
| `CONFIG_ESP_NAM_CODEC` | `y` | `IDF_TARGET_ESP32P4` | Omits `es8388_audio` / `I2S0` transport and `hw_bypass`; locks routing to `USB` (or `48 kHz` `esp_timer` pacer) |
| `CONFIG_ESP_NAM_M144_CTRL` | `y` | `ESP_NAM_CODEC` | Omits `audio_module` (`STM32G030` `0x33` electret bias & jack controller) for standalone `ES8388` boards |
| `CONFIG_ESP_NAM_USB_AUDIO` | `y` | `SOC_USB_OTG_SUPPORTED` | Omits `uac_audio` & `main/usb_audio.c`, freeing 6 USB tasks (`30 KiB` PSRAM stacks) and `8 KiB` `L2MEM` SPSC rings |
| `CONFIG_ESP_NAM_SDCARD` | `y` | `IDF_TARGET_ESP32P4` | Omits `main/sdcard.c` (`sd_worker` and `SDMMC` Slot 0 mount) |
| `CONFIG_ESP_NAM_REMOTE_LOAD` | `y` | `IDF_TARGET_ESP32P4 && ESP_NAM_SDCARD` | Omits `components/web_loader`, `main/remote_load.cpp`, `esp_wifi_remote`/`esp_hosted` SoftAP stack, and Gear screen `Web Load` control |
| `CONFIG_ESP_NAM_NOISE_GATE` | `y` | — | Bypasses Core 0 input envelope noise gate; disables `Threshold` / `Noise Gate` controls |
| `CONFIG_ESP_NAM_CAB_IR` | `y` | — | Omits `cab_ir` & `main/ir_store.cpp`, freeing `~8.5 KiB` `L2MEM` FIR buffers and the `16 KiB` `ir_worker` task |
| `CONFIG_ESP_NAM_CAB_IR_MAX_TAPS` | `1024` | `ESP_NAM_CAB_IR` | Caps FIR length (`128..2048`, aligned to 8 taps) to scale CPU cycles and `L2MEM` footprint |
| `CONFIG_ESP_NAM_TONE_EQ` | `y` | — | Omits `tone_eq` (`esp_ae_eq`); disables `Bass`/`Middle`/`Treble` knobs and `EQ` switch |

---

## Layering, Module Catalog & Registry Decisions

### Layering Rules

1. Dependencies point strictly one way: `main/` (application) -> `components/` & managed components (libraries). Zero external git submodules are used.
2. Components under `components/` accept pins, sample rates, and buffers as parameters; they never include `main/` headers, hardcode board GPIOs, or spawn FreeRTOS tasks.
3. `components/nam_amp` is the sole caller of `nam_riscv_process`.
4. `components/nam_riscv` enforces `CONFIG_SOC_CPU_HAS_PIE` (`SOC_CPU_HAS_PIE == 1`) with no scalar fallback and zero dependencies on `NeuralAmpModelerCore`, `nam-binary-loader`, `Eigen`, or `nlohmann/json`.

### Module Catalog

| Module | Layer | Path | Responsibility |
| --- | --- | --- | --- |
| `nam_riscv` | library | `components/nam_riscv` | Standalone RISC-V `Xesppie` (`SOC_CPU_HAS_PIE`) `8ch` AoS & `3ch` SoA WaveNet A2 engine, calibrator, streaming `.nam`/`.namb` loaders |
| `nam_amp` | library | `components/nam_amp` | Sole caller of `nam_riscv_process`, buffer reset, `-18 dBFS` loudness gain |
| `cab_ir` | library | `components/cab_ir` | Standalone `.wav` loader, `esp_ae_rate_cvt` resampler, passband normalizer, dual-core `1,024`-tap FIR |
| `tone_eq` | library | `components/tone_eq` | 3-band `100 / 800 / 3200 Hz` biquad equalizer wrapping `esp_ae_eq` (`Q27` `int32`) |
| `es8388_audio` | library | `components/es8388_audio` | `ES8388` probe + full-duplex `I2S` setup, `5 mA` pad damping, `180°` sleeve cancellation, `hw_bypass` |
| `audio_module` | library | `components/audio_module` | `M144` `STM32G030` (`0x33`) mic pull-up control and headphone jack detection |
| `uac_audio` | library | `components/uac_audio` | Taskless `OTG_HS` + UAC 1.0 / 2.0 (`FS`/`HS`, `48 kHz`, `16/24/32-bit`) engine, `L2MEM` SPSC rings, PI drift resampler |
| `web_loader` | library | `components/web_loader` | Callback-driven `esp_http_server` (`PSRAM` stack) + embedded drag-and-drop SPA for `.nam`/`.namb`/`.wav` management |
| `main` / `board_audio` | app | `main/main.cpp`, `main/board_audio.c` | Codec-optional boot, `J1` pin map, `I2C1` pull-ups + `175 ns` HW glitch filter |
| `usb_audio` | app | `main/usb_audio.{h,c}` | Owns `usb_lib`, `uac_cls`, `uac2_cls`, `uac_rx`, `uac_tx`, and `uac_mgr` FreeRTOS tasks on Core 0 (PSRAM stacks) |
| `audio_task` | app | `main/audio_task.cpp` | Dual-core real-time pipeline, `I2S`/`USB` I/O router, `esp_timer` fallback pacer, Gate, EQ, Trim |
| `model_store` / `ir_store` | app | `main/model_store.cpp`, `main/ir_store.cpp` | Async `/sdcard` scanners/loaders, `.p4cache` & `.lite.p4cache` persistence, NVS `nam/model` & `nam/ir` |
| `remote_load` | app | `main/remote_load.{h,cpp}` | On-demand `Load State` coordinator, lazy `ESP32-C6` SoftAP (`192.168.4.1`), PSRAM-to-`/sdcard` atomic commits, event log |
| `dsp_settings` / `sdcard` | app | `main/dsp_settings.c`, `main/sdcard.c` | `400 ms` debounced NVS settings writer; mutex-guarded SDMMC Slot 0 manager |
| `display_init` / `ui_core` / `ui` | app | `main/hmi/*`, `scenes/*`, `pc/*` | `esp_display_present` MIPI-DSI + `100 Hz` `GT911` logical mapper, AOT `1024x600` `ESP-GSP` RGB565 scene, non-blocking `hmi_worker`, and PC `sim_bridge` simulator |
| `console` | app | `main/console.cpp` | USB Serial/JTAG `nam>` REPL and `stats` diagnostics |

### ESP Component Registry Decisions

- **Adopted**:
  - `espressif/esp32_p4_function_ev_board_noglib` (`5.2.*`): Shared `I2C_NUM_1`, 4-bit `SDMMC` Slot 0 + `LDO_VO4`, `EK79007` MIPI-DSI + `LDO_VO3`, and `GT911` touch.
  - `espressif/esp_codec_dev` (`~1.5`): `ES8388` register codec abstraction and `I2S_NUM_0` full-duplex transport.
  - `espressif/esp-dsp` (`^1.8.2`): ESP32-P4 `_arp4` float dot-product (`dsps_dotprod_f32_arp4`) for non-multiple-of-8 `cab_ir` tails.
  - `espressif/esp_audio_effects` (`^1.4.5`): Hardware-optimized `esp_ae_eq` biquad cascade and `esp_ae_rate_cvt` polyphase sample-rate converter.
  - `espressif/esp-gsp` (`^1.10.4`) & `espressif/esp_display_present` (`^1.2.3`): Ahead-of-time compiled JSON/SVG/font UI bundle (`Xesppie` + `PPA` accelerated RGB565 rendering), `TRIPLE_PARTIAL` MIPI-DSI presentation, and native host `sim_bridge` preview.
  - `espressif/usb` (`^1.6.1`) & `espressif/usb_host_uac` (`^1.5.0`): Official `OTG_HS` USB Host Library (with hub support and custom `DFIFO` sizing) and UAC 1.0 isochronous audio class driver (`subframe_size`-aware `16/24/32-bit` PCM).
  - `espressif/esp_wifi_remote` (`>=0.10,<2.0`) & `espressif/esp_hosted` (`~2`): Official `ESP32-P4` -> onboard `ESP32-C6-MINI-1` (`SDMMC Slot 1`) SoftAP transport used exclusively inside the on-demand `Load State`.
- **Rejected**:
  - `NimBLE` BLE GATT file transfer (`Option 1`): Companion `ESP32-C6` lacks Classic BT SPP (`BR/EDR`), BLE 5.0 GATT is `10..20x` slower (`~60..100 KB/s`), cannot self-host an upload UI without an external app/HTTPS page, and Web Bluetooth is unsupported on iOS Safari.
  - `averyy/usb_host_uac2` (`0.2.0`): Targets `esp32s3` Full-Speed (`1 ms` frames) only and rejects `125 us` High-Speed microframe endpoints on `OTG_HS`.
  - `bsp_audio_init` / `bsp_audio_codec_*`: Targets the onboard mono `ES8311` (`I2S_NUM_1`) and `NS4150B` speaker PA rather than external stereo `M144` `ES8388` on `J1`.
  - `espp/audio`: Pulls an unnecessary C++ framework where `esp_codec_dev` provides direct codec access.
  - `espressif/esp-nn`: Image-oriented int8 CNN kernels lacking dilated WaveNet residual/head primitives.

---

## Touchscreen HMI & ESP-GSP Runtime Contracts

- **Declarative JSON Bundle & BSP Boundary**: `scenes/main.json` and `scenes/components/*.json` compile ahead-of-time via `gspc` into a single `1024x600` `RGB565` `bundle.gspb` (`~139 KiB` with baked `Montserrat-Medium` GFB glyph packs and compiled vector SVG icons). `main/hmi/display_init.c` owns `EK79007` MIPI-DSI timing, `ESP_DISPLAY_PRESENT_MODE_AUTO` (`TRIPLE_PARTIAL` across `3` PSRAM DPI buffers + one `28 KiB` `L2MEM` strip), physical rotation (`ROTATE_0`), and `GT911` `100 Hz` polling + `1024x600` logical coordinate mapping (`< 1 us` cached reads via `tp->read_data` / `tp->get_xy`).
- **Non-Blocking Callbacks & `hmi_worker` Application Task**: Framework callbacks (`esp_gsp_on_event`, `esp_gsp_set_pointer_observer`, `esp_gsp_canvas_draw_cb_t`, `esp_gsp_list_bind_cb_t`) never block, allocate, or touch VFS/NVS/heap metadata; they push compact commands to a lock-free SPSC ring waking `hmi_worker` (Core 0, prio 5, PSRAM stack). `hmi_worker` owns product state, `30 Hz` telemetry/meters/circular-marquee stepping, double-buffered PSRAM file catalog snapshots, and asynchronous generated `gsp_main_*_set_*()` submissions (`esp_gsp_flush()` is reserved strictly for `ui_stop()` teardown after halting external producers).
- **Canvas Peak Meters, Hybrid Rotary Knobs & PC Simulator (`pc/`)**: `IN`/`OUT` peak meters render 24 rounded RGB565 segments via `esp_gsp_canvas_set_draw_cb` with sub-rectangle `esp_gsp_canvas_invalidate_dirty()` updates, while `FPS` is sampled over a `1 s` window from `esp_gsp_frame_count()` deltas. Portable `main/hmi/ui_core.c` compiles unchanged into both ESP32-P4 firmware and the native PC `sim_bridge` target (`./scripts/preview_ui.sh --browser` or `--screenshots`).
- **Safe Engine Hot-Swap (`s_swap_mutex`)**: Loading or clearing either a `.nam` model (`model_worker`) or a `.wav` Cabinet IR (`ir_worker`) acquires `s_swap_mutex`, raises `s_hold`, waits until both `s_stage_a_busy` and `s_stage_b_busy` clear (`<= 1.33 ms`, while `audio_task` outputs clean dry PCM), swaps pointers and resets filter delay lines, resets cycle counters, and releases `s_hold`.
- **On-Demand Web SoftAP Remote `Load State` (`components/web_loader`, `main/remote_load`)**:
  - **Play Mode Isolation**: `esp_wifi_init()` is deferred until the user enters `Load State` (`Web Load` button in Gear screen `settings_modal` or `nam> remote on`). In Play Mode, `ESP32-C6` SoftAP and `httpd` are stopped (`0` `SDMMC Slot 1` ISRs, `0%` CPU overhead, `0` RF TX rail noise).
  - **`L2MEM` Handoff & `SDHOST` Contention Avoidance**: Entering `Load State` unloads the `157.6 KiB` `nam_riscv` `L2MEM` arena (keeping click-free dry passthrough) to give `esp_hosted` SDIO ample DMA headroom (`CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y`, cold `.text` kept in PSRAM XIP). Because `SDMMC Slot 0` (`/sdcard`) and `Slot 1` (`ESP32-C6`) share one `SDHOST` controller mutex, uploads buffer completely in `32 MB` Hex PSRAM (`<= 4 MiB`), validate in RAM (`nam_riscv_inspect_buffer` / `cab_ir_inspect_wav_buffer`), and then commit sequentially to `/sdcard/_upload.tmp` -> `fsync` -> `rename()`, followed by idle `.p4cache`/`.lite.p4cache` pre-calibration. SoftAP DHCP (`192.168.4.1`) omits Router/DNS options (`3`/`6`) so phones retain 4G/5G connectivity while uploading.

---

## Silicon Performance & Real-Time Rules

Measured on **`ESP32-P4X-Function-EV-Board` (`ESP32-P4` rev `v3.2` @ `400 MHz`)** with `1024x600` 60 Hz MIPI-DSI active (`533,333` cycles = `1.333 ms` block budget):

| Configuration (`64` frames @ `48 kHz`) | Engine / Precision | Mean Cycles | Mean Time | Peak Time | Accuracy vs Float | Missed Blocks |
| --- | --- | ---: | ---: | ---: | --- | ---: |
| **8ch `A2-Full` (historical float baseline)** | `float32` (PSRAM, 1 core) | `3,900,021` | `9.750 ms` | `9.81 ms` | Reference | Over budget |
| **8ch `A2-Full` (`NAM-RISCV PIE`)** | `int16 Xesppie` AoS (`L2MEM`, 2 cores) | `385,492` | **`0.964 ms`** | `0.992 ms` | `RMS 1.46e-4 .. 1.75e-4` | **`0`** (`10.12x` speedup) |
| **3ch `A2-Lite` (historical `A2LiteP4` float)** | `float32` (`L2MEM`, 2 cores) | `249,666` | `0.624 ms` | `0.721 ms` | Reference | `0` |
| **3ch `A2-Lite` (`NAM-RISCV PIE`)** | `int16 Xesppie` SoA (`L2MEM`, 2 cores) | `140,291` | **`0.351 ms`** | `0.387 ms` | `RMS 6.7e-5` (`-83.5 dB`) | **`0`** (`4.50x` vs NAM Core) |
| **Cabinet IR (`1,024` taps = `21.3 ms`)** | `float32` (`L2MEM`, 2 cores) | `~49,100` | **`~0.123 ms`** | `~0.13 ms` | `max_err < 1e-5` | **`0`** |
| **Full Chain (`3ch PIE + 1,024-tap IR + EQ`)** | `Xesppie` + `float32` + `Q27` | `190,226` | **`0.476 ms`** | `0.512 ms` | Studio transparent | **`0`** (`3.27 ms` I2S latency) |
| **Full Chain (`8ch PIE + 1,024-tap IR + EQ`)** | `Xesppie` + `float32` + `Q27` | `434,607` | **`1.087 ms`** | `1.115 ms` | Studio transparent | **`0`** (`3.27 ms` I2S latency) |

### Real-Time Audio Path Invariants

Inside `audio_task` and `nam_stage_b` (`1.333 ms` deadline):
1. **No** dynamic memory allocation (`malloc`, `new`, `std::vector` resize).
2. **No** I2C transactions, VFS/SDMMC access, or NVS flash calls.
3. **No** `ESP_LOG*`, `printf`, or UART/USB-CDC writes.
4. **No** UI/GSP command queue calls or synchronization fences.
5. **No** transcendental `log10f` calls on the audio thread (linear gains are precomputed on setter calls; dBFS conversion runs in UI/CLI readers).
