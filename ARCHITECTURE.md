# Architecture

## Purpose

ESP-IDF firmware that runs Neural Amp Modeler (`NAM Core`) on an **ESP32-P4X-Function-EV-Board** (ESP32-P4 chip revision v3.2, 400 MHz dual-core RISC-V, 32 MB 250 MHz Hex PSRAM) with an external **M5Stack Module Audio** (`SKU: M144`, `ES8388` codec + `STM32G030F6P6` MCU) over header `J1` and a **7-inch 1024x600 MIPI-DSI Touchscreen** (`EK79007` + `GT911`). Audio runs at 48 kHz in 64-frame blocks (`1.333 ms` period). End-to-end latency target is `<= 5.0 ms`.

### Current Milestone State (M7 — Complete)

Complete real-time guitar amp + cabinet + tone-stack signal chain on ESP32-P4: Noise Gate + Input Gain -> 8-channel `A2-Full` `NAM-P4 PIE` (`components/nam_p4` `Xesppie` 128-bit RISC-V SIMD + `/sdcard/<file>.p4cache`) or two-core float `NAM Core` (`3ch` A2-Lite, `LSTM`, `ConvNet`, `Linear`) -> zero-latency `.wav` Cabinet IR FIR convolution (`components/cab_ir`, up to `1024` taps = `21.33 ms` in HP `L2MEM` SRAM, automatic `esp_ae_rate_cvt` polyphase resampling to `48 kHz`, `0 dB` passband loudness normalization, dual-core 8x8 rotating-register FPU + `dsps_dotprod_f32_arp4`) -> 3-band parametric tone stack (`components/tone_eq` `esp_ae_eq`: `100 Hz` Low-Shelf, `800 Hz` Peaking `Q=0.707`, `3200 Hz` High-Shelf) -> Output Trim, paired with the complete `1024x600` `ESP-NAM` touchscreen HMI (6 rotary knobs, `Noise Gate` & `EQ` switches, `NAM` & `CAB IR` selector bars + `/sdcard` modals, and Settings/Telemetry Gear Modal).

## Hardware

| Signal | `J1` Pin / Bus | ESP32-P4 GPIO / Rail | Peripheral Pin | Device / Role |
| --- | --- | --- | --- | --- |
| Audio 3.3 V | `J1` Pin 1 | `3V3` | `M144` M-Bus Pin 12 | Powers `ES8388` (`AUDIO_VDD`) and `STM32G030` |
| Audio GND | `J1` Pin 6 | `GND` | `M144` M-Bus Pin 1 | Common ground |
| I2C SDA | `J1` Pin 3 | `GPIO7` (`BSP_I2C_SDA`) | `M144` M-Bus Pin 17 + DSI Touch | `I2C_NUM_1`: `ES8388` `0x10`, `STM32G030` `0x33`, `GT911` `0x5D`/`0x14` |
| I2C SCL | `J1` Pin 5 | `GPIO8` (`BSP_I2C_SCL`) | `M144` M-Bus Pin 18 + DSI Touch | Shared `I2C_NUM_1` bus |
| I2S MCLK | `J1` Pin 7 | `GPIO23` | `M144` M-Bus Pin 22 | `I2S_NUM_0` master, `12.288 MHz` (`S1` = Config B) |
| I2S BCK | `J1` Pin 11 | `GPIO21` | `M144` M-Bus Pin 24 | `1.536 MHz` (`S1` = Config B) |
| I2S WS | `J1` Pin 12 | `GPIO22` | `M144` M-Bus Pin 21 | `48 kHz` |
| I2S DOUT | `J1` Pin 26 | `GPIO32` | `M144` M-Bus Pin 23 | ESP32-P4 TX to `ES8388 DSDIN` |
| I2S DIN | `J1` Pin 29 | `GPIO33` | `M144` M-Bus Pin 26 | `ES8388 ASDOUT` to ESP32-P4 RX |
| LCD PWM | `J1` Pin 31 | `GPIO26` (`BSP_LCD_BACKLIGHT`) | LCD Adapter `J6` `PWM` | 7-inch LCD LEDC backlight |
| LCD RST | `J1` Pin 38 | `GPIO27` (`BSP_LCD_RST`) | LCD Adapter `J6` `RST_LCD` | `EK79007` panel reset |
| MIPI-DSI | Onboard FPC | Dedicated 2-lane DSI + `LDO_VO3` | LCD Adapter `J3` | `1024x600` @ 60 Hz RGB565 (`DMA2D`) |
| MicroSD | Onboard Slot | `GPIO39..44` + `LDO_VO4` | SDMMC Slot 0 (4-bit) | High-speed FATFS at `/sdcard` |

### Pin Selection & Power Domain Notes

Source: `ESP32-P4X-Function-EV-Board` User Guide, `esp32_p4_function_ev_board.c`, ESP32-P4 Datasheet, `M144_sch_moduleaudio_v10.pdf`, and Everest `ES8388` Datasheet.

- `GPIO21..23` (`VDD_IO_0`, 3.3 V) and `GPIO32..33` (`VDD_IO_4`, 3.3 V) avoid strapping pins (`GPIO34..38`), UART0 (`GPIO37..38`), Pad JTAG (`GPIO2..5`), USB (`GPIO19..20`, `GPIO24..25`), ESP32-C6 (`GPIO6`, `GPIO14..18`, `GPIO54`), Ethernet (`GPIO28..31`, `GPIO34..35`, `GPIO49..52`), `LDO_VO4`-powered `VDD_IO_5` (`GPIO39..48`), onboard `ES8311` (`GPIO9..13`, `GPIO53`), and LCD lines (`GPIO26..27`).
- External jumper-wire I2C hardening: `board_audio_init_i2c()` enables the 7-cycle (`175 ns` at `40 MHz` XTAL) hardware digital glitch filter on `I2C_NUM_1` (`bsp_i2c_init()` leaves `glitch_ignore_cnt = 0`). `es8388_audio` and `audio_module` run external `M144` I2C devices (`0x10`, `0x33`) at `50 kHz` with 4-attempt bounded retries, program `ES8388` registers before enabling `12.288 MHz` `MCLK`, and set `GPIO_DRIVE_CAP_0` (`5 mA`, ~75-85 ohm source termination) on `I2S_NUM_0` output pads (`mclk`, `bclk`, `ws`, `dout`) to damp transmission-line ringing into `ES8388` Pin 1 (`MCLK`, adjacent to Pin 27/28 `SCL`/`SDA`).
- `M144` + `ES8388` Sleeve-Return Feedback Cancellation: `M144` register `0x00 = 0x00` disables the `3.3 kOhm` `AUDIO_VDD` electret pull-up (`J1` stays AC-coupled via `R9`/`C14` to `LIN1`), `ES8388` PGA runs at `0 dB` unity (`0x09 = 0x00`, ALC off `0x12 = 0x00`), `LOUT1`/`ROUT1` are matched at `-9 dB` (`0x2E/0x2F = 0x18`, `LOUT2`/`ROUT2` off `0x04 = 0x30`), and `DACCONTROL6 = 0x18` (`DAC_INVR` + `ClickFree`) inverts `ROUT1` `180 deg` while both I2S TX slots carry identical dual-mono PCM so `I_L + I_R == 0` cancels voltage drop across the `U6` (`FSUSB42MUX`) TRRS sleeve switch.
- `LDO_VO3` powers the MIPI-DSI D-PHY (`2500 mV` inside `bsp_display_new_with_handles`). `LDO_VO4` powers SDMMC Slot 0 (`VDD_IO_5`, `GPIO39..44`). `main/sdcard.c` calls `bsp_sdcard_unmount()` whenever `bsp_sdcard_mount()` fails so `LDO_VO4` is released and subsequent card insertions mount cleanly without reboot.

## Layering

Dependency points from the application (`main/`) to libraries (`components/` and managed components) only.

A library takes pins, rates, and buffers as arguments. It does not embed a board pin map, a model choice, a console, or a FreeRTOS task.

`main/` may include library headers. Libraries do not include `main/` headers.

Submodules under `third_party/` stay unmodified except the authorized 2-line v0.6.0 fix in `third_party/nam-binary-loader/namb/get_dsp_namb.cpp` (`#include <NAM/wavenet/model.h>`, `head_dilation = 1`).

## Registry decisions

### Adopt

- `espressif/esp32_p4_function_ev_board_noglib` `5.2.*`. Shared `I2C_NUM_1` bus (`GPIO7`/`GPIO8`), 4-bit SDMMC Slot 0 (`bsp_sdcard_mount`), `EK79007` 1024x600 MIPI-DSI (`bsp_display_new_with_handles`), and `GT911` capacitive touch (`bsp_touch_new`).
- `espressif/esp_codec_dev` `~1.5`. `ES8388` `0x10` control and `I2S_NUM_0` full-duplex DMA.
- `espressif/esp-dsp` `^1.8.2`. ESP32-P4 `_arp4` float dot-product (`dsps_dotprod_f32_arp4`) and `dsps_mulc_f32`.
- `espressif/esp_audio_effects` `^1.4.5`. ESP32-P4 hardware-optimized `esp_ae_eq` 3-band biquad tone stack (`ESP_AE_BIT32`, `Q27` internal headroom) and `esp_ae_rate_cvt` (`ESP_AE_BIT32`, `complexity = 3`) for resampling non-`48 kHz` `.wav` Cabinet IRs on load.
- `lvgl/lvgl` `^9.6.0~1` and `espressif/esp_lvgl_adapter` `^0.8.0`. Thread-safe MIPI-DSI double-partial buffer rendering (`DMA2D`) and `GT911` touch polling on Core 1 at priority `5` (stack in PSRAM).

### Reject

- `espressif/m5stack_core_s3`. Targets `esp32s3` only.
- `bsp_audio_init`, `bsp_audio_codec_speaker_init`, `bsp_audio_codec_microphone_init`. Drives onboard mono `ES8311` (`I2S_NUM_1`) and `NS4150B` PA, not external stereo `ES8388`.
- `espp/audio` `Es8388Codec`. Pulls `espp` C++ framework; `esp_codec_dev` covers full-duplex directly.
- `espressif/esp-nn`. Quantized CNN kernels without a WaveNet dilated-stack implementation.
- No registry component implements the `M144` `STM32G030` register protocol at `0x33`.

## Module catalog

| Module | Layer | Path | Role | Must not |
| --- | --- | --- | --- | --- |
| `nam_core` | submodule | `third_party/NeuralAmpModelerCore` | Upstream NeuralAmpModelerCore sources. | Live under `components/`. |
| `nam-binary-loader` | submodule | `third_party/nam-binary-loader` | `.namb` binary loader (`get_dsp_namb`). | Live under `components/`. |
| `nam` | library | `components/nam` | Compiles all `NAM Core` architectures + `nam_file.cpp`/`wav.cpp` (`WHOLE_ARCHIVE` for `ConfigParserRegistry`). | Embed a model, start a task, touch GPIO. |
| `namb` | library | `components/namb` | `.namb` parser + A2 detector (`dsps_dotprod_f32`). | FreeRTOS headers, board pins. |
| `nam_amp` | library | `components/nam_amp` | Sole caller of `nam::DSP::process` (`nam_amp_prepare`, `nam_amp_process`, `nam_amp_process_f32`). | Start a task, touch GPIO. |
| `nam_p4` | library | `components/nam_p4` | ESP32-P4 128-bit RISC-V PIE (`Xesppie`) `int16` 8-channel `A2-Full` engine (`p4_a2_kernels.S`), calibrator, and `nam_p4_self_test()`. | Include FreeRTOS/VFS/board headers. |
| `cab_ir` | library | `components/cab_ir` | Board-agnostic `.wav` Cabinet IR loader (`NAM/wav.cpp` + `esp_ae_rate_cvt`), passband normalizer, dual-core `1024`-tap float FIR convolver, and `cab_ir_self_test()`. | Embed board pins, start a task. |
| `tone_eq` | library | `components/tone_eq` | Board-agnostic 3-band post-NAM tone stack wrapping `esp_ae_eq` (`100 Hz` Low-Shelf, `800 Hz` Peak, `3200 Hz` High-Shelf, `Q27` `int32`). | Embed board pins, start a task. |
| `audio_module` | library | `components/audio_module` | `M144` `STM32G030` (`0x33`) mic/jack configuration and headphone detect (`50 kHz` + retry). | Write `ES8388` registers. |
| `es8388_audio` | library | `components/es8388_audio` | Board-agnostic `ES8388` + full-duplex `I2S` open, `5 mA` pad termination, and `hw_bypass`. | Embed board pins. |
| `esp32_p4_function_ev_board_noglib` | registry | managed | `I2C_NUM_1`, 4-bit SDMMC Slot 0, `EK79007` MIPI-DSI, `GT911` touch. | `bsp_audio_*`. |
| `esp_lvgl_adapter` + `lvgl` | registry | managed | LVGL v9 worker task (Core 1, prio 5, PSRAM stack), DSI flush, touch input. | Preempt `audio_task`. |
| `esp_codec_dev` | registry | managed | `ES8388` `0x10` control and `I2S_NUM_0` DMA read/write. | Be called inside `DSP::process`. |
| `esp-dsp` | registry | managed | ESP32-P4 `_arp4` DSP kernels. | Replace NAM topology. |
| `esp_audio_effects` | registry | managed | ESP32-P4 biquad cascade (`esp_ae_eq`) and sample-rate converter (`esp_ae_rate_cvt`). | Be mutated concurrently across tasks. |
| `main` | application | `main/main.cpp` | Boot, `M144` setup, audio start, `sdcard_init`, `model_store_init`, `ir_store_init`, HMI init, console. | Call `DSP::process`. |
| `board_audio` | application | `main/board_audio.c` | `J1` `I2S_NUM_0` pin map, `I2C_NUM_1` `175 ns` HW glitch filter, and `hw_bypass` wrapper. | Call `bsp_audio_init`. |
| `audio_task` | application | `main/audio_task.cpp` | Core 0 prio 19 I2S + Gate + 3-Band EQ + Trim, Core 1 prio 22 `nam_stage_b` (`NAM + Cab IR`), mutex-guarded hold/swap. | Call `DSP::process` directly. |
| `dsp_settings` | application | `main/dsp_settings.c` | Debounced (`400 ms`, prio 1) NVS persistence for `gain`, `outgain`, `gate`, `eq`, `ir_en`, and `slim`. | Preempt `audio_task` or `LVGL`. |
| `sdcard` | application | `main/sdcard.c` | Thread-safe SDMMC Slot 0 mount/unmount recovery, `sd_worker` probe task, `sd` report. | Run on `audio_task`. |
| `display_init` | application | `main/hmi/display_init.c` | `EK79007` MIPI-DSI + `GT911` touch registration on `esp_lvgl_adapter`. | Reinitialize `I2C_NUM_1`. |
| `ui` | application | `main/hmi/ui.cpp` | `1024x600` `ESP-NAM` HMI (6 rotary knobs, Gate & EQ switches, meters, NAM & IR bars, `/sdcard` browser & Settings modals). | Perform VFS I/O in LVGL timer. |
| `console` | application | `main/console.cpp` | USB Serial/JTAG REPL (`gain`, `outgain`, `gate`, `eq`, `slim`, `models`, `model`, `irs`, `ir`, `bypass`, `hw_bypass`, `stats`, `sd`). | Block `audio_task`. |
| `model_store` | application | `main/model_store.cpp` | Async `model_worker` (`nam_p4` 8ch auto-dispatch, `.p4cache` I/O, `SlimmableContainer` selector, NVS `nam/model`). | Call `DSP::process` directly. |
| `ir_store` | application | `main/ir_store.cpp` | Async `ir_worker` (`/sdcard/*.wav` scan/load via `cab_ir`, `cab_ir_self_test()`, NVS `nam/ir`). | Block `audio_task`. |

## Interaction

- Boot (`M7`): `app_main` initializes NVS, restores persisted Gain/Gate/EQ/IR-Enable/Slim (`slim = 1.0` 8ch default, `eq = on` flat `5.0/5.0/5.0` default, `ir_en = 1` default) via `dsp_settings_init()`, initializes hardened `I2C_NUM_1`, `audio_module`, and `board_audio`, starts `audio_task` (Core 0, prio 19) and `nam_stage_b` (Core 1, prio 22) with concurrent dual-core slice runners registered for `nam_p4`, `a2_esp_s3`, and `cab_ir`, runs `nam_p4_self_test()` and `cab_ir_self_test()`, restores NVS `nam/model` and `nam/ir` asynchronously, brings up the `ESP-NAM` HMI, and starts `nam>`.
- Zero-Latency `.wav` Cabinet IR Convolution (`cab_ir` + `ir_store`): `cab_ir_load_wav` decodes `16/24/32-bit PCM` and `32-bit IEEE float` RIFF/WAVE files via `nam::detail::load_wav_ir` (taking channel 0 on stereo IRs to avoid dual-mic phase comb). When `wav_sample_rate_hz != 48000`, `cab_ir` resamples to `48 kHz` via `esp_ae_rate_cvt` (`ESP_AE_BIT32`, `complexity = 3`), automatically probing and stripping the polyphase resampler's exact group-delay offset on a unit impulse and applying `(src_rate / dst_rate)` integration-density compensation (`NAM/linear.cpp:69`). Taps are capped at `1024` (`21.33 ms`, with a 64-tap raised-cosine tail fade when truncating longer files), normalized across 32 log-spaced guitar passband frequencies (`120..3200 Hz`) to `0 dB` RMS unity, reversed, and placed into `~8.5 KiB` of `128`-byte-aligned HP `L2MEM` SRAM (`MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT`). At runtime, `cab_ir_process_f32` executes an `IRAM_ATTR` 8-frame x 8-tap rotating-register IEEE `float32` FIR kernel (`+ dsps_dotprod_f32_arp4` tail) split concurrently across Core 1 (`[0..32)`) and Core 0 (`[32..64)`) on separate `128`-byte L2 cache lines (`~0.11 ms` for `1024` taps, zero quantization noise, zero added latency).
- Post-Cab 3-Band EQ (`tone_eq`): `nam_stage_b` outputs mono `float[64]` (`NAM + Cab IR`). On Core 0 inside `audio_task`, `tone_eq` converts `float[-1..+1]` to `Q27` `int32_t` (`+24 dB` internal headroom so simultaneous `+12 dB` boosts never clip inside intermediate biquad stages), runs `esp_ae_eq_process` (`100 Hz` Low-Shelf, `800 Hz` Peaking `Q=0.707`, `3200 Hz` High-Shelf), converts back to `float`, applies `output_trim_lin` (`Output` knob), and packs dual-mono I2S frames.
- `NAM-P4 PIE` (`Xesppie`) Engine & `.p4cache`: Derived cleanly from MIT `NeuralAmpModelerCore` A2 equations. Each of the 23 dilated `8x8` WaveNet layers calibrates independent `15-bit` input (`Sx[li]`) and pre-activation (`Sz[li]`) scales against a multi-tone dynamic sweep (`0.04..1.50`), folding `conv_bias + rounding` and `l1x1_bias + residual_rescale` directly into the `8 x 64-bit` `QACC` hardware accumulators (`esp.ld.qacc.*`, `esp.vmulas.s16.qacc.ldbc.incp`, `esp.srcmb.s16.qacc ..., 1`) followed by a 4-cycle branchless SIMD `LeakyReLU(0.01)` (`esp.vmax.s16`, `esp.vmin.s16`, `esp.vmul.s16`, `esp.vadd.s16`) in internal `IRAM` over `~175 KiB` of internal L2MEM SRAM. The 16-tap output head executes in IEEE `float32` via `dsps_dotprod_f32_arp4`. First load writes `/sdcard/<file>.p4cache` (magic `'NP4C'`, version `3`, IEEE `CRC32` of weights, `mx[23]`, `mz[23]`, steady-state prewarm vectors, and measured float-vs-PIE `rms_error` `~1e-4 .. 2e-4`); subsequent loads restore `.p4cache` without recalibrating.
- Dual-Core Execution & Silicon Benchmarks (`400 MHz` ESP32-P4 rev v3.2): `nam_p4` (`8ch` `A2-Full`), `A2EspS3Model<3>` (`3ch` `A2-Lite`), and `cab_ir` (`1024`-tap FIR) split every 64-frame pass concurrently across Core 1 (`[0..32)`) and Core 0 (`[32..64)` via `wait_stage_b_and_help`), completing inside the same `1.333 ms` I2S period (`total_latency_ms = 3.27 ms`). Measured `8ch` `NAM-P4 PIE`: `cycles_mean = 402,426` (`1.006 ms`, `9.69x` faster than the `3,900,021`-cycle / `9.75 ms` float baseline), `rms_error = 0.000146..0.000177`, `missed = 0`, `output_nam = 1`.
- Bidirectional HMI & Debounced NVS: Touching `Input`, `Threshold`, `Bass`, `Middle`, `Treble`, `Output`, `Noise Gate`, `EQ`, or `CAB IR` updates `audio_task` atomics immediately and schedules a `400 ms` coalesced NVS commit on `nvs_flush` (Core 0, prio 1). Console `gain`, `outgain`, `gate`, `eq`, `slim`, `model`, `ir`, and `bypass` commands update the touchscreen on the next 30 Hz timer tick.

```mermaid
flowchart LR
    guitar[TRS Guitar In] --> es8388["M144 ES8388 (0x10)"]
    es8388 <-->|"I2S0 64f @ 48kHz"| audioTask["audio_task: Gate + 3-Band EQ + Trim (Core 0, prio 19)"]
    audioTask <-->|"Same-period <=1.25ms"| stageB["nam_stage_b: nam_p4/nam_amp + cab_ir (Core 1, prio 22)"]
    audioTask --> es8388
    es8388 --> phones[TRRS Stereo Headphones]

    sdSlot["SDMMC Slot 0 (/sdcard)"] <-->|".nam / .namb"| modelWorker["model_worker (Core 0, prio 3)"]
    sdSlot <-->|".wav"| irWorker["ir_worker (Core 0, prio 3)"]
    nvs["NVS (nam/*)"] <--> modelWorker
    nvs <--> irWorker
    nvs <--> nvsFlush["nvs_flush (Core 0, prio 1)"]
    gt911["GT911 Touch (I2C1 GPIO7/8)"] --> lvglTask["ESP-NAM LVGL v9 HMI (Core 1, prio 5)"]
    lvglTask -->|"MIPI-DSI DMA2D"| lcd["7-inch 1024x600 LCD"]
    lvglTask <-->|"Atomics: Gain, Out, Gate, EQ, IR, Bypass"| audioTask
    lvglTask -.->|"Debounced 400ms"| nvsFlush
    lvglTask -.->|"Load / Step / Slim"| modelWorker
    lvglTask -.->|"Load / Step / Clear"| irWorker
    modelWorker -->|"s_swap_mutex"| stageB
    irWorker -->|"s_swap_mutex"| stageB
```

## Real-time rules

Inside the 64-frame audio path: no heap allocation, no I2C transactions, no logging, no SD card access, no LVGL lock acquisition, and no `log10f`. `LVGL` (`prio 5`) and `sd_worker` (`prio 3`) run strictly below `audio_task` (`prio 19`) and `nam_stage_b` (`prio 22`).
