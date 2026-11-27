# Architecture

## Purpose

ESP-IDF firmware that runs Neural Amp Modeler (`NAM Core`) on an **ESP32-P4X-Function-EV-Board** (ESP32-P4 chip revision v3.2, 400 MHz dual-core RISC-V, 32 MB 250 MHz Hex PSRAM) with an external **M5Stack Module Audio** (`SKU: M144`, `ES8388` codec + `STM32G030F6P6` MCU) over header `J1` and a **7-inch 1024x600 MIPI-DSI Touchscreen** (`EK79007` + `GT911`). Audio runs at 48 kHz in 64-frame blocks (`1.333 ms` period). End-to-end latency target is `<= 5.0 ms`.

### Current Milestone State (M4)

Live two-core float `NAM Core` execution (`A2FastModel<3>` Lite/Nano, `LSTM`, `ConvNet`, `Linear`, and baseline float `A2FastModel<8>` benchmarked with non-stalling dry fallback when over budget), pre-model envelope Noise Gate, Input Gain, automatic `-18 dBFS` loudness normalization + Output Gain trim, debounced NVS persistence (`dsp_settings`), and the `1024x600` LVGL v9 `ESP-NAM` HMI with **Input**, **Threshold**, and **Output** blue-halo rotary arc knobs (double-tap reset to defaults), **Noise Gate** switch, **Active/Bypass** toggle, 24-LED `IN`/`OUT` peak meters, and **NAM Model Selector Bar** (including `3ch LITE` / `8ch FULL` `SlimmableContainer` toggle). Subsequent milestones add ESP32-P4 RISC-V PIE (`Xesppie`) real-time 8-channel `A2-Full` + Settings modal (M5), 3-band `esp_ae_eq` + EQ knobs (M6), and `.wav` Cabinet IR convolution + IR bar (M7).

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
- `lvgl/lvgl` `^9.6.0~1` and `espressif/esp_lvgl_adapter` `^0.8.0`. Thread-safe MIPI-DSI triple-partial buffer rendering (`DMA2D`) and `GT911` touch polling on Core 1 at priority `5` (stack in PSRAM).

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
| `nam_amp` | library | `components/nam_amp` | Sole caller of `nam::DSP::process` (`nam_amp_prepare` cooperative prewarm + `nam_amp_process`). | Start a task, touch GPIO. |
| `audio_module` | library | `components/audio_module` | `M144` `STM32G030` (`0x33`) mic/jack configuration and headphone detect (`50 kHz` + retry). | Write `ES8388` registers. |
| `es8388_audio` | library | `components/es8388_audio` | Board-agnostic `ES8388` + full-duplex `I2S` open, `5 mA` pad termination, and `hw_bypass`. | Embed board pins. |
| `esp32_p4_function_ev_board_noglib` | registry | managed | `I2C_NUM_1`, 4-bit SDMMC Slot 0, `EK79007` MIPI-DSI, `GT911` touch. | `bsp_audio_*`. |
| `esp_lvgl_adapter` + `lvgl` | registry | managed | LVGL v9 worker task (Core 1, prio 5, PSRAM stack), DSI flush, touch input. | Preempt `audio_task`. |
| `esp_codec_dev` | registry | managed | `ES8388` `0x10` control and `I2S_NUM_0` DMA read/write. | Be called inside `DSP::process`. |
| `esp-dsp` | registry | managed | ESP32-P4 `_arp4` DSP kernels. | Replace NAM topology. |
| `main` | application | `main/main.cpp` | Boot, `M144` setup, audio start, `sdcard_init`, `model_store_init`, HMI init, console. | Call `DSP::process`. |
| `board_audio` | application | `main/board_audio.c` | `J1` `I2S_NUM_0` pin map, `I2C_NUM_1` `175 ns` HW glitch filter, and `hw_bypass` wrapper. | Call `bsp_audio_init`. |
| `audio_task` | application | `main/audio_task.cpp` | Core 0 prio 19 I2S + Gate, Core 1 prio 22 `nam_stage_b` float DSP, non-stalling budget guard, peak/cycle atomics. | Call `DSP::process` directly. |
| `dsp_settings` | application | `main/dsp_settings.c` | Debounced (`400 ms`, prio 1) NVS persistence for `gain`, `outgain`, `gate`, and `slim`. | Preempt `audio_task` or `LVGL`. |
| `sdcard` | application | `main/sdcard.c` | Thread-safe SDMMC Slot 0 mount/unmount recovery, `sd_worker` probe task, `sd` report. | Run on `audio_task`. |
| `display_init` | application | `main/hmi/display_init.c` | `EK79007` MIPI-DSI + `GT911` touch registration on `esp_lvgl_adapter`. | Reinitialize `I2C_NUM_1`. |
| `ui` | application | `main/hmi/ui.cpp` | `1024x600` `ESP-NAM` HMI (Input/Threshold/Output knobs with double-tap reset, Gate switch, meters, NAM bar). | Perform VFS I/O in LVGL timer. |
| `console` | application | `main/console.cpp` | USB Serial/JTAG REPL (`gain`, `outgain`, `gate`, `slim`, `models`, `model`, `bypass`, `hw_bypass`, `stats`, `sd`). | Block `audio_task`. |
| `model_store` | application | `main/model_store.cpp` | Async `model_worker` (`.nam`/`.namb` loader, `SlimmableModel` size selector, live DSP handoff, NVS `nam/model`). | Call `DSP::process` directly. |

## Interaction

- Boot (`M4`): `app_main` initializes NVS, restores persisted Gain/Gate/Slim settings via `dsp_settings_init()`, initializes hardened `I2C_NUM_1`, `audio_module` (`0x33`), and `board_audio` (`0x10` `ES8388` on `I2S_NUM_0`), starts `audio_task` (Core 0, prio 19) and `nam_stage_b` (Core 1, prio 22), starts `sd_worker` and `model_worker` (which restores NVS `nam/model`, applies `slim`, publishes `s_live` via `audio_task_release_nam`, and clears `bypass`), brings up the `ESP-NAM` HMI, and starts `nam>`.
- Two-Core Live Float Execution & Over-Budget Guard: On each 64-frame (`1.333 ms`, `533,333`-cycle) period, `audio_task` on Core 0 applies the pre-model envelope Noise Gate (`stage_a_cycles`). If `nam_stage_b` on Core 1 is idle, `audio_task` dispatches `nam_amp_process` and assists concurrently with `[32..64)` frame slices via `nam::namb_set_parallel_fn` while waiting up to `7/8` of the period (`466,666` cycles = `1.167 ms`). 3-channel A2 `.nam` models (`A2EspS3Model<3>`) keep weights, 23 layer history rings, and `IRAM_ATTR` kernels in internal SRAM and execute `[0..32)` on Core 1 concurrently with `[32..64)` on Core 0 (`cycles_mean = 250,243` / `0.63 ms` at `400 MHz`, `total_latency_ms = 3.27 ms`, `output_nam = 1`, `missed = 0`). Over-budget float models (`slim full` 8-channel `A2FastModel<8>` measured at `3,900,021` cycles / `9.75 ms` in PSRAM) never stall Core 0: `audio_task` outputs gated dry audio on schedule (`io_errors = 0`, `missed++`), while `nam_stage_b` records silicon cycles and yields `2 ms` so `LVGL` on Core 1 stays responsive.
- Bidirectional HMI & Debounced NVS: Touching `Input`, `Threshold`, `Output`, or `Noise Gate` updates `audio_task` atomics immediately and schedules a `400 ms` coalesced NVS commit on `nvs_flush` (Core 0, prio 1). Console `gain`, `outgain`, `gate`, `slim`, and `bypass` commands update the touchscreen on the next 30 Hz timer tick.

```mermaid
flowchart LR
    guitar[TRS Guitar In] --> es8388["M144 ES8388 (0x10)"]
    es8388 <-->|"I2S0 64f @ 48kHz"| audioTask["audio_task: Gate (Core 0, prio 19)"]
    audioTask <-->|"Same-period <=1.17ms"| stageB["nam_stage_b: nam_amp_process (Core 1, prio 22)"]
    audioTask --> es8388
    es8388 --> phones[TRRS Stereo Headphones]

    sdSlot["SDMMC Slot 0 (/sdcard)"] <-->|".nam / .namb"| modelWorker["model_worker (Core 0, prio 3)"]
    nvs["NVS (nam/*)"] <--> modelWorker
    nvs <--> nvsFlush["nvs_flush (Core 0, prio 1)"]
    gt911["GT911 Touch (I2C1 GPIO7/8)"] --> lvglTask["ESP-NAM LVGL v9 HMI (Core 1, prio 5)"]
    lvglTask -->|"MIPI-DSI DMA2D"| lcd["7-inch 1024x600 LCD"]
    lvglTask <-->|"Atomics: Gain, Out, Gate, Bypass"| audioTask
    lvglTask -.->|"Debounced 400ms"| nvsFlush
    lvglTask -.->|"Load / Step / Slim"| modelWorker
    modelWorker -->|"audio_task_release_nam"| stageB
```

## Real-time rules

Inside the 64-frame audio path: no heap allocation, no I2C transactions, no logging, no SD card access, no LVGL lock acquisition, and no `log10f`. `LVGL` (`prio 5`) and `sd_worker` (`prio 3`) run strictly below `audio_task` (`prio 19`) and `nam_stage_b` (`prio 22`).
