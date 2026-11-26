# Architecture

## Purpose

ESP-IDF firmware that runs Neural Amp Modeler (`NAM Core`) on an **ESP32-P4X-Function-EV-Board** (ESP32-P4 chip revision v3.2, 400 MHz dual-core RISC-V, 32 MB 250 MHz Hex PSRAM) connected to an external **M5Stack Module Audio** (`SKU: M144`, `ES8388` codec + `STM32G030F6P6` MCU) over header `J1`. Audio runs at 48 kHz in 64-frame blocks (`1.333 ms` period). End-to-end latency target is `<= 5.0 ms`.

### Current Milestone State (M1)

Target port and full-duplex audio bypass on `ESP32-P4X-Function-EV-Board` validated over USB Serial/JTAG (`nam>` console). Subsequent milestones add microSD + 1024x600 `GATEWAY` LVGL v9 HMI shell (M2), `.nam` loading (M3), live float `NAM Core` execution (M4), ESP32-P4 RISC-V PIE (`Xesppie`) real-time `A2-Full` acceleration (M5), 3-band `esp_ae_eq` equalizer (M6), and `.wav` Cabinet IR convolution (M7).

## Hardware

| Signal | `J1` Pin | ESP32-P4 GPIO / Rail | `M144` M-Bus Pin | Device / Role |
| --- | --- | --- | --- | --- |
| Power | 1 | `3V3` | 12 (`SYS_3.3V`) | Powers `ES8388` (`AUDIO_VDD`) and `STM32G030` |
| Ground | 6 | `GND` | 1 (`GND`) | Common reference |
| I2C SDA | 3 | `GPIO7` (`BSP_I2C_SDA`) | 17 (`BUS_SDA`) | `I2C_NUM_1`: `ES8388` `0x10`, `STM32G030` `0x33` |
| I2C SCL | 5 | `GPIO8` (`BSP_I2C_SCL`) | 18 (`BUS_SCL`) | Shared with onboard `ES8311` `0x18` and `GT911` `0x5D`/`0x14` |
| I2S MCLK | 7 | `GPIO23` | 22 (`I2S_MCLK`) | `I2S_NUM_0` master, `256 * 48 kHz = 12.288 MHz` (`S1` = Config B) |
| I2S BCK | 11 | `GPIO21` | 24 (`I2S_SCLK`) | `1.536 MHz` (`S1` = Config B) |
| I2S WS | 12 | `GPIO22` | 21 (`I2S_LRCK`) | `48 kHz` |
| I2S DOUT | 26 | `GPIO32` | 23 (`I2S_OUT`) | ESP32-P4 TX to `ES8388 DSDIN` |
| I2S DIN | 29 | `GPIO33` | 26 (`I2S_IN`) | `ES8388 ASDOUT` to ESP32-P4 RX |

### Pin Selection Constraints

Source: `ESP32-P4X-Function-EV-Board` User Guide (`J1` table), `espressif/esp32_p4_function_ev_board_noglib` `esp32_p4_function_ev_board.h`, ESP32-P4 Datasheet Section 2.2/2.3.5/3, and `M144_sch_moduleaudio_v10.pdf`.

- `GPIO21`, `GPIO22`, `GPIO23` (`VDD_IO_0`, 3.3 V) and `GPIO32`, `GPIO33` (`VDD_IO_4`, 3.3 V) are unrestricted Priority-2 HP GPIO Matrix pins.
- Avoids strapping pins (`GPIO34..38`), UART0 (`GPIO37..38`), Pad JTAG (`GPIO2..5`), USB FS OTG (`GPIO19..20`), USB Serial/JTAG (`GPIO24..25`), ESP32-C6 SDIO/control (`GPIO6`, `GPIO14..18`, `GPIO54`), Ethernet IP101GR RMII/MDIO/RST (`GPIO28..31`, `GPIO34..35`, `GPIO49..52`), `LDO_VO4`-switched `VDD_IO_5` SDMMC bank (`GPIO39..48`), onboard `ES8311` (`I2S_NUM_1` `GPIO9..13`, PA `GPIO53`), and 7-inch LCD control lines (`GPIO26` PWM on `J1` pin 31, `GPIO27` RST on `J1` pin 38).
- Module MCU registers (`0x33`): `0x00` = 1 enables TRS input jack bias/path; `0x10` = 1 (National) grounds the TRRS ring for a 3-pole stereo TRS headphone plug; `0x11` = 0 disables the headset mic; `0x20` reads headphone insertion status.

## Layering

Dependency points from the application (`main/`) to libraries (`components/` and managed components) only.

A library takes pins, rates, and buffers as arguments. It does not embed a board pin map, a model choice, a console, or a FreeRTOS task.

`main/` may include library headers. Libraries do not include `main/` headers.

Submodules under `third_party/` stay unmodified except the authorized 2-line v0.6.0 fix in `third_party/nam-binary-loader/namb/get_dsp_namb.cpp` (`#include <NAM/wavenet/model.h>`, `head_dilation = 1`).

## Registry decisions

### Adopt

- `espressif/esp32_p4_function_ev_board_noglib` `5.2.*`. Provides `bsp_i2c_init` / `bsp_i2c_get_handle` (`GPIO7` SDA, `GPIO8` SCL on `I2C_NUM_1`), plus SDMMC Slot 0 (`LDO_VO4`) and MIPI-DSI / GT911 display hooks for subsequent milestones.
- `espressif/esp_codec_dev` `~1.5`, pulled publicly by the BSP. Drives `ES8388` (`ES8388_CODEC_DEFAULT_ADDR` `0x20` 8-bit = `0x10` 7-bit) via `audio_codec_new_i2c_ctrl` and full-duplex `I2S_NUM_0` DMA via `audio_codec_new_i2s_data`.
- `espressif/esp-dsp` `^1.8.2`. Provides ESP32-P4 RISC-V `_arp4` float dot-product kernels (`dsps_dotprod_f32` -> `dsps_dotprod_f32_arp4`) and `dsps_mulc_f32`.

### Reject

- `espressif/m5stack_core_s3`. Targets `esp32s3` only; replaced by `esp32_p4_function_ev_board_noglib`.
- `bsp_audio_init`, `bsp_audio_codec_speaker_init`, `bsp_audio_codec_microphone_init`. Those drive the onboard mono `ES8311` (`I2S_NUM_1`, `GPIO9..13`) and `NS4150B` speaker PA (`GPIO53`), not the external stereo `ES8388` on `M144`.
- `espp/audio` `Es8388Codec`. Playback-oriented wrapper pulling the `espp` framework; `esp_codec_dev` handles full-duplex ES8388 directly.
- `espressif/esp-nn`. Quantized CNN kernels without a WaveNet dilated-stack implementation.
- No registry component implements the `M144` `STM32G030` register protocol at `0x33`.

## Module catalog

| Module | Layer | Path | Role | Must not |
| --- | --- | --- | --- | --- |
| `nam_core` | submodule | `third_party/NeuralAmpModelerCore` | Upstream NeuralAmpModelerCore sources. | Live under `components/`. |
| `nam-binary-loader` | submodule | `third_party/nam-binary-loader` | `.namb` binary loader (`get_dsp_namb`). | Live under `components/`. |
| `nam` | library | `components/nam` | Compiles `NAM Core` (`NAM_SAMPLE_FLOAT`, `NAM_ENABLE_A2_FAST`). | Embed a model, start a task, touch GPIO. |
| `namb` | library | `components/namb` | `.namb` parser + A2 detector (`dsps_dotprod_f32`). | FreeRTOS headers, board pins. |
| `nam_amp` | library | `components/nam_amp` | Sole caller of `nam::DSP::process`; RISC-V `fcvt.w.s` clamp, gain, loudness norm. | Start a task, touch GPIO. |
| `audio_module` | library | `components/audio_module` | `M144` `STM32G030` (`0x33`) mic/jack configuration and headphone detect. | Write `ES8388` registers. |
| `es8388_audio` | library | `components/es8388_audio` | Board-agnostic `ES8388` + full-duplex `I2S` open and analog mixer `hw_bypass` control. | Embed board pins. |
| `esp32_p4_function_ev_board_noglib` | registry | managed | Shared `I2C_NUM_1` bus (`GPIO7`/`GPIO8`), SDMMC, MIPI-DSI/GT911 (M2+). | `bsp_audio_*`. |
| `esp_codec_dev` | registry | managed | `ES8388` `0x10` control and `I2S_NUM_0` DMA read/write. | Be called inside `DSP::process`. |
| `esp-dsp` | registry | managed | ESP32-P4 `_arp4` DSP kernels. | Replace NAM topology. |
| `main` | application | `main/main.cpp` | Boot, `M144` jack setup, bypass startup, console launch. | Call `DSP::process`. |
| `board_audio` | application | `main/board_audio.c` | `J1` `I2S_NUM_0` pin map into `es8388_audio_open`. | Call `bsp_audio_init`. |
| `audio_task` | application | `main/audio_task.cpp` | Core 0 I2S DMA loop, bypass, noise gate, Core 1 `nam_stage_b` worker. | Call `DSP::process` directly. |
| `console` | application | `main/console.cpp` | USB Serial/JTAG REPL (`bypass`, `hw_bypass`, `gain`, `gate`, `stats`). | Block `audio_task`. |
| `model_store` | application | `main/model_store.cpp` | SD/NVS model lifecycle (activated in M2/M3). | Call `DSP::process`. |

## Interaction

- Boot (`M1`): `app_main` initializes NVS, initializes `I2C_NUM_1` via `bsp_i2c_init()`, configures `M144` at `0x33` (TRS mic enabled, headset mic disabled, National TRRS ring ground, logs headphone insertion), opens `ES8388` at `0x10` on `I2S_NUM_0` (`48 kHz`, `64` frames, `2` DMA descriptors = `2.67 ms` per direction, `0 dB` DAC, `24 dB` PGA), starts `audio_task` (Core 0, priority 19) and `nam_stage_b` (Core 1, priority 22) in bypass (`bypass = 1`), and starts the USB Serial/JTAG `nam> ` REPL.
- At `400 MHz`, one 64-frame period is `533,333` cycles (`1.333 ms`).
- `bypass 1` copies the stereo 16-bit DMA frame straight from `esp_codec_dev_read` to `esp_codec_dev_write`. `bypass 0` (with no model loaded) runs mono conversion, the noise gate (`-60 dB` default threshold, `6 dB` hysteresis, `30 ms` hold, `120 ms` release), input gain, RISC-V `fcvt.w.s ..., rne` clamping, and dual-mono output packing.
- `hw_bypass 1` writes `ES8388` registers `0x26 = 0x1B` (`LMIXSEL = 011`, `RMIXSEL = 011` post-PGA input), `0x27 = 0x50`, and `0x2A = 0x50` (analog mixer `0 dB`, DAC muted) over I2C from console context to isolate codec/jack hardware from the `I2S_NUM_0` jumper bus. `hw_bypass 0` restores `0x26 = 0x00`, `0x27 = 0x90`, and `0x2A = 0x90` (DAC only, `0 dB`). Source: Everest ES8388 Datasheet Section 6.3.16–6.3.20.

```mermaid
flowchart LR
    guitar[TRS Guitar In] --> m144_es8388["M144 ES8388 (0x10)"]
    m144_stm32["M144 STM32G030 (0x33)"] -.->|"I2C1 GPIO7/8"| p4_i2c[bsp_i2c_init]
    m144_es8388 -.->|"I2C1 GPIO7/8"| p4_i2c
    m144_es8388 <-->|"I2S0 GPIO21/22/23/32/33"| codecDev[esp_codec_dev]
    codecDev <-->|"64-frame PCM"| audioTask["audio_task (Core 0)"]
    audioTask --> m144_es8388
    m144_es8388 --> phones[TRRS Stereo Headphones]
    console["USB Serial/JTAG REPL"] -.->|"atomics: bypass, gain, gate"| audioTask
```

## Real-time rules

Inside the 64-frame audio path: no heap allocation, no I2C transactions, no logging, no SD card access. Every 1.333 ms period executes one `esp_codec_dev_read` and one `esp_codec_dev_write`.
