# Architecture

## Purpose

ESP-IDF firmware that runs Neural Amp Modeler on an M5Stack CoreS3 with the Audio Module (ES8388). The live chain is mono guitar in, a noise gate, NAM, then output normalization, at 48 kHz in blocks of 64 frames. A2-Full captures run on the ESP32-S3 block-floating-point engine. Other `.namb` architectures stay on the float DSP. Models load from microSD. End-to-end acoustic latency target is `<= 5.0 ms`.

## Non-goals

Headless UI. No tone stack or cabinet IR. A hard noise gate runs ahead of NAM so the idle floor does not drive the model. No embedded model blobs. No `.nam` JSON parsing in firmware. The chain is gate, input gain, NAM, output normalization. A `.namb` file in the card root is the only model source. The selection is stored in NVS and restored on boot. No model means bypass.

## Hardware

| Signal | GPIO | Device |
| --- | --- | --- |
| I2C SCL | 11 | ES8388 `0x10`, module MCU `0x33` |
| I2C SDA | 12 | same bus |
| I2S MCLK | 7 | ES8388 slave, 256 × 48 kHz = 12.288 MHz |
| I2S BCK | 0 | |
| I2S WS | 6 | |
| I2S DOUT (ESP to codec) | 13 | |
| I2S DIN (codec to ESP) | 14 | |
| SD SPI CLK | 36 | microSD, shared with the LCD SPI bus |
| SD SPI MOSI | 37 | |
| SD SPI MISO | 35 | |
| SD SPI CS | 4 | |

Audio Module Config B. The module is exclusive with the CoreS3 internal mic and speaker. Those pins collide on GPIO 0 and GPIO 14. Internal audio stays disabled. The microSD pins do not meet Config B.

CoreS3 PSRAM is 8 MB quad. Source: M5Stack CoreS3 specification table. GPIO 35, 36, and 37 are the LCD SPI bus, so they are not PSRAM data lines. The card uses that same SPI bus. This firmware does not start the LCD. Card power is AXP2101 ALDO4 at 3.3 V and AW9523B pin 4, both switched by `bsp_feature_enable(BSP_FEATURE_SD)` inside `bsp_sdcard_mount`. Source: `managed_components/espressif__m5stack_core_s3` `m5stack_core_s3.h` and `bsp_feature_en.c`. The slot is SPI, `SPI3_HOST`. MMC mode is rejected by the BSP.

Module MCU registers used: `0x00` TRS-jack mic enable, `0x10` headphone jack contact map, `0x11` headset mic, `0x20` headphone insert status. Source: M144 I2C protocol and M5Module-Audio, address `0x33`. The listening plug is stereo TRS. The jack is TRRS. Register `0x10` = 1 (national) puts ground on the ring that sleeve meets. Value 0 (CTIA, power-up) puts the mic on that ring. `0x11` is closed.

## Layering

Dependency points from the application to libraries only.

A library takes pins, rates, and buffers as arguments. It does not embed a board pin map, a model choice, a console, or a FreeRTOS task.

`main/` may include library headers. Libraries do not include `main/` headers.

Submodules under `third_party/` stay unmodified except the authorized 2-line v0.6.0 fix in `third_party/nam-binary-loader/namb/get_dsp_namb.cpp` (`#include <NAM/wavenet/model.h>`, `head_dilation = 1`).

## Registry decisions

### Adopt

- `espressif/m5stack_core_s3` 4.1.0. Requires IDF >= 5.4. Use `bsp_i2c_init` and `bsp_i2c_get_handle` only. `BSP_I2C_SCL` is GPIO 11. `BSP_I2C_SDA` is GPIO 12.
- `espressif/esp_codec_dev` 1.5.x, pulled by the BSP. The driver stores an 8-bit address and shifts it: `ES8388_CODEC_DEFAULT_ADDR` `0x20` is 7-bit `0x10`. Control through `audio_codec_new_i2c_ctrl` on the BSP bus. Data through `audio_codec_new_i2s_data`, `esp_codec_dev_read`, and `esp_codec_dev_write`.
- `espressif/esp-dsp` `^1.8.2`. PIE `_aes3` float kernels (`dsps_dotprod_f32_aes3`, `dsps_mulc_f32_ae32`) for A2EspS3Model head convolution and `nam_amp` gain.

### Reject

- `bsp_audio_init`, `bsp_audio_codec_speaker_init`, `bsp_audio_codec_microphone_init`. They drive the onboard AW88298 and ES7210. That is not Config B. GPIO 0 and GPIO 14 collide with Config B.
- `espp/audio` `Es8388Codec`. Documented as playback for the M5Stack Tab5. It pulls the espp C++ framework. `esp_codec_dev` covers both directions.
- `espressif/esp-nn`. Quantized `s8`/`s16` kernels only. No `float32` WaveNet path. Rejected for A2 inference.
- No registry component implements the M144 STM32 protocol at `0x33`.

## Module catalog

| Module | Layer | Path | Role | Must not |
| --- | --- | --- | --- | --- |
| `nam_core` | submodule | `third_party/NeuralAmpModelerCore` | Upstream NeuralAmpModelerCore sources. Not an IDF component. | Live under `components/`. |
| `nam-binary-loader` | submodule | `third_party/nam-binary-loader` | `.namb` format + `get_dsp_namb`. Host `nam2namb` builds from its `CMakeLists.txt`. | Sit under `components/` (`project()`). |
| `nam` | library | `components/nam` | Compiles trimmed NAM Core (no `nam_file`/`wav`/`container`/`sequential`). Defines `NAM_SAMPLE_FLOAT` and `NAM_ENABLE_A2_FAST`. | Embed a model, start a task, touch GPIO. |
| `namb` | library | `components/namb` | Compiles upstream `get_dsp_namb.cpp`, A2 binary detector, `A2EspS3Model`. Float fallback for non-A2 files. | FreeRTOS headers, board pins. |
| `nam_s3` | library | `components/nam_s3` | A2-Full int16/int8 engine, LX7 PIE kernels, 160 KiB SRAM arena, `.s3cache` tuner, Tone3000-to-engine converter. | Board pins, console, product tasks. |
| `nam_banks` | library | `components/nam_banks` | TLSF wrap for 32 KiB bank alignment and the joint internal-SRAM history plan. | Board pins, console. |
| `audio_module` | library | `components/audio_module` | STM32 `0x33` mic enable and jack detect on the BSP I2C handle. | Write ES8388 registers. |
| `es8388_audio` | library | `components/es8388_audio` | Board-agnostic ES8388 + full-duplex I2S open. Pins/rates/DMA via config struct. | Embed Config B pins. |
| `nam_amp` | library | `components/nam_amp` | Only caller of `nam::DSP::process`. int16 PCM, gain, loudness normalize, FPU clamp. | Start a task, touch GPIO. |
| `m5stack_core_s3` | registry | managed | I2C bus + SD mount. | Display init. `bsp_audio_*`. |
| `esp_codec_dev` | registry | managed | ES8388 `0x10` and I2S data. | Be called inside `DSP::process`. |
| `esp-dsp` | registry | managed | PIE float DSP kernels. | Replace NAM topology. |
| `main` | application | `main/` | Boot, Config B pins, tasks, console, model store. | DSP math. `DSP::process`. |
| `model_store` | application | `main/model_store` | SD `.namb` + NVS `nam/model`. A2 files become the S3 engine. Others use `nam::get_dsp_namb`. | Call `DSP::process`. |
| `board_audio` | application | `main/board_audio` | Config B pins into `es8388_audio_open`. | Call `bsp_audio_init`. |
| `audio_task` | application | `main/audio_task` | Core 0 I2S, noise gate, layers 0..8. Core 1 layers 9..22 and the head. | Call `DSP::process`. |
| `console` | application | `main/console` | Core 0 USB REPL. | Block the audio task. |

## Interaction

- Boot: `app_main` calls `nvs_flash_init`, `bsp_i2c_init`, `audio_module`, `board_audio`, then starts `audio_task` (Core 0, priority 19) and `nam_stage_b` (Core 1, priority 22). The idle-task watchdog mask is 0 while audio runs. The chain starts in bypass. The console starts, then `model_store_prepare` mounts the card and loads NVS key `nam/model`. A load mutex keeps a console `model` command from overlapping that load.
- `models` lists `*.namb` in the card root. `model <file.namb>` holds both stages, then either installs the S3 engine or the float DSP, and writes NVS. `model none` clears NVS and sets bypass. The S3 engine object stays allocated so the next A2 load reuses its SRAM.
- An 8-channel A2 `.namb` (12,146 weights) converts into the engine's 48,616-byte image. A 3-channel A2 `.namb` (1,871 weights) is zero-padded to 8 channels. The first load runs `prepare_tuned` (96 trials, peak target 0.001) and writes `/sdcard/<file>.namb.s3cache` (49,748 bytes). The next load uses that cache when the model bytes match. A non-A2 file uses `get_dsp_namb`.
- Noise gate, default on: opens at `-60 dB`, closes `6 dB` lower, holds `30 ms`, releases in `120 ms`. `gate <dB> [release_ms]` sets it. `gate off` passes the input straight through. Bypass stays an ungated copy.
- Two-stage period, split layer 9: Core 0 reads 64 frames, runs layers 0..8 on scratch `k`, and writes the finished block. Core 1 runs layers 9..22 and the head on scratch `k-1`. Layer 8 waits until Core 1 has finished reading layer 9's ring. The first block after a load or bypass is dry. A late Core 1 block copies the input and increments `missed`.
- Latency at `BOARD_AUDIO_DMA_DESC = 2`: one pipeline hop `1.333 ms` + I2S `2.67 ms` + ES8388 group delay `0.60 ms` = `4.60 ms`.
- Measured on CoreS3 at 240 MHz, `deluxe_full.namb`, cache reload: Stage A mean `234,214` cycles (`0.976 ms`), Stage B mean `253,813` cycles (`1.058 ms`), `missed 0`, `overflows 0`, `output_nam 1`. `deluxe_nano.namb` tuned in `21.8 s`, peak `0.000017`. `deluxe_full.namb` tuned in `23.0 s`, peak `0.000018`. Cache install of the full model was `430 ms` (`I (2340)` cache hit to `I (2770)` model ready). SRAM arena `0x3FCC0000..0x3FCE8000` is reserved. After placement, internal free was `66,488` bytes. No ring was in RTC fast memory.

## Diagrams

```mermaid
flowchart LR
    sdCard[microSD .namb] -->|bsp_sdcard_mount| modelStore
    nvs[NVS nam/model] -->|persisted name| modelStore
    modelStore -->|A2 image| namS3[nam_s3 engine]
    modelStore -->|non-A2| nambLib[components/namb]
    nambLib --> namCore[nam_core]
    guitar[Guitar] --> codec[ES8388]
    codec <-->|"I2S Config B"| codecDev[esp_codec_dev]
    codecDev <-->|"64-frame PCM"| audioTask[audio_task Core0]
    audioTask -->|"layers 0..8"| namS3
    audioTask -->|"notify previous block"| stageB[nam_stage_b Core1]
    stageB -->|"layers 9..22 plus head"| namS3
    codec --> phones[Headphones]
    console[console] -.->|"atomics: gain gate bypass"| audioTask
    console -.->|"model command"| modelStore
```

```mermaid
sequenceDiagram
    participant Codec as ES8388_I2S_DMA
    participant Core0IO as Core0_audio_task
    participant Core1DSP as Core1_nam_stage_b
    Codec->>Core0IO: RX block k
    Core0IO->>Core1DSP: Run block k-1 from layer 9
    par One period
        Core0IO->>Core0IO: Layers 0..8 of block k
        Core1DSP->>Core1DSP: Layers 9..22 and head of block k-1
    end
    Core1DSP-->>Core0IO: PCM ready
    Core0IO->>Codec: TX block k-1
```

## Real-time rules

Inside the 64-frame audio path: no heap, no I2C, no logging, no card access. Tuning, `load_namb`, `Reset`, and `get_dsp_namb` run off that path. A console `model` command takes the load mutex, then holds both stages, before it replaces the engine. One block is 64 frames at 48 kHz, 1.333 ms. The I2S write runs every period. If Core 1 is still inside the previous block when the write is due, that period copies the input and `missed` increments.

## Data formats

A Tone3000 `.namb` starts with the bytes `BMAN` (little-endian word `0x4E414D42`), format version 1. An 8-channel or 3-channel A2 capture is converted in RAM into the engine image: magic `NAMB`, architecture 2, 48 kHz, 12,146 float weights, then an IEEE CRC of those weights. The prepared cache appends the 1,132-byte `S3P3`/`S3P4` trailer. Host conversion for a card file is still:

```bash
cmake -S third_party/nam-binary-loader -B build/nam2namb && cmake --build build/nam2namb --target nam2namb
./build/nam2namb/nam2namb --slim 0.0 path/to/model.nam models/deluxe_nano.namb
```

A non-A2 file still uses `nam::get_dsp_namb(data, size)`. Firmware does not parse `.nam` JSON (`validate_nam_file` is not linked).

The selection is the filename string in NVS namespace `nam`, key `model`. Converted assets live in workspace `models/` (gitignored) for SD copy. The board writes `<file>.namb.s3cache` beside the source file.

The S3 block and the float block both take the left int16 sample, run the noise gate, apply input gain, and write the same mono sample to both outputs. Output gain is `-18 - loudness` when the file has loudness, otherwise `0 dB`. Float models go through `nam_amp_process`. A2 models go through `A2FullS3Native::begin_block`, `process_layers`, and `finish_block`.
