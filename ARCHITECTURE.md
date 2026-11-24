# Architecture

## Purpose

ESP-IDF firmware that runs Neural Amp Modeler on an M5Stack CoreS3 with the Audio Module (ES8388). The live chain is mono guitar in, processed audio out, at 48 kHz in blocks of 64 frames. Models load from microSD as `.namb` only. End-to-end acoustic latency target is `<= 5.0 ms`.

## Non-goals

Headless UI. No noise gate, tone stack, or cabinet IR. No coyopedal code. No embedded model blobs. No `.nam` JSON parsing in firmware. The chain is input gain, NAM, output normalization. A `.namb` file in the card root is the only model source. The selection is stored in NVS and restored on boot. No model means bypass.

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
| `namb` | library | `components/namb` | Compiles upstream `get_dsp_namb.cpp`, A2 binary detector, `A2EspS3Model`. OS-agnostic `nam_parallel_fn`. | FreeRTOS headers, board pins. |
| `audio_module` | library | `components/audio_module` | STM32 `0x33` mic enable and jack detect on the BSP I2C handle. | Write ES8388 registers. |
| `es8388_audio` | library | `components/es8388_audio` | Board-agnostic ES8388 + full-duplex I2S open. Pins/rates/DMA via config struct. | Embed Config B pins. |
| `nam_amp` | library | `components/nam_amp` | Only caller of `nam::DSP::process`. int16 PCM, gain, loudness normalize, FPU clamp. | Start a task, touch GPIO. |
| `m5stack_core_s3` | registry | managed | I2C bus + SD mount. | Display init. `bsp_audio_*`. |
| `esp_codec_dev` | registry | managed | ES8388 `0x10` and I2S data. | Be called inside `DSP::process`. |
| `esp-dsp` | registry | managed | PIE float DSP kernels. | Replace NAM topology. |
| `main` | application | `main/` | Boot, Config B pins, tasks, console, model store. | DSP math. `DSP::process`. |
| `model_store` | application | `main/model_store` | SD `.namb` + NVS `nam/model`. Calls `nam::get_dsp_namb`. | Call `DSP::process`. |
| `board_audio` | application | `main/board_audio` | Config B pins into `es8388_audio_open`. | Call `bsp_audio_init`. |
| `audio_task` | application | `main/audio_task` | Core 0 I/O + worker. Core 1 NAM. Same-period 1100 us deadline. | Implement chain math. |
| `console` | application | `main/console` | Core 0 USB REPL. | Block the audio task. |

## Interaction

- Boot: `app_main` calls `nvs_flash_init`, `bsp_i2c_init`, `audio_module`, `board_audio`, `namb_init`, then starts `audio_task` (Core 0), `nam_task` (Core 1), `nam_worker0` (Core 0), and the console (Core 0). The chain starts in bypass. `model_store_prepare` mounts the card, reads NVS key `nam/model`, and loads `.namb` via `get_dsp_namb` + `Reset(48000, 64)`.
- `models` lists `*.namb` in the card root. `model <file.namb>` holds NAM, frees the live model, loads the file into a buffer, calls `get_dsp_namb`, publishes, and writes NVS. `model none` clears NVS and sets bypass.
- A2-shaped WaveNets instantiate `A2EspS3Model` (internal SRAM rings, IRAM kernels, esp-dsp head). Non-A2 WaveNets use generic `WaveNetConfig`.
- Same-period pipeline: `audio_task` reads, submits to `nam_task`, arms a 1100 us `ESP_TIMER_ISR`, waits for done or deadline, then writes. Missed deadlines play dry input.
- Dual-core WaveNet: after each layer `_ring_write`, Core 1 runs frames `[0..31]` and Core 0 worker runs `[32..63]` via `nam_parallel_fn`.
- Latency geometry at `BOARD_AUDIO_DMA_DESC = 2`: I2S `2 * 1.333 = 2.67 ms` + ES8388 group delay `~0.60 ms` ≈ `3.27 ms` total.

## Diagrams

```mermaid
flowchart LR
    sdCard[microSD .namb] -->|bsp_sdcard_mount| modelStore
    nvs[NVS nam/model] -->|persisted name| modelStore
    modelStore -->|get_dsp_namb| nambLib[components/namb]
    nambLib --> namCore[nam_core]
    guitar[Guitar] --> codec[ES8388]
    codec <-->|"I2S Config B"| codecDev[esp_codec_dev]
    codecDev <-->|"64-frame PCM"| audioTask[audio_task Core0]
    audioTask -->|"same-period notify"| namTask[nam_task Core1]
    namTask -->|"parallel slices"| worker0[nam_worker0 Core0]
    namTask -->|"block plus gain"| namAmp[nam_amp]
    namAmp -->|"DSP::process"| nambLib
    codec --> phones[Headphones]
    console[console] -.->|"atomics: gain bypass"| audioTask
    console -.->|"model command"| modelStore
```

```mermaid
sequenceDiagram
    participant Codec as ES8388_I2S_DMA
    participant Core0IO as Core0_audio_task
    participant Core1DSP as Core1_nam_task
    participant Core0Wkr as Core0_nam_worker
    Codec->>Core0IO: RX 64 frames
    Core0IO->>Core1DSP: Submit + arm 1100 us timer
    par WaveNet slices
        Core1DSP->>Core1DSP: Frames 0..31
        Core0Wkr->>Core0Wkr: Frames 32..63
    end
    Core1DSP-->>Core0IO: Done notify
    Core0IO->>Codec: Same-period TX write
```

## Real-time rules

Inside the 64-frame audio path: no heap, no I2C, no logging, no card access. `Reset`, `get_dsp_namb`, and codec setup run off that path. A console `model` command holds `nam_task` before it frees or replaces the `DSP`. One block is 64 frames at 48 kHz, 1.333 ms. The I2S write runs every period. A NAM block past the 1100 us deadline stays off the DAC for that period; the period copies the input through.

## Data formats

A `.namb` file is the Tone3000 binary NAM format (magic `NAMB`, format version 1). Host conversion:

```bash
cmake -S third_party/nam-binary-loader -B build/nam2namb && cmake --build build/nam2namb --target nam2namb
./build/nam2namb/nam2namb --slim 0.0 path/to/model.nam models/deluxe_nano.namb
```

`nam::get_dsp_namb(data, size)` validates CRC32 and constructs DSP via `create_dsp`. A2 shapes dispatch to `A2EspS3Model`. Firmware does not parse `.nam` JSON (`validate_nam_file` is not linked).

The selection is the filename string in NVS namespace `nam`, key `model`. Converted assets live in workspace `models/` (gitignored) for SD copy.

The live block is `nam_amp_process`: left int16 sample in, both int16 samples out, input gain, and plugin normalized output (0 dB, plus `-18 - loudness` when the model has loudness).
