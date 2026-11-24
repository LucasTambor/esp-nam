# Architecture

## Purpose

ESP-IDF firmware that runs Neural Amp Modeler on an M5Stack CoreS3 with the Audio Module (ES8388). The live chain is mono guitar in, processed audio out, at 48 kHz in blocks of 64 frames.

## Non-goals

Headless in the first milestones. No touch UI. No noise gate, tone stack, or cabinet IR. No coyopedal code. No embedded model blobs. The chain is input gain, NAM, output normalization. A `.nam` file in the card root is the only model source. The selection is stored in NVS and restored on boot. No model means bypass.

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

## Registry decisions

### Adopt

- `espressif/m5stack_core_s3` 4.1.0. Requires IDF >= 5.4. Use `bsp_i2c_init` and `bsp_i2c_get_handle` only. `BSP_I2C_SCL` is GPIO 11. `BSP_I2C_SDA` is GPIO 12. Declared at M1. Not linked at M0.
- `espressif/esp_codec_dev` 1.5.11, pulled by the BSP. `m5stack_core_s3` 4.1.0 requires `~1.5`, so `^1.6.2` does not solve. The driver stores an 8-bit address and shifts it: `ES8388_CODEC_DEFAULT_ADDR` `0x20` is 7-bit `0x10`. Control through `audio_codec_new_i2c_ctrl` on the BSP bus. Data through `audio_codec_new_i2s_data`, `esp_codec_dev_read`, and `esp_codec_dev_write`. `es8388_open` selects LIN1/RIN1 and 16-bit I2S. Slot width follows that open path.

### Reject

- `bsp_audio_init`, `bsp_audio_codec_speaker_init`, `bsp_audio_codec_microphone_init`. They drive the onboard AW88298 and ES7210. `BSP_I2S_MCLK` is GPIO 0, `BSP_I2S_SCLK` is GPIO 34, `BSP_I2S_LCLK` is GPIO 33, `BSP_I2S_DOUT` is GPIO 13, `BSP_I2S_DSIN` is GPIO 14. That is not Config B. GPIO 0 and GPIO 14 collide with Config B.
- `espp/audio` `Es8388Codec`. Documented as playback for the M5Stack Tab5. It pulls the espp C++ framework. `esp_codec_dev` covers both directions.
- No registry component implements the M144 STM32 protocol at `0x33`.

The CoreS3 BSP Kconfig has no switch for LVGL, camera, LCD, touch, BMI270, or USB. The component manager still builds them. The M1 link drops LVGL: `liblvgl__lvgl.a` is 21 MB on disk and contributes 0 bytes to `esp-nam.elf`. Image size is 912416 bytes, 86080 above the M0 image of 826336. `espressif/bmi270` forces `bmi270_impl_init` with `-u` and occupies 13048 bytes. Application code does not call it.

## Module catalog

| Module | Layer | Path | Role | Must not |
| --- | --- | --- | --- | --- |
| `nam_core` | submodule | `third_party/NeuralAmpModelerCore` | Upstream NeuralAmpModelerCore sources. Not an IDF component. | Live under `components/`. IDF script-parses every `components/*/CMakeLists.txt` before `EXCLUDE_COMPONENTS`, and upstream `project()` is not scriptable. |
| `nam` | library | `components/nam` | Compiles the 16 `NAM/**/*.cpp` files. Public include path is `NAM/`. Defines `NAM_SAMPLE_FLOAT` and `NAM_ENABLE_A2_FAST`. | Embed a model, start a task, touch GPIO. |
| `audio_module` | library | `components/audio_module` | M1. STM32 `0x33` mic enable and jack detect on the BSP I2C handle. | Write ES8388 registers. Run on the audio task. |
| `nam_amp` | library | `components/nam_amp` | Only caller of `nam::DSP::process`. M2 renders a float buffer. M3 converts one int16 block, applies input gain, normalizes output, and can bypass. | Start a task, touch GPIO, log. |
| `m5stack_core_s3` | registry | managed | M1. I2C bus only. | Display init. `bsp_audio_*`. |
| `esp_codec_dev` | registry | managed | M1. ES8388 `0x10` and I2S data. | Be called inside `DSP::process`. |
| `main` | application | `main/` | Boot, pin map, tasks, console. | DSP math. `DSP::process`. |
| `model_store` | application | `main/model_store` | Mounts the card through `bsp_sdcard_mount`. Reads the NVS-selected `.nam` name and loads it with `nam::get_dsp` and `Reset(48000, 64)`. `model <file.nam>` loads and persists a name. `model none` clears NVS and frees the model. No model means bypass. | Parse weights itself. Call `DSP::process`. Start a task. Embed a model. |
| `board_audio` | application | `main/board_audio` | M1. Config B I2S and `es8388_codec_new`. Returns `esp_codec_dev_handle_t`. | Call `bsp_audio_init`. |
| `audio_task` | application | `main/audio_task` | M3. Core 1. `audio_task` reads and writes every I2S period. `nam_task` on the same core calls `nam_amp`. The DAC gets that NAM block only when its cycle count is inside the block budget. | Implement chain math. |
| `console` | application | `main/console` | M3. Core 0. Writes gain and bypass atomics. | Block the audio task. |
| `nam_to_blob.py` | host | `tools/nam_to_blob.py` | M2. `.nam` to flash blob. | Link into firmware. |

M0 links `main` and `nam` only. M2 also links `nam_amp` and embeds both model blobs plus `example_audio/input.wav`. The CPU clock is 240 MHz. The M2 image is 1377296 bytes. The M3 image drops the wav embed and is 1064240 bytes. The card-loading image drops the embedded blobs and is 1134464 bytes (`0x114f80`).

## Interaction

- Boot: `app_main` calls `nvs_flash_init`, `bsp_i2c_init`, `audio_module`, `board_audio`, then starts `audio_task` and `nam_task` on core 1 and the console on core 0. The chain starts in bypass. `model_store_prepare` then mounts the card, reads NVS key `nam/model`, and when that file exists loads it with `nam::get_dsp` and `Reset(48000, 64)`. The task watchdog is paused for that `Reset`. No stored name, or a missing file, leaves bypass on. The console is the USB serial port.
- `models` lists `*.nam` in the card root. `model <file.nam>` holds the NAM task, frees the live model, loads that file, publishes the new `DSP`, and writes the name to NVS. `model none` clears NVS, frees the model, and sets bypass. The DAC copies the input while the hold is set or while no model is loaded. The card must be in the slot before boot. Files live in the root.
- `hear` records 0.5 s while the DAC still copies the input, renders those frames through the loaded model on the console task, and plays the result four times. The DAC writes silence during the render. A full WaveNet block takes about 70 ms, so 375 blocks take about half a minute. The live DAC path still drops a NAM block that misses the 1.333 ms budget.
- `nam_amp` is the only caller of `DSP::process`. `nam_task` calls `nam_amp`. `audio_task` does the I2S read and write. `app_main` enables fast tanh before the tasks start. `nam_task` publishes a finished block before it delays, and it delays only when that block exceeds 4 ms. The DAC still receives the block only when its cycle count is inside the 320,000 budget.
- `esp_codec_dev` is the only caller of ES8388 registers. `audio_module` is the only caller of `0x33`. Both use `bsp_i2c_get_handle`.
- I2S DMA buffers belong to the channel created by `board_audio`. `audio_task` owns the PCM block and the float workspace. `nam_core` objects own the Eigen state allocated in `Reset`.
- The console never blocks the audio task. The audio task does not log on the hot path. The console drains counters.
- `audio_task` priority is 19 and `nam_task` priority is 18, both pinned to core 1. The I2S task preempts the model. A finished NAM block reaches the DAC only when its cycle count is inside the 1.333 ms budget. Every other period copies the input to the output, so the codec keeps a continuous stream. After an over-budget block, `nam_task` delays one tick and IDLE1 runs.

## Diagrams

```mermaid
flowchart LR
    hostPy[nam_to_blob.py] -.->|unused, .nam is native| modelStore[model_store]
    sdCard[microSD .nam] -->|bsp_sdcard_mount| modelStore
    nvs[NVS nam/model] -->|persisted name| modelStore
    modelStore -->|get_dsp| namCore[nam_core]
    guitar[Guitar] --> codec[ES8388]
    codec <-->|"I2S Config B"| codecDev[esp_codec_dev]
    codecDev <-->|"64-frame PCM"| audioTask[audio_task]
    audioTask -->|"input when the model is idle"| namTask[nam_task]
    namTask -->|"block plus gain"| namAmp[nam_amp]
    namAmp -->|"DSP::process"| namCore
    codec --> phones[Headphones]
    console[console] -.->|"atomics: gain bypass"| audioTask
    console -.->|"model command"| modelStore
    bsp[m5stack_core_s3 I2C] --> codecDev
    modMcu[audio_module 0x33] --> codec
    appMain[main boot] --> bsp
    appMain --> codecDev
    appMain --> modelStore
    appMain --> audioTask
    appMain --> console
```

```mermaid
sequenceDiagram
    participant Main as app_main
    participant Bsp as m5stack_core_s3
    participant Board as board_audio
    participant Mod as audio_module
    participant NAM as nam_core
    participant Audio as audio_task
    Main->>Bsp: bsp_i2c_init
    Main->>Mod: mic open on 0x33
    Main->>Board: open ES8388 and Config B I2S
    Main->>Audio: spawn core 1, bypass on
    Main->>Main: start console
    Main->>Bsp: bsp_sdcard_mount
    Main->>NAM: get_dsp from the NVS-selected .nam, then Reset
```

```mermaid
sequenceDiagram
    participant Codec as esp_codec_dev
    participant Audio as audio_task
    participant Worker as nam_task
    participant Amp as nam_amp
    participant NAM as nam_core
    Codec->>Audio: esp_codec_dev_read
    alt previous NAM block finished inside budget
        Audio->>Codec: write NAM block
    else
        Audio->>Codec: write the input block
    end
    Audio->>Worker: notify when the previous job is done
    Worker->>Amp: process block
    Amp->>NAM: process 64 frames
    NAM-->>Amp: float out
    Amp-->>Worker: int16 block and cycle count
```

```mermaid
flowchart LR
    uart[UART line] --> console
    console -->|"atomic gain"| audioTask[audio_task]
    console -->|"atomic bypass"| audioTask
    audioTask -->|"cycle watermark"| console
    console -->|"stats print"| uart
```

## Real-time rules

Inside the 64-frame audio path: no heap, no I2C, no logging, no card access. `Reset`, `get_dsp`, and codec setup run off that path. A console `model` command holds `nam_task` before it frees or replaces the `DSP`. One block is 64 frames at 48 kHz, 1.333 ms. The I2S write runs every period. A NAM block past that budget stays off the DAC, and that period copies the input through.

## Data formats

A `.nam` file is the JSON NAM Core already accepts. `nam::get_dsp(std::filesystem::path)` in `NAM/get_dsp.cpp` reads it through `validate_nam_file` (`NAM/nam_file.cpp`): the root object must contain `version`, `architecture`, `config`, and `weights`. Versions `0.5.0` through `0.7.0` are the range that checker accepts. The card file stays a `.nam`. This firmware does not rewrite it. `get_dsp` copies the weights into `std::vector<float>` and the `DSP` object's Eigen state on the heap; allocations above 16 KB go to PSRAM (`CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384`). After `get_dsp` returns the card file is closed and `DSP::process` reads only RAM.

The selection is the filename string in NVS namespace `nam`, key `model`. `model_store_prepare` reads it on boot. `model <file.nam>` writes it on a successful load. `model none` erases it. No stored key, an absent card, or a missing file leaves no model loaded; `app_main` then sets bypass and the DAC copies the input. `tools/nam_to_blob.py` and the ENB1 format are no longer on the live path.

`nam_amp_render` calls `process`. The M2 check rendered the first 2048 frames of the embedded `input.wav` in `app_main` before the passthrough task. The host golden remains the full file. `tools/compare_dump.py` compares that prefix. M3 does not repeat the dump. The live block is `nam_amp_process`: left int16 sample in, both int16 samples out, input gain, and the plugin normalized output (0 dB, plus `-18 - loudness` when the model has loudness).

`example_models/A2.nam` is 665758 bytes. The console task stack is 32768 bytes because `get_dsp` parses that JSON on the console task. The live model is freed before a replacement parse so both objects are not resident together.
