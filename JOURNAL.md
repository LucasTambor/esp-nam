# Journal

Bugs found and fixed in this repository. One entry per fix. Newest entry at the top.

## Entries

### 2026-11-23 — TRS output buzzes in the TRRS jack

- Symptom: TRS input is audible. A constant buzz remains with the input disconnected. The listening plug is a stereo TRS plug, in the module's TRRS jack.
- Root cause: register `0x10` was left at its power-up value, 0 (CTIA). A TRS sleeve meets the TRRS ring. National mode puts ground on that ring. CTIA puts the mic contact there, so the headphone return sits on the mic node. The headphones are not an OMTP headset. Register `0x10` only maps the jack contacts. M5's TRS example writes `AUDIO_HPMODE_NATIONAL` (1). Register `0x11` was also left untouched. The TRS input jack and the headset mic share LIN1.
- Fix: write `0x10` = 1 and `0x11` = 0. The TRS input mic at `0x00` stays open.
- Files: `components/audio_module/audio_module.c`, `components/audio_module/include/audio_module.h`, `main/main.cpp`, `ARCHITECTURE.md`
- Validation: pending. Pass is the source without the constant buzz. An open mic jack at 24 dB can still contribute a low hum.

### 2026-11-23 — Passthrough opens the codec at -96 dB

- Symptom: boot, PSRAM, headphone detect, and `ES8388 open` succeed. TRS input is present. Headphones are silent. No `passthrough io error`.
- Root cause: `esp_codec_dev_open` applies the default volume, which is 0. `esp_codec_dev` maps volume 0 to -96 dB and writes that to the ES8388 DAC. M5Module-Audio on ESP32-S3 already uses the same Config B pins: MCLK GPIO 7, BCLK GPIO 0, WS GPIO 6, DOUT GPIO 13, DIN GPIO 14.
- Fix: after open, set output volume 100 (0 dB) and input PGA 24 dB. The TRS jack is LIN1/RIN1 on the module schematic, which `es8388_open` already selects.
- Files: `main/board_audio.c`
- Validation: pass. The user heard the TRS input. The log line is `DAC 0 dB. PGA 24 dB.`

### 2026-11-23 — Octal PSRAM probe aborts boot

- Symptom: reboot loop. `octal_psram: PSRAM chip is not connected, or wrong PSRAM line mode`, then `Failed to init external RAM` and `abort` in `mspi_init`.
- Root cause: `sdkconfig.defaults` selected octal PSRAM. The CoreS3 specification table lists 8 MB quad PSRAM. GPIO 35, 36, and 37 are the LCD bus.
- Fix: `CONFIG_SPIRAM_MODE_QUAD=y` at 80 MHz. Flash stays DIO. The boot log already loaded the app in that flash mode.
- Files: `sdkconfig.defaults`, `ARCHITECTURE.md`
- Validation: pass. Boot log: `Found 8MB PSRAM device`, 80 MHz, `SPI SRAM memory test OK`. No `octal_psram` error.

### 2026-11-23 — NAM Core CMakeLists cannot live under components

- Symptom: `idf.py set-target esp32s3` failed. `component_get_requirements` included `components/nam_core/CMakeLists.txt` and reported `project command is not scriptable`.
- Root cause: IDF script-parses every `components/*/CMakeLists.txt` before `EXCLUDE_COMPONENTS` is applied. Upstream `CMakeLists.txt` calls `project()`.
- Fix: submodule path is `third_party/NeuralAmpModelerCore`. `components/nam` compiles the sources.
- Files: `.gitmodules`, `CMakeLists.txt`, `components/nam/CMakeLists.txt`, `ARCHITECTURE.md`
- Validation: `idf.py build` for `esp32s3` completed with no errors. `build/esp-nam.map` contains `dsp.cpp.obj`. `esp-nam.elf` exports `nam::get_dsp` and `nam::wavenet::WaveNet::process`.

### 2026-11-23 — Empty app dropped the NAM archive

- Symptom: all 16 NAM objects compiled. `esp-nam.elf` contained no `nam::` symbols.
- Root cause: `main` referenced only `version.h`. The linker discarded `libnam.a`.
- Fix: `components/nam` registers with `WHOLE_ARCHIVE`.
- Files: `components/nam/CMakeLists.txt`
- Validation: after relink, `xtensa-esp32s3-elf-nm build/esp-nam.elf` shows `nam::get_dsp` and `nam::wavenet::WaveNet::process`.

## Template

### YYYY-MM-DD — short title

- Symptom:
- Root cause:
- Fix:
- Files:
- Validation:
