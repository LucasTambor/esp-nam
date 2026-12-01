# Journal

Bugs found and fixed in this repository. One entry per fix. Newest entry at the top.

## Entries

### 2026-12-01 — `Stack protection fault` in `model_worker` inside `nam_riscv_create_a2`

- Symptom: Booting on `ESP32-P4` rev `v3.2` (`/dev/ttyACM0`) passed `nam_riscv_self_test` (`max_lsb_diff=0`) and mounted `/sdcard`, then panicked on Core 0 with `Guru Meditation Error: Core 0 panic'ed (Stack protection fault)` (`MCAUSE = 0x1b`) in task `model_worker` at the prologue of `nam_riscv_create_a2` (`nam_riscv_engine.cpp:1255`, `SP = 0x485f2df0` vs stack bounds `0x485f3188 - 0x485f7100`).
- Root cause: `nam_riscv_create_a2` allocated `FloatA2Weights fw` (`9,216` B across 23 `LayerW` descriptors + `head_w[16][8]`), `nam_riscv_cal_blob_t cal` (`616` B), `alignas(64) float in_blk[64]`/`out_blk[64]` (`512` B), and GCC `-O2`-inlined `calibrate_a2` arrays (`steady_x[23][8]` `736` B, `Sx_cal`/`Sz_cal` `184` B) directly on the caller's stack (`~12.8 KiB` single frame), on top of `model_worker_task` + `perform_load` (`3 x 616` B cache blobs) + `nam_riscv_load_file` (`~3.7 KiB`). Adding `precal_target[128]` in `model_worker_task` pushed peak stack depth `920` B past `model_worker`'s `16,248` B PSRAM stack limit.
- Fix: Heap-allocate `FloatA2Weights` (`std::unique_ptr<FloatA2Weights>`, routed to PSRAM) inside `nam_riscv_create_a2` (cutting stack frame by `9.2 KiB` for all callers), and raise `model_worker` PSRAM stack from `16 KiB` to `32 KiB` (`remote_worker` to `16 KiB` PSRAM, `0` B internal `L2MEM` cost).
- Files: `components/nam_riscv/nam_riscv_engine.cpp`, `main/model_store.cpp`, `main/remote_load.cpp`, `ARCHITECTURE.md`
- Validation: `idf.py build` passes; `riscv32-esp-elf-objdump` confirms `nam_riscv_create_a2` prologue stack frame dropped from `~12.8 KiB` to `1,344` B (`addi sp,sp,-1344`, `< 5 KiB` total call-chain depth inside `32 KiB` PSRAM stack). Hardware re-flash validation pending.

### 2026-11-28 — `NAM` and `CAB` selector names and browser header top-aligned in `ESP-GSP`

- Symptom: On the `1024x600` `ESP-GSP` main rack and `/sdcard` browser modals, the `NAM` model name (`nam_lbl_*`), `CAB` IR name (`ir_lbl_*`), and browser modal header (`modal_hdr_lbl`) rendered pushed against the top edge of their boxes (`top = 4 px`, `bottom = 30 px` inside `46 px` selector fields; `top = 2 px`, `bottom = 26 px` in the `48 px` modal header).
- Root cause: `gspc` (`0.11.3`) classifies any runtime-bound `label` with `text_align: "left"`, `overflow: "clip"`, and `h >= 2 * line_height` as dynamic multiline text and anchors line 1 at the top of `h` instead of centering a single line vertically. `selector_bar.json` declared `h: 46` (`font_size: 16`, `overflow: "clip"`) on `$lbl_idle/load/live/mute/err_name`, and `scenes/main.json` declared `h: 48` (`font_size: 18`, default `overflow: "clip"`) on `modal_hdr_lbl` and `h: 32` (`font_size: 16`) on `modal_empty_*`.
- Fix: Size the five selector-bar marquee labels in `scenes/components/selector_bar.json` to single-line `y: 11, h: 26` inside the `46 px` clip viewport (removing the unused dynamic `y` range), add `overflow: "ellipsis"` to `modal_hdr_lbl` and `modal_empty_*` in `scenes/main.json`, align `browser_row` `row_lbl` to `y: 16, h: 26`, and regenerate `docs/images/01_main_rack.png`, `02_nam_browser.png`, and `03_ir_browser.png`.
- Files: `scenes/components/selector_bar.json`, `scenes/main.json`, `docs/images/01_main_rack.png`, `docs/images/02_nam_browser.png`, `docs/images/03_ir_browser.png`
- Validation: `idf.py build` (`esp32p4`) and `./scripts/preview_ui.sh --screenshots` pass (`bundle.gspb` `-832 B`). Pixel inspection confirms `17 px` top / `17 px` bottom cap-height margin (`center = 22.5 / 22.5`) inside `NAM` and `CAB` selector fields and browser rows, and `14 px` top / `14 px` bottom (`center = 23.5 / 23.5`) on `modal_hdr_lbl`.

### 2026-11-28 — `nam_riscv` PSRAM struct misalignment, `143..193`-block TLSF fragmentation, frame-`32` L1 false sharing, and PSRAM XIP hot-path leaks

- Symptom: Inspecting `build/esp-nam.elf` and runtime `nam_riscv` allocations revealed that `nam_riscv_model` (`3,808` B, holding `alignas(16) head_w_packed`, `rechannel_scaled`, and `23` `QuantLayer` descriptors) landed in external `250 MHz` PSRAM at `4`-byte TLSF alignment, layer weights/histories fragmented `L2MEM` into `142` (`8ch`) / `192` (`3ch`) `16`-byte-aligned blocks with `32`-byte TLSF stride gaps, dual-core `[0..32)` vs `[32..64)` slices shared `64`-byte L1 D-Cache lines at frame `32`, and `IRAM_ATTR` DSP routines still fetched `.rodata.cst4` float literals (`0x4815b5b4`), `dsps_dotprod_f32_arp4` (`0x48041a40`, using `esp.lp.setup`), and `dsps_mulc_f32_ansi` (`0x48041a92`) from PSRAM XIP.
- Root cause: On 32-bit RISC-V (`__STDCPP_DEFAULT_NEW_ALIGNMENT__ == 16`), `new (std::nothrow) nam_riscv_model()` called non-aligned `malloc(3808)` (`ALIGN_SIZE = 4`), which `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=64` routed to `MALLOC_CAP_SPIRAM`; `SramBuf::alloc` requested `16`-byte alignment (`< CONFIG_CACHE_L1_CACHE_LINE_SIZE = 64`) `142..192` separate times, forcing `tlsf_memalign_offs` to trim `28`-byte leading free-list gaps on consecutive blocks; and function-level `IRAM_ATTR` does not relocate GCC's anonymous `.rodata.cst4`/`.srodata` constant pools or `esp-dsp` `.text` helpers out of PSRAM.
- Fix: Consolidate `nam_riscv_model` (`alignas(128)`, with isolated `128 B` mutable `NamRiscvRtState` and `23 x 64 B` read-only `NamRiscvLayerParams` embedding `16 B`-aligned `mixin_w[8]`) plus all sequential `64 B`-aligned layer/head tensors into one `L2MEM` `param_arena` (`28.0 KiB` `8ch` / `15.8 KiB` `3ch`, `0` PSRAM bytes) and one `128 B`/`64 B`-aligned `L2MEM` `state_arena` (`129.6 KiB` `8ch` / `51.6 KiB` `3ch`, with 3-stack fragmentation fallback); split hot execution into `nam_riscv_rt.cpp` and `nam_amp_rt.cpp` mapped `(noflash)` via `linker.lf`; replace `dsps_dotprod_f32` and `dsps_mulc_f32` with an `8`-frame rotating-register FPU head kernel and inline FPU gain loops; and verify contiguity, cache-line alignment, and head accuracy in `nam_riscv_self_test()`.
- Files: `components/nam_riscv/nam_riscv_internal.h`, `components/nam_riscv/nam_riscv_engine.cpp`, `components/nam_riscv/nam_riscv_rt.cpp`, `components/nam_riscv/linker.lf`, `components/nam_riscv/CMakeLists.txt`, `components/nam_amp/nam_amp.cpp`, `components/nam_amp/nam_amp_rt.cpp`, `components/nam_amp/linker.lf`, `components/nam_amp/CMakeLists.txt`, `ARCHITECTURE.md`
- Validation: pass on `ESP32-P4` rev `v3.2` (`/dev/ttyACM0`) with `1024x600` `ESP-GSP` + `UAC 2.0` + `1,024`-tap IR active. `riscv32-esp-elf-objdump` confirms zero `0x48xxxxxx` references in `nam_riscv_rt` and `nam_amp_rt`; `nam_riscv_self_test` passes (`max_lsb_diff=0`); `Ecstasy 101B Blue.nam` `8ch` consumes `0` B PSRAM (`heap internal` `124,235` B free vs `88,503` B prior, `rms_error 0.000175`), reducing full-chain `8ch + IR + EQ` from `454,623` (`1.137 ms`, max `472,800`) to `434,607` cycles (`1.087 ms`, `cycles_max 446,039` = `1.115 ms`, `8ch` NAM alone `385,492` cycles = `0.964 ms`, `missed 0`), and `3ch + IR + EQ` to `190,226` cycles (`0.476 ms`, `3ch` NAM alone `140,291` cycles = `0.351 ms`, `missed 0`).

### 2026-11-27 — HMI touch latency, knob dead-zone, `L2MEM` `.bss` spill, and SD modal stalls

- Symptom: Touchscreen HMI felt sluggish under active 8-channel `NAM-P4 PIE` + USB Host UAC playback: rotary knobs ignored drags starting on the center cap and lagged fast sweeps, `nam_p4` logged `SPIRAM fallback for p4_hist` (`cycles_max 518677`, `missed 6`), continuous redraws stalled on `DOUBLE_PARTIAL` VSync/sync-area copies, and opening `/sdcard` browsers stalled the UI thread during FATFS `stat()` walks.
- Root cause: Six factors compounded: (1) with `BSP_LCD_TOUCH_INT = GPIO_NUM_NC`, `lvgl_touch_read` synchronously polled `GT911` at `40 kHz` inside `lv_timer_handler()` (`2.2..5.5 ms` per scan, including redundant `0x814E = 0` writes when `status & 0x80 == 0`); (2) `CONFIG_LV_OS_FREERTOS=y` + `CONFIG_LV_DRAW_SW_DRAW_UNIT_CNT=2` spawned two prio-3 draw threads (`16 KiB` `L2MEM` stacks) below `lvgl` (prio 5, pinned to 85%-busy Core 1), while static `.bss` filename arrays (`80 KiB`), internal worker stacks (`model_worker` `16 KiB`, `sd_worker` `4 KiB`, excess `console_repl` `8 KiB`), `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=1024`, and mid-boot `display_init()` fragmentation spilled `NamP4A2Model` history rings into PSRAM; (3) `DOUBLE_PARTIAL` left the 3rd PSRAM DPI framebuffer unused while activating the `1,000 us` MIPI-DSI VSync jitter shield and cross-buffer sync copies during circular label scrolling; (4) `cap` (`68x68`, `clickable = true`) swallowed drags inside `r <= 34 px` while default `lv_arc` `chg_rate = 720 deg/s` dropped initial `PRESSING` deltas; (5) 48 individual `lv_obj_t` meter segments caused full-column dirty-rect invalidation on every meter step; and (6) `populate_browser_modal()` ran `O(N^2)` per-file FATFS `stat()` scans and `lv_obj_clean()` synchronously under `esp_lv_adapter_lock`.
- Fix: Add a `100 Hz` Core 0 `gt911_poll` task with sub-frame tap latching behind `custom_touch_read` (`< 1 us` in LVGL); set `CONFIG_LV_OS_NONE=y` and `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=64`, move filename catalogs and worker stacks to PSRAM, initialize `display_init()` (`TRIPLE_PARTIAL`, `14` rows = `28 KiB`, prio `6`, `tskNO_AFFINITY`) before async store loads; add vertical cap drag + `3,600 deg/s` `1:1` halo tracking on all 6 knobs without per-step `audio_task_copy_stats()`; replace the 48 meter `lv_obj_t`s with two single-widget `LV_EVENT_DRAW_MAIN_END` bars invalidating only changed segment rows while keeping `LV_LABEL_LONG_SCROLL_CIRCULAR` on model/IR names and exposing live `FPS` telemetry via `LV_EVENT_RENDER_READY`; and scan `/sdcard` in `O(N)` via `dirent->d_type` into PSRAM catalogs with pooled modal row reuse.
- Files: `sdkconfig.defaults`, `main/main.cpp`, `main/console.cpp`, `main/sdcard.c`, `main/model_store.h`, `main/model_store.cpp`, `main/ir_store.h`, `main/ir_store.cpp`, `main/hmi/display_init.c`, `main/hmi/ui.cpp`, `ARCHITECTURE.md`, `README.md`
- Validation: pass on `ESP32-P4` rev `v3.2` (`/dev/ttyACM0`). Boot logs `1024x600 MIPI-DSI TRIPLE_PARTIAL active, GT911 @ 0x5D (100 Hz async, LVGL prio 6 Core -1)` and restores 8-channel `Ecstasy 101B Blue.nam` (`NAM-P4 PIE`) + `1,024`-tap `Mesa Oversized` IR + active `UAC 1.0` full-duplex streaming with zero `SPIRAM fallback` warnings (`heap internal 88503`). `stats`: `nam_blocks 45379`, `nam_played 45379`, `missed 0`, `io_errors 0`, `cycles_mean 452896` (`1.132 ms`), `cycles_max 459162` (`1.148 ms`, down from `518677`).

### 2026-11-27 — `GT911` touch fails on `I2C1` when `M144` / `ES8388` is disconnected

- Symptom: Booting without `M144` logged `GT911: touch_gt911_read_cfg(419): GT911 read error!` (`ESP_ERR_INVALID_RESPONSE`) when `M144` was completely unplugged, and `i2c.master: clear bus failed` when only `M144` `3V3` (`J1` Pin 1) was unplugged while `SDA`/`SCL` stayed attached.
- Root cause: Four factors affected shared `I2C_NUM_1` (`GPIO7`/`GPIO8`): (1) on cold power-up with floating `INT`, `GT911` latches backup address `0x14` (`ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP`), which `bsp_touch_new()` (`0x5D` only) never probes; (2) when `M144` is removed, its `4.7 kOhm` external pull-ups disappear, slowing `SDA`/`SCL` rise time across the 15-pin DSI FPC so `100 kHz` `GT911` transfers NACK while `<= 50 kHz` succeeds (`I2C1 scan: 0x14 0x18`); (3) ESP-IDF `i2c_master_probe()` omits `s_i2c_hw_fsm_reset()` on NACK while `i2c_master_bus_reset()` clocks 9 raw `SCL` pulses without a STOP frame; and (4) leaving `SDA`/`SCL`/`GND` wired to an unpowered `M144` (`3V3` disconnected) clamps `SDA`/`SCL` low via ESD diodes.
- Fix: Probe `ES8388` via synchronous `i2c_master_transmit_receive()` and remove absent `ES8388` / `M144` device handles; enable internal pull-ups on `GPIO7`/`GPIO8` in `board_audio_init_i2c()`; detect `GT911` across both `0x5D` and backup `0x14` and run `GT911` panel I/O at `40 kHz` (`DISPLAY_TOUCH_I2C_HZ`) in `display_init.c`.
- Files: `components/es8388_audio/es8388_audio.c`, `components/audio_module/include/audio_module.h`, `components/audio_module/audio_module.c`, `main/board_audio.c`, `main/main.cpp`, `main/hmi/display_init.c`, `main/CMakeLists.txt`
- Validation: pass. With `M144` completely disconnected, boot logs `ES8388 codec (0x10) not detected (ESP_ERR_NOT_FOUND); I/O falling back to USB audio`, `GT911: TouchPad_ID:0x39,0x31,0x31`, and `1024x600 MIPI-DSI active, GT911 touch active @ 0x14`; `audio` reports `i2s_codec offline (fallback to usb)` and `active=usb (fallback)` with responsive touch UI.

### 2026-11-26 — `nam_p4` `MALLOC_CAP_INTERNAL` spilled into LP `RTCRAM` and starved `SDMMC` DMA

- Symptom: Loading an 8-channel `NAM-P4 PIE` model logged `SPIRAM fallback for p4_hist`, `sdmmc_cmd: allocate_dma_buf: not enough mem, err=0x101`, and `rms_error 0.114..0.152` on silicon even though the exact same `nam_p4_a2.cpp` class achieved `rms_error 0.000080..0.000175` on host and `nam_p4_self_test` passed with `max_lsb_diff = 0` on `L2MEM`.
- Root cause: `ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL` at `buffer_height = 20` consumed `120 KiB` of HP `L2MEM` (`RETENT_RAM`), leaving `144 KiB` of `L2MEM` plus `31 KiB` of LP `RTCRAM` (`0x50108xxx`) and `7 KiB` of `SPM` (`0x30100xxx`). Allocating `SramBuf` with `MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT` (without `MALLOC_CAP_DMA`) exhausted `L2MEM` (starving `sdmmc_write_blocks` of 512-byte DMA buffers) and placed middle layer buffers into `RTCRAM`/`SPM`, which are not accessible to 128-bit HP PIE vector loads.
- Fix: Switch `display_init.c` to `DOUBLE_PARTIAL` with `buffer_height = 10` (freeing `80 KiB` of `L2MEM`), size `NamP4A2Model` history rings to `max_lookback + mbs` (`121.9 KiB` total), allocate `SramBuf` strictly with `MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT` while preserving a `24 KiB` `L2MEM` DMA reserve for `SDMMC`, and bump `NAM_P4_CACHE_VERSION` to `3`.
- Files: `main/hmi/display_init.c`, `components/nam_p4/nam_p4_a2.cpp`, `components/nam_p4/p4_a2_kernels.S`, `components/nam_p4/include/nam_p4.h`
- Validation: pass. 8-channel `NAM-P4 PIE` runs at `cycles_mean 402426` (`1.006 ms`), `cycles_max 407839` (`1.020 ms`), `nam_played 2300 / 2300`, `missed 0`, `io_errors 0`, `output_nam 1`, `total_latency_ms 3.27`, `rms_error 0.000146` (`Deluxe Reverb`) / `0.000177` (`Ecstasy 101B Blue`), `.p4cache` saved and restored in `709.0 ms` across reset with `92471` bytes internal heap free.

### 2026-11-26 — `nam_p4` `l1x1_w` quantization clipped when `LeakyReLU` shrank negative `z`

- Symptom: On `Fender Deluxe Reverb ... - Nano-ReLU.nam`, `nam_p4` calibrated `rms_error 0.086038` (`> 0.001` target).
- Root cause: Layers with large negative pre-activation bias had small `Sz[li]` (sized for pre-activation `max |z|`), while `LeakyReLU(0.01)` attenuated negative excursions `100x` so `Sx[li+1]` was `~1000x` larger than `Sz[li]`. `Sx[li+1] / Sz[li]` pushed `shift_1x1` to the lower clamp `1` and saturated `l1x1_w` at `32767`.
- Fix: Forward-bound `Sz[li]` and `Sx[li+1]` during calibration so `shift_z` and `shift_1x1` stay `>= 2` without weight clipping, guard `SetMaxBufferSize` against duplicate allocation on `Reset()`, and bump `NAM_P4_CACHE_VERSION` to invalidate old `.p4cache` files.
- Files: `components/nam_p4/include/nam_p4.h`, `components/nam_p4/nam_p4_a2.cpp`
- Validation: pass. Silicon `rms_error` measured `0.000146` (`Deluxe Reverb`) and `0.000177` (`Ecstasy 101B Blue`).

### 2026-11-26 — Electrical microphonic feedback squeal on `M144` + `ES8388`

- Symptom: High-gain NAM models exhibited a microphonic positive-feedback oscillation in the headphones even with no acoustic microphone connected.
- Root cause: Three electrical paths on the `M5Stack Module Audio` (`M144`) coupled headphone output back into `ES8388` `LIN1`: (1) the TRRS jack (`J2`) routes stereo TRS headphone sleeve return current (`I_L + I_R`) through `U6` (`FSUSB42MUX`, `~6.5 ohm`), which is AC-coupled via `C9` into `MIC_MONO_IN` (`LIN1`); (2) `STM32G030` register `0x00 = 1` (`LIN_MIC_PU_EN`) enabled the `Q1`/`Q2` `3.3 kOhm` electret bias pull-up from `AUDIO_VDD` (shared with the codec output rail) onto the `J1` input tip; and (3) `ES8388` input PGA was set to `+24 dB` (`16x`), adding `24 dB` of loop gain while `LOUT1`/`ROUT1` were at `0 dB` (`0x1E`) in-phase (`I_L + I_R = 2 * I_L`).
- Fix: Disable `M144` electret mic bias (`0x00 = 0x00`, keeping `J1` AC-coupled via `R9`/`C14` to `LIN1`); set `ES8388` input PGA to `0.0 dB` unity (`0x09 = 0x00`) and disable ALC (`0x12 = 0x00`); enable `DAC_INVR` + `ClickFree` (`0x1C = 0x18`) to invert `ROUT1` `180 deg` with matched `-9 dB` `LOUT1`/`ROUT1` (`0x2E = 0x18`, `0x2F = 0x18`) and `LOUT2`/`ROUT2` powered off (`0x04 = 0x30`) while driving identical dual-mono samples on both I2S TX channels in all modes so `I_L + I_R == 0` cancels `U6` sleeve return current.
- Files: `components/es8388_audio/es8388_audio.c`, `main/board_audio.c`, `main/main.cpp`, `main/audio_task.cpp`, `ARCHITECTURE.md`
- Validation: pass. Microphonic feedback oscillation eliminated across clean and high-gain 8-channel models.

### 2026-11-26 — 3-channel A2-Lite `.nam` misses 1.333 ms deadline under PSRAM XIP + LCD DMA

- Symptom: On `Ecstasy 101B Blue.nam` (`SlimmableContainer`), `slim lite` (`3ch`) measured `cycles_mean 630841` (`1.58 ms` > `466666`-cycle wait budget), leaving `nam_played 0`, `output_nam 0`, and `missed 2208`, while `slim full` (`8ch` float baseline) measured `3899268` cycles (`9.75 ms`).
- Root cause: `NAM Core` `A2FastModel<3>` placed its 23 layer history rings and weights in PSRAM (`CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=1024`) and executed `.text` from PSRAM XIP on a single core while the `1024x600` 60 Hz RGB565 DPI LCD streamed `73.7 MB/s` over the same Hex PSRAM bus. `A2EspS3Model<3>` in `components/namb/a2_esp_s3.cpp` was only wired to `.namb` binary files, ran `[0..32)` sequentially before calling `parallel(32, 64)`, performed `1024` redundant head `memcpy` calls per block, and lost `_head_b` because `dsps_dotprod_f32_arp4` overwrites `*dest`.
- Fix: Route `.nam` JSON 3-channel A2 `WaveNet` models (standalone and `SlimmableContainer` `submodel[0]`) to `A2EspS3Model<3>`, allocate `L.conv_w` (`5.9 KB`) and `L.history` (`~54 KB`) in internal SRAM (`MALLOC_CAP_INTERNAL`) with `IRAM_ATTR` kernels, compute the 16-tap head directly over contiguous `_head_history` via `dsps_dotprod_f32` (`+ _head_b`), and wire lock-free concurrent dual-core slice execution (`Core 1` `[0..32)` + `Core 0` `[32..64)`) via `nam::namb_set_parallel_fn`. Keep 8-channel `submodel[1]` on `NAM Core` `A2FastModel<8>` in PSRAM for the M4 float baseline.
- Files: `components/namb/a2_esp_s3.cpp`, `main/audio_task.cpp`, `main/model_store.cpp`, `ARCHITECTURE.md`
- Validation: pass. `Ecstasy 101B Blue.nam` (`slim lite`, 3ch) runs at `cycles_mean 250243` (`0.63 ms`), `cycles_max 288446`, `nam_blocks 2687`, `nam_played 2687`, `missed 0`, `io_errors 0`, `output_nam 1`, `total_latency_ms 3.27`. `slim full` (8ch float baseline) measures `cycles_mean 3900021` (`9.75 ms`), `io_errors 0`.

### 2026-11-26 — `12.288 MHz` I2S `MCLK` couples NACK errors onto external `ES8388` I2C

- Symptom: Connecting `I2S0_MCLK` (`J1` Pin 7 `GPIO23` -> `M144` Pin 22) caused `E (...) I2C_If: Fail to read/write to dev 20` during `esp_codec_dev_open` and intermittent `ESP_FAIL` on runtime `hw_bypass` commands, while disconnecting `MCLK` eliminated all I2C errors.
- Root cause: Four factors compounded across the external DuPont harness: (1) `bsp_i2c_init()` in `esp32_p4_function_ev_board_noglib` omits `.glitch_ignore_cnt`, leaving the `I2C1` hardware digital glitch filter disabled (`0`); (2) `I2S0` output pads defaulted to `GPIO_DRIVE_CAP_2` (`20 mA`, ~18 ohm, zero series resistor), causing `12.288 MHz` transmission-line ringing at `ES8388` QFN-28 Pin 1 (`MCLK`, adjacent to Pin 28 `SDA` and Pin 27 `SCL`) and `J1` Pin 7 (adjacent to `J1` Pin 5 `SCL`); (3) `esp_codec_dev`'s default `audio_codec_ctrl_i2c` runs at `100 kHz` with zero retries; and (4) `es8388_audio_open` initialized `I2S0` before programming `ES8388`'s initial 32 registers.
- Fix: Enable the 7-cycle (`175 ns` at `40 MHz` XTAL) hardware glitch filter on `I2C1` via `i2c_ll_master_set_filter` + `i2c_ll_update` in `board_audio_init_i2c()`; set `GPIO_DRIVE_CAP_0` (`5 mA`, ~75-85 ohm source termination) on `mclk`, `bclk`, `ws`, and `dout` before enabling `I2S0`; program `ES8388` initial registers before starting `I2S0`; and replace `audio_codec_new_i2c_ctrl` (plus `audio_module` I2C writes/reads) with `50 kHz` SCL timing, 4-attempt bounded retries (`1.5 ms` backoff), and a `3 ms` `STM32G030` post-write settle delay.
- Files: `main/board_audio.h`, `main/board_audio.c`, `main/main.cpp`, `main/CMakeLists.txt`, `components/es8388_audio/include/es8388_audio.h`, `components/es8388_audio/es8388_audio.c`, `components/audio_module/audio_module.c`, `README.md`, `ARCHITECTURE.md`
- Validation: pass. Boot with `MCLK` connected logs `ES8388 open` and `1024x600 MIPI-DSI + GT911 touch active`, and repeated `hw_bypass 0`/`1` commands succeed with zero I2C errors.

### 2026-11-26 — `SW_CPU_RESET` faults at `0x4ff67580` inside `prvInitialiseNewTask`

- Symptom: On `rst:0xc (SW_CPU_RESET)` when USB-JTAG OCD was not attached, Core 0 panicked with `Store access fault` (`MCAUSE = 7`, `MTVAL = 0x4ff67580`) inside ROM `_vfiprintf_r` / `memset` called from `prvInitialiseNewTask` (`tasks.c:1044`) while initializing `main_task`.
- Root cause: In ESP-IDF `v6.2-dev` `components/esp_hw_support/port/esp32p4/cpu_region_protect.c:125`, `esp_cpu_configure_region_protection_rev_v3()` omits `PMP_ENTRY_CFG_RESET(4..9)` before `PMP_ENTRY_SET_CACHED_AND_UNCACHED` in the `CONFIG_ESP_SYSTEM_MEMPROT=y` non-OCD branch, OR-ing bits onto bootloader PMP entries and leaving part of internal DRAM read-only.
- Fix: Set `# CONFIG_ESP_SYSTEM_MEMPROT is not set` (and replace deprecated `CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY` with `CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM=y`) in `sdkconfig.defaults`.
- Files: `sdkconfig.defaults`
- Validation: pass. Clean reconfigure, flash, and reset boot to `nam>` without `Store access fault`.

### 2026-11-26 — Headless P4 BSP build fails on `esp_lcd_types.h`

- Symptom: `idf.py build` for `esp32p4` failed in `main/board_audio.c` and `main/main.cpp` with `fatal error: esp_lcd_types.h: No such file or directory` from `managed_components/espressif__esp32_p4_function_ev_board_noglib/include/bsp/display.h`.
- Root cause: `espressif/esp32_p4_function_ev_board_noglib` 5.2.3 lists `esp_lcd` under `PRIV_REQUIRES`, while its public header `bsp/esp-bsp.h` includes `bsp/display.h` -> `esp_lcd_types.h`. `main/CMakeLists.txt` declares an explicit `REQUIRES` list, so `esp_lcd` headers were not propagated.
- Fix: Add `esp_lcd` to `REQUIRES` in `main/CMakeLists.txt`.
- Files: `main/CMakeLists.txt`
- Validation: `idf.py build` succeeded and produced `build/esp-nam.bin` (`0x153ff0` bytes) for `esp32p4`.

### 2026-11-24 — Two model loads tuned at once

- Symptom: Boot logged `tuning deluxe_nano.namb`, then a console `model deluxe_full.namb` logged a second `tuning` 0.5 s later. Both calls share the tuner worker and the SRAM arena.
- Root cause: `console_start` runs before `model_store_prepare`. `audio_task_hold_nam` is not a mutex, so a second caller returned while the first load was still inside `prepare_tuned`.
- Fix: `model_store_prepare`, `model_store_load`, and `clear_model` take one mutex before the audio hold.
- Files: `main/model_store.cpp`
- Validation: pass. After the fix, boot loaded `/sdcard/deluxe_full.namb.s3cache` once. `stats`: `nam_played 7202`, `missed 0`, `stage_a_ms 0.976`, `stage_b_ms 1.058`, `output_nam 1`. No second `tuning` line.

### 2026-11-23 — LSTM result never reaches the DAC

- Symptom: `model lstm.nam` prints output gain 19.84 dB and `bypass 0`. `stats` shows `nam_blocks 1891`, `nam_played 0`, `output_nam 0`, `missed 14191`, `cycles_mean 357941`, `cycles_max 553566`, `budget_cycles 320000`, `process_ms 1.49`. The headphones stay dry.
- Root cause: The DAC takes a block only when `s_done_cycles` is at or under 320000, and the mean is 357941. `nam_task` also calls `vTaskDelay(1)` before publishing an over-budget block. The tick rate is 100 Hz, so that wait is 10 ms. Finished blocks appear about once per tick and then fail the cycle test. The LSTM cell calls `tanhf` because `using_fast_tanh` is false.
- Fix: `app_main` calls `Activation::enable_fast_tanh()` before audio starts. `nam_task` publishes `s_done_seq` before any delay, and delays only when the block exceeds 4 ms.
- Files: `main/main.cpp`, `main/audio_task.cpp`, `ARCHITECTURE.md`
- Validation: pass. `model lstm.nam`, `gain_db -2.0`, `output_db 19.84`, `bypass 0`. `blocks 155126`, `nam_blocks 137349`, `nam_played 137345`, `missed 14`, `io_errors 0`, `cycles_max 376814`, `cycles_mean 163616`, `budget_cycles 320000`, `process_ms 0.68`, `output_nam 1`.

### 2026-11-23 — Stored Philippe model aborts boot

- Symptom: Boot prints `task_wdt` for IDLE0 while `main` is inside `WaveNet::prewarm`, then `nam_task create failed`, then `ESP_ERROR_CHECK` aborts in `console_start` at `esp_console_new_repl_stdio`. The chip reboots and repeats. The stored name is `Phillipe P LaneyGH100S-Lo-AfterBreakUp-ESR0,001.nam`. After the read, internal heap is 9467 bytes.
- Root cause: `model_store_prepare` loads that model before `nam_task` (24576 bytes) and the console task (32768 bytes) allocate their stacks from internal RAM. The resident model leaves 9467 bytes. `console_start` treats the failed create as fatal, and NVS still names the same file, so the next boot does it again. `Reset` also runs longer than the 5 s idle-task watchdog.
- Fix: Start the audio tasks and the console first, with bypass on. Load the stored model after those stacks exist, and publish it with `audio_task_release_nam`. Pause the task watchdog around `Reset`. A failed console create logs and returns.
- Files: `main/main.cpp`, `main/model_store.cpp`, `main/audio_task.cpp`, `main/console.cpp`, `ARCHITECTURE.md`
- Validation: pending. Boot reaches `nam> ` with the Philippe model loaded and no `task_wdt` line.

### 2026-11-23 — Live A2 starves the DAC and IDLE1

- Symptom: Constant loud buzz in the headphones. Every 5 s the log shows `task_wdt` for IDLE1 on CPU 1. The backtrace is `audio_task` inside the WaveNet Eigen product.
- Root cause: The M2 measurement put A2 at about 5,986,203 cycles per 64-frame block, about 25 ms at 240 MHz. The block period is 1.333 ms. The DMA holds 4 descriptors, 5.3 ms per direction. `audio_task` ran `nam_amp_process` between the codec read and the codec write, so the DAC ran out of samples and the task did not block. IDLE1 did not run. Register `0x10` is still National from the jack-map fix.
- Fix: `audio_task` reads and writes every period. `nam_task` runs the model at a lower priority on the same core. The DAC receives the NAM block only when the cycle count is inside the budget. Otherwise that period copies the input. After an over-budget block, `nam_task` delays one tick so IDLE1 feeds the watchdog.
- Files: `main/audio_task.cpp`, `main/audio_task.h`, `main/console.cpp`, `main/main.cpp`, `ARCHITECTURE.md`
- Validation: pass. No `task_wdt` lines. Input is clear, and the loud buzz is gone. `io_errors 0`, `nam_played 0`, `output_nam 0`, `budget_cycles 320000`, `process_ms 26.33`. While `bypass` stayed 0, `missed` rose one for one with `blocks` (84291). `cpu1_busy_pct` settled at 81.

### 2026-11-23 — Watchdog idle hook splits the sample dump

- Symptom: Both models print `frames 2048`, `blocks 32`, and cycle counts. `offline render done` and `passthrough running` follow. The console also prints `esp_task_wdt_reset(731): task not found` about every 10 ms, including in the middle of hex words.
- Root cause: `esp_task_wdt_delete` on the idle tasks leaves the idle hook registered. That hook still calls `esp_task_wdt_reset`. With the idle task unsubscribed, the reset logs `task not found` on the same UART as the sample dump. One 64-frame block measures about 58 ms, so the earlier multi-second backtrace was the watchdog print itself.
- Fix: `esp_task_wdt_deinit` for the offline render, then `esp_task_wdt_init` with the 5 s idle-task configuration. Deinit removes the idle hook.
- Files: `main/main.cpp`
- Validation: pass. The sample dump has no `task_wdt` lines. `compare_dump.py` reports `frames 2048 of 96000` and `max_abs_error` 1.990702e-08 for `wavenet_a1_standard`, 5.20958565e-09 for `A2`.

### 2026-11-23 — Offline NAM render trips the task watchdog

- Symptom: After `NAM core 0.6.0`, the monitor prints `task_wdt` every 5 s. IDLE0 did not reset. CPU 0 is `main`. The backtrace stays in `nam_amp_render` → `WaveNet::process` → `std::tanh` and Eigen GEMM. No `model wavenet_a1_standard` line.
- Root cause: The task watchdog watches the idle tasks with a 5 s timeout. The first timeout printed a long backtrace at 115200 baud, and that print kept IDLE0 from running, so the timeout repeated. One 64-frame block later measured about 58 ms. Feeding the watchdog from `main` does not feed IDLE0.
- Fix: Unsubscribe both idle tasks from the task watchdog for the offline render and subscribe them again afterwards. Render the first 2048 frames (32 blocks). `tools/compare_dump.py` compares that prefix with the host golden.
- Files: `main/main.cpp`, `tools/compare_dump.py`, `ARCHITECTURE.md`
- Validation: the panic backtrace stopped. The idle hook still logged. See the entry above.

### 2026-11-23 — TRS output buzzes in the TRRS jack

- Symptom: TRS input is audible. A constant buzz remains with the input disconnected. The listening plug is a stereo TRS plug, in the module's TRRS jack.
- Root cause: register `0x10` was left at its power-up value, 0 (CTIA). A TRS sleeve meets the TRRS ring. National mode puts ground on that ring. CTIA puts the mic contact there, so the headphone return sits on the mic node. The headphones are not an OMTP headset. Register `0x10` only maps the jack contacts. M5's TRS example writes `AUDIO_HPMODE_NATIONAL` (1). Register `0x11` was also left untouched. The TRS input jack and the headset mic share LIN1.
- Fix: write `0x10` = 1 and `0x11` = 0. The TRS input mic at `0x00` stays open.
- Files: `components/audio_module/audio_module.c`, `components/audio_module/include/audio_module.h`, `main/main.cpp`, `ARCHITECTURE.md`
- Validation: the constant buzz is gone. A low buzz remains with the input open. ES8388 `ADCPOWER` 0x09 already has the mic bias off. PGA is 24 dB on an open LIN1/RIN1, and the passthrough plays that ADC noise.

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

### 2026-11-24 — `task_wdt` IDLE1 inside `parallel_dispatch`

- Symptom: `model deluxe_nano.namb` loads (loudness `-17.79 dB`). `task_wdt` then reports IDLE1. CPU 1 stays in `nam_task`. Backtrace stops in `parallel_dispatch` at `xTaskNotifyGive`.
- Root cause: That notify wakes `nam_worker0` on Core 0 and waits for the other core's scheduler. Core 0 is still in `audio_task` (priority 19), so the scheduler never switches to the worker. The Core 1 wait never yields, so IDLE1 misses the watchdog.
- Fix: `audio_task` wakes `nam_worker0` with `xTaskNotifyGive` on Core 0, then blocks. Slice handoff is atomics plus `taskYIELD`. `nam_task` does not notify the worker. The worker sleeps in `ulTaskNotifyTake` between blocks so IDLE0 runs. `parallel_dispatch` runs the slice inline when no live block is active, so `Reset`/`prewarm` does not wait on the worker. Worker stack is `16384`. Worker priority stays 18. Priority 20 starves IDLE0 and stalls the slice. A block already in flight is not submitted again. Cycle stats are recorded in `nam_task`.
- Files: `main/audio_task.cpp`
- Validation: pass for the watchdog. `deluxe_nano.namb` loads, loudness `-17.79 dB`, `load+Reset` 382.8 ms. No `task_wdt`. `nam_blocks` advances. `cycles_mean` 922446 (`process_ms` 3.84), `cycles_max` 1387791, `budget_cycles` 320000. `nam_played` 0, `output_nam` 0, `missed` tracks `blocks`. The block is over the 1100 us deadline, so the DAC stays on the dry input. `io_errors` 0. `total_latency_ms` 3.27.

### 2026-11-24 — NVS still held a `.nam` name after `.namb`-only cutover

- Symptom: Boot tried `lstm.nam` from NVS and logged `NAMB: invalid magic number`. `models` printed `no .namb files`.
- Root cause: NVS key `nam/model` still stored a pre-cutover `.nam` filename. Firmware now accepts `.namb` only.
- Fix: `model_store_prepare` clears NVS when the stored name fails the `.namb` filter; rejected loads also erase NVS.
- Files: `main/model_store.cpp`
- Validation: Rebuild and flash. Boot log no longer attempts `lstm.nam` after NVS clear. Latency telemetry reports `total_latency_ms 3.27` with `BOARD_AUDIO_DMA_DESC=2`.

## Template

### YYYY-MM-DD — short title

- Symptom:
- Root cause:
- Fix:
- Files:
- Validation:
