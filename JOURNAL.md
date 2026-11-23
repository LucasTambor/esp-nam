# Journal

Bugs found and fixed in this repository. One entry per fix. Newest entry at the top.

## Entries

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
