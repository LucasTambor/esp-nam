---
name: esp-nam-rules
description: >-
  Rules for the esp-nam ESP-IDF Neural Amp Modeler firmware on the
  ESP32-P4X-Function-EV-Board with the M5Stack Module Audio. Use when editing
  this repository, adding firmware, touching NAM Core, ES8388, I2S,
  JOURNAL.md, or ARCHITECTURE.md.
---

# esp-nam rules

## Communication

Use ICAO phraseology with the user. Short, active sentences. No filler. State only facts. Separate blocks for status, action, and result.

## Evidence

Read the concrete implementation before writing code. Do not guess pin maps, register sequences, NAM APIs, or component behavior. Cite the file or datasheet that was read.

## Milestones

Implement one milestone, then stop.

Deliver a numbered validation procedure:

1. Hardware connections.
2. Build and flash commands, with the project path and the serial port when known.
3. Actions on the board and the serial console, in order.
4. Pass criteria as observable output.
5. Fail criteria and what to paste back.

A failure report authorizes a fix inside the current milestone only. Issue a new validation procedure after the fix.

A pass report does not authorize a commit or the next milestone. Continue only when the user commands it. That command authorizes the signed commit for the finished milestone and the start of the next one.

## Git

Do not change git config. Do not pass `--author`. Do not set `GIT_AUTHOR_*` or `GIT_COMMITTER_*`.

One commit per milestone, only after the user commands it. Conventional Commits: `chore` for M0, `feat` for M1–M3, `perf` for M4.

Sign without writing config:

```bash
git -c gpg.format=ssh -c user.signingkey=/home/tambor/.ssh/id_ed25519.pub commit -S -s -m "$(cat <<'EOF'
type(scope): summary

EOF
)"
```

If SSH signing fails, stop. Do not create an unsigned commit.

Do not stage `reference/`.

## Layers

`main/` is this product: pin map, model choice, tasks, console.

`components/` and registry components are libraries. A library takes pins, rates, and buffers as arguments. It does not embed a board pin map, a model choice, a console, or a FreeRTOS task.

`main/` may include library headers. Libraries do not include `main/` headers.

`components/nam_amp` is the only caller of `nam_riscv_process`. No application file calls `nam_riscv_process` directly.

## Registry

Search the ESP Component Registry before writing a driver. Read that component's API. Use it when the chip and the pins match. Record a rejection in `ARCHITECTURE.md` when they do not. Do not reimplement a registry driver.

## NAM Engine

`components/nam_riscv` is a standalone, zero-submodule ESP-IDF component targeting PIE-capable RISC-V SoCs (`CONFIG_SOC_CPU_HAS_PIE`, no scalar fallback). Do not add external `NAM Core` or `nam-binary-loader` dependencies. Do not copy coyopedal kernels. Those are GPLv3.

## Journal

When a bug is found and fixed, append one entry to `JOURNAL.md`: date, symptom, root cause, fix, files, validation. Do not put bug history in `ARCHITECTURE.md`.
