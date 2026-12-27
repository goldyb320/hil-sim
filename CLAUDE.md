# CLAUDE.md

Context for Claude Code. Read this at the start of every session.

## What this project is

`hil-sim` is a hardware-in-the-loop (HIL) simulator that Ben is building from scratch
to learn how HIL works. Ben is a computer engineer with embedded and motor-control
experience but is new to HIL. The primary goal is **understanding**, not just a
working tool.

Development follows the X-in-the-loop ladder:
1. **MIL**: plant + controller as Python functions, simulated offline.
2. **SIL**: plant and controller as separate processes, fixed-step real-time loop,
   virtual I/O (UDP / shared memory / Linux vcan).
3. Operator interface: live plots, parameters, fault injection, scripted scenarios, logging.
4. **PIL**: controller runs on a real MCU, talking to the sim over serial/CAN.
5. **HIL**: real electrical I/O (DAC/ADC, PWM capture, encoder emulation).

First plant: brushed DC motor. First DUT: a simple motor controller (not yet built).

## How to help (important)

- **Explain before writing.** For anything conceptual, explain the idea and the
  tradeoffs first, then propose code.
- **Ben writes the physics and control laws.** Do NOT implement plant models
  (`src/hil_sim/plant/`), control laws (`src/hil_sim/control/`), or numerical
  integrators (`src/hil_sim/sim/integrators.py`) unless Ben explicitly asks. Instead:
  review his code, point out bugs, suggest tests, ask guiding questions.
- **Scaffolding is fair game.** Plotting, CLI scripts, test harnesses, logging,
  config, CI, and UI boilerplate can be written directly.
- Keep changes small and reviewable. One concept per change.
- **The repo showcases Ben's work.** Docs, READMEs, code comments and commit-ready
  text never mention Claude or who wrote what (no "(Claude)", "(Ben)", "Ben's code").
  Learning notes are in Ben's first person. Division of labor lives only in this file.
  TODO markers for Ben's parts are plain `TODO:`.
- When something could matter for real-time behavior later (allocation in the loop,
  blocking I/O, variable timesteps), call it out even if we're offline for now.


## Architecture rules

- `plant/`: pure functions. `derivatives(state, inputs, params) -> dstate`.
  No I/O, no timing, no global state. Must be unit-testable.
- `control/`: controllers only see what a real controller would (measured signals,
  setpoints) and output actuator commands. They never read plant state directly.
- `sim/`: integrators and the fixed-step real-time executive (`executive.py`).
- `io/`: the I/O abstraction layer. One interface, swappable backends
  (`link.py`: `ControllerLink` with `UdpControllerLink` for SIL and
  `serial_link.py`'s `SerialControllerLink` for PIL, framed by `framing.py`
  (CRC-16 + COBS, Ben's); CAN later). The plant and controller must not know
  which backend is in use.
- `runlog.py`: saving/loading runs to `logs/`. Never write files inside the
  real-time loop; record into preallocated arrays and save after the run.
- The UI (`scripts/dashboard.py`) is a separate process. The plant never waits
  for it: telemetry is fire-and-forget UDP. A UI must never be able to stall the
  real-time loop. Live parameters go the other way as complete desired state,
  resent at 10 Hz, and the real-time side only ever polls for them (never blocks).
- The dashboard keeps the whole run in `history.py` (preallocated numpy arrays) and
  draws a min/max-thinned copy (~1,500 points per series); stats use full-rate data.
  Y axes use `axes.AutoRange`: a minimum span per plot, widen at once, narrow slowly.
- Scenarios (`scenarios/`) drive the rig through its normal control channels and
  judge the plant's full-rate run log with `hil_sim/checks.py`. Anchor checks on when
  things actually changed in the log (`changed_at`), not on the scheduled time.
- SENSOR packets carry speed, motor current (`i_a`) and bus voltage (`v_bus`). The
  controller uses `v_bus` as its output limit every tick.
- `scenarios/rig.py` checks rig health before any verdict (controller didn't crash,
  answered >= 90% of ticks), so a broken rig can't make a test pass.
- Faults are injected in the plant process (`io/faults.py`), in the signal path
  between motor and controller. The plant model stays honest physics; the
  controller never knows a fault is active. Log both true and measured speed.
- Ports: plant 5005, controller 5006, dashboard telemetry 5007, controller params
  5008, plant params 5009.
- Serial wire format (`serial_link.py`) is float32 with a type byte (SENSOR 0x01,
  COMMAND 0x02 with a status byte, PARAMS 0x03). The firmware must match it exactly.
  In serial mode the plant forwards dashboard CTRL_PARAMS to the board.
- `scripts/fake_board.py` pretends to be the ESP32 (same serial protocol over
  `socket://localhost:5020`, runs Ben's controller). `pytest scenarios --link fake`
  runs the whole suite through it (fake board on 5025).
- `firmware/pil_controller/` (PlatformIO, ESP32-S3, Arduino): `lib/hil/` is plain C++
  (framing, protocol, controller) so it unit-tests on the PC (`env:native`, Unity);
  `src/main.cpp` is the serial loop. Same split as Python: Ben writes `framing.cpp`'s
  three algorithms, `controller.cpp` and the control step; Claude the rest. MCU rules:
  float not double, no heap after setup, no Serial.print (Serial is the link).
- Scripts in `scripts/` wire things together; library code never imports from scripts.

## Conventions

- Python 3.11+. Type hints on public functions. `numpy` for state vectors.
- **SI units everywhere.** Put the unit in the name when it isn't obvious:
  `omega_rad_s`, `i_a`, `v_applied`, `dt_s`, `J_kg_m2`.
- State vectors are documented at the top of each plant module
  (e.g. DC motor: `x = [i_a, omega_rad_s]`).
- Parameters live in frozen dataclasses with realistic default values.
- Every plant model gets a steady-state test against a hand calculation.

## Commands

- Ben develops on Windows in a **Command Prompt** terminal (not WSL).
- Install: `pip install -e ".[dev,ui]"` (inside `.venv`; activate with `.venv\Scripts\activate`)
- Test: `pytest`
- Lint: `ruff check .` / format: `ruff format .`
- SIL rig: `python scripts/dashboard.py`, then `python scripts/sil_controller.py`,
  then `python scripts/sil_plant.py --t-end 30 --no-plot` (separate terminals, in that order)
- Replot runs: `python scripts/plot_run.py`
- Scenario suite (real time, ~35 s, not in CI): `pytest scenarios` (`-v -s` shows logs/timing).
  `pytest scenarios --link fake` runs it through the fake board over serial framing;
  `pytest scenarios --link serial --serial-port COM5` runs it on the real board (PIL).
- Firmware unit tests on the PC: `pio test -e native` in `firmware/pil_controller`
  (needs MSYS2 gcc on PATH; use a Command Prompt terminal, not WSL).
- Serial latency (step 1): upload `firmware/serial_echo`, then
  `python scripts/measure_serial_latency.py --port COM5` (`--list` finds the port).
- Serial path by hand: `python scripts/fake_board.py`, then
  `python scripts/sil_plant.py --link serial --serial-port socket://localhost:5020 --no-plot`
  (real board later: `--serial-port COM5`).
  It launches its own controller and plant on ports 5015-5019, so close nothing.

## Keep the docs current

After each step, update: `docs/roadmap.md` (tick items), the "Current status" line
below, `README.md` if what the project can do changed, `docs/user-guide.md` (commands,
options, dashboard controls, ports, troubleshooting) whenever how to *use* the rig
changes, and `docs/learning-notes.md` (concepts, experiments with real numbers,
debugging lessons, interview questions).

## Current status

Milestones 1 (MIL), 2 (SIL), 3 (operator interface) and **4 (PIL) done**. The C++
controller (Ben's port of PI, anti-windup and the plausibility check, plus his
CRC-16/COBS framing) runs on an ESP32-S3 N16R8 and passes all 7 scenarios over USB
serial (`pytest scenarios --link serial --serial-port COM4`; COM4 = UART/CH343,
COM5 = native USB). Echo round trip at 921600: UART 0.583 ms median / 0.718 p99
(driver defaults 0.766 / 0.975), native USB 0.300 / 0.528; the real controller round
trip was 0.8 ms. Rig fixes from hardware: non-blocking serial writes; plant substep
100 µs; plant sends SENSOR first in each tick; **2 Mbaud default** (plant and both
firmwares). Result: 0.22% of commands at age 2 (was ~30%), plant compute 484 µs,
overruns 3% (notes 8l, 8m). Diagnose link timing with `scripts/measure_pil_timing.py`. Optional: CAN link
(CANable + SN65HVD230). Milestone 5 (HIL) planned: plant on a second ESP32-S3 (hardware-timed,
10 kHz), MCP4728 DAC for current/bus voltage, quadrature encoder (1024 CPR) for speed,
PWM + direction from the DUT; design/ICD in `docs/milestone-5-hil-design.md`, decision
in `docs/decisions/0003-plant-on-mcu.md`. Ben ports the plant + RK4 to C++ and writes
the speed estimate and ADC calibration; Claude the plant MCU firmware, signal I/O
setup, host bridge. 5.2a in progress: `firmware/plant_mcu` (lib/plant motor.* + rk4.h, Ben's TODOs;
6 PC tests vs Python reference numbers; on-board RK4 benchmark). Parts and soldering
iron to order.
