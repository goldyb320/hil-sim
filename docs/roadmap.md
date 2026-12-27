# Roadmap

## Milestone 1: MIL, DC motor (done)
- [x] Implement `derivatives()` in `plant/dc_motor.py`
- [x] Implement `euler_step` and `rk4_step`
- [x] `pytest` passes (steady state matches hand calc)
- [x] Run `scripts/run_step_response.py`; find the dt where Euler goes unstable and
      relate it to L/R
- [x] Implement `PIController`, close the speed loop, tune it (with anti-windup + tests)
- [x] Add a load-torque step and a frozen-sensor fault

## Milestone 2: SIL (done)
- [x] Measure the machine's real-time timing floor (`scripts/measure_timing.py`)
- [x] Fixed-step wall-clock executive that measures jitter and overruns (`sim/executive.py`)
- [x] Split plant and controller into separate processes (UDP, `io/udp.py`)
- [x] Comm-loss watchdog on the plant/power-stage side
- [x] Structured logging to file and run comparison (`runlog.py`, `scripts/plot_run.py`)

## Milestone 3: Operator interface (done)
- [x] Step 1: live read-only dashboard fed by per-tick telemetry (`scripts/dashboard.py`)
- [x] Step 2: live controls (setpoint, gains, load) sent to the running rig
- [x] Step 3: fault-injection controls: sensor freeze/offset/noise/packet loss,
      command link cut, supply sag (`io/faults.py`, dashboard fault panel)
- [x] Dashboard keeps the whole run: scroll back in time, adjustable window, stats for
      the visible stretch (`history.py`)
- [x] Step 4: scripted scenarios with pass/fail (`pytest scenarios`; `scenarios/rig.py`,
      `hil_sim/checks.py`). The three controller exercises below are xfail scenarios.
- [x] Controller's setpoint and gains logged with every run (echoed in each COMMAND)

### Controller exercises (in `control/`), found by the rig
Each has a strict-xfail scenario in `scenarios/test_scenarios.py`; when a fix works,
the scenario XPASSes and pytest flags it: remove the xfail mark.
- [x] Bumpless gain changes: the controller stores the I term in volts (Ki·e·dt),
      so changing Ki no longer kicks the output (was +5.05 V)
- [x] Anti-windup that knows the real voltage limit: plant sends bus voltage and
      motor current in SENSOR; controller uses ±v_bus as its limits every tick
- [x] Sensor plausibility check: residual V − R·i − Ke·ω_meas, trip after 20 bad
      ticks in a row (|r| > 0.5 V), latch at 0 V (`control/plausibility.py`)

All three exercises are done; every scenario is enforced (7 passed, no xfails).

## Milestone 4: PIL (done; CAN optional)
Board: ESP32-S3-DevKitC-1 (ordered), link: USB serial; CAN (CANable + SN65HVD230) later.
- [x] PlatformIO installed; ESP32-S3 toolchain builds without a board
- [x] Step 1: measure the serial link's round-trip latency (UART port vs native USB)
  - [x] Ready: `firmware/serial_echo` (3 envs) + `scripts/measure_serial_latency.py`
  - [x] UART tuned: median 0.583 ms, p99 0.718 ms; UART defaults: 0.766 / 0.975 ms
  - [x] Native USB: median 0.300 ms, p99 0.528 ms (UART stays the main link)
- [x] Step 2: framed serial protocol with CRC, `--link udp|serial` in the plant,
      a fake board (Python) to test it end to end before the hardware arrives
  - [x] 2a: CRC-16/CCITT and COBS encode/decode (`io/framing.py`)
  - [x] 2b: link layer (`io/link.py`, `io/serial_link.py`), float32 wire format
  - [x] 2c: `scripts/fake_board.py`, plant `--link serial`, params forwarded to the
        board, `pytest scenarios --link fake` (7 passed)
- [x] Step 3: controller in C++ on the ESP32 (PI + anti-windup + plausibility check)
  - [x] Firmware skeleton (`firmware/pil_controller`): serial loop, protocol, frame
        reader, LED, session reset, PC unit tests
  - [x] Port CRC-16 and COBS to C++ (`lib/hil/framing.cpp`)
  - [x] Port PI controller and plausibility check (`lib/hil/controller.cpp`)
  - [x] Control step in `src/main.cpp`; firmware builds clean
  - [x] 22/22 C++ unit tests on the PC; CI runs them on every push
  - [x] Upload to the board and run the rig with `--serial-port COM4`
- [x] Step 4: scenarios on hardware; compare SIL vs PIL
  - [x] Scenario rig `--link serial --serial-port COMx` (tested with the firmware built for the PC)
  - [x] 7 scenarios pass on the board; SIL vs PIL table in the learning notes
  - [x] Rig fixes found on hardware: non-blocking serial writes; plant substep 100 µs
  - [x] Why ~30% of commands arrived at age 2: 0.8 ms real round trip left 0.15 ms
        slack. Fixed: send SENSOR first in the tick + 2 Mbaud → 0.22% (notes 8m)
- [ ] Optional: CAN as a second link (ESP32 TWAI + CANable, python-can)

## Milestone 5: HIL (planning)
Design and interface spec: `docs/milestone-5-hil-design.md`; decision: plant on its own
ESP32-S3 (`docs/decisions/0003-plant-on-mcu.md`).
- [x] 5.1a Design and interface spec agreed
- [ ] 5.1b Parts ordered (MCP4728, 2nd breadboard, resistors/caps), soldering iron,
      headers soldered on both boards
- [ ] 5.2a Plant model + RK4 in C++ (`firmware/plant_mcu`), PC unit tests vs the Python plant,
      benchmark on the board
- [ ] 5.2b Plant MCU firmware: 10 kHz timer loop, host link, telemetry bridge to the dashboard
- [ ] 5.2c Boards talk over UART with the existing messages; 7 scenarios pass, no Windows in the loop
- [ ] 5.3 Bus voltage as an analog signal (DAC → DUT ADC)
- [ ] 5.4 Motor current as an analog signal; ADC calibration
- [ ] 5.5 Drive command as PWM + direction, captured by the plant
- [ ] 5.6 Speed as quadrature encoder pulses; speed estimate from counts → true HIL
- [ ] 5.7 Scenarios at HIL; MIL/SIL/PIL/HIL comparison
- [ ] 5.8 Electrical fault injection (open wire, short, analog noise)
