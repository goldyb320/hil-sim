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

## Milestone 3: Operator interface (current)
- [x] Step 1: live read-only dashboard fed by per-tick telemetry (`scripts/dashboard.py`)
- [x] Step 2: live controls (setpoint, gains, load) sent to the running rig
- [ ] Step 3: fault-injection controls (frozen sensor, dropped packets, link loss)
- [ ] Step 4: scripted scenarios with pass/fail (pytest-based)
- [x] Controller's setpoint and gains logged with every run (echoed in each COMMAND)
- [ ] Bumpless gain changes: changing Ki live shouldn't kick the output (Ben, in `control/`)

## Milestone 4: PIL
- [ ] Controller on a real MCU, talking to the sim over serial or CAN

## Milestone 5: HIL
- [ ] Electrical I/O front end (DAC/ADC, PWM capture, encoder emulation)
