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

### Controller exercises (Ben, in `control/`), found by the rig
Each has a strict-xfail scenario in `scenarios/test_scenarios.py`; when a fix works,
the scenario XPASSes and pytest flags it: remove the xfail mark.
- [x] Bumpless gain changes: the controller stores the I term in volts (Ki·e·dt),
      so changing Ki no longer kicks the output (was +5.05 V)
- [x] Anti-windup that knows the real voltage limit: plant sends bus voltage and
      motor current in SENSOR; controller uses ±v_bus as its limits every tick
- [ ] Sensor plausibility checks: detect a frozen/stuck speed reading and go safe
      (plan: residual V − R·i − Ke·ω_meas from the new current measurement)

## Milestone 4: PIL (next)
- [ ] Controller on a real MCU, talking to the sim over serial or CAN

## Milestone 5: HIL
- [ ] Electrical I/O front end (DAC/ADC, PWM capture, encoder emulation)
