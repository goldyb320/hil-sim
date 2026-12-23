# hil-sim

A hardware-in-the-loop (HIL) simulator, built from scratch as a learning project.

The plan is software first (MIL -> SIL), then a real-time executive and operator
interface, then real hardware (PIL -> HIL). The first plant is a brushed DC motor;
the first device under test will be a simple motor controller.

**Status:** Milestones 1 (MIL), 2 (SIL) and 3 (operator interface) done; next is
Milestone 4 (PIL, controller on a real microcontroller). See `docs/roadmap.md`.

- **`docs/user-guide.md`: how to install, run and use the simulator (start here)**
- `docs/learning-notes.md`: what each piece does, why, experiment results, interview prep
- `docs/glossary.md`: terminology
- `docs/decisions/`: design decision records

## What it does today

- **Plant model:** brushed DC motor (`src/hil_sim/plant/dc_motor.py`), integrated with RK4.
- **Controller:** PI speed controller with anti-windup (`src/hil_sim/control/pi_controller.py`).
- **Real-time executive:** fixed-step loop on absolute wall-clock deadlines that measures
  jitter, compute time and overruns (`src/hil_sim/sim/executive.py`).
- **SIL:** plant and controller as separate processes over UDP, with sequence numbers,
  command-age tracking and a comm-loss watchdog (`scripts/sil_plant.py`, `scripts/sil_controller.py`).
- **Logging:** every run saved to `logs/` (data + settings + git commit); `scripts/plot_run.py`
  replots and overlays runs.
- **Live dashboard and control panel:** `scripts/dashboard.py` shows streaming telemetry and
  link/watchdog status, and changes the setpoint, Kp, Ki and load while the motor runs.
  Every run logs the setpoint and gains the controller was actually using.
- **Fault injection:** from the dashboard, freeze/offset/add noise to the speed sensor,
  drop sensor packets, cut the command link, or sag the supply, live. Runs log true and
  measured speed and which faults were active.
- **Scroll back through the run:** the dashboard keeps the whole current run; pause
  "follow live" to scrub back, change the window width, and read stats for exactly
  the stretch on screen.
- **Serial link for PIL:** the plant can reach its controller over a framed serial
  link (CRC-16 + COBS, `src/hil_sim/io/serial_link.py`) instead of UDP
  (`--link serial`). `scripts/fake_board.py` stands in for the microcontroller, so
  the whole serial path (and every scenario) runs before the hardware arrives.
- **PIL on real hardware:** the C++ controller runs on an ESP32-S3 and passes all
  7 scenarios over USB serial (`pytest scenarios --link serial --serial-port COM4`).
  USB serial at 2 Mbaud; with the real controller, 99.8% of replies arrive within
  the 1 ms tick (diagnosed and fixed with `scripts/measure_pil_timing.py`).
- **Controller firmware (PIL):** `firmware/pil_controller` runs the same controller,
  plausibility check and framing in C++ on an ESP32-S3 (PlatformIO). Its logic is
  unit-tested on the PC and in CI (`pio test -e native`). `firmware/serial_echo` and
  `scripts/measure_serial_latency.py` measure the USB-serial round trip.
- **Scripted scenarios:** `pytest scenarios` runs the real rig through timelines (setpoint
  steps, load steps, faults) and checks the recorded results against requirements, like
  a HIL test bench. Known controller gaps are tracked as expected failures.

## Setup (Windows Command Prompt; not WSL)

```bat
python -m venv .venv
.venv\Scripts\activate
pip install -e ".[dev,ui]"
pytest
```

Mac/Linux: `python3 -m venv .venv`, `source .venv/bin/activate`, then the same `pip`/`pytest`.

## Common commands

| Command | What it does |
|---|---|
| `pytest` | Run the tests |
| `ruff check .` | Lint |
| `python scripts\run_step_response.py` | Open-loop step response (Euler vs RK4) |
| `python scripts\run_closed_loop.py` | Offline closed loop, load step, frozen-sensor fault |
| `python scripts\measure_timing.py` | Timing floor of this machine (sleep/spin/hybrid) |
| `python scripts\run_realtime.py` | Motor + controller in real time, one process |
| `python scripts\plot_run.py` | Replot or overlay saved runs |
| `pytest scenarios` | Scripted pass/fail scenarios on the live rig (~35 s, real time) |
| `pytest scenarios --link fake` | The same scenarios through the fake board over serial framing |
| `python scripts\fake_board.py` | Fake microcontroller on `socket://localhost:5020` (then run the plant with `--link serial`) |

**Running the SIL rig with the dashboard** (three terminals, in this order; ports 5005–5009):

```bat
python scripts\dashboard.py
python scripts\sil_controller.py
python scripts\sil_plant.py --t-end 30 --load-time 10 --no-plot
```

Then `python scripts\plot_run.py` replots the saved run.
