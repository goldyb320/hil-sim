# hil-sim User Guide

How to install, run and use the simulator. For *why* things work the way they
do, see `docs/learning-notes.md`; for what's done and next, `docs/roadmap.md`.

**Contents**
1. [What you're running](#1-what-youre-running)
2. [Setup on a new machine](#2-setup-on-a-new-machine)
3. [Daily routine](#3-daily-routine)
4. [Running the rig with the dashboard](#4-running-the-rig-with-the-dashboard)
5. [Using the dashboard](#5-using-the-dashboard)
6. [Run logs and replotting](#6-run-logs-and-replotting)
7. [Scripted scenarios (pass/fail tests)](#7-scripted-scenarios-passfail-tests)
8. [Offline and timing tools](#8-offline-and-timing-tools)
9. [Command reference](#9-command-reference)
10. [Ports](#10-ports)
11. [Troubleshooting](#11-troubleshooting)

---

## 1. What you're running

Three programs that talk over UDP on your own machine:

| Program | Role | Real-world equivalent |
|---|---|---|
| `scripts/sil_plant.py` | Simulated DC motor, the master clock (1 kHz). Applies faults, runs the watchdog, saves the run log | The HIL simulator |
| `scripts/sil_controller.py` | PI speed controller. Answers each speed reading with a voltage | The device under test |
| `scripts/dashboard.py` | Live plots, controls and fault buttons | The operator station |

The plant never waits for the dashboard or the controller. If the controller
stops answering for 20 ms, the plant's watchdog cuts the motor voltage to 0 V.

---

## 2. Setup on a new machine

Windows, in a **Command Prompt** terminal (not WSL; see Troubleshooting).

1. Install **Git**, **Python 3.11+** (tick "Add python.exe to PATH") and **VS Code** or **Cursor**.
2. Clone into a folder **outside OneDrive**:
   ```bat
   cd %USERPROFILE%
   mkdir dev
   cd dev
   git clone https://github.com/goldyb320/hil-sim.git
   cd hil-sim
   ```
3. Create the Python environment and install everything:
   ```bat
   python -m venv .venv
   .venv\Scripts\activate
   pip install -e ".[dev,ui]"
   pytest
   ```
   The prompt should start with `(.venv)`, and `pytest` should end with all tests passing.
4. One-time Git identity and GitHub sign-in (needed to push):
   ```bat
   git config --global user.name "Ben"
   git config --global user.email "your-github-email"
   winget install --id GitHub.cli
   ```
   Close and reopen the terminal (fully restart VS Code if you're in its terminal), then:
   ```bat
   gh auth login
   gh auth setup-git
   ```
5. In VS Code/Cursor: **File → Open Folder** → `hil-sim`; click the Python version in the
   bottom-right corner and choose the one in `.venv`.

Mac/Linux: `python3 -m venv .venv`, `source .venv/bin/activate`, then the same `pip` and `pytest`.

---

## 3. Daily routine

```bat
cd %USERPROFILE%\dev\hil-sim
.venv\Scripts\activate
git pull
```
...work...
```bat
pytest
git add -A
git commit -m "What you changed"
git push
```

In VS Code/Cursor, open extra Command Prompt terminals with the **⌄ next to +** in the
terminal panel → **Command Prompt**, and activate the venv in each one.

---

## 4. Running the rig with the dashboard

Three terminals, started **in this order**:

```bat
python scripts\dashboard.py
python scripts\sil_controller.py
python scripts\sil_plant.py --t-end 60 --no-plot
```

- The dashboard can be opened or closed at any time; the rig doesn't care.
- The controller waits up to 60 s for the plant, and exits on its own about 1 s after
  the plant finishes.
- The plant runs for `--t-end` seconds of real time, then saves its log and prints
  `saved run to logs\...`.
- `--no-plot` skips the end-of-run matplotlib window. Leave it off to get a summary plot.

Useful plant variations:
```bat
python scripts\sil_plant.py --t-end 30 --load-time 10 --no-plot    :: load step at 10 s
python scripts\sil_plant.py --t-end 30 --load 0 --no-plot          :: no scripted load
python scripts\sil_plant.py --t-end 30 --tag mytest --no-plot      :: label the log folder
python scripts\sil_plant.py --t-end 8 --watchdog-ms 0              :: watchdog off (to see why it exists)
```

Starting the controller with other initial values:
```bat
python scripts\sil_controller.py --setpoint 800 --kp 0.1 --ki 1.0
```

---

## 5. Using the dashboard

### Status bar (top)

| Item | Meaning |
|---|---|
| LINK: live / silent for N s | Telemetry is arriving (or not, for 0.5 s+) |
| WATCHDOG: ok / TRIPPED (0 V) | Plant has cut the voltage because commands stopped |
| FAULTS: none / list | Faults currently injected |
| sim t | Plant's simulation time |
| cmd age | How many ticks old the controller's latest command is (1 is normal) |
| received / dropped | Telemetry packets, and gaps in their sequence numbers (UDP loss) |
| runs seen | Increments when a new plant run starts (plots reset) |

### Controller (live)
- **setpoint, Kp, Ki** sliders: sent to the running controller. **Ctrl+click** a slider to type a value.
- "Controller is using ..." shows what the controller reports it actually applied.
  **in sync** (green) means it matches the sliders; **waiting for controller...** (amber) means it doesn't (yet).
- Nothing is sent until you touch a slider, so the controller keeps its startup values until then.

### Plant load (live)
- Tick **override scripted load** to take over from `--load/--load-time`, then set **load** (N·m).
- Max load the motor can hold at a speed ≈ (12 − speed/99) / 100 N·m (about 0.069 at 500 rad/s, 0.039 at 800).

### Faults (live)
Tick a box to inject, untick to clear, **Clear all faults** to reset:

| Fault | Effect |
|---|---|
| freeze speed sensor | Controller keeps getting the reading from the moment it froze |
| sensor offset (slider) | Reading = true speed + offset |
| sensor noise (slider) | Reading + random noise with that standard deviation |
| drop sensor packets (slider) | That % of speed readings never reach the controller |
| cut command link | Controller's commands are discarded; watchdog trips after 20 ms |
| supply sag (slider) | Power stage can deliver at most that voltage (the controller is told via the bus-voltage measurement) |

The speed plot shows **true speed** and **measured (controller sees)**. The gap between
them is what the fault does that the controller can't see.

### Plots, scrolling and stats
- **follow live** (on by default) keeps the newest data in view.
- Untick it, drag the **view ends at** slider, or use **< back / fwd >** to look earlier
  in the current run; **Live** jumps back. The rig keeps recording meanwhile.
- **window** sets how many seconds are on screen (1–120).
- The stats line under the slider covers exactly the visible stretch: speed min/mean/max,
  measured mean, voltage and current, % of time the watchdog was tripped, faults active.
- Hover a plot to read exact values. Y axes never zoom in past a minimum span
  (speed 50 rad/s, voltage 2 V, current 1 A, load 0.01 N·m); edit `Y_RANGES` in
  `scripts/dashboard.py` to change that.
- **Reset sliders to rig values** sets the sliders back to what the rig is using.

Dashboard options: `--window 10` (start with 10 s on screen), `--history 900`
(seconds of the run kept in memory; default 15 min).

---

## 6. Run logs and replotting

Every plant run saves `logs\<date-time>_sil_plant[_<tag>]\`:
- `data.csv`: one row per tick. Channels: `t_s`, `omega_rad_s` (true speed),
  `omega_meas_rad_s` (what the controller was told; blank = dropped), `i_a`, `v_cmd`,
  `v_applied`, `t_load_nm`, `setpoint_rad_s`, `kp`, `ki`, `cmd_age_ticks`,
  `watchdog_tripped`, `fault_flags`, `lateness_us`, `compute_us`. Opens in Excel.
- `meta.json`: all settings, git commit, and a summary (overruns, compute time, final speed...).

`logs\` is git-ignored: runs stay on the machine that made them.

```bat
python scripts\plot_run.py                                     :: latest run
python scripts\plot_run.py --last 2 --info                     :: overlay last 2, print settings
python scripts\plot_run.py logs\<run1> logs\<run2>              :: overlay specific runs
python scripts\plot_run.py --channels omega_rad_s i_a v_applied :: choose what to plot
```

To get help analyzing a run, share its `data.csv` and `meta.json`.

`fault_flags` is a sum of: 1 freeze, 2 offset, 4 noise, 8 packet loss, 16 link cut, 32 supply sag.

---

## 7. Scripted scenarios (pass/fail tests)

```bat
pytest scenarios            :: all scenarios (~35 s, real time)
pytest scenarios -v -s      :: also show each run's log folder and overrun %
pytest scenarios -k load    :: only scenarios with "load" in the name
```

Each scenario starts its own controller and plant (ports 5015–5019, so you can leave a
dashboard open), plays a timeline, and checks the recorded log against requirements.
Results:
- **PASSED**: requirement met.
- **XFAIL**: a known gap the controller doesn't meet yet (the exercises in the roadmap). Expected.
  (Right now there are none: all 7 scenarios pass.)
- **XPASS(strict)** shown as a failure: a known gap now passes. Your fix worked: delete that
  test's `@pytest.mark.xfail(...)` lines so it's enforced from now on.
- A **warning** about overruns means the machine didn't keep real time during that run.
- **`RuntimeError: controller crashed`** or **`rig unhealthy`**: the controller wasn't
  working, so no verdict was given (a dead rig could otherwise pass checks by accident).
  The message includes the controller's own error.

Writing a new scenario: copy one in `scenarios/test_scenarios.py`. Timelines use
`at(time, setting=value)` with settings `setpoint, kp, ki, load, faults, sensor_offset,
sensor_noise, sensor_loss, supply_v`; checks use `rec.changed_at`, `rec.settling_time`,
`rec.overshoot_frac`, `rec.min_in`/`max_in`/`mean_in`, `rec.first_time`, `rec.value_at`
(see `src/hil_sim/checks.py`). Scenario runs are saved in `logs\` as `..._scenario_<test name>`.

The normal `pytest` (and CI on GitHub) runs only the fast unit tests in `tests\`.

---

## 7b. The serial link and the fake board (Milestone 4)

The plant can reach its controller over a **serial link** instead of UDP, which is
how it will talk to the ESP32. Until the board arrives, `fake_board.py` plays the
board: same protocol, same controller, over a local TCP socket that pyserial opens
like a serial port.

```bat
:: terminal 1 (optional): python scripts\dashboard.py
:: terminal 2:
python scripts\fake_board.py
:: terminal 3:
python scripts\sil_plant.py --link serial --serial-port socket://localhost:5020 --t-end 30 --no-plot
```

The dashboard works unchanged: in serial mode the plant forwards its setpoint/gain
changes to the board. The plant's summary gains a `link:` line: good frames, bad
frames (failed CRC or framing, dropped and never acted on) and unexpected frames.

To see the CRC at work: `python scripts\fake_board.py --corrupt 0.002`. Expect a
few percent bad frames, a slightly higher command age, and the motor still on target.

Whole scenario suite through the fake board: `pytest scenarios --link fake`.

When the real board arrives: flash it, find its port (Device Manager → Ports), and
use `--serial-port COM5` (your number) instead of the `socket://` address.

Setup: the serial link needs **pyserial**, now included in the dev extras. After
pulling, rerun `pip install -e ".[dev,ui]"` once.

---

## 7c. Firmware (ESP32-S3, PlatformIO)

Two PlatformIO projects live in `firmware/`. Open one with **File → Add Folder to
Workspace…**; PlatformIO lists it in its sidebar.
- `firmware/pil_controller`: the controller that runs on the board.
- `firmware/serial_echo`: echoes bytes back, for measuring latency (step 1).

**Terminal:** use **Command Prompt** for PlatformIO's terminal too (Ctrl+Shift+P →
*Terminal: Select Default Profile* → Command Prompt). A WSL terminal can't run
`pio` or activate the venv.

**Build** (no board needed): sidebar → `esp32-s3-devkitc-1` → Build.

**Unit tests on the PC:** needs gcc. Once: install MSYS2 (`winget install
MSYS2.MSYS2`), open *MSYS2 UCRT64*, run `pacman -Syu` (again if it restarts), then
`pacman -S --needed mingw-w64-ucrt-x86_64-gcc`, add `C:\msys64\ucrt64\bin` to your
user PATH and restart VS Code. Then, in `firmware\pil_controller`:
```bat
pio test -e native                    :: all 22
pio test -e native -f test_controller :: one suite
```
GitHub CI runs the same tests on every push.

**When the board arrives:**
1. Plug the **UART** port in with a data cable; find it with
   `python scripts\measure_serial_latency.py --list` (or Device Manager → Ports).
2. Step 1, latency: open `firmware/serial_echo`, Upload (env `esp32-s3-uart`), then
   `python scripts\measure_serial_latency.py --port COM5`. Repeat with env
   `esp32-s3-uart-default` (driver defaults) and `esp32-s3-native-usb` (plug the
   **USB** port in instead; it shows up as a different COM port).
3. Upload `firmware/pil_controller` and run the rig:
   `python scripts\sil_plant.py --link serial --serial-port COM5 --t-end 5`.
   LED: blue waiting, green running, red sensor fault latched.
4. Link timing with the real controller (no physics):
   `python scripts\measure_pil_timing.py --port COM4 --poll continuous` (true round trip,
   slack before the next tick) and `--poll tick` (what the plant sees). The link runs at
   **2 Mbaud**: plant `--baud` default and firmware `kBaud` must match.
5. Scenarios on the board (PIL): `pytest scenarios -v --link serial --serial-port COM5`.
   Nothing else needs to run; close anything else using the COM port first.

**Which port is which:** `measure_serial_latency.py --list` shows VID:PID. `1A86`
(CH343) or `10C4` (CP210x) is the **UART** port; `303A` (Espressif) is the native
**USB** port. On Ben's board: COM4 = UART, COM5 = native USB (COM3 only while the factory demo firmware was on it).

**Uploading from the terminal** (if PROJECT TASKS doesn't list the project, refresh it
or run *Developer: Reload Window*), in the PlatformIO Command Prompt terminal:
```bat
cd firmware\serial_echo
pio run -e esp32-s3-uart -t upload --upload-port COM4
```

**If upload fails** ("Failed to connect", "No serial data received"): hold **BOOT**,
tap **RST**, release BOOT, then Upload again. Close anything else using the COM port
first (a plant, the latency script, a serial monitor): only one program can open it.

---

## 8. Offline and timing tools

Single-process tools from Milestones 1–2 (no dashboard):

```bat
python scripts\run_step_response.py --integrator euler --dt 0.001   :: watch Euler go unstable
python scripts\run_step_response.py --integrator rk4 --dt 0.001
python scripts\run_closed_loop.py --setpoint 1000 --kp 0.02 --ki 0.5 :: offline PI loop, P/I terms plotted
python scripts\run_closed_loop.py --setpoint 500 --kp 0.05 --ki 0.5 --t-end 0.6 --fault-time 0.3
python scripts\measure_timing.py --mode hybrid                     :: how well this PC holds a 1 ms period
python scripts\measure_timing.py --mode spin --steps 60000          :: one-minute worst case
python scripts\run_realtime.py                                     :: motor + controller in real time, with compute budget
```

---

## 9. Command reference

### `sil_plant.py`
| Option | Default | Meaning |
|---|---|---|
| `--t-end` | 3.0 | run length [s of real time] |
| `--load`, `--load-time` | 0.02, 1.5 | scripted load step [N·m] and when [s] |
| `--watchdog-ms` | 20 | comm-loss timeout before 0 V (0 = off) |
| `--v-bus` | 12.0 | nominal supply voltage sent to the controller as `v_bus` [V] |
| `--tag` | | label added to the log folder |
| `--no-plot` | off | skip the end-of-run plot |
| `--ctrl-hz` | 1000 | tick rate [Hz] |
| `--plant-dt` | 100e-6 | RK4 step inside each tick [s] (was 50e-6; 100 µs is as accurate and fits the 1 ms tick on a laptop) |
| `--spin-us` | 800 | hybrid wait spin window [µs] |
| `--port`, `--ctrl-port`, `--ui-port`, `--param-port` | 5005, 5006, 5007, 5009 | UDP ports |

| `--link` | udp | `udp`: talk to `sil_controller.py`; `serial`: talk to a board (or the fake board) |
| `--serial-port` | | for `--link serial`: `COM5`, or `socket://localhost:5020` for the fake board |
| `--baud` | 2000000 | serial baud rate; must match the firmware's `kBaud` (ignored by `socket://`) |
| `--ctrl-param-port` | 5008 | `--link serial` only: where the plant receives the dashboard's setpoint/gains to forward to the board |

### `fake_board.py`
| Option | Default | Meaning |
|---|---|---|
| `--tcp-port` | 5020 | the plant connects with `--serial-port socket://localhost:5020` |
| `--setpoint`, `--kp`, `--ki` | 500, 0.05, 0.5 | initial values (the dashboard can change them, via the plant) |
| `--corrupt` | 0 | chance per sent byte of flipping one bit (tests the CRC; e.g. 0.002) |
| `--seed` | 0 | random seed for `--corrupt` |

### `sil_controller.py`
| Option | Default | Meaning |
|---|---|---|
| `--setpoint`, `--kp`, `--ki` | 500, 0.05, 0.5 | initial values (the dashboard can change them) |
| `--ctrl-hz` | 1000 | expected update rate (sets the integrator's dt) |
| `--port`, `--plant-port`, `--param-port` | 5006, 5005, 5008 | UDP ports |

### `dashboard.py`
| Option | Default | Meaning |
|---|---|---|
| `--window` | 5 | seconds on screen at start |
| `--history` | 900 | seconds of the current run kept in memory |
| `--port`, `--ctrl-port`, `--plant-port` | 5007, 5008, 5009 | UDP ports |

Every script also has `--help`.

---

## 10. Ports

| Port | Direction | Carries |
|---|---|---|
| 5005 | controller → plant | voltage commands (+ the controller's active setpoint/gains) |
| 5006 | plant → controller | speed, motor current and bus-voltage readings |
| 5007 | plant → dashboard | telemetry, every tick |
| 5008 | dashboard → controller | setpoint, Kp, Ki |
| 5009 | dashboard → plant | load override and fault settings |
| 5015–5019 | scenario suite | its own private copy of the above |
| 5020 | plant ↔ fake board | serial protocol over TCP (`socket://localhost:5020`) |
| 5025 | scenario suite | fake board for `pytest scenarios --link fake` |

All on `127.0.0.1` (this computer only). If Windows Firewall asks about Python, allow it
on **Private networks**.

---

## 11. Troubleshooting

**`OSError: [WinError 10048] Only one usage of each socket address`**
A port is taken, usually by an old controller or plant still running. Press Ctrl+C in
its terminal, or find and stop it:
```bat
netstat -ano | findstr :5006
taskkill /PID <number from the last column> /F
```
Run pairs one after another; wait for the controller to print "exiting".

**Prompt looks like `ben@...:/mnt/c/...$`**
That's WSL (Linux), not Windows. Commands differ and pip refuses to install. Open a
Command Prompt instead (prompt looks like `C:\Users\...>`).

**`'python' is not recognized` / Microsoft Store opens**
Install Python from python.org with "Add python.exe to PATH", then open a new terminal.

**`.venv\Scripts\activate` does nothing / no `(.venv)`**
In PowerShell use `.venv\Scripts\Activate.ps1` (and once:
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`). In Command Prompt, use
`.venv\Scripts\activate`.

**`git push`: "Password authentication is not supported"**
Sign in with the GitHub CLI (Setup step 4). If it still fails:
`cmdkey /delete:git:https://github.com`, then push again.

**`'gh' is not recognized` right after installing**
The terminal started before the install. Fully quit and reopen VS Code (or use
`"C:\Program Files\GitHub CLI\gh.exe"`).

**Scenarios fail with odd numbers (e.g. "setpoint never changed", "dipped 139%")**
The controller probably crashed. Run `python scripts\sil_controller.py` by itself to
see its error. (The scenario rig now reports this directly as "controller crashed".)

**`--link serial`: `ConnectionRefusedError` / "could not open port socket://..."**
The fake board isn't running (or is on another port). Start `fake_board.py` first; it
waits 60 s for the plant, then exits.

**`ModuleNotFoundError: No module named 'serial'`**
pyserial isn't installed: `pip install -e ".[dev,ui]"` (note: the package is `pyserial`,
not `serial`; `pip install serial` installs something unrelated).

**Plant prints "NO commands received"**
The controller wasn't running (or was on other ports). Start the controller first.

**One watchdog tick at the start of every run**
Normal: the very first tick happens before any command has arrived.

**Lots of overruns in `meta.json`**
The computer didn't keep up with real time (common on laptops, especially on battery).
Plug in, set Windows power mode to Best performance, close other programs. Results stay
valid because plant and controller run in lockstep, but timing numbers are suspect.

**Dashboard shows "LINK: no data yet"**
The plant isn't running, or is sending to a different `--ui-port`.

**Controller sliders show "waiting for controller..."**
The controller isn't running, or it was restarted on different ports. It catches up
within 0.1 s once it's reachable.
