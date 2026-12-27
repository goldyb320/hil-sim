# HIL Sim: Learning Notes

A running record of what I'm building, why it works the way it does, and what
each experiment taught me. Written to be reread: for refreshing a concept I've
forgotten, and for interview prep. Newest milestone at the bottom.

**Contents**
1. [The big picture: what a HIL simulator is](#1-the-big-picture)
2. [The plant: modeling a DC motor](#2-the-plant-modeling-a-dc-motor)
3. [Numerical integration: Euler, RK4, and stability](#3-numerical-integration)
4. [Feedback control: the PI controller](#4-feedback-control-the-pi-controller)
5. [Saturation and integrator windup](#5-saturation-and-integrator-windup)
6. [Multi-rate simulation: plant steps vs controller ticks](#6-multi-rate-simulation)
7. [Fault injection: the frozen sensor](#7-fault-injection-the-frozen-sensor)
8. [Real-time execution: deadlines, jitter, and compute budget](#8-real-time-execution)
   - [8b. Two processes over UDP, and the comm-loss watchdog](#8b-two-processes-over-udp-sil)
   - [8c. Run logging, and comparing runs](#8c-run-logging-and-comparing-runs)
   - [8d. Operator interface: the live dashboard](#8d-operator-interface-the-live-dashboard)
   - [8e. Live controls, and bumpless gain changes](#8e-live-controls-and-bumpless-gain-changes)
   - [8f. Fault injection from the dashboard](#8f-fault-injection-from-the-dashboard)
   - [8g. Scripted scenarios: the rig as a test bench](#8g-scripted-scenarios-the-rig-as-a-test-bench)
   - [8h. Fixing the controller: bumpless Ki and bus-aware anti-windup](#8h-fixing-the-controller-bumpless-ki-and-bus-aware-anti-windup)
   - [8i. Catching a lying sensor: the voltage residual](#8i-catching-a-lying-sensor-the-voltage-residual)
   - [8j. PIL step 2: framing, the link layer, and a fake board](#8j-pil-step-2-framing-the-link-layer-and-a-fake-board)
   - [8k. PIL step 3: porting the controller and framing to C++](#8k-pil-step-3-porting-the-controller-and-framing-to-c)
   - [8l. PIL on the board: bring-up and measured serial latency](#8l-pil-on-the-board-bring-up-and-measured-serial-latency)
   - [8m. Why 30% of replies were a tick late (solved)](#8m-why-30-of-replies-were-a-tick-late-solved)
9. [Debugging lessons](#9-debugging-lessons)
10. [Interview questions I should be able to answer](#10-interview-questions)

---

## 1. The big picture

**HIL (hardware-in-the-loop):** the real controller hardware is wired to a
computer that simulates, in real time, the system the controller is meant to
control. The controller's pins see signals that look exactly like a real motor
or vehicle, so it can't tell it's being fooled.

Analogy: a flight simulator, except the pilot is a circuit board.

**Why it exists:**
- Test the *actual firmware* on the *actual board* without the real machine.
- Inject faults you'd never risk on real hardware (broken wires, stuck sensors,
  overcurrent) and check the firmware reacts safely.
- Run the same test thousands of times, automatically and repeatably.

**The X-in-the-loop ladder** (each step replaces more simulation with reality):

| Stage | Controller | Plant | Connection |
|---|---|---|---|
| MIL (model) | Math model | Math model | Same program, fake time |
| SIL (software) | Real controller code, compiled for a PC | Math model | Software link, real time |
| PIL (processor) | Real code on the real MCU | Math model | Digital link (serial/CAN) |
| HIL (hardware) | Real board | Math model | Real electrical signals |

The design goal: the plant model, executive, interface, and tests stay the same
across all stages. Only the I/O layer changes.

**Plant** = control-theory word for the physical system being controlled (here,
the motor and its load). **DUT** = device under test (the controller).

---

## 2. The plant: modeling a DC motor

### State and inputs
- **State** = the minimum information needed *now* to predict the future. For a
  brushed DC motor: armature current `i` and shaft speed `ω`. So `x = [i, ω]`.
- **Inputs** = things pushed in from outside: applied voltage `V`, load torque `T_load`.

### The two equations
- Electrical: `V = L·di/dt + R·i + Ke·ω`  →  `di/dt = (V − R·i − Ke·ω) / L`
- Mechanical: `J·dω/dt = Kt·i − b·ω − T_load`  →  `dω/dt = (Kt·i − b·ω − T_load) / J`

`R` resistance, `L` inductance, `Ke` back-EMF constant, `Kt` torque constant,
`J` inertia, `b` viscous friction.

### Why `derivatives()` is a pure function
It only answers "how fast is each state changing *right now*?" No time, no `dt`,
no I/O, no stored state. That makes it:
- testable against hand calculations (set both derivatives to zero and solve for steady state);
- reusable unchanged at every stage of the ladder, from MIL to HIL.

### The feedback inside the motor
Current → torque → speed → **back-EMF** (a voltage opposing the supply,
proportional to speed) → less current. The motor limits itself.

### Open-loop step response (12 V applied to a motor at rest)
- **Current** spikes almost instantly to about `V/R = 12 A` (stall/inrush
  current: nothing opposes the supply yet except resistance), then decays as
  back-EMF builds, down to about 0.12 A (just enough torque to beat friction).
- **Speed** rises smoothly and levels off around **1,190 rad/s (~11,300 rpm)**:
  the no-load speed, where back-EMF almost equals the supply voltage.

### Two time constants
- Electrical: `L/R = 0.5 ms`. How fast current responds.
- Mechanical: about **0.1 s**. How fast speed responds (rotor inertia).

They differ by ~200×. A system with dynamics at very different speeds is
called **stiff**, and motors are a classic example. This matters a lot for
integration (next section).

---

## 3. Numerical integration

A simulation is: **compute how fast things are changing, step forward a little
in time, repeat.** The integrator does the "step forward" part.

### Forward Euler
`x_next = x + dt · f(x)`. Assumes the slope stays constant for the whole step.
One line, cheap, but inaccurate and can go unstable if `dt` is too big.

### RK4 (classic 4th-order Runge–Kutta)
Samples the slope four times per step (start, midpoint twice, end) and takes a
weighted average. About 4× the work per step, but vastly more accurate and
stable to larger steps.

### Zero-order hold
Inputs (voltage, load) are held constant across a step, just like a real
controller holds its PWM output between updates.

### Experiment: where Euler breaks
Running the open-loop step at larger `dt`:

| dt | Euler error factor per step | Result |
|---|---|---|
| 1.0 ms | ≈ −0.99 | Barely stable: zig-zags, slowly dying out |
| 1.2 ms | ≈ −1.39 | Unstable: zig-zags, growing 39% per step |

Why: if current is slightly too high, the slope says "come down," and Euler
applies that slope for the full step. If the step is longer than about twice
the time constant, it overshoots *past* the correct value and lands further off
on the other side. The error flips sign and grows every step.

Why the plot looked fine early and crazy at the end: the growth is exponential
(1.39 compounded hundreds of times), and the plot auto-scales to the huge final
values, flattening the early part.

RK4 survived 1.2 ms and breaks around 1.4 ms for this motor. It has a limit too,
just a higher one.

### Key lessons
1. **The fastest dynamics set the step size**, even if you only care about the
   slow ones. Here the 0.5 ms electrical mode limits the step, though speed
   changes 200× slower.
2. **Stable ≠ accurate.** Euler at 1.0 ms doesn't blow up, but it's badly wrong.
   Rule of thumb for accuracy: `dt ≈ τ_fastest / 10` (≈ 50 µs here).
3. **In real time you can't just shrink `dt`**: each step must finish computing
   within `dt` of wall clock. That's why motor-rate HIL often needs FPGAs.
4. **A broken simulator looks like broken hardware.** Validate the simulator
   before trusting what it says about the device under test.

---

## 4. Feedback control: the PI controller

### What it does, every control cycle
1. Measure speed.
2. `error = setpoint − measured`.
3. `P = Kp · error`.
4. `integral += error · dt`, then `I = Ki · integral`.
5. Output `P + I`, clamped to the supply (±12 V). Hold it until the next cycle.

The controller only sees what a real one would: setpoint and measurement. It
never reads plant state directly.

### Mental model
- **P is a spring.** Pushes in proportion to how far off you are *right now*,
  and forgets the past instantly. At the target, P = 0.
- **I is a tank.** Error is a pipe that fills the tank while below target and
  drains it while above. The I term is `Ki × tank level`.
- **The motor needs a steady voltage** to hold any speed: about speed ÷ 99 V
  (e.g. ~8 V for 800 rad/s, ~10.1 V for 1000 rad/s), more under load.

### Why P alone isn't enough
At steady state the motor needs, say, 8 V. With P only, output = `Kp · error`,
so the only way to produce 8 V is to *have* an error. It settles short of the
target forever: **steady-state error**. Raising Kp shrinks it but never closes it.

With I: as long as any error remains, the tank keeps filling and the voltage
rises, until error is exactly zero. Then P = 0 and the tank alone holds the
8 V. **The tank's final level is set by the motor, not by me:**
`final integral = needed voltage / Ki`.

### The rule that predicts most behavior
> The tank level is the area between the setpoint and the speed curve. All area
> stored *below* the setpoint during the rise, minus area *above* it during any
> overshoot, must equal what the motor needs at steady state. If the rise stores
> too much, the excess must be paid back as overshoot.

Anything that makes the rise slow while the error is large (saturation, a
sluggish motor, high Ki) stores more area → more overshoot.

### Why PI and not PD or PID
- D reacts to *how fast* the error is changing. It anticipates and damps
  overshoot caused by momentum. Essential for **position** control.
- **Speed** control: from voltage to speed the motor acts like a first-order
  system. It settles without oscillating on its own, so D has nothing to damp.
- D's costs: it **amplifies measurement noise** (encoder speed is noisy and
  quantized), and gives a **derivative kick** (a huge spike) when the setpoint jumps.
- Industry norm: **speed and current loops are PI; position loops are P, PD, or PID.**
  FOC current loops are PI for the same reason.

### Starting gains
`Ki / Kp ≈ 1 / τ_mechanical` (≈ 10 for this motor), then pick Kp for the
response speed wanted. For ~20 ms response: Kp ≈ 0.05, Ki ≈ 0.5.

### Predicting what changes do

| Change | Effect | Why |
|---|---|---|
| Kp up | Faster; eventually chatter/oscillation | Stronger spring; sampled controller overcorrects |
| Kp → 0 | Slow, wave-like overshoot | Only the tank acts, and it lags |
| Ki up | Error gone faster, more overshoot | Tank fills faster, stores excess area |
| Ki → 0 | Settles short; sags under load | Nothing supplies the steady voltage |
| Small step | Clean | Never saturates; loop is linear |
| Big step, no anti-windup | Pinned at 12 V, big overshoot | Tank fills with unusable demand |
| Big step, anti-windup | Clean even when clamped | Tank frozen while clamped |
| Setpoint near 1,190 | Slow final approach | Little voltage headroom |
| Load applied | PI: dip then recover. P: permanent sag | Motor needs more voltage; tank refills |
| Controller rate down | High Kp unstable sooner | Acting on staler information |

---

## 5. Saturation and integrator windup

### Saturation
The controller asks for more than the hardware can deliver, so the output is
stuck at its limit. P + I = 40 V → output is 12 V. Like flooring the gas pedal:
wanting more doesn't help. While saturated, **the feedback loop is effectively
cut**: the output doesn't change no matter what the error does.

In plots: flat sections sitting exactly at ±12 V.

### Windup (Kp 0.05, Ki 0.5, 0 → 800 rad/s, no anti-windup)
- t = 0: error 800, P alone asks for 40 V; output clamps to 12 V.
- 0–0.11 s: motor climbs at full voltage. Error stays large, so the tank fills,
  but none of it does anything (already at 12 V). Storing demand the supply
  can't deliver.
- ~0.11 s, speed reaches 800: P = 0, but I alone asks for ~18 V (motor needs ~8 V).
  Output stays at 12 V and the motor keeps accelerating **past** the target.
- The tank only drains while speed is above 800, so the motor must stay above
  target until I falls from ~18 V to ~8 V. Big overshoot, slow sag back.

Analogy: pushing a stuck car harder and harder; when it breaks free, all that
pent-up effort shoves it way past where you wanted it.

### Anti-windup: conditional integration
Each cycle: compute a *candidate* integral and the unclamped output it would
give. Commit the candidate **unless** the output is past a limit *and* the
error would push it further past. Otherwise **freeze** the integral (keep its
old value). Allowing integration when the error reverses lets the controller
recover from an overshoot.

Alternative: **integral clamping** (limit the integral so the I term alone can't
exceed the output limits).

### The bug I hit: resetting instead of freezing
My first version set `integral = 0` whenever the output saturated. Symptoms at
1000 rad/s:
- Sudden vertical drops in voltage, each landing at exactly `Kp × error`
  (e.g. 0.02 × 170 ≈ 3.4 V): the I term wiped out, only P left.
- **Negative current** (−4.5 A): applied voltage fell below the back-EMF
  (~8 V), so the motor briefly acted as a generator and braked itself.
- A sawtooth: refill → saturate → wipe → repeat. Settled in ~0.29 s instead of ~0.18 s.
- 100 rad/s looked perfect because it never saturated, so the bug never ran.

![Buggy anti-windup at 1000 rad/s](images/windup-reset-bug-1000rads.png)

*The bug in action (setpoint 1000 rad/s, Kp 0.02, Ki 0.5, 1 kHz). Each vertical
drop in the voltage command is the integral being zeroed at saturation; the
current going negative at ~0.14 s is the motor braking itself. With the fix:
lowest voltage 10.0 V (instead of 3.5 V), lowest current ≈ −0.1 A (instead of
−4.6 A), settles within 2% by ~0.18 s (instead of ~0.29 s), peak 1019 rad/s.*

**Lesson:** the integral is real information (the voltage the motor needs).
Anti-windup should stop it *growing*, never erase it. Tested by: build up an
integral, force saturation, assert the integral is unchanged (not zero).

### Why this matters for HIL
Every real actuator has limits (driver voltage/current, throttle travel, steering
stops), so any PI loop can wind up. Symptoms in the wild: cruise control
overshooting after a hill, a drone lurching after a hard maneuver. Driving a
controller into its limits, safely and repeatably, is a core HIL test.

---

## 6. Multi-rate simulation

- The **plant** steps at 50 µs (set by its fastest dynamics, for accuracy).
- The **controller** updates at 1 kHz (what a real MCU speed loop might run at).
- So each controller update spans 20 plant steps, with the voltage **held
  constant** in between (zero-order hold), exactly like a real PWM output.

This is the exact shape of the future HIL rig: a fast plant simulation and a
slower real controller.

Python gotcha in the loop: `lambda x, v=v, t_load=t_load: derivatives(...)`. The
default arguments freeze the *current* values into the lambda. Without them,
Python looks up `v` later and could grab the wrong value.

Future realism to add: one-sample controller delay (measure, compute, then
apply), sensor noise, encoder quantization.

---

## 7. Fault injection: the frozen sensor

**Fault:** at `--fault-time`, the speed sensor sticks at its last reading (loose
encoder cable, hung sensor firmware, a message that stops updating). The real
motor carries on; the controller keeps acting on the stuck number.

**Where it lives:** in the signal path *between* plant and controller, not
inside either. In a real rig this is the I/O layer. The controller must not know.

Results (setpoint 500, Kp 0.05, Ki 0.5):

| Run | What happened | Why |
|---|---|---|
| A: freeze at steady state (reading ≈ 495) | Nothing visible at first, then slow upward drift (~546 rad/s by 0.6 s), eventually to full speed | Small error that never goes away → I term slowly climbs |
| B: freeze, then load hits | Motor sags to ~364 rad/s; controller does nothing | Frozen reading still says 495; feedback is gone |
| C: freeze during spin-up (reading ≈ 304) | Fast runaway to ~1,180 rad/s, more than double the target | Big constant error → I climbs → saturates at 12 V |

**Lessons:**
- Same fault, very different symptoms depending on *when* it happens. The
  slow, silent version (A) is the most dangerous.
- A PI controller trusts its sensor completely. Real firmware needs
  **plausibility checks** ("voltage changed a lot but speed didn't move",
  "reading hasn't changed in 50 ms"). Testing those under injected faults is a
  main job of HIL.

---

## 8. Real-time execution

Up to Milestone 1, time was fake: the loop ran as fast as the computer could.
In HIL, the plant must advance **exactly in step with the wall clock**: 1 ms of
simulated motor every 1 ms of real time. The **executive** is the loop that
wakes up each period, runs one step, and waits for the next deadline.

### Absolute vs relative deadlines
- **Relative** ("do work, then sleep one period"): every step takes period + work
  + sleep error, and errors **accumulate**. Measured: 5,000 × 1 ms steps took
  **7.2 s** instead of 5 s. A simulated motor would run at ~70% of real speed.
- **Absolute** (step k due at `start + k × period`): a late step doesn't push the
  next one later. Measured drift: **+0.1 ms over 5 s**.
- Rule: **always schedule real-time loops on absolute deadlines.**

### Sleep vs spin vs hybrid (1 ms period, my Windows machine)

| Mode | Median late | p99 | Max | CPU |
|---|---|---|---|---|
| sleep | 128 µs | 574 µs | 731 µs | Low |
| spin (busy-wait) | 0.2 µs | 0.8 µs | 22 µs | One full core |
| hybrid, 300 µs window | 0.3 µs | 308 µs | 358 µs | Medium |
| hybrid, 800 µs window | 0.3 µs | 0.8 µs | 775 µs (one rare event) | Medium |

- `time.sleep()` hands the CPU to the OS, which wakes you whenever it gets around to it.
- Spinning checks the clock constantly: precise, but burns a core.
- **Hybrid:** sleep until just before the deadline, then spin. The spin window
  must be **bigger than the worst sleep oversleep**. With 300 µs it wasn't
  (sleep overslept up to ~730 µs), and the p99 lateness ≈ oversleep − 300. With
  800 µs it matched spin.
- Hybrid's occasional big max: it gives the CPU back, so once in a while the OS
  returns it late. That's the price of saving CPU.

### Jitter and overruns
- **Jitter:** variation in when each step actually starts.
- **Overrun:** a step not finished before the next one was due. In HIL, a failed test.
- Size systems by the **worst case (max, p99)**, not the average. One late step
  is enough to fool the controller.

### Compute budget (the motor in the real-time loop)
Each 1 ms tick: one controller update + 20 RK4 plant steps.

| Setting | Compute (median / max) | Budget used | Overruns |
|---|---|---|---|
| 1 kHz, 50 µs plant | 308 / 750 µs | 31% / 75% | 0 |
| 5 kHz, 50 µs plant | 63 / 189 µs | 31% / 94% | 0 (no safety margin) |
| 1 kHz, 10 µs plant | 1,500 / 3,383 µs | 150% / 338% | 2000 / 2000 |

![Motor running in real time at 1 kHz](images/realtime-1khz.png)

*1 kHz, 50 µs plant step, 2 s run. Left: spin-up to 500 rad/s, load hit at
1.0 s (dip to ~470 rad/s), voltage steps ~5 V → ~7 V as the integral refills.
Right: compute per tick clusters at 300–350 µs with a second cluster ~550 µs
and spikes to 750 µs (OS interrupts / CPU frequency changes, not my code).
Start lateness: median 0.2 µs, max 21 µs.*

- At 10 µs every tick overran, and the loop fell 0.5 ms further behind each tick:
  over a second behind by the end. The plots still *looked* normal; only the
  timing data revealed it wasn't real time. Real HIL systems **abort on overrun**.
- Spikes in compute time (identical math every tick) come from the OS
  interrupting mid-computation or CPU frequency changes.
- Where the 300 µs goes: 80 calls to `derivatives()` per tick, each creating a
  tiny numpy array. Numpy has microseconds of overhead per small array. First
  thing to optimize if I need speed.

### The two ways real-time fails
1. **The OS steals time** (jitter, spikes). Fixed with real-time operating
   systems (e.g. PREEMPT_RT Linux), core isolation, dedicated hardware.
2. **The math takes too long** (compute). Fixed with faster code (C++/Rust,
   avoiding allocation), simpler models, or FPGAs.

**My rig's operating point: 1 kHz controller, 50 µs plant step.**

---

## 8b. Two processes over UDP (SIL)

The plant and controller are now separate programs exchanging fixed-size binary
messages (`scripts/sil_plant.py`, `scripts/sil_controller.py`). When the real
board arrives, it replaces the controller program and the plant side barely
changes. The UDP code lives in `src/hil_sim/io/udp.py`: the start of the I/O layer.

**Why UDP, not TCP:** TCP retransmits lost data, so one lost packet can stall
everything behind it for tens of milliseconds. In real time, **late data is
worse than lost data**, so real-time links use UDP (or CAN) and handle loss themselves.

**The plant is the master clock.** Each 1 ms tick it:
1. picks up the newest command **without ever waiting** (drains the socket, keeps the latest);
2. sends the current speed;
3. advances the motor one tick with whatever voltage it has.

The controller has no clock: it waits for a measurement, computes, replies,
like an interrupt-driven MCU. The answer to tick k is applied from tick k+1:
a realistic **one-tick delay** (sample, compute, then update PWM).

**Sequence numbers** let the plant compute **command age** = current tick − tick
the command answers. Same idea as CAN "alive counters" in automotive.

Windows quirk: sending UDP to a port nobody is listening on makes the *next*
receive throw `ConnectionResetError`; disabled with `SIO_UDP_CONNRESET`.

### Normal run

![SIL over UDP, normal run](images/sil-udp-normal.png)

*3 s, 1 kHz, 0 overruns / 3000. Same spin-up and load recovery as the
single-script version. Command age is flat at exactly 1 tick for every tick:
every command arrived in time for the very next tick.*

### Experiment: kill the controller mid-run (no watchdog)

![Controller killed, no watchdog](images/sil-controller-killed-no-watchdog.png)

*`--t-end 8 --load-time 5`, controller killed at ~2.7 s. Command age climbs one
per tick (no new commands). The plant keeps applying the **last voltage, 5 V,
forever**. Nothing looks wrong until the load hits at 5 s; then the motor sags
to ~300 rad/s and nothing responds. 0 overruns: timing was perfect, the
failure is that nothing noticed the controller was gone. Had it died during
spin-up (12 V), the motor would run at full speed indefinitely.*

### Experiment: no controller at all

![No controller running](images/sil-no-controller.png)

*Voltage stays 0 V, motor sits still, until the load at 5 s **back-drives it in
reverse** to ~−198 rad/s. With 0 V on the terminals nothing holds it; the load
is balanced only by friction + back-EMF braking:
ω = −T_load / (b + Kt·Ke/R) = −0.02 / (1e-6 + 1e-4) ≈ −198 rad/s.
Think of a hoist letting the weight fall.*

### The comm-loss watchdog

If no fresh command arrives within a timeout (20 ms here; commonly 10–100 ms),
the power stage ignores the stale command and goes to its **safe state** (0 V)
until commands resume. It belongs in the motor driver, which is what my plant
program represents. The plant keeps two voltages: `v_cmd` (what the controller
last asked for) and `v` (what the power stage actually applies).

![Watchdog trips after controller is killed](images/sil-watchdog-20ms.png)

*Watchdog 20 ms, controller killed at ~2.9 s (1 overrun / 8000). The red band
starts 20 ms after the last command; voltage drops 5 V → 0 V and the motor
brakes to a stop in ~0.3 s. At 5 s the load back-drives it to ~−198 rad/s, same
as the no-controller run. The watchdog worked, and it also shows 0 V isn't
automatically safe.*

**Is 0 V safe? Depends on the machine.**
- **Coast:** disconnect the motor. No braking at all.
- **Dynamic braking:** short the terminals (what 0 V does). Brakes a moving
  motor but can't hold a load still.
- **Controlled stop + mechanical brake:** needed whenever gravity or a load can
  move the system.

Choosing the safe state and verifying the trip time is a textbook HIL test.

---

## 8c. Run logging, and comparing runs

Until now every result vanished when the plot window closed. Now every
`sil_plant.py` run is saved automatically (`src/hil_sim/runlog.py`), and
`scripts/plot_run.py` replots or overlays any saved runs. Logs live in
`logs/`, which is git-ignored.

**Each run gets its own folder:** `logs/<timestamp>_sil_plant[_<tag>]/`
- `data.csv`: one row per tick, one column per signal, units in the names
  (`t_s`, `omega_rad_s`, `i_a`, `v_cmd`, `v_applied`, `cmd_age_ticks`,
  `watchdog_tripped`, `lateness_us`, `compute_us`). Opens in Excel.
- `meta.json`: how the data was made: every argument, the **git commit** and
  whether there were uncommitted changes, the time, and summary numbers
  (overruns, compute, commands received, watchdog ticks, final speed).

**Why log the context, not just the numbers:** a CSV is meaningless a week
later unless you know what produced it. The git commit makes a run
reproducible: check out that commit and rerun it.

**Never write files inside the real-time loop.** Disk writes can stall for
milliseconds and cause overruns. The loop only fills preallocated arrays;
the file is written once, after the run. Real HIL rigs do the same: record in
memory during the test, store outside the real-time path.

**Distributed-system lesson:** the saved settings don't include Kp or Ki,
because the gains live in the *controller* process and the plant only knows
its own settings. Labeled runs with `--tag` for now. Real rigs have every
component report its configuration into one shared log.

Commands:
```
python scripts/sil_plant.py --tag kp005 --no-plot   # run and save, no plot
python scripts/plot_run.py --last 2 --info          # overlay last 2 runs + print settings
python scripts/plot_run.py logs/<run1> logs/<run2>  # overlay specific runs
```

### Experiment: Kp 0.05 vs Kp 0.15 (Ki 0.5 for both, setpoint 500, load at 1.5 s)

![Kp 0.05 vs Kp 0.15](images/compare-kp005-vs-kp015.png)

*Both runs: command age flat at 1 tick, so the differences are purely tuning.*

**The rise is identical at first.** For ~50 ms both are saturated at 12 V, and
while the output is pinned the gain doesn't matter: 12 V is 12 V. **The
actuator limit, not the tuning, sets the speed of big moves.** They differ in
when they leave saturation: P alone exceeds 12 V until error < 12 / Kp.
- Kp 0.05: leaves at error 240 → eases off at ~260 rad/s.
- Kp 0.15: leaves at error 80 → full voltage until ~420 rad/s, then a sharp corner.

**Kp 0.15 has a slow tail.** It reaches ~470 rad/s fast, then creeps the last
30 rad/s over ~0.5 s, and its voltage undershoots to ~4.9 V before climbing
back to 5 V. Cause: the gain *ratio*. Rule of thumb Ki/Kp ≈ 1/τ_mech ≈ 10.
- Kp 0.05, Ki 0.5 → ratio 10, matched to the motor: smooth arrival.
- Kp 0.15, Ki 0.5 → ratio 3.3: integral relatively too weak. P does the fast
  part, then the leftover error closes only at the integral's pace
  (time constant ≈ Kp/Ki ≈ 0.3 s).
- **Raising Kp without raising Ki = fast start, long slow tail.** Classic tuning mistake.

**Kp 0.15 rejects the load far better.** At 1.5 s: Kp 0.05 dips to ~470 rad/s;
Kp 0.15 barely moves (~488) and recovers almost at once. Higher Kp = stiffer
loop: the same speed drop gets 3× the corrective voltage instantly, before
the integral acts. **Disturbance rejection is usually the main reason to raise Kp.**

**Takeaway:** "better tuning" depends on what you care about (settling vs
disturbance rejection), and you answer it with logged evidence, not memory.
Untested next step: Kp 0.15 with Ki 1.5 (ratio back to 10) should keep the fast
rise and load rejection without the tail, possibly with a small overshoot.

---

## 8d. Operator interface: the live dashboard

Milestone 3 turns the rig from "scripts and flags" into one window you watch
and control. Step 1 is a **read-only live dashboard** (`scripts/dashboard.py`,
built with Dear PyGui), a third process alongside the plant and controller.

**Telemetry stream:** every tick the plant sends one `TELEMETRY` packet
(seq, time, speed, current, commanded and applied voltage, load, command age,
watchdog state) to the dashboard's port (5007). 1,000 packets/s, ~60 bytes each.

**The rule: the UI must never be able to stall the real-time loop.**
- The plant sends telemetry with a non-blocking, send-only socket (`UdpSender`).
  Nobody listening? The packet is dropped. The plant never waits or retries.
- Closing, freezing, or crashing the dashboard has zero effect on the loop.
- This is why telemetry is a separate one-way stream, not something the plant
  "asks" the UI about.

**Inside the dashboard, two threads with separate jobs:**
- A receiver thread drains the socket into ring buffers (`deque(maxlen=...)`
  holding the last N seconds). It never touches the GUI.
- The GUI loop redraws ~60 times a second from a **copy** of the buffers, taken
  under a lock, so it never reads half-updated data.
- Data arrives at 1 kHz but is drawn at ~60 Hz: the display doesn't need every
  sample live, while the logs keep all of them.

**Status panel:**
- LINK: live, or silent for N s (no packet in 0.5 s).
- WATCHDOG: ok, or TRIPPED (0 V).
- Command age, packets received, **dropped** (sequence-number gaps: UDP losses),
  and runs seen (a sequence number going backwards means a new plant run started,
  so the plots reset).

![Live dashboard during a load step](images/dashboard-load-step.png)

*Live dashboard (test run, load 0.02 N·m at 3 s): LINK live, WATCHDOG ok,
command age 1 tick, 5,338 packets received, 0 dropped. The 5 s window scrolls
with sim time. The load step shows the familiar dip to ~473 rad/s and recovery,
the voltage stepping 5 V → 7 V and the current 0.1 A → 2 A to carry the load.
Commanded and applied voltage overlap exactly because the watchdog never tripped.*

**Things to watch on it:**
- Kill the controller: WATCHDOG turns red; applied voltage drops to 0 while the
  commanded voltage stays frozen at its last value (the gap between the two lines
  is the watchdog acting).
- Close and reopen the dashboard mid-run: the plant doesn't notice.

Decision record: `docs/decisions/0002-dashboard-separate-process.md`.

---

## 8e. Live controls, and bumpless gain changes

Step 2 turns the dashboard into a control panel: sliders for the controller's
**setpoint, Kp and Ki**, and a **manual load override** for the plant, all
applied while the motor runs.

**Two new one-way channels, same rule as telemetry:**
- dashboard → controller (port 5008): `CTRL_PARAMS` = setpoint, Kp, Ki
- dashboard → plant (port 5009): `PLANT_PARAMS` = override on/off, load torque
- The real-time side **polls** for them (non-blocking, newest wins) and never
  waits. The controller checks *after* replying, so it adds no delay to the command.

**Send desired state, not events.** Messages say "Kp is 0.1", not "raise Kp".
The dashboard resends the full state 10×/s once you touch a control. A lost
packet is healed by the next one, a controller restarted mid-session is brought
back to the panel's values within 0.1 s, and repeating a message changes nothing
(it's *idempotent*). "Increase by 0.01" messages would drift if one were lost or
duplicated.

**Confirm what's actually applied.** The controller echoes the setpoint and gains
it is really using in every `COMMAND`; the plant logs them per tick and forwards
them in telemetry. The panel shows "Controller is using: ..." and **in sync** vs
**waiting for controller...** If the controller isn't running, the sliders move
but nothing happens, and the panel says so. In real systems, never trust that a
setting was applied because you sent it; read it back.

**Side benefit:** the run log now records the setpoint and gains every tick
(the "gains missing from logs" problem from 8c is fixed at the source).

### Experiment: change Ki live (test run, 500 rad/s steady, Ki 0.5 → 1.0 at 2.6 s)

![Changing Ki live kicks the output](images/dashboard-ki-bump.png)

*Nothing else changed, yet the voltage command jumped **5.05 V → 10.1 V in one
tick**, current spiked to ~5 A and speed surged to **~563 rad/s (+13%)** before
the loop pulled it back over ~0.3 s.*

**Why:** the controller stores the raw integral ∫e·dt and computes
`I = Ki × integral`. At steady state the integral is 5.05 V / 0.5 = 10.1 (so
I = 5.05 V, exactly what holds 500 rad/s). Doubling Ki doubles I instantly to
10.1 V, even though the error is zero. The stored "tank" didn't change; the
multiplier on it did.

This is the **bumpless transfer** problem. A gain change (or switching
manual ↔ automatic, or between controllers) should not kick the output.
Two standard fixes:
1. **Store the integral term in volts:** accumulate `Ki·e·dt` instead of `e·dt`.
   Changing Ki then only changes how fast it grows from now on.
2. **Rescale on change:** when Ki changes, set `integral *= old_Ki / new_Ki`,
   keeping `Ki × integral` (the I term) the same.
Open exercise (in `control/pi_controller.py`, my code): implement one and add a
test: settle at a steady state, change Ki, assert the output doesn't jump.

### Experiment: setpoint and load from the panel

![Live setpoint and load changes](images/dashboard-live-controls.png)

*Setpoint 500 → 800 at ~5.8 s: saturates at 12 V briefly, settles at ~8.1 V
(800 / 99). Load override 0.03 N·m at ~7.6 s: dip to ~760 rad/s, recovery,
voltage ~11.1 V and current ~3.1 A to carry it. Ki is 1.0 here (ratio 20), and
the 800 rad/s step settles quickly with little overshoot. 0 dropped packets.*

Note at 800 rad/s with 0.03 N·m the controller needs ~11.1 V of the 12 V
available: little headroom left. A slightly bigger load or setpoint and it would
saturate and stop tracking.

### What the knobs change (steady state vs journey)

**Setpoint and load decide where the system ends up; Kp and Ki decide how it
gets there.** From the motor equations with derivatives = 0:
- voltage needed ≈ speed / 99 + 100 × load
- current needed ≈ 100 × load (+ a little for friction)
Gains don't appear. Checked against runs: 500 rad/s → 5.05 V; + 0.02 N·m →
7.05 V and 2.05 A; 800 rad/s → 8.08 V; 800 + 0.03 → 11.1 V, 3.1 A.
- Biggest holdable load at a speed: (12 − speed/99) / 100 → ~0.069 N·m at
  500 rad/s, ~0.039 at 800. Beyond that, voltage pins at 12 V and no gain helps.
- Load: speed returns to setpoint (PI), but voltage and current stay higher;
  the I term alone holds the extra voltage.
- Kp: faster rise, smaller load dip; too high → chatter (and noise, see 8f).
- Ki: closes remaining error faster, more overshoot; Ki = 0 → steady error.

---

## 8f. Fault injection from the dashboard

Step 3 adds a fault panel. Faults live in `src/hil_sim/io/faults.py` and run
inside the plant process, **in the signal path** between motor and controller.
That's where a real HIL simulator injects them: it owns every wire between the
device under test and the (simulated) world. The motor physics stay honest, the
controller never knows, and only the signals are corrupted.

| Fault | Where it acts | Real-world cause |
|---|---|---|
| Freeze speed sensor | sensor path | hung encoder, stuck CAN message |
| Sensor offset | sensor path | miscalibration, wrong encoder resolution |
| Sensor noise | sensor path | EMI, quantization |
| Drop sensor packets (%) | sensor path | lossy bus, overloaded network |
| Cut command link | command path | broken cable, dead bus |
| Supply sag (V limit) | power stage | weak battery, brownout, current limit |

The plant logs **both** the true speed and the speed the controller was told
(`omega_rad_s` vs `omega_meas_rad_s`), plus `fault_flags` per tick. The
dashboard plots both: the gap between them is invisible to the controller and
visible only because the simulator knows the truth. That gap is the whole
point of HIL fault testing. Faults are part of the plant's desired-state message
(resent 10×/s), and `tests/test_faults.py` checks each one.

All numbers below are from a test run in the cloud with your controller code
(Kp 0.05, Ki 0.5).

### Sensor offset (+50 rad/s at 500 rad/s)

![Sensor offset](images/fault-sensor-offset.png)

*The controller regulated the **measured** speed to 500, so the **true** speed
settled at **450 rad/s**, 10% slow, while everything the controller can see
says "perfect". Voltage dropped to ~4.5 V to match.*
A closed loop is only as good as its sensor: it rejects disturbances, but it
faithfully follows sensor errors. No gain fixes this; you need a second,
independent measurement or a calibration check.

### Sensor noise (std 10 rad/s)

![Sensor noise](images/fault-sensor-noise.png)

*Measured speed std 10.2 rad/s, but the **true** speed only wobbled ~2 rad/s
(rotor inertia filters it). The voltage command, though, jittered with std
**0.52 V ≈ Kp × noise = 0.05 × 10**.*
P passes sensor noise straight to the actuator, scaled by Kp. Raise Kp for a
stiffer loop and the actuator gets noisier: the core Kp trade-off, and why D
(which differentiates noise) is avoided for speed loops. Fixes: filter the
measurement (which adds lag), lower Kp, or a better sensor.

### Supply sag to 6 V (at 800 rad/s, for ~2 s)

![Supply sag](images/fault-supply-sag.png)

*Applied voltage capped at 6 V, so speed fell to **594 rad/s** (≈ 6 × 99). The
controller kept **commanding 12 V**: it doesn't know the supply sagged. On
release: back to 800 with a small overshoot to **813 rad/s (1.6%)**.*
The controller's anti-windup only knows its **own** ±12 V limit. During the sag
the integral kept filling until P + I reached 12 V, past what the motor
actually got. Offline checks with the same controller:

| Setpoint, sag | Speed during sag | I term at release (needed) | Overshoot after |
|---|---|---|---|
| 800, 6 V | 594 | 8.71 V (8.08) | 1.6% |
| 800, 7 V | 693 | 9.20 V (8.08) | 2.3% |
| 500, 3 V | 297 | 6.92 V (5.05) | 6.2% |
| 500, 4 V | 396 | 8.13 V (5.05) | **9.0%** |

Anti-windup is only as good as the controller's knowledge of the real limit.
Real drives measure the bus voltage and use it as the limit, or feed the
actually-applied voltage back into the integrator (back-calculation).
**Fixed since** (see 8h): the controller now receives the bus voltage and uses it
as its limit, so during a sag it commands the sag voltage, not 12 V.

### Cut command link (at 800 rad/s)

![Command link cut](images/fault-link-cut.png)

*Watchdog tripped **20 ms** after the cut (exactly the timeout). Applied voltage
→ 0 V while the last commanded value (8.08 V) stays frozen; current swung to
about −8 A (dynamic braking) and the motor stopped in ~0.5 s. Command age
climbed one per tick.* The watchdog from 8b, now testable with one click.

### Scrolling back through the run

The dashboard now keeps **the whole current run** (`src/hil_sim/history.py`),
not just the last 5 s. Untick **follow live** (or drag the time slider, or
use **< back** / **fwd >**) to look at earlier moments while the rig keeps
running; **window** sets how many seconds are on screen; **Live** jumps back.
A stats line summarizes exactly the stretch in view: speed min/mean/max,
measured mean, voltage and current, % of time the watchdog was tripped, and
which faults were active.

How it's built, and why:
- **Preallocated numpy arrays** (default 15 min at 1 kHz, `--history`), one per
  signal, filled by the receiver thread. Same rule as the plant: no growing
  lists. A full buffer drops its oldest half and keeps going.
- **Thin for drawing, compute stats on everything.** A plot ~1,000 px wide can't
  show 60,000 points, and drawing them all every frame costs CPU (a real factor
  on the laptop). The view is cut into buckets and each keeps its **min and
  max**: ~1,500 points per series, but spikes and noise bands still look right.
  Keeping every Nth sample instead would make a single spike disappear or flicker
  (aliasing). `tests/test_history.py` checks that a lone spike survives.
- The stats line uses the full-rate samples, so numbers are exact even when the
  plot is thinned.

![Scrolled back to an earlier stretch](images/dashboard-scrolled-back.png)

*Paused view of 1–7 s while the run was at 10.9 s: the +50 offset (true speed
450) and the noise burst, with the stats line for exactly that stretch.*

### Y axes that don't zoom into nothing

Plain auto-fit failed on a controller that works: once speed sat on the
setpoint for a while, the visible range shrank to a fraction of a rad/s, the
axis zoomed in to match, and the line vanished into the plot edges. Fix
(`src/hil_sim/axes.py`, `AutoRange`):
- **Minimum span** per plot: speed 50 rad/s, voltage 2 V, current 1 A, load
  0.01 N·m. A flat signal sits mid-plot on a sensible scale.
- **Fast out, slow in:** the range widens immediately when data needs room
  (a load dip, a fault), and narrows gradually afterwards, so it doesn't jump.
- Reset when a new plant run starts.

General lesson: an auto-scale that follows the data blindly magnifies noise
exactly when the system is behaving best. Displays need a floor on their zoom.

### Not yet tried (predictions to check)
- **Freeze at steady state:** slow silent drift upward, like 7 run A.
- **Packet loss 20%:** the controller skips ~20% of updates; command age is
  sometimes 2; barely visible. Watchdog trips only after 20+ drops in a row
  (0.2²¹: essentially never). **At 90% loss** that's likely every second or two,
  so expect intermittent watchdog trips and a stuttering motor.

---

## 8g. Scripted scenarios: the rig as a test bench

Clicking around the dashboard is exploration. Real HIL benches are used for
**automated, repeatable tests**: "do this, then this, and check the result meets
the requirement", run on every firmware change. Step 4 adds that:

```
pytest scenarios          # ~35 s, runs in real time
pytest scenarios -v -s    # also prints each run's log folder and overrun %
```

**How a scenario runs** (`scenarios/rig.py`):
1. Launches the real `sil_controller.py` and `sil_plant.py` as processes, on their
   own ports (5015-5019) so a dashboard on the normal ports can stay open.
2. Watches telemetry for sim time and plays a **timeline**, e.g.
   `at(1.0, setpoint=800.0)` or `at(1.0, faults=Fault.CMD_LINK_CUT)`, sending the
   same desired-state messages the dashboard sends.
3. Loads the plant's **full-rate run log** and checks it (`hil_sim/checks.py`):
   `changed_at`, `settling_time`, `overshoot_frac`, `min_in`, `first_time`...

**Design choices worth remembering:**
- **Judge the recorded log, not the telemetry stream.** Telemetry is lossy UDP;
  the plant's own log has every tick. A dropped packet can't flip a verdict.
- **Anchor on when things actually happened.** A parameter takes a tick or two
  to arrive, so checks find the real change time in the log (`changed_at`)
  instead of trusting the scheduled time.
- **Requirements are numbers.** "Settles within 2% in 0.3 s, overshoot < 5%" is
  testable; "responds well" isn't.
- **Known gaps are tests too.** Requirements the controller doesn't meet yet are
  `xfail(strict=True)` with the reason. They show as XFAIL (expected). When a fix
  works, the test passes unexpectedly and strict mode reports **XPASS(strict) as a
  failure on purpose**, prompting you to remove the mark so it's guarded forever.
- **Timing is reported, not failed.** Each run warns if > 5% of ticks overran, so
  a slow laptop is visible without turning every scenario red. Results stay valid
  because SIL runs in lockstep (8c/laptop discussion).
- **Not in CI.** Scenarios need real time and a machine that keeps up; GitHub's
  shared runners don't guarantee that. CI runs the fast unit tests (`tests/`).

### Results (cloud test run with your controller, Kp 0.05, Ki 0.5)

| Scenario | Requirement | Measured | Result |
|---|---|---|---|
| Step 500 → 800 | settle < 0.3 s, overshoot < 5%, no trips | 0.131 s, 0%, 0 trips | pass |
| Load 0.02 N·m at 500 | dip < 8%, recover < 0.5 s, V = 7.05 ± 0.1 | 5.5%, 0.158 s, 7.05 V | pass |
| Command link cut | trip < 25 ms, 0 V, < 50 rad/s after 1 s | 20 ms, 0 V, 0.02 rad/s | pass |
| Sensor noise std 10 | V jitter ≈ 0.5 V, speed within 10 rad/s | 0.50 V, 5.6 rad/s | pass |
| Change Ki 0.5 → 1.0 | kick < 0.5 V | **+5.05 V** | xfail (bumpless) |
| Supply sag 4 V for 2 s | overshoot < 3% after | **9.1%** (545 rad/s) | xfail (windup) |
| Frozen sensor + load | hold within 10% or go safe | **303 rad/s, 5.05 V** | xfail (plausibility) |

The three xfails are exactly the gaps the dashboard experiments found, now
pinned down as requirements with numbers. The 800 rad/s step settles with 0%
overshoot because the output saturates at 12 V on the way up and the
anti-windup keeps the integral from overfilling.

---

## 8h. Fixing the controller: bumpless Ki and bus-aware anti-windup

Two of the three gaps the rig found are fixed, and their scenarios now pass and
are enforced (xfail marks removed). Result: **6 passed, 1 xfailed** (the
remaining one is the frozen-sensor check).

### Bumpless Ki
- **Before:** stored the raw integral ∫e·dt and output `Ki × integral`. That
  stored number only means "the right voltage" for the Ki it was built with;
  doubling Ki at steady state doubled the I term instantly (**+5.05 V kick**).
- **After:** store the **I term itself in volts**: each tick add `Ki·e·dt`.
  Changing Ki only changes how fast it grows from now on. Anti-windup is the same
  idea: propose `i_term + Ki·e·dt`, commit unless it pushes further past a limit.
- When Ki is constant the two forms are mathematically identical, so nothing
  else changed (all other scenarios still pass).
- Unit test: hold `i_term = 5.0` at zero error, change Ki 0.5 → 1.0, output stays
  5.0 (old code: 10.0). Existing test expectations changed from ∫e·dt to Ki·∫e·dt.

### Anti-windup that knows the real limit
- **Before:** limits fixed at ±12 V; during a supply sag the controller thought
  it had headroom, the integral kept filling, 9.1% overshoot after recovery.
- **The missing piece was information, not logic.** The plant now sends two more
  measurements every real drive has, in every SENSOR packet: **bus voltage**
  (`v_bus`: 12 V, or the sag value) and **motor current** (`i_a`, for the
  frozen-sensor check next).
- **Fix (two lines):** before each update, `ctrl.output_min, ctrl.output_max =
  -v_bus, v_bus`. During a sag the controller sees it's at its limit at once and
  the existing anti-windup freezes the I term at the ~5 V it already held.

### Lesson: tests that pass for the wrong reason
The first scenario run after the change had a one-letter typo (`crtl` for
`ctrl`): the controller crashed on its first packet, so **no controller ran in
any scenario**. The plant alone, watchdog tripped, held 0 V. Results:
- 3 failures with strange numbers ("setpoint never changed", "speed dipped
  139.4%" = motor back-driven to −197 rad/s by the load, "jitter 0.00 V"),
- but also **two XPASSes and one pass**: a motor that never spins can't
  overshoot, 0 V looks "safe", and a watchdog already tripped "trips in 0 ms".

A check is only meaningful if the system under test was actually running. Fix:
`scenarios/rig.py` now checks **rig health before any verdict**: the controller
must not crash (its error is shown) and must answer ≥ 90% of ticks. Real HIL
benches do the same (pre-test checks / "bench self-test").

---

## 8i. Catching a lying sensor: the voltage residual

The last gap: with the speed reading frozen, a load hit and the controller did
nothing (motor sagged to 303 rad/s while the reading said 500). A frozen value
*looks* perfectly healthy on its own, so the check has to compare it with
something independent. The controller already gets two other measurements:
voltage (what it applied) and current.

**The physics:** a DC motor obeys `V = R·i + L·di/dt + Ke·ω`. Ignore the small
L·di/dt term and compute the residual every tick:

    r = V_applied − R·i_a − Ke·ω_measured

- Honest sensor: r ≈ 0 (e.g. 7.05 − 2.05 − 5.00 = 0 V).
- Frozen at 500 rad/s while the motor slows under load: r goes negative
  (5.05 − 2.05 − 5.00 = −2 V in the hand example).

This is **analytical redundancy**: the motor model is a second, "virtual" speed
sensor. No extra hardware.

**The rule** (`control/plausibility.py`, `SensorPlausibility`): trip when
|r| > 0.5 V for **20 ticks in a row** (20 ms), then **latch** at 0 V until
`reset()`. Two details matter:
- **Use the previous tick's voltage.** The current measured now was produced by
  the voltage applied last tick; pairing it with this tick's command compares
  cause and effect from different moments.
- **Use the voltage actually sent** (after clamping to ±v_bus and after the
  fault override), so a supply sag or the trip itself doesn't confuse it.

**Why "N ticks in a row" and not just a threshold:** a naive "reading hasn't
changed" check fails (a healthy sim repeated identical readings for 1676
ticks), and a bare threshold false-trips on transients. Offline run with the
real plant and controller (Kp 0.05, Ki 0.5):

| Run | max \|r\| | longest stretch over 0.5 V | result |
|---|---|---|---|
| Healthy: start 0→500, step to 800, load 0.02 N·m | 1.59 V | **1 tick** | never trips |
| Frozen at 1.0 s, load at 1.5 s | 6.98 V | 1470 ticks | trips at 1.549 s (49 ms after the load) |

So transients do cross the threshold (the L·di/dt term at startup), but only
for a single tick: the 20-tick hold has a 20× margin. Result: **7 passed**,
every scenario enforced.

**Things to remember for the MCU port:**
- While faulted, the PI update still runs, so its I term keeps acting on a
  frozen reading. Harmless while the fault latches forever; if a reset is ever
  added, skip or reset the controller while faulted to avoid a kick on restart.
- The trip is silent. On the MCU, report it as a fault flag in the reply packet.
- "Safe" depends on the load: at 0 V, this sim's constant load torque drives
  the motor *backwards* (−191 rad/s by 2.0 s). Real friction loads just stop; a
  hoist or a vehicle on a hill would need a brake. 0 V is a safe state only if
  the mechanics are.

---

## 8j. PIL step 2: framing, the link layer, and a fake board

**What changes in PIL:** only the wire between plant and controller. The plant,
dashboard, faults and scenarios stay; the controller moves from a Python process
(UDP) to the ESP32 (USB serial). So step 2 makes that wire swappable and gets the
serial version working before the board exists.

**Why serial needs framing.** UDP delivers whole packets (envelopes). A serial
port delivers a continuous byte stream with no boundaries, and bytes can be lost
or garbled (the ESP32 even prints a boot log when it resets). Two jobs:
- **Where does a message end?** COBS rewrites each message so `0x00` never occurs
  inside it; `0x00` then marks the end of every frame. A receiver that joins
  mid-stream or after garbage just waits for the next `0x00` and is in sync:
  **self-synchronizing**. (The alternative, start byte + length, can be fooled
  when the start byte appears inside the data.)
- **Did it arrive intact?** A CRC-16 (CCITT, polynomial `0x1021`) is the remainder
  of dividing the message, as one big binary number, by an agreed divisor. It
  depends on every bit and its position, so it catches any single flipped bit,
  any burst up to 16 bits, swapped bytes; random garbage passes ~1 in 65,536.
  Why it matters here: one flipped bit turns a 2.0 V float32 command into
  3.7 × 10¹⁹ V (clamped to full throttle).

Frame = `COBS(payload + CRC16) + 0x00`. I wrote the three algorithms
(`crc16_ccitt`, `cobs_encode`, `cobs_decode`); they get ported to C++ next.

**Wire format: float32 with a type byte.** At 921600 baud the link moves ~92
bytes/ms; SENSOR is 21 B (25 B framed, ~0.27 ms), COMMAND 22 B (26 B framed).
Doubles would be 36+ B, and the ESP32's FPU is single precision anyway. A type
byte (SENSOR 0x01, COMMAND 0x02, PARAMS 0x03) lets one link carry several
messages: the board has only this one connection, so the plant **forwards the
dashboard's setpoint/gains** to it. COMMAND also carries a status byte (bit 0:
sensor fault latched), the "report the trip" item from 8i.

**The link layer** (`io/link.py`): the plant only calls `send_sensor`,
`poll_command` and `send_params`. `UdpControllerLink` (SIL) and
`SerialControllerLink` (PIL) implement them; `--link udp|serial` picks one. Same
plant, dashboard and scenarios for a Python controller or a real MCU.

**The fake board** (`scripts/fake_board.py`) speaks the exact serial protocol
over a TCP socket that pyserial opens like a serial port (`socket://`), running
the same controller code. When the board arrives it's replaced by a COM port.

### Results (cloud test run, 3 s at 1 kHz, setpoint 500)
| Run | good frames | bad frames | command age (median / max) | final speed |
|---|---|---|---|---|
| UDP (SIL) | n/a | n/a | 1 / 4 ticks | 500.00 rad/s |
| Serial via fake board | 2999 | 0 | 1 / 2 ticks | 500.00 rad/s |
| Fake board `--corrupt 0.002` (155 bits flipped) | 2843 | 157 | 1 / 3 ticks | 500.00 rad/s |

- Every damaged frame was rejected; none was acted on. The plant just kept the
  previous command for a tick (command age up to 3), well inside the 20 ms
  watchdog. Losing ~5% of commands didn't move the motor.
- 155 flips made 157 bad frames, not 155: a flip that *creates* a `0x00` splits one
  frame into two bad ones; a flip that *destroys* a delimiter merges two frames
  into one bad one (two commands lost). Framing errors and CRC errors both end up
  as "drop it".
- `pytest scenarios --link fake`: **7 passed**, the whole suite through serial
  framing and parameter forwarding.

---

## 8k. PIL step 3: porting the controller and framing to C++

The firmware (`firmware/pil_controller`) is split so most of it runs on the PC:
`lib/hil/` (framing, protocol, controller) is plain C++ with no Arduino code and
has 22 Unity unit tests (`pio test -e native`), using the same numbers as the
Python tests plus one frame compared byte-for-byte with the Python output.
`src/main.cpp` is the thin Arduino layer: read Serial, feed the frame reader,
answer each SENSOR with a COMMAND, LED status, and a session reset after 500 ms
without data (the board stays powered between runs, so its integrator and fault
latch must not carry over).

**Result before any hardware:** built for the PC (a stand-in for Arduino's Serial
over a TCP socket) and run against the real Python plant, my C++ firmware passed
**all 7 scenarios** (`pytest scenarios --link fake` with the C++ build in place of
`fake_board.py`); 2999/3000 frames good, final speed 499.9996 rad/s.

**MCU rules this code follows:** `float` not `double` (S3 FPU is single
precision), no heap after `setup()`, fixed preallocated buffers, and no
`Serial.print`: Serial is the link to the plant, so text would arrive as garbage
frames (status goes on the RGB LED instead).

### Bugs I made in the port (and what caught them)
- **De Morgan:** Python `not (high or low)` became `!high || !low`. Since both can't
  be true at once, that's always true: anti-windup silently off. Correct:
  `!(high || low)` or `!high && !low`. Caught by the anti-windup unit test.
- **Output index tied to input index** (`out[i+1]`) in COBS encode. Works until a
  254-byte run, where an *extra* code byte shifts every later output byte; the
  0xFF branch then overwrote a data byte. Fix: a separate write index `n` that only
  moves forward. Caught by the 254-run round-trip test.
- **No capacity checks** (`out_cap` unused, and the compiler said so with an
  unused-parameter warning). Python's bytearray grew; a C array is just
  overwritten past its end. Rule: check room before every write.
- **The Python off-by-one came back** (`read_index + code > len + 1`). In C++ it
  reads `in[len]`, one past the array: a buffer over-read, the classic
  packet-parser security bug. Caught by the "exactly one byte short" test.
- **Decode forgot to restore zeros** between blocks; most decode vectors failed.
- **Tests that pass against empty stubs:** before the port, 3 of 9 framing tests
  passed because stubs returned `0xFFFF`/`false`/`0`, which happen to be right for
  "reject bad input" cases. A passing test proves nothing until you've seen it
  fail; pair every "rejects" test with "accepts" tests.
- **`printf` on the data link:** I added `printf("Speed sensor implausible...")` in
  `SensorPlausibility::reset()`. Two problems: it was in the function that *clears*
  the fault (and `reset()` also runs at every new session), and on the ESP32
  `printf` goes to UART0, the same wire the plant listens on, so every session
  would have injected text into the protocol stream. The PC build didn't show it
  (there `printf` goes to the terminal), which is exactly why firmware also gets
  tested on the board. Faults are reported in-band instead: COMMAND's status
  byte plus the red LED.

**Toolchain notes (Windows):** PlatformIO builds for the ESP32 with no board
attached. PC unit tests (`env:native`) need a host compiler: MSYS2 →
`pacman -S mingw-w64-ucrt-x86_64-gcc`, `C:\msys64\ucrt64\bin` on the user PATH,
then a full VS Code restart. Result: 13/13 controller tests, then 22/22 with
framing; CI runs them on every push (`firmware-tests` job).

### Step 1 is ready for the board
`firmware/serial_echo` echoes bytes; `scripts/measure_serial_latency.py` pings it
(25-byte messages, one framed SENSOR) and reports RTT median/p90/p99/max. Three
envs to compare: UART with low-latency driver settings (`setRxFIFOFull(1)`,
`setRxTimeout(1)`; the default waits for 120 bytes or ~10 idle byte-times), UART
with defaults, and the S3's native USB. Time on the wire alone for 25 bytes there
and back at 921600 baud: 0.54 ms. Measured results: section 8l.

---

## 8l. PIL on the board: bring-up and measured serial latency

**Board:** ESP32-S3-DevKitC-1 clone, **N16R8** (16 MB flash, 8 MB octal PSRAM).
No soldering or wiring is needed for PIL: power and data both come over USB, and
the header pins only matter in Milestone 5. The `esp32-s3-devkitc-1` PlatformIO
board config runs unchanged on the N16R8 (it just uses 8 of the 16 MB of flash).

**Two USB-C ports, told apart by their USB IDs** (`measure_serial_latency.py --list`):
| Port label | Shows up as | VID:PID | What it is |
|---|---|---|---|
| UART / COM | `USB-Enhanced-SERIAL CH343` (COM4) | `1A86:55D3` (WCH) | USB-to-UART bridge chip, then a 921600-baud UART into the ESP32 |
| USB | `USB Serial Device` (COM5) | `303A:1001` (Espressif) | the ESP32-S3's own USB Serial/JTAG peripheral, no bridge chip |

VID `303A` is Espressif, `1A86` is WCH (maker of the CH340/CH343), `10C4` would be
Silicon Labs (CP210x). Windows 11 had the CH343 driver already. Out of the box the
native port showed as `303A:4001` (COM3): the factory demo firmware's own USB stack,
which also drove the color-cycling RGB LED. After the first upload that firmware is
gone, the LED stays dark until `pil_controller` lights it, and the port enumerates
as the chip's built-in USB Serial/JTAG (`303A:1001`, COM5). The small red LED is power.

### Step 1 results: round-trip latency (25-byte ping, 2000 pings each)
| Echo firmware | min | **median** | p90 | **p99** | max | > 1 ms | lost/garbled |
|---|---|---|---|---|---|---|---|
| UART, tuned (`setRxFIFOFull(1)`, `setRxTimeout(1)`) | 0.535 | **0.583** | 0.633 | **0.718** | 1.305 | 1 of 2000 | 0 |
| UART, driver defaults | 0.698 | **0.766** | 0.817 | **0.975** | 2.247 | ~15 of 2000 | 0 |
| **Native USB (COM5)** | **0.212** | **0.300** | **0.380** | **0.528** | 2.495 | 2 of 2000 | 0 |

![UART, tuned settings](images/serial-rtt-uart-tuned.png)
![UART, driver defaults](images/serial-rtt-uart-default.png)
![Native USB](images/serial-rtt-native-usb.png)

**What the numbers say:**
- **Moving the controller to the chip costs no extra control delay.** With the
  tuned UART, 99% of replies come back in under 0.72 ms, inside the 1 ms tick,
  so the plant applies them at the next tick: the same command age as SIL over
  UDP.
- **Faster than the wire?** The bytes alone need 0.543 ms there and back (25 bytes
  × 10 bits × 2 at 921600 baud), yet the tuned minimum was **0.535 ms**. With
  `setRxFIFOFull(1)` the board starts echoing the first byte while the last ones
  are still arriving: sending and receiving **overlap** (pipelining), so the real
  floor is about one direction (0.27 ms) plus USB, CH343 and driver overhead
  (~0.3 ms).
- **What the defaults cost:** by default the UART driver hands bytes to the
  program only when its hardware FIFO fills (120 bytes) or the line has been idle
  for a timeout. A 25-byte message never fills it, so every message waits for the
  idle timeout, and no overlap is possible. Cost: **+0.18 ms median (+31%)**.
- **The tail is what bites.** Both medians are fine; the difference is p99:
  0.72 → 0.98 ms, right at the 1 ms tick, so ~1% of commands would arrive a tick
  late instead of 1 in 2000. Two lines of configuration bought that back. The
  defaults are a sensible throughput/CPU tradeoff (fewer interrupts) that's wrong
  for small, latency-critical messages.
- **Native USB is about twice as fast** (median 0.30 ms, p99 0.53 ms): it skips
  the CH343 bridge *and* the 921600-baud wire, moving data at USB full speed
  (12 Mbit/s, ~13x the UART). The "wire time" line and the 921600 in the plot
  title don't apply to it.
- **The rare spikes** (1.3, 2.2, 2.5 ms) are about the same on all three links,
  so they come from Windows scheduling the measuring script late, not from the
  board or the link. Faster hardware doesn't fix a non-real-time OS; that's why
  real HIL rigs run on a real-time OS.
- **Choice: UART (COM4) stays the main PIL link.** Both fit the tick; UART is what
  real ECUs use (UART/CAN wires, not USB), and native USB re-enumerates when the
  chip resets, so the port can vanish mid-run.

### First closed-loop run on the board
`pil_controller` uploaded to COM4; the plant ran with `--link serial --serial-port
COM4` and the dashboard open. The controller on the chip held 500 rad/s, followed
dashboard setpoint changes (forwarded by the plant), and the link was clean:
30,000 frames received, 0 dropped or corrupt.

![First PIL run on the ESP32-S3](images/pil-dashboard-first-run.png)

**"Why won't it go past ~990 rad/s, even with more Ki?"** Physics, not the
controller: the output saturates at the 12 V supply, and at full voltage
`ω_max = (V − R·i) / Ke`. With the default 0.02 N·m load (i = 2 A):
(12 − 1 × 2) / 0.0101 ≈ **990 rad/s**, exactly the dashboard's max of 990.1.
Unloaded it would be ~1188. More Ki can't add voltage that isn't there; the
anti-windup correctly freezes the integrator, so when the setpoint dropped from
~1100 to 800 after 10 s of saturation, speed landed on 800 with no overshoot
(the brief −8 A is the motor braking). That's anti-windup verified on hardware.

### The plant couldn't keep real time: finding where 1 ms goes
The first board run printed `compute: median 1464 us` and `overruns: 30000 /
30000`: every tick took ~1.5 ms against a 1 ms budget, so the plant simulated
30 s in ~43 s of wall time. Results stayed correct (the plant waits for each
answer; command age 1) but the rig wasn't real-time. One change at a time:

| Plant run (30 s unless noted) | compute median | p99 | behind real time (max) | overruns | cmd age > 1 |
|---|---|---|---|---|---|
| Serial, blocking write, dashboard open | 1464 µs | 2012 µs | 13.1 s | 100% | 1.6% |
| Serial, **non-blocking write**, dashboard open | 1065 µs | 1743 µs | 3.35 s | 100% | 40% |
| Serial, non-blocking, **no dashboard** | 864 µs | 2192 µs | 0.84 s | 98% | 53% |
| **SIL over UDP**, no dashboard (10 s baseline) | 937 µs | 1952 µs | 0.12 s | 92% | 0.2% |
| Serial, no dashboard, **10 substeps (100 µs)** (10 s) | **635 µs** | 1566 µs | 0.08 s (median 0.4 µs) | **12.5%** | 29% |

What each step showed:
1. **Blocking serial writes cost ~0.4 ms per tick.** On Windows, pyserial's
   `write()` waits until the whole USB transfer has *completed* (it waits on the
   overlapped operation). Fix: `write_timeout=0` for real ports, so the write hands
   the bytes to the driver and returns (`io/serial_link.py`). Over UDP this never
   showed because a UDP send is near-instant.
2. **Why command age got *worse* after a faster write:** the blocking write had
   been accidentally giving the board time to answer. Once writes returned
   instantly, a plant running late started the next tick immediately and polled
   ~0.1 ms after sending, before the 0.58 ms round trip could finish. Age 2 was a
   symptom of the overruns, not of the link: an on-time plant sleeps until the
   next deadline and the reply arrives during the sleep.
3. **The dashboard costs ~200 µs per tick** just by competing for the CPU
   (rendering in another process on the same laptop).
4. **The serial link is essentially free:** SIL over UDP needed 937 µs, serial
   864 µs (noise). The budget was being eaten by the Python plant itself; this
   laptop was already at its limit in SIL (the 37–55% overrun warnings in every
   scenario run). For comparison, the earlier measurement in section 8a was
   308 µs median for the same plant on another machine: a laptop on Windows is
   2–3x slower here.
5. **Halving the substeps** (20 × 50 µs → 10 × 100 µs RK4 per tick) brought compute
   to 635 µs and the plant back to real time most of the time. Accuracy check
   (offline, same plant and integrator, 3 s with voltage and load steps): the
   largest difference between the two was **0.00002 rad/s and 0.00005 A**. RK4 at
   dt/τ = 0.1 ms / 0.5 ms = 0.2 is still very accurate; 50 µs was caution, not
   need. **Decision: `--plant-dt` default is now 100e-6.**

Rule of thumb confirmed: a real-time loop needs headroom, roughly **≤ 50% median
budget**. At 86% the median fit but every Windows spike (p99 2.2 ms, max 51 ms)
put the plant behind, and with only 0.14 ms of slack per tick it never caught up.
Same lesson as the latency table: the tail decides.

![PIL run after the non-blocking write fix](images/pil-dashboard-nonblocking.png)

**Open question (at the time):** with the plant on time, 29% of ticks still used a
command one tick old, though a 0.58 ms round trip should have fit. Harmless (median
age 1, max 3, watchdog never tripped), but unexplained. Solved the next day: see 8m.

### Step 4 result: the scenarios on the real board
`pytest scenarios -v -s --link serial --serial-port COM4`: **7 passed** (40.9 s).
The C++ controller on the ESP32-S3 meets every requirement the Python one did:
step response, load rejection, watchdog on link cut, noise vs Kp, bumpless Ki,
anti-windup after supply sag, frozen-sensor detection with latched safe state.
**PIL milestone complete.**

| | SIL (Python controller, UDP) | PIL (C++ on ESP32-S3, USB serial) |
|---|---|---|
| Scenarios | 7 passed | **7 passed** |
| Controller numbers | float64 | float32 (no effect on any verdict) |
| Link round trip | microseconds (same laptop) | 0.58 ms median, 0.72 ms p99 (UART) |
| Command age | 1 tick (0.2% at 2) | 1 tick median; ~30% at 2 at 921600 baud, **0.22% at 2 Mbaud** (8m) |
| Overrun warnings | 37–55% (50 µs substeps) | 9–24% (100 µs substeps) |
| Link errors | n/a | 0 bad frames |

What PIL proved that SIL couldn't: the real compiler, float32 math, the real
UART driver settings and the real USB path all work, and the controller's timing
on the chip (microseconds) is negligible next to the link. What it found: two
rig-side problems (blocking writes, plant compute headroom), none in the
controller. That's typical: moving down the ladder mostly tests the rig.

---

## 8m. Why 30% of replies were a tick late (solved)

**The question:** over serial, ~30% of plant ticks used a command one tick old
(age 2), while SIL over UDP had 0.2%. The echo test said the round trip was
0.58 ms, so a reply should easily beat the next tick at 1 ms.

**Three suspects:**
- **A. The link or board is slower under steady 1 kHz traffic** than in the echo
  test (which only pinged after the previous reply came back).
- **B. Data waits until someone reads.** The echo test read the port nonstop; the
  plant reads once per tick. Some USB-serial drivers fetch data from the chip
  less eagerly when no read is pending.
- **C. The plant's own loop** (its work before sending, CPU, jitter).

**The experiment:** `scripts/measure_pil_timing.py` drives the real
`pil_controller` firmware exactly like the plant (one SENSOR per 1 ms, real
protocol) but with no physics, which removes C. Two modes:
`--poll continuous` reads nonstop and timestamps each reply on arrival (the true
round trip); `--poll tick` reads once per tick like the plant.

### Results at 921600 baud (COM4, 10 s)
| | Echo test (8l) | Controller, continuous read | Controller, read once per tick | Plant |
|---|---|---|---|---|
| Round trip median / p99 | 0.583 / 0.718 ms | **0.797 / 1.168 ms** | | |
| Slack before the next tick's read (median) | | **0.154 ms** | | |
| Replies late (age 2) | | 2.5–3.2% | **6.7%** | **~30%** |

![Reply timing, continuous read](images/pil-reply-timing-continuous.png)
![Reply timing, read once per tick](images/pil-reply-timing-tick.png)

The once-per-tick histogram is two humps: replies seen at ~1 ms (in time) or ~2 ms
(missed the tick). A reply can only be *seen* at a tick boundary, so lateness is
quantized to whole ticks.

### What was going on (all three, stacked)
1. **The echo test underestimated the round trip (A).** The echo firmware sends
   each byte back the moment it arrives, so the two directions overlap
   (pipelining). A real controller can't: it must receive the whole 25-byte SENSOR,
   check the CRC, decode, compute, and only then send its 26-byte COMMAND. Both
   wire times count in full: 0.27 + 0.28 ms plus USB overhead ≈ **0.8 ms**. That
   matches the echo test *without* overlap (UART driver defaults, 0.766 ms). Lesson:
   **measure latency with the real message pattern, not a best case.**
2. **That left ~0.15 ms of slack per 1 ms tick,** so small delays mattered.
3. **Reading once per tick doubled the late replies (B):** 3.2% → 6.7%. With no read
   pending, the driver apparently fetches from the CH343 less promptly.
4. **The plant did work before sending (C).** In my earlier check I'd said the
   sensor goes out "at the start of each tick"; it did, but only *after* reading the
   command, polling two UDP parameter sockets and updating faults. With 0.15 ms of
   slack, even ~0.1 ms of that pushed many replies late: 6.7% → ~30%.

### The fixes
1. **Send the sensor first** (`sil_plant.py`): SENSOR now goes out as the very first
   thing in each tick, before any reading or polling. Same value (the motor state at
   the tick start), sent earlier.
2. **2 Mbaud instead of 921600:** the bytes spend half as long on the wire. 2,000,000
   is exact for both ends: ESP32-S3 UART (80 MHz / 40) and CH343 (48 MHz / 24); the
   CH343 goes up to 6 Mbaud. Now the default everywhere (`DEFAULT_BAUD`, plant
   `--baud`, both scripts, `kBaud` in both firmwares).

### Results after the fixes (2 Mbaud, 10 s)
| | Before (921600) | **After (2 Mbaud + send first)** |
|---|---|---|
| Timing tool, read once per tick: late | 6.7% | **0.7%** |
| Plant: commands one tick late | ~2,900 of 10,000 (29%) | **22 of 10,000 (0.22%)** |
| Plant: max command age | 3 | **2** |
| Plant: compute median | 635 µs | **484 µs (48% of budget)** |
| Plant: overruns | 12.5% | **3.1%** |
| Bad frames | 0 | 0 |

PIL now matches SIL (0.2% at age 2). Bonus: compute fell too, because each serial
read and write moves the same bytes in half the time, so the plant spends less of
its tick in the driver. That put it under the 50%-budget rule of thumb, and
overruns dropped to 3%: faster I/O made the whole loop healthier.

Scenario suite on the board at 2 Mbaud (`pytest scenarios -v -s --link serial
--serial-port COM4`): **7 passed**, overrun warnings **6.6–14.4%** (median ~8%),
down from 9–24% at 921600. The remaining overruns are Windows scheduling spikes;
a real-time OS or a plant on its own MCU (Milestone 5) would remove them.

**Not needed (yet): a background reader.** Reading during the wait would remove the
remaining once-per-tick penalty (B), but 0.22% doesn't justify a thread in the
real-time process. Keep it in mind for HIL, where timing gets stricter.

---

## 9. Debugging lessons

- **Check the simulator before blaming the device.** Euler instability and the
  sawtooth anti-windup bug both looked like plausible physical behavior.
- **Look for fingerprints in the numbers.** Every voltage drop landing at exactly
  `Kp × error` pinned the bug to the integral being zeroed.
- **Small tests can hide bugs.** 100 rad/s never saturated, so the broken
  saturation code never ran. Test the edges.
- **Python truthiness bug:** `frozen = args.fault_time is not None` made `frozen`
  a bool, so the "capture once" check (`if frozen is None`) never fired and the
  controller was fed `True`, which Python treats as **1**. Every fault would
  have looked like a runaway. Initialize "not captured yet" as `None`.
- **Plot internal state, not just outputs.** Plotting the P and I terms
  separately makes windup and load recovery obvious.
- **New machine, wrong terminal:** a prompt like `ben@BensASUS:/mnt/c/...$` is
  WSL (Linux), even in a Windows folder. There `python` is `python3`, activation
  is `source .venv/bin/activate`, and pip refuses to install outside a venv
  ("externally-managed-environment"). This project uses the Windows Command
  Prompt (`C:\...>`): in VS Code/Cursor, the ⌄ next to the terminal + → Command Prompt.
- **`git push`: "Password authentication is not supported":** GitHub stopped
  accepting account passwords for Git. Sign in once per machine with the GitHub
  CLI (`gh auth login`, then `gh auth setup-git`) or the browser popup from Git
  Credential Manager; clear a stale saved login with
  `cmdkey /delete:git:https://github.com`.
- **One typo, many symptoms:** `crtl.output_min` crashed the controller on its
  first packet; every scenario then ran without a controller. When many unrelated
  checks fail at once, look for one common cause first (here: run the controller
  alone and read its traceback).
- **Commit the files, not the zip:** committing `docs/user-guide-update.zip` put
  the archive in the repo instead of the guide. Extract into the repo folder first,
  then `git add`.
- **Off-by-one at the boundary (COBS decode):** the length check was
  `i + code > len(data) + 1`; it let a block exactly one byte short through
  (`05 11 22 33` decoded instead of being rejected). The test used a block *two*
  bytes short, so it passed. Test the edges (one short, exact, one over). In C++
  the same bug reads past the end of the buffer.
- **`in_waiting` isn't always a byte count:** on pyserial's `socket://` port it's
  0 or 1 ("something is there"). Reading `in_waiting` bytes per tick took one byte
  per tick: 115 of 3000 commands arrived and the watchdog held 0 V the whole run,
  with zero CRC errors (nothing was corrupt, just read too slowly). Fix: with
  `timeout=0`, `read(4096)` returns whatever has arrived. Symptom to remember:
  command age climbing steadily = the reader is falling behind.
- **CI red from an unused import:** after removing the last `xfail` mark,
  `import pytest` in `scenarios/test_scenarios.py` was unused; `ruff check .`
  in CI failed even though every test passed. Run `ruff check . --fix` and
  `ruff format .` before committing.
- **A best-case benchmark can mislead.** The echo test said 0.58 ms; the real
  controller round trip was 0.8 ms because a controller can't start replying until
  the whole message has arrived. Benchmark with the real traffic pattern.
- **Separate the suspects with a stripped-down harness.** A tool that does
  exactly what the plant does on the link, minus the physics, split the problem
  into link (A), read pattern (B) and plant (C) with two runs.
- **"I checked" needs a precise claim.** I'd said the plant sends "at the start of
  the tick"; it did, after three other things. With 0.15 ms of slack, the order of
  a few cheap calls mattered.
- **Port vanished ("FileNotFoundError ... COM4"):** the cable was in the native
  USB port (COM5). `pil_controller` only talks on the UART port; on COM5 nothing
  answers. `--list` shows which port is connected.
- **Measure one change at a time.** The plant's overruns had three causes stacked
  (blocking writes, the dashboard, plant compute). Changing one thing per run,
  plus a SIL baseline to subtract the link out, found each one's cost
  (0.4 ms, 0.2 ms, and the rest).
- **A fix can make a symptom look worse:** non-blocking writes cut compute by
  0.4 ms but command age 2 went from 1.6% to 40%, because the old blocking write
  had been hiding the plant's lack of slack. Look at why a metric moved before
  calling a fix a regression.
- **Run commands from the right folder:** `pio ...` inside the firmware project,
  `python scripts\...` from the repo root (`can't open file ...firmware\serial_echo\scripts\...`).
- **Which COM port is which?** Two ports appeared for one board. The USB IDs say
  which is which: `303A` (Espressif) is the S3's native USB, `1A86` (WCH CH343) is
  the UART bridge. Use `measure_serial_latency.py --list`; it prints them.
- **PlatformIO can't see a newly added project:** in a multi-folder workspace,
  PROJECT TASKS doesn't always refresh. Click its refresh icon or run
  *Developer: Reload Window*, or skip the GUI:
  `pio run -e <env> -t upload --upload-port COM4` from the project folder.
- **PlatformIO terminal opened in WSL** (`ben@BensASUS:/mnt/c/...$`, and the venv
  activation failed with `c:Usersbmg32...: command not found`): VS Code's default
  terminal profile was WSL. Fix once: *Terminal: Select Default Profile* →
  Command Prompt.
- **New PATH entry "not recognized":** a terminal (and VS Code) keeps the PATH it
  started with. After adding MSYS2's `ucrt64\bin`, quit VS Code completely.
- **`OSError: [WinError 10048] Only one usage of each socket address`:** the
  port is already taken, usually by an old copy of the controller still
  waiting. Stop it with Ctrl+C, or find it with `netstat -ano | findstr :5006`
  and `taskkill /PID <pid> /F`. Run plant/controller pairs strictly one after
  another, waiting for the controller to print "exiting".

---

## 10. Interview questions

**What is HIL testing and why use it?**
Real controller hardware connected to a real-time simulation of its plant.
Tests real firmware without the real system, enables safe fault injection, and
makes tests repeatable and automatable.

**MIL vs SIL vs PIL vs HIL?**
Progressively replacing simulation with reality: model controller → real code
on a PC → real code on the real MCU over a digital link → real board with real
electrical signals.

**Why must a HIL simulator be real-time and fixed-step?**
The real controller runs on the wall clock, so the plant must too. Fixed steps
give predictable timing. Variable-step solvers can't guarantee a deadline.

**How do you choose the simulation step size?**
From the fastest dynamics: about a tenth of the fastest time constant for
accuracy, and well under the stability limit of the integrator. Then check the
computer can compute a step within that time, in the worst case.

**Euler vs RK4?**
Euler: one slope per step, cheap, unstable when `dt` approaches the fastest
time constant. RK4: four slopes per step, much more accurate and stable to
larger steps. Stability and accuracy are different things.

**What is a stiff system?**
Dynamics at very different speeds (motor: 0.5 ms electrical, 0.1 s mechanical).
The fast mode limits the step even if you care about the slow one.

**Why PI for speed control instead of PID?**
Speed from voltage is roughly first order and doesn't oscillate on its own, so
D adds little, while amplifying measurement noise and kicking on setpoint
steps. Position loops, with momentum, benefit from D.

**What does the integral term do? Why is there steady-state error without it?**
It supplies the steady output needed at zero error. With P only, nonzero output
requires nonzero error, so the system settles short.

**What is integrator windup and how do you prevent it?**
While the actuator is saturated, the integral keeps accumulating demand that
can't be delivered, causing overshoot when the system comes out of saturation.
Prevent with conditional integration (freeze while saturated unless the error
would unwind it) or integral clamping. Never reset it to zero.

**How would you test a controller's response to a sensor failure?**
Inject the fault in the signal path between plant and controller (frozen,
stuck at zero, noisy, dropped messages), at different operating points, and
check the firmware detects it and reaches a safe state. Timing of the fault
matters: a freeze at steady state can cause a slow silent runaway.

**Absolute vs relative deadlines?**
Relative deadlines accumulate timing error and drift; absolute deadlines
(start + k × period) self-correct. Real-time loops use absolute.

**What happens if a controller loses communication with its actuator, and how
do you handle it?**
Without protection, the actuator holds the last command forever, which can mean
full power indefinitely. A watchdog on the actuator side detects stale commands
(via sequence/alive counters and a timeout) and moves to a defined safe state:
coast, dynamic brake, or controlled stop with a mechanical brake, depending on
whether loads can move the system. HIL verifies the trip time and the resulting state.

**Why UDP instead of TCP for a real-time link?**
TCP retransmits lost packets, so one loss can stall newer data behind it. In a
control loop, late data is worse than lost data; UDP delivers the newest data
or nothing, and sequence numbers let the receiver detect staleness or loss.

**Why does raising Kp sometimes not make a step response faster?**
For large steps the output saturates at the actuator limit, and while it's
pinned the gain is irrelevant; the limit sets the speed. Raising Kp only
changes when it leaves saturation and how it finishes. Raising Kp without
raising Ki can even make settling slower (a slow integral-limited tail),
though it improves disturbance rejection.

**What do you log in a test run, and why?**
Every signal per tick, plus the context: all settings, the code version (git
commit, dirty or not), and summary results, so any run can be reproduced and
compared later. Logging happens in memory during the real-time loop; files
are written after, since disk I/O can block.

**How do you build a monitoring UI for a real-time system without disturbing it?**
Run it as a separate process fed by a one-way, fire-and-forget telemetry stream
(e.g. UDP), so the real-time side never blocks on it. Inside the UI, receive on
a background thread into ring buffers and redraw at display rate from a locked
snapshot. Decimate for display; keep full-rate data in the logs.

**What is bumpless transfer?**
Changing gains, or switching between manual and automatic control or between
controllers, without a jump in the output. With `I = Ki × ∫e dt`, changing Ki
rescales the stored integral and kicks the output (doubling Ki at steady state
doubled my voltage command in one tick). Fix by integrating `Ki·e·dt` (storing
the I term itself) or rescaling the integral by old/new Ki on a change.

**How should a UI send parameter changes to a running system?**
As the complete desired state, resent periodically, applied by the real-time side
only when it polls (never blocking). That's idempotent and self-healing over a
lossy link. Then confirm by reading back what the system reports it is actually
using, not by assuming the send worked.

**Where should fault injection live in a HIL rig, and why?**
In the signal path between the device under test and the simulated plant (the
simulator's I/O layer), not inside the plant model or the controller. The plant
stays honest physics, the DUT can't tell, and you can log the true value next to
what the DUT was told, which is exactly what reveals faults it can't see.

**Your speed sensor reads 10% high. What does a PI loop do?**
It regulates the wrong number perfectly: true speed settles 10% low while the
controller sees zero error. Feedback rejects disturbances but follows sensor
errors. Detecting it needs an independent measurement or a plausibility check.

**Why can raising Kp make an actuator noisier?**
The P term passes measurement noise straight to the output, scaled by Kp
(I measured 0.52 V of voltage jitter from 10 rad/s of sensor noise at Kp 0.05).
Stiffer loop vs quieter actuator is a core tuning trade-off.

**Your anti-windup works in testing, but the motor overshoots after a brownout. Why?**
The controller clamps against its own nominal limit (12 V) while the supply
sagged lower, so it never saw saturation and the integral wound up. Use the
measured supply as the limit or back-calculate from the applied voltage.

**How do you plot a long, high-rate signal without hiding spikes or burning CPU?**
Decimate for display with a min/max envelope: split the visible range into about
as many buckets as there are pixels and keep each bucket's min and max. Every-Nth
sampling aliases (a spike can vanish). Compute statistics from the full-rate data.

**How are HIL tests automated?**
A test sequencer drives the rig through its normal control interfaces with a
timeline (setpoints, loads, faults), records everything at full rate, and checks
the recording against numeric requirements (settling time, overshoot, trip time).
Tests run on every firmware change; results and logs are archived.

**How do you track a requirement you know the system fails today?**
Write the test anyway and mark it as an expected failure with the reason
(pytest `xfail(strict=True)`). The suite stays green, the gap stays visible, and
when a fix lands the unexpected pass is flagged so the mark gets removed and the
requirement is guarded from then on.

**What is the difference between storing ∫e·dt and storing the I term, and why does it matter?**
Identical while Ki is constant. But `Ki × ∫e·dt` rescales the stored history
whenever Ki changes, kicking the output; accumulating `Ki·e·dt` (the I term in
output units) makes gain changes bumpless. It also puts the anti-windup state in
the same units as the output limits.

**How do you make sure a passing HIL test means something?**
Verify the rig was healthy before judging: the device under test was running and
responding, data was recorded, preconditions held (e.g. the motor actually reached
the setpoint before the disturbance). A dead or disconnected DUT can "pass" checks
like "no overshoot" or "went to a safe state".

**How do you detect a sensor that's lying (e.g. a frozen speed reading)?**
A stuck value looks valid on its own, so compare it with independent
information. Analytical redundancy: use a model to predict one signal from
others, e.g. a DC motor's `V − R·i − Ke·ω` should be ≈ 0. Trip only when the
residual stays large for a sustained time (transients cross briefly), latch to
a safe state, and report the fault. Alternatives: a second sensor (hardware
redundancy), range/rate checks, or comparing with an observer's estimate.

**Why does a serial protocol need framing, and how does COBS work?**
A UART is a byte stream with no message boundaries, and bytes get lost or
corrupted. Framing marks boundaries and lets a receiver resync. COBS replaces
each zero with the distance to the next zero, so the encoded data has no zeros
and `0x00` can delimit frames; any receiver resyncs at the next `0x00`. Overhead
is 1 byte per 254. Pair it with a CRC so corrupted frames are dropped.

**What is a CRC, and why not a simple checksum?**
The remainder of dividing the message (as a binary polynomial) by a standard
generator, computed with shifts and XOR. Unlike a byte sum it depends on bit
position, so it catches swapped bytes, all single-bit errors and bursts up to its
width. Ethernet uses CRC-32, CAN has a CRC-15 in every frame (done in hardware).

**How do you unit-test firmware without hardware?**
Keep the logic (protocol, filters, control law) in plain C/C++ with no hardware
calls, behind a thin layer that touches the peripherals. Then compile the logic
for the PC and test it there (Unity, GoogleTest), in CI. Here 22 tests run on
every push, and the same code even ran the whole scenario suite against the
simulated plant before the board existed.

**What is a fake/emulated DUT and why build one?**
A software stand-in that speaks the device's exact protocol. It lets the test
infrastructure (framing, link handling, scenarios) be developed and debugged
before hardware exists, isolates rig bugs from firmware bugs, and can inject link
faults (corrupted bytes) on demand.

**How do you measure link latency in a PIL/HIL rig, and what do you report?**
Ping-pong a message the size of the real traffic through firmware that echoes
it, timing each round trip with a high-resolution clock, thousands of times.
Report the distribution, not an average: median for the typical case, p99 and
max for the tail, plus lost/corrupt counts, and compare with the control period
(here 0.58 ms median, 0.72 ms p99 against a 1 ms tick). Also compute the
theoretical wire time as a sanity check.

**Your measured round trip is shorter than the time the bytes need on the wire. How?**
Pipelining: with a receive threshold of one byte, the device starts sending its
reply while the rest of the message is still arriving, so the two directions
overlap. Measured 0.535 ms against 0.543 ms of serialization.

**What does a UART's receive FIFO threshold and RX timeout trade off?**
Interrupts per byte versus latency. The ESP32 default (interrupt at 120 bytes or
after an idle timeout) keeps CPU load low for bulk data but makes a short
message wait for the timeout. For small control messages set the threshold to 1
byte: here that cut the median round trip by 0.18 ms and p99 from 0.98 to
0.72 ms.

**Why look at p99 instead of the average for a control loop?**
A loop fails on its worst cycles, not its typical one. Both UART configurations
had a median well under the 1 ms tick; only p99 showed one of them at the edge
(0.98 ms), i.e. about 1% of commands a tick late.

**How do you debug firmware when the serial port is also the data link?**
Not with prints: text on the link corrupts the protocol (I hit this with a
`printf`). Report state in-band (a status byte or a diagnostics message type),
use an LED, a second UART or a debug probe, and test the logic on the PC where
printing is harmless.

**USB-to-UART bridge vs native USB on a microcontroller?**
A bridge chip (CH343, CP2102) turns USB into a UART at a fixed baud rate: simple,
needs a driver, and adds the bridge plus the baud-rate wire time. Native USB
(USB CDC) skips both and moves data at USB speed, but timing then depends on the
host's USB polling and the MCU's USB stack. Measure both; numbers in 8l.

**Your HIL plant misses its 1 ms deadline. How do you find out why?**
Change one thing per run and compare the same metrics (median and p99 compute,
overruns). Measure a baseline without the suspect component (here SIL over UDP
vs serial showed the link was free), remove load (the dashboard cost ~0.2 ms),
check blocking I/O (a Windows serial write waited for USB completion, ~0.4 ms),
then reduce the work itself (half the integration substeps, checked for
accuracy, 635 µs). Aim for about 50% median budget so spikes are absorbed.

**Why did making the serial write non-blocking make command age worse?**
The blocking write had been padding each tick, giving the reply time to arrive.
With the plant running late there was no sleep before the next tick, so it
polled before the 0.58 ms round trip finished. The real problem was missing
slack in the tick; once the plant kept real time, the slack came back.

**How do you choose an integration step for a real-time plant?**
Small enough for stability and accuracy relative to the fastest time constant,
large enough to fit the compute budget with margin. RK4 at 100 µs against a
0.5 ms electrical time constant matched 50 µs to 0.00002 rad/s and fit the tick
on a laptop; 50 µs didn't. Check by comparing runs, not by assuming smaller is better.

**Your controller saturates and can't reach the setpoint. Is that a controller bug?**
Usually physics: at full supply voltage a DC motor tops out at
ω = (V − R·i)/Ke (here ≈ 990 rad/s at 12 V with a 2 A load). No gain can exceed
the actuator limit. The controller's job then is not to wind up, so it recovers
cleanly when the setpoint comes back in range.

**What did moving from SIL to PIL actually find?**
No controller bugs; the C++ port passed all 7 scenarios. It found rig problems:
blocking USB writes and a plant with no compute headroom. Each step down the
X-in-the-loop ladder tests the test setup as much as the device.

**Your echo test says 0.58 ms but the real controller loop sees 0.8 ms. Why?**
The echo starts sending each byte back as it arrives, so both directions overlap.
A controller must receive the whole frame, validate it, compute, then reply, so
both wire times add up. Benchmark latency with the real request/response pattern.

**A 1 kHz loop over serial has ~30% of replies a tick late. How do you fix it?**
Find the slack first: round trip 0.8 ms in a 1 ms tick leaves 0.15 ms. Then win it
back: send the request as the first thing in the tick (don't do other work before
it) and cut wire time with a higher baud rate (921600 → 2 Mbaud). Result: 29% →
0.22% late, and loop compute down from 635 to 484 µs. Alternatives: a background
reader, a binary protocol with fewer bytes, or designing for a fixed 2-tick
latency (constant delay is easier to control than a jittery one).

**Is a constant extra tick of delay worse than occasional late ticks?**
Often not: a known, fixed delay can be modeled and tuned for; random lateness
can't. Many real systems deliberately apply commands one cycle later so the
latency is deterministic. Here fixing the slack gave the best of both.

**In a HIL rig, where should the plant model run, and why?**
On a real-time target, not a desktop OS: a dedicated MCU, a real-time processor or
an FPGA, with the PC only as host (monitoring, parameters, logging). My Windows
laptop needed two fixes to fit a 1 ms budget and still overran ~8% of ticks, and
it can't generate a 50 kHz encoder signal or capture a 20 kHz PWM at all. Pick the
target by the fastest dynamics you must reproduce: an averaged DC motor model at
10 kHz fits an MCU; switching-accurate inverter models need an FPGA.

**What goes in an interface control document (ICD) for a HIL rig?**
Every signal between rig and DUT: direction, electrical form (digital, analog,
PWM, bus), voltage levels, scaling to engineering units, ranges, rates and
resolution, pin assignments, and grounding. Plus the reasoning (e.g. a 1.65 V
zero-current offset keeps both directions inside the ADC's linear range). It's
the contract both sides are built and tested against.

**Why does encoder resolution matter for a speed loop?**
Counting pulses per control tick quantizes speed: at 1024 counts/rev and 1 kHz,
one count per tick is 6.1 rad/s. Options: more counts per revolution, a longer
counting window (more delay), timing the period between edges (better at low
speed), or a filter/observer. It's a resolution-vs-latency tradeoff.

**What causes jitter, and what's an overrun?**
Jitter: OS scheduling, interrupts, other processes, CPU frequency changes.
Overrun: a step not completed before the next is due; in HIL, the test is invalid.

**How do you make a real-time loop more deterministic?**
Absolute deadlines, busy-wait/hybrid waiting, no allocation or blocking I/O in
the loop, real-time OS, CPU core isolation, faster language, or FPGA for very
fast loops. Measure worst case, not average.

---

*Keep adding to this as the project goes. Each new milestone gets its own
section, with the concepts, the experiments, the numbers, and what surprised me.*
