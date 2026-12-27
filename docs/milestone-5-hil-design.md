# Milestone 5: HIL design (interface spec and plan)

Status: draft, agreed 2026-12-23. Changes as each step lands get recorded here.

## 1. Goal

Make the controller run exactly as it would in a product: reading **electrical
signals** on its pins (encoder pulses, analog voltages) and driving a **PWM**
output, with a simulated motor on the other side of the wires that it can't tell
from a real one. Same 7 scenarios at the end, so MIL → SIL → PIL → HIL compare
directly.

## 2. Architecture decision: the plant runs on its own MCU

See `decisions/0003-plant-on-mcu.md`. Short version: Milestone 4 showed the Python
plant on a Windows laptop needs two fixes to reach 48% of a 1 ms budget, and
Windows spikes still cause ~8% overruns. A plant on a dedicated ESP32-S3 with a
hardware timer is deterministic, and the PC leaves the real-time loop.

```mermaid
flowchart LR
    PC["PC (host, not real-time)<br/>dashboard · scenarios · logs"]
    PLANT["Plant MCU (ESP32-S3 #2)<br/>motor model + RK4, 10 kHz timer<br/>MCP4728 DAC · encoder out · PWM capture"]
    DUT["DUT (ESP32-S3 #1)<br/>controller, 1 ms timer<br/>PCNT · ADC · PWM out"]
    PLANT -- "encoder A/B (speed)" --> DUT
    PLANT -- "analog: current, bus voltage" --> DUT
    DUT -- "PWM 20 kHz + direction" --> PLANT
    PLANT <-. "UART: setpoint, gains, status" .-> DUT
    PC <-- "USB 2 Mbaud: telemetry, params" --> PLANT
    PC -. "USB: flash + power" .- DUT
```

```
   PC (Windows, not real-time): dashboard, scenarios, logging, parameters
        |  USB serial (2 Mbaud, framed): telemetry out, parameters in
        v                                    NOT in the control loop
+------------------------+    electrical signals    +------------------------+
| PLANT MCU (ESP32-S3 #2)| -- encoder A/B -------->  | DUT (ESP32-S3 #1)      |
| motor model (C++)      | -- current (analog) --->  | controller (C++)       |
| hardware-timed loop    | -- bus volt (analog) -->  | 1 ms timer, reads pins |
| MCP4728 DAC (I2C)      | <-- PWM + direction ----  | PCNT, ADC, LEDC PWM    |
+------------------------+                           +------------------------+
             \_____ UART between boards: params (and, in step 2, the messages) _____/
```

- **PC:** watches (telemetry) and adjusts (load, faults, setpoint, gains). A bridge
  script turns the plant MCU's serial telemetry into the existing dashboard UDP
  telemetry, so the dashboard and scenario checks keep working.
- **Plant MCU:** motor model at 10 kHz on a hardware timer, signal generation
  (DAC, encoder), PWM capture, fault injection in the signal path, telemetry.
- **DUT:** controller on its own 1 ms timer (not triggered by messages any more);
  speed from its pulse counter, current and bus voltage from its ADC, PWM +
  direction out. Setpoint/gains reach it from the PC via the plant MCU.

## 3. Interface control document (ICD), draft

All signals are 3.3 V logic or 0–3.3 V analog. **Nothing above 3.3 V may touch
either board.** Both boards share ground (a ground wire, not just the USB
grounds).

### 3.1 Signals

| # | Signal | From → to | Form | Scaling / timing | Range |
|---|---|---|---|---|---|
| S1 | Motor speed | plant → DUT | Quadrature encoder A/B, 3.3 V | 1024 counts/rev (256 lines × 4 edges); A leads B = forward | up to ~200 k edges/s (1200 rad/s) |
| S2 | Motor current | plant → DUT | Analog voltage (DAC ch A) | V = 1.65 V + 0.1 V/A × i_a | −16.5 … +16.5 A |
| S3 | Bus voltage | plant → DUT | Analog voltage (DAC ch B) | V = 0.1 V/V × v_bus | 0 … 30 V |
| S4 | Drive duty | DUT → plant | PWM, 3.3 V | 20 kHz; applied V = duty × v_bus | duty 0 … 1 |
| S5 | Drive direction | DUT → plant | Digital, 3.3 V | high = forward (+V), low = reverse (−V) | |
| S6 | Ground | both | wire | | |
| L1 | Board link | plant ↔ DUT | UART1, 3.3 V, 2 Mbaud, framed (COBS + CRC) | params (setpoint, gains), DUT status; in step 2 also SENSOR/COMMAND | |
| H1 | Host link | plant ↔ PC | USB (plant's UART port), 2 Mbaud, framed | telemetry out, plant params/faults in | |
| H2 | DUT host link | DUT ↔ PC | USB (DUT's UART port) | flashing and power only | |

Why these numbers:
- **S1, 1024 counts/rev:** at a 1 ms control tick one count is 2π/1024 rad per ms =
  **6.1 rad/s** of speed resolution (1.2% at 500 rad/s). Coarse on purpose: speed
  from encoder counts is a real design problem (counting per tick vs timing
  between edges, filtering), and it's the DUT side's job. 4096 counts/rev would
  give 1.5 rad/s but ~800 k edges/s, too fast to generate reliably here.
- **S2:** 1.65 V at zero keeps both directions inside the ADC's good range
  (the ESP32-S3 ADC is nonlinear below ~0.1 V and above ~3.1 V at 12 dB
  attenuation). Stall current at 12 V is 12 A, inside ±16.5 A. One DAC step
  (0.8 mV) is 8 mA; the DUT's ADC noise (several mV) will dominate.
- **S3:** 12 V nominal → 1.2 V, room up to 30 V for supply experiments.
- **S4, 20 kHz:** above audible like real drives; 12-bit duty resolution from the
  80 MHz clock. The plant uses the **average** (duty × v_bus), not the switching
  waveform: at a 100 µs plant step there are two PWM periods per step.
- **S5:** sign-magnitude drive, like the inputs of a common H-bridge driver.

### 3.2 Pins (ESP32-S3-DevKitC-1, N16R8)

Avoided on both boards: GPIO0, 3, 45, 46 (boot strapping), 19/20 (native USB),
43/44 (UART0 = the CH343 link to the PC), 35–37 (octal PSRAM on R8 parts), 26–32
(flash), 48/38 (RGB LED). Analog inputs use ADC1 (GPIO1–10).

Same GPIO numbers on both boards, so wires go straight across (except UART TX/RX,
which cross).

| Function | Plant MCU pin | DUT pin | Peripheral (plant / DUT) |
|---|---|---|---|
| S1 encoder A | GPIO4 (out) | GPIO4 (in) | MCPWM or LEDC generator / PCNT |
| S1 encoder B | GPIO5 (out) | GPIO5 (in) | MCPWM or LEDC generator / PCNT |
| S2 current | MCP4728 VOUTA | GPIO1 (ADC1_CH0) | DAC / ADC |
| S3 bus voltage | MCP4728 VOUTB | GPIO2 (ADC1_CH1) | DAC / ADC |
| S4 PWM | GPIO6 (in) | GPIO6 (out) | MCPWM capture / LEDC |
| S5 direction | GPIO7 (in) | GPIO7 (out) | GPIO |
| L1 UART TX | GPIO17 | GPIO17 | UART1 (plant TX → DUT RX 18) |
| L1 UART RX | GPIO18 | GPIO18 | UART1 (DUT TX 17 → plant RX 18) |
| DAC I2C SDA | GPIO8 | | I2C0 to MCP4728 |
| DAC I2C SCL | GPIO9 | | I2C0 to MCP4728 |
| DAC power | 3V3, GND | | MCP4728 VDD = 3.3 V (also its reference) |
| Spare DAC | VOUTC, VOUTD | | fault injection / analog tach experiment later |

Good practice on every signal wire: a **330 Ω series resistor** (limits current
if a pin is misconfigured as an output on both ends), and on the two ADC inputs a
small RC (e.g. 1 kΩ + 100 nF, ~1.6 kHz) as an anti-aliasing filter.

### 3.3 Timing

| Loop | Where | Rate | Notes |
|---|---|---|---|
| Plant model (RK4, float) | plant MCU, core 1, hardware timer | 10 kHz (100 µs) | same step as the PC plant now; a few µs of compute |
| PWM capture → applied voltage | plant MCU | every plant step | latest full PWM period |
| Encoder frequency update | plant MCU | every plant step | hardware generates the pulses |
| DAC update (S2, S3) | plant MCU, core 0 | 2 kHz | MCP4728 over I2C takes ~110 µs per update at 400 kHz; if too slow, an SPI DAC (MCP4922) is the fallback |
| Controller | DUT, hardware timer | 1 kHz | sample ADC + PCNT, compute, update PWM duty |
| Telemetry to PC | plant MCU | 1 kHz | ~40 B/frame = 40 kB/s, inside 200 kB/s at 2 Mbaud |

## 4. Build order

Each step changes one thing and keeps a working, testable rig.

| Step | What changes | Done when |
|---|---|---|
| 5.1 | **Design** (this doc), parts, solder headers | ICD agreed, parts ordered, both boards have headers |
| 5.2a | **Plant in C++** (model + RK4 port), PC unit tests vs the Python plant | Same steady state and step response as Python, within float32 |
| 5.2b | **Plant MCU firmware:** timer loop, host link, telemetry bridge to the dashboard | Plant runs open loop on the MCU, visible on the dashboard |
| 5.2c | **Boards talk over UART** (L1) with the existing SENSOR/COMMAND protocol; PC out of the loop | 7 scenarios pass with no Windows in the loop |
| 5.3 | Bus voltage → analog (S3) | DUT reads v_bus from its ADC; supply-sag scenario passes |
| 5.4 | Current → analog (S2), ADC calibration | Plausibility scenario passes on measured analog current |
| 5.5 | Drive → PWM + direction (S4, S5) | Plant applies duty × v_bus; step scenario passes |
| 5.6 | Speed → encoder (S1), speed estimate from counts | No control data left on the UART: **HIL** |
| 5.7 | Scenarios at HIL; MIL/SIL/PIL/HIL comparison | 7 passed; comparison table in the notes |
| 5.8 | Electrical fault injection | open wire, short, noise on a real signal, each with a scenario |

## 5. Parts

| Item | Qty | For | Status |
|---|---|---|---|
| ESP32-S3-DevKitC-1 | 2 | DUT + plant MCU | have |
| Soldering iron (temperature-controlled), 0.6–0.8 mm solder, flux, tip cleaner | 1 set | headers on both boards and the DAC | **needed before 5.2c** |
| MCP4728 4-channel 12-bit DAC breakout (I2C) | 2 (one spare) | S2, S3 (+2 spare channels) | **to order** |
| Breadboards, 830 points | 2 | one per board: a DevKitC-1 leaves only one free row each side on a single board | 1 ordered, **order 1 more** |
| 330 Ω resistors, 1 kΩ resistors, 100 nF capacitors | a few each | series protection, ADC anti-aliasing | **to order** (or an assortment kit) |
| Jumper wires | kit | | ordered |
| Logic analyzer (24 MHz, 8 ch) | 1 | checking encoder/PWM timing, UART | ordered |
| Multimeter | 1 | checking analog levels and ground | from your bench |

## 6. Risks and open questions

- **Soldering is the first blocker:** everything from 5.2c on needs header pins.
  5.2a and 5.2b need only USB.
- **Encoder generation at up to 50 kHz line rate:** hardware (MCPWM or two LEDC
  channels a quarter period apart) changing frequency every 100 µs; glitches at
  frequency changes and direction reversal need checking with the logic analyzer.
  Decide the method in 5.6.
- **DAC update rate over I2C** (~110 µs per update): fine at 2 kHz on core 0;
  SPI DAC if not.
- **ESP32 ADC accuracy** (nonlinear, a few mV noise): calibration is part of 5.4,
  and the plausibility threshold (0.5 V on R·i) has room for ~50 mA of error.
- **Setpoint/gains path:** PC → plant MCU → UART → DUT; the DUT must apply them
  without disturbing its 1 ms loop.
