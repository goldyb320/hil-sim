# 0003: For HIL, the plant model runs on its own ESP32-S3

Status: accepted (2026-12-23)

## Context
Milestone 5 replaces the digital messages between plant and controller with
electrical signals (encoder pulses, analog voltages, PWM). Something has to
generate those signals in real time from the motor model. Milestone 4 measured
what the Windows laptop can do: the Python plant needed two fixes (100 µs
substeps, 2 Mbaud serial) to reach 48% of a 1 ms budget, and Windows scheduling
spikes still caused ~8% overruns in the scenario suite. Generating a ~50 kHz
encoder signal and capturing a 20 kHz PWM from a PC is not possible anyway.

## Options
1. **Plant on the PC, a second MCU only converts numbers to signals.** Least new
   code, but Windows stays in the loop and every signal goes through USB latency.
2. **Plant on a dedicated MCU** (second ESP32-S3) with a hardware timer; PC only
   watches and adjusts. Deterministic; how commercial motor HIL works (there on an
   FPGA or real-time processor).
3. **FPGA.** Microsecond-level, switching-accurate models; far more effort and cost.

## Decision
Option 2, on a second ESP32-S3. Analog outputs from an external
MCP4728 DAC (the S3 has no DAC). Speed as a quadrature encoder, 1024 counts/rev.
First an intermediate step where the two boards talk over a UART with the existing
messages, so the PC leaves the loop before any analog work.

## Consequences
- The motor model and RK4 get a C++ port, unit-tested on the PC against the
  Python plant, like the controller port in Milestone 4.
- Telemetry and logging come from the plant MCU over USB; a PC bridge feeds the
  existing dashboard and scenario checks.
- The plant step is limited by the ESP32-S3 (float RK4 at 10 kHz is a few µs; the
  model must stay simple enough to fit). PWM is modeled as its average, not its
  switching waveform.
- Interface details live in `docs/milestone-5-hil-design.md` (the ICD).
