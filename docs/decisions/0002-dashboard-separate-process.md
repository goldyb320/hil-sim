# 0002: Operator dashboard as a separate process, using Dear PyGui

Status: accepted

## Context
Milestone 3 needs live plots and, later, controls for the running SIL rig. The
plant runs a 1 kHz real-time loop that must never miss deadlines. A GUI does slow,
unpredictable work (drawing, event handling, window resizes).

## Decision
- The dashboard is its own process. The plant streams one-way TELEMETRY packets
  over UDP with a non-blocking send; it never waits for, or depends on, the UI.
- Inside the dashboard, a receiver thread fills ring buffers; the GUI loop draws
  from locked snapshots at display rate (~60 Hz).
- GUI library: Dear PyGui. Small pip install, built for fast-updating plots, little
  code. Alternatives considered: PySide6 + pyqtgraph (the industry-standard Qt route,
  more code and a heavier install), a browser UI (FastAPI + websockets, more moving
  parts), matplotlib animation (too slow at this update rate).

## Consequences
- The UI can crash, freeze or be closed with no effect on the real-time loop.
- Telemetry can be lost (UDP); the dashboard counts sequence gaps to show it.
  Full-rate data of record stays in the run logs.
- Controls (step 2) will need a second channel from the UI to the rig, kept just as
  non-blocking on the real-time side.
