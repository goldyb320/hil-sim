# Plant MCU firmware (ESP32-S3)

The simulated motor for the HIL rig (Milestone 5). The motor model runs on its own
ESP32-S3 on a hardware timer, generates the electrical signals the controller reads,
and measures the controller's PWM. The PC only watches and adjusts. Design and
interface spec: `docs/milestone-5-hil-design.md`.

```
lib/plant/motor.*     DC motor model (port of src/hil_sim/plant/dc_motor.py)
lib/plant/rk4.h       fixed-step RK4 (port of src/hil_sim/sim/integrators.py)
src/main.cpp          step 5.2a: runs the model on the board and times each step
test/test_plant/      model tests on the PC, checked against the Python plant
```

## Step 5.2a: the motor model in C++

Tests on the PC (needs MSYS2 gcc on PATH, Command Prompt terminal):
```bat
cd firmware\plant_mcu
pio test -e native
```
They compare against numbers generated from the Python plant: derivatives at three
states, one RK4 step, and a 2 s run (12 V, a 0.02 N·m load step, 6 V, −6 V) at the
plant's 100 µs step, to 0.1% (float32 here, float64 in Python).

Benchmark on the board (plug in the board's UART port; this board will be the plant,
not the controller):
```bat
pio run -e esp32-s3-devkitc-1 -t upload --upload-port COMx
pio device monitor -b 2000000 -p COMx
```
It prints the mean and worst time per RK4 step, the share of a 10 kHz (100 µs)
budget, and the state after 2 s next to the Python plant's.

## Rules for this code
Same as the controller firmware: `float` not `double` (write `0.5f`), no heap after
`setup()`, model code free of I/O so it tests on the PC.
