# PIL controller firmware (ESP32-S3)

The ESP32 side of the hil-sim rig: it runs the speed controller and talks to the
plant (`scripts/sil_plant.py --link serial`) over USB serial, using the framed
protocol defined in `src/hil_sim/io/serial_link.py`.

```
src/main.cpp          serial loop, message handling, LED, session reset   (Claude; one TODO for Ben)
lib/hil/framing.*     CRC-16 + COBS + frame reader                         (Ben: the 3 algorithms)
lib/hil/controller.*  PI controller + sensor plausibility check            (Ben)
lib/hil/protocol.*    byte layouts of SENSOR / COMMAND / PARAMS            (Claude)
test/                 unit tests for lib/hil, run on the PC                (Claude)
```

`lib/hil` is plain C++ with no Arduino code, so it compiles and tests on the PC too.

## Open it
VS Code: **File → Add Folder to Workspace… → `hil-sim\firmware\pil_controller`**.
PlatformIO finds `platformio.ini` and lists the project in its sidebar.

## Build (no board needed)
PlatformIO sidebar → **esp32-s3-devkitc-1 → General → Build**. Fix warnings too
(`-Wall -Wextra` is on): unused-variable and sign-compare warnings are often real bugs.

## Unit tests on the PC (optional)
Needs a C++ compiler on PATH (on Windows: MSYS2's `mingw-w64-ucrt-x86_64-gcc`, then
add `C:\msys64\ucrt64\bin` to PATH). Then sidebar → **native → Advanced → Test**,
or `pio test -e native`. Same cases and numbers as the Python tests, plus checks that
nothing is written past a buffer's end, and one frame compared byte-for-byte with
the Python output.

## When the board arrives
1. Plug in the port labelled **UART** (the other, **USB**, is native USB; see below).
2. Sidebar → **esp32-s3-devkitc-1 → Upload**.
3. Find the COM port (Device Manager → Ports), then run the rig:
   ```
   python scripts\sil_plant.py --link serial --serial-port COM5 --t-end 5
   ```
LED: blue = waiting for the plant, green = running, red = sensor fault latched.

`esp32-s3-native-usb` builds the same firmware for the **USB** port (the chip's own
USB, no USB-to-UART chip in between), for the latency comparison in step 1.

## Rules for this code
- `float`, never `double` (the S3's FPU is single precision); write `0.5f`, not `0.5`.
- No heap after `setup()`: no `new`, `malloc`, `String`, `std::vector`.
- **No `Serial.print`**: Serial *is* the link to the plant; text arrives as garbage frames.
- Never write past a buffer: check capacity before every write.
