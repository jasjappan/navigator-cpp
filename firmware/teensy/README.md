# Teensy PCB: firmware and Raspberry Pi access

This directory contains the Teensy 4.1 sketch used with the `TeensyBoard` C++
interface in `navigator-cpp`. The Raspberry Pi connects to the Teensy over USB
serial. The Teensy reads the PCB's sensors and drives its thruster outputs;
`TeensyBoard` exchanges commands and telemetry with it. This interface is
separate from `Navigator`, which controls the Blue Robotics Navigator board.

## Hardware configuration

The firmware uses these assignments. Check them against the PCB schematic and
attached devices before powering the system; edit the indicated source files
if the board differs.

| Function | Firmware configuration | Source |
| --- | --- | --- |
| BNO08x IMU | `Wire`, pins 18/19, I²C addresses 0x4A or 0x4B | `main/sensors.h`, `main/sensors.cpp` |
| Blue Robotics Bar30 (MS5837-30BA) | `Wire2`, pins 25/24 | `main/sensors.h`, `main/sensors.cpp` |
| M10N GPS | `Serial4`, 115200 baud by default | `main/sensors.h` |
| Thrusters 0–7 | pins 0, 1, 2, 3, 4, 5, 21, 22 | `main/thruster_driver.cpp` |
| Motor 1 PWM / direction | pins 6 / 7 | `main/motor_driver.h` |
| Motor 2 PWM / direction | pins 8 / 9 | `main/motor_driver.h` |
| Encoder 1 A / B / index | pins 10 / 11 / 12 | `main/encoder_driver.h` |
| Encoder 2 A / B / index | pins 33 / 36 / 37 | `main/encoder_driver.h` |

Set `GPS_BAUD` to the receiver's configured UART baud rate and ensure it emits
NMEA sentences supported by TinyGPS++. A GPS fix is needed for valid coordinates.
The Bar30 is configured for a fluid density of 997 kg/m³; adjust
`BAR30_FLUID_DENSITY` to match the operating environment. Sensor wiring,
voltage levels and power must match the PCB and sensor specifications.

## Build and flash the firmware

1. Install the Arduino IDE and Teensy board support (Teensyduino), and select
   **Teensy 4.1** with USB type **Serial**.
2. Install the required libraries: Blue Robotics **MS5837**, Adafruit
   **BNO08x** and its dependencies, and **TinyGPS++**. The sketch also uses
   Teensy's Wire and Servo libraries.
3. Open `main/main.ino`. Verify sensor buses, GPS baud and thruster pin mapping
   in the source, then compile and upload to the Teensy.
4. Connect the Teensy USB port to the Raspberry Pi. After sensor initialization
   and the three-second ESC neutral/arming sequence, the Teensy prints `READY`
   and sends telemetry at approximately 10 Hz. Startup can take longer if the
   Bar30 is not found.

This firmware has not been verified on the PCB as part of this repository
change. Test sensors and outputs with thruster propellers removed.

## Build and use the library on the Raspberry Pi

Install `libgpiod-dev`, CMake and a C++17 compiler, then build and install the
library as described in the [main README](../../README.md#build). Use the
`rov` branch containing this firmware and interface. The normal installation
places `nav_bindings.h`, `teensy_board.h` and `libnavigator_cpp.so` under
`/usr/local`.

Locate the Teensy device (for example, with `ls -l /dev/serial/by-id/`), and
use its stable path in `connect()`. `/dev/ttyACM0` is only an example and can
change. The process needs permission to open that device. Close any serial
monitor or ROS bridge using the port before starting the application.

Include `<nav_bindings.h>`, instantiate `TeensyBoard`, call `connect(path)`,
and call `update()` frequently in the main loop. See the complete example in
the [main README](../../README.md#teensy-pcb-over-usb). For an installed
library, a typical compile command is:

```sh
c++ -std=c++17 app.cpp -o app -I/usr/local/include -L/usr/local/lib -lnavigator_cpp
```

If the runtime linker cannot find the shared library after installation, run
`sudo ldconfig` on the Pi. Call `update()` at least every 100 ms; it reads
serial data and refreshes the current command at most once per 100 ms. Check
its error return. No background thread is started, so the application must
keep calling it. Use the object from one thread.

`read_telemetry(data)` reports an error until a complete frame arrives and
when the last frame is over one second old. On success, check each validity
flag before using its values:

- `orientation_valid`: quaternion `qw`, `qx`, `qy`, `qz` from the BNO08x.
- `depth_valid`: `depth_m`, `pressure_mbar`, and `temperature_c` from Bar30.
- `gps_valid`: `latitude` and `longitude` in degrees.

The telemetry also contains motor RPM and encoder counts. The firmware clears
GPS validity after a fix becomes stale, but IMU and Bar30 validity do not
necessarily detect every later sensor failure. Telemetry freshness is not a
substitute for per-sensor health monitoring.

For thrusters, `set_thruster(channel, pulse_us)` accepts channels 0–7 and
1100–1900 µs; `set_thrusters()` updates all eight together. These methods
stage values; a later `update()` sends them. `stop()` stages 1488 µs for all
thrusters, so call `update()` afterward to transmit it. The interface sends
zero for both motor targets and currently provides no motor-control API. It
starts with safety disabled; `set_safety(true)` enables the safety frame, and
`set_safety(false)` disables it and stages neutral outputs. The application
must only enable it while its own safety conditions and heartbeat are valid.
Existing serial clients must send the new safety frames to operate the updated
firmware.

The Teensy starts with safety disabled and thrusters at 1488 µs. It accepts
control commands only after `<SAFE:1>` and stops motors and thrusters if it
receives `<SAFE:0>`, safety refresh stops for one second, or valid control
commands stop for 500 ms. This watchdog
requires the updated firmware to be flashed. The library repeatedly sends the
last staged command while `update()` runs, so the application must implement
its own command freshness and emergency-stop logic; a still-running loop alone
does not mean the operator command is current. Confirm neutral and output
behavior with the actual ESCs before use.

## USB serial protocol

Serial runs at 115200 baud. The host must refresh `<SAFE:1>` to enable control, or send `<SAFE:0>` to
disable it. Safety refresh expires after one second. Control commands have a
separate 500 ms watchdog. A control command contains two motor PID targets and
eight thruster pulse widths:

```text
<CTRL:m1,m2,t0,t1,t2,t3,t4,t5,t6,t7>
```

Telemetry is newline-terminated and has five `|`-separated groups:

```text
<qw,qx,qy,qz|depth_m,pressure_mbar,temperature_c|rpm1,rpm2|latitude,longitude|enc1,index1,enc2,index2>
```

Unavailable IMU, Bar30, or GPS fields use `9999`. Startup and diagnostic
messages may appear on the same serial connection. The `TeensyBoard` parser
extracts framed telemetry and maps the sensor sentinel values to validity
flags.

A copy of this firmware is also maintained in `Crawler_rov_sim`; changes to
either copy must be synchronized deliberately.
