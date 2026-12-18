# ROS 2 Teensy interface

The C++ `teensy_nav_interface` package publishes telemetry from the Teensy PCB
connected over USB. It uses the same `TeensyBoard` implementation as the
`navigator-cpp` library and must be built from this repository checkout.

| Topic | Type | Contents |
| --- | --- | --- |
| `/nav/gps` | `sensor_msgs/msg/NavSatFix` | M10N latitude and longitude in degrees; altitude and covariance unknown |
| `/nav/state` | `sensor_msgs/msg/Imu` | BNO08x orientation quaternion; angular velocity and linear acceleration unavailable |
| `/nav/depth` | `std_msgs/msg/Float32` | Bar30 depth in metres, positive down |

Topics use sensor-data QoS (best effort). Each topic publishes only when its
sensor's firmware validity flag is set and USB telemetry is no more than one
second old. Values may repeat between 10 Hz telemetry frames. The header stamp
is the ROS publication time, not a sensor measurement timestamp; depth has no
header. GPS needs a fix. Sensor flags do not detect every later sensor failure.

On a Raspberry Pi with ROS 2 and `colcon` installed, from the repository root:

```sh
source /opt/ros/humble/setup.bash  # Or your installed ROS 2 distribution.
colcon build --base-paths ros2 --packages-select teensy_nav_interface
source install/setup.bash
ros2 run teensy_nav_interface teensy_nav_node --ros-args -p serial_port:=/dev/ttyACM0
```

Use a stable `/dev/serial/by-id/...` device path where possible. The node
retries connection if the port cannot be opened or telemetry is missing for 10 seconds after connection, or becomes stale after
a connection has produced data. `imu_frame_id` and `gps_frame_id` parameters
default to `imu_link` and `gps_link`. Inspect topics with, for example,
`ros2 topic echo /nav/gps --qos-reliability best_effort`.

**Output behavior:** this telemetry node sends neutral 1488 µs commands to
all thrusters and zero motor targets while it runs; it does not expose a
thruster command topic. Do not run it alongside another serial bridge or
controller on the same USB port. The firmware's 500 ms watchdog requires the
updated firmware to be flashed. See the [firmware guide](../firmware/teensy/README.md)
for setup, limitations, and safe testing.

## Safety and heartbeat

The node subscribes to `/safety` (`std_msgs/msg/Bool`) and `/timer`
(`std_msgs/msg/Empty`). Safety starts disabled. Publish `/timer` regularly
(for example, at 5 Hz), then publish `true` on `/safety` to enable it. A false
`/safety`, a heartbeat gap of one second, or a serial disconnect disables
safety. After a timeout or reconnection, resume the heartbeat and publish a
new `true` to re-enable it. The node sends a safety state over serial every
100 ms. The Teensy independently disables outputs if the safety state is
false or not refreshed for one second, and also has a 500 ms command timeout.

```sh
ros2 topic pub -r 5 /timer std_msgs/msg/Empty '{}'
# In another terminal, only when it is safe to enable:
ros2 topic pub --once /safety std_msgs/msg/Bool '{data: true}'
# To disable:
ros2 topic pub --once /safety std_msgs/msg/Bool '{data: false}'
```

This node does not subscribe to thruster commands: even when enabled, it
sends neutral thruster values and zero motor targets. Flash the matching
firmware before relying on the serial safety interlock. Test timeout and stop
behavior with propellers removed; these mechanisms have not been verified on
the physical PCB.
