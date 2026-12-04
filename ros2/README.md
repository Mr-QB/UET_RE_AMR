# ROS 2 workspace

Everything here builds inside the Docker container with `./amr build`.

| Package | What it is |
|---|---|
| `uet_amr_protocol` | Not a copy: a symlink to [`common/protocol/`](../common/protocol), the link protocol shared with the ESP32 firmware |
| `uet_amr_hardware` | ros2_control plugin `uet_amr_hardware/UetAmrSystem`: two wheel joints, talks to the ESP32 |
| `uet_amr_bringup` | Robot description, controller settings and the launch file |

---

## With the real robot

```bash
./amr run ros2 launch uet_amr_bringup hardware.launch.py                     # ESP32 on /dev/esp32
./amr run ros2 launch uet_amr_bringup hardware.launch.py serial_port:=/dev/ttyUSB0
```

Drive it and look at what comes back:

```bash
./amr run ros2 topic pub -r 20 /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now}, twist: {linear: {x: 0.3}}}"
./amr run ros2 topic echo /joint_states
./amr run ros2 control list_controllers
```

`/dev/esp32` comes from the udev rules (`./amr setup` installs them).

---

## How it behaves

- **Command rate:** one command to the ESP32 per control cycle (100 Hz). Each says how long it stays valid
  (100 ms), so if the Jetson stops talking the ESP32 stops the robot by itself.
- **Feedback lost:** if nothing arrives from the ESP32 for 200 ms, wheel speeds read 0 and positions are held.
  Odometry does not keep running on old data.
- **Unplugged or crashed:** the plugin notices, reports an error in `/diagnostics`, and keeps trying to
  reopen the port every second. When the device is back it carries on; the wheel positions do not jump.
- **Diagnostics:** `/diagnostics` has an entry `uet_amr_hardware: ESP32 link` with frame counts (received,
  corrupt, lost), the round trip time, and, while recent, battery, current and temperature.
- **Wheel calibration** (`config/controllers.yaml`) was measured on the real robot and is carried over from the
  old setup. It passes through the protocol unchanged.
- **Odometry** uses wheel positions (`position_feedback: true`). One encoder tick is 4 degrees, so the
  speed inside `odom` is noisy at low speed; the position is exact.

Settings live in the `<hardware>` block of `uet_amr_bringup/urdf/uet_amr.urdf.xacro`:
`serial_port` (/dev/esp32), `baud_rate` (from `common/config.yaml`), `command_timeout_ms` (100),
`feedback_timeout_ms` (200).

---

## Known limits for now

- **No ESP32 firmware yet.** The firmware folder only links the protocol library, so there is nothing for the
  plugin to talk to on a real robot until it exists. The plugin is tested against a software ESP32 (below).
- **Opening the port may reset an ESP32 dev board.** DTR and RTS drive its auto-reset circuit. The plugin
  clears them right after opening and never drops DTR on close, but the very first open can still give one
  short pulse. Check this on the real board.
- **Shared numbers are defined once**, in [`common/config.yaml`](../common/config.yaml): wheel radius, wheel
  separation, ticks per revolution and the baud rate. The ESP32 firmware, the hardware plugin, the URDF and the
  diff-drive controller all take them from there. Edit that file and follow [`common/README.md`](../common/README.md).

---

## Tests

```bash
./amr run bash -c 'colcon build --symlink-install --base-paths src --cmake-args -DBUILD_TESTING=ON \
  && colcon test --base-paths src && colcon test-result --verbose'
```

`uet_amr_hardware` tests the serial port and the link against a software ESP32 (`test/fake_esp32.hpp`, used
only by the tests) on a pseudo-terminal:
moving and turning, stopping when commands stop, noisy lines (nothing damaged gets through), unplugging,
and reopening.
