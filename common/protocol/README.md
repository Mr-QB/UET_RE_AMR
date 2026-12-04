# UET AMR link protocol

The Jetson (running ROS 2) and the ESP32 talk to each other over a USB serial link, using small fixed-size binary
frames. This document describes those frames and the messages they carry. The baud rate is set in
[`common/config.yaml`](../config.yaml). The ESP32 also has its own link to the motor base, which is not covered here.

The C++ library in this folder implements the protocol, and both the ESP32 firmware and the ROS 2 hardware interface
use it. To catch mistakes in the library, its tests compare it against the reference frames in
`tests/vectors/golden_frames.txt`, which `tools/gen_golden.py` builds from this document without using any of the
C++ code.

---

## Frame format

Every message travels in one 32-byte frame. Multi-byte values are little-endian.

![Frame layout, 32 bytes](docs/frame_layout.svg)

A frame starts with the two sync bytes `A5 5A` and ends with a CRC-16 computed over everything before it, bytes 0-29.
The receiver looks for the sync bytes in the incoming stream and only accepts a frame whose CRC matches. The CRC is
CRC-16/CCITT-FALSE: polynomial `0x1021`, initial value `0xFFFF`, no bit reflection and no final XOR. As a check, the
CRC of the ASCII string `123456789` is `0x29B1`. It detects every error of up to three flipped bits in a frame.

The version byte is currently `1`. A receiver rejects frames with any other version and counts them as invalid, so
the version only needs to change for a format change that older receivers can't handle.

The type byte says which message the frame carries. Its top bit gives the direction: it is clear for messages to the
ESP32 and set for messages to the Jetson.

| Type | Message | Direction | Sent |
|---|---|---|---|
| `0x01` | MOTION_COMMAND | Jetson → ESP32 | 50-100 Hz |
| `0x02` | CONFIG_COMMAND | Jetson → ESP32 | when needed |
| `0x81` | FAST_FEEDBACK | ESP32 → Jetson | 50-100 Hz |
| `0x82` | SLOW_TELEMETRY | ESP32 → Jetson | 1-5 Hz |
| `0x83` | CONFIG_RESPONSE | ESP32 → Jetson | in reply to a CONFIG_COMMAND |

The other type values are free for new messages: `0x03`-`0x7F` towards the ESP32 and `0x84`-`0xFF` towards the
Jetson.

The sequence number counts frames, separately in each direction, and wraps from 65535 back to 0 (see
[Sequence numbers](#sequence-numbers)). The timestamp is the sender's clock in microseconds (see
[Timestamps](#timestamps)). What the 20 payload bytes mean depends on the type, as described below. Payload bytes
that a message doesn't use are sent as zero.

---

## Messages

Each diagram shows a message's 20 payload bytes. Reserved bytes are always sent as zero and ignored on receipt, so
they can be put to use later without breaking older receivers.

### MOTION_COMMAND

![MOTION_COMMAND payload layout](docs/payload_motion_command.svg)

The velocities are signed: linear velocity is positive when driving forward, and angular velocity is positive when
turning counter-clockwise. `timeout` is how long the command stays valid after it arrives; `0` means the firmware
default. `origin seq` holds the sequence number of the frame that carried the command. It comes back in
FAST_FEEDBACK, so the Jetson can tell which command was last passed on to the motor base.

![flags bit layout](docs/bits_motion_flags.svg)

Set ENABLE to let the motors run. With BRAKE_HOLD, the base holds the wheels still when it stops instead of letting
them coast. CLEAR_FAULT clears latched faults; it acts when the bit changes from 0 to 1. SOFT_ESTOP stops the robot and
keeps it stopped until the next CLEAR_FAULT. SYNTHETIC marks a command that the ESP32 made itself instead of receiving
it from the Jetson (see [Timeouts](#timeouts)).

### FAST_FEEDBACK

![FAST_FEEDBACK payload layout](docs/payload_fast_feedback.svg)

The values in this message were measured at the time given by the frame's timestamp, which is not necessarily when
the frame was sent. The encoders count hall-sensor ticks, 90 per wheel revolution. They count from zero at start-up
and never wrap. `applied command seq` is the `origin seq` of the newest command passed on to the motor base, and
`command age` is how old that command was when the values were measured. Together they let the Jetson work out the
round-trip time without the two clocks being synchronised.

![base status bit layout](docs/bits_base_status.svg)

The control state is 0 when the motors are disabled, 1 while running, 2 while ramping down after a command expired,
3 once the motors have been disabled after a timeout, and 4 on a fault. The left and right motor error codes are
reported by the motor base.

### SLOW_TELEMETRY

![SLOW_TELEMETRY payload layout](docs/payload_slow_telemetry.svg)

Battery current is positive while the battery is discharging. `Jetson link errors` counts the corrupt or invalid
frames the ESP32 has received from the Jetson, and `motor base packets lost` counts the packets the ESP32 expected
from the motor base but never received. Both counters wrap around at 65536.

The low four bits of `system status` hold the gateway state: 0 while booting, 1 when everything is fine, 2 when no
fresh command has arrived from the Jetson and the ESP32 is sending a safe stop, 3 when the motor base has stopped
responding, and 4 on a fault. Bit 4 is set while commands from the Jetson are fresh, and bit 5 while the link to the
motor base is working.

![fault flags bit layout](docs/bits_fault_flags.svg)

### CONFIG_COMMAND and CONFIG_RESPONSE

![CONFIG_COMMAND payload layout](docs/payload_config_command.svg)

![CONFIG_RESPONSE payload layout](docs/payload_config_response.svg)

These read and change settings. `target` selects the device: 0 for the ESP32, while 1 is reserved for the motor base.
`operation` is 0 to get a setting, 1 to set it and 2 to save it. Parameter ids are defined by the firmware. In a set
command, `value` carries the new value; in the response it holds the value that was read, or the value now in effect.
The response's `status` is 0 for success, 1 for an unknown parameter, 2 for a read-only one, 3 for a value out of
range, 4 if the device is busy and 5 for a malformed request. `request seq` is the sequence number of the command
being answered.

---

## Sequence numbers

A receiver compares each frame's sequence number with the one before it, counting modulo 65536, and reads the
difference like this:

- +1: the next frame, as expected
- +2 to +1000: frames were lost, one fewer than the difference
- 0: the same frame again
- -1 to -64: an older frame that arrived late
- anything else: the sender has restarted its counter

Duplicate and late frames are still handed to the application, marked as such, so it can decide what to do with
them. Losing the odd telemetry frame must never stop the robot.

---

## Timestamps

Each side stamps its frames with its own monotonic clock, in microseconds, as a uint32 that wraps after 71.6
minutes. Use `ts_diff(a, b)` to subtract two timestamps; it gives the right answer across the wrap.

The timestamp records when the data was measured, so odometry gets the true time between two measurements no matter
how late a frame arrives. The Jetson's and the ESP32's clocks are not synchronised, so never compare a timestamp from
the other side with your own clock. To decide whether data is stale, use the local time at which the frame arrived.

---

## Timeouts

The ESP32 forwards each command from the Jetson exactly once; it never repeats a command on its own. If no new command
arrives within the current command's timeout, and never more than 100 ms, the ESP32 stops forwarding and sends zero
velocity instead, marked SYNTHETIC.

On the Jetson, the ROS hardware interface treats feedback older than 200 ms (`feedback_timeout_ms`) as lost: it
reports zero wheel speed and raises an error in `/diagnostics`.

The motor base also has a watchdog of its own, which is outside this protocol.

---

## Using the library

The library is plain C++17 with no ROS dependency, no exceptions and no heap allocation, so the same code runs on the
ESP32 and the Jetson. Include `uet_amr_protocol/uet_amr_protocol.hpp`. The `config.hpp` next to it is generated from
`common/config.yaml` by `./amr gen-config`, so don't edit it by hand.

```cpp
using namespace uet_amr;

// Receiving: pass in whatever the serial port returned, however many bytes.
Parser parser;
parser.feed(bytes, count, [](const Received& rx) {
  if (rx.frame.type == Type::kFastFeedback) {
    FastFeedback feedback = FastFeedback::unpack(rx.frame.payload);
  }
});

// Sending a command.
MotionCommand command;
command.linear_mm_s = 500;
command.timeout_ms = 100;
command.flags = command_flag::kEnable;

Frame frame;
frame.type = Type::kMotionCommand;
frame.seq = seq++;
frame.timestamp_us = now_us;
frame.payload = command.pack();
Wire wire = encode(frame);  // write wire.data(), wire.size() to the port
```

The parser treats the serial line as a stream of bytes. After a damaged frame it drops a single byte and searches
again, so a good frame that begins inside the damaged bytes isn't lost. Link counters are available in `LinkStats`.

---

## Tests

```bash
cmake -S common/protocol -B /tmp/uet_amr_protocol -G Ninja
cmake --build /tmp/uet_amr_protocol
ctest --test-dir /tmp/uet_amr_protocol --output-on-failure
```

Add `-DUET_AMR_PROTOCOL_SANITIZE=ON` to build with the address and undefined-behaviour sanitizers. To check that the
reference frames are up to date, run `python3 common/protocol/tools/gen_golden.py --check`.
