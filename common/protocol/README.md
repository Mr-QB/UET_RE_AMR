# UET AMR link protocol

The Jetson and the ESP32 talk to each other over a serial link. There are only two messages: the Jetson sends a
command and the ESP32 answers with feedback, both 100 times a second. The ESP32 also has its own link to the motor
base, which is not covered here.

---

## Frame

Both messages use the same 32-byte frame. Multi-byte values are little-endian.

![Frame layout, 32 bytes](docs/frame_layout.svg)

A frame starts with the sync bytes `A5 5A` and ends with a CRC-16 over bytes 0-29. The CRC is CRC-16/CCITT-FALSE
(polynomial `0x1021`, initial value `0xFFFF`, no reflection, no final XOR), and the CRC of `123456789` is `0x29B1`. A
receiver only accepts a frame whose CRC matches.

The sequence number counts frames in each direction (see [Sequence numbers](#sequence-numbers)). The timestamp is the
sender's clock in microseconds (see [Timestamps](#timestamps)). Bytes a message doesn't use are sent as zero.

There is no type or version field: the direction says which message a frame is. If the layout ever changes, change the
sync bytes, so that old and new software reject each other's frames.

---

## Command

Sent by the Jetson to the ESP32.

![Command payload layout](docs/payload_command.svg)

Linear velocity is positive when driving forward, and angular velocity is positive when turning counter-clockwise.

![Command flags bit layout](docs/bits_command_flags.svg)

Set `enable` to let the motors run. With `brake hold`, the base holds the wheels still when it stops instead of letting
them coast. `clear fault` clears latched faults; it acts when the bit changes from 0 to 1. `e-stop` stops the robot and
keeps it stopped until the next `clear fault`.

The ESP32 turns the velocity into wheel speeds, limits the acceleration, and stops the robot if commands stop arriving
(see [Timeouts](#timeouts)).

---

## Feedback

Sent by the ESP32 to the Jetson.

![Feedback payload layout](docs/payload_feedback.svg)

The values in this message were measured at the time given by the frame's timestamp, which is not necessarily when the
frame was sent. The encoders count hall-sensor ticks, 90 per wheel revolution, from zero at start-up. The wheel speeds
are signed, in mrad/s.

The two battery values share three bytes, read as one little-endian 24-bit number:

![Battery bit layout](docs/bits_battery.svg)

Voltage is unsigned, in 20 mV steps (up to 81.9 V). Current is signed, in 20 mA steps (±40.9 A), and positive while the
battery is discharging. The temperature is a signed value in whole degrees Celsius.

`command seq` is the sequence number of the newest command the ESP32 has applied. The Jetson knows when it sent each
command, so it can work out the round-trip time without the two clocks being synchronised.

![Status bit layout](docs/bits_status.svg)

`e-stop`, `overcurrent` and `overtemperature` are set while those conditions are active. `command timeout` is set when
the ESP32 has stopped the robot because commands stopped arriving. `motor base link lost` is set when the motor base
has stopped responding to the ESP32.

Each wheel has two motor flags. `hall fault` means the motor's hall sensors give an impossible reading (all three 0 or
all three 1), so the hall cable or connector is faulty. `stalled` means the motor is being driven but isn't turning.

---

## Sequence numbers

Each frame's sequence number is compared with the previous one, modulo 65536:

- +1: the next frame
- +2 to +1000: frames were lost
- 0: a duplicate
- -1 to -64: an older frame that arrived late
- anything else: the sender restarted

Duplicates and late frames can be passed on, marked as such. Losing the odd frame must never stop the robot.

---

## Timestamps

Each side stamps its frames with its own monotonic clock, in microseconds, as a uint32 that wraps after 71.6 minutes.
Subtract two timestamps modulo 2^32 and the result is correct across the wrap.

The timestamp records when the data was measured, so odometry gets the true time between two measurements no matter
how late a frame arrives. The Jetson's and the ESP32's clocks are not synchronised, so never compare a timestamp from
the other side with your own clock. To decide whether data is stale, use the local time at which the frame arrived.

---

## Timeouts

If the ESP32 receives no command for 100 ms, it brings the robot to a stop and sets `command timeout`. The ESP32 never
repeats a command on its own.

On the Jetson, feedback that stops arriving should be treated as lost and reported as an error, not as the robot
standing still.

The motor base also has a watchdog of its own, which is outside this protocol.
