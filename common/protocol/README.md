# UET AMR link protocol

How the **Jetson** and the **ESP32** talk to each other: small fixed-size binary packets over a serial line.

```
Jetson  <-- USB (CH341), 460800 baud -->  ESP32  <-- (its own link) -->  motor base
(ROS 2)                                                                  (hoverboard)
```

This file is the specification. The library in this folder, the ESP32 firmware and the ROS 2 hardware
interface all have to agree with it, and `tests/vectors/golden_frames.txt` is how we check that they do.

For now the protocol covers **only the Jetson to ESP32 link**. The ESP32 talks to the motor base in the
base's own language, and this protocol says nothing about that hop. The format leaves room to extend it
later (section 7).

The library is plain C++17: no ROS, no exceptions, no heap. The parser uses 88 bytes of RAM and the
library is about 2 KB of code and tables.

---

## 1. The packet

Every packet is exactly **32 bytes**. All numbers are little-endian (low byte first).

| Bytes | Size | Field | What it is |
|---:|---:|---|---|
| 0-1 | 2 | sync | always `A5 5A`; how a receiver finds the start of a packet |
| 2 | 1 | version | `1` today; packets with another version are rejected |
| 3 | 1 | type | what kind of packet this is (next section) |
| 4-5 | 2 | seq | counts packets, wraps from 65535 back to 0 |
| 6-9 | 4 | timestamp | microseconds on the sender's clock (section 5) |
| 10-29 | 20 | payload | the actual data; unused bytes are zero |
| 30-31 | 2 | CRC-16 | catches corrupted packets |

**CRC:** CRC-16/CCITT-FALSE (polynomial `0x1021`, start value `0xFFFF`), calculated over bytes 0 to 29.
`crc("123456789") = 0x29B1`. It catches every error of 1, 2 or 3 flipped bits in a packet; the tests try all of them.

**Why fixed size:** the receiver never has to guess a length, and damage can only ever cost that one packet.

---

## 2. Packet types

| Type | Name | Direction | How often |
|---:|---|---|---|
| `0x01` | MOTION_COMMAND | Jetson to ESP32 | 50 to 100 Hz |
| `0x02` | CONFIG_COMMAND | Jetson to ESP32 | when needed |
| `0x81` | FAST_FEEDBACK | ESP32 to Jetson | 50 to 100 Hz |
| `0x82` | SLOW_TELEMETRY | ESP32 to Jetson | 1 to 5 Hz |
| `0x83` | CONFIG_RESPONSE | ESP32 to Jetson | answers a CONFIG_COMMAND |

The top bit of the type tells the direction: **set means "towards the Jetson"**. Each direction has its
own `seq` counter.

---

## 3. What is inside each packet

Offsets below are inside the 20-byte payload.

### MOTION_COMMAND: how to move

| Offset | Type | Field | Unit / meaning |
|---:|---|---|---|
| 0 | int32 | linear velocity | mm/s, forward is positive |
| 4 | int32 | angular velocity | mrad/s, counter-clockwise is positive |
| 8 | uint16 | timeout | ms this command stays valid after it **arrives**; 0 = use the firmware default |
| 10 | uint16 | flags | see below |
| 12 | uint16 | origin seq | the `seq` the Jetson gave this command; it comes back in FAST_FEEDBACK |
| 14 | 6 bytes | reserved | |

Flags: `ENABLE` (1) motors may run, `BRAKE_HOLD` (2) hold still instead of coasting, `CLEAR_FAULT` (4) clear
latched faults, `SOFT_ESTOP` (8) stop and stay stopped until `CLEAR_FAULT`, `SYNTHETIC` (16) made by the ESP32
itself, not by the Jetson.

### FAST_FEEDBACK: what the wheels are doing

The timestamp is the moment these values were **measured**, not the moment the packet was sent.

| Offset | Type | Field | Unit / meaning |
|---:|---|---|---|
| 0 | int32 | left encoder | hall ticks, 90 per wheel turn, never wraps, zero at start-up |
| 4 | int32 | right encoder | same |
| 8 | int16 | left wheel speed | mrad/s |
| 10 | int16 | right wheel speed | mrad/s |
| 12 | uint32 | base status | bit 0 motors on, bit 1 command timeout, bit 2 e-stop, bit 3 overcurrent; bits 8-11 control state; bits 16-23 left error code; bits 24-31 right error code |
| 16 | uint16 | applied command seq | the `origin seq` of the newest command passed on to the base |
| 18 | uint16 | command age | how old that command was at measurement time, in 0.1 ms |

The last two fields let the Jetson measure the real round-trip delay without synchronising clocks.

### SLOW_TELEMETRY: battery and health

| Offset | Type | Field | Unit / meaning |
|---:|---|---|---|
| 0 | uint16 | battery voltage | mV |
| 2 | int16 | battery current | units of 10 mA, positive = discharging |
| 4 | int16 | temperature | units of 0.1 degrees C |
| 6 | uint16 | system status | low 4 bits: gateway state; bit 4 Jetson commands fresh; bit 5 motor base link ok |
| 8 | uint32 | fault flags | battery low or critical, over temperature, over current, command timeout, motor base link lost, Jetson link bad, e-stop, motor fault, sensor fault |
| 12 | uint16 | Jetson link errors | corrupted packets the ESP32 has seen from the Jetson (counter, wraps) |
| 14 | uint16 | motor base packets lost | packets the ESP32 expected from the base and did not get (counter, wraps) |
| 16 | 4 bytes | reserved | |

### CONFIG_COMMAND and CONFIG_RESPONSE: change or read a setting

| | Command (`0x02`) | Response (`0x83`) |
|---|---|---|
| byte 0 | target: 0 = ESP32 (1 is reserved for the motor base) | same |
| byte 1 | operation: 0 = get, 1 = set, 2 = save | same |
| bytes 2-3 | parameter id | same |
| bytes 4-7 | new value (for set) | the value read, or now in effect |
| byte 8 | | status: 0 ok, 1 unknown parameter, 2 read-only, 3 out of range, 4 busy, 5 bad request |
| bytes 10-11 | | `seq` of the command it answers |

Parameter ids are defined by the firmware.

---

## 4. Sequence numbers: lost, repeated and out-of-order packets

The receiver compares each `seq` with the one before, counting around the 65535 to 0 wrap:

| Step from the last `seq` | Meaning |
|---|---|
| +1 | normal |
| +2 to +1000 | packets were lost (the step minus 1 of them) |
| 0 | the same packet again (duplicate) |
| -1 to -64 | an old packet arrived late (reordered) |
| anything else | the sender restarted its counter |

Duplicate and late packets are still handed to the application, marked as such, so it can decide.
**One lost telemetry packet must never stop the robot.**

The parser keeps these counters: packets total, valid, corrupted, invalid (bad version or type), bytes skipped,
packets lost, gaps, duplicates, reordered, sender restarts, and timeouts (which the application counts).

---

## 5. Timestamps

Each machine counts **microseconds on its own clock** since it started. The number is 32 bits, so it wraps
after 71.6 minutes. Use `ts_diff(a, b)` to subtract two of them correctly across the wrap.

- The timestamp says **when the data was measured**, not when the packet was sent. Wheel odometry needs the
  time between two measurements, and that must not depend on how late a packet arrived.
- The Jetson and the ESP32 clocks are **not the same clock**; they only agree on the unit.
- **Never compare a remote timestamp with your own clock to decide if something is old.** Timeouts use the
  local time at which a packet arrived.

---

## 6. Timeouts: what stops the robot

| Who | Rule |
|---|---|
| ESP32 | If no fresh command arrived within the command's timeout (at most 100 ms), stop passing it on and send zero velocity instead (a command with the `SYNTHETIC` flag). A Jetson command is passed on once, never repeated on the ESP32's own schedule. |
| ROS | Watch how old the last feedback is: warn after 50 ms, error after 200 ms. |

The motor base has its own watchdog as the last line of defence; that is outside this protocol for now.

---

## 7. Room to grow

Nothing here needs to change to add more later:

- **More packet types:** `0x03` to `0x7F` (towards the ESP32) and `0x84` to `0xFF` (towards the Jetson) are free.
- **More data in a packet:** reserved bytes are sent as zero and ignored on receive, so using them later is safe.
- **Another device:** a config `target` of 1 is reserved for the motor base, and the same packet format
  can be used on any other link (for example if the STM32 firmware speaks it later).
- **A new format:** raising `version` makes old receivers reject the new packets cleanly (counted as "invalid").

---

## 8. Using the library

```cpp
#include "uet_amr_protocol/uet_amr_protocol.hpp"
using namespace uet_amr;

// Receiving: give it whatever bytes the serial port returned, however many.
Parser parser;
parser.feed(bytes, count, [](const Received& rx) {
  if (rx.frame.type == Type::kFastFeedback) {
    FastFeedback feedback = FastFeedback::unpack(rx.frame.payload);
    // rx.lost says how many packets went missing just before this one
  }
});

// Sending:
MotionCommand command;
command.linear_mm_s = 500;
command.timeout_ms = 100;
command.flags = command_flag::kEnable;

Frame frame;
frame.type = Type::kMotionCommand;
frame.seq = seq++;
frame.timestamp_us = now_us;
frame.payload = command.pack();

Wire wire = encode(frame);           // write wire.data(), wire.size() to the serial port
```

The parser treats the serial line as a stream. It looks for the sync bytes and checks everything, and when
a packet is damaged it throws away one byte and looks again, so a good packet that starts inside the damaged
bytes is not lost.

---

## 9. Tests

```bash
cmake -S common/protocol -B /tmp/uet_amr_protocol -G Ninja
cmake --build /tmp/uet_amr_protocol
ctest --test-dir /tmp/uet_amr_protocol --output-on-failure

# also with the sanitizers:   add  -DUET_AMR_PROTOCOL_SANITIZE=ON
# are the reference frames current?   python3 common/protocol/tools/gen_golden.py --check
```

What the tests prove:

- the CRC matches its published check value and a bit-by-bit calculation (and the compiler checks it too);
- every packet type has its bytes checked against a hand-written layout;
- the library produces and accepts exactly the frames in `golden_frames.txt`, which a separate Python
  program (`tools/gen_golden.py`) writes straight from this specification;
- **every 1, 2 and 3 bit error** on three different packets is detected;
- the parser copes with packets cut at any byte, many packets in one read, garbage, a lost byte, and
  22 million random bytes (none accepted as a packet);
- sequence numbers across the wrap, gaps, duplicates and restarts; timestamps across the wrap; timeouts;
- a 400,000-packet two-way soak over a wire that drops, flips and invents bytes: nothing corrupted ever got through.

---

## 10. What is in this folder

```
common/
├── config.yaml                the shared numbers (wheel size, baud rate): the only place to edit them
├── tools/gen_config.py        copies config.yaml into the C++ header below
└── protocol/
    ├── include/uet_amr_protocol/
    │   ├── uet_amr_protocol.hpp   include this one to get everything
    │   ├── frame.hpp              frame layout, packet types, CRC-16, encode and decode
    │   ├── payloads.hpp           MotionCommand, FastFeedback, SlowTelemetry, ConfigCommand/Response
    │   ├── parser.hpp             the stream parser
    │   ├── sequence.hpp           lost / repeated packet detection, link statistics
    │   ├── timestamp.hpp          32-bit microsecond clock helpers, timeouts
    │   ├── robot.hpp              wheel speeds <-> body velocity
    │   └── config.hpp             GENERATED from config.yaml, do not edit
    ├── src/                       one .cpp per header, plus byte_order.hpp (private)
    ├── tests/                     unit tests, the soak test, vectors/golden_frames.txt
    ├── tools/gen_golden.py        writes the reference frames, independently of the C++ code
    ├── CMakeLists.txt             host build and tests
    └── library.json               so PlatformIO (ESP32) can use it as a library
```
