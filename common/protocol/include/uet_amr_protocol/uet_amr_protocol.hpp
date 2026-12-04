/**
 * @file uet_amr_protocol.hpp
 * @brief UET AMR link protocol: two messages in fixed 32-byte binary frames between the Jetson and
 * the ESP32.
 *
 * Include this one header to use the whole library. The same files are used by the ESP32 firmware
 * and by the ROS 2 hardware interface, so both ends always agree on the bytes.
 *
 *  - frame.hpp:      encode() / decode(): build and check one frame (sync word, CRC-16)
 *  - payloads.hpp:   Command (Jetson to ESP32) and Feedback (ESP32 to Jetson), each with pack()
 *                    and unpack() to and from the 22-byte payload
 *  - parser.hpp:     Parser: finds frames in a raw serial byte stream, recovers from noise
 *  - sequence.hpp:   SeqTracker and LinkStats: detect lost or repeated frames, count errors
 *  - timestamp.hpp:  helpers for the 32-bit microsecond clock wrapping, and for timeouts
 *  - config.hpp:     shared settings (wheel size, baud rate, command timeout), generated from
 * common/config.yaml
 *  - robot.hpp:      wheel speeds <-> body velocity
 *
 * To send: fill in a payload struct, put pack() into a Frame, call encode(), write the bytes.
 * To receive: give every byte read from the port to Parser::feed(), then unpack() the payloads.
 *
 * It needs nothing but the C++17 standard library (no ROS, no exceptions, no RTTI, no heap), and
 * every number is written to the wire one byte at a time in little-endian order, so the result
 * does not depend on the CPU or the compiler. The full wire specification is in
 * common/protocol/README.md.
 */

#ifndef UET_AMR_PROTOCOL__UET_AMR_PROTOCOL_HPP_
#define UET_AMR_PROTOCOL__UET_AMR_PROTOCOL_HPP_

#include "uet_amr_protocol/config.hpp"
#include "uet_amr_protocol/frame.hpp"
#include "uet_amr_protocol/parser.hpp"
#include "uet_amr_protocol/payloads.hpp"
#include "uet_amr_protocol/robot.hpp"
#include "uet_amr_protocol/sequence.hpp"
#include "uet_amr_protocol/timestamp.hpp"

#endif  // UET_AMR_PROTOCOL__UET_AMR_PROTOCOL_HPP_
