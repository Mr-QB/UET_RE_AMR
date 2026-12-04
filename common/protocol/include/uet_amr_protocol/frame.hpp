/**
 * @file frame.hpp
 * @brief The 32-byte frame: layout, packet types, CRC-16, and encode/decode.
 */

#ifndef UET_AMR_PROTOCOL__FRAME_HPP_
#define UET_AMR_PROTOCOL__FRAME_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace uet_amr {

inline constexpr std::size_t kFrameSize = 32;
inline constexpr std::size_t kPayloadSize = 20;
inline constexpr std::uint8_t kProtocolVersion = 1;

inline constexpr std::uint8_t kSyncLo = 0xA5;  // wire order A5 5A, i.e. the uint16 0x5AA5
inline constexpr std::uint8_t kSyncHi = 0x5A;

/// Byte offsets inside a frame.
namespace offset {
inline constexpr std::size_t kSync = 0;
inline constexpr std::size_t kVersion = 2;
inline constexpr std::size_t kType = 3;
inline constexpr std::size_t kSeq = 4;
inline constexpr std::size_t kTimestamp = 6;
inline constexpr std::size_t kPayload = 10;
inline constexpr std::size_t kCrc = 30;  // CRC-16 over bytes 0..29
}  // namespace offset

using Payload = std::array<std::uint8_t, kPayloadSize>;
using Wire = std::array<std::uint8_t, kFrameSize>;

/// The high bit of the type marks the direction: set = towards the Jetson, clear = away from it.
enum class Type : std::uint8_t {
  kMotionCommand = 0x01,   // Jetson -> ESP32 (the ESP32 passes it to the motor base)
  kConfigCommand = 0x02,   // Jetson -> ESP32
  kFastFeedback = 0x81,    // ESP32 -> Jetson
  kSlowTelemetry = 0x82,   // ESP32 -> Jetson
  kConfigResponse = 0x83,  // ESP32 -> Jetson
};

inline constexpr std::uint8_t kToJetsonBit = 0x80;

constexpr bool is_known_type(std::uint8_t type) {
  return type == 0x01 || type == 0x02 || type == 0x81 || type == 0x82 || type == 0x83;
}

constexpr bool towards_jetson(Type type) {
  return (static_cast<std::uint8_t>(type) & kToJetsonBit) != 0;
}

/// The decoded content of a frame (sync, version and CRC are added and checked by encode/decode).
struct Frame {
  Type type = Type::kMotionCommand;
  std::uint16_t seq = 0;           // per-direction counter, wraps 65535 -> 0
  std::uint32_t timestamp_us = 0;  // sender's monotonic clock; see README "Timestamps"
  Payload payload{};
};

enum class Status {
  kOk,
  kBadSync,     // does not start with the sync word
  kBadCrc,      // CRC mismatch: the frame is corrupted
  kBadVersion,  // CRC is fine but the protocol version is not ours
  kBadType,     // CRC is fine but the packet type is unknown
};

namespace detail {
constexpr std::array<std::uint16_t, 256> make_crc_table() {
  std::array<std::uint16_t, 256> table{};
  for (std::size_t i = 0; i < table.size(); ++i) {
    auto crc = static_cast<std::uint16_t>(i << 8);
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) ? static_cast<std::uint16_t>(static_cast<unsigned>(crc << 1) ^ 0x1021u)
                            : static_cast<std::uint16_t>(crc << 1);
    }
    table[i] = crc;
  }
  return table;
}

/// Computed by the compiler and stored in flash: 512 bytes.
inline constexpr std::array<std::uint16_t, 256> kCrcTable = make_crc_table();
}  // namespace detail

/**
 * @brief CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR.
 * @note crc16("123456789") == 0x29B1.
 */
constexpr std::uint16_t crc16(const std::uint8_t* data, std::size_t length) {
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < length; ++i) {
    crc = static_cast<std::uint16_t>(
        (crc << 8) ^ detail::kCrcTable[static_cast<std::uint8_t>((crc >> 8) ^ data[i])]);
  }
  return crc;
}

/// @brief Serialise a frame into 32 wire bytes: adds the sync word, the version and the CRC.
Wire encode(const Frame& frame);

/**
 * @brief Check and parse one 32-byte frame.
 * @param bytes  points at kFrameSize bytes
 * @param frame  filled only when the result is Status::kOk
 */
Status decode(const std::uint8_t* bytes, Frame& frame);

/// @brief Same as above for a Wire array.
inline Status decode(const Wire& wire, Frame& frame) {
  return decode(wire.data(), frame);
}

}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__FRAME_HPP_
