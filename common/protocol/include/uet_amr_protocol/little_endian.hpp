/**
 * @file little_endian.hpp
 * @brief Little-endian reads and writes: the wire format is defined here, byte by byte.
 *
 * Nothing is ever read by overlaying a struct on a buffer, so the result
 * does not depend on the CPU's byte order or on struct padding.
 */

#ifndef UET_AMR_PROTOCOL__LITTLE_ENDIAN_HPP_
#define UET_AMR_PROTOCOL__LITTLE_ENDIAN_HPP_

#include <cstdint>

namespace uet_amr {
namespace little_endian {

inline void put_u16(std::uint8_t* p, std::uint16_t v) {
  p[0] = static_cast<std::uint8_t>(v & 0xFFu);
  p[1] = static_cast<std::uint8_t>(v >> 8);
}

inline void put_u32(std::uint8_t* p, std::uint32_t v) {
  p[0] = static_cast<std::uint8_t>(v & 0xFFu);
  p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
  p[2] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
  p[3] = static_cast<std::uint8_t>(v >> 24);
}

inline std::uint16_t get_u16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>(static_cast<std::uint16_t>(p[0]) |
                                    static_cast<std::uint16_t>(p[1] << 8));
}

inline std::uint32_t get_u32(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

// Signed values go through the unsigned types. The conversion back is written out so it does not
// depend on implementation-defined behaviour (C++17 does not define the wrap of an out-of-range
// unsigned to signed conversion).
inline void put_i16(std::uint8_t* p, std::int16_t v) {
  put_u16(p, static_cast<std::uint16_t>(v));
}

inline void put_i32(std::uint8_t* p, std::int32_t v) {
  put_u32(p, static_cast<std::uint32_t>(v));
}

inline std::int8_t get_i8(const std::uint8_t* p) {
  const std::uint8_t u = p[0];
  return u <= 0x7Fu ? static_cast<std::int8_t>(u)
                    : static_cast<std::int8_t>(
                          -static_cast<std::int32_t>(static_cast<std::uint8_t>(~u)) - 1);
}

inline std::int16_t get_i16(const std::uint8_t* p) {
  const std::uint16_t u = get_u16(p);
  return u <= 0x7FFFu ? static_cast<std::int16_t>(u)
                      : static_cast<std::int16_t>(
                            -static_cast<std::int32_t>(static_cast<std::uint16_t>(~u)) - 1);
}

inline std::int32_t get_i32(const std::uint8_t* p) {
  const std::uint32_t u = get_u32(p);
  return u <= 0x7FFFFFFFu ? static_cast<std::int32_t>(u)
                          : static_cast<std::int32_t>(-static_cast<std::int64_t>(~u) - 1);
}

}  // namespace little_endian
}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__LITTLE_ENDIAN_HPP_
