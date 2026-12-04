/**
 * @file frame.cpp
 * @brief Frame encode and decode.
 */

#include "uet_amr_protocol/frame.hpp"

#include <algorithm>

#include "byte_order.hpp"

namespace uet_amr {

// Checked by the compiler: a wrong CRC table or a wrong layout does not build.
namespace {
constexpr std::uint8_t kCheckString[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
static_assert(crc16(kCheckString, sizeof(kCheckString)) == 0x29B1,
              "CRC-16/CCITT-FALSE check value");
static_assert(crc16(kCheckString, 0) == 0xFFFF, "CRC of nothing is the initial value");
static_assert(detail::kCrcTable[1] == 0x1021, "CRC table starts with the polynomial");
static_assert(offset::kPayload + kPayloadSize == offset::kCrc, "payload ends where the CRC starts");
static_assert(offset::kCrc + 2 == kFrameSize, "frame is 32 bytes");
}  // namespace

Wire encode(const Frame& frame) {
  Wire out{};
  out[offset::kSync] = kSyncLo;
  out[offset::kSync + 1] = kSyncHi;
  out[offset::kVersion] = kProtocolVersion;
  out[offset::kType] = static_cast<std::uint8_t>(frame.type);
  detail::put_u16(&out[offset::kSeq], frame.seq);
  detail::put_u32(&out[offset::kTimestamp], frame.timestamp_us);
  std::copy(frame.payload.begin(), frame.payload.end(), out.begin() + offset::kPayload);
  detail::put_u16(&out[offset::kCrc], crc16(out.data(), offset::kCrc));
  return out;
}

Status decode(const std::uint8_t* bytes, Frame& frame) {
  if (bytes[offset::kSync] != kSyncLo || bytes[offset::kSync + 1] != kSyncHi) {
    return Status::kBadSync;
  }
  // CRC first: a frame that fails it is corrupted, whatever its version and type bytes now say.
  if (crc16(bytes, offset::kCrc) != detail::get_u16(&bytes[offset::kCrc])) {
    return Status::kBadCrc;
  }
  if (bytes[offset::kVersion] != kProtocolVersion) {
    return Status::kBadVersion;
  }
  if (!is_known_type(bytes[offset::kType])) {
    return Status::kBadType;
  }

  frame.type = static_cast<Type>(bytes[offset::kType]);
  frame.seq = detail::get_u16(&bytes[offset::kSeq]);
  frame.timestamp_us = detail::get_u32(&bytes[offset::kTimestamp]);
  std::copy(bytes + offset::kPayload, bytes + offset::kPayload + kPayloadSize,
            frame.payload.begin());
  return Status::kOk;
}

}  // namespace uet_amr
