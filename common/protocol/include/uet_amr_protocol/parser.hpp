/**
 * @file parser.hpp
 * @brief Turns a serial byte stream into frames: finds them, recovers from damage, counts errors.
 */

#ifndef UET_AMR_PROTOCOL__PARSER_HPP_
#define UET_AMR_PROTOCOL__PARSER_HPP_

#include <cstddef>
#include <cstdint>

#include "uet_amr_protocol/frame.hpp"
#include "uet_amr_protocol/sequence.hpp"

namespace uet_amr {

/// A frame that passed every check, with what the sequence number says about it.
struct Received {
  Frame frame;
  SeqEvent seq_event = SeqEvent::kFirst;
  std::uint16_t lost = 0;  // frames lost just before this one
};

/**
 * @brief Turns a serial byte stream into frames and keeps the link statistics.
 *
 * Treats the serial line as a stream: a read may return half a frame or three frames.
 */
class Parser {
 public:
  /**
   * @brief Feed one byte.
   * @return true when it completed a valid frame, which is then in rx. Duplicate and reordered
   *         frames are delivered too (rx.seq_event says so): the application decides.
   */
  bool feed(std::uint8_t byte, Received& rx);

  /**
   * @brief Feed a block of bytes.
   * @param handler  called as handler(const Received &) once per valid frame
   * @return how many frames were delivered
   */
  template <typename Handler>
  std::size_t feed(const std::uint8_t* data, std::size_t length, Handler&& handler) {
    Received rx;
    std::size_t delivered = 0;
    for (std::size_t i = 0; i < length; ++i) {
      if (feed(data[i], rx)) {
        ++delivered;
        handler(static_cast<const Received&>(rx));
      }
    }
    return delivered;
  }

  const LinkStats& stats() const {
    return stats_;
  }

  /// The application calls this when it declares a communication timeout.
  void count_timeout() {
    ++stats_.timeouts;
  }

  void reset() {
    *this = Parser();
  }

 private:
  bool candidate_complete(Received& rx);
  void resync();

  Wire buffer_{};
  std::size_t length_ = 0;
  SeqTracker seq_;
  LinkStats stats_;
};

}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__PARSER_HPP_
