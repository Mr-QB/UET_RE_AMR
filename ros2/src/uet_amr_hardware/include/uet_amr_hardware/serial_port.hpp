/**
 * @file serial_port.hpp
 * @brief A non-blocking serial port (Linux termios) for the link to the ESP32.
 */

#ifndef UET_AMR_HARDWARE__SERIAL_PORT_HPP_
#define UET_AMR_HARDWARE__SERIAL_PORT_HPP_

#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <string>

namespace uet_amr_hardware {

/**
 * @brief 8N1, raw, no flow control, never blocks.
 *
 * Opening the port leaves the modem lines alone as far as possible: DTR and RTS are cleared after
 * the open and the port does not drop DTR on close (HUPCL off). On an ESP32 dev board these two
 * lines drive the auto-reset circuit, so toggling them reboots the board.
 */
class SerialPort {
 public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  /// @brief Open path at the given baud rate. On failure returns false and explains in error.
  bool open(const std::string& path, int baud, std::string& error);

  void close();

  bool is_open() const {
    return fd_ >= 0;
  }

  /// @brief Read whatever is waiting. Returns the byte count (0 if none) or -1 if the device is
  /// gone.
  ssize_t read(std::uint8_t* data, std::size_t capacity);

  /// @brief Write all bytes. Returns false if the device is gone or stops accepting data.
  bool write_all(const std::uint8_t* data, std::size_t length);

 private:
  int fd_ = -1;
};

}  // namespace uet_amr_hardware

#endif  // UET_AMR_HARDWARE__SERIAL_PORT_HPP_
