/**
 * @file serial_port.cpp
 * @brief Non-blocking termios serial port.
 */

#include "uet_amr_hardware/serial_port.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace uet_amr_hardware {

namespace {

speed_t to_speed(int baud) {
  switch (baud) {
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 921600:
      return B921600;
    case 1000000:
      return B1000000;
    default:
      return B0;
  }
}

}  // namespace

SerialPort::~SerialPort() {
  close();
}

bool SerialPort::open(const std::string& path, int baud, std::string& error) {
  close();

  const speed_t speed = to_speed(baud);
  if (speed == B0) {
    error =
        "unsupported baud rate " + std::to_string(baud) + " (use 115200, 230400, 460800, 921600)";
    return false;
  }

  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    error = "cannot open " + path + ": " + std::strerror(errno);
    return false;
  }

  termios tty{};
  if (tcgetattr(fd, &tty) != 0) {
    error = "tcgetattr failed on " + path + ": " + std::strerror(errno);
    ::close(fd);
    return false;
  }
  cfmakeraw(&tty);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | HUPCL);  // no flow control, keep DTR on close
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  if (tcsetattr(fd, TCSANOW, &tty) != 0) {
    error = "tcsetattr failed on " + path + ": " + std::strerror(errno);
    ::close(fd);
    return false;
  }

  // Best effort: a pseudo-terminal (in the tests) supports neither.
  const int modem_lines = TIOCM_DTR | TIOCM_RTS;
  ioctl(fd, TIOCMBIC, &modem_lines);
  serial_struct serial{};
  if (ioctl(fd, TIOCGSERIAL, &serial) == 0) {
    serial.flags |= ASYNC_LOW_LATENCY;
    ioctl(fd, TIOCSSERIAL, &serial);
  }
  tcflush(fd, TCIOFLUSH);

  fd_ = fd;
  return true;
}

void SerialPort::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

ssize_t SerialPort::read(std::uint8_t* data, std::size_t capacity) {
  if (fd_ < 0) {
    return -1;
  }
  const ssize_t n = ::read(fd_, data, capacity);
  if (n > 0) {
    return n;
  }
  if (n == 0) {
    // Nothing is waiting, or the device was unplugged: a tty that has hung up reads as 0 forever,
    // but every other call on it fails with EIO. So ask something cheap to tell the two apart.
    termios tty{};
    return tcgetattr(fd_, &tty) == 0 ? 0 : -1;
  }
  return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
}

bool SerialPort::write_all(const std::uint8_t* data, std::size_t length) {
  if (fd_ < 0) {
    return false;
  }
  std::size_t written = 0;
  while (written < length) {
    const ssize_t n = ::write(fd_, data + written, length - written);
    if (n > 0) {
      written += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      return false;
    }
    // The output buffer is full: give it a few milliseconds, then give up on this frame.
    pollfd wait{fd_, POLLOUT, 0};
    if (poll(&wait, 1, 5) <= 0) {
      return false;
    }
  }
  return true;
}

}  // namespace uet_amr_hardware
