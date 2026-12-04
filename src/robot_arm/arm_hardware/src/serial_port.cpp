#include "arm_hardware/serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace arm_hardware
{

namespace
{
bool to_speed(int baudrate, speed_t & speed)
{
  switch (baudrate) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    default: return false;
  }
}
}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & path, int baudrate, std::string & error)
{
  close();
  speed_t speed;
  if (!to_speed(baudrate, speed)) {
    error = "unsupported baudrate " + std::to_string(baudrate);
    return false;
  }
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    error = "cannot open " + path + ": " + std::strerror(errno);
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    error = path + " is not a serial device: " + std::strerror(errno);
    close();
    return false;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error = "cannot configure " + path + ": " + std::strerror(errno);
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::read_available(std::string & out)
{
  if (fd_ < 0) {
    return false;
  }
  char buf[256];
  while (true) {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n > 0) {
      out.append(buf, static_cast<std::size_t>(n));
      continue;
    }
    if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
      return true;            // 지금은 더 없음
    }
    if (errno == EINTR) {
      continue;
    }
    return false;             // 장치가 뽑힘 등
  }
}

bool SerialPort::write_all(const std::string & data)
{
  if (fd_ < 0) {
    return false;
  }
  std::size_t sent = 0;
  int retries = 0;
  while (sent < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + sent, data.size() - sent);
    if (n > 0) {
      sent += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ++retries < 20) {
      usleep(500);            // 송신 버퍼가 잠깐 찼음
      continue;
    }
    return false;
  }
  return true;
}

}  // namespace arm_hardware
