// POSIX 시리얼 포트 (raw 8N1, non-blocking).

#ifndef ARM_HARDWARE__SERIAL_PORT_HPP_
#define ARM_HARDWARE__SERIAL_PORT_HPP_

#include <string>

namespace arm_hardware
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// 실패하면 false 를 돌려주고 error 에 이유를 적는다.
  bool open(const std::string & path, int baudrate, std::string & error);
  void close();
  bool is_open() const {return fd_ >= 0;}

  /// 지금 들어와 있는 바이트를 out 뒤에 붙인다. 포트 오류면 false.
  bool read_available(std::string & out);
  /// 전부 보낼 때까지 시도한다. 실패하면 false.
  bool write_all(const std::string & data);

private:
  int fd_{-1};
};

}  // namespace arm_hardware

#endif  // ARM_HARDWARE__SERIAL_PORT_HPP_
