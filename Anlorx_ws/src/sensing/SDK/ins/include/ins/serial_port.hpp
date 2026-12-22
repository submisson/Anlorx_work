#pragma once
#include <cerrno>
#include <cstdint>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <system_error>
#include <termios.h>
#include <unistd.h>
namespace ins_io {
inline speed_t baudConstant(int baud) {
  switch (baud) {
    case 9600: return B9600; case 19200: return B19200;
    case 38400: return B38400; case 57600: return B57600;
    case 115200: return B115200; case 230400: return B230400;
    case 460800: return B460800; case 500000: return B500000;
    case 576000: return B576000; case 921600: return B921600;
    case 1000000: return B1000000; case 1500000: return B1500000;
    case 2000000: return B2000000;
    default: throw std::invalid_argument("unsupported Linux serial baudrate");
  }
}
class SerialPort {
  int fd_ = -1;
  [[noreturn]] static void fail(const char *what) { throw std::system_error(errno,std::generic_category(),what); }
public:
  SerialPort() = default;
  SerialPort(const SerialPort &) = delete;
  SerialPort &operator=(const SerialPort &) = delete;
  ~SerialPort() { close(); }
  bool isOpen() const { return fd_ >= 0; }
  void close() noexcept { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
  void open(const std::string &path, int baud) {
    close(); const auto speed = baudConstant(baud);
    fd_ = ::open(path.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if (fd_ < 0) fail("open serial");
    try {
      termios t{};
      if (tcgetattr(fd_,&t)<0) fail("tcgetattr");
      cfmakeraw(&t);
      t.c_cflag &= ~(CSIZE|PARENB|CSTOPB|CRTSCTS);
      t.c_cflag |= CS8|CLOCAL|CREAD;
      t.c_iflag &= ~(IXON|IXOFF|IXANY);
      t.c_cc[VMIN]=0; t.c_cc[VTIME]=0;
      if (cfsetispeed(&t,speed)<0 || cfsetospeed(&t,speed)<0) fail("set baudrate");
      if (tcsetattr(fd_,TCSANOW,&t)<0) fail("tcsetattr");
      if (tcflush(fd_,TCIFLUSH)<0) fail("tcflush");
    } catch (...) { close(); throw; }
  }
  // Non-blocking, bounded read; error/hangup forces reconnect in the caller.
  std::string readAvailable() {
    pollfd p{fd_,POLLIN,0};
    int result = ::poll(&p,1,0);
    if (result<0) { if (errno==EINTR) return {}; fail("poll serial"); }
    if (!result) return {};
    if (p.revents & (POLLERR|POLLHUP|POLLNVAL)) throw std::runtime_error("serial disconnected");
    if (!(p.revents & POLLIN)) return {};
    char bytes[4096]; const auto n=::read(fd_,bytes,sizeof(bytes));
    if (n<0) { if (errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR) return {}; fail("read serial"); }
    return std::string(bytes,static_cast<std::size_t>(n));
  }
};
} // namespace ins_io
