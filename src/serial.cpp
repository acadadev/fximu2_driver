#include "fximu2_driver/serial.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <termios.h>
#include <unistd.h>

namespace fximu2_driver
{

void Serial::open(const std::string & device, Callback cb)
{
  close();
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) {
    throw std::runtime_error(device + ": " + std::strerror(errno));
  }
  termios t{};
  if (tcgetattr(fd_, &t) != 0) {
    const std::string e = std::strerror(errno);
    ::close(fd_);
    fd_ = -1;
    throw std::runtime_error(device + ": tcgetattr: " + e);
  }
  cfmakeraw(&t);                  // USB CDC: the line settings do not matter, raw bytes do
  cfsetispeed(&t, B921600);
  cfsetospeed(&t, B921600);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  tcsetattr(fd_, TCSANOW, &t);
  tcflush(fd_, TCIOFLUSH);

  cb_ = std::move(cb);
  stop_ = false;
  failed_ = false;
  thread_ = std::thread(&Serial::run, this);
}

void Serial::close()
{
  stop_ = true;
  if (thread_.joinable()) {
    thread_.join();
  }
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool Serial::write(const uint8_t * data, size_t n)
{
  std::lock_guard<std::mutex> lock(write_mutex_);
  if (fd_ < 0) {
    return false;
  }
  size_t done = 0;
  while (done < n) {
    const ssize_t r = ::write(fd_, data + done, n - done);
    if (r < 0) {
      if (errno == EINTR || errno == EAGAIN) {
        continue;
      }
      failed_ = true;
      return false;
    }
    done += static_cast<size_t>(r);
  }
  return true;
}

void Serial::run()
{
  uint8_t buf[4096];
  while (!stop_) {
    pollfd p{fd_, POLLIN, 0};
    const int r = ::poll(&p, 1, 100);
    if (r < 0) {
      if (errno == EINTR) {
        continue;
      }
      failed_ = true;
      return;
    }
    if (r == 0) {
      continue;
    }
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      failed_ = true;               // unplugged or reset: the node's watchdog reopens
      return;
    }
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN) {
        continue;
      }
      failed_ = true;
      return;
    }
    if (n == 0) {
      failed_ = true;
      return;
    }
    cb_(buf, static_cast<size_t>(n));
  }
}

}  // namespace fximu2_driver
