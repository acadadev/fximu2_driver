// serial.hpp - raw tty for the FXIMU2's USB CDC port: a reader thread hands bytes to a callback.
#ifndef FXIMU2_DRIVER_SERIAL_HPP_
#define FXIMU2_DRIVER_SERIAL_HPP_

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace fximu2_driver
{

class Serial
{
public:
  // bytes, count, host receive time (ns, steady with the node clock: taken by the caller's clock fn)
  using Callback = std::function<void(const uint8_t *, size_t)>;

  ~Serial() { close(); }

  // throws std::runtime_error
  void open(const std::string & device, Callback cb);
  void close();
  bool is_open() const { return fd_ >= 0 && !failed_; }

  // whole packet or nothing; false on error
  bool write(const uint8_t * data, size_t n);

private:
  void run();

  int fd_ = -1;
  std::atomic<bool> stop_{false};
  std::atomic<bool> failed_{false};
  std::thread thread_;
  std::mutex write_mutex_;
  Callback cb_;
};

}  // namespace fximu2_driver

#endif
