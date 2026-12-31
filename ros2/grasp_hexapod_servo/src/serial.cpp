#include "serial.hpp"

#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <numeric>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <sys/file.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

#include "grasp_hexapod_servo_cpp/hiwonder_servo_cmd.h"

namespace servo {
namespace lx = grasp_hexapod_servo_cpp;
using namespace std::chrono_literals;
using Steady = std::chrono::steady_clock;
constexpr auto kTimeout = 10ms;
constexpr uint8_t kHeader = lx::HIWONDER_SERVO_FRAME_HEADER;

Bytes packet(uint8_t id, uint8_t command, const Bytes& parameters) {
  if (parameters.size() > 252) throw std::invalid_argument("servo packet exceeds protocol length");
  Bytes frame;
  frame.reserve(parameters.size() + 6);
  frame.push_back(kHeader);
  frame.push_back(kHeader);
  frame.push_back(id);
  frame.push_back(static_cast<uint8_t>(parameters.size() + 3));
  frame.push_back(command);
  for (const auto byte : parameters) frame.push_back(byte);
  frame.push_back(static_cast<uint8_t>(~std::accumulate(frame.begin() + 2, frame.end(), 0)));
  return frame;
}

std::optional<int> positionReply(const Bytes& frame, uint8_t id) {
  if (frame.size() != 8 || frame[0] != kHeader || frame[1] != kHeader ||
      frame[2] != id || frame[3] != 5 || frame[4] != lx::HIWONDER_SERVO_POS_READ ||
      (std::accumulate(frame.begin() + 2, frame.end(), 0) & 255) != 255) {
    return std::nullopt;
  }
  const int pulse = frame[5] + 256 * frame[6];
  if (pulse > 1000) return std::nullopt;
  return pulse;
}

Serial::Serial(const std::string& port, bool allow_write) : allow_write_(allow_write) {
  if (port.empty()) throw std::invalid_argument("serial requires an explicit port");
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "open servo port");
  termios cfg{};
  if (::flock(fd_, LOCK_EX | LOCK_NB) == 0 && ::tcgetattr(fd_, &cfg) == 0) {
    ::cfmakeraw(&cfg);
    cfg.c_cflag &= ~(CSTOPB | CRTSCTS);
    cfg.c_cflag |= CLOCAL | CREAD;
    if (::cfsetspeed(&cfg, B115200) == 0 && ::tcsetattr(fd_, TCSANOW, &cfg) == 0) return;
  }
  const int error = errno;
  ::close(fd_);
  throw std::system_error(error, std::generic_category(), "configure servo port");
}

Serial::~Serial() { ::close(fd_); }

static bool waitFor(int fd, short events, Steady::time_point deadline) {
  pollfd pfd{fd, events, 0};
  while (Steady::now() < deadline) {
    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Steady::now());
    if (remaining.count() <= 0) break;
    const int rc = ::poll(&pfd, 1, static_cast<int>(remaining.count()));
    if (rc < 0 && errno == EINTR) continue;
    if (rc < 0 || pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw std::runtime_error("servo port disconnected");
    }
    return rc > 0 && Steady::now() <= deadline;
  }
  return false;
}

void Serial::send(const Bytes& frame) {
  if (!allow_write_ && frame[4] != lx::HIWONDER_SERVO_POS_READ) {
    throw std::logic_error("serial backend is read-only");
  }
  const auto deadline = Steady::now() + kTimeout;
  for (size_t sent = 0; sent < frame.size();) {
    if (!waitFor(fd_, POLLOUT, deadline)) throw std::runtime_error("servo write timeout");
    const auto n = ::write(fd_, frame.data() + sent, frame.size() - sent);
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
    if (n <= 0) throw std::runtime_error("servo write failed");
    sent += n;
  }
  std::this_thread::sleep_for(340us);
}

std::optional<int> Serial::position(uint8_t id) {
  std::lock_guard<std::mutex> lock(bus_);
  if (::tcflush(fd_, TCIFLUSH) != 0) throw std::runtime_error("servo input flush failed");
  send(packet(id, lx::HIWONDER_SERVO_POS_READ));
  const auto deadline = Steady::now() + kTimeout;
  Bytes reply(8);
  for (size_t got = 0; got < reply.size();) {
    if (!waitFor(fd_, POLLIN, deadline)) return std::nullopt;
    const auto n = ::read(fd_, reply.data() + got, reply.size() - got);
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
    if (n <= 0) throw std::runtime_error("servo read failed");
    got += n;
  }
  return positionReply(reply, id);
}

void Serial::move(uint8_t id, int pulse, int duration_ms) {
  if (pulse < 0 || pulse > 1000 || duration_ms < 0 || duration_ms > 30000) {
    throw std::invalid_argument("servo move out of range");
  }
  std::lock_guard<std::mutex> lock(bus_);
  send(packet(id, lx::HIWONDER_SERVO_MOVE_TIME_WRITE,
              {uint8_t(pulse), uint8_t(pulse >> 8), uint8_t(duration_ms), uint8_t(duration_ms >> 8)}));
}

void Serial::power(uint8_t id, bool on) {
  std::lock_guard<std::mutex> lock(bus_);
  send(packet(id, lx::HIWONDER_SERVO_LOAD_OR_UNLOAD_WRITE, {uint8_t(on)}));
}
}  // namespace servo
