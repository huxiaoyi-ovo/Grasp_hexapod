#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace servo {
using Bytes = std::vector<std::uint8_t>;
Bytes packet(uint8_t id, uint8_t command, const Bytes& parameters = {});
std::optional<int> positionReply(const Bytes& frame, uint8_t id);

// One request/reply transaction at a time, shared by feedback and gripper.
class Serial {
 public:
  explicit Serial(const std::string& port, bool allow_write = false);
  ~Serial();
  Serial(const Serial&) = delete;
  Serial& operator=(const Serial&) = delete;
  std::optional<int> position(uint8_t id);
  void move(uint8_t id, int pulse, int duration_ms);
  void power(uint8_t id, bool on);
  bool writable() const { return allow_write_; }

 private:
  void send(const Bytes& frame);
  int fd_;
  const bool allow_write_;
  std::mutex bus_;
};
}  // namespace servo
