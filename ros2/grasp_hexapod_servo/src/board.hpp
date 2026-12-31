#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "grasp_hexapod_control_cpp/types.h"
#include "grasp_hexapod_servo_cpp/servo_utils.h"

namespace servo {
namespace lx = grasp_hexapod_servo_cpp;
namespace core = grasp_hexapod_control_cpp;
using Clock = std::chrono::steady_clock;
using Pose = std::array<double, 9>;
constexpr auto kMaxAge = std::chrono::milliseconds(100);

inline bool permitsSerialWrites(const std::string& ns) {
  return ns.size() > 1 && ns.front() == '/' &&
         (ns + "/").find("/hexapod_sim/") == std::string::npos &&
         (ns + "/").find("/grasp_hexapod_preview/") == std::string::npos;
}

struct Board {
  std::array<std::string, 3> legs;
  int first_id;
  std::array<int, 3> directions;

  static Board forSide(const std::string& side) {
    if (side == "left") return {{"lf", "lm", "lb"}, 1, {1, 1, 1}};
    if (side == "right") return {{"rf", "rm", "rb"}, 10, {1, -1, -1}};
    throw std::invalid_argument("side must be left or right");
  }

  Pose stand() const {
    auto initial = core::makeQStand();
    Pose q{};
    for (int i = 0; i < 9; ++i) {
      q[i] = initial[core::legIndexFromName(legs[i / 3])][i % 3];
    }
    return q;
  }
};

// A board cycle is the feedback clock. Only a complete new batch or a pending
// unload can trigger one between the minimum period and the fallback deadline.
class TargetSchedule {
 public:
  static constexpr auto period = std::chrono::nanoseconds(1000000000LL / 30);
  static constexpr auto relaxed = period + period / 2;

  bool due(Clock::time_point now, bool ready) {
    using namespace std::chrono_literals;
    const auto grid = last_ ? *last_ + period : now;
    if (now < grid) return false;
    if (!deadline_) {
      const bool recent = trigger_ && now - *trigger_ < 500ms;
      deadline_ = recent ? grid + period / 2 : grid;
    }
    if (!ready && now < *deadline_) return false;
    // Preserve the 30 Hz grid only for sub-millisecond wakeup jitter.
    // A late cycle starts a new grid, never a burst of catch-up cycles.
    last_ = now - grid < 1ms ? grid : now;
    if (ready) trigger_ = last_;
    deadline_.reset();
    return true;
  }

 private:
  std::optional<Clock::time_point> last_, trigger_, deadline_;
};

// Each batch needs three distinct fresh messages. Never replay a cached target.
// A power-off message takes priority over later targets in the same cycle.
class Commands {
 public:
  enum class Action { None, Unload, Move };
  explicit Commands(const Board& board) : board_(board) {}

  bool accept(int leg, const std::vector<double>& data, Clock::time_point stamp) {
    if (data.size() != 10 || (data[0] != 0 && data[0] != 1) ||
        !std::all_of(data.begin(), data.end(), [](double q) { return std::isfinite(q); })) {
      clear();
      return false;
    }
    if (data[0] == 0) {
      unload_ = true;
      clear();
      return true;
    }
    const int index = core::legIndexFromName(board_.legs[leg]);
    const auto lower = core::jointLower();
    const auto upper = core::jointUpper();
    for (int j = 0; j < 3; ++j) {
      const double q = data[j + 1];
      if (q < lower[index][j] || q > upper[index][j]) {
        clear();
        return false;
      }
      pose[leg * 3 + j] = q;
    }
    stamps_[leg] = stamp;
    return true;
  }

  bool ready(Clock::time_point now) const {
    return unload_ || std::all_of(stamps_.begin(), stamps_.end(), [now](const auto& stamp) {
      return stamp && *stamp <= now && now - *stamp <= kMaxAge;
    });
  }

  Action take(Clock::time_point now) {
    if (unload_) {
      unload_ = false;
      clear();
      return Action::Unload;
    }
    if (!ready(now)) return Action::None;
    clear();
    return Action::Move;
  }

  void clear() { stamps_.fill(std::nullopt); }
  Pose pose{};

 private:
  Board board_;
  bool unload_ = false;
  std::array<std::optional<Clock::time_point>, 3> stamps_{};
};

struct Gripper {
  static constexpr int id = 99, open = 683, clamp = 840;
  static constexpr int duration_ms = 400, polls = 8;
  enum class Verdict { Reached, InTransit, Restricted };
  bool restricted = false;
  int large = 0;

  Verdict check(int pulse, int goal) {
    const int deviation = std::abs(pulse - goal);
    if (deviation <= 20) {
      large = 0;
      if (goal == open) restricted = false;
      return Verdict::Reached;
    }
    large = goal == clamp && deviation >= 50 ? large + 1 : 0;
    if (large >= 4) {
      restricted = true;
      return Verdict::Restricted;
    }
    return Verdict::InTransit;
  }
};
}  // namespace servo
