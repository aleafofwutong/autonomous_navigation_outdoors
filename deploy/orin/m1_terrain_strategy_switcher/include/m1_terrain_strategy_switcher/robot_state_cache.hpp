#pragma once

#include <chrono>
#include <mutex>

namespace m1_terrain_strategy_switcher {

using SteadyTime = std::chrono::steady_clock::time_point;

enum class ControlSource : int { kUnknown = 0, kApp = 1, kSdk = 2, kOther = 3 };
enum class EmergencyStatus : int { kUnknown = 0, kRecover = 1, kStop = 2 };
enum class SpeedLevel : int { kUnknown = 0, kSlow = 1, kMedium = 2, kHigh = 3 };
enum class MotionStatus : int {
  kUnknown = 0,
  kStandUp = 1,
  kWalk = 2,
  kBalanceStand = 3,
  kLieDown = 4,
  kCrawl = 5,
  kCrawlWalk = 6,
  kLocked = 7,
  kClimb = 8,
  kStair = 9,
  kSlim = 10,
  kGait = 11,
  kDsb = 12,
  kPosControl = 13,
  kSkWalk = 14,
  kSand = 15,
};

struct RobotStateSample {
  ControlSource control_source{ControlSource::kUnknown};
  int machine_status{0};
  MotionStatus motion_status{MotionStatus::kUnknown};
  SpeedLevel speed_level{SpeedLevel::kUnknown};
  EmergencyStatus software_estop{EmergencyStatus::kUnknown};
  EmergencyStatus hardware_estop{EmergencyStatus::kUnknown};
  double speed_line{0.0};
  double speed_translation{0.0};
  double speed_angle{0.0};
};

class RobotStateCache {
 public:
  void Update(const RobotStateSample& state, SteadyTime received_at);
  RobotStateSample Get() const;
  bool HasState() const;
  bool IsFresh(SteadyTime now, double timeout_s) const;
  SteadyTime ReceivedAt() const;

 private:
  mutable std::mutex mutex_;
  RobotStateSample state_;
  SteadyTime received_at_{};
  bool has_state_{false};
};

}  // namespace m1_terrain_strategy_switcher
