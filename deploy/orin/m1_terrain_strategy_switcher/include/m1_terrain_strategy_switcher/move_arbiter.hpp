#pragma once

#include <mutex>
#include <string>

#include "m1_terrain_strategy_switcher/robot_state_cache.hpp"
#include "m1_terrain_strategy_switcher/sdk_adapter.hpp"

namespace m1_terrain_strategy_switcher {

struct NormalizedMove {
  float left_right{0.0F};
  float forward_back{0.0F};
  float yaw{0.0F};
};

struct MoveDecision {
  bool dispatch{false};
  bool nonzero{false};
  NormalizedMove command;
  std::string reason;
  double command_age_ms{-1.0};
};

class MoveArbiter {
 public:
  explicit MoveArbiter(double command_timeout_s = 0.30);
  void UpdateCommand(const NormalizedMove& command, SteadyTime received_at);
  bool CommandFresh(SteadyTime now) const;
  MoveDecision Decide(SteadyTime now, bool dry_run, bool armed,
                      bool connected_and_authorized, bool safety_gates_ok,
                      bool active_motion_state, double scale) const;
  std::error_code Dispatch(ISdkAdapter& sdk, const MoveDecision& decision);
  NormalizedMove LastCommand() const;

 private:
  static float Clamp(float value);
  mutable std::mutex mutex_;
  NormalizedMove command_;
  SteadyTime received_at_{};
  bool has_command_{false};
  double timeout_s_;
};

}  // namespace m1_terrain_strategy_switcher
