#include "m1_terrain_strategy_switcher/move_arbiter.hpp"

#include <algorithm>
#include <cmath>

namespace m1_terrain_strategy_switcher {

MoveArbiter::MoveArbiter(double command_timeout_s) : timeout_s_(command_timeout_s) {}

void MoveArbiter::UpdateCommand(const NormalizedMove& command, SteadyTime received_at) {
  std::lock_guard<std::mutex> lock(mutex_);
  command_ = {Clamp(command.left_right), Clamp(command.forward_back), Clamp(command.yaw)};
  received_at_ = received_at;
  has_command_ = true;
}

bool MoveArbiter::CommandFresh(SteadyTime now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return has_command_ && std::chrono::duration<double>(now - received_at_).count() <= timeout_s_;
}

MoveDecision MoveArbiter::Decide(SteadyTime now, bool dry_run, bool armed,
                                 bool connected_and_authorized, bool safety_gates_ok,
                                 bool active_motion_state, double scale) const {
  MoveDecision result;
  std::lock_guard<std::mutex> lock(mutex_);
  if (has_command_) result.command_age_ms =
      std::chrono::duration<double, std::milli>(now - received_at_).count();
  if (dry_run) {
    result.reason = "DRY_RUN_NO_SDK_MOVE";
    return result;
  }
  if (!connected_and_authorized) {
    result.reason = "NO_CONNECTED_SDK_CONTROL";
    return result;
  }
  result.dispatch = true;
  if (!armed || !safety_gates_ok || !active_motion_state) {
    result.reason = "ZERO_SAFETY_OR_TRANSITION";
    return result;
  }
  if (!has_command_ || std::chrono::duration<double>(now - received_at_).count() > timeout_s_) {
    result.reason = "ZERO_CMD_STALE";
    return result;
  }
  result.command.left_right = Clamp(command_.left_right * static_cast<float>(scale));
  result.command.forward_back = Clamp(command_.forward_back * static_cast<float>(scale));
  result.command.yaw = Clamp(command_.yaw * static_cast<float>(scale));
  result.nonzero = std::abs(result.command.left_right) > 1e-6F ||
                   std::abs(result.command.forward_back) > 1e-6F ||
                   std::abs(result.command.yaw) > 1e-6F;
  result.reason = result.nonzero ? "SCALED_ACTIVE_COMMAND" : "ZERO_UPSTREAM_COMMAND";
  return result;
}

std::error_code MoveArbiter::Dispatch(ISdkAdapter& sdk, const MoveDecision& decision) {
  if (!decision.dispatch) return {};
  return sdk.Move(decision.command.left_right, decision.command.forward_back,
                  decision.command.yaw);
}

NormalizedMove MoveArbiter::LastCommand() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return command_;
}

float MoveArbiter::Clamp(float value) { return std::max(-1.0F, std::min(1.0F, value)); }

}  // namespace m1_terrain_strategy_switcher
