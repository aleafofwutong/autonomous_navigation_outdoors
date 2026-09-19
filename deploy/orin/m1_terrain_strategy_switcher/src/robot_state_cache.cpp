#include "m1_terrain_strategy_switcher/robot_state_cache.hpp"

namespace m1_terrain_strategy_switcher {

void RobotStateCache::Update(const RobotStateSample& state, SteadyTime received_at) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = state;
  received_at_ = received_at;
  has_state_ = true;
}

RobotStateSample RobotStateCache::Get() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

bool RobotStateCache::HasState() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return has_state_;
}

bool RobotStateCache::IsFresh(SteadyTime now, double timeout_s) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return has_state_ && std::chrono::duration<double>(now - received_at_).count() <= timeout_s;
}

SteadyTime RobotStateCache::ReceivedAt() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return received_at_;
}

}  // namespace m1_terrain_strategy_switcher
