#pragma once

#include <mutex>
#include <string>
#include <system_error>
#include <vector>

#include "m1_terrain_strategy_switcher/sdk_adapter.hpp"

namespace m1_terrain_strategy_switcher {

class FakeSdkAdapter final : public ISdkAdapter {
 public:
  struct MoveCall { float left_right; float forward_back; float yaw; };

  void SetEventSink(SdkEventSink* value) override { sink = value; }
  std::error_code Connect(const std::string&, const std::string&) override {
    connected = true;
    return connect_error;
  }
  std::error_code Disconnect() override { connected = false; return {}; }
  bool IsConnected() const override { return connected; }
  std::error_code StandUp(int) override { ++stand_up_calls; return stand_up_error; }
  std::error_code Stair(int) override { ++stair_calls; return stair_error; }
  std::error_code Gait(int) override { ++gait_calls; return {}; }
  std::error_code Sand(int) override { ++sand_calls; return {}; }
  std::error_code SetSpeed(int level, int) override {
    ++set_speed_calls;
    last_speed_level = level;
    return set_speed_error;
  }
  std::error_code Move(float left_right, float forward_back, float yaw) override {
    std::lock_guard<std::mutex> lock(move_mutex);
    moves.push_back({left_right, forward_back, yaw});
    return move_error;
  }
  std::error_code TakeControl(int) override { ++take_control_calls; return {}; }
  std::error_code ReleaseControl(int) override { ++release_control_calls; return {}; }
  std::string Version() const override { return "fake"; }

  std::size_t MoveCount() const {
    std::lock_guard<std::mutex> lock(move_mutex);
    return moves.size();
  }
  MoveCall LastMove() const {
    std::lock_guard<std::mutex> lock(move_mutex);
    return moves.empty() ? MoveCall{} : moves.back();
  }
  std::size_t NonzeroMoveCount() const {
    std::lock_guard<std::mutex> lock(move_mutex);
    std::size_t count = 0;
    for (const auto& move : moves) {
      if (move.left_right != 0.0F || move.forward_back != 0.0F || move.yaw != 0.0F) ++count;
    }
    return count;
  }

  SdkEventSink* sink{nullptr};
  bool connected{true};
  int stand_up_calls{0};
  int stair_calls{0};
  int gait_calls{0};
  int sand_calls{0};
  int set_speed_calls{0};
  int take_control_calls{0};
  int release_control_calls{0};
  int last_speed_level{0};
  std::error_code connect_error;
  std::error_code stand_up_error;
  std::error_code stair_error;
  std::error_code set_speed_error;
  std::error_code move_error;
  mutable std::mutex move_mutex;
  std::vector<MoveCall> moves;
};

}  // namespace m1_terrain_strategy_switcher
