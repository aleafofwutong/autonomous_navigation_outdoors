#include "m1_terrain_strategy_switcher/sdk_adapter.hpp"

#include <mutex>
#include <utility>

#include "m1_terrain_strategy_switcher/robot_state_cache.hpp"
#include "robot_sdk/sdk_callback.hpp"
#include "robot_sdk/sdk_client.hpp"
#include "robot_sdk/sdk_type.hpp"

namespace m1_terrain_strategy_switcher {

class GenisomSdkAdapter::Impl {
 public:
  class DataCallbacks final : public robot_sdk::IDataCallback {
   public:
    explicit DataCallbacks(Impl& owner) : owner_(owner) {}
    void OnRobotStateData(const robot_sdk::RobotState& state) override {
      RobotStateSample sample;
      sample.control_source = static_cast<ControlSource>(state.control_source);
      sample.machine_status = static_cast<int>(state.machine_status);
      sample.motion_status = static_cast<MotionStatus>(state.motion_status);
      sample.speed_level = static_cast<SpeedLevel>(state.speed_level);
      sample.software_estop = static_cast<EmergencyStatus>(state.software_emergency_status);
      sample.hardware_estop = static_cast<EmergencyStatus>(state.hardware_emergency_status);
      sample.speed_line = state.speed.line;
      sample.speed_translation = state.speed.translation;
      sample.speed_angle = state.speed.angle;
      owner_.WithSink([&sample](SdkEventSink& sink) { sink.OnRobotState(sample); });
    }
    void OnFaultData(const robot_sdk::FaultDatas& faults) override {
      for (const auto& fault : faults) {
        FaultSeverity severity = FaultSeverity::kUnknown;
        if (fault.level == robot_sdk::FaultLevel::FatalError) severity = FaultSeverity::kFatal;
        else if (fault.level == robot_sdk::FaultLevel::Error) severity = FaultSeverity::kError;
        else if (fault.level == robot_sdk::FaultLevel::Warn) severity = FaultSeverity::kWarn;
        owner_.WithSink([severity, &fault](SdkEventSink& sink) {
          sink.OnFault(severity, fault.message);
        });
      }
    }
    void OnControlLost(const robot_sdk::ControlLostInfo&) override {
      owner_.WithSink([](SdkEventSink& sink) { sink.OnControlLost(); });
    }
    void OnControlAvailable(const robot_sdk::ControlAvailableInfo&) override {
      owner_.WithSink([](SdkEventSink& sink) { sink.OnControlAvailable(); });
    }

   private:
    Impl& owner_;
  };

  class ControlCallbacks final : public robot_sdk::IControlCallback {
   public:
    explicit ControlCallbacks(Impl& owner) : owner_(owner) {}
    void OnStandUp() override {
      owner_.WithSink([](SdkEventSink& sink) { sink.OnStandUpAck(); });
    }
    void OnStair() override {
      owner_.WithSink([](SdkEventSink& sink) { sink.OnStairAck(); });
    }
    void OnSpeed(int level) override {
      owner_.WithSink([level](SdkEventSink& sink) { sink.OnSpeedAck(level); });
    }
    void OnTakeControlAck(const robot_sdk::TakeControlAck& ack) override {
      owner_.WithSink([&ack](SdkEventSink& sink) {
        sink.OnTakeControlAck(ack.error_code, ack.reason);
      });
    }
    void OnReleaseControlAck(const robot_sdk::ReleaseControlAck& ack) override {
      owner_.WithSink([&ack](SdkEventSink& sink) {
        sink.OnReleaseControlAck(ack.error_code, ack.reason);
      });
    }

   private:
    Impl& owner_;
  };

  Impl() : data_callbacks(std::make_shared<DataCallbacks>(*this)),
           control_callbacks(std::make_shared<ControlCallbacks>(*this)) {
    client.SetDataCallback(data_callbacks);
    client.SetControlCallback(control_callbacks);
  }

  template <typename Callback>
  void WithSink(Callback&& callback) {
    std::lock_guard<std::mutex> lock(sink_mutex);
    if (sink != nullptr) callback(*sink);
  }

  robot_sdk::SDKClient client;
  std::shared_ptr<DataCallbacks> data_callbacks;
  std::shared_ptr<ControlCallbacks> control_callbacks;
  mutable std::mutex sink_mutex;
  SdkEventSink* sink{nullptr};
};

GenisomSdkAdapter::GenisomSdkAdapter() : impl_(std::make_unique<Impl>()) {}
GenisomSdkAdapter::~GenisomSdkAdapter() = default;

void GenisomSdkAdapter::SetEventSink(SdkEventSink* sink) {
  std::lock_guard<std::mutex> lock(impl_->sink_mutex);
  impl_->sink = sink;
}

std::error_code GenisomSdkAdapter::Connect(const std::string& host, const std::string& port) {
  return impl_->client.Connect(host, port, false);
}

std::error_code GenisomSdkAdapter::Disconnect() { return impl_->client.Disconnect(false); }
bool GenisomSdkAdapter::IsConnected() const { return impl_->client.IsConnected(); }
std::error_code GenisomSdkAdapter::StandUp(int timeout_ms) {
  return impl_->client.StandUp(timeout_ms);
}
std::error_code GenisomSdkAdapter::Stair(int timeout_ms) {
  return impl_->client.Stair(timeout_ms);
}
std::error_code GenisomSdkAdapter::Gait(int timeout_ms) {
  return impl_->client.Gait(timeout_ms);
}
std::error_code GenisomSdkAdapter::Sand(int timeout_ms) {
  return impl_->client.Sand(timeout_ms);
}
std::error_code GenisomSdkAdapter::SetSpeed(int level, int timeout_ms) {
  return impl_->client.SetSpeed(level, timeout_ms);
}
std::error_code GenisomSdkAdapter::Move(float left_right, float forward_back, float yaw) {
  return impl_->client.Move(left_right, forward_back, yaw);
}
std::error_code GenisomSdkAdapter::TakeControl(int timeout_ms) {
  return impl_->client.TakeControl(timeout_ms);
}
std::error_code GenisomSdkAdapter::ReleaseControl(int timeout_ms) {
  return impl_->client.ReleaseControl(timeout_ms);
}
std::string GenisomSdkAdapter::Version() const { return impl_->client.Version(); }

}  // namespace m1_terrain_strategy_switcher
