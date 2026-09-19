#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <system_error>
#include <vector>

namespace m1_terrain_strategy_switcher {

struct RobotStateSample;

enum class FaultSeverity { kUnknown, kFatal, kError, kWarn };

class SdkEventSink {
 public:
  virtual ~SdkEventSink() = default;
  virtual void OnRobotState(const RobotStateSample& state) = 0;
  virtual void OnFault(FaultSeverity severity, const std::string& message) = 0;
  virtual void OnControlLost() = 0;
  virtual void OnControlAvailable() = 0;
  virtual void OnTakeControlAck(std::uint32_t error_code, const std::string& reason) = 0;
  virtual void OnReleaseControlAck(std::uint32_t error_code, const std::string& reason) = 0;
  virtual void OnStandUpAck() = 0;
  virtual void OnStairAck() = 0;
  virtual void OnSpeedAck(int speed_level) = 0;
};

class ISdkAdapter {
 public:
  virtual ~ISdkAdapter() = default;
  virtual void SetEventSink(SdkEventSink* sink) = 0;
  virtual std::error_code Connect(const std::string& host,
                                  const std::string& port) = 0;
  virtual std::error_code Disconnect() = 0;
  virtual bool IsConnected() const = 0;
  virtual std::error_code StandUp(int timeout_ms) = 0;
  virtual std::error_code Stair(int timeout_ms) = 0;
  virtual std::error_code Gait(int timeout_ms) = 0;
  virtual std::error_code Sand(int timeout_ms) = 0;
  virtual std::error_code SetSpeed(int speed_level, int timeout_ms) = 0;
  virtual std::error_code Move(float left_right, float forward_back, float yaw) = 0;
  virtual std::error_code TakeControl(int timeout_ms) = 0;
  virtual std::error_code ReleaseControl(int timeout_ms) = 0;
  virtual std::string Version() const = 0;
};

class GenisomSdkAdapter final : public ISdkAdapter {
 public:
  GenisomSdkAdapter();
  ~GenisomSdkAdapter() override;
  GenisomSdkAdapter(const GenisomSdkAdapter&) = delete;
  GenisomSdkAdapter& operator=(const GenisomSdkAdapter&) = delete;

  void SetEventSink(SdkEventSink* sink) override;
  std::error_code Connect(const std::string& host, const std::string& port) override;
  std::error_code Disconnect() override;
  bool IsConnected() const override;
  std::error_code StandUp(int timeout_ms) override;
  std::error_code Stair(int timeout_ms) override;
  std::error_code Gait(int timeout_ms) override;
  std::error_code Sand(int timeout_ms) override;
  std::error_code SetSpeed(int speed_level, int timeout_ms) override;
  std::error_code Move(float left_right, float forward_back, float yaw) override;
  std::error_code TakeControl(int timeout_ms) override;
  std::error_code ReleaseControl(int timeout_ms) override;
  std::string Version() const override;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace m1_terrain_strategy_switcher
