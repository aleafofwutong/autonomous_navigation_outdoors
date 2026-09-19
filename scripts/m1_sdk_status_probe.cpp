#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include "robot_sdk/sdk_client.hpp"

class RobotStatus : public robot_sdk::IDataCallback {
 public:
  void OnRobotStateData(const robot_sdk::RobotState& state) override {
    received = true;
    std::cout << "owner=" << static_cast<int>(state.control_source)
              << " machine=" << static_cast<int>(state.machine_status)
              << " motion=" << static_cast<int>(state.motion_status)
              << " speed_level=" << static_cast<int>(state.speed_level)
              << " avoidance=" << state.obstacle_avoidance
              << " speed_line=" << state.speed.line
              << " speed_angle=" << state.speed.angle
              << " software_estop="
              << static_cast<int>(state.software_emergency_status)
              << " hardware_estop="
              << static_cast<int>(state.hardware_emergency_status)
              << std::endl;
  }

  std::atomic<bool> received{false};
};

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: m1_sdk_status_probe <robot-ip> <port>\n";
    return 2;
  }
  robot_sdk::SDKClient client;
  auto status = std::make_shared<RobotStatus>();
  client.SetDataCallback(status);
  std::cout << "SDK version=" << client.Version() << std::endl;
  auto error = client.Connect(argv[1], argv[2], true);
  if (error) {
    std::cerr << "connect: " << error.message() << std::endl;
    return 1;
  }
  std::this_thread::sleep_for(std::chrono::seconds(4));
  error = client.Disconnect(true);
  if (error) std::cerr << "disconnect: " << error.message() << std::endl;
  return status->received ? 0 : 3;
}
