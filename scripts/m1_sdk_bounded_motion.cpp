// One SDK-owned stand-up and bounded, straight velocity pulse.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <poll.h>
#include <string>
#include <thread>
#include <unistd.h>

#include "robot_sdk/sdk_client.hpp"

using namespace std::chrono_literals;
using robot_sdk::ConnectionState;
using robot_sdk::CtrlSource;
using robot_sdk::EmergencyStatus;
using robot_sdk::MachineStatus;
using robot_sdk::MotionStatus;

namespace {
std::atomic<bool> stop{false};

void on_signal(int) {
  stop = true;
}

class Status : public robot_sdk::IDataCallback {
 public:
  void OnRobotStateData(const robot_sdk::RobotState& state) override {
    owner = state.control_source;
    machine = state.machine_status;
    motion = state.motion_status;
    software_estop = state.software_emergency_status;
    hardware_estop = state.hardware_emergency_status;
    speed_level = state.speed_level;
    speed_line = state.speed.line;
    speed_angle = state.speed.angle;
    ++state_count;
    last_update_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count();
  }

  bool fresh() const {
    auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
                   .count();
    return now - last_update_ns < 2500000000LL;
  }

  bool ready(MotionStatus required_motion) const {
    return fresh() && owner == CtrlSource::CTRL_SOURCE_SDK &&
           machine == MachineStatus::REMOTE && motion == required_motion &&
           speed_level == robot_sdk::SpeedLevel::SPEED_LEVEL_SLOW &&
           software_estop == EmergencyStatus::EMERGENCY_STATUS_RECOVER &&
           hardware_estop == EmergencyStatus::EMERGENCY_STATUS_RECOVER;
  }

  std::atomic<CtrlSource> owner{CtrlSource::CTRL_SOURCE_UNKNOWN};
  std::atomic<MachineStatus> machine{MachineStatus::UNKNOWN};
  std::atomic<MotionStatus> motion{MotionStatus::MOTION_STATUS_UNKNOWN};
  std::atomic<robot_sdk::SpeedLevel> speed_level{
      robot_sdk::SpeedLevel::SPEED_LEVEL_UNKNOWN};
  std::atomic<EmergencyStatus> software_estop{
      EmergencyStatus::EMERGENCY_STATUS_UNKNOWN};
  std::atomic<EmergencyStatus> hardware_estop{
      EmergencyStatus::EMERGENCY_STATUS_UNKNOWN};
  std::atomic<long long> last_update_ns{0};
  std::atomic<float> speed_line{0.0f};
  std::atomic<float> speed_angle{0.0f};
  std::atomic<unsigned long> state_count{0};
};

template <typename Predicate>
bool wait_until(Predicate predicate, std::chrono::seconds timeout) {
  auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!stop && std::chrono::steady_clock::now() < deadline) {
    if (predicate()) return true;
    std::this_thread::sleep_for(100ms);
  }
  return false;
}

bool stop_requested() {
  pollfd input{STDIN_FILENO, POLLIN, 0};
  if (poll(&input, 1, 0) <= 0) return false;
  if (input.revents & (POLLHUP | POLLERR)) return true;
  if (input.revents & POLLIN) {
    char buffer[32]{};
    auto n = read(STDIN_FILENO, buffer, sizeof(buffer) - 1);
    return n <= 0 || std::string(buffer, n).find("STOP\n") != std::string::npos;
  }
  return false;
}

void zero(robot_sdk::SDKClient& client) {
  std::cout << "ZERO_STREAM" << std::endl;
  for (int i = 0; i < 30; ++i) {
    client.Move(0.0f, 0.0f, 0.0f);
    std::this_thread::sleep_for(100ms);
  }
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 6 || std::string(argv[3]) != "--seconds" ||
      std::string(argv[5]) != "--armed") {
    std::cerr << "usage: m1_sdk_bounded_motion <robot-ip> <port> --seconds <1..20> --armed\n";
    return 2;
  }
  char* end = nullptr;
  long seconds = std::strtol(argv[4], &end, 10);
  if (*argv[4] == '\0' || *end != '\0' || seconds < 1 || seconds > 20) {
    std::cerr << "pulse duration must be 1..20 seconds\n";
    return 2;
  }
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGHUP, on_signal);

  robot_sdk::SDKClient client;
  auto status = std::make_shared<Status>();
  client.SetDataCallback(status);
  auto ec = client.Connect(argv[1], argv[2], true);
  if (ec) {
    std::cerr << "CONNECT_FAILED " << ec.message() << std::endl;
    return 1;
  }
  bool acquired = false;
  bool sent_motion = false;
  int result = 1;
  do {
    if (!wait_until([&] { return status->fresh(); }, 5s)) {
      std::cerr << "NO_SDK_STATE" << std::endl;
      break;
    }
    if (status->machine != MachineStatus::REMOTE ||
        status->software_estop != EmergencyStatus::EMERGENCY_STATUS_RECOVER ||
        status->hardware_estop != EmergencyStatus::EMERGENCY_STATUS_RECOVER) {
      std::cerr << "NOT_REMOTE_OR_ESTOP" << std::endl;
      break;
    }
    ec = client.TakeControl(3000);
    if (ec || !wait_until(
                  [&] { return status->owner == CtrlSource::CTRL_SOURCE_SDK; },
                  4s)) {
      std::cerr << "TAKE_CONTROL_FAILED " << ec.message() << std::endl;
      break;
    }
    acquired = true;
    if (status->motion != MotionStatus::MOTION_STATUS_WALK) {
      if (status->motion != MotionStatus::MOTION_STATUS_LIE_DOWN) {
        std::cerr << "UNEXPECTED_POSTURE" << std::endl;
        break;
      }
      std::cout << "STAND_UP" << std::endl;
      ec = client.StandUp(5000);
      if (ec) {
        std::cerr << "STAND_FAILED " << ec.message() << std::endl;
        break;
      }
    }
    if (!wait_until([&] { return status->ready(MotionStatus::MOTION_STATUS_WALK); },
                    15s)) {
      std::cerr << "WALK_STATE_NOT_REACHED" << std::endl;
      break;
    }
    std::cout << "STANDING" << std::endl;
    sent_motion = true;
    const auto started = std::chrono::steady_clock::now();
    std::cout << "PULSE_START seconds=" << seconds << std::endl;
    auto deadline = started + std::chrono::seconds(seconds);
    auto next_report = started + 1s;
    result = 0;
    while (!stop && std::chrono::steady_clock::now() < deadline) {
      if (stop_requested()) {
        result = 1;
        break;
      }
      if (!status->ready(MotionStatus::MOTION_STATUS_WALK)) {
        std::cerr << "SDK_STATE_LOST" << std::endl;
        result = 1;
        break;
      }
      ec = client.Move(0.0f, 0.1f, 0.0f);
      if (ec) {
        std::cerr << "MOVE_FAILED " << ec.message() << std::endl;
        result = 1;
        break;
      }
      std::this_thread::sleep_for(100ms);
      if (std::chrono::steady_clock::now() >= next_report) {
        std::cout << "SPEED elapsed="
                  << std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - started).count()
                  << " line=" << status->speed_line.load()
                  << " angle=" << status->speed_angle.load()
                  << " state_count=" << status->state_count.load() << std::endl;
        next_report += 1s;
      }
    }
    std::cout << "PULSE_END elapsed="
              << std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - started).count()
              << " result=" << result << std::endl;
    if (stop) result = 1;
  } while (false);

  if (acquired) {
    zero(client);
    ec = client.ReleaseControl(3000);
    if (ec) std::cerr << "RELEASE_FAILED " << ec.message() << std::endl;
  }
  client.Disconnect(true);
  std::cout << "DONE moved_commanded=" << sent_motion << " result=" << result
            << std::endl;
  return result;
}
