#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "m1_terrain_runtime_interfaces/msg/terrain_monitor_state.hpp"
#include "m1_terrain_strategy_switcher/msg/strategy_state.hpp"
#include "m1_terrain_strategy_switcher/sdk_adapter.hpp"
#include "m1_terrain_strategy_switcher/strategy_supervisor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace m1_terrain_strategy_switcher {
namespace {

int MachineStatusFromName(const std::string& name) {
  static const std::vector<std::string> names = {
      "UNKNOWN", "IDLE", "REMOTE", "OTA", "RECHARGE", "MAPPING", "NAVIGATION",
      "SAFETY", "SELFTEST", "SOFT_SHUTDOWN", "SILENCE", "FOLLOW", "TRACK", "UNDOCK",
      "DOCK_CALIBRATION", "ESTOP", "FALL", "LOCAL_REMOTE", "LOW_LEVEL"};
  const auto it = std::find(names.begin(), names.end(), name);
  if (it == names.end()) throw std::invalid_argument("unknown machine status: " + name);
  return static_cast<int>(std::distance(names.begin(), it));
}

SpeedLevel SpeedLevelFromName(const std::string& name) {
  if (name == "SLOW") return SpeedLevel::kSlow;
  if (name == "MEDIUM") return SpeedLevel::kMedium;
  if (name == "HIGH") return SpeedLevel::kHigh;
  throw std::invalid_argument("speed.required_level must be SLOW, MEDIUM, or HIGH");
}

Terrain TerrainFromValue(std::uint8_t value) {
  if (value <= static_cast<std::uint8_t>(Terrain::kStair)) return static_cast<Terrain>(value);
  return Terrain::kUnknown;
}

diagnostic_msgs::msg::KeyValue KeyValue(std::string key, std::string value) {
  diagnostic_msgs::msg::KeyValue out;
  out.key = std::move(key);
  out.value = std::move(value);
  return out;
}

}  // namespace

class StrategyNode final : public rclcpp::Node {
 public:
  StrategyNode() : Node("terrain_strategy_switcher"), sdk_(std::make_unique<GenisomSdkAdapter>()) {
    const auto config = LoadConfig();
    dry_run_ = config.dry_run;
    host_ = declare_parameter<std::string>("sdk.host", "192.168.168.168");
    port_ = declare_parameter<int>("sdk.port", 8082);
    const bool auto_connect = declare_parameter<bool>("sdk.auto_connect", true);
    const bool auto_take_control = declare_parameter<bool>("sdk.auto_take_control", false);
    if (auto_take_control) {
      throw std::invalid_argument("sdk.auto_take_control=true is forbidden in V0.1");
    }
    supervisor_ = std::make_unique<StrategySupervisor>(*sdk_, config);

    state_pub_ = create_publisher<msg::StrategyState>("/terrain_strategy/state", 10);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    terrain_sub_ = create_subscription<m1_terrain_runtime_interfaces::msg::TerrainMonitorState>(
        "/terrain/validated_state", 10,
        [this](const m1_terrain_runtime_interfaces::msg::TerrainMonitorState& msg) {
          TerrainSample sample;
          sample.validated_terrain = TerrainFromValue(msg.validated_terrain);
          sample.raw_terrain = TerrainFromValue(msg.raw_terrain);
          sample.confidence = msg.raw_confidence;
          sample.health_state = msg.health_state;
          sample.validation_reason = msg.validation_reason;
          sample.first_edge_distance = msg.first_edge_distance;
          sample.stair_score = msg.stair_score;
          sample.stair_edge_count = msg.stair_edge_count;
          supervisor_->UpdateTerrain(sample, std::chrono::steady_clock::now());
        });
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/terrain_strategy/cmd_move_norm", rclcpp::QoS(1),
        [this](const geometry_msgs::msg::Twist& msg) {
          supervisor_->UpdateMoveCommand(
              {static_cast<float>(msg.linear.y), static_cast<float>(msg.linear.x),
               static_cast<float>(msg.angular.z)},
              std::chrono::steady_clock::now());
          supervisor_->MoveTick(std::chrono::steady_clock::now());
        });

    arm_service_ = create_service<std_srvs::srv::SetBool>(
        "/terrain_strategy/arm",
        [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
               std_srvs::srv::SetBool::Response::SharedPtr response) {
          std::string reason;
          response->success = supervisor_->Arm(request->data, std::chrono::steady_clock::now(),
                                               &reason);
          response->message = reason;
        });
    reset_fault_service_ = create_service<std_srvs::srv::Trigger>(
        "/terrain_strategy/reset_fault",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::string reason;
          response->success = supervisor_->ResetFault(std::chrono::steady_clock::now(), &reason);
          response->message = reason;
        });
    take_control_service_ = create_service<std_srvs::srv::Trigger>(
        "/terrain_strategy/take_control",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          if (dry_run_) {
            response->success = true;
            response->message = "dry-run: control request not sent";
            return;
          }
          const auto error = supervisor_->TakeControl();
          response->success = !error;
          response->message = error ? error.message() : "TakeControl sent; verify RobotState";
        });
    release_control_service_ = create_service<std_srvs::srv::Trigger>(
        "/terrain_strategy/release_control",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          if (dry_run_) {
            response->success = true;
            response->message = "dry-run: control release not sent";
            return;
          }
          const auto error = supervisor_->ReleaseControl(std::chrono::steady_clock::now());
          response->success = !error;
          response->message = error ? error.message() : "disarmed, zero sent, ReleaseControl sent";
        });

    supervisor_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
      supervisor_->Tick(std::chrono::steady_clock::now());
    });
    move_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / config.move_rate_hz)),
        [this] { supervisor_->MoveTick(std::chrono::steady_clock::now()); });
    state_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { PublishState(); });

    if (auto_connect) {
      const auto error = sdk_->Connect(host_, std::to_string(port_));
      if (error) RCLCPP_ERROR(get_logger(), "SDK Connect enqueue failed: %s", error.message().c_str());
      else RCLCPP_WARN(get_logger(),
                       "SDK connection started (v%s). Connect may participate in control arbitration; "
                       "dry_run only suppresses control commands.", sdk_->Version().c_str());
    }
    RCLCPP_INFO(get_logger(), "strategy switcher started: dry_run=%s, armed=false",
                dry_run_ ? "true" : "false");
  }

  ~StrategyNode() override {
    if (supervisor_) supervisor_->Shutdown(std::chrono::steady_clock::now());
  }

 private:
  StrategyConfig LoadConfig() {
    StrategyConfig c;
    c.dry_run = declare_parameter<bool>("runtime.dry_run", true);
    c.move_rate_hz = declare_parameter<double>("runtime.move_rate_hz", 20.0);
    c.command_timeout_s = declare_parameter<double>("input.cmd_timeout_s", 0.30);
    c.robot_state_stale_timeout_s =
        declare_parameter<double>("runtime.robot_state_stale_timeout_s", 2.5);
    c.terrain.min_confidence = declare_parameter<double>("terrain.min_confidence", 0.75);
    c.terrain.stair_entry_debounce_s =
        declare_parameter<double>("stair_entry.debounce_s", 0.50);
    c.terrain.stair_exit_debounce_s = declare_parameter<double>("stair_exit.debounce_s", 1.50);
    c.terrain.stale_timeout_s = declare_parameter<double>("input.terrain_timeout_s", 0.50);
    c.terrain.stair_trigger_distance_m =
        declare_parameter<double>("stair_entry.trigger_distance_m", 1.00);
    c.terrain.flat_scale = declare_parameter<double>("move_scale.flat", 0.60);
    c.terrain.cobblestone_scale = declare_parameter<double>("move_scale.cobblestone", 0.20);
    c.terrain.stair_scale = declare_parameter<double>("move_scale.stair", 0.15);
    c.terrain.unknown_scale = declare_parameter<double>("move_scale.unknown", 0.60);
    c.enforce_speed_level = declare_parameter<bool>("speed.enforce_level", true);
    c.required_speed_level = SpeedLevelFromName(
        declare_parameter<std::string>("speed.required_level", "SLOW"));
    c.speed_set_timeout_ms = declare_parameter<int>("speed.set_timeout_ms", 2000);
    c.zero_line_threshold = declare_parameter<double>("transition.zero_line_threshold", 0.05);
    c.zero_translation_threshold =
        declare_parameter<double>("transition.zero_translation_threshold", 0.05);
    c.zero_angle_threshold = declare_parameter<double>("transition.zero_angle_threshold", 0.10);
    c.zero_speed_required_samples =
        declare_parameter<int>("transition.zero_speed_required_samples", 2);
    c.stop_timeout_s = declare_parameter<double>("transition.stop_timeout_s", 5.0);
    c.posture_send_timeout_ms =
        declare_parameter<int>("transition.posture_send_timeout_ms", 2000);
    c.posture_ack_timeout_s =
        declare_parameter<double>("transition.posture_ack_timeout_s", 2.0);
    c.motion_status_timeout_s =
        declare_parameter<double>("transition.motion_status_timeout_s", 8.0);
    c.posture_confirm_samples =
        declare_parameter<int>("transition.posture_confirm_samples", 2);
    c.minimum_posture_command_interval_s =
        declare_parameter<double>("transition.minimum_posture_command_interval_s", 3.0);
    c.accept_state_without_ack =
        declare_parameter<bool>("transition.accept_state_without_ack", false);
    c.auto_stand_from_nonwalking =
        declare_parameter<bool>("safety.auto_stand_from_nonwalking", false);
    const auto fault_levels = declare_parameter<std::vector<std::string>>(
        "safety.block_on_fault_levels", {"FatalError", "Error"});
    for (const auto& level : fault_levels) {
      if (level != "FatalError" && level != "Error") {
        throw std::invalid_argument("unsupported safety.block_on_fault_levels entry: " + level);
      }
    }
    c.allow_unvalidated_primitives =
        declare_parameter<bool>("experimental.allow_unvalidated_primitives", false);
    // REMOTE(2) is the machine status measured during the 2026-09-17 gated
    // StandUp and 13-posture tour (SDK v0.2.2, RK3588 v0.3.3, zero faults).
    // SAFETY stays excluded until its root cause is identified.
    const auto allowed = declare_parameter<std::vector<std::string>>(
        "safety.allowed_machine_status", std::vector<std::string>{"REMOTE"});
    for (const auto& name : allowed) c.allowed_machine_status.insert(MachineStatusFromName(name));
    StrategySupervisor::ValidateConfig(c);
    return c;
  }

  void PublishState() {
    const auto snapshot = supervisor_->Snapshot(std::chrono::steady_clock::now());
    if (snapshot.control_event != last_control_event_) {
      last_control_event_ = snapshot.control_event;
      RCLCPP_WARN(get_logger(), "Control event: %s", last_control_event_.c_str());
    }
    msg::StrategyState message;
    message.header.stamp = now();
    message.header.frame_id = "base_link";
    message.dry_run = snapshot.dry_run;
    message.armed = snapshot.armed;
    message.connected = snapshot.connected;
    message.raw_terrain = static_cast<std::uint8_t>(snapshot.raw_terrain);
    message.validated_terrain = static_cast<std::uint8_t>(snapshot.validated_terrain);
    message.stable_terrain = static_cast<std::uint8_t>(snapshot.stable_terrain);
    message.terrain_confidence = snapshot.terrain_confidence;
    message.stair_distance_m = snapshot.terrain_distance;
    message.stair_score = snapshot.stair_score;
    message.stair_edge_count = snapshot.stair_edge_count;
    message.stair_entry_timer_s = static_cast<float>(snapshot.stair_entry_timer_s);
    message.stair_exit_timer_s = static_cast<float>(snapshot.stair_exit_timer_s);
    message.health_state = snapshot.health_state;
    message.fsm_state = SupervisorStateName(snapshot.supervisor_state);
    message.desired_primitive = PrimitiveName(snapshot.target_primitive);
    message.control_source = static_cast<int>(snapshot.robot.control_source);
    message.machine_status = snapshot.robot.machine_status;
    message.current_motion_status = static_cast<int>(snapshot.robot.motion_status);
    message.speed_level = static_cast<int>(snapshot.robot.speed_level);
    message.speed_line_mps = snapshot.speed_line;
    message.speed_translation_mps = snapshot.speed_translation;
    message.speed_angle_radps = snapshot.speed_angle;
    message.expected_motion_status = MotionStatusName(snapshot.expected_motion_status);
    message.software_estop_ok = snapshot.software_estop_ok;
    message.hardware_estop_ok = snapshot.hardware_estop_ok;
    message.robot_state_fresh = snapshot.robot_state_fresh;
    message.terrain_state_fresh = snapshot.terrain_state_fresh;
    message.upstream_cmd_fresh = snapshot.upstream_cmd_fresh;
    message.control_ok = snapshot.control_ok;
    message.machine_status_allowed = snapshot.machine_status_allowed;
    message.fault_latched = snapshot.fault_latched;
    message.current_move_scale = snapshot.active_move_scale;
    message.move_dispatch_requested = snapshot.move_decision.dispatch;
    message.move_forward_back = snapshot.move_decision.command.forward_back;
    message.move_left_right = snapshot.move_decision.command.left_right;
    message.move_yaw = snapshot.move_decision.command.yaw;
    message.move_reason = snapshot.move_decision.reason;
    message.move_command_age_ms = snapshot.move_decision.command_age_ms;
    message.posture_command_in_flight = snapshot.posture_command_in_flight;
    message.posture_ack_received = snapshot.posture_ack_received;
    message.last_command = snapshot.last_command;
    message.block_reason = snapshot.block_reason;
    message.status = snapshot.status;
    message.control_event = snapshot.control_event;
    message.control_event_age_s = snapshot.control_event_age_s;
    message.control_lost_count = snapshot.control_lost_count;
    state_pub_->publish(message);

    diagnostic_msgs::msg::DiagnosticArray diagnostics;
    diagnostics.header = message.header;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "m1_terrain_strategy_switcher/supervisor";
    status.hardware_id = "m1-highlevel-sdk";
    if (snapshot.fault_latched) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = snapshot.block_reason;
    } else if (snapshot.supervisor_state == SupervisorState::kActiveWalk ||
               snapshot.supervisor_state == SupervisorState::kActiveStair) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = snapshot.status;
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = snapshot.block_reason.empty() ? snapshot.status : snapshot.block_reason;
    }
    status.values = {
        KeyValue("connection", snapshot.connected ? "connected" : "disconnected"),
        KeyValue("control_authority", snapshot.control_ok ? "SDK" : "not SDK"),
        KeyValue("robot_state_fresh", snapshot.robot_state_fresh ? "true" : "false"),
        KeyValue("machine_status", std::to_string(snapshot.robot.machine_status)),
        KeyValue("motion_status", MotionStatusName(snapshot.robot.motion_status)),
        KeyValue("terrain", TerrainName(snapshot.stable_terrain)),
        KeyValue("armed", snapshot.armed ? "true" : "false"),
        KeyValue("dry_run", snapshot.dry_run ? "true" : "false"),
        KeyValue("fault_latched", snapshot.fault_latched ? "true" : "false"),
        KeyValue("fsm", SupervisorStateName(snapshot.supervisor_state))};
    diagnostics.status.push_back(std::move(status));
    diagnostics_pub_->publish(diagnostics);
  }

  std::unique_ptr<GenisomSdkAdapter> sdk_;
  std::unique_ptr<StrategySupervisor> supervisor_;
  bool dry_run_{true};
  std::string last_control_event_;
  std::string host_;
  int port_{8082};
  rclcpp::Publisher<msg::StrategyState>::SharedPtr state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::Subscription<m1_terrain_runtime_interfaces::msg::TerrainMonitorState>::SharedPtr terrain_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr arm_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_fault_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr take_control_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_control_service_;
  rclcpp::TimerBase::SharedPtr supervisor_timer_;
  rclcpp::TimerBase::SharedPtr move_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace m1_terrain_strategy_switcher

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<m1_terrain_strategy_switcher::StrategyNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("terrain_strategy_switcher"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
