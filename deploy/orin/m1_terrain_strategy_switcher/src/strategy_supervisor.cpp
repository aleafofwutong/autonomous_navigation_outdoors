#include "m1_terrain_strategy_switcher/strategy_supervisor.hpp"

#include <cmath>
#include <stdexcept>

namespace m1_terrain_strategy_switcher {
namespace {
double AgeSeconds(SteadyTime now, SteadyTime then) {
  return std::chrono::duration<double>(now - then).count();
}
}  // namespace

StrategySupervisor::StrategySupervisor(ISdkAdapter& sdk, StrategyConfig config)
    : sdk_(sdk), config_(std::move(config)), terrain_policy_(config_.terrain),
      move_arbiter_(config_.command_timeout_s) {
  ValidateConfig(config_);
  sdk_.SetEventSink(this);
  worker_ = std::thread(&StrategySupervisor::WorkerLoop, this);
}

StrategySupervisor::~StrategySupervisor() {
  sdk_.SetEventSink(nullptr);
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_stop_ = true;
  }
  worker_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
}

void StrategySupervisor::ValidateConfig(const StrategyConfig& c) {
  auto positive = [](double value, const char* name) {
    if (!(value > 0.0) || !std::isfinite(value)) throw std::invalid_argument(name);
  };
  positive(c.move_rate_hz, "runtime.move_rate_hz must be > 0");
  positive(c.command_timeout_s, "runtime.cmd_timeout_s must be > 0");
  positive(c.robot_state_stale_timeout_s, "runtime.robot_state_stale_timeout_s must be > 0");
  if (c.terrain.min_confidence < 0.0 || c.terrain.min_confidence > 1.0)
    throw std::invalid_argument("terrain.min_confidence must be in [0,1]");
  positive(c.terrain.stair_entry_debounce_s, "stair_entry.debounce_s must be > 0");
  positive(c.terrain.stair_exit_debounce_s, "stair_exit.debounce_s must be > 0");
  positive(c.terrain.stale_timeout_s, "terrain.stale_timeout_s must be > 0");
  positive(c.terrain.stair_trigger_distance_m,
           "stair_entry.trigger_distance_m must be > 0");
  for (const double scale : {c.terrain.flat_scale, c.terrain.cobblestone_scale,
                             c.terrain.stair_scale, c.terrain.unknown_scale}) {
    if (scale < 0.0 || scale > 1.0 || !std::isfinite(scale))
      throw std::invalid_argument("move scales must be finite and in [0,1]");
  }
  if (c.zero_speed_required_samples < 1 || c.posture_confirm_samples < 1)
    throw std::invalid_argument("confirmation sample counts must be >= 1");
  positive(c.stop_timeout_s, "switch.stop_timeout_s must be > 0");
  positive(c.posture_ack_timeout_s, "switch.posture_ack_timeout_s must be > 0");
  positive(c.motion_status_timeout_s, "switch.motion_status_timeout_s must be > 0");
  positive(c.minimum_posture_command_interval_s,
           "switch.minimum_posture_command_interval_s must be > 0");
  if (c.speed_set_timeout_ms <= 0 || c.posture_send_timeout_ms <= 0)
    throw std::invalid_argument("SDK synchronous timeouts must be > 0");
}

void StrategySupervisor::UpdateRobotState(const RobotStateSample& state, SteadyTime now) {
  robot_cache_.Update(state, now);
  std::lock_guard<std::mutex> lock(mutex_);
  if (state.control_source != ControlSource::kSdk) {
    if (!control_lost_ && armed_) {
      ++control_lost_count_;
      control_event_ = "ROBOT_STATE_CONTROL_LOST: source=" +
                       std::to_string(static_cast<int>(state.control_source));
      control_event_at_ = now;
    }
    control_lost_ = true;
    armed_ = false;
    block_reason_ = "CONTROL_SOURCE_NOT_SDK";
  } else {
    control_lost_ = false;
  }
  if (state_ == SupervisorState::kStopping) {
    zero_speed_samples_ = IsZeroSpeedLocked() ? zero_speed_samples_ + 1 : 0;
  }
  if (state_ == SupervisorState::kWaitingPostureAck ||
      state_ == SupervisorState::kWaitingMotionStatus) {
    motion_confirm_samples_ = state.motion_status == expected_motion_
                                  ? motion_confirm_samples_ + 1
                                  : 0;
  }
}

void StrategySupervisor::UpdateTerrain(const TerrainSample& sample, SteadyTime now) {
  std::lock_guard<std::mutex> lock(mutex_);
  terrain_policy_.Update(sample, now);
}

void StrategySupervisor::UpdateMoveCommand(const NormalizedMove& command, SteadyTime now) {
  move_arbiter_.UpdateCommand(command, now);
}

void StrategySupervisor::Tick(SteadyTime now) {
  std::lock_guard<std::mutex> lock(mutex_);
  terrain_policy_.Tick(now);
  UpdatePolicyStatusLocked(now);
  if (fault_latched_) {
    state_ = SupervisorState::kFaultLatched;
    return;
  }
  if (!sdk_.IsConnected()) {
    armed_ = false;  // reconnect never silently restores movement authorization
    // Dry-run observer mode: keep publishing terrain-intent status while
    // disconnected (e.g. offline bag replay); dry_run independently blocks
    // every SDK write, so computing intent here is observation-only.
    state_ = SupervisorState::kDisconnected;
    block_reason_ = "SDK_DISCONNECTED";
    if (config_.dry_run) {
      const Primitive observer_target = terrain_policy_.TargetPrimitive();
      target_ = observer_target;
      if (observer_target == Primitive::kStair) {
        if (terrain_policy_.StairDistanceAllowed()) {
          status_ = "WOULD_SWITCH_WALK_TO_STAIR";
          last_command_ = "WOULD Stair";
        } else {
          status_ = "STAIR_DETECTED_WAITING_DISTANCE";
        }
      } else if (observer_target == Primitive::kWalk &&
                 status_ != "STAIR_DETECTED_WAITING_DISTANCE") {
        status_ = "OBSERVER_DESIRED_WALK";
        last_command_.clear();
      }
    }
    return;
  }
  if (!armed_) {
    state_ = SupervisorState::kDisarmed;
    block_reason_ = control_lost_ ? "CONTROL_LOST_REARM_REQUIRED" : "DISARMED";
    return;
  }
  std::string reason;
  if (!BasicSafetyGatesLocked(now, &reason)) {
    SetBlockedLocked(reason);
    return;
  }
  if (state_ == SupervisorState::kStopping || state_ == SupervisorState::kSettingSpeed ||
      state_ == SupervisorState::kRequestingPosture ||
      state_ == SupervisorState::kWaitingPostureAck ||
      state_ == SupervisorState::kWaitingMotionStatus) {
    AdvanceTransitionLocked(now);
    return;
  }

  target_ = terrain_policy_.TargetPrimitive();
  const RobotStateSample robot = robot_cache_.Get();
  if (target_ == Primitive::kNone) {
    // A fresh, healthy UNKNOWN sample is hold evidence, not a request to
    // change posture. On startup there may be no prior policy primitive to
    // hold, so adopt only an already-confirmed locomotion posture from robot
    // state. All safety gates above still apply and MoveScale() remains the
    // cautious UNKNOWN scale.
    if (robot.motion_status == MotionStatus::kWalk) {
      target_ = Primitive::kWalk;
    } else if (robot.motion_status == MotionStatus::kStair) {
      target_ = Primitive::kStair;
    } else {
      SetBlockedLocked("TERRAIN_NOT_STABLE");
      return;
    }
  }

  const MotionStatus desired = target_ == Primitive::kStair ? MotionStatus::kStair
                                                             : MotionStatus::kWalk;
  if (robot.motion_status == desired) {
    state_ = desired == MotionStatus::kStair ? SupervisorState::kActiveStair
                                             : SupervisorState::kActiveWalk;
    expected_motion_ = desired;
    block_reason_.clear();
    if (status_ != "STAIR_EXIT_DEBOUNCING" && status_ != "STAIR_ENTRY_DEBOUNCING" &&
        status_ != "STAIR_DETECTED_WAITING_DISTANCE") {
      status_ = "ACTIVE";
    }
    return;
  }
  if (robot.motion_status != MotionStatus::kWalk && robot.motion_status != MotionStatus::kStair &&
      !config_.auto_stand_from_nonwalking) {
    SetBlockedLocked("UNSUPPORTED_INITIAL_POSTURE");
    return;
  }
  // The distance gate only guards ENTERING stair; holding an active STAIR
  // posture must not depend on first_edge_distance (it is typically invalid
  // once the robot is on the stairs).
  if (target_ == Primitive::kStair && !terrain_policy_.StairDistanceAllowed()) {
    SetBlockedLocked("STAIR_DISTANCE_GATE");
    status_ = "STAIR_DETECTED_WAITING_DISTANCE";
    return;
  }
  if (config_.dry_run) {
    state_ = robot.motion_status == MotionStatus::kStair ? SupervisorState::kActiveStair
                                                         : SupervisorState::kActiveWalk;
    expected_motion_ = desired;
    last_command_ = target_ == Primitive::kStair ? "WOULD Stair" : "WOULD StandUp";
    status_ = target_ == Primitive::kStair ? "WOULD_SWITCH_WALK_TO_STAIR"
                                           : "WOULD_SWITCH_STAIR_TO_WALK";
    return;
  }
  BeginTransitionLocked(target_, now);
}

void StrategySupervisor::MoveTick(SteadyTime now) {
  MoveDecision decision;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const RobotStateSample robot = robot_cache_.Get();
    std::string ignored;
    const bool gates = BasicSafetyGatesLocked(now, &ignored);
    const bool authorized = sdk_.IsConnected() && !control_lost_ && !control_request_blocked_ &&
                            robot.control_source == ControlSource::kSdk;
    const bool active = (state_ == SupervisorState::kActiveWalk &&
                         robot.motion_status == MotionStatus::kWalk) ||
                        (state_ == SupervisorState::kActiveStair &&
                         robot.motion_status == MotionStatus::kStair);
    decision = move_arbiter_.Decide(now, config_.dry_run, armed_, authorized, gates,
                                    active, terrain_policy_.MoveScale());
    if (!gates && decision.reason == "ZERO_SAFETY_OR_TRANSITION") {
      decision.reason += ": " + ignored;
    }
    last_move_decision_ = decision;
  }
  const std::error_code error = move_arbiter_.Dispatch(sdk_, decision);
  if (error) {
    std::lock_guard<std::mutex> lock(mutex_);
    LatchFaultLocked("MOVE_SEND_FAILED: " + error.message());
  }
}

bool StrategySupervisor::Arm(bool requested, SteadyTime now, std::string* reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!requested) {
    armed_ = false;
    state_ = SupervisorState::kDisarmed;
    if (reason) *reason = "disarmed";
    return true;
  }
  std::string failure;
  if (fault_latched_) failure = "FAULT_LATCHED";
  else if (!BasicSafetyGatesLocked(now, &failure)) {}
  if (!failure.empty()) {
    if (reason) *reason = failure;
    return false;
  }
  armed_ = true;
  control_lost_ = false;
  block_reason_.clear();
  status_ = "ARMED";
  if (reason) *reason = "armed";
  return true;
}

bool StrategySupervisor::ResetFault(SteadyTime now, std::string* reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::string failure;
  if (!BasicSafetyGatesLocked(now, &failure)) {
    if (reason) *reason = failure;
    return false;
  }
  fault_latched_ = false;
  armed_ = false;
  state_ = SupervisorState::kDisarmed;
  status_ = "LOCAL_FAULT_LATCH_RESET; ROBOT FAULT NOT CLEARED";
  if (reason) *reason = status_;
  return true;
}

std::error_code StrategySupervisor::TakeControl() {
  if (config_.dry_run) return {};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    armed_ = false;
  }
  // If already authorized, zero the previous command before pending-ACK
  // suppresses dispatch. If not authorized MoveTick sends nothing.
  MoveTick(std::chrono::steady_clock::now());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    control_event_ = "TAKE_CONTROL_PENDING_ACK";
    control_request_blocked_ = true;
    armed_ = false;
    control_event_at_ = std::chrono::steady_clock::now();
  }
  // Never block ROS input/Move/watchdog timers awaiting the asynchronous ACK.
  const auto error = sdk_.TakeControl(0);
  if (error) {
    std::lock_guard<std::mutex> lock(mutex_);
    control_event_ = "TAKE_CONTROL_SEND_FAILED: " + error.message();
  }
  return error;
}

std::error_code StrategySupervisor::ReleaseControl(SteadyTime now) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    armed_ = false;
    state_ = SupervisorState::kDisarmed;
  }
  MoveTick(now);
  if (config_.dry_run) return {};
  return sdk_.ReleaseControl(0);
}

void StrategySupervisor::Shutdown(SteadyTime now) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    armed_ = false;
  }
  MoveTick(now);
  sdk_.Disconnect();
}

StrategySnapshot StrategySupervisor::Snapshot(SteadyTime now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  StrategySnapshot out;
  out.dry_run = config_.dry_run;
  out.armed = armed_;
  out.connected = sdk_.IsConnected();
  out.raw_terrain = terrain_policy_.RawTerrain();
  out.validated_terrain = terrain_policy_.ValidatedTerrain();
  out.stable_terrain = terrain_policy_.StableTerrain();
  out.terrain_confidence = terrain_policy_.Confidence();
  out.terrain_distance = terrain_policy_.Distance();
  out.stair_score = terrain_policy_.StairScore();
  out.stair_edge_count = terrain_policy_.StairEdgeCount();
  out.stair_entry_timer_s = terrain_policy_.EntryTimerS(now);
  out.stair_exit_timer_s = terrain_policy_.ExitTimerS(now);
  out.health_state = terrain_policy_.HealthState();
  out.supervisor_state = state_;
  out.robot = robot_cache_.Get();
  out.speed_line = static_cast<float>(out.robot.speed_line);
  out.speed_translation = static_cast<float>(out.robot.speed_translation);
  out.speed_angle = static_cast<float>(out.robot.speed_angle);
  out.software_estop_ok = out.robot.software_estop == EmergencyStatus::kRecover;
  out.hardware_estop_ok = out.robot.hardware_estop == EmergencyStatus::kRecover;
  out.robot_state_fresh = robot_cache_.IsFresh(now, config_.robot_state_stale_timeout_s);
  out.terrain_state_fresh = terrain_policy_.IsFresh(now);
  out.upstream_cmd_fresh = move_arbiter_.CommandFresh(now);
  out.control_ok = out.robot.control_source == ControlSource::kSdk && !control_lost_ &&
                   !control_request_blocked_ && out.connected && out.robot_state_fresh;
  out.machine_status_allowed = config_.allowed_machine_status.count(out.robot.machine_status) != 0;
  out.fault_latched = fault_latched_;
  // target_ includes the effective hold primitive selected from confirmed
  // robot state when a session starts on fresh, healthy UNKNOWN terrain.
  out.target_primitive = target_;
  out.expected_motion_status = expected_motion_;
  out.active_move_scale = static_cast<float>(terrain_policy_.MoveScale());
  out.move_decision = last_move_decision_;
  out.posture_command_in_flight = posture_command_in_flight_;
  out.posture_ack_received = posture_ack_received_;
  out.last_command = last_command_;
  out.block_reason = block_reason_;
  out.status = status_;
  out.control_event = control_event_;
  out.control_event_age_s = control_event_.empty() ? -1.0 : AgeSeconds(now, control_event_at_);
  out.control_lost_count = control_lost_count_;
  return out;
}

void StrategySupervisor::WaitForWorkerIdle() {
  std::unique_lock<std::mutex> lock(worker_mutex_);
  worker_idle_cv_.wait(lock, [this] { return !worker_busy_ && work_queue_.empty(); });
}

void StrategySupervisor::OnRobotState(const RobotStateSample& state) {
  UpdateRobotState(state, std::chrono::steady_clock::now());
}

void StrategySupervisor::OnFault(FaultSeverity severity, const std::string& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (severity == FaultSeverity::kFatal || severity == FaultSeverity::kError) {
    LatchFaultLocked("SDK_FAULT: " + message);
  } else if (severity == FaultSeverity::kWarn) {
    status_ = "SDK_WARNING: " + message;
  }
}

void StrategySupervisor::OnControlLost() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!control_lost_) ++control_lost_count_;
  control_event_ = "CONTROL_LOST_CALLBACK; MANUAL_REARM_REQUIRED";
  control_event_at_ = std::chrono::steady_clock::now();
  control_lost_ = true;
  armed_ = false;
  state_ = SupervisorState::kDisarmed;
  block_reason_ = "CONTROL_LOST_REARM_REQUIRED";
  status_ = "CONTROL_LOST";
}

void StrategySupervisor::OnControlAvailable() {
  std::lock_guard<std::mutex> lock(mutex_);
  control_event_ = "CONTROL_AVAILABLE; MANUAL_TAKE_CONTROL_REQUIRED";
  control_event_at_ = std::chrono::steady_clock::now();
  status_ = "CONTROL_AVAILABLE; MANUAL TAKE_CONTROL REQUIRED";
}

void StrategySupervisor::OnTakeControlAck(std::uint32_t code, const std::string& reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  control_event_ = "TAKE_CONTROL_ACK: code=" + std::to_string(code) + "; " + reason;
  control_event_at_ = std::chrono::steady_clock::now();
  // ACK never arms or resumes movement. RobotState must also confirm SDK.
  control_request_blocked_ = code != 0;
  if (code != 0) {
    armed_ = false;
    state_ = SupervisorState::kDisarmed;
    block_reason_ = "TAKE_CONTROL_REJECTED";
  }
}

void StrategySupervisor::OnReleaseControlAck(std::uint32_t code, const std::string& reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  control_event_ = "RELEASE_CONTROL_ACK: code=" + std::to_string(code) + "; " + reason;
  control_event_at_ = std::chrono::steady_clock::now();
}

void StrategySupervisor::OnStandUpAck() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (expected_motion_ == MotionStatus::kWalk && posture_command_in_flight_) {
    posture_ack_received_ = true;
    state_ = SupervisorState::kWaitingMotionStatus;
    phase_started_ = std::chrono::steady_clock::now();
  }
}

void StrategySupervisor::OnStairAck() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (expected_motion_ == MotionStatus::kStair && posture_command_in_flight_) {
    posture_ack_received_ = true;
    state_ = SupervisorState::kWaitingMotionStatus;
    phase_started_ = std::chrono::steady_clock::now();
  }
}

void StrategySupervisor::OnSpeedAck(int speed_level) {
  std::lock_guard<std::mutex> lock(mutex_);
  status_ = "SPEED_ACK=" + std::to_string(speed_level) + "; WAITING_ROBOT_STATE";
}

bool StrategySupervisor::BasicSafetyGatesLocked(SteadyTime now, std::string* reason) const {
  if (!sdk_.IsConnected()) { if (reason) *reason = "SDK_DISCONNECTED"; return false; }
  if (!robot_cache_.IsFresh(now, config_.robot_state_stale_timeout_s)) {
    if (reason) *reason = "ROBOT_STATE_STALE";
    return false;
  }
  const RobotStateSample robot = robot_cache_.Get();
  if (control_request_blocked_) {
    if (reason) *reason = "CONTROL_REQUEST_UNCONFIRMED_OR_REJECTED";
    return false;
  }
  if (robot.control_source != ControlSource::kSdk || control_lost_) {
    if (reason) *reason = "CONTROL_SOURCE_NOT_SDK";
    return false;
  }
  if (config_.allowed_machine_status.count(robot.machine_status) == 0) {
    if (reason) *reason = "MACHINE_STATUS_NOT_ALLOWED";
    return false;
  }
  if (robot.software_estop != EmergencyStatus::kRecover) {
    if (reason) *reason = "SOFTWARE_ESTOP_NOT_RECOVERED";
    return false;
  }
  if (robot.hardware_estop != EmergencyStatus::kRecover) {
    if (reason) *reason = "HARDWARE_ESTOP_NOT_RECOVERED";
    return false;
  }
  if (!terrain_policy_.IsFresh(now)) { if (reason) *reason = "TERRAIN_STATE_STALE"; return false; }
  if (!terrain_policy_.Healthy()) {
    if (reason) *reason = "TERRAIN_HEALTH_NOT_HEALTHY";
    return false;
  }
  return true;
}

bool StrategySupervisor::MotionCompatibleLocked() const {
  const MotionStatus motion = robot_cache_.Get().motion_status;
  return (state_ == SupervisorState::kActiveWalk && motion == MotionStatus::kWalk) ||
         (state_ == SupervisorState::kActiveStair && motion == MotionStatus::kStair);
}

bool StrategySupervisor::IsZeroSpeedLocked() const {
  const RobotStateSample robot = robot_cache_.Get();
  return std::abs(robot.speed_line) <= config_.zero_line_threshold &&
         std::abs(robot.speed_translation) <= config_.zero_translation_threshold &&
         std::abs(robot.speed_angle) <= config_.zero_angle_threshold;
}

void StrategySupervisor::BeginTransitionLocked(Primitive target, SteadyTime now) {
  target_ = target;
  expected_motion_ = target == Primitive::kStair ? MotionStatus::kStair : MotionStatus::kWalk;
  state_ = SupervisorState::kStopping;
  zero_speed_samples_ = 0;
  motion_confirm_samples_ = 0;
  posture_ack_received_ = false;
  posture_command_in_flight_ = false;
  phase_started_ = now;
  status_ = "STOPPING_BEFORE_POSTURE_SWITCH";
}

void StrategySupervisor::AdvanceTransitionLocked(SteadyTime now) {
  if (state_ == SupervisorState::kStopping) {
    if (AgeSeconds(now, phase_started_) > config_.stop_timeout_s) {
      LatchFaultLocked("STOP_TIMEOUT");
      return;
    }
    if (zero_speed_samples_ < config_.zero_speed_required_samples) return;
    if (config_.enforce_speed_level &&
        robot_cache_.Get().speed_level != config_.required_speed_level) {
      if (!speed_command_in_flight_) {
        state_ = SupervisorState::kSettingSpeed;
        speed_command_in_flight_ = true;
        phase_started_ = now;
        last_command_ = "SetSpeed(SLOW)";
        QueueWorkLocked(WorkerCommand::kSetSpeed,
                        static_cast<int>(config_.required_speed_level));
      }
      return;
    }
    state_ = SupervisorState::kRequestingPosture;
  }
  if (state_ == SupervisorState::kSettingSpeed) {
    if (robot_cache_.Get().speed_level != config_.required_speed_level) {
      if (AgeSeconds(now, phase_started_) > config_.motion_status_timeout_s)
        LatchFaultLocked("SPEED_STATE_TIMEOUT");
      return;
    }
    speed_command_in_flight_ = false;
    state_ = SupervisorState::kRequestingPosture;
  }
  if (state_ == SupervisorState::kRequestingPosture) {
    if (posture_command_in_flight_) return;
    if (has_posture_command_time_ &&
        AgeSeconds(now, last_posture_command_time_) < config_.minimum_posture_command_interval_s)
      return;
    posture_command_in_flight_ = true;
    posture_ack_received_ = false;
    motion_confirm_samples_ = 0;
    last_posture_command_time_ = now;
    has_posture_command_time_ = true;
    last_command_ = target_ == Primitive::kStair ? "Stair" : "StandUp";
    QueueWorkLocked(target_ == Primitive::kStair ? WorkerCommand::kStair
                                                 : WorkerCommand::kStandUp, 0);
    return;
  }
  if (state_ == SupervisorState::kWaitingPostureAck) {
    if (config_.accept_state_without_ack &&
        motion_confirm_samples_ >= config_.posture_confirm_samples) {
      posture_command_in_flight_ = false;
      state_ = expected_motion_ == MotionStatus::kStair ? SupervisorState::kActiveStair
                                                        : SupervisorState::kActiveWalk;
      status_ = "ACTIVE_WITHOUT_ACK_BY_CONFIGURATION";
      return;
    }
    if (AgeSeconds(now, phase_started_) > config_.posture_ack_timeout_s)
      LatchFaultLocked("POSTURE_ACK_TIMEOUT");
    return;
  }
  if (state_ == SupervisorState::kWaitingMotionStatus) {
    if (motion_confirm_samples_ >= config_.posture_confirm_samples) {
      posture_command_in_flight_ = false;
      state_ = expected_motion_ == MotionStatus::kStair ? SupervisorState::kActiveStair
                                                        : SupervisorState::kActiveWalk;
      status_ = "POSTURE_CONFIRMED_BY_ROBOT_STATE";
      return;
    }
    if (AgeSeconds(now, phase_started_) > config_.motion_status_timeout_s)
      LatchFaultLocked("MOTION_STATUS_TIMEOUT");
  }
}

void StrategySupervisor::QueueWorkLocked(WorkerCommand command, int argument) {
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    work_queue_.push_back({command, argument});
  }
  worker_cv_.notify_one();
}

void StrategySupervisor::WorkerLoop() {
  while (true) {
    WorkItem item;
    {
      std::unique_lock<std::mutex> lock(worker_mutex_);
      worker_cv_.wait(lock, [this] { return worker_stop_ || !work_queue_.empty(); });
      if (worker_stop_ && work_queue_.empty()) break;
      item = work_queue_.front();
      work_queue_.pop_front();
      worker_busy_ = true;
    }
    bool execute = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::string reason;
      execute = !config_.dry_run && armed_ && !fault_latched_ &&
                BasicSafetyGatesLocked(std::chrono::steady_clock::now(), &reason);
      if (!execute) {
        posture_command_in_flight_ = false;
        speed_command_in_flight_ = false;
        if (!fault_latched_ && armed_) SetBlockedLocked("WORK_CANCELED: " + reason);
      }
    }
    std::error_code error;
    if (execute) {
      switch (item.command) {
        case WorkerCommand::kSetSpeed:
          error = sdk_.SetSpeed(item.argument, config_.speed_set_timeout_ms);
          break;
        case WorkerCommand::kStandUp:
          error = sdk_.StandUp(config_.posture_send_timeout_ms);
          break;
        case WorkerCommand::kStair:
          error = sdk_.Stair(config_.posture_send_timeout_ms);
          break;
      }
      CompleteWork(item.command, error, std::chrono::steady_clock::now());
    }
    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      worker_busy_ = false;
    }
    worker_idle_cv_.notify_all();
  }
}

void StrategySupervisor::CompleteWork(WorkerCommand command, const std::error_code& error,
                                      SteadyTime completed_at) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (fault_latched_ || !armed_) {
    posture_command_in_flight_ = false;
    speed_command_in_flight_ = false;
    return;
  }
  if (error) {
    LatchFaultLocked("SDK_COMMAND_SEND_FAILED: " + error.message());
    return;
  }
  phase_started_ = completed_at;
  if (command == WorkerCommand::kSetSpeed) {
    speed_command_in_flight_ = false;
    state_ = SupervisorState::kSettingSpeed;
    status_ = "SPEED_SENT_WAITING_ROBOT_STATE";
  } else {
    if (posture_ack_received_) {
      state_ = SupervisorState::kWaitingMotionStatus;
      status_ = "POSTURE_ACK_RECEIVED_WAITING_ROBOT_STATE";
    } else {
      state_ = SupervisorState::kWaitingPostureAck;
      status_ = "POSTURE_SENT_WAITING_ACK";
    }
  }
}

void StrategySupervisor::LatchFaultLocked(const std::string& reason) {
  fault_latched_ = true;
  armed_ = false;
  state_ = SupervisorState::kFaultLatched;
  block_reason_ = reason;
  status_ = reason;
}

void StrategySupervisor::SetBlockedLocked(const std::string& reason) {
  state_ = SupervisorState::kBlocked;
  block_reason_ = reason;
  if (status_.empty()) status_ = "HOLD";
}

// Terrain-intent status, recomputed every tick so it stays visible in
// DISCONNECTED (dry-run observer), DISARMED and BLOCKED states.
void StrategySupervisor::UpdatePolicyStatusLocked(SteadyTime now) {
  const Primitive stable = terrain_policy_.StablePrimitive();
  if (stable == Primitive::kNone) {
    status_ = "TERRAIN_NOT_STABLE";
    return;
  }
  if (stable == Primitive::kWalk && terrain_policy_.EntryTimerS(now) > 0.0) {
    status_ = "STAIR_ENTRY_DEBOUNCING";
    return;
  }
  if (stable == Primitive::kWalk && terrain_policy_.ValidatedTerrain() == Terrain::kStair &&
      terrain_policy_.Healthy() && !terrain_policy_.StairDistanceAllowed()) {
    status_ = "STAIR_DETECTED_WAITING_DISTANCE";
    return;
  }
  if (stable == Primitive::kStair && terrain_policy_.ExitTimerS(now) > 0.0) {
    status_ = "STAIR_EXIT_DEBOUNCING";
    return;
  }
  status_ = "";
}

const char* SupervisorStateName(SupervisorState state) {
  switch (state) {
    case SupervisorState::kDisconnected: return "DISCONNECTED";
    case SupervisorState::kDisarmed: return "DISARMED";
    case SupervisorState::kBlocked: return "BLOCKED";
    case SupervisorState::kActiveWalk: return "ACTIVE_WALK";
    case SupervisorState::kActiveStair: return "ACTIVE_STAIR";
    case SupervisorState::kStopping: return "STOPPING";
    case SupervisorState::kSettingSpeed: return "SETTING_SPEED";
    case SupervisorState::kRequestingPosture: return "REQUESTING_POSTURE";
    case SupervisorState::kWaitingPostureAck: return "WAITING_POSTURE_ACK";
    case SupervisorState::kWaitingMotionStatus: return "WAITING_MOTION_STATUS";
    case SupervisorState::kFaultLatched: return "FAULT_LATCHED";
  }
  return "UNKNOWN";
}

const char* MotionStatusName(MotionStatus state) {
  switch (state) {
    case MotionStatus::kWalk: return "WALK";
    case MotionStatus::kStair: return "STAIR";
    case MotionStatus::kStandUp: return "STAND_UP";
    case MotionStatus::kLieDown: return "LIE_DOWN";
    case MotionStatus::kLocked: return "LOCKED";
    case MotionStatus::kGait: return "GAIT";
    case MotionStatus::kSand: return "SAND";
    default: return "UNKNOWN_OR_OTHER";
  }
}

}  // namespace m1_terrain_strategy_switcher
