#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include "m1_terrain_strategy_switcher/move_arbiter.hpp"
#include "m1_terrain_strategy_switcher/robot_state_cache.hpp"
#include "m1_terrain_strategy_switcher/sdk_adapter.hpp"
#include "m1_terrain_strategy_switcher/terrain_policy.hpp"

namespace m1_terrain_strategy_switcher {

enum class SupervisorState {
  kDisconnected,
  kDisarmed,
  kBlocked,
  kActiveWalk,
  kActiveStair,
  kStopping,
  kSettingSpeed,
  kRequestingPosture,
  kWaitingPostureAck,
  kWaitingMotionStatus,
  kFaultLatched,
};

struct StrategyConfig {
  bool dry_run{true};
  double move_rate_hz{20.0};
  double command_timeout_s{0.30};
  double robot_state_stale_timeout_s{2.5};
  TerrainPolicyConfig terrain;
  bool enforce_speed_level{true};
  SpeedLevel required_speed_level{SpeedLevel::kSlow};
  int speed_set_timeout_ms{2000};
  double zero_line_threshold{0.05};
  double zero_translation_threshold{0.05};
  double zero_angle_threshold{0.10};
  int zero_speed_required_samples{2};
  double stop_timeout_s{5.0};
  int posture_send_timeout_ms{2000};
  double posture_ack_timeout_s{2.0};
  double motion_status_timeout_s{8.0};
  int posture_confirm_samples{2};
  double minimum_posture_command_interval_s{3.0};
  bool accept_state_without_ack{false};
  std::set<int> allowed_machine_status;
  bool auto_stand_from_nonwalking{false};
  bool allow_unvalidated_primitives{false};
};

struct StrategySnapshot {
  bool dry_run{true};
  bool armed{false};
  bool connected{false};
  Terrain raw_terrain{Terrain::kUnknown};
  Terrain validated_terrain{Terrain::kUnknown};
  Terrain stable_terrain{Terrain::kUnknown};
  float terrain_confidence{0.0F};
  float terrain_distance{NAN};
  float stair_score{0.0F};
  std::uint32_t stair_edge_count{0};
  double stair_entry_timer_s{0.0};
  double stair_exit_timer_s{0.0};
  std::string health_state;
  SupervisorState supervisor_state{SupervisorState::kDisconnected};
  RobotStateSample robot;
  float speed_line{0.0F};
  float speed_translation{0.0F};
  float speed_angle{0.0F};
  bool software_estop_ok{false};
  bool hardware_estop_ok{false};
  bool robot_state_fresh{false};
  bool terrain_state_fresh{false};
  bool upstream_cmd_fresh{false};
  bool control_ok{false};
  bool machine_status_allowed{false};
  bool fault_latched{false};
  Primitive target_primitive{Primitive::kNone};
  MotionStatus expected_motion_status{MotionStatus::kUnknown};
  float active_move_scale{0.0F};
  MoveDecision move_decision;
  bool posture_command_in_flight{false};
  bool posture_ack_received{false};
  std::string last_command;
  std::string block_reason;
  std::string status;
  std::string control_event;
  double control_event_age_s{-1.0};
  std::uint32_t control_lost_count{0};
};

class StrategySupervisor final : public SdkEventSink {
 public:
  StrategySupervisor(ISdkAdapter& sdk, StrategyConfig config);
  ~StrategySupervisor() override;
  StrategySupervisor(const StrategySupervisor&) = delete;
  StrategySupervisor& operator=(const StrategySupervisor&) = delete;

  static void ValidateConfig(const StrategyConfig& config);
  void UpdateRobotState(const RobotStateSample& state, SteadyTime now);
  void UpdateTerrain(const TerrainSample& sample, SteadyTime now);
  void UpdateMoveCommand(const NormalizedMove& command, SteadyTime now);
  void Tick(SteadyTime now);
  void MoveTick(SteadyTime now);
  bool Arm(bool requested, SteadyTime now, std::string* reason);
  bool ResetFault(SteadyTime now, std::string* reason);
  std::error_code TakeControl();
  std::error_code ReleaseControl(SteadyTime now);
  void Shutdown(SteadyTime now);
  StrategySnapshot Snapshot(SteadyTime now) const;
  void WaitForWorkerIdle();

  void OnRobotState(const RobotStateSample& state) override;
  void OnFault(FaultSeverity severity, const std::string& message) override;
  void OnControlLost() override;
  void OnControlAvailable() override;
  void OnTakeControlAck(std::uint32_t error_code, const std::string& reason) override;
  void OnReleaseControlAck(std::uint32_t error_code, const std::string& reason) override;
  void OnStandUpAck() override;
  void OnStairAck() override;
  void OnSpeedAck(int speed_level) override;

 private:
  enum class WorkerCommand { kSetSpeed, kStandUp, kStair };
  struct WorkItem { WorkerCommand command; int argument; };

  bool BasicSafetyGatesLocked(SteadyTime now, std::string* reason) const;
  bool MotionCompatibleLocked() const;
  bool IsZeroSpeedLocked() const;
  void UpdatePolicyStatusLocked(SteadyTime now);
  void BeginTransitionLocked(Primitive target, SteadyTime now);
  void AdvanceTransitionLocked(SteadyTime now);
  void QueueWorkLocked(WorkerCommand command, int argument);
  void WorkerLoop();
  void CompleteWork(WorkerCommand command, const std::error_code& error,
                    SteadyTime completed_at);
  void LatchFaultLocked(const std::string& reason);
  void SetBlockedLocked(const std::string& reason);

  ISdkAdapter& sdk_;
  StrategyConfig config_;
  RobotStateCache robot_cache_;
  TerrainPolicy terrain_policy_;
  MoveArbiter move_arbiter_;
  MoveDecision last_move_decision_;

  mutable std::mutex mutex_;
  SupervisorState state_{SupervisorState::kDisconnected};
  bool armed_{false};
  bool fault_latched_{false};
  bool control_lost_{false};
  bool control_request_blocked_{false};
  bool posture_command_in_flight_{false};
  bool posture_ack_received_{false};
  bool speed_command_in_flight_{false};
  Primitive target_{Primitive::kNone};
  MotionStatus expected_motion_{MotionStatus::kUnknown};
  int zero_speed_samples_{0};
  int motion_confirm_samples_{0};
  SteadyTime phase_started_{};
  SteadyTime last_posture_command_time_{};
  bool has_posture_command_time_{false};
  std::string last_command_;
  std::string block_reason_;
  std::string status_;
  std::string control_event_;
  SteadyTime control_event_at_{};
  std::uint32_t control_lost_count_{0};

  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  std::condition_variable worker_idle_cv_;
  std::deque<WorkItem> work_queue_;
  bool worker_busy_{false};
  bool worker_stop_{false};
  std::thread worker_;
};

const char* SupervisorStateName(SupervisorState state);
const char* MotionStatusName(MotionStatus state);

}  // namespace m1_terrain_strategy_switcher
