#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "fake_sdk_adapter.hpp"
#include "m1_terrain_strategy_switcher/strategy_supervisor.hpp"

namespace m1_terrain_strategy_switcher {
namespace {

using Seconds = std::chrono::duration<double>;

// 24 core scenarios from the M1 switcher contract, driven through
// FakeSdkAdapter: no robot, no SDK library.
class SupervisorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    config.dry_run = false;
    config.allowed_machine_status = {2};  // REMOTE, per 2026-09-17 field evidence
    config.terrain.stale_timeout_s = 20.0;
    config.robot_state_stale_timeout_s = 20.0;
    config.minimum_posture_command_interval_s = 0.01;
    supervisor = std::make_unique<StrategySupervisor>(sdk, config);
  }

  SteadyTime At(double seconds) const {
    return start + std::chrono::duration_cast<SteadyTime::duration>(Seconds(seconds));
  }
  RobotStateSample Robot(MotionStatus motion = MotionStatus::kWalk) const {
    RobotStateSample state;
    state.control_source = ControlSource::kSdk;
    state.machine_status = 2;
    state.motion_status = motion;
    state.speed_level = SpeedLevel::kSlow;
    state.software_estop = EmergencyStatus::kRecover;
    state.hardware_estop = EmergencyStatus::kRecover;
    return state;
  }
  TerrainSample TerrainMsg(Terrain validated, float confidence = 0.9F,
                           float distance = 0.7F, const std::string& health = "HEALTHY") const {
    TerrainSample sample;
    sample.validated_terrain = validated;
    sample.raw_terrain = validated;
    sample.confidence = confidence;
    sample.health_state = health;
    sample.first_edge_distance = distance;
    return sample;
  }
  void MakeStable(Terrain terrain, double at = 0.0) {
    supervisor->UpdateTerrain(TerrainMsg(terrain), At(at));
    supervisor->Tick(At(at + 0.6));  // past the 0.5 s entry debounce
  }
  void ArmWithRobot(MotionStatus motion = MotionStatus::kWalk, double at = 0.6) {
    supervisor->UpdateRobotState(Robot(motion), At(at));
    std::string reason;
    ASSERT_TRUE(supervisor->Arm(true, At(at), &reason)) << reason;
    supervisor->Tick(At(at));
  }
  void BeginWalkToStair(double base = 1.0, bool initially_moving = true) {
    auto robot = Robot(MotionStatus::kWalk);
    if (initially_moving) robot.speed_line = 0.2;
    supervisor->UpdateRobotState(robot, At(base));
    supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair), At(base));
    supervisor->Tick(At(base + 0.51));  // entry debounce 0.5 s satisfied
    ASSERT_EQ(supervisor->Snapshot(At(base + 0.51)).supervisor_state,
              SupervisorState::kStopping);
  }
  void ProvideZeroSamplesAndSendPosture(double base = 1.7) {
    supervisor->UpdateRobotState(Robot(MotionStatus::kWalk), At(base));
    supervisor->UpdateRobotState(Robot(MotionStatus::kWalk), At(base + 0.1));
    supervisor->Tick(At(base + 0.1));
    supervisor->WaitForWorkerIdle();
  }

  SteadyTime start{std::chrono::steady_clock::now()};
  StrategyConfig config;
  FakeSdkAdapter sdk;
  std::unique_ptr<StrategySupervisor> supervisor;
};

// 1. WALK + FLAT -> hold WALK, no StandUp.
TEST_F(SupervisorTest, ControlAckIsDiagnosticAndNeverArms) {
  supervisor->OnTakeControlAck(12, "APP connected");
  auto sample = supervisor->Snapshot(At(1));
  EXPECT_FALSE(sample.armed);
  EXPECT_NE(sample.control_event.find("APP connected"), std::string::npos);
  supervisor->OnTakeControlAck(0, "granted");
  EXPECT_FALSE(supervisor->Snapshot(At(1)).armed);
  supervisor->OnReleaseControlAck(0, "released");
  EXPECT_NE(supervisor->Snapshot(At(1)).control_event.find("RELEASE_CONTROL_ACK"), std::string::npos);
}

TEST_F(SupervisorTest, LostCallbackStopsMoveBeforeRobotStateCatchesUp) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateMoveCommand({0, .1F, 0}, At(.6));
  supervisor->OnControlLost();
  supervisor->MoveTick(At(.61));
  EXPECT_FALSE(supervisor->Snapshot(At(.61)).move_decision.dispatch);
  EXPECT_EQ(supervisor->Snapshot(At(.61)).control_lost_count, 1U);
}

TEST_F(SupervisorTest, RequestMustReceiveSuccessfulAckBeforeArm) {
  MakeStable(Terrain::kFlat);
  supervisor->UpdateRobotState(Robot(), At(.6));
  EXPECT_FALSE(supervisor->TakeControl());
  std::string reason;
  EXPECT_FALSE(supervisor->Arm(true, At(.6), &reason));
  supervisor->OnTakeControlAck(3, "APP still connected");
  supervisor->UpdateRobotState(Robot(), At(.7));
  EXPECT_FALSE(supervisor->Arm(true, At(.7), &reason));
  supervisor->OnTakeControlAck(0, "granted");
  EXPECT_FALSE(supervisor->Snapshot(At(.7)).armed);
  EXPECT_TRUE(supervisor->Arm(true, At(.7), &reason));
}

TEST_F(SupervisorTest, DisconnectRequiresManualRearm) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  sdk.connected = false;
  supervisor->Tick(At(.7));
  sdk.connected = true;
  supervisor->UpdateRobotState(Robot(), At(.8));
  supervisor->Tick(At(.8));
  EXPECT_FALSE(supervisor->Snapshot(At(.8)).armed);
}

TEST_F(SupervisorTest, MoveDecisionReportsReceiptAge) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateMoveCommand({0, .1F, 0}, At(.6));
  supervisor->MoveTick(At(.61));
  EXPECT_NEAR(supervisor->Snapshot(At(.61)).move_decision.command_age_ms, 10., .001);
}

TEST_F(SupervisorTest, SnapshotReportsCurrentRobotSpeeds) {
  auto robot = Robot();
  robot.speed_line = 0.12;
  robot.speed_translation = -0.07;
  robot.speed_angle = 0.23;
  supervisor->UpdateRobotState(robot, At(0.0));
  const auto snapshot = supervisor->Snapshot(At(0.0));
  EXPECT_FLOAT_EQ(snapshot.speed_line, 0.12F);
  EXPECT_FLOAT_EQ(snapshot.speed_translation, -0.07F);
  EXPECT_FLOAT_EQ(snapshot.speed_angle, 0.23F);
}

TEST_F(SupervisorTest, SnapshotExposesScaledMoveAndStaleReason) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateMoveCommand({0.0F, 0.1F, 0.0F}, At(0.6));
  supervisor->MoveTick(At(0.65));
  auto snapshot = supervisor->Snapshot(At(0.65));
  EXPECT_TRUE(snapshot.move_decision.dispatch);
  EXPECT_FLOAT_EQ(snapshot.move_decision.command.forward_back,
                  0.1F * static_cast<float>(config.terrain.flat_scale));
  EXPECT_EQ(snapshot.move_decision.reason, "SCALED_ACTIVE_COMMAND");
  supervisor->MoveTick(At(1.1));
  snapshot = supervisor->Snapshot(At(1.1));
  EXPECT_EQ(snapshot.move_decision.reason, "ZERO_CMD_STALE");
  EXPECT_FLOAT_EQ(snapshot.move_decision.command.forward_back, 0.0F);
}

TEST_F(SupervisorTest, WalkFlatHoldsWalkWithoutStandUp) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->Tick(At(1.0));
  const auto state = supervisor->Snapshot(At(1.0));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveWalk);
  EXPECT_EQ(state.target_primitive, Primitive::kWalk);
  EXPECT_EQ(sdk.stand_up_calls, 0);
  EXPECT_EQ(sdk.stair_calls, 0);
}

TEST_F(SupervisorTest, InitialHealthyUnknownHoldsWalkAndDispatchesCautiously) {
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kUnknown, 0.0F, NAN), At(0.0));
  ArmWithRobot(MotionStatus::kWalk, 0.1);

  auto state = supervisor->Snapshot(At(0.1));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveWalk);
  EXPECT_EQ(state.target_primitive, Primitive::kWalk);
  EXPECT_FLOAT_EQ(state.active_move_scale, 0.60F);
  EXPECT_EQ(sdk.stand_up_calls, 0);
  EXPECT_EQ(sdk.stair_calls, 0);

  supervisor->UpdateMoveCommand({0.0F, 0.5F, 0.0F}, At(0.2));
  supervisor->MoveTick(At(0.21));
  ASSERT_EQ(sdk.NonzeroMoveCount(), 1U);
  EXPECT_FLOAT_EQ(sdk.LastMove().forward_back, 0.30F);
}

TEST_F(SupervisorTest, InitialHealthyUnknownHoldsStairWithoutPostureCommand) {
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kUnknown, 0.0F, NAN), At(0.0));
  ArmWithRobot(MotionStatus::kStair, 0.1);

  const auto state = supervisor->Snapshot(At(0.1));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveStair);
  EXPECT_EQ(state.target_primitive, Primitive::kStair);
  EXPECT_FLOAT_EQ(state.active_move_scale, 0.60F);
  EXPECT_EQ(sdk.stand_up_calls, 0);
  EXPECT_EQ(sdk.stair_calls, 0);
}

TEST_F(SupervisorTest, InitialHealthyUnknownBlocksUnsupportedPosture) {
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kUnknown, 0.0F, NAN), At(0.0));
  ArmWithRobot(MotionStatus::kStandUp, 0.1);

  const auto state = supervisor->Snapshot(At(0.1));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kBlocked);
  EXPECT_EQ(state.target_primitive, Primitive::kNone);
  EXPECT_EQ(state.block_reason, "TERRAIN_NOT_STABLE");
  EXPECT_EQ(sdk.stand_up_calls, 0);
  EXPECT_EQ(sdk.stair_calls, 0);
}

// 2. WALK + STAIR at 1.5 m -> no Stair, waiting for distance.
TEST_F(SupervisorTest, StairBeyondTriggerDistanceDoesNotSwitch) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair, 0.9F, 1.5F), At(1.0));
  supervisor->Tick(At(2.0));
  const auto state = supervisor->Snapshot(At(2.0));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveWalk);
  EXPECT_EQ(state.status, "STAIR_DETECTED_WAITING_DISTANCE");
  EXPECT_EQ(sdk.stair_calls, 0);
}

// 3. WALK + STAIR at 0.9 m for only 0.2 s -> no Stair.
TEST_F(SupervisorTest, BriefStairDoesNotPassEntryDebounce) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair, 0.9F, 0.9F), At(1.0));
  supervisor->Tick(At(1.2));
  const auto state = supervisor->Snapshot(At(1.2));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveWalk);
  EXPECT_EQ(state.status, "STAIR_ENTRY_DEBOUNCING");
  EXPECT_GT(state.stair_entry_timer_s, 0.0);
  EXPECT_LT(state.stair_entry_timer_s, 0.5);
  EXPECT_EQ(sdk.stair_calls, 0);
}

// 4. WALK + STAIR at 0.9 m sustained >= 0.5 s -> STOPPING.
TEST_F(SupervisorTest, SustainedStairEntersStopping) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair, 0.9F, 0.9F), At(1.0));
  supervisor->Tick(At(1.51));
  EXPECT_EQ(supervisor->Snapshot(At(1.51)).supervisor_state, SupervisorState::kStopping);
}

// 5. Speed not zero -> Stair must not be called.
TEST_F(SupervisorTest, NonzeroSpeedBlocksPostureSend) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  BeginWalkToStair();
  auto moving = Robot(MotionStatus::kWalk);
  moving.speed_line = 0.3;
  supervisor->UpdateRobotState(moving, At(2.0));
  supervisor->UpdateRobotState(moving, At(2.1));
  supervisor->Tick(At(2.1));
  supervisor->WaitForWorkerIdle();
  EXPECT_EQ(sdk.stair_calls, 0);
}

// 6. Zero speed for consecutive samples -> Stair exactly once.
TEST_F(SupervisorTest, ZeroSpeedConfirmedSendsStairExactlyOnce) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  BeginWalkToStair();
  supervisor->MoveTick(At(1.61));
  ASSERT_GT(sdk.MoveCount(), 0U);
  EXPECT_FLOAT_EQ(sdk.LastMove().forward_back, 0.0F);
  EXPECT_EQ(sdk.stair_calls, 0);
  ProvideZeroSamplesAndSendPosture();
  EXPECT_EQ(sdk.stair_calls, 1);
}

// 7. OnStair ACK but motion_status=WALK -> not ACTIVE_STAIR.
TEST_F(SupervisorTest, AckAloneDoesNotActivateStair) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  BeginWalkToStair();
  ProvideZeroSamplesAndSendPosture();
  supervisor->OnStairAck();
  EXPECT_NE(supervisor->Snapshot(At(2.0)).supervisor_state, SupervisorState::kActiveStair);
}

// 8. motion_status=STAIR (2 samples) -> ACTIVE_STAIR.
TEST_F(SupervisorTest, StairMotionStatusConfirmsActiveStair) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  BeginWalkToStair();
  ProvideZeroSamplesAndSendPosture();
  supervisor->OnStairAck();
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.1));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.2));
  supervisor->Tick(At(2.2));
  EXPECT_EQ(supervisor->Snapshot(At(2.2)).supervisor_state, SupervisorState::kActiveStair);
}

// 9. One FLAT frame during STAIR -> no StandUp.
TEST_F(SupervisorTest, SingleFlatFrameInStairDoesNotStandUp) {
  MakeStable(Terrain::kStair);
  ArmWithRobot(MotionStatus::kStair);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(1.0));
  supervisor->Tick(At(1.1));
  const auto state = supervisor->Snapshot(At(1.1));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveStair);
  EXPECT_EQ(state.status, "STAIR_EXIT_DEBOUNCING");
  EXPECT_EQ(sdk.stand_up_calls, 0);
}

// 10. FLAT sustained >= 1.5 s in STAIR -> STOPPING_FOR_WALK.
TEST_F(SupervisorTest, SustainedFlatExitsStairToStopping) {
  MakeStable(Terrain::kStair);
  ArmWithRobot(MotionStatus::kStair);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(1.0));
  supervisor->Tick(At(1.4));   // below 1.5 s exit debounce
  EXPECT_EQ(supervisor->Snapshot(At(1.4)).supervisor_state, SupervisorState::kActiveStair);
  supervisor->Tick(At(2.51));  // past 1.5 s
  EXPECT_EQ(supervisor->Snapshot(At(2.51)).supervisor_state, SupervisorState::kStopping);
}

// 11. Zero speed then StandUp exactly once.
TEST_F(SupervisorTest, StairToWalkSendsStandUpExactlyOnce) {
  MakeStable(Terrain::kStair);
  ArmWithRobot(MotionStatus::kStair);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(1.0));
  supervisor->Tick(At(2.51));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.6));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.7));
  supervisor->Tick(At(2.7));
  supervisor->WaitForWorkerIdle();
  EXPECT_EQ(sdk.stand_up_calls, 1);
}

// 12. ACK received but motion_status still STAIR -> not ACTIVE_WALK.
TEST_F(SupervisorTest, AckWithoutWalkMotionDoesNotActivateWalk) {
  MakeStable(Terrain::kStair);
  ArmWithRobot(MotionStatus::kStair);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(1.0));
  supervisor->Tick(At(2.51));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.6));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.7));
  supervisor->Tick(At(2.7));
  supervisor->WaitForWorkerIdle();
  supervisor->OnStandUpAck();
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.8));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.9));
  supervisor->Tick(At(2.9));
  EXPECT_NE(supervisor->Snapshot(At(2.9)).supervisor_state, SupervisorState::kActiveWalk);
}

// 13. motion_status=WALK (2 samples) -> ACTIVE_WALK.
TEST_F(SupervisorTest, WalkMotionStatusConfirmsActiveWalk) {
  MakeStable(Terrain::kStair);
  ArmWithRobot(MotionStatus::kStair);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(1.0));
  supervisor->Tick(At(2.51));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.6));
  supervisor->UpdateRobotState(Robot(MotionStatus::kStair), At(2.7));
  supervisor->Tick(At(2.7));
  supervisor->WaitForWorkerIdle();
  supervisor->OnStandUpAck();
  supervisor->UpdateRobotState(Robot(MotionStatus::kWalk), At(2.8));
  supervisor->UpdateRobotState(Robot(MotionStatus::kWalk), At(2.9));
  supervisor->Tick(At(2.9));
  EXPECT_EQ(supervisor->Snapshot(At(2.9)).supervisor_state, SupervisorState::kActiveWalk);
}

// 14. UNKNOWN for 2 s during STAIR -> HOLD STAIR, no StandUp.
TEST_F(SupervisorTest, UnknownDuringStairHoldsStair) {
  MakeStable(Terrain::kStair);
  ArmWithRobot(MotionStatus::kStair);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kUnknown, 0.0F, NAN), At(1.0));
  supervisor->Tick(At(2.0));
  supervisor->Tick(At(3.1));
  const auto state = supervisor->Snapshot(At(3.1));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveStair);
  EXPECT_EQ(state.target_primitive, Primitive::kStair);
  EXPECT_EQ(sdk.stand_up_calls, 0);
}

// 15. UNKNOWN during WALK -> HOLD WALK, cautious motion scale stays enabled.
TEST_F(SupervisorTest, UnknownDuringWalkHoldsWalk) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kUnknown, 0.0F, NAN), At(1.0));
  supervisor->Tick(At(3.0));
  const auto state = supervisor->Snapshot(At(3.0));
  EXPECT_EQ(state.target_primitive, Primitive::kWalk);
  EXPECT_EQ(sdk.stair_calls, 0);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kUnknown, 0.0F, NAN), At(3.1));
  supervisor->Tick(At(3.7));
  EXPECT_FLOAT_EQ(supervisor->Snapshot(At(3.7)).active_move_scale, 0.60F);
}

// 16. Terrain stale -> zero Move + HOLD primitive, no auto StandUp.
TEST_F(SupervisorTest, TerrainStaleZeroMoveAndHold) {
  config.terrain.stale_timeout_s = 0.5;
  supervisor.reset();
  supervisor = std::make_unique<StrategySupervisor>(sdk, config);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair), At(0.0));
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair), At(0.5));
  supervisor->Tick(At(0.6));
  ArmWithRobot(MotionStatus::kStair, 0.65);
  supervisor->UpdateMoveCommand({0.0F, 1.0F, 0.0F}, At(0.7));
  supervisor->MoveTick(At(0.75));  // terrain age 0.25 s: nonzero allowed
  ASSERT_EQ(sdk.NonzeroMoveCount(), 1U);
  supervisor->MoveTick(At(1.2));   // terrain age 0.7 s: stale
  supervisor->Tick(At(1.2));
  EXPECT_EQ(sdk.NonzeroMoveCount(), 1U);
  EXPECT_EQ(sdk.stand_up_calls, 0);
  const auto state = supervisor->Snapshot(At(1.2));
  EXPECT_EQ(state.block_reason, "TERRAIN_STATE_STALE");
  EXPECT_EQ(state.target_primitive, Primitive::kStair);
}

// 17. health LOST -> zero Move, no posture switch.
TEST_F(SupervisorTest, HealthLostZeroMoveAndNoSwitch) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair, 0.9F, 0.7F, "LOST"), At(1.0));
  supervisor->UpdateMoveCommand({0.0F, 1.0F, 0.0F}, At(1.0));
  supervisor->Tick(At(2.0));
  supervisor->MoveTick(At(2.0));
  EXPECT_EQ(sdk.NonzeroMoveCount(), 0U);
  EXPECT_EQ(sdk.stair_calls, 0);
  EXPECT_EQ(supervisor->Snapshot(At(2.0)).block_reason, "TERRAIN_HEALTH_NOT_HEALTHY");
}

// 18. Control lost -> nonzero command disabled and disarmed.
TEST_F(SupervisorTest, ControlLostDisarmsAndDisablesNonzeroMove) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateMoveCommand({0.0F, 1.0F, 0.0F}, At(0.7));
  supervisor->MoveTick(At(0.7));
  ASSERT_EQ(sdk.NonzeroMoveCount(), 1U);
  supervisor->OnControlLost();
  supervisor->MoveTick(At(0.8));
  EXPECT_EQ(sdk.NonzeroMoveCount(), 1U);
  EXPECT_FALSE(supervisor->Snapshot(At(0.8)).armed);
}

// 19. Estop -> no arm, no movement, no posture.
TEST_F(SupervisorTest, EstopBlocksArmAndPosture) {
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair), At(0.0));
  auto state = Robot();
  state.hardware_estop = EmergencyStatus::kStop;
  supervisor->UpdateRobotState(state, At(0.6));
  std::string reason;
  EXPECT_FALSE(supervisor->Arm(true, At(0.6), &reason));
  EXPECT_EQ(sdk.stair_calls, 0);
  EXPECT_EQ(sdk.NonzeroMoveCount(), 0U);
}

// 20. Error fault -> latched.
TEST_F(SupervisorTest, ErrorFaultLatches) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->OnFault(FaultSeverity::kError, "error test");
  const auto state = supervisor->Snapshot(At(0.7));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kFaultLatched);
  EXPECT_TRUE(state.fault_latched);
}

// 21. Upstream command stale -> Move zero.
TEST_F(SupervisorTest, StaleCommandBecomesZero) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateMoveCommand({0.0F, 1.0F, 0.0F}, At(0.6));
  supervisor->MoveTick(At(0.7));
  ASSERT_FLOAT_EQ(sdk.LastMove().forward_back, 0.60F);
  supervisor->MoveTick(At(1.0));  // older than 0.3 s command timeout
  EXPECT_FLOAT_EQ(sdk.LastMove().forward_back, 0.0F);
}

// 22. Repeated STAIR while already STAIR -> zero Stair calls.
TEST_F(SupervisorTest, AlreadyStairNeverRepeatsStairCommand) {
  MakeStable(Terrain::kStair);
  ArmWithRobot(MotionStatus::kStair);
  supervisor->Tick(At(1.0));
  supervisor->Tick(At(2.0));
  supervisor->Tick(At(3.0));
  EXPECT_EQ(sdk.stair_calls, 0);
}

// 23. FLAT <-> COBBLESTONE -> no posture switch, only move_scale changes.
TEST_F(SupervisorTest, CobblestoneKeepsWalkAndReducesScale) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kCobblestone), At(1.0));
  supervisor->Tick(At(1.6));
  const auto state = supervisor->Snapshot(At(1.6));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveWalk);
  EXPECT_FLOAT_EQ(state.active_move_scale, 0.20F);
  EXPECT_EQ(sdk.stand_up_calls, 0);
  EXPECT_EQ(sdk.stair_calls, 0);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(2.0));
  supervisor->Tick(At(2.6));
  EXPECT_FLOAT_EQ(supervisor->Snapshot(At(2.6)).active_move_scale, 0.60F);
}

// 24. dry_run=true -> absolutely zero vendor command calls.
TEST_F(SupervisorTest, DryRunNeverCallsVendor) {
  supervisor.reset();
  config.dry_run = true;
  supervisor = std::make_unique<StrategySupervisor>(sdk, config);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair), At(0.0));
  supervisor->UpdateRobotState(Robot(MotionStatus::kWalk), At(0.6));
  std::string reason;
  ASSERT_TRUE(supervisor->Arm(true, At(0.6), &reason));
  supervisor->Tick(At(0.6));
  supervisor->MoveTick(At(0.7));
  supervisor->UpdateMoveCommand({0.0F, 1.0F, 0.0F}, At(0.7));
  supervisor->MoveTick(At(0.8));
  supervisor->UpdateRobotState(Robot(MotionStatus::kWalk), At(0.8));
  supervisor->UpdateRobotState(Robot(MotionStatus::kWalk), At(0.9));
  supervisor->Tick(At(0.9));
  supervisor->WaitForWorkerIdle();
  EXPECT_EQ(supervisor->Snapshot(At(0.9)).status, "WOULD_SWITCH_WALK_TO_STAIR");
  EXPECT_EQ(sdk.stair_calls, 0);
  EXPECT_EQ(sdk.stand_up_calls, 0);
  EXPECT_EQ(sdk.set_speed_calls, 0);
  EXPECT_EQ(sdk.MoveCount(), 0U);
  EXPECT_EQ(sdk.take_control_calls, 0);
}

// Dry-run observer (disconnected) still reports terrain intent for replay.
TEST_F(SupervisorTest, DryRunObserverReportsWouldSwitchWhenDisconnected) {
  supervisor.reset();
  config.dry_run = true;
  supervisor = std::make_unique<StrategySupervisor>(sdk, config);
  sdk.connected = false;
  // Stair far away: stay WALK, report waiting for distance.
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair, 0.9F, 1.4F), At(0.0));
  supervisor->Tick(At(1.0));
  auto state = supervisor->Snapshot(At(1.0));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kDisconnected);
  EXPECT_EQ(state.status, "STAIR_DETECTED_WAITING_DISTANCE");
  EXPECT_EQ(state.target_primitive, Primitive::kWalk);
  // Stair within the trigger window, sustained: would switch.
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair, 0.9F, 0.7F), At(1.2));
  supervisor->Tick(At(1.71));
  state = supervisor->Snapshot(At(1.71));
  EXPECT_EQ(state.status, "WOULD_SWITCH_WALK_TO_STAIR");
  EXPECT_EQ(state.target_primitive, Primitive::kStair);
  EXPECT_EQ(sdk.MoveCount(), 0U);
  EXPECT_EQ(sdk.stair_calls, 0);
}

TEST_F(SupervisorTest, EmptyMachineAllowlistBlocksLiveArm) {
  supervisor.reset();
  config.allowed_machine_status.clear();
  supervisor = std::make_unique<StrategySupervisor>(sdk, config);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(0.0));
  supervisor->UpdateRobotState(Robot(), At(0.1));
  std::string reason;
  EXPECT_FALSE(supervisor->Arm(true, At(0.1), &reason));
  EXPECT_EQ(reason, "MACHINE_STATUS_NOT_ALLOWED");
}

TEST_F(SupervisorTest, StaleRobotStateBlocks) {
  config.robot_state_stale_timeout_s = 0.5;
  supervisor.reset();
  supervisor = std::make_unique<StrategySupervisor>(sdk, config);
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kFlat), At(0.0));
  supervisor->UpdateRobotState(Robot(), At(0.0));
  std::string reason;
  EXPECT_FALSE(supervisor->Arm(true, At(1.0), &reason));
  EXPECT_EQ(reason, "ROBOT_STATE_STALE");
}

TEST_F(SupervisorTest, LowConfidenceIsNotEvidence) {
  MakeStable(Terrain::kFlat);
  ArmWithRobot();
  supervisor->UpdateTerrain(TerrainMsg(Terrain::kStair, 0.5F, 0.7F), At(1.0));
  supervisor->Tick(At(2.0));
  const auto state = supervisor->Snapshot(At(2.0));
  EXPECT_EQ(state.supervisor_state, SupervisorState::kActiveWalk);
  EXPECT_EQ(sdk.stair_calls, 0);
}

TEST(StrategyConfigTest, InvalidConfigThrows) {
  StrategyConfig config;
  config.move_rate_hz = 0.0;
  EXPECT_THROW(StrategySupervisor::ValidateConfig(config), std::invalid_argument);
  config.move_rate_hz = 20.0;
  config.terrain.flat_scale = 1.2;
  EXPECT_THROW(StrategySupervisor::ValidateConfig(config), std::invalid_argument);
  config.terrain.flat_scale = 0.4;
  config.terrain.stair_trigger_distance_m = 0.0;
  EXPECT_THROW(StrategySupervisor::ValidateConfig(config), std::invalid_argument);
}

}  // namespace
}  // namespace m1_terrain_strategy_switcher
