#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

#include "m1_terrain_strategy_switcher/robot_state_cache.hpp"

namespace m1_terrain_strategy_switcher {

enum class Terrain : std::uint8_t { kUnknown = 0, kFlat = 1, kCobblestone = 2, kStair = 3 };
enum class Primitive { kNone, kWalk, kStair };

// One /terrain/validated_state sample (m1_terrain_runtime_interfaces/TerrainMonitorState).
// The monitor is the authority: validated_terrain already folds in its safety
// downgrades (e.g. uncalibrated COBBLESTONE -> UNKNOWN), and health_state must
// be HEALTHY for any posture evidence.
struct TerrainSample {
  Terrain validated_terrain{Terrain::kUnknown};
  Terrain raw_terrain{Terrain::kUnknown};
  float confidence{0.0F};
  std::string health_state{"UNKNOWN"};
  std::string validation_reason;
  float first_edge_distance{NAN};
  float stair_score{0.0F};
  std::uint32_t stair_edge_count{0};
};

struct TerrainPolicyConfig {
  double min_confidence{0.75};
  double stair_entry_debounce_s{0.50};
  double stair_exit_debounce_s{1.50};
  double stale_timeout_s{0.50};
  double stair_trigger_distance_m{1.00};
  double flat_scale{0.40};
  double cobblestone_scale{0.20};
  double stair_scale{0.15};
  // UNKNOWN (validated, fresh, HEALTHY) holds the posture but still allows
  // cautious motion; 0.0 would freeze the robot whenever perception flaps.
  double unknown_scale{0.20};
};

// Two-primitive policy: WALK <-> STAIR with hysteresis.
//   entry evidence : validated==STAIR, health HEALTHY, confidence gate, and
//                    0 < first_edge_distance <= trigger_distance (sustained
//                    stair_entry_debounce_s).
//   exit evidence  : validated==FLAT or COBBLESTONE, health HEALTHY,
//                    confidence gate (sustained stair_exit_debounce_s).
//   UNKNOWN or health != HEALTHY: HOLD the current primitive; never evidence.
// While WALK is stable, STAIR beyond the trigger distance is not entry
// evidence (stay WALK, report waiting-for-distance). While STAIR is stable,
// distance no longer matters; only FLAT/COBBLESTONE exits.
class TerrainPolicy {
 public:
  explicit TerrainPolicy(TerrainPolicyConfig config = {});
  void Update(const TerrainSample& sample, SteadyTime received_at);
  void Tick(SteadyTime now);
  bool IsFresh(SteadyTime now) const;
  bool Healthy() const;
  bool StairDistanceAllowed() const;
  Terrain RawTerrain() const;
  Terrain ValidatedTerrain() const;
  Terrain StableTerrain() const;
  float Confidence() const;
  float Distance() const;
  float StairScore() const;
  std::uint32_t StairEdgeCount() const;
  const std::string& HealthState() const;
  const std::string& ValidationReason() const;
  Primitive TargetPrimitive() const;
  Primitive StablePrimitive() const;
  double MoveScale() const;
  // Seconds the current entry/exit evidence has been sustained (0 when the
  // respective evidence is absent).
  double EntryTimerS(SteadyTime now) const;
  double ExitTimerS(SteadyTime now) const;
  const TerrainPolicyConfig& Config() const;

 private:
  Terrain QualifiedTerrain() const;  // validated terrain if HEALTHY + confidence
  Primitive PrimitiveEvidenceNow() const;  // kWalk / kStair / kNone (=hold)

  TerrainPolicyConfig config_;
  TerrainSample sample_;
  Terrain stable_{Terrain::kUnknown};
  Terrain candidate_{Terrain::kUnknown};
  Primitive stable_primitive_{Primitive::kNone};
  Primitive primitive_candidate_{Primitive::kNone};
  SteadyTime received_at_{};
  SteadyTime candidate_since_{};
  SteadyTime primitive_candidate_since_{};
  bool has_sample_{false};
};

const char* TerrainName(Terrain terrain);
const char* PrimitiveName(Primitive primitive);

}  // namespace m1_terrain_strategy_switcher
