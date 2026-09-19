#include "m1_terrain_strategy_switcher/terrain_policy.hpp"

#include <algorithm>

namespace m1_terrain_strategy_switcher {

TerrainPolicy::TerrainPolicy(TerrainPolicyConfig config) : config_(config) {}

void TerrainPolicy::Update(const TerrainSample& sample, SteadyTime received_at) {
  sample_ = sample;
  received_at_ = received_at;
  has_sample_ = true;

  const Terrain qualified = QualifiedTerrain();
  if (qualified != candidate_) {
    candidate_ = qualified;
    candidate_since_ = received_at;
  }

  const Primitive evidence = PrimitiveEvidenceNow();
  if (evidence != Primitive::kNone && evidence != primitive_candidate_) {
    primitive_candidate_ = evidence;
    primitive_candidate_since_ = received_at;
  }
  // evidence == kNone means UNKNOWN / unhealthy: hold candidate and stable
  // primitive exactly where they are (no reset, no transition).
}

void TerrainPolicy::Tick(SteadyTime now) {
  if (!has_sample_) return;

  // Scale/display terrain debounce shares the posture timing: entering a new
  // classification uses the entry debounce, leaving STAIR uses the exit one.
  const Terrain qualified = QualifiedTerrain();
  if (qualified != candidate_) {
    candidate_ = qualified;
    candidate_since_ = now;
  } else if (candidate_ != stable_) {
    const double required = stable_ == Terrain::kStair ? config_.stair_exit_debounce_s
                                                       : config_.stair_entry_debounce_s;
    if (std::chrono::duration<double>(now - candidate_since_).count() >= required) {
      stable_ = candidate_;
    }
  }

  if (primitive_candidate_ != stable_primitive_ && primitive_candidate_ != Primitive::kNone) {
    const double required = stable_primitive_ == Primitive::kStair
                                ? config_.stair_exit_debounce_s
                                : config_.stair_entry_debounce_s;
    if (std::chrono::duration<double>(now - primitive_candidate_since_).count() >= required) {
      stable_primitive_ = primitive_candidate_;
    }
  }
}

bool TerrainPolicy::IsFresh(SteadyTime now) const {
  return has_sample_ &&
         std::chrono::duration<double>(now - received_at_).count() <= config_.stale_timeout_s;
}

bool TerrainPolicy::Healthy() const { return sample_.health_state == "HEALTHY"; }

bool TerrainPolicy::StairDistanceAllowed() const {
  return std::isfinite(sample_.first_edge_distance) && sample_.first_edge_distance > 0.0F &&
         static_cast<double>(sample_.first_edge_distance) <= config_.stair_trigger_distance_m;
}

Terrain TerrainPolicy::RawTerrain() const { return sample_.raw_terrain; }
Terrain TerrainPolicy::ValidatedTerrain() const { return sample_.validated_terrain; }
Terrain TerrainPolicy::StableTerrain() const { return stable_; }
float TerrainPolicy::Confidence() const { return sample_.confidence; }
float TerrainPolicy::Distance() const { return sample_.first_edge_distance; }
float TerrainPolicy::StairScore() const { return sample_.stair_score; }
std::uint32_t TerrainPolicy::StairEdgeCount() const { return sample_.stair_edge_count; }
const std::string& TerrainPolicy::HealthState() const { return sample_.health_state; }
const std::string& TerrainPolicy::ValidationReason() const { return sample_.validation_reason; }

Primitive TerrainPolicy::TargetPrimitive() const { return stable_primitive_; }
Primitive TerrainPolicy::StablePrimitive() const { return stable_primitive_; }

double TerrainPolicy::MoveScale() const {
  switch (stable_) {
    case Terrain::kFlat: return config_.flat_scale;
    case Terrain::kCobblestone: return config_.cobblestone_scale;
    case Terrain::kStair: return config_.stair_scale;
    default: return config_.unknown_scale;
  }
}

double TerrainPolicy::EntryTimerS(SteadyTime now) const {
  if (stable_primitive_ != Primitive::kWalk || primitive_candidate_ != Primitive::kStair) {
    return 0.0;
  }
  return std::chrono::duration<double>(now - primitive_candidate_since_).count();
}

double TerrainPolicy::ExitTimerS(SteadyTime now) const {
  if (stable_primitive_ != Primitive::kStair || primitive_candidate_ != Primitive::kWalk) {
    return 0.0;
  }
  return std::chrono::duration<double>(now - primitive_candidate_since_).count();
}

const TerrainPolicyConfig& TerrainPolicy::Config() const { return config_; }

Terrain TerrainPolicy::QualifiedTerrain() const {
  if (!Healthy() || sample_.confidence < config_.min_confidence) return Terrain::kUnknown;
  return sample_.validated_terrain;
}

Primitive TerrainPolicy::PrimitiveEvidenceNow() const {
  if (!Healthy() || sample_.confidence < config_.min_confidence) return Primitive::kNone;
  switch (sample_.validated_terrain) {
    case Terrain::kFlat:
    case Terrain::kCobblestone:
      return Primitive::kWalk;
    case Terrain::kStair:
      // Fresh STAIR entry requires the first edge within the trigger window;
      // once STAIR is stable the distance gate no longer applies.
      if (stable_primitive_ == Primitive::kStair || StairDistanceAllowed()) {
        return Primitive::kStair;
      }
      return Primitive::kWalk;  // stair seen but still far: stay WALK
    default:
      return Primitive::kNone;  // UNKNOWN holds the current primitive
  }
}

const char* TerrainName(Terrain terrain) {
  switch (terrain) {
    case Terrain::kFlat: return "FLAT";
    case Terrain::kCobblestone: return "COBBLESTONE";
    case Terrain::kStair: return "STAIR";
    default: return "UNKNOWN";
  }
}

const char* PrimitiveName(Primitive primitive) {
  switch (primitive) {
    case Primitive::kWalk: return "WALK";
    case Primitive::kStair: return "STAIR";
    default: return "NONE";
  }
}

}  // namespace m1_terrain_strategy_switcher
