#pragma once

#include <mms/physics_backend.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace ppf::mms {

inline constexpr uint64_t capabilities = MMS_PHYSICS_CAP_SPHERE | MMS_PHYSICS_CAP_BOX |
    MMS_PHYSICS_CAP_CAPSULE_Y | MMS_PHYSICS_CAP_PLANE | MMS_PHYSICS_CAP_KINEMATIC |
    MMS_PHYSICS_CAP_SPRING_6DOF;

// Engine-level settings exposed through service 1.4. The host persists them per
// engine and replays them through applySettings; worlds read the live values, so
// a confirmed change applies without recreating the scene.
inline constexpr unsigned defaultMaxSubsteps = 8;

struct EngineSettings {
    enum class ComputeDevice : uint32_t { cpu, cuda };
    ComputeDevice computeDevice = ComputeDevice::cpu;
    unsigned maxSubsteps = defaultMaxSubsteps;
    // Which solver answers the scene. The local one is the built-in Bullet/PDRD
    // loop this plugin has always shipped; upstream hands the whole scene to
    // ppf_mms_bridge.dll, the complete PPF solver. Upstream is correct on the
    // measured scenes but needs seconds per step on the CPU backend, so it is a
    // per-engine choice rather than the default.
    enum class SolverBackend : uint32_t { local, upstream };
    SolverBackend solver = SolverBackend::local;
};

// Real-time pacing from the optional service-1.3 step timing. These helpers are
// pure so the smoke test can assert the decision boundaries without depending on
// wall-clock jitter.
inline constexpr float stepBudgetShare = .85f;
inline constexpr float stepCostSmoothing = .2f;

// Wall-clock seconds available to one solver step. Only a real-time host passes
// a positive frame budget; full-computation paths (frame-step recording, image
// sequence export, offline bake) pass zero, which returns +infinity so no
// real-time budget applies and the normalized substeps are computed in full.
inline float StepWallBudget(uint32_t stepRateHz, float frameBudgetSeconds) {
    if (!(frameBudgetSeconds > 0.f) || !std::isfinite(frameBudgetSeconds)) {
        return std::numeric_limits<float>::infinity();
    }
    const float stepBudget = stepRateHz ? 1.f / static_cast<float>(stepRateHz) : 0.f;
    return std::min(stepBudget, frameBudgetSeconds);
}

// 0.8 old + 0.2 new; the first usable sample initializes the estimate instead
// of blending it with an unmeasured zero.
inline float UpdateStepCost(float previous, float sample) {
    if (!(sample > 0.f) || !std::isfinite(sample)) return previous;
    if (!(previous > 0.f) || !std::isfinite(previous)) return sample;
    return previous + stepCostSmoothing * (sample - previous);
}

// Substep count that fits the host wall budget at the measured cost. A missing
// sample keeps the full requested precision (maxSubsteps), and a +infinity
// budget (full-computation path) does too. The floor result is clamped before
// the unsigned conversion so an infinite budget never reaches the cast.
inline unsigned PacedSubsteps(float wallBudget, float emaStepSeconds, unsigned lastSubsteps,
                              unsigned maxSubsteps) {
    if (!(lastSubsteps > 0u) || !(emaStepSeconds > 0.f) || !std::isfinite(emaStepSeconds) ||
        !(wallBudget > 0.f)) return maxSubsteps;
    const float costPerSubstep = emaStepSeconds / static_cast<float>(lastSubsteps);
    const float affordable = std::floor(wallBudget * stepBudgetShare / costPerSubstep);
    return static_cast<unsigned>(std::clamp(affordable, 1.f, static_cast<float>(maxSubsteps)));
}

// Final count: precision may be reduced to the pace, never below one substep.
inline unsigned SubstepsWithinPace(unsigned normalized, unsigned pace, unsigned maxSubsteps) {
    return std::clamp(std::min(normalized, pace), 1u, maxSubsteps);
}

// Optional service-1.3 step attributes. The host marks such a step with
// h.minor >= 1 and a size covering MmsPhysicsStepV1_1; the base fields keep
// their original meaning (seconds is authored 30 fps timeline time).
struct StepTiming {
    float timelineSpeed;
    uint32_t stepRateHz;
    uint32_t referenceRateHz;
    float frameBudgetSeconds;
};

inline constexpr uint32_t maxTimingRate = 1000;

inline bool ReadStepTiming(const MmsPhysicsStepV1& step, StepTiming& timing) {
    if (step.h.minor < 1 || step.h.size < sizeof(MmsPhysicsStepV1_1)) return false;
    const auto& timed = reinterpret_cast<const MmsPhysicsStepV1_1&>(step);
    // A malformed record keeps the legacy base fields instead of failing the step.
    if (!std::isfinite(timed.timelineSpeed) || !(timed.timelineSpeed > 0.f)) return false;
    if (timed.stepRateHz < 1 || timed.stepRateHz > maxTimingRate) return false;
    if (timed.referenceRateHz < 1 || timed.referenceRateHz > maxTimingRate) return false;
    // The host frame budget is wall-clock seconds per catch-up pass; zero means
    // offline simulation and is valid, negative or over one second is malformed.
    if (!std::isfinite(timed.frameBudgetSeconds) || timed.frameBudgetSeconds < 0.f ||
        timed.frameBudgetSeconds > 1.f) return false;
    timing = {timed.timelineSpeed, timed.stepRateHz, timed.referenceRateHz, timed.frameBudgetSeconds};
    return true;
}

MmsResult MMS_CALL CreateWorld(void*, const MmsPhysicsSceneV1*, MmsPhysicsWorld*) noexcept;
MmsResult MMS_CALL StepWorld(void*, MmsPhysicsWorld, const MmsPhysicsStepV1*) noexcept;
void MMS_CALL DestroyWorld(void*, MmsPhysicsWorld) noexcept;

} // namespace ppf::mms
