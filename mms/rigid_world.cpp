#include "rigid_world.hpp"
#include "collision_proxy.hpp"
#include "ppf_kernels.hpp"
#include "bridge_adapter.hpp"

#include <btBulletCollisionCommon.h>

#include <windows.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

namespace ppf::mms {
namespace {

constexpr float infinity = std::numeric_limits<float>::infinity();
constexpr uint32_t maxTimingRate = 1000;
constexpr uint32_t maxHullPoints = 65536;

// One body's optional collision points from the service-1.5 scene extension.
struct BodyHull {
    const float* points = nullptr;
    uint32_t pointCount = 0;
};

// Optional diagnostics only: MMS_PPF_TIMING enables a bounded QPC log, and
// MMS_PPF_TIMING_PATH overrides the default %TEMP%/mms_ppf_timing_<pid>.log.
// Both are read at world creation, so normal runs take the disabled path.
bool EnvEnabled(const wchar_t* name) {
    wchar_t value[8]{};
    const DWORD length = GetEnvironmentVariableW(name, value, 8);
    return length > 0 && value[0] != L'0';
}

std::wstring EnvValue(const wchar_t* name) {
    wchar_t value[MAX_PATH * 2]{};
    const DWORD length = GetEnvironmentVariableW(name, value, static_cast<DWORD>(sizeof(value) / sizeof(value[0])));
    return length > 0 ? std::wstring(value, length) : std::wstring{};
}

std::wstring DefaultTimingPath() {
    wchar_t directory[MAX_PATH + 1]{};
    const DWORD length = GetTempPathW(MAX_PATH + 1, directory);
    std::wstring path;
    if (length > 0) path.assign(directory, length);
    path += L"mms_ppf_timing_";
    path += std::to_wstring(GetCurrentProcessId());
    path += L".log";
    return path;
}

double ElapsedMilliseconds(const LARGE_INTEGER& begin, const LARGE_INTEGER& end) {
    static const LARGE_INTEGER frequency = [] {
        LARGE_INTEGER value{};
        QueryPerformanceFrequency(&value);
        return value;
    }();
    if (frequency.QuadPart <= 0) return 0.0;
    return 1000.0 * static_cast<double>(end.QuadPart - begin.QuadPart) /
        static_cast<double>(frequency.QuadPart);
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

bool ReadStepTiming(const MmsPhysicsStepV1& step, StepTiming& timing) {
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

btVector3 ReadVector(const float* v) { return {v[0], v[1], v[2]}; }

void WriteVector(float* out, const btVector3& v) {
    for (int axis = 0; axis < 3; ++axis) out[axis] = v[axis];
}

btTransform ReadPose(const float* matrix) {
    btTransform pose;
    pose.setFromOpenGLMatrix(matrix);
    return pose;
}

KernelVec3 KernelVector(const btVector3& v) { return {v.x(), v.y(), v.z()}; }

btVector3 RestrictTorque(const btVector3& arm, const btVector3& force) {
    const auto torque = PointTorque(KernelVector(arm), KernelVector(force));
    return {torque[0], torque[1], torque[2]};
}

btMatrix3x3 RotationMatrix(const btVector3& angle) {
    const auto r = RotationIncrement(KernelVector(angle));
    return {r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]};
}

template<std::size_t N> bool Finite(const float (&values)[N]) {
    return std::all_of(values, values + N, [](float value) { return std::isfinite(value); });
}

bool ValidPose(const float (&matrix)[16]) {
    constexpr float tolerance = .002f;
    if (!Finite(matrix) || std::abs(matrix[3]) > tolerance || std::abs(matrix[7]) > tolerance ||
        std::abs(matrix[11]) > tolerance || std::abs(matrix[15] - 1.f) > tolerance) return false;
    const auto x = ReadVector(matrix), y = ReadVector(matrix + 4), z = ReadVector(matrix + 8);
    return std::abs(x.length2() - 1.f) <= tolerance && std::abs(y.length2() - 1.f) <= tolerance &&
        std::abs(z.length2() - 1.f) <= tolerance && std::abs(x.dot(y)) <= tolerance &&
        std::abs(x.dot(z)) <= tolerance && std::abs(y.dot(z)) <= tolerance && x.cross(y).dot(z) > 0.f;
}

bool ValidState(const MmsPhysicsStateV1& state, uint64_t id) {
    return state.id == id && ValidPose(state.world) && Finite(state.linearVelocity) &&
        Finite(state.angularVelocity) && Finite(state.force) && Finite(state.torque);
}

bool ValidBody(const MmsPhysicsBodyV1& body) {
    if (!body.id || body.shape > MMS_PHYSICS_SHAPE_PLANE || body.motion > MMS_PHYSICS_MOTION_KINEMATIC ||
        !std::isfinite(body.margin) || body.margin < 0.f || !std::isfinite(body.friction) ||
        !std::isfinite(body.restitution) || !std::isfinite(body.linearDamping) ||
        !std::isfinite(body.angularDamping)) return false;
    if (body.motion == MMS_PHYSICS_MOTION_DYNAMIC &&
        (!(body.mass > 0.f) || !std::isfinite(1.f / body.mass) || !std::isfinite(body.mass) ||
         !Finite(body.inertia) || std::any_of(body.inertia, body.inertia + 3, [](float inertia) {
             return inertia < 0.f || (inertia > 0.f && !std::isfinite(1.f / inertia));
         }))) return false;
    if (body.shape == MMS_PHYSICS_SHAPE_PLANE) {
        return body.motion != MMS_PHYSICS_MOTION_DYNAMIC && Finite(body.plane) &&
            std::abs(ReadVector(body.plane).length2() - 1.f) < .002f;
    }
    if (!Finite(body.size) || body.size[0] <= 0.f) return false;
    if (body.shape == MMS_PHYSICS_SHAPE_BOX) return body.size[1] > 0.f && body.size[2] > 0.f;
    return body.shape != MMS_PHYSICS_SHAPE_CAPSULE_Y || body.size[1] >= 0.f;
}

bool ValidJoint(const MmsPhysicsJointV1& joint, uint32_t bodies) {
    return joint.bodyA < bodies && joint.bodyB < bodies && joint.bodyA != joint.bodyB &&
        ValidPose(joint.frameA) && ValidPose(joint.frameB) && Finite(joint.linearLower) &&
        Finite(joint.linearUpper) && Finite(joint.angularLower) && Finite(joint.angularUpper) &&
        Finite(joint.stiffness) && Finite(joint.damping) && Finite(joint.equilibrium);
}

uint64_t PairKey(uint32_t a, uint32_t b) {
    return (uint64_t{std::min(a, b)} << 32) | std::max(a, b);
}

struct Body {
    MmsPhysicsBodyV1 definition{};
    std::unique_ptr<btCollisionShape> shape;
    btCollisionObject collision;
    btVector3 linear{0, 0, 0}, angular{0, 0, 0}, inverseInertia{0, 0, 0};
    btMatrix3x3 worldInverseInertia{0, 0, 0, 0, 0, 0, 0, 0, 0};
    float inverseMass = 0.f;
    float feature = infinity;
    float radius = 0.f;

    const btTransform& Pose() const { return collision.getWorldTransform(); }

    void Initialize(const MmsPhysicsBodyV1& source, const MmsPhysicsStateV1& state, int index) {
        definition = source;
        switch (source.shape) {
        case MMS_PHYSICS_SHAPE_SPHERE:
            radius = feature = source.size[0];
            break;
        case MMS_PHYSICS_SHAPE_BOX:
            feature = std::min({source.size[0], source.size[1], source.size[2]});
            radius = ReadVector(source.size).length();
            break;
        case MMS_PHYSICS_SHAPE_CAPSULE_Y:
            feature = source.size[0];
            radius = feature + .5f * source.size[1];
            break;
        }
        shape = BuildCollisionProxy(source);
        collision.setCollisionShape(shape.get());
        collision.setWorldTransform(ReadPose(state.world));
        collision.setUserIndex(index);
        if (source.motion == MMS_PHYSICS_MOTION_DYNAMIC) {
            collision.setCollisionFlags(0);
            inverseMass = 1.f / source.mass;
            for (int axis = 0; axis < 3; ++axis) {
                if (source.inertia[axis] > 0.f) inverseInertia[axis] = 1.f / source.inertia[axis];
            }
        } else if (source.motion == MMS_PHYSICS_MOTION_KINEMATIC) {
            collision.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
        } else {
            collision.setCollisionFlags(btCollisionObject::CF_STATIC_OBJECT);
        }
    }

    uint32_t BuildHull(const BodyHull& hull) {
        // The analytic plane is never replaced by host points.
        if (definition.shape == MMS_PHYSICS_SHAPE_PLANE || !hull.points || hull.pointCount < 4) return 0;
        std::unique_ptr<btCollisionShape> proxy;
        try {
            proxy = BuildHullProxy(hull.points, hull.pointCount, definition.margin);
        } catch (...) {
            return 0; // keep the primitive proxy when the host cloud cannot build a hull
        }
        if (!proxy) return 0;
        // Contact width and CCD travel use the cloud's AABB: the feature is the
        // thinnest half extent, the radius is the bounding-sphere radius around
        // the body-local origin.
        btVector3 minimum(infinity, infinity, infinity), maximum(-infinity, -infinity, -infinity);
        float boundingRadius = 0.f;
        for (uint32_t i = 0; i < hull.pointCount; ++i) {
            const btVector3 point{hull.points[i * 3], hull.points[i * 3 + 1], hull.points[i * 3 + 2]};
            minimum.setMin(point);
            maximum.setMax(point);
            boundingRadius = std::max(boundingRadius, point.length());
        }
        const btVector3 halfExtent = (maximum - minimum) * .5f;
        feature = std::max(1e-4f, std::min({halfExtent.x(), halfExtent.y(), halfExtent.z()}));
        radius = std::max(boundingRadius, 1e-4f);
        shape = std::move(proxy);
        collision.setCollisionShape(shape.get());
        return LastHullVertexCount();
    }

    void Accelerate(const MmsPhysicsStateV1& state, float dt) {
        if (!inverseMass) return;
        const auto& basis = Pose().getBasis();
        worldInverseInertia = basis.scaled(inverseInertia) * basis.transpose();
        linear += ReadVector(state.force) * (dt * inverseMass);
        angular += worldInverseInertia * ReadVector(state.torque) * dt;
        linear *= std::pow(1.f - std::clamp(definition.linearDamping, 0.f, 1.f), dt);
        angular *= std::pow(1.f - std::clamp(definition.angularDamping, 0.f, 1.f), dt);
    }

    void Integrate(float dt) {
        if (!inverseMass) return;
        const auto origin = Pose().getOrigin() + linear * dt;
        auto offset = angular * dt;
        const float radians = offset.length();
        if (std::isfinite(radians) && radians > SIMD_2_PI) offset *= std::fmod(radians, SIMD_2_PI) / radians;
        const auto basis = RotationMatrix(offset) * Pose().getBasis();
        btQuaternion rotation;
        basis.getRotation(rotation);
        collision.setWorldTransform(btTransform(rotation.normalized(), origin));
    }
};

class PairFilter final : public btOverlapFilterCallback {
public:
    explicit PairFilter(const std::vector<Body>& bodies) : bodies_(bodies) {}

    std::unordered_set<uint64_t> disabled;

    bool needBroadphaseCollision(btBroadphaseProxy* first, btBroadphaseProxy* second) const override {
        const auto a = static_cast<const btCollisionObject*>(first->m_clientObject)->getUserIndex();
        const auto b = static_cast<const btCollisionObject*>(second->m_clientObject)->getUserIndex();
        const auto& left = bodies_[a];
        const auto& right = bodies_[b];
        return (left.inverseMass || right.inverseMass) &&
            (left.definition.collisionGroup & right.definition.collisionMask) &&
            (right.definition.collisionGroup & left.definition.collisionMask) &&
            !disabled.contains(PairKey(a, b));
    }

private:
    const std::vector<Body>& bodies_;
};

// A row operates on both rigid bodies through the reduced PDRD point Jacobian.
struct Row {
    Body* a;
    Body* b;
    btVector3 linear, angularA, angularB, responseA, responseB;
    float inverseMass;
    float impulse = 0.f;

    Row(Body& left, Body& right, const btVector3& direction,
        const btVector3& leftAngular, const btVector3& rightAngular)
        : a(&left), b(&right), linear(direction), angularA(leftAngular), angularB(rightAngular),
          responseA(left.worldInverseInertia * angularA), responseB(right.worldInverseInertia * angularB),
          inverseMass((left.inverseMass + right.inverseMass) * linear.length2() +
                      angularA.dot(responseA) + angularB.dot(responseB)) {}

    static Row Points(Body& a, Body& b, const btVector3& axis, const btVector3& pointA, const btVector3& pointB) {
        return {a, b, axis, RestrictTorque(pointA - a.Pose().getOrigin(), -axis),
            RestrictTorque(pointB - b.Pose().getOrigin(), axis)};
    }

    float Velocity() const {
        return linear.dot(b->linear - a->linear) + angularA.dot(a->angular) + angularB.dot(b->angular);
    }

    void Apply(float value) {
        const float delta = value - impulse;
        impulse = value;
        a->linear -= linear * (a->inverseMass * delta);
        b->linear += linear * (b->inverseMass * delta);
        a->angular += responseA * delta;
        b->angular += responseB * delta;
    }
};

struct JointRow {
    Row row;
    float bias, softness, minImpulse;

    void Solve() {
        const float delta = -(row.Velocity() + bias + softness * row.impulse) / (row.inverseMass + softness);
        row.Apply(std::max(minImpulse, row.impulse + delta));
    }
};

struct Contact {
    Row normal, tangentU, tangentV;
    float distance, width, friction, rebound;

    void Solve(float dt) {
        const float mass = normal.inverseMass;
        if (!(mass > 0.f)) return;
        const float freeVelocity = normal.Velocity() - mass * normal.impulse;
        const float gap = distance + dt * freeVelocity;
        if (gap >= 0.f && rebound <= freeVelocity) {
            normal.Apply(0.f);
        } else {
            const float stop = std::max(0.f, -gap / (dt * mass));
            float lower = 0.f, upper = stop;
            float impulse = std::clamp(normal.impulse, lower, upper);
            // Solve the implicit cubic contact potential in the scalar normal direction.
            constexpr float stiffnessScale = 32.f;
            const float forceScale = stiffnessScale / (mass * dt);
            for (int attempt = 0; attempt < 5 && lower < upper; ++attempt) {
                const float sample = width + gap + dt * mass * impulse;
                const auto barrier = CubicBarrier(sample, width);
                const float residual = impulse + forceScale * barrier.gradient;
                if (std::abs(residual) <= stop * 1e-5f) break;
                if (residual < 0.f) lower = impulse;
                else upper = impulse;
                const float jacobian = 1.f + stiffnessScale * barrier.curvature;
                const float candidate = impulse - residual / jacobian;
                impulse = candidate > lower && candidate < upper ? candidate : .5f * (lower + upper);
            }
            normal.Apply(std::max(impulse, (rebound - freeVelocity) / mass));
        }
        float u = FrictionImpulse(tangentU), v = FrictionImpulse(tangentV);
        const float length = std::hypot(u, v);
        const float cap = friction * normal.impulse;
        if (length > cap) {
            const float scale = cap / length;
            u *= scale;
            v *= scale;
        }
        tangentU.Apply(u);
        tangentV.Apply(v);
    }

    static float FrictionImpulse(const Row& row) {
        return row.inverseMass > 0.f ? row.impulse - row.Velocity() / row.inverseMass : 0.f;
    }
};

struct AngularCoordinates {
    btVector3 angle;
    btVector3 derivative[3];
};

AngularCoordinates ReadAngles(const btMatrix3x3& a, const btMatrix3x3& b) {
    // The host uses XYZ Euler angles of the transposed A-relative-to-B basis.
    // Differentiate those coordinates in world space, including their signs.
    const auto relative = b.transpose() * a;
    const float sine = std::clamp(relative[0][2], -1.f, 1.f);
    const auto x = b.getColumn(0), z = a.getColumn(2);
    const float cosineSquared = z.cross(x).length2();
    if (cosineSquared < 1e-6f) {
        const float angle = std::atan2(sine * relative[1][0], relative[1][1]);
        return {{angle, std::copysign(float{SIMD_HALF_PI}, sine), 0.f},
            {x, b * btVector3(0.f, std::cos(angle), std::sin(angle)), btVector3(0, 0, 0)}};
    }
    return {{std::atan2(-relative[1][2], relative[2][2]), std::asin(sine),
             std::atan2(-relative[0][1], relative[0][0])},
        {(x - z * sine) / cosineSquared, z.cross(x).normalized(), (z - x * sine) / cosineSquared}};
}

class World {
public:
    explicit World(const MmsPhysicsSceneV1& scene, const EngineSettings* settings,
                   const std::vector<BodyHull>& hulls)
        : settings_(settings), bodies_(scene.bodyCount), result_(scene.bodyCount), filter_(bodies_),
          dispatcher_(&configuration_), collision_(&dispatcher_, &broadphase_, &configuration_) {
        joints_.reserve(scene.jointCount);
        for (uint32_t i = 0; i < scene.jointCount; ++i) {
            const auto& joint = scene.joints[i];
            joints_.push_back({joint, ReadPose(joint.frameA), ReadPose(joint.frameB)});
            if (joint.disableLinkedCollision) filter_.disabled.insert(PairKey(joint.bodyA, joint.bodyB));
        }
        broadphase_.getOverlappingPairCache()->setOverlapFilterCallback(&filter_);
        timingEnabled_ = EnvEnabled(L"MMS_PPF_TIMING");
        if (timingEnabled_) {
            std::wstring path = EnvValue(L"MMS_PPF_TIMING_PATH");
            if (path.empty()) path = DefaultTimingPath();
            timingLog_ = _wfopen(path.c_str(), L"a");
            if (!timingLog_) timingEnabled_ = false;
        }
        LARGE_INTEGER hullBuildStart{};
        if (timingEnabled_) QueryPerformanceCounter(&hullBuildStart);
        for (uint32_t i = 0; i < scene.bodyCount; ++i) {
            auto& body = bodies_[i];
            body.Initialize(scene.bodies[i], scene.initialStates[i], static_cast<int>(i));
            const uint32_t hullVertices = body.BuildHull(hulls[i]);
            if (hullVertices) {
                ++hullCount_;
                hullVertexTotal_ += hullVertices;
                hullVertexMax_ = std::max(hullVertexMax_, hullVertices);
            }
            collision_.addCollisionObject(&body.collision, body.definition.collisionGroup, body.definition.collisionMask);
            smallestFeature_ = std::min(smallestFeature_, body.feature);
        }
        if (timingEnabled_) {
            LARGE_INTEGER hullBuildEnd{};
            QueryPerformanceCounter(&hullBuildEnd);
            hullBuildMs_ = ElapsedMilliseconds(hullBuildStart, hullBuildEnd);
        }
    }

    ~World() {
        if (!timingLog_) return;
        const double steps = static_cast<double>(timingSteps_);
        const double averageStep = timingSteps_ ? timingStepSumMs_ / steps : 0.0;
        const double minimumStep = timingSteps_ ? timingStepMinMs_ : 0.0;
        const double averageContact = timingSteps_ ? timingContactSumMs_ / steps : 0.0;
        const double averageSolve = timingSteps_ ? timingSolveSumMs_ / steps : 0.0;
        std::fprintf(timingLog_,
            "summary steps=%llu avgStepMs=%.3f minStepMs=%.3f maxStepMs=%.3f "
            "avgContactMs=%.3f avgSolveMs=%.3f hullBuildMs=%.3f hulls=%u "
            "hullVertexTotal=%llu hullVertexMax=%u\n",
            timingSteps_, averageStep, minimumStep, timingStepMaxMs_, averageContact,
            averageSolve, hullBuildMs_, hullCount_, hullVertexTotal_, hullVertexMax_);
        std::fclose(timingLog_);
        timingLog_ = nullptr;
    }

    MmsResult Step(const MmsPhysicsStepV1& step) {
        StepTiming timing{};
        const bool timed = ReadStepTiming(step, timing);
        LARGE_INTEGER diagnosticStart{};
        if (timingEnabled_) QueryPerformanceCounter(&diagnosticStart);
        // Wall-clock cost is only tracked for the optional timed record; the
        // legacy path keeps its original behavior with no pacing.
        const auto stepStart = timed ? std::chrono::steady_clock::now()
                                     : std::chrono::steady_clock::time_point{};
        if (step.stateCount != bodies_.size() || (step.stateCount && (!step.input || !step.output)) ||
            !std::isfinite(step.seconds) || step.seconds <= 0.f || !std::isfinite(step.erp) ||
            !std::isfinite(step.cfm) || step.cfm < 0.f) return MMS_E_ARGUMENT;

        // The engine setting replaces the fixed substep ceiling for this step.
        const unsigned substepLimit = settings_
            ? std::clamp(settings_->maxSubsteps, 1u, defaultMaxSubsteps)
            : defaultMaxSubsteps;
        unsigned substeps = 1;
        for (std::size_t i = 0; i < bodies_.size(); ++i) {
            auto& body = bodies_[i];
            const auto& state = step.input[i];
            if (!ValidState(state, body.definition.id)) return MMS_E_ARGUMENT;
            body.collision.setWorldTransform(ReadPose(state.world));
            body.linear = ReadVector(state.linearVelocity);
            body.angular = ReadVector(state.angularVelocity);
            if (body.definition.motion == MMS_PHYSICS_MOTION_STATIC || !std::isfinite(smallestFeature_)) continue;
            // A heavy PMX body's gravity force can overflow a squared length
            // even though its acceleration is only the scene gravity.
            const auto acceleration = ReadVector(state.force) * body.inverseMass;
            const float travel = (body.linear.length() + body.angular.length() * body.radius +
                acceleration.length() * step.seconds) * step.seconds;
            const float required = std::ceil(travel / std::max(1e-6f, .5f * smallestFeature_));
            if (!std::isfinite(required)) return MMS_E_FAILED;
            substeps = std::max(substeps,
                static_cast<unsigned>(std::min(required, static_cast<float>(substepLimit))));
        }
        if (timed) {
            // The host calibrates its rate-dependent constants against referenceRateHz
            // authored steps per authored second, so the solver should also consume its
            // steps at that rate. Normalizing the substep count keeps the internal dt at
            // 1/referenceRateHz authored seconds when the playback frame rate changes the
            // authored step length; a physics rate already above the reference keeps
            // its own smaller step.
            constexpr float rateEpsilon = 1e-4f;
            const float referenceSteps = std::ceil(
                step.seconds * static_cast<float>(timing.referenceRateHz) - rateEpsilon);
            const auto normalized = static_cast<unsigned>(
                std::clamp(referenceSteps, 1.f, static_cast<float>(substepLimit)));
            substeps = std::min(std::max(substeps, normalized), substepLimit);
            // Real-time budget: the host dispatches one step per 1/stepRateHz wall
            // seconds, independent of the playback frame rate. Cap the substeps to
            // the measured affordable count so a heavy scene loses precision
            // instead of stalling the playback clock. Without a cost sample the
            // pace is the configured maximum, so the first step keeps the requested precision.
            const auto pace = PacedSubsteps(StepWallBudget(timing.stepRateHz, timing.frameBudgetSeconds),
                stepCost_, lastSubsteps_, substepLimit);
            substeps = SubstepsWithinPace(substeps, pace, substepLimit);
        }

        // The host may seek or replace velocities between calls. Start contact generation from its snapshot.
        for (int i = 0; i < dispatcher_.getNumManifolds(); ++i) {
            dispatcher_.clearManifold(dispatcher_.getManifoldByIndexInternal(i));
        }
        const float dt = step.seconds / substeps;
        const float erp = std::clamp(step.erp, 0.f, 1.f);
        const auto iterations = std::clamp(step.solverIterations, 1u, 128u);
        double contactMs = 0.0;
        double solveMs = 0.0;
        for (unsigned substep = 0; substep < substeps; ++substep) {
            for (std::size_t i = 0; i < bodies_.size(); ++i) bodies_[i].Accelerate(step.input[i], dt);
            BuildJoints(dt, erp, step.cfm);
            LARGE_INTEGER phaseStart{}, phaseEnd{};
            if (timingEnabled_) QueryPerformanceCounter(&phaseStart);
            BuildContacts(dt, erp);
            if (timingEnabled_) {
                QueryPerformanceCounter(&phaseEnd);
                contactMs += ElapsedMilliseconds(phaseStart, phaseEnd);
                QueryPerformanceCounter(&phaseStart);
            }
            for (unsigned iteration = 0; iteration < iterations; ++iteration) {
                for (auto& joint : jointRows_) joint.Solve();
                for (auto& contact : contacts_) contact.Solve(dt);
            }
            if (timingEnabled_) {
                QueryPerformanceCounter(&phaseEnd);
                solveMs += ElapsedMilliseconds(phaseStart, phaseEnd);
            }
            for (auto& body : bodies_) body.Integrate(dt);
            for (const auto& body : bodies_) {
                if (!body.inverseMass) continue;
                float matrix[16];
                body.Pose().getOpenGLMatrix(matrix);
                if (!ValidPose(matrix) || !std::isfinite(body.linear.length2()) ||
                    !std::isfinite(body.angular.length2())) return MMS_E_FAILED;
            }
        }

        for (std::size_t i = 0; i < bodies_.size(); ++i) {
            const auto& body = bodies_[i];
            auto& output = result_[i];
            output = step.input[i];
            if (!body.inverseMass) continue;
            body.Pose().getOpenGLMatrix(output.world);
            WriteVector(output.linearVelocity, body.linear);
            WriteVector(output.angularVelocity, body.angular);
        }
        if (step.stateCount) std::copy(result_.begin(), result_.end(), step.output);
        if (timingEnabled_) {
            LARGE_INTEGER diagnosticEnd{};
            QueryPerformanceCounter(&diagnosticEnd);
            const double stepMs = ElapsedMilliseconds(diagnosticStart, diagnosticEnd);
            ++timingSteps_;
            timingStepSumMs_ += stepMs;
            timingStepMinMs_ = std::min(timingStepMinMs_, stepMs);
            timingStepMaxMs_ = std::max(timingStepMaxMs_, stepMs);
            timingContactSumMs_ += contactMs;
            timingSolveSumMs_ += solveMs;
            std::fprintf(timingLog_,
                "step=%llu substeps=%u stepMs=%.3f contactMs=%.3f solveMs=%.3f\n",
                timingSteps_, substeps, stepMs, contactMs, solveMs);
        }
        if (timed) {
            stepCost_ = UpdateStepCost(stepCost_,
                std::chrono::duration<float>(std::chrono::steady_clock::now() - stepStart).count());
            lastSubsteps_ = substeps;
        }
        return MMS_OK;
    }

private:
    struct BoneJoint {
        MmsPhysicsJointV1 definition;
        btTransform localA, localB;
    };

    void BuildContacts(float dt, float erp) {
        contacts_.clear();
        collision_.performDiscreteCollisionDetection();
        for (int i = 0; i < dispatcher_.getNumManifolds(); ++i) {
            const auto* manifold = dispatcher_.getManifoldByIndexInternal(i);
            auto& a = bodies_[manifold->getBody0()->getUserIndex()];
            auto& b = bodies_[manifold->getBody1()->getUserIndex()];
            const float feature = std::min(a.feature, b.feature);
            const float width = std::max(1e-5f, feature * .02f);
            const float friction = std::clamp(a.definition.friction * b.definition.friction, 0.f, 10.f);
            const float restitution = std::clamp(a.definition.restitution * b.definition.restitution, 0.f, 1.f);
            for (int j = 0; j < manifold->getNumContacts(); ++j) {
                const auto& point = manifold->getContactPoint(j);
                const auto axis = -point.m_normalWorldOnB;
                const auto& p = point.getPositionWorldOnA();
                const auto& q = point.getPositionWorldOnB();
                auto normal = Row::Points(a, b, axis, p, q);
                if (!(normal.inverseMass > 0.f)) continue;
                const float distance = point.getDistance();
                const float closing = normal.Velocity();
                const float speedForBounce = std::max(.05f, width / dt);
                const float rebound = restitution > 0.f && distance <= 0.f && closing < -speedForBounce
                    ? -closing * restitution : -infinity;
                const float gap = distance < 0.f ? std::max(distance * erp, -.2f * feature) : distance;
                btVector3 u, v;
                btPlaneSpace1(axis, u, v);
                contacts_.push_back({normal, Row::Points(a, b, u, p, q), Row::Points(a, b, v, p, q),
                                     gap, width, friction, rebound});
            }
        }
    }

    void AddJointAxis(Row row, const MmsPhysicsJointV1& joint, int axis, float value,
                      float lower, float upper, float dt, float erp, float cfm) {
        if (!(row.inverseMass > 0.f)) return;
        const auto delta = [axis](float difference) {
            return axis < 3 ? difference : std::remainder(difference, float{SIMD_2_PI});
        };
        if (joint.springEnabled[axis] && lower != upper) {
            const float stiffness = std::max(0.f, joint.stiffness[axis]);
            const float damping = std::max(0.f, joint.damping[axis]);
            const float impedance = damping + dt * stiffness;
            if (impedance > 0.f) {
                jointRows_.push_back({row, stiffness / impedance * delta(value - joint.equilibrium[axis]),
                                      cfm + 1.f / (dt * impedance), -infinity});
            }
        }
        if (lower > upper) return;
        if (lower == upper) {
            jointRows_.push_back({row, delta(value - lower) * erp / dt, cfm, -infinity});
            return;
        }
        const auto bias = [dt, erp](float gap) { return gap * (gap < 0.f ? erp : 1.f) / dt; };
        // Use the nearest endpoint for wrapped angles outside the allowed interval.
        if (axis >= 3 && (value < lower || value > upper)) {
            const float toLower = delta(value - lower), toUpper = delta(upper - value);
            if (std::abs(toLower) <= std::abs(toUpper)) value = lower - std::abs(toLower);
            else value = upper + std::abs(toUpper);
        }
        jointRows_.push_back({row, bias(value - lower), cfm, 0.f});
        Row reverse(*row.a, *row.b, -row.linear, -row.angularA, -row.angularB);
        jointRows_.push_back({reverse, bias(upper - value), cfm, 0.f});
    }

    void BuildJoints(float dt, float erp, float cfm) {
        jointRows_.clear();
        for (const auto& binding : joints_) {
            const auto& joint = binding.definition;
            auto& a = bodies_[joint.bodyA];
            auto& b = bodies_[joint.bodyB];
            if (!a.inverseMass && !b.inverseMass) continue;
            const auto frameA = a.Pose() * binding.localA;
            const auto frameB = b.Pose() * binding.localB;
            const auto& reference = joint.useLinearReferenceFrameA ? frameA : frameB;
            const auto& other = joint.useLinearReferenceFrameA ? frameB : frameA;
            const auto displacement = frameB.getOrigin() - frameA.getOrigin();
            for (int axis = 0; axis < 3; ++axis) {
                const auto direction = reference.getBasis().getColumn(axis);
                // The rotating reference contributes to the lever arm at the other frame's point.
                const auto row = Row::Points(a, b, direction, other.getOrigin(), other.getOrigin());
                AddJointAxis(row, joint, axis, direction.dot(displacement), joint.linearLower[axis],
                             joint.linearUpper[axis], dt, erp, cfm);
            }
            const auto angular = ReadAngles(frameA.getBasis(), frameB.getBasis());
            for (int axis = 0; axis < 3; ++axis) {
                const auto& direction = angular.derivative[axis];
                const Row row(a, b, {0, 0, 0}, direction, -direction);
                AddJointAxis(row, joint, axis + 3, angular.angle[axis], joint.angularLower[axis],
                             joint.angularUpper[axis], dt, erp, cfm);
            }
        }
    }

    const EngineSettings* settings_ = nullptr;
    std::vector<Body> bodies_;
    std::vector<MmsPhysicsStateV1> result_;
    std::vector<BoneJoint> joints_;
    std::vector<JointRow> jointRows_;
    std::vector<Contact> contacts_;
    float smallestFeature_ = infinity;
    float stepCost_ = 0.f;
    unsigned lastSubsteps_ = 0;
    // Diagnostics state is inert unless MMS_PPF_TIMING was set at creation.
    bool timingEnabled_ = false;
    std::FILE* timingLog_ = nullptr;
    unsigned long long timingSteps_ = 0;
    double timingStepSumMs_ = 0.0;
    double timingStepMinMs_ = std::numeric_limits<double>::infinity();
    double timingStepMaxMs_ = 0.0;
    double timingContactSumMs_ = 0.0;
    double timingSolveSumMs_ = 0.0;
    double hullBuildMs_ = 0.0;
    unsigned hullCount_ = 0;
    unsigned long long hullVertexTotal_ = 0;
    unsigned hullVertexMax_ = 0;
    PairFilter filter_;
    btDefaultCollisionConfiguration configuration_;
    btCollisionDispatcher dispatcher_;
    btDbvtBroadphase broadphase_;
    btCollisionWorld collision_;
};

} // namespace

struct WorldSlot {
    World* local = nullptr;
    BridgeWorld* bridge = nullptr;
};

MmsResult MMS_CALL CreateWorld(void* user, const MmsPhysicsSceneV1* scene, MmsPhysicsWorld* out) noexcept {
    if (!out) return MMS_E_ARGUMENT;
    *out = nullptr;
    if (!scene || scene->h.size < sizeof(*scene)) return MMS_E_ARGUMENT;
    if (scene->h.major != 1 || scene->h.minor > 1) return MMS_E_VERSION;
    const bool meshScene = scene->h.minor >= 1;
    if (meshScene && scene->h.size < sizeof(MmsPhysicsSceneV1_1)) return MMS_E_ARGUMENT;
    if (scene->bodyCount > std::numeric_limits<int>::max() ||
        (scene->bodyCount && (!scene->bodies || !scene->initialStates)) ||
        (scene->jointCount && !scene->joints)) return MMS_E_ARGUMENT;
    try {
        // Optional service-1.5 hull list. The first entry for a body wins and
        // later duplicates are ignored; the host owns the point arrays for this
        // call only and the collision proxies copy what they need.
        std::vector<BodyHull> hulls(scene->bodyCount);
        if (meshScene) {
            const auto& mesh = *reinterpret_cast<const MmsPhysicsSceneV1_1*>(scene);
            if (mesh.hullCount && !mesh.hulls) return MMS_E_ARGUMENT;
            std::vector<bool> assigned(scene->bodyCount, false);
            for (uint32_t i = 0; i < mesh.hullCount; ++i) {
                const auto& entry = mesh.hulls[i];
                if (entry.bodyIndex >= scene->bodyCount || entry.pointCount > maxHullPoints ||
                    (entry.pointCount && !entry.points)) return MMS_E_ARGUMENT;
                if (assigned[entry.bodyIndex]) continue;
                assigned[entry.bodyIndex] = true;
                for (uint64_t axis = 0; axis < static_cast<uint64_t>(entry.pointCount) * 3; ++axis) {
                    if (!std::isfinite(entry.points[axis])) return MMS_E_ARGUMENT;
                }
                hulls[entry.bodyIndex] = {entry.points, entry.pointCount};
            }
        }
        std::unordered_set<uint64_t> ids;
        for (uint32_t i = 0; i < scene->bodyCount; ++i) {
            const auto& body = scene->bodies[i];
            if (!ValidBody(body) || !ValidState(scene->initialStates[i], body.id) || !ids.insert(body.id).second) {
                return MMS_E_ARGUMENT;
            }
        }
        for (uint32_t i = 0; i < scene->jointCount; ++i) {
            if (!ValidJoint(scene->joints[i], scene->bodyCount)) return MMS_E_ARGUMENT;
        }
        if (EnvEnabled(L"MMS_PPF_BRIDGE")) {
            std::string why;
            if (auto* bridge = BridgeWorld::Create(*scene,
                    meshScene ? reinterpret_cast<const MmsPhysicsSceneV1_1*>(scene) : nullptr, why)) {
                auto* slot = new WorldSlot;
                slot->bridge = bridge;
                *out = reinterpret_cast<MmsPhysicsWorld>(slot);
                std::fprintf(stderr, "MMS_PPF_BRIDGE active: bodies=%u joints=%u\n",
                             scene->bodyCount, scene->jointCount);
                return MMS_OK;
            }
            const std::string trace = "MMS_PPF_BRIDGE fallback: " + why + "\n";
            OutputDebugStringA(trace.c_str());
            std::fprintf(stderr, "%s", trace.c_str());
        }
        auto* slot = new WorldSlot;
        slot->local = new World(*scene, static_cast<const EngineSettings*>(user), hulls);
        *out = reinterpret_cast<MmsPhysicsWorld>(slot);
        return MMS_OK;
    } catch (const std::bad_alloc&) {
        return MMS_E_MEMORY;
    } catch (...) {
        return MMS_E_FAILED;
    }
}

MmsResult MMS_CALL StepWorld(void*, MmsPhysicsWorld world, const MmsPhysicsStepV1* step) noexcept {
    if (!world || !step || step->h.size < sizeof(*step)) return MMS_E_ARGUMENT;
    if (step->h.major != 1) return MMS_E_VERSION;
    // minor 1 carries the optional timing attributes; a solver that did not
    // advertise MMS_PHYSICS_CAP_STEP_TIMING keeps seeing minor 0 and the legacy
    // base fields, and a malformed extended record falls back to those fields.
    try {
        auto* slot = reinterpret_cast<WorldSlot*>(world);
        if (slot->bridge) return slot->bridge->Step(*step);
        return slot->local->Step(*step);
    } catch (const std::bad_alloc&) {
        return MMS_E_MEMORY;
    } catch (...) {
        return MMS_E_FAILED;
    }
}

void MMS_CALL DestroyWorld(void*, MmsPhysicsWorld world) noexcept {
    auto* slot = reinterpret_cast<WorldSlot*>(world);
    if (!slot) return;
    delete slot->bridge;
    delete slot->local;
    delete slot;
}

} // namespace ppf::mms
