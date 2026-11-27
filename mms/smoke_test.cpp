#include <mms/physics_backend.h>
#include <windows.h>

#include "bridge_adapter.hpp"
#include "rigid_world.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numbers>
#include <sstream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace {

void Check(bool pass, const char* message) {
    if (pass) return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
}

std::string TempFilePath(const std::string& name) {
    char directory[MAX_PATH + 1]{};
    const DWORD length = GetTempPathA(MAX_PATH + 1, directory);
    std::string path = length > 0 ? std::string(directory, length) : std::string(".\\");
    path += name;
    return path;
}

std::string ReadTextFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

bool FileExists(const std::string& path) {
    return GetFileAttributesA(path.c_str()) != INVALID_FILE_ATTRIBUTES;
}

std::vector<float> DenseSphereCloud() {
    constexpr int densePointCount = 512;
    constexpr float goldenAngle = 2.39996322972865332f;
    std::vector<float> cloud;
    cloud.reserve(densePointCount * 3);
    for (int i = 0; i < densePointCount; ++i) {
        const float y = 1.f - 2.f * (static_cast<float>(i) + .5f) / densePointCount;
        const float radius = std::sqrt(std::max(0.f, 1.f - y * y));
        const float azimuth = goldenAngle * static_cast<float>(i);
        cloud.insert(cloud.end(),
            {.5f * radius * std::cos(azimuth), .5f * y, .5f * radius * std::sin(azimuth)});
    }
    return cloud;
}

struct Host {
    MmsPhysicsSolverV1 solver{};
    bool active = false;
    bool closing = false;
    uint16_t supportedMinor = 0;
    std::array<uint16_t, 4> requestedMinor{};
    unsigned queries = 0;
    void* settingsUser = nullptr;
    const char* (MMS_CALL* settingsSchema)(void*) = nullptr;
    MmsResult (MMS_CALL* applySettings)(void*, const char*) = nullptr;

    static MmsResult Query(void* context, MmsString name, uint32_t major, uint32_t minor, uint32_t size, void* out) {
        auto& host = *static_cast<Host*>(context);
        Check(host.queries < host.requestedMinor.size(), "the plugin queries the backend service at most four times");
        host.requestedMinor[host.queries++] = static_cast<uint16_t>(minor);
        if (std::string_view(name.data, name.bytes) != MMS_PHYSICS_BACKEND_SERVICE) return MMS_E_NOT_FOUND;
        if (major != 1 || minor > host.supportedMinor) return MMS_E_VERSION;
        if (size < sizeof(MmsPhysicsBackendApiV1)) return MMS_E_ARGUMENT;
        *static_cast<MmsPhysicsBackendApiV1*>(out) = {{sizeof(MmsPhysicsBackendApiV1), 1, static_cast<uint16_t>(minor)}, context,
            [](void* user, const MmsPhysicsSolverV1* solver, MmsHandle* handle) -> MmsResult {
                auto& host = *static_cast<Host*>(user);
                Check(!host.solver.create, "a plugin registers only one solver");
                host.settingsUser = solver->user;
                host.settingsSchema = nullptr;
                host.applySettings = nullptr;
                if (solver->h.major == 1 && solver->h.size == sizeof(MmsPhysicsSolverWithSettingsV1)) {
                    Check(solver->h.minor == MMS_PHYSICS_BACKEND_SETTINGS_MINOR, "settings solver ABI");
                    const auto* extended = reinterpret_cast<const MmsPhysicsSolverWithSettingsV1*>(solver);
                    Check(extended->settingsSchema && extended->applySettings, "settings callbacks");
                    host.settingsSchema = extended->settingsSchema;
                    host.applySettings = extended->applySettings;
                } else {
                    Check(solver->h.major == 1 && solver->h.minor == 0 &&
                          solver->h.size == sizeof(*solver), "rigid solver ABI");
                }
                host.solver = *solver;
                *handle = 12;
                return MMS_OK;
            }, nullptr, [](void* user, MmsHandle handle) -> MmsResult {
                auto& host = *static_cast<Host*>(user);
                Check(handle == 12 && host.solver.create, "select registered solver");
                host.active = true;
                return MMS_OK;
            }, [](void* user, MmsHandle handle) -> MmsResult {
                auto& host = *static_cast<Host*>(user);
                if (host.closing) return MMS_E_NOT_READY;
                if (handle != 12 || !host.solver.create) return MMS_E_NOT_FOUND;
                host.solver = {};
                host.active = false;
                return MMS_OK;
            }};
        return MMS_OK;
    }
};

void Identity(float (&matrix)[16]) {
    for (auto& value : matrix) value = 0.f;
    matrix[0] = matrix[5] = matrix[10] = matrix[15] = 1.f;
}

void RotateZ(float (&matrix)[16], float angle) {
    matrix[0] = matrix[5] = std::cos(angle);
    matrix[1] = std::sin(angle);
    matrix[4] = -matrix[1];
}

MmsPhysicsBodyV1 Body(uint64_t id, uint32_t shape, uint32_t motion = MMS_PHYSICS_MOTION_DYNAMIC) {
    MmsPhysicsBodyV1 body{};
    body.id = id;
    body.shape = shape;
    body.motion = motion;
    body.size[0] = .5f;
    body.size[1] = .5f;
    body.size[2] = .5f;
    body.plane[1] = 1.f;
    body.mass = 2.f;
    body.inertia[0] = body.inertia[1] = body.inertia[2] = 1.f;
    body.margin = .025f;
    body.friction = .8f;
    body.collisionGroup = 1;
    body.collisionMask = -1;
    return body;
}

MmsPhysicsStateV1 Pose(uint64_t id, float x = 0.f, float y = 0.f) {
    MmsPhysicsStateV1 state{};
    state.id = id;
    Identity(state.world);
    state.world[12] = x;
    state.world[13] = y;
    return state;
}

MmsPhysicsJointV1 FreeJoint() {
    MmsPhysicsJointV1 joint{};
    joint.bodyB = 1;
    joint.useLinearReferenceFrameA = 1;
    Identity(joint.frameA);
    Identity(joint.frameB);
    for (int i = 0; i < 3; ++i) {
        joint.linearLower[i] = joint.angularLower[i] = 1.f;
        joint.linearUpper[i] = joint.angularUpper[i] = -1.f;
    }
    return joint;
}

struct Timing {
    float seconds;
    float timelineSpeed;
    uint32_t stepRateHz;
    uint32_t referenceRateHz;
    float frameBudgetSeconds = 0.f;
};

// One body's hull points for the service-1.5 extended scene. The points are
// body-local and must stay alive for the create call only.
struct HullDefinition {
    uint32_t bodyIndex;
    std::vector<float> points;
};

template<std::size_t N>
MmsResult CreateMeshWorld(const MmsPhysicsSolverV1& api, const std::array<MmsPhysicsBodyV1, N>& bodies,
                          const std::array<MmsPhysicsStateV1, N>& initial,
                          std::span<const HullDefinition> hulls, MmsPhysicsWorld* out) {
    std::vector<MmsPhysicsBodyHullV1> entries;
    entries.reserve(hulls.size());
    for (const auto& hull : hulls) {
        entries.push_back({hull.bodyIndex, static_cast<uint32_t>(hull.points.size() / 3), hull.points.data()});
    }
    MmsPhysicsSceneV1_1 scene{};
    scene.base = MmsPhysicsSceneV1{{sizeof(scene), 1, 1}, static_cast<uint32_t>(N), 0,
        bodies.data(), initial.data(), nullptr};
    scene.hullCount = static_cast<uint32_t>(entries.size());
    scene.hulls = entries.data();
    MmsPhysicsWorld world = nullptr;
    const auto result = api.create(api.user, &scene.base, &world);
    if (out) *out = world;
    return result;
}

template<std::size_t N> struct Scene {
    const MmsPhysicsSolverV1& solver;
    std::array<MmsPhysicsStateV1, N> state;
    MmsPhysicsWorld world = nullptr;

    Scene(const MmsPhysicsSolverV1& api, const std::array<MmsPhysicsBodyV1, N>& bodies,
          const std::array<MmsPhysicsStateV1, N>& initial, std::span<const MmsPhysicsJointV1> joints = {})
        : solver(api), state(initial) {
        const MmsPhysicsSceneV1 scene{{sizeof(scene), 1, 0}, static_cast<uint32_t>(N), static_cast<uint32_t>(joints.size()),
            bodies.data(), state.data(), joints.data()};
        Check(api.create(api.user, &scene, &world) == MMS_OK && world, "create independent physics world");
    }

    Scene(const MmsPhysicsSolverV1& api, const std::array<MmsPhysicsBodyV1, N>& bodies,
          const std::array<MmsPhysicsStateV1, N>& initial, std::span<const HullDefinition> hulls)
        : solver(api), state(initial) {
        Check(CreateMeshWorld(api, bodies, state, hulls, &world) == MMS_OK && world,
              "create a mesh-hull physics world");
    }

    ~Scene() { solver.destroy(solver.user, world); }

    void Step(unsigned count = 1, const char* message = "step and write in place") {
        StepSeconds(count, 1.f / 120.f, message);
    }

    void StepSeconds(unsigned count, float seconds, const char* message = "step and write in place") {
        const MmsPhysicsStepV1 step{{sizeof(step), 1, 0}, static_cast<uint32_t>(N), 24,
            seconds, .2f, 0.f, 0, state.data(), state.data()};
        for (unsigned i = 0; i < count; ++i) {
            Check(solver.step(solver.user, world, &step) == MMS_OK, message);
        }
    }

    void StepTimed(unsigned count, const Timing& timing, const char* message = "step the extended record") {
        MmsPhysicsStepV1_1 step{};
        step.base.h = {sizeof(step), 1, 1};
        step.base.stateCount = static_cast<uint32_t>(N);
        step.base.solverIterations = 24;
        step.base.seconds = timing.seconds;
        step.base.erp = .2f;
        step.base.cfm = 0.f;
        step.base.reserved = 0;
        step.base.input = state.data();
        step.base.output = state.data();
        step.timelineSpeed = timing.timelineSpeed;
        step.stepRateHz = timing.stepRateHz;
        step.referenceRateHz = timing.referenceRateHz;
        step.frameBudgetSeconds = timing.frameBudgetSeconds;
        const auto* base = reinterpret_cast<const MmsPhysicsStepV1*>(&step);
        for (unsigned i = 0; i < count; ++i) {
            Check(solver.step(solver.user, world, base) == MMS_OK, message);
        }
    }
};

void CheckSynchronization(const MmsPhysicsSolverV1& api) {
    auto bodies = std::array{Body(3, MMS_PHYSICS_SHAPE_SPHERE),
        Body(42, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_KINEMATIC),
        Body(99, MMS_PHYSICS_SHAPE_CAPSULE_Y, MMS_PHYSICS_MOTION_STATIC)};
    bodies[0].angularDamping = -10.f;
    auto states = std::array{Pose(3), Pose(42, 20.f), Pose(99, -20.f)};
    states[0].force[0] = 12.f;
    states[0].torque[2] = 240.f;
    Scene a(api, bodies, states), b(api, bodies, states);
    RotateZ(a.state[1].world, .7f);
    a.state[1].world[12] += 4.f;
    a.state[2].world[13] = 1.f;
    const auto hostPoses = a.state;
    a.Step(2);
    b.Step();
    Check(std::abs(a.state[0].linearVelocity[0] - .1f) < .0001f &&
          std::abs(b.state[0].linearVelocity[0] - .05f) < .0001f, "force integration and independent worlds");
    Check(std::abs(a.state[0].angularVelocity[2] - 4.f) < .0001f && a.state[0].world[1] > .04f,
          "torque rotates the dynamic body");
    Check(std::memcmp(a.state[1].world, hostPoses[1].world, sizeof(hostPoses[1].world)) == 0 &&
          std::memcmp(a.state[2].world, hostPoses[2].world, sizeof(hostPoses[2].world)) == 0,
          "static and animated matrices are copied exactly");

    auto invalid = states;
    invalid[1].force[0] = std::numeric_limits<float>::quiet_NaN();
    auto output = a.state;
    MmsPhysicsStepV1 step{{sizeof(step), 1, 0}, 3, 8, .01f, .2f, 0.f, 0, invalid.data(), output.data()};
    Check(api.step(api.user, a.world, &step) == MMS_E_ARGUMENT &&
          std::memcmp(output.data(), a.state.data(), sizeof(output)) == 0, "malformed batch leaves all outputs untouched");
    step.input = states.data();
    Check(api.step(api.user, a.world, &step) == MMS_OK && std::abs(output[0].linearVelocity[0] - .06f) < .0001f,
          "retry uses the host snapshot including reset velocities");
}

void CheckHeavyHairRigids(const MmsPhysicsSolverV1& api) {
    constexpr float mass = 3e20f;
    auto hair = Body(2, MMS_PHYSICS_SHAPE_CAPSULE_Y);
    hair.mass = mass;
    std::fill_n(hair.inertia, 3, .1f * mass);
    hair.linearDamping = hair.angularDamping = 1.f;
    auto initial = Pose(2, 0.f, 17.6f);
    initial.force[1] = -98.f * mass;
    initial.torque[2] = mass;
    Scene damped(api, std::array{hair}, std::array{initial});
    damped.Step(120, "step fully damped PMX hair with a finite mass-scaled gravity force");
    Check(damped.state[0].world[13] == initial.world[13] &&
          damped.state[0].linearVelocity[1] == 0.f && damped.state[0].angularVelocity[2] == 0.f,
          "fully damped PMX hair stays still under its gravity force and torque");

    hair.linearDamping = hair.angularDamping = 0.f;
    const auto head = Body(1, MMS_PHYSICS_SHAPE_SPHERE, MMS_PHYSICS_MOTION_KINEMATIC);
    auto joint = MmsPhysicsJointV1{};
    joint.bodyB = 1;
    joint.disableLinkedCollision = joint.useLinearReferenceFrameA = 1;
    Identity(joint.frameA);
    Identity(joint.frameB);
    joint.frameA[13] = -.5f;
    const auto anchor = Pose(1, 0.f, initial.world[13] + .5f);
    Scene locked(api, std::array{head, hair}, std::array{anchor, initial}, {&joint, 1});
    for (int tick = 0; tick < 240; ++tick) {
        locked.Step(1, "step an undamped heavy PMX hair joint under gravity and torque");
        Check(std::abs(locked.state[1].world[13] - initial.world[13]) < .001f &&
              std::abs(locked.state[1].world[1]) < .001f,
              "a locked PMX hair joint holds its translation and rotation under load");
    }
}

void CheckFloor(const MmsPhysicsSolverV1& api) {
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE), Body(3, MMS_PHYSICS_SHAPE_BOX), Body(4, MMS_PHYSICS_SHAPE_CAPSULE_Y),
        Body(5, MMS_PHYSICS_SHAPE_SPHERE)};
    bodies[0].plane[3] = .25f;
    bodies[4].collisionMask = 0;
    auto initial = std::array{Pose(1, 0.f, .25f), Pose(2, 0.f, 2.f), Pose(3, 3.f, 2.f),
        Pose(4, 6.f, 2.f), Pose(5, 9.f, 2.f)};
    for (std::size_t i = 1; i < initial.size(); ++i) initial[i].force[1] = -19.62f;
    Scene scene(api, bodies, initial);
    scene.Step(240);
    Check(std::abs(scene.state[1].world[13] - 1.f) < .04f, "sphere rests on translated plane");
    Check(std::abs(scene.state[2].world[13] - 1.f) < .04f, "box rests on translated plane");
    Check(std::abs(scene.state[3].world[13] - 1.25f) < .05f, "Y capsule uses cylinder length");
    Check(scene.state[4].world[13] < -10.f, "collision mask excludes floor");
}

void CheckProxyOrientation(const MmsPhysicsSolverV1& api) {
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE), Body(3, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1), Pose(2, -3.f, 3.f), Pose(3, 3.f, 3.f)};
    for (std::size_t i = 1; i < bodies.size(); ++i) {
        bodies[i].size[0] = 1.5f;
        for (auto& inertia : bodies[i].inertia) inertia = 0.f;
        states[i].force[1] = -19.62f;
    }
    // The surface halfway between two rings is lower than the pole. Holding
    // both orientations isolates the proxy geometry from the angular solver.
    RotateZ(states[2].world, std::numbers::pi_v<float> / 16);
    Scene scene(api, bodies, states);
    scene.Step(240);
    const float upright = scene.state[1].world[13];
    const float tilted = scene.state[2].world[13];
    Check(std::abs(upright - 1.5f) < .01f && std::abs(tilted - 1.47f) < .01f,
          "sphere contact uses the oriented polyhedral surface");
}

void CheckLinkedCollision(const MmsPhysicsSolverV1& api) {
    const auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_KINEMATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 1.5f)};
    states[1].force[1] = -19.62f;
    auto joint = FreeJoint();
    Scene colliding(api, bodies, states, {&joint, 1});
    joint.disableLinkedCollision = 1;
    Scene excluded(api, bodies, states, {&joint, 1});
    colliding.state[0].world[13] = excluded.state[0].world[13] = .2f;
    colliding.Step(100);
    excluded.Step(100);
    Check(std::abs(colliding.state[1].world[13] - 1.2f) < .05f && excluded.state[1].world[13] < -1.f,
          "linked collision is filtered per world and the kinematic pose drives contact");
}

void CheckContactMaterial(const MmsPhysicsSolverV1& api) {
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 1.5f)};
    states[1].force[1] = -19.62f;
    states[1].linearVelocity[0] = 3.f;
    Scene friction(api, bodies, states);
    bodies[0].restitution = bodies[1].restitution = 1.f;
    bodies[0].friction = 0.f;
    Scene bounce(api, bodies, states);
    float maxRebound = 0.f;
    for (int i = 0; i < 85; ++i) {
        friction.Step();
        bounce.Step();
        maxRebound = std::max(maxRebound, bounce.state[1].linearVelocity[1]);
    }
    Check(maxRebound > 3.f, "restitution reverses the closing velocity");
    Check(std::abs(bounce.state[1].linearVelocity[0] - 3.f) < .001f && friction.state[1].linearVelocity[0] < 2.3f &&
          std::abs(friction.state[1].angularVelocity[2]) > 1.f, "friction transfers sliding momentum to rotation");
}

void CheckJoint(const MmsPhysicsSolverV1& api) {
    const auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_SPHERE, MMS_PHYSICS_MOTION_KINEMATIC),
        Body(2, MMS_PHYSICS_SHAPE_BOX)};
    auto states = std::array{Pose(1), Pose(2, 1.f, 1.f)};
    RotateZ(states[1].world, .65f);
    states[1].force[1] = 10.f;
    auto joint = FreeJoint();
    joint.disableLinkedCollision = 1;
    joint.linearLower[0] = joint.linearUpper[0] = .5f;
    joint.linearLower[1] = -.2f;
    joint.linearUpper[1] = .2f;
    joint.angularLower[2] = -.25f;
    joint.angularUpper[2] = -.15f;
    joint.springEnabled[0] = 1;
    joint.stiffness[0] = 10000.f;
    joint.equilibrium[0] = 3.f;
    Scene limited(api, bodies, states, {&joint, 1});
    limited.Step(120);
    Check(std::abs(limited.state[1].world[12] - .5f) < .001f && limited.state[1].world[13] <= .201f,
          "locked translation overrides its spring and an upper limit holds under load");
    const float angle = std::atan2(limited.state[1].world[1], limited.state[1].world[0]);
    Check(angle >= .148f && angle <= .252f, "angular limits use host Euler sign convention");

    joint = FreeJoint();
    joint.disableLinkedCollision = 1;
    joint.springEnabled[0] = joint.springEnabled[5] = 1;
    joint.equilibrium[0] = .3f;
    joint.equilibrium[5] = -.2f;
    joint.stiffness[0] = joint.stiffness[5] = 80.f;
    joint.damping[0] = joint.damping[5] = 22.f;
    Scene springs(api, bodies, states, {&joint, 1});
    springs.Step(240);
    Check(std::abs(springs.state[1].world[12] - .3f) < .01f && springs.state[1].world[13] > 2.f,
          "linear spring converges to equilibrium while a free axis moves");
    Check(std::abs(std::atan2(springs.state[1].world[1], springs.state[1].world[0]) - .2f) < .01f,
          "angular spring converges to equilibrium");

    states = {Pose(1), Pose(2, 0.f, 1.f)};
    RotateZ(states[0].world, 1.57079633f);
    joint = FreeJoint();
    joint.disableLinkedCollision = 1;
    joint.useLinearReferenceFrameA = 0;
    joint.linearLower[0] = joint.linearUpper[0] = .5f;
    Scene referenceB(api, bodies, states, {&joint, 1});
    referenceB.Step(90);
    Check(referenceB.state[1].world[12] > .1f, "linear reference frame B drives translation along its own X axis");
}

void CheckChain(const MmsPhysicsSolverV1& api) {
    std::array<MmsPhysicsBodyV1, 12> bodies;
    std::array<MmsPhysicsStateV1, 12> states;
    std::array<MmsPhysicsJointV1, 11> joints;
    constexpr float halfLink = .2f;
    for (uint32_t i = 0; i < bodies.size(); ++i) {
        bodies[i] = Body(i + 1, MMS_PHYSICS_SHAPE_CAPSULE_Y, i ? MMS_PHYSICS_MOTION_DYNAMIC : MMS_PHYSICS_MOTION_KINEMATIC);
        bodies[i].size[0] = .1f;
        bodies[i].size[1] = .2f;
        for (float& inertia : bodies[i].inertia) inertia = .05f;
        states[i] = Pose(i + 1, 0.f, 5.f - i * 2.f * halfLink);
        states[i].force[1] = -19.62f;
        if (!i) continue;
        auto& joint = joints[i - 1];
        joint = FreeJoint();
        joint.bodyA = i - 1;
        joint.bodyB = i;
        joint.disableLinkedCollision = 1;
        joint.frameA[13] = -halfLink;
        joint.frameB[13] = halfLink;
        for (int axis = 0; axis < 3; ++axis) {
            joint.linearLower[axis] = joint.linearUpper[axis] = 0.f;
            const int spring = axis + 3;
            joint.angularLower[axis] = -.5f;
            joint.angularUpper[axis] = .5f;
            joint.springEnabled[spring] = 1;
            joint.stiffness[spring] = 6.f;
            joint.damping[spring] = 1.f;
        }
    }
    Scene chain(api, bodies, states, joints);
    for (int step = 0; step < 240; ++step) {
        const float time = step / 120.f;
        chain.state[0].world[12] = .5f * std::sin(3.f * time);
        chain.state[0].linearVelocity[0] = 1.5f * std::cos(3.f * time);
        chain.Step();
        for (std::size_t i = 1; i < bodies.size(); ++i) {
            const auto& a = chain.state[i - 1].world;
            const auto& b = chain.state[i].world;
            for (int axis = 0; axis < 3; ++axis) {
                const float endpointA = a[12 + axis] - halfLink * a[4 + axis];
                const float endpointB = b[12 + axis] + halfLink * b[4 + axis];
                Check(std::abs(endpointA - endpointB) < .035f, "moving 12-body joint chain stays connected");
            }
        }
    }
}

void CheckStepPacing() {
    using namespace ppf::mms;
    constexpr unsigned max = 8;
    const float unlimited = std::numeric_limits<float>::infinity();
    Check(StepWallBudget(60, 0.f) == unlimited && StepWallBudget(1, 0.f) == unlimited &&
          StepWallBudget(60, -1.f) == unlimited &&
          StepWallBudget(60, std::numeric_limits<float>::quiet_NaN()) == unlimited,
          "a zero or invalid frame budget means full computation without a real-time budget");
    Check(StepWallBudget(60, .008f) == .008f, "a smaller frame budget wins over the host step length");
    Check(StepWallBudget(1000, .008f) == .001f, "a smaller host step length wins over the frame budget");
    Check(PacedSubsteps(unlimited, .01f, 2, max) == max,
          "an unlimited budget clamps to the substep maximum");
    Check(UpdateStepCost(0.f, .01f) == .01f, "the first cost sample initializes the estimate");
    Check(std::abs(UpdateStepCost(.01f, .02f) - .012f) < 1e-7f, "the cost estimate uses an 0.8/0.2 EMA");
    Check(UpdateStepCost(.012f, 0.f) == .012f && UpdateStepCost(.012f, -1.f) == .012f,
          "invalid cost samples keep the estimate");
    Check(PacedSubsteps(1.f / 60.f, 0.f, 0, max) == max &&
          PacedSubsteps(1.f / 60.f, -1.f, 2, max) == max,
          "no cost sample keeps the requested substeps");
    Check(PacedSubsteps(.1f, .02f, 1, max) == 4, "the 0.85 budget share applies before the floor");
    Check(PacedSubsteps(1.f / 60.f, .01f, 2, max) == 2, "the pace follows the measured per-substep cost");
    Check(PacedSubsteps(1.f / 60.f, 1.f / 60.f, 2, max) == 1, "a budget-filling cost paces to one substep");
    Check(PacedSubsteps(1.f / 60.f, 10.f, 1, max) == 1, "an over-budget step clamps to one substep");
    Check(PacedSubsteps(1.f, 1e-6f, 8, max) == max, "a huge budget clamps to the substep maximum");
    Check(SubstepsWithinPace(2, 1, max) == 1 && SubstepsWithinPace(6, 4, max) == 4 &&
          SubstepsWithinPace(1, 8, max) == 1,
          "the pace caps the normalized substeps and never drops below one");
    std::puts("step pacing helper: zero budget = full computation, 0.85 budget share, 0.8/0.2 cost EMA, floor and 1..8 clamp verified");
}

void CheckTiming(const MmsPhysicsSolverV1& api) {
    static_assert(sizeof(MmsPhysicsStepV1_1) == 64 && offsetof(MmsPhysicsStepV1_1, timelineSpeed) == 48 &&
        offsetof(MmsPhysicsStepV1_1, stepRateHz) == 52 && offsetof(MmsPhysicsStepV1_1, referenceRateHz) == 56 &&
        offsetof(MmsPhysicsStepV1_1, frameBudgetSeconds) == 60,
        "extended step record layout");
    Check(sizeof(MmsPhysicsStepV1) == 48 && sizeof(MmsPhysicsStepV1_1) == 64,
          "step record versions keep their ABI sizes");

    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE)};
    bodies[0].restitution = bodies[1].restitution = 1.f;
    bodies[0].friction = bodies[1].friction = 0.f;
    auto states = std::array{Pose(1), Pose(2, 0.f, .6f)};
    states[1].force[1] = -19.62f;

    const auto deviation = [](const MmsPhysicsStateV1& a, const MmsPhysicsStateV1& b) {
        float total = 0.f;
        for (int axis = 0; axis < 3; ++axis) {
            total = std::max({total, std::abs(a.world[12 + axis] - b.world[12 + axis]),
                std::abs(a.linearVelocity[axis] - b.linearVelocity[axis]),
                std::abs(a.angularVelocity[axis] - b.angularVelocity[axis])});
        }
        return total;
    };

    // 30 fps playback: 60 host steps of 1/60 authored seconds.
    constexpr Timing playback30{1.f / 60.f, 1.f, 60, 60};
    // 60 fps playback: 30 host steps of 1/30 authored seconds (timelineSpeed 2).
    constexpr Timing playback60{1.f / 30.f, 2.f, 60, 60};
    Check(std::abs(playback30.seconds / playback30.timelineSpeed - 1.f / playback30.stepRateHz) < 1e-7f &&
          std::abs(playback60.seconds / playback60.timelineSpeed - 1.f / playback60.stepRateHz) < 1e-7f,
          "both playback rates keep one wall-clock step per host step");

    // Before any wall-clock cost sample exists the pace is the substep maximum,
    // so the first timed step equals the same step through a legacy record, with
    // or without a host frame budget.
    constexpr Timing playback30Frame{1.f / 60.f, 1.f, 60, 60, .008f};
    Scene firstTimed(api, bodies, states), firstLegacy(api, bodies, states);
    firstTimed.StepTimed(1, playback30Frame, "step the first timed record with a 8 ms frame budget");
    firstLegacy.StepSeconds(1, playback30.seconds, "step the first legacy record");
    Check(deviation(firstTimed.state[1], firstLegacy.state[1]) == 0.f,
          "the first timed step keeps the requested substeps before a cost sample exists");

    // The wall-clock pace must not decide this comparison: both runs pass a zero
    // frame budget (full-computation paths such as recording, export and bake),
    // so no real-time budget applies and only the reference-rate normalization
    // is under test. The real-time budget boundaries are covered by the pacing
    // helper assertions above.
    constexpr Timing compared30{1.f / 60.f, 1.f, 1, 60};
    constexpr Timing compared60{1.f / 30.f, 2.f, 1, 60};
    Scene reference(api, bodies, states), doubled(api, bodies, states), legacy(api, bodies, states);
    reference.StepTimed(60, compared30, "step authored 1/60 s records at 30 fps playback");
    doubled.StepTimed(30, compared60, "step doubled authored records at 60 fps playback");
    // Control: the legacy record stream an unmodified plugin receives at 60 fps
    // playback (base.seconds already doubled and no timing attributes). The old
    // implementation integrates one 1/30 authored second per call and drifts.
    legacy.StepSeconds(30, 1.f / 30.f, "step the legacy record stream at 60 fps playback");

    const float timingDeviation = deviation(reference.state[1], doubled.state[1]);
    const float legacyDeviation = deviation(reference.state[1], legacy.state[1]);
    std::printf("step timing deviation: normalized %.3e, legacy %.3e\n", timingDeviation, legacyDeviation);
    Check(timingDeviation < 1e-4f, "normalized substeps match the authored 30 fps trajectory");
    Check(legacyDeviation > timingDeviation * 10.f && legacyDeviation > 1e-3f,
          "the legacy step timing drifts from the authored trajectory");

    // A timed record with frameBudgetSeconds 0 is a full-computation path: the
    // budget is +infinity, so the normalized substeps are computed in full and
    // the timed path matches legacy records for the same authored steps. The
    // infinite budget makes this assertion independent of wall-clock jitter.
    constexpr Timing roomyTiming{1.f / 60.f, 1.f, 1, 60};
    Scene paced(api, bodies, states), unpaced(api, bodies, states);
    paced.StepTimed(30, roomyTiming, "step timed records with a budget above the measured cost");
    unpaced.StepSeconds(30, 1.f / 60.f, "step the same authored steps through legacy records");
    Check(deviation(paced.state[1], unpaced.state[1]) == 0.f,
          "cheap timed steps keep the normalized substep result");

    // Malformed attributes keep the legacy base fields instead of failing the step.
    Scene invalid(api, bodies, states);
    invalid.StepTimed(60, Timing{1.f / 60.f, -1.f, 0, 60}, "step an invalid extended record");
    Check(deviation(reference.state[1], invalid.state[1]) < 1e-6f,
          "an invalid timing record keeps the legacy substep path");

    // The frame budget is validated as wall-clock seconds in [0, 1]. Zero is the
    // full-computation value (recording, export, offline bake) and keeps the
    // reference-rate normalization; an out-of-range value rejects the whole
    // timing record and falls back to the legacy path, which is observable as
    // the legacy one-step-per-record trajectory. The zero budget is +infinity,
    // so the pace cap cannot interfere with either assertion.
    constexpr Timing budgeted60{1.f / 30.f, 2.f, 1, 60};
    constexpr Timing badBudget60{1.f / 30.f, 2.f, 1, 60, 1.5f};
    Scene budgeted(api, bodies, states), badBudget(api, bodies, states);
    budgeted.StepTimed(30, budgeted60, "step doubled records with a zero (full computation) frame budget");
    badBudget.StepTimed(30, badBudget60, "step doubled records with an invalid frame budget");
    Check(deviation(reference.state[1], budgeted.state[1]) < 1e-4f,
          "a zero frame budget computes the normalized trajectory in full");
    Check(deviation(reference.state[1], badBudget.state[1]) > 1e-3f,
          "an out-of-range frame budget falls back to the legacy step path");
}

const char* RequireSettingsSchema(Host& host) {
    Check(host.settingsSchema != nullptr, "the host received a settings schema callback");
    return host.settingsSchema(host.settingsUser);
}

MmsResult ApplySettings(Host& host, const char* json) {
    Check(host.applySettings != nullptr, "the host received an applySettings callback");
    return host.applySettings(host.settingsUser, json);
}

void CheckEngineSettings(Host& host, const MmsPhysicsSolverV1& api) {
    const char* schema = RequireSettingsSchema(host);
    Check(schema != nullptr && *schema != '\0', "the 1.4 solver returns a settings schema");
    const std::string_view json(schema);
    Check(json.find("\"id\":\"computeDevice\"") != std::string_view::npos &&
          json.find("\"id\":\"maxSubsteps\"") != std::string_view::npos,
          "the settings schema lists the device and substep controls");
    Check(json.find("\"value\":\"cuda\"") != std::string_view::npos &&
          json.find("\"available\":false") != std::string_view::npos,
          "the settings schema marks CUDA unavailable");
    Check(json.find("\"default\":8") != std::string_view::npos &&
          json.find("\"min\":1") != std::string_view::npos &&
          json.find("\"max\":8") != std::string_view::npos,
          "the settings schema bounds the substep limit");
    Check(json.find("\"id\":\"solver\"") != std::string_view::npos &&
          json.find("\"value\":\"upstream\"") != std::string_view::npos,
          "the settings schema offers the upstream solver");
    Check(RequireSettingsSchema(host) == schema, "the schema stays valid for the solver lifetime");

    // One dynamic body with a strong force and speed: the travel stability
    // requirement exceeds the configured substep ceiling, so the integrated
    // position depends deterministically on maxSubsteps (no wall clock).
    const auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1, 0.f, 10.f)};
    states[0].force[0] = 2000.f;        // acceleration 1000 in the host units
    states[0].linearVelocity[0] = 30.f;
    const auto runLegacy = [&](unsigned steps) {
        Scene scene(api, bodies, states);
        scene.StepSeconds(steps, 1.f / 60.f, "step the configured substep scene");
        return scene.state[0].world[12];
    };

    // A doubled-time record normalizes to two internal substeps; a limit of one
    // has to cap that reference-rate normalization as well.
    auto slowStates = std::array{Pose(1, 0.f, 10.f)};
    slowStates[0].force[0] = 1.f;       // acceleration 0.5: one substep satisfies travel
    constexpr Timing doubled{1.f / 30.f, 2.f, 60, 60};
    const auto runDoubled = [&]() {
        Scene scene(api, bodies, slowStates);
        scene.StepTimed(20, doubled, "step the reference-rate substep scene");
        return scene.state[0].world[12];
    };

    Check(ApplySettings(host, nullptr) == MMS_OK, "NULL settings restore the defaults");
    const float defaultTravel = runLegacy(5);
    Check(ApplySettings(host, "{\"maxSubsteps\":1}") == MMS_OK, "applySettings accepts a substep limit");
    const float limitedTravel = runLegacy(5);
    Check(std::abs(defaultTravel - limitedTravel) > .1f,
          "the configured substep limit changes the integrated substep count");

    Check(ApplySettings(host, nullptr) == MMS_OK, "the substep limit resets to the default");
    const float defaultDoubled = runDoubled();
    Check(ApplySettings(host, "{\"maxSubsteps\":1}") == MMS_OK, "the substep limit accepts its lower bound");
    const float limitedDoubled = runDoubled();
    Check(std::abs(defaultDoubled - limitedDoubled) > 1e-3f,
          "the substep limit also caps the reference-rate normalization");

    // CUDA is structurally valid but unsupported; it must leave every previous
    // value in effect.
    Check(ApplySettings(host, "{\"computeDevice\":\"cpu\",\"maxSubsteps\":3}") == MMS_OK,
          "applySettings accepts the CPU device and a substep limit");
    const float baseline3 = runLegacy(3);
    Check(ApplySettings(host, "{\"computeDevice\":\"cuda\"}") == MMS_E_UNSUPPORTED,
          "a CUDA request reports unsupported");
    Check(ApplySettings(host, "{\"computeDevice\":\"cuda\",\"maxSubsteps\":4}") == MMS_E_UNSUPPORTED,
          "a mixed CUDA request still reports unsupported");
    Check(std::abs(runLegacy(3) - baseline3) < 1e-6f, "the rejected CUDA request leaves the previous settings");

    Check(ApplySettings(host, "not json") == MMS_E_ARGUMENT &&
          ApplySettings(host, "{\"maxSubsteps\":0}") == MMS_E_ARGUMENT &&
          ApplySettings(host, "{\"maxSubsteps\":9}") == MMS_E_ARGUMENT &&
          ApplySettings(host, "{\"maxSubsteps\":\"4\"}") == MMS_E_ARGUMENT &&
          ApplySettings(host, "{\"computeDevice\":\"gpu\"}") == MMS_E_ARGUMENT &&
          ApplySettings(host, "{\"maxSubsteps\":3") == MMS_E_ARGUMENT,
          "malformed settings report an argument error");
    Check(std::abs(runLegacy(3) - baseline3) < 1e-6f, "rejected settings leave the previous values");

    Check(ApplySettings(host, " {\n \"maxSubsteps\" : 2 \n} ") == MMS_OK,
          "whitespace inside the settings object is accepted");
    Check(ApplySettings(host, "{\"futureKey\":{\"nested\":[1,2]},\"maxSubsteps\":2}") == MMS_OK,
          "unknown settings keys are skipped");
    Check(ApplySettings(host, "") == MMS_OK, "an empty settings string restores the defaults");
    Check(std::abs(runLegacy(5) - defaultTravel) < 1e-6f, "empty settings restore the default substeps");
    Check(ApplySettings(host, nullptr) == MMS_OK, "NULL settings restore the defaults again");
    Check(std::abs(runLegacy(5) - defaultTravel) < 1e-6f, "NULL settings restore the default substeps");
}

// The engine setting has to reach world creation: selecting the upstream solver
// through applySettings must be enough, with no environment variable in play.
//
// WHAT THIS ASSERTS AND WHAT IT DOES NOT: it covers the parse (accepted names,
// rejected names, the reset), and that a scene still steps under the upstream
// selection. Whether that selection actually reached the bridge is NOT visible
// through the solver API, so it is checked from the log instead: the run below
// uses three bodies and no other check does, so a single
// "MMS_PPF_BRIDGE active: bodies=3" line in the captured stderr is that scene
// taking the bridge. The smoke test itself cannot read its own stderr.
void CheckSolverSetting(Host& host, const MmsPhysicsSolverV1& api) {
    // THREE bodies on purpose: the bridge announces itself as
    // "MMS_PPF_BRIDGE active: bodies=<n>", and no other check in this file uses
    // three, so the run below is identifiable in the log by its body count.
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX), Body(2, MMS_PHYSICS_SHAPE_BOX),
                             Body(3, MMS_PHYSICS_SHAPE_BOX)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f), Pose(3, 0.f, 4.f)};
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
    const auto runOnce = [&](const char* message) {
        Scene<3> world(api, bodies, states);
        world.StepSeconds(2, 1.f / 60.f, message);
        return world.state[0].world[13];
    };
    Check(ApplySettings(host, "{\"solver\":\"local\"}") == MMS_OK,
          "applySettings accepts the local solver");
    Check(std::isfinite(runOnce("step the local solver scene")),
          "the local solver setting steps a scene");
    Check(ApplySettings(host, "{\"solver\":\"upstream\"}") == MMS_OK,
          "applySettings accepts the upstream solver");
    Check(ApplySettings(host, "{\"solver\":\"bogus\"}") == MMS_E_ARGUMENT,
          "an unknown solver name reports an argument error");
    // The rejected name leaves the previous value in effect, so this run still
    // selects upstream.
    Check(std::isfinite(runOnce("step the upstream solver scene")),
          "the upstream solver setting steps a scene");
    Check(ApplySettings(host, nullptr) == MMS_OK, "NULL settings restore the default solver");
    Check(std::isfinite(runOnce("step after restoring the default solver")),
          "the default solver steps a scene");
}

// Do the two solvers agree on what the scene DOES, not merely on producing a
// finite answer? A box dropped onto a static floor has to come to rest at the
// same height under either backend. This is the assertion that caught the
// bridge reporting every dynamic body at roughly twice its authored position:
// the bridge run settled at 7.67 where the floor put the box at 0.498.
void CheckSolverAgreement(Host& host, const MmsPhysicsSolverV1& api) {
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX),
                             Body(2, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_STATIC)};
    bodies[1].size[0] = 4.f;
    bodies[1].size[1] = .25f;
    bodies[1].size[2] = 4.f;
    auto states = std::array{Pose(1, 0.f, 4.f), Pose(2)};
    states[1].world[13] = -.25f;
    // THE TWO BACKENDS GET GRAVITY THROUGH DIFFERENT CHANNELS, which this test
    // has to respect or it compares nothing. The local solver integrates only
    // the host's per-body force, and the host supplies gravity that way
    // (physics_simulation.cpp adds mass * gravity to force). The bridge has a
    // gravity vector of its own, so it needs no force. Mass 2 times -9.81 is
    // -19.62.
    const auto settle = [&](const char* message, bool withHostGravity) {
        SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
        auto initial = states;
        if (withHostGravity) initial[0].force[1] = -19.62f;
        Scene<2> world(api, bodies, initial);
        world.StepSeconds(120, 1.f / 60.f, message);
        return world.state[0].world[13];
    };
    Check(ApplySettings(host, "{\"solver\":\"local\"}") == MMS_OK, "select the local solver");
    const float localHeight = settle("settle the local solver scene", true);
    Check(ApplySettings(host, "{\"solver\":\"upstream\"}") == MMS_OK, "select the upstream solver");
    const float upstreamHeight = settle("settle the upstream solver scene", false);
    Check(ApplySettings(host, nullptr) == MMS_OK, "restore the default solver after comparing");
    std::fprintf(stderr, "MMS_SOLVER_SETTLE local=%.6f upstream=%.6f\n",
                 double(localHeight), double(upstreamHeight));
    Check(std::isfinite(localHeight) && std::isfinite(upstreamHeight) &&
              std::abs(localHeight - upstreamHeight) < .25f,
          "both solvers settle the same scene at the same height");
}

void CheckMeshHulls(const MmsPhysicsSolverV1& api) {
    static_assert(sizeof(MmsPhysicsSceneV1_1) == 56 && offsetof(MmsPhysicsSceneV1_1, hullCount) == 40 &&
        offsetof(MmsPhysicsSceneV1_1, hulls) == 48 && sizeof(MmsPhysicsBodyHullV1) == 16 &&
        offsetof(MmsPhysicsBodyHullV1, points) == 8, "mesh hull scene layout");

    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f)};
    states[1].force[1] = -19.62f;

    // A tall, narrow box cloud for the sphere body: its top vertex lies outside
    // the primitive sphere of radius 0.5, so the rest height reveals which
    // collision shape the world actually built.
    const auto boxCloud = [] {
        std::vector<float> points;
        for (int x : {-1, 1}) {
            for (int y : {-1, 1}) {
                for (int z : {-1, 1}) points.insert(points.end(), {x * .2f, y * .6f, z * .2f});
            }
        }
        return points;
    }();
    const HullDefinition boxHull{1, boxCloud};

    Scene primitiveScene(api, bodies, states);
    primitiveScene.Step(240);
    const float primitiveRest = primitiveScene.state[1].world[13];
    Check(std::abs(primitiveRest - .5f) < .05f, "the primitive sphere rests on the analytic plane");

    Scene hullScene(api, bodies, states, std::span<const HullDefinition>(&boxHull, 1));
    hullScene.Step(240);
    const float hullRest = hullScene.state[1].world[13];
    Check(hullRest > .55f && hullRest < .72f, "the mesh hull replaces the primitive collision shape");
    Check(hullRest > primitiveRest + .05f,
          "a hull vertex outside the primitive sphere changes the contact height");

    // Degenerate clouds keep the primitive proxy.
    const HullDefinition coincident{1, std::vector<float>(24, .1f)};
    Scene coincidentScene(api, bodies, states, std::span<const HullDefinition>(&coincident, 1));
    coincidentScene.Step(240);
    Check(std::abs(coincidentScene.state[1].world[13] - primitiveRest) < .05f,
          "a coincident hull cloud falls back to the primitive shape");
    auto coplanarCloud = std::vector<float>{};
    for (int x : {-1, 1}) {
        for (int z : {-1, 1}) coplanarCloud.insert(coplanarCloud.end(), {x * .3f, .5f, z * .3f});
    }
    const HullDefinition coplanar{1, coplanarCloud};
    Scene coplanarScene(api, bodies, states, std::span<const HullDefinition>(&coplanar, 1));
    coplanarScene.Step(240);
    Check(std::abs(coplanarScene.state[1].world[13] - primitiveRest) < .05f,
          "a coplanar hull cloud falls back to the primitive shape");

    // A plane body keeps its analytic shape even when a hull entry names it.
    auto planeCloud = std::vector<float>{};
    for (int x : {-1, 1}) {
        for (int y : {-1, 1}) {
            for (int z : {-1, 1}) planeCloud.insert(planeCloud.end(), {x * 5.f, y * 5.f, z * 5.f});
        }
    }
    const std::array<HullDefinition, 2> withPlane{{{0, planeCloud}, {1, boxCloud}}};
    Scene planeScene(api, bodies, states, std::span<const HullDefinition>(withPlane));
    planeScene.Step(240);
    Check(std::abs(planeScene.state[1].world[13] - hullRest) < .02f,
          "a plane body keeps its analytic shape when a hull entry names it");

    // The first entry for a body wins; later duplicates are ignored.
    const HullDefinition duplicate{1, std::vector<float>(24, 0.f)};
    const std::array<HullDefinition, 2> duplicates{{{1, boxCloud}, duplicate}};
    Scene duplicateScene(api, bodies, states, std::span<const HullDefinition>(duplicates));
    duplicateScene.Step(240);
    Check(std::abs(duplicateScene.state[1].world[13] - hullRest) < .02f,
          "the first hull entry for a body wins over later duplicates");

    // Structural validation of the hull list.
    MmsPhysicsWorld invalid = nullptr;
    const HullDefinition badIndex{7, boxCloud};
    Check(CreateMeshWorld(api, bodies, states, std::span<const HullDefinition>(&badIndex, 1), &invalid) ==
          MMS_E_ARGUMENT && !invalid, "an out-of-range hull body index is rejected");
    auto nonFiniteCloud = boxCloud;
    nonFiniteCloud[0] = std::numeric_limits<float>::quiet_NaN();
    const HullDefinition badPoint{1, nonFiniteCloud};
    Check(CreateMeshWorld(api, bodies, states, std::span<const HullDefinition>(&badPoint, 1), &invalid) ==
          MMS_E_ARGUMENT && !invalid, "non-finite hull points are rejected");
    Check(CreateMeshWorld(api, bodies, states, {}, &invalid) == MMS_OK && invalid,
          "an extended scene without hulls keeps the primitive shapes");
    if (invalid) api.destroy(api.user, invalid);
}

// The whole chain the objective is about: the host hands over a point cloud, the
// plugin builds its collider from it, and the upstream solver runs the scene. The
// mesh-hull checks elsewhere all run on the local solver, so nothing so far has
// shown that a dense host cloud survives the trip through the bridge.
//
// The cloud is a SPHERE squashed to a fifth of its height, so the collider the
// plugin builds differs from the analytic sphere the body declares: an ellipsoid
// resting on a plane stops at half its own height plus the host margin, 0.1 +
// 0.025 = 0.125, where the untouched sphere primitive would stop at 0.525. A
// check that used a plain sphere cloud could not tell whether the host cloud
// reached the solver at all, because both shapes rest at the same height.
void CheckBridgeMeshHull(const MmsPhysicsSolverV1& api) {
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
                             Body(2, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f)};
    states[1].force[1] = -19.62f;
    std::vector<float> squashed = DenseSphereCloud();
    for (std::size_t i = 1; i < squashed.size(); i += 3) squashed[i] *= .2f;
    const HullDefinition dense{1, std::move(squashed)};
    const auto settle = [&](const char* message, bool bridge) {
        SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", bridge ? L"1" : nullptr);
        Scene<2> world(api, bodies, states, std::span<const HullDefinition>(&dense, 1));
        world.StepSeconds(240, 1.f / 60.f, message);
        SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
        return world.state[1].world[13];
    };
    const float bridgeHeight = settle("settle a dense host hull through the bridge", true);
    const float localHeight = settle("settle a dense host hull locally", false);
    std::fprintf(stderr, "MMS_BRIDGE_HULL bridge=%.4f local=%.4f\n", double(bridgeHeight),
                 double(localHeight));
    Check(std::abs(bridgeHeight - .125f) < .06f,
          "a dense host hull keeps its contact height through the bridge");
    Check(std::abs(bridgeHeight - localHeight) < .06f,
          "the bridge and the local solver agree on a dense host hull");
}

void CheckDenseHullReduction(const MmsPhysicsSolverV1& api, uint32_t (*lastHullVertexCount)()) {
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f)};
    states[1].force[1] = -19.62f;

    // A 512-point Fibonacci sphere is dense enough to exercise the reduction
    // path while keeping the expected contact height analytic (radius 0.5 plus
    // the host body margin 0.025).
    const HullDefinition dense{1, DenseSphereCloud()};
    Scene scene(api, bodies, states, std::span<const HullDefinition>(&dense, 1));
    const uint32_t vertexCount = lastHullVertexCount ? lastHullVertexCount() : 0;
    Check(vertexCount >= 4 && vertexCount <= 64,
          "a dense host hull is reduced to at most 64 vertices");
    scene.Step(240);
    Check(std::abs(scene.state[1].world[13] - .525f) < .06f,
          "a reduced dense hull keeps the sphere contact height");
}

void CheckDiagnostics(const MmsPhysicsSolverV1& api, uint32_t (*lastHullVertexCount)()) {
    const std::string suffix = std::to_string(GetCurrentProcessId());
    const std::string defaultPath = TempFilePath("mms_ppf_timing_" + suffix + ".log");
    DeleteFileA(defaultPath.c_str());
    SetEnvironmentVariableA("MMS_PPF_TIMING", nullptr);
    SetEnvironmentVariableA("MMS_PPF_TIMING_PATH", nullptr);

    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_PLANE, MMS_PHYSICS_MOTION_STATIC),
        Body(2, MMS_PHYSICS_SHAPE_SPHERE)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f)};
    states[1].force[1] = -19.62f;
    {
        Scene scene(api, bodies, states);
        scene.Step(3);
    }
    Check(!FileExists(defaultPath), "timing stays off by default");

    const std::string timingPath = TempFilePath("mms_ppf_smoke_timing_" + suffix + ".log");
    DeleteFileA(timingPath.c_str());
    SetEnvironmentVariableA("MMS_PPF_TIMING", "1");
    SetEnvironmentVariableA("MMS_PPF_TIMING_PATH", timingPath.c_str());
    {
        Scene scene(api, bodies, states);
        scene.Step(30);
    }
    SetEnvironmentVariableA("MMS_PPF_TIMING", nullptr);
    SetEnvironmentVariableA("MMS_PPF_TIMING_PATH", nullptr);
    Check(FileExists(timingPath), "timing enabled writes a log file");
    const std::string log = ReadTextFile(timingPath);
    Check(log.find("step=1 ") != std::string::npos && log.find("substeps=") != std::string::npos,
          "timing log has bounded per-step lines");
    Check(log.find("summary steps=30 ") != std::string::npos,
          "timing summary counts every step");
    Check(log.find("avgStepMs=") != std::string::npos &&
          log.find("avgContactMs=") != std::string::npos &&
          log.find("avgSolveMs=") != std::string::npos &&
          log.find("hullBuildMs=") != std::string::npos,
          "timing summary has the documented fields");
    Check(log.find("hullVertexMax=") != std::string::npos,
          "timing summary reports hull vertices");
    DeleteFileA(timingPath.c_str());

    SetEnvironmentVariableA("MMS_PPF_HULL_SIMPLIFY", "0");
    const HullDefinition dense{1, DenseSphereCloud()};
    {
        Scene scene(api, bodies, states, std::span<const HullDefinition>(&dense, 1));
        const uint32_t vertexCount = lastHullVertexCount ? lastHullVertexCount() : 0;
        Check(vertexCount > 64, "MMS_PPF_HULL_SIMPLIFY=0 keeps the full dense hull");
    }
    SetEnvironmentVariableA("MMS_PPF_HULL_SIMPLIFY", nullptr);
}




void CheckBridgeAdapter(const MmsPhysicsSolverV1& api) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", L"1");
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX), Body(2, MMS_PHYSICS_SHAPE_BOX)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f)};
    states[0].linearVelocity[0] = .5f;
    Scene<2> bridge(api, bodies, states);
    constexpr float seconds = 1.f / 60.f;
    const auto checkVelocity = [&](const auto& before, const auto& after, const char* message) {
        for (std::size_t i = 0; i < after.size(); ++i)
            for (int axis = 0; axis < 3; ++axis) {
                const float expected = (after[i].world[12 + axis] - before[i].world[12 + axis]) / seconds;
                Check(std::abs(after[i].linearVelocity[axis] - expected) < 1e-5f, message);
            }
    };
    bridge.StepSeconds(1, seconds);
    checkVelocity(states, bridge.state, "first in-place step reports velocity from the created pose");
    auto output = states;
    for (auto& state : output)
        std::fill_n(state.world + 12, 3, std::numeric_limits<float>::quiet_NaN());
    const MmsPhysicsStepV1 step{{sizeof(step), 1, 0}, 2, 24, seconds, .2f, 0.f, 0, bridge.state.data(), output.data()};
    Check(api.step(api.user, bridge.world, &step) == MMS_OK, "step the bridge into a separate output array");
    checkVelocity(bridge.state, output, "separate output reports velocity from the previous solver pose");
    bridge.state = output;
    bridge.StepSeconds(28, seconds, "step the plugin with the bridge adapter");
    Check(std::isfinite(bridge.state[0].world[13]) && bridge.state[0].world[13] < 0.f,
          "bridge adapter readback falls through the plugin CreateWorld/StepWorld path");
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
}


// The bridge must consume the host's authored step at referenceRateHz, exactly
// as the local solver does. A 1/30 authored step at 60 Hz therefore has to land
// where two 1/60 steps land; if the split is missing, the bridge takes one
// 1/30 advance and the trajectories diverge.
void CheckBridgeSubsteps(const MmsPhysicsSolverV1& api) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", L"1");
    // A contact scene, not a free fall: an exact integrator lands a falling box
    // in the same place at either step length, so only a resting contact can
    // tell the substep split apart. A box floor rather than a plane, because the
    // bridge represents a plane as a slab and the difference would be the
    // representation, not the step length.
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX),
                             Body(2, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_STATIC)};
    auto floor = Body(2, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_STATIC);
    floor.size[0] = 4.f;
    floor.size[1] = .25f;
    floor.size[2] = 4.f;
    bodies[1] = floor;
    // Close enough that the box REACHES the floor inside the 0.2667 s both runs
    // cover. Dropped from 6 it never lands, and an exact integrator then makes
    // the two step lengths agree on their own, so the comparison says nothing
    // about the split. Resting at 0.5 from 0.7 takes about 0.2 s.
    auto states = std::array{Pose(1, 0.f, .7f), Pose(2)};
    states[1].world[13] = -.25f;
    // One bridge session at a time in this process, so the two runs are
    // sequential: an 8 x 1/30 authored run against a 16 x 1/60 one.
    float landed[2] = {0.f, 0.f};
    const Timing wide{1.f / 30.f, 1.f, 30, 60, 0.f};
    const Timing narrow{1.f / 60.f, 1.f, 60, 60, 0.f};
    for (int run = 0; run < 2; ++run) {
        Scene<2> world(api, bodies, states);
        if (run == 0) world.StepTimed(8, wide, "step one authored 1/30 frame through the bridge");
        else world.StepTimed(16, narrow, "step two authored 1/60 frames through the bridge");
        landed[run] = world.state[0].world[13];
    }
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
    std::fprintf(stderr, "MMS_SUBSTEP_SPLIT wide30=%.6f narrow60=%.6f delta=%.6f\n",
                 double(landed[0]), double(landed[1]), double(landed[0] - landed[1]));
    // With the split the two runs land on the same point (the measured drop is
    // exactly 0). Without it the 1/30 run lands 0.043 lower, so this bound has
    // teeth rather than merely being satisfied.
    Check(std::abs(landed[0] - landed[1]) < .01f,
          "bridge consumes the authored step at the reference rate");
}

// A dynamic body's orientation has to come back, not just its position. The
// bridge used to report a constant identity quaternion, so every dynamic body
// stayed axis-aligned however the solver had turned it — invisible to the host,
// which only checks that the rotation part is orthonormal.
//
// The scene authors a 20 degree turn about z on a box in free fall. Nothing
// applies a torque to it, so the orientation must be the same after a few steps;
// with the constant identity it comes back as no turn at all.
void CheckBridgeRotation(const MmsPhysicsSolverV1& api) {
    // After a local +90 degree turn about X and a world +90 degree turn
    // about Z, the three authored basis vectors point along +Y, +Z and +X.
    const float createdAboutX[16] = {1,0,0,0, 0,0,1,0, 0,-1,0,0, 0,0,0,1};
    const float deltaAboutZ[16] = {0,1,0,0, -1,0,0,0, 0,0,1,0, 0,0,0,1};
    const float expected[16] = {0,1,0,0, 0,0,1,0, 1,0,0,0, 0,0,0,1};
    float composed[16]{};
    ppf::mms::ComposeBridgeRotation(createdAboutX, deltaAboutZ, composed);
    for (int column = 0; column < 3; ++column)
        for (int row = 0; row < 3; ++row)
            Check(composed[4 * column + row] == expected[4 * column + row],
                  "the bridge applies the world-space rotation to the authored body axes");

    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", L"1");
    constexpr float turn = 20.f * 3.14159265358979f / 180.f;
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX)};
    auto states = std::array{Pose(1, 0.f, 3.f)};
    const float c = std::cos(turn), s = std::sin(turn);
    // Column-major: element (r, c) at 4*c+r.
    states[0].world[0] = c;
    states[0].world[1] = s;
    states[0].world[4] = -s;
    states[0].world[5] = c;
    float reported = 0.f;
    {
        Scene<1> world(api, bodies, states);
        world.StepSeconds(5, 1.f / 60.f, "step a rotated box through the bridge");
        reported = world.state[0].world[0];
    }
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
    std::fprintf(stderr, "MMS_BRIDGE_ROTATION expected=%.4f reported=%.4f\n", double(c),
                 double(reported));
    Check(std::abs(reported - c) < .05f,
          "the bridge reports the body's orientation, not a constant identity");
}

// Two bodies that start interpenetrating have no separation direction for the
// barrier to act along, so the solver refuses the step. MMD authors such pairs
// routinely, so the adapter lifts them out of contact at create. Without that,
// this scene is refused on its first advance.
void CheckBridgeOverlap(const MmsPhysicsSolverV1& api) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", L"1");
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX), Body(2, MMS_PHYSICS_SHAPE_BOX)};
    // Overlapping by half a body: the centres are one unit apart, the boxes are
    // one unit wide, so the hulls share a slab of 0.5 world units.
    auto states = std::array{Pose(1), Pose(2)};
    states[1].world[12] = .5f;
    Scene<2> world(api, bodies, states);
    world.StepSeconds(4, 1.f / 60.f, "step a scene whose two bodies start overlapping");
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
    Check(std::isfinite(world.state[0].world[13]) && std::isfinite(world.state[1].world[13]),
          "bridge steps a scene whose bodies start overlapped");
}

void CheckBridgeJoint(const MmsPhysicsSolverV1& api) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", L"1");
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX), Body(2, MMS_PHYSICS_SHAPE_BOX)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f)};
    auto joint = FreeJoint();
    joint.bodyA = 0; joint.bodyB = 1;
    const std::span<const MmsPhysicsJointV1> joints(&joint, 1);
    Scene<2> world(api, bodies, states, joints);
    world.StepSeconds(10, 1.f / 60.f, "step the plugin bridge joint scene");
    Check(std::isfinite(world.state[0].world[13]) && std::isfinite(world.state[1].world[13]),
          "bridge adapter joint scene readback is finite");
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
}


void CheckBridgeHull(const MmsPhysicsSolverV1& api) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", L"1");
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX), Body(2, MMS_PHYSICS_SHAPE_BOX)};
    auto states = std::array{Pose(1), Pose(2, 0.f, 2.f)};
    std::array<HullDefinition, 2> hulls{};
    for (int b = 0; b < 2; ++b) {
        hulls[b].bodyIndex = static_cast<uint32_t>(b);
        hulls[b].points = {-0.5f,-0.5f,-0.5f, 0.5f,-0.5f,-0.5f, 0.5f,0.5f,-0.5f, -0.5f,0.5f,-0.5f,
                          -0.5f,-0.5f,0.5f, 0.5f,-0.5f,0.5f, 0.5f,0.5f,0.5f, -0.5f,0.5f,0.5f};
    }
    Scene<2> world(api, bodies, states, std::span<const HullDefinition>(hulls));
    world.StepSeconds(10, 1.f / 60.f, "step the plugin bridge hull scene");
    Check(std::isfinite(world.state[0].world[13]) && std::isfinite(world.state[1].world[13]),
          "bridge adapter hull scene readback is finite");
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
}

void CheckBridgeKinematicRoot(const MmsPhysicsSolverV1& api) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", L"1");
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_KINEMATIC),
                             Body(2, MMS_PHYSICS_SHAPE_BOX)};
    auto states = std::array{Pose(1, 0.f, 1.f), Pose(2, 0.f, 3.f)};
    Scene<2> world(api, bodies, states);
    world.StepSeconds(4, 1.f / 60.f, "step the kinematic root before moving it");
    world.state[0].world[12] = .5f;
    world.state[0].world[13] = 1.5f;
    world.StepSeconds(4, 1.f / 60.f, "step the kinematic root after moving it");
    Check(std::isfinite(world.state[0].world[12]) && std::isfinite(world.state[0].world[13]) &&
              std::abs(world.state[0].world[12] - .5f) < .05f &&
              std::abs(world.state[0].world[13] - 1.5f) < .05f,
          "bridge adapter follows the per-step kinematic root pose");
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
}

using ToppleTrajectory = std::array<std::array<float, 16>, 150>;

ToppleTrajectory RunTopple(const MmsPhysicsSolverV1& api, bool bridge, float halfHeight,
                           double tiltDegrees, bool report = false) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", bridge ? L"1" : nullptr);
    auto bodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX),
                             Body(2, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_STATIC)};
    bodies[0].size[0] = .1f;
    bodies[0].size[1] = halfHeight;
    bodies[0].size[2] = .1f;
    bodies[1].size[0] = 4.f;
    bodies[1].size[1] = .25f;
    bodies[1].size[2] = 4.f;
    auto states = std::array{Pose(1, 0.f, 1.8f), Pose(2)};
    states[1].world[13] = -.25f;
    const float tilt = static_cast<float>(tiltDegrees * 3.14159265358979 / 180.0);
    const float ct = std::cos(tilt), st = std::sin(tilt);
    states[0].world[0] = ct;
    states[0].world[1] = st;
    states[0].world[4] = -st;
    states[0].world[5] = ct;
    if (!bridge) states[0].force[1] = -19.62f;
    Scene<2> world(api, bodies, states);
    ToppleTrajectory trajectory;
    for (size_t step = 0; step < trajectory.size(); ++step) {
        world.StepSeconds(1, 1.f / 60.f, "topple a tilted tall box");
        std::copy_n(world.state[0].world, 16, trajectory[step].begin());
        if (report && step % 30 == 29)
            std::fprintf(stderr, "MMS_TOPPLE mode=%s half=%.2f tilt=%.0f step=%zu y=%.4f upright=%.4f\n",
                         bridge ? "bridge" : "local", double(halfHeight), tiltDegrees, step + 1,
                         double(trajectory[step][13]), double(trajectory[step][5]));
    }
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
    return trajectory;
}

void CheckToppleReplay(const ToppleTrajectory& cold, const ToppleTrajectory& replay) {
    float maxDelta = 0.f;
    float maxTiltChange = 0.f;
    for (size_t step = 0; step < cold.size(); ++step) {
        maxTiltChange = std::max(maxTiltChange, std::abs(cold[0][5] - cold[step][5]));
        for (size_t i = 0; i < cold[step].size(); ++i) {
            const float delta = std::abs(cold[step][i] - replay[step][i]);
            Check(std::isfinite(delta), "topple trajectories contain finite poses");
            maxDelta = std::max(maxDelta, delta);
        }
    }
    std::fprintf(stderr, "MMS_TOPPLE_REPLAY steps=%zu cold_y=%.6f replay_y=%.6f max_pose_delta=%.8g\n",
                 cold.size(), double(cold.back()[13]), double(replay.back()[13]), double(maxDelta));
    Check(std::abs(cold[0][5] - std::cos(15.f * std::numbers::pi_v<float> / 180.f)) < 1e-4f,
          "the slender box retains its authored tilt in free fall");
    Check(maxTiltChange > .1f, "the tilted box rotates on contact");
    Check(maxDelta < 1e-5f, "recreating the bridge world reproduces the complete topple trajectory");
    // After toppling, the short half-extent sets the height above the floor.
    Check(std::abs(cold.back()[13] - .1f) < .04f && std::abs(cold.back()[5]) < .05f,
          "the slender box lands on its side");
}

void RunToppleDiagnostic(const MmsPhysicsSolverV1& api) {
    const char* mode = std::getenv("MMS_SMOKE_TOPPLE");
    const bool bridge = std::strcmp(mode, "bridge") == 0;
    const char* halfEnv = std::getenv("MMS_SMOKE_TOPPLE_HALF");
    const char* tiltEnv = std::getenv("MMS_SMOKE_TOPPLE_TILT");
    const char* preEnv = std::getenv("MMS_SMOKE_TOPPLE_PRE");
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", bridge ? L"1" : nullptr);
    for (int earlier = 0; earlier < (preEnv ? std::atoi(preEnv) : 0); ++earlier) {
        auto warmBodies = std::array{Body(1, MMS_PHYSICS_SHAPE_BOX),
                                     Body(2, MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_STATIC)};
        auto warmStates = std::array{Pose(1, 0.f, 1.f), Pose(2)};
        warmStates[1].world[13] = -.25f;
        Scene<2> warm(api, warmBodies, warmStates);
        warm.StepSeconds(3, 1.f / 60.f, "a throwaway world before the topple scene");
    }
    RunTopple(api, bridge, halfEnv ? static_cast<float>(std::atof(halfEnv)) : .75f,
              tiltEnv ? std::atof(tiltEnv) : 15.0, true);
    std::fprintf(stderr, "MMS_TOPPLE mode=%s survived\n", mode);
}

} // namespace

// A repeatable bridge benchmark, behind MMS_SMOKE_PERF=1.
//
// The number that mattered for this project -- how long one step of a real MMD
// scene takes -- used to come from a scene-replay harness living in a .tmp
// workspace, and that workspace was cleaned up between sessions. A measurement
// nobody can reproduce is not a measurement, so the shape lives here instead: a
// 46-body pile on a floor, the same body count as the rigid140 scene the numbers
// were always quoted against.
//
// Perf only. Nothing is asserted about the timing: a shared build machine makes
// wall-clock assertions flaky, and a flaky assertion in this file would be worse
// than no number.
// One pile of boxes on a static floor, measured. Templated because Scene is
// sized at compile time.
template <std::size_t N>
void PerfPile(const MmsPhysicsSolverV1& api, std::size_t boxes,
             std::vector<MmsPhysicsJointV1> joints, const char* label, int warmup,
             int measured) {
    std::array<MmsPhysicsBodyV1, N> bodies{};
    std::array<MmsPhysicsStateV1, N> states{};
    for (std::size_t i = 0; i < boxes; ++i) {
        bodies[i] = Body(static_cast<uint64_t>(i + 1), MMS_PHYSICS_SHAPE_BOX);
        const std::size_t layer = i / 16;
        const std::size_t slot = i % 16;
        const float x = static_cast<float>(slot % 4) * 1.4f - 2.1f;
        const float z = static_cast<float>(slot / 4) * 1.4f - 2.1f;
        states[i] = Pose(static_cast<uint64_t>(i + 1), x, 1.2f + static_cast<float>(layer) * 1.4f);
        states[i].world[14] = z;
        states[i].force[1] = -19.62f;
    }
    bodies[boxes] = Body(static_cast<uint64_t>(boxes + 1), MMS_PHYSICS_SHAPE_BOX,
                         MMS_PHYSICS_MOTION_STATIC);
    const float span = boxes > 16 ? 10.f : 6.f;
    bodies[boxes].size[0] = span;
    bodies[boxes].size[1] = .25f;
    bodies[boxes].size[2] = span;
    states[boxes] = Pose(static_cast<uint64_t>(boxes + 1));
    states[boxes].world[13] = -.25f;
    Scene<N> world(api, bodies, states, std::span<const MmsPhysicsJointV1>(joints));
    for (int step = 0; step < warmup; ++step)
        world.StepSeconds(1, 1.f / 60.f, "warm up the perf scene");
    const auto start = std::chrono::steady_clock::now();
    for (int step = 0; step < measured; ++step)
        world.StepSeconds(1, 1.f / 60.f, "step the perf scene");
    const auto elapsed =
        std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();
    std::fprintf(stderr, "MMS_PERF %-14s bodies=%zu joints=%zu steps=%d total=%.2fs avg=%.2fms\n",
                 label, boxes + 1, joints.size(), measured, double(elapsed),
                 double(elapsed) * 1000.0 / measured);
}

// A row of touching boxes joined pairwise, the shape MMD actually builds: box i
// and box i+1 sit one box-width apart with the joint frames set so the rest pose
// already satisfies the constraint. The pile scenes cannot test this -- their
// joints would demand that bodies 1.4 units apart share an origin, which is a
// constraint violation from the first step and says nothing about joint cost.
template <std::size_t N>
void PerfChain(const MmsPhysicsSolverV1& api, std::size_t boxes, bool limited,
               const char* label, int warmup, int measured) {
    std::array<MmsPhysicsBodyV1, N> bodies{};
    std::array<MmsPhysicsStateV1, N> states{};
    std::vector<MmsPhysicsJointV1> joints;
    for (std::size_t i = 0; i < boxes; ++i) {
        bodies[i] = Body(static_cast<uint64_t>(i + 1), MMS_PHYSICS_SHAPE_BOX);
        states[i] = Pose(static_cast<uint64_t>(i + 1), static_cast<float>(i), .5f);
        states[i].force[1] = -19.62f;
    }
    bodies[boxes] = Body(static_cast<uint64_t>(boxes + 1), MMS_PHYSICS_SHAPE_BOX,
                         MMS_PHYSICS_MOTION_STATIC);
    bodies[boxes].size[0] = static_cast<float>(boxes) * .5f + 2.f;
    bodies[boxes].size[1] = .25f;
    bodies[boxes].size[2] = 4.f;
    states[boxes] = Pose(static_cast<uint64_t>(boxes + 1));
    states[boxes].world[13] = -.25f;
    for (uint32_t i = 0; i + 1 < boxes; ++i) {
        MmsPhysicsJointV1 joint = FreeJoint();
        joint.bodyA = i;
        joint.bodyB = i + 1;
        joint.frameB[12] = -1.f;
        if (limited) {
            for (int axis = 0; axis < 3; ++axis) {
                joint.linearLower[axis] = -.05f;
                joint.linearUpper[axis] = .05f;
                joint.angularLower[axis] = -.1f;
                joint.angularUpper[axis] = .1f;
            }
        }
        joints.push_back(joint);
    }
    Scene<N> world(api, bodies, states, std::span<const MmsPhysicsJointV1>(joints));
    for (int step = 0; step < warmup; ++step)
        world.StepSeconds(1, 1.f / 60.f, "warm up the chain scene");
    const auto start = std::chrono::steady_clock::now();
    for (int step = 0; step < measured; ++step)
        world.StepSeconds(1, 1.f / 60.f, "step the chain scene");
    const auto elapsed =
        std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();
    std::fprintf(stderr, "MMS_PERF %-14s bodies=%zu joints=%zu steps=%d total=%.2fs avg=%.2fms\n",
                 label, boxes + 1, joints.size(), measured, double(elapsed),
                 double(elapsed) * 1000.0 / measured);
}

// Sweep: does the step cost track body count, or the joint machinery? The
// 184 ms that this project quoted came from rigid140, which has 27 joints and
// the root channel; the 47-body pile without joints measured 5.6 ms.
void RunPerfSweep(const MmsPhysicsSolverV1& api, bool bridge) {
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", bridge ? L"1" : nullptr);
    const char* mode = bridge ? "bridge" : "local";
    std::fprintf(stderr, "MMS_PERF_BEGIN mode=%s\n", mode);
    PerfPile<48>(api, 47, {}, mode, 3, 20);
    PerfPile<151>(api, 150, {}, mode, 3, 10);
    PerfPile<301>(api, 300, {}, mode, 2, 5);
    // A chain of free joints over the same 47 boxes: same body count, joint rows
    // added, still no root bodies because every parent is dynamic.
    std::vector<MmsPhysicsJointV1> chain;
    for (uint32_t i = 0; i + 1 < 47; ++i) {
        MmsPhysicsJointV1 joint = FreeJoint();
        joint.bodyA = i;
        joint.bodyB = i + 1;
        chain.push_back(joint);
    }
    PerfPile<48>(api, 47, chain, "47+46joints", 3, 10);

    PerfChain<48>(api, 47, false, "chain-free", 3, 10);
    PerfChain<48>(api, 47, true, "chain-limited", 3, 10);
    PerfChain<151>(api, 150, true, "chain150-lim", 2, 5);
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
}

void RunPerfDiagnostic(const MmsPhysicsSolverV1& api) {
    const char* mode = std::getenv("MMS_SMOKE_PERF");
    if (!mode) return;
    const bool bridge = std::strcmp(mode, "bridge") != 0 ? false : true;
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", bridge ? L"1" : nullptr);

    constexpr std::size_t kBoxes = 46;
    constexpr std::size_t kTotal = kBoxes + 1;
    std::array<MmsPhysicsBodyV1, kTotal> bodies{};
    std::array<MmsPhysicsStateV1, kTotal> states{};
    // A 4 x 4 footprint, stacked three high, each layer a little apart so the
    // initial geometry is legal without relying on the overlap exclusion.
    for (std::size_t i = 0; i < kBoxes; ++i) {
        bodies[i] = Body(static_cast<uint64_t>(i + 1), MMS_PHYSICS_SHAPE_BOX);
        const std::size_t layer = i / 16;
        const std::size_t slot = i % 16;
        const float x = static_cast<float>(slot % 4) * 1.4f - 2.1f;
        const float z = static_cast<float>(slot / 4) * 1.4f - 2.1f;
        states[i] = Pose(static_cast<uint64_t>(i + 1), x, 1.2f + static_cast<float>(layer) * 1.4f);
        states[i].world[14] = z;
        // The local solver takes gravity as a per-body force; the bridge has its
        // own vector. Feeding neither would compare two scene that never move.
        states[i].force[1] = -19.62f;
    }
    bodies[kBoxes] = Body(static_cast<uint64_t>(kBoxes + 1), MMS_PHYSICS_SHAPE_BOX, MMS_PHYSICS_MOTION_STATIC);
    bodies[kBoxes].size[0] = 6.f;
    bodies[kBoxes].size[1] = .25f;
    bodies[kBoxes].size[2] = 6.f;
    states[kBoxes] = Pose(static_cast<uint64_t>(kBoxes + 1));
    states[kBoxes].world[13] = -.25f;

    constexpr int kWarmup = 3;
    constexpr int kMeasured = 20;
    Scene<kTotal> world(api, bodies, states);
    for (int step = 0; step < kWarmup; ++step) {
        world.StepSeconds(1, 1.f / 60.f, "warm up the perf scene");
    }
    const auto start = std::chrono::steady_clock::now();
    for (int step = 0; step < kMeasured; ++step) {
        world.StepSeconds(1, 1.f / 60.f, "step the perf scene");
    }
    const auto elapsed = std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();
    SetEnvironmentVariableW(L"MMS_PPF_BRIDGE", nullptr);
    std::fprintf(stderr, "MMS_PERF mode=%s bodies=%zu steps=%d total=%.2fs avg=%.1fms\n", mode,
                 kTotal, kMeasured, double(elapsed), double(elapsed) * 1000.0 / kMeasured);
}

int wmain(int argc, wchar_t** argv) {
    Check(argc == 2, "usage: mms_ppf_smoke MmsPPFBone.dll");
    const auto pluginPath = std::filesystem::absolute(argv[1]).lexically_normal();
    const auto bridgePath = pluginPath.parent_path() / L"ppf_mms_bridge.dll";
    const auto module = LoadLibraryExW(pluginPath.c_str(), nullptr,
                                       LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
    Check(module, "load native plugin DLL");
    Check(GetModuleHandleW(bridgePath.c_str()), "load the bridge packaged beside the plugin");
    const auto unload = [&] {
        Check(FreeLibrary(module), "unload plugin DLL");
        Check(!GetModuleHandleW(pluginPath.c_str()) && !GetModuleHandleW(bridgePath.c_str()),
              "both the plugin and its CPU bridge are unmapped");
    };
    Check(FindResourceW(module, L"MMS_PLUGIN_MANIFEST_V1", MAKEINTRESOURCEW(10)), "embedded manifest");
    const auto entry = reinterpret_cast<MmsPluginGetApiFn>(GetProcAddress(module, "MMSPluginGetApi"));
    const auto lastHullVertexCount =
        reinterpret_cast<uint32_t (*)()>(GetProcAddress(module, "MmsPPFBoneTestLastHullVertexCount"));
    Check(lastHullVertexCount != nullptr, "diagnostic hull vertex count export");
    MmsPluginApiV1 plugin{};
    Check(entry && entry(2, 0, sizeof(plugin), &plugin) == MMS_E_VERSION &&
          entry(1, 0, sizeof(plugin), &plugin) == MMS_OK, "negotiate MMS plugin ABI");
    CheckStepPacing();
    if (std::getenv("MMS_SMOKE_PERF")) {
        Host perfHost;
        MmsHostV1 perfApi{{sizeof(perfApi), 1, 0}, &perfHost, Host::Query};
        void* perfInstance = nullptr;
        Check(plugin.create(&perfApi, nullptr, &perfInstance) == MMS_OK &&
              plugin.start(perfInstance) == MMS_OK,
              "register for the perf diagnostic");
        RunPerfSweep(perfHost.solver, std::strcmp(std::getenv("MMS_SMOKE_PERF"), "local") != 0);
        plugin.stop(perfInstance);
        plugin.destroy(perfInstance);
        unload();
        std::printf("PASS perf diagnostic completed\n");
        return 0;
    }
    if (std::getenv("MMS_SMOKE_TOPPLE")) {
        Host toppleHost;
        MmsHostV1 toppleApi{{sizeof(toppleApi), 1, 0}, &toppleHost, Host::Query};
        void* toppleInstance = nullptr;
        Check(plugin.create(&toppleApi, nullptr, &toppleInstance) == MMS_OK &&
              plugin.start(toppleInstance) == MMS_OK,
              "register for the topple diagnostic");
        RunToppleDiagnostic(toppleHost.solver);
        plugin.stop(toppleInstance);
        plugin.destroy(toppleInstance);
        unload();
        std::printf("PASS topple diagnostic completed\n");
        return 0;
    }
    Host host;
    MmsHostV1 hostApi{{sizeof(hostApi), 1, 0}, &host, Host::Query};
    void* instance = nullptr;
    Check(plugin.create(&hostApi, nullptr, &instance) == MMS_OK && plugin.start(instance) == MMS_OK && host.active,
          "register and activate through the physics service");
    Check(host.queries == 4 && host.requestedMinor[0] == MMS_PHYSICS_BACKEND_MESH_MINOR &&
          host.requestedMinor[1] == MMS_PHYSICS_BACKEND_SETTINGS_MINOR &&
          host.requestedMinor[2] == MMS_PHYSICS_BACKEND_TIMING_MINOR && host.requestedMinor[3] == 0,
          "a 1.0 host is asked for 1.5, 1.4 and 1.3 before the service falls back to 1.0");
    constexpr uint64_t implemented = MMS_PHYSICS_CAP_SPHERE | MMS_PHYSICS_CAP_BOX | MMS_PHYSICS_CAP_CAPSULE_Y |
        MMS_PHYSICS_CAP_PLANE | MMS_PHYSICS_CAP_KINEMATIC | MMS_PHYSICS_CAP_SPRING_6DOF;
    Check(host.solver.capabilities == implemented, "solver advertises implemented features");
    const auto coldTopple = RunTopple(host.solver, true, .75f, 15.0);
    CheckSynchronization(host.solver);
    CheckHeavyHairRigids(host.solver);
    CheckFloor(host.solver);
    CheckProxyOrientation(host.solver);
    CheckLinkedCollision(host.solver);
    CheckContactMaterial(host.solver);
    CheckJoint(host.solver);
    CheckChain(host.solver);
    Check(plugin.stop(instance) == MMS_OK && !host.active && !host.solver.create, "unregister when stopping");
    Check(plugin.start(instance) == MMS_OK, "restart the plugin on the same host");
    host.solver = {};
    host.active = false;
    host.closing = true;
    Check(plugin.stop(instance) == MMS_OK, "stop after the host revokes solver access");
    plugin.destroy(instance);

    Host timedHost;
    timedHost.supportedMinor = MMS_PHYSICS_BACKEND_TIMING_MINOR;
    MmsHostV1 timedApi{{sizeof(timedApi), 1, 0}, &timedHost, Host::Query};
    void* timedInstance = nullptr;
    Check(plugin.create(&timedApi, nullptr, &timedInstance) == MMS_OK && plugin.start(timedInstance) == MMS_OK &&
          timedHost.active, "register and activate on a 1.3 host");
    Check(timedHost.queries == 3 && timedHost.requestedMinor[0] == MMS_PHYSICS_BACKEND_MESH_MINOR &&
          timedHost.requestedMinor[1] == MMS_PHYSICS_BACKEND_SETTINGS_MINOR &&
          timedHost.requestedMinor[2] == MMS_PHYSICS_BACKEND_TIMING_MINOR,
          "a 1.3 host answers the timing query after the mesh and settings queries");
    Check(timedHost.solver.capabilities == (implemented | MMS_PHYSICS_CAP_STEP_TIMING),
          "solver advertises step timing on a 1.3 host");
    CheckTiming(timedHost.solver);
    Check(plugin.stop(timedInstance) == MMS_OK && !timedHost.active && !timedHost.solver.create,
          "unregister the timed solver when stopping");
    plugin.destroy(timedInstance);

    Host settingsHost;
    settingsHost.supportedMinor = MMS_PHYSICS_BACKEND_SETTINGS_MINOR;
    MmsHostV1 settingsApi{{sizeof(settingsApi), 1, 0}, &settingsHost, Host::Query};
    void* settingsInstance = nullptr;
    Check(plugin.create(&settingsApi, nullptr, &settingsInstance) == MMS_OK &&
          plugin.start(settingsInstance) == MMS_OK && settingsHost.active,
          "register and activate on a 1.4 host");
    Check(settingsHost.queries == 2 && settingsHost.requestedMinor[0] == MMS_PHYSICS_BACKEND_MESH_MINOR &&
          settingsHost.requestedMinor[1] == MMS_PHYSICS_BACKEND_SETTINGS_MINOR,
          "a 1.4 host answers the settings query after the mesh query");
    Check(settingsHost.solver.capabilities ==
          (implemented | MMS_PHYSICS_CAP_STEP_TIMING | MMS_PHYSICS_CAP_ENGINE_SETTINGS),
          "solver advertises step timing and engine settings on a 1.4 host");
    CheckEngineSettings(settingsHost, settingsHost.solver);
    CheckSolverSetting(settingsHost, settingsHost.solver);
    CheckSolverAgreement(settingsHost, settingsHost.solver);
    Check(plugin.stop(settingsInstance) == MMS_OK && !settingsHost.active && !settingsHost.solver.create,
          "unregister the settings solver when stopping");
    plugin.destroy(settingsInstance);

    Host meshHost;
    meshHost.supportedMinor = MMS_PHYSICS_BACKEND_MESH_MINOR;
    MmsHostV1 meshApi{{sizeof(meshApi), 1, 0}, &meshHost, Host::Query};
    void* meshInstance = nullptr;
    Check(plugin.create(&meshApi, nullptr, &meshInstance) == MMS_OK && plugin.start(meshInstance) == MMS_OK &&
          meshHost.active, "register and activate on a 1.5 host");
    Check(meshHost.queries == 1 && meshHost.requestedMinor[0] == MMS_PHYSICS_BACKEND_MESH_MINOR,
          "a 1.5 host answers the mesh query directly");
    Check(meshHost.solver.capabilities ==
          (implemented | MMS_PHYSICS_CAP_STEP_TIMING | MMS_PHYSICS_CAP_ENGINE_SETTINGS | MMS_PHYSICS_CAP_MESH_HULLS),
          "solver advertises mesh hulls on a 1.5 host");
    CheckMeshHulls(meshHost.solver);
    CheckDenseHullReduction(meshHost.solver, lastHullVertexCount);
    CheckBridgeMeshHull(meshHost.solver);
    CheckDiagnostics(meshHost.solver, lastHullVertexCount);
    CheckBridgeAdapter(meshHost.solver);
    CheckBridgeSubsteps(meshHost.solver);
    CheckBridgeRotation(meshHost.solver);
    CheckBridgeOverlap(meshHost.solver);
    CheckBridgeJoint(meshHost.solver);
    CheckBridgeHull(meshHost.solver);
    CheckBridgeKinematicRoot(meshHost.solver);
    CheckToppleReplay(coldTopple, RunTopple(meshHost.solver, true, .75f, 15.0));
    Check(plugin.stop(meshInstance) == MMS_OK && !meshHost.active && !meshHost.solver.create,
          "unregister the mesh solver when stopping");
    plugin.destroy(meshInstance);

    unload();
    std::puts("PASS MMS ABI registration, rigid collision proxies, filtering, joints, host state synchronization, step timing normalization, engine settings, mesh hulls, dense hull reduction, diagnostics and unloading");
}
