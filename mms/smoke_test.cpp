#include <mms/physics_backend.h>
#include <windows.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <span>
#include <string_view>

namespace {

void Check(bool pass, const char* message) {
    if (pass) return;
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
}

struct Host {
    MmsPhysicsSolverV1 solver{};
    decltype(MmsPhysicsSolverV1_1::stepSoft) stepSoft = nullptr;
    bool supportsSoft = true;
    bool active = false;
    bool closing = false;

    static MmsResult Query(void* context, MmsString name, uint32_t major, uint32_t minor, uint32_t size, void* out) {
        if (std::string_view(name.data, name.bytes) != MMS_PHYSICS_BACKEND_SERVICE) return MMS_E_NOT_FOUND;
        auto& host = *static_cast<Host*>(context);
        if (major != 1 || minor > (host.supportsSoft ? MMS_PHYSICS_BACKEND_SOFT_MINOR : 0)) return MMS_E_VERSION;
        if (size < sizeof(MmsPhysicsBackendApiV1)) return MMS_E_ARGUMENT;
        *static_cast<MmsPhysicsBackendApiV1*>(out) = {{sizeof(MmsPhysicsBackendApiV1), 1, static_cast<uint16_t>(minor)}, context,
            [](void* user, const MmsPhysicsSolverV1* solver, MmsHandle* handle) -> MmsResult {
                auto& host = *static_cast<Host*>(user);
                Check(!host.solver.create, "a plugin registers only one solver");
                Check(solver->h.major == 1 && solver->h.minor == unsigned(host.supportsSoft) &&
                      solver->h.size == (host.supportsSoft ? sizeof(MmsPhysicsSolverV1_1) : sizeof(*solver)), "solver ABI");
                host.solver = *solver;
                if (host.supportsSoft) host.stepSoft = reinterpret_cast<const MmsPhysicsSolverV1_1*>(solver)->stepSoft;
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
                host.stepSoft = nullptr;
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

    ~Scene() { solver.destroy(solver.user, world); }

    void Step(unsigned count = 1, const char* message = "step and write in place") {
        const MmsPhysicsStepV1 step{{sizeof(step), 1, 0}, static_cast<uint32_t>(N), 24,
            1.f / 120.f, .2f, 0.f, 0, state.data(), state.data()};
        for (unsigned i = 0; i < count; ++i) {
            Check(solver.step(solver.user, world, &step) == MMS_OK, message);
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

void CheckSoft(const Host& host) {
    const MmsPhysicsSoftNodeV1 nodes[]{
        {{0,1,0},{0,1,0},0}, {{1.8f,1,0},{1.8f,1,0},1}, {{.4f,2,0},{.4f,2,0},1},
        {{.5f,-.3f,0},{0,.2f,0},1}, {{0,0,0},{0,0,0},1}};
    const MmsPhysicsSoftLinkV1 links[]{{{0,1},1,.8f},{{0,2},1,.8f}};
    const MmsPhysicsSoftFaceV1 faces[]{{{0,1,2},{1,1,1.41421356f},.6f}};
    const MmsPhysicsSoftAnchorV1 anchors[]{{4,{0,2,0},1}};
    const MmsPhysicsSoftContactV1 contacts[]{{1,{3},{1},{0,1,0},0,.04f,.6f,{}}};
    MmsPhysicsSoftPositionV1 positions[5]{};
    MmsPhysicsSoftReactionV1 anchorReaction{}, contactReaction{};
    const MmsPhysicsSoftStepV1 step{{sizeof(step),1,0},5,2,1,1,1,64,1.f/60,
        nodes,links,faces,anchors,contacts,positions,&anchorReaction,&contactReaction};
    Check(host.stepSoft && host.stepSoft(host.solver.user,&step) == MMS_OK,"solve PPF cloth, floor and anchor together");
    Check(positions[0].position[1] == 1 && positions[0].position[0] == 0,"keep pin fixed");
    Check(positions[1].position[0] < 1.2f && positions[2].position[0] < .3f,"PPF elasticity restores stretch and shear");
    Check(positions[3].position[1] > 0 && contactReaction.impulse[1] < 0,"cubic contact resolves floor and returns a reaction");
    Check(positions[4].position[1] > 1.99f && anchorReaction.impulse[1] < 0,"soft anchor moves and returns a reaction");
}

} // namespace

int wmain(int argc, wchar_t** argv) {
    Check(argc == 2, "usage: mms_ppf_smoke MmsPPFBone.dll");
    const auto module = LoadLibraryW(argv[1]);
    Check(module, "load native plugin DLL");
    Check(FindResourceW(module, L"MMS_PLUGIN_MANIFEST_V1", MAKEINTRESOURCEW(10)), "embedded manifest");
    const auto entry = reinterpret_cast<MmsPluginGetApiFn>(GetProcAddress(module, "MMSPluginGetApi"));
    MmsPluginApiV1 plugin{};
    Check(entry && entry(2, 0, sizeof(plugin), &plugin) == MMS_E_VERSION &&
          entry(1, 0, sizeof(plugin), &plugin) == MMS_OK, "negotiate MMS plugin ABI");
    Host host;
    MmsHostV1 hostApi{{sizeof(hostApi), 1, 0}, &host, Host::Query};
    void* instance = nullptr;
    Check(plugin.create(&hostApi, nullptr, &instance) == MMS_OK && plugin.start(instance) == MMS_OK && host.active,
          "register and activate through the physics service");
    Check(host.solver.capabilities == (MMS_PHYSICS_CAP_SPHERE | MMS_PHYSICS_CAP_BOX | MMS_PHYSICS_CAP_CAPSULE_Y |
          MMS_PHYSICS_CAP_PLANE | MMS_PHYSICS_CAP_KINEMATIC | MMS_PHYSICS_CAP_SPRING_6DOF | MMS_PHYSICS_CAP_SOFT_BODY),
          "solver advertises implemented features");
    CheckSynchronization(host.solver);
    CheckHeavyHairRigids(host.solver);
    CheckFloor(host.solver);
    CheckLinkedCollision(host.solver);
    CheckContactMaterial(host.solver);
    CheckJoint(host.solver);
    CheckChain(host.solver);
    CheckSoft(host);
    Check(plugin.stop(instance) == MMS_OK && !host.active && !host.solver.create, "unregister when stopping");
    Check(plugin.start(instance) == MMS_OK, "restart the plugin on the same host");
    host.solver = {};
    host.active = false;
    host.closing = true;
    Check(plugin.stop(instance) == MMS_OK, "stop after the host revokes solver access");
    plugin.destroy(instance);
    Host legacy;
    legacy.supportsSoft = false;
    hostApi.context = &legacy;
    Check(plugin.create(&hostApi,nullptr,&instance) == MMS_OK && plugin.start(instance) == MMS_OK,"negotiate with legacy rigid-only host");
    Check(!(legacy.solver.capabilities & MMS_PHYSICS_CAP_SOFT_BODY) && !legacy.stepSoft,"legacy host keeps its original ABI");
    Check(plugin.stop(instance) == MMS_OK,"unregister from legacy host");
    plugin.destroy(instance);
    Check(FreeLibrary(module), "unload plugin DLL");
    std::puts("PASS MMS ABI registration, rigid bodies, cloth, filtering, joints, host state synchronization and unloading");
}
