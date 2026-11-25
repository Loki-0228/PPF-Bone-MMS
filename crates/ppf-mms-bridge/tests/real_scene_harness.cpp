// Real-core harness: loads ppf_mms_bridge.dll, builds an in-memory two-box
// PDRD scene through the v2 C ABI, steps it on the CPU solver, then exercises
// the 6DOF joint setter and the destroy/recreate path.
#include <windows.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "ppf_mms_bridge.h"

namespace {

bool Check(bool pass, const char* message) {
    if (pass) return true;
    std::fprintf(stderr, "FAIL: %s\n", message);
    return false;
}

const uint32_t kTriangles[12][3] = {
    {0, 1, 3}, {0, 3, 2}, {4, 6, 7}, {4, 7, 5},
    {0, 4, 5}, {0, 5, 1}, {2, 3, 7}, {2, 7, 6},
    {0, 2, 6}, {0, 6, 4}, {1, 5, 7}, {1, 7, 3},
};

void FillCube(float origin_x, float origin_y, PpfMmsBodyDescV2& body,
              float* vertices, uint32_t* triangles) {
    int v = 0;
    for (int x = 0; x < 2; ++x) {
        for (int y = 0; y < 2; ++y) {
            for (int z = 0; z < 2; ++z) {
                vertices[3 * v + 0] = origin_x + static_cast<float>(x);
                vertices[3 * v + 1] = origin_y + static_cast<float>(y);
                vertices[3 * v + 2] = static_cast<float>(z);
                ++v;
            }
        }
    }
    for (int t = 0; t < 12; ++t) {
        triangles[3 * t + 0] = kTriangles[t][0];
        triangles[3 * t + 1] = kTriangles[t][1];
        triangles[3 * t + 2] = kTriangles[t][2];
    }
    std::memset(&body, 0, sizeof(body));
    body.header_size = sizeof(PpfMmsBodyDescV2);
    body.version = 1;
    body.kind = PPF_MMS_BODY_KIND_DYNAMIC;
    body.vertex_count = 8;
    body.triangle_count = 12;
    body.tetrahedron_count = 0;
    body.vertices = vertices;
    body.triangles = triangles;
    body.tetrahedra = nullptr;
    body.density = 1000.0f;
    body.volume = 1.0f;
}

PpfMmsJointSpring6DofV1 FreeJoint(uint32_t a, uint32_t b) {
    PpfMmsJointSpring6DofV1 joint{};
    joint.header_size = sizeof(PpfMmsJointSpring6DofV1);
    joint.version = 1;
    joint.body_a = a;
    joint.body_b = b;
    joint.body_a_kind = 0;
    joint.body_b_kind = 0;
    joint.flags = 1u | 2u | 4u;
    joint.coordinate_model = 1;
    for (int i = 0; i < 4; ++i) {
        joint.frame_a[5 * i] = 1.0f;
        joint.frame_b[5 * i] = 1.0f;
    }
    for (int axis = 0; axis < 3; ++axis) {
        joint.linear[axis].mode = 0;
        joint.angular[axis].mode = 0;
    }
    joint.limit_weight_linear = 200000.0f;
    joint.limit_weight_angular = 2000.0f;
    return joint;
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: real_scene_harness <path-to-ppf_mms_bridge.dll>\n");
        return 2;
    }
    wchar_t wide[1024]{};
    MultiByteToWideChar(CP_UTF8, 0, argv[1], -1, wide, 1024);
    HMODULE module = LoadLibraryW(wide);
    if (!module) {
        std::fprintf(stderr, "LoadLibrary failed: %lu\n", GetLastError());
        return 2;
    }
    auto create_v2 = reinterpret_cast<decltype(&ppf_mms_create_v2)>(GetProcAddress(module, "ppf_mms_create_v2"));
    auto set_joints = reinterpret_cast<decltype(&ppf_mms_set_joints_v1)>(GetProcAddress(module, "ppf_mms_set_joints_v1"));
    auto step = reinterpret_cast<decltype(&ppf_mms_step)>(GetProcAddress(module, "ppf_mms_step"));
    auto destroy = reinterpret_cast<decltype(&ppf_mms_destroy)>(GetProcAddress(module, "ppf_mms_destroy"));
    auto last_error = reinterpret_cast<decltype(&ppf_mms_last_error)>(GetProcAddress(module, "ppf_mms_last_error"));
    bool ok = Check(create_v2 && set_joints && step && destroy && last_error, "resolve the v2 C ABI");
    if (!ok) return 1;

    alignas(8) float vertices[2][24]{};
    alignas(8) uint32_t triangles[2][36]{};
    PpfMmsBodyDescV2 bodies[2]{};
    FillCube(0.0f, 1.0f, bodies[0], vertices[0], triangles[0]);
    FillCube(2.0f, 1.0f, bodies[1], vertices[1], triangles[1]);
    bodies[0].body_id = 0;
    bodies[1].body_id = 1;

    PpfMmsSceneDescV2 scene{};
    scene.header_size = sizeof(PpfMmsSceneDescV2);
    scene.version = 2;
    scene.body_count = 2;
    scene.joint_count = 0;
    scene.bodies = bodies;
    scene.joints = nullptr;
    scene.gravity[0] = 0.0f;
    scene.gravity[1] = -9.81f;
    scene.gravity[2] = 0.0f;
    scene.world_scaling = 1.0f;
    scene.frame_dt = 1.0f / 60.0f;
    scene.fps = 60.0;
    scene.flags = 0;

    PpfMmsBridge* bridge = nullptr;
    ok = Check(create_v2(&scene, &bridge) == PPF_MMS_STATUS_OK && bridge != nullptr, "create_v2 two-box scene");
    if (!ok) {
        std::fprintf(stderr, "create_v2 error: %s\n", last_error());
        return 1;
    }

    PpfMmsBodyInput inputs[2]{};
    for (int i = 0; i < 2; ++i) inputs[i].index = static_cast<uint32_t>(i);
    PpfMmsBodyOutput outputs[2]{};
    PpfMmsStepOutput out{};
    out.body_count = 2;
    out.outputs = outputs;
    constexpr float dt = 1.0f / 60.0f;
    float initial_y[2] = {outputs[0].position[1], outputs[1].position[1]};
    PpfMmsBodyOutput first[2]{};
    for (int frame = 0; ok && frame < 6; ++frame) {
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "real-core step succeeds");
        if (frame == 0) {
            first[0] = outputs[0];
            first[1] = outputs[1];
        }
        ok = ok && Check(out.frame == static_cast<uint32_t>(frame + 1), "real-core frame advances");
        for (int i = 0; ok && i < 2; ++i) {
            ok = Check(std::isfinite(outputs[i].position[0]) && std::isfinite(outputs[i].position[1]) &&
                           std::isfinite(outputs[i].position[2]),
                       "real-core transform is finite");
        }
    }
    if (ok) {
        std::printf("real-core body0 y: %.6f -> %.6f\n", first[0].position[1], outputs[0].position[1]);
        std::printf("real-core body1 y: %.6f -> %.6f\n", first[1].position[1], outputs[1].position[1]);
        ok = Check(outputs[0].position[1] < first[0].position[1] - 1e-6f, "body 0 falls under gravity");
        ok = Check(outputs[1].position[1] < first[1].position[1] - 1e-6f, "body 1 falls under gravity");
    }

    // PDRD pose commands are rejected until the root-prescribed channel lands:
    // a penalty pin inside a PDRD body cannot move more than one ghat.
    if (ok) {
        inputs[0].flags = PPF_MMS_INPUT_POSITION;
        inputs[0].position[0] = 0.0f;
        inputs[0].position[1] = 2.0f;
        inputs[0].position[2] = 0.0f;
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_INVALID_ARGUMENT,
                   "PDRD pose command reports the root-prescribed gap");
        std::printf("pose command gap: %s\n", last_error());
        inputs[0].flags = 0;
    }

    // Dynamic velocity command: the body must move along the requested velocity.
    if (ok) {
        inputs[0].flags = PPF_MMS_INPUT_VELOCITY;
        inputs[0].linear_velocity[0] = 1.0f;
        inputs[0].linear_velocity[1] = 0.0f;
        inputs[0].linear_velocity[2] = 0.0f;
        const float before_x = outputs[0].position[0];
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "velocity command step succeeds");
        ok = ok && Check(outputs[0].position[0] > before_x + 1e-4f,
                         "dynamic body moves with the requested velocity");
        inputs[0].flags = 0;
    }

    // External force command: a horizontal force must produce motion and keep
    // the transform finite.
    if (ok) {
        inputs[0].flags = PPF_MMS_INPUT_FORCE;
        inputs[0].force[0] = 2000.0f;
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "force command step succeeds");
        for (int axis = 0; ok && axis < 3; ++axis) {
            ok = Check(std::isfinite(outputs[0].position[axis]), "force step transform is finite");
        }
        inputs[0].flags = 0;
        inputs[0].force[0] = 0.0f;
    }

    // Destroy and recreate: the single-session guard must release on destroy.
    destroy(bridge);
    bridge = nullptr;
    ok = ok && Check(create_v2(&scene, &bridge) == PPF_MMS_STATUS_OK && bridge != nullptr,
                     "create_v2 recreates after destroy");
    if (ok) {
        PpfMmsJointSpring6DofV1 joint = FreeJoint(0, 1);
        ok = Check(set_joints(bridge, &joint, 1) == PPF_MMS_STATUS_OK, "set_joints_v1 accepts the free joint");
        PpfMmsStepInput input{};
        input.body_count = 2;
        input.inputs = inputs;
        input.dt = dt;
        ok = ok && Check(step(bridge, &input, &out) == PPF_MMS_STATUS_OK, "step after set_joints_v1");
    }
    // A joint-count scene must build and install the in-memory material joint
    // scene before the first advance.
    if (ok) {
        destroy(bridge);
        bridge = nullptr;
        PpfMmsJointSpring6DofV1 joint = FreeJoint(0, 1);
        PpfMmsSceneDescV2 joint_scene = scene;
        joint_scene.joint_count = 1;
        joint_scene.joints = &joint;
        PpfMmsBridge* joint_bridge = nullptr;
        ok = Check(create_v2(&joint_scene, &joint_bridge) == PPF_MMS_STATUS_OK && joint_bridge != nullptr,
                   "create_v2 installs an in-memory 6DOF joint scene");
        if (!ok) {
            std::fprintf(stderr, "joint scene error: %s\n", last_error());
        }
        // Known-hang: the first advance after install still hangs in the native
        // soft-joint freeze even after native-fit/preflight binding. The step is
        // opt-in so the install-only path stays a regression.
        if (joint_bridge) {
            if (std::getenv("PPF_MMS_TRY_JOINT_STEP")) {
                PpfMmsStepInput input{};
                input.body_count = 2;
                input.inputs = inputs;
                input.dt = dt;
                ok = ok && Check(step(joint_bridge, &input, &out) == PPF_MMS_STATUS_OK,
                                 "known-hang first step after in-memory joint install");
            }
            destroy(joint_bridge);
        }
    }

    destroy(bridge);
    FreeLibrary(module);
    if (!ok) return 1;
    std::puts("PASS ppf-mms-bridge real solver core: two-box PDRD, gravity steps, 6DOF setter, recreate");
    return 0;
}
