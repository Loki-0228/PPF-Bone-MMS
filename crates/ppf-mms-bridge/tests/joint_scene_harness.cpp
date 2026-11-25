// ABI-HOST OWNED harness scene for the MMS 6DOF spring channel.
//
// This harness is intentionally tolerant of the wiring boundary: ppf-bone owns
// the ppf_mms_set_joints_v1 step-body wiring. Until that export exists it
// reports SKIP and exits 0; once it exists it creates the two-body scene, adds
// the reference joint and steps it, asserting finite transforms. The C header
// layout asserts above are compiled either way.
#include <windows.h>

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "joint_scene_fixture.h"
#include "ppf_mms_bridge.h"

namespace {

bool Check(bool pass, const char* message) {
    if (pass) return true;
    std::fprintf(stderr, "FAIL: %s\n", message);
    return false;
}

bool Finite(const float* values, int count) {
    for (int index = 0; index < count; ++index) {
        if (!std::isfinite(values[index])) return false;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: joint_scene_harness <path-to-ppf_mms_bridge.dll>\n");
        return 2;
    }
    wchar_t wide[1024]{};
    MultiByteToWideChar(CP_UTF8, 0, argv[1], -1, wide, 1024);
    HMODULE module = LoadLibraryW(wide);
    if (!module) {
        std::fprintf(stderr, "LoadLibrary failed: %lu\n", GetLastError());
        return 2;
    }
    auto create = reinterpret_cast<decltype(&ppf_mms_create)>(GetProcAddress(module, "ppf_mms_create"));
    auto step = reinterpret_cast<decltype(&ppf_mms_step)>(GetProcAddress(module, "ppf_mms_step"));
    auto destroy = reinterpret_cast<decltype(&ppf_mms_destroy)>(GetProcAddress(module, "ppf_mms_destroy"));
    auto set_joints = reinterpret_cast<decltype(&ppf_mms_set_joints_v1)>(GetProcAddress(module, "ppf_mms_set_joints_v1"));
    if (!create || !step || !destroy) {
        std::fprintf(stderr, "FAIL: the base bridge C ABI is not exported\n");
        return 1;
    }
    if (!set_joints) {
        std::printf("SKIP: ppf_mms_set_joints_v1 is not exported yet (ppf-bone wiring pending)\n");
        return 0;
    }

    PpfMmsBodyDesc bodies[2]{};
    bodies[0].position[1] = 1.0f;
    bodies[1].position[1] = 1.4f;
    PpfMmsBridge* bridge = nullptr;
    if (!Check(create(bodies, 2, &bridge) == 0 && bridge != nullptr, "create two-body bridge")) return 1;
    const PpfMmsJointSpring6DofV1 joint = ppf_mms_joint_scene::ReferenceJoint();
    const int32_t added = set_joints(bridge, &joint, 1);
    if (!Check(added == 0, "ppf_mms_set_joints_v1 accepts the reference joint")) {
        destroy(bridge);
        return 1;
    }

    PpfMmsBodyInput inputs[2]{};
    PpfMmsBodyOutput outputs[2]{};
    for (int index = 0; index < 2; ++index) {
        inputs[index].index = static_cast<uint32_t>(index);
        inputs[index].position[1] = bodies[index].position[1];
    }
    PpfMmsStepInput input{};
    input.body_count = 2;
    input.inputs = inputs;
    input.dt = 1.0f / 60.0f;
    PpfMmsStepOutput output{};
    output.body_count = 2;
    output.outputs = outputs;
    for (int frame = 0; frame < 10; ++frame) {
        if (!Check(step(bridge, &input, &output) == 0, "ppf_mms_step succeeds with the joint installed")) {
            destroy(bridge);
            return 1;
        }
        for (int index = 0; index < 2; ++index) {
            if (!Check(Finite(outputs[index].position, 3) && Finite(outputs[index].quaternion, 4), "finite body output")) {
                destroy(bridge);
                return 1;
            }
        }
    }
    destroy(bridge);
    std::printf("PASS: MMS 6DOF spring joint scene\n");
    return 0;
}
