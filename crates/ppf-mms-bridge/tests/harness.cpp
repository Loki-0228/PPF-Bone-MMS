// Minimal C ABI harness for ppf_mms_bridge.dll. Loads the DLL dynamically so
// no import library or link step is needed.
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

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: harness <path-to-ppf_mms_bridge.dll>\n");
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
    auto last_error = reinterpret_cast<decltype(&ppf_mms_last_error)>(GetProcAddress(module, "ppf_mms_last_error"));
    bool ok = Check(create && step && destroy && last_error, "resolve the exported C ABI");
    if (!ok) return 1;

    PpfMmsBodyDesc descs[2]{};
    descs[0].position[0] = 0.0f;
    descs[0].position[1] = 1.0f;
    descs[0].position[2] = 0.0f;
    descs[1].position[0] = 1.0f;
    descs[1].position[1] = 2.0f;
    descs[1].position[2] = 0.0f;
    PpfMmsBridge* bridge = nullptr;
    ok = Check(create(descs, 2, &bridge) == PPF_MMS_STATUS_OK && bridge != nullptr, "create two bodies");
    PpfMmsBodyInput inputs[2]{};
    for (int index = 0; index < 2; ++index) {
        inputs[index].index = static_cast<uint32_t>(index);
    }
    PpfMmsBodyOutput outputs[2]{};
    PpfMmsStepOutput step_output{};
    step_output.body_count = 2;
    step_output.outputs = outputs;
    constexpr float dt = 1.0f / 60.0f;
    for (int frame = 0; ok && frame < 10; ++frame) {
        PpfMmsStepInput step_input{};
        step_input.body_count = 2;
        step_input.inputs = inputs;
        step_input.dt = dt;
        ok = Check(step(bridge, &step_input, &step_output) == PPF_MMS_STATUS_OK, "step succeeds");
        ok = ok && Check(step_output.frame == static_cast<uint32_t>(frame + 1), "frame advances one per step");
        ok = ok && Check(outputs[0].position[1] < 1.0f && std::isfinite(outputs[0].position[1]), "body falls under gravity");
    }
    if (ok) {
        inputs[0].flags = PPF_MMS_INPUT_POSITION;
        inputs[0].position[1] = 0.5f;
        PpfMmsStepInput step_input{};
        step_input.body_count = 2;
        step_input.inputs = inputs;
        step_input.dt = dt;
        ok = Check(step(bridge, &step_input, &step_output) == PPF_MMS_STATUS_OK, "kinematic position step succeeds");
        ok = ok && Check(std::abs(outputs[0].position[1] - 0.5f) < 1e-4f, "position override reaches the output");
    }
    PpfMmsStepInput bad{};
    bad.body_count = 99;
    bad.inputs = inputs;
    bad.dt = dt;
    ok = ok && Check(step(bridge, &bad, &step_output) != PPF_MMS_STATUS_OK, "mismatched body count is rejected");
    const char* error = last_error();
    ok = ok && Check(error != nullptr && std::strlen(error) > 0, "last error is readable");
    destroy(bridge);
    destroy(nullptr);
    FreeLibrary(module);
    if (!ok) return 1;
    std::puts("PASS ppf-mms-bridge C ABI create/step/destroy, panic-contained errors and destroy");
    return 0;
}
