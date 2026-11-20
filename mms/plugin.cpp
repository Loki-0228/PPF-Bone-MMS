#include "rigid_world.hpp"
#include "soft_world.hpp"

#include <new>

namespace {

struct Plugin {
    MmsPhysicsBackendApiV1 physics{};
    MmsHandle solver = 0;
};

MmsResult MMS_CALL Create(const MmsHostV1* host, const MmsCreateInfoV1*, void** out) noexcept {
    if (!out) return MMS_E_ARGUMENT;
    *out = nullptr;
    if (!host || host->h.size < sizeof(*host) || !host->queryService) return MMS_E_ARGUMENT;
    if (host->h.major != MMS_ABI_MAJOR) return MMS_E_VERSION;

    constexpr char id[] = MMS_PHYSICS_BACKEND_SERVICE;
    MmsPhysicsBackendApiV1 physics{};
    auto result = host->queryService(host->context, {id, sizeof(id) - 1}, 1,
        MMS_PHYSICS_BACKEND_SOFT_MINOR, sizeof(physics), &physics);
    if (result == MMS_E_VERSION)
        result = host->queryService(host->context, {id, sizeof(id) - 1}, 1, 0, sizeof(physics), &physics);
    if (result != MMS_OK) return result;
    if (physics.h.size < sizeof(physics) || physics.h.major != 1) return MMS_E_VERSION;
    if (!physics.registerSolver || !physics.selectSolver || !physics.unregisterSolver) return MMS_E_ARGUMENT;

    *out = new (std::nothrow) Plugin{physics};
    return *out ? MMS_OK : MMS_E_MEMORY;
}

MmsResult MMS_CALL Start(void* user) noexcept {
    auto& plugin = *static_cast<Plugin*>(user);
    auto& api = plugin.physics;
    if (plugin.solver) return api.selectSolver(api.context, plugin.solver);
    const bool soft = api.h.minor >= MMS_PHYSICS_BACKEND_SOFT_MINOR;
    const MmsPhysicsSolverV1_1 solver{{{soft ? sizeof(MmsPhysicsSolverV1_1) : sizeof(MmsPhysicsSolverV1),
        1, static_cast<uint16_t>(soft ? MMS_PHYSICS_BACKEND_SOFT_MINOR : 0)},
        ppf::mms::capabilities | (soft ? MMS_PHYSICS_CAP_SOFT_BODY : 0), nullptr,
        ppf::mms::CreateWorld, ppf::mms::StepWorld, ppf::mms::DestroyWorld}, ppf::mms::StepSoftWorld};
    auto result = api.registerSolver(api.context, &solver.base, &plugin.solver);
    if (result != MMS_OK) return result;
    result = api.selectSolver(api.context, plugin.solver);
    if (result != MMS_OK && api.unregisterSolver(api.context, plugin.solver) == MMS_OK) plugin.solver = 0;
    return result;
}

void MMS_CALL Event(void*, const MmsEventV1*) noexcept {}

MmsResult MMS_CALL Stop(void* user) noexcept {
    auto& plugin = *static_cast<Plugin*>(user);
    if (!plugin.solver) return MMS_OK;
    const auto result = plugin.physics.unregisterSolver(plugin.physics.context, plugin.solver);
    // MMS may revoke the registration and close the service before calling stop.
    if (result != MMS_OK && result != MMS_E_NOT_FOUND && result != MMS_E_NOT_READY) return result;
    plugin.solver = 0;
    return MMS_OK;
}

void MMS_CALL Destroy(void* user) noexcept { delete static_cast<Plugin*>(user); }

} // namespace

extern "C" MmsResult MMS_CALL MMSPluginGetApi(
    uint32_t major, uint32_t minor, uint32_t bytes, MmsPluginApiV1* out) {
    if (!out || bytes < sizeof(*out)) return MMS_E_ARGUMENT;
    if (major != MMS_ABI_MAJOR || minor != MMS_ABI_MINOR) return MMS_E_VERSION;
    *out = {{sizeof(*out), MMS_ABI_MAJOR, MMS_ABI_MINOR}, Create, Start, Event, Stop, Destroy};
    return MMS_OK;
}
