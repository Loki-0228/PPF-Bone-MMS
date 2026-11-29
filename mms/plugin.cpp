#include "bridge_adapter.hpp"
#include "collision_proxy.hpp"
#include "rigid_world.hpp"

#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <new>

namespace {

using EngineSettings = ppf::mms::EngineSettings;

// Settings schema returned through MmsPhysicsSolverWithSettingsV1. The non-ASCII
// labels use \u escapes so this stays a valid UTF-8 JSON document regardless of
// the code page the C++ compiler used for the source file.
constexpr char settingsSchemaJson[] = R"json({"schemaVersion":1,"items":[{"id":"computeDevice","kind":"enum","label":{"zh":"\u8ba1\u7b97\u8bbe\u5907","en":"Compute device","ja":"\u8a08\u7b97\u30c7\u30d0\u30a4\u30b9"},"default":"cpu","options":[{"value":"cpu","label":{"zh":"CPU","en":"CPU","ja":"CPU"}},{"value":"cuda","label":{"zh":"CUDA","en":"CUDA","ja":"CUDA"},"available":false,"note":{"zh":"\u672c\u6784\u5efa\u672a\u5305\u542b CUDA \u6c42\u89e3\u540e\u7aef","en":"This build has no CUDA backend","ja":"\u3053\u306e\u30d3\u30eb\u30c9\u306b\u306f CUDA \u30d0\u30c3\u30af\u30a8\u30f3\u30c9\u304c\u3042\u308a\u307e\u305b\u3093"}}]},{"id":"maxSubsteps","kind":"int","label":{"zh":"\u6700\u5927\u5185\u90e8\u5b50\u6b65","en":"Max internal substeps","ja":"\u5185\u90e8\u30b5\u30d6\u30b9\u30c6\u30c3\u30d7\u4e0a\u9650"},"default":8,"min":1,"max":8},{"id":"solver","kind":"enum","label":{"zh":"\u6c42\u89e3\u5668","en":"Solver","ja":"\u30bd\u30eb\u30d0\u30fc"},"default":"local","options":[{"value":"local","label":{"zh":"\u5185\u7f6e Bullet","en":"Built-in Bullet","ja":"\u7d44\u307f\u8fbc\u307f Bullet"}},{"value":"upstream","label":{"zh":"\u4e0a\u6e38 PPF","en":"Upstream PPF","ja":"\u4e0a\u6d41 PPF"},"note":{"zh":"\u5b8c\u6574 PPF \u6c42\u89e3\u5668\uff1bCPU \u540e\u7aef\u5355\u6b65\u9700\u8981\u6570\u79d2","en":"The complete PPF solver; the CPU backend needs seconds per step","ja":"\u5b8c\u5168\u306a PPF \u30bd\u30eb\u30d0\u30fc\u3002CPU \u30d0\u30c3\u30af\u30a8\u30f3\u30c9\u306f 1 \u30b9\u30c6\u30c3\u30d7\u306b\u6570\u79d2\u304b\u304b\u308a\u307e\u3059"}}]}]})json";

constexpr char settingsSchemaJsonWithCuda[] = R"json({"schemaVersion":1,"items":[{"id":"computeDevice","kind":"enum","label":{"zh":"\u8ba1\u7b97\u8bbe\u5907","en":"Compute device","ja":"\u8a08\u7b97\u30c7\u30d0\u30a4\u30b9"},"default":"cpu","options":[{"value":"cpu","label":{"zh":"CPU","en":"CPU","ja":"CPU"}},{"value":"cuda","label":{"zh":"CUDA","en":"CUDA","ja":"CUDA"},"available":true,"note":{"zh":"\u4f7f\u7528 NVIDIA CUDA \u52a0\u901f\u4e0a\u6e38 PPF \u6c42\u89e3\u5668","en":"Accelerate Upstream PPF solver with NVIDIA CUDA","ja":"NVIDIA CUDA \u3067\u4e0a\u6d41 PPF \u30bd\u30eb\u30d0\u30fc\u3092\u9ad8\u901f\u5316"}}]},{"id":"maxSubsteps","kind":"int","label":{"zh":"\u6700\u5927\u5185\u90e8\u5b50\u6b65","en":"Max internal substeps","ja":"\u5185\u90e8\u30b5\u30d6\u30b9\u30c6\u30c3\u30d7\u4e0a\u9650"},"default":8,"min":1,"max":8},{"id":"solver","kind":"enum","label":{"zh":"\u6c42\u89e3\u5668","en":"Solver","ja":"\u30bd\u30eb\u30d0\u30fc"},"default":"local","options":[{"value":"local","label":{"zh":"\u5185\u7f6e Bullet","en":"Built-in Bullet","ja":"\u7d44\u307f\u8fbc\u307f Bullet"}},{"value":"upstream","label":{"zh":"\u4e0a\u6e38 PPF","en":"Upstream PPF","ja":"\u4e0a\u6d41 PPF"},"note":{"zh":"\u5b8c\u6574 PPF \u6c42\u89e3\u5668\uff1b\u53ef\u9009 CPU \u6216 CUDA \u540e\u7aef","en":"The complete PPF solver; supports CPU or CUDA backend","ja":"\u5b8c\u5168\u306a PPF \u30bd\u30eb\u30d0\u30fc\u3002CPU \u307e\u305f\u306f CUDA \u30d0\u30c3\u30af\u30a8\u30f3\u30c9\u3092\u9078\u629e\u53ef\u80fd"}}]}]})json";

constexpr std::size_t maxSettingsJsonBytes = 4096;

// Bounded parser for the flat settings object the host sends back. It accepts
// string and integer values, skips unknown keys with a JSON value parser, and
// never allocates or throws. Malformed JSON, a wrong value type or an
// out-of-range substep limit is MMS_E_ARGUMENT; requesting CUDA is structurally
// valid but unsupported by this build.
class SettingsParser {
public:
    SettingsParser(const char* data, std::size_t size) noexcept : cursor_(data), end_(data + size) {}

    MmsResult Parse(EngineSettings& settings) noexcept {
        bool hasDevice = false;
        bool cuda = false;
        bool hasMaxSubsteps = false;
        unsigned maxSubsteps = 0;
        bool hasSolver = false;
        bool upstreamSolver = false;
        SkipSpace();
        if (!Consume('{')) return MMS_E_ARGUMENT;
        SkipSpace();
        if (!Consume('}')) {
            for (;;) {
                char key[32];
                if (!ParseString(key, sizeof(key))) return MMS_E_ARGUMENT;
                SkipSpace();
                if (!Consume(':')) return MMS_E_ARGUMENT;
                SkipSpace();
                if (std::strcmp(key, "computeDevice") == 0) {
                    char value[8];
                    if (!ParseString(value, sizeof(value))) return MMS_E_ARGUMENT;
                    if (std::strcmp(value, "cpu") == 0) {
                        hasDevice = true;
                    } else if (std::strcmp(value, "cuda") == 0) {
                        hasDevice = true;
                        cuda = true;
                    } else {
                        return MMS_E_ARGUMENT;
                    }
                } else if (std::strcmp(key, "maxSubsteps") == 0) {
                    long number = 0;
                    if (!ParseInteger(number) || number < 1 || number > 8) return MMS_E_ARGUMENT;
                    hasMaxSubsteps = true;
                    maxSubsteps = static_cast<unsigned>(number);
                } else if (std::strcmp(key, "solver") == 0) {
                    char value[16];
                    if (!ParseString(value, sizeof(value))) return MMS_E_ARGUMENT;
                    if (std::strcmp(value, "local") == 0 || std::strcmp(value, "upstream") == 0) {
                        hasSolver = true;
                        upstreamSolver = std::strcmp(value, "upstream") == 0;
                    } else {
                        return MMS_E_ARGUMENT;
                    }
                } else if (!SkipValue(1)) {
                    return MMS_E_ARGUMENT;
                }
                SkipSpace();
                if (Consume(',')) {
                    SkipSpace();
                    continue;
                }
                if (Consume('}')) break;
                return MMS_E_ARGUMENT;
            }
        }
        SkipSpace();
        if (cursor_ != end_) return MMS_E_ARGUMENT;
        // Leave every previous value in effect when the requested device is not
        // built into this solver.
        if (cuda && !ppf::mms::CudaBridgeAvailable()) return MMS_E_UNSUPPORTED;
        if (hasDevice) {
            settings.computeDevice = cuda ? EngineSettings::ComputeDevice::cuda
                                          : EngineSettings::ComputeDevice::cpu;
        }
        if (hasMaxSubsteps) settings.maxSubsteps = maxSubsteps;
        if (hasSolver) {
            settings.solver = upstreamSolver ? EngineSettings::SolverBackend::upstream
                                             : EngineSettings::SolverBackend::local;
        }
        return MMS_OK;
    }

private:
    void SkipSpace() noexcept {
        while (cursor_ != end_ &&
               (*cursor_ == ' ' || *cursor_ == '\t' || *cursor_ == '\r' || *cursor_ == '\n')) {
            ++cursor_;
        }
    }

    bool Consume(char expected) noexcept {
        if (cursor_ == end_ || *cursor_ != expected) return false;
        ++cursor_;
        return true;
    }

    static int HexValue(char c) noexcept {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    }

    bool ParseString(char* out, std::size_t capacity) noexcept {
        if (!Consume('"')) return false;
        std::size_t length = 0;
        while (cursor_ != end_) {
            const char c = *cursor_++;
            if (c == '"') {
                if (length >= capacity) return false;
                out[length] = '\0';
                return true;
            }
            char decoded = c;
            if (c == '\\') {
                if (cursor_ == end_) return false;
                const char escape = *cursor_++;
                switch (escape) {
                case '"': decoded = '"'; break;
                case '\\': decoded = '\\'; break;
                case '/': decoded = '/'; break;
                case 'b': decoded = '\b'; break;
                case 'f': decoded = '\f'; break;
                case 'n': decoded = '\n'; break;
                case 'r': decoded = '\r'; break;
                case 't': decoded = '\t'; break;
                case 'u': {
                    if (end_ - cursor_ < 4) return false;
                    unsigned codePoint = 0;
                    for (int i = 0; i < 4; ++i) {
                        const int digit = HexValue(*cursor_++);
                        if (digit < 0) return false;
                        codePoint = (codePoint << 4) | static_cast<unsigned>(digit);
                    }
                    // Only the ASCII control names and values are compared by the
                    // caller; reject other escapes instead of decoding them.
                    if (codePoint >= 0x80) return false;
                    decoded = static_cast<char>(codePoint);
                    break;
                }
                default:
                    return false;
                }
            }
            if (length + 1 >= capacity) return false;
            out[length++] = decoded;
        }
        return false;
    }

    bool ParseInteger(long& value) noexcept {
        bool negative = false;
        if (Consume('-')) negative = true;
        if (cursor_ == end_ || *cursor_ < '0' || *cursor_ > '9') return false;
        long parsed = 0;
        while (cursor_ != end_ && *cursor_ >= '0' && *cursor_ <= '9') {
            parsed = parsed * 10 + (*cursor_ - '0');
            if (parsed > 1000000) return false;
            ++cursor_;
        }
        if (cursor_ != end_ && (*cursor_ == '.' || *cursor_ == 'e' || *cursor_ == 'E')) return false;
        value = negative ? -parsed : parsed;
        return true;
    }

    bool SkipString() noexcept {
        if (!Consume('"')) return false;
        while (cursor_ != end_) {
            const char c = *cursor_++;
            if (c == '"') return true;
            if (c != '\\') continue;
            if (cursor_ == end_) return false;
            const char escape = *cursor_++;
            if (escape == 'u') {
                if (end_ - cursor_ < 4) return false;
                for (int i = 0; i < 4; ++i) {
                    if (HexValue(*cursor_++) < 0) return false;
                }
            } else if (!(escape == '"' || escape == '\\' || escape == '/' || escape == 'b' || escape == 'f' ||
                         escape == 'n' || escape == 'r' || escape == 't')) {
                return false;
            }
        }
        return false;
    }

    bool SkipNumber() noexcept {
        if (Consume('-') && cursor_ == end_) return false;
        if (cursor_ == end_ || *cursor_ < '0' || *cursor_ > '9') return false;
        while (cursor_ != end_ && *cursor_ >= '0' && *cursor_ <= '9') ++cursor_;
        if (cursor_ != end_ && *cursor_ == '.') {
            ++cursor_;
            if (cursor_ == end_ || *cursor_ < '0' || *cursor_ > '9') return false;
            while (cursor_ != end_ && *cursor_ >= '0' && *cursor_ <= '9') ++cursor_;
        }
        if (cursor_ != end_ && (*cursor_ == 'e' || *cursor_ == 'E')) {
            ++cursor_;
            if (cursor_ != end_ && (*cursor_ == '+' || *cursor_ == '-')) ++cursor_;
            if (cursor_ == end_ || *cursor_ < '0' || *cursor_ > '9') return false;
            while (cursor_ != end_ && *cursor_ >= '0' && *cursor_ <= '9') ++cursor_;
        }
        return true;
    }

    bool SkipLiteral(const char* literal) noexcept {
        const std::size_t length = std::strlen(literal);
        if (static_cast<std::size_t>(end_ - cursor_) < length) return false;
        if (std::memcmp(cursor_, literal, length) != 0) return false;
        cursor_ += length;
        return true;
    }

    bool SkipValue(int depth) noexcept {
        if (depth > 8) return false;
        SkipSpace();
        if (cursor_ == end_) return false;
        switch (*cursor_) {
        case '{': {
            ++cursor_;
            SkipSpace();
            if (Consume('}')) return true;
            for (;;) {
                if (!SkipString()) return false;
                SkipSpace();
                if (!Consume(':')) return false;
                if (!SkipValue(depth + 1)) return false;
                SkipSpace();
                if (Consume(',')) {
                    SkipSpace();
                    continue;
                }
                return Consume('}');
            }
        }
        case '[': {
            ++cursor_;
            SkipSpace();
            if (Consume(']')) return true;
            for (;;) {
                if (!SkipValue(depth + 1)) return false;
                SkipSpace();
                if (Consume(',')) {
                    SkipSpace();
                    continue;
                }
                return Consume(']');
            }
        }
        case '"': return SkipString();
        case 't': return SkipLiteral("true");
        case 'f': return SkipLiteral("false");
        case 'n': return SkipLiteral("null");
        default: return SkipNumber();
        }
    }

    const char* cursor_;
    const char* end_;
};

struct Plugin {
    MmsPhysicsBackendApiV1 physics{};
    MmsHandle solver = 0;
    bool stepTiming = false;
    bool engineSettings = false;
    bool meshHulls = false;
    EngineSettings settings;
};

const char* MMS_CALL SettingsSchema(void*) noexcept {
    return ppf::mms::CudaBridgeAvailable() ? settingsSchemaJsonWithCuda : settingsSchemaJson;
}

MmsResult MMS_CALL ApplySettings(void* user, const char* json) noexcept {
    auto* settings = static_cast<EngineSettings*>(user);
    if (!settings) return MMS_E_ARGUMENT;
    if (!json) {
        *settings = EngineSettings{};
        return MMS_OK;
    }
    std::size_t size = 0;
    while (size <= maxSettingsJsonBytes && json[size]) ++size;
    if (size > maxSettingsJsonBytes) return MMS_E_ARGUMENT;
    if (size == 0) {
        *settings = EngineSettings{};
        return MMS_OK;
    }
    SettingsParser parser(json, size);
    return parser.Parse(*settings);
}

MmsResult MMS_CALL Create(const MmsHostV1* host, const MmsCreateInfoV1*, void** out) noexcept {
    if (!out) return MMS_E_ARGUMENT;
    *out = nullptr;
    if (!host || host->h.size < sizeof(*host) || !host->queryService) return MMS_E_ARGUMENT;
    if (host->h.major != MMS_ABI_MAJOR) return MMS_E_VERSION;

    constexpr char id[] = MMS_PHYSICS_BACKEND_SERVICE;
    MmsPhysicsBackendApiV1 physics{};
    const auto result = host->queryService(host->context, {id, sizeof(id) - 1}, 1, 0, sizeof(physics), &physics);
    if (result != MMS_OK) return result;
    if (physics.h.size < sizeof(physics) || physics.h.major != 1 || physics.h.minor != 0) return MMS_E_VERSION;
    if (!physics.registerSolver || !physics.selectSolver || !physics.unregisterSolver) return MMS_E_ARGUMENT;

    *out = new (std::nothrow) Plugin{physics, 0, true, true, true, EngineSettings{}};
    return *out ? MMS_OK : MMS_E_MEMORY;
}

MmsResult MMS_CALL Start(void* user) noexcept {
    auto& plugin = *static_cast<Plugin*>(user);
    auto& api = plugin.physics;
    if (plugin.solver) return api.selectSolver(api.context, plugin.solver);
    const uint64_t capabilities = ppf::mms::capabilities |
        MMS_PHYSICS_CAP_STEP_TIMING |
        MMS_PHYSICS_CAP_ENGINE_SETTINGS |
        MMS_PHYSICS_CAP_MESH_HULLS;
    void* const settings = &plugin.settings;
    MmsPhysicsSolverV1 table{};
    table.h = {sizeof(table), 1, 0};
    table.capabilities = capabilities;
    table.user = settings;
    table.create = ppf::mms::CreateWorld;
    table.step = ppf::mms::StepWorld;
    table.destroy = ppf::mms::DestroyWorld;
    table.stepSoftWorld = nullptr;
    table.settingsSchema = SettingsSchema;
    table.applySettings = ApplySettings;
    auto result = api.registerSolver(api.context, &table, &plugin.solver);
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

void MMS_CALL Destroy(void* user) noexcept {
    delete static_cast<Plugin*>(user);
    ppf::mms::UnloadBridgeApis();
}

} // namespace

// THE CRT ASSERTION BOX FREEZES THE HOST.
//
// The solver keeps its asserts live in release builds on purpose (float_math.hpp
// says the assert traps a caller that assumed a bound it does not have), so a
// violated bound ends in the CRT assert path. With the default error mode that
// path opens a modal dialog -- "Microsoft Visual C++ Runtime Library", buttons
// Abort/Retry/Ignore -- and the process sits there with zero CPU forever. Inside
// MMD that is indistinguishable from a hung editor: the window stops answering
// and there is nothing in any log to say why.
//
// Routing the report to stderr turns the same failure into an abort that names
// its file and expression, which is both visible and non-blocking. It does not
// make the solver's bound violation go away; it makes the failure honest.
void RouteCrtAssertsToStderr() noexcept {
    _set_error_mode(_OUT_TO_STDERR);
}

extern "C" MmsResult MMS_CALL MMSPluginGetApi(
    uint32_t major, uint32_t minor, uint32_t bytes, MmsPluginApiV1* out) {
    RouteCrtAssertsToStderr();
    if (!out || bytes < sizeof(*out)) return MMS_E_ARGUMENT;
    if (major != MMS_ABI_MAJOR || minor != MMS_ABI_MINOR) return MMS_E_VERSION;
    *out = {{sizeof(*out), MMS_ABI_MAJOR, MMS_ABI_MINOR}, Create, Start, Event, Stop, Destroy};
    return MMS_OK;
}

// Diagnostic-only export for mms_ppf_smoke: the last host hull's vertex count
// after the dense-cloud reduction. It is not part of the physics backend ABI.
extern "C" uint32_t MmsPPFBoneTestLastHullVertexCount() noexcept {
    return ppf::mms::LastHullVertexCount();
}
