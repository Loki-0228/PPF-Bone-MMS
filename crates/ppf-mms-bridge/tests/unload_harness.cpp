// Exercise a real CPU world in a host which can unload and reload its bridge.
#include <windows.h>
#include <tlhelp32.h>
#include <winternl.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cwchar>
#include <filesystem>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ppf_mms_bridge.h"

namespace {

void Require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

struct Close {
    void operator()(HANDLE handle) const { CloseHandle(handle); }
};
using Handle = std::unique_ptr<void, Close>;

std::vector<HANDLE> ProcessHeaps() {
    std::vector<HANDLE> heaps(GetProcessHeaps(0, nullptr));
    for (;;) {
        const DWORD count = GetProcessHeaps(static_cast<DWORD>(heaps.size()), heaps.data());
        Require(count != 0, "cannot enumerate test process heaps");
        if (count <= heaps.size()) {
            heaps.resize(count);
            return heaps;
        }
        heaps.resize(count);
    }
}

HANDLE DiagnosticHeap(const char* error) {
    const auto address = reinterpret_cast<uintptr_t>(error);
    for (HANDLE heap : ProcessHeaps()) {
        if (!HeapLock(heap)) continue;
        PROCESS_HEAP_ENTRY entry{};
        bool found = false;
        while (HeapWalk(heap, &entry)) {
            const auto start = reinterpret_cast<uintptr_t>(entry.lpData);
            if ((entry.wFlags & PROCESS_HEAP_ENTRY_BUSY) && address >= start && address - start < entry.cbData) {
                found = true;
                break;
            }
        }
        HeapUnlock(heap);
        if (found) return heap;
    }
    return nullptr;
}

struct Thread {
    Handle handle;
    DWORD id;
    std::wstring name;
};

std::vector<Thread> BridgeThreads(HMODULE bridge) {
    // Windows may create loader-pool threads even for an empty DLL. Attribute
    // only threads whose Win32 start routine belongs to this DLL image.
    static const auto query = reinterpret_cast<decltype(&NtQueryInformationThread)>(
        GetProcAddress(GetModuleHandleW(L"ntdll.dll"), "NtQueryInformationThread"));
    Require(query != nullptr, "cannot inspect thread start addresses");
    constexpr auto win32StartAddress = static_cast<THREADINFOCLASS>(9);
    Handle snapshot(CreateToolhelp32Snapshot(TH32CS_SNAPTHREAD, 0));
    Require(snapshot.get() != INVALID_HANDLE_VALUE, "thread snapshot failed");
    THREADENTRY32 entry{};
    entry.dwSize = sizeof(entry);
    Require(Thread32First(snapshot.get(), &entry), "empty thread snapshot");
    std::vector<Thread> result;
    do {
        if (entry.th32OwnerProcessID != GetCurrentProcessId()) continue;
        Handle thread(OpenThread(THREAD_QUERY_INFORMATION | SYNCHRONIZE, FALSE, entry.th32ThreadID));
        if (!thread && GetLastError() == ERROR_INVALID_PARAMETER) continue; // already exited
        Require(thread != nullptr, "cannot open own thread");
        void* start = nullptr;
        const auto status = query(thread.get(), win32StartAddress, &start, sizeof(start), nullptr);
        if (WaitForSingleObject(thread.get(), 0) == WAIT_OBJECT_0) continue;
        Require(status >= 0 && start, "could not query a live thread's start address");
        MEMORY_BASIC_INFORMATION memory{};
        Require(VirtualQuery(start, &memory, sizeof(memory)) != 0, "unrecognized thread start address");
        if (memory.AllocationBase != bridge) continue;
        wchar_t* description = nullptr;
        Require(SUCCEEDED(GetThreadDescription(thread.get(), &description)), "thread description unavailable");
        std::wstring name = description ? description : L"";
        LocalFree(description);
        result.push_back({std::move(thread), entry.th32ThreadID, std::move(name)});
    } while (Thread32Next(snapshot.get(), &entry));
    Require(GetLastError() == ERROR_NO_MORE_FILES, "thread enumeration failed");
    return result;
}

void Cycle(const std::wstring& path, bool watch, unsigned cycle) {
    Require(!GetModuleHandleW(path.c_str()), "bridge already mapped before load");
    const auto module = LoadLibraryExW(path.c_str(), nullptr,
                                       LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
    Require(module && GetModuleHandleW(path.c_str()) == module, "loading bridge DLL failed");
    const auto create = reinterpret_cast<decltype(&ppf_mms_create_v2)>(GetProcAddress(module, "ppf_mms_create_v2"));
    const auto step = reinterpret_cast<decltype(&ppf_mms_step)>(GetProcAddress(module, "ppf_mms_step"));
    const auto destroy = reinterpret_cast<decltype(&ppf_mms_destroy)>(GetProcAddress(module, "ppf_mms_destroy"));
    const auto error = reinterpret_cast<decltype(&ppf_mms_last_error)>(GetProcAddress(module, "ppf_mms_last_error"));
    Require(create && step && destroy && error, "missing bridge lifecycle export");

    const float points[] = {0, 1, 0, 1, 1, 0, 0, 2, 0, 0, 1, 1};
    const uint32_t faces[] = {0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3};
    PpfMmsBodyDescV2 body{};
    body.header_size = sizeof(body);
    body.version = 1;
    body.kind = PPF_MMS_BODY_KIND_DYNAMIC;
    body.vertex_count = body.triangle_count = 4;
    body.vertices = points;
    body.triangles = faces;
    body.density = 1000.f;
    body.volume = 1.f / 6.f;
    PpfMmsSceneDescV2 scene{};
    scene.header_size = sizeof(scene);
    scene.version = 2;
    scene.body_count = 1;
    scene.bodies = &body;
    scene.gravity[1] = -9.81f;
    scene.world_scaling = 1.f;
    scene.frame_dt = 1.f / 60.f;
    scene.fps = 60.;
    PpfMmsBridge* raw = nullptr;
    Require(create(&scene, &raw) == PPF_MMS_STATUS_OK && raw, "create failed");
    std::unique_ptr<PpfMmsBridge, decltype(destroy)> world(raw, destroy);
    PpfMmsBridge* other = nullptr;
    Require(create(&scene, &other) == PPF_MMS_STATUS_STEP_ERROR && !other && error(),
            "a failed concurrent creation must leave the first world usable");
    HANDLE bridgeHeap = DiagnosticHeap(error());
    PpfMmsBodyInput input{};
    PpfMmsBodyOutput output{};
    PpfMmsStepInput in{1, &input, scene.frame_dt};
    PpfMmsStepOutput out{1, &output};
    // The host thread that stepped the world stays alive through FreeLibrary.
    // It also keeps a last-error message while the main thread destroys the world.
    std::promise<bool> stepped;
    std::jthread host;
    std::promise<void> unloaded;
    host = std::jthread([&, canExit = unloaded.get_future()] {
        const bool ok = step(world.get(), &in, &out) == PPF_MMS_STATUS_OK && out.frame == 1 &&
                        out.status == PPF_MMS_STATUS_OK && std::isfinite(output.position[1]) && !error();
        const bool rejected = step(nullptr, &in, &out) == PPF_MMS_STATUS_INVALID_ARGUMENT && error();
        stepped.set_value(ok && rejected);
        canExit.wait();
    });
    Require(stepped.get_future().get(), "real CPU step or caller-thread error reporting failed");

    const auto threads = BridgeThreads(module);
    bool worker0 = false, worker1 = false, watchdog = false;
    for (const auto& thread : threads) {
        worker0 |= thread.name == L"ppf-mms-0";
        worker1 |= thread.name == L"ppf-mms-1";
        watchdog |= thread.name == L"ppf-stuck-watch";
        std::printf("cycle=%u bridge thread=%lu name=%ls\n", cycle, thread.id, thread.name.c_str());
    }
    world.reset();
    for (const auto& thread : threads) {
        if (WaitForSingleObject(thread.handle.get(), 0) != WAIT_OBJECT_0) {
            std::fprintf(stderr, "bridge thread %lu (%ls) survives destroy\n", thread.id, thread.name.c_str());
            throw std::runtime_error("destroy returned with a live bridge thread");
        }
    }
    Require(BridgeThreads(module).empty(), "a bridge thread remained at unload");
    Require(worker0 && worker1, "the two configured bridge workers were not exercised");
    Require(watchdog == watch, "unexpected bridge watchdog state");
    Require(bridgeHeap && bridgeHeap != GetProcessHeap(), "diagnostic did not reside in a DLL-owned heap");
    Require(FreeLibrary(module), "FreeLibrary failed");
    Require(!GetModuleHandleW(path.c_str()), "bridge module remained mapped after FreeLibrary");
    const auto heaps = ProcessHeaps();
    Require(std::find(heaps.begin(), heaps.end(), bridgeHeap) == heaps.end(), "DLL heap survived unload");
    unloaded.set_value();
    host.join();
    std::printf("cycle=%u watch=%d joined=%zu unmapped=1 heap_released=1\n", cycle, watch, threads.size());
}

} // namespace

int wmain(int argc, wchar_t** argv) {
    if ((argc != 3 && argc != 4) || (wcscmp(argv[2], L"normal") && wcscmp(argv[2], L"watch"))) {
        std::fputs("usage: mms_ppf_unload <bridge.dll> normal|watch [cycles]\n", stderr);
        return 2;
    }
    unsigned long cycles = 3;
    if (argc == 4) {
        wchar_t* end = nullptr;
        cycles = std::wcstoul(argv[3], &end, 10);
        if (*end || cycles == 0 || cycles > 10000) return 2;
    }
    try {
        const bool watch = wcscmp(argv[2], L"watch") == 0;
        const auto path = std::filesystem::absolute(argv[1]).lexically_normal().wstring();
        SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
        Require(SetEnvironmentVariableW(L"RAYON_NUM_THREADS", L"2"), "cannot configure test worker count");
        Require(SetEnvironmentVariableW(L"PPF_CPU_STUCK_WATCH", watch ? L"1" : L"0"), "cannot configure test watchdog");
        for (unsigned cycle = 1; cycle <= cycles; ++cycle) Cycle(path, watch, cycle);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAIL: %s\n", error.what());
        return 1;
    }
    std::puts("PASS in-process CPU bridge unload and reload");
    return 0;
}
