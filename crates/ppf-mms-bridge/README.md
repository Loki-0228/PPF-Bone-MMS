# ppf-mms-bridge

Minimal C ABI shell for the MMS <-> PPF bridge. The DLL is loaded by the MMS
C++ plugin (nativeDependencies) and exports an opaque handle plus create/step/
destroy; every exported function contains Rust panics at the DLL boundary.

## Status

The MMS plugin creates its mesh scene through `ppf_mms_create_v2_with_pairs`.
This entry drives the CPU solver in-process through `ppf_cts_solver::bridge::BridgeSession`.
The original `ppf_mms_create` entry still provides the reference integrator
used by the transport/lifecycle harness.

Each V2 world owns a Rayon pool. One worker creates the native session and
handles synchronous requests, including root motion and pose readback. Destroy
closes that request channel, drops the session and joins all pool threads.
An enabled CPU watchdog exits with its device. The host can then unload the
DLL and load it again in the same process.

## ABI

See include/ppf_mms_bridge.h. Coordinates are floats; quaternions are wxyz.
The reference integrator accepts a per-body flag mask:

- PPF_MMS_INPUT_POSITION: override position and zero the linear velocity.
- PPF_MMS_INPUT_VELOCITY: override the linear velocity.
- PPF_MMS_INPUT_FORCE: add the given acceleration (m/s^2) on top of gravity.

The reference integrator returns position, an identity quaternion,
linear/angular velocity and a ground-contact flag. The native mesh path returns
the world-space centroid and a fitted rotation relative to the initial
world-space vertices. The MMS adapter composes that rotation with the created
pose and derives linear velocity at the authored body origin. Errors are
returned as status codes; ppf_mms_last_error / ppf_mms_error_copy read the
thread-local message.

The Windows MSVC build releases outstanding diagnostic strings during DLL
unload, including errors held by host threads that survive the module.
The x64 DLL owns a growable Windows heap. After the CRT runs the libraries'
termination handlers, the bridge releases the heap and the remaining Rayon
cache allocations. Rust programs embedding the rlib can select the
`host-allocator` Cargo feature to use their application's allocator and DLL
entry point.

## Build

    cargo build -p ppf-mms-bridge --release
    cl /nologo /EHsc /std:c++17 /Iinclude tests\harness.cpp /Fe:harness.exe
    .\harness.exe target\release\ppf_mms_bridge.dll

The harness resolves the exports by GetProcAddress, so it needs no import
library.

The MMS CMake build registers `mms_ppf_unload_normal` and
`mms_ppf_unload_watch`. Run both from the repository root with
`ctest --test-dir build -C Release -R mms_ppf_unload --output-on-failure`.
For a longer run, use
`build/Release/mms_ppf_unload.exe build/Release/PPFBone/ppf_mms_bridge.dll normal 250`.
