# ppf-mms-bridge

Minimal C ABI shell for the MMS <-> PPF bridge. The DLL is loaded by the MMS
C++ plugin (nativeDependencies) and exports an opaque handle plus create/step/
destroy; every exported function contains Rust panics at the DLL boundary.

## Status

This is the transport/lifecycle milestone. The step body currently uses a
deterministic rigid-body reference integrator (gravity + ground plane, optional
per-body position/velocity/force overrides) so the ABI, error paths and harness
can be validated independently of the solver binary. The next milestone wires
the real solver core into the same ABI; ppf-cts-solver is currently a binary
crate with private driver modules and needs a small library facade first.

## ABI

See include/ppf_mms_bridge.h. Coordinates are floats; quaternions are wxyz.
Step inputs use a per-body flag mask:

- PPF_MMS_INPUT_POSITION: override position and zero the linear velocity.
- PPF_MMS_INPUT_VELOCITY: override the linear velocity.
- PPF_MMS_INPUT_FORCE: add the given acceleration (m/s^2) on top of gravity.

Outputs carry position, identity quaternion (the reference integrator does not
rotate bodies), linear/angular velocity and a ground-contact flag. Errors are
returned as status codes; ppf_mms_last_error / ppf_mms_error_copy read the
thread-local message.

## Build

    cargo build -p ppf-mms-bridge --release
    cl /nologo /EHsc /std:c++17 /Iinclude tests\harness.cpp /Fe:harness.exe
    .\harness.exe target\release\ppf_mms_bridge.dll

The harness resolves the exports by GetProcAddress, so it needs no import
library.
