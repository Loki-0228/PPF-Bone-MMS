//! Minimal C ABI for the MMS <-> PPF bridge.
//!
//! This crate is the transport/lifecycle milestone: it owns an opaque bridge
//! handle, a bounded per-body command/result ABI and panic containment at the
//! DLL boundary. The step body currently runs a deterministic reference
//! integrator so the ABI and the harness can be validated without dragging the
//! solver binary's driver into the DLL. Wiring the real solver core is the next
//! milestone: ppf-cts-solver is a binary crate whose driver modules are private,
//! so it needs a small library facade before the bridge can call it in-process.

pub mod joint_abi;

use std::cell::RefCell;
use std::ffi::{c_char, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;

/// The solver keeps its asserts live in release builds, and on Windows the CRT
/// answers a failed assert with a modal dialog -- buttons Abort/Retry/Ignore --
/// that nobody is there to click. Inside MMD that reads as a hung editor: the
/// window stops answering, the process burns no CPU, and no log says why.
///
/// The dialog comes from THIS module's CRT, not the caller's: the plugin links
/// the static runtime while this library uses the dynamic one, so a caller that
/// routes its own asserts to stderr has no effect here. Setting the mode here is
/// what actually reaches the assert.
///
/// An abort that prints its file and expression is strictly better than a box
/// nobody can see: same failure, visible and non-blocking.
fn route_crt_asserts_to_stderr() {
    #[cfg(windows)]
    {
        use std::sync::Once;
        static ONCE: Once = Once::new();
        ONCE.call_once(|| unsafe {
            // _OUT_TO_STDERR = 2
            set_error_mode(2);
        });
    }
}

#[cfg(windows)]
unsafe fn set_error_mode(mode: std::ffi::c_int) -> std::ffi::c_int {
    unsafe extern "C" {
        fn _set_error_mode(mode: std::ffi::c_int) -> std::ffi::c_int;
    }
    unsafe { _set_error_mode(mode) }
}

pub const PPF_MMS_STATUS_OK: i32 = 0;
pub const PPF_MMS_STATUS_INVALID_ARGUMENT: i32 = 1;
pub const PPF_MMS_STATUS_PANIC: i32 = 2;
pub const PPF_MMS_STATUS_STEP_ERROR: i32 = 3;

pub const PPF_MMS_INPUT_POSITION: u32 = 1 << 0;
pub const PPF_MMS_INPUT_VELOCITY: u32 = 1 << 1;
pub const PPF_MMS_INPUT_FORCE: u32 = 1 << 2;

const GRAVITY: f32 = -9.8;
const GROUND_Y: f32 = 0.0;

thread_local! {
    static LAST_ERROR: RefCell<Option<CString>> = const { RefCell::new(None) };
}

fn set_error(message: impl Into<String>) {
    let sanitized = message.into().replace('\0', " ");
    LAST_ERROR.with(|slot| {
        *slot.borrow_mut() = CString::new(sanitized).ok();
    });
}

fn clear_error() {
    LAST_ERROR.with(|slot| {
        *slot.borrow_mut() = None;
    });
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PpfMmsBodyDesc {
    pub position: [f32; 3],
    pub linear_velocity: [f32; 3],
    pub angular_velocity: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PpfMmsBodyInput {
    pub index: u32,
    pub flags: u32,
    pub position: [f32; 3],
    pub linear_velocity: [f32; 3],
    pub force: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PpfMmsStepInput {
    pub body_count: u32,
    pub inputs: *const PpfMmsBodyInput,
    pub dt: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PpfMmsBodyOutput {
    pub position: [f32; 3],
    pub quaternion: [f32; 4],
    pub linear_velocity: [f32; 3],
    pub angular_velocity: [f32; 3],
    pub contacts: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PpfMmsStepOutput {
    pub body_count: u32,
    pub outputs: *mut PpfMmsBodyOutput,
    pub frame: u32,
    pub status: i32,
}


pub const PPF_MMS_BODY_KIND_DYNAMIC: u32 = 0;
pub const PPF_MMS_BODY_KIND_STATIC: u32 = 1;
pub const PPF_MMS_BODY_KIND_KINEMATIC: u32 = 2;

pub const PPF_MMS_SCENE_V2_VERSION: u32 = 2;

/// One rigid body supplied to the real-core path, in metres, body-local.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PpfMmsBodyDescV2 {
    pub header_size: u32,
    pub version: u32,
    pub body_id: u32,
    pub kind: u32,
    pub vertex_count: u32,
    pub triangle_count: u32,
    pub tetrahedron_count: u32,
    pub vertices: *const f32,
    pub triangles: *const u32,
    pub tetrahedra: *const u32,
    pub density: f32,
    pub volume: f32,
}

/// A complete scene for the real-core path.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct PpfMmsSceneDescV2 {
    pub header_size: u32,
    pub version: u32,
    pub body_count: u32,
    pub joint_count: u32,
    pub bodies: *const PpfMmsBodyDescV2,
    pub joints: *const joint_abi::PpfMmsJointSpring6DofV1,
    pub gravity: [f32; 3],
    pub world_scaling: f32,
    pub frame_dt: f32,
    pub fps: f64,
    pub flags: u32,
}

struct NativeBody {
    start: usize,
    count: usize,
    kind: u32,
}

struct NativeBridge {
    session: ppf_cts_solver::bridge::BridgeSession,
    bodies: Vec<NativeBody>,
    spec: ppf_cts_solver::bridge::BridgeScene,
}

struct Body {
    position: [f32; 3],
    linear_velocity: [f32; 3],
    angular_velocity: [f32; 3],
}

pub struct PpfMmsBridge {
    bodies: Vec<Body>,
    native: Option<NativeBridge>,
    frame: u32,
    joints: Vec<joint_abi::PpfMmsJointSpring6DofV1>,
}

fn finite3(value: &[f32; 3]) -> bool {
    value.iter().all(|v| v.is_finite())
}

unsafe fn create_impl(
    descs: *const PpfMmsBodyDesc,
    count: u32,
    out: *mut *mut PpfMmsBridge,
) -> i32 {
    if out.is_null() {
        set_error("ppf_mms_create: out handle is null");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    *out = ptr::null_mut();
    if count == 0 || descs.is_null() {
        set_error("ppf_mms_create: at least one body description is required");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    let mut bodies = Vec::with_capacity(count as usize);
    for index in 0..count {
        let desc = *descs.add(index as usize);
        if !finite3(&desc.position) || !finite3(&desc.linear_velocity) || !finite3(&desc.angular_velocity) {
            set_error(format!("ppf_mms_create: body {index} is not finite"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        bodies.push(Body {
            position: desc.position,
            linear_velocity: desc.linear_velocity,
            angular_velocity: desc.angular_velocity,
        });
    }
    *out = Box::into_raw(Box::new(PpfMmsBridge { bodies, native: None, frame: 0, joints: Vec::new() }));
    clear_error();
    PPF_MMS_STATUS_OK
}


fn step_native(
    native: &mut NativeBridge,
    input: &PpfMmsStepInput,
    output: &mut PpfMmsStepOutput,
    next_frame: u32,
) -> i32 {
    for index in 0..input.body_count as usize {
        let command = unsafe { *input.inputs.add(index) };
        let body = command.index as usize;
        if body >= native.bodies.len() {
            set_error(format!("ppf_mms_step: input {index} targets an unknown body"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if command.flags & PPF_MMS_INPUT_POSITION != 0 {
            if let Err(message) = native.session.update_root_pose(
                body as u32,
                command.position.map(f64::from),
                [1.0, 0.0, 0.0, 0.0],
            ) {
                set_error(format!("ppf_mms_step: {message}"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
        }
        if command.flags & PPF_MMS_INPUT_VELOCITY != 0 {
            if let Err(message) = native
                .session
                .override_body_velocity(body, command.linear_velocity, input.dt)
            {
                set_error(format!("ppf_mms_step: {message}"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
        }
        if command.flags & PPF_MMS_INPUT_FORCE != 0 {
            if let Err(message) = native.session.apply_body_force(body, command.force, input.dt) {
                set_error(format!("ppf_mms_step: {message}"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
        }
    }
    if let Err(message) = native.session.step(input.dt) {
        set_error(format!("ppf_mms_step: native solver refused the step: {message}"));
        return PPF_MMS_STATUS_STEP_ERROR;
    }
    let vertices = native.session.vertices();
    for (index, body) in native.bodies.iter().enumerate() {
        let mut position = [0.0f32; 3];
        for column in body.start..body.start + body.count {
            for axis in 0..3 {
                position[axis] += vertices[(axis, column)];
            }
        }
        for value in &mut position {
            *value /= body.count as f32;
        }
        let slot = unsafe { &mut *output.outputs.add(index) };
        slot.position = position;
        // The body's actual orientation. This used to be a constant identity,
        // so every dynamic body stayed axis-aligned however the solver turned it.
        slot.quaternion = native
            .session
            .body_rotation(index)
            .unwrap_or([1.0, 0.0, 0.0, 0.0]);
        slot.linear_velocity = [0.0; 3];
        slot.angular_velocity = [0.0; 3];
        slot.contacts = 0;
    }
    output.body_count = native.bodies.len() as u32;
    output.frame = next_frame;
    output.status = PPF_MMS_STATUS_OK;
    clear_error();
    PPF_MMS_STATUS_OK
}

unsafe fn step_impl(
    bridge: *mut PpfMmsBridge,
    input: *const PpfMmsStepInput,
    output: *mut PpfMmsStepOutput,
) -> i32 {
    if bridge.is_null() || input.is_null() || output.is_null() {
        set_error("ppf_mms_step: bridge, input or output is null");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    let bridge = &mut *bridge;
    let input = &*input;
    let output = &mut *output;
    let body_count = bridge
        .native
        .as_ref()
        .map_or(bridge.bodies.len(), |native| native.bodies.len());
    if input.body_count != body_count as u32 {
        set_error("ppf_mms_step: input body count does not match the bridge");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    if !input.dt.is_finite() || input.dt <= 0.0 {
        set_error("ppf_mms_step: dt must be finite and positive");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    if output.outputs.is_null() || output.body_count < body_count as u32 {
        set_error("ppf_mms_step: output buffer is null or too small");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    if body_count > 0 && input.inputs.is_null() {
        set_error("ppf_mms_step: inputs pointer is null");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    for index in 0..input.body_count as usize {
        let command = *input.inputs.add(index);
        if command.index as usize >= body_count {
            set_error(format!("ppf_mms_step: input {index} targets an unknown body"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if !finite3(&command.position) || !finite3(&command.linear_velocity) || !finite3(&command.force) {
            set_error(format!("ppf_mms_step: input {index} is not finite"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
    }
    if let Some(native) = bridge.native.as_mut() {
        let next_frame = bridge.frame.wrapping_add(1);
        let status = step_native(native, input, output, next_frame);
        if status == PPF_MMS_STATUS_OK {
            bridge.frame = next_frame;
        }
        return status;
    }
    for index in 0..input.body_count as usize {
        let command = *input.inputs.add(index);
        let body = &mut bridge.bodies[command.index as usize];
        let mut kinematic = false;
        if command.flags & PPF_MMS_INPUT_POSITION != 0 {
            body.position = command.position;
            body.linear_velocity = [0.0; 3];
            kinematic = true;
        }
        if command.flags & PPF_MMS_INPUT_VELOCITY != 0 {
            body.linear_velocity = command.linear_velocity;
        }
        if !kinematic {
            let acceleration = if command.flags & PPF_MMS_INPUT_FORCE != 0 {
                [command.force[0], GRAVITY + command.force[1], command.force[2]]
            } else {
                [0.0, GRAVITY, 0.0]
            };
            for axis in 0..3 {
                body.linear_velocity[axis] += acceleration[axis] * input.dt;
                body.position[axis] += body.linear_velocity[axis] * input.dt;
            }
            if body.position[1] < GROUND_Y {
                body.position[1] = GROUND_Y;
                if body.linear_velocity[1] < 0.0 {
                    body.linear_velocity[1] = 0.0;
                }
            }
        }
    }
    for (index, body) in bridge.bodies.iter().enumerate() {
        let slot = &mut *output.outputs.add(index);
        slot.position = body.position;
        slot.quaternion = [1.0, 0.0, 0.0, 0.0];
        slot.linear_velocity = body.linear_velocity;
        slot.angular_velocity = body.angular_velocity;
        slot.contacts = u32::from(body.position[1] <= GROUND_Y);
    }
    bridge.frame = bridge.frame.wrapping_add(1);
    output.body_count = body_count as u32;
    output.frame = bridge.frame;
    output.status = PPF_MMS_STATUS_OK;
    clear_error();
    PPF_MMS_STATUS_OK
}

unsafe fn create_v2_impl_with_pairs(
    scene: *const PpfMmsSceneDescV2,
    pairs: *const PpfMmsCollisionPairV1,
    pair_count: u32,
    out: *mut *mut PpfMmsBridge,
) -> i32 {
    if out.is_null() {
        set_error("ppf_mms_create_v2: out handle is null");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    *out = ptr::null_mut();
    if scene.is_null() {
        set_error("ppf_mms_create_v2: scene is null");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    let desc = *scene;
    if desc.header_size as usize != core::mem::size_of::<PpfMmsSceneDescV2>() {
        set_error("ppf_mms_create_v2: unexpected scene header size");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    if desc.version != PPF_MMS_SCENE_V2_VERSION {
        set_error("ppf_mms_create_v2: unexpected scene version");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    if desc.body_count == 0 || desc.body_count > 4096 || desc.bodies.is_null() {
        set_error("ppf_mms_create_v2: at least one body description is required");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }
    if !finite3(&desc.gravity)
        || !(desc.world_scaling.is_finite() && desc.world_scaling > 0.0)
        || !(desc.frame_dt.is_finite() && desc.frame_dt > 0.0)
        || !(desc.fps.is_finite() && desc.fps > 0.0)
    {
        set_error("ppf_mms_create_v2: invalid gravity, world_scaling, frame_dt or fps");
        return PPF_MMS_STATUS_INVALID_ARGUMENT;
    }

    let mut bodies = Vec::with_capacity(desc.body_count as usize);
    let mut native_bodies = Vec::with_capacity(desc.body_count as usize);
    let mut vertex_start = 0usize;
    for index in 0..desc.body_count as usize {
        let body = *desc.bodies.add(index);
        if body.header_size as usize != core::mem::size_of::<PpfMmsBodyDescV2>() {
            set_error(format!("ppf_mms_create_v2: body {index} header size mismatch"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if body.vertex_count < 4 || body.vertex_count > 1_000_000 || body.vertices.is_null() {
            set_error(format!("ppf_mms_create_v2: body {index} has an invalid vertex block"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if body.triangle_count > 4_000_000 || body.tetrahedron_count > 4_000_000 {
            set_error(format!("ppf_mms_create_v2: body {index} has too many elements"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if body.triangle_count > 0 && body.triangles.is_null() {
            set_error(format!("ppf_mms_create_v2: body {index} has a null triangle block"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if body.tetrahedron_count > 0 && body.tetrahedra.is_null() {
            set_error(format!("ppf_mms_create_v2: body {index} has a null tetrahedron block"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if !(body.density.is_finite() && body.density > 0.0)
            || !(body.volume.is_finite() && body.volume > 0.0)
        {
            set_error(format!("ppf_mms_create_v2: body {index} has invalid density or volume"));
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        let kind = match body.kind {
            PPF_MMS_BODY_KIND_DYNAMIC => ppf_cts_solver::bridge::BridgeBodyKind::Dynamic,
            PPF_MMS_BODY_KIND_STATIC => ppf_cts_solver::bridge::BridgeBodyKind::Static,
            PPF_MMS_BODY_KIND_KINEMATIC => ppf_cts_solver::bridge::BridgeBodyKind::Kinematic,
            _ => {
                set_error(format!("ppf_mms_create_v2: body {index} has an unknown kind"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
        };
        let count = body.vertex_count as usize;
        let mut vertices = Vec::with_capacity(count);
        for v in 0..count {
            let mut point = [0.0f32; 3];
            for axis in 0..3 {
                point[axis] = *body.vertices.add(3 * v + axis);
            }
            if !finite3(&point) {
                set_error(format!("ppf_mms_create_v2: body {index} vertex {v} is not finite"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            vertices.push(point);
        }
        let mut triangles = Vec::with_capacity(body.triangle_count as usize);
        for t in 0..body.triangle_count as usize {
            let tri = [
                *body.triangles.add(3 * t),
                *body.triangles.add(3 * t + 1),
                *body.triangles.add(3 * t + 2),
            ];
            if tri.iter().any(|&v| v as usize >= count) {
                set_error(format!("ppf_mms_create_v2: body {index} triangle {t} is out of range"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            triangles.push(tri);
        }
        let mut tetrahedra = Vec::with_capacity(body.tetrahedron_count as usize);
        for t in 0..body.tetrahedron_count as usize {
            let tet = [
                *body.tetrahedra.add(4 * t),
                *body.tetrahedra.add(4 * t + 1),
                *body.tetrahedra.add(4 * t + 2),
                *body.tetrahedra.add(4 * t + 3),
            ];
            if tet.iter().any(|&v| v as usize >= count) {
                set_error(format!("ppf_mms_create_v2: body {index} tetrahedron {t} is out of range"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            tetrahedra.push(tet);
        }
        native_bodies.push(NativeBody { start: vertex_start, count, kind: body.kind });
        vertex_start += count;
        bodies.push(ppf_cts_solver::bridge::BridgeBody {
            kind,
            vertices,
            triangles,
            tetrahedra,
            density: body.density,
            volume: body.volume,
        });
    }

    let mut joints = Vec::with_capacity(desc.joint_count as usize);
    if desc.joint_count > 0 {
        if desc.joints.is_null() || desc.joint_count > 65_536 {
            set_error("ppf_mms_create_v2: invalid joint block");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        joints.extend_from_slice(std::slice::from_raw_parts(desc.joints, desc.joint_count as usize));
    }

    let mut disabled_pairs = Vec::with_capacity(pair_count as usize);
    if pair_count > 0 {
        if pairs.is_null() || pair_count > 65_536 {
            set_error("ppf_mms_create_v2_with_pairs: invalid collision pair block");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        for i in 0..pair_count as usize {
            let pair = *pairs.add(i);
            if pair.reserved != 0 || pair.body_a >= desc.body_count || pair.body_b >= desc.body_count || pair.body_a == pair.body_b {
                set_error(format!("ppf_mms_create_v2_with_pairs: collision pair {i} is invalid"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            disabled_pairs.push((pair.body_a.min(pair.body_b), pair.body_a.max(pair.body_b)));
        }
        disabled_pairs.sort_unstable();disabled_pairs.dedup();
    }
    let spec = ppf_cts_solver::bridge::BridgeScene {
        bodies,
        joints,
        gravity: desc.gravity,
        world_scaling: desc.world_scaling,
        frame_dt: desc.frame_dt,
        fps: desc.fps,
        disabled_pairs,
    };
    let session = match ppf_cts_solver::bridge::BridgeSession::create(&spec) {
        Ok(session) => session,
        Err(message) => {
            set_error(format!("ppf_mms_create_v2: {message}"));
            return PPF_MMS_STATUS_STEP_ERROR;
        }
    };
    *out = Box::into_raw(Box::new(PpfMmsBridge {
        bodies: Vec::new(),
        native: Some(NativeBridge { session, bodies: native_bodies, spec }),
        frame: 0,
        joints: Vec::new(),
    }));
    clear_error();
    PPF_MMS_STATUS_OK
}

unsafe fn create_v2_impl(
    scene: *const PpfMmsSceneDescV2,
    out: *mut *mut PpfMmsBridge,
) -> i32 {
    create_v2_impl_with_pairs(scene, ptr::null(), 0, out)
}

#[no_mangle]
pub unsafe extern "C" fn ppf_mms_create_v2_with_pairs(
    scene: *const PpfMmsSceneDescV2,
    pairs: *const PpfMmsCollisionPairV1,
    count: u32,
    out: *mut *mut PpfMmsBridge,
) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| create_v2_impl_with_pairs(scene, pairs, count, out))) {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_create_v2_with_pairs: panic contained at the DLL boundary");
            if !out.is_null() { *out = ptr::null_mut(); }
            PPF_MMS_STATUS_PANIC
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ppf_mms_create(
    descs: *const PpfMmsBodyDesc,
    count: u32,
    out: *mut *mut PpfMmsBridge,
) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| create_impl(descs, count, out))) {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_create: panic contained at the DLL boundary");
            if !out.is_null() {
                *out = ptr::null_mut();
            }
            PPF_MMS_STATUS_PANIC
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ppf_mms_step(
    bridge: *mut PpfMmsBridge,
    input: *const PpfMmsStepInput,
    output: *mut PpfMmsStepOutput,
) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| step_impl(bridge, input, output))) {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_step: panic contained at the DLL boundary");
            PPF_MMS_STATUS_PANIC
        }
    }
}

/// Install the scene's MMS 6DOF spring joints. Must be called before the first
/// step; the bridge validates the shared C mirror through ppf-cts-joints and
/// keeps the records for the step-body wiring milestone. Returns 0 on success.
#[no_mangle]
pub unsafe extern "C" fn ppf_mms_create_v2(
    scene: *const PpfMmsSceneDescV2,
    out: *mut *mut PpfMmsBridge,
) -> i32 {
    route_crt_asserts_to_stderr();
    match catch_unwind(AssertUnwindSafe(|| create_v2_impl(scene, out))) {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_create_v2: panic contained at the DLL boundary");
            if !out.is_null() {
                *out = ptr::null_mut();
            }
            PPF_MMS_STATUS_PANIC
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct PpfMmsRootKeyV1 {
    pub time_s: f64,
    pub center_world_m: [f64; 3],
    pub rotation_world_wxyz: [f64; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct PpfMmsRootControlEventV1 {
    pub time_s: f64,
    pub mode: u32,
    pub pose_binding: u32,
    pub reserved: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct PpfMmsRootBodyV1 {
    pub header_size: u32,
    pub version: u32,
    pub body_id: u32,
    pub mode: u32,
    pub key_count: u32,
    pub keys: *const PpfMmsRootKeyV1,
    pub control_count: u32,
    pub controls: *const PpfMmsRootControlEventV1,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct PpfMmsRootMotionSetV1 {
    pub header_size: u32,
    pub version: u32,
    pub body_controls: u32,
    pub body_count: u32,
    pub bodies: *const PpfMmsRootBodyV1,
}

const _: () = assert!(core::mem::size_of::<PpfMmsRootKeyV1>() == 64);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootKeyV1, center_world_m) == 8);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootKeyV1, rotation_world_wxyz) == 32);
const _: () = assert!(core::mem::size_of::<PpfMmsRootControlEventV1>() == 24);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootControlEventV1, mode) == 8);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootControlEventV1, pose_binding) == 12);
const _: () = assert!(core::mem::size_of::<PpfMmsRootBodyV1>() == 48);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootBodyV1, body_id) == 8);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootBodyV1, key_count) == 16);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootBodyV1, keys) == 24);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootBodyV1, controls) == 40);
const _: () = assert!(core::mem::size_of::<PpfMmsRootMotionSetV1>() == 24);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootMotionSetV1, body_count) == 12);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootMotionSetV1, bodies) == 16);

/// Install in-memory prescribed roots before the first step. This is the
/// bridge body-control/root channel; the chosen mode is KINEMATIC. The
/// C++-side records are a separate owner; this function only copies and
/// validates them.
#[no_mangle]
pub unsafe extern "C" fn ppf_mms_set_root_motion_v1(
    bridge: *mut PpfMmsBridge,
    roots: *const PpfMmsRootMotionSetV1,
) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| {
        if bridge.is_null() || roots.is_null() {
            set_error("ppf_mms_set_root_motion_v1: null bridge or root set");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        let set = &*roots;
        if set.header_size as usize != core::mem::size_of::<PpfMmsRootMotionSetV1>()
            || set.version != 1 || set.body_controls > 1
        {
            set_error("ppf_mms_set_root_motion_v1: unsupported header/version/flags");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if set.body_count == 0 || set.body_count > 128 || set.bodies.is_null() {
            set_error("ppf_mms_set_root_motion_v1: body_count must be 1..=128");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        let bridge = &mut *bridge;
        let Some(native) = bridge.native.as_mut() else {
            set_error("ppf_mms_set_root_motion_v1: native bridge is not initialized");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        };
        let mut motions = Vec::with_capacity(set.body_count as usize);
        for i in 0..set.body_count as usize {
            let body = *set.bodies.add(i);
            if body.header_size as usize != core::mem::size_of::<PpfMmsRootBodyV1>()
                || body.version != 1
            {
                set_error(format!("ppf_mms_set_root_motion_v1: body {i} header/version mismatch"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            if body.body_id as usize >= native.bodies.len() {
                set_error(format!("ppf_mms_set_root_motion_v1: body {} is out of range", body.body_id));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            let mode = match body.mode {
                0 => ppf_cts_solver::joint_root_motion_wire::RootMotionMode::Static,
                1 => ppf_cts_solver::joint_root_motion_wire::RootMotionMode::Kinematic,
                _ => {
                    set_error("ppf_mms_set_root_motion_v1: bridge root mode must be 0 static or 1 kinematic");
                    return PPF_MMS_STATUS_INVALID_ARGUMENT;
                }
            };
            if body.key_count == 0 || body.key_count > 4096 || body.keys.is_null() {
                set_error(format!("ppf_mms_set_root_motion_v1: body {} key_count invalid", body.body_id));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            let mut keys = Vec::with_capacity(body.key_count as usize);
            for k in 0..body.key_count as usize {
                let raw = *body.keys.add(k);
                if !raw.time_s.is_finite() || raw.time_s < 0.0
                    || raw.center_world_m.iter().any(|v| !v.is_finite())
                    || raw.rotation_world_wxyz.iter().any(|v| !v.is_finite())
                {
                    set_error(format!("ppf_mms_set_root_motion_v1: body {} key {k} is not finite", body.body_id));
                    return PPF_MMS_STATUS_INVALID_ARGUMENT;
                }
                keys.push(ppf_cts_solver::joint_root_motion_wire::NormalizedKey {
                    time_s: raw.time_s,
                    pose: ppf_cts_solver::joint_root_motion_wire::RootPose {
                        center_world_m: raw.center_world_m,
                        rotation_world_wxyz: raw.rotation_world_wxyz,
                    },
                });
            }
            let mut controls = Vec::with_capacity(body.control_count as usize);
            if body.control_count > 0 {
                if body.controls.is_null() || body.control_count > 4096 {
                    set_error("ppf_mms_set_root_motion_v1: invalid control block");
                    return PPF_MMS_STATUS_INVALID_ARGUMENT;
                }
                for c in 0..body.control_count as usize {
                    let raw = *body.controls.add(c);
                    let mode = match raw.mode {
                        0 => ppf_cts_solver::joint_root_motion_wire::RootControlMode::Static,
                        1 => ppf_cts_solver::joint_root_motion_wire::RootControlMode::Kinematic,
                        2 => ppf_cts_solver::joint_root_motion_wire::RootControlMode::Dynamic,
                        _ => {
                            set_error("ppf_mms_set_root_motion_v1: unknown control mode");
                            return PPF_MMS_STATUS_INVALID_ARGUMENT;
                        }
                    };
                    let pose_binding = match raw.pose_binding {
                        0 => None,
                        1 => Some(ppf_cts_solver::joint_root_motion_wire::PoseBinding::Absolute),
                        2 => Some(ppf_cts_solver::joint_root_motion_wire::PoseBinding::CurrentHold),
                        3 => Some(ppf_cts_solver::joint_root_motion_wire::PoseBinding::RigidDeltaV1),
                        _ => {
                            set_error("ppf_mms_set_root_motion_v1: unknown pose binding");
                            return PPF_MMS_STATUS_INVALID_ARGUMENT;
                        }
                    };
                    controls.push(ppf_cts_solver::joint_root_motion_wire::RootControlEvent {
                        time_s: raw.time_s, mode, pose_binding,
                    });
                }
            }
            motions.push(ppf_cts_solver::bridge::BridgeRootMotion {
                body_index: body.body_id,
                body_uuid: ppf_cts_solver::bridge::bridge_body_uuid(body.body_id),
                mode, keys, control_events: controls,
            });
        }
        match native.session.install_roots(&motions) {
            Ok(()) => { clear_error(); PPF_MMS_STATUS_OK }
            Err(message) => { set_error(format!("ppf_mms_set_root_motion_v1: {message}")); PPF_MMS_STATUS_STEP_ERROR }
        }
    })) {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_set_root_motion_v1: panic contained at the DLL boundary");
            PPF_MMS_STATUS_PANIC
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct PpfMmsCollisionPairV1 {
    pub body_a: u32,
    pub body_b: u32,
    pub reserved: u32,
}

const _: () = assert!(core::mem::size_of::<PpfMmsCollisionPairV1>() == 12);
const _: () = assert!(core::mem::offset_of!(PpfMmsCollisionPairV1, body_b) == 4);

/// Install explicit connected-collision exclusions before the first step.
/// This rebuilds the native session so `Scene::from_bridge` resolves joints
/// with the pair allowlist and installs the owner-pair CSR. The joint record
/// must still be authored with `FLAG_COLLIDE_CONNECTED` cleared for each pair;
/// `ppf_cts_joints::abi::resolve` accepts that only when the exact pair is
/// present here.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct PpfMmsRootPoseUpdateV1 {
    pub header_size: u32,
    pub version: u32,
    pub body_id: u32,
    pub reserved: u32,
    pub center_world_m: [f64; 3],
    pub rotation_world_wxyz: [f64; 4],
}
const _: () = assert!(core::mem::size_of::<PpfMmsRootPoseUpdateV1>() == 72);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootPoseUpdateV1, center_world_m) == 16);
const _: () = assert!(core::mem::offset_of!(PpfMmsRootPoseUpdateV1, rotation_world_wxyz) == 40);

/// Per-step kinematic root follow. The body must already be installed by
/// ppf_mms_set_root_motion_v1. The update writes the prescribed vertices into
/// solver positions and replaces the root path before the next step; the next
/// freeze sees the same pose in both positions and the substep reference.
#[no_mangle]
pub unsafe extern "C" fn ppf_mms_update_root_motion_v1(
    bridge: *mut PpfMmsBridge,
    updates: *const PpfMmsRootPoseUpdateV1,
    count: u32,
) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| {
        if bridge.is_null() || updates.is_null() || count == 0 || count > 128 {
            set_error("ppf_mms_update_root_motion_v1: null bridge/updates or count outside 1..=128");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        let bridge = &mut *bridge;
        let Some(native) = bridge.native.as_mut() else {
            set_error("ppf_mms_update_root_motion_v1: native bridge is not initialized");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        };
        for i in 0..count as usize {
            let update = *updates.add(i);
            if update.header_size as usize != core::mem::size_of::<PpfMmsRootPoseUpdateV1>()
                || update.version != 1 || update.reserved != 0
                || update.body_id as usize >= native.bodies.len()
                || update.center_world_m.iter().chain(update.rotation_world_wxyz.iter()).any(|v| !v.is_finite())
            {
                set_error(format!("ppf_mms_update_root_motion_v1: update {i} header/body/pose invalid"));
                return PPF_MMS_STATUS_INVALID_ARGUMENT;
            }
            if let Err(message) = native.session.update_root_pose(
                update.body_id,
                update.center_world_m,
                update.rotation_world_wxyz,
            ) {
                set_error(format!("ppf_mms_update_root_motion_v1: {message}"));
                return PPF_MMS_STATUS_STEP_ERROR;
            }
        }
        clear_error();
        PPF_MMS_STATUS_OK
    })) {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_update_root_motion_v1: panic contained at the DLL boundary");
            PPF_MMS_STATUS_PANIC
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ppf_mms_set_disabled_collision_pairs_v1(
    bridge: *mut PpfMmsBridge,
    pairs: *const PpfMmsCollisionPairV1,
    count: u32,
) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| {
        if bridge.is_null() {
            set_error("ppf_mms_set_disabled_collision_pairs_v1: bridge is null");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if count == 0 || count > 65_536 || pairs.is_null() {
            set_error("ppf_mms_set_disabled_collision_pairs_v1: count must be 1..=65536 with a non-null list");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        // DEPRECATED. Rebuilding a live BridgeSession would need to release the
        // single-session guard and would drop any installed roots. Use
        // ppf_mms_create_v2_with_pairs instead, before the session exists.
        set_error("ppf_mms_set_disabled_collision_pairs_v1: deprecated; pass the pairs to ppf_mms_create_v2_with_pairs so they are installed with the scene");
        PPF_MMS_STATUS_INVALID_ARGUMENT
    })) {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_set_disabled_collision_pairs_v1: panic contained at the DLL boundary");
            PPF_MMS_STATUS_PANIC
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ppf_mms_set_joints_v1(
    bridge: *mut PpfMmsBridge,
    joints: *const joint_abi::PpfMmsJointSpring6DofV1,
    count: u32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if bridge.is_null() {
            set_error("ppf_mms_set_joints_v1: bridge is null");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if count > 65_536 {
            set_error("ppf_mms_set_joints_v1: at most 65536 joints");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        if count > 0 && joints.is_null() {
            set_error("ppf_mms_set_joints_v1: joints pointer is null");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        let bridge = &mut *bridge;
        if bridge.frame != 0 {
            set_error("ppf_mms_set_joints_v1: joints must be set before the first step");
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        let slice = if count > 0 {
            std::slice::from_raw_parts(joints, count as usize)
        } else {
            &[]
        };
        let mut copy = slice.to_vec();
        if let Err(message) = joint_abi::validate_joints(&copy) {
            set_error(message);
            return PPF_MMS_STATUS_INVALID_ARGUMENT;
        }
        bridge.joints = std::mem::take(&mut copy);
        clear_error();
        PPF_MMS_STATUS_OK
    }));
    match result {
        Ok(status) => status,
        Err(_) => {
            set_error("ppf_mms_set_joints_v1: panic contained at the DLL boundary");
            PPF_MMS_STATUS_PANIC
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ppf_mms_destroy(bridge: *mut PpfMmsBridge) {
    if bridge.is_null() {
        return;
    }
    if catch_unwind(AssertUnwindSafe(|| drop(Box::from_raw(bridge)))).is_err() {
        set_error("ppf_mms_destroy: panic contained at the DLL boundary");
    }
}

#[no_mangle]
pub extern "C" fn ppf_mms_last_error() -> *const c_char {
    LAST_ERROR.with(|slot| {
        slot.borrow()
            .as_ref()
            .map_or(ptr::null(), |message| message.as_ptr())
    })
}

#[no_mangle]
pub unsafe extern "C" fn ppf_mms_error_copy(buffer: *mut c_char, capacity: u32) -> u32 {
    if buffer.is_null() || capacity == 0 {
        return 0;
    }
    LAST_ERROR.with(|slot| {
        if let Some(message) = slot.borrow().as_ref() {
            let bytes = message.as_bytes_with_nul();
            let count = bytes.len().min(capacity as usize - 1);
            ptr::copy_nonoverlapping(bytes.as_ptr() as *const c_char, buffer, count);
            *buffer.add(count) = 0;
            count as u32
        } else {
            *buffer = 0;
            0
        }
    })
}

#[allow(dead_code)]
fn _assert_cstr_api(error: *const c_char) -> bool {
    error.is_null() || unsafe { CStr::from_ptr(error) }.to_bytes().is_empty()
}
