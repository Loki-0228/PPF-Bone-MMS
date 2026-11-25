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

struct Body {
    position: [f32; 3],
    linear_velocity: [f32; 3],
    angular_velocity: [f32; 3],
}

pub struct PpfMmsBridge {
    bodies: Vec<Body>,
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
    *out = Box::into_raw(Box::new(PpfMmsBridge { bodies, frame: 0, joints: Vec::new() }));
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
    let body_count = bridge.bodies.len();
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
