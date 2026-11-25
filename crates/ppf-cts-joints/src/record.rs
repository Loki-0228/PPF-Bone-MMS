//! GPU-visible 6DOF spring record shared by the solver kernel and the bridge.
//!
//! The C++ mirror lives in
//! `crates/ppf-cts-solver/src/kernels/zzzzzzzz_fem_joint/fem_joint.kernel.cpp`;
//! both sides must keep the same size and offsets. The record is embedded in
//! the solver's existing material-joint record, so the PMX record is untouched.

pub const DEFAULT_LINEAR_LIMIT_WEIGHT: f32 = 200_000.0;
pub const DEFAULT_ANGULAR_LIMIT_WEIGHT: f32 = 2_000.0;

pub const MODE_FREE: u32 = 0;
pub const MODE_LIMITED: u32 = 1;
pub const MODE_LOCKED: u32 = 2;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MmsSpringJointGpu {
    pub enabled: u32,
    pub modes: [u32; 6],
    pub lower: [f32; 6],
    pub upper: [f32; 6],
    pub springs: [f32; 6],
    pub damping: [f32; 6],
    pub equilibrium: [f32; 6],
    pub limit_weight: [f32; 2],
    pub frame_a: [f32; 4],
    pub frame_b: [f32; 4],
}

const _: () = assert!(core::mem::size_of::<MmsSpringJointGpu>() == 188);
const _: () = assert!(core::mem::align_of::<MmsSpringJointGpu>() == 4);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, modes) == 4);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, lower) == 28);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, upper) == 52);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, springs) == 76);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, damping) == 100);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, equilibrium) == 124);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, limit_weight) == 148);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, frame_a) == 156);
const _: () = assert!(core::mem::offset_of!(MmsSpringJointGpu, frame_b) == 172);
