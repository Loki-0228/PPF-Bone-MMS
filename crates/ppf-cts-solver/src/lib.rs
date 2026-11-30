mod twist_overlay;
// Fork modification: changed from the upstream baseline.
// File: main.rs
// Code: Claude Code and Codex
// Review: Ryoichi Ando (ryoichi.ando@zozo.com)
// License: Apache v2.0

mod args;
mod restoring_mass_authority;
mod restoring_curve_gpu;
mod restoring_curve;
mod joint;
mod continuous_twist;
mod material_spin_history;
mod soft_joint;
mod material_endpoint;
mod cross_links;
mod pmx_joints;
mod joint_spring6dof;
mod fem_control_events;
mod soft_joint_gpu;
mod collision_filter;
mod checkpoint_layout;
mod checkpoint_commit;
mod checkpoint_history;
mod checkpoint_state_marker;
mod checkpoint_sand;
mod checkpoint_plane_friction;
mod checkpoint_values;
mod resume_request;
pub mod joint_root_motion_wire;
mod joint_root_motion_binding;
mod joint_root_motion_state;
mod joint_root_motion_gpu;
mod joint_root_motion_curve;
mod native_joint;
mod connected_collision;
mod connected_collision_native;
mod connected_collision_checkpoint;
mod connected_collision_intake;
mod pose_output;
mod soft_pose_output;
mod joint_gpu;
mod joint_angular_gpu;
mod joint_angular_control_gpu;
mod joint_angular_extension_gpu;
mod joint_angular_hard_wire;
mod joint_d6_hard_wire;
mod joint_hard_gpu;
mod joint_hard_schur;
mod joint_hard_bridge;
mod joint_hard_coefficients;
mod joint_hard_contract;
mod backend;
mod frame_output;
#[cfg(cuda_backend)]
mod gpu_clock;
mod builder;
// The neutral driver: the Newton loop, the linear solve, the assembly order and
// every dispatch decision, written once and driven through the `Device` seam.
// It defines the `extern "C"` surface the unconditional declarations in
// `backend.rs`, `main.rs` and `status_writer.rs` bind to, so not one call site
// moves when it is the thing running.
//
// The gate names no backend, which is what rule (1d) asks of every name in this
// crate. What it names is the fact that decides the question: whether this
// build links an implementation of the seam for the driver to drive. `build.rs`
// answers that in `Backend::links_neutral_driver`, in the one file that is
// allowed to know a target's name at all, and the reason a C++ backend answers
// no is written there rather than here.
#[cfg(neutral_driver)]
mod driver;
mod cvec;
mod cvecvec;
mod data;
mod force_field;
mod mesh;
mod plastic_state;
mod raw_vec;
mod scene;
#[cfg(unix)]
mod signal_sidecar;
mod statistics;
mod status_writer;
mod triutils;


mod restoring_identity { include!("../../ppf-cts-compute/src/restoring_curve_identity.rs"); }
mod restoring_native;

extern crate nalgebra as na;

use args::{ProgramArgs, SimArgs};
use backend::MeshSet;
use builder::Props;
use cvec::CVec;
use data::{DataSet, ParamSet};
use mesh::Mesh as SimMesh;
use scene::Scene;

pub(crate) use cli::{begin_output, compiled_restoring_identity, fresh_authority_dataset, prune_output_prefix, read, read_gz, remove_old_files, save};
pub(crate) const IO_BUF_CAPACITY: usize = cli::IO_BUF_CAPACITY;

pub mod bridge;
pub mod cli;

mod joint_root_hard_affine;
mod joint_root_hard_precision;
