//! Shared 6DOF spring joint contract for the MMS bridge and the solver.
//!
//! This crate owns only the NEW MMS 6DOF spring record and its wire/ABI
//! validation. The existing PMX and ball-anchor records stay in the solver;
//! the solver embeds [`MmsSpringJointGpu`] into its material-joint record and
//! the bridge mirrors the C ABI structures below without depending on any
//! solver-private module.
//!
//! Coordinate model: parent-local Bullet XYZ Euler for the three angular axes,
//! frame-A axes for the three linear axes. Units are SI (m/s/rad/N/kg); the
//! caller passes the scene world scale so authored linear lengths can be
//! widened with the rest of the scene.

mod validate;
pub mod abi;
pub mod record;
pub mod wire;

pub use record::MmsSpringJointGpu;

/// One validation failure. `path` is a stable, greppable field path.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JointSpecError {
    pub code: &'static str,
    pub path: String,
    pub detail: String,
}

impl JointSpecError {
    pub fn new(code: &'static str, path: impl Into<String>, detail: impl Into<String>) -> Self {
        Self { code, path: path.into(), detail: detail.into() }
    }
}

impl std::fmt::Display for JointSpecError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}: {}", self.code, self.path, self.detail)
    }
}

impl std::error::Error for JointSpecError {}
