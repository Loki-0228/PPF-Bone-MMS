//! Accepted analytic-plane friction history embedded in the State gzip.
use std::io::Read;
use std::path::Path;

use bincode::Options;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

pub(crate) const MAGIC: &[u8; 8] = b"PPFPLN01";
pub(crate) const MARKER: &[u8] = b"PPF_RUNTIME_HISTORY_REQUIRED_PLANE_V1";
pub(crate) const HISTORY_ID: &str = "ppf.plane_friction_v1";

pub(crate) struct Session {
    pub(crate) input: String,
    pub(crate) restored: Option<crate::driver::PlaneFrictionHistory>,
}

#[cfg(target_os = "linux")]
pub(crate) fn requested() -> bool {
    env!("PPF_BACKEND") == "cpu" && resume_allowed()
}

#[cfg(not(target_os = "linux"))]
pub(crate) fn requested() -> bool {
    std::env::var_os("PPF_PLANE_FRICTION").is_some_and(|value| value == "1")
}

pub(crate) fn resume_allowed() -> bool {
    std::env::var_os("PPF_PLANE_FRICTION").is_none_or(|value| value == "1")
}

pub(crate) fn eligible(scene: &crate::scene::Scene, data: &crate::data::DataSet, restoring: bool) -> bool {
    !restoring && !scene.args().disable_contact && scene.joint_input.is_none()
        && !scene.has_time_sensitive_inputs() && !scene.build_collision_window_table().has_windows
        && crate::driver::plane_friction_scope(data)
}

#[derive(Debug, Serialize, Deserialize)]
struct PlaneState {
    input: String,
    state: [u8; 32],
    frame: i32,
    accepted_time_bits: u64,
    previous_dt_bits: u32,
    history: crate::driver::PlaneFrictionHistory,
}

fn invalid(detail: impl std::fmt::Display) -> String {
    format!("CHECKPOINT_PLANE_FRICTION_INVALID: {detail}")
}

/// Adopt the native input seal's path domain and safety rules. Front-end
/// mapping and launcher files are not inputs to this physics policy.
pub(crate) fn input_identity(root: &Path) -> Result<String, String> {
    let files = crate::joint::scan_consumed_paths(root).map_err(invalid)?;
    let mut fingerprint = Sha256::new();
    fingerprint.update(HISTORY_ID.as_bytes());
    let mut buffer = [0_u8; 65_536];
    for name in files.into_iter().filter(|name| name != "map.pickle" && name != "command.bat") {
        let path = crate::joint::safe_existing_file(root, &name).map_err(invalid)?;
        let mut file = std::fs::File::open(path).map_err(invalid)?;
        let length = file.metadata().map_err(invalid)?.len();
        fingerprint.update((name.len() as u64).to_le_bytes());
        fingerprint.update(name.as_bytes());
        fingerprint.update(length.to_le_bytes());
        let mut read = 0_u64;
        loop {
            let count = file.read(&mut buffer).map_err(invalid)?;
            if count == 0 {
                break;
            }
            fingerprint.update(&buffer[..count]);
            read += count as u64;
        }
        if read != length {
            return Err(invalid(format!("input changed while reading {name}")));
        }
    }
    Ok(format!("{:x}", fingerprint.finalize()))
}

pub(crate) fn encode(
    input: &str,
    state_payload: &[u8],
    state: &crate::backend::State,
    history: crate::driver::PlaneFrictionHistory,
) -> Result<Vec<u8>, String> {
    let record = PlaneState {
        input: input.to_owned(),
        state: Sha256::digest(state_payload).into(),
        frame: state.curr_frame,
        accepted_time_bits: state.time.to_bits(),
        previous_dt_bits: state.prev_dt.to_bits(),
        history,
    };
    bincode::serialize(&record).map_err(invalid)
}

pub(crate) fn decode(
    block: &[u8],
    input: &str,
    state_payload: &[u8],
    state: &crate::backend::State,
) -> Result<crate::driver::PlaneFrictionHistory, String> {
    let record: PlaneState = bincode::DefaultOptions::new()
        .with_fixint_encoding()
        .with_limit(block.len() as u64)
        .reject_trailing_bytes()
        .deserialize(block)
        .map_err(invalid)?;
    let digest: [u8; 32] = Sha256::digest(state_payload).into();
    if record.input != input {
        return Err(invalid("native mesh, plane, or parameter inputs changed"));
    }
    if record.state != digest || record.frame != state.curr_frame
        || record.accepted_time_bits != state.time.to_bits()
        || record.previous_dt_bits != state.prev_dt.to_bits()
    {
        return Err(invalid("history belongs to a different accepted State"));
    }
    Ok(record.history)
}

pub(crate) fn validate_contacts(
    history: &crate::driver::PlaneFrictionHistory,
    data: &crate::data::DataSet,
    state: &crate::backend::State,
) -> Result<(), String> {
    let [floor] = data.constraint.floor.as_slice() else {
        return Err(invalid("expected the bound analytic plane"));
    };
    history.validate_accepted_pose(data, floor, &state.curr_vertex).map_err(invalid)
}
