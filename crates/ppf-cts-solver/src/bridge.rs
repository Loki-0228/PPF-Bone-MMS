//! Public in-memory bridge scene for the MMS solver facade.
//!
//! Phase 1 only ingests PDRD bodies and validates the authoring path used by
//! `Scene::from_bridge`: no file I/O, no backend session. The bridge crate
//! converts its C ABI descriptors into these types and asks the solver crate
//! to build the scene.

use ppf_cts_joints::abi::PpfMmsJointSpring6DofV1;

/// How a bridge body participates in the solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeBodyKind {
    /// Free PDRD rigid body.
    Dynamic,
    /// Fixed in place: every vertex is a hard fix pin.
    Static,
    /// Driven rigid body. Phase 1 has no root-motion program, so it is held in
    /// place like a static body until the root channel lands.
    Kinematic,
}

/// One rigid body authored by the bridge, in metres, body-local.
#[derive(Clone, Debug)]
pub struct BridgeBody {
    pub kind: BridgeBodyKind,
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub tetrahedra: Vec<[u32; 4]>,
    pub density: f32,
    /// Contained volume in cubic metres. The bridge supplies it because a
    /// surface hull does not determine it; `Scene::from_bridge` uses it for the
    /// PDRD mass row.
    pub volume: f32,
}

/// One in-memory root-prescribed body. `body_uuid` must be a canonical
/// non-world UUID; keys use the sealed root sampler (linear center + shortest
/// slerp). The bridge chooses KINEMATIC prescribed endpoints.
#[derive(Clone, Debug)]
pub struct BridgeRootMotion {
    pub body_index: u32,
    pub body_uuid: String,
    pub mode: crate::joint_root_motion_wire::RootMotionMode,
    pub keys: Vec<crate::joint_root_motion_wire::NormalizedKey>,
    pub control_events: Vec<crate::joint_root_motion_wire::RootControlEvent>,
}

/// Canonical nonzero UUID used for bridge bodies that do not carry an authored
/// root identity. Kept deterministic so repeated creates hash identically.
pub fn bridge_body_uuid(index: u32) -> String {
    format!("00000000-0000-4000-8000-{:012x}", u64::from(index) + 1)
}

/// A complete in-memory scene request. Body indices in `joints` refer to
/// `bodies`.
#[derive(Clone, Debug)]
pub struct BridgeScene {
    pub bodies: Vec<BridgeBody>,
    pub joints: Vec<PpfMmsJointSpring6DofV1>,
    pub gravity: [f32; 3],
    pub world_scaling: f32,
    pub frame_dt: f32,
    pub fps: f64,
    /// Runtime body-index pairs whose collision is explicitly disabled. The
    /// joint ABI must still be allowed to clear FLAG_COLLIDE_CONNECTED for
    /// exactly these pairs; an empty list preserves the historical refusal.
    pub disabled_pairs: Vec<(u32, u32)>,
}

impl Default for BridgeScene {
    fn default() -> Self {
        Self {
            bodies: Vec::new(),
            joints: Vec::new(),
            gravity: [0.0, -9.81, 0.0],
            world_scaling: 1.0,
            frame_dt: 1.0 / 60.0,
            fps: 60.0,
            disabled_pairs: Vec::new(),
        }
    }
}

impl BridgeScene {
    /// Two unit cubes, one metre apart, both dynamic. Used by the Phase 1
    /// authoring test and by the bridge harness.
    pub fn two_box_scene() -> Self {
        fn cube(origin: [f32; 3]) -> BridgeBody {
            let mut vertices = Vec::with_capacity(8);
            for x in 0..2 {
                for y in 0..2 {
                    for z in 0..2 {
                        vertices.push([
                            origin[0] + x as f32,
                            origin[1] + y as f32,
                            origin[2] + z as f32,
                        ]);
                    }
                }
            }
            const TRIANGLES: [[u32; 3]; 12] = [
                [0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5],
                [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6],
                [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3],
            ];
            BridgeBody {
                kind: BridgeBodyKind::Dynamic,
                vertices,
                triangles: TRIANGLES.to_vec(),
                tetrahedra: Vec::new(),
                density: 1000.0,
                volume: 1.0,
            }
        }
        Self {
            bodies: vec![cube([0.0, 0.0, 0.0]), cube([2.0, 0.0, 0.0])],
            ..Self::default()
        }
    }

    /// Reject requests the Phase 1 constructor cannot represent honestly.
    pub fn validate(&self) -> Result<(), String> {
        if self.bodies.is_empty() {
            return Err("bridge scene has no bodies".into());
        }
        if !(self.world_scaling.is_finite() && self.world_scaling > 0.0) {
            return Err(format!("invalid world_scaling {}", self.world_scaling));
        }
        if !(self.frame_dt.is_finite() && self.frame_dt > 0.0) {
            return Err(format!("invalid frame_dt {}", self.frame_dt));
        }
        for (i, body) in self.bodies.iter().enumerate() {
            if body.vertices.is_empty() {
                return Err(format!("body {i} has no vertices"));
            }
            if !(body.density.is_finite() && body.density > 0.0) {
                return Err(format!("body {i} has invalid density {}", body.density));
            }
            if !(body.volume.is_finite() && body.volume > 0.0) {
                return Err(format!("body {i} has invalid volume {}", body.volume));
            }
            for t in &body.triangles {
                if t.iter().any(|&v| v as usize >= body.vertices.len()) {
                    return Err(format!("body {i} has a triangle index out of range"));
                }
            }
            for t in &body.tetrahedra {
                if t.iter().any(|&v| v as usize >= body.vertices.len()) {
                    return Err(format!("body {i} has a tetrahedron index out of range"));
                }
            }
        }
        for (i, joint) in self.joints.iter().enumerate() {
            for body in [joint.body_a, joint.body_b] {
                if body as usize >= self.bodies.len() {
                    return Err(format!("joint {i} references missing body {body}"));
                }
            }
            ppf_cts_joints::abi::resolve_with_disabled_pairs(
                joint,
                self.world_scaling as f64,
                &self.disabled_pairs,
            )
            .map_err(|e| format!("joint {i}: {e:?}"))?;
        }
        Ok(())
    }
}

/// A live in-process solver session built from a BridgeScene.
///
/// The session owns the host-side DataSet/ParamSet by box so the native backend
/// keeps stable pointers for its lifetime, and it releases the driver's
/// process-global state on drop.
pub struct BridgeSession {
    backend: crate::backend::Backend,
    dataset: Box<crate::data::DataSet>,
    param: Box<crate::data::ParamSet>,
    scene: crate::scene::Scene,
    time: f64,
    frame: i32,
    fps: f64,
    released: bool,
    ranges: Vec<(usize, usize)>,
    masses: Vec<f32>,
    last_centroids: Vec<[f32; 3]>,
    last_velocities: Vec<[f32; 3]>,
    root_bodies: Vec<u32>,
}

/// Horn's quaternion fit for S = sum(rest * current^T). The rotation
/// maximizing the fit belongs to the largest algebraic eigenvalue.
fn rotation_from_covariance(covariance: [[f64; 3]; 3]) -> Option<[f32; 4]> {
    let [[xx, xy, xz], [yx, yy, yz], [zx, zy, zz]] = covariance;
    let horn = na::Matrix4::new(
        xx + yy + zz, yz - zy,      zx - xz,      xy - yx,
        yz - zy,      xx - yy - zz, xy + yx,      zx + xz,
        zx - xz,      xy + yx,      yy - xx - zz, yz + zy,
        xy - yx,      zx + xz,      yz + zy,      zz - xx - yy,
    );
    if !horn.iter().all(|v| v.is_finite()) {
        return None;
    }
    let eigen = na::linalg::SymmetricEigen::try_new(horn, f64::EPSILON, 64)?;
    let (index, largest) = eigen.eigenvalues.argmax();
    // A collapsed or collinear point cloud leaves at least one rotation
    // axis undetermined. A tied leading eigenvalue cannot specify a pose.
    let gap_tolerance = 32.0 * f64::EPSILON * eigen.eigenvalues.amax();
    if eigen.eigenvalues.iter().enumerate().any(|(i, value)| {
        i != index && largest - value <= gap_tolerance
    }) {
        return None;
    }
    let q = eigen.eigenvectors.column(index);
    let sign = if q[0] < 0.0 { -1.0 } else { 1.0 };
    Some(std::array::from_fn(|i| (sign * q[i]) as f32))
}

struct ReleaseGuard {
    armed: bool,
}

impl ReleaseGuard {
    fn new() -> Self {
        Self { armed: true }
    }
    fn disarm(&mut self) {
        self.armed = false;
    }
}

impl Drop for ReleaseGuard {
    fn drop(&mut self) {
        if self.armed {
            crate::driver::bridge_release();
        }
    }
}

/// Build the filtered start-link CSR for bridge disabled pairs. This must be
/// called before Backend::bridge_initialize: initialize snapshots the
/// collision topology and does not reread dataset.start_link later.
fn bridge_disabled_collision_table(
    dataset: &crate::data::DataSet,
    ranges: &[(usize, usize)],
    disabled_pairs: &[(u32, u32)],
) -> Result<crate::cvecvec::CVecVec<u32>, String> {
    let owners: Vec<crate::connected_collision_native::OwnerInput> = ranges.iter().enumerate().map(|(index, &(start, count))| {
        crate::connected_collision_native::OwnerInput {
            uuid: bridge_body_uuid(index as u32),
            object: index as u32,
            members: (start..start + count).map(|v| v as u32).collect(),
        }
    }).collect();
    let mut pairs: Vec<(usize, usize)> = disabled_pairs.iter().map(|&(a, b)| {
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        (lo as usize, hi as usize)
    }).collect();
    if pairs.iter().any(|&(a, b)| a >= owners.len() || b >= owners.len() || a == b) {
        return Err("bridge disabled pair names an unknown or identical body".to_string());
    }
    pairs.sort_unstable();pairs.dedup();
    let prepared = crate::connected_collision_native::Prepared::from_in_memory(
        "", "", owners, pairs, Vec::new(), dataset.vertex.curr.size as usize, 0,
    ).map_err(|message| format!("bridge connected-collision prepare: {message}"))?;
    prepared.build_default().map_err(|message| format!("bridge connected-collision build: {message}"))
}

impl BridgeSession {
    /// Claim the native backend and build the in-memory scene.
    pub fn create(spec: &BridgeScene) -> Result<Self, String> {
        crate::driver::bridge_acquire_session()?;
        let mut guard = ReleaseGuard::new();

        let ranges = {
            let mut ranges = Vec::with_capacity(spec.bodies.len());
            let mut start = 0usize;
            for body in &spec.bodies {
                ranges.push((start, body.vertices.len()));
                start += body.vertices.len();
            }
            ranges
        };
        let masses: Vec<f32> = spec
            .bodies
            .iter()
            .map(|body| body.density * body.volume)
            .collect();
        let mut scene = crate::scene::Scene::from_bridge(spec)?;
        let backend_mesh = scene.make_mesh();
        let mut dataset = Box::new(crate::cli::fresh_dataset_from_mesh(&scene, &backend_mesh));
        if !spec.disabled_pairs.is_empty() {
            // The native initialize() snapshots the collision topology. The
            // bridge must install the filtered start-link CSR here, before
            // that call; setting dataset.start_link afterwards leaves the
            // initialized contact mesh on the unfiltered links.
            dataset.start_link = bridge_disabled_collision_table(&dataset, &ranges, &spec.disabled_pairs)?;
        }
        let args = scene.args();
        let param = Box::new(crate::builder::make_param(&args));
        if !crate::backend::Backend::bridge_initialize(&dataset, &param) {
            return Err("native solver initialization failed".to_string());
        }
        if !scene.bridge_joints.is_empty() {
            let rows = crate::joint_spring6dof::rows_from_resolved_bound(
                &scene.bridge_joints,
                &dataset,
            )?;
            let owned = crate::soft_joint::from_bridge_mms(rows, "bridge-scene".to_string());
            crate::driver::install_soft_joints_from_rest(&owned, false)
                .map_err(|fatal| format!("bridge joint install: {}", fatal.detail))?;
        }
        let backend = crate::backend::Backend::new(backend_mesh);
        guard.disarm();
        Ok(Self {
            backend,
            dataset,
            param,
            scene,
            time: 0.0,
            frame: -1,
            fps: args.fps,
            released: false,
            ranges,
            masses,
            last_centroids: vec![[0.0; 3]; spec.bodies.len()],
            last_velocities: vec![[0.0; 3]; spec.bodies.len()],
            root_bodies: Vec::new(),
        })
    }


    /// Install in-memory prescribed roots before the first step. Kinematic
    /// endpoints are the bridge choice; keys are validated by the same
    /// `ValidatedRootMotion::from_in_memory` rules as a sealed sidecar.
    pub fn install_roots(&mut self, roots: &[BridgeRootMotion]) -> Result<(), String> {
        if roots.is_empty() { return Ok(()); }
        if self.frame >= 0 {
            return Err("bridge roots must be installed before the first step".to_string());
        }
        let mut validated = Vec::with_capacity(roots.len());
        let mut seen = std::collections::HashSet::new();
        for root in roots {
            if root.body_index as usize >= self.ranges.len() {
                return Err(format!("root body {} is out of range", root.body_index));
            }
            if !seen.insert(root.body_index) {
                return Err(format!("root body {} is listed twice", root.body_index));
            }
            let body_uuid = if root.body_uuid.is_empty() {
                bridge_body_uuid(root.body_index)
            } else {
                root.body_uuid.clone()
            };
            if root.mode == crate::joint_root_motion_wire::RootMotionMode::Dynamic {
                return Err("bridge root install chooses kinematic endpoints; dynamic takeover is not installed".to_string());
            }
            validated.push(crate::joint_root_motion_wire::ValidatedRootMotion::from_in_memory(
                "00000000-0000-4000-8000-000000000001".to_string(),
                body_uuid,
                root.body_index,
                root.mode,
                root.keys.clone(),
                root.control_events.clone(),
                false,
            ).map_err(|e| format!("bridge root: {e}"))?);
        }
        let mut bodies: Vec<(String,u32)> = (0..self.ranges.len())
            .map(|index| (bridge_body_uuid(index as u32), index as u32))
            .collect();
        for root in &validated {
            if let Some((uuid, _)) = bodies.get_mut(root.runtime_body_index as usize) {
                *uuid = root.body_uuid.clone();
            }
        }
        let known_parent: Vec<u32> = self.scene.bridge_joints.iter()
            .filter(|joint| joint.enabled)
            .map(|joint| joint.body_a)
            .collect();
        crate::driver::install_in_memory_roots(
            "00000000-0000-4000-8000-000000000001",
            &bodies,
            &validated,
            &known_parent,
            false,
        ).map_err(|fatal| format!("bridge root install: {}", fatal.detail))?;
        self.root_bodies = validated.iter().map(|root| root.runtime_body_index).collect();
        Ok(())
    }

    /// Per-step kinematic follow. Writes the prescribed vertices into the
    /// solver positions and replaces the root path before the next step; the
    /// next begin_step fit/reference freeze sees the same pose. The body must
    /// be one of the roots installed by `install_roots`.
    pub fn update_root_pose(
        &mut self,
        body: u32,
        center_world_m: [f64; 3],
        rotation_world_wxyz: [f64; 4],
    ) -> Result<(), String> {
        if !self.root_bodies.contains(&body) {
            return Err(format!("bridge root update: body {body} is not an installed root"));
        }
        let norm=rotation_world_wxyz.iter().map(|v|v*v).sum::<f64>().sqrt();
        if !norm.is_finite() || norm<=0.0 {
            return Err("bridge root update: degenerate quaternion".to_string());
        }
        let q=rotation_world_wxyz.map(|v|v/norm);
        self.scene.bridge_set_body_pose(body as usize, center_world_m, q);
        crate::driver::update_in_memory_root_pose(body, center_world_m, q)
            .map_err(|fatal| format!("bridge root update: {}", fatal.detail))
    }

    fn body_centroid_at(&self, body: usize) -> Result<[f32; 3], String> {
        let &(start, count) = self
            .ranges
            .get(body)
            .ok_or_else(|| format!("body {body} is out of range"))?;
        if count == 0 {
            return Err(format!("body {body} has no vertices"));
        }
        let vertices = self.vertices();
        if start + count > vertices.ncols() {
            return Err(format!("body {body} vertex range is outside the state"));
        }
        let mut centroid = [0.0f32; 3];
        for column in start..start + count {
            for axis in 0..3 {
                centroid[axis] += vertices[(axis, column)];
            }
        }
        for value in &mut centroid {
            *value /= count as f32;
        }
        Ok(centroid)
    }

    /// Translate one body so its centroid lands on the requested target.
    /// The next attempt rebuilds the hard pins from the updated vertices.
    pub fn set_body_centroid(&mut self, body: usize, target: [f32; 3]) -> Result<(), String> {
        if !target.iter().all(|v| v.is_finite()) {
            return Err("body position is not finite".to_string());
        }
        let current = self.body_centroid_at(body)?;
        let delta = [
            target[0] - current[0],
            target[1] - current[1],
            target[2] - current[2],
        ];
        let (start, count) = self.ranges[body];
        self.scene.bridge_offset_vertices(start, count, delta);
        Ok(())
    }

    /// Override the body's velocity before the next advance.
    pub fn override_body_velocity(&self, body: usize, velocity: [f32; 3], dt: f32) -> Result<(), String> {
        if !velocity.iter().all(|v| v.is_finite()) {
            return Err("body velocity is not finite".to_string());
        }
        let &(start, count) = self
            .ranges
            .get(body)
            .ok_or_else(|| format!("body {body} is out of range"))?;
        let indices: Vec<u32> = (start..start + count).map(|v| v as u32).collect();
        crate::backend::Backend::bridge_override_velocity(&indices, velocity, dt);
        Ok(())
    }

    /// Apply an external force as a one-step velocity impulse. This is the
    /// explicit C ABI FORCE channel and is **not** a native force/torque:
    /// it is exactly equivalent to overriding the body's velocity to
    /// `last_accepted_velocity + force / (density * volume) * dt`, using the
    /// host-tracked previous velocity. There is no torque, no force
    /// accumulator, no per-vertex force and no external-force work/reaction;
    /// gravity/contact velocity produced by the solver is replaced, and if
    /// both FORCE and VELOCITY are present the FORCE path runs second and
    /// wins. Callers needing a continuous native force or angular impulse
    /// must use the native force field/torque path instead.
    pub fn apply_body_force(&self, body: usize, force: [f32; 3], dt: f32) -> Result<(), String> {
        if !force.iter().all(|v| v.is_finite()) || !(dt.is_finite() && dt > 0.0) {
            return Err("body force or dt is invalid".to_string());
        }
        let mass = *self
            .masses
            .get(body)
            .ok_or_else(|| format!("body {body} is out of range"))?;
        if !(mass.is_finite() && mass > 0.0) {
            return Err(format!("body {body} has invalid mass"));
        }
        let base = self
            .last_velocities
            .get(body)
            .copied()
            .unwrap_or([0.0; 3]);
        let velocity = [
            base[0] + force[0] / mass * dt,
            base[1] + force[1] / mass * dt,
            base[2] + force[2] / mass * dt,
        ];
        self.override_body_velocity(body, velocity, dt)
    }

    /// Best-fit rigid rotation of one body, as a (w, x, y, z) quaternion.
    ///
    /// Both point sets are in world space, so the result maps the created
    /// body's world-space axes to its current axes.
    pub fn body_rotation(&self, body: usize) -> Result<[f32; 4], String> {
        let &(start, count) = self
            .ranges
            .get(body)
            .ok_or_else(|| format!("body {body} is out of range"))?;
        if count < 4 {
            return Ok([1.0, 0.0, 0.0, 0.0]);
        }
        let vertices = self.vertices();
        let rest = self.scene.pdrd_rest_centered();
        if std::env::var_os("PPF_BRIDGE_ROT_DIAG").is_some() && body == 0 {
            eprintln!(
                "ROT_DIAG body={body} start={start} count={count} rest_len={} verts={}",
                rest.len(),
                vertices.ncols()
            );
        }
        if rest.len() < 3 * (start + count) {
            return Err(format!("body {body} has no rest shape in the session"));
        }
        let mut current_centroid = [0.0f64; 3];
        for column in start..start + count {
            for axis in 0..3 {
                current_centroid[axis] += vertices[(axis, column)] as f64;
            }
        }
        for value in &mut current_centroid {
            *value /= count as f64;
        }
        // Cross-covariance between the rest shape and the current vertices, both
        // taken about their own centroid. The rest shape is already centered.
        let mut covariance = [[0.0f64; 3]; 3];
        for column in start..start + count {
            let r = [
                rest[3 * column] as f64,
                rest[3 * column + 1] as f64,
                rest[3 * column + 2] as f64,
            ];
            let c = [
                vertices[(0, column)] as f64 - current_centroid[0],
                vertices[(1, column)] as f64 - current_centroid[1],
                vertices[(2, column)] as f64 - current_centroid[2],
            ];
            // S[row][col] = sum(rest[row] * current[col]), the orientation Horn's
            // matrix expects: it recovers the rotation that takes the rest shape
            // onto the current one, not its inverse.
            for row in 0..3 {
                for column_axis in 0..3 {
                    covariance[row][column_axis] += r[row] * c[column_axis];
                }
            }
        }
        let q = rotation_from_covariance(covariance)
            .ok_or_else(|| format!("body {body} has no unique finite fitted rotation"))?;
        if std::env::var_os("PPF_BRIDGE_ROT_DIAG").is_some() && body == 0 {
            eprintln!(
                "ROT_DIAG body={body} q=({:.4},{:.4},{:.4},{:.4}) s=({:.4},{:.4},{:.4}/{:.4},{:.4},{:.4}/{:.4},{:.4},{:.4})",
                q[0], q[1], q[2], q[3],
                covariance[0][0], covariance[0][1], covariance[0][2],
                covariance[1][0], covariance[1][1], covariance[1][2],
                covariance[2][0], covariance[2][1], covariance[2][2]
            );
        }
        Ok(q)
    }

    /// Advance exactly one native step of dt seconds.
    pub fn step(&mut self, dt: f32) -> Result<(), String> {
        if self.released {
            return Err("bridge session was already released".to_string());
        }
        if !(dt.is_finite() && dt > 0.0) {
            return Err(format!("invalid bridge step dt {dt}"));
        }
        let result = crate::backend::Backend::bridge_advance(
            &self.scene,
            &self.dataset,
            &mut self.param,
            self.time,
            dt,
        )?;
        if !result.success() {
            return Err(format!(
                "native advance refused (ccd={} pcg={} intersection_free={} newton={} pin={} separated={} retry={})",
                result.ccd_success,
                result.pcg_success,
                result.intersection_free,
                result.newton_progress,
                result.pin_feasible,
                result.contact_separated,
                result.retry_reason,
            ));
        }
        self.backend
            .bridge_fetch_state(&self.dataset, &self.param);
        for body in 0..self.ranges.len() {
            let centroid = self.body_centroid_at(body)?;
            let previous = self.last_centroids[body];
            self.last_velocities[body] = [
                (centroid[0] - previous[0]) / dt,
                (centroid[1] - previous[1]) / dt,
                (centroid[2] - previous[2]) / dt,
            ];
            self.last_centroids[body] = centroid;
        }
        self.time = result.time;
        self.frame = (self.time * self.fps).floor() as i32;
        Ok(())
    }

    /// Host-side vertex state after the last accepted step.
    pub fn vertices(&self) -> &na::Matrix3xX<f32> {
        &self.backend.state.curr_vertex
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn frame(&self) -> i32 {
        self.frame
    }

    pub fn backend_name(&self) -> String {
        env!("PPF_BACKEND").to_string()
    }
}

impl Drop for BridgeSession {
    fn drop(&mut self) {
        self.released = true;
        crate::driver::bridge_release();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ppf_cts_joints::abi::{
        PpfMmsAxisSpringV1, PpfMmsJointSpring6DofV1, BODY_KIND_DYNAMIC,
        COORDINATE_MODEL_BULLET_EULER_XYZ, FLAG_COLLIDE_CONNECTED, FLAG_ENABLED,
        FLAG_USE_LINEAR_FRAME_A,
        JOINT_SIZE, JOINT_VERSION,
    };
    use ppf_cts_joints::record::{
        DEFAULT_ANGULAR_LIMIT_WEIGHT, DEFAULT_LINEAR_LIMIT_WEIGHT, MODE_FREE,
    };

    #[test]
    fn elongated_box_fit_recovers_rest_and_world_space_turns() {
        let initial = na::Rotation3::from_axis_angle(&na::Vector3::z_axis(), 15_f64.to_radians());
        let gram_local = na::Matrix3::from_diagonal(&na::Vector3::new(0.1f64.powi(2), 0.75f64.powi(2), 0.1f64.powi(2)));
        let gram_world = initial.matrix() * gram_local * initial.matrix().transpose();
        for turn in [na::Rotation3::identity(), na::Rotation3::from_euler_angles(0.63, -0.42, 0.17)] {
            let covariance = gram_world * turn.matrix().transpose();
            let rows = std::array::from_fn(|r| std::array::from_fn(|c| covariance[(r, c)]));
            let [w, x, y, z] = rotation_from_covariance(rows).unwrap().map(f64::from);
            let fit = na::UnitQuaternion::new_normalize(na::Quaternion::new(w, x, y, z));
            assert!(fit.angle_to(&na::UnitQuaternion::from_rotation_matrix(&turn)) < 1e-6);
        }
    }

    #[test]
    fn collapsed_collinear_and_nonfinite_fits_are_rejected() {
        assert!(rotation_from_covariance([[0.0; 3]; 3]).is_none());
        assert!(rotation_from_covariance([[1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]]).is_none());
        assert!(rotation_from_covariance([[f64::NAN; 3]; 3]).is_none());
    }

    fn identity_frame() -> [f32; 16] {
        [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
         0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    }

    fn free_joint(body_a: u32, body_b: u32) -> PpfMmsJointSpring6DofV1 {
        let axis = PpfMmsAxisSpringV1 {
            mode: MODE_FREE,
            lower: 0.0,
            upper: 0.0,
            spring_enabled: 0,
            stiffness: 0.0,
            damping: 0.0,
            equilibrium: 0.0,
            reserved: 0,
        };
        PpfMmsJointSpring6DofV1 {
            header_size: JOINT_SIZE,
            version: JOINT_VERSION,
            body_a,
            body_b,
            body_a_kind: BODY_KIND_DYNAMIC,
            body_b_kind: BODY_KIND_DYNAMIC,
            flags: FLAG_ENABLED | FLAG_COLLIDE_CONNECTED | FLAG_USE_LINEAR_FRAME_A,
            coordinate_model: COORDINATE_MODEL_BULLET_EULER_XYZ,
            frame_a: identity_frame(),
            frame_b: identity_frame(),
            linear: [axis; 3],
            angular: [axis; 3],
            limit_weight_linear: DEFAULT_LINEAR_LIMIT_WEIGHT,
            limit_weight_angular: DEFAULT_ANGULAR_LIMIT_WEIGHT,
            reserved: [0; 2],
        }
    }

    #[test]
    fn bridge_session_advances_and_reopens() {
        let mut spec = BridgeScene::two_box_scene();
        spec.gravity = [0.0, -9.81, 0.0];
        let mut session = BridgeSession::create(&spec).expect("session create");
        assert_eq!(session.backend_name(), "cpu");
        let start = session.vertices().clone();
        session.step(1.0 / 60.0).expect("first native step");
        session.step(1.0 / 60.0).expect("second native step");
        assert!(session.time() > 0.0);
        assert!(session.frame() >= 0);
        let end = session.vertices();
        assert_eq!(end.ncols(), start.ncols());
        let mut moved = false;
        for (a, b) in start.column_iter().zip(end.column_iter()) {
            assert!(b.iter().all(|v| v.is_finite()), "non-finite vertex after step");
            if (a - b).norm() > 1.0e-7 {
                moved = true;
            }
        }
        assert!(moved, "gravity must move at least one vertex");
        drop(session);

        // A second session proves bridge_release cleared the driver statics.
        let mut reopened = BridgeSession::create(&spec).expect("session recreate");
        reopened.step(1.0 / 60.0).expect("reopened native step");
        assert!(reopened.time() > 0.0);
    }

    #[test]
    fn bridge_installs_a_kinematic_root_and_advances() {
        let mut spec = BridgeScene::two_box_scene();
        spec.joints.push(free_joint(0, 1));
        spec.gravity = [0.0, 0.0, 0.0];
        let mut session = BridgeSession::create(&spec).expect("session create");
        let root = BridgeRootMotion {
            body_index: 0,
            body_uuid: bridge_body_uuid(0),
            mode: crate::joint_root_motion_wire::RootMotionMode::Kinematic,
            keys: vec![
                crate::joint_root_motion_wire::NormalizedKey { time_s: 0.0, pose: crate::joint_root_motion_wire::RootPose { center_world_m: [0.5, 0.5, 0.5], rotation_world_wxyz: [1.0, 0.0, 0.0, 0.0] } },
                crate::joint_root_motion_wire::NormalizedKey { time_s: 1.0, pose: crate::joint_root_motion_wire::RootPose { center_world_m: [0.6, 0.5, 0.5], rotation_world_wxyz: [1.0, 0.0, 0.0, 0.0] } },
            ],
            control_events: Vec::new(),
        };
        session.install_roots(&[root]).expect("bridge root install");
        session.step(1.0 / 60.0).expect("root-prescribed first step");
        assert!(session.vertices().iter().all(|v| v.is_finite()));
    }

    #[test]
    fn bridge_updates_a_kinematic_root_pose_per_step() {
        let mut spec = BridgeScene::two_box_scene();
        spec.joints.push(free_joint(0, 1));
        spec.gravity = [0.0, 0.0, 0.0];
        let mut session = BridgeSession::create(&spec).expect("session create");
        let root = BridgeRootMotion {
            body_index: 0,
            body_uuid: bridge_body_uuid(0),
            mode: crate::joint_root_motion_wire::RootMotionMode::Kinematic,
            keys: vec![
                crate::joint_root_motion_wire::NormalizedKey { time_s: 0.0, pose: crate::joint_root_motion_wire::RootPose { center_world_m: [0.5, 0.5, 0.5], rotation_world_wxyz: [1.0, 0.0, 0.0, 0.0] } },
                crate::joint_root_motion_wire::NormalizedKey { time_s: 1.0, pose: crate::joint_root_motion_wire::RootPose { center_world_m: [0.5, 0.5, 0.5], rotation_world_wxyz: [1.0, 0.0, 0.0, 0.0] } },
            ],
            control_events: Vec::new(),
        };
        session.install_roots(&[root]).expect("root install");
        session.step(1.0 / 60.0).expect("first step");
        session.update_root_pose(0, [0.6, 0.5, 0.5], [1.0, 0.0, 0.0, 0.0]).expect("root update");
        session.step(1.0 / 60.0).expect("follow step");
        let center = session.body_centroid_at(0).expect("body0 center");
        assert!((center[0] - 0.6).abs() < 0.02, "root did not follow centroid: {center:?}");
        assert!(session.vertices().iter().all(|v| v.is_finite()));
    }

    #[test]
    fn bridge_disabled_pair_and_kinematic_root_coexist_and_advance() {
        let mut spec = BridgeScene::two_box_scene();
        let mut joint = free_joint(0, 1);
        joint.flags &= !FLAG_COLLIDE_CONNECTED;
        spec.joints.push(joint);
        spec.disabled_pairs = vec![(0, 1)];
        spec.gravity = [0.0, 0.0, 0.0];
        let mut session = BridgeSession::create(&spec).expect("create with disabled pair");
        assert!(session.dataset.start_link.nnz > 0, "filtered start-link CSR must be installed before initialize");
        let root = BridgeRootMotion {
            body_index: 0,
            body_uuid: bridge_body_uuid(0),
            mode: crate::joint_root_motion_wire::RootMotionMode::Kinematic,
            keys: vec![
                crate::joint_root_motion_wire::NormalizedKey { time_s: 0.0, pose: crate::joint_root_motion_wire::RootPose { center_world_m: [0.5, 0.5, 0.5], rotation_world_wxyz: [1.0, 0.0, 0.0, 0.0] } },
                crate::joint_root_motion_wire::NormalizedKey { time_s: 1.0, pose: crate::joint_root_motion_wire::RootPose { center_world_m: [0.6, 0.5, 0.5], rotation_world_wxyz: [1.0, 0.0, 0.0, 0.0] } },
            ],
            control_events: Vec::new(),
        };
        session.install_roots(&[root]).expect("root install after pair create");
        session.step(1.0 / 60.0).expect("coexisting pair+root first step");
        assert!(session.vertices().iter().all(|v| v.is_finite()));
    }

    #[test]
    fn two_box_scene_builds_the_authoring_path_without_files() {
        let mut spec = BridgeScene::two_box_scene();
        spec.joints.push(free_joint(0, 1));
        let mut scene = crate::scene::Scene::from_bridge(&spec)
            .expect("in-memory two-box scene must build");
        assert_eq!(scene.bridge_joints.len(), 1);
        assert_eq!(scene.bridge_joints[0].body_a, 0);
        assert_eq!(scene.bridge_joints[0].body_b, 1);

        let mesh = scene.make_mesh();
        assert_eq!(mesh.vertex.ncols(), 16);
        assert_eq!(mesh.mesh.mesh.face.ncols(), 24);

        let face_area = crate::triutils::face_areas(&mesh.vertex, &mesh.mesh.mesh.face);
        let tet_volume = crate::triutils::tet_volumes(&mesh.vertex, &mesh.mesh.mesh.tet);
        let props = scene.make_props(&mesh, &face_area, &tet_volume);
        assert_eq!(props.face.len(), 24);
        assert_eq!(props.face_params.len(), 1);
        assert_eq!(props.face_params[0].model, crate::data::Model::Pdrd);

        let constraint = scene.make_constraint(0.0, 0.0);
        assert_eq!(constraint.fix.size, 0);
        assert_eq!(constraint.pull.size, 0);

        let dataset = crate::cli::fresh_authority_dataset(&mut scene);
        assert_eq!(dataset.vertex.curr.size, 16);
        assert_eq!(dataset.mesh.mesh.face.size, 24);
        assert_eq!(dataset.prop.pdrd_body.size, 2);
        assert_eq!(dataset.prop.face.size, 24);
    }
}
