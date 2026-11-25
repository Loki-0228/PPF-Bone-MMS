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
            ppf_cts_joints::abi::resolve(joint, self.world_scaling as f64)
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
        let dataset = Box::new(crate::cli::fresh_authority_dataset(&mut scene));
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
        })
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

    /// Apply an external force as a velocity impulse for one step. This is the
    /// bridge's explicit force channel until the native per-body force kernel
    /// is wired; it composes with the tracked body velocity.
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
