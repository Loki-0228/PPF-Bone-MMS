//! Accepted friction history for one stationary analytic plane.
use crate::data::{DataSet, Floor, FrictionMode, Vec3f};
use nalgebra::Matrix3;
use ppf_cts_compute::{AllocLabel, Device, Handle, StagedBuffer};
use super::scene::{Fatal, FatalResult};

#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct PlaneFrictionRow {
    pub slip: [f32; 3],
    pub slide: f32,
    pub normal_load: f32,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct PlaneFrictionHistory {
    pub rows: Vec<PlaneFrictionRow>,
}

impl PlaneFrictionHistory {
    pub(crate) fn validate(&self, data: &DataSet, normal: [f32; 3]) -> Result<(), String> {
        let normal = nalgebra::Vector3::from(normal.map(f64::from));
        if !normal.iter().copied().all(f64::is_finite) || (normal.norm_squared() - 1.0).abs() > 1e-4 {
            return Err("plane friction history requires a unit normal".into());
        }
        if self.rows.len() != data.surface_vert_count as usize {
            return Err("plane friction history has the wrong surface vertex extent".into());
        }
        for (index, row) in self.rows.iter().enumerate() {
            let slip = nalgebra::Vector3::from(row.slip.map(f64::from));
            if !slip.iter().copied().all(f64::is_finite)
                || !row.slide.is_finite()
                || row.slide < 0.0
                || !row.normal_load.is_finite()
                || row.normal_load < 0.0
                || row.normal_load == 0.0 && *row != PlaneFrictionRow::default()
                || slip.dot(&normal).abs() > 1e-5 * slip.norm().max(f64::from(f32::MIN_POSITIVE))
            {
                return Err(format!("invalid accepted plane friction history at surface vertex {index}"));
            }
        }
        Ok(())
    }

    pub(crate) fn validate_accepted_pose(
        &self, data: &DataSet, floor: &Floor, pose: &nalgebra::Matrix3xX<f32>,
    ) -> Result<(), String> {
        self.validate(data, floor.up.into())?;
        if pose.ncols() != data.vertex.curr.size as usize {
            return Err("plane friction history pose has the wrong vertex extent".into());
        }
        for (index, row) in self.rows.iter().enumerate() {
            if row.normal_load > 0.0 && !in_contact(floor, pose.column(index).into_owned()) {
                return Err(format!("plane friction history refers to a separated surface vertex {index}"));
            }
        }
        Ok(())
    }
}

pub(super) struct PlaneFriction {
    pub accepted: PlaneFrictionHistory,
    pub frictionless_floor: StagedBuffer<Floor>,
    pub legacy_trial: bool,
    pub retry_with_legacy: bool,
    floor: Floor,
    frozen_load: Vec<f32>,
    report_first_assembly: bool,
}

impl PlaneFriction {
    pub(super) fn new(device: &mut impl Device, floor: Floor, rows: usize) -> FatalResult<Self> {
        let mut frictionless_floor = StagedBuffer::default();
        frictionless_floor.size(device, 1, AllocLabel("plane_friction.normal_barrier_floor"))?;
        frictionless_floor.at()[0] = Floor { friction: 0.0, ..floor };
        frictionless_floor.upload(device)?;
        Ok(Self {
            accepted: PlaneFrictionHistory { rows: vec![PlaneFrictionRow::default(); rows] },
            frictionless_floor,
            legacy_trial: false,
            retry_with_legacy: false,
            floor,
            frozen_load: vec![0.0; rows],
            report_first_assembly: true,
        })
    }

    pub(super) fn matches_floor(&self, floors: &[Floor]) -> bool {
        let [floor] = floors else { return false };
        floor.ground == self.floor.ground && floor.up == self.floor.up
            && floor.ghat == self.floor.ghat && floor.friction == self.floor.friction
            && floor.thickness == self.floor.thickness && !floor.kinematic
    }

    pub(super) fn assemble(
        &mut self, device: &mut impl Device, data: &DataSet, current: Handle, iterate: Handle,
        residual: Handle, force: Handle, diagonal: Handle, friction_mode: FrictionMode,
        eps: f32, first_iteration: bool,
    ) -> FatalResult<()> {
        if !eps.is_finite() || eps <= 0.0 {
            return Err(Fatal::invariant("plane friction requires positive finite friction epsilon"));
        }
        let rows = self.accepted.rows.len();
        let start = read_floats(device, current, 3 * rows)?;
        let position = read_floats(device, iterate, 3 * rows)?;
        let residual = first_iteration.then(|| read_floats(device, residual, 3 * rows)).transpose()?;
        let mut gradients = read_floats(device, force, 3 * rows)?;
        let mut diagonal_values = read_floats(device, diagonal, 9 * rows)?;
        let parameters = unsafe { super::scene::slice(&data.param_arrays.vertex) };
        let properties = unsafe { super::scene::slice(&data.prop.vertex) };
        let normal = self.floor.up;
        let projection = Matrix3::identity() - normal * normal.transpose();
        let mut consumed_history = 0;
        for row in 0..rows {
            let offset = 3 * row;
            let x = Vec3f::from_column_slice(&position[offset..offset + 3]);
            let x0 = Vec3f::from_column_slice(&start[offset..offset + 3]);
            let after = Vec3f::from_column_slice(&gradients[offset..offset + 3]);
            let accepted = self.accepted.rows[row];
            if let Some(residual) = &residual {
                let before = Vec3f::from_column_slice(&residual[offset..offset + 3]);
                self.frozen_load[row] = if !self.in_contact(x0) {
                    0.0
                } else if accepted.normal_load > 0.0 {
                    consumed_history += 1;
                    accepted.normal_load
                } else {
                    let measured = -normal.dot(&(after - before));
                    if !measured.is_finite() {
                        return Err(Fatal::invariant("non-finite plane barrier load"));
                    }
                    measured.max(0.0)
                };
            }
            if self.frozen_load[row] == 0.0 { continue; }
            let vertex_friction = parameters[properties[row].param_index as usize].friction;
            let coefficient = match friction_mode {
                FrictionMode::Min => self.floor.friction.min(vertex_friction),
                FrictionMode::Max => self.floor.friction.max(vertex_friction),
                FrictionMode::Mean => 0.5 * (self.floor.friction + vertex_friction),
            };
            let slip = tangent(Vec3f::from(accepted.slip) + (x - x0), normal);
            let stiffness = coefficient * self.frozen_load[row] / eps.max(slip.norm());
            let gradient = after + stiffness * slip;
            let block = stiffness * projection;
            if !gradient.iter().chain(block.iter()).copied().all(f32::is_finite) {
                return Err(Fatal::invariant("non-finite frozen plane friction"));
            }
            gradients[offset..offset + 3].copy_from_slice(gradient.as_slice());
            for (value, addend) in diagonal_values[9 * row..9 * row + 9].iter_mut().zip(block.iter()) {
                *value += addend;
            }
        }
        if first_iteration && std::mem::take(&mut self.report_first_assembly) {
            eprintln!("PPF_PLANE_FRICTION_FIRST_NEWTON history_rows_read={consumed_history}");
        }
        write_floats(device, force, &gradients)?;
        write_floats(device, diagonal, &diagonal_values)?;
        Ok(())
    }

    pub(super) fn prepare_commit(
        &self, device: &mut impl Device, data: &DataSet, current: Handle, pose: Handle,
        reference: Handle, eps: f32,
    ) -> FatalResult<PlaneFrictionHistory> {
        let rows = self.accepted.rows.len();
        let start = read_floats(device, current, 3 * rows)?;
        let end = read_floats(device, pose, 3 * rows)?;
        let normal = self.floor.up;
        let pattern = unsafe { super::fixedcsr::borrow_pattern(&data.fixed_index_table, &data.transpose_table) }?;
        let properties = unsafe { super::scene::slice(&data.prop.vertex) };
        let mut next = vec![PlaneFrictionRow::default(); rows];
        for (row, value) in next.iter_mut().enumerate() {
            let offset = 3 * row;
            let x = Vec3f::from_column_slice(&end[offset..offset + 3]);
            if !self.in_contact(x) { continue; }
            // Re-evaluate N at the accepted coordinates. The local elastic
            // block is the pre-contact reference from the final assembly,
            // the same source the normal barrier uses during Newton.
            let gap = (x - self.floor.ground).dot(&normal);
            let depth = self.contact_depth(x);
            let slot = pattern.offset[row] as usize;
            let mut block = [0.0; 9];
            if slot < pattern.offset[row + 1] as usize && pattern.index[slot] as usize == row {
                let mut bytes = [0; 36];
                device.read(reference, 36 * slot, &mut bytes)?;
                for (value, chunk) in block.iter_mut().zip(bytes.chunks_exact(4)) {
                    *value = f32::from_ne_bytes(chunk.try_into().unwrap());
                }
            }
            let stiffness = normal.dot(&(Matrix3::from_column_slice(&block) * normal))
                + properties[row].mass / (gap * gap);
            let signed_distance = (-depth * normal).dot(&normal);
            let normal_load = stiffness * (signed_distance * signed_distance / self.floor.ghat) * normal.norm_squared();
            if !normal_load.is_finite() || normal_load < 0.0 || gap <= 0.0 {
                return Err(Fatal::invariant("invalid accepted plane barrier load"));
            }
            if normal_load == 0.0 { continue; }
            let x0 = Vec3f::from_column_slice(&start[offset..offset + 3]);
            let displacement = if self.frozen_load[row] > 0.0 {
                tangent(x - x0, normal)
            } else {
                Vec3f::zeros()
            };
            let prior = if self.frozen_load[row] > 0.0 {
                Vec3f::from(self.accepted.rows[row].slip)
            } else {
                Vec3f::zeros()
            };
            let slip = tangent(prior + displacement, normal);
            let magnitude = slip.norm();
            let held = if magnitude > eps { (eps / magnitude) * slip } else { slip };
            *value = PlaneFrictionRow {
                slip: held.into(), slide: displacement.norm(), normal_load,
            };
        }
        let history = PlaneFrictionHistory { rows: next };
        history.validate(data, normal.into()).map_err(Fatal::invariant)?;
        Ok(history)
    }

    fn in_contact(&self, x: Vec3f) -> bool {
        in_contact(&self.floor, x)
    }

    fn contact_depth(&self, x: Vec3f) -> f32 {
        contact_depth(&self.floor, x)
    }
}

fn contact_depth(floor: &Floor, position: Vec3f) -> f32 {
    -(position - (floor.ground + floor.ghat * floor.up)).dot(&floor.up)
}

fn in_contact(floor: &Floor, position: Vec3f) -> bool {
    let depth = contact_depth(floor, position);
    depth > 0.0 && (floor.thickness <= 0.0 || depth <= floor.thickness)
}

fn tangent(vector: Vec3f, normal: Vec3f) -> Vec3f {
    vector - normal * vector.dot(&normal)
}

fn read_floats(device: &mut impl Device, handle: Handle, count: usize) -> FatalResult<Vec<f32>> {
    let mut bytes = vec![0; 4 * count];
    device.read(handle, 0, &mut bytes)?;
    Ok(bytes.chunks_exact(4).map(|chunk| f32::from_ne_bytes(chunk.try_into().unwrap())).collect())
}

fn write_floats(device: &mut impl Device, handle: Handle, values: &[f32]) -> FatalResult<()> {
    let bytes = values.iter().flat_map(|value| value.to_ne_bytes()).collect::<Vec<_>>();
    device.write(handle, 0, &bytes)?;
    Ok(())
}

pub(crate) fn plane_friction_scope(data: &DataSet) -> bool {
    if env!("PPF_BACKEND") != "cpu"
        || data.pdrd_vert_list.size != 0
        || data.translation_lock.size != 0
        || data.shell_face_count != 0
        || data.rod_count != 0
        || data.mesh.mesh.tet.size == 0
        || data.constraint.fix.size != 0
        || data.constraint.pull.size != 0
        || data.constraint.sphere.size != 0
        || data.constraint.stitch.size != 0
        || data.constraint.torque_groups.size != 0
        || data.constraint.mesh.vertex.size != 0
        || data.constraint.floor.size != 1
    {
        return false;
    }
    // DataSet owns these immutable topology and collider views.
    let [floor]: &[Floor] = (unsafe { super::scene::slice(&data.constraint.floor) }) else {
        return false;
    };
    let vertex_count = data.vertex.curr.size as usize;
    let surface_count = data.surface_vert_count as usize;
    if surface_count == 0 || surface_count > vertex_count || data.prop.vertex.size < data.surface_vert_count {
        return false;
    }
    let tetrahedra = unsafe { super::scene::slice(&data.mesh.mesh.tet) };
    let mut in_tetrahedron = vec![false; vertex_count];
    for vertex in tetrahedra.iter().flat_map(|tet| tet.iter().copied()) {
        let Some(covered) = in_tetrahedron.get_mut(vertex as usize) else { return false };
        *covered = true;
    }
    let vertex_params = unsafe { super::scene::slice(&data.param_arrays.vertex) };
    let vertex_props = unsafe { super::scene::slice(&data.prop.vertex) };
    if in_tetrahedron.contains(&false)
        || vertex_props[..surface_count].iter().any(|prop| {
            !prop.mass.is_finite() || prop.mass <= 0.0
                || vertex_params.get(prop.param_index as usize).is_none_or(|v| !v.friction.is_finite() || v.friction < 0.0)
        })
    {
        return false;
    }
    !floor.kinematic
        && floor.ghat.is_finite()
        && floor.ghat > 0.0
        && floor.friction.is_finite()
        && floor.friction >= 0.0
        && floor.thickness.is_finite()
        && floor.ground.iter().copied().all(f32::is_finite)
        && floor.up.iter().copied().all(f32::is_finite)
        && (floor.up.norm_squared() - 1.0).abs() <= 1e-4
}
