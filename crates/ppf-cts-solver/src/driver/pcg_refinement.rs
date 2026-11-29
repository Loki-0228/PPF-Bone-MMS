//! Bounded host refinement for a rejected native PCG convergence claim.
use super::{rigid_failure_read_f32, rigid_failure_read_u32, Device, Fault, Operator};
use ppf_cts_compute::Handle;

pub(super) const MAX_ITERATIONS: u32 = 96;
const MAX_ROWS: usize = 4096;
const MAX_BLOCKS: usize = 128 * 1024;

struct Blocks {
    offset: Vec<u32>,
    index: Vec<u32>,
    values: Vec<f32>,
    transpose_offset: Vec<u32>,
    transpose: Vec<(u32, u32)>,
}

impl Blocks {
    fn read(
        device: &mut impl Device,
        rows: usize,
        offset: Handle,
        index: Handle,
        values: Handle,
        transpose_offset: Handle,
        transpose_pair: Handle,
        transpose_value: Option<Handle>,
    ) -> Result<Option<Self>, Fault> {
        if (offset.size as usize) < rows + 1 || (transpose_offset.size as usize) < rows + 1 {
            return Ok(None);
        }
        let offset = rigid_failure_read_u32(device, offset, rows + 1)?;
        let transpose_offset = rigid_failure_read_u32(device, transpose_offset, rows + 1)?;
        // Dynamic arrays are reserved across Newton solves; the active row
        // offsets, not the backing handles' lengths, define the CSC/CSR extents.
        let blocks = offset[rows] as usize;
        let references = transpose_offset[rows] as usize;
        let pairs = if transpose_value.is_some() {
            references
        } else {
            2 * references
        };
        if blocks > MAX_BLOCKS
            || references > MAX_BLOCKS
            || (index.size as usize) < blocks
            || (values.size as usize) < 9 * blocks
            || (transpose_pair.size as usize) < pairs
            || transpose_value.is_some_and(|refs| (refs.size as usize) < references)
        {
            return Ok(None);
        }
        let index = rigid_failure_read_u32(device, index, blocks)?;
        let values = rigid_failure_read_f32(device, values, 9 * blocks)?;
        let pair_data = rigid_failure_read_u32(device, transpose_pair, pairs)?;
        let transpose: Vec<_> = if let Some(refs) = transpose_value {
            pair_data
                .into_iter()
                .zip(rigid_failure_read_u32(device, refs, pairs)?)
                .collect()
        } else {
            pair_data.chunks_exact(2).map(|p| (p[0], p[1])).collect()
        };
        if !valid_offsets(&offset, blocks)
            || !valid_offsets(&transpose_offset, transpose.len())
            || index.iter().any(|&i| i as usize >= rows)
            || transpose
                .iter()
                .any(|&(i, k)| i as usize >= rows || k as usize >= blocks)
            || values.iter().any(|v| !v.is_finite())
        {
            return Ok(None);
        }
        Ok(Some(Self {
            offset,
            index,
            values,
            transpose_offset,
            transpose,
        }))
    }

    fn add(&self, row: usize, x: &[f64], out: &mut [f64]) {
        for k in self.offset[row] as usize..self.offset[row + 1] as usize {
            let col = 3 * self.index[k] as usize;
            block_add(&self.values[9 * k..9 * k + 9], &x[col..col + 3], out, false);
        }
        for &(col, k) in &self.transpose
            [self.transpose_offset[row] as usize..self.transpose_offset[row + 1] as usize]
        {
            let k = 9 * k as usize;
            let col = 3 * col as usize;
            block_add(&self.values[k..k + 9], &x[col..col + 3], out, true);
        }
    }
}

fn valid_offsets(offset: &[u32], end: usize) -> bool {
    offset[0] == 0
        && offset.last().copied() == Some(end as u32)
        && offset.windows(2).all(|w| w[0] <= w[1])
}

fn block_add(block: &[f32], x: &[f64], out: &mut [f64], transpose: bool) {
    for i in 0..3 {
        for j in 0..3 {
            let k = if transpose { 3 * i + j } else { 3 * j + i };
            out[i] += f64::from(block[k]) * x[j];
        }
    }
}

struct Matrix {
    fixed: Blocks,
    dynamic: Option<Blocks>,
    diagonal: Vec<f32>,
    inverse_diagonal: Vec<f32>,
}

impl Matrix {
    fn read(
        device: &mut impl Device,
        op: &Operator,
        inverse: Handle,
    ) -> Result<Option<Self>, Fault> {
        let rows = op.rows() as usize;
        if rows == 0
            || rows > MAX_ROWS
            || op.diagonal.size as usize != 9 * rows
            || inverse.size as usize != 9 * rows
        {
            return Ok(None);
        }
        let f = &op.fixed;
        let Some(fixed) = Blocks::read(
            device,
            rows,
            f.offset,
            f.index,
            f.value,
            f.transpose_offset,
            f.transpose_pair,
            None,
        )?
        else {
            return Ok(None);
        };
        let dynamic = if let Some(d) = op.dynamic {
            let Some(blocks) = Blocks::read(
                device,
                rows,
                d.offset,
                d.index,
                d.value,
                d.transpose_offset,
                d.transpose_index,
                Some(d.transpose_value),
            )?
            else {
                return Ok(None);
            };
            Some(blocks)
        } else {
            None
        };
        let diagonal = rigid_failure_read_f32(device, op.diagonal, 9 * rows)?;
        let inverse_diagonal = rigid_failure_read_f32(device, inverse, 9 * rows)?;
        if diagonal
            .iter()
            .chain(&inverse_diagonal)
            .any(|v| !v.is_finite())
        {
            return Ok(None);
        }
        Ok(Some(Self {
            fixed,
            dynamic,
            diagonal,
            inverse_diagonal,
        }))
    }

    fn apply(&self, x: &[f64], output: &mut [f64]) {
        for (row, out) in output.chunks_exact_mut(3).enumerate() {
            out.fill(0.0);
            if let Some(dynamic) = &self.dynamic {
                dynamic.add(row, x, out);
            }
            self.fixed.add(row, x, out);
            block_add(
                &self.diagonal[9 * row..9 * row + 9],
                &x[3 * row..3 * row + 3],
                out,
                false,
            );
        }
    }

    fn precondition(&self, r: &[f64], z: &mut [f64]) {
        for ((block, r), z) in self
            .inverse_diagonal
            .chunks_exact(9)
            .zip(r.chunks_exact(3))
            .zip(z.chunks_exact_mut(3))
        {
            z.fill(0.0);
            block_add(block, r, z, false);
        }
    }
}

fn dot(x: &[f64], y: &[f64]) -> f64 {
    x.iter().zip(y).map(|(a, b)| a * b).sum()
}

/// Solve A*delta = b - A*seed from zero with fp64 arithmetic on the uploaded
/// fp32 blocks. Scratch is separate from the live iterate. A trial is rounded
/// once to the ABI and judged by the caller's native true-residual path.
pub(super) fn try_refine<D: Device>(
    device: &mut D,
    op: &Operator,
    inverse: Handle,
    b: Handle,
    x: Handle,
    budget: u32,
    absolute_tolerance: f64,
    mut verify: impl FnMut(&mut D, &[f32]) -> Result<Option<f32>, Fault>,
) -> Result<(u32, Option<f32>), Fault> {
    let Some(matrix) = Matrix::read(device, op, inverse)? else {
        return Ok((0, None));
    };
    let dim = 3 * op.rows() as usize;
    let seed: Vec<_> = rigid_failure_read_f32(device, x, dim)?
        .into_iter()
        .map(f64::from)
        .collect();
    let rhs = rigid_failure_read_f32(device, b, dim)?;
    let mut delta = vec![0.0; dim];
    let mut r = vec![0.0; dim];
    let mut z = vec![0.0; dim];
    let mut ap = vec![0.0; dim];
    let mut candidate = vec![0.0; dim];
    matrix.apply(&seed, &mut r);
    for (r, b) in r.iter_mut().zip(rhs) {
        *r = f64::from(b) - *r;
    }
    matrix.precondition(&r, &mut z);
    let mut p = z.clone();
    let mut rz = dot(&r, &z);
    let mut used = 0;
    for i in 1..=budget.min(MAX_ITERATIONS) {
        if !rz.is_finite() || rz <= 0.0 {
            break;
        }
        matrix.apply(&p, &mut ap);
        used = i;
        let curvature = dot(&p, &ap);
        let alpha = rz / curvature;
        if !alpha.is_finite() || curvature <= 0.0 || alpha <= 0.0 {
            break;
        }
        for j in 0..dim {
            delta[j] += alpha * p[j];
            r[j] -= alpha * ap[j];
        }
        if (i % 4 == 0 || i == budget)
            && r.iter().map(|v| v.abs()).sum::<f64>() <= absolute_tolerance
        {
            for ((trial, base), step) in candidate.iter_mut().zip(&seed).zip(&delta) {
                *trial = (base + step) as f32;
            }
            if candidate.iter().all(|v| v.is_finite()) {
                if let Some(score) = verify(device, &candidate)? {
                    return Ok((used, Some(score)));
                }
            }
        }
        matrix.precondition(&r, &mut z);
        let next = dot(&r, &z);
        let beta = next / rz;
        if !beta.is_finite() || beta <= 0.0 {
            break;
        }
        for j in 0..dim {
            p[j] = z[j] + beta * p[j];
        }
        rz = next;
    }
    Ok((used, None))
}
