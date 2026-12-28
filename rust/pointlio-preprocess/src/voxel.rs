//! Stage S2b: StableVoxelGrid, stable time sort, and time_compressing.
use crate::types::Point5;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DownsampleOutput {
    pub points: Vec<Point5>,
    pub time_seq: Vec<u32>,
    pub assignment: Vec<u32>,
}

pub fn stable_voxel_grid(points: &[Point5], leaf_size: f32) -> (Vec<Point5>, Vec<u32>) {
    // BL-015: empty input returns empty output without grid computation.
    if points.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let mut assignment = vec![u32::MAX; points.len()];
    if !leaf_size.is_finite() || leaf_size <= 0.0 {
        for (i, slot) in assignment.iter_mut().enumerate() {
            *slot = i as u32;
        }
        return (points.to_vec(), assignment);
    }
    let inv = 1.0_f32 / leaf_size;

    // BL-031: ignore is_dense and skip non-finite points in both min/max and indexing.
    let mut min_p = [f32::MAX; 3];
    let mut max_p = [-f32::MAX; 3];
    for p in points {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            continue;
        }
        let coords = [p.x, p.y, p.z];
        for c in 0..3 {
            if coords[c] < min_p[c] {
                min_p[c] = coords[c];
            }
            if coords[c] > max_p[c] {
                max_p[c] = coords[c];
            }
        }
    }

    // BL-029: if all points were non-finite, min_p > max_p remains at initial bounds.
    if min_p[0] > max_p[0] || min_p[1] > max_p[1] || min_p[2] > max_p[2] {
        return (Vec::new(), assignment);
    }

    let sx = (max_p[0] - min_p[0]) * inv;
    let sy = (max_p[1] - min_p[1]) * inv;
    let sz = (max_p[2] - min_p[2]) * inv;
    let overflow = !sx.is_finite() || !sy.is_finite() || !sz.is_finite() || {
        let dx = (sx as i64).saturating_add(1);
        let dy = (sy as i64).saturating_add(1);
        let dz = (sz as i64).saturating_add(1);
        dx.saturating_mul(dy).saturating_mul(dz) > i32::MAX as i64
    };
    if overflow {
        for (i, slot) in assignment.iter_mut().enumerate() {
            *slot = i as u32;
        }
        return (points.to_vec(), assignment);
    }

    let min_b = [
        (min_p[0] * inv).floor() as i32,
        (min_p[1] * inv).floor() as i32,
        (min_p[2] * inv).floor() as i32,
    ];
    let max_b = [
        (max_p[0] * inv).floor() as i32,
        (max_p[1] * inv).floor() as i32,
        (max_p[2] * inv).floor() as i32,
    ];
    let div_b = [
        max_b[0] - min_b[0] + 1,
        max_b[1] - min_b[1] + 1,
        max_b[2] - min_b[2] + 1,
    ];
    let divb_mul = [1_i32, div_b[0], div_b[0].wrapping_mul(div_b[1])];

    let mut index_vector: Vec<(u32, u32)> = Vec::with_capacity(points.len());
    for (i, p) in points.iter().enumerate() {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            continue;
        }
        let ijk0 = ((p.x * inv).floor() - (min_b[0] as f32)) as i32;
        let ijk1 = ((p.y * inv).floor() - (min_b[1] as f32)) as i32;
        let ijk2 = ((p.z * inv).floor() - (min_b[2] as f32)) as i32;
        let idx = ijk0
            .wrapping_mul(divb_mul[0])
            .wrapping_add(ijk1.wrapping_mul(divb_mul[1]))
            .wrapping_add(ijk2.wrapping_mul(divb_mul[2])) as u32;
        index_vector.push((idx, i as u32));
    }

    // BL-007: stable sort keeps points in the same voxel in input order.
    index_vector.sort_by_key(|&(idx, _)| idx);

    let mut out = Vec::new();
    let mut start = 0usize;
    while start < index_vector.len() {
        let mut end = start + 1;
        while end < index_vector.len() && index_vector[end].0 == index_vector[start].0 {
            end += 1;
        }
        let out_idx = out.len() as u32;
        let mut sx = 0.0_f32;
        let mut sy = 0.0_f32;
        let mut sz = 0.0_f32;
        let mut si = 0.0_f32;
        let mut sc = 0.0_f32;
        for &(_, orig_idx) in &index_vector[start..end] {
            assignment[orig_idx as usize] = out_idx;
            let p = &points[orig_idx as usize];
            sx += p.x;
            sy += p.y;
            sz += p.z;
            si += p.intensity;
            sc += p.curvature;
        }
        let denom = (end - start) as f32;
        out.push(Point5 {
            x: sx / denom,
            y: sy / denom,
            z: sz / denom,
            intensity: si / denom,
            curvature: sc / denom,
        });
        start = end;
    }

    (out, assignment)
}

pub fn sort_by_time_and_remap(points: &mut [Point5], assignment: &mut [u32]) {
    let mut permutation: Vec<usize> = (0..points.len()).collect();
    let norm_zero = |v: f32| if v == 0.0 { 0.0 } else { v };
    permutation.sort_by(|&a, &b| {
        norm_zero(points[a].curvature).total_cmp(&norm_zero(points[b].curvature))
    });
    let orig = points.to_vec();
    for (new_idx, &old_idx) in permutation.iter().enumerate() {
        points[new_idx] = orig[old_idx];
    }
    let mut inverse = vec![0u32; permutation.len()];
    for (new_idx, &old_idx) in permutation.iter().enumerate() {
        inverse[old_idx] = new_idx as u32;
    }
    for slot in assignment.iter_mut() {
        if *slot != u32::MAX {
            *slot = inverse[*slot as usize];
        }
    }
}

pub fn time_compressing(points: &[Point5]) -> Vec<u32> {
    // BL-017: upstream returns [1] on empty clouds.
    let points_size = points.len();
    let mut j: u32 = 0;
    let mut time_seq = Vec::with_capacity(points_size);
    if points_size > 1 {
        for i in 0..points_size - 1 {
            j += 1;
            if points[i + 1].curvature > points[i].curvature {
                time_seq.push(j);
                j = 0;
            }
        }
    }
    time_seq.push(j + 1);
    time_seq
}

pub fn downsample_frame(points: &[Point5], leaf_size: f32) -> DownsampleOutput {
    let (mut down, mut assignment) = stable_voxel_grid(points, leaf_size);
    sort_by_time_and_remap(&mut down, &mut assignment);
    let time_seq = time_compressing(&down);
    DownsampleOutput {
        points: down,
        time_seq,
        assignment,
    }
}
