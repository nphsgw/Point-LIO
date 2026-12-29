//! S3c `init_map_frame` accumulation/build and S8 `MapIncremental` update (`src/laserMapping.cpp`).

use crate::ivox::{Ivox, PidRangeError, check_pid_insertion};
use crate::transform::point_body_to_world;
use crate::types::{EvictedCell, Mat3, Point4, Vec3};

#[derive(Clone, Debug, PartialEq)]
pub struct InitMapResult {
    pub world_points: Vec<Point4>,
    pub created: bool,
    pub first_pid: u32,
    pub inserted: u32,
    pub evicted: Vec<EvictedCell>,
}

/// Accumulator for S3c `init_map_frame` (`init_feats_world`).
#[derive(Clone, Debug, Default)]
pub struct InitMapAccumulator {
    buffer: Vec<Point4>,
}

impl InitMapAccumulator {
    pub fn new() -> Self {
        Self { buffer: Vec::new() }
    }

    pub fn accumulated_len(&self) -> usize {
        self.buffer.len()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn init_map_frame(
        &mut self,
        ivox: &mut Ivox,
        init_map_size: usize,
        rot: &Mat3,
        pos: &Vec3,
        lidar_r: &Mat3,
        lidar_t: &Vec3,
        feats_undistort: &[Point4],
    ) -> Result<InitMapResult, PidRangeError> {
        let mut world_points = Vec::with_capacity(feats_undistort.len());
        for pi in feats_undistort {
            let pw = point_body_to_world(rot, pos, lidar_r, lidar_t, pi);
            world_points.push(pw);
        }
        self.buffer.extend_from_slice(&world_points);

        if self.buffer.len() < init_map_size {
            return Ok(InitMapResult {
                world_points,
                created: false,
                first_pid: 0,
                inserted: 0,
                evicted: Vec::new(),
            });
        }

        check_pid_insertion(ivox.next_pid(), self.buffer.len() as u64)?;
        let first_pid = ivox.next_pid();
        let inserted = u32::try_from(self.buffer.len()).expect("checked against u32::MAX");
        let mut evicted = Vec::new();
        ivox.add_points(&self.buffer, Some(&mut evicted));
        self.buffer.clear();
        Ok(InitMapResult {
            world_points,
            created: true,
            first_pid,
            inserted,
            evicted,
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MapIncrementalResult {
    pub inserted: Vec<u32>,
    pub first_pid: u32,
    pub next_pid: u32,
    pub evicted: Vec<EvictedCell>,
}

/// Incremental map insertion (`MapIncremental`, `src/laserMapping.cpp`).
/// Uses `f32` real division for voxel center and strict `<` against `0.5 * filter_size_map_min`.
pub fn map_incremental(
    ivox: &mut Ivox,
    filter_size_map_min: f64,
    feats_down_world: &[Point4],
    nearest_points: &[Vec<Point4>],
) -> Result<MapIncrementalResult, PidRangeError> {
    assert_eq!(
        feats_down_world.len(),
        nearest_points.len(),
        "feats_down_world and nearest_points length mismatch"
    );

    let fs = filter_size_map_min as f32;
    let half = 0.5_f64 * filter_size_map_min;
    let mut points_to_add = Vec::with_capacity(feats_down_world.len());
    let mut inserted = Vec::with_capacity(feats_down_world.len());

    for (i, &pw) in feats_down_world.iter().enumerate() {
        let near = &nearest_points[i];
        let need_add = if near.is_empty() {
            true
        } else {
            let center = [
                ((pw.x / fs).floor() + 0.5_f32) * fs,
                ((pw.y / fs).floor() + 0.5_f32) * fs,
                ((pw.z / fs).floor() + 0.5_f32) * fs,
            ];
            let mut add = true;
            for q in near {
                if ((q.x - center[0]) as f64).abs() < half
                    && ((q.y - center[1]) as f64).abs() < half
                    && ((q.z - center[2]) as f64).abs() < half
                {
                    add = false;
                    break;
                }
            }
            add
        };
        if need_add {
            points_to_add.push(pw);
            inserted.push(u32::try_from(i).expect("point index fits in u32"));
        }
    }

    check_pid_insertion(ivox.next_pid(), points_to_add.len() as u64)?;
    let first_pid = ivox.next_pid();
    let mut evicted = Vec::new();
    ivox.add_points(&points_to_add, Some(&mut evicted));
    let next_pid = ivox.next_pid();
    Ok(MapIncrementalResult {
        inserted,
        first_pid,
        next_pid,
        evicted,
    })
}
