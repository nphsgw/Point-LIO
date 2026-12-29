//! Observation working buffers and BL-014 / BL-016 point count contract.
//! Matches B's `resize_observation_buffers` (`src/laserMapping.cpp:745`)
//! and the 100,000-point selection capacity of `point_selected_surf` (`src/Estimator.cpp:16`).
use pointlio_math::linalg::{Mat3, Vec3};
use std::fmt;

/// Maximum accepted observation point count per frame (BL-016).
pub const MAX_OBSERVATION_POINTS: usize = 100_000;

/// Error returned when a frame's point count exceeds [`MAX_OBSERVATION_POINTS`] (BL-016).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ObservationCapacityError {
    pub point_count: usize,
    pub capacity: usize,
}

impl fmt::Display for ObservationCapacityError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "BL-016: observation frame has {} points, exceeding selection capacity {}",
            self.point_count, self.capacity
        )
    }
}

impl std::error::Error for ObservationCapacityError {}

/// Reject frames with more than [`MAX_OBSERVATION_POINTS`] points before any selection array access.
pub fn check_observation_point_count(point_count: usize) -> Result<(), ObservationCapacityError> {
    if point_count > MAX_OBSERVATION_POINTS {
        Err(ObservationCapacityError {
            point_count,
            capacity: MAX_OBSERVATION_POINTS,
        })
    } else {
        Ok(())
    }
}

/// Per-frame observation working buffers sized to the active frame's point count (BL-014)
/// and bounded by [`MAX_OBSERVATION_POINTS`] before touching `point_selected_surf` (BL-016).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ObservationBuffers {
    pbody_list: Vec<Vec3>,
    crossmat_list: Vec<Mat3>,
    point_selected_surf: Vec<bool>,
}

impl ObservationBuffers {
    /// Allocate buffers for `point_count` points after verifying the BL-016 capacity bound.
    pub fn for_frame_count(point_count: usize) -> Result<Self, ObservationCapacityError> {
        check_observation_point_count(point_count)?;
        Ok(Self {
            pbody_list: vec![[0.0; 3]; point_count],
            crossmat_list: vec![[[0.0; 3]; 3]; point_count],
            point_selected_surf: vec![false; point_count],
        })
    }

    /// Resize all working buffers for `point_count` points.
    /// Stops with [`ObservationCapacityError`] before accessing or modifying any buffer when
    /// `point_count > MAX_OBSERVATION_POINTS`.
    pub fn resize(&mut self, point_count: usize) -> Result<(), ObservationCapacityError> {
        check_observation_point_count(point_count)?;
        self.pbody_list.resize(point_count, [0.0; 3]);
        self.crossmat_list.resize(point_count, [[0.0; 3]; 3]);
        self.point_selected_surf.clear();
        self.point_selected_surf.resize(point_count, false);
        Ok(())
    }

    pub fn len(&self) -> usize {
        self.pbody_list.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pbody_list.is_empty()
    }

    pub fn pbody_list(&self) -> &[Vec3] {
        &self.pbody_list
    }

    pub fn pbody_list_mut(&mut self) -> &mut [Vec3] {
        &mut self.pbody_list
    }

    pub fn crossmat_list(&self) -> &[Mat3] {
        &self.crossmat_list
    }

    pub fn crossmat_list_mut(&mut self) -> &mut [Mat3] {
        &mut self.crossmat_list
    }

    pub fn point_selected_surf(&self) -> &[bool] {
        &self.point_selected_surf
    }

    pub fn point_selected_surf_mut(&mut self) -> &mut [bool] {
        &mut self.point_selected_surf
    }
}
