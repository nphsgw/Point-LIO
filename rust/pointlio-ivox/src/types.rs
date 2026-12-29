//! Core data types for `pointlio-ivox`.

pub type Vec3 = [f64; 3];
pub type Mat3 = [[f64; 3]; 3];

/// 3D point with intensity (`pcl::PointXYZI` subset used by iVox, BL-021).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point4 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

impl Point4 {
    pub const fn new(x: f32, y: f32, z: f32, intensity: f32) -> Self {
        Self { x, y, z, intensity }
    }
}

/// Neighbor cell search stencil.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NearbyType {
    Center = 0,
    Nearby6 = 6,
    Nearby18 = 18,
    Nearby26 = 26,
}

impl NearbyType {
    pub fn from_code(code: u8) -> Result<Self, String> {
        match code {
            0 => Ok(Self::Center),
            6 => Ok(Self::Nearby6),
            18 => Ok(Self::Nearby18),
            26 => Ok(Self::Nearby26),
            other => Err(format!("invalid NearbyType code: {other}")),
        }
    }
}

/// Construction options for [`crate::Ivox`].
#[derive(Clone, Copy, Debug)]
pub struct IvoxOptions {
    pub resolution: f32,
    pub nearby_type: NearbyType,
    pub capacity: usize,
}

impl Default for IvoxOptions {
    fn default() -> Self {
        Self {
            resolution: 0.2,
            nearby_type: NearbyType::Nearby6,
            capacity: 1_000_000,
        }
    }
}

/// Evicted voxel record: grid key and number of points removed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EvictedCell {
    pub key: [i32; 3],
    pub count: u32,
}

/// `(K + 1)`-th candidate returned by KNN search for BL-012 tie verification.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KnnNext {
    pub pid: u32,
    pub dist: f64,
}

/// Result of [`crate::Ivox::get_closest_point`].
#[derive(Clone, Debug, PartialEq)]
pub struct KnnResult {
    pub found: bool,
    pub points: Vec<Point4>,
    pub pids: Vec<u32>,
    pub distances: Vec<f64>,
    pub next: Option<KnnNext>,
    /// Minimum squared distance among candidates with `d >= max_range * max_range`.
    pub outside_min: Option<f64>,
}
