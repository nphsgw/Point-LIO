//! Core types shared across preprocess stages S2a, S2b, S3a, and S3b.
use std::{error::Error, fmt, io};

pub type Vec3 = [f64; 3];
pub type Mat3 = [[f64; 3]; 3];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point5 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    pub curvature: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AviaPoint {
    pub offset_time: u32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub reflectivity: u8,
    pub tag: u8,
    pub line: u8,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OusterPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    pub t: u32,
    pub reflectivity: u16,
    pub ring: u8,
    pub ambient: u16,
    pub range: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuSample {
    pub angular_velocity: Vec3,
    pub linear_acceleration: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimeUnit {
    Sec = 0,
    Ms = 1,
    Us = 2,
    Ns = 3,
    Other,
}

impl TimeUnit {
    pub fn from_i32(value: i32) -> Self {
        match value {
            0 => Self::Sec,
            1 => Self::Ms,
            2 => Self::Us,
            3 => Self::Ns,
            _ => Self::Other,
        }
    }

    pub fn scale_f32(self) -> f32 {
        match self {
            Self::Sec => 1.0e3_f32,
            Self::Ms | Self::Other => 1.0_f32,
            Self::Us => 1.0e-3_f32,
            Self::Ns => 1.0e-6_f32,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PreprocessError {
    InvalidFilterNum(i32),
    PointNumExceedsPoints { point_num: usize, actual: usize },
    ZeroMeanAcc,
    InvalidFormat(String),
    Io(String),
}

impl fmt::Display for PreprocessError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidFilterNum(v) => write!(f, "invalid point_filter_num: {v}"),
            Self::PointNumExceedsPoints { point_num, actual } => {
                write!(f, "point_num ({point_num}) exceeds points.len() ({actual})")
            }
            Self::ZeroMeanAcc => write!(f, "mean_acc norm is zero or non-finite"),
            Self::InvalidFormat(msg) => write!(f, "invalid format: {msg}"),
            Self::Io(msg) => write!(f, "I/O error: {msg}"),
        }
    }
}

impl Error for PreprocessError {}

impl From<io::Error> for PreprocessError {
    fn from(err: io::Error) -> Self {
        Self::Io(err.to_string())
    }
}
