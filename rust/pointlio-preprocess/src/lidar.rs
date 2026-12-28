//! Stage S2a: Avia and Ouster point cloud preprocessing.
use crate::types::{AviaPoint, OusterPoint, Point5, PreprocessError, TimeUnit};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct LidarPreprocessOutput {
    pub points: Vec<Point5>,
    pub source_indices: Vec<u32>,
}

pub fn preprocess_avia(
    point_num: usize,
    points: &[AviaPoint],
    n_scans: i32,
    point_filter_num: i32,
    blind: f64,
    det_range: f64,
) -> Result<LidarPreprocessOutput, PreprocessError> {
    if point_filter_num <= 0 {
        return Err(PreprocessError::InvalidFilterNum(point_filter_num));
    }
    if point_num > points.len() {
        return Err(PreprocessError::PointNumExceedsPoints {
            point_num,
            actual: points.len(),
        });
    }
    u32::try_from(point_num).map_err(|_| {
        PreprocessError::InvalidFormat(format!("point_num exceeds u32::MAX: {point_num}"))
    })?;
    let mut pl_full = vec![Point5::default(); point_num];
    let mut out_points = Vec::with_capacity(point_num);
    let mut source_indices = Vec::with_capacity(point_num);
    let pfilt = point_filter_num as u32;
    let blind_sq = blind * blind;
    let det_sq = det_range * det_range;
    let mut valid_num: u32 = 0;

    // BL-020: start at i = 1 and compare against pl_full[i - 1], writing pl_full[i]
    // before the range check.
    for i in 1..point_num {
        let p = &points[i];
        if i32::from(p.line) < n_scans && ((p.tag & 0x30) == 0x10 || (p.tag & 0x30) == 0x00) {
            valid_num += 1;
            if valid_num.is_multiple_of(pfilt) {
                let cur = Point5 {
                    x: p.x,
                    y: p.y,
                    z: p.z,
                    intensity: p.reflectivity as f32,
                    curvature: (p.offset_time as f32) / 1_000_000.0_f32,
                };
                pl_full[i] = cur;
                let dist = ((cur.x * cur.x + cur.y * cur.y) + cur.z * cur.z) as f64;
                if dist < blind_sq || dist > det_sq {
                    continue;
                }
                let prev = pl_full[i - 1];
                if (cur.x - prev.x).abs() as f64 > 1e-7
                    || (cur.y - prev.y).abs() as f64 > 1e-7
                    || (cur.z - prev.z).abs() as f64 > 1e-7
                {
                    out_points.push(cur);
                    source_indices.push(i as u32);
                }
            }
        }
    }

    Ok(LidarPreprocessOutput {
        points: out_points,
        source_indices,
    })
}

pub fn preprocess_ouster(
    points: &[OusterPoint],
    point_filter_num: i32,
    time_unit: i32,
    blind: f64,
    det_range: f64,
) -> Result<LidarPreprocessOutput, PreprocessError> {
    if point_filter_num <= 0 {
        return Err(PreprocessError::InvalidFilterNum(point_filter_num));
    }
    u32::try_from(points.len()).map_err(|_| {
        PreprocessError::InvalidFormat(format!("points.len() exceeds u32::MAX: {}", points.len()))
    })?;
    let scale = TimeUnit::from_i32(time_unit).scale_f32();
    let pfilt = point_filter_num as usize;
    let blind_sq = blind * blind;
    let det_sq = det_range * det_range;
    let mut out_points = Vec::with_capacity(points.len());
    let mut source_indices = Vec::with_capacity(points.len());

    for (i, p) in points.iter().enumerate() {
        if i % pfilt != 0 {
            continue;
        }
        let range = ((p.x * p.x + p.y * p.y) + p.z * p.z) as f64;
        if range < blind_sq || range > det_sq || p.x.is_nan() || p.y.is_nan() || p.z.is_nan() {
            continue;
        }
        out_points.push(Point5 {
            x: p.x,
            y: p.y,
            z: p.z,
            intensity: p.intensity,
            curvature: (p.t as f32) * scale,
        });
        source_indices.push(i as u32);
    }

    Ok(LidarPreprocessOutput {
        points: out_points,
        source_indices,
    })
}
