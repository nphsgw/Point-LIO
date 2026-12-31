//! S9 and canonical offline output (src/offline_output.cpp).
use crate::{state_bytes, trace::Trace};
use pointlio_estimator::OutputFilter;
use pointlio_ivox::{Point4, hash::xxhash64};
use pointlio_math::{linalg::Mat3, so3::quat_from_matrix};
use std::{
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
};

fn stamp(time: f64) -> io::Result<(u32, u32)> {
    if !(0.0..4294967296.0).contains(&time) {
        return Err(io::Error::other("timestamp outside ROS range"));
    }
    let sec = time.floor();
    let ns = ((time - sec) * 1e9).round() as u32;
    let sec = (sec as u32)
        .checked_add(ns / 1_000_000_000)
        .ok_or_else(|| io::Error::other("ROS time overflow"))?;
    Ok((sec, ns % 1_000_000_000))
}

fn pose([x, y, z]: [f64; 3], r: &Mat3) -> [f64; 7] {
    let [qx, qy, qz, qw] = quat_from_matrix(r);
    [x, y, z, qx, qy, qz, qw]
}

fn branch(r: &Mat3) -> u8 {
    if r[0][0] + (r[1][1] + r[2][2]) > 0. {
        return 0;
    }
    let i = usize::from(r[1][1] > r[0][0]);
    if r[2][2] > r[i][i] { 3 } else { i as u8 + 1 }
}

pub struct Output {
    tum: BufWriter<File>,
    odom: BufWriter<File>,
    cloud: BufWriter<File>,
    frames: BufWriter<File>,
}

impl Output {
    pub fn new(dir: &Path) -> io::Result<Self> {
        let open = |name: &str| File::create_new(dir.join(name)).map(BufWriter::new);
        Ok(Self {
            tum: open("traj.tum")?,
            odom: open("odom.bin")?,
            cloud: open("cloud.bin")?,
            frames: open("cloud_frames.txt")?,
        })
    }
    pub fn write(
        &mut self,
        frame: u32,
        time: f64,
        f: &OutputFilter,
        world: &[Point4],
        trace: &mut Trace,
    ) -> io::Result<()> {
        let (sec, ns) = stamp(time)?;
        let values = pose(f.x.pos, &f.x.rot);
        let mut payload = Vec::new();
        if trace.full() {
            payload.extend(xxhash64(&state_bytes(&f.x)).to_le_bytes());
            payload.extend(time.to_le_bytes());
            payload.extend(sec.to_le_bytes());
            payload.extend(ns.to_le_bytes());
            payload.extend(values.into_iter().flat_map(f64::to_le_bytes));
            payload.push(branch(&f.x.rot));
        }
        trace.record(14, 3, frame, u32::MAX, &payload)?;
        self.odom.write_all(&sec.to_le_bytes())?;
        self.odom.write_all(&ns.to_le_bytes())?;
        write!(self.tum, "{sec}.{ns:09}")?;
        for v in values {
            self.odom.write_all(&v.to_le_bytes())?;
            if v.is_nan() {
                write!(
                    self.tum,
                    " {}",
                    if v.is_sign_negative() { "-nan" } else { "nan" }
                )?;
            } else {
                write!(self.tum, " {v:.9}")?;
            }
        }
        writeln!(self.tum)?;
        // BL-004: the published pose covariance remains zero.
        self.odom.write_all(&[0; 36 * 8])?;
        // PCL PointXYZINormal fields in offset order, excluding padding.
        for p in world {
            for v in [p.x, p.y, p.z, 0., 0., 0., p.intensity, 0.] {
                self.cloud.write_all(&v.to_le_bytes())?;
            }
        }
        writeln!(self.frames, "{sec} {ns} {}", world.len())
    }
    pub fn finish(&mut self) -> io::Result<()> {
        self.tum.flush()?;
        self.odom.flush()?;
        self.cloud.flush()?;
        self.frames.flush()
    }
}

/// Convert B state prefixes (position and row-major rotation) from event_s9.py.
pub fn replay_s9(input: &Path, output: &Path) -> io::Result<()> {
    let data = std::fs::read(input)?;
    if data.is_empty() || !data.len().is_multiple_of(96) {
        return Err(io::Error::other("invalid S9 input length"));
    }
    let mut out = BufWriter::new(File::create_new(output)?);
    for row in data.as_chunks::<96>().0 {
        let fields = row.as_chunks::<8>().0;
        let read = |i: usize| f64::from_le_bytes(fields[i]);
        let pos = std::array::from_fn(read);
        let rot = std::array::from_fn(|i| std::array::from_fn(|j| read(3 + i * 3 + j)));
        for v in pose(pos, &rot) {
            out.write_all(&v.to_le_bytes())?;
        }
    }
    out.flush()
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rollover() {
        assert_eq!(stamp(2.9999999996).unwrap(), (3, 0));
        assert_eq!(stamp(2.9999999994).unwrap(), (2, 999999999));
    }
    #[test]
    fn nonfinite_time() {
        assert!(stamp(f64::NAN).is_err());
        assert!(stamp(f64::INFINITY).is_err());
    }
    #[test]
    fn signed_quaternion() {
        // 240 degrees about x, Eigen chooses positive x and negative w.
        let s = 3f64.sqrt() / 2.;
        let r = [[1., 0., 0.], [0., -0.5, s], [0., -s, -0.5]];
        let p = pose([-0., 1., 2.], &r);
        assert_eq!(p[0].to_bits(), (-0f64).to_bits());
        assert_eq!(&p[1..3], &[1., 2.]);
        for (a, b) in p[3..].iter().zip([s, 0., 0., -0.5]) {
            assert!((a - b).abs() <= 2f64.powi(-47) * (s + b.abs()));
        }
    }
    #[test]
    fn empty_output() -> io::Result<()> {
        let dir = std::env::temp_dir().join(format!("empty-output-{}", std::process::id()));
        std::fs::create_dir(&dir)?;
        Output::new(&dir)?.finish()?;
        for file in ["traj.tum", "odom.bin", "cloud.bin", "cloud_frames.txt"] {
            assert_eq!(std::fs::metadata(dir.join(file))?.len(), 0);
        }
        std::fs::remove_dir_all(dir)
    }
}
