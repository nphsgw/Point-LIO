//! PLIN v1 (PLIOIN01) reader and ROS1 message decoders.
use crate::types::{AviaPoint, OusterPoint, PreprocessError, Vec3};
use std::io::Read;

pub const PLIN_MAGIC: &[u8; 8] = b"PLIOIN01";
pub const PLIN_KIND_IMU: u8 = 1;
pub const PLIN_KIND_POINTCLOUD2: u8 = 2;
pub const PLIN_KIND_LIVOX: u8 = 3;

const POINTFIELD_UINT32: u8 = 6;
const POINTFIELD_FLOAT32: u8 = 7;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlinRecord {
    pub kind: u8,
    pub bag_sec: u32,
    pub bag_nsec: u32,
    pub stamp_sec: u32,
    pub stamp_nsec: u32,
    pub payload: Vec<u8>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RosStamp {
    pub sec: u32,
    pub nsec: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DecodedImu {
    pub stamp: RosStamp,
    pub angular_velocity: Vec3,
    pub linear_acceleration: Vec3,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DecodedCustomMsg {
    pub stamp: RosStamp,
    pub timebase: u64,
    pub point_num: u32,
    pub lidar_id: u8,
    pub points: Vec<AviaPoint>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DecodedOusterCloud {
    pub stamp: RosStamp,
    pub is_dense: bool,
    pub points: Vec<OusterPoint>,
}

fn fmt_err(msg: impl Into<String>) -> PreprocessError {
    PreprocessError::InvalidFormat(msg.into())
}

pub struct PlinReader<R> {
    reader: R,
}

impl<R: Read> PlinReader<R> {
    pub fn new(mut reader: R) -> Result<Self, PreprocessError> {
        let mut head = [0u8; 16];
        reader.read_exact(&mut head)?;
        if &head[..8] != PLIN_MAGIC {
            return Err(fmt_err("bad PLIN magic"));
        }
        let version = u32::from_le_bytes(head[8..12].try_into().unwrap());
        let reserved = u32::from_le_bytes(head[12..16].try_into().unwrap());
        if version != 1 || reserved != 0 {
            return Err(fmt_err(format!(
                "unsupported PLIN version/reserved: {version}/{reserved}"
            )));
        }
        Ok(Self { reader })
    }

    pub fn next_record(&mut self) -> Result<Option<PlinRecord>, PreprocessError> {
        let mut h = [0u8; 24];
        let mut filled = 0usize;
        while filled < h.len() {
            let n = match self.reader.read(&mut h[filled..]) {
                Ok(n) => n,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e.into()),
            };
            if n == 0 {
                if filled == 0 {
                    return Ok(None);
                }
                return Err(fmt_err("truncated PLIN record header"));
            }
            filled += n;
        }
        let kind = h[0];
        if !(PLIN_KIND_IMU..=PLIN_KIND_LIVOX).contains(&kind) || h[1] != 0 || h[2] != 0 || h[3] != 0
        {
            return Err(fmt_err(format!("bad PLIN record kind/reserved: {kind}")));
        }
        let u32_at = |off: usize| u32::from_le_bytes(h[off..off + 4].try_into().unwrap());
        let bag_sec = u32_at(4);
        let bag_nsec = u32_at(8);
        let stamp_sec = u32_at(12);
        let stamp_nsec = u32_at(16);
        let payload_len = u32_at(20) as usize;
        let mut payload = vec![0u8; payload_len];
        self.reader
            .read_exact(&mut payload)
            .map_err(|_| fmt_err("truncated PLIN payload"))?;
        Ok(Some(PlinRecord {
            kind,
            bag_sec,
            bag_nsec,
            stamp_sec,
            stamp_nsec,
            payload,
        }))
    }
}

struct Cursor<'a> {
    buf: &'a [u8],
    off: usize,
}

impl<'a> Cursor<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, off: 0 }
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], PreprocessError> {
        let end = self
            .off
            .checked_add(n)
            .ok_or_else(|| fmt_err("cursor overflow"))?;
        if end > self.buf.len() {
            return Err(fmt_err("truncated ROS1 payload"));
        }
        let out = &self.buf[self.off..end];
        self.off = end;
        Ok(out)
    }

    fn u8(&mut self) -> Result<u8, PreprocessError> {
        Ok(self.take(1)?[0])
    }

    fn bool_u8(&mut self) -> Result<bool, PreprocessError> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            v => Err(fmt_err(format!("invalid ROS1 bool: {v}"))),
        }
    }

    fn u32(&mut self) -> Result<u32, PreprocessError> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn u64(&mut self) -> Result<u64, PreprocessError> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, PreprocessError> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn vec3(&mut self) -> Result<Vec3, PreprocessError> {
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }

    fn string(&mut self) -> Result<&'a str, PreprocessError> {
        let n = self.u32()? as usize;
        let raw = self.take(n)?;
        std::str::from_utf8(raw).map_err(|_| fmt_err("invalid UTF-8 in ROS1 string"))
    }

    fn header(&mut self) -> Result<RosStamp, PreprocessError> {
        let _seq = self.u32()?;
        let sec = self.u32()?;
        let nsec = self.u32()?;
        let _frame_id = self.string()?;
        Ok(RosStamp { sec, nsec })
    }

    fn finish(&self) -> Result<(), PreprocessError> {
        let rem = self.buf.len() - self.off;
        if rem != 0 {
            return Err(fmt_err(format!("payload has {rem} trailing bytes")));
        }
        Ok(())
    }
}

fn check_record(rec: &PlinRecord, want_kind: u8) -> Result<(), PreprocessError> {
    if rec.kind != want_kind {
        return Err(fmt_err(format!(
            "record kind {}, expected {want_kind}",
            rec.kind
        )));
    }
    Ok(())
}

fn check_stamp(rec: &PlinRecord, stamp: RosStamp) -> Result<(), PreprocessError> {
    if stamp.sec != rec.stamp_sec || stamp.nsec != rec.stamp_nsec {
        return Err(fmt_err("record stamp differs from payload header"));
    }
    Ok(())
}

pub fn decode_imu(rec: &PlinRecord) -> Result<DecodedImu, PreprocessError> {
    check_record(rec, PLIN_KIND_IMU)?;
    let mut c = Cursor::new(&rec.payload);
    let stamp = c.header()?;
    let _orientation = c.take(32)?;
    let _orientation_cov = c.take(72)?;
    let angular_velocity = c.vec3()?;
    let _angular_cov = c.take(72)?;
    let linear_acceleration = c.vec3()?;
    let _linear_cov = c.take(72)?;
    c.finish()?;
    check_stamp(rec, stamp)?;
    Ok(DecodedImu {
        stamp,
        angular_velocity,
        linear_acceleration,
    })
}

pub fn decode_custom_msg(rec: &PlinRecord) -> Result<DecodedCustomMsg, PreprocessError> {
    check_record(rec, PLIN_KIND_LIVOX)?;
    let mut c = Cursor::new(&rec.payload);
    let stamp = c.header()?;
    let timebase = c.u64()?;
    let point_num = c.u32()?;
    let lidar_id = c.u8()?;
    let _rsvd = c.take(3)?;
    let count = c.u32()? as usize;
    let raw_points = c.take(
        count
            .checked_mul(19)
            .ok_or_else(|| fmt_err("custom msg points size overflow"))?,
    )?;
    c.finish()?;
    check_stamp(rec, stamp)?;
    let mut points = Vec::with_capacity(count);
    for chunk in raw_points.as_chunks::<19>().0 {
        points.push(AviaPoint {
            offset_time: u32::from_le_bytes(chunk[0..4].try_into().unwrap()),
            x: f32::from_le_bytes(chunk[4..8].try_into().unwrap()),
            y: f32::from_le_bytes(chunk[8..12].try_into().unwrap()),
            z: f32::from_le_bytes(chunk[12..16].try_into().unwrap()),
            reflectivity: chunk[16],
            tag: chunk[17],
            line: chunk[18],
        });
    }
    Ok(DecodedCustomMsg {
        stamp,
        timebase,
        point_num,
        lidar_id,
        points,
    })
}

pub fn decode_pointcloud2_ouster(rec: &PlinRecord) -> Result<DecodedOusterCloud, PreprocessError> {
    check_record(rec, PLIN_KIND_POINTCLOUD2)?;
    let mut c = Cursor::new(&rec.payload);
    let stamp = c.header()?;
    let height = c.u32()? as usize;
    let width = c.u32()? as usize;
    let n_fields = c.u32()? as usize;

    let mut off_x = None;
    let mut off_y = None;
    let mut off_z = None;
    let mut off_i = None;
    let mut off_t = None;
    for _ in 0..n_fields {
        let name = c.string()?;
        let offset = c.u32()? as usize;
        let datatype = c.u8()?;
        let count = c.u32()?;
        let set_field = |slot: &mut Option<usize>, expected_type: u8, label: &str| {
            if slot.is_some() {
                return Err(fmt_err(format!("duplicate PointField '{label}'")));
            }
            if datatype != expected_type || count != 1 {
                return Err(fmt_err(format!(
                    "PointField '{label}' has datatype={datatype} count={count}, expected {expected_type}/1"
                )));
            }
            *slot = Some(offset);
            Ok(())
        };
        match name {
            "x" => set_field(&mut off_x, POINTFIELD_FLOAT32, "x")?,
            "y" => set_field(&mut off_y, POINTFIELD_FLOAT32, "y")?,
            "z" => set_field(&mut off_z, POINTFIELD_FLOAT32, "z")?,
            "intensity" => set_field(&mut off_i, POINTFIELD_FLOAT32, "intensity")?,
            "t" => set_field(&mut off_t, POINTFIELD_UINT32, "t")?,
            _ => {}
        }
    }

    let is_bigendian = c.bool_u8()?;
    if is_bigendian {
        return Err(fmt_err("big-endian PointCloud2 is out of scope"));
    }
    let point_step = c.u32()? as usize;
    let row_step = c.u32()? as usize;
    let data_len = c.u32()? as usize;
    let data = c.take(data_len)?;
    let is_dense = c.bool_u8()?;
    c.finish()?;
    check_stamp(rec, stamp)?;

    let ox = off_x.ok_or_else(|| fmt_err("missing PointField 'x'"))?;
    let oy = off_y.ok_or_else(|| fmt_err("missing PointField 'y'"))?;
    let oz = off_z.ok_or_else(|| fmt_err("missing PointField 'z'"))?;
    let oi = off_i.ok_or_else(|| fmt_err("missing PointField 'intensity'"))?;
    let ot = off_t.ok_or_else(|| fmt_err("missing PointField 't'"))?;
    for (label, off) in [
        ("x", ox),
        ("y", oy),
        ("z", oz),
        ("intensity", oi),
        ("t", ot),
    ] {
        if off.checked_add(4).is_none_or(|end| end > point_step) {
            return Err(fmt_err(format!(
                "PointField '{label}' offset {off}+4 exceeds point_step {point_step}"
            )));
        }
    }
    let min_row_step = width
        .checked_mul(point_step)
        .ok_or_else(|| fmt_err("PointCloud2 row size overflow"))?;
    if row_step < min_row_step {
        return Err(fmt_err(
            "PointCloud2 row_step smaller than width * point_step",
        ));
    }
    let total_points = height
        .checked_mul(width)
        .ok_or_else(|| fmt_err("PointCloud2 dimensions overflow"))?;
    if total_points == 0 {
        return Ok(DecodedOusterCloud {
            stamp,
            is_dense,
            points: Vec::new(),
        });
    }
    let required_bytes = (height - 1)
        .checked_mul(row_step)
        .and_then(|o| o.checked_add(min_row_step))
        .ok_or_else(|| fmt_err("PointCloud2 data size overflow"))?;
    if required_bytes > data.len() {
        return Err(fmt_err("PointCloud2 data shorter than height/row_step"));
    }
    let mut points = Vec::with_capacity(total_points);
    for row in 0..height {
        let row_base = row
            .checked_mul(row_step)
            .ok_or_else(|| fmt_err("PointCloud2 row offset overflow"))?;
        for col in 0..width {
            let base = row_base
                .checked_add(col * point_step)
                .ok_or_else(|| fmt_err("PointCloud2 point offset overflow"))?;
            let end = base
                .checked_add(point_step)
                .ok_or_else(|| fmt_err("PointCloud2 point end overflow"))?;
            if end > data.len() {
                return Err(fmt_err("PointCloud2 data shorter than height/row_step"));
            }
            let p = &data[base..end];
            let f32_at = |o: usize| f32::from_le_bytes(p[o..o + 4].try_into().unwrap());
            let u32_at = |o: usize| u32::from_le_bytes(p[o..o + 4].try_into().unwrap());
            points.push(OusterPoint {
                x: f32_at(ox),
                y: f32_at(oy),
                z: f32_at(oz),
                intensity: f32_at(oi),
                t: u32_at(ot),
                ..OusterPoint::default()
            });
        }
    }
    Ok(DecodedOusterCloud {
        stamp,
        is_dense,
        points,
    })
}
