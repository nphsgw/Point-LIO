//! Stream a B PLTRACE v6 full trace and replay stages S2a, S2b, S3a, S3b in Rust.
#![deny(unsafe_code)]

use pointlio_preprocess::{
    golden::{COMPONENTS, RawRecord, encode},
    imu::{ImuProcess, init_attitude},
    lidar::{LidarPreprocessOutput, preprocess_avia, preprocess_ouster},
    plin::{
        PLIN_KIND_IMU, PLIN_KIND_LIVOX, PLIN_KIND_POINTCLOUD2, PlinReader, PlinRecord,
        decode_custom_msg, decode_imu, decode_pointcloud2_ouster,
    },
    types::{ImuSample, Point5, Vec3},
    voxel::downsample_frame,
};
use std::{
    collections::{HashMap, VecDeque},
    env,
    fs::{self, File},
    io::{BufReader, Read, Seek, Write},
    path::{Path, PathBuf},
    process::ExitCode,
};

const TRACE_MAGIC: &[u8; 8] = b"PLTRACE\0";
const TRACE_VERSION: u32 = 6;
const MAX_HEADER_STR_LEN: usize = 65_536;
const NONE: u32 = u32::MAX;

const XX_P1: u64 = 11_400_714_785_074_694_791;
const XX_P2: u64 = 14_029_467_366_897_019_727;
const XX_P3: u64 = 1_609_587_929_392_839_161;
const XX_P4: u64 = 9_650_029_242_287_828_579;
const XX_P5: u64 = 2_870_177_450_012_600_261;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StubStage {
    S2a,
    S2b,
    S3a,
    S3b,
}

fn xx_round(acc: u64, input: u64) -> u64 {
    acc.wrapping_add(input.wrapping_mul(XX_P2))
        .rotate_left(31)
        .wrapping_mul(XX_P1)
}

fn xxhash64(data: &[u8]) -> u64 {
    let mut pos = 0usize;
    let mut h: u64;
    if data.len() >= 32 {
        let mut v1 = XX_P1.wrapping_add(XX_P2);
        let mut v2 = XX_P2;
        let mut v3 = 0u64;
        let mut v4 = 0u64.wrapping_sub(XX_P1);
        while pos + 32 <= data.len() {
            v1 = xx_round(
                v1,
                u64::from_le_bytes(data[pos..pos + 8].try_into().unwrap()),
            );
            v2 = xx_round(
                v2,
                u64::from_le_bytes(data[pos + 8..pos + 16].try_into().unwrap()),
            );
            v3 = xx_round(
                v3,
                u64::from_le_bytes(data[pos + 16..pos + 24].try_into().unwrap()),
            );
            v4 = xx_round(
                v4,
                u64::from_le_bytes(data[pos + 24..pos + 32].try_into().unwrap()),
            );
            pos += 32;
        }
        h = v1
            .rotate_left(1)
            .wrapping_add(v2.rotate_left(7))
            .wrapping_add(v3.rotate_left(12))
            .wrapping_add(v4.rotate_left(18));
        for v in [v1, v2, v3, v4] {
            h = (h ^ xx_round(0, v)).wrapping_mul(XX_P1).wrapping_add(XX_P4);
        }
    } else {
        h = XX_P5;
    }
    h = h.wrapping_add(data.len() as u64);
    while pos + 8 <= data.len() {
        let lane = u64::from_le_bytes(data[pos..pos + 8].try_into().unwrap());
        h = (h ^ xx_round(0, lane))
            .rotate_left(27)
            .wrapping_mul(XX_P1)
            .wrapping_add(XX_P4);
        pos += 8;
    }
    if pos + 4 <= data.len() {
        let lane = u32::from_le_bytes(data[pos..pos + 4].try_into().unwrap()) as u64;
        h = (h ^ lane.wrapping_mul(XX_P1))
            .rotate_left(23)
            .wrapping_mul(XX_P2)
            .wrapping_add(XX_P3);
        pos += 4;
    }
    while pos < data.len() {
        h = (h ^ (data[pos] as u64).wrapping_mul(XX_P5))
            .rotate_left(11)
            .wrapping_mul(XX_P1);
        pos += 1;
    }
    h ^= h >> 33;
    h = h.wrapping_mul(XX_P2);
    h ^= h >> 29;
    h = h.wrapping_mul(XX_P3);
    h ^ (h >> 32)
}

struct Config {
    plin: PathBuf,
    trace: PathBuf,
    out: PathBuf,
    lidar_type: i32,
    scan_line: i32,
    time_unit: i32,
    blind: f64,
    det_range: f64,
    point_filter_num: i32,
    leaf_size: f32,
    stub: Option<StubStage>,
}

fn parse_args() -> Result<Config, String> {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut plin = None;
    let mut trace = None;
    let mut out = None;
    let mut lidar_type = None;
    let mut scan_line = None;
    let mut time_unit = None;
    let mut blind = None;
    let mut det_range = None;
    let mut point_filter_num = None;
    let mut leaf_size = None;
    let mut stub = None;

    let mut i = 0;
    while i < args.len() {
        let flag = args[i].as_str();
        let val = args
            .get(i + 1)
            .ok_or_else(|| format!("missing value for {flag}"))?;
        match flag {
            "--plin" => plin = Some(PathBuf::from(val)),
            "--trace" => trace = Some(PathBuf::from(val)),
            "--out" => out = Some(PathBuf::from(val)),
            "--lidar-type" => lidar_type = Some(val.parse().map_err(|e| format!("{flag}: {e}"))?),
            "--scan-line" => scan_line = Some(val.parse().map_err(|e| format!("{flag}: {e}"))?),
            "--time-unit" => time_unit = Some(val.parse().map_err(|e| format!("{flag}: {e}"))?),
            "--blind" => blind = Some(val.parse().map_err(|e| format!("{flag}: {e}"))?),
            "--det-range" => det_range = Some(val.parse().map_err(|e| format!("{flag}: {e}"))?),
            "--point-filter-num" => {
                point_filter_num = Some(val.parse().map_err(|e| format!("{flag}: {e}"))?)
            }
            "--leaf-size" => leaf_size = Some(val.parse().map_err(|e| format!("{flag}: {e}"))?),
            "--stub" => {
                stub = Some(match val.as_str() {
                    "s2a" => StubStage::S2a,
                    "s2b" => StubStage::S2b,
                    "s3a" => StubStage::S3a,
                    "s3b" => StubStage::S3b,
                    _ => {
                        return Err(format!(
                            "unsupported --stub value: {val} (expected s2a|s2b|s3a|s3b)"
                        ));
                    }
                });
            }
            _ => return Err(format!("unknown flag: {flag}")),
        }
        i += 2;
    }

    Ok(Config {
        plin: plin.ok_or("--plin required")?,
        trace: trace.ok_or("--trace required")?,
        out: out.ok_or("--out required")?,
        lidar_type: lidar_type.ok_or("--lidar-type required")?,
        scan_line: scan_line.ok_or("--scan-line required")?,
        time_unit: time_unit.ok_or("--time-unit required")?,
        blind: blind.ok_or("--blind required")?,
        det_range: det_range.ok_or("--det-range required")?,
        point_filter_num: point_filter_num.ok_or("--point-filter-num required")?,
        leaf_size: leaf_size.ok_or("--leaf-size required")?,
        stub,
    })
}

struct BytesReader<'a> {
    buf: &'a [u8],
    off: usize,
}

impl<'a> BytesReader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, off: 0 }
    }

    fn remaining(&self) -> usize {
        self.buf.len() - self.off
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        let end = self
            .off
            .checked_add(n)
            .ok_or_else(|| "offset overflow".to_string())?;
        if end > self.buf.len() {
            return Err("truncated trace payload".into());
        }
        let s = &self.buf[self.off..end];
        self.off = end;
        Ok(s)
    }

    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }

    fn bool_u8(&mut self) -> Result<bool, String> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            v => Err(format!("invalid bool: {v}")),
        }
    }

    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn i32(&mut self) -> Result<i32, String> {
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn u64(&mut self) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn vec3(&mut self) -> Result<Vec3, String> {
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }

    fn finish(&self) -> Result<(), String> {
        if self.off != self.buf.len() {
            return Err(format!("surplus payload bytes: {}", self.remaining()));
        }
        Ok(())
    }
}

fn remaining_bytes(r: &mut BufReader<File>, file_len: u64) -> Result<u64, String> {
    let pos = r.stream_position().map_err(|e| e.to_string())?;
    Ok(file_len.saturating_sub(pos))
}

fn read_trace_string(r: &mut BufReader<File>, file_len: u64) -> Result<String, String> {
    let mut len_b = [0u8; 4];
    r.read_exact(&mut len_b).map_err(|e| e.to_string())?;
    let n = u32::from_le_bytes(len_b) as usize;
    if n > MAX_HEADER_STR_LEN || (n as u64) > remaining_bytes(r, file_len)? {
        return Err(format!("invalid trace header string length: {n}"));
    }
    let mut buf = vec![0u8; n];
    r.read_exact(&mut buf).map_err(|e| e.to_string())?;
    String::from_utf8(buf).map_err(|e| e.to_string())
}

fn read_trace_header(r: &mut BufReader<File>, file_len: u64) -> Result<(), String> {
    let mut magic = [0u8; 8];
    r.read_exact(&mut magic).map_err(|e| e.to_string())?;
    if &magic != TRACE_MAGIC {
        return Err("bad PLTRACE magic".into());
    }
    let mut ver_b = [0u8; 4];
    r.read_exact(&mut ver_b).map_err(|e| e.to_string())?;
    if u32::from_le_bytes(ver_b) != TRACE_VERSION {
        return Err("unsupported PLTRACE version".into());
    }
    let mut mv = [0u8; 2];
    r.read_exact(&mut mv).map_err(|e| e.to_string())?;
    if mv[0] != 0 {
        return Err("replay requires full trace (mode=0)".into());
    }
    if mv[1] != 0 {
        return Err("replay requires B trace (writer=0)".into());
    }
    let _commit = read_trace_string(r, file_len)?;
    let mut dirty = [0u8; 1];
    r.read_exact(&mut dirty).map_err(|e| e.to_string())?;
    if dirty[0] > 1 {
        return Err(format!("invalid dirty flag: {}", dirty[0]));
    }
    for _ in 0..5 {
        let _s = read_trace_string(r, file_len)?;
    }
    let mut tail = [0u8; 32 + 32 + 4 + 4];
    r.read_exact(&mut tail).map_err(|e| e.to_string())?;
    Ok(())
}

fn check_stage_kind(stage: u8, kind: u8) -> Result<(), String> {
    let ok = match stage {
        1 | 2 | 14 => kind == 3,
        3 => kind == 2,
        4..=13 | 15 => kind == 1 || kind == 2,
        _ => false,
    };
    if !ok {
        return Err(format!(
            "invalid trace stage/kind: stage={stage}, kind={kind}"
        ));
    }
    Ok(())
}

struct PlinCursor {
    reader: PlinReader<BufReader<File>>,
    next_rec: u32,
    current: Option<(u32, PlinRecord)>,
}

impl PlinCursor {
    fn open(path: &Path) -> Result<Self, String> {
        let file = File::open(path).map_err(|e| e.to_string())?;
        let reader = PlinReader::new(BufReader::new(file)).map_err(|e| e.to_string())?;
        Ok(Self {
            reader,
            next_rec: 0,
            current: None,
        })
    }

    fn get(&mut self, target: u32) -> Result<&PlinRecord, String> {
        if let Some((idx, _)) = &self.current
            && *idx > target
        {
            return Err(format!("requested PLIN rec {target} after {idx}"));
        }
        loop {
            if let Some((idx, _)) = &self.current
                && *idx == target
            {
                return Ok(&self.current.as_ref().unwrap().1);
            }
            let rec = self
                .reader
                .next_record()
                .map_err(|e| e.to_string())?
                .ok_or_else(|| format!("PLIN ended before rec {target}"))?;
            let idx = self.next_rec;
            self.next_rec = self
                .next_rec
                .checked_add(1)
                .ok_or_else(|| "PLIN rec overflow".to_string())?;
            self.current = Some((idx, rec));
        }
    }
}

fn push_point5(out: &mut Vec<u8>, p: &Point5) {
    out.extend_from_slice(&p.x.to_le_bytes());
    out.extend_from_slice(&p.y.to_le_bytes());
    out.extend_from_slice(&p.z.to_le_bytes());
    out.extend_from_slice(&p.intensity.to_le_bytes());
    out.extend_from_slice(&p.curvature.to_le_bytes());
}

fn points_bytes(points: &[Point5]) -> Vec<u8> {
    let mut out = Vec::with_capacity(points.len() * 20);
    for p in points {
        push_point5(&mut out, p);
    }
    out
}

fn check_points_finite(points: &[Point5], ctx: &str) -> Result<(), String> {
    for (i, p) in points.iter().enumerate() {
        if !p.x.is_finite()
            || !p.y.is_finite()
            || !p.z.is_finite()
            || !p.intensity.is_finite()
            || !p.curvature.is_finite()
        {
            return Err(format!("{ctx}: non-finite point at {i}"));
        }
    }
    Ok(())
}

fn push_vec3(out: &mut Vec<u8>, v: &Vec3) {
    for x in v {
        out.extend_from_slice(&x.to_le_bytes());
    }
}

fn write_plpreg(dir: &Path, comp_name: &str, records: &[RawRecord]) -> Result<(), String> {
    let comp = COMPONENTS
        .iter()
        .copied()
        .find(|c| c.name == comp_name)
        .ok_or_else(|| format!("unknown component {comp_name}"))?;
    let bytes = encode(records, comp).map_err(|e| e.to_string())?;
    let path = dir.join(format!("{comp_name}.bin"));
    let mut file = File::create(&path).map_err(|e| e.to_string())?;
    file.write_all(&bytes).map_err(|e| e.to_string())?;
    Ok(())
}

fn run() -> Result<(), String> {
    // Self-check pure Rust xxHash64 against the canonical empty reference vector.
    assert_eq!(xxhash64(b""), 0xef46_db37_51d8_e999);

    let cfg = parse_args()?;
    if cfg.lidar_type != 1 && cfg.lidar_type != 3 {
        return Err(format!("unsupported lidar_type: {}", cfg.lidar_type));
    }

    let mut plin = PlinCursor::open(&cfg.plin)?;
    let trace_file = File::open(&cfg.trace).map_err(|e| e.to_string())?;
    let file_len = trace_file.metadata().map_err(|e| e.to_string())?.len();
    let mut trace = BufReader::with_capacity(1 << 20, trace_file);
    read_trace_header(&mut trace, file_len)?;

    let mut accepted_imus: HashMap<u32, ImuSample> = HashMap::new();
    let mut pending_lidar: VecDeque<(u32, Vec<Point5>)> = VecDeque::new();
    let mut frame_lidar: Option<Vec<Point5>> = None;
    let mut needs_init = false;
    let mut pending_pair: Option<(u8, u32)> = None;
    let mut pending_s2b_n: Option<usize> = None;
    let mut pending_s3a_in: Option<Vec<u8>> = None;
    let mut pending_s3b_in: Option<(Vec<u8>, [u8; 336], u64)> = None;

    let mut s3a_base = Vec::new();
    let mut s3a_cand = Vec::new();
    let mut s3b_base = Vec::new();
    let mut s3b_cand = Vec::new();

    let mut count_s1a_imu = 0usize;
    let mut count_s2a = 0usize;
    let mut count_s2b = 0usize;
    let mut count_s3a = 0usize;
    let mut count_s3b = 0usize;
    let mut expected_call = 0u32;

    loop {
        let mut hdr = [0u8; 18];
        match trace.read_exact(&mut hdr) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::UnexpectedEof => {
                return Err("missing terminal trace record".into());
            }
            Err(e) => return Err(e.to_string()),
        }
        let stage = hdr[0];
        let kind = hdr[1];
        let call = u32::from_le_bytes(hdr[2..6].try_into().unwrap());
        let frame = u32::from_le_bytes(hdr[6..10].try_into().unwrap());
        let group = u32::from_le_bytes(hdr[10..14].try_into().unwrap());
        let size = u32::from_le_bytes(hdr[14..18].try_into().unwrap()) as usize;
        if call != expected_call || call == NONE {
            return Err(format!(
                "non-contiguous call: expected {expected_call}, got {call}"
            ));
        }

        if stage == 255 {
            if kind != 3 || frame != NONE || group != NONE || size != 5 {
                return Err(format!(
                    "invalid terminal framing: kind={kind}, frame={frame}, group={group}, size={size}"
                ));
            }
            let mut term = [0u8; 5];
            trace.read_exact(&mut term).map_err(|e| e.to_string())?;
            let reason = term[0];
            let count = u32::from_le_bytes(term[1..5].try_into().unwrap());
            if reason != 0 || count != expected_call {
                return Err(format!(
                    "abnormal trace termination: reason={reason}, count={count}"
                ));
            }
            let mut trailing = [0u8; 1];
            if trace.read(&mut trailing).map_err(|e| e.to_string())? != 0 {
                return Err("surplus bytes after terminal trace record".into());
            }
            break;
        }
        check_stage_kind(stage, kind)?;
        expected_call = expected_call
            .checked_add(1)
            .ok_or_else(|| "trace call overflow".to_string())?;

        // Ensure any open IN record for S2b/S3a/S3b is immediately matched by its OUT.
        if let Some((open_stage, open_frame)) = pending_pair
            && (stage != open_stage || kind != 2 || frame != open_frame)
        {
            return Err(format!(
                "call={call}: expected OUT for stage={open_stage} frame={open_frame}, got stage={stage} kind={kind} frame={frame}"
            ));
        }

        if stage > 6 {
            let rem = remaining_bytes(&mut trace, file_len)?;
            if (size as u64) > rem {
                return Err(format!(
                    "call={call} stage={stage}: payload size {size} exceeds remaining {rem}"
                ));
            }
            trace
                .seek_relative(size as i64)
                .map_err(|e| e.to_string())?;
            continue;
        }

        let rem = remaining_bytes(&mut trace, file_len)?;
        if (size as u64) > rem {
            return Err(format!(
                "call={call} stage={stage}: payload size {size} exceeds remaining {rem}"
            ));
        }
        let mut payload = vec![0u8; size];
        trace.read_exact(&mut payload).map_err(|e| e.to_string())?;
        let mut r = BytesReader::new(&payload);

        match (stage, kind) {
            (1, 3) => {
                let rec_id = r.u32()?;
                let typ = r.u8()?;
                let result = r.u8()?;
                if typ == 0 && result == 0 {
                    let _sec = r.u32()?;
                    let _nsec = r.u32()?;
                    let b_ang = r.take(24)?;
                    let b_acc = r.take(24)?;
                    r.finish()?;
                    let plin_rec = plin.get(rec_id)?;
                    if plin_rec.kind != PLIN_KIND_IMU {
                        return Err(format!("S1a IMU rec={rec_id}: PLIN kind mismatch"));
                    }
                    let decoded = decode_imu(plin_rec).map_err(|e| e.to_string())?;
                    let mut c_ang = Vec::with_capacity(24);
                    push_vec3(&mut c_ang, &decoded.angular_velocity);
                    let mut c_acc = Vec::with_capacity(24);
                    push_vec3(&mut c_acc, &decoded.linear_acceleration);
                    if c_ang != b_ang || c_acc != b_acc {
                        return Err(format!("S1a IMU rec={rec_id}: angular/acc bits differ"));
                    }
                    accepted_imus.insert(
                        rec_id,
                        ImuSample {
                            angular_velocity: decoded.angular_velocity,
                            linear_acceleration: decoded.linear_acceleration,
                        },
                    );
                    count_s1a_imu += 1;
                }
            }
            (2, 3) => {
                let lidar_rec = r.u32()?;
                let _trigger = r.u32()?;
                let _begin = r.f64()?;
                let _end = r.f64()?;
                let need_init = r.bool_u8()?;
                let _first = r.bool_u8()?;
                needs_init = need_init;
                let (front_rec, cloud) = pending_lidar
                    .pop_front()
                    .ok_or_else(|| format!("S1b frame={frame}: empty pending_lidar"))?;
                if front_rec != lidar_rec {
                    return Err(format!(
                        "S1b frame={frame}: lidar_rec={lidar_rec} != pending={front_rec}"
                    ));
                }
                frame_lidar = Some(cloud);
            }
            (3, 2) => {
                let rec_id = r.u32()?;
                let b_n = r.u32()? as usize;
                let b_rest = &payload[4..];
                let plin_rec = plin.get(rec_id)?;
                let out = if cfg.stub == Some(StubStage::S2a) {
                    LidarPreprocessOutput::default()
                } else if cfg.lidar_type == 1 {
                    if plin_rec.kind != PLIN_KIND_LIVOX {
                        return Err(format!("S2a rec={rec_id}: expected CustomMsg"));
                    }
                    let msg = decode_custom_msg(plin_rec).map_err(|e| e.to_string())?;
                    preprocess_avia(
                        msg.point_num as usize,
                        &msg.points,
                        cfg.scan_line,
                        cfg.point_filter_num,
                        cfg.blind,
                        cfg.det_range,
                    )
                    .map_err(|e| e.to_string())?
                } else {
                    if plin_rec.kind != PLIN_KIND_POINTCLOUD2 {
                        return Err(format!("S2a rec={rec_id}: expected PointCloud2"));
                    }
                    let msg = decode_pointcloud2_ouster(plin_rec).map_err(|e| e.to_string())?;
                    preprocess_ouster(
                        &msg.points,
                        cfg.point_filter_num,
                        cfg.time_unit,
                        cfg.blind,
                        cfg.det_range,
                    )
                    .map_err(|e| e.to_string())?
                };
                check_points_finite(&out.points, &format!("S2a rec={rec_id}"))?;
                let mut c_bytes = Vec::with_capacity(4 + out.points.len() * 24);
                c_bytes.extend_from_slice(&(out.points.len() as u32).to_le_bytes());
                for p in &out.points {
                    push_point5(&mut c_bytes, p);
                }
                for idx in &out.source_indices {
                    c_bytes.extend_from_slice(&idx.to_le_bytes());
                }
                if c_bytes != b_rest {
                    return Err(format!(
                        "S2a rec={rec_id}: mismatch (b_n={b_n}, c_n={}, b_len={}, c_len={})",
                        out.points.len(),
                        b_rest.len(),
                        c_bytes.len()
                    ));
                }
                if !out.points.is_empty() {
                    pending_lidar.push_back((rec_id, out.points));
                }
                count_s2a += 1;
            }
            (4, 1) => {
                let b_n = r.u32()? as usize;
                let b_hash = r.u64()?;
                r.finish()?;
                let input = if needs_init {
                    Vec::new()
                } else {
                    frame_lidar
                        .take()
                        .ok_or_else(|| format!("S2b IN frame={frame}: missing frame_lidar"))?
                };
                if input.len() != b_n {
                    return Err(format!(
                        "S2b IN frame={frame}: n mismatch (b={b_n}, c={})",
                        input.len()
                    ));
                }
                let raw = points_bytes(&input);
                let c_hash = xxhash64(&raw);
                if c_hash != b_hash {
                    return Err(format!(
                        "S2b IN frame={frame}: hash mismatch (b={b_hash:#x}, c={c_hash:#x})"
                    ));
                }
                frame_lidar = Some(input);
                pending_s2b_n = Some(b_n);
                pending_pair = Some((4, frame));
            }
            (4, 2) => {
                pending_pair = None;
                let _n_in = pending_s2b_n
                    .take()
                    .ok_or_else(|| format!("S2b OUT frame={frame}: missing S2b IN"))?;
                let input = frame_lidar
                    .take()
                    .ok_or_else(|| format!("S2b OUT frame={frame}: missing input cloud"))?;
                let res = downsample_frame(&input, cfg.leaf_size);
                check_points_finite(&res.points, &format!("S2b OUT frame={frame}"))?;
                let mut c_bytes = Vec::new();
                if cfg.stub == Some(StubStage::S2b) {
                    c_bytes.extend_from_slice(&0u32.to_le_bytes());
                    c_bytes.extend_from_slice(&1u32.to_le_bytes());
                    c_bytes.extend_from_slice(&1u32.to_le_bytes());
                    c_bytes.resize(c_bytes.len() + input.len() * 4, 0xff);
                } else {
                    c_bytes.extend_from_slice(&(res.points.len() as u32).to_le_bytes());
                    for p in &res.points {
                        push_point5(&mut c_bytes, p);
                    }
                    c_bytes.extend_from_slice(&(res.time_seq.len() as u32).to_le_bytes());
                    for g in &res.time_seq {
                        c_bytes.extend_from_slice(&g.to_le_bytes());
                    }
                    for a in &res.assignment {
                        c_bytes.extend_from_slice(&a.to_le_bytes());
                    }
                }
                if c_bytes != payload {
                    return Err(format!(
                        "S2b OUT frame={frame}: mismatch (b_len={}, c_len={})",
                        payload.len(),
                        c_bytes.len()
                    ));
                }
                count_s2b += 1;
            }
            (5, 1) => {
                let first = r.bool_u8()?;
                let iter_num = r.i32()?;
                let mean_acc = r.vec3()?;
                let mean_gyr = r.vec3()?;
                let m = r.u32()? as usize;
                if iter_num <= 0
                    || m == 0
                    || m != r.remaining() / 4
                    || !r.remaining().is_multiple_of(4)
                    || (!first && i64::from(iter_num) + (m as i64) > i64::from(i32::MAX))
                {
                    return Err(format!(
                        "S3a IN frame={frame}: invalid counts (first={first}, iter_num={iter_num}, m={m})"
                    ));
                }
                let mut imus = Vec::with_capacity(m);
                for _ in 0..m {
                    let rec_id = r.u32()?;
                    let sample = *accepted_imus
                        .get(&rec_id)
                        .ok_or_else(|| format!("S3a IN frame={frame}: missing IMU rec={rec_id}"))?;
                    imus.push(sample);
                }
                r.finish()?;
                let mut proc = ImuProcess::new();
                proc.imu_en = true;
                proc.imu_need_init = true;
                proc.restore_initialization(first, iter_num, mean_acc, mean_gyr);
                let _ = proc.process(&imus, &[]);
                needs_init = proc.imu_need_init;

                let mut in_bytes = Vec::new();
                in_bytes.push(u8::from(first));
                in_bytes.extend_from_slice(&iter_num.to_le_bytes());
                push_vec3(&mut in_bytes, &mean_acc);
                push_vec3(&mut in_bytes, &mean_gyr);
                in_bytes.extend_from_slice(&(m as u32).to_le_bytes());
                for s in &imus {
                    push_vec3(&mut in_bytes, &s.angular_velocity);
                    push_vec3(&mut in_bytes, &s.linear_acceleration);
                }
                let mut out_bytes = Vec::with_capacity(54);
                if cfg.stub == Some(StubStage::S3a) {
                    out_bytes.resize(54, 0);
                } else {
                    push_vec3(&mut out_bytes, &proc.mean_acc);
                    push_vec3(&mut out_bytes, &proc.mean_gyr);
                    out_bytes.push(u8::from(proc.b_first_frame));
                    out_bytes.extend_from_slice(&proc.init_iter_num.to_le_bytes());
                    out_bytes.push(u8::from(proc.imu_need_init));
                }
                s3a_cand.push(RawRecord {
                    input: in_bytes.clone(),
                    output: out_bytes,
                });
                pending_s3a_in = Some(in_bytes);
                pending_pair = Some((5, frame));
            }
            (5, 2) => {
                pending_pair = None;
                if payload.len() != 54 {
                    return Err(format!("S3a OUT frame={frame}: bad len {}", payload.len()));
                }
                let in_bytes = pending_s3a_in
                    .take()
                    .ok_or_else(|| format!("S3a OUT frame={frame}: missing S3a IN"))?;
                needs_init = payload[53] != 0;
                s3a_base.push(RawRecord {
                    input: in_bytes,
                    output: payload,
                });
                count_s3a += 1;
            }
            (6, 1) => {
                let mean_acc = r.vec3()?;
                let g_norm = r.f64()?;
                let state_slice = r.take(336)?;
                let mut state_bytes = [0u8; 336];
                state_bytes.copy_from_slice(state_slice);
                let cov_hash = r.u64()?;
                r.finish()?;
                let read_f64 =
                    |off: usize| f64::from_le_bytes(state_bytes[off..off + 8].try_into().unwrap());
                let gravity = [read_f64(264), read_f64(272), read_f64(280)];
                let mut in_bytes = Vec::with_capacity(56);
                push_vec3(&mut in_bytes, &mean_acc);
                push_vec3(&mut in_bytes, &gravity);
                in_bytes.extend_from_slice(&g_norm.to_le_bytes());

                let mut out_bytes = Vec::with_capacity(97);
                if cfg.stub == Some(StubStage::S3b) {
                    out_bytes.push(0);
                    for rr in 0..3 {
                        for cc in 0..3 {
                            let v = if rr == cc { 1.0_f64 } else { 0.0_f64 };
                            out_bytes.extend_from_slice(&v.to_le_bytes());
                        }
                    }
                    push_vec3(&mut out_bytes, &[0.0; 3]);
                } else {
                    let res = init_attitude(&mean_acc, &gravity, g_norm)
                        .map_err(|e| format!("S3b IN frame={frame}: {e}"))?;
                    out_bytes.push(res.branch);
                    for row in &res.rot {
                        for v in row {
                            out_bytes.extend_from_slice(&v.to_le_bytes());
                        }
                    }
                    push_vec3(&mut out_bytes, &res.acc);
                }
                s3b_cand.push(RawRecord {
                    input: in_bytes.clone(),
                    output: out_bytes,
                });
                pending_s3b_in = Some((in_bytes, state_bytes, cov_hash));
                pending_pair = Some((6, frame));
            }
            (6, 2) => {
                pending_pair = None;
                if payload.len() != 1 + 336 + 7200 + 2 {
                    return Err(format!("S3b OUT frame={frame}: bad len {}", payload.len()));
                }
                let (in_bytes, in_state, cov_hash) = pending_s3b_in
                    .take()
                    .ok_or_else(|| format!("S3b OUT frame={frame}: missing S3b IN"))?;
                let branch = payload[0];
                let out_state = &payload[1..337];
                let cov_bytes = &payload[337..7537];
                let state_bad = payload[7537];
                let cov_bad = payload[7538];
                if state_bad != 0 || cov_bad != 0 {
                    return Err(format!(
                        "S3b OUT frame={frame}: non-finite flag set (state_bad={state_bad}, cov_bad={cov_bad})"
                    ));
                }
                // Verify untouched state fields and covariance remain invariant.
                if out_state[0..24] != in_state[0..24]
                    || out_state[96..240] != in_state[96..240]
                    || out_state[264..336] != in_state[264..336]
                {
                    return Err(format!(
                        "S3b OUT frame={frame}: unexpected state field modified"
                    ));
                }
                if xxhash64(cov_bytes) != cov_hash {
                    return Err(format!("S3b OUT frame={frame}: covariance hash changed"));
                }
                let mut base_out = Vec::with_capacity(97);
                base_out.push(branch);
                base_out.extend_from_slice(&out_state[24..96]);
                base_out.extend_from_slice(&out_state[240..264]);
                s3b_base.push(RawRecord {
                    input: in_bytes,
                    output: base_out,
                });
                count_s3b += 1;
            }
            _ => return Err(format!("unexpected stage/kind: ({stage}, {kind})")),
        }
    }

    if pending_pair.is_some()
        || pending_s2b_n.is_some()
        || pending_s3a_in.is_some()
        || pending_s3b_in.is_some()
    {
        return Err("unclosed IN record at end of trace".into());
    }
    if count_s2a == 0 || count_s2b == 0 || count_s3a == 0 || count_s3b == 0 {
        return Err(format!(
            "incomplete trace replay: s2a={count_s2a}, s2b={count_s2b}, s3a={count_s3a}, s3b={count_s3b}"
        ));
    }
    let base_dir = cfg.out.join("base");
    let cand_dir = cfg.out.join("cand");
    fs::create_dir_all(&base_dir).map_err(|e| e.to_string())?;
    fs::create_dir_all(&cand_dir).map_err(|e| e.to_string())?;
    write_plpreg(&base_dir, "s3a_imu_init", &s3a_base)?;
    write_plpreg(&cand_dir, "s3a_imu_init", &s3a_cand)?;
    write_plpreg(&base_dir, "s3b_init_attitude", &s3b_base)?;
    write_plpreg(&cand_dir, "s3b_init_attitude", &s3b_cand)?;

    println!(
        "PASS exact replay: s1a_imu={count_s1a_imu} s2a={count_s2a} s2b={count_s2b} s3a={count_s3a} s3b={count_s3b} (s3a/s3b exported for comparator)"
    );
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("ERROR: {error}");
            ExitCode::from(1)
        }
    }
}
