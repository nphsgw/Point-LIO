//! Streaming PLTRACE v6 replay verifier for the iVox scope (S3c, S7 neighbor/distance, S8).
#![deny(unsafe_code)]

use pointlio_ivox::{
    EvictedCell, InitMapAccumulator, InitMapResult, Ivox, IvoxOptions, MapIncrementalResult, Mat3,
    NearbyType, Point4, Vec3,
    hash::{hash_map, hash_near, hash_points_pw},
    map_incremental,
};
use std::{
    env,
    fs::File,
    io::{BufReader, Read, Seek},
    path::PathBuf,
    process::ExitCode,
};

const TRACE_MAGIC: &[u8; 8] = b"PLTRACE\0";
const TRACE_VERSION: u32 = 6;
const NONE: u32 = u32::MAX;
const STAGE_S3C: u8 = 7;
const STAGE_S7: u8 = 13;
const STAGE_S8: u8 = 15;
const STAGE_END: u8 = 255;
const KIND_IN: u8 = 1;
const KIND_OUT: u8 = 2;
const KIND_EV: u8 = 3;
const NUM_MATCH_POINTS: i32 = 5;
const KNN_MAX_RANGE: f64 = 5.0;
const STATE_BYTES: usize = 42 * 8;
const COV_BYTES: usize = 900 * 8;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum StubMode {
    None,
    S3c,
    S7,
    S8,
}

#[derive(Debug)]
struct Config {
    trace_path: PathBuf,
    resolution: f32,
    nearby_type: NearbyType,
    capacity: usize,
    init_map_size: usize,
    filter_size_map_min: f64,
    lidar_r: Mat3,
    lidar_t: Vec3,
    stub: StubMode,
}

fn parse_f64_list(raw: &str, expected: usize, flag: &str) -> Result<Vec<f64>, String> {
    let vals: Vec<f64> = raw
        .split(',')
        .map(|s| {
            s.trim()
                .parse::<f64>()
                .map_err(|e| format!("invalid float in {flag}: {s}: {e}"))
        })
        .collect::<Result<Vec<_>, _>>()?;
    if vals.len() != expected {
        return Err(format!(
            "{flag} expects {expected} values, got {}",
            vals.len()
        ));
    }
    Ok(vals)
}

fn parse_args() -> Result<Config, String> {
    let mut args = env::args().skip(1);
    let mut trace_path = None;
    let mut resolution = None;
    let mut nearby_type = None;
    let mut capacity = 1_000_000usize;
    let mut init_map_size = None;
    let mut filter_size_map_min = None;
    let mut lidar_r = None;
    let mut lidar_t = None;
    let mut stub = StubMode::None;

    while let Some(flag) = args.next() {
        let val = args
            .next()
            .ok_or_else(|| format!("missing value for {flag}"))?;
        match flag.as_str() {
            "--trace" => trace_path = Some(PathBuf::from(val)),
            "--resolution" => {
                resolution = Some(
                    val.parse::<f32>()
                        .map_err(|e| format!("--resolution: {e}"))?,
                )
            }
            "--nearby-type" => {
                let code = val
                    .parse::<u8>()
                    .map_err(|e| format!("--nearby-type: {e}"))?;
                nearby_type = Some(NearbyType::from_code(code)?);
            }
            "--capacity" => {
                capacity = val
                    .parse::<usize>()
                    .map_err(|e| format!("--capacity: {e}"))?
            }
            "--init-map-size" => {
                init_map_size = Some(
                    val.parse::<usize>()
                        .map_err(|e| format!("--init-map-size: {e}"))?,
                )
            }
            "--filter-size-map" => {
                filter_size_map_min = Some(
                    val.parse::<f64>()
                        .map_err(|e| format!("--filter-size-map: {e}"))?,
                )
            }
            "--extrinsic-r" => {
                let v = parse_f64_list(&val, 9, "--extrinsic-r")?;
                lidar_r = Some([[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]]);
            }
            "--extrinsic-t" => {
                let v = parse_f64_list(&val, 3, "--extrinsic-t")?;
                lidar_t = Some([v[0], v[1], v[2]]);
            }
            "--stub" => {
                stub = match val.as_str() {
                    "s3c" => StubMode::S3c,
                    "s7" => StubMode::S7,
                    "s8" => StubMode::S8,
                    other => return Err(format!("invalid --stub value: {other}")),
                };
            }
            other => return Err(format!("unknown flag: {other}")),
        }
    }

    Ok(Config {
        trace_path: trace_path.ok_or("missing --trace")?,
        resolution: resolution.ok_or("missing --resolution")?,
        nearby_type: nearby_type.ok_or("missing --nearby-type")?,
        capacity,
        init_map_size: init_map_size.ok_or("missing --init-map-size")?,
        filter_size_map_min: filter_size_map_min.ok_or("missing --filter-size-map")?,
        lidar_r: lidar_r.ok_or("missing --extrinsic-r")?,
        lidar_t: lidar_t.ok_or("missing --extrinsic-t")?,
        stub,
    })
}

struct Reader<'a> {
    buf: &'a [u8],
    off: usize,
}

impl<'a> Reader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, off: 0 }
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        let end = self
            .off
            .checked_add(n)
            .ok_or_else(|| "payload offset overflow".to_string())?;
        if end > self.buf.len() {
            return Err(format!(
                "truncated payload: need {n} at {}, len {}",
                self.off,
                self.buf.len()
            ));
        }
        let s = &self.buf[self.off..end];
        self.off = end;
        Ok(s)
    }

    fn skip(&mut self, n: usize) -> Result<(), String> {
        let _ = self.take(n)?;
        Ok(())
    }

    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }

    fn bool_u8(&mut self, name: &str) -> Result<bool, String> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            v => Err(format!("invalid bool for {name}: {v}")),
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

    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn pq(&mut self) -> Result<[f32; 3], String> {
        Ok([self.f32()?, self.f32()?, self.f32()?])
    }

    fn pw(&mut self) -> Result<Point4, String> {
        Ok(Point4 {
            x: self.f32()?,
            y: self.f32()?,
            z: self.f32()?,
            intensity: self.f32()?,
        })
    }

    fn pl_as_pt4(&mut self) -> Result<Point4, String> {
        let p = self.pw()?;
        let _curvature = self.f32()?;
        Ok(p)
    }

    fn state_pos_rot(&mut self) -> Result<(Vec3, Mat3), String> {
        let pos = [self.f64()?, self.f64()?, self.f64()?];
        let mut rot = [[0.0; 3]; 3];
        for row in &mut rot {
            for col in row.iter_mut() {
                *col = self.f64()?;
            }
        }
        // Remaining STATE fields: offset_R_L_I(9), offset_T_L_I(3), vel..ba(6*3) = 30 * f64.
        self.skip(30 * 8)?;
        Ok((pos, rot))
    }

    fn evicted(&mut self) -> Result<Vec<EvictedCell>, String> {
        let n = self.u32()? as usize;
        let rem = self.buf.len() - self.off;
        if n > rem / 16 {
            return Err(format!("evicted count {n} exceeds remaining {rem}"));
        }
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            let key = [self.i32()?, self.i32()?, self.i32()?];
            let count = self.u32()?;
            out.push(EvictedCell { key, count });
        }
        Ok(out)
    }

    fn rem(&self) -> usize {
        self.buf.len() - self.off
    }

    fn finish(&self) -> Result<(), String> {
        if self.off != self.buf.len() {
            return Err(format!(
                "trailing {} bytes in payload",
                self.buf.len() - self.off
            ));
        }
        Ok(())
    }
}

fn read_exact_bytes<R: Read>(r: &mut R, buf: &mut [u8]) -> Result<(), String> {
    r.read_exact(buf)
        .map_err(|e| format!("trace read error: {e}"))
}

fn read_u32_stream<R: Read>(r: &mut R) -> Result<u32, String> {
    let mut b = [0u8; 4];
    read_exact_bytes(r, &mut b)?;
    Ok(u32::from_le_bytes(b))
}

fn read_u8_stream<R: Read>(r: &mut R) -> Result<u8, String> {
    let mut b = [0u8; 1];
    read_exact_bytes(r, &mut b)?;
    Ok(b[0])
}

fn skip_string_stream<R: Read + Seek>(r: &mut R, file_len: u64) -> Result<(), String> {
    let n = read_u32_stream(r)? as u64;
    let pos = r
        .stream_position()
        .map_err(|e| format!("stream_position error: {e}"))?;
    let end = pos
        .checked_add(n)
        .ok_or_else(|| "header string offset overflow".to_string())?;
    if end > file_len {
        return Err(format!(
            "header string length {n} exceeds remaining file size {}",
            file_len.saturating_sub(pos)
        ));
    }
    if n > 64 * 1024 {
        return Err(format!("header string length {n} exceeds 64 KiB limit"));
    }
    let mut buf = vec![0u8; n as usize];
    read_exact_bytes(r, &mut buf)?;
    std::str::from_utf8(&buf).map_err(|e| format!("invalid header UTF-8: {e}"))?;
    Ok(())
}

fn read_header<R: Read + Seek>(r: &mut R, file_len: u64) -> Result<(), String> {
    let mut magic = [0u8; 8];
    read_exact_bytes(r, &mut magic)?;
    if &magic != TRACE_MAGIC {
        return Err(format!("bad trace magic: {magic:?}"));
    }
    let ver = read_u32_stream(r)?;
    if ver != TRACE_VERSION {
        return Err(format!("unsupported trace version: {ver}"));
    }
    let mode = read_u8_stream(r)?;
    let writer = read_u8_stream(r)?;
    if mode != 0 {
        return Err(format!("trace mode must be 0 (full), got {mode}"));
    }
    if writer != 0 {
        return Err(format!("trace writer must be 0 (B), got {writer}"));
    }
    skip_string_stream(r, file_len)?; // commit
    let dirty = read_u8_stream(r)?;
    if dirty > 1 {
        return Err(format!("invalid dirty flag: {dirty}"));
    }
    skip_string_stream(r, file_len)?; // build
    skip_string_stream(r, file_len)?; // compiler
    skip_string_stream(r, file_len)?; // image
    skip_string_stream(r, file_len)?; // threads
    skip_string_stream(r, file_len)?; // cpu
    let mut hashes = [0u8; 64];
    read_exact_bytes(r, &mut hashes)?;
    let _interval = read_u32_stream(r)?;
    let _first = read_u32_stream(r)?;
    Ok(())
}

fn ensure_pt4_finite(p: &Point4, ctx: &str) -> Result<(), String> {
    if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() || !p.intensity.is_finite() {
        return Err(format!(
            "non-finite point in {ctx}: ({}, {}, {}, {})",
            p.x, p.y, p.z, p.intensity
        ));
    }
    Ok(())
}

fn ensure_f64_finite(v: f64, ctx: &str) -> Result<(), String> {
    if !v.is_finite() {
        return Err(format!("non-finite f64 in {ctx}: {v}"));
    }
    Ok(())
}

fn pt4_bits_eq(a: &Point4, b: &Point4) -> bool {
    a.x.to_bits() == b.x.to_bits()
        && a.y.to_bits() == b.y.to_bits()
        && a.z.to_bits() == b.z.to_bits()
        && a.intensity.to_bits() == b.intensity.to_bits()
}

struct PendingS3c {
    frame: u32,
    n_pts: usize,
    res: InitMapResult,
    summary_hash: u64,
}

struct PendingS7 {
    frame: u32,
    group: u32,
    n_pts: usize,
    selected: bool,
}

struct PendingS8 {
    frame: u32,
    called: bool,
    res: Option<MapIncrementalResult>,
    summary_hash: u64,
}

#[derive(Debug, Default)]
struct Stats {
    records_total: u64,
    s3c_calls: u64,
    s3c_builds: u64,
    s3c_mismatches: u64,
    s7_calls: u64,
    s7_first_hash_checks: u64,
    s7_points: u64,
    s7_mismatches: u64,
    s8_calls: u64,
    s8_called: u64,
    s8_skipped: u64,
    s8_mismatches: u64,
}

fn run_replay(cfg: &Config) -> Result<bool, String> {
    let file = File::open(&cfg.trace_path)
        .map_err(|e| format!("open {}: {e}", cfg.trace_path.display()))?;
    let file_len = file
        .metadata()
        .map_err(|e| format!("stat {}: {e}", cfg.trace_path.display()))?
        .len();
    let mut reader = BufReader::with_capacity(8 * 1024 * 1024, file);
    read_header(&mut reader, file_len)?;

    let mut ivox = Ivox::new(IvoxOptions {
        resolution: cfg.resolution,
        nearby_type: cfg.nearby_type,
        capacity: cfg.capacity,
    });
    let mut acc = InitMapAccumulator::new();
    let mut acc_world_pts: Vec<Point4> = Vec::new();
    let mut pid_table: Vec<Point4> = Vec::new();

    let mut frame_s7_pw: Vec<Point4> = Vec::new();
    let mut frame_s7_near: Vec<Vec<u32>> = Vec::new();

    let mut pending_s3c: Option<PendingS3c> = None;
    let mut pending_s7: Option<PendingS7> = None;
    let mut pending_s8: Option<PendingS8> = None;

    let mut payload_buf: Vec<u8> = Vec::new();
    let mut stats = Stats::default();
    let mut first_s3c_stub_done = false;
    let mut first_s7_stub_done = false;
    let mut first_s8_stub_done = false;
    let saw_end;

    loop {
        let mut hdr = [0u8; 18];
        read_exact_bytes(&mut reader, &mut hdr)?;
        let stage = hdr[0];
        let kind = hdr[1];
        let call = u32::from_le_bytes(hdr[2..6].try_into().unwrap());
        let frame = u32::from_le_bytes(hdr[6..10].try_into().unwrap());
        let group = u32::from_le_bytes(hdr[10..14].try_into().unwrap());
        let len = u32::from_le_bytes(hdr[14..18].try_into().unwrap());

        if call as u64 != stats.records_total {
            return Err(format!(
                "call sequence mismatch at record {}: got {call}",
                stats.records_total
            ));
        }

        let pos = reader
            .stream_position()
            .map_err(|e| format!("stream_position error: {e}"))?;
        let payload_end = pos
            .checked_add(len as u64)
            .ok_or_else(|| "payload end overflow".to_string())?;
        if payload_end > file_len {
            return Err(format!(
                "truncated record at call={call} stage={stage}: end {payload_end} > file_len {file_len}"
            ));
        }

        if stage == STAGE_END {
            if kind != KIND_EV || frame != NONE || group != NONE || len != 5 {
                return Err("malformed terminal record".into());
            }
            let mut tail = [0u8; 5];
            read_exact_bytes(&mut reader, &mut tail)?;
            let reason = tail[0];
            let count = u32::from_le_bytes(tail[1..5].try_into().unwrap());
            if reason != 0 {
                return Err(format!("trace terminal reason != 0: {reason}"));
            }
            if count as u64 != stats.records_total {
                return Err(format!(
                    "terminal count mismatch: {count} != {}",
                    stats.records_total
                ));
            }
            let after = reader
                .stream_position()
                .map_err(|e| format!("stream_position error: {e}"))?;
            if after != file_len {
                return Err(format!(
                    "trailing {} bytes after terminal record",
                    file_len - after
                ));
            }
            saw_end = true;
            break;
        }

        stats.records_total += 1;

        if stage != STAGE_S3C && stage != STAGE_S7 && stage != STAGE_S8 {
            reader
                .seek_relative(len as i64)
                .map_err(|e| format!("seek error at call={call}: {e}"))?;
            continue;
        }

        payload_buf.resize(len as usize, 0);
        read_exact_bytes(&mut reader, &mut payload_buf)?;
        let mut r = Reader::new(&payload_buf);

        match (stage, kind) {
            (STAGE_S3C, KIND_IN) => {
                if pending_s3c.is_some() || pending_s7.is_some() || pending_s8.is_some() {
                    return Err(format!("unclosed IN record before S3c IN at call={call}"));
                }
                let (pos_v, rot) = r.state_pos_rot()?;
                let n_pts = r.u32()? as usize;
                if n_pts > r.rem() / 20 {
                    return Err(format!(
                        "S3c IN n_pts {n_pts} exceeds remaining {}",
                        r.rem()
                    ));
                }
                let mut pts = Vec::with_capacity(n_pts);
                for _ in 0..n_pts {
                    pts.push(r.pl_as_pt4()?);
                }
                let accumulated = r.u32()? as usize;
                r.finish()?;

                if accumulated != acc.accumulated_len() || accumulated != acc_world_pts.len() {
                    stats.s3c_mismatches += 1;
                    if stats.s3c_mismatches <= 5 {
                        eprintln!(
                            "S3c IN mismatch frame={frame}: accumulated={accumulated}, local={}",
                            acc.accumulated_len()
                        );
                    }
                }

                let res = acc
                    .init_map_frame(
                        &mut ivox,
                        cfg.init_map_size,
                        &rot,
                        &pos_v,
                        &cfg.lidar_r,
                        &cfg.lidar_t,
                        &pts,
                    )
                    .map_err(|e| format!("PID overflow in S3c frame={frame}: {e:?}"))?;

                acc_world_pts.extend_from_slice(&res.world_points);
                let mut summary_hash = 0u64;
                if res.created {
                    if pid_table.len() != res.first_pid as usize {
                        return Err(format!(
                            "S3c pid_table desync frame={frame}: {} != first_pid {}",
                            pid_table.len(),
                            res.first_pid
                        ));
                    }
                    pid_table.extend_from_slice(&acc_world_pts);
                    acc_world_pts.clear();
                    if pid_table.len() != ivox.next_pid() as usize {
                        return Err(format!(
                            "S3c pid_table len desync frame={frame}: {} != next_pid {}",
                            pid_table.len(),
                            ivox.next_pid()
                        ));
                    }
                    summary_hash = hash_map(&ivox);
                    stats.s3c_builds += 1;
                }
                pending_s3c = Some(PendingS3c {
                    frame,
                    n_pts,
                    res,
                    summary_hash,
                });
                stats.s3c_calls += 1;
            }
            (STAGE_S3C, KIND_OUT) => {
                let pend = pending_s3c
                    .take()
                    .ok_or_else(|| format!("S3c OUT without IN at call={call}"))?;
                if pend.frame != frame {
                    return Err(format!("S3c OUT frame mismatch: {frame} != {}", pend.frame));
                }
                if pend.n_pts > r.rem() / 16 {
                    return Err(format!(
                        "S3c OUT n_pts {} exceeds remaining {}",
                        pend.n_pts,
                        r.rem()
                    ));
                }
                let mut exp_world = Vec::with_capacity(pend.n_pts);
                for _ in 0..pend.n_pts {
                    let p = r.pw()?;
                    ensure_pt4_finite(&p, "S3c OUT expected world_points")?;
                    exp_world.push(p);
                }
                for p in &pend.res.world_points {
                    ensure_pt4_finite(p, "S3c OUT computed world_points")?;
                }
                let exp_created = r.bool_u8("s3c.created")?;
                let (exp_first, exp_ins, exp_ev, exp_hash) = if exp_created {
                    let fp = r.u32()?;
                    let ins = r.u32()?;
                    let ev = r.evicted()?;
                    let h = r.u64()?;
                    (fp, ins, ev, h)
                } else {
                    (0, 0, Vec::new(), 0)
                };
                r.finish()?;

                let mut cmp_created = pend.res.created;
                let mut cmp_summary_hash = pend.summary_hash;
                if cfg.stub == StubMode::S3c && !first_s3c_stub_done {
                    if exp_created {
                        cmp_summary_hash ^= 1;
                    } else {
                        cmp_created = !cmp_created;
                    }
                    first_s3c_stub_done = true;
                }
                let mut mismatch = false;
                if pend.res.world_points.len() != exp_world.len()
                    || !pend
                        .res
                        .world_points
                        .iter()
                        .zip(exp_world.iter())
                        .all(|(a, b)| pt4_bits_eq(a, b))
                {
                    mismatch = true;
                }
                if cmp_created != exp_created
                    || (exp_created
                        && (pend.res.first_pid != exp_first
                            || pend.res.inserted != exp_ins
                            || pend.res.evicted != exp_ev
                            || cmp_summary_hash != exp_hash))
                {
                    mismatch = true;
                }
                if mismatch {
                    stats.s3c_mismatches += 1;
                    if stats.s3c_mismatches <= 5 {
                        eprintln!("S3c OUT mismatch frame={frame}");
                    }
                }
            }
            (STAGE_S7, KIND_IN) => {
                if pending_s3c.is_some() || pending_s7.is_some() || pending_s8.is_some() {
                    return Err(format!("unclosed IN record before S7 IN at call={call}"));
                }
                let _s7_seq = r.u32()?;
                let _state_h = r.u64()?;
                let _cov_h = r.u64()?;
                let selected = r.bool_u8("s7.selected")?;
                if selected {
                    r.skip(COV_BYTES)?;
                }
                let _idx = r.i32()?;
                let _k = r.i32()?;
                let n_pts = r.u32()? as usize;
                let _points_h = r.u64()?;
                let first = r.bool_u8("s7.first")?;
                if first {
                    let exp_map_hash = r.u64()?;
                    let got_map_hash = hash_map(&ivox);
                    stats.s7_first_hash_checks += 1;
                    if got_map_hash != exp_map_hash {
                        stats.s7_mismatches += 1;
                        if stats.s7_mismatches <= 5 {
                            eprintln!(
                                "S7 IN map hash mismatch frame={frame} group={group}: got={got_map_hash:#x} exp={exp_map_hash:#x}"
                            );
                        }
                    }
                }
                r.finish()?;
                pending_s7 = Some(PendingS7 {
                    frame,
                    group,
                    n_pts,
                    selected,
                });
                stats.s7_calls += 1;
            }
            (STAGE_S7, KIND_OUT) => {
                let pend = pending_s7
                    .take()
                    .ok_or_else(|| format!("S7 OUT without IN at call={call}"))?;
                if pend.frame != frame || pend.group != group {
                    return Err(format!(
                        "S7 OUT frame/group mismatch: ({frame},{group}) != ({},{})",
                        pend.frame, pend.group
                    ));
                }
                let selected = r.bool_u8("s7.out.selected")?;
                if selected != pend.selected {
                    return Err(format!(
                        "S7 OUT selected mismatch at frame={frame} group={group}: {selected} != {}",
                        pend.selected
                    ));
                }
                let _valid = r.bool_u8("s7.out.valid")?;
                let _branch = r.u8()?;
                let _effective = r.u32()?;

                for pi in 0..pend.n_pts {
                    let q = r.pq()?;
                    let near_len = r.u8()? as usize;
                    if near_len > 5 {
                        return Err(format!("S7 NEAR len > 5: {near_len}"));
                    }
                    let mut exp_pids = Vec::with_capacity(near_len);
                    for _ in 0..near_len {
                        exp_pids.push(r.u32()?);
                    }
                    let mut exp_dists = Vec::with_capacity(near_len);
                    for _ in 0..near_len {
                        let d = r.f64()?;
                        ensure_f64_finite(d, "S7 OUT expected distance")?;
                        exp_dists.push(d);
                    }
                    let exp_has_next = r.bool_u8("s7.has_next")?;
                    let exp_next_dist = if exp_has_next {
                        let d = r.f64()?;
                        ensure_f64_finite(d, "S7 OUT expected next_distance")?;
                        Some(d)
                    } else {
                        None
                    };
                    let exp_has_out = r.bool_u8("s7.has_outside")?;
                    let exp_out_dist = if exp_has_out {
                        let d = r.f64()?;
                        ensure_f64_finite(d, "S7 OUT expected outside_distance")?;
                        Some(d)
                    } else {
                        None
                    };
                    let fitted = r.bool_u8("s7.fitted")?;
                    if fitted {
                        let plane = r.bool_u8("s7.plane")?;
                        r.skip(4 * 4 + 4)?; // pabcd + residual
                        if plane {
                            r.skip(4)?; // pd2
                        }
                    }
                    let _accepted = r.bool_u8("s7.accepted")?;

                    let got = ivox.get_closest_point(
                        Point4::new(q[0], q[1], q[2], 0.0),
                        NUM_MATCH_POINTS,
                        KNN_MAX_RANGE,
                    );
                    for &d in &got.distances {
                        ensure_f64_finite(d, "S7 OUT computed distance")?;
                    }
                    if let Some(next) = got.next {
                        ensure_f64_finite(next.dist, "S7 OUT computed next_distance")?;
                    }
                    if let Some(om) = got.outside_min {
                        ensure_f64_finite(om, "S7 OUT computed outside_distance")?;
                    }
                    let mut cmp_pids = got.pids.clone();
                    if cfg.stub == StubMode::S7 && !first_s7_stub_done {
                        if let Some(first_pid) = cmp_pids.first_mut() {
                            *first_pid ^= 1;
                        } else {
                            cmp_pids.push(0);
                        }
                        first_s7_stub_done = true;
                    }
                    let mismatch = cmp_pids != exp_pids
                        || got.distances.len() != exp_dists.len()
                        || !got
                            .distances
                            .iter()
                            .zip(exp_dists.iter())
                            .all(|(a, b)| a.to_bits() == b.to_bits())
                        || got.next.is_some() != exp_has_next
                        || match (got.next, exp_next_dist) {
                            (Some(gn), Some(ed)) => gn.dist.to_bits() != ed.to_bits(),
                            (None, None) => false,
                            _ => true,
                        }
                        || got.outside_min.is_some() != exp_has_out
                        || match (got.outside_min, exp_out_dist) {
                            (Some(go), Some(eo)) => go.to_bits() != eo.to_bits(),
                            (None, None) => false,
                            _ => true,
                        };
                    if mismatch {
                        stats.s7_mismatches += 1;
                        if stats.s7_mismatches <= 5 {
                            eprintln!(
                                "S7 OUT mismatch frame={frame} group={group} pt={pi}: got_pids={cmp_pids:?} exp_pids={exp_pids:?}"
                            );
                        }
                    }

                    frame_s7_near.push(got.pids);
                    stats.s7_points += 1;
                }

                for _ in 0..pend.n_pts {
                    frame_s7_pw.push(r.pw()?);
                }

                r.skip(STATE_BYTES + 16 + 2)?; // STATE + hash_state + hash_cov + 2 nonfinite flags
                if selected {
                    r.skip(COV_BYTES)?;
                    let nz = r.u32()? as usize;
                    r.skip(nz * 8)?;
                    let nhx = r.u32()? as usize;
                    r.skip(nhx * 12 * 8)?;
                }
                r.finish()?;
            }
            (STAGE_S8, KIND_IN) => {
                if pending_s3c.is_some() || pending_s7.is_some() || pending_s8.is_some() {
                    return Err(format!("unclosed IN record before S8 IN at call={call}"));
                }
                let called = r.bool_u8("s8.called")?;
                stats.s8_calls += 1;
                if !called {
                    r.finish()?;
                    frame_s7_pw.clear();
                    frame_s7_near.clear();
                    stats.s8_skipped += 1;
                    continue;
                }
                let n = r.u32()? as usize;
                let exp_pts_h = r.u64()?;
                let exp_near_h = r.u64()?;
                r.finish()?;

                if n != frame_s7_pw.len() || n != frame_s7_near.len() {
                    return Err(format!(
                        "S8 IN buffer size mismatch frame={frame}: n={n}, pw={}, near={}",
                        frame_s7_pw.len(),
                        frame_s7_near.len()
                    ));
                }
                let got_pts_h = hash_points_pw(&frame_s7_pw);
                let got_near_h = hash_near(&frame_s7_near);
                if got_pts_h != exp_pts_h || got_near_h != exp_near_h {
                    stats.s8_mismatches += 1;
                    if stats.s8_mismatches <= 5 {
                        eprintln!(
                            "S8 IN hash mismatch frame={frame}: pts=({got_pts_h:#x} vs {exp_pts_h:#x}) near=({got_near_h:#x} vs {exp_near_h:#x})"
                        );
                    }
                }

                let mut nearest_points = Vec::with_capacity(n);
                for pids in &frame_s7_near {
                    let mut pts = Vec::with_capacity(pids.len());
                    for &pid in pids {
                        let p = *pid_table.get(pid as usize).ok_or_else(|| {
                            format!(
                                "S8 frame={frame}: unknown pid {pid} (table len {})",
                                pid_table.len()
                            )
                        })?;
                        pts.push(p);
                    }
                    nearest_points.push(pts);
                }

                let res = map_incremental(
                    &mut ivox,
                    cfg.filter_size_map_min,
                    &frame_s7_pw,
                    &nearest_points,
                )
                .map_err(|e| format!("PID overflow in S8 frame={frame}: {e:?}"))?;

                if pid_table.len() != res.first_pid as usize {
                    return Err(format!(
                        "S8 pid_table desync frame={frame}: {} != first_pid {}",
                        pid_table.len(),
                        res.first_pid
                    ));
                }
                for &idx in &res.inserted {
                    pid_table.push(frame_s7_pw[idx as usize]);
                }
                if pid_table.len() != res.next_pid as usize {
                    return Err(format!(
                        "S8 pid_table len desync frame={frame}: {} != next_pid {}",
                        pid_table.len(),
                        res.next_pid
                    ));
                }
                let summary_hash = hash_map(&ivox);
                frame_s7_pw.clear();
                frame_s7_near.clear();
                pending_s8 = Some(PendingS8 {
                    frame,
                    called: true,
                    res: Some(res),
                    summary_hash,
                });
                stats.s8_called += 1;
            }
            (STAGE_S8, KIND_OUT) => {
                let pend = pending_s8
                    .take()
                    .ok_or_else(|| format!("S8 OUT without IN at call={call}"))?;
                if !pend.called || pend.frame != frame {
                    return Err(format!("S8 OUT mismatch frame={frame} vs {}", pend.frame));
                }
                let res = pend.res.unwrap();
                let n_ins = r.u32()? as usize;
                let rem = r.buf.len() - r.off;
                if n_ins > rem / 4 {
                    return Err(format!("S8 inserted len {n_ins} exceeds remaining {rem}"));
                }
                let mut exp_ins = Vec::with_capacity(n_ins);
                for _ in 0..n_ins {
                    exp_ins.push(r.u32()?);
                }
                let exp_first = r.u32()?;
                let exp_ev = r.evicted()?;
                let exp_hash = r.u64()?;
                r.finish()?;

                let mut cmp_summary_hash = pend.summary_hash;
                if cfg.stub == StubMode::S8 && !first_s8_stub_done {
                    cmp_summary_hash ^= 1;
                    first_s8_stub_done = true;
                }
                let mismatch = res.inserted != exp_ins
                    || res.first_pid != exp_first
                    || res.evicted != exp_ev
                    || cmp_summary_hash != exp_hash;
                if mismatch {
                    stats.s8_mismatches += 1;
                    if stats.s8_mismatches <= 5 {
                        eprintln!(
                            "S8 OUT mismatch frame={frame}: hash=({cmp_summary_hash:#x} vs {exp_hash:#x}) first=({} vs {exp_first})",
                            res.first_pid
                        );
                    }
                }
            }
            _ => {
                return Err(format!(
                    "unexpected (stage={stage}, kind={kind}) at call={call}"
                ));
            }
        }
    }

    if !saw_end {
        return Err("missing terminal record".into());
    }
    if pending_s3c.is_some() || pending_s7.is_some() || pending_s8.is_some() {
        return Err("unclosed IN record at end of trace".into());
    }
    if !frame_s7_pw.is_empty() || !frame_s7_near.is_empty() {
        return Err(format!(
            "unconsumed S7 frame buffers at EOF: pw={}, near={}",
            frame_s7_pw.len(),
            frame_s7_near.len()
        ));
    }
    if stats.s3c_calls == 0
        || stats.s3c_builds == 0
        || stats.s7_calls == 0
        || stats.s7_points == 0
        || stats.s8_calls == 0
        || stats.s8_called == 0
    {
        return Err(format!("unexpected zero stage count: {stats:?}"));
    }

    println!(
        "REPLAY records={} final_next_pid={} final_grids={} final_points={}",
        stats.records_total,
        ivox.next_pid(),
        ivox.num_valid_grids(),
        ivox.num_points()
    );
    println!(
        "S3c calls={} builds={} mismatches={}",
        stats.s3c_calls, stats.s3c_builds, stats.s3c_mismatches
    );
    println!(
        "S7 calls={} first_hash_checks={} points={} mismatches={}",
        stats.s7_calls, stats.s7_first_hash_checks, stats.s7_points, stats.s7_mismatches
    );
    println!(
        "S8 calls={} called={} skipped={} mismatches={}",
        stats.s8_calls, stats.s8_called, stats.s8_skipped, stats.s8_mismatches
    );

    let total_mismatches = stats.s3c_mismatches + stats.s7_mismatches + stats.s8_mismatches;
    println!(
        "{} total_mismatches={total_mismatches}",
        if total_mismatches == 0 {
            "PASS"
        } else {
            "FAIL"
        }
    );
    Ok(total_mismatches == 0)
}

fn main() -> ExitCode {
    let result = parse_args().and_then(|cfg| run_replay(&cfg));
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(err) => {
            eprintln!("ERROR: {err}");
            ExitCode::from(2)
        }
    }
}
