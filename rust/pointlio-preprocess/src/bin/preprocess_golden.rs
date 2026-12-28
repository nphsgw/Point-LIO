//! Run Rust preprocess components on B PLPREG01 v1 inputs.
#![deny(unsafe_code)]

use pointlio_preprocess::{
    golden::{COMPONENTS, RawRecord, decode, encode},
    imu::{ImuProcess, init_attitude},
    lidar::{preprocess_avia, preprocess_ouster},
    types::{AviaPoint, ImuSample, OusterPoint, Point5, Vec3},
    voxel::downsample_frame,
};
use std::{env, fs, io::Write, path::Path, process::ExitCode};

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
            .ok_or_else(|| "input offset overflow".to_string())?;
        if end > self.buf.len() {
            return Err("truncated golden record input".into());
        }
        let slice = &self.buf[self.off..end];
        self.off = end;
        Ok(slice)
    }

    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }

    fn u16(&mut self) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.take(2)?.try_into().unwrap()))
    }

    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn i32(&mut self) -> Result<i32, String> {
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn vec3(&mut self) -> Result<Vec3, String> {
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }

    fn remaining(&self) -> usize {
        self.buf.len() - self.off
    }

    fn finish(&self) -> Result<(), String> {
        if self.off != self.buf.len() {
            return Err("trailing bytes in golden record input".into());
        }
        Ok(())
    }
}

fn push_point5(out: &mut Vec<u8>, p: &Point5) {
    out.extend_from_slice(&p.x.to_le_bytes());
    out.extend_from_slice(&p.y.to_le_bytes());
    out.extend_from_slice(&p.z.to_le_bytes());
    out.extend_from_slice(&p.intensity.to_le_bytes());
    out.extend_from_slice(&p.curvature.to_le_bytes());
}

fn push_vec3(out: &mut Vec<u8>, v: &Vec3) {
    for x in v {
        out.extend_from_slice(&x.to_le_bytes());
    }
}

fn stub_output(name: &str, input: &[u8], mode: &str) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    match (name, mode) {
        ("s2a_avia" | "s2a_ouster", "zero") => {
            out.extend_from_slice(&0u32.to_le_bytes());
        }
        ("s2a_avia" | "s2a_ouster", "nan") => {
            out.extend_from_slice(&1u32.to_le_bytes());
            let p = Point5 {
                x: f32::NAN,
                y: f32::NAN,
                z: f32::NAN,
                intensity: f32::NAN,
                curvature: f32::NAN,
            };
            push_point5(&mut out, &p);
            out.extend_from_slice(&0u32.to_le_bytes());
        }
        ("s2b_downsample", "zero") => {
            let mut r = Reader::new(input);
            let _leaf = r.f32()?;
            let _dense = r.u8()?;
            let n_in = r.u32()? as usize;
            if r.remaining() != n_in.saturating_mul(20) {
                return Err("s2b_downsample input length mismatch".into());
            }
            out.extend_from_slice(&0u32.to_le_bytes());
            out.extend_from_slice(&1u32.to_le_bytes());
            out.extend_from_slice(&1u32.to_le_bytes());
            for _ in 0..n_in {
                out.extend_from_slice(&u32::MAX.to_le_bytes());
            }
        }
        ("s2b_downsample", "nan") => {
            let mut r = Reader::new(input);
            let _leaf = r.f32()?;
            let _dense = r.u8()?;
            let n_in = r.u32()? as usize;
            if r.remaining() != n_in.saturating_mul(20) {
                return Err("s2b_downsample input length mismatch".into());
            }
            out.extend_from_slice(&1u32.to_le_bytes());
            let p = Point5 {
                x: f32::NAN,
                y: f32::NAN,
                z: f32::NAN,
                intensity: f32::NAN,
                curvature: f32::NAN,
            };
            push_point5(&mut out, &p);
            out.extend_from_slice(&1u32.to_le_bytes());
            out.extend_from_slice(&1u32.to_le_bytes());
            for _ in 0..n_in {
                out.extend_from_slice(&0u32.to_le_bytes());
            }
        }
        ("s3a_imu_init", "zero") => {
            out.resize(54, 0);
        }
        ("s3a_imu_init", "nan") => {
            let v = [f64::NAN; 3];
            push_vec3(&mut out, &v);
            push_vec3(&mut out, &v);
            out.push(0);
            out.extend_from_slice(&0i32.to_le_bytes());
            out.push(0);
        }
        ("s3b_init_attitude", "zero") => {
            out.push(0);
            for r in 0..3 {
                for c in 0..3 {
                    let v = if r == c { 1.0_f64 } else { 0.0_f64 };
                    out.extend_from_slice(&v.to_le_bytes());
                }
            }
            push_vec3(&mut out, &[0.0; 3]);
        }
        ("s3b_init_attitude", "nan") => {
            out.push(0);
            for _ in 0..12 {
                out.extend_from_slice(&f64::NAN.to_le_bytes());
            }
        }
        _ => return Err(format!("unexpected stub combination: {name} / {mode}")),
    }
    Ok(out)
}

fn eval_s2a_avia(input: &[u8]) -> Result<Vec<u8>, String> {
    let mut r = Reader::new(input);
    let n_scans = r.i32()?;
    let pfilt = r.i32()?;
    let blind = r.f64()?;
    let det_range = r.f64()?;
    let n_in = r.u32()? as usize;
    if n_in > r.remaining() / 19 {
        return Err("s2a_avia point count exceeds remaining bytes".into());
    }
    let mut pts = Vec::with_capacity(n_in);
    for _ in 0..n_in {
        pts.push(AviaPoint {
            offset_time: r.u32()?,
            x: r.f32()?,
            y: r.f32()?,
            z: r.f32()?,
            reflectivity: r.u8()?,
            tag: r.u8()?,
            line: r.u8()?,
        });
    }
    r.finish()?;
    let res =
        preprocess_avia(n_in, &pts, n_scans, pfilt, blind, det_range).map_err(|e| e.to_string())?;
    let mut out = Vec::new();
    out.extend_from_slice(&(res.points.len() as u32).to_le_bytes());
    for p in &res.points {
        push_point5(&mut out, p);
    }
    for idx in &res.source_indices {
        out.extend_from_slice(&idx.to_le_bytes());
    }
    Ok(out)
}

fn eval_s2a_ouster(input: &[u8]) -> Result<Vec<u8>, String> {
    let mut r = Reader::new(input);
    let pfilt = r.i32()?;
    let time_unit = r.i32()?;
    let blind = r.f64()?;
    let det_range = r.f64()?;
    let n_in = r.u32()? as usize;
    if n_in > r.remaining() / 29 {
        return Err("s2a_ouster point count exceeds remaining bytes".into());
    }
    let mut pts = Vec::with_capacity(n_in);
    for _ in 0..n_in {
        pts.push(OusterPoint {
            x: r.f32()?,
            y: r.f32()?,
            z: r.f32()?,
            intensity: r.f32()?,
            t: r.u32()?,
            reflectivity: r.u16()?,
            ring: r.u8()?,
            ambient: r.u16()?,
            range: r.u32()?,
        });
    }
    r.finish()?;
    let res =
        preprocess_ouster(&pts, pfilt, time_unit, blind, det_range).map_err(|e| e.to_string())?;
    let mut out = Vec::new();
    out.extend_from_slice(&(res.points.len() as u32).to_le_bytes());
    for p in &res.points {
        push_point5(&mut out, p);
    }
    for idx in &res.source_indices {
        out.extend_from_slice(&idx.to_le_bytes());
    }
    Ok(out)
}

fn eval_s2b(input: &[u8]) -> Result<Vec<u8>, String> {
    let mut r = Reader::new(input);
    let leaf = r.f32()?;
    let _is_dense = r.u8()?;
    let n_in = r.u32()? as usize;
    if n_in > r.remaining() / 20 {
        return Err("s2b point count exceeds remaining bytes".into());
    }
    let mut pts = Vec::with_capacity(n_in);
    for _ in 0..n_in {
        pts.push(Point5 {
            x: r.f32()?,
            y: r.f32()?,
            z: r.f32()?,
            intensity: r.f32()?,
            curvature: r.f32()?,
        });
    }
    r.finish()?;
    let res = downsample_frame(&pts, leaf);
    let mut out = Vec::new();
    out.extend_from_slice(&(res.points.len() as u32).to_le_bytes());
    for p in &res.points {
        push_point5(&mut out, p);
    }
    out.extend_from_slice(&(res.time_seq.len() as u32).to_le_bytes());
    for g in &res.time_seq {
        out.extend_from_slice(&g.to_le_bytes());
    }
    for a in &res.assignment {
        out.extend_from_slice(&a.to_le_bytes());
    }
    Ok(out)
}

fn eval_s3a(input: &[u8]) -> Result<Vec<u8>, String> {
    let mut r = Reader::new(input);
    let first = r.u8()? != 0;
    let iter_num = r.i32()?;
    let mean_acc = r.vec3()?;
    let mean_gyr = r.vec3()?;
    let m = r.u32()? as usize;
    if m > r.remaining() / 48 {
        return Err("s3a IMU count exceeds remaining bytes".into());
    }
    let mut imus = Vec::with_capacity(m);
    for _ in 0..m {
        imus.push(ImuSample {
            angular_velocity: r.vec3()?,
            linear_acceleration: r.vec3()?,
        });
    }
    r.finish()?;
    let mut proc = ImuProcess::new();
    proc.imu_en = true;
    proc.imu_need_init = true;
    proc.restore_initialization(first, iter_num, mean_acc, mean_gyr);
    let _ = proc.process(&imus, &[]);
    let mut out = Vec::with_capacity(54);
    push_vec3(&mut out, &proc.mean_acc);
    push_vec3(&mut out, &proc.mean_gyr);
    out.push(u8::from(proc.b_first_frame));
    out.extend_from_slice(&proc.init_iter_num.to_le_bytes());
    out.push(u8::from(proc.imu_need_init));
    Ok(out)
}

fn eval_s3b(input: &[u8]) -> Result<Vec<u8>, String> {
    let mut r = Reader::new(input);
    let mean_acc = r.vec3()?;
    let gravity = r.vec3()?;
    let g_norm = r.f64()?;
    r.finish()?;
    let res = init_attitude(&mean_acc, &gravity, g_norm).map_err(|e| e.to_string())?;
    let mut out = Vec::with_capacity(97);
    out.push(res.branch);
    for row in &res.rot {
        for v in row {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    push_vec3(&mut out, &res.acc);
    Ok(out)
}

fn evaluate(name: &str, input: &[u8]) -> Result<Vec<u8>, String> {
    match name {
        "s2a_avia" => eval_s2a_avia(input),
        "s2a_ouster" => eval_s2a_ouster(input),
        "s2b_downsample" => eval_s2b(input),
        "s3a_imu_init" => eval_s3a(input),
        "s3b_init_attitude" => eval_s3b(input),
        _ => unreachable!("component schema and dispatcher must agree"),
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if args.len() != 2 {
        return Err(
            "usage: preprocess_golden <baseline directory> <existing output directory>".into(),
        );
    }
    let baseline = Path::new(&args[0]).canonicalize()?;
    let output = Path::new(&args[1]).canonicalize()?;
    if !output.is_dir() || output.starts_with(&baseline) {
        return Err("output must be a directory outside the baseline directory".into());
    }
    let mode = env::var("POINTLIO_PREPROCESS_STUB").unwrap_or_else(|_| "real".into());
    if !["real", "nan", "zero"].contains(&mode.as_str()) {
        return Err("POINTLIO_PREPROCESS_STUB must be real, nan or zero".into());
    }
    let selected = env::var("POINTLIO_PREPROCESS_COMPONENT").unwrap_or_default();
    if !selected.is_empty() && !COMPONENTS.iter().any(|c| c.name == selected) {
        return Err("unknown POINTLIO_PREPROCESS_COMPONENT".into());
    }
    if mode != "real" {
        eprintln!("Red verification: overriding preprocess outputs with {mode}");
    }
    if !selected.is_empty() {
        eprintln!(
            "PARTIAL generation: only {selected}; other components contain NaN and are not evaluated"
        );
    }

    let mut candidates = Vec::with_capacity(COMPONENTS.len());
    for component in COMPONENTS {
        let records = decode(
            &fs::read(baseline.join(format!("{}.bin", component.name)))?,
            component,
        )?;
        let mut out_records = Vec::with_capacity(records.len());
        for rec in records {
            let output_bytes = if !selected.is_empty() && selected != component.name {
                stub_output(component.name, &rec.input, "nan")?
            } else if mode == "real" {
                evaluate(component.name, &rec.input)?
            } else {
                stub_output(component.name, &rec.input, &mode)?
            };
            out_records.push(RawRecord {
                input: rec.input,
                output: output_bytes,
            });
        }
        let bytes = encode(&out_records, component)?;
        candidates.push((component.name, out_records.len(), bytes));
    }
    for (name, count, bytes) in candidates {
        let mut file = fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(output.join(format!("{name}.bin")))?;
        file.write_all(&bytes)?;
        println!("wrote {name}.bin records={count}");
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("ERROR: {error}");
            ExitCode::from(2)
        }
    }
}
