//! Run Rust iVox components on B PLIVXG01 v1 inputs.
#![deny(unsafe_code)]

use pointlio_ivox::{
    EvictedCell, InitMapAccumulator, Ivox, IvoxOptions, Mat3, NearbyType, Point4, Vec3,
    golden::{COMPONENTS, RawRecord, decode, encode},
    hash::hash_map,
    map_incremental, point_body_to_world,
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

    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn pt4(&mut self) -> Result<Point4, String> {
        Ok(Point4 {
            x: self.f32()?,
            y: self.f32()?,
            z: self.f32()?,
            intensity: self.f32()?,
        })
    }

    fn vec3(&mut self) -> Result<Vec3, String> {
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }

    fn mat3(&mut self) -> Result<Mat3, String> {
        let mut m = [[0.0; 3]; 3];
        for row in &mut m {
            for col in row.iter_mut() {
                *col = self.f64()?;
            }
        }
        Ok(m)
    }

    fn rem(&self) -> usize {
        self.buf.len() - self.off
    }

    fn finish(&self) -> Result<(), String> {
        if self.off != self.buf.len() {
            return Err(format!(
                "trailing {} bytes in golden record input",
                self.buf.len() - self.off
            ));
        }
        Ok(())
    }
}

fn push_pt4(out: &mut Vec<u8>, p: &Point4) {
    out.extend_from_slice(&p.x.to_le_bytes());
    out.extend_from_slice(&p.y.to_le_bytes());
    out.extend_from_slice(&p.z.to_le_bytes());
    out.extend_from_slice(&p.intensity.to_le_bytes());
}

fn push_evicted(out: &mut Vec<u8>, evicted: &[EvictedCell]) -> Result<(), String> {
    let n = u32::try_from(evicted.len()).map_err(|_| "evicted count exceeds u32")?;
    out.extend_from_slice(&n.to_le_bytes());
    for cell in evicted {
        for k in cell.key {
            out.extend_from_slice(&k.to_le_bytes());
        }
        out.extend_from_slice(&cell.count.to_le_bytes());
    }
    Ok(())
}

fn stub_output(name: &str, input: &[u8], mode: &str) -> Result<Vec<u8>, String> {
    let mut r = Reader::new(input);
    let mut out = Vec::new();
    match (name, mode) {
        ("ivox_add_lru", "zero") => {
            let _res = r.f32()?;
            let _nt = NearbyType::from_code(r.u8()?)?;
            let _cap = r.u32()?;
            let n_batches = r.u32()?;
            for _ in 0..n_batches {
                let n_pts = r.u32()? as usize;
                for _ in 0..n_pts {
                    let _ = r.pt4()?;
                }
            }
            r.finish()?;
            out.extend_from_slice(&0u32.to_le_bytes()); // next_pid
            out.extend_from_slice(&0u32.to_le_bytes()); // num_grids
            out.extend_from_slice(&0u32.to_le_bytes()); // num_points
            out.extend_from_slice(&0u64.to_le_bytes()); // hash_map
            out.extend_from_slice(&n_batches.to_le_bytes());
            for _ in 0..n_batches {
                out.extend_from_slice(&0u32.to_le_bytes());
            }
        }
        ("ivox_add_lru", "nan") => {
            // ivox_add_lru has no float fields in OUT, so emit an invalid record count/length mismatch
            // only if called directly; compare_ivox_golden.py treats format errors as exit 2.
            return Err("ivox_add_lru has no float output field for nan stub".into());
        }
        ("ivox_knn", "zero") => {
            let _res = r.f32()?;
            let _nt = NearbyType::from_code(r.u8()?)?;
            let _cap = r.u32()?;
            let n_pts = r.u32()? as usize;
            for _ in 0..n_pts {
                let _ = r.pt4()?;
            }
            let n_q = r.u32()?;
            out.extend_from_slice(&n_q.to_le_bytes());
            for _ in 0..n_q {
                let _x = r.f32()?;
                let _y = r.f32()?;
                let _z = r.f32()?;
                let _k = r.u32()?;
                let _mr = r.f64()?;
                out.push(0); // found
                out.extend_from_slice(&0u32.to_le_bytes()); // n_near
                out.push(0); // has_next
                out.extend_from_slice(&0u32.to_le_bytes()); // next_pid
                out.extend_from_slice(&0.0f64.to_le_bytes()); // next_dist
                out.push(0); // has_outside
                out.extend_from_slice(&0.0f64.to_le_bytes()); // outside_min
            }
            r.finish()?;
        }
        ("ivox_knn", "nan") => {
            out.extend_from_slice(&1u32.to_le_bytes());
            out.push(0);
            out.extend_from_slice(&0u32.to_le_bytes());
            out.push(0);
            out.extend_from_slice(&0u32.to_le_bytes());
            out.extend_from_slice(&f64::NAN.to_le_bytes());
            out.push(0);
            out.extend_from_slice(&0.0f64.to_le_bytes());
        }
        ("point_body_to_world", "zero") => {
            let _rot = r.mat3()?;
            let _pos = r.vec3()?;
            let _lr = r.mat3()?;
            let _lt = r.vec3()?;
            let n_pts = r.u32()? as usize;
            for _ in 0..n_pts {
                let _ = r.pt4()?;
            }
            r.finish()?;
            out.extend_from_slice(&0u32.to_le_bytes());
        }
        ("point_body_to_world", "nan") => {
            out.extend_from_slice(&1u32.to_le_bytes());
            push_pt4(
                &mut out,
                &Point4::new(f32::NAN, f32::NAN, f32::NAN, f32::NAN),
            );
        }
        ("s3c_init_map", "zero") => {
            let _res = r.f32()?;
            let _nt = NearbyType::from_code(r.u8()?)?;
            let _cap = r.u32()?;
            let _im_size = r.u32()?;
            let _lr = r.mat3()?;
            let _lt = r.vec3()?;
            let n_frames = r.u32()?;
            out.extend_from_slice(&n_frames.to_le_bytes());
            for _ in 0..n_frames {
                let _rot = r.mat3()?;
                let _pos = r.vec3()?;
                let n_pts = r.u32()? as usize;
                for _ in 0..n_pts {
                    let _ = r.pt4()?;
                }
                out.extend_from_slice(&0u32.to_le_bytes()); // n_world
                out.push(0); // created
                out.extend_from_slice(&0u32.to_le_bytes()); // first_pid
                out.extend_from_slice(&0u32.to_le_bytes()); // inserted
                out.extend_from_slice(&0u32.to_le_bytes()); // n_evicted
                out.extend_from_slice(&0u64.to_le_bytes()); // hash_map
            }
            r.finish()?;
        }
        ("s3c_init_map", "nan") => {
            out.extend_from_slice(&1u32.to_le_bytes());
            out.extend_from_slice(&1u32.to_le_bytes());
            push_pt4(
                &mut out,
                &Point4::new(f32::NAN, f32::NAN, f32::NAN, f32::NAN),
            );
            out.push(0);
            out.extend_from_slice(&0u32.to_le_bytes());
            out.extend_from_slice(&0u32.to_le_bytes());
            out.extend_from_slice(&0u32.to_le_bytes());
            out.extend_from_slice(&0u64.to_le_bytes());
        }
        ("s8_map_incremental", "zero") => {
            let _res = r.f32()?;
            let _nt = NearbyType::from_code(r.u8()?)?;
            let _cap = r.u32()?;
            let _fsize = r.f64()?;
            let n_init = r.u32()? as usize;
            for _ in 0..n_init {
                let _ = r.pt4()?;
            }
            let n_frames = r.u32()?;
            out.extend_from_slice(&n_frames.to_le_bytes());
            for _ in 0..n_frames {
                let n_world = r.u32()? as usize;
                for _ in 0..n_world {
                    let _ = r.pt4()?;
                    let n_near = r.u32()? as usize;
                    for _ in 0..n_near {
                        let _ = r.pt4()?;
                    }
                }
                out.extend_from_slice(&0u32.to_le_bytes()); // n_ins
                out.extend_from_slice(&0u32.to_le_bytes()); // first_pid
                out.extend_from_slice(&0u32.to_le_bytes()); // next_pid
                out.extend_from_slice(&0u32.to_le_bytes()); // n_ev
                out.extend_from_slice(&0u64.to_le_bytes()); // hash_map
            }
            r.finish()?;
        }
        ("s8_map_incremental", "nan") => {
            // s8_map_incremental has no float fields in OUT.
            return Err("s8_map_incremental has no float output field for nan stub".into());
        }
        _ => return Err(format!("unsupported stub ({name}, {mode})")),
    }
    Ok(out)
}

fn run_real(name: &str, input: &[u8]) -> Result<Vec<u8>, String> {
    let mut r = Reader::new(input);
    let mut out = Vec::new();
    match name {
        "ivox_add_lru" => {
            let resolution = r.f32()?;
            let nearby_type = NearbyType::from_code(r.u8()?)?;
            let capacity = r.u32()? as usize;
            let n_batches = r.u32()? as usize;
            if n_batches > r.rem() / 4 {
                return Err(format!(
                    "n_batches {n_batches} exceeds remaining {}",
                    r.rem()
                ));
            }
            let mut batches = Vec::with_capacity(n_batches);
            for _ in 0..n_batches {
                let n_pts = r.u32()? as usize;
                if n_pts > r.rem() / 16 {
                    return Err(format!("n_pts {n_pts} exceeds remaining {}", r.rem()));
                }
                let mut pts = Vec::with_capacity(n_pts);
                for _ in 0..n_pts {
                    pts.push(r.pt4()?);
                }
                batches.push(pts);
            }
            r.finish()?;

            let mut ivox = Ivox::new(IvoxOptions {
                resolution,
                nearby_type,
                capacity,
            });
            let mut all_evicted = Vec::with_capacity(n_batches);
            for batch in &batches {
                let mut ev = Vec::new();
                ivox.add_points(batch, Some(&mut ev));
                all_evicted.push(ev);
            }
            let num_grids =
                u32::try_from(ivox.num_valid_grids()).map_err(|_| "num_grids exceeds u32")?;
            let num_points =
                u32::try_from(ivox.num_points()).map_err(|_| "num_points exceeds u32")?;
            let n_batches_u32 =
                u32::try_from(all_evicted.len()).map_err(|_| "n_batches exceeds u32")?;

            out.extend_from_slice(&ivox.next_pid().to_le_bytes());
            out.extend_from_slice(&num_grids.to_le_bytes());
            out.extend_from_slice(&num_points.to_le_bytes());
            out.extend_from_slice(&hash_map(&ivox).to_le_bytes());
            out.extend_from_slice(&n_batches_u32.to_le_bytes());
            for ev in &all_evicted {
                push_evicted(&mut out, ev)?;
            }
        }
        "ivox_knn" => {
            let resolution = r.f32()?;
            let nearby_type = NearbyType::from_code(r.u8()?)?;
            let capacity = r.u32()? as usize;
            let n_pts = r.u32()? as usize;
            if n_pts > r.rem() / 16 {
                return Err(format!("n_pts {n_pts} exceeds remaining {}", r.rem()));
            }
            let mut pts = Vec::with_capacity(n_pts);
            for _ in 0..n_pts {
                pts.push(r.pt4()?);
            }
            let n_q = r.u32()? as usize;
            if n_q > r.rem() / 24 {
                return Err(format!("n_q {n_q} exceeds remaining {}", r.rem()));
            }
            let mut queries = Vec::with_capacity(n_q);
            for _ in 0..n_q {
                let q = Point4::new(r.f32()?, r.f32()?, r.f32()?, 0.0);
                let max_num = r.u32()? as i32;
                let max_range = r.f64()?;
                queries.push((q, max_num, max_range));
            }
            r.finish()?;

            let mut ivox = Ivox::new(IvoxOptions {
                resolution,
                nearby_type,
                capacity,
            });
            ivox.add_points(&pts, None);

            out.extend_from_slice(&u32::try_from(queries.len()).unwrap().to_le_bytes());
            for (q, max_num, max_range) in queries {
                let res = ivox.get_closest_point(q, max_num, max_range);
                out.push(u8::from(res.found));
                let n_near = u32::try_from(res.points.len()).map_err(|_| "n_near exceeds u32")?;
                out.extend_from_slice(&n_near.to_le_bytes());
                for i in 0..res.points.len() {
                    push_pt4(&mut out, &res.points[i]);
                    out.extend_from_slice(&res.pids[i].to_le_bytes());
                    out.extend_from_slice(&res.distances[i].to_le_bytes());
                }
                match res.next {
                    Some(next) => {
                        out.push(1);
                        out.extend_from_slice(&next.pid.to_le_bytes());
                        out.extend_from_slice(&next.dist.to_le_bytes());
                    }
                    None => {
                        out.push(0);
                        out.extend_from_slice(&0u32.to_le_bytes());
                        out.extend_from_slice(&0.0f64.to_le_bytes());
                    }
                }
                match res.outside_min {
                    Some(om) => {
                        out.push(1);
                        out.extend_from_slice(&om.to_le_bytes());
                    }
                    None => {
                        out.push(0);
                        out.extend_from_slice(&0.0f64.to_le_bytes());
                    }
                }
            }
        }
        "point_body_to_world" => {
            let rot = r.mat3()?;
            let pos = r.vec3()?;
            let lidar_r = r.mat3()?;
            let lidar_t = r.vec3()?;
            let n_pts = r.u32()? as usize;
            if n_pts > r.rem() / 16 {
                return Err(format!("n_pts {n_pts} exceeds remaining {}", r.rem()));
            }
            let mut pts = Vec::with_capacity(n_pts);
            for _ in 0..n_pts {
                pts.push(r.pt4()?);
            }
            r.finish()?;

            out.extend_from_slice(&u32::try_from(pts.len()).unwrap().to_le_bytes());
            for p in &pts {
                let w = point_body_to_world(&rot, &pos, &lidar_r, &lidar_t, p);
                push_pt4(&mut out, &w);
            }
        }
        "s3c_init_map" => {
            let resolution = r.f32()?;
            let nearby_type = NearbyType::from_code(r.u8()?)?;
            let capacity = r.u32()? as usize;
            let init_map_size = r.u32()? as usize;
            let lidar_r = r.mat3()?;
            let lidar_t = r.vec3()?;
            let n_frames = r.u32()? as usize;
            if n_frames > r.rem() / 100 {
                return Err(format!("n_frames {n_frames} exceeds remaining {}", r.rem()));
            }
            let mut frames = Vec::with_capacity(n_frames);
            for _ in 0..n_frames {
                let rot = r.mat3()?;
                let pos = r.vec3()?;
                let n_pts = r.u32()? as usize;
                if n_pts > r.rem() / 16 {
                    return Err(format!("n_pts {n_pts} exceeds remaining {}", r.rem()));
                }
                let mut pts = Vec::with_capacity(n_pts);
                for _ in 0..n_pts {
                    pts.push(r.pt4()?);
                }
                frames.push((rot, pos, pts));
            }
            r.finish()?;

            let mut ivox = Ivox::new(IvoxOptions {
                resolution,
                nearby_type,
                capacity,
            });
            let mut acc = InitMapAccumulator::new();
            out.extend_from_slice(&u32::try_from(frames.len()).unwrap().to_le_bytes());
            for (rot, pos, pts) in &frames {
                let res = acc
                    .init_map_frame(&mut ivox, init_map_size, rot, pos, &lidar_r, &lidar_t, pts)
                    .map_err(|e| format!("PID overflow in s3c_init_map: {e:?}"))?;
                let n_world =
                    u32::try_from(res.world_points.len()).map_err(|_| "n_world exceeds u32")?;
                out.extend_from_slice(&n_world.to_le_bytes());
                for p in &res.world_points {
                    push_pt4(&mut out, p);
                }
                out.push(u8::from(res.created));
                if res.created {
                    out.extend_from_slice(&res.first_pid.to_le_bytes());
                    out.extend_from_slice(&res.inserted.to_le_bytes());
                    push_evicted(&mut out, &res.evicted)?;
                    out.extend_from_slice(&hash_map(&ivox).to_le_bytes());
                } else {
                    out.extend_from_slice(&0u32.to_le_bytes());
                    out.extend_from_slice(&0u32.to_le_bytes());
                    out.extend_from_slice(&0u32.to_le_bytes());
                    out.extend_from_slice(&0u64.to_le_bytes());
                }
            }
        }
        "s8_map_incremental" => {
            let resolution = r.f32()?;
            let nearby_type = NearbyType::from_code(r.u8()?)?;
            let capacity = r.u32()? as usize;
            let filter_size_map_min = r.f64()?;
            let n_init = r.u32()? as usize;
            if n_init > r.rem() / 16 {
                return Err(format!("n_init {n_init} exceeds remaining {}", r.rem()));
            }
            let mut init_pts = Vec::with_capacity(n_init);
            for _ in 0..n_init {
                init_pts.push(r.pt4()?);
            }
            let n_frames = r.u32()? as usize;
            if n_frames > r.rem() / 4 {
                return Err(format!("n_frames {n_frames} exceeds remaining {}", r.rem()));
            }
            let mut frames = Vec::with_capacity(n_frames);
            for _ in 0..n_frames {
                let n_world = r.u32()? as usize;
                if n_world > r.rem() / 20 {
                    return Err(format!("n_world {n_world} exceeds remaining {}", r.rem()));
                }
                let mut world = Vec::with_capacity(n_world);
                let mut near = Vec::with_capacity(n_world);
                for _ in 0..n_world {
                    world.push(r.pt4()?);
                    let n_near = r.u32()? as usize;
                    if n_near > r.rem() / 16 {
                        return Err(format!("n_near {n_near} exceeds remaining {}", r.rem()));
                    }
                    let mut np = Vec::with_capacity(n_near);
                    for _ in 0..n_near {
                        np.push(r.pt4()?);
                    }
                    near.push(np);
                }
                frames.push((world, near));
            }
            r.finish()?;

            let mut ivox = Ivox::new(IvoxOptions {
                resolution,
                nearby_type,
                capacity,
            });
            if !init_pts.is_empty() {
                ivox.add_points(&init_pts, None);
            }
            out.extend_from_slice(&u32::try_from(frames.len()).unwrap().to_le_bytes());
            for (world, near) in &frames {
                let res = map_incremental(&mut ivox, filter_size_map_min, world, near)
                    .map_err(|e| format!("PID overflow in s8_map_incremental: {e:?}"))?;
                let n_ins = u32::try_from(res.inserted.len()).map_err(|_| "n_ins exceeds u32")?;
                out.extend_from_slice(&n_ins.to_le_bytes());
                for idx in &res.inserted {
                    out.extend_from_slice(&idx.to_le_bytes());
                }
                out.extend_from_slice(&res.first_pid.to_le_bytes());
                out.extend_from_slice(&res.next_pid.to_le_bytes());
                push_evicted(&mut out, &res.evicted)?;
                out.extend_from_slice(&hash_map(&ivox).to_le_bytes());
            }
        }
        other => return Err(format!("unknown component: {other}")),
    }
    Ok(out)
}

fn run() -> Result<(), String> {
    let args: Vec<String> = env::args().collect();
    if args.len() != 3 {
        return Err(format!("usage: {} <base_dir> <out_dir>", args[0]));
    }
    let base_dir = Path::new(&args[1]);
    let out_dir = Path::new(&args[2]);
    let stub = env::var("POINTLIO_IVOX_STUB").unwrap_or_else(|_| "real".to_string());
    if !matches!(stub.as_str(), "real" | "nan" | "zero") {
        return Err(format!("invalid POINTLIO_IVOX_STUB: {stub}"));
    }
    let component_filter = env::var("POINTLIO_IVOX_COMPONENT").unwrap_or_default();
    if !component_filter.is_empty() && !COMPONENTS.iter().any(|(_, n)| *n == component_filter) {
        return Err(format!(
            "unknown POINTLIO_IVOX_COMPONENT: {component_filter}"
        ));
    }

    for &(cid, name) in COMPONENTS {
        if !component_filter.is_empty() && component_filter != name {
            continue;
        }
        let in_path = base_dir.join(format!("{name}.bin"));
        let bytes = fs::read(&in_path).map_err(|e| format!("read {}: {e}", in_path.display()))?;
        let base_recs = decode(&bytes, cid)?;
        let mut out_recs = Vec::with_capacity(base_recs.len());
        for rec in base_recs {
            let output = match stub.as_str() {
                "real" => run_real(name, &rec.input)?,
                "nan" => {
                    // For integer-only components (ivox_add_lru, s8_map_incremental), emit a valid
                    // zero-shaped record so a full run reaches ivox_knn and exits 2 specifically on NaN.
                    match stub_output(name, &rec.input, "nan") {
                        Ok(o) => o,
                        Err(_) => stub_output(name, &rec.input, "zero")?,
                    }
                }
                "zero" => stub_output(name, &rec.input, "zero")?,
                _ => unreachable!(),
            };
            out_recs.push(RawRecord {
                input: rec.input,
                output,
            });
        }
        let encoded = encode(cid, &out_recs)?;
        let out_path = out_dir.join(format!("{name}.bin"));
        let mut file = fs::File::create(&out_path)
            .map_err(|e| format!("create {}: {e}", out_path.display()))?;
        file.write_all(&encoded)
            .map_err(|e| format!("write {}: {e}", out_path.display()))?;
        println!(
            "WROTE {name}.bin ({} records, {} bytes)",
            out_recs.len(),
            encoded.len()
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("ERROR: {err}");
            ExitCode::from(2)
        }
    }
}
