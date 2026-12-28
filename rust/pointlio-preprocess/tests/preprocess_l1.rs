//! L1 unit tests for pointlio-preprocess (S2a, S2b, S3a, S3b, PLIN/ROS1 decode).
#![deny(unsafe_code)]

use pointlio_preprocess::{
    imu::{ImuProcess, init_attitude, set_init},
    lidar::{preprocess_avia, preprocess_ouster},
    plin::{
        PLIN_KIND_IMU, PLIN_KIND_LIVOX, PLIN_KIND_POINTCLOUD2, PlinReader, PlinRecord,
        decode_custom_msg, decode_imu, decode_pointcloud2_ouster,
    },
    types::{AviaPoint, ImuSample, Mat3, OusterPoint, Point5, PreprocessError, Vec3},
    voxel::{downsample_frame, sort_by_time_and_remap, stable_voxel_grid, time_compressing},
};
use std::io::Cursor;

struct Rng(u64);

impl Rng {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        let t = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
        lo + (hi - lo) * t
    }

    fn normal(&mut self) -> f64 {
        let u1 = self.uniform(1e-12, 1.0);
        let u2 = self.uniform(0.0, std::f64::consts::TAU);
        (-2.0 * u1.ln()).sqrt() * u2.cos()
    }
}

fn assert_point_bits(got: &Point5, expected: &Point5, ctx: &str) {
    assert_eq!(got.x.to_bits(), expected.x.to_bits(), "{ctx}: x bits");
    assert_eq!(got.y.to_bits(), expected.y.to_bits(), "{ctx}: y bits");
    assert_eq!(got.z.to_bits(), expected.z.to_bits(), "{ctx}: z bits");
    assert_eq!(
        got.intensity.to_bits(),
        expected.intensity.to_bits(),
        "{ctx}: intensity bits"
    );
    assert_eq!(
        got.curvature.to_bits(),
        expected.curvature.to_bits(),
        "{ctx}: curvature bits"
    );
}

fn avia_pt(
    offset_time: u32,
    x: f32,
    y: f32,
    z: f32,
    reflectivity: u8,
    tag: u8,
    line: u8,
) -> AviaPoint {
    AviaPoint {
        offset_time,
        x,
        y,
        z,
        reflectivity,
        tag,
        line,
    }
}

fn ouster_pt(x: f32, y: f32, z: f32, intensity: f32, t: u32) -> OusterPoint {
    OusterPoint {
        x,
        y,
        z,
        intensity,
        t,
        ..OusterPoint::default()
    }
}

fn pt5(x: f32, y: f32, z: f32, intensity: f32, curvature: f32) -> Point5 {
    Point5 {
        x,
        y,
        z,
        intensity,
        curvature,
    }
}

fn eye3() -> Mat3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

fn norm3(v: &Vec3) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn sub3(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn mul_vec3(m: &Mat3, v: &Vec3) -> Vec3 {
    std::array::from_fn(|r| m[r][0] * v[0] + m[r][1] * v[1] + m[r][2] * v[2])
}

fn mul_t_vec3(m: &Mat3, v: &Vec3) -> Vec3 {
    std::array::from_fn(|c| m[0][c] * v[0] + m[1][c] * v[1] + m[2][c] * v[2])
}

fn det3(r: &Mat3) -> f64 {
    r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
        - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
        + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0])
}

fn max_ortho_err(r: &Mat3) -> f64 {
    let mut err = 0.0_f64;
    for row in 0..3 {
        for col in 0..3 {
            let dot = r[0][row] * r[0][col] + r[1][row] * r[1][col] + r[2][row] * r[2][col];
            let target = if row == col { 1.0 } else { 0.0 };
            err = err.max((dot - target).abs());
        }
    }
    err
}

fn max_abs_diff3(a: &Mat3, b: &Mat3) -> f64 {
    let mut err = 0.0_f64;
    for r in 0..3 {
        for c in 0..3 {
            err = err.max((a[r][c] - b[r][c]).abs());
        }
    }
    err
}

fn rotate_axis_angle(axis: &Vec3, angle: f64, v: &Vec3) -> Vec3 {
    let n = norm3(axis);
    let u = axis.map(|x| x / n);
    let (s, c) = angle.sin_cos();
    let dot = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let cross = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    std::array::from_fn(|i| v[i] * c + cross[i] * s + u[i] * dot * (1.0 - c))
}

fn push_ros_header(buf: &mut Vec<u8>, seq: u32, sec: u32, nsec: u32, frame_id: &str) {
    buf.extend_from_slice(&seq.to_le_bytes());
    buf.extend_from_slice(&sec.to_le_bytes());
    buf.extend_from_slice(&nsec.to_le_bytes());
    buf.extend_from_slice(&(frame_id.len() as u32).to_le_bytes());
    buf.extend_from_slice(frame_id.as_bytes());
}

fn push_string(buf: &mut Vec<u8>, s: &str) {
    buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
    buf.extend_from_slice(s.as_bytes());
}

fn push_point_field(buf: &mut Vec<u8>, name: &str, offset: u32, datatype: u8, count: u32) {
    push_string(buf, name);
    buf.extend_from_slice(&offset.to_le_bytes());
    buf.push(datatype);
    buf.extend_from_slice(&count.to_le_bytes());
}

type PlinEntry = (u8, u32, u32, u32, u32, Vec<u8>);

fn make_plin_bytes(records: &[PlinEntry]) -> Vec<u8> {
    let mut buf = Vec::new();
    buf.extend_from_slice(b"PLIOIN01");
    buf.extend_from_slice(&1u32.to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes());
    for (kind, bsec, bnsec, ssec, snsec, payload) in records {
        buf.push(*kind);
        buf.extend_from_slice(&[0u8; 3]);
        buf.extend_from_slice(&bsec.to_le_bytes());
        buf.extend_from_slice(&bnsec.to_le_bytes());
        buf.extend_from_slice(&ssec.to_le_bytes());
        buf.extend_from_slice(&snsec.to_le_bytes());
        buf.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        buf.extend_from_slice(payload);
    }
    buf
}

// --- S2a: Avia ---

#[test]
fn s2a_avia_filters_line_tag_stride_range_and_duplicates_bl020() {
    let pts = vec![
        avia_pt(100_000, 1.0, 0.0, 0.0, 10, 0x00, 0),
        avia_pt(200_000, 2.0, 0.0, 0.0, 20, 0x00, 0),
        avia_pt(300_000, 3.0, 0.0, 0.0, 30, 0x10, 5),
        avia_pt(400_000, 4.0, 0.0, 0.0, 40, 0x00, 6),
        avia_pt(500_000, 5.0, 0.0, 0.0, 50, 0x20, 1),
        avia_pt(600_000, 6.0, 0.0, 0.0, 60, 0x30, 1),
        avia_pt(700_000, 7.0, 0.0, 0.0, 70, 0x00, 1),
        avia_pt(800_000, 0.49, 0.0, 0.0, 80, 0x00, 1),
        avia_pt(900_000, 9.0, 0.0, 0.0, 90, 0x00, 1),
        avia_pt(1_000_000, 100.1, 0.0, 0.0, 100, 0x00, 1),
        avia_pt(1_100_000, 1.0, 0.0, 0.0, 110, 0x00, 1),
        avia_pt(1_234_567, 0.5, 0.0, 0.0, 120, 0x10, 2),
        avia_pt(1_300_000, 0.0, 0.0, 0.0, 130, 0x00, 2),
        avia_pt(1_400_000, 0.5, 0.0, 0.0, 140, 0x00, 2),
    ];
    let res = preprocess_avia(pts.len(), &pts, 6, 2, 0.5, 100.0).unwrap();
    assert_eq!(res.source_indices, vec![2, 11, 13]);
    assert_point_bits(
        &res.points[0],
        &pt5(3.0, 0.0, 0.0, 30.0, 300_000.0_f32 / 1_000_000.0_f32),
        "idx 2",
    );
    assert_point_bits(
        &res.points[1],
        &pt5(0.5, 0.0, 0.0, 120.0, 1_234_567.0_f32 / 1_000_000.0_f32),
        "idx 11",
    );
    assert_point_bits(
        &res.points[2],
        &pt5(0.5, 0.0, 0.0, 140.0, 1_400_000.0_f32 / 1_000_000.0_f32),
        "idx 13",
    );

    let just_below_blind = 0.5_f32.next_down();
    let dup = vec![
        avia_pt(0, 1.0, 0.0, 0.0, 1, 0x00, 0),
        avia_pt(1, 2.0, 0.0, 0.0, 2, 0x00, 0),
        avia_pt(2, 2.0, 5e-8, 0.0, 3, 0x00, 0),
        avia_pt(3, 2.0, 2e-7, 0.0, 4, 0x00, 0),
        avia_pt(4, 1.0, 0.0, 0.0, 5, 0x00, 0),
        avia_pt(5, 1.0, 0.0, 0.0, 6, 0x20, 0),
        avia_pt(6, 1.0, 0.0, 0.0, 7, 0x00, 0),
        avia_pt(7, just_below_blind, 0.0, 0.0, 8, 0x00, 0),
        avia_pt(8, 0.5, 0.0, 0.0, 9, 0x00, 0),
        avia_pt(9, 100.0, 0.0, 0.0, 10, 0x00, 0),
        avia_pt(10, 100.0, 0.0, 0.0, 11, 0x00, 0),
    ];
    let dup_res = preprocess_avia(dup.len(), &dup, 6, 1, 0.5, 100.0).unwrap();
    assert_eq!(dup_res.source_indices, vec![1, 3, 4, 6, 9]);
}

#[test]
fn s2a_avia_empty_and_point_num_exceeds_bl022() {
    let pts = vec![
        avia_pt(0, 1.0, 0.0, 0.0, 1, 0x00, 0),
        avia_pt(1, 0.1, 0.0, 0.0, 2, 0x00, 0),
        avia_pt(2, 2.0, 0.0, 0.0, 3, 0x00, 6),
    ];
    let res = preprocess_avia(pts.len(), &pts, 6, 1, 0.5, 1000.0).unwrap();
    assert!(res.points.is_empty());
    assert!(res.source_indices.is_empty());

    let err = preprocess_avia(4, &pts, 6, 1, 0.5, 1000.0).unwrap_err();
    assert_eq!(
        err,
        PreprocessError::PointNumExceedsPoints {
            point_num: 4,
            actual: 3
        }
    );
    assert_eq!(
        preprocess_avia(0, &[], 6, 0, 0.5, 1000.0).unwrap_err(),
        PreprocessError::InvalidFilterNum(0)
    );
}

// --- S2a: Ouster ---

#[test]
fn s2a_ouster_filters_stride_range_nan_and_time_units() {
    let nan = f32::NAN;
    let raw = vec![
        ouster_pt(5.0, 0.0, 0.0, 10.0, 1_234_567),
        ouster_pt(6.0, 0.0, 0.0, 20.0, 2_000_000),
        ouster_pt(3.99, 0.0, 0.0, 30.0, 3_000_000),
        ouster_pt(7.0, 0.0, 0.0, 40.0, 4_000_000),
        ouster_pt(nan, 5.0, 0.0, 50.0, 5_000_000),
        ouster_pt(7.0, 0.0, 0.0, 60.0, 6_000_000),
        ouster_pt(5.0, nan, 0.0, 70.0, 7_000_000),
        ouster_pt(8.0, 0.0, 0.0, 80.0, 8_000_000),
        ouster_pt(4.0, 0.0, 0.0, 90.0, 9_000_000),
        ouster_pt(10.0, 0.0, 0.0, 100.0, 10_000_000),
        ouster_pt(5.0, 0.0, nan, 110.0, 11_000_000),
        ouster_pt(11.0, 0.0, 0.0, 120.0, 12_000_000),
        ouster_pt(100.1, 0.0, 0.0, 130.0, 13_000_000),
        ouster_pt(12.0, 0.0, 0.0, 140.0, 14_000_000),
        ouster_pt(100.0, 0.0, 0.0, 150.0, 15_000_000),
    ];
    for (unit, scale) in [
        (0, 1.0e3_f32),
        (1, 1.0_f32),
        (2, 1.0e-3_f32),
        (3, 1.0e-6_f32),
        (99, 1.0_f32),
    ] {
        let res = preprocess_ouster(&raw, 2, unit, 4.0, 100.0).unwrap();
        assert_eq!(res.source_indices, vec![0, 8, 14], "unit={unit}");
        for (k, &src_idx) in res.source_indices.iter().enumerate() {
            let src = raw[src_idx as usize];
            let exp = pt5(src.x, src.y, src.z, src.intensity, (src.t as f32) * scale);
            assert_point_bits(&res.points[k], &exp, &format!("unit={unit} k={k}"));
        }
    }
    let empty = preprocess_ouster(&[], 4, 3, 4.0, 1000.0).unwrap();
    assert!(empty.points.is_empty());
    assert!(empty.source_indices.is_empty());
}

// --- PLIN / ROS1 decode ---

#[test]
fn plin_reader_and_ros1_decoders_follow_contract_and_bl003() {
    // IMU payload
    let mut imu_p = Vec::new();
    push_ros_header(&mut imu_p, 7, 10, 20, "imu");
    for v in [0.0_f64, 0.0, 0.0, 1.0] {
        imu_p.extend_from_slice(&v.to_le_bytes());
    }
    for _ in 0..9 {
        imu_p.extend_from_slice(&0.0_f64.to_le_bytes());
    }
    for v in [0.1_f64, -0.2, 0.3] {
        imu_p.extend_from_slice(&v.to_le_bytes());
    }
    for _ in 0..9 {
        imu_p.extend_from_slice(&0.0_f64.to_le_bytes());
    }
    for v in [0.0_f64, 0.0, 9.81] {
        imu_p.extend_from_slice(&v.to_le_bytes());
    }
    for _ in 0..9 {
        imu_p.extend_from_slice(&0.0_f64.to_le_bytes());
    }

    // CustomMsg payload
    let mut livox_p = Vec::new();
    push_ros_header(&mut livox_p, 1, 11, 22, "livox");
    livox_p.extend_from_slice(&123_456u64.to_le_bytes());
    livox_p.extend_from_slice(&1u32.to_le_bytes());
    livox_p.push(3);
    livox_p.extend_from_slice(&[0u8; 3]);
    livox_p.extend_from_slice(&1u32.to_le_bytes()); // points.len()
    livox_p.extend_from_slice(&500_000u32.to_le_bytes());
    for v in [1.0_f32, 2.0, 3.0] {
        livox_p.extend_from_slice(&v.to_le_bytes());
    }
    livox_p.extend_from_slice(&[42, 0x10, 2]);

    // PointCloud2 payload with reordered fields + extra dummy field (BL-003)
    let make_pc2 = |bigendian: u8, include_t: bool, t_dtype: u8| {
        let mut p = Vec::new();
        push_ros_header(&mut p, 2, 12, 34, "os");
        p.extend_from_slice(&1u32.to_le_bytes()); // height
        p.extend_from_slice(&1u32.to_le_bytes()); // width
        let n_fields = if include_t { 6u32 } else { 5u32 };
        p.extend_from_slice(&n_fields.to_le_bytes());
        push_point_field(&mut p, "dummy", 0, 7, 1);
        if include_t {
            push_point_field(&mut p, "t", 4, t_dtype, 1);
        }
        push_point_field(&mut p, "z", 8, 7, 1);
        push_point_field(&mut p, "intensity", 12, 7, 1);
        push_point_field(&mut p, "y", 16, 7, 1);
        push_point_field(&mut p, "x", 20, 7, 1);
        p.push(bigendian);
        p.extend_from_slice(&24u32.to_le_bytes()); // point_step
        p.extend_from_slice(&24u32.to_le_bytes()); // row_step
        p.extend_from_slice(&24u32.to_le_bytes()); // data.len()
        p.extend_from_slice(&99.0_f32.to_le_bytes()); // dummy
        p.extend_from_slice(&123_456u32.to_le_bytes()); // t
        p.extend_from_slice(&3.0_f32.to_le_bytes()); // z
        p.extend_from_slice(&44.0_f32.to_le_bytes()); // intensity
        p.extend_from_slice(&2.0_f32.to_le_bytes()); // y
        p.extend_from_slice(&1.0_f32.to_le_bytes()); // x
        p.push(1); // is_dense
        p
    };

    let bytes = make_plin_bytes(&[
        (PLIN_KIND_IMU, 10, 20, 10, 20, imu_p.clone()),
        (PLIN_KIND_LIVOX, 11, 22, 11, 22, livox_p),
        (PLIN_KIND_POINTCLOUD2, 12, 34, 12, 34, make_pc2(0, true, 6)),
    ]);
    let mut reader = PlinReader::new(Cursor::new(bytes)).unwrap();
    let r0 = reader.next_record().unwrap().unwrap();
    let r1 = reader.next_record().unwrap().unwrap();
    let r2 = reader.next_record().unwrap().unwrap();
    assert!(reader.next_record().unwrap().is_none());

    let imu = decode_imu(&r0).unwrap();
    assert_eq!(imu.angular_velocity, [0.1, -0.2, 0.3]);
    assert_eq!(imu.linear_acceleration, [0.0, 0.0, 9.81]);

    let cm = decode_custom_msg(&r1).unwrap();
    assert_eq!(cm.timebase, 123_456);
    assert_eq!(cm.point_num, 1);
    assert_eq!(cm.points[0], avia_pt(500_000, 1.0, 2.0, 3.0, 42, 0x10, 2));

    let pc = decode_pointcloud2_ouster(&r2).unwrap();
    assert_eq!(pc.points.len(), 1);
    assert_eq!(pc.points[0].x, 1.0);
    assert_eq!(pc.points[0].y, 2.0);
    assert_eq!(pc.points[0].z, 3.0);
    assert_eq!(pc.points[0].intensity, 44.0);
    assert_eq!(pc.points[0].t, 123_456);

    // Trailing byte rejected
    let mut bad_trail = imu_p.clone();
    bad_trail.push(0);
    assert!(
        decode_imu(&PlinRecord {
            kind: PLIN_KIND_IMU,
            bag_sec: 10,
            bag_nsec: 20,
            stamp_sec: 10,
            stamp_nsec: 20,
            payload: bad_trail,
        })
        .is_err()
    );
    // Stamp mismatch rejected
    assert!(
        decode_imu(&PlinRecord {
            kind: PLIN_KIND_IMU,
            bag_sec: 10,
            bag_nsec: 20,
            stamp_sec: 10,
            stamp_nsec: 21,
            payload: imu_p,
        })
        .is_err()
    );
    // PointCloud2 errors: bigendian, missing field, wrong datatype
    for bad in [
        make_pc2(1, true, 6),
        make_pc2(0, false, 6),
        make_pc2(0, true, 7),
    ] {
        assert!(
            decode_pointcloud2_ouster(&PlinRecord {
                kind: PLIN_KIND_POINTCLOUD2,
                bag_sec: 12,
                bag_nsec: 34,
                stamp_sec: 12,
                stamp_nsec: 34,
                payload: bad,
            })
            .is_err()
        );
    }
}

// --- S2b: StableVoxelGrid, sort_by_time_and_remap, time_compressing ---

#[test]
fn s2b_voxel_empty_and_nonfinite_bl015_bl029_bl031() {
    let (empty, assign) = stable_voxel_grid(&[], 0.5);
    assert!(empty.is_empty());
    assert!(assign.is_empty());

    let all_bad = vec![
        pt5(f32::NAN, 1.0, 2.0, 1.0, 0.0),
        pt5(f32::INFINITY, f32::NEG_INFINITY, 0.0, 2.0, 1.0),
    ];
    let (out, assign) = stable_voxel_grid(&all_bad, 0.5);
    assert!(out.is_empty());
    assert_eq!(assign, vec![u32::MAX, u32::MAX]);

    let mixed = vec![
        pt5(f32::NAN, 0.0, 0.0, 1.0, 0.0),
        pt5(1.1, 2.2, 3.3, 10.0, 5.0),
        pt5(f32::INFINITY, 0.0, 0.0, 2.0, 6.0),
    ];
    let (out, assign) = stable_voxel_grid(&mixed, 0.5);
    assert_eq!(out.len(), 1);
    assert_eq!(assign, vec![u32::MAX, 0, u32::MAX]);
    assert_point_bits(&out[0], &mixed[1], "mixed finite");
}

#[test]
fn s2b_voxel_sums_in_input_order_and_stable_sort_bl007() {
    let pts = vec![
        pt5(0.1, 0.1, 0.1, 1.0e7, 1.0),
        pt5(0.2, 0.1, 0.1, 1.0, 1.0),
        pt5(0.3, 0.1, 0.1, 1.0, 1.0),
        pt5(0.4, 0.1, 0.1, -1.0e7, 1.0),
        pt5(0.5, 0.1, 0.1, 0.25, 1.0),
        pt5(0.6, 0.1, 0.1, 0.25, 1.0),
    ];
    let mut exp_i = 0.0_f32;
    for p in &pts {
        exp_i += p.intensity;
    }
    exp_i /= pts.len() as f32;
    let res = downsample_frame(&pts, 1.0);
    assert_eq!(res.points.len(), 1);
    assert_eq!(res.points[0].intensity.to_bits(), exp_i.to_bits());
    assert_eq!(res.assignment, vec![0; 6]);
    assert_eq!(res.time_seq, vec![1]);

    // Tie stability including -0.0 == +0.0
    let mut tied = vec![
        pt5(0.0, 0.0, 0.0, 1.0, 5.0),
        pt5(1.0, 0.0, 0.0, 2.0, -0.0),
        pt5(2.0, 0.0, 0.0, 3.0, 0.0),
        pt5(3.0, 0.0, 0.0, 4.0, 5.0),
    ];
    let mut assign = vec![0, 1, 2, 3];
    sort_by_time_and_remap(&mut tied, &mut assign);
    let intensities: Vec<f32> = tied.iter().map(|p| p.intensity).collect();
    assert_eq!(intensities, vec![2.0, 3.0, 1.0, 4.0]);
    assert_eq!(assign, vec![2, 0, 1, 3]);

    // Grid index overflow branch copies input and then sorts by time
    let huge = vec![
        pt5(0.0, 0.0, 0.0, 1.0, 3.0),
        pt5(5000.0, 5000.0, 5000.0, 2.0, 1.0),
        pt5(100.0, 0.0, 0.0, 3.0, 1.0),
    ];
    let res_ov = downsample_frame(&huge, 0.01);
    assert_eq!(res_ov.points.len(), 3);
    assert_eq!(
        res_ov
            .points
            .iter()
            .map(|p| p.intensity)
            .collect::<Vec<_>>(),
        vec![2.0, 3.0, 1.0]
    );
    assert_eq!(res_ov.time_seq, vec![2, 1]);
    assert_eq!(res_ov.assignment, vec![2, 0, 1]);
}

#[test]
fn s2b_time_compressing_splits_strict_increases_and_empty_bl017() {
    for (ts, expected) in [
        (vec![1.0_f32], vec![1u32]),
        (vec![1.0, 1.0, 1.0], vec![3]),
        (vec![1.0, 2.0, 3.0], vec![1, 1, 1]),
        (vec![0.0, 0.0, 1.5, 1.5, 1.5, 2.0], vec![2, 3, 1]),
        (vec![0.0, 1.0, 1.0, 2.0, 3.0, 3.0], vec![1, 2, 1, 2]),
    ] {
        let cloud: Vec<Point5> = ts.iter().map(|&t| pt5(0.0, 0.0, 0.0, 0.0, t)).collect();
        let seq = time_compressing(&cloud);
        assert_eq!(seq, expected);
        assert_eq!(seq.iter().sum::<u32>() as usize, ts.len());
    }
    assert_eq!(time_compressing(&[]), vec![1]);
}

// --- S3a: ImuProcess ---

#[test]
fn s3a_imu_init_accumulates_bl013_and_respects_max_ini_count() {
    let mut rng = Rng(20261222);
    let mut proc = ImuProcess::new();
    let mut imus = Vec::new();
    let mut seen_acc = Vec::new();
    for _ in 0..3 {
        for _ in 0..5 {
            imus.push(ImuSample {
                angular_velocity: [
                    rng.uniform(-3.0, 3.0),
                    rng.uniform(-3.0, 3.0),
                    rng.uniform(-3.0, 3.0),
                ],
                linear_acceleration: [
                    rng.uniform(-12.0, 12.0),
                    rng.uniform(-12.0, 12.0),
                    rng.uniform(-12.0, 12.0),
                ],
            });
        }
        for s in &imus {
            seen_acc.push(s.linear_acceleration);
        }
        assert!(proc.process(&imus, &[]).is_none());
        assert!(proc.imu_need_init);
        assert!(!proc.after_imu_init);
    }
    assert_eq!(seen_acc.len(), 30);
    let mut sum = [0.0; 3];
    let mut sum_gyr = [0.0; 3];
    let mut idx = 0usize;
    for count in [5usize, 10, 15] {
        for s in &imus[..count] {
            for (slot, val) in sum_gyr.iter_mut().zip(s.angular_velocity) {
                *slot += val;
            }
            idx += 1;
        }
    }
    assert_eq!(idx, 30);
    for a in &seen_acc {
        for k in 0..3 {
            sum[k] += a[k];
        }
    }
    let exp = sum.map(|x| x / 30.0);
    let exp_gyr = sum_gyr.map(|x| x / 30.0);
    assert!(norm3(&sub3(&proc.mean_acc, &exp)) <= 1e-13 * norm3(&exp).max(1.0));
    assert!(norm3(&sub3(&proc.mean_gyr, &exp_gyr)) <= 1e-13 * norm3(&exp_gyr).max(1.0));

    // Boundary at MAX_INI_COUNT = 100
    let mut p = ImuProcess::new();
    let marker = vec![pt5(7.5, 0.0, 0.0, 0.0, 0.0)];
    let mut batch: Vec<ImuSample> = (0..99)
        .map(|_| ImuSample {
            angular_velocity: [0.01, -0.02, 0.03],
            linear_acceleration: [0.0, 0.0, 9.81],
        })
        .collect();
    assert!(p.process(&batch, &marker).is_none());
    assert!(p.imu_need_init);
    assert!(!p.after_imu_init);
    batch.push(ImuSample {
        angular_velocity: [0.01, -0.02, 0.03],
        linear_acceleration: [0.0, 0.0, 9.81],
    });
    let out1 = p.process(&batch, &marker).unwrap();
    assert!(!p.imu_need_init);
    assert!(!p.after_imu_init);
    assert_eq!(out1[0].x, 7.5);
    let out2 = p.process(&batch, &marker).unwrap();
    assert!(p.after_imu_init);
    assert_eq!(out2[0].x, 7.5);

    // Empty IMU does nothing
    let mut p_empty = ImuProcess::new();
    p_empty.mean_acc = [1.0, 2.0, 3.0];
    assert!(p_empty.process(&[], &marker).is_none());
    assert!(p_empty.b_first_frame);
    assert_eq!(p_empty.mean_acc, [1.0, 2.0, 3.0]);
}

// --- S3b: set_init / init_attitude ---

#[test]
fn s3b_parallel_antiparallel_bl009_and_general_angles() {
    let oblique = [1.0_f64, -2.0, 3.0];
    let on = norm3(&oblique);
    let gravs = [
        [0.0, 0.0, -9.81],
        [0.0, 0.0, 9.81],
        [9.81, 0.0, 0.0],
        [-9.81, 0.0, 0.0],
        [0.0, 9.81, 0.0],
        oblique.map(|x| x / on * 9.81),
    ];

    // Branch 0: parallel + tiny angle 5e-7
    for g in gravs {
        let (branch, r) = set_init(&g, &g);
        assert_eq!(branch, 0);
        assert_eq!(max_abs_diff3(&r, &eye3()), 0.0);

        let mut ortho = [
            g[1] * 0.0 - g[2] * 0.0,
            g[2] * 1.0 - g[0] * 0.0,
            g[0] * 0.0 - g[1] * 1.0,
        ];
        if norm3(&ortho) < 1e-6 {
            ortho = [g[2], 0.0, -g[0]];
        }
        let t_small = rotate_axis_angle(&ortho, 5e-7, &g);
        let (b_small, r_small) = set_init(&g, &t_small);
        assert_eq!(b_small, 0);
        assert_eq!(max_abs_diff3(&r_small, &eye3()), 0.0);
    }

    // Branch 1: antiparallel (BL-009: proper rotation with det = +1)
    for g in gravs {
        let t = g.map(|x| -x);
        let (branch, r) = set_init(&g, &t);
        assert_eq!(branch, 1);
        assert!(max_ortho_err(&r) <= 1e-15);
        assert!((det3(&r) - 1.0).abs() <= 1e-15);
        assert!(norm3(&sub3(&mul_vec3(&r, &t), &g)) <= 1e-14 * norm3(&g));
    }

    // Branch 2: 50 random general angles
    let g0 = [0.0, 0.0, -9.81];
    let mut rng = Rng(20261223);
    for i in 0..50 {
        let axis = [rng.normal(), rng.normal(), rng.normal()];
        let angle = rng.uniform(1e-4, 3.13);
        let t = rotate_axis_angle(&axis, angle, &g0);
        let (branch, r) = set_init(&g0, &t);
        assert_eq!(branch, 2, "case {i}");
        assert!(max_ortho_err(&r) <= 1e-14, "case {i}");
        assert!((det3(&r) - 1.0).abs() <= 1e-14, "case {i}");
        assert!(
            norm3(&sub3(&mul_vec3(&r, &t), &g0)) <= 1e-13 * norm3(&g0),
            "case {i}"
        );
    }

    // Exp threshold 1e-5 boundary inside branch 2
    for theta in [5e-6_f64, 9e-6, 1.1e-5, 2e-5] {
        let t = rotate_axis_angle(&[1.0, 0.0, 0.0], theta, &g0);
        let (branch, r) = set_init(&g0, &t);
        assert_eq!(branch, 2, "theta={theta}");
        if theta <= 1e-5 {
            assert_eq!(max_abs_diff3(&r, &eye3()), 0.0);
        } else {
            let u = 2.0_f64.powi(-53);
            assert!(norm3(&sub3(&mul_vec3(&r, &t), &g0)) <= 10.0 * u / theta * norm3(&g0));
        }
    }

    // init_attitude: acc = -R^T * g
    let res = init_attitude(&[0.3, -0.4, 0.85], &g0, 9.81).unwrap();
    assert_eq!(res.branch, 2);
    let exp_acc = mul_t_vec3(&res.rot, &g0).map(|x| -x);
    assert!(norm3(&sub3(&res.acc, &exp_acc)) <= 1e-14 * norm3(&g0));

    // BL-024: zero mean_acc rejected
    assert_eq!(
        init_attitude(&[0.0, 0.0, 0.0], &g0, 9.81).unwrap_err(),
        PreprocessError::ZeroMeanAcc
    );
}

#[test]
fn imu_new_and_reset_match_b_defaults() {
    let mut proc = ImuProcess::new();
    assert_eq!(proc.mean_acc, [0.0, 0.0, 0.0]);
    assert_eq!(proc.mean_gyr, [0.0, 0.0, 0.0]);
    assert!(proc.imu_need_init);
    assert!(!proc.after_imu_init);
    assert_eq!(proc.init_iter_num, 1);

    proc.mean_acc = [1.0, 2.0, 3.0];
    proc.mean_gyr = [4.0, 5.0, 6.0];
    proc.imu_need_init = false;
    proc.after_imu_init = true;
    proc.init_iter_num = 42;
    proc.reset();
    assert_eq!(proc.mean_acc, [0.0, 0.0, 0.0]);
    assert_eq!(proc.mean_gyr, [0.0, 0.0, 0.0]);
    assert!(proc.imu_need_init);
    assert!(!proc.after_imu_init);
    assert_eq!(proc.init_iter_num, 1);
}

#[test]
fn voxel_extreme_bounds_nonpositive_leaf_and_nan_curvature_do_not_panic() {
    let extreme = vec![
        pt5(-f32::MAX, 0.0, 0.0, 1.0, 1.0),
        pt5(f32::MAX, 0.0, 0.0, 2.0, 0.0),
    ];
    let (out, assign) = stable_voxel_grid(&extreme, 0.5);
    assert_eq!(out.len(), 2);
    assert_eq!(assign, vec![0, 1]);

    for bad_leaf in [0.0_f32, -0.5, f32::NAN, f32::INFINITY] {
        let (out_bad, assign_bad) = stable_voxel_grid(&extreme, bad_leaf);
        assert_eq!(out_bad.len(), 2);
        assert_eq!(assign_bad, vec![0, 1]);
    }

    let mut with_nan = vec![
        pt5(0.0, 0.0, 0.0, 1.0, f32::NAN),
        pt5(1.0, 0.0, 0.0, 2.0, 1.0),
        pt5(2.0, 0.0, 0.0, 3.0, -0.0),
        pt5(3.0, 0.0, 0.0, 4.0, 0.0),
    ];
    let mut assign_nan = vec![0, 1, 2, 3];
    sort_by_time_and_remap(&mut with_nan, &mut assign_nan);
    assert_eq!(with_nan[0].intensity, 3.0);
    assert_eq!(with_nan[1].intensity, 4.0);
    assert_eq!(with_nan[2].intensity, 2.0);
    assert!(with_nan[3].curvature.is_nan());
}

#[test]
fn malformed_headers_reject_without_oom_or_panic() {
    use pointlio_preprocess::golden::{COMPONENTS, decode};

    let mut bad_gold = Vec::with_capacity(20);
    bad_gold.extend_from_slice(b"PLPREG01");
    bad_gold.extend_from_slice(&1u32.to_le_bytes());
    bad_gold.extend_from_slice(&COMPONENTS[0].id.to_le_bytes());
    bad_gold.extend_from_slice(&u32::MAX.to_le_bytes());
    assert!(decode(&bad_gold, COMPONENTS[0]).is_err());

    let mut p = Vec::new();
    push_ros_header(&mut p, 1, 12, 34, "os");
    p.extend_from_slice(&1_000_000u32.to_le_bytes()); // height
    p.extend_from_slice(&1_000_000u32.to_le_bytes()); // width
    p.extend_from_slice(&5u32.to_le_bytes());
    push_point_field(&mut p, "x", 0, 7, 1);
    push_point_field(&mut p, "y", 4, 7, 1);
    push_point_field(&mut p, "z", 8, 7, 1);
    push_point_field(&mut p, "intensity", 12, 7, 1);
    push_point_field(&mut p, "t", 16, 6, 1);
    p.push(0); // little-endian
    p.extend_from_slice(&20u32.to_le_bytes()); // point_step
    p.extend_from_slice(&20_000_000u32.to_le_bytes()); // row_step
    p.extend_from_slice(&0u32.to_le_bytes()); // empty data
    p.push(1);
    assert!(
        decode_pointcloud2_ouster(&PlinRecord {
            kind: PLIN_KIND_POINTCLOUD2,
            bag_sec: 12,
            bag_nsec: 34,
            stamp_sec: 12,
            stamp_nsec: 34,
            payload: p,
        })
        .is_err()
    );
}
