//! L1 unit tests for `pointlio-ivox`, mirroring `tests/ivox/ivox_tests.cpp`
//! plus PID overflow, PLIVXG01 malformed decode, xxHash64 >32 B, and S8 all-suppressed tests.
#![deny(unsafe_code)]

use pointlio_ivox::{
    EvictedCell, InitMapAccumulator, Ivox, IvoxOptions, Mat3, NearbyType, PidRangeError, Point4,
    Vec3, check_pid_insertion,
    golden::{MAGIC, VERSION, decode},
    hash::{hash_map, hash_near, hash_points_pw, xxhash64},
    map_incremental, point_body_to_world,
};

fn pt(x: f32, y: f32, z: f32, intensity: f32) -> Point4 {
    Point4::new(x, y, z, intensity)
}

fn identity3() -> Mat3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

fn push_cell_le(buf: &mut Vec<u8>, kx: i32, ky: i32, kz: i32, pids: &[u32]) {
    buf.extend_from_slice(&kx.to_le_bytes());
    buf.extend_from_slice(&ky.to_le_bytes());
    buf.extend_from_slice(&kz.to_le_bytes());
    buf.extend_from_slice(&(pids.len() as u32).to_le_bytes());
    for &pid in pids {
        buf.extend_from_slice(&pid.to_le_bytes());
    }
}

fn nearby_offsets(nt: NearbyType) -> Vec<[i32; 3]> {
    let mut out = vec![[0, 0, 0]];
    if nt == NearbyType::Center {
        return out;
    }
    out.extend_from_slice(&[
        [-1, 0, 0],
        [1, 0, 0],
        [0, 1, 0],
        [0, -1, 0],
        [0, 0, -1],
        [0, 0, 1],
    ]);
    if nt == NearbyType::Nearby6 {
        return out;
    }
    out.extend_from_slice(&[
        [1, 1, 0],
        [-1, 1, 0],
        [1, -1, 0],
        [-1, -1, 0],
        [1, 0, 1],
        [-1, 0, 1],
        [1, 0, -1],
        [-1, 0, -1],
        [0, 1, 1],
        [0, -1, 1],
        [0, 1, -1],
        [0, -1, -1],
    ]);
    if nt == NearbyType::Nearby18 {
        return out;
    }
    out.extend_from_slice(&[
        [1, 1, 1],
        [-1, 1, 1],
        [1, -1, 1],
        [1, 1, -1],
        [-1, -1, 1],
        [-1, 1, -1],
        [1, -1, -1],
        [-1, -1, -1],
    ]);
    out
}

struct XorShift32(u32);

impl XorShift32 {
    fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }

    fn next_range(&mut self, lo: f32, hi: f32) -> f32 {
        let u = (self.next_u32() as f64) / (u32::MAX as f64);
        (lo as f64 + u * (hi as f64 - lo as f64)) as f32
    }
}

#[test]
fn pos2grid_floor_and_negative_coordinates() {
    let ivox = Ivox::new(IvoxOptions {
        resolution: 2.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 100,
    });
    assert_eq!(ivox.pos2grid([0.0, 0.0, 0.0]), [0, 0, 0]);
    assert_eq!(ivox.pos2grid([1.999, -0.001, -2.0]), [0, -1, -1]);
    assert_eq!(ivox.pos2grid([-2.001, 2.0, 4.0]), [-2, 1, 2]);

    let ivox3 = Ivox::new(IvoxOptions {
        resolution: 0.3,
        nearby_type: NearbyType::Nearby6,
        capacity: 100,
    });
    let inv3 = (1.0_f64 / (0.3_f32 as f64)) as f32;
    for v in [-1.5_f32, -0.3, -0.0001, 0.0, 0.3, 0.9, 3.0, 4.5] {
        let got = ivox3.pos2grid([v, v, v]);
        let expected = (v * inv3).floor() as i32;
        assert_eq!(got, [expected, expected, expected]);
    }
    let grid_mul = (4.5_f32 * inv3).floor() as i32;
    let grid_f32_div = (4.5_f32 / 0.3_f32).floor() as i32;
    assert_ne!(grid_mul, grid_f32_div);
    assert_eq!(ivox3.pos2grid([4.5, 0.0, 0.0])[0], grid_mul);
}

#[test]
fn add_points_lru_reaccess_and_capacity_boundary() {
    let mut ivox = Ivox::new(IvoxOptions {
        resolution: 1.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 3,
    });
    let mut evicted = Vec::new();
    ivox.add_points(
        &[pt(0.5, 0.5, 0.5, 0.0), pt(1.5, 0.5, 0.5, 0.0)],
        Some(&mut evicted),
    );
    assert!(evicted.is_empty());
    assert_eq!(ivox.num_valid_grids(), 2);
    assert_eq!(ivox.next_pid(), 2);

    // Re-access (0,0,0) moves it to MRU front -> (1,0,0) is evicted when (2,0,0) is added.
    ivox.add_points(
        &[pt(0.6, 0.5, 0.5, 0.0), pt(2.5, 0.5, 0.5, 0.0)],
        Some(&mut evicted),
    );
    assert_eq!(
        evicted,
        vec![EvictedCell {
            key: [1, 0, 0],
            count: 1
        }]
    );
    assert_eq!(ivox.num_valid_grids(), 2);
    assert_eq!(ivox.next_pid(), 4);

    let mut cells = Vec::new();
    ivox.visit_cells_lru(|k, pids| cells.push((k, pids.to_vec())));
    assert_eq!(cells, vec![([2, 0, 0], vec![3]), ([0, 0, 0], vec![0, 2])]);

    // capacity = 1 immediately evicts each newly created cell.
    let mut ivox1 = Ivox::new(IvoxOptions {
        resolution: 1.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 1,
    });
    evicted.clear();
    ivox1.add_points(
        &[pt(0.1, 0.1, 0.1, 0.0), pt(0.2, 0.1, 0.1, 0.0)],
        Some(&mut evicted),
    );
    assert_eq!(
        evicted,
        vec![
            EvictedCell {
                key: [0, 0, 0],
                count: 1
            },
            EvictedCell {
                key: [0, 0, 0],
                count: 1
            },
        ]
    );
    assert_eq!(ivox1.num_valid_grids(), 0);
    assert_eq!(ivox1.next_pid(), 2);
}

#[test]
fn check_pid_insertion_boundaries() {
    assert_eq!(check_pid_insertion(0, u32::MAX as u64), Ok(()));
    assert_eq!(
        check_pid_insertion(0, (u32::MAX as u64) + 1),
        Err(PidRangeError {
            next_pid: 0,
            count: (u32::MAX as u64) + 1
        })
    );
    assert_eq!(check_pid_insertion(u32::MAX - 5, 5), Ok(()));
    assert_eq!(
        check_pid_insertion(u32::MAX - 5, 6),
        Err(PidRangeError {
            next_pid: u32::MAX - 5,
            count: 6
        })
    );
    assert_eq!(check_pid_insertion(u32::MAX, 0), Ok(()));
    assert_eq!(
        check_pid_insertion(u32::MAX, 1),
        Err(PidRangeError {
            next_pid: u32::MAX,
            count: 1
        })
    );
    assert_eq!(
        check_pid_insertion(10, u64::MAX),
        Err(PidRangeError {
            next_pid: 10,
            count: u64::MAX
        })
    );
}

#[test]
fn xxhash64_matches_reference_vectors() {
    assert_eq!(xxhash64(b""), 0xef46_db37_51d8_e999);
    assert_eq!(xxhash64(b"abc"), 0x44bc_2cf5_ad77_0999);
    let bytes: Vec<u8> = (0u8..45u8).collect();
    assert_eq!(xxhash64(&bytes), 0x10fd_d84d_6409_abdf);
}

#[test]
fn hash_map_depends_on_lru_order_and_pids() {
    let opt = IvoxOptions {
        resolution: 1.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 10,
    };
    let mut a = Ivox::new(opt);
    let mut b = Ivox::new(opt);
    a.add_points(&[pt(0.1, 0.0, 0.0, 0.0), pt(1.1, 0.0, 0.0, 0.0)], None);
    b.add_points(&[pt(1.1, 0.0, 0.0, 0.0), pt(0.1, 0.0, 0.0, 0.0)], None);
    assert_ne!(hash_map(&a), hash_map(&b));

    let mut c = Ivox::new(opt);
    c.add_points(&[pt(0.1, 0.0, 0.0, 0.0), pt(1.1, 0.0, 0.0, 0.0)], None);
    assert_eq!(hash_map(&a), hash_map(&c));

    let mut raw_before = Vec::new();
    push_cell_le(&mut raw_before, 1, 0, 0, &[1]);
    push_cell_le(&mut raw_before, 0, 0, 0, &[0]);
    let h_before = hash_map(&a);
    assert_eq!(h_before, xxhash64(&raw_before));

    a.add_points(&[pt(0.2, 0.0, 0.0, 0.0)], None);
    let mut raw_after = Vec::new();
    push_cell_le(&mut raw_after, 0, 0, 0, &[0, 2]);
    push_cell_le(&mut raw_after, 1, 0, 0, &[1]);
    let h_after = hash_map(&a);
    assert_ne!(h_after, h_before);
    assert_eq!(h_after, xxhash64(&raw_after));
}

#[test]
fn hash_points_pw_and_hash_near_le_encoding() {
    let pts = [pt(1.0, -2.5, 3.25, 4.5)];
    let mut raw_pw = Vec::new();
    for v in [1.0_f32, -2.5, 3.25, 4.5] {
        raw_pw.extend_from_slice(&v.to_le_bytes());
    }
    assert_eq!(hash_points_pw(&pts), xxhash64(&raw_pw));

    let near = [vec![2u32, 7u32], vec![]];
    let mut raw_near = Vec::new();
    raw_near.push(2);
    raw_near.extend_from_slice(&2u32.to_le_bytes());
    raw_near.extend_from_slice(&7u32.to_le_bytes());
    raw_near.push(0);
    assert_eq!(hash_near(&near), xxhash64(&raw_near));
}

#[test]
fn get_closest_point_matches_brute_force_all_nearby_types() {
    let mut rng = XorShift32(2026_1229);
    for nt in [
        NearbyType::Center,
        NearbyType::Nearby6,
        NearbyType::Nearby18,
        NearbyType::Nearby26,
    ] {
        let mut ivox = Ivox::new(IvoxOptions {
            resolution: 1.0,
            nearby_type: nt,
            capacity: 10_000,
        });
        let mut pts = Vec::with_capacity(126);
        for i in 0..120 {
            pts.push(pt(
                rng.next_range(-3.5, 3.5),
                rng.next_range(-3.5, 3.5),
                rng.next_range(-3.5, 3.5),
                i as f32,
            ));
        }
        pts.extend_from_slice(&[
            pt(0.5, 0.0, 0.0, 900.0),
            pt(-0.5, 0.0, 0.0, 901.0),
            pt(0.0, 0.5, 0.0, 902.0),
            pt(0.0, -0.5, 0.0, 903.0),
            pt(0.0, 0.0, 0.5, 904.0),
            pt(0.0, 0.0, -0.5, 905.0),
        ]);
        ivox.add_points(&pts, None);

        let offsets = nearby_offsets(nt);
        let max_range = 2.0_f64;
        let max_range2 = max_range * max_range;

        for qi in 0..30 {
            let q = if qi == 0 {
                pt(0.0, 0.0, 0.0, 0.0)
            } else {
                pt(
                    rng.next_range(-3.5, 3.5),
                    rng.next_range(-3.5, 3.5),
                    rng.next_range(-3.5, 3.5),
                    0.0,
                )
            };
            let qkey = ivox.pos2grid([q.x, q.y, q.z]);

            let mut ref_cands = Vec::new();
            let mut ref_outside = f64::INFINITY;
            for (pid, p) in pts.iter().enumerate() {
                let pkey = ivox.pos2grid([p.x, p.y, p.z]);
                let in_nb = offsets
                    .iter()
                    .any(|off| pkey == [qkey[0] + off[0], qkey[1] + off[1], qkey[2] + off[2]]);
                if !in_nb {
                    continue;
                }
                let dx = p.x - q.x;
                let dy = p.y - q.y;
                let dz = p.z - q.z;
                let d = (dx * dx + (dy * dy + dz * dz)) as f64;
                if d < max_range2 {
                    ref_cands.push((d, pid as u32, *p));
                } else if d >= max_range2 && d < ref_outside {
                    ref_outside = d;
                }
            }
            ref_cands.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

            let res = ivox.get_closest_point(q, 5, max_range);
            assert_eq!(res.found, !ref_cands.is_empty());
            let expected_k = ref_cands.len().min(5);
            assert_eq!(res.points.len(), expected_k);
            assert_eq!(res.pids.len(), expected_k);
            assert_eq!(res.distances.len(), expected_k);
            for (i, expected) in ref_cands.iter().enumerate().take(expected_k) {
                assert_eq!(res.pids[i], expected.1);
                assert_eq!(res.distances[i].to_bits(), expected.0.to_bits());
                assert_eq!(res.points[i].x.to_bits(), expected.2.x.to_bits());
                assert_eq!(res.points[i].y.to_bits(), expected.2.y.to_bits());
                assert_eq!(res.points[i].z.to_bits(), expected.2.z.to_bits());
                assert_eq!(
                    res.points[i].intensity.to_bits(),
                    expected.2.intensity.to_bits()
                );
            }
            if ref_cands.len() > 5 {
                let next = res.next.expect("expected next candidate");
                assert_eq!(next.pid, ref_cands[5].1);
                assert_eq!(next.dist.to_bits(), ref_cands[5].0.to_bits());
            } else {
                assert_eq!(res.next, None);
            }
            if ref_outside == f64::INFINITY {
                assert_eq!(res.outside_min, None);
            } else {
                assert_eq!(res.outside_min.unwrap().to_bits(), ref_outside.to_bits());
            }
        }
    }
}

#[test]
fn get_closest_point_single_cell_truncates_to_k_plus_one() {
    let mut ivox = Ivox::new(IvoxOptions {
        resolution: 10.0,
        nearby_type: NearbyType::Center,
        capacity: 100,
    });
    let pts = [
        pt(1.0, 0.0, 0.0, 0.0),  // pid 0, d = 1.0
        pt(0.5, 0.0, 0.0, 0.0),  // pid 1, d = 0.25
        pt(2.0, 0.0, 0.0, 0.0),  // pid 2, d = 4.0
        pt(0.25, 0.0, 0.0, 0.0), // pid 3, d = 0.0625
        pt(0.0, 0.5, 0.0, 0.0),  // pid 4, d = 0.25
        pt(0.0, 1.0, 0.0, 0.0),  // pid 5, d = 1.0
        pt(0.0, 0.0, 0.5, 0.0),  // pid 6, d = 0.25
        pt(0.0, 0.0, 0.25, 0.0), // pid 7, d = 0.0625
        pt(0.0, 0.0, 1.0, 0.0),  // pid 8, d = 1.0
    ];
    ivox.add_points(&pts, None);
    let res = ivox.get_closest_point(pt(0.0, 0.0, 0.0, 0.0), 5, 5.0);
    assert!(res.found);
    assert_eq!(res.pids, vec![3, 7, 1, 4, 6]);
    let next = res.next.expect("expected next");
    assert_eq!(next.pid, 0);
    assert_eq!(next.dist.to_bits(), 1.0_f64.to_bits());
    assert_eq!(res.outside_min, None);
}

#[test]
fn distance2_is_right_associative_bit_exact() {
    let mut ivox = Ivox::new(IvoxOptions {
        resolution: 8192.0,
        nearby_type: NearbyType::Center,
        capacity: 100,
    });
    ivox.add_points(&[pt(4096.0, 1.0, 1.0, 1.0)], None);
    let res = ivox.get_closest_point(pt(0.0, 0.0, 0.0, 0.0), 5, 5000.0);
    assert!(res.found);
    let dx2 = 4096.0_f32 * 4096.0_f32;
    let left = (dx2 + 1.0_f32) + 1.0_f32;
    let right = dx2 + (1.0_f32 + 1.0_f32);
    assert_ne!(left.to_bits(), right.to_bits());
    assert_eq!(res.distances[0].to_bits(), (right as f64).to_bits());
}

#[test]
fn get_closest_point_max_range_strict_less_boundary() {
    let mut ivox = Ivox::new(IvoxOptions {
        resolution: 2.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 100,
    });
    ivox.add_points(&[pt(2.0, 0.0, 0.0, 0.0), pt(3.0, 0.0, 0.0, 0.0)], None);
    let res = ivox.get_closest_point(pt(0.0, 0.0, 0.0, 0.0), 5, 2.0);
    assert!(!res.found);
    assert!(res.points.is_empty());
    assert!(res.pids.is_empty());
    assert_eq!(res.next, None);
    assert_eq!(res.outside_min, Some(4.0));
}

#[test]
fn point_body_to_world_rigid_transform_and_intensity() {
    let rz: Mat3 = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    let rx: Mat3 = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
    let pos: Vec3 = [10.0, -20.0, 30.0];
    let lidar_t: Vec3 = [0.1, 0.2, 0.3];
    let pi = pt(1.0, 2.0, 3.0, 42.5);
    let po = point_body_to_world(&rz, &pos, &rx, &lidar_t, &pi);
    assert_eq!(po.x.to_bits(), (12.8_f64 as f32).to_bits());
    assert_eq!(po.y.to_bits(), (-18.9_f64 as f32).to_bits());
    assert_eq!(po.z.to_bits(), (32.3_f64 as f32).to_bits());
    assert_eq!(po.intensity.to_bits(), 42.5_f32.to_bits());
}

#[test]
fn point_body_to_world_f64_precision_and_row_association_bit_exact() {
    const M: f64 = 36_028_797_018_963_968.0; // 2^55
    let r_assoc: Mat3 = [[M, -M, 1.0], [M, -M, 1.0], [M, -M, 1.0]];
    let zero = [0.0; 3];
    let id = identity3();
    let pi = pt(1.0, 1.0, 1.0, 7.5);

    let po_outer = point_body_to_world(&r_assoc, &zero, &id, &zero, &pi);
    assert_eq!(po_outer.x.to_bits(), 1.0_f32.to_bits());
    assert_eq!(po_outer.y.to_bits(), 1.0_f32.to_bits());
    assert_eq!(po_outer.z.to_bits(), 0.0_f32.to_bits());

    let po_inner = point_body_to_world(&id, &zero, &r_assoc, &zero, &pi);
    assert_eq!(po_inner.x.to_bits(), 1.0_f32.to_bits());
    assert_eq!(po_inner.y.to_bits(), 1.0_f32.to_bits());
    assert_eq!(po_inner.z.to_bits(), 0.0_f32.to_bits());

    const M32: f64 = 33_554_432.0; // 2^25
    let r_f64: Mat3 = [[M32, -M32, 1.0], [M32, -M32, 1.0], [M32, -M32, 1.0]];
    let po_f64 = point_body_to_world(&r_f64, &zero, &id, &zero, &pi);
    assert_eq!(po_f64.x.to_bits(), 1.0_f32.to_bits());
    assert_eq!(po_f64.y.to_bits(), 1.0_f32.to_bits());
    assert_eq!(po_f64.z.to_bits(), 1.0_f32.to_bits());
}

#[test]
fn s3c_init_map_accumulates_across_frames_then_builds_and_resets() {
    let mut ivox = Ivox::new(IvoxOptions {
        resolution: 2.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 100,
    });
    let mut acc = InitMapAccumulator::new();
    let id = identity3();
    let pos = [1.0, 2.0, 3.0];
    let lidar_t = [0.0; 3];

    let r1 = acc
        .init_map_frame(
            &mut ivox,
            5,
            &id,
            &pos,
            &id,
            &lidar_t,
            &[
                pt(0.0, 0.0, 0.0, 1.0),
                pt(1.0, 0.0, 0.0, 2.0),
                pt(2.0, 0.0, 0.0, 3.0),
            ],
        )
        .unwrap();
    assert!(!r1.created);
    assert_eq!(acc.accumulated_len(), 3);
    assert_eq!(ivox.next_pid(), 0);
    assert!(r1.evicted.is_empty());
    assert_eq!(r1.world_points.len(), 3);
    assert_eq!(r1.world_points[0], pt(1.0, 2.0, 3.0, 1.0));

    let r2 = acc
        .init_map_frame(
            &mut ivox,
            5,
            &id,
            &pos,
            &id,
            &lidar_t,
            &[pt(3.0, 0.0, 0.0, 4.0), pt(4.0, 0.0, 0.0, 5.0)],
        )
        .unwrap();
    assert!(r2.created);
    assert_eq!(acc.accumulated_len(), 0);
    assert_eq!(r2.first_pid, 0);
    assert_eq!(r2.inserted, 5);
    assert_eq!(ivox.next_pid(), 5);
    assert!(r2.evicted.is_empty());
}

#[test]
fn s8_map_incremental_float_division_and_strict_half_boundary() {
    let opt = IvoxOptions {
        resolution: 2.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 100,
    };

    // Part 1: exact |dis| == 0.5 * filter (filter = 1.0) must insert (< is strict).
    let mut ivox = Ivox::new(opt);
    let r1 = map_incremental(
        &mut ivox,
        1.0,
        &[
            pt(0.25, 0.25, 0.25, 0.0),
            pt(1.25, 0.25, 0.25, 0.0),
            pt(2.25, 0.25, 0.25, 0.0),
        ],
        &[
            vec![pt(0.0, 0.5, 0.5, 0.0)],
            vec![pt(1.001, 0.5, 0.5, 0.0)],
            vec![],
        ],
    )
    .unwrap();
    assert_eq!(r1.inserted, vec![0, 2]);
    assert_eq!(r1.first_pid, 0);
    assert_eq!(r1.next_pid, 2);

    // Part 2: separate f32 real division from both f32 reciprocal mul and f64 division.
    let mut ivox2 = Ivox::new(opt);
    let r2 = map_incremental(
        &mut ivox2,
        0.3,
        &[pt(4.5, 0.0, 0.0, 0.0), pt(-0.1, -0.1, -0.1, 0.0)],
        &[
            vec![pt(4.35, 0.15, 0.15, 0.0)],
            vec![pt(0.1, -0.15, -0.15, 0.0)],
        ],
    )
    .unwrap();
    assert_eq!(r2.inserted, vec![1]);
    assert_eq!(r2.next_pid, 1);
    assert!(r2.evicted.is_empty());
}

#[test]
fn s8_all_suppressed_preserves_map_and_pid() {
    let mut ivox = Ivox::new(IvoxOptions {
        resolution: 2.0,
        nearby_type: NearbyType::Nearby6,
        capacity: 100,
    });
    ivox.add_points(&[pt(0.5, 0.5, 0.5, 0.0)], None);
    let before_hash = hash_map(&ivox);
    let before_pid = ivox.next_pid();
    let res = map_incremental(
        &mut ivox,
        1.0,
        &[pt(0.25, 0.25, 0.25, 1.0), pt(1.25, 0.25, 0.25, 2.0)],
        &[vec![pt(0.5, 0.5, 0.5, 0.0)], vec![pt(1.5, 0.5, 0.5, 0.0)]],
    )
    .unwrap();
    assert!(res.inserted.is_empty());
    assert_eq!(res.first_pid, before_pid);
    assert_eq!(res.next_pid, before_pid);
    assert!(res.evicted.is_empty());
    assert_eq!(hash_map(&ivox), before_hash);
}

#[test]
fn golden_decode_rejects_malformed_inputs() {
    assert!(decode(b"SHORT", 1).is_err());

    let mut bad_magic = Vec::new();
    bad_magic.extend_from_slice(b"BADMAGIC");
    bad_magic.extend_from_slice(&VERSION.to_le_bytes());
    bad_magic.extend_from_slice(&1u32.to_le_bytes());
    bad_magic.extend_from_slice(&0u32.to_le_bytes());
    assert!(decode(&bad_magic, 1).is_err());

    let mut bad_ver = Vec::new();
    bad_ver.extend_from_slice(MAGIC);
    bad_ver.extend_from_slice(&99u32.to_le_bytes());
    bad_ver.extend_from_slice(&1u32.to_le_bytes());
    bad_ver.extend_from_slice(&0u32.to_le_bytes());
    assert!(decode(&bad_ver, 1).is_err());

    let mut bad_id = Vec::new();
    bad_id.extend_from_slice(MAGIC);
    bad_id.extend_from_slice(&VERSION.to_le_bytes());
    bad_id.extend_from_slice(&2u32.to_le_bytes());
    bad_id.extend_from_slice(&0u32.to_le_bytes());
    assert!(decode(&bad_id, 1).is_err());

    // Huge record count must fail immediately without huge allocation.
    let mut oom_count = Vec::new();
    oom_count.extend_from_slice(MAGIC);
    oom_count.extend_from_slice(&VERSION.to_le_bytes());
    oom_count.extend_from_slice(&1u32.to_le_bytes());
    oom_count.extend_from_slice(&u32::MAX.to_le_bytes());
    assert!(decode(&oom_count, 1).is_err());

    let mut truncated = Vec::new();
    truncated.extend_from_slice(MAGIC);
    truncated.extend_from_slice(&VERSION.to_le_bytes());
    truncated.extend_from_slice(&1u32.to_le_bytes());
    truncated.extend_from_slice(&1u32.to_le_bytes());
    truncated.extend_from_slice(&10u32.to_le_bytes());
    truncated.extend_from_slice(&[0u8; 4]);
    assert!(decode(&truncated, 1).is_err());

    let mut trailing = Vec::new();
    trailing.extend_from_slice(MAGIC);
    trailing.extend_from_slice(&VERSION.to_le_bytes());
    trailing.extend_from_slice(&1u32.to_le_bytes());
    trailing.extend_from_slice(&0u32.to_le_bytes());
    trailing.push(0);
    assert!(decode(&trailing, 1).is_err());
}
