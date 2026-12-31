//! PLTRACE v6. Only B inputs and B insertion history feed the next call.
mod components;
mod prediction;
use pointlio_estimator::{OutputFilter, lidar::*};
use pointlio_ivox::{Ivox, IvoxOptions, Point4, hash::xxhash64, point_body_to_world};
use pointlio_math::state::StateOutput;
use std::io::{BufReader, Read, Seek, SeekFrom};
fn word(b: &[u8]) -> usize {
    u32::from_le_bytes(b[..4].try_into().unwrap()) as usize
}
fn point(b: &[u8]) -> Point {
    std::array::from_fn(|i| f32::from_bits(word(&b[4 * i..]) as u32))
}
fn pw([x, y, z, i]: Point) -> Point4 {
    Point4::new(x, y, z, i)
}
fn bits(label: &str, a: &[u8], b: &[u8]) {
    assert_eq!(a.len(), b.len(), "{label} length");
    if let Some(i) = a.iter().zip(b).position(|(x, y)| x != y) {
        panic!(
            "{label} byte {i}, candidate {:?} B {:?}",
            &a[i / 8 * 8..][..8],
            &b[i / 8 * 8..][..8]
        )
    }
}
struct Replay {
    avia: bool,
    map: Ivox,
    body: Vec<Point>,
    body_bytes: Vec<u8>,
    world: Vec<Point4>,
    x: Vec<u8>,
    cov: Vec<u8>,
    selected: usize,
}
impl Replay {
    fn lidar(&mut self, input: &[u8], out: &[u8]) {
        assert_eq!(&input[4..12], xxhash64(&self.x).to_le_bytes());
        assert_eq!(input[20], out[0]);
        let selected = out[0] == 1;
        let offset = 21 + if selected { 7200 } else { 0 };
        let first = (word(&input[offset..]) as u32).wrapping_add(1) as usize;
        let n = word(&input[offset + 8..]);
        let group = &self.body[first..first + n];
        assert_eq!(
            xxhash64(&self.body_bytes[first * 20..(first + n) * 20]).to_le_bytes(),
            input[offset + 12..offset + 20]
        );
        let x = prediction::state(&self.x);
        let t = if self.avia {
            [0.04165, 0.02326, -0.0284]
        } else {
            [0.; 3]
        };
        let transform = |s: &StateOutput, p: Point| {
            let q = point_body_to_world(
                &s.rot,
                &s.pos,
                &[[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
                &t,
                &pw(p),
            );
            [q.x, q.y, q.z, q.intensity]
        };
        let mut flags = Vec::new();
        let mut obs = observe(&x, group, t, transform, |p| {
            let r = self.map.get_closest_point(pw(p), 5, 5.);
            flags.push((r.next.is_some(), r.outside_min.is_some()));
            r.pids
                .into_iter()
                .zip(r.points.into_iter().map(|q| [q.x, q.y, q.z]))
                .collect()
        })
        .unwrap();
        let mut k = 7;
        for (d, (next, outside)) in obs.details.iter().zip(flags) {
            k += 12;
            assert_eq!(d.near.len(), out[k] as usize);
            k += 1;
            for (id, _) in &d.near {
                assert_eq!(*id as usize, word(&out[k..]));
                k += 4
            }
            k += 8 * d.near.len();
            for flag in [next, outside] {
                assert_eq!(flag as u8, out[k]);
                k += if flag { 9 } else { 1 };
            }
            assert_eq!(d.plane.is_some() as u8, out[k]);
            k += 1;
            if let Some((_, ok)) = d.plane {
                assert_eq!(ok as u8, out[k]);
                k += if ok { 25 } else { 21 };
            }
            assert_eq!(d.accepted as u8, out[k]);
            k += 1;
        }
        let m = obs.h.len();
        assert_eq!(word(&out[3..]), m);
        assert_eq!(out[1], (m != 0) as u8);
        assert_eq!(out[2], if m == 0 { 2 } else { (m >= 30) as u8 });
        let state_start = k + 16 * n;
        for (w, b) in self.world[first..first + n]
            .iter_mut()
            .zip(out[k..state_start].as_chunks::<16>().0.iter())
        {
            *w = pw(point(b))
        }
        let end = state_start + 336;
        if selected {
            self.selected += 1;
            assert_eq!(xxhash64(&input[21..offset]).to_le_bytes(), input[12..20]);
            let mut f = OutputFilter {
                x,
                p: prediction::covariance(&input[21..offset]),
            };
            assert_eq!(obs.apply(&mut f, group, 0.01, transform), out[2]);
            let mut expected = &out[end + 18..];
            let cov = &expected[..7200];
            expected = &expected[7200..];
            assert_eq!(word(expected), m);
            bits(
                "z",
                &components::doubles(obs.z.iter().copied()),
                &expected[4..4 + m * 8],
            );
            expected = &expected[4 + m * 8..];
            assert_eq!(word(expected), m);
            bits(
                "hx",
                &components::doubles(obs.h.iter().flatten().copied()),
                &expected[4..],
            );
            bits(
                "state",
                &prediction::state_bytes(&f.x),
                &out[state_start..end],
            );
            bits("cov", &components::doubles(f.p.into_iter().flatten()), cov);
            compare_world(&obs.world, &out[k..state_start]);
        }
        assert_eq!(out[end + 16..end + 18], [0, 0]);
        self.x.copy_from_slice(&out[state_start..end]);
    }
}
fn main() {
    let args: Vec<_> = std::env::args().collect();
    if args[1] == "components" {
        return components::write();
    }
    let avia = args[1] != "ouster-nc-quad-easy";
    let mut f = BufReader::new(std::fs::File::open("/trace").unwrap());
    f.seek(SeekFrom::Start(args[2].parse().unwrap())).unwrap();
    let mut replay = Replay {
        avia,
        map: Ivox::new(IvoxOptions {
            resolution: 2.,
            ..Default::default()
        }),
        body: vec![],
        body_bytes: vec![],
        world: vec![],
        x: vec![],
        cov: vec![],
        selected: 0,
    };
    let mut pair = None;
    let mut input = vec![];
    let mut b = vec![];
    let mut counts = [0usize; 16];
    let mut init = vec![];
    for call in 0.. {
        let mut h = [0; 18];
        f.read_exact(&mut h).unwrap();
        let stage = h[0];
        let kind = h[1];
        assert_eq!(word(&h[2..]), call);
        b.resize(word(&h[14..]), 0);
        f.read_exact(&mut b).unwrap();
        if stage == 255 {
            assert_eq!(b[0], 0);
            assert_eq!(word(&b[1..]), call);
            assert!(f.read(&mut h).unwrap() == 0);
            break;
        }
        if kind == 1 {
            pair = Some((stage, word(&h[6..]), word(&h[10..])));
            std::mem::swap(&mut input, &mut b);
            continue;
        }
        if kind != 2 {
            continue;
        }
        if matches!(stage, 4 | 6 | 7 | 9..=13 | 15) {
            assert_eq!(pair.take(), Some((stage, word(&h[6..]), word(&h[10..]))));
        }
        counts[stage as usize] += 1;
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| match stage {
            4 => {
                replay.body_bytes = b[4..4 + 20 * word(&b)].to_vec();
                replay.body = b[4..4 + 20 * word(&b)]
                    .as_chunks::<20>()
                    .0
                    .iter()
                    .map(|v| point(v))
                    .collect();
                replay.world = vec![Point4::default(); replay.body.len()];
            }
            6 => replay.x = b[1..337].to_vec(),
            7 => {
                let size = 16 * word(&input[336..]);
                init.extend(b[..size].as_chunks::<16>().0.iter().map(|v| pw(point(v))));
                if b[size] == 1 {
                    replay.map.add_points(&init, None);
                    init.clear()
                }
            }
            9..=12 => {
                assert_eq!(xxhash64(&replay.x).to_le_bytes(), input[..8]);
                prediction::check(stage, &input, &b, avia, &replay.x, &replay.cov).unwrap();
                let start = if stage == 11 { 54 } else { 16 };
                replay.x.copy_from_slice(&b[start..start + 336]);
                if stage == 10 {
                    replay.cov = b[368..7568].to_vec()
                }
            }
            13 => replay.lidar(&input, &b),
            15 => {
                let n = word(&b);
                assert_eq!(word(&b[4 + n * 4..]), replay.map.next_pid() as usize);
                let insert: Vec<_> = b[4..4 + n * 4]
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|i| replay.world[word(i)])
                    .collect();
                replay.map.add_points(&insert, None);
            }
            _ => {}
        }));
        if result.is_err() {
            panic!(
                "call={call} stage={stage} frame={} group={} counts={counts:?}",
                word(&h[6..]),
                word(&h[10..])
            )
        }
    }
    println!(
        "S4i S5 S6 S4g S7 {:?}, S7 J4 {}",
        &counts[9..14],
        replay.selected
    );
    println!(
        "rotation component mismatches: {}",
        prediction::MATRIX_MISMATCHES.get()
    );
    let (expected, selected) = match args[1].as_str() {
        "avia-quick-shack" => ([9873, 9873, 9873, 400712, 400712], 7614),
        "ouster-nc-quad-easy" => ([19847, 19847, 19847, 4751156, 4751156], 78605),
        "full-thin" | "stationary-imu" => ([229, 229, 229, 6966, 6966], 421),
        "drop-imu" => ([228, 228, 228, 6966, 6966], 417),
        "duplicate-imu" => ([230, 229, 229, 6966, 6966], 421),
        "fuzz-imu" => ([229, 229, 229, 6966, 6966], 420),
        "modified-full" => ([228, 228, 228, 5731, 5731], 5731),
        "repeated-full" => ([397, 229, 229, 6966, 6966], 6966),
        _ => panic!("unknown trace"),
    };
    assert_eq!(counts[9..14], expected);
    assert_eq!(replay.selected, selected);
    assert_eq!(
        prediction::MATRIX_MISMATCHES.get(),
        0,
        "predict_state rotation component mismatch"
    );
}

fn compare_world(points: &[Point], expected: &[u8]) {
    assert!(
        points.iter().flatten().all(|x| x.is_finite()),
        "nonfinite world"
    );
    let bytes: Vec<_> = points
        .iter()
        .flatten()
        .copied()
        .flat_map(f32::to_le_bytes)
        .collect();
    bits("world", &bytes, expected);
}
#[test]
#[should_panic(expected = "nonfinite world")]
fn identical_infinities_are_invalid() {
    let p = [f32::INFINITY; 4];
    compare_world(
        &[p],
        &p.into_iter().flat_map(f32::to_le_bytes).collect::<Vec<_>>(),
    );
}
