//! S7 observation and S8 handoff. See tests/trace/s7_model_cases.inc.
use pointlio_estimator::{OutputFilter, lidar::*};
use pointlio_math::{
    linalg::{Mat3, Mat30},
    state::StateOutput,
};
use std::array::from_fn;
fn identity3() -> Mat3 {
    from_fn(|r| from_fn(|c| if r == c { 1.0 } else { 0.0 }))
}

fn identity30() -> Mat30 {
    from_fn(|r| from_fn(|c| if r == c { 1.0 } else { 0.0 }))
}

fn default_state() -> StateOutput {
    StateOutput {
        pos: [0.0; 3],
        rot: identity3(),
        offset_r_l_i: identity3(),
        offset_t_l_i: [0.0; 3],
        vel: [0.0; 3],
        omg: [0.0; 3],
        acc: [0.0; 3],
        gravity: [0.0; 3],
        bg: [0.0; 3],
        ba: [0.0; 3],
    }
}
#[test]
fn group_keeps_rejected_neighbors_and_reprojects_every_point() {
    let mut f = OutputFilter {
        x: default_state(),
        p: identity30(),
    };
    let points = [[0., 0., 1.0625, 8.], [0., 0., 2., 9.]];
    let near = [
        [0., 0., 1.],
        [0.5, 0., 1.],
        [0., 0.5, 1.],
        [-0.5, 0., 1.],
        [0., -0.5, 1.],
    ];
    for count in [4, 5] {
        let mut calls = 0;
        let mut obs = observe(
            &f.x,
            &points,
            [0.; 3],
            |s, p| [p[0], p[1], (p[2] as f64 + s.pos[2]) as f32, p[3]],
            |_| {
                calls += 1;
                (0..count).map(|i| (i as u32, near[i])).collect()
            },
        )
        .unwrap();
        assert_eq!(calls, 2);
        assert_eq!(obs.h.len(), usize::from(count == 5));
        assert_eq!(obs.details.len(), 2);
        assert!(!obs.details[1].accepted);
        if count == 5 {
            assert!(obs.details[0].accepted);
            let [a, b, c, d] = obs.details[0].plane.unwrap().0.map(f64::from);
            // B esti_plane<float> for the ordered z=1 fixture, GCC -O3.
            assert_eq!(
                [a, b, c, d].map(|v| (v as f32).to_bits()),
                [0, 0x80000000, 0xbf800000, 0x3f800001]
            );
            assert_eq!(&obs.h[0][..3], &[a, b, c]);
            assert_eq!(obs.z, [-c * 1.0625 - d]);
        }
        let branch = obs.apply(&mut f, &points, 0.01, |s, p| {
            [p[0], p[1], (p[2] as f64 + s.pos[2]) as f32, p[3]]
        });
        assert_eq!(branch, if count == 5 { 0 } else { 2 });
        assert_eq!(obs.details[1].near.len(), count);
        for d in &obs.details {
            assert_eq!(
                d.near.iter().map(|p| p.0).collect::<Vec<_>>(),
                (0..count as u32).collect::<Vec<_>>()
            );
        }
        for (w, p) in obs.world.iter().zip(points) {
            assert_eq!(w[2], (p[2] as f64 + f.x.pos[2]) as f32);
            assert_eq!(w[3], p[3]);
            assert_eq!(w[2] == p[2], count == 4);
        }
    }
}
#[test]
fn strict_range_boundary() {
    assert!(!selected(81., 1.));
    assert!(selected(81_f64.next_up(), 1.));
    assert!(!selected(81_f64.next_down(), 1.));
}
