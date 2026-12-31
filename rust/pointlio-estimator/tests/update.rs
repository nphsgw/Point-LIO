use pointlio_estimator::{OutputFilter, update::update_lidar};
use pointlio_math::{
    linalg::{Mat3, Mat30},
    state::StateOutput,
};
use std::{array::from_fn, fs, path::Path};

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

fn state_to_vec(state: &StateOutput) -> Vec<f64> {
    let mut out = Vec::with_capacity(42);
    out.extend(state.pos);
    out.extend(state.rot.iter().flatten().copied());
    out.extend(state.offset_r_l_i.iter().flatten().copied());
    for block in [
        &state.offset_t_l_i,
        &state.vel,
        &state.omg,
        &state.acc,
        &state.gravity,
        &state.bg,
        &state.ba,
    ] {
        out.extend(*block);
    }
    out
}

// B repeated_position_observation in tests/trace/s7_model_cases.inc.
fn check_update(m: usize) {
    let file =
        Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../golden/estimator/lidar-{m}.bin"));
    let golden = fs::read(file).unwrap();
    let mut filter = OutputFilter::from_state_and_cov(default_state(), identity30());
    let mut row = [0.; 12];
    row[0] = 1.;
    let branch = update_lidar(&mut filter, &vec![row; m], &vec![2.; m], 0.25);
    assert_eq!([u8::from(branch != 2), branch], golden[..2]);
    let mut values = state_to_vec(&filter.x);
    values.extend(filter.p.into_iter().flatten());
    assert_eq!(values.len(), 942);
    for (i, value) in values.iter().enumerate() {
        let offset = 2 + 8 * i;
        let expected = f64::from_le_bytes(golden[offset..offset + 8].try_into().unwrap());
        assert_eq!(
            value.to_bits(),
            expected.to_bits(),
            "m={m} state/cov[{i}] {value} vs {expected}"
        );
    }
}
#[test]
fn empty() {
    check_update(0);
}
#[test]
fn innovation_inverse() {
    check_update(29);
}
#[test]
fn information_inverse() {
    check_update(30);
}
