//! Step 2 B-sourced unit tests for `pointlio-estimator`:
//! initial covariance, process noise Q_output, S4i/S4g/S5 prediction wiring,
//! and BL-014 / BL-016 observation buffer capacity boundaries.
#![deny(unsafe_code)]

use pointlio_estimator::{
    MAX_OBSERVATION_POINTS, ObservationBuffers, ObservationCapacityError, OutputFilter,
    ProcessNoiseParams, check_observation_point_count, initial_cov_output, predict_cov_to_imu,
    predict_state_to_group, predict_state_to_imu, process_noise_cov_output, reset_cov_output,
};
use pointlio_math::{
    golden::{COMPONENTS, Component, Record, decode},
    linalg::{Mat3, Mat30, Vec3},
    state::StateOutput,
};
use std::{array::from_fn, fs, path::Path};

// Preregistered tolerances (docs/metrics-preregistration.md & tests/math/compare_math_golden.py):
// u = 2^-53 = 0.5 * f64::EPSILON; predict_state uses 64u per state block, predict_cov uses 1e-10.
const R_STATE: f64 = 64.0 * (0.5 * f64::EPSILON);
const R_COV: f64 = 1e-10;
const STATE_BLOCKS: [usize; 10] = [3, 9, 9, 3, 3, 3, 3, 3, 3, 3];

fn math_golden_component(name: &str) -> Component {
    COMPONENTS
        .iter()
        .copied()
        .find(|c| c.name == name)
        .unwrap_or_else(|| panic!("missing math golden schema for {name}"))
}

// `golden/math/SHA256SUMS` is verified externally prior to running tests
// (`sha256sum --quiet -c SHA256SUMS` and `rust/run_math_golden.sh`).
fn load_math_golden(name: &str) -> Vec<Record> {
    let component = math_golden_component(name);
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../golden/math")
        .join(format!("{name}.bin"));
    let bytes = fs::read(&path)
        .unwrap_or_else(|err| panic!("failed to read B golden {}: {err}", path.display()));
    decode(&bytes, component)
        .unwrap_or_else(|err| panic!("failed to decode B golden {}: {err}", path.display()))
}

fn vec3_from_slice(values: &[f64], offset: usize) -> Vec3 {
    [values[offset], values[offset + 1], values[offset + 2]]
}

fn mat3_from_slice(values: &[f64], offset: usize) -> Mat3 {
    from_fn(|r| from_fn(|c| values[offset + 3 * r + c]))
}

fn mat30_from_slice(values: &[f64], offset: usize) -> Mat30 {
    from_fn(|r| from_fn(|c| values[offset + 30 * r + c]))
}

fn state_from_slice(values: &[f64], offset: usize) -> StateOutput {
    StateOutput {
        pos: vec3_from_slice(values, offset),
        rot: mat3_from_slice(values, offset + 3),
        offset_r_l_i: mat3_from_slice(values, offset + 12),
        offset_t_l_i: vec3_from_slice(values, offset + 21),
        vel: vec3_from_slice(values, offset + 24),
        omg: vec3_from_slice(values, offset + 27),
        acc: vec3_from_slice(values, offset + 30),
        gravity: vec3_from_slice(values, offset + 33),
        bg: vec3_from_slice(values, offset + 36),
        ba: vec3_from_slice(values, offset + 39),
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

fn mat30_to_vec(matrix: &Mat30) -> Vec<f64> {
    matrix.iter().flatten().copied().collect()
}

fn assert_state_bits_eq(actual: &StateOutput, expected: &StateOutput, context: &str) {
    let a = state_to_vec(actual);
    let b = state_to_vec(expected);
    assert_eq!(a.len(), 42);
    for (idx, (av, bv)) in a.iter().zip(b.iter()).enumerate() {
        assert_eq!(
            av.to_bits(),
            bv.to_bits(),
            "{context}: state component {idx} bits changed ({av:?} vs {bv:?})"
        );
    }
}

fn assert_mat30_bits_eq(actual: &Mat30, expected: &Mat30, context: &str) {
    for r in 0..30 {
        for c in 0..30 {
            assert_eq!(
                actual[r][c].to_bits(),
                expected[r][c].to_bits(),
                "{context}: cov[{r}][{c}] bits changed ({:?} vs {:?})",
                actual[r][c],
                expected[r][c]
            );
        }
    }
}

fn assert_state_matches_b(actual: &StateOutput, expected: &[f64], record_idx: usize, label: &str) {
    let actual_vec = state_to_vec(actual);
    assert_eq!(expected.len(), 42);
    let mut offset = 0;
    for &size in &STATE_BLOCKS {
        let scale = expected[offset..offset + size]
            .iter()
            .map(|v| v.abs())
            .fold(0.0_f64, f64::max);
        for j in offset..offset + size {
            let av = actual_vec[j];
            let bv = expected[j];
            assert!(
                bv.is_finite(),
                "{label}[{record_idx}][{j}] B reference is non-finite"
            );
            assert!(av.is_finite(), "{label}[{record_idx}][{j}] is non-finite");
            let tol = R_STATE * scale + R_STATE * bv.abs();
            let diff = (av - bv).abs();
            assert!(
                diff <= tol,
                "{label}[{record_idx}][{j}] diff {diff:e} > tol {tol:e} (actual={av:.17e}, b={bv:.17e})"
            );
        }
        offset += size;
    }
}

fn assert_cov_matches_b(actual: &Mat30, expected: &[f64], record_idx: usize, label: &str) {
    let actual_vec = mat30_to_vec(actual);
    assert_eq!(expected.len(), 900);
    let scale = expected.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
    for (j, (&av, &bv)) in actual_vec.iter().zip(expected.iter()).enumerate() {
        assert!(
            bv.is_finite(),
            "{label}[{record_idx}][{j}] B reference is non-finite"
        );
        assert!(av.is_finite(), "{label}[{record_idx}][{j}] is non-finite");
        let tol = R_COV * scale + R_COV * bv.abs();
        let diff = (av - bv).abs();
        assert!(
            diff <= tol,
            "{label}[{record_idx}][{j}] diff {diff:e} > tol {tol:e} (actual={av:.17e}, b={bv:.17e})"
        );
    }
}

fn probe_cov() -> Mat30 {
    from_fn(|r| from_fn(|c| (r as f64) * 31.0 - (c as f64) * 1.25 + 0.375))
}

fn sample_state() -> StateOutput {
    StateOutput {
        pos: [1.25, -2.5, 0.75],
        rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        offset_r_l_i: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        offset_t_l_i: [0.04165, 0.02326, -0.0284],
        vel: [0.5, -0.3, 0.1],
        omg: [0.2, -0.15, 0.4],
        acc: [0.1, -0.2, 9.81],
        gravity: [0.0, 0.0, -9.81],
        bg: [0.001, -0.002, 0.003],
        ba: [-0.01, 0.02, -0.03],
    }
}

// B reference: src/parameters.cpp:233 reset_cov_output
// Diagonal: 0..21 = 0.01, 21..24 = 0.0001, 24..30 = 0.001; off-diagonal = 0.0.
#[test]
fn initial_cov_output_matches_b_blocks_and_boundaries() {
    let p_init = initial_cov_output();
    // Explicit boundary indices called out in plan §5 (21 and 24).
    assert_eq!(p_init[20][20].to_bits(), 0.01_f64.to_bits());
    assert_eq!(p_init[21][21].to_bits(), 0.0001_f64.to_bits());
    assert_eq!(p_init[23][23].to_bits(), 0.0001_f64.to_bits());
    assert_eq!(p_init[24][24].to_bits(), 0.001_f64.to_bits());
    assert_eq!(p_init[29][29].to_bits(), 0.001_f64.to_bits());

    let mut diag_checked = 0;
    let mut off_diag_checked = 0;
    for (r, row) in p_init.iter().enumerate() {
        for (c, &value) in row.iter().enumerate() {
            if r == c {
                let expected: f64 = if r < 21 {
                    0.01
                } else if r < 24 {
                    0.0001
                } else {
                    0.001
                };
                assert_eq!(
                    value.to_bits(),
                    expected.to_bits(),
                    "initial cov diagonal[{r}] mismatch"
                );
                diag_checked += 1;
            } else {
                assert_eq!(
                    value.to_bits(),
                    0.0_f64.to_bits(),
                    "initial cov off-diagonal[{r}][{c}] must be +0.0"
                );
                off_diag_checked += 1;
            }
        }
    }
    assert_eq!((diag_checked, off_diag_checked), (30, 870));

    let mut dirty = probe_cov();
    reset_cov_output(&mut dirty);
    assert_mat30_bits_eq(&dirty, &p_init, "reset_cov_output");

    let mut filter = OutputFilter::new(sample_state());
    assert_mat30_bits_eq(&filter.p, &p_init, "OutputFilter::new");
    filter.p = probe_cov();
    filter.reset_cov();
    assert_mat30_bits_eq(&filter.p, &p_init, "OutputFilter::reset_cov");
}

// B reference: src/Estimator.cpp:46 process_noise_cov_output & src/parameters.cpp:103
// Diagonal 3x3 blocks at 12 (vel_cov=20), 15 (gyr_cov_output=1000),
// 18 (acc_cov_output=500), 24 (b_gyr_cov=0.0001), 27 (b_acc_cov=0.0001); others 0.
#[test]
fn process_noise_cov_output_matches_b_canonical_and_block_layout() {
    assert_eq!(
        ProcessNoiseParams::CANONICAL,
        ProcessNoiseParams {
            vel_cov: 20.0,
            gyr_cov_output: 1000.0,
            acc_cov_output: 500.0,
            b_gyr_cov: 0.0001,
            b_acc_cov: 0.0001,
        }
    );

    let q_canonical = process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    let expected_canonical_diag = |idx: usize| -> f64 {
        match idx {
            12..15 => 20.0,
            15..18 => 1000.0,
            18..21 => 500.0,
            24..27 => 0.0001,
            27..30 => 0.0001,
            _ => 0.0,
        }
    };
    let mut checked = 0;
    for (r, row) in q_canonical.iter().enumerate() {
        for (c, &value) in row.iter().enumerate() {
            let expected = if r == c {
                expected_canonical_diag(r)
            } else {
                0.0
            };
            assert_eq!(
                value.to_bits(),
                expected.to_bits(),
                "canonical Q[{r}][{c}] mismatch"
            );
            checked += 1;
        }
    }
    assert_eq!(checked, 900);

    // Distinct values distinguish every 3x3 block (including bg vs ba and gravity=0).
    let custom = ProcessNoiseParams {
        vel_cov: 11.0,
        gyr_cov_output: 22.0,
        acc_cov_output: 33.0,
        b_gyr_cov: 44.0,
        b_acc_cov: 55.0,
    };
    let q_custom = process_noise_cov_output(&custom);
    let expected_custom_diag = |idx: usize| -> f64 {
        match idx {
            12..15 => 11.0,
            15..18 => 22.0,
            18..21 => 33.0,
            24..27 => 44.0,
            27..30 => 55.0,
            _ => 0.0,
        }
    };
    for (r, row) in q_custom.iter().enumerate() {
        for (c, &value) in row.iter().enumerate() {
            let expected = if r == c { expected_custom_diag(r) } else { 0.0 };
            assert_eq!(
                value.to_bits(),
                expected.to_bits(),
                "custom Q[{r}][{c}] mismatch"
            );
        }
    }
}

// B reference: src/laserMapping.cpp:618 predict_state_to_imu + golden/math/predict_state.bin
#[test]
fn s4i_predict_state_to_imu_matches_b_golden_and_preserves_cov() {
    let records = load_math_golden("predict_state");
    assert_eq!(records.len(), 60);
    let q = process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    let cov_probe = probe_cov();
    let mut checked = 0;

    for (idx, record) in records.iter().enumerate() {
        let input_state = state_from_slice(&record.input, 0);
        let dt = record.input[42];

        let mut x = input_state.clone();
        let mut p = cov_probe;
        predict_state_to_imu(&mut x, &mut p, &q, dt);
        assert_state_matches_b(&x, &record.output, idx, "S4i free");
        assert_mat30_bits_eq(&p, &cov_probe, "S4i free must not modify cov");

        let mut filter = OutputFilter::from_state_and_cov(input_state, cov_probe);
        filter.predict_state_to_imu(&q, dt);
        assert_state_matches_b(&filter.x, &record.output, idx, "S4i filter");
        assert_mat30_bits_eq(&filter.p, &cov_probe, "S4i filter must not modify cov");
        checked += 1;
    }
    assert_eq!(checked, 60);
}

// B reference: src/laserMapping.cpp:657 predict_state_to_group + golden/math/predict_state.bin
#[test]
fn s4g_predict_state_to_group_matches_b_golden_and_preserves_cov() {
    let records = load_math_golden("predict_state");
    assert_eq!(records.len(), 60);
    let q = process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    let cov_probe = probe_cov();
    let mut checked = 0;

    for (idx, record) in records.iter().enumerate() {
        let input_state = state_from_slice(&record.input, 0);
        let dt = record.input[42];

        let mut x = input_state.clone();
        let mut p = cov_probe;
        predict_state_to_group(&mut x, &mut p, &q, dt);
        assert_state_matches_b(&x, &record.output, idx, "S4g free");
        assert_mat30_bits_eq(&p, &cov_probe, "S4g free must not modify cov");

        let mut filter = OutputFilter::from_state_and_cov(input_state, cov_probe);
        filter.predict_state_to_group(&q, dt);
        assert_state_matches_b(&filter.x, &record.output, idx, "S4g filter");
        assert_mat30_bits_eq(&filter.p, &cov_probe, "S4g filter must not modify cov");
        checked += 1;
    }
    assert_eq!(checked, 60);
}

// B reference: src/laserMapping.cpp:618-678 — unlike S5 (`dt_cov > 0.0`), S4i and S4g
// invoke `predict(dt, ..., true, false)` unconditionally without skipping non-positive `dt`.
#[test]
fn s4_predict_state_handles_zero_and_negative_dt_without_modifying_cov() {
    let q = process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    let cov_probe = probe_cov();
    let initial_x = sample_state();

    for dt_zero in [0.0_f64, -0.0_f64] {
        let mut x_imu = initial_x.clone();
        let mut p_imu = cov_probe;
        predict_state_to_imu(&mut x_imu, &mut p_imu, &q, dt_zero);
        assert_state_bits_eq(&x_imu, &initial_x, "S4i zero dt state");
        assert_mat30_bits_eq(&p_imu, &cov_probe, "S4i zero dt cov");

        let mut x_grp = initial_x.clone();
        let mut p_grp = cov_probe;
        predict_state_to_group(&mut x_grp, &mut p_grp, &q, dt_zero);
        assert_state_bits_eq(&x_grp, &initial_x, "S4g zero dt state");
        assert_mat30_bits_eq(&p_grp, &cov_probe, "S4g zero dt cov");

        let mut f_imu = OutputFilter::from_state_and_cov(initial_x.clone(), cov_probe);
        f_imu.predict_state_to_imu(&q, dt_zero);
        assert_state_bits_eq(&f_imu.x, &initial_x, "S4i filter zero dt state");
        assert_mat30_bits_eq(&f_imu.p, &cov_probe, "S4i filter zero dt cov");

        let mut f_grp = OutputFilter::from_state_and_cov(initial_x.clone(), cov_probe);
        f_grp.predict_state_to_group(&q, dt_zero);
        assert_state_bits_eq(&f_grp.x, &initial_x, "S4g filter zero dt state");
        assert_mat30_bits_eq(&f_grp.p, &cov_probe, "S4g filter zero dt cov");
    }

    let dt_neg = -0.005;
    let expected_pos: Vec3 = from_fn(|i| initial_x.pos[i] + dt_neg * initial_x.vel[i]);
    // sample_state has identity rot, so rot * acc + gravity = [0.1, -0.2, 0.0].
    let expected_vel: Vec3 = [
        initial_x.vel[0] + dt_neg * (initial_x.acc[0] + initial_x.gravity[0]),
        initial_x.vel[1] + dt_neg * (initial_x.acc[1] + initial_x.gravity[1]),
        initial_x.vel[2] + dt_neg * (initial_x.acc[2] + initial_x.gravity[2]),
    ];

    let mut x_imu = initial_x.clone();
    let mut p_imu = cov_probe;
    predict_state_to_imu(&mut x_imu, &mut p_imu, &q, dt_neg);
    assert_mat30_bits_eq(&p_imu, &cov_probe, "S4i negative dt cov");
    for i in 0..3 {
        assert_eq!(x_imu.pos[i].to_bits(), expected_pos[i].to_bits());
        assert_eq!(x_imu.vel[i].to_bits(), expected_vel[i].to_bits());
    }
    assert_ne!(x_imu.rot, initial_x.rot);

    let mut x_grp = initial_x.clone();
    let mut p_grp = cov_probe;
    predict_state_to_group(&mut x_grp, &mut p_grp, &q, dt_neg);
    assert_state_bits_eq(&x_grp, &x_imu, "S4g negative dt matches S4i");
    assert_mat30_bits_eq(&p_grp, &cov_probe, "S4g negative dt cov");

    let mut f_imu = OutputFilter::from_state_and_cov(initial_x.clone(), cov_probe);
    f_imu.predict_state_to_imu(&q, dt_neg);
    assert_state_bits_eq(&f_imu.x, &x_imu, "S4i filter negative dt");
    assert_mat30_bits_eq(&f_imu.p, &cov_probe, "S4i filter negative dt cov");

    let mut f_grp = OutputFilter::from_state_and_cov(initial_x, cov_probe);
    f_grp.predict_state_to_group(&q, dt_neg);
    assert_state_bits_eq(&f_grp.x, &x_imu, "S4g filter negative dt");
    assert_mat30_bits_eq(&f_grp.p, &cov_probe, "S4g filter negative dt cov");
}

// B reference: src/laserMapping.cpp:635 predict_cov_to_imu + golden/math/predict_cov.bin
#[test]
fn s5_predict_cov_to_imu_matches_b_golden_and_preserves_state() {
    let records = load_math_golden("predict_cov");
    assert_eq!(records.len(), 30);
    let mut checked = 0;

    for (idx, record) in records.iter().enumerate() {
        let input_state = state_from_slice(&record.input, 0);
        let input_p = mat30_from_slice(&record.input, 42);
        let input_q = mat30_from_slice(&record.input, 942);
        let dt_cov = record.input[1842];
        assert!(dt_cov > 0.0);

        let mut x = input_state.clone();
        let mut p = input_p;
        assert!(predict_cov_to_imu(&mut x, &mut p, &input_q, dt_cov));
        assert_cov_matches_b(&p, &record.output, idx, "S5 free");
        assert_state_bits_eq(&x, &input_state, "S5 free must not modify state");

        let mut filter = OutputFilter::from_state_and_cov(input_state.clone(), input_p);
        assert!(filter.predict_cov_to_imu(&input_q, dt_cov));
        assert_cov_matches_b(&filter.p, &record.output, idx, "S5 filter");
        assert_state_bits_eq(&filter.x, &input_state, "S5 filter must not modify state");
        checked += 1;
    }
    assert_eq!(checked, 30);
}

// B reference: src/laserMapping.cpp:639 `if (dt_cov > 0.0) { ... return true; } return false;`
#[test]
fn s5_predict_cov_to_imu_skips_non_positive_dt_and_preserves_both() {
    let q = process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    let initial_x = sample_state();
    let initial_p = initial_cov_output();
    let non_positive = [0.0, -0.0, -1e-9, -0.01, f64::NAN];
    let mut checked = 0;

    for dt_cov in non_positive {
        let mut x = initial_x.clone();
        let mut p = initial_p;
        assert!(
            !predict_cov_to_imu(&mut x, &mut p, &q, dt_cov),
            "S5 free must return false for dt_cov={dt_cov:?}"
        );
        assert_state_bits_eq(&x, &initial_x, "S5 skipped free state");
        assert_mat30_bits_eq(&p, &initial_p, "S5 skipped free cov");

        let mut filter = OutputFilter::from_state_and_cov(initial_x.clone(), initial_p);
        assert!(
            !filter.predict_cov_to_imu(&q, dt_cov),
            "S5 filter must return false for dt_cov={dt_cov:?}"
        );
        assert_state_bits_eq(&filter.x, &initial_x, "S5 skipped filter state");
        assert_mat30_bits_eq(&filter.p, &initial_p, "S5 skipped filter cov");
        checked += 1;
    }
    assert_eq!(checked, 5);
}

// Connects initial_cov_output + canonical Q_output through S5 and checks analytical blocks and symmetry.
#[test]
fn s5_canonical_initial_cov_propagation_updates_cov_only_and_stays_symmetric() {
    let q = process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    let initial_x = sample_state();
    let dt_cov = 0.005;
    let dt2 = dt_cov * dt_cov;
    let mut filter = OutputFilter::new(initial_x.clone());

    assert!(filter.predict_cov_to_imu(&q, dt_cov));
    assert_state_bits_eq(&filter.x, &initial_x, "S5 canonical state unchanged");

    // Blocks where df/dx row is zero (omg 15..18, acc 18..21, gravity 21..24, bg 24..27, ba 27..30)
    // satisfy P_ii' = P_ii + Q_ii * dt^2 exactly.
    for idx in 15..18 {
        let expected = 0.01 + 1000.0 * dt2;
        assert!(
            (filter.p[idx][idx] - expected).abs() <= 1e-18,
            "omg diagonal[{idx}] mismatch: {} vs {}",
            filter.p[idx][idx],
            expected
        );
    }
    for idx in 18..21 {
        let expected = 0.01 + 500.0 * dt2;
        assert!(
            (filter.p[idx][idx] - expected).abs() <= 1e-18,
            "acc diagonal[{idx}] mismatch: {} vs {}",
            filter.p[idx][idx],
            expected
        );
    }
    for idx in 21..24 {
        assert!((filter.p[idx][idx] - 0.0001).abs() <= 1e-18);
    }
    for idx in 24..30 {
        let expected = 0.001 + 0.0001 * dt2;
        assert!(
            (filter.p[idx][idx] - expected).abs() <= 1e-18,
            "bias diagonal[{idx}] mismatch: {} vs {}",
            filter.p[idx][idx],
            expected
        );
    }
    // Velocity rows (12..15) couple rot, acc, and gravity with positive variances in addition to
    // vel_cov * dt^2, so every diagonal strictly exceeds 0.01 + 20.0 * dt^2.
    for idx in 12..15 {
        assert!(
            filter.p[idx][idx] > 0.01 + 20.0 * dt2,
            "vel diagonal[{idx}] did not exceed P_init + Q_vel * dt^2: {}",
            filter.p[idx][idx]
        );
    }

    let max_abs = filter
        .p
        .iter()
        .flatten()
        .map(|v| {
            assert!(v.is_finite());
            v.abs()
        })
        .fold(0.0_f64, f64::max);
    let mut max_asym = 0.0_f64;
    for r in 0..30 {
        for c in 0..30 {
            max_asym = max_asym.max((filter.p[r][c] - filter.p[c][r]).abs());
        }
    }
    assert!(max_asym <= 1e-13 * max_abs);
}

// B reference: tests/math/math_tests.cpp:981 EstimatorBuffers.StorageMatchesEachFrame (BL-014)
#[test]
fn bl014_observation_buffers_storage_matches_each_frame() {
    let mut buffers = ObservationBuffers::default();
    assert!(buffers.is_empty());

    buffers.resize(2).expect("2 points must be accepted");
    assert_eq!(buffers.len(), 2);
    assert_eq!(buffers.pbody_list().len(), 2);
    assert_eq!(buffers.crossmat_list().len(), 2);
    assert_eq!(buffers.point_selected_surf().len(), 2);
    buffers.point_selected_surf_mut()[0] = true;
    buffers.point_selected_surf_mut()[1] = true;

    buffers.resize(1).expect("1 point must be accepted");
    assert_eq!(buffers.len(), 1);
    assert_eq!(buffers.pbody_list().len(), 1);
    assert_eq!(buffers.crossmat_list().len(), 1);
    assert_eq!(buffers.point_selected_surf().len(), 1);
    assert!(!buffers.point_selected_surf()[0]);

    buffers.resize(0).expect("0 points must be accepted");
    assert!(buffers.is_empty());
    assert!(buffers.pbody_list().is_empty());
    assert!(buffers.crossmat_list().is_empty());
    assert!(buffers.point_selected_surf().is_empty());
}

// B reference: tests/math/math_tests.cpp:994 EstimatorBuffers.RejectsCountsAboveSelectionCapacity (BL-016)
#[test]
fn bl016_accepts_max_capacity_and_rejects_overflow_before_selection_access() {
    assert_eq!(MAX_OBSERVATION_POINTS, 100_000);
    assert_eq!(check_observation_point_count(0), Ok(()));
    assert_eq!(
        check_observation_point_count(MAX_OBSERVATION_POINTS),
        Ok(())
    );
    assert_eq!(
        check_observation_point_count(MAX_OBSERVATION_POINTS + 1),
        Err(ObservationCapacityError {
            point_count: 100_001,
            capacity: 100_000,
        })
    );
    assert_eq!(
        check_observation_point_count(usize::MAX),
        Err(ObservationCapacityError {
            point_count: usize::MAX,
            capacity: 100_000,
        })
    );

    let full = ObservationBuffers::for_frame_count(MAX_OBSERVATION_POINTS)
        .expect("100,000 points must be accepted");
    assert_eq!(full.len(), MAX_OBSERVATION_POINTS);
    assert_eq!(full.point_selected_surf().len(), MAX_OBSERVATION_POINTS);
    assert_eq!(
        ObservationBuffers::for_frame_count(MAX_OBSERVATION_POINTS + 1),
        Err(ObservationCapacityError {
            point_count: 100_001,
            capacity: 100_000,
        })
    );

    // Rejecting on an empty buffer stops before touching or resizing selection storage.
    let mut empty = ObservationBuffers::default();
    assert_eq!(
        empty.resize(MAX_OBSERVATION_POINTS + 1),
        Err(ObservationCapacityError {
            point_count: 100_001,
            capacity: 100_000,
        })
    );
    assert!(empty.is_empty());
    assert!(empty.point_selected_surf().is_empty());

    // Rejecting after a valid 100,000-point frame leaves all buffers and selection flags untouched.
    let mut buffers = ObservationBuffers::default();
    buffers
        .resize(MAX_OBSERVATION_POINTS)
        .expect("100,000 points must be accepted");
    buffers.pbody_list_mut()[0] = [1.0, -2.0, 3.5];
    buffers.point_selected_surf_mut()[0] = true;
    buffers.point_selected_surf_mut()[MAX_OBSERVATION_POINTS - 1] = true;

    assert_eq!(
        buffers.resize(MAX_OBSERVATION_POINTS + 1),
        Err(ObservationCapacityError {
            point_count: 100_001,
            capacity: 100_000,
        })
    );
    assert_eq!(buffers.len(), MAX_OBSERVATION_POINTS);
    assert_eq!(buffers.pbody_list().len(), MAX_OBSERVATION_POINTS);
    assert_eq!(buffers.crossmat_list().len(), MAX_OBSERVATION_POINTS);
    assert_eq!(buffers.point_selected_surf().len(), MAX_OBSERVATION_POINTS);
    assert_eq!(buffers.pbody_list()[0], [1.0, -2.0, 3.5]);
    assert!(buffers.point_selected_surf()[0]);
    assert!(buffers.point_selected_surf()[MAX_OBSERVATION_POINTS - 1]);
}
