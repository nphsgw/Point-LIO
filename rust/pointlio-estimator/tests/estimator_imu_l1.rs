//! Step 3 B-sourced unit and component-golden tests for `pointlio-estimator` S6 (IMU update):
//! accelerometer scaling, saturation boundaries, 6x6 PartialPivLU inverse, and exact
//! byte-for-byte reproduction of `golden/estimator/imu-0..4.bin`.
#![deny(unsafe_code)]

use pointlio_estimator::{
    ImuMeasurement, ImuUpdateParams, ImuUpdateResult, OutputFilter, ProcessNoiseParams,
    h_model_imu_output,
    linalg::{Mat6, inverse6},
    update_imu,
};
use pointlio_math::{
    linalg::{Mat3, Mat30, Vec3},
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

fn nonzero_state() -> StateOutput {
    StateOutput {
        pos: [0.5, -1.25, 2.0],
        rot: [[1.0, 0.0, 0.0], [0.0, 0.6, -0.8], [0.0, 0.8, 0.6]],
        offset_r_l_i: identity3(),
        offset_t_l_i: [0.04165, 0.02326, -0.0284],
        vel: [0.3, -0.4, 0.1],
        omg: [0.12, -0.34, 0.56],
        acc: [-0.2, 0.4, 9.7],
        gravity: [0.0, 0.0, -9.81],
        bg: [0.01, -0.02, 0.03],
        ba: [-0.05, 0.06, -0.07],
    }
}

fn dense_spd_cov() -> Mat30 {
    // Symmetric positive definite non-diagonal covariance matrix.
    from_fn(|r| {
        from_fn(|c| {
            let d = (r as isize - c as isize).abs() as f64;
            if r == c {
                2.5 + 0.05 * (r as f64)
            } else {
                0.02 * (-0.3 * d).exp()
            }
        })
    })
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

fn assert_state_bits_eq(actual: &StateOutput, expected: &StateOutput, context: &str) {
    let a = state_to_vec(actual);
    let b = state_to_vec(expected);
    assert_eq!(a.len(), 42);
    for (idx, (av, bv)) in a.iter().zip(b.iter()).enumerate() {
        assert_eq!(
            av.to_bits(),
            bv.to_bits(),
            "{context}: state component {idx} bits differ ({av:?} vs {bv:?})"
        );
    }
}

fn assert_mat30_bits_eq(actual: &Mat30, expected: &Mat30, context: &str) {
    for r in 0..30 {
        for c in 0..30 {
            assert_eq!(
                actual[r][c].to_bits(),
                expected[r][c].to_bits(),
                "{context}: cov[{r}][{c}] bits differ ({:?} vs {:?})",
                actual[r][c],
                expected[r][c]
            );
        }
    }
}

fn encode_imu_golden(result: &ImuUpdateResult, state: &StateOutput, cov: &Mat30) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(6 * 9 + 42 * 8 + 900 * 8);
    for axis in 0..6 {
        bytes.push(u8::from(result.satu_check[axis]));
        assert!(result.z_imu[axis].is_finite(), "z_imu[{axis}] non-finite");
        bytes.extend(result.z_imu[axis].to_le_bytes());
    }
    let state_vals = state_to_vec(state);
    assert_eq!(state_vals.len(), 42);
    for (idx, val) in state_vals.iter().enumerate() {
        assert!(val.is_finite(), "state[{idx}] non-finite");
        bytes.extend(val.to_le_bytes());
    }
    for (r, row) in cov.iter().enumerate() {
        for (c, val) in row.iter().enumerate() {
            assert!(val.is_finite(), "cov[{r}][{c}] non-finite");
            bytes.extend(val.to_le_bytes());
        }
    }
    assert_eq!(bytes.len(), 7590);
    bytes
}

// B reference: tests/trace/s7_model_cases.inc (EstimatorImu.ScalingSaturationAndCovariance)
// and golden/estimator/imu-0..4.bin (SHA256SUMS verified externally before running tests).
#[test]
fn s6_golden_imu_cases_match_b_bit_for_bit() {
    let boundary: f64 = 0.99 * 30.0;
    let cases: [(f64, f64, Vec3, bool); 5] = [
        (1.0, 3.0, [0.5, 0.0, 1.0], false),
        (9.81, 30.0, [0.0, 0.0, boundary.next_down()], false),
        (9.81, 30.0, [0.0, 0.0, -boundary], true),
        (9.81, 30.0, [0.0, 0.0, boundary.next_up()], true),
        (9.81, 30.0, [boundary, boundary, boundary], true),
    ];
    let golden_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../golden/estimator");
    let mut checked = 0;

    for (i, &(acc_norm, satu_acc, acc_avr, expected_sat)) in cases.iter().enumerate() {
        let params = ImuUpdateParams {
            g_m_s2: 9.81,
            acc_norm,
            satu_gyro: 35.0,
            satu_acc,
            imu_meas_omg_cov: 1.0,
            imu_meas_acc_cov: 1.0,
            check_satu: true,
        };
        let angvel_avr = if i == 4 { [0.99 * 35.0; 3] } else { [0.0; 3] };
        let meas = ImuMeasurement {
            angvel_avr,
            acc_avr,
        };
        let mut x = default_state();
        let mut p = identity30();
        let result = update_imu(&mut x, &mut p, &meas, &params);

        for axis in 0..6 {
            let axis_sat = i == 4 || (axis == 5 && expected_sat);
            assert_eq!(result.satu_check[axis], axis_sat, "imu-{i} axis {axis}");
            let measurement = if axis < 3 {
                0.0
            } else {
                acc_avr[axis - 3] * 9.81 / acc_norm
            };
            let expected_res = if axis_sat { 0.0 } else { measurement };
            assert_eq!(
                result.z_imu[axis].to_bits(),
                expected_res.to_bits(),
                "imu-{i} axis {axis} residual"
            );
            let gain = if axis_sat { 0.0 } else { 1.0 / 3.0 };
            assert_eq!(
                p[15 + axis][15 + axis],
                1.0 - gain,
                "imu-{i} P[{0}][{0}]",
                15 + axis
            );
            assert_eq!(
                p[15 + axis][24 + axis],
                -gain,
                "imu-{i} P[{}][{}]",
                15 + axis,
                24 + axis
            );
        }

        let actual_bytes = encode_imu_golden(&result, &x, &p);
        let expected_path = golden_dir.join(format!("imu-{i}.bin"));
        let expected_bytes = fs::read(&expected_path).unwrap_or_else(|err| {
            panic!("failed to read B golden {}: {err}", expected_path.display())
        });
        assert_eq!(expected_bytes.len(), 7590, "imu-{i}.bin length");
        assert_eq!(
            actual_bytes, expected_bytes,
            "imu-{i}.bin differs from B golden"
        );
        checked += 1;
    }
    assert_eq!(checked, 5);
}

// B reference: src/Estimator.cpp:364-389 (gyro saturation >= 0.99 * satu_gyro).
#[test]
fn s6_gyro_saturation_boundaries_before_at_and_after() {
    let params = ImuUpdateParams::CANONICAL_AVIA;
    let boundary: f64 = 0.99 * params.satu_gyro;
    let cases = [
        (boundary.next_down(), false),
        (-boundary.next_down(), false),
        (boundary, true),
        (-boundary, true),
        (boundary.next_up(), true),
        (-boundary.next_up(), true),
    ];
    let mut checked = 0;

    for (val, expected_sat) in cases {
        let meas = ImuMeasurement {
            angvel_avr: [0.1, val, -0.2],
            acc_avr: [0.0, 0.0, 1.0],
        };
        let mut x = default_state();
        let mut p = identity30();
        let result = update_imu(&mut x, &mut p, &meas, &params);
        assert_eq!(
            result.satu_check,
            [false, expected_sat, false, false, false, false],
            "gyro val={val:?}"
        );
        let gain = 1.0 / (2.0 + params.imu_meas_omg_cov);
        if expected_sat {
            assert_eq!(result.z_imu[1].to_bits(), 0.0_f64.to_bits());
            assert_eq!(x.omg[1].to_bits(), 0.0_f64.to_bits());
            assert_eq!(p[16][16].to_bits(), 1.0_f64.to_bits());
            assert_eq!(p[16][25].to_bits(), 0.0_f64.to_bits());
        } else {
            assert_eq!(result.z_imu[1].to_bits(), val.to_bits());
            assert!((x.omg[1] - gain * val).abs() <= 1e-14);
            assert!((p[16][16] - (1.0 - gain)).abs() <= 1e-15);
            assert!((p[16][25] - (-gain)).abs() <= 1e-15);
        }
        // Unsaturated gyro axis 0 updates normally.
        assert_eq!(result.z_imu[0].to_bits(), 0.1_f64.to_bits());
        assert!((x.omg[0] - gain * 0.1).abs() <= 1e-15);
        checked += 1;
    }
    assert_eq!(checked, 6);
}

// B reference: src/Estimator.cpp:368, 391-409 (acc scaling and saturation >= 0.99 * satu_acc).
#[test]
fn s6_acc_saturation_boundaries_avia_and_ouster() {
    let mut checked = 0;
    for params in [
        ImuUpdateParams::CANONICAL_AVIA,
        ImuUpdateParams::CANONICAL_OUSTER,
    ] {
        let boundary: f64 = 0.99 * params.satu_acc;
        for (val, expected_sat) in [
            (boundary.next_down(), false),
            (-boundary.next_down(), false),
            (boundary, true),
            (-boundary, true),
            (boundary.next_up(), true),
        ] {
            let x0 = nonzero_state();
            let meas = ImuMeasurement {
                angvel_avr: [0.0; 3],
                acc_avr: [val, 0.25, -0.5],
            };
            let obs = h_model_imu_output(&x0, &meas, &params);
            assert_eq!(
                obs.satu_check,
                [false, false, false, expected_sat, false, false]
            );
            let expected_z3 = if expected_sat {
                0.0
            } else {
                ((val * params.g_m_s2) / params.acc_norm - x0.acc[0]) - x0.ba[0]
            };
            let expected_z4 = ((0.25 * params.g_m_s2) / params.acc_norm - x0.acc[1]) - x0.ba[1];
            assert_eq!(obs.z_imu[3].to_bits(), expected_z3.to_bits());
            assert_eq!(obs.z_imu[4].to_bits(), expected_z4.to_bits());
            checked += 1;
        }
    }
    assert_eq!(checked, 10);
}

// B reference: esekfom.hpp:269-292 — when all 6 axes saturate, K has zero columns,
// P and x remain bitwise identical to input even for dense P and non-zero state.
#[test]
fn s6_all_axes_saturated_preserves_dense_state_and_cov() {
    let params = ImuUpdateParams::CANONICAL_OUSTER;
    let meas = ImuMeasurement {
        angvel_avr: [35.0, -35.0, 0.99 * 35.0],
        acc_avr: [30.0, -30.0, 0.99 * 30.0],
    };
    let initial_x = nonzero_state();
    let initial_p = dense_spd_cov();
    let mut x = initial_x.clone();
    let mut p = initial_p;

    let result = update_imu(&mut x, &mut p, &meas, &params);
    assert_eq!(result.satu_check, [true; 6]);
    for axis in 0..6 {
        assert_eq!(result.z_imu[axis].to_bits(), 0.0_f64.to_bits());
    }
    assert_state_bits_eq(&x, &initial_x, "all saturated state");
    assert_mat30_bits_eq(&p, &initial_p, "all saturated cov");
}

// B reference: src/Estimator.cpp:370 (`if (check_satu)`).
#[test]
fn s6_check_satu_false_does_not_saturate() {
    let mut params = ImuUpdateParams::CANONICAL_AVIA;
    params.check_satu = false;
    let x0 = default_state();
    let meas = ImuMeasurement {
        angvel_avr: [100.0, -100.0, 100.0],
        acc_avr: [10.0, -10.0, 10.0],
    };
    let obs = h_model_imu_output(&x0, &meas, &params);
    assert_eq!(obs.satu_check, [false; 6]);
    assert_eq!(obs.z_imu[0].to_bits(), 100.0_f64.to_bits());
    assert_eq!(obs.z_imu[3].to_bits(), (10.0 * 9.81_f64).to_bits());
    assert_eq!(obs.r_imu, [0.1; 6]);
}

// Connects initial_cov_output -> S5 -> S6 with canonical Avia and Ouster configs.
#[test]
fn s6_dense_cov_canonical_params_updates_and_stays_symmetric() {
    let q = pointlio_estimator::process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    let mut checked = 0;

    for params in [
        ImuUpdateParams::CANONICAL_AVIA,
        ImuUpdateParams::CANONICAL_OUSTER,
    ] {
        let mut filter = OutputFilter::new(nonzero_state());
        assert!(filter.predict_cov_to_imu(&q, 0.005));
        let p_before = filter.p;
        let x_before = filter.x.clone();
        let meas = ImuMeasurement {
            angvel_avr: [0.3, -0.4, 0.5],
            acc_avr: [0.2, 0.1, params.acc_norm],
        };
        let res = filter.update_imu(&meas, &params);
        assert_eq!(res.satu_check, [false; 6]);
        let expected_z0 = (meas.angvel_avr[0] - x_before.omg[0]) - x_before.bg[0];
        let expected_z5 = ((meas.acc_avr[2] * params.g_m_s2) / params.acc_norm - x_before.acc[2])
            - x_before.ba[2];
        assert_eq!(res.z_imu[0].to_bits(), expected_z0.to_bits());
        assert_eq!(res.z_imu[5].to_bits(), expected_z5.to_bits());
        assert_ne!(filter.x.omg, x_before.omg);
        assert_ne!(filter.x.acc, x_before.acc);
        assert!(filter.p[15][15] < p_before[15][15]);
        assert!(filter.p[18][18] < p_before[18][18]);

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
        checked += 1;
    }
    assert_eq!(checked, 2);
}

fn max_inv_error(a: &Mat6, inv: &Mat6) -> f64 {
    let mut max_err = 0.0_f64;
    for (r, a_row) in a.iter().enumerate() {
        for (c, _) in a_row.iter().enumerate() {
            let mut sum = 0.0;
            for (&lhs, inv_row) in a_row.iter().zip(inv.iter()) {
                sum += lhs * inv_row[c];
            }
            let target = if r == c { 1.0 } else { 0.0 };
            assert!(sum.is_finite());
            max_err = max_err.max((sum - target).abs());
        }
    }
    max_err
}

// B reference: Eigen 3.3.7 PartialPivLU::inverse() (zero diagonal row-swap, SPD, singular).
#[test]
fn s6_inverse6_pivoting_dense_and_singular() {
    // Permutation-like invertible matrix with zeros on the diagonal (requires row swaps).
    let perm: Mat6 = [
        [0.0, 2.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 4.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 5.0],
        [0.0, 0.0, 3.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 8.0, 0.0],
    ];
    let perm_inv = inverse6(&perm);
    let max_err = max_inv_error(&perm, &perm_inv);
    assert!(max_err <= 1e-15, "perm inv err {max_err:e}");

    // Dense symmetric positive definite matrix.
    let spd: Mat6 = from_fn(|r| {
        from_fn(|c| {
            let d = (r as isize - c as isize).abs() as f64;
            if r == c {
                4.0 + r as f64
            } else {
                0.5 / (1.0 + d)
            }
        })
    });
    let spd_inv = inverse6(&spd);
    let spd_err = max_inv_error(&spd, &spd_inv);
    assert!(spd_err <= 1e-13, "spd inv err {spd_err:e}");

    // Singular matrix with zero row/col produces non-finite entries (matching Eigen 3.3.7).
    let mut singular = spd;
    singular[3] = [0.0; 6];
    for row in &mut singular {
        row[3] = 0.0;
    }
    let sing_inv = inverse6(&singular);
    assert!(
        sing_inv.iter().flatten().any(|v| !v.is_finite()),
        "singular inverse must produce non-finite entries like Eigen 3.3.7"
    );
}

#[test]
fn s6_output_filter_update_imu_matches_free_function() {
    let params = ImuUpdateParams::CANONICAL_OUSTER;
    let meas = ImuMeasurement {
        angvel_avr: [0.4, -0.2, 35.0],
        acc_avr: [-1.5, 2.5, 9.81],
    };
    let x0 = nonzero_state();
    let p0 = dense_spd_cov();

    let mut x = x0.clone();
    let mut p = p0;
    let free_res = update_imu(&mut x, &mut p, &meas, &params);

    let mut filter = OutputFilter::from_state_and_cov(x0, p0);
    let method_res = filter.update_imu(&meas, &params);

    assert_eq!(
        method_res.satu_check,
        [false, false, true, false, false, false]
    );
    assert_eq!(method_res.satu_check, free_res.satu_check);
    for axis in 0..6 {
        assert_eq!(
            method_res.z_imu[axis].to_bits(),
            free_res.z_imu[axis].to_bits()
        );
    }
    assert_state_bits_eq(&filter.x, &x, "OutputFilter::update_imu state");
    assert_mat30_bits_eq(&filter.p, &p, "OutputFilter::update_imu cov");
}
