//! J3/J4 replay from B's entry state, with row-major STATE and COV records.
use pointlio_estimator::{
    ImuMeasurement, ImuUpdateParams, ProcessNoiseParams, predict_cov_to_imu,
    predict_state_to_group, predict_state_to_imu, process_noise_cov_output, update_imu,
};
use pointlio_math::{linalg::Mat30, state::StateOutput};
use std::array::from_fn;

fn number(bytes: &[u8], offset: usize) -> f64 {
    f64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap())
}

fn triple(bytes: &[u8], offset: usize) -> [f64; 3] {
    from_fn(|i| number(bytes, offset + 8 * i))
}

pub fn state(bytes: &[u8]) -> StateOutput {
    let row = |i: usize| triple(bytes, 24 * i);
    StateOutput {
        pos: row(0),
        rot: from_fn(|i| row(i + 1)),
        offset_r_l_i: from_fn(|i| row(i + 4)),
        offset_t_l_i: row(7),
        vel: row(8),
        omg: row(9),
        acc: row(10),
        gravity: row(11),
        bg: row(12),
        ba: row(13),
    }
}

fn fields(s: &StateOutput) -> [&[f64]; 10] {
    [
        &s.pos,
        s.rot.as_flattened(),
        s.offset_r_l_i.as_flattened(),
        &s.offset_t_l_i,
        &s.vel,
        &s.omg,
        &s.acc,
        &s.gravity,
        &s.bg,
        &s.ba,
    ]
}

pub fn state_bytes(s: &StateOutput) -> Vec<u8> {
    fields(s)
        .into_iter()
        .flatten()
        .flat_map(|v| v.to_le_bytes())
        .collect()
}

pub fn covariance(bytes: &[u8]) -> Mat30 {
    from_fn(|i| from_fn(|j| number(bytes, 8 * (30 * i + j))))
}

fn max_abs(values: &[f64]) -> f64 {
    values.iter().fold(0f64, |m, v| m.max(v.abs()))
}

// Count the separate completion condition alongside J4 (boxminus).
thread_local! { pub static MATRIX_MISMATCHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) }; }

fn compare_state(candidate: &StateOutput, reference: &StateOutput) -> Result<(), String> {
    let delta = candidate.boxminus(reference);
    let r = 32.0 * f64::EPSILON; // 64u
    for (i, (b, c)) in fields(reference)
        .into_iter()
        .zip(fields(candidate))
        .enumerate()
    {
        if !b.iter().chain(c).all(|x| x.is_finite()) {
            return Err(format!("nonfinite STATE field {i}"));
        }
        let a = r * max_abs(b);
        // Also diagnose matrix corruption that cancels in the antisymmetric
        // part of Log. Use the registered predict_state component bound.
        if b.len() == 9
            && b.iter()
                .zip(c)
                .any(|(v, w)| (w - v).abs() > a + r * v.abs())
        {
            MATRIX_MISMATCHES.with(|count| count.set(count.get() + 1));
        }
        for j in 0..3 {
            let d = delta[3 * i + j];
            // Rotation differences are tangent vectors at B (reference zero).
            let limit = if b.len() == 9 { a } else { a + r * b[j].abs() };
            if !d.is_finite() || d.abs() > limit {
                return Err(format!(
                    "STATE field {i}[{j}] difference {d} exceeds {limit}"
                ));
            }
        }
    }
    Ok(())
}

fn exact(values: &[f64], bytes: &[u8], label: &str) -> Result<(), String> {
    for (i, v) in values.iter().enumerate() {
        if !v.is_finite() || v.to_le_bytes() != bytes[8 * i..8 * i + 8] {
            return Err(format!("{label}[{i}] mismatch or nonfinite"));
        }
    }
    Ok(())
}

fn imu(mut x: StateOutput, input: &[u8], out: &[u8], avia: bool, p: &[u8]) -> Result<(), String> {
    let mut cov = covariance(p);
    let meas = ImuMeasurement {
        angvel_avr: triple(input, 16),
        acc_avr: triple(input, 40),
    };
    let params = if avia {
        ImuUpdateParams::CANONICAL_AVIA
    } else {
        ImuUpdateParams::CANONICAL_OUSTER
    };
    let result = update_imu(&mut x, &mut cov, &meas, &params);
    if result.satu_check.map(u8::from) != out[..6] {
        return Err("satu_check mismatch".into());
    }
    exact(&result.z_imu, &out[6..54], "z_IMU")?;
    if !fields(&x).into_iter().flatten().all(|v| v.is_finite()) || state_bytes(&x) != out[54..390] {
        return Err("S6 STATE mismatch or nonfinite".into());
    }
    exact(cov.as_flattened(), &out[406..7606], "S6 COV")
}

/// x is the last B STATE. Only S6 needs p, the immediately preceding S5 OUT COV.
pub fn check(
    stage: u8,
    input: &[u8],
    out: &[u8],
    avia: bool,
    x: &[u8],
    p: &[u8],
) -> Result<(), String> {
    let sizes = match stage {
        9 => (36, 370),
        10 => (7236, 7570),
        11 => (64, 7608),
        12 => (48, 370),
        _ => return Err("unexpected prediction stage".into()),
    };
    if sizes != (input.len(), out.len()) || x.len() != 336 || (stage == 11 && p.len() != 7200) {
        return Err("bad replay payload length".into());
    }
    if out[out.len() - 2..] != [0, 0] {
        return Err("nonfinite output flags".into());
    }
    let mut candidate = state(x);
    if stage == 11 {
        return imu(candidate, input, out, avia, p);
    }
    let (previous, current) = match stage {
        9 => (16, 28),
        10 => (7228, 7220),
        _ => (16, 24),
    };
    let now = number(input, current);
    let dt = now - number(input, previous);
    if !dt.is_finite() || dt.to_le_bytes() != out[..8] || now.to_le_bytes() != out[8..16] {
        return Err("prediction time mismatch".into());
    }
    let q = process_noise_cov_output(&ProcessNoiseParams::CANONICAL);
    if stage == 10 {
        let mut cov = covariance(&input[16..7216]);
        if !predict_cov_to_imu(&mut candidate, &mut cov, &q, dt)
            || state_bytes(&candidate) != out[16..352]
        {
            return Err("S5 skipped or changed state".into());
        }
        let reference = covariance(&out[368..7568]);
        let a = 1e-10 * max_abs(reference.as_flattened());
        for (i, (b, c)) in reference
            .as_flattened()
            .iter()
            .zip(cov.as_flattened())
            .enumerate()
        {
            if !b.is_finite() || !c.is_finite() || (c - b).abs() > a + 1e-10 * b.abs() {
                return Err(format!("S5 COV[{i}] B={b} C={c}"));
            }
        }
        return Ok(());
    }
    // State-only prediction never reads covariance.
    let mut unused = [[0.; 30]; 30];
    if stage == 9 {
        predict_state_to_imu(&mut candidate, &mut unused, &q, dt);
    } else {
        predict_state_to_group(&mut candidate, &mut unused, &q, dt);
    }
    compare_state(&candidate, &state(&out[16..352]))
}
#[cfg(test)]
mod tests {
    use super::*;

    fn identity() -> [u8; 336] {
        let mut x = [0; 336];
        for i in [3, 7, 11, 12, 16, 20] {
            x[8 * i..8 * i + 8].copy_from_slice(&1f64.to_le_bytes());
        }
        x
    }

    #[test]
    fn diagonal_corruption_is_not_a_rotation_error_vector() {
        let x = identity();
        let mut broken = x;
        broken[24..32].copy_from_slice(&(1.0_f64 + 1e-9).to_le_bytes());
        let mut out = [0; 370];
        out[16..352].copy_from_slice(&x);
        for (stage, n) in [(9, 36), (12, 48)] {
            let before = MATRIX_MISMATCHES.get();
            check(stage, &vec![0; n], &out, true, &broken, &[]).unwrap();
            assert_eq!(MATRIX_MISMATCHES.get(), before + 1);
        }
    }

    #[test]
    fn valid_tangent_perturbation() {
        let mut b = state(&identity());
        b.rot = pointlio_math::so3::exp(&[0., 0., std::f64::consts::FRAC_PI_4], 1.);
        let mut c = b.clone();
        // First-order entries of B * Exp([t,t,0]). The production exp truncates tiny angles.
        let t = 6e-15;
        c.rot[0][2] = 2.0_f64.sqrt() * t;
        c.rot[2][0] = -t;
        c.rot[2][1] = t;
        assert!(c.rot[0][2] > 32. * f64::EPSILON);
        compare_state(&c, &b).unwrap();
    }

    #[test]
    fn stationary_state_and_corrupt_position() {
        let x = identity();
        let mut out = [0; 370];
        out[16..352].copy_from_slice(&x);
        for (stage, n) in [(9, 36), (12, 48)] {
            let input = vec![0; n];
            check(stage, &input, &out, true, &x, &[]).unwrap();
            out[16..24].copy_from_slice(&1f64.to_le_bytes());
            assert!(check(stage, &input, &out, true, &x, &[]).is_err());
            out[16..24].fill(0);
        }
    }

    #[test]
    fn zero_covariance_imu_and_single_bit_errors() {
        let x = identity();
        let mut out = [0; 7608];
        out[54..390].copy_from_slice(&x);
        let replay = |output: &[u8]| check(11, &[0; 64], output, false, &x, &[0; 7200]);
        replay(&out).unwrap();
        for i in [0, 6, 54, 406, 7605] {
            out[i] ^= 1;
            assert!(replay(&out).is_err());
            out[i] ^= 1;
        }
    }
    #[test]
    fn unit_interval_from_zero_covariance() {
        let x = identity();
        let mut input = [0; 7236];
        input[7220..7228].copy_from_slice(&1f64.to_le_bytes());
        let mut out = [0; 7570];
        out[..8].copy_from_slice(&1f64.to_le_bytes());
        out[8..16].copy_from_slice(&1f64.to_le_bytes());
        out[16..352].copy_from_slice(&x);
        for (start, variance) in [
            (12, 20f64),
            (15, 1000.),
            (18, 500.),
            (24, 0.0001),
            (27, 0.0001),
        ] {
            for i in start..start + 3 {
                let at = 368 + 8 * 31 * i;
                out[at..at + 8].copy_from_slice(&variance.to_le_bytes());
            }
        }
        check(10, &input, &out, true, &x, &[]).unwrap();
        out[368..376].copy_from_slice(&1f64.to_le_bytes());
        assert!(check(10, &input, &out, true, &x, &[]).is_err());
    }
}
