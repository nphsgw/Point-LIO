//! Inputs from tests/trace/s7_model_cases.inc. No golden bytes are read here.
use super::prediction::state_bytes;
use pointlio_estimator::{
    ImuMeasurement, ImuUpdateParams, OutputFilter, update::update_lidar, update_imu,
};
use pointlio_math::{
    linalg::{Mat3, Mat30},
    state::StateOutput,
};
use std::{array::from_fn, fs};
pub fn doubles(v: impl Iterator<Item = f64>) -> Vec<u8> {
    v.flat_map(|x| {
        assert!(x.is_finite());
        x.to_le_bytes()
    })
    .collect()
}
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
pub fn write() {
    let boundary: f64 = 0.99 * 30.0;
    let cases: [(f64, f64, [f64; 3], bool); 5] = [
        (1.0, 3.0, [0.5, 0.0, 1.0], false),
        (9.81, 30.0, [0.0, 0.0, boundary.next_down()], false),
        (9.81, 30.0, [0.0, 0.0, -boundary], true),
        (9.81, 30.0, [0.0, 0.0, boundary.next_up()], true),
        (9.81, 30.0, [boundary, boundary, boundary], true),
    ];
    for (i, &(acc_norm, satu_acc, acc_avr, _)) in cases.iter().enumerate() {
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
        let mut bytes = Vec::new();
        for j in 0..6 {
            bytes.push(result.satu_check[j] as u8);
            bytes.extend(result.z_imu[j].to_le_bytes());
        }
        bytes.extend(state_bytes(&x));
        bytes.extend(doubles(p.into_iter().flatten()));
        fs::write(format!("/out/imu-{i}.bin"), bytes).unwrap();
    }
    for m in [0usize, 29, 30] {
        let mut f = OutputFilter {
            x: default_state(),
            p: identity30(),
        };
        let mut row = [0.; 12];
        row[0] = 1.;
        let h = vec![row; m];
        let z = vec![2.; m];
        let branch = update_lidar(&mut f, &h, &z, 0.25);
        let mut bytes = vec![(branch != 2) as u8, branch];
        bytes.extend(state_bytes(&f.x));
        bytes.extend(doubles(f.p.into_iter().flatten()));
        bytes.extend((m as u32).to_le_bytes());
        bytes.extend(doubles(z.into_iter()));
        bytes.extend((m as u32).to_le_bytes());
        bytes.extend(doubles(h.into_iter().flatten()));
        fs::write(format!("/out/lidar-{m}.bin"), bytes).unwrap();
    }
}
