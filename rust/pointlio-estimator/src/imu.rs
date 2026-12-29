//! S6 IMU observation model and iterated update (maximum_iter = 1).
//! Matches B's `h_model_IMU_output` (`src/Estimator.cpp:364-410`) and
//! `esekf::update_iterated_dyn_share_IMU` (`include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp:251-294`).

use crate::linalg::{self, Mat6, Mat6x30, Mat30x6, Vec6};
use pointlio_math::{
    linalg::{Mat30, Vec3},
    state::StateOutput,
};

/// Configuration parameters for S6 IMU observation and update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuUpdateParams {
    pub g_m_s2: f64,
    pub acc_norm: f64,
    pub satu_gyro: f64,
    pub satu_acc: f64,
    pub imu_meas_omg_cov: f64,
    pub imu_meas_acc_cov: f64,
    pub check_satu: bool,
}

impl ImuUpdateParams {
    /// Canonical parameters for `avia-quick-shack` (`acc_norm: 1.0`, `satu_acc: 3.0`).
    pub const CANONICAL_AVIA: Self = Self {
        g_m_s2: 9.81,
        acc_norm: 1.0,
        satu_gyro: 35.0,
        satu_acc: 3.0,
        imu_meas_omg_cov: 0.1,
        imu_meas_acc_cov: 0.1,
        check_satu: true,
    };

    /// Canonical parameters for `ouster-nc-quad-easy` (`acc_norm: 9.81`, `satu_acc: 30.0`).
    pub const CANONICAL_OUSTER: Self = Self {
        g_m_s2: 9.81,
        acc_norm: 9.81,
        satu_gyro: 35.0,
        satu_acc: 30.0,
        imu_meas_omg_cov: 0.1,
        imu_meas_acc_cov: 0.1,
        check_satu: true,
    };
}

/// Raw IMU measurement (`angvel_avr` in rad/s, `acc_avr` in raw sensor units).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuMeasurement {
    pub angvel_avr: Vec3,
    pub acc_avr: Vec3,
}

/// Output of `h_model_IMU_output`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuObservation {
    pub satu_check: [bool; 6],
    pub z_imu: Vec6,
    pub r_imu: Vec6,
}

/// Discrete and residual outputs recorded by S6 OUT.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuUpdateResult {
    pub satu_check: [bool; 6],
    pub z_imu: Vec6,
}

/// Compute IMU residuals, noise diagonal, and saturation flags (`src/Estimator.cpp:364-410`).
pub fn h_model_imu_output(
    s: &StateOutput,
    meas: &ImuMeasurement,
    params: &ImuUpdateParams,
) -> ImuObservation {
    let mut satu_check = [false; 6];
    let mut z_imu = [0.0; 6];
    for i in 0..3 {
        z_imu[i] = (meas.angvel_avr[i] - s.omg[i]) - s.bg[i];
        z_imu[3 + i] = ((meas.acc_avr[i] * params.g_m_s2) / params.acc_norm - s.acc[i]) - s.ba[i];
    }
    let r_imu = [
        params.imu_meas_omg_cov,
        params.imu_meas_omg_cov,
        params.imu_meas_omg_cov,
        params.imu_meas_acc_cov,
        params.imu_meas_acc_cov,
        params.imu_meas_acc_cov,
    ];
    if params.check_satu {
        let gyro_thr = 0.99 * params.satu_gyro;
        for i in 0..3 {
            if meas.angvel_avr[i].abs() >= gyro_thr {
                satu_check[i] = true;
                z_imu[i] = 0.0;
            }
        }
        let acc_thr = 0.99 * params.satu_acc;
        for i in 0..3 {
            if meas.acc_avr[i].abs() >= acc_thr {
                satu_check[3 + i] = true;
                z_imu[3 + i] = 0.0;
            }
        }
    }
    ImuObservation {
        satu_check,
        z_imu,
        r_imu,
    }
}

/// Execute S6 IMU update (`esekf::update_iterated_dyn_share_IMU`, `maximum_iter = 1`).
/// Saturated axes keep zero columns in `PHT` and zero rows in `HP`, while `R_IMU` is added
/// to the diagonal of `HPHT` for all 6 axes. Updates `P -= K * HP`, then `x.boxplus(dx, 1.0)`.
pub fn update_imu(
    x: &mut StateOutput,
    p: &mut Mat30,
    meas: &ImuMeasurement,
    params: &ImuUpdateParams,
) -> ImuUpdateResult {
    let obs = h_model_imu_output(x, meas, params);

    let mut pht: Mat30x6 = [[0.0; 6]; 30];
    let mut hp: Mat6x30 = [[0.0; 30]; 6];
    let mut hpht: Mat6 = [[0.0; 6]; 6];

    for l in 0..6 {
        if !obs.satu_check[l] {
            for r in 0..30 {
                pht[r][l] = p[r][15 + l] + p[r][24 + l];
            }
            for c in 0..30 {
                hp[l][c] = p[15 + l][c] + p[24 + l][c];
            }
        }
    }
    for l in 0..6 {
        if !obs.satu_check[l] {
            for r in 0..6 {
                hpht[r][l] = hp[r][15 + l] + hp[r][24 + l];
            }
        }
        hpht[l][l] += obs.r_imu[l];
    }

    let hpht_inv = linalg::inverse6(&hpht);
    let k = linalg::mul_30x6_6x6(&pht, &hpht_inv);
    let dx = linalg::mul_30x6_vec6(&k, &obs.z_imu);
    let k_hp = linalg::mul_30x6_6x30(&k, &hp);

    for r in 0..30 {
        for c in 0..30 {
            p[r][c] -= k_hp[r][c];
        }
    }
    x.boxplus(&dx, 1.0);

    ImuUpdateResult {
        satu_check: obs.satu_check,
        z_imu: obs.z_imu,
    }
}
