//! Initial covariance, process noise `Q_output`, and S4i/S4g/S5 prediction wrappers.
//! Matches B's `reset_cov_output` (`src/parameters.cpp:233`),
//! `process_noise_cov_output` (`src/Estimator.cpp:46`), and
//! `predict_state_to_imu` / `predict_cov_to_imu` / `predict_state_to_group`
//! (`src/laserMapping.cpp:618-678`).
use crate::imu::{ImuMeasurement, ImuUpdateParams, ImuUpdateResult, update_imu};
use pointlio_math::{esekf, linalg::Mat30, state::StateOutput};

/// Diagonal 3x3 block variances for the 30-DOF output-state process noise `Q_output`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProcessNoiseParams {
    pub vel_cov: f64,
    pub gyr_cov_output: f64,
    pub acc_cov_output: f64,
    pub b_gyr_cov: f64,
    pub b_acc_cov: f64,
}

impl ProcessNoiseParams {
    /// Canonical development values (`avia-quick-shack` and `ouster-nc-quad-easy`).
    /// `vel_cov` has no YAML key in canonical configs and uses B's default `20.0`.
    pub const CANONICAL: Self = Self {
        vel_cov: 20.0,
        gyr_cov_output: 1000.0,
        acc_cov_output: 500.0,
        b_gyr_cov: 0.0001,
        b_acc_cov: 0.0001,
    };
}

/// Build the 30x30 process noise covariance `Q_output` (`src/Estimator.cpp:46`).
/// Non-zero diagonal 3x3 blocks sit at indices 12 (`vel`), 15 (`omg`), 18 (`acc`),
/// 24 (`bg`), and 27 (`ba`); indices 0..12, 21..24 (`gravity`), and all off-diagonals are 0.
pub fn process_noise_cov_output(params: &ProcessNoiseParams) -> Mat30 {
    let mut cov = [[0.0; 30]; 30];
    for i in 0..3 {
        cov[12 + i][12 + i] = params.vel_cov;
        cov[15 + i][15 + i] = params.gyr_cov_output;
        cov[18 + i][18 + i] = params.acc_cov_output;
        cov[24 + i][24 + i] = params.b_gyr_cov;
        cov[27 + i][27 + i] = params.b_acc_cov;
    }
    cov
}

/// Build the 30x30 initial covariance matching `reset_cov_output` (`src/parameters.cpp:233`).
/// Diagonal entries: 0..21 = `0.01`, 21..24 (`gravity`) = `0.0001`, 24..30 (`bg`, `ba`) = `0.001`.
pub fn initial_cov_output() -> Mat30 {
    let mut cov = [[0.0; 30]; 30];
    for (idx, row) in cov.iter_mut().enumerate() {
        row[idx] = if idx < 21 {
            0.01
        } else if idx < 24 {
            0.0001
        } else {
            0.001
        };
    }
    cov
}

/// Overwrite `p` with the B initial output covariance (`src/parameters.cpp:233`).
pub fn reset_cov_output(p: &mut Mat30) {
    *p = initial_cov_output();
}

/// S4i: propagate state only to an IMU timestamp (`predict(dt, Q_output, ..., true, false)`).
/// Retains `pointlio_math::esekf::predict`'s argument tuple so callers and tests can directly
/// verify that `p` is untouched; `p` and `q` are never modified or read on this path.
pub fn predict_state_to_imu(x: &mut StateOutput, p: &mut Mat30, q: &Mat30, dt: f64) {
    esekf::predict(x, p, q, dt, true, false);
}

/// S4g: propagate state only to a LiDAR group timestamp (`predict(dt, Q_output, ..., true, false)`).
/// Retains `pointlio_math::esekf::predict`'s argument tuple so callers and tests can directly
/// verify that `p` is untouched; `p` and `q` are never modified or read on this path.
pub fn predict_state_to_group(x: &mut StateOutput, p: &mut Mat30, q: &Mat30, dt: f64) {
    esekf::predict(x, p, q, dt, true, false);
}

/// S5: propagate covariance only when `dt_cov > 0.0` (`predict(dt_cov, Q_output, ..., false, true)`).
/// Retains `pointlio_math::esekf::predict`'s `&mut StateOutput` parameter so callers and tests can
/// directly verify that `x` is untouched.
/// Returns `true` if covariance was propagated, `false` if skipped (`dt_cov <= 0.0` or `NaN`).
pub fn predict_cov_to_imu(x: &mut StateOutput, p: &mut Mat30, q: &Mat30, dt_cov: f64) -> bool {
    if dt_cov > 0.0 {
        esekf::predict(x, p, q, dt_cov, false, true);
        true
    } else {
        false
    }
}

/// 30-DOF output-state filter pair (`state_output` and 30x30 covariance `P`).
/// Owns no frame-control or IMU-queue state.
#[derive(Clone, Debug, PartialEq)]
pub struct OutputFilter {
    pub x: StateOutput,
    pub p: Mat30,
}

impl OutputFilter {
    pub fn new(x: StateOutput) -> Self {
        Self {
            x,
            p: initial_cov_output(),
        }
    }

    pub fn from_state_and_cov(x: StateOutput, p: Mat30) -> Self {
        Self { x, p }
    }

    pub fn reset_cov(&mut self) {
        reset_cov_output(&mut self.p);
    }

    pub fn predict_state_to_imu(&mut self, q: &Mat30, dt: f64) {
        predict_state_to_imu(&mut self.x, &mut self.p, q, dt);
    }

    pub fn predict_state_to_group(&mut self, q: &Mat30, dt: f64) {
        predict_state_to_group(&mut self.x, &mut self.p, q, dt);
    }

    pub fn predict_cov_to_imu(&mut self, q: &Mat30, dt_cov: f64) -> bool {
        predict_cov_to_imu(&mut self.x, &mut self.p, q, dt_cov)
    }

    pub fn update_imu(
        &mut self,
        meas: &ImuMeasurement,
        params: &ImuUpdateParams,
    ) -> ImuUpdateResult {
        update_imu(&mut self.x, &mut self.p, meas, params)
    }
}
