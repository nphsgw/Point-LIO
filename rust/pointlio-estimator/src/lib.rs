//! Estimator (S4i, S5, S6, S4g, S7, initial covariance, process noise, and BL-014/BL-016 buffers)
//! port of the B implementation.
#![deny(unsafe_code)]

pub mod buffers;
pub mod imu;
pub mod linalg;
pub mod predict;

pub use buffers::{
    MAX_OBSERVATION_POINTS, ObservationBuffers, ObservationCapacityError,
    check_observation_point_count,
};
pub use imu::{
    ImuMeasurement, ImuObservation, ImuUpdateParams, ImuUpdateResult, h_model_imu_output,
    update_imu,
};
pub use predict::{
    OutputFilter, ProcessNoiseParams, initial_cov_output, predict_cov_to_imu,
    predict_state_to_group, predict_state_to_imu, process_noise_cov_output, reset_cov_output,
};

pub mod lidar;
pub mod plane;
pub mod update;
