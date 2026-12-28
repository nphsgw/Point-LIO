//! Stages S3a (ImuProcess / IMU_init) and S3b (Set_init / init_attitude).
use crate::types::{ImuSample, Mat3, Point5, PreprocessError, Vec3};
use pointlio_math::so3;
use std::array::from_fn;

pub const MAX_INI_COUNT: i32 = 100;

fn identity3() -> Mat3 {
    from_fn(|r| from_fn(|c| if r == c { 1.0 } else { 0.0 }))
}

fn dot3(a: &Vec3, b: &Vec3) -> f64 {
    (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2]
}

fn norm3(v: &Vec3) -> f64 {
    dot3(v, v).sqrt()
}

fn mul_vec3(a: &Mat3, v: &Vec3) -> Vec3 {
    from_fn(|r| {
        let x = a[r][0] * v[0];
        let y = a[r][1] * v[1];
        let z = a[r][2] * v[2];
        if r == 2 { x + (y + z) } else { (x + y) + z }
    })
}

fn cross3(a: &Vec3, b: &Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[derive(Clone, Debug)]
pub struct ImuProcess {
    pub b_first_frame: bool,
    pub imu_need_init: bool,
    pub after_imu_init: bool,
    pub imu_en: bool,
    pub init_iter_num: i32,
    pub mean_acc: Vec3,
    pub mean_gyr: Vec3,
    pub gravity: Vec3,
}

impl Default for ImuProcess {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuProcess {
    pub fn new() -> Self {
        Self {
            b_first_frame: true,
            imu_need_init: true,
            after_imu_init: false,
            imu_en: true,
            init_iter_num: 1,
            mean_acc: [0.0, 0.0, 0.0],
            mean_gyr: [0.0, 0.0, 0.0],
            gravity: [0.0, 0.0, -9.81],
        }
    }

    pub fn reset(&mut self) {
        self.mean_acc = [0.0, 0.0, 0.0];
        self.mean_gyr = [0.0, 0.0, 0.0];
        self.imu_need_init = true;
        self.init_iter_num = 1;
        self.after_imu_init = false;
    }

    pub fn restore_initialization(
        &mut self,
        first: bool,
        iter_num: i32,
        mean_acc: Vec3,
        mean_gyr: Vec3,
    ) {
        self.b_first_frame = first;
        self.init_iter_num = iter_num;
        self.mean_acc = mean_acc;
        self.mean_gyr = mean_gyr;
    }

    fn imu_init(&mut self, imus: &[ImuSample]) {
        if self.b_first_frame {
            self.reset();
            self.init_iter_num = 1;
            self.b_first_frame = false;
            self.mean_acc = imus[0].linear_acceleration;
            self.mean_gyr = imus[0].angular_velocity;
        }
        // BL-013: callers keep accumulated IMUs across init frames.
        for s in imus {
            let n = self.init_iter_num as f64;
            for k in 0..3 {
                self.mean_acc[k] += (s.linear_acceleration[k] - self.mean_acc[k]) / n;
                self.mean_gyr[k] += (s.angular_velocity[k] - self.mean_gyr[k]) / n;
            }
            self.init_iter_num += 1;
        }
    }

    pub fn process(&mut self, imus: &[ImuSample], lidar: &[Point5]) -> Option<Vec<Point5>> {
        if !self.imu_en {
            return Some(lidar.to_vec());
        }
        if imus.is_empty() {
            return None;
        }
        if self.imu_need_init {
            self.imu_init(imus);
            self.imu_need_init = true;
            if self.init_iter_num > MAX_INI_COUNT {
                self.imu_need_init = false;
                return Some(lidar.to_vec());
            }
            return None;
        }
        if !self.after_imu_init {
            self.after_imu_init = true;
        }
        Some(lidar.to_vec())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InitAttitudeOutput {
    pub branch: u8,
    pub rot: Mat3,
    pub acc: Vec3,
}

pub fn set_init(gravity: &Vec3, tmp_gravity: &Vec3) -> (u8, Mat3) {
    let hat_grav: Mat3 = [
        [0.0, gravity[2], -gravity[1]],
        [-gravity[2], 0.0, gravity[0]],
        [gravity[1], -gravity[0], 0.0],
    ];
    let hv = mul_vec3(&hat_grav, tmp_gravity);
    let g_norm = norm3(gravity);
    let t_norm = norm3(tmp_gravity);
    let align_norm = norm3(&hv) / g_norm / t_norm;
    let align_cos = dot3(gravity, tmp_gravity) / g_norm / t_norm;
    if align_norm < 1e-6 {
        if align_cos > 1e-6 {
            (0, identity3())
        } else {
            // BL-009: 180-degree rotation around axis perpendicular to gravity.
            let mut idx = 0usize;
            for k in 1..3 {
                if gravity[k].abs() < gravity[idx].abs() {
                    idx = k;
                }
            }
            let mut unit = [0.0; 3];
            unit[idx] = 1.0;
            let raw_axis = cross3(gravity, &unit);
            let axis_norm = norm3(&raw_axis);
            let axis = raw_axis.map(|x| x / axis_norm);
            let id = identity3();
            let rot = from_fn(|r| from_fn(|c| (2.0 * axis[r]) * axis[c] - id[r][c]));
            (1, rot)
        }
    } else {
        let hv_norm = norm3(&hv);
        let angle = align_cos.acos();
        let align_angle = hv.map(|x| (x / hv_norm) * angle);
        let rot = so3::exp3(align_angle[0], align_angle[1], align_angle[2]);
        (2, rot)
    }
}

pub fn init_attitude(
    mean_acc: &Vec3,
    gravity: &Vec3,
    g_norm: f64,
) -> Result<InitAttitudeOutput, PreprocessError> {
    let mean_acc_norm = norm3(mean_acc);
    // BL-024: reject zero / non-finite mean acceleration norm instead of producing NaN.
    if mean_acc_norm == 0.0 || !mean_acc_norm.is_finite() {
        return Err(PreprocessError::ZeroMeanAcc);
    }
    let tmp_gravity = mean_acc.map(|x| (-x / mean_acc_norm) * g_norm);
    let (branch, rot) = set_init(gravity, &tmp_gravity);
    let acc: Vec3 =
        from_fn(|r| -((rot[0][r] * gravity[0] + rot[1][r] * gravity[1]) + rot[2][r] * gravity[2]));
    Ok(InitAttitudeOutput { branch, rot, acc })
}
