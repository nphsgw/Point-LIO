//! Rigid body-to-world point transformation matching Eigen 3.3.7 V0 evaluation order.
//! `pointlio-math::linalg::mul_vec3` is `pub(crate)`, so it is re-implemented here to avoid
//! changing `rust/pointlio-math/`.

use crate::types::{Mat3, Point4, Vec3};

#[inline]
fn mul_vec3(a: &Mat3, v: &Vec3) -> Vec3 {
    [
        (a[0][0] * v[0] + a[0][1] * v[1]) + a[0][2] * v[2],
        (a[1][0] * v[0] + a[1][1] * v[1]) + a[1][2] * v[2],
        a[2][0] * v[0] + (a[2][1] * v[1] + a[2][2] * v[2]),
    ]
}

/// Transform a LiDAR-body point to world frame (`extrinsic_est_en = false`, `use_imu_as_input = false`).
pub fn point_body_to_world(
    rot: &Mat3,
    pos: &Vec3,
    lidar_r: &Mat3,
    lidar_t: &Vec3,
    pi: &Point4,
) -> Point4 {
    let p_body = [pi.x as f64, pi.y as f64, pi.z as f64];
    let r_p = mul_vec3(lidar_r, &p_body);
    let p_imu = [
        r_p[0] + lidar_t[0],
        r_p[1] + lidar_t[1],
        r_p[2] + lidar_t[2],
    ];
    let w_rot = mul_vec3(rot, &p_imu);
    Point4 {
        x: (w_rot[0] + pos[0]) as f32,
        y: (w_rot[1] + pos[1]) as f32,
        z: (w_rot[2] + pos[2]) as f32,
        intensity: pi.intensity,
    }
}
