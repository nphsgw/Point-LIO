//! Fixed-extrinsic S7 for the two canonical (identity LiDAR rotation) settings.
//! The caller supplies the iVox transform and ordered k-NN query.
use crate::{ObservationCapacityError, OutputFilter, check_observation_point_count};
use pointlio_math::state::StateOutput;

pub type Point = [f32; 4];
pub type Neighbor = (u32, [f32; 3]);
pub struct Detail {
    pub near: Vec<Neighbor>,
    pub plane: Option<([f32; 4], bool)>,
    pub accepted: bool,
}
pub struct Observation {
    pub details: Vec<Detail>,
    pub world: Vec<Point>,
    pub h: Vec<[f64; 12]>,
    pub z: Vec<f64>,
}

pub fn selected(norm: f64, distance: f32) -> bool {
    norm > 81.0 * f64::from(distance) * f64::from(distance)
}

// Eigen 3x3 times Vector3d uses two packed rows and one scalar tail.
fn product(a: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| {
        let [x, y, z] = std::array::from_fn(|j| a[i][j] * v[j]);
        if i == 2 { x + (y + z) } else { (x + y) + z }
    })
}
pub fn observe(
    x: &StateOutput,
    points: &[Point],
    translation: [f64; 3],
    transform: impl Fn(&StateOutput, Point) -> Point,
    mut query: impl FnMut(Point) -> Vec<Neighbor>,
) -> Result<Observation, ObservationCapacityError> {
    check_observation_point_count(points.len())?;
    let mut obs = Observation {
        details: Vec::new(),
        world: Vec::new(),
        h: Vec::new(),
        z: Vec::new(),
    };
    for &p in points {
        let w = transform(x, p);
        let near = query(w);
        let plane = (near.len() == 5)
            .then(|| crate::plane::fit_plane(&std::array::from_fn(|i| near[i].1), 0.1));
        let accepted = if let Some(([a, b, c, d], true)) = plane {
            let [i, j, k, _] = p.map(f64::from);
            let norm = (i * i + (j * j + k * k)).sqrt();
            selected(norm, (a * w[0] + b * w[1] + c * w[2] + d).abs())
        } else {
            false
        };
        obs.world.push(w);
        obs.details.push(Detail {
            near,
            plane,
            accepted,
        });
    }
    let transpose: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| x.rot[j][i]));
    for ((detail, p), w) in obs.details.iter().zip(points).zip(&obs.world) {
        if !detail.accepted {
            continue;
        }
        let [a, b, c, d] = detail.plane.unwrap().0.map(f64::from);
        let [i, j, k] = std::array::from_fn(|n| f64::from(p[n]) + translation[n]);
        let cross = [[0., -k, j], [k, 0., -i], [-j, i, 0.]];
        let local = transpose.map(|[i, j, k]| (i * a + j * b) + k * c);
        let [rx, ry, rz] = product(cross, local);
        obs.h.push([a, b, c, rx, ry, rz, 0., 0., 0., 0., 0., 0.]);
        obs.z
            .push(-a * f64::from(w[0]) - b * f64::from(w[1]) - c * f64::from(w[2]) - d);
    }
    Ok(obs)
}
impl Observation {
    /// Call once with the same body points and transform as observe.
    pub fn apply(
        &mut self,
        filter: &mut OutputFilter,
        points: &[Point],
        noise: f64,
        transform: impl Fn(&StateOutput, Point) -> Point,
    ) -> u8 {
        assert_eq!(self.world.len(), points.len());
        let branch = crate::update::update_lidar(filter, &self.h, &self.z, noise);
        if branch != 2 {
            for (w, &p) in self.world.iter_mut().zip(points) {
                *w = transform(&filter.x, p);
            }
        }
        branch
    }
}
