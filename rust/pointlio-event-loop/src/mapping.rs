use crate::trace::Trace;
use pointlio_estimator::OutputFilter;
use pointlio_ivox::{Ivox, IvoxOptions, Point4};
use pointlio_math::state::StateOutput;
use pointlio_preprocess::types::Point5;
use std::io;

use crate::{cov_bytes, state_bytes};
use pointlio_estimator::lidar::{Detail, Point, observe};
use pointlio_ivox::{
    EvictedCell, InitMapAccumulator, KnnResult,
    hash::{hash_map, hash_near, hash_points_pw, xxhash64},
    map_incremental, point_body_to_world,
};

const IDENTITY: [[f64; 3]; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

fn point([x, y, z, intensity]: Point) -> Point4 {
    Point4::new(x, y, z, intensity)
}
fn components(p: Point4) -> Point {
    [p.x, p.y, p.z, p.intensity]
}
fn body_points(points: &[Point5]) -> Vec<u8> {
    points
        .iter()
        .flat_map(|p| [p.x, p.y, p.z, p.intensity, p.curvature])
        .flat_map(f32::to_le_bytes)
        .collect()
}
fn world_points(out: &mut Vec<u8>, points: &[Point4]) {
    out.extend(
        points
            .iter()
            .copied()
            .flat_map(components)
            .flat_map(f32::to_le_bytes),
    );
}
fn map_summary(out: &mut Vec<u8>, evicted: &[EvictedCell], map: &Ivox) {
    out.extend((evicted.len() as u32).to_le_bytes());
    for cell in evicted {
        out.extend(cell.key.into_iter().flat_map(i32::to_le_bytes));
        out.extend(cell.count.to_le_bytes());
    }
    out.extend(hash_map(map).to_le_bytes());
}

fn append_detail(out: &mut Vec<u8>, w: Point, near: &KnnResult, d: &Detail) {
    out.extend(w[..3].iter().flat_map(|x| x.to_le_bytes()));
    out.push(near.pids.len() as u8);
    out.extend(near.pids.iter().flat_map(|x| x.to_le_bytes()));
    out.extend(near.distances.iter().flat_map(|x| x.to_le_bytes()));
    for distance in [near.next.as_ref().map(|n| n.dist), near.outside_min] {
        out.push(distance.is_some() as u8);
        if let Some(value) = distance {
            out.extend(value.to_le_bytes());
        }
    }
    out.push(d.plane.is_some() as u8);
    if let Some((coeff, valid)) = d.plane {
        out.push(valid as u8);
        out.extend(coeff.into_iter().flat_map(f32::to_le_bytes));
        let [a, b, c, d] = coeff;
        let residual = |x: f32, y: f32, z: f32| (a * x + b * y + c * z + d).abs();
        let max = near
            .points
            .iter()
            .map(|p| residual(p.x, p.y, p.z))
            .fold(0., f32::max);
        out.extend(max.to_le_bytes());
        if valid {
            out.extend(residual(w[0], w[1], w[2]).to_le_bytes());
        }
    }
    out.push(d.accepted as u8);
}

pub struct Mapping {
    map: Ivox,
    initial: InitMapAccumulator,
    translation: [f64; 3],
    filter_size: f64,
    world: Vec<Point4>,
    neighbors: Vec<Vec<Point4>>,
    pids: Vec<Vec<u32>>,
    seq: u32,
    counts: [u32; 5],
}
impl Mapping {
    pub fn new(avia: bool) -> Self {
        Self {
            map: Ivox::new(IvoxOptions {
                resolution: 2.,
                ..Default::default()
            }),
            initial: InitMapAccumulator::new(),
            translation: if avia {
                [0.04165, 0.02326, -0.0284]
            } else {
                [0.; 3]
            },
            filter_size: if avia { 0.4 } else { 0.5 },
            world: vec![],
            neighbors: vec![],
            pids: vec![],
            seq: 0,
            counts: [0; 5],
        }
    }
    pub fn init(
        &mut self,
        f: &OutputFilter,
        raw: &[Point5],
        frame: u32,
        tr: &mut Trace,
    ) -> io::Result<bool> {
        let mut input = vec![];
        if tr.full() {
            input = state_bytes(&f.x);
            input.extend((raw.len() as u32).to_le_bytes());
            input.extend(body_points(raw));
            input.extend((self.initial.accumulated_len() as u32).to_le_bytes());
        }
        tr.record(7, 1, frame, u32::MAX, &input)?;
        let points: Vec<_> = raw
            .iter()
            .map(|p| Point4::new(p.x, p.y, p.z, p.intensity))
            .collect();
        let result = self
            .initial
            .init_map_frame(
                &mut self.map,
                10,
                &f.x.rot,
                &f.x.pos,
                &IDENTITY,
                &self.translation,
                &points,
            )
            .map_err(|e| tr.pid_error(e))?;
        let mut out = vec![];
        if tr.full() {
            world_points(&mut out, &result.world_points);
            out.push(result.created as u8);
            if result.created {
                out.extend(result.first_pid.to_le_bytes());
                out.extend(result.inserted.to_le_bytes());
                map_summary(&mut out, &result.evicted, &self.map);
            }
        }
        tr.record(7, 2, frame, u32::MAX, &out)?;
        Ok(result.created)
    }

    pub fn world(&self) -> &[Point4] {
        &self.world
    }

    pub fn insert(&mut self, frame: u32, tr: &mut Trace) -> io::Result<()> {
        let called = self.world.len() > 4;
        let mut input = vec![called as u8];
        if tr.full() && called {
            input.extend((self.world.len() as u32).to_le_bytes());
            input.extend(hash_points_pw(&self.world).to_le_bytes());
            input.extend(hash_near(&self.pids).to_le_bytes());
        }
        tr.record(15, 1, frame, u32::MAX, &input)?;
        if !called {
            return Ok(());
        }
        let result = map_incremental(
            &mut self.map,
            self.filter_size,
            &self.world,
            &self.neighbors,
        )
        .map_err(|e| tr.pid_error(e))?;
        let mut out = vec![];
        if tr.full() {
            out.extend((result.inserted.len() as u32).to_le_bytes());
            out.extend(result.inserted.into_iter().flat_map(u32::to_le_bytes));
            out.extend(result.first_pid.to_le_bytes());
            map_summary(&mut out, &result.evicted, &self.map);
        }
        tr.record(15, 2, frame, u32::MAX, &out)
    }
    // The S7 inlet depends on the outcome of this update (trace-format §6).
    pub fn group(
        &mut self,
        f: &mut OutputFilter,
        body: &[Point5],
        frame: u32,
        k: u32,
        last: bool,
        tr: &mut Trace,
    ) -> io::Result<()> {
        let first = k == 0;
        if first {
            self.world.clear();
            self.neighbors.clear();
            self.pids.clear();
        }
        let start = self.world.len();
        pointlio_estimator::check_observation_point_count(start + body.len())
            .map_err(io::Error::other)?;
        let seq = self.seq;
        self.seq = seq
            .checked_add(1)
            .ok_or_else(|| io::Error::other("S7 counter exhausted"))?;
        let t = self.translation;
        let transform = |x: &StateOutput, p: Point| {
            components(point_body_to_world(
                &x.rot,
                &x.pos,
                &IDENTITY,
                &t,
                &point(p),
            ))
        };
        let points: Vec<_> = body.iter().map(|p| [p.x, p.y, p.z, p.intensity]).collect();
        let mut queries = Vec::with_capacity(body.len());
        let mut obs = observe(&f.x, &points, t, transform, |w| {
            let result = self.map.get_closest_point(point(w), 5, 5.);
            let near = result
                .pids
                .iter()
                .zip(&result.points)
                .map(|(&id, p)| (id, [p.x, p.y, p.z]))
                .collect();
            queries.push(result);
            near
        })
        .map_err(io::Error::other)?;
        let mut input = vec![];
        let mut out = vec![];
        let mut selected = false;
        if tr.full() {
            let cat = match obs.z.len() {
                0 => obs
                    .details
                    .iter()
                    .map(|d| match d.plane {
                        None => 2,
                        Some((_, false)) => 3,
                        Some((_, true)) => 4,
                    })
                    .max()
                    .unwrap_or(2),
                1..30 => 0,
                _ => 1,
            };
            selected =
                tr.dense() || first || last || seq.is_multiple_of(64) || self.counts[cat] < 100;
            self.counts[cat] += 1;
            let cov = cov_bytes(&f.p);
            input.extend(seq.to_le_bytes());
            input.extend(xxhash64(&state_bytes(&f.x)).to_le_bytes());
            input.extend(xxhash64(&cov).to_le_bytes());
            input.push(selected as u8);
            if selected {
                input.extend(cov);
            }
            input.extend((start as i32 - 1).to_le_bytes());
            input.extend(k.to_le_bytes());
            input.extend((body.len() as u32).to_le_bytes());
            input.extend(xxhash64(&body_points(body)).to_le_bytes());
            input.push(first as u8);
            if first {
                input.extend(hash_map(&self.map).to_le_bytes());
            }
        }
        tr.record(13, 1, frame, k, &input)?;
        let predicted = tr.full().then(|| obs.world.clone());
        let branch = obs.apply(f, &points, 0.01, transform);
        self.world.extend(obs.world.iter().copied().map(point));
        if let Some(predicted) = predicted {
            out.extend([selected as u8, (branch != 2) as u8, branch]);
            out.extend((obs.z.len() as u32).to_le_bytes());
            for ((w, q), d) in predicted.into_iter().zip(&queries).zip(&obs.details) {
                append_detail(&mut out, w, q, d);
            }
            world_points(&mut out, &self.world[start..]);
            let state = state_bytes(&f.x);
            let cov = cov_bytes(&f.p);
            out.extend(&state);
            out.extend(xxhash64(&state).to_le_bytes());
            out.extend(xxhash64(&cov).to_le_bytes());
            crate::flags(f, &mut out);
            if selected {
                out.extend(cov);
                out.extend((obs.z.len() as u32).to_le_bytes());
                out.extend(obs.z.into_iter().flat_map(f64::to_le_bytes));
                out.extend((obs.h.len() as u32).to_le_bytes());
                out.extend(obs.h.into_iter().flatten().flat_map(f64::to_le_bytes));
            }
        } else if tr.enabled() {
            crate::flags(f, &mut out);
        }
        for q in queries {
            self.neighbors.push(q.points);
            if tr.full() {
                self.pids.push(q.pids);
            }
        }
        tr.record(13, 2, frame, k, &out)
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    fn setup() -> (OutputFilter, Trace, Point5) {
        let identity = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let filter = OutputFilter::new(StateOutput {
            rot: identity,
            offset_r_l_i: identity,
            pos: [0.; 3],
            offset_t_l_i: [0.; 3],
            vel: [0.; 3],
            omg: [0.; 3],
            acc: [0.; 3],
            gravity: [0.; 3],
            bg: [0.; 3],
            ba: [0.; 3],
        });
        let trace = Trace::new(std::path::Path::new("/tmp"), "off", &[], false).unwrap();
        let p = Point5 {
            x: 0.,
            y: 0.,
            z: 0.,
            intensity: 9.,
            curvature: 0.,
        };
        (filter, trace, p)
    }

    #[test]
    fn init_accumulates_raw_points_until_ten() {
        let (f, mut tr, p) = setup();
        let mut m = Mapping::new(true);
        assert!(!m.init(&f, &[p; 9], 0, &mut tr).unwrap());
        assert_eq!(m.map.num_points(), 0);
        assert!(m.init(&f, &[p], 1, &mut tr).unwrap());
        assert_eq!(m.map.num_points(), 10);
    }

    #[test]
    fn off_skips_group_scans() {
        let (mut f, mut tr, p) = setup();
        let mut m = Mapping::new(true);
        crate::SCANS.set(0);
        m.group(&mut f, &[p], 0, 0, false, &mut tr).unwrap();
        assert_eq!(crate::SCANS.get(), 0);
    }

    #[test]
    fn invalid_observation_keeps_predicted_world_and_frame_order() {
        let (mut f, mut tr, p) = setup();
        let mut m = Mapping::new(true);
        m.group(&mut f, &[p], 0, 0, false, &mut tr).unwrap();
        f.x.pos[0] = 1.;
        m.group(&mut f, &[p], 0, 1, true, &mut tr).unwrap();
        assert_eq!(
            m.world(),
            &[
                Point4::new(0.04165, 0.02326, -0.0284, 9.),
                Point4::new(1.04165, 0.02326, -0.0284, 9.)
            ]
        );
    }

    #[test]
    fn incremental_insertion_uses_only_current_frame_above_four_points() {
        let (mut f, mut tr, p) = setup();
        let mut m = Mapping::new(false);
        m.group(&mut f, &[p; 4], 0, 0, true, &mut tr).unwrap();
        m.insert(0, &mut tr).unwrap();
        assert_eq!(m.map.num_points(), 0);
        m.group(&mut f, &[p; 5], 1, 0, true, &mut tr).unwrap();
        m.insert(1, &mut tr).unwrap();
        assert_eq!(m.map.num_points(), 5);
    }
}
