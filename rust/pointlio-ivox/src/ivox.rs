//! Sparse voxel map `Ivox` with index-based O(1) LRU cache (zero `unsafe`)
//! and deterministic `(dist, pid)` KNN matching `include/ivox/ivox3d{,_node.hpp}`.

use crate::types::{EvictedCell, IvoxOptions, KnnNext, KnnResult, NearbyType, Point4};
use std::cmp::Ordering;
use std::collections::HashMap;

/// Error returned when inserting `count` points would reach or exceed `u32::MAX` (`trace::NONE`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PidRangeError {
    pub next_pid: u32,
    pub count: u64,
}

/// Check `count <= u32::MAX - next_pid` before calling [`Ivox::add_points`] (`src/trace.cpp`).
pub fn check_pid_insertion(next_pid: u32, count: u64) -> Result<(), PidRangeError> {
    if count > (u32::MAX as u64) - (next_pid as u64) {
        Err(PidRangeError { next_pid, count })
    } else {
        Ok(())
    }
}

#[derive(Clone, Debug)]
struct CellNode {
    key: [i32; 3],
    prev: Option<usize>,
    next: Option<usize>,
    points: Vec<Point4>,
    pids: Vec<u32>,
}

#[derive(Clone, Copy)]
struct Cand {
    dist: f64,
    pid: u32,
    pt: Point4,
}

#[inline]
fn cmp_cand(a: &Cand, b: &Cand) -> Ordering {
    if a.dist < b.dist {
        Ordering::Less
    } else if a.dist > b.dist {
        Ordering::Greater
    } else {
        a.pid.cmp(&b.pid)
    }
}

// The five neighbors and the trace's next point can only come from
// the first six (distance, PID) pairs in each cell.
#[inline]
fn keep_six(candidates: &mut Vec<Cand>, start: usize, candidate: Cand) {
    let mut i = candidates.len();
    if i - start == 6 {
        i -= 1;
        if cmp_cand(&candidate, &candidates[i]) != Ordering::Less {
            return;
        }
    } else {
        candidates.push(candidate);
    }
    while i > start && cmp_cand(&candidate, &candidates[i - 1]) == Ordering::Less {
        candidates[i] = candidates[i - 1];
        i -= 1;
    }
    candidates[i] = candidate;
}

#[inline]
fn distance2(a: Point4, b: Point4) -> f64 {
    // Eigen 3.3.7 V0 Vector3f::squaredNorm() is right-associative: dx^2 + (dy^2 + dz^2).
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    let dz = a.z - b.z;
    (dx * dx + (dy * dy + dz * dz)) as f64
}

fn generate_nearby_grids(nearby_type: NearbyType) -> Vec<[i32; 3]> {
    let mut out = vec![[0, 0, 0]];
    if nearby_type == NearbyType::Center {
        return out;
    }
    out.extend_from_slice(&[
        [-1, 0, 0],
        [1, 0, 0],
        [0, 1, 0],
        [0, -1, 0],
        [0, 0, -1],
        [0, 0, 1],
    ]);
    if nearby_type == NearbyType::Nearby6 {
        return out;
    }
    out.extend_from_slice(&[
        [1, 1, 0],
        [-1, 1, 0],
        [1, -1, 0],
        [-1, -1, 0],
        [1, 0, 1],
        [-1, 0, 1],
        [1, 0, -1],
        [-1, 0, -1],
        [0, 1, 1],
        [0, -1, 1],
        [0, 1, -1],
        [0, -1, -1],
    ]);
    if nearby_type == NearbyType::Nearby18 {
        return out;
    }
    out.extend_from_slice(&[
        [1, 1, 1],
        [-1, 1, 1],
        [1, -1, 1],
        [1, 1, -1],
        [-1, -1, 1],
        [-1, 1, -1],
        [1, -1, -1],
        [-1, -1, -1],
    ]);
    out
}

/// Sparse voxel map with LRU eviction (`len >= capacity`) and deterministic KNN.
#[derive(Clone, Debug)]
pub struct Ivox {
    inv_resolution: f32,
    capacity: usize,
    nearby_grids: Vec<[i32; 3]>,
    map: HashMap<[i32; 3], usize>,
    nodes: Vec<CellNode>,
    free_list: Vec<usize>,
    head: Option<usize>,
    tail: Option<usize>,
    next_pid: u32,
    num_points: usize,
}

impl Ivox {
    pub fn new(options: IvoxOptions) -> Self {
        let inv_resolution = (1.0_f64 / (options.resolution as f64)) as f32;
        Self {
            inv_resolution,
            capacity: options.capacity,
            nearby_grids: generate_nearby_grids(options.nearby_type),
            map: HashMap::new(),
            nodes: Vec::new(),
            free_list: Vec::new(),
            head: None,
            tail: None,
            next_pid: 0,
            num_points: 0,
        }
    }

    pub fn next_pid(&self) -> u32 {
        self.next_pid
    }

    pub fn num_valid_grids(&self) -> usize {
        self.map.len()
    }

    pub fn num_points(&self) -> usize {
        self.num_points
    }

    #[inline]
    pub fn pos2grid(&self, pt: [f32; 3]) -> [i32; 3] {
        [
            (pt[0] * self.inv_resolution).floor() as i32,
            (pt[1] * self.inv_resolution).floor() as i32,
            (pt[2] * self.inv_resolution).floor() as i32,
        ]
    }

    fn push_front(&mut self, idx: usize) {
        let old_head = self.head;
        self.nodes[idx].prev = None;
        self.nodes[idx].next = old_head;
        match old_head {
            Some(h) => self.nodes[h].prev = Some(idx),
            None => self.tail = Some(idx),
        }
        self.head = Some(idx);
    }

    fn move_to_front(&mut self, idx: usize) {
        if self.head == Some(idx) {
            return;
        }
        let prev = self.nodes[idx].prev;
        let next = self.nodes[idx].next;
        if let Some(p) = prev {
            self.nodes[p].next = next;
        }
        match next {
            Some(n) => self.nodes[n].prev = prev,
            None => self.tail = prev,
        }
        self.push_front(idx);
    }

    fn pop_back(&mut self) -> Option<usize> {
        let idx = self.tail?;
        let prev = self.nodes[idx].prev;
        match prev {
            Some(p) => self.nodes[p].next = None,
            None => self.head = None,
        }
        self.tail = prev;
        self.nodes[idx].prev = None;
        self.nodes[idx].next = None;
        Some(idx)
    }

    pub fn add_points(&mut self, points: &[Point4], mut evicted: Option<&mut Vec<EvictedCell>>) {
        for &pt in points {
            let key = self.pos2grid([pt.x, pt.y, pt.z]);
            let pid = self.next_pid;
            self.next_pid = self.next_pid.wrapping_add(1);
            if let Some(&idx) = self.map.get(&key) {
                self.nodes[idx].points.push(pt);
                self.nodes[idx].pids.push(pid);
                self.num_points += 1;
                self.move_to_front(idx);
            } else {
                let idx = if let Some(reused) = self.free_list.pop() {
                    let node = &mut self.nodes[reused];
                    node.key = key;
                    node.prev = None;
                    node.next = None;
                    node.points.push(pt);
                    node.pids.push(pid);
                    reused
                } else {
                    let new_idx = self.nodes.len();
                    self.nodes.push(CellNode {
                        key,
                        prev: None,
                        next: None,
                        points: vec![pt],
                        pids: vec![pid],
                    });
                    new_idx
                };
                self.num_points += 1;
                self.push_front(idx);
                self.map.insert(key, idx);

                if self.map.len() >= self.capacity
                    && let Some(tail_idx) = self.pop_back()
                {
                    let tail_key = self.nodes[tail_idx].key;
                    let removed_len = self.nodes[tail_idx].pids.len();
                    if let Some(ev) = evicted.as_deref_mut() {
                        let count = u32::try_from(removed_len).expect("cell size fits in u32");
                        ev.push(EvictedCell {
                            key: tail_key,
                            count,
                        });
                    }
                    self.map.remove(&tail_key);
                    self.nodes[tail_idx].points.clear();
                    self.nodes[tail_idx].pids.clear();
                    self.num_points -= removed_len;
                    self.free_list.push(tail_idx);
                }
            }
        }
    }

    pub fn visit_cells_lru<F: FnMut([i32; 3], &[u32])>(&self, mut f: F) {
        let mut cur = self.head;
        while let Some(idx) = cur {
            let node = &self.nodes[idx];
            f(node.key, &node.pids);
            cur = node.next;
        }
    }

    pub fn get_closest_point(&self, pt: Point4, max_num: i32, max_range: f64) -> KnnResult {
        if max_num <= 0 {
            return KnnResult {
                found: false,
                points: Vec::new(),
                pids: Vec::new(),
                distances: Vec::new(),
                next: None,
                outside_min: None,
            };
        }
        let k = max_num as usize;
        let max_range2 = max_range * max_range;
        let mut outside_min = f64::INFINITY;
        let mut candidates = Vec::with_capacity((k + 1) * self.nearby_grids.len());
        let key = self.pos2grid([pt.x, pt.y, pt.z]);

        for &delta in &self.nearby_grids {
            let (Some(kx), Some(ky), Some(kz)) = (
                key[0].checked_add(delta[0]),
                key[1].checked_add(delta[1]),
                key[2].checked_add(delta[2]),
            ) else {
                continue;
            };
            if let Some(&idx) = self.map.get(&[kx, ky, kz]) {
                let node = &self.nodes[idx];
                let old_size = candidates.len();
                // Small cells are cheaper to partition once than to keep sorted.
                let incremental = k == 5 && node.points.len() > 16;
                for (&cell_pt, &pid) in node.points.iter().zip(node.pids.iter()) {
                    let d = distance2(cell_pt, pt);
                    if d < max_range2 {
                        let candidate = Cand {
                            dist: d,
                            pid,
                            pt: cell_pt,
                        };
                        if incremental {
                            keep_six(&mut candidates, old_size, candidate);
                        } else {
                            candidates.push(candidate);
                        }
                    } else if d >= max_range2 && d < outside_min {
                        outside_min = d;
                    }
                }
                #[cfg(test)]
                if k == 5 && node.points.len() <= 16 {
                    let count = node
                        .points
                        .iter()
                        .filter(|&&p| distance2(p, pt) < max_range2)
                        .count();
                    assert_eq!(candidates.len() - old_size, count);
                } else if k == 5 {
                    assert!(
                        candidates.len() - old_size <= 6,
                        "cell exceeded six candidates"
                    );
                }
                if candidates.len() > old_size + k + 1 {
                    candidates[old_size..].select_nth_unstable_by(k, cmp_cand);
                    candidates.truncate(old_size + k + 1);
                }
            }
        }

        let outside_opt = if outside_min != f64::INFINITY {
            Some(outside_min)
        } else {
            None
        };

        if candidates.is_empty() {
            return KnnResult {
                found: false,
                points: Vec::new(),
                pids: Vec::new(),
                distances: Vec::new(),
                next: None,
                outside_min: outside_opt,
            };
        }

        if candidates.len() > k + 1 {
            candidates.select_nth_unstable_by(k, cmp_cand);
            candidates.truncate(k + 1);
        }
        candidates.sort_unstable_by(cmp_cand);

        let next = if candidates.len() > k {
            let n = candidates[k];
            candidates.truncate(k);
            Some(KnnNext {
                pid: n.pid,
                dist: n.dist,
            })
        } else {
            None
        };

        let mut points = Vec::with_capacity(candidates.len());
        let mut pids = Vec::with_capacity(candidates.len());
        let mut distances = Vec::with_capacity(candidates.len());
        for c in candidates {
            points.push(c.pt);
            pids.push(c.pid);
            distances.push(c.dist);
        }
        KnnResult {
            found: !points.is_empty(),
            points,
            pids,
            distances,
            next,
            outside_min: outside_opt,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dense_cells_match_full_sort_with_range_boundary_and_ties() {
        for n in [5, 6, 7, 15, 16, 17, 64, 256, 2048] {
            let mut map = Ivox::new(IvoxOptions {
                resolution: 1.,
                nearby_type: NearbyType::Nearby6,
                capacity: 10,
            });
            let mut points = Vec::new();
            for i in (1..=n).rev() {
                let x = i as f32 / 4096.;
                for sign in [1., -1.] {
                    points.push(Point4::new(sign * x, 0., 0., points.len() as f32));
                }
            }
            points.push(Point4::new(0.75, 0., 0., -1.));
            map.add_points(&points, None);
            let mut sorted: Vec<_> = points[..2 * n].iter().enumerate().collect();
            sorted.sort_by_key(|(pid, p)| (p.x.abs().to_bits(), *pid));
            for k in [1, 4, 5, 6, 9] {
                let result = map.get_closest_point(Point4::default(), k as i32, 0.75);
                assert!(result.found);
                assert_eq!(result.points.len(), k);
                assert_eq!(result.pids.len(), k);
                assert_eq!(result.distances.len(), k);
                for (i, &(pid, p)) in sorted[..k].iter().enumerate() {
                    assert_eq!(result.pids[i], pid as u32);
                    assert_eq!(result.points[i], *p);
                    assert_eq!(result.distances[i], f64::from(p.x * p.x));
                }
                let next = result.next.unwrap();
                assert_eq!(next.pid, sorted[k].0 as u32);
                assert_eq!(next.dist, f64::from(sorted[k].1.x * sorted[k].1.x));
                assert_eq!(result.outside_min, Some(0.5625));
            }
        }
    }
}
