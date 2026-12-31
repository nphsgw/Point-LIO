use crate::trace::Trace;
use pointlio_preprocess::{
    imu::ImuProcess,
    plin::{self, PlinRecord},
    types::{ImuSample, Point5},
};
use std::{collections::VecDeque, io};
#[derive(Clone, Copy)]
pub struct Imu {
    pub id: u32,
    pub time: f64,
    pub sample: ImuSample,
}
pub struct Frame {
    pub ready: bool,
    pub begin: f64,
    pub end: f64,
    pub mean_acc: [f64; 3],
    pub raw: Vec<Point5>,
    pub points: Vec<Point5>,
    pub groups: Vec<u32>,
}
struct Scan {
    id: u32,
    begin: f64,
    end: f64,
    points: Vec<Point5>,
}
pub struct Front {
    pub queue: VecDeque<Imu>,
    pub last: Imu,
    pub next: Imu,
    avia: bool,
    count: u32,
    lidar_time: f64,
    imu_time: f64,
    scans: VecDeque<Scan>,
    process: ImuProcess,
    samples: Vec<ImuSample>,
    ids: Vec<u32>,
}
impl Front {
    pub fn new(avia: bool) -> Self {
        let blank = Imu {
            id: u32::MAX,
            time: 0.,
            sample: ImuSample::default(),
        };
        Self {
            queue: VecDeque::new(),
            last: blank,
            next: blank,
            avia,
            count: 0,
            lidar_time: -1.,
            imu_time: -1.,
            scans: VecDeque::new(),
            process: ImuProcess::new(),
            samples: vec![],
            ids: vec![],
        }
    }
    pub fn receive(&mut self, rec: u32, msg: &PlinRecord, tr: &mut Trace) -> io::Result<()> {
        let mut ev = rec.to_le_bytes().to_vec();
        if msg.kind == plin::PLIN_KIND_IMU {
            let m = plin::decode_imu(msg).map_err(io::Error::other)?;
            let (sec, ns) = rounded_stamp(seconds(m.stamp.sec, m.stamp.nsec))?;
            let time = seconds(sec, ns);
            if time < self.imu_time {
                ev.extend([0, 1]);
            } else {
                let sample = ImuSample {
                    angular_velocity: m.angular_velocity,
                    linear_acceleration: m.linear_acceleration,
                };
                self.queue.push_back(Imu {
                    id: rec,
                    time,
                    sample,
                });
                self.imu_time = time;
                ev.extend([0, 0]);
                ev.extend(sec.to_le_bytes());
                ev.extend(ns.to_le_bytes());
                ev.extend(
                    m.angular_velocity
                        .into_iter()
                        .chain(m.linear_acceleration)
                        .flat_map(f64::to_le_bytes),
                );
            }
        } else {
            if self.count >= 719999 {
                return Err(io::Error::other("BL-019: LiDAR scan 720000"));
            }
            self.count += 1;
            let begin = seconds(msg.stamp_sec, msg.stamp_nsec);
            if begin < self.lidar_time {
                ev.extend([1, 1]);
            } else {
                self.lidar_time = begin;
                let out = if self.avia {
                    let m = plin::decode_custom_msg(msg).map_err(io::Error::other)?;
                    pointlio_preprocess::lidar::preprocess_avia(
                        m.point_num as usize,
                        &m.points,
                        6,
                        1,
                        0.5,
                        1000.,
                    )
                } else {
                    let m = plin::decode_pointcloud2_ouster(msg).map_err(io::Error::other)?;
                    pointlio_preprocess::lidar::preprocess_ouster(&m.points, 4, 3, 4., 1000.)
                }
                .map_err(io::Error::other)?;
                let mut b = Vec::new();
                if tr.full() {
                    b.extend(rec.to_le_bytes());
                    b.extend((out.points.len() as u32).to_le_bytes());
                    encode_points(&mut b, &out.points);
                    b.extend(out.source_indices.into_iter().flat_map(u32::to_le_bytes));
                }
                tr.record(3, 2, u32::MAX, u32::MAX, &b)?;
                if let Some(last) = out.points.last() {
                    let mut ms = last.curvature;
                    for p in &out.points {
                        if p.curvature > ms {
                            ms = p.curvature;
                        }
                    }
                    self.scans.push_back(Scan {
                        id: rec,
                        begin,
                        end: begin + f64::from(ms) / 1000.,
                        points: out.points,
                    });
                    ev.extend([1, 0]);
                } else {
                    ev.extend([1, 2]);
                }
            }
        }
        tr.record(1, 3, u32::MAX, u32::MAX, &ev)
    }
    pub fn synchronize(
        &mut self,
        trigger: u32,
        frame: u32,
        tr: &mut Trace,
    ) -> io::Result<Option<Frame>> {
        let Some(scan) = self.scans.front() else {
            return Ok(None);
        };
        if self.queue.is_empty() || self.imu_time < scan.end {
            return Ok(None);
        }
        let Scan {
            id,
            begin,
            end,
            points,
        } = self.scans.pop_front().unwrap();
        let init = self.process.imu_need_init;
        let first = frame == 0;
        let start = self.ids.len();
        // BL-013: Measures.imu accumulates across frames during initialization.
        if init {
            self.next = self.queue[0];
            while self.next.time < end {
                self.ids.push(self.next.id);
                self.samples.push(self.next.sample);
                self.last = self.next;
                self.queue.pop_front();
                let Some(&next) = self.queue.front() else {
                    break;
                };
                self.next = next;
            }
        }
        if first {
            while begin > self.next.time {
                self.queue.pop_front();
                let Some(&next) = self.queue.front() else {
                    break;
                };
                self.last = self.next;
                self.next = next;
            }
        }
        let mut ev = id.to_le_bytes().to_vec();
        ev.extend(trigger.to_le_bytes());
        ev.extend(begin.to_le_bytes());
        ev.extend(end.to_le_bytes());
        ev.extend([init as u8, first as u8]);
        if first {
            let [x, y, z] = self.process.gravity;
            ev.extend(
                [(x * x + y * y + z * z).sqrt(), x, y, z]
                    .into_iter()
                    .flat_map(f64::to_le_bytes),
            );
        }
        ev.extend(((self.ids.len() - start) as u32).to_le_bytes());
        if let Some(id) = self.ids.get(start) {
            ev.extend(id.to_le_bytes());
        }
        ev.extend(
            [
                self.last.id,
                self.next.id,
                self.queue.front().map_or(u32::MAX, |i| i.id),
                self.queue.len() as u32,
            ]
            .into_iter()
            .flat_map(u32::to_le_bytes),
        );
        tr.record(2, 3, frame, u32::MAX, &ev)?;
        let initializing = init && !self.samples.is_empty();
        let p = &mut self.process;
        if initializing {
            let mut b = vec![p.b_first_frame as u8];
            b.extend(p.init_iter_num.to_le_bytes());
            b.extend(
                p.mean_acc
                    .into_iter()
                    .chain(p.mean_gyr)
                    .flat_map(f64::to_le_bytes),
            );
            b.extend((self.ids.len() as u32).to_le_bytes());
            b.extend(self.ids.iter().copied().flat_map(u32::to_le_bytes));
            tr.record(5, 1, frame, u32::MAX, &b)?;
        }
        let raw = p.process(&self.samples, &points).unwrap_or_default();
        if initializing {
            let mut b = Vec::new();
            b.extend(
                p.mean_acc
                    .into_iter()
                    .chain(p.mean_gyr)
                    .flat_map(f64::to_le_bytes),
            );
            b.push(p.b_first_frame as u8);
            b.extend(p.init_iter_num.to_le_bytes());
            b.push(p.imu_need_init as u8);
            tr.record(5, 2, frame, u32::MAX, &b)?;
        }
        let mut b = Vec::new();
        if tr.full() {
            let mut bytes = Vec::new();
            encode_points(&mut bytes, &raw);
            b.extend((raw.len() as u32).to_le_bytes());
            b.extend(pointlio_ivox::hash::xxhash64(&bytes).to_le_bytes());
        }
        tr.record(4, 1, frame, u32::MAX, &b)?;
        let out = pointlio_preprocess::voxel::downsample_frame(&raw, 0.5);
        b.clear();
        if tr.full() {
            b.extend((out.points.len() as u32).to_le_bytes());
            encode_points(&mut b, &out.points);
            b.extend((out.time_seq.len() as u32).to_le_bytes());
            b.extend(
                out.time_seq
                    .iter()
                    .copied()
                    .chain(out.assignment)
                    .flat_map(u32::to_le_bytes),
            );
        }
        tr.record(4, 2, frame, u32::MAX, &b)?;
        Ok(Some(Frame {
            ready: !p.imu_need_init,
            begin,
            end,
            mean_acc: p.mean_acc,
            raw,
            points: out.points,
            groups: out.time_seq,
        }))
    }
}
fn seconds(sec: u32, ns: u32) -> f64 {
    f64::from(sec) + 1e-9 * f64::from(ns)
}
pub(crate) fn rounded_stamp(t: f64) -> io::Result<(u32, u32)> {
    let ns = (t.fract() * 1e9).round() as u32;
    let sec = t.floor() + f64::from(ns / 1_000_000_000);
    if !(0.0..=f64::from(u32::MAX)).contains(&sec) {
        return Err(io::Error::other("invalid ROS time"));
    }
    Ok((sec as u32, ns % 1_000_000_000))
}
fn encode_points(b: &mut Vec<u8>, points: &[Point5]) {
    for p in points {
        b.extend(
            [p.x, p.y, p.z, p.intensity, p.curvature]
                .into_iter()
                .flat_map(f32::to_le_bytes),
        );
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn off() -> Trace {
        Trace::new(std::path::Path::new("."), "off", &[], false).unwrap()
    }
    fn message(kind: u8, sec: u32, ns: u32) -> PlinRecord {
        let mut payload = vec![0; if kind == plin::PLIN_KIND_IMU { 312 } else { 36 }];
        payload[4..8].copy_from_slice(&sec.to_le_bytes());
        payload[8..12].copy_from_slice(&ns.to_le_bytes());
        PlinRecord {
            kind,
            bag_sec: 0,
            bag_nsec: 0,
            stamp_sec: sec,
            stamp_nsec: ns,
            payload,
        }
    }
    #[test]
    fn stop_before_scan_720000() {
        let mut f = Front::new(true);
        let mut tr = off();
        f.count = 719998;
        f.receive(0, &message(3, 1, 0), &mut tr).unwrap();
        let e = f.receive(1, &message(3, 2, 0), &mut tr).unwrap_err();
        assert!(e.to_string().contains("BL-019"));
        assert_eq!(f.lidar_time, 1.);
    }
    #[test]
    fn empty_scan_updates_watermark_and_equal_imu_survives() {
        let mut f = Front::new(true);
        let mut tr = off();
        for (id, msg) in [
            message(3, 2, 0),
            message(3, 1, 0),
            message(1, 2, 0),
            message(1, 1, 0),
            message(1, 2, 0),
        ]
        .iter()
        .enumerate()
        {
            f.receive(id as u32, msg, &mut tr).unwrap();
        }
        assert!(f.scans.is_empty());
        assert_eq!(f.lidar_time, 2.);
        assert_eq!(f.queue.iter().map(|i| i.id).collect::<Vec<_>>(), [2, 4]);
    }
    #[test]
    fn maximum_curvature_and_strict_imu_cutoff() {
        let mut f = Front::new(true);
        let mut tr = off();
        let mut scan = message(3, 1, 0);
        scan.payload[24] = 3;
        scan.payload[32] = 3;
        scan.payload.resize(36 + 3 * 19, 0);
        for (offset, x, ns) in [(55, 2f32, 500_000_000u32), (74, 3., 0)] {
            scan.payload[offset..offset + 4].copy_from_slice(&ns.to_le_bytes());
            scan.payload[offset + 4..offset + 8].copy_from_slice(&x.to_le_bytes());
        }
        f.receive(0, &scan, &mut tr).unwrap();
        f.receive(1, &message(1, 1, 499999999), &mut tr).unwrap();
        assert!(f.synchronize(1, 0, &mut tr).unwrap().is_none());
        f.receive(2, &message(1, 1, 500000000), &mut tr).unwrap();
        let frame = f.synchronize(2, 0, &mut tr).unwrap().unwrap();
        assert_eq!(frame.end, 1.5);
        assert!(!frame.ready);
        assert_eq!(frame.groups, [1]);
        assert_eq!((f.last.id, f.next.id, f.queue.len()), (1, 2, 1));
        assert_eq!(f.ids, [1]);
    }
}
