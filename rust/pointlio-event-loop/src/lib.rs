//! Sequential, canonical Point-LIO file driver.
#![deny(unsafe_code)]
mod clock;
mod front;
mod mapping;
pub mod output;
pub mod trace;

use clock::{Clock, group_time};
use front::{Frame, Front};
use mapping::Mapping;
use output::Output;
use pointlio_estimator::{
    ImuMeasurement, ImuUpdateParams, OutputFilter, ProcessNoiseParams,
    check_observation_point_count, process_noise_cov_output,
};
use pointlio_ivox::hash::xxhash64;
use pointlio_math::{linalg::Mat30, state::StateOutput};
use pointlio_preprocess::{imu::init_attitude, plin::PlinReader};
use std::io::{self, Read};
use trace::Trace;

fn state_bytes(x: &StateOutput) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(336);
    for values in [
        &x.pos[..],
        x.rot.as_flattened(),
        x.offset_r_l_i.as_flattened(),
        &x.offset_t_l_i,
        &x.vel,
        &x.omg,
        &x.acc,
        &x.gravity,
        &x.bg,
        &x.ba,
    ] {
        bytes.extend(values.iter().copied().flat_map(f64::to_le_bytes));
    }
    bytes
}
fn cov_bytes(p: &Mat30) -> Vec<u8> {
    p.as_flattened()
        .iter()
        .copied()
        .flat_map(f64::to_le_bytes)
        .collect()
}

fn queue(front: &Front, b: &mut Vec<u8>) {
    for v in [
        front.last.id,
        front.next.id,
        front.queue.front().map_or(u32::MAX, |m| m.id),
        front.queue.len() as u32,
    ] {
        b.extend(v.to_le_bytes());
    }
}

fn advance(front: &mut Front) -> bool {
    front.queue.pop_front();
    if let Some(&next) = front.queue.front() {
        front.last = front.next;
        front.next = next;
        true
    } else {
        false
    }
}

#[cfg(test)]
thread_local! {
    static SCANS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

fn flags(f: &OutputFilter, b: &mut Vec<u8>) {
    #[cfg(test)]
    SCANS.set(SCANS.get() + 1);
    let x = &f.x;
    let invalid = [
        &x.pos[..],
        x.rot.as_flattened(),
        x.offset_r_l_i.as_flattened(),
        &x.offset_t_l_i,
        &x.vel,
        &x.omg,
        &x.acc,
        &x.gravity,
        &x.bg,
        &x.ba,
    ]
    .into_iter()
    .flatten()
    .any(|v| !v.is_finite());
    b.push(invalid as u8);
    b.push(f.p.as_flattened().iter().any(|v| !v.is_finite()) as u8);
}

struct Driver {
    filter: OutputFilter,
    q: Mat30,
    params: ImuUpdateParams,
    clock: Clock,
    map: Mapping,
    initialized: bool,
    mapped: bool,
    number: u32,
}

impl Driver {
    fn new(avia: bool) -> Self {
        let identity = std::array::from_fn(|i| std::array::from_fn(|j| f64::from(i == j)));
        let filter = OutputFilter::new(StateOutput {
            pos: [0.; 3],
            rot: identity,
            offset_r_l_i: identity,
            offset_t_l_i: [0.; 3],
            vel: [0.; 3],
            omg: [0.; 3],
            acc: [0.; 3],
            gravity: [0., 0., -9.81],
            bg: [0.; 3],
            ba: [0.; 3],
        });
        Self {
            filter,
            q: process_noise_cov_output(&ProcessNoiseParams::CANONICAL),
            params: if avia {
                ImuUpdateParams::CANONICAL_AVIA
            } else {
                ImuUpdateParams::CANONICAL_OUSTER
            },
            clock: Clock::default(),
            map: Mapping::new(avia),
            initialized: false,
            mapped: false,
            number: 0,
        }
    }
    fn initialize(&mut self, frame: &Frame, tr: &mut Trace) -> io::Result<()> {
        let mut b = vec![];
        let f = &mut self.filter;
        let g = self.params.g_m_s2;
        if tr.full() {
            b.extend(frame.mean_acc.into_iter().flat_map(f64::to_le_bytes));
            b.extend(g.to_le_bytes());
            b.extend(state_bytes(&f.x));
            b.extend(xxhash64(&cov_bytes(&f.p)).to_le_bytes());
        }
        tr.record(6, 1, self.number, u32::MAX, &b)?;
        let init = init_attitude(&frame.mean_acc, &f.x.gravity, g).map_err(io::Error::other)?;
        f.x.rot = init.rot;
        f.x.acc = init.acc;
        self.initialized = true;
        b.clear();
        if tr.full() {
            b.push(init.branch);
            b.extend(state_bytes(&f.x));
            b.extend(cov_bytes(&f.p));
        }
        if tr.enabled() {
            flags(f, &mut b);
        }
        tr.record(6, 2, self.number, u32::MAX, &b)
    }

    fn begin(
        &mut self,
        front: &mut Front,
        now: f64,
        idx: i32,
        k: u32,
        tr: &mut Trace,
    ) -> io::Result<()> {
        let t = &mut self.clock;
        let mut b = vec![];
        if tr.full() {
            b.push((!t.started) as u8);
            b.extend(idx.to_le_bytes());
            b.extend(k.to_le_bytes());
            for v in [now, t.prediction, t.update] {
                b.extend(v.to_le_bytes());
            }
            queue(front, &mut b);
        }
        tr.record(8, 1, self.number, k, &b)?;
        if !t.started {
            while now > front.next.time && advance(front) {}
            t.begin(now);
        }
        // BL-023: keep B's timestamp comparison, even on equal-stamp inputs.
        if let Some(&head) = front.queue.front() {
            let matched = front.next.time == head.time;
            while front.next.time < t.prediction {
                if !matched {
                    front.last = front.next;
                    front.next = head;
                    break;
                }
                if !advance(front) {
                    break;
                }
            }
        }
        b.clear();
        if tr.full() {
            queue(front, &mut b);
            b.extend(t.prediction.to_le_bytes());
            b.extend(t.update.to_le_bytes());
        }
        tr.record(8, 2, self.number, k, &b)
    }

    fn inlet(&self, tr: &Trace) -> Vec<u8> {
        let mut b = vec![];
        if tr.full() {
            b.extend(xxhash64(&state_bytes(&self.filter.x)).to_le_bytes());
            b.extend(xxhash64(&cov_bytes(&self.filter.p)).to_le_bytes());
        }
        b
    }
    fn outlet(&self, stage: u8, k: u32, tr: &mut Trace, mut b: Vec<u8>) -> io::Result<()> {
        if tr.full() {
            let state = state_bytes(&self.filter.x);
            let cov = cov_bytes(&self.filter.p);
            b.extend(&state);
            b.extend(xxhash64(&state).to_le_bytes());
            b.extend(xxhash64(&cov).to_le_bytes());
            if matches!(stage, 10 | 11) {
                b.extend(cov)
            }
        }
        if tr.enabled() {
            flags(&self.filter, &mut b);
        }
        tr.record(stage, 2, self.number, k, &b)
    }

    fn predict(
        &mut self,
        front: &Front,
        group: Option<f64>,
        k: u32,
        tr: &mut Trace,
    ) -> io::Result<()> {
        let stage = if group.is_some() { 12 } else { 9 };
        let now = group.unwrap_or(front.next.time);
        let mut b = self.inlet(tr);
        if tr.full() {
            b.extend(self.clock.prediction.to_le_bytes());
            if group.is_none() {
                b.extend(front.next.id.to_le_bytes())
            }
            b.extend(now.to_le_bytes());
            if group.is_some() {
                queue(front, &mut b)
            }
        }
        tr.record(stage, 1, self.number, k, &b)?;
        let dt = self.clock.predict(now);
        if group.is_some() {
            self.filter.predict_state_to_group(&self.q, dt)
        } else {
            self.filter.predict_state_to_imu(&self.q, dt)
        }
        b.clear();
        if tr.full() {
            b.extend(dt.to_le_bytes());
            b.extend(now.to_le_bytes());
        }
        self.outlet(stage, k, tr, b)
    }

    fn imu(&mut self, front: &Front, k: u32, tr: &mut Trace) -> io::Result<()> {
        self.predict(front, None, k, tr)?;
        let last = self.clock.update;
        let sample = front.next;
        let Some(dt) = self.clock.update(sample.time) else {
            return Ok(());
        };
        let mut b = self.inlet(tr);
        if tr.full() {
            b.extend(cov_bytes(&self.filter.p));
            b.extend(sample.id.to_le_bytes());
            b.extend(sample.time.to_le_bytes());
            b.extend(last.to_le_bytes());
        }
        tr.record(10, 1, self.number, k, &b)?;
        self.filter.predict_cov_to_imu(&self.q, dt);
        b.clear();
        if tr.full() {
            b.extend(dt.to_le_bytes());
            b.extend(sample.time.to_le_bytes());
        }
        self.outlet(10, k, tr, b)?;
        let measure = ImuMeasurement {
            angvel_avr: sample.sample.angular_velocity,
            acc_avr: sample.sample.linear_acceleration,
        };
        let mut b = self.inlet(tr);
        if tr.full() {
            b.extend(
                measure
                    .angvel_avr
                    .into_iter()
                    .chain(measure.acc_avr)
                    .flat_map(f64::to_le_bytes),
            );
        }
        tr.record(11, 1, self.number, k, &b)?;
        let result = self.filter.update_imu(&measure, &self.params);
        b.clear();
        if tr.full() {
            b.extend(result.satu_check.map(u8::from));
            b.extend(result.z_imu.into_iter().flat_map(f64::to_le_bytes));
        }
        self.outlet(11, k, tr, b)
    }

    fn frame(
        &mut self,
        front: &mut Front,
        frame: Frame,
        tr: &mut Trace,
        out: &mut Output,
    ) -> io::Result<()> {
        if !frame.ready {
            return Ok(());
        }
        if !self.initialized {
            self.initialize(&frame, tr)?;
        }
        if !self.mapped {
            self.mapped = self.map.init(&self.filter, &frame.raw, self.number, tr)?;
            return Ok(());
        }
        if frame.points.is_empty() {
            tr.finish(1)?;
            return Err(io::Error::other("BL-017: empty S2b before S0"));
        }
        check_observation_point_count(frame.points.len()).map_err(io::Error::other)?;
        let mut first = 0;
        for (i, &count) in frame.groups.iter().enumerate() {
            let end = first + count as usize;
            let group = &frame.points[first..end];
            let now = group_time(frame.begin, group[group.len() - 1].curvature);
            let k = i as u32;
            self.begin(front, now, first as i32 - 1, k, tr)?;
            while !front.queue.is_empty() && now > front.next.time {
                self.imu(front, k, tr)?;
                if !advance(front) {
                    break;
                }
            }
            self.predict(front, Some(now), k, tr)?;
            self.map.group(
                &mut self.filter,
                group,
                self.number,
                k,
                i + 1 == frame.groups.len(),
                tr,
            )?;
            first = end;
        }
        assert_eq!(first, frame.points.len());
        out.write(self.number, frame.end, &self.filter, self.map.world(), tr)?;
        self.map.insert(self.number, tr)
    }
}

/// Consume messages in file order. EOF does not force an incomplete scan.
pub fn run(input: impl Read, avia: bool, tr: &mut Trace, out: &mut Output) -> io::Result<()> {
    let mut reader = PlinReader::new(input).map_err(io::Error::other)?;
    let mut front = Front::new(avia);
    let mut driver = Driver::new(avia);
    let mut rec = 0u32;
    while let Some(message) = reader.next_record().map_err(io::Error::other)? {
        if rec == u32::MAX {
            tr.finish(2)?;
            return Err(io::Error::other("record ID overflow"));
        }
        front.receive(rec, &message, tr)?;
        while let Some(frame) = front.synchronize(rec, driver.number, tr)? {
            driver.frame(&mut front, frame, tr, out)?;
            driver.number += 1;
        }
        rec += 1;
    }
    out.finish()?;
    tr.finish(0)
}
