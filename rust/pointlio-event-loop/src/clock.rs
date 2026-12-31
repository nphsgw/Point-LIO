//! Group time and prediction/update clocks (laserMapping.cpp group_begin and predict_*).
#[derive(Default)]
pub(crate) struct Clock {
    pub(crate) prediction: f64,
    pub(crate) update: f64,
    pub(crate) started: bool,
}
impl Clock {
    pub(crate) fn begin(&mut self, now: f64) {
        if !self.started {
            self.started = true;
            self.prediction = now;
            self.update = now;
        }
    }
    pub(crate) fn predict(&mut self, now: f64) -> f64 {
        let dt = now - self.prediction;
        self.prediction = now;
        dt
    }
    pub(crate) fn update(&mut self, now: f64) -> Option<f64> {
        let dt = now - self.update;
        if dt > 0. {
            self.update = now;
            Some(dt)
        } else {
            None
        }
    }
}
pub(crate) fn group_time(begin: f64, curvature: f32) -> f64 {
    f64::from(curvature) / 1000.0 + begin
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn first_group_and_independent_clocks() {
        let mut t = Clock::default();
        t.begin(3.);
        assert_eq!(t.predict(3.), 0.);
        t.begin(4.);
        assert_eq!(t.predict(3.25), 0.25);
        assert_eq!(t.update(3.25), Some(0.25));
        assert_eq!(t.predict(3.25), 0.);
        assert_eq!(t.update(3.25), None);
        assert_eq!(t.update(3.), None);
        assert_eq!(t.predict(4.), 0.75);
        assert_eq!(t.predict(4.5), 0.5);
        assert_eq!(t.update(4.5), Some(1.25));
    }
    #[test]
    fn promote_before_dividing_milliseconds() {
        // B computes the time in double, including for submillisecond groups.
        assert_eq!(group_time(1., 0.125).to_bits(), 1.000125_f64.to_bits());
    }
}
