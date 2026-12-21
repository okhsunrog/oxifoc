//! Travel speed over overlapping 200 ms windows at the native FOC rate.
//! Store the samples only when a summary is requested.

use super::FOC_HZ;
use std::collections::VecDeque;

const WINDOW: usize = FOC_HZ as usize / 5;

#[derive(Default)]
pub struct Metrics {
    travel: VecDeque<f32>,
    sum: f64,
    speeds: Vec<f32>,
    peak_iq: f32,
}

impl Metrics {
    pub fn push(&mut self, delta: f32, iq: f32) {
        self.peak_iq = self.peak_iq.max(iq.abs());
        self.sum += f64::from(delta);
        self.travel.push_back(delta);
        if self.travel.len() == WINDOW {
            self.speeds.push((self.sum * 5.0) as f32);
            self.sum -= f64::from(self.travel.pop_front().unwrap());
        }
    }

    pub fn summary(mut self) -> Result<String, &'static str> {
        if self.speeds.is_empty() {
            return Err("speed summary needs at least 200 ms of samples");
        }
        self.speeds.sort_unstable_by(f32::total_cmp);
        let quantile = |p| self.speeds[(self.speeds.len() - 1) * p / 100];
        let mean =
            self.speeds.iter().map(|&v| f64::from(v)).sum::<f64>() / self.speeds.len() as f64;
        Ok(format!(
            "200 ms speed (electrical rad/s): mean={mean:.3} p05={:.3} p95={:.3}; peak |Iq|={:.3} A",
            quantile(5),
            quantile(95),
            self.peak_iq
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn moving_window_tracks_reversal() {
        let mut metrics = Metrics::default();
        for sign in [1.0, -1.0] {
            for _ in 0..WINDOW {
                metrics.push(sign * 0.001, sign * 2.0);
            }
        }
        assert_eq!(metrics.speeds.len(), WINDOW + 1);
        assert!((metrics.speeds[0] - 20.0).abs() < 0.001);
        assert!(metrics.speeds[WINDOW / 2].abs() < 0.001);
        assert!((metrics.speeds[WINDOW] + 20.0).abs() < 0.001);
    }
}
