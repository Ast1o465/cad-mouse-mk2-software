//! Window statistics helpers used by the serial diagnostics view.

/// Statistics for one numeric channel over a window of samples.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WindowStats {
    /// Number of finite samples included.
    pub count: usize,
    /// Arithmetic mean.
    pub mean: f64,
    /// Population standard deviation.
    pub std_dev: f64,
    /// Minimum sample value.
    pub min: f64,
    /// Maximum sample value.
    pub max: f64,
    /// `max - min`.
    pub peak_to_peak: f64,
    /// Last sample minus first sample (a simple linear drift estimate).
    pub drift: f64,
}

impl WindowStats {
    /// Computes statistics over the finite values in `samples`.
    ///
    /// Non-finite values are ignored. Returns `None` if no finite sample is
    /// present, and a zero-variance entry with `count == 1` for one sample.
    pub fn from_samples(samples: &[f64]) -> Option<Self> {
        let mut count = 0usize;
        let mut sum = 0.0f64;
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        let mut first = None;
        let mut last = 0.0f64;

        for &value in samples {
            if !value.is_finite() {
                continue;
            }
            if first.is_none() {
                first = Some(value);
            }
            last = value;
            count += 1;
            sum += value;
            min = min.min(value);
            max = max.max(value);
        }

        if count == 0 {
            return None;
        }

        let mean = sum / count as f64;
        let variance = samples
            .iter()
            .copied()
            .filter(|value| value.is_finite())
            .map(|value| {
                let delta = value - mean;
                delta * delta
            })
            .sum::<f64>()
            / count as f64;

        Some(Self {
            count,
            mean,
            std_dev: variance.sqrt(),
            min,
            max,
            peak_to_peak: max - min,
            drift: last - first.unwrap_or(last),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_and_non_finite_inputs_have_no_stats() {
        assert_eq!(WindowStats::from_samples(&[]), None);
        assert_eq!(WindowStats::from_samples(&[f64::NAN, f64::INFINITY]), None);
    }

    #[test]
    fn single_sample_has_zero_spread_and_drift() {
        let stats = WindowStats::from_samples(&[3.5]).expect("one sample");
        assert_eq!(stats.count, 1);
        assert_eq!(stats.mean, 3.5);
        assert_eq!(stats.std_dev, 0.0);
        assert_eq!(stats.min, 3.5);
        assert_eq!(stats.max, 3.5);
        assert_eq!(stats.peak_to_peak, 0.0);
        assert_eq!(stats.drift, 0.0);
    }

    #[test]
    fn computes_mean_stddev_range_and_drift() {
        let stats = WindowStats::from_samples(&[1.0, 2.0, 3.0, 4.0]).expect("stats");
        assert_eq!(stats.count, 4);
        assert_eq!(stats.mean, 2.5);
        assert!((stats.std_dev - 1.25f64.sqrt()).abs() < 1e-12);
        assert_eq!(stats.min, 1.0);
        assert_eq!(stats.max, 4.0);
        assert_eq!(stats.peak_to_peak, 3.0);
        assert_eq!(stats.drift, 3.0);
    }

    #[test]
    fn ignores_non_finite_samples() {
        let stats = WindowStats::from_samples(&[f64::NAN, 2.0, f64::INFINITY, 4.0]).expect("stats");
        assert_eq!(stats.count, 2);
        assert_eq!(stats.mean, 3.0);
        assert_eq!(stats.peak_to_peak, 2.0);
        assert_eq!(stats.drift, 2.0);
    }

    #[test]
    fn drift_is_signed() {
        let stats = WindowStats::from_samples(&[5.0, 4.0, 2.0]).expect("stats");
        assert_eq!(stats.drift, -3.0);
        assert_eq!(stats.peak_to_peak, 3.0);
    }
}
