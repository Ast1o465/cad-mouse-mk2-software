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
    ///
    /// The computation scales values by their maximum absolute value before
    /// summing, so extreme but finite inputs (for example `f64::MAX`) do not
    /// overflow to `inf`/`NaN`. Derived quantities that are not representable
    /// (such as `max - min` for `-f64::MAX..f64::MAX`) saturate to
    /// `±f64::MAX`.
    pub fn from_samples(samples: &[f64]) -> Option<Self> {
        let mut count = 0usize;
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        let mut first = None;
        let mut last = 0.0f64;
        let mut max_abs = 0.0f64;

        for &value in samples {
            if !value.is_finite() {
                continue;
            }
            if first.is_none() {
                first = Some(value);
            }
            last = value;
            count += 1;
            min = min.min(value);
            max = max.max(value);
            max_abs = max_abs.max(value.abs());
        }

        if count == 0 {
            return None;
        }

        let (mean, std_dev) = if max_abs == 0.0 {
            (0.0, 0.0)
        } else {
            // Normalised values are all within [-1, 1], so the sums and
            // squared deviations cannot overflow.
            let mut scaled_sum = 0.0f64;
            for &value in samples {
                if value.is_finite() {
                    scaled_sum += value / max_abs;
                }
            }
            let mean_scaled = scaled_sum / count as f64;
            let mean = (mean_scaled * max_abs).clamp(min, max);
            let mut scaled_variance = 0.0f64;
            for &value in samples {
                if value.is_finite() {
                    let delta = value / max_abs - mean_scaled;
                    scaled_variance += delta * delta;
                }
            }
            let std_dev = ((scaled_variance / count as f64).sqrt() * max_abs).min(f64::MAX);
            (mean, std_dev)
        };

        Some(Self {
            count,
            mean,
            std_dev,
            min,
            max,
            peak_to_peak: saturating_difference(max, min),
            drift: saturating_difference(last, first.unwrap_or(last)),
        })
    }
}

/// Computes `left - right` for finite operands, saturating to `±f64::MAX`
/// instead of overflowing to infinity.
fn saturating_difference(left: f64, right: f64) -> f64 {
    let difference = left - right;
    if difference.is_finite() {
        difference
    } else if difference.is_sign_positive() {
        f64::MAX
    } else {
        -f64::MAX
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
    fn extreme_finite_samples_stay_finite() {
        let stats = WindowStats::from_samples(&[f64::MAX, f64::MAX]).expect("stats");
        assert_eq!(stats.mean, f64::MAX);
        assert_eq!(stats.std_dev, 0.0);
        assert_eq!(stats.peak_to_peak, 0.0);
        assert_eq!(stats.drift, 0.0);

        let stats = WindowStats::from_samples(&[-f64::MAX, f64::MAX]).expect("stats");
        assert!(stats.mean.is_finite());
        assert_eq!(stats.std_dev, f64::MAX);
        assert_eq!(stats.peak_to_peak, f64::MAX);
        assert_eq!(stats.drift, f64::MAX);

        let stats = WindowStats::from_samples(&[f64::MAX, -f64::MAX, 0.0, f64::MIN_POSITIVE])
            .expect("stats");
        for value in [
            stats.mean,
            stats.std_dev,
            stats.min,
            stats.max,
            stats.peak_to_peak,
            stats.drift,
        ] {
            assert!(value.is_finite(), "non-finite statistic: {stats:?}");
        }
        assert_eq!(stats.drift, -f64::MAX);
        assert_eq!(stats.peak_to_peak, f64::MAX);
    }

    #[test]
    fn drift_is_signed() {
        let stats = WindowStats::from_samples(&[5.0, 4.0, 2.0]).expect("stats");
        assert_eq!(stats.drift, -3.0);
        assert_eq!(stats.peak_to_peak, 3.0);
    }
}
