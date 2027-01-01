use nalgebra::{SVector, Unit, UnitQuaternion};

/// A filter that dynamically achieves 'First-Order Hold'-like behavior.
/// Commonly used to upsample signals to avoid stair stepping, useful for taking derivatives.
/// The implementation assumes that samples are both provided and requested at fairly steady rates.
#[derive(Debug)]
pub struct RampSmoother<T> {
    period: f32,
    inv_period: f32,
    count: usize,
    prev_sample: T,
    curr_sample: T,
}

impl<T> RampSmoother<T>
where
    T: Interpolate,
{
    const ALPHA: f32 = 0.9;

    pub fn new(initial: T) -> Self {
        RampSmoother {
            period: 10.0,
            inv_period: 1. / 10.,
            count: 10,
            prev_sample: initial,
            curr_sample: initial,
        }
    }

    /// Interpolate between the current and previous sample values
    fn interpolate(&self) -> T {
        let ratio = self.count as f32 * self.inv_period;
        let t = if ratio < 1.0 { ratio } else { 1.0 };
        self.prev_sample.interpolate(&self.curr_sample, t)
    }

    /// Update the filter with a new input value
    pub fn add_sample(&mut self, sample: T) {
        self.prev_sample = self.interpolate();
        self.curr_sample = sample;
        let new_period = self.period * Self::ALPHA + self.count as f32 * (1.0 - Self::ALPHA);
        self.period = if new_period > 1.0 { new_period } else { 1.0 };
        self.inv_period = 1.0 / self.period;
        self.count = 0;
    }

    /// Get the next output value of the filter
    /// Note, this updates the state of the filter
    pub fn get(&mut self) -> T {
        self.count += 1;
        self.interpolate()
    }
}

pub trait Interpolate: Copy {
    fn interpolate(&self, other: &Self, alpha: f32) -> Self;
}

impl<const N: usize> Interpolate for [f32; N] {
    fn interpolate(&self, other: &Self, alpha: f32) -> Self {
        core::array::from_fn(|index| self[index] + (other[index] - self[index]) * alpha)
    }
}

impl<const N: usize> Interpolate for SVector<f32, N> {
    fn interpolate(&self, other: &Self, alpha: f32) -> Self {
        self + (other - self) * alpha
    }
}

impl Interpolate for UnitQuaternion<f32> {
    fn interpolate(&self, other: &Self, alpha: f32) -> Self {
        // `q` and `-q` are the same rotation. Interpolate towards whichever is
        // closer: otherwise the path between near-antipodal quaternions (e.g.
        // headings either side of ±180°) passes close to zero and sweeps the
        // long way round.
        let other = if self.coords.dot(&other.coords) < 0.0 {
            -other.into_inner()
        } else {
            other.into_inner()
        };

        Unit::new_normalize(self.quaternion().lerp(&other, alpha))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quaternion_takes_the_shortest_path() {
        let a = UnitQuaternion::from_euler_angles(0.0, 0.0, core::f32::consts::PI - 0.02);
        let b = UnitQuaternion::from_euler_angles(0.0, 0.0, -core::f32::consts::PI + 0.02);

        for step in 0..=10 {
            let mid = a.interpolate(&b, step as f32 / 10.0);
            // Every intermediate rotation stays within the 0.04 rad between
            // the endpoints, rather than swinging through heading 0.
            assert!(mid.angle_to(&a) <= 0.04 + 1e-4, "step {step}");
            assert!(mid.angle_to(&b) <= 0.04 + 1e-4, "step {step}");
        }
    }
}
