//! Finding low values of a function whose shape is unknown.
use crate::rng::Rng;

/// Something that can be changed a little and judged by the difference.
pub trait Energy {
    /// Makes a random change and returns how much worse things got (negative
    /// if better). `progress` runs from 0 to 1 over the search.
    fn change(&mut self, rng: &mut Rng, progress: f64) -> f64;
    /// Takes back the last change.
    fn undo(&mut self);
}

pub trait Minimiser: Send + Sync {
    fn run(&self, e: &mut dyn Energy, rng: &mut Rng);
}

/// Kirkpatrick, Gelatt and Vecchi 1983, "Optimization by Simulated Annealing",
/// cooling by a constant factor per step.
#[derive(Clone, Copy, Debug)]
pub struct Annealing {
    pub steps: usize,
    pub hot: f64,
    pub cold: f64,
}

impl Minimiser for Annealing {
    fn run(&self, e: &mut dyn Energy, rng: &mut Rng) {
        for k in 0..self.steps {
            let t = k as f64 / self.steps as f64;
            let temp = self.hot * (self.cold / self.hot).powf(t);
            let d = e.change(rng, t);
            if d > 0.0 && rng.f() >= (-d / temp).exp() {
                e.undo();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Bumpy(f64, f64);
    fn f(x: f64) -> f64 {
        (x - 3.0).powi(2) + 4.0 * (1.0 - (5.0 * (x - 3.0)).cos())
    }
    impl Energy for Bumpy {
        fn change(&mut self, rng: &mut Rng, t: f64) -> f64 {
            self.1 = self.0;
            self.0 += (rng.f() - 0.5) * 6.0 * (1.02 - t);
            f(self.0) - f(self.1)
        }
        fn undo(&mut self) {
            self.0 = self.1;
        }
    }
    #[test]
    fn escapes_local_minima() {
        for seed in 0..10 {
            let mut e = Bumpy(-20.0, 0.0);
            Annealing { steps: 50_000, hot: 20.0, cold: 1e-4 }.run(&mut e, &mut Rng::new(seed));
            assert!((e.0 - 3.0).abs() < 0.05, "seed {seed} ended at {}", e.0);
        }
    }
}
