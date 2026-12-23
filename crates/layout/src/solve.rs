//! Arranges, routes and checks, over and over from different starting points.
//! The first layout that passes every check wins.
use crate::arrange::{Aim, Arranger};
use crate::check::{check, Issue};
use crate::model::Layout;
use crate::route::{RouteError, Router};
use crate::widen::widen;

/// The methods to use. Any of them can be replaced on its own.
pub struct Solver {
    /// Extra room kept around every body.
    pub margin: f64,
    pub arranger: Box<dyn Arranger>,
    pub router: Box<dyn Router>,
    /// Widens finished paths where that holds for at least this long.
    pub wide_run: Option<f64>,
}

#[derive(Clone, Debug)]
pub enum Failure {
    DoesNotFit,
    Route(RouteError),
    Rejected(Issue),
}

pub struct Solution {
    pub layout: Layout,
    pub seed: u64,
}

impl Solver {
    pub fn attempt(&self, start: &Layout, seed: u64) -> Result<Layout, Failure> {
        let mut l = start.clone();
        let aim = Aim { margin: self.margin, area_price: None, from: None };
        l.poses = self.arranger.arrange(&l, &aim, seed).ok_or(Failure::DoesNotFit)?.into_iter().map(Some).collect();
        self.finish(l)
    }

    /// Routes, fills and checks a layout whose bodies are in place.
    pub fn finish(&self, mut l: Layout) -> Result<Layout, Failure> {
        self.router.route(&mut l).map_err(Failure::Route)?;
        // Before the fills, as they depend on what is around them.
        if let Some(run) = self.wide_run {
            widen(&mut l, run);
        }
        self.router.pour(&mut l).map_err(Failure::Route)?;
        match check(&l).into_iter().next() {
            None => Ok(l),
            Some(i) => Err(Failure::Rejected(i)),
        }
    }

    /// Tries `seeds` in order, `threads` at a time. `start` may already hold
    /// blocked regions. The answer doesn't depend on which thread is fastest.
    pub fn solve(&self, start: &Layout, seeds: std::ops::Range<u64>, threads: usize) -> Result<Solution, Vec<(u64, Failure)>> {
        let mut failed = vec![];
        let seeds: Vec<u64> = seeds.collect();
        for batch in seeds.chunks(threads.max(1)) {
            let results: Vec<_> = std::thread::scope(|s| {
                let jobs: Vec<_> = batch.iter().map(|&k| s.spawn(move || self.attempt(start, k))).collect();
                jobs.into_iter().map(|j| j.join().expect("solver thread")).collect()
            });
            for (&seed, r) in batch.iter().zip(results) {
                match r {
                    Ok(layout) => return Ok(Solution { layout, seed }),
                    Err(e) => failed.push((seed, e)),
                }
            }
        }
        Err(failed)
    }
}
