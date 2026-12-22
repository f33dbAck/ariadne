//! Finds the cheapest space a layout fits in.
//!
//! Each try packs the bodies into the smallest box it can, then routes and
//! checks the result, so every candidate is a finished, valid layout. The best
//! ones are shaken a little and packed again: iterated local search
//! (Lourenco, Martin and Stutzle 2003) over a small pool of good layouts.
use crate::arrange::Aim;
use crate::coupling::harm;
use crate::model::{Item, Layout, Pose};
use crate::solve::Solver;
use maths::geom::{p, poly_area, Bbox};
use maths::rng::Rng;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

/// What each thing costs. Only the ratios matter.
#[derive(Clone, Copy, Debug)]
pub struct Prices {
    pub area: f64,
    pub joint: f64,
    pub length: f64,
    /// Per unit of harm from the task's `couplings`.
    pub harm: f64,
}
impl Prices {
    pub fn of(&self, l: &Layout) -> f64 {
        let mut c = self.area * poly_area(&l.task.space.boundary);
        for it in l.items.values() {
            c += match it {
                Item::Joint { .. } => self.joint,
                Item::Path { points, .. } => self.length * points.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>(),
                _ => 0.0,
            };
        }
        if self.harm > 0.0 && !l.task.couplings.is_empty() {
            c += self.harm * harm(l, 0.2).abs();
        }
        c
    }
}

pub struct Compactor {
    pub solver: Solver,
    pub prices: Prices,
    /// The space's sides are multiples of this.
    pub grid: f64,
    /// Keep the space as it is and only improve what is in it.
    pub keep_space: bool,
    pub tries: u64,
    /// More tries if those have found nothing at all.
    pub extra_tries: u64,
    pub threads: usize,
    pub first_seed: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CompactError {
    /// Only plain rectangles can be shrunk.
    OddSpace,
    NothingFound,
}

/// Reported each time a better layout is found.
#[derive(Clone, Copy, Debug)]
pub struct Progress {
    pub tries: u64,
    pub width: f64,
    pub height: f64,
    pub joints: usize,
    pub cost: f64,
    /// From the task's `couplings`, with its sign.
    pub harm: f64,
}

struct Candidate {
    layout: Layout,
    cost: f64,
    margin: f64,
    rim: f64,
}

const POOL: usize = 6;
/// Tries per round. Fixed, so that results don't depend on the thread count.
const ROUND: u64 = 16;

impl Compactor {
    pub fn run(&self, start: &Layout, mut progress: impl FnMut(&Progress)) -> Result<Layout, CompactError> {
        let sp = &start.task.space;
        let b = Bbox::of(&sp.boundary);
        let (w, h) = (b.x1 - b.x0, b.y1 - b.y0);
        if !sp.holes.is_empty() || (poly_area(&sp.boundary) - w * h).abs() > 1e-6 * w * h {
            return Err(CompactError::OddSpace);
        }
        let mut pool: Vec<Candidate> = vec![];
        let mut done = 0;
        loop {
            let limit = if pool.is_empty() { self.tries + self.extra_tries } else { self.tries };
            if done >= limit {
                break;
            }
            let n = ROUND.min(limit - done);
            let results: Mutex<Vec<(u64, Candidate)>> = Mutex::new(vec![]);
            let next = AtomicUsize::new(0);
            std::thread::scope(|s| {
                for _ in 0..self.threads.max(1) {
                    s.spawn(|| loop {
                        let k = next.fetch_add(1, Ordering::Relaxed) as u64;
                        if k >= n {
                            break;
                        }
                        if let Some(c) = self.attempt(start, &pool, done + k) {
                            results.lock().unwrap().push((k, c));
                        }
                    });
                }
            });
            let mut found = results.into_inner().unwrap();
            found.sort_by_key(|f| f.0);
            let best = pool.first().map_or(f64::MAX, |c| c.cost);
            pool.extend(found.into_iter().map(|f| f.1));
            pool.sort_by(|a, b| a.cost.total_cmp(&b.cost));
            // Near-copies would crowd out everything else.
            pool.dedup_by(|a, b| (a.cost - b.cost).abs() < 1e-3);
            pool.truncate(POOL);
            done += n;
            if let Some(c) = pool.first().filter(|c| c.cost < best) {
                let b = Bbox::of(&c.layout.task.space.boundary);
                let joints = c.layout.items.values().filter(|i| matches!(i, Item::Joint { .. })).count();
                progress(&Progress { tries: done, width: b.x1 - b.x0, height: b.y1 - b.y0, joints, cost: c.cost, harm: harm(&c.layout, 0.2) });
            }
        }
        pool.into_iter().next().map(|c| c.layout).ok_or(CompactError::NothingFound)
    }

    fn attempt(&self, start: &Layout, pool: &[Candidate], k: u64) -> Option<Candidate> {
        let mut rng = Rng::new((self.first_seed << 32) ^ k ^ 0xC0_4AC7);
        // Early on, and now and then later, start from nothing.
        let parent = if k < 3 * ROUND || pool.is_empty() || rng.f() < 0.1 {
            None
        } else {
            let (a, b) = (rng.below(pool.len()), rng.below(pool.len()));
            Some(&pool[a.min(b)])
        };
        let step = |v: f64| (v / self.grid).round() * self.grid;
        let (margin, rim) = match parent {
            None => (self.solver.margin * 1.5 * rng.f(), step(3.0 * self.grid * rng.f())),
            Some(c) => ((c.margin + (rng.f() - 0.6) * 0.2 * self.solver.margin).max(0.0), if rng.f() < 0.5 { c.rim } else { step((c.rim - self.grid).max(0.0)) }),
        };
        let from: Option<Vec<Pose>> = parent.map(|c| c.layout.poses.iter().flatten().copied().collect());
        let aim = Aim { margin, area_price: if self.keep_space { None } else { Some(0.3 + 1.2 * rng.f()) }, from: from.as_deref() };
        let mut l = start.clone();
        l.poses = self.solver.arranger.arrange(&l, &aim, rng.next())?.into_iter().map(Some).collect();
        if !self.keep_space {
            self.wrap(&mut l, rim)?;
        }
        // No path can make up for too much area, so don't bother routing.
        if pool.len() == POOL && self.prices.area * poly_area(&l.task.space.boundary) >= pool[POOL - 1].cost {
            return None;
        }
        let l = self.solver.finish(l).ok()?;
        Some(Candidate { cost: self.prices.of(&l), layout: l, margin, rim })
    }

    /// Draws the smallest allowed rectangle around the bodies, plus a rim.
    fn wrap(&self, l: &mut Layout, rim: f64) -> Option<()> {
        let mut pts = vec![];
        for i in 0..l.poses.len() {
            pts.extend(l.room(i)?.core);
        }
        for t in l.placed() {
            let b = t.shape.bbox().grow(l.task.limits.edge_gap);
            pts.extend([p(b.x0, b.y0), p(b.x1, b.y1)]);
        }
        let b = Bbox::of(&pts).grow(rim);
        let g = self.grid;
        let (x0, y0) = (((b.x0 + 1e-6) / g).floor() * g, ((b.y0 + 1e-6) / g).floor() * g);
        let (x1, y1) = (((b.x1 - 1e-6) / g).ceil() * g, ((b.y1 - 1e-6) / g).ceil() * g);
        let old = Bbox::of(&l.task.space.boundary);
        let pinned = l.task.bodies.iter().any(|b| b.fixed.is_some()) || !l.items.is_empty();
        let (dx, dy) = if pinned { (0.0, 0.0) } else { (old.x0 - x0, old.y0 - y0) };
        let inside = |lo: f64, hi: f64, a: f64, b: f64| lo >= a - 1e-6 && hi <= b + 1e-6;
        if !inside(x0 + dx, x1 + dx, old.x0, old.x1) || !inside(y0 + dy, y1 + dy, old.y0, old.y1) {
            return None;
        }
        for q in l.poses.iter_mut().flatten() {
            q.x = ((q.x + dx) / g).round() * g;
            q.y = ((q.y + dy) / g).round() * g;
        }
        let r = |v: f64| (v * 1e6).round() / 1e6;
        let (x0, y0, x1, y1) = (r(x0 + dx), r(y0 + dy), r(x1 + dx), r(y1 + dy));
        Arc::make_mut(&mut l.task).space.boundary = vec![p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
        Some(())
    }
}
