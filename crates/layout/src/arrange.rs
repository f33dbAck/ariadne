//! Arranging bodies: short, uncrossed links and no overlaps.
//!
//! Counting crossings as well as length follows Zhang et al. 2025, "Cypress:
//! VLSI-Inspired PCB Placement with GPU Acceleration" (ISPD), which found it
//! makes layouts easier to route.
use crate::model::*;
use maths::geom::{crosses, in_polygon, p, poly_area, ring, Bbox, Shape, P};
use maths::graph::spanning_tree;
use maths::minimise::{Annealing, Energy, Minimiser};
use maths::rng::Rng;

/// Finds a pose for each body that isn't fixed, or None if they don't fit.
pub trait Arranger: Send + Sync {
    fn arrange(&self, l: &Layout, seed: u64) -> Option<Vec<Pose>>;
}

#[derive(Clone, Copy, Debug)]
pub struct ArrangeOptions {
    pub steps: usize,
    /// Extra room kept around every body so that paths can get through.
    pub margin: f64,
    /// Positions are multiples of this.
    pub grid: f64,
    /// What one crossing costs, as a length of link.
    pub crossing_cost: f64,
}

/// Moves, turns and swaps bodies at random under a [`Minimiser`].
pub struct Shuffle {
    pub options: ArrangeOptions,
}

impl Arranger for Shuffle {
    fn arrange(&self, l: &Layout, seed: u64) -> Option<Vec<Pose>> {
        let mut rng = Rng::new(seed);
        let mut s = Search::new(l, &self.options, &mut rng);
        if !s.free.is_empty() {
            let size = (s.board.x1 - s.board.x0 + s.board.y1 - s.board.y0) / 2.0;
            let method: &dyn Minimiser = &Annealing { steps: self.options.steps, hot: size, cold: size / 800.0 };
            method.run(&mut s, &mut rng);
        }
        if s.free.iter().any(|&i| s.clash(i) > 0.0) {
            return None;
        }
        Some(s.poses)
    }
}

struct Net {
    weight: f64,
    /// Body and terminal position for each quarter turn.
    ends: Vec<(usize, [P; 4])>,
    counts_crossings: bool,
}

struct Search {
    /// Room of each body for each quarter turn, margin included.
    rooms: Vec<[Bbox; 4]>,
    fixed: Vec<bool>,
    free: Vec<usize>,
    nets: Vec<Net>,
    nets_of: Vec<Vec<usize>>,
    board: Bbox,
    odd_boundary: Option<Vec<P>>,
    barred: Vec<Vec<P>>,
    grid: f64,
    crossing_cost: f64,
    push: f64,
    poses: Vec<Pose>,
    /// Straight links that stand in for the paths of each net.
    links: Vec<Vec<(P, P)>>,
    old_poses: Vec<(usize, Pose)>,
    old_links: Vec<(usize, Vec<(P, P)>)>,
}

fn turns(q: P) -> [P; 4] {
    [0.0, 90.0, 180.0, 270.0].map(|a| q.rot(a))
}
fn quarter(pose: &Pose) -> usize {
    (pose.rot.rem_euclid(360.0) / 90.0).round() as usize % 4
}

impl Search {
    fn new(l: &Layout, opt: &ArrangeOptions, rng: &mut Rng) -> Search {
        let task = &l.task;
        let rooms = task.bodies.iter().map(|b| {
            let (a, c) = (turns(p(b.room[0], b.room[1])), turns(p(b.room[2], b.room[3])));
            [0, 1, 2, 3].map(|k| Bbox::of(&[a[k], c[k]]).grow(opt.margin / 2.0))
        }).collect();
        let end = |b: usize, t: usize| {
            // A fixed, flipped body still offers its terminals mirrored.
            let q = task.bodies[b].terminals[t].at;
            let flipped = task.bodies[b].fixed.is_some_and(|f| f.flipped);
            (b, turns(if flipped { p(-q.x, q.y) } else { q }))
        };
        let mut nets: Vec<Net> = task.groups.iter().enumerate().map(|(g, group)| Net {
            weight: group.weight,
            ends: task.bodies.iter().enumerate().flat_map(|(b, body)| {
                body.terminals.iter().enumerate().filter(|(_, t)| t.group == Some(g)).map(move |(t, _)| (b, t))
            }).map(|(b, t)| end(b, t)).collect(),
            counts_crossings: !task.has_solid_sheet(g) && !task.fills.iter().any(|f| f.0 == g),
        }).collect();
        nets.extend(task.attract.iter().map(|q| Net { weight: 2.0, ends: q.iter().map(|&(b, t)| end(b, t)).collect(), counts_crossings: false }));
        let mut nets_of = vec![vec![]; task.bodies.len()];
        for (k, n) in nets.iter().enumerate() {
            for (b, _) in &n.ends {
                if !nets_of[*b].contains(&k) {
                    nets_of[*b].push(k);
                }
            }
        }
        let board = Bbox::of(&task.space.boundary);
        let (w, h) = (board.x1 - board.x0, board.y1 - board.y0);
        let mut barred = task.space.holes.clone();
        barred.extend(l.items.values().filter_map(|i| match i {
            Item::Block { region, blocks, sheets } if blocks.bodies && sheets.contains(&0) => Some(region.clone()),
            _ => None,
        }));
        let snap = |v: f64| (v / opt.grid).round() * opt.grid;
        let poses = task.bodies.iter().map(|b| {
            let random = Pose { x: snap(board.x0 + rng.f() * w), y: snap(board.y0 + rng.f() * h), rot: 90.0 * rng.below(4) as f64, flipped: false };
            b.fixed.unwrap_or(random)
        }).collect();
        let is_box = (poly_area(&task.space.boundary) - w * h).abs() < 1e-6 * w * h;
        let mut s = Search {
            rooms,
            fixed: task.bodies.iter().map(|b| b.fixed.is_some()).collect(),
            free: (0..task.bodies.len()).filter(|&i| task.bodies[i].fixed.is_none()).collect(),
            links: vec![vec![]; nets.len()],
            nets,
            nets_of,
            board,
            odd_boundary: if is_box { None } else { Some(task.space.boundary.clone()) },
            barred,
            grid: opt.grid,
            crossing_cost: opt.crossing_cost,
            push: 30.0,
            poses,
            old_poses: vec![],
            old_links: vec![],
        };
        (0..s.nets.len()).for_each(|k| s.relink(k));
        s
    }

    fn relink(&mut self, k: usize) {
        let pts: Vec<P> = self.nets[k].ends.iter().map(|(b, at)| {
            let q = &self.poses[*b];
            at[quarter(q)].add(p(q.x, q.y))
        }).collect();
        spanning_tree(&pts, &mut self.links[k]);
    }

    fn room(&self, i: usize) -> Bbox {
        let (q, b) = (&self.poses[i], self.rooms[i][quarter(&self.poses[i])]);
        Bbox { x0: b.x0 + q.x, x1: b.x1 + q.x, y0: b.y0 + q.y, y1: b.y1 + q.y }
    }

    /// How far a body overlaps others or leaves the space; 0 if it is fine.
    fn clash(&self, i: usize) -> f64 {
        let a = self.room(i);
        let hair = 1e-6;
        let mut t = 0.0;
        for j in (0..self.poses.len()).filter(|&j| j != i) {
            let b = self.room(j);
            let (dx, dy) = (a.x1.min(b.x1) - a.x0.max(b.x0), a.y1.min(b.y1) - a.y0.max(b.y0));
            if dx > hair && dy > hair {
                t += dx.min(dy) + 0.5;
            }
        }
        if !self.fixed[i] {
            let o = &self.board;
            t += [o.x0 - a.x0, a.x1 - o.x1, o.y0 - a.y0, a.y1 - o.y1].iter().filter(|&&d| d > hair).map(|d| d + 0.5).sum::<f64>();
            let c = [p(a.x0, a.y0), p(a.x1, a.y0), p(a.x1, a.y1), p(a.x0, a.y1)];
            if self.odd_boundary.as_ref().is_some_and(|o| !in_polygon(o, c[0]) || Shape::polygon(&c).gap(&ring(o)) <= 0.0) {
                t += 5.0;
            }
            t += 5.0 * self.barred.iter().filter(|h| Shape::polygon(&c).gap(&Shape::polygon(h)) <= 0.0).count() as f64;
        }
        t
    }

    /// Everything that depends on these bodies and nets.
    fn energy(&self, bodies: &[usize], nets: &[usize]) -> f64 {
        let mut e: f64 = bodies.iter().map(|&b| self.push * self.clash(b)).sum();
        for &k in nets {
            e += self.nets[k].weight * self.links[k].iter().map(|(a, b)| a.dist(*b)).sum::<f64>();
            if !self.nets[k].counts_crossings {
                continue;
            }
            for m in 0..self.nets.len() {
                // Pairs with both nets in the list are counted once.
                if m == k || !self.nets[m].counts_crossings || (m < k && nets.contains(&m)) {
                    continue;
                }
                let n = self.links[k].iter().map(|s| self.links[m].iter().filter(|t| crosses(s.0, s.1, t.0, t.1)).count()).sum::<usize>();
                e += self.crossing_cost * n as f64;
            }
        }
        e
    }
}

impl Energy for Search {
    fn change(&mut self, rng: &mut Rng, progress: f64) -> f64 {
        let i = self.free[rng.below(self.free.len())];
        let mut bodies = vec![i];
        if rng.f() < 0.15 {
            let j = self.free[rng.below(self.free.len())];
            if j != i {
                bodies.push(j);
            }
        }
        let mut nets = self.nets_of[i].clone();
        if let Some(&j) = bodies.get(1) {
            nets.extend(self.nets_of[j].iter().filter(|k| !self.nets_of[i].contains(k)));
        }
        let before = self.energy(&bodies, &nets);
        self.old_poses = bodies.iter().map(|&b| (b, self.poses[b])).collect();
        self.old_links = nets.iter().map(|&k| (k, self.links[k].clone())).collect();
        if let Some(&j) = bodies.get(1) {
            let (a, b) = (self.poses[i], self.poses[j]);
            (self.poses[i].x, self.poses[i].y, self.poses[j].x, self.poses[j].y) = (b.x, b.y, a.x, a.y);
        } else if rng.f() < 0.25 {
            self.poses[i].rot = (self.poses[i].rot + 90.0 * (1 + rng.below(3)) as f64) % 360.0;
        } else {
            let size = (self.board.x1 - self.board.x0).max(self.board.y1 - self.board.y0);
            let reach = 3.0 * self.grid + (1.0 - progress) * size * 0.5;
            let mut step = |v: f64| ((v + (rng.f() * 2.0 - 1.0) * reach) / self.grid).round() * self.grid;
            let q = &mut self.poses[i];
            (q.x, q.y) = (step(q.x), step(q.y));
        }
        for &k in &nets {
            self.relink(k);
        }
        self.energy(&bodies, &nets) - before
    }

    fn undo(&mut self) {
        for (b, q) in self.old_poses.drain(..) {
            self.poses[b] = q;
        }
        for (k, q) in self.old_links.drain(..) {
            self.links[k] = q;
        }
    }
}
