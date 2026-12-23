//! Arranging bodies: short, uncrossed links and no overlaps.
//!
//! Counting crossings as well as length follows Zhang et al. 2025, "Cypress:
//! VLSI-Inspired PCB Placement with GPU Acceleration" (ISPD), which found it
//! makes layouts easier to route.
use crate::model::*;
use maths::geom::{crosses, in_polygon, p, poly_area, Bbox, P};
use maths::graph::spanning_tree;
use maths::minimise::{Annealing, Energy, Minimiser};
use maths::rng::Rng;

/// What to aim for in one arrangement.
#[derive(Clone, Copy, Debug)]
pub struct Aim<'a> {
    /// Extra room kept around every body so that paths can get through.
    pub margin: f64,
    /// Price per unit of area. When set, the bodies are packed into the
    /// smallest box they can share, which may not outgrow the space.
    pub area_price: Option<f64>,
    /// Improve on these poses instead of starting from nothing.
    pub from: Option<&'a [Pose]>,
}

/// Finds a pose for each body that isn't fixed, or None if they don't fit
/// or a tie can't be kept.
pub trait Arranger: Send + Sync {
    fn arrange(&self, l: &Layout, aim: &Aim, seed: u64) -> Option<Vec<Pose>>;
}

#[derive(Clone, Copy, Debug)]
pub struct ArrangeOptions {
    pub steps: usize,
    /// Positions are multiples of this.
    pub grid: f64,
    /// What one crossing costs, as a length of link.
    pub crossing_cost: f64,
    /// Arrangements to choose the best from, unless one is only improved or packed.
    pub starts: usize,
}

/// Overlaps are cheap at first, so that bodies can pass each other.
const PUSH: (f64, f64) = (30.0, 1000.0);

/// How often an arrangement that breaks a limit is mended before it is given up.
const REPAIRS: usize = 2;

/// Moves, turns and swaps bodies at random under a [`Minimiser`].
pub struct Shuffle {
    pub options: ArrangeOptions,
}

impl Arranger for Shuffle {
    fn arrange(&self, l: &Layout, aim: &Aim, seed: u64) -> Option<Vec<Pose>> {
        let mut rng = Rng::new(seed);
        let starts = if aim.from.is_some() || aim.area_price.is_some() { 1 } else { self.options.starts.max(1) };
        let found = (0..starts).filter_map(|_| self.once(l, aim, &mut rng));
        found.min_by(|a, b| a.0.total_cmp(&b.0)).map(|q| q.1)
    }
}

impl Shuffle {
    /// One arrangement and how good it is; lower is better.
    fn once(&self, l: &Layout, aim: &Aim, rng: &mut Rng) -> Option<(f64, Vec<Pose>)> {
        let mut s = Search::new(l, &self.options, aim, rng);
        if s.free.is_empty() {
            return s.fits(l).then_some((0.0, s.poses));
        }
        let size = (s.board.x1 - s.board.x0 + s.board.y1 - s.board.y0) / 2.0;
        // A warm start only shakes things a little, to keep what is good.
        let (steps, hot) = if aim.from.is_some() { (self.options.steps / 2, size / 20.0) } else { (self.options.steps, size) };
        let method: &dyn Minimiser = &Annealing { steps, hot, cold: size / 800.0 };
        method.run(&mut s, rng);
        for _ in 0..REPAIRS {
            if s.fits(l) {
                break;
            }
            // Shaken a little, with more weight on what is wrong.
            s.pushes = (s.pushes.1, 2.0 * s.pushes.1);
            s.warm = true;
            Annealing { steps: self.options.steps / 5, hot: size / 10.0, cold: size / 800.0 }.run(&mut s, rng);
        }
        let all = |n: usize| (0..n).collect::<Vec<_>>();
        s.fits(l).then(|| (s.energy(&all(s.poses.len()), &all(s.nets.len())) + s.shared(), s.poses))
    }
}

/// The share of a group's largest length that straight links may use up, as
/// finished paths go round things.
const STRAIGHT: f64 = 0.7;

struct Net {
    weight: f64,
    /// Going beyond this length is as bad as an overlap.
    most: f64,
    /// Body and terminal position for each quarter turn.
    ends: Vec<(usize, [P; 4])>,
    counts_crossings: bool,
}

#[derive(Clone)]
struct Links {
    lines: Vec<(P, P)>,
    around: Bbox,
}
impl Default for Links {
    fn default() -> Self {
        Links { lines: vec![], around: Bbox::of(&[]) }
    }
}
/// How often two sets of links cross.
fn crossings(a: &Links, b: &Links) -> usize {
    let apart = |a: &Bbox, b: &Bbox| a.x0 > b.x1 || b.x0 > a.x1 || a.y0 > b.y1 || b.y0 > a.y1;
    if apart(&a.around, &b.around) {
        return 0;
    }
    let mut n = 0;
    for s in &a.lines {
        let q = Bbox { x0: s.0.x.min(s.1.x), y0: s.0.y.min(s.1.y), x1: s.0.x.max(s.1.x), y1: s.0.y.max(s.1.y) };
        if !apart(&q, &b.around) {
            n += b.lines.iter().filter(|t| t.0.x.max(t.1.x) >= q.x0 && t.0.x.min(t.1.x) <= q.x1 && t.0.y.max(t.1.y) >= q.y0 && t.0.y.min(t.1.y) <= q.y1 && crosses(s.0, s.1, t.0, t.1)).count();
        }
    }
    n
}

/// The share of a body's rim that its paths may take up before it gets more
/// than the usual margin, and how many times the margin it gets at most.
const RIM_SHARE: f64 = 0.04;
const MOST_ROOM: f64 = 8.0;

/// What it costs to go into that extra room, per length.
const SQUEEZE: f64 = 30.0;

/// How many times the usual margin a body should get: more if many paths have
/// to get out past a short rim.
fn crowding(task: &Task, b: &Body) -> f64 {
    if b.against.is_some() || b.fixed.is_some() {
        return 1.0;
    }
    let rim = 2.0 * (b.room[2] - b.room[0] + b.room[3] - b.room[1]);
    let taken: f64 = b.terminals.iter().filter_map(|t| t.group).map(|g| task.groups[g].width + task.limits.gap).sum();
    (taken / rim / RIM_SHARE).clamp(1.0, MOST_ROOM)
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
    against: Vec<Option<Side>>,
    half_margin: f64,
    /// More room around each body, which it only gets where there is some.
    extra: Vec<f64>,
    area_price: Option<f64>,
    warm: bool,
    barred: Vec<Vec<P>>,
    grid: f64,
    crossing_cost: f64,
    /// Price of an overlap, per length: now, and at the start and the end.
    push: f64,
    pushes: (f64, f64),
    poses: Vec<Pose>,
    /// Quarter turn and room of each body as it stands, margin included.
    turn: Vec<usize>,
    now: Vec<Bbox>,
    /// Straight links that stand in for the paths of each net.
    links: Vec<Links>,
    old_poses: Vec<(usize, Pose)>,
    old_links: Vec<(usize, Links)>,
    spare: Vec<Links>,
    points: Vec<P>,
}

fn turns(q: P) -> [P; 4] {
    [0.0, 90.0, 180.0, 270.0].map(|a| q.rot(a))
}
fn quarter(pose: &Pose) -> usize {
    (pose.rot.rem_euclid(360.0) / 90.0).round() as usize % 4
}

/// Whether a side of the polygon touches the box or lies in it.
fn meets(b: &Bbox, poly: &[P]) -> bool {
    (0..poly.len()).any(|i| {
        let (s, t) = (poly[i], poly[(i + 1) % poly.len()]);
        if s.x.min(t.x) > b.x1 || s.x.max(t.x) < b.x0 || s.y.min(t.y) > b.y1 || s.y.max(t.y) < b.y0 {
            return false;
        }
        // Their boxes meet, so they miss only if all corners are on one side.
        let side = |x: f64, y: f64| (t.x - s.x) * (y - s.y) - (t.y - s.y) * (x - s.x);
        let k = [side(b.x0, b.y0), side(b.x1, b.y0), side(b.x1, b.y1), side(b.x0, b.y1)];
        !(k.iter().all(|&v| v > 0.0) || k.iter().all(|&v| v < 0.0))
    })
}

impl Search {
    fn new(l: &Layout, opt: &ArrangeOptions, aim: &Aim, rng: &mut Rng) -> Search {
        let task = &l.task;
        let rooms = task.bodies.iter().map(|b| {
            let (a, c) = (turns(p(b.room[0], b.room[1])), turns(p(b.room[2], b.room[3])));
            [0, 1, 2, 3].map(|k| Bbox::of(&[a[k], c[k]]).grow(aim.margin / 2.0))
        }).collect();
        let end = |b: usize, t: usize| {
            // A fixed, flipped body still offers its terminals mirrored.
            let q = task.bodies[b].terminals[t].at;
            let flipped = task.bodies[b].fixed.is_some_and(|f| f.flipped);
            (b, turns(if flipped { p(-q.x, q.y) } else { q }))
        };
        let mut nets: Vec<Net> = task.groups.iter().enumerate().map(|(g, group)| Net {
            weight: group.weight,
            most: STRAIGHT * group.max_length,
            ends: task.bodies.iter().enumerate().flat_map(|(b, body)| {
                body.terminals.iter().enumerate().filter(|(_, t)| t.group == Some(g)).map(move |(t, _)| (b, t))
            }).map(|(b, t)| end(b, t)).collect(),
            counts_crossings: !task.has_solid_sheet(g) && !task.fills.iter().any(|f| f.0 == g),
        }).collect();
        let link = |ends: &[(usize, usize); 2], most| Net { weight: 2.0, most, ends: ends.iter().map(|&(b, t)| end(b, t)).collect(), counts_crossings: false };
        nets.extend(task.attract.iter().map(|q| link(q, f64::INFINITY)));
        nets.extend(task.ties.iter().map(|q| link(&q.ends, q.most)));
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
        let poses = task.bodies.iter().enumerate().map(|(i, b)| {
            let random = Pose { x: snap(board.x0 + rng.f() * w), y: snap(board.y0 + rng.f() * h), rot: 90.0 * rng.below(4) as f64, flipped: false };
            b.fixed.unwrap_or(aim.from.map_or(random, |f| f[i]))
        }).collect();
        let is_box = (poly_area(&task.space.boundary) - w * h).abs() < 1e-6 * w * h;
        let mut s = Search {
            rooms,
            fixed: task.bodies.iter().map(|b| b.fixed.is_some()).collect(),
            free: (0..task.bodies.len()).filter(|&i| task.bodies[i].fixed.is_none()).collect(),
            links: vec![Links::default(); nets.len()],
            nets,
            nets_of,
            board,
            odd_boundary: if is_box { None } else { Some(task.space.boundary.clone()) },
            barred,
            against: task.bodies.iter().map(|b| b.against).collect(),
            half_margin: aim.margin / 2.0,
            // Packing leaves no room to spare.
            extra: task.bodies.iter().map(|b| if aim.area_price.is_some() { 0.0 } else { aim.margin / 2.0 * (crowding(task, b) - 1.0) }).collect(),
            area_price: aim.area_price,
            warm: aim.from.is_some(),
            grid: opt.grid,
            crossing_cost: opt.crossing_cost,
            push: PUSH.0,
            pushes: PUSH,
            turn: vec![0; task.bodies.len()],
            now: vec![board; task.bodies.len()],
            poses,
            spare: vec![],
            points: vec![],
            old_poses: vec![],
            old_links: vec![],
        };
        (0..s.poses.len()).for_each(|i| s.settle(i));
        (0..s.nets.len()).for_each(|k| s.relink(k));
        s
    }

    fn relink(&mut self, k: usize) {
        self.points.clear();
        for (b, at) in &self.nets[k].ends {
            let q = &self.poses[*b];
            self.points.push(at[self.turn[*b]].add(p(q.x, q.y)));
        }
        spanning_tree(&self.points, &mut self.links[k].lines);
        self.links[k].around = Bbox::of(&self.points);
    }

    /// Brings what is kept about a body up to date with its pose.
    fn settle(&mut self, i: usize) {
        let q = &self.poses[i];
        self.turn[i] = quarter(q);
        let b = self.rooms[i][self.turn[i]];
        self.now[i] = Bbox { x0: b.x0 + q.x, x1: b.x1 + q.x, y0: b.y0 + q.y, y1: b.y1 + q.y };
    }

    fn room(&self, i: usize) -> Bbox {
        self.now[i]
    }

    /// How far a body overlaps others or leaves the space; 0 if it is fine.
    fn clash(&self, i: usize) -> f64 {
        let a = self.room(i);
        let hair = 1e-6;
        let mut t = 0.0;
        for j in (0..self.poses.len()).filter(|&j| j != i && self.poses[j].flipped == self.poses[i].flipped) {
            let b = self.room(j);
            let (dx, dy) = (a.x1.min(b.x1) - a.x0.max(b.x0), a.y1.min(b.y1) - a.y0.max(b.y0));
            if dx > hair && dy > hair {
                t += dx.min(dy) + 0.5;
            }
        }
        if !self.fixed[i] && self.area_price.is_none() {
            let o = &self.board;
            t += [o.x0 - a.x0, a.x1 - o.x1, o.y0 - a.y0, a.y1 - o.y1].iter().filter(|&&d| d > hair).map(|d| d + 0.5).sum::<f64>();
            if self.odd_boundary.as_ref().is_some_and(|o| !in_polygon(o, p(a.x0, a.y0)) || meets(&a, o)) {
                t += 5.0;
            }
        }
        if !self.fixed[i] {
            t += 5.0 * self.barred.iter().filter(|h| meets(&a, h) || in_polygon(h, p(a.x0, a.y0))).count() as f64;
        }
        t
    }

    /// How far others come into the extra room that two bodies want between them.
    fn squeeze(&self, i: usize) -> f64 {
        let a = self.room(i);
        (0..self.poses.len()).filter(|&j| j != i && self.poses[j].flipped == self.poses[i].flipped).map(|j| {
            let (b, more) = (self.room(j), self.extra[i] + self.extra[j]);
            let (dx, dy) = (a.x1.min(b.x1) - a.x0.max(b.x0), a.y1.min(b.y1) - a.y0.max(b.y0));
            (dx.min(dy) + more).clamp(0.0, more)
        }).sum()
    }

    /// The box all rooms share, without the margin around its outside.
    fn hull(&self) -> Bbox {
        let mut h = Bbox { x0: f64::MAX, y0: f64::MAX, x1: f64::MIN, y1: f64::MIN };
        for i in 0..self.poses.len() {
            let r = self.room(i);
            h = Bbox { x0: h.x0.min(r.x0), y0: h.y0.min(r.y0), x1: h.x1.max(r.x1), y1: h.y1.max(r.y1) };
        }
        h.grow(-self.half_margin)
    }

    /// How far the shared box outgrows the space, when packing.
    fn oversize(&self) -> f64 {
        if self.area_price.is_none() { 0.0 } else { self.excess(&self.hull()) }
    }
    fn excess(&self, h: &Bbox) -> f64 {
        let b = &self.board;
        (h.x1 - h.x0 - (b.x1 - b.x0) - 1e-6).max(0.0) + (h.y1 - h.y0 - (b.y1 - b.y0) - 1e-6).max(0.0)
    }

    /// Terms that depend on all bodies together.
    fn shared(&self) -> f64 {
        let packing = self.area_price.is_some();
        if !packing && self.against.iter().all(|a| a.is_none()) {
            return 0.0;
        }
        let outer = if packing { self.hull() } else { self.board };
        let mut e = 0.0;
        if let Some(price) = self.area_price {
            e += self.push * self.excess(&outer);
            e += price * (outer.x1 - outer.x0) * (outer.y1 - outer.y0);
        }
        for (i, a) in self.against.iter().enumerate() {
            if let Some(side) = a {
                e += 5.0 * side.distance(&self.room(i).grow(-self.half_margin), &outer).max(0.0);
            }
        }
        e
    }

    /// Whether nothing overlaps and every tie is kept.
    fn fits(&self, l: &Layout) -> bool {
        // Ties come last in the list of nets.
        let ties = self.nets.len() - l.task.ties.len()..self.nets.len();
        ties.into_iter().all(|k| self.length(k) <= self.nets[k].most) && self.free.iter().all(|&i| self.clash(i) <= 0.0) && self.oversize() <= 0.0
    }

    fn length(&self, k: usize) -> f64 {
        self.links[k].lines.iter().map(|(a, b)| a.dist(*b)).sum()
    }

    /// Everything that depends on these bodies and nets.
    fn energy(&self, bodies: &[usize], nets: &[usize]) -> f64 {
        let mut e: f64 = bodies.iter().map(|&b| self.push * self.clash(b) + SQUEEZE * self.squeeze(b)).sum();
        for &k in nets {
            let long = self.length(k);
            e += self.nets[k].weight * long + self.push * (long - self.nets[k].most).max(0.0);
            if !self.nets[k].counts_crossings {
                continue;
            }
            for m in 0..self.nets.len() {
                // Pairs with both nets in the list are counted once.
                if m == k || !self.nets[m].counts_crossings || (m < k && nets.contains(&m)) {
                    continue;
                }
                let n = crossings(&self.links[k], &self.links[m]);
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
        self.push = self.pushes.0 * (self.pushes.1 / self.pushes.0).powf(progress);
        let before = self.energy(&bodies, &nets) + self.shared();
        self.old_poses.clear();
        self.old_poses.extend(bodies.iter().map(|&b| (b, self.poses[b])));
        self.spare.extend(self.old_links.drain(..).map(|q| q.1));
        for &k in &nets {
            // The old links are set aside; `relink` writes into a spare list.
            let old = std::mem::replace(&mut self.links[k], self.spare.pop().unwrap_or_default());
            self.old_links.push((k, old));
        }
        if let Some(&j) = bodies.get(1) {
            let (a, b) = (self.poses[i], self.poses[j]);
            (self.poses[i].x, self.poses[i].y, self.poses[j].x, self.poses[j].y) = (b.x, b.y, a.x, a.y);
        } else if rng.f() < 0.25 {
            self.poses[i].rot = (self.poses[i].rot + 90.0 * (1 + rng.below(3)) as f64) % 360.0;
        } else {
            let size = (self.board.x1 - self.board.x0).max(self.board.y1 - self.board.y0);
            let span = if self.warm { 0.1 } else { 0.5 };
            let reach = 3.0 * self.grid + (1.0 - progress) * size * span;
            let mut step = |v: f64| ((v + (rng.f() * 2.0 - 1.0) * reach) / self.grid).round() * self.grid;
            let q = &mut self.poses[i];
            (q.x, q.y) = (step(q.x), step(q.y));
        }
        bodies.iter().for_each(|&b| self.settle(b));
        nets.iter().for_each(|&k| self.relink(k));
        self.energy(&bodies, &nets) + self.shared() - before
    }

    fn undo(&mut self) {
        while let Some((b, q)) = self.old_poses.pop() {
            self.poses[b] = q;
            self.settle(b);
        }
        while let Some((k, q)) = self.old_links.pop() {
            self.spare.push(std::mem::replace(&mut self.links[k], q));
        }
    }
}
