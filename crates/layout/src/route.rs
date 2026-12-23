//! Routing: shortest paths on a fine grid over all sheets that aren't solid. A group may
//! cut through another group's paths at a price; the group it cut is then
//! mended, and disputed spots become dearer each time.
use crate::fill::{grid_dims, FillMap};
use crate::model::{Item, Layout, Limits, Pair, Placed};
use crate::pair::{bumps, compare, Line, Match};
use maths::geom::{in_polygon, p, ring, Bbox, Shape, EPS, P};
use maths::graph::{DisjointSets, Graph, ShortestPath};
use std::collections::{HashMap, VecDeque};

#[derive(Clone, Copy, Debug)]
pub struct RouteOptions {
    pub grid: f64,
    /// Price of a joint, as a length of path.
    pub joint_cost: f64,
    /// Give up after this many routings per group, and 100 more.
    pub tries_per_group: usize,
    /// Extra price of path that isn't beside its partner, per length.
    pub loose_cost: f64,
    /// Price of turning by 45 degrees, as a length of path; sharper turns cost
    /// more. Only finished links are made tidy this way, as it is slow.
    pub corner_cost: f64,
}
impl Default for RouteOptions {
    fn default() -> Self {
        RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 14, loose_cost: 1.5, corner_cost: 0.5 }
    }
}

/// What a turn costs, by how many times 45 degrees it is. Turning back is not allowed.
const TURN: [f64; 4] = [0.0, 1.0, 2.0, 4.0];

/// How often finished links are made tidy, as each may make room for others.
const TIDY_ROUNDS: usize = 2;

/// How often other links make way for what a fill can't link by itself.
const POUR_ROUNDS: usize = 4;

/// How often a pair that breaks its limits is pulled together again.
const PAIR_ROUNDS: usize = 6;

struct PathOn {
    sheet: usize,
    shape: Shape,
}
/// Links that are made and removed together.
#[derive(Default)]
struct Routed {
    paths: Vec<PathOn>,
    joints: Vec<P>,
    /// Came along with a body.
    brought: bool,
}
impl Routed {
    fn meets(&self, o: &Routed, l: &Limits) -> bool {
        let joint = |v: P| Shape::disc(v, l.joint_radius);
        let near = |a: &Shape, b: &Shape| a.bbox().gap(&b.bbox()) <= EPS && a.gap(b) <= EPS;
        self.paths.iter().any(|a| o.paths.iter().any(|b| a.sheet == b.sheet && near(&a.shape, &b.shape)) || o.joints.iter().any(|&v| near(&a.shape, &joint(v))))
            || self.joints.iter().any(|&v| o.paths.iter().any(|b| near(&b.shape, &joint(v))) || o.joints.iter().any(|&w| near(&joint(v), &joint(w))))
    }

    fn copy(&self) -> Routed {
        Routed { paths: self.paths.iter().map(|t| PathOn { sheet: t.sheet, shape: t.shape.clone() }).collect(), joints: self.joints.clone(), brought: self.brought }
    }

    fn length(&self) -> f64 {
        self.paths.iter().flat_map(|q| q.shape.core.windows(2)).map(|w| w[0].dist(w[1])).sum()
    }

    /// The turns in all paths, in units of one turn by 45 degrees.
    fn turns(&self) -> f64 {
        self.paths.iter().flat_map(|q| q.shape.core.windows(3)).map(|w| {
            let angle = |a: P, b: P| (b.y - a.y).atan2(b.x - a.x);
            let d = (angle(w[1], w[2]) - angle(w[0], w[1])).abs() / std::f64::consts::FRAC_PI_4;
            TURN[(d.min(8.0 - d).round() as usize).min(3)]
        }).sum()
    }

    fn touches(&self, t: &Placed, l: &Limits) -> bool {
        self.paths.iter().any(|a| t.on(a.sheet) && a.shape.gap(&t.shape) <= EPS)
            || self.joints.iter().any(|&v| Shape::disc(v, l.joint_radius).gap(&t.shape) <= EPS)
    }

    /// Whether two groups' links break a limit between them.
    fn conflicts(&self, o: &Routed, r: &Limits) -> bool {
        let vt = r.joint_path_gap.max(r.gap);
        let vv = r.gap.max(2.0 * (r.joint_hole_radius - r.joint_radius) + r.hole_gap);
        let joint = |v: P| Shape::disc(v, r.joint_radius);
        self.paths.iter().any(|a| {
            o.paths.iter().any(|b| a.sheet == b.sheet && a.shape.bbox().gap(&b.shape.bbox()) < r.gap && a.shape.gap(&b.shape) < r.gap - 1e-6)
                || o.joints.iter().any(|&v| a.shape.gap(&joint(v)) < vt - 1e-6)
        }) || self.joints.iter().any(|&a| {
            o.paths.iter().any(|b| b.shape.gap(&joint(a)) < vt - 1e-6) || o.joints.iter().any(|&v| joint(a).gap(&joint(v)) < vv - 1e-6)
        })
    }
}

/// Splits the links that bodies bring along into pieces that hang together
/// without the help of a terminal, group by group.
fn pieces(l: &Layout) -> Vec<Vec<Routed>> {
    let lim = &l.task.limits;
    let mut out: Vec<Vec<Routed>> = l.task.groups.iter().map(|_| vec![]).collect();
    for (body, pose) in l.task.bodies.iter().zip(&l.poses) {
        let Some(pose) = pose else { continue };
        let links: Vec<(usize, Option<usize>, Shape, Item)> = body.links.iter().filter_map(|i| match i.posed(pose) {
            Item::Path { group, sheet, width, points } => Some((group, Some(sheet), Shape::path(&points, width), i.posed(pose))),
            Item::Joint { group, at } => Some((group, None, Shape::disc(at, lim.joint_radius), i.posed(pose))),
            _ => None,
        }).collect();
        let mut sets = DisjointSets::new(links.len());
        for (i, a) in links.iter().enumerate() {
            for (j, b) in links[..i].iter().enumerate() {
                if a.0 == b.0 && (a.1.is_none() || b.1.is_none() || a.1 == b.1) && a.2.gap(&b.2) <= EPS {
                    sets.join(i, j);
                }
            }
        }
        let mut place: HashMap<usize, usize> = HashMap::new();
        for (i, (group, _, shape, item)) in links.into_iter().enumerate() {
            let k = *place.entry(sets.root(i)).or_insert_with(|| {
                out[group].push(Routed { brought: true, ..Default::default() });
                out[group].len() - 1
            });
            match item {
                Item::Path { sheet, .. } => out[group][k].paths.push(PathOn { sheet, shape }),
                Item::Joint { at, .. } => out[group][k].joints.push(at),
                _ => unreachable!(),
            }
        }
    }
    out
}

/// Where a group's paths may go, given everything that can't be moved.
struct Allowed {
    path: Vec<bool>,
    /// The same for the full width only, if the group's paths may have necks.
    wide: Vec<bool>,
    /// Where they may.
    zone: Vec<bool>,
    joint: Vec<bool>,
}

/// How many links bar each spot: for paths of one width, or for joints.
struct Taken {
    /// One per width in use.
    path: Vec<Vec<u16>>,
    joint: Vec<u16>,
}

/// How good a pair's links are; lower is better.
#[derive(Clone, Copy, PartialEq, PartialOrd)]
struct Price {
    /// By how much they break the pair's limits.
    broken: f64,
    cost: f64,
    /// Largest difference in length.
    skew: f64,
}

/// A piece of a group's fill: its spots on the grid, and which of the group's
/// terminals (body, terminal) it touches.
struct Area {
    cells: Vec<usize>,
    touches: Vec<(usize, usize)>,
}

struct Run<'a, S> {
    l: &'a Layout,
    opt: RouteOptions,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    /// Sheets that carry paths, as indices into the space's sheets.
    sheets: Vec<usize>,
    terminals: Vec<Placed>,
    width: Vec<f64>,
    /// Distance from each grid point to the nearest edge; below 0 outside.
    rim: Vec<f64>,
    allowed: Vec<Allowed>,
    /// The links in place, for each group.
    pieces: Vec<Vec<Routed>>,
    /// Ways out for the groups that go on outside the space.
    exits: Vec<Routed>,
    /// The widths in use, and which one each group has.
    widths: Vec<f64>,
    width_of: Vec<usize>,
    /// The same for the width of its necks.
    neck_of: Vec<usize>,
    /// Kept up to date with all links except those of the group being routed.
    taken: Taken,
    history: Vec<f32>,
    /// Spots right beside the partner of the group being routed; empty if there is none.
    beside: Vec<bool>,
    /// What path that isn't beside costs extra at present.
    loose: f64,
    /// Groups that a fill links in the end. Until then, each of their terminals
    /// only needs a free way to a spot for a joint.
    poured: Vec<bool>,
    /// The fill of the group being linked, if it is there already.
    areas: Vec<Area>,
    /// Terminals, by place in the list, that a piece of fill holds by one bridge only,
    /// each with the sheet, and the spots of that piece beyond the gap around it.
    thin: Vec<(usize, usize, Vec<usize>)>,
    finder: S,
}

impl<'a, S: ShortestPath> Run<'a, S> {
    /// Starts with some links in place, to work on the groups that `routes` picks.
    fn new(l: &'a Layout, opt: RouteOptions, pieces: Vec<Vec<Routed>>, routes: impl Fn(usize) -> bool) -> Self {
        let task = &l.task;
        let bb = Bbox::of(&task.space.boundary);
        let (nx, ny) = grid_dims(&bb, opt.grid);
        let sheets: Vec<usize> = (0..task.space.sheets.len()).filter(|&s| task.space.sheets[s].solid.is_none()).collect();
        let n = nx * ny * sheets.len();
        let width = task.groups.iter().map(|g| sheets.iter().map(|&s| g.min_width[s]).fold(g.width, f64::max)).collect();
        let width: Vec<f64> = width;
        let necks: Vec<f64> = task.groups.iter().zip(&width).map(|(g, w)| g.neck.map_or(*w, |n| n.width.min(*w))).collect();
        let mut widths = [&width[..], &necks[..]].concat();
        widths.sort_by(f64::total_cmp);
        widths.dedup();
        let class = |v: &[f64]| v.iter().map(|w| widths.iter().position(|q| q == w).unwrap()).collect();
        let (width_of, neck_of) = (class(&width), class(&necks));
        let taken = Taken { path: vec![vec![0; n]; widths.len()], joint: vec![0; nx * ny] };
        let mut r = Run {
            l, opt, x0: bb.x0, y0: bb.y0, nx, ny, sheets, terminals: l.placed(), width,
            rim: vec![], allowed: vec![], pieces, exits: task.groups.iter().map(|_| Routed::default()).collect(),
            widths, width_of, neck_of, taken, history: vec![0.0; n], beside: vec![], loose: 0.0,
            poured: (0..task.groups.len()).map(|g| task.fills.iter().any(|f| f.0 == g) && !task.has_solid_sheet(g)).collect(), areas: vec![], thin: vec![], finder: S::default(),
        };
        let rings: Vec<Shape> = std::iter::once(&task.space.boundary).chain(&task.space.holes).map(|q| ring(q)).collect();
        r.rim = (0..nx * ny).map(|k| {
            let q = r.at(k);
            let on = in_polygon(&task.space.boundary, q) && !task.space.holes.iter().any(|c| in_polygon(c, q));
            if on { rings.iter().map(|s| s.dist_pt(q)).fold(f64::MAX, f64::min) } else { -1.0 }
        }).collect();
        let mut ends = vec![0; task.groups.len()];
        r.terminals.iter().filter_map(|t| t.group).for_each(|g| ends[g] += 1);
        // A group with nothing to link never asks where it may go.
        r.allowed = (0..task.groups.len()).map(|k| if !routes(k) || ends[k] == 0 || ends[k] == 1 && !task.exits.contains(&k) && !task.later.contains(&k) { Allowed { path: vec![], wide: vec![], zone: vec![], joint: vec![] } } else { r.allowed_for(k) }).collect();
        for g in 0..task.groups.len() {
            r.mark(g, 1);
        }
        r
    }

    fn cells(&self) -> usize {
        self.nx * self.ny
    }
    fn at(&self, k: usize) -> P {
        let k = k % self.cells();
        p(self.x0 + (k % self.nx) as f64 * self.opt.grid, self.y0 + (k / self.nx) as f64 * self.opt.grid)
    }
    /// A diagonal step passes slightly closer to a corner than its two ends.
    fn slack(&self, d: f64) -> f64 {
        d + self.opt.grid * self.opt.grid / (4.0 * d.max(self.opt.grid)) + 1e-4
    }

    /// Calls `f` for each grid point closer than `d` to the shape.
    fn near(&self, s: &Shape, d: f64, mut f: impl FnMut(usize)) {
        // Segment by segment, as the box around a long path is mostly empty.
        if !s.closed && s.core.len() > 2 {
            for w in s.core.windows(2) {
                self.near(&Shape { core: w.to_vec(), closed: false, r: s.r }, d, &mut f as &mut dyn FnMut(usize));
            }
            return;
        }
        let b = s.bbox().grow(d.max(0.0));
        let g = self.opt.grid;
        let lo = |v: f64| (v / g).floor().max(0.0) as usize;
        for j in lo(b.y0 - self.y0)..self.ny.min(lo(b.y1 - self.y0) + 2) {
            for i in lo(b.x0 - self.x0)..self.nx.min(lo(b.x1 - self.x0) + 2) {
                let k = j * self.nx + i;
                if s.dist_pt(self.at(k)) < d {
                    f(k);
                }
            }
        }
    }

    fn allowed_for(&self, group: usize) -> Allowed {
        let mut a = self.allowed_at(group, self.width[group]);
        if let Some(neck) = self.l.task.groups[group].neck.filter(|_| self.neck_of[group] != self.width_of[group]) {
            let narrow = self.allowed_at(group, self.widths[self.neck_of[group]]).path;
            a.zone = vec![false; narrow.len()];
            for t in self.terminals.iter().filter(|t| t.group == Some(group)) {
                for (l, _) in self.sheets.iter().enumerate().filter(|(_, s)| t.on(**s)) {
                    // What lies between two spots may be a little farther out.
                    self.near(&t.shape, neck.reach - self.opt.grid, |k| a.zone[l * self.cells() + k] = true);
                }
            }
            a.wide = a.path;
            a.path = (0..narrow.len()).map(|k| if a.zone[k] { narrow[k] } else { a.wide[k] }).collect();
        }
        a
    }

    /// Whether others bar a group's path from a spot.
    fn is_taken(&self, group: usize, k: usize) -> bool {
        let neck = self.allowed[group].zone.get(k) == Some(&true);
        self.taken.path[if neck { self.neck_of[group] } else { self.width_of[group] }][k] > 0
    }

    fn allowed_at(&self, group: usize, width: f64) -> Allowed {
        let r = &self.l.task.limits;
        let (half, joint_r, cells) = (width / 2.0, r.joint_radius, self.cells());
        let mut a = Allowed { wide: vec![], zone: vec![], path: vec![true; cells * self.sheets.len()], joint: vec![true; cells] };
        for (k, &d) in self.rim.iter().enumerate() {
            if d < self.slack(r.edge_gap + half) {
                (0..self.sheets.len()).for_each(|l| a.path[l * cells + k] = false);
            }
            a.joint[k] = d >= r.edge_gap + joint_r + 1e-4;
        }
        for t in &self.terminals {
            let same = t.group == Some(group);
            if !same {
                for (l, &sheet) in self.sheets.iter().enumerate() {
                    if t.on(sheet) {
                        self.near(&t.shape, self.slack(half + r.gap), |k| a.path[l * cells + k] = false);
                    }
                }
            }
            // Joints stay off terminals, even those of their own group.
            let gap = if same { self.opt.grid / 2.0 } else { r.gap };
            self.near(&t.shape, joint_r + gap + 1e-4, |k| a.joint[k] = false);
            if t.hole_radius > 0.0 {
                let hole = Shape::disc(t.at, t.hole_radius);
                self.near(&hole, r.joint_hole_radius + r.hole_gap + 1e-4, |k| a.joint[k] = false);
            }
        }
        for it in self.l.items.values() {
            if let Item::Block { region, sheets, blocks } = it {
                let s = Shape::polygon(region);
                if blocks.paths {
                    for (l, sheet) in self.sheets.iter().enumerate() {
                        if sheets.contains(sheet) {
                            self.near(&s, self.slack(half), |k| a.path[l * cells + k] = false);
                        }
                    }
                }
                if blocks.paths || blocks.joints {
                    self.near(&s, joint_r + 1e-4, |k| a.joint[k] = false);
                }
            }
        }
        a
    }

    /// Adds (1) or takes away (-1) what a group's links bar for others.
    fn mark(&mut self, group: usize, by: i16) {
        let mut t = std::mem::replace(&mut self.taken, Taken { path: vec![], joint: vec![] });
        self.links(group).for_each(|o| self.mark_one(&mut t, o, by));
        self.taken = t;
    }

    fn mark_one(&self, taken: &mut Taken, o: &Routed, by: i16) {
        let r = &self.l.task.limits;
        let cells = self.cells();
        let joint_r = r.joint_radius;
        let vt = r.joint_path_gap.max(r.gap);
        let add = |n: &mut u16| *n = n.wrapping_add_signed(by);
        for t in &o.paths {
            let l = self.sheets.iter().position(|&q| q == t.sheet).unwrap();
            for (w, path) in self.widths.iter().zip(&mut taken.path) {
                self.near(&t.shape, self.slack(w / 2.0 + r.gap), |k| add(&mut path[l * cells + k]));
            }
            self.near(&t.shape, joint_r + vt + 1e-4, |k| add(&mut taken.joint[k]));
        }
        for &v in &o.joints {
            let s = Shape::disc(v, joint_r);
            for (w, path) in self.widths.iter().zip(&mut taken.path) {
                self.near(&s, self.slack(w / 2.0 + vt), |k| (0..self.sheets.len()).for_each(|l| add(&mut path[l * cells + k])));
            }
            let need = (joint_r + r.gap).max(2.0 * r.joint_hole_radius + r.hole_gap - joint_r);
            self.near(&s, need + 1e-4, |k| add(&mut taken.joint[k]));
        }
    }

    /// All links of a group, and its way out.
    fn links(&self, group: usize) -> impl Iterator<Item = &Routed> {
        self.pieces[group].iter().chain([&self.exits[group]])
    }

    /// Removes whatever breaks a limit against this group's links, and returns
    /// the groups that lost something. The rest of their links stay.
    fn cut_by(&mut self, group: usize) -> Vec<usize> {
        let r = &self.l.task.limits;
        let mut taken = std::mem::replace(&mut self.taken, Taken { path: vec![], joint: vec![] });
        let mut cut = vec![];
        for n in (0..self.pieces.len()).filter(|&n| n != group) {
            let mut gone = vec![];
            let mut k = 0;
            while k < self.pieces[n].len() {
                if self.links(group).any(|m| m.conflicts(&self.pieces[n][k], r)) {
                    gone.push(self.pieces[n].remove(k));
                } else {
                    k += 1;
                }
            }
            if self.links(group).any(|m| m.conflicts(&self.exits[n], r)) {
                gone.push(std::mem::take(&mut self.exits[n]));
            }
            if !gone.is_empty() {
                gone.iter().for_each(|o| self.mark_one(&mut taken, o, -1));
                cut.push(n);
            }
        }
        self.taken = taken;
        cut
    }

    /// Grid points on a piece.
    fn cells_on(&self, o: &Routed, group: usize) -> Vec<usize> {
        let mut v = vec![];
        for t in &o.paths {
            let l = self.sheets.iter().position(|&q| q == t.sheet).unwrap();
            // Near the middle, as a path that starts at its rim would stick out.
            let line = Shape { r: 0.0, ..t.shape.clone() };
            self.near(&line, (t.shape.r - self.opt.grid / 5.0).min(0.6 * self.opt.grid), |k| v.push(l * self.cells() + k));
        }
        for &j in &o.joints {
            self.near(&Shape::disc(j, 0.0), self.opt.grid * 0.71, |k| v.extend((0..self.sheets.len()).map(|l| l * self.cells() + k)));
        }
        v.retain(|&k| self.allowed[group].path[k]);
        v
    }

    fn cells_of(&self, t: &Placed, group: usize) -> Vec<usize> {
        let mut v = vec![];
        for (l, &sheet) in self.sheets.iter().enumerate() {
            if t.on(sheet) {
                // Well inside, so that the end of the path is firmly on it.
                self.near(&t.shape, -self.opt.grid / 2.0, |k| v.push(l * self.cells() + k));
            }
        }
        v.retain(|&k| self.allowed[group].path[k]);
        v
    }

    /// Cheapest path from any start to any goal. With `to_solid`, any spot
    /// where a new joint reaches the solid sheet counts too; the flag says so.
    #[allow(clippy::too_many_arguments)]
    fn search(&mut self, group: usize, starts: &[usize], goals: &[bool], goal_box: Option<Bbox>, to_solid: bool, own_joints: &[bool], price: f32) -> Option<(Vec<usize>, bool)> {
        let cells = self.cells();
        let g = Sheets {
            cells,
            nl: self.sheets.len(),
            nx: self.nx,
            ny: self.ny,
            origin: (self.x0, self.y0),
            step: self.opt.grid,
            joint_cost: (self.opt.joint_cost / self.opt.grid) as f32,
            price,
            allowed: &self.allowed[group],
            taken: &self.taken.path[self.width_of[group]],
            taken_neck: &self.taken.path[self.neck_of[group]],
            zone: &self.allowed[group].zone,
            taken_joint: &self.taken.joint,
            history: &self.history,
            own_joints,
            goals,
            goal_box,
            strict: price == f32::INFINITY,
            beside: &self.beside,
            loose: self.loose as f32,
            to_solid,
        };
        let mut path = if g.strict && self.opt.corner_cost > 0.0 {
            let t = Turns { sheets: g, corner: (self.opt.corner_cost / self.opt.grid) as f32 };
            let starts: Vec<usize> = starts.iter().map(|s| s * WAYS + ANY).collect();
            let (path, _) = self.finder.find(&t, &starts)?;
            path.into_iter().map(|n| n / WAYS).collect()
        } else {
            self.finder.find(&g, starts)?.0
        };
        let new_joint = *path.last().unwrap() == cells * self.sheets.len();
        if new_joint {
            path.pop();
        }
        Some((path, new_joint))
    }

    /// Which spots of a path on one sheet it can only pass as a neck. A neck
    /// goes on to the end of the path if it starts out near there. Empty if
    /// the group has no necks.
    fn necks(&self, group: usize, path: &[usize]) -> Vec<bool> {
        let a = &self.allowed[group];
        if a.zone.is_empty() {
            return vec![];
        }
        let tight = |k: &usize| !a.wide[*k] || self.taken.path[self.width_of[group]][*k] > 0;
        let mut out = vec![false; path.len()];
        let mut i = 0;
        while i < path.len() {
            let end = (i..path.len()).find(|&k| a.zone[path[k]] != a.zone[path[i]]).unwrap_or(path.len());
            if a.zone[path[i]] {
                let hits: Vec<usize> = (i..end).filter(|&k| tight(&path[k])).collect();
                if let (Some(&first), Some(&last)) = (hits.first(), hits.last()) {
                    let first = if i == 0 { 0 } else { first };
                    let last = if end == path.len() { end - 1 } else { last };
                    out[first..=last].fill(true);
                }
            }
            i = end;
        }
        out
    }

    /// Turns a path over the grid into links.
    fn drawn(&self, group: usize, path: &[usize], new_joint: bool) -> Routed {
        let mut out = Routed::default();
        let cells = self.cells();
        let mut i = 0;
        while i < path.len() {
            let l = path[i] / cells;
            let mut j = i;
            while j + 1 < path.len() && path[j + 1] / cells == l {
                j += 1;
            }
            if j > i {
                let neck = self.necks(group, &path[i..=j]);
                let mut from = i;
                while from < j {
                    // As far as the width stays the same.
                    let slim = |k: usize| neck.get(k - i).is_some_and(|n| *n) || neck.get(k + 1 - i).is_some_and(|n| *n);
                    let to = (from + 1..j).find(|&k| slim(k) != slim(from)).unwrap_or(j);
                    let mut pts = vec![path[from]];
                    for k in from + 1..to {
                        let d = |a: usize, b: usize| b as i64 - a as i64;
                        if d(path[k - 1], path[k]) != d(path[k], path[k + 1]) {
                            pts.push(path[k]);
                        }
                    }
                    pts.push(path[to]);
                    let pts: Vec<P> = pts.iter().map(|&k| self.at(k)).collect();
                    let width = if slim(from) { self.widths[self.neck_of[group]] } else { self.width[group] };
                    out.paths.push(PathOn { sheet: self.sheets[l], shape: Shape::path(&pts, width) });
                    from = to;
                }
            }
            if j + 1 < path.len() {
                out.joints.push(self.at(path[j]));
            }
            i = j + 1;
        }
        if new_joint {
            out.joints.push(self.at(*path.last().unwrap()));
        }
        out
    }

    fn route_group(&mut self, group: usize, price: f32) -> Result<(), RouteError> {
        self.mark(group, -1);
        let done = self.link(group, price);
        self.mark(group, 1);
        done
    }

    /// Marks the spots where a path would run beside the group's partner.
    fn see_partner(&mut self, group: usize) {
        self.beside.clear();
        let Some(pair) = self.l.task.pairs.iter().find(|q| q.groups.contains(&group)) else { return };
        let other = pair.groups[(pair.groups[0] == group) as usize];
        if self.pieces[other].iter().all(|o| o.paths.is_empty()) {
            return;
        }
        let (cells, half) = (self.cells(), self.width[group] / 2.0);
        let mut v = vec![false; cells * self.sheets.len()];
        for (reach, on) in [(half + pair.gap * 1.25, true), (half + pair.gap - 1e-3, false)] {
            for t in self.pieces[other].iter().flat_map(|o| &o.paths) {
                let l = self.sheets.iter().position(|&q| q == t.sheet).unwrap();
                self.near(&t.shape, reach, |k| v[l * cells + k] = on);
            }
        }
        self.beside = v;
    }

    fn link(&mut self, group: usize, price: f32) -> Result<(), RouteError> {
        self.exits[group] = Routed::default();
        self.see_partner(group);
        let later = self.l.task.later.contains(&group) || self.poured[group];
        let has_solid = self.l.task.has_solid_sheet(group) || later;
        let terms: Vec<Placed> = self.terminals.iter().filter(|t| t.group == Some(group)).cloned().collect();
        let leaves = self.l.task.exits.contains(&group) && !has_solid;
        if terms.is_empty() || terms.len() < 2 && !leaves && !later {
            return Ok(());
        }
        let (cells, nl) = (self.cells(), self.sheets.len());
        let mut own_joints = vec![false; cells];
        // What hangs together already counts as one end.
        let lim = &self.l.task.limits;
        let mut pieces = std::mem::take(&mut self.pieces[group]);
        let nt = terms.len();
        let areas = if self.poured[group] || !self.l.task.fills.iter().any(|f| f.0 == group) { &[][..] } else { &self.areas[..] };
        let na = nt + pieces.len();
        let mut sets = DisjointSets::new(na + areas.len());
        for (k, a) in areas.iter().enumerate() {
            (0..nt).filter(|&i| a.touches.contains(&(terms[i].body, terms[i].terminal))).for_each(|i| sets.join(na + k, i));
        }
        for (k, o) in pieces.iter().enumerate() {
            (0..nt).filter(|&i| o.touches(&terms[i], lim)).for_each(|i| sets.join(nt + k, i));
            (0..k).filter(|&j| o.meets(&pieces[j], lim)).for_each(|j| sets.join(nt + k, nt + j));
        }
        let mut first = vec![];
        let mut ends: Vec<Vec<usize>> = vec![];
        let mut through: Vec<bool> = vec![];
        let mut end_of = vec![usize::MAX; na + areas.len()];
        for i in 0..nt {
            let r = sets.root(i);
            if end_of[r] == usize::MAX {
                end_of[r] = ends.len();
                first.push(i);
                ends.push(vec![]);
                through.push(false);
            }
            let c = self.cells_of(&terms[i], group);
            ends[end_of[r]].extend(c);
            through[end_of[r]] |= terms[i].sheet.is_none();
        }
        for (k, a) in areas.iter().enumerate() {
            if let Some(end) = ends.get_mut(end_of[sets.root(na + k)]) {
                end.extend(a.cells.iter().filter(|&&c| self.allowed[group].path[c]));
            }
        }
        let owner: Vec<usize> = (0..pieces.len()).map(|k| end_of[sets.root(nt + k)]).collect();
        let mut n = 0;
        // Pieces that reach no terminal are left over from something removed.
        pieces.retain(|_| {
            n += 1;
            owner[n - 1] != usize::MAX
        });
        for (o, e) in pieces.iter().zip(owner.into_iter().filter(|&e| e != usize::MAX)) {
            for &v in &o.joints {
                self.near(&Shape::disc(v, lim.joint_hole_radius), lim.joint_hole_radius + lim.hole_gap + 1e-4, |k| own_joints[k] = true);
            }
            ends[e].extend(self.cells_on(o, group));
            through[e] |= !o.joints.is_empty();
        }
        self.pieces[group] = pieces;
        let stuck = |e: usize| RouteError::Unreachable { group, body: terms[first[e]].body, terminal: terms[first[e]].terminal };
        if let Some(i) = ends.iter().position(|c| c.is_empty()) {
            return Err(stuck(i));
        }
        let mut in_tree = vec![false; cells * nl];
        let mut tree: Vec<usize> = vec![];
        let mut left: Vec<usize> = vec![];
        for i in 0..ends.len() {
            // A solid sheet already reaches everything that passes through it.
            if if has_solid { through[i] } else { i == 0 } {
                tree.extend(&ends[i]);
            } else {
                left.push(i);
            }
        }
        for &k in &tree {
            in_tree[k] = true;
        }
        let limit = self.l.task.limits.edge_gap + self.width[group] / 2.0 + 2.0 * self.opt.grid;
        let at_rim: Vec<bool> = if leaves || later { (0..cells * nl).map(|k| self.rim[k % cells] < limit).collect() } else { vec![] };
        if self.l.task.later.contains(&group) {
            in_tree.iter_mut().zip(&at_rim).for_each(|(t, r)| *t |= r);
        }
        while !left.is_empty() {
            let (path, new_joint, done);
            if has_solid {
                let i = left.pop().unwrap();
                let found = self.search(group, &ends[i], &in_tree, None, true, &own_joints, price);
                (path, new_joint) = found.ok_or(stuck(i))?;
                done = i;
            } else {
                let mut goals = vec![false; cells * nl];
                let mut pts = vec![];
                for &i in &left {
                    for &k in &ends[i] {
                        goals[k] = true;
                        pts.push(self.at(k));
                    }
                }
                let found = self.search(group, &tree, &goals, Some(Bbox::of(&pts)), false, &own_joints, price);
                (path, new_joint) = found.ok_or(stuck(left[0]))?;
                let last = *path.last().unwrap();
                done = *left.iter().find(|&&i| ends[i].contains(&last)).unwrap();
                left.retain(|&i| i != done);
            }
            for &k in &path {
                if price.is_finite() && self.is_taken(group, k) {
                    self.history[k] += price * 0.5;
                }
            }
            let made = self.drawn(group, &path, new_joint);
            let mut grown = path;
            grown.extend(&ends[done]);
            let r = &self.l.task.limits;
            for &v in &made.joints {
                let mut c0 = None;
                self.near(&Shape::disc(v, 0.0), self.opt.grid * 0.1, |k| c0 = Some(k));
                grown.extend((0..nl).map(|l| l * cells + c0.unwrap()));
                let hole = Shape::disc(v, r.joint_hole_radius);
                self.near(&hole, r.joint_hole_radius + r.hole_gap + 1e-4, |k| own_joints[k] = true);
            }
            self.pieces[group].push(made);
            for k in grown {
                if !in_tree[k] {
                    in_tree[k] = true;
                    tree.push(k);
                }
            }
        }
        if later {
            // Only the room for these links is needed, not the links.
            for q in std::mem::take(&mut self.pieces[group]) {
                self.exits[group].paths.extend(q.paths);
                self.exits[group].joints.extend(q.joints);
            }
        }
        if leaves {
            let (path, _) = self.search(group, &tree, &at_rim, None, false, &own_joints, price).ok_or(stuck(0))?;
            for &k in &path {
                if price.is_finite() && self.is_taken(group, k) {
                    self.history[k] += price * 0.5;
                }
            }
            self.exits[group] = self.drawn(group, &path, false);
        }
        Ok(())
    }

    /// Works out the fill of a group around all links in the layout, so that
    /// the group's own links only have to join what the fill leaves apart.
    fn see_fill(&mut self, group: usize) {
        let (l, cells) = (self.l, self.cells());
        self.poured[group] = false;
        self.areas = vec![];
        self.thin = vec![];
        for &(_, sheet) in l.task.fills.iter().filter(|f| f.0 == group) {
            let Some(n) = self.sheets.iter().position(|&s| s == sheet) else { continue };
            let m = FillMap::cautious(l, group, sheet, None, self.opt.grid / 2.0);
            let mut place: HashMap<u32, usize> = HashMap::new();
            let mut new: Vec<Area> = vec![];
            let mut area = |k: u32, new: &mut Vec<Area>| *place.entry(k).or_insert_with(|| {
                new.push(Area { cells: vec![], touches: vec![] });
                new.len() - 1
            });
            for t in self.terminals.iter().filter(|t| t.group == Some(group) && t.on(sheet)) {
                for k in m.joined_to(&t.shape, t.at, t.hole_radius) {
                    let a = area(k, &mut new);
                    new[a].touches.push((t.body, t.terminal));
                }
            }
            for c in 0..cells {
                let k = m.piece_at(self.at(c));
                if k > 0 {
                    let a = area(k, &mut new);
                    new[a].cells.push(n * cells + c);
                }
            }
            for (i, t) in self.terminals.iter().enumerate().filter(|(_, t)| t.group == Some(group) && t.hole_radius > 0.0 && t.on(sheet)) {
                let gap = m.gap();
                for piece in m.weak(&t.shape, t.at) {
                    let mut beyond = vec![];
                    self.near(&t.shape, gap + 10.0 * self.opt.grid, |k| {
                        if m.piece_at(self.at(k)) == piece && t.shape.dist_pt(self.at(k)) > gap + self.width[group] / 2.0 {
                            beyond.push(n * cells + k);
                        }
                    });
                    self.thin.push((i, n, beyond));
                }
            }
            self.areas.extend(new);
        }
    }

    /// Gives terminals that a fill holds by a single bridge a path of their own
    /// into it. Returns whether one fits for each of them.
    fn strengthen(&mut self, group: usize, price: f32) -> bool {
        self.mark(group, -1);
        let mut all = true;
        for (i, sheet, beyond) in std::mem::take(&mut self.thin) {
            let on_sheet = |k: &usize| k / self.cells() == sheet;
            let starts: Vec<usize> = self.cells_of(&self.terminals[i], group).into_iter().filter(on_sheet).collect();
            let mut goals = vec![false; self.cells() * self.sheets.len()];
            beyond.iter().for_each(|&k| goals[k] = true);
            // It has to stay on this sheet, so no joints.
            let no_joints = vec![true; self.cells()];
            match self.search(group, &starts, &goals, None, false, &no_joints, price) {
                Some((path, _)) => {
                    let made = self.drawn(group, &path, false);
                    self.pieces[group].push(made);
                }
                None => all = false,
            }
        }
        self.mark(group, 1);
        all
    }

    /// Links what a fill leaves apart, and moves others out of the way.
    fn make_way(&mut self, group: usize) -> Result<(), RouteError> {
        let n = self.pieces.len();
        self.see_fill(group);
        self.route_group(group, 5.0)?;
        self.strengthen(group, 5.0);
        let cut = self.cut_by(group);
        self.settle(cut.into(), n, 100)?;
        if self.l.task.pairs.iter().any(|q| self.price_of(q).broken > 0.0) {
            self.pull_pairs(n);
        }
        Ok(())
    }

    fn run(&mut self) -> Result<usize, RouteError> {
        let todo: Vec<usize> = (0..self.l.task.groups.len()).filter(|&k| !self.allowed[k].path.is_empty()).collect();
        let n = todo.len();
        let mut order: Vec<(f64, usize)> = todo.into_iter().map(|k| {
            let at: Vec<P> = self.terminals.iter().filter(|q| q.group == Some(k)).map(|q| q.at).collect();
            let b = Bbox::of(&at);
            (if at.len() < 2 { 0.0 } else { b.x1 - b.x0 + b.y1 - b.y0 }, k)
        }).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut queue: VecDeque<usize> = order.into_iter().map(|q| q.1).collect();
        // The second of a pair follows right after the first.
        for q in &self.l.task.pairs {
            let at = |v: &VecDeque<usize>, g| v.iter().position(|&k| k == g);
            if let (Some(i), Some(j)) = (at(&queue, q.groups[0]), at(&queue, q.groups[1])) {
                let g = queue.remove(i.max(j)).unwrap();
                queue.insert(i.min(j) + 1, g);
            }
        }
        // What isn't settled by then goes round in circles, as a rule.
        let mut done = self.settle(queue, n, 100 + n * self.opt.tries_per_group)?;
        done += self.pull_pairs(n);
        for _ in 0..TIDY_ROUNDS {
            // Those that must be short have the first choice.
            let mut order: Vec<usize> = (0..self.pieces.len()).filter(|g| !self.l.task.pairs.iter().any(|q| q.groups.contains(g))).collect();
            order.sort_by_key(|&g| self.l.task.groups[g].max_length.is_infinite());
            for group in order {
                self.tidy(group);
            }
        }
        Ok(done)
    }

    /// Brings the two groups of each pair together. Returns how many times a
    /// group was routed.
    fn pull_pairs(&mut self, n: usize) -> usize {
        let mut done = 0;
        // Pairs come together only now: beside each other from the start, they
        // would make a tight spot much harder to settle.
        for pair in &self.l.task.pairs {
            for round in 0..PAIR_ROUNDS {
                let before = (self.price_of(pair), self.snapshot());
                if round > 0 && before.0.broken == 0.0 {
                    break;
                }
                // Either may go first, and later rounds pull harder.
                self.loose = self.opt.loose_cost * (1 + round / 2) as f64;
                let mut first = pair.groups;
                if round % 2 == 1 {
                    first.reverse();
                }
                for g in first {
                    self.mark(g, -1);
                    self.pieces[g].retain(|o| o.brought);
                    self.mark(g, 1);
                }
                let settled = self.settle(first.into(), n, 100);
                done += settled.as_ref().map_or(100, |d| *d);
                if settled.is_ok() {
                    self.tidy_pair(pair);
                    self.match_lengths(pair, n);
                }
                if settled.is_err() || !(self.price_of(pair) < before.0) {
                    self.restore(before.1);
                }
            }
        }
        done
    }

    /// Routes the groups in the queue, and whatever they cut, until no conflict is left.
    fn settle(&mut self, mut queue: VecDeque<usize>, n: usize, limit: usize) -> Result<usize, RouteError> {
        let mut done = 0;
        while let Some(group) = queue.pop_front() {
            if done >= limit {
                return Err(RouteError::StillConflicting { tries: done });
            }
            done += 1;
            let price = 5.0 * (1.0 + done as f32 / n as f32);
            self.route_group(group, price)?;
            for o in self.cut_by(group) {
                if !queue.contains(&o) {
                    queue.push_back(o);
                }
            }
        }
        Ok(done)
    }

    fn snapshot(&self) -> Vec<(Vec<Routed>, Routed)> {
        self.pieces.iter().zip(&self.exits).map(|(p, e)| (p.iter().map(Routed::copy).collect(), e.copy())).collect()
    }

    fn restore(&mut self, v: Vec<(Vec<Routed>, Routed)>) {
        for (g, (pieces, exit)) in v.into_iter().enumerate() {
            self.mark(g, -1);
            self.pieces[g] = pieces;
            self.exits[g] = exit;
            self.mark(g, 1);
        }
    }

    /// Links a group again from the start, around everything else, and keeps
    /// that if it is better. What was mended bit by bit may have detours.
    fn tidy(&mut self, group: usize) {
        let opt = self.opt;
        let price = |o: &[Routed]| o.iter().map(|q| q.length() + opt.joint_cost * q.joints.len() as f64 + opt.corner_cost * q.turns()).sum::<f64>();
        if self.pieces[group].iter().all(|q| q.brought) {
            return;
        }
        self.mark(group, -1);
        let (stay, old): (Vec<Routed>, Vec<Routed>) = std::mem::take(&mut self.pieces[group]).into_iter().partition(|q| q.brought);
        let kept = stay.len();
        let exit = std::mem::take(&mut self.exits[group]);
        self.pieces[group] = stay;
        let better = self.link(group, f32::INFINITY).is_ok() && price(&self.pieces[group][kept.min(self.pieces[group].len())..]) < price(&old) - 1e-6;
        if !better {
            self.pieces[group].truncate(kept);
            self.pieces[group].extend(old);
            self.exits[group] = exit;
        }
        self.mark(group, 1);
    }

    /// The straight pieces of a group's links, and its joints.
    fn lines(&self, group: usize) -> (Vec<Line>, Vec<P>) {
        let lines = self.pieces[group].iter().flat_map(|o| &o.paths).flat_map(|t| t.shape.core.windows(2).map(|w| Line { sheet: t.sheet, a: w[0], b: w[1], half: t.shape.r })).collect();
        (lines, self.pieces[group].iter().flat_map(|o| o.joints.iter().copied()).collect())
    }

    /// How good a pair's links are.
    fn price_of(&self, pair: &Pair) -> Price {
        let all = compare(&self.terminals, pair, pair.groups.map(|g| self.lines(g)), &self.l.task.limits);
        let most = |f: &dyn Fn(&Match) -> f64| all.iter().map(f).fold(0.0, f64::max);
        let (skew, loose) = (most(&|m| m.skew()), most(&|m| m.loose));
        let long: f64 = pair.groups.iter().flat_map(|&g| &self.pieces[g]).map(|o| o.length() + self.opt.joint_cost * o.joints.len() as f64 + self.opt.corner_cost * o.turns()).sum();
        Price { broken: (skew - pair.max_skew).max(0.0) + (loose - pair.max_loose).max(0.0), cost: long + self.opt.loose_cost * loose + skew, skew }
    }

    /// Links both groups again from the start, each first in turn, and keeps the best.
    fn tidy_pair(&mut self, pair: &Pair) {
        let keep = |r: &Self| pair.groups.map(|g| (r.pieces[g].iter().map(Routed::copy).collect::<Vec<_>>(), r.exits[g].copy()));
        let put = |r: &mut Self, v: [(Vec<Routed>, Routed); 2]| {
            for (g, (pieces, exit)) in pair.groups.into_iter().zip(v) {
                r.mark(g, -1);
                r.pieces[g] = pieces;
                r.exits[g] = exit;
                r.mark(g, 1);
            }
        };
        let mut best = (self.price_of(pair), keep(self));
        let brought = pair.groups.map(|g| (self.pieces[g].iter().filter(|o| o.brought).map(Routed::copy).collect::<Vec<_>>(), Routed::default()));
        for turn in [[0, 1, 0], [1, 0, 1]] {
            put(self, brought.each_ref().map(|(v, e)| (v.iter().map(Routed::copy).collect(), e.copy())));
            for (n, k) in turn.into_iter().enumerate() {
                let g = pair.groups[k];
                if n == 2 {
                    // Now that the second is there, the first can come closer to it.
                    self.mark(g, -1);
                    self.pieces[g] = brought[k].0.iter().map(Routed::copy).collect();
                    self.mark(g, 1);
                }
                if self.route_group(g, f32::INFINITY).is_err() {
                    break;
                }
                let all = pair.groups.iter().all(|&g| self.linked(g));
                if n > 0 && all {
                    let price = self.price_of(pair);
                    if price < best.0 {
                        best = (price, keep(self));
                    }
                }
            }
        }
        put(self, best.1);
    }

    /// Whether the last attempt to link this group got everywhere.
    fn linked(&self, group: usize) -> bool {
        let lim = &self.l.task.limits;
        let terms: Vec<&Placed> = self.terminals.iter().filter(|t| t.group == Some(group)).collect();
        let n = terms.len();
        let mut sets = DisjointSets::new(n + self.pieces[group].len());
        for (k, o) in self.pieces[group].iter().enumerate() {
            (0..n).filter(|&i| o.touches(terms[i], lim)).for_each(|i| sets.join(n + k, i));
            (0..k).filter(|&j| o.meets(&self.pieces[group][j], lim)).for_each(|j| sets.join(n + k, n + j));
        }
        (1..n).all(|i| sets.joined(0, i)) && (!self.l.task.exits.contains(&group) || !self.exits[group].paths.is_empty())
    }

    /// Evens out a pair, and moves other groups out of the way if it has to.
    fn match_lengths(&mut self, pair: &Pair, n: usize) {
        self.even_out(pair, true);
        let before = (self.price_of(pair), self.snapshot());
        if before.0.broken == 0.0 {
            return;
        }
        self.even_out(pair, false);
        let mut cut: VecDeque<usize> = VecDeque::new();
        for g in pair.groups {
            for o in self.cut_by(g) {
                if !cut.contains(&o) {
                    cut.push_back(o);
                }
            }
        }
        if self.settle(cut, n, 100).is_err() || !(self.price_of(pair) < before.0) {
            self.restore(before.1);
        }
    }

    /// Adds bumps to the shorter path of a pair until the two are as long as
    /// each other. With `strict`, bumps stay clear of all other groups;
    /// without, only of the partner and of what can't be moved.
    fn even_out(&mut self, pair: &Pair, strict: bool) {
        // Enough for each stage in turn; most pairs need one or two.
        for _ in 0..8 {
            let all = compare(&self.terminals, pair, pair.groups.map(|g| self.lines(g)), &self.l.task.limits);
            let Some(worst) = all.iter().max_by(|a, b| a.skew().total_cmp(&b.skew())) else { return };
            if worst.skew() < self.opt.grid {
                return;
            }
            let short = pair.groups[(worst.length[1] < worst.length[0]) as usize];
            let before = self.price_of(pair);
            let mut best: Option<((f64, f64), usize, usize, Shape)> = None;
            for k in 0..self.pieces[short].len() {
                if self.pieces[short][k].brought {
                    continue;
                }
                for n in 0..self.pieces[short][k].paths.len() {
                    let shape = self.pieces[short][k].paths[n].shape.clone();
                    for i in 0..shape.core.len() - 1 {
                        for n_try in 0..72 {
                            let part = [1.0, 0.6, 0.35, 0.2][n_try / 18];
                            let high = [8.0, 4.0, 2.0][n_try / 6 % 3];
                            let place = [0.5, 0.0, 1.0][n_try / 2 % 3];
                            let side = [1.0, -1.0][n_try % 2];
                            let w = 2.0 * shape.r;
                            let Some(v) = bumps(shape.core[i], shape.core[i + 1], worst.skew() * part, high * w, w + self.l.task.limits.gap, side, place) else { continue };
                            let core = [&shape.core[..i], &v, &shape.core[i + 2..]].concat();
                            let new = Shape::path(&core, w);
                            if !self.free(short, k, n, &new, if strict { None } else { Some(pair) }) {
                                continue;
                            }
                            let old = std::mem::replace(&mut self.pieces[short][k].paths[n].shape, new);
                            let price = self.price_of(pair);
                            let new = std::mem::replace(&mut self.pieces[short][k].paths[n].shape, old);
                            if price.broken <= before.broken + 1e-9 && price.skew < worst.skew() - self.opt.grid / 2.0 && best.as_ref().map_or(true, |b| (price.skew, price.cost) < b.0) {
                                best = Some(((price.skew, price.cost), k, n, new));
                            }
                        }
                    }
                }
            }
            let Some((_, k, n, new)) = best else { return };
            self.mark(short, -1);
            self.pieces[short][k].paths[n].shape = new;
            self.mark(short, 1);
        }
    }

    /// Whether one path of a group could have this shape instead, off the grid.
    /// With a pair given, other groups don't matter unless they are in it.
    fn free(&self, group: usize, piece: usize, path: usize, new: &Shape, only: Option<&Pair>) -> bool {
        let lim = &self.l.task.limits;
        let sheet = self.pieces[group][piece].paths[path].sheet;
        let sp = &self.l.task.space;
        let gap = |s: &Shape| if new.bbox().gap(&s.bbox()) > 5.0 * lim.gap.max(lim.edge_gap) { f64::MAX } else { new.gap(s) };
        let one = Routed { paths: vec![PathOn { sheet, shape: new.clone() }], ..Default::default() };
        std::iter::once(&sp.boundary).chain(&sp.holes).all(|r| gap(&ring(r)) >= lim.edge_gap)
            && self.terminals.iter().filter(|t| t.on(sheet) && t.group != Some(group)).all(|t| gap(&t.shape) >= lim.gap)
            && self.l.items.values().all(|i| !matches!(i, Item::Block { region, sheets, blocks } if blocks.paths && sheets.contains(&sheet) && new.gap(&Shape::polygon(region)) <= 0.0))
            && (0..self.pieces.len()).filter(|&g| g != group && only.map_or(true, |q| q.groups.contains(&g))).all(|g| self.links(g).all(|o| !one.conflicts(o, lim)))
    }
}

/// The routing grid seen as a graph: a node per grid point and sheet, plus a
/// last node that stands for "joined to the solid sheet".
struct Sheets<'a> {
    cells: usize,
    nl: usize,
    nx: usize,
    ny: usize,
    origin: (f64, f64),
    step: f64,
    joint_cost: f32,
    price: f32,
    allowed: &'a Allowed,
    taken: &'a [u16],
    /// Counts in `zone`, where the path may be narrower.
    taken_neck: &'a [u16],
    zone: &'a [bool],
    taken_joint: &'a [u16],
    history: &'a [f32],
    own_joints: &'a [bool],
    goals: &'a [bool],
    /// Where all goals are, if that is known to be a small part of the grid.
    goal_box: Option<Bbox>,
    beside: &'a [bool],
    /// Extra cost of a step that isn't beside the partner.
    loose: f32,
    /// Keep out of everything other groups have taken.
    strict: bool,
    /// A new joint anywhere is a goal too, as it reaches the solid sheet.
    to_solid: bool,
}

/// The eight directions, and one for nodes that may be left in any.
const WAYS: usize = 9;
const ANY: usize = 8;

/// The same grid, where a node also knows the direction it was reached in, so
/// that turns can have a price.
struct Turns<'a> {
    sheets: Sheets<'a>,
    /// Price of a turn by 45 degrees.
    corner: f32,
}

impl Graph for Turns<'_> {
    fn nodes(&self) -> usize {
        self.sheets.nodes() * WAYS
    }
    fn is_goal(&self, n: usize) -> bool {
        self.sheets.is_goal(n / WAYS)
    }
    fn estimate(&self, n: usize) -> f32 {
        self.sheets.estimate(n / WAYS)
    }
    fn edges(&self, n: usize, mut edge: impl FnMut(usize, f32)) {
        let (from, way) = (n / WAYS, n % WAYS);
        let (cells, nx) = (self.sheets.cells, self.sheets.nx);
        self.sheets.edges(from, |to, cost| {
            if to / cells != from / cells || to == cells * self.sheets.nl {
                return edge(to * WAYS + ANY, cost); // a joint
            }
            let (a, b) = (from % cells, to % cells);
            let next = match ((b % nx) as i64 - (a % nx) as i64, (b / nx) as i64 - (a / nx) as i64) {
                (1, 0) => 0,
                (1, 1) => 1,
                (0, 1) => 2,
                (-1, 1) => 3,
                (-1, 0) => 4,
                (-1, -1) => 5,
                (0, -1) => 6,
                _ => 7,
            };
            let turn = if way == ANY { 0 } else { way.abs_diff(next).min(8 - way.abs_diff(next)) };
            if turn < 4 {
                edge(to * WAYS + next, cost + self.corner * TURN[turn] as f32);
            }
        });
    }
}

impl Sheets<'_> {
    fn is_taken(&self, k: usize) -> bool {
        (if !self.zone.is_empty() && self.zone[k] { self.taken_neck } else { self.taken })[k] > 0
    }
}

impl Graph for Sheets<'_> {
    fn nodes(&self) -> usize {
        self.cells * self.nl + 1
    }
    fn is_goal(&self, n: usize) -> bool {
        n == self.cells * self.nl || self.goals[n]
    }
    fn estimate(&self, n: usize) -> f32 {
        let Some(b) = &self.goal_box else { return 0.0 };
        let c = n % self.cells;
        let (x, y) = (self.origin.0 + (c % self.nx) as f64 * self.step, self.origin.1 + (c / self.nx) as f64 * self.step);
        let dx = (b.x0 - x).max(x - b.x1).max(0.0);
        let dy = (b.y0 - y).max(y - b.y1).max(0.0);
        // A little low, to stay below the true cost despite rounding.
        ((dx.max(dy) + 0.41421 * dx.min(dy)) / self.step) as f32 * 0.9999
    }
    fn edges(&self, n: usize, mut edge: impl FnMut(usize, f32)) {
        if n == self.cells * self.nl {
            return;
        }
        let (l, c) = (n / self.cells, n % self.cells);
        let (i, j) = ((c % self.nx) as i32, (c / self.nx) as i32);
        for (dx, dy, len) in [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.41421), (1, -1, 1.41421), (-1, 1, 1.41421), (-1, -1, 1.41421f32)] {
            let (a, b) = (i + dx, j + dy);
            if a < 0 || b < 0 || a >= self.nx as i32 || b >= self.ny as i32 {
                continue;
            }
            let to = l * self.cells + b as usize * self.nx + a as usize;
            let taken = self.is_taken(to);
            if self.allowed.path[to] && !(self.strict && taken) {
                let len = if self.beside.is_empty() || self.beside[to] { len } else { len * (1.0 + self.loose) };
                edge(to, if taken { len + self.price + self.history[to] } else { len });
            }
        }
        if self.allowed.joint[c] && !self.own_joints[c] && !(self.strict && self.taken_joint[c] > 0) {
            let cost = self.joint_cost + if self.taken_joint[c] > 0 { self.price + self.history[n] } else { 0.0 };
            for m in (0..self.nl).filter(|&m| m != l) {
                let to = m * self.cells + c;
                let taken = self.is_taken(to);
                if self.allowed.path[to] && !(self.strict && taken) {
                    edge(to, cost + if taken { self.price } else { 0.0 });
                }
            }
            if self.to_solid {
                edge(self.cells * self.nl, cost);
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum RouteError {
    /// No path fits, whatever else is moved out of the way.
    Unreachable { group: usize, body: usize, terminal: usize },
    StillConflicting { tries: usize },
}

/// Links every group. Existing paths and joints are replaced, except that the
/// links bodies bring along stay unless they are in the way. Returns how many
/// times a group was routed.
pub trait Router: Send + Sync {
    /// Groups with a fill are left out; `pour` sees to them.
    fn route(&self, l: &mut Layout) -> Result<usize, RouteError>;
    /// Adds the fills, and paths and joints for what they don't link by themselves.
    fn pour(&self, l: &mut Layout) -> Result<(), RouteError>;
}

/// Negotiated congestion: McMurchie and Ebeling 1995, "PathFinder: A
/// Negotiation-Based Performance-Driven Router for FPGAs". Works with any
/// shortest-path method.
pub struct Negotiated<S> {
    pub options: RouteOptions,
    finder: std::marker::PhantomData<fn() -> S>,
}
impl<S: ShortestPath> Negotiated<S> {
    pub fn new(options: RouteOptions) -> Self {
        Negotiated { options, finder: std::marker::PhantomData }
    }
}

impl<S: ShortestPath> Router for Negotiated<S> {
    fn route(&self, l: &mut Layout) -> Result<usize, RouteError> {
        l.items.retain(|_, i| !matches!(i, Item::Path { .. } | Item::Joint { .. }));
        let mut r = Run::<S>::new(l, self.options, pieces(l), |_| true);
        let tries = r.run()?;
        let pieces = std::mem::take(&mut r.pieces);
        pieces.into_iter().enumerate().for_each(|(g, v)| draw(l, g, v));
        Ok(tries)
    }

    fn pour(&self, l: &mut Layout) -> Result<(), RouteError> {
        let mut groups: Vec<usize> = l.task.fills.iter().map(|f| f.0).filter(|&g| !l.task.has_solid_sheet(g)).collect();
        groups.sort_unstable();
        groups.dedup();
        for g in groups {
            for round in 1.. {
                let mut there: Vec<Vec<Routed>> = l.task.groups.iter().map(|_| vec![]).collect();
                for it in l.items.values() {
                    match it {
                        Item::Path { group, sheet, width, points } => there[*group].push(Routed { paths: vec![PathOn { sheet: *sheet, shape: Shape::path(points, *width) }], ..Default::default() }),
                        Item::Joint { group, at } => there[*group].push(Routed { joints: vec![*at], ..Default::default() }),
                        _ => {}
                    }
                }
                let again = there.iter().map(|v| v.iter().map(Routed::copy).collect()).collect();
                let mut r = Run::<S>::new(l, self.options, there, |k| k == g);
                r.see_fill(g);
                let done = r.route_group(g, f32::INFINITY);
                let good = done.is_ok() && r.strengthen(g, f32::INFINITY);
                let mut pieces = r.pieces;
                let last = round > POUR_ROUNDS;
                if !good && !last {
                    // The fill changes with what is moved, so it is seen to again after this.
                    let mut r = Run::<S>::new(l, self.options, again, |_| true);
                    r.make_way(g)?;
                    pieces = r.pieces;
                }
                l.items.retain(|_, i| !matches!(i, Item::Path { .. } | Item::Joint { .. }));
                pieces.into_iter().enumerate().for_each(|(k, v)| draw(l, k, v));
                if good || last {
                    done?;
                    break;
                }
            }
        }
        for (group, sheet) in l.task.fills.clone() {
            l.add(Item::Fill { group, sheet, region: None });
        }
        Ok(())
    }
}

fn draw(l: &mut Layout, group: usize, links: Vec<Routed>) {
    for q in links {
        for t in q.paths {
            l.add(Item::Path { group, sheet: t.sheet, width: t.shape.r * 2.0, points: t.shape.core });
        }
        for at in q.joints {
            l.add(Item::Joint { group, at });
        }
    }
}
