//! Routing: shortest paths on a fine grid over all sheets that aren't solid. A group may
//! cut through another group's paths at a price; the group it cut is then
//! removed and routed again, and disputed spots become dearer each time.
use crate::fill::grid_dims;
use crate::model::{Item, Layout, Placed};
use maths::geom::{in_polygon, p, ring, Bbox, Shape, P};
use maths::graph::{Graph, ShortestPath};
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug)]
pub struct RouteOptions {
    pub grid: f64,
    /// Price of a joint, as a length of path.
    pub joint_cost: f64,
    /// Give up after this many routings per group.
    pub tries_per_group: usize,
}
impl Default for RouteOptions {
    fn default() -> Self {
        RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 30 }
    }
}

struct PathOn {
    sheet: usize,
    shape: Shape,
}
#[derive(Default)]
struct Routed {
    paths: Vec<PathOn>,
    joints: Vec<P>,
}

/// Where a group's paths may go, given everything that can't be moved.
struct Allowed {
    path: Vec<bool>,
    joint: Vec<bool>,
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
    allowed: Vec<Allowed>,
    routed: Vec<Routed>,
    history: Vec<f32>,
    finder: S,
}

impl<'a, S: ShortestPath> Run<'a, S> {
    fn new(l: &'a Layout, opt: RouteOptions) -> Self {
        let task = &l.task;
        let bb = Bbox::of(&task.space.boundary);
        let (nx, ny) = grid_dims(&bb, opt.grid);
        let sheets: Vec<usize> = (0..task.space.sheets.len()).filter(|&s| task.space.sheets[s].solid.is_none()).collect();
        let n = nx * ny * sheets.len();
        let width = task.groups.iter().map(|g| sheets.iter().map(|&s| g.min_width[s]).fold(g.width, f64::max)).collect();
        let mut r = Run {
            l, opt, x0: bb.x0, y0: bb.y0, nx, ny, sheets, terminals: l.placed(), width,
            allowed: vec![], routed: task.groups.iter().map(|_| Routed::default()).collect(),
            history: vec![0.0; n], finder: S::default(),
        };
        r.allowed = (0..task.groups.len()).map(|k| r.allowed_for(k)).collect();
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
        let (sp, r) = (&self.l.task.space, &self.l.task.limits);
        let (half, joint_r, cells) = (self.width[group] / 2.0, r.joint_radius, self.cells());
        let mut a = Allowed { path: vec![true; cells * self.sheets.len()], joint: vec![true; cells] };
        let rings: Vec<Shape> = std::iter::once(&sp.boundary).chain(&sp.holes).map(|q| ring(q)).collect();
        for k in 0..cells {
            let q = self.at(k);
            let on = in_polygon(&sp.boundary, q) && !sp.holes.iter().any(|c| in_polygon(c, q));
            let d = if on { rings.iter().map(|s| s.dist_pt(q)).fold(f64::MAX, f64::min) } else { -1.0 };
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

    /// Marks grid points where this group would conflict with other groups.
    fn disputed(&self, group: usize) -> Allowed {
        let r = &self.l.task.limits;
        let cells = self.cells();
        let (half, joint_r) = (self.width[group] / 2.0, r.joint_radius);
        let vt = r.joint_path_gap.max(r.gap);
        let mut d = Allowed { path: vec![false; cells * self.sheets.len()], joint: vec![false; cells] };
        for (n, o) in self.routed.iter().enumerate() {
            if n == group {
                continue;
            }
            for t in &o.paths {
                let l = self.sheets.iter().position(|&q| q == t.sheet).unwrap();
                self.near(&t.shape, self.slack(half + r.gap), |k| d.path[l * cells + k] = true);
                self.near(&t.shape, joint_r + vt + 1e-4, |k| d.joint[k] = true);
            }
            for &v in &o.joints {
                let s = Shape::disc(v, joint_r);
                self.near(&s, self.slack(half + vt), |k| (0..self.sheets.len()).for_each(|l| d.path[l * cells + k] = true));
                let need = (joint_r + r.gap).max(2.0 * r.joint_hole_radius + r.hole_gap - joint_r);
                self.near(&s, need + 1e-4, |k| d.joint[k] = true);
            }
        }
        d
    }

    /// Nets whose paths or joints break a rule against this group's new paths.
    fn cut_by(&self, group: usize) -> Vec<usize> {
        let r = &self.l.task.limits;
        let vt = r.joint_path_gap.max(r.gap);
        let joint = |v: P| Shape::disc(v, r.joint_radius);
        let me = &self.routed[group];
        let vv = r.gap.max(2.0 * (r.joint_hole_radius - r.joint_radius) + r.hole_gap);
        (0..self.routed.len()).filter(|&n| n != group).filter(|&n| {
            let o = &self.routed[n];
            me.paths.iter().any(|a| {
                o.paths.iter().any(|b| a.sheet == b.sheet && a.shape.bbox().gap(&b.shape.bbox()) < r.gap && a.shape.gap(&b.shape) < r.gap - 1e-6)
                    || o.joints.iter().any(|&v| a.shape.gap(&joint(v)) < vt - 1e-6)
            }) || me.joints.iter().any(|&a| {
                o.paths.iter().any(|b| b.shape.gap(&joint(a)) < vt - 1e-6) || o.joints.iter().any(|&v| joint(a).gap(&joint(v)) < vv - 1e-6)
            })
        }).collect()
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

    /// Cheapest path from any start to any goal. Without a goal box, any spot
    /// where a new joint reaches the solid sheet counts too; the flag says so.
    #[allow(clippy::too_many_arguments)]
    fn search(&mut self, group: usize, starts: &[usize], goals: &[bool], goal_box: Option<Bbox>, d: &Allowed, own_joints: &[bool], price: f32) -> Option<(Vec<usize>, bool)> {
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
            disputed: d,
            history: &self.history,
            own_joints,
            goals,
            goal_box,
        };
        let (mut path, _) = self.finder.find(&g, starts)?;
        let new_joint = *path.last().unwrap() == cells * self.sheets.len();
        if new_joint {
            path.pop();
        }
        Some((path, new_joint))
    }

    fn commit(&mut self, group: usize, path: &[usize], new_joint: bool) {
        let cells = self.cells();
        let mut i = 0;
        while i < path.len() {
            let l = path[i] / cells;
            let mut j = i;
            while j + 1 < path.len() && path[j + 1] / cells == l {
                j += 1;
            }
            if j > i {
                let mut pts = vec![path[i]];
                for k in i + 1..j {
                    let d = |a: usize, b: usize| b as i64 - a as i64;
                    if d(path[k - 1], path[k]) != d(path[k], path[k + 1]) {
                        pts.push(path[k]);
                    }
                }
                pts.push(path[j]);
                let pts: Vec<P> = pts.iter().map(|&k| self.at(k)).collect();
                self.routed[group].paths.push(PathOn { sheet: self.sheets[l], shape: Shape::path(&pts, self.width[group]) });
            }
            if j + 1 < path.len() {
                let v = self.at(path[j]);
                self.routed[group].joints.push(v);
            }
            i = j + 1;
        }
        if new_joint {
            let v = self.at(*path.last().unwrap());
            self.routed[group].joints.push(v);
        }
    }

    fn route_group(&mut self, group: usize, price: f32) -> Result<(), RouteError> {
        self.routed[group] = Routed::default();
        let has_solid = self.l.task.has_solid_sheet(group);
        let terms: Vec<Placed> = self.terminals.iter().filter(|t| t.group == Some(group)).cloned().collect();
        let stuck = |i: usize| RouteError::Unreachable { group, body: terms[i].body, terminal: terms[i].terminal };
        let ends: Vec<Vec<usize>> = terms.iter().map(|q| self.cells_of(q, group)).collect();
        if terms.len() < 2 {
            return Ok(());
        }
        if let Some(i) = ends.iter().position(|c| c.is_empty()) {
            return Err(stuck(i));
        }
        let (cells, nl) = (self.cells(), self.sheets.len());
        let d = self.disputed(group);
        let mut own_joints = vec![false; cells];
        let mut in_tree = vec![false; cells * nl];
        let mut tree: Vec<usize> = vec![];
        let mut left: Vec<usize> = vec![];
        for i in 0..terms.len() {
            // A solid sheet already reaches everything that passes through it.
            if if has_solid { terms[i].hole_radius > 0.0 } else { i == 0 } {
                tree.extend(&ends[i]);
            } else {
                left.push(i);
            }
        }
        for &k in &tree {
            in_tree[k] = true;
        }
        while !left.is_empty() {
            let (path, new_joint, done);
            if has_solid {
                let i = left.pop().unwrap();
                let found = self.search(group, &ends[i], &in_tree, None, &d, &own_joints, price);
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
                let found = self.search(group, &tree, &goals, Some(Bbox::of(&pts)), &d, &own_joints, price);
                (path, new_joint) = found.ok_or(stuck(left[0]))?;
                let last = *path.last().unwrap();
                done = *left.iter().find(|&&i| ends[i].contains(&last)).unwrap();
                left.retain(|&i| i != done);
            }
            for &k in &path {
                if d.path[k] {
                    self.history[k] += price * 0.5;
                }
            }
            let before = self.routed[group].joints.len();
            self.commit(group, &path, new_joint);
            let mut grown = path;
            grown.extend(&ends[done]);
            let r = &self.l.task.limits;
            for v in self.routed[group].joints[before..].to_vec() {
                let mut c0 = None;
                self.near(&Shape::disc(v, 0.0), self.opt.grid * 0.1, |k| c0 = Some(k));
                grown.extend((0..nl).map(|l| l * cells + c0.unwrap()));
                let hole = Shape::disc(v, r.joint_hole_radius);
                self.near(&hole, r.joint_hole_radius + r.hole_gap + 1e-4, |k| own_joints[k] = true);
            }
            for k in grown {
                if !in_tree[k] {
                    in_tree[k] = true;
                    tree.push(k);
                }
            }
        }
        Ok(())
    }

    fn run(&mut self) -> Result<usize, RouteError> {
        let n = self.l.task.groups.len();
        let mut order: Vec<(f64, usize)> = (0..n).map(|k| {
            let at: Vec<P> = self.terminals.iter().filter(|q| q.group == Some(k)).map(|q| q.at).collect();
            let b = Bbox::of(&at);
            (if at.len() < 2 { 0.0 } else { b.x1 - b.x0 + b.y1 - b.y0 }, k)
        }).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut queue: VecDeque<usize> = order.into_iter().map(|q| q.1).collect();
        let limit = n * self.opt.tries_per_group;
        let mut done = 0;
        while let Some(group) = queue.pop_front() {
            if done >= limit {
                return Err(RouteError::StillConflicting { tries: done });
            }
            done += 1;
            let price = 20.0 * (1.0 + done as f32 / n as f32);
            self.route_group(group, price)?;
            for o in self.cut_by(group) {
                self.routed[o] = Routed::default();
                if !queue.contains(&o) {
                    queue.push_back(o);
                }
            }
        }
        Ok(done)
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
    disputed: &'a Allowed,
    history: &'a [f32],
    own_joints: &'a [bool],
    goals: &'a [bool],
    goal_box: Option<Bbox>,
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
            if self.allowed.path[to] {
                edge(to, if self.disputed.path[to] { len + self.price + self.history[to] } else { len });
            }
        }
        if self.allowed.joint[c] && !self.own_joints[c] {
            let cost = self.joint_cost + if self.disputed.joint[c] { self.price + self.history[n] } else { 0.0 };
            for m in (0..self.nl).filter(|&m| m != l) {
                let to = m * self.cells + c;
                if self.allowed.path[to] {
                    edge(to, cost + if self.disputed.path[to] { self.price } else { 0.0 });
                }
            }
            if self.goal_box.is_none() {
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

/// Links every group. Existing paths and joints are replaced. Returns how
/// many times a group was routed.
pub trait Router: Send + Sync {
    fn route(&self, l: &mut Layout) -> Result<usize, RouteError>;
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
        let mut r = Run::<S>::new(l, self.options);
        let tries = r.run()?;
        let routed = std::mem::take(&mut r.routed);
        for (group, q) in routed.into_iter().enumerate() {
            for t in q.paths {
                l.add(Item::Path { group, sheet: t.sheet, width: t.shape.r * 2.0, points: t.shape.core });
            }
            for at in q.joints {
                l.add(Item::Joint { group, at });
            }
        }
        Ok(tries)
    }
}
