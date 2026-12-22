//! Routing: shortest paths on a fine grid over all sheets that aren't solid. A group may
//! cut through another group's paths at a price; the group it cut is then
//! mended, and disputed spots become dearer each time.
use crate::fill::grid_dims;
use crate::model::{Item, Layout, Limits, Placed};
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
}
impl Default for RouteOptions {
    fn default() -> Self {
        RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 8 }
    }
}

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

    fn length(&self) -> f64 {
        self.paths.iter().flat_map(|q| q.shape.core.windows(2)).map(|w| w[0].dist(w[1])).sum()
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
    joint: Vec<bool>,
}

/// How many links bar each spot: for paths of one width, or for joints.
struct Taken {
    /// One per width in use.
    path: Vec<Vec<u16>>,
    joint: Vec<u16>,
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
    /// Kept up to date with all links except those of the group being routed.
    taken: Taken,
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
        let width: Vec<f64> = width;
        let mut widths = width.clone();
        widths.sort_by(f64::total_cmp);
        widths.dedup();
        let width_of = width.iter().map(|w| widths.iter().position(|q| q == w).unwrap()).collect();
        let taken = Taken { path: vec![vec![0; n]; widths.len()], joint: vec![0; nx * ny] };
        let mut r = Run {
            l, opt, x0: bb.x0, y0: bb.y0, nx, ny, sheets, terminals: l.placed(), width,
            rim: vec![], allowed: vec![], pieces: pieces(l), exits: task.groups.iter().map(|_| Routed::default()).collect(),
            widths, width_of, taken, history: vec![0.0; n], finder: S::default(),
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
        r.allowed = (0..task.groups.len()).map(|k| if ends[k] == 0 || ends[k] == 1 && !task.exits.contains(&k) && !task.later.contains(&k) { Allowed { path: vec![], joint: vec![] } } else { r.allowed_for(k) }).collect();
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
        let r = &self.l.task.limits;
        let (half, joint_r, cells) = (self.width[group] / 2.0, r.joint_radius, self.cells());
        let mut a = Allowed { path: vec![true; cells * self.sheets.len()], joint: vec![true; cells] };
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
            self.near(&t.shape, -self.opt.grid / 5.0, |k| v.push(l * self.cells() + k));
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
            taken_joint: &self.taken.joint,
            history: &self.history,
            own_joints,
            goals,
            goal_box,
            strict: price == f32::INFINITY,
            to_solid,
        };
        let (mut path, _) = self.finder.find(&g, starts)?;
        let new_joint = *path.last().unwrap() == cells * self.sheets.len();
        if new_joint {
            path.pop();
        }
        Some((path, new_joint))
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
                let mut pts = vec![path[i]];
                for k in i + 1..j {
                    let d = |a: usize, b: usize| b as i64 - a as i64;
                    if d(path[k - 1], path[k]) != d(path[k], path[k + 1]) {
                        pts.push(path[k]);
                    }
                }
                pts.push(path[j]);
                let pts: Vec<P> = pts.iter().map(|&k| self.at(k)).collect();
                out.paths.push(PathOn { sheet: self.sheets[l], shape: Shape::path(&pts, self.width[group]) });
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

    fn link(&mut self, group: usize, price: f32) -> Result<(), RouteError> {
        self.exits[group] = Routed::default();
        let later = self.l.task.later.contains(&group);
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
        let mut sets = DisjointSets::new(nt + pieces.len());
        for (k, o) in pieces.iter().enumerate() {
            (0..nt).filter(|&i| o.touches(&terms[i], lim)).for_each(|i| sets.join(nt + k, i));
            (0..k).filter(|&j| o.meets(&pieces[j], lim)).for_each(|j| sets.join(nt + k, nt + j));
        }
        let mut first = vec![];
        let mut ends: Vec<Vec<usize>> = vec![];
        let mut through: Vec<bool> = vec![];
        let mut end_of = vec![usize::MAX; nt + pieces.len()];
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
            through[end_of[r]] |= terms[i].hole_radius > 0.0;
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
        if later {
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
                if price.is_finite() && self.taken.path[self.width_of[group]][k] > 0 {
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
                if price.is_finite() && self.taken.path[self.width_of[group]][k] > 0 {
                    self.history[k] += price * 0.5;
                }
            }
            self.exits[group] = self.drawn(group, &path, false);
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
        // What isn't settled by then goes round in circles, as a rule.
        let limit = 100 + n * self.opt.tries_per_group;
        let mut done = 0;
        while let Some(group) = queue.pop_front() {
            if done >= limit {
                return Err(RouteError::StillConflicting { tries: done });
            }
            done += 1;
            let price = 20.0 * (1.0 + done as f32 / n as f32);
            self.route_group(group, price)?;
            for o in self.cut_by(group) {
                if !queue.contains(&o) {
                    queue.push_back(o);
                }
            }
        }
        for group in 0..self.pieces.len() {
            self.tidy(group);
        }
        Ok(done)
    }

    /// Links a group again from the start, around everything else, and keeps
    /// that if it is better. What was mended bit by bit may have detours.
    fn tidy(&mut self, group: usize) {
        let price = |o: &[Routed], joint: f64| o.iter().map(|q| q.length() + joint * q.joints.len() as f64).sum::<f64>();
        if self.pieces[group].iter().all(|q| q.brought) {
            return;
        }
        self.mark(group, -1);
        let (stay, old): (Vec<Routed>, Vec<Routed>) = std::mem::take(&mut self.pieces[group]).into_iter().partition(|q| q.brought);
        let kept = stay.len();
        let exit = std::mem::take(&mut self.exits[group]);
        self.pieces[group] = stay;
        let cost = self.opt.joint_cost;
        let better = self.link(group, f32::INFINITY).is_ok() && price(&self.pieces[group][kept.min(self.pieces[group].len())..], cost) < price(&old, cost) - 1e-6;
        if !better {
            self.pieces[group].truncate(kept);
            self.pieces[group].extend(old);
            self.exits[group] = exit;
        }
        self.mark(group, 1);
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
    taken_joint: &'a [u16],
    history: &'a [f32],
    own_joints: &'a [bool],
    goals: &'a [bool],
    /// Where all goals are, if that is known to be a small part of the grid.
    goal_box: Option<Bbox>,
    /// Keep out of everything other groups have taken.
    strict: bool,
    /// A new joint anywhere is a goal too, as it reaches the solid sheet.
    to_solid: bool,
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
            if self.allowed.path[to] && !(self.strict && self.taken[to] > 0) {
                edge(to, if self.taken[to] > 0 { len + self.price + self.history[to] } else { len });
            }
        }
        if self.allowed.joint[c] && !self.own_joints[c] && !(self.strict && self.taken_joint[c] > 0) {
            let cost = self.joint_cost + if self.taken_joint[c] > 0 { self.price + self.history[n] } else { 0.0 };
            for m in (0..self.nl).filter(|&m| m != l) {
                let to = m * self.cells + c;
                if self.allowed.path[to] && !(self.strict && self.taken[to] > 0) {
                    edge(to, cost + if self.taken[to] > 0 { self.price } else { 0.0 });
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
        let pieces = std::mem::take(&mut r.pieces);
        for (group, q) in pieces.into_iter().enumerate().flat_map(|(g, k)| k.into_iter().map(move |q| (g, q))) {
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
