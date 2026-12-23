//! Solving a large layout piece by piece.
//!
//! The bodies of a *cluster* are arranged and linked on their own, in as small
//! a space as they need. The result is again a body, one that brings its links
//! along, so it can be placed like any other and can be part of a larger
//! cluster in turn. Groups that are filled in are left for last, because a fill
//! runs through everything.
use crate::compact::{CompactError, Compactor};
use crate::model::*;
use maths::geom::{p, Bbox, P};
use std::collections::HashMap;

#[derive(Clone, Debug, Default)]
pub struct Cluster {
    pub bodies: Vec<usize>,
    pub inner: Vec<Cluster>,
}

/// Bodies held together, and where each terminal of the whole comes from.
struct Unit {
    body: Body,
    members: Vec<(usize, Pose)>,
    from: Vec<(usize, usize)>,
}

pub struct Nest {
    start: Layout,
    units: Vec<Unit>,
    /// The same task with each outermost cluster as a single body.
    pub layout: Layout,
}

/// The cluster that couldn't be solved: its place in each list, outermost first.
#[derive(Clone, Debug, PartialEq)]
pub struct Unsolved(pub Vec<usize>, pub CompactError);

const HOME: Pose = Pose { x: 0.0, y: 0.0, rot: 0.0, flipped: false };

impl Nest {
    /// Solves every cluster of the bodies in `start`, innermost first.
    pub fn new(start: &Layout, clusters: &[Cluster], how: &Compactor) -> Result<Nest, Unsolved> {
        let units = solve_all(start, clusters, how)?;
        let mut inside = vec![false; start.task.bodies.len()];
        units.iter().flat_map(|u| &u.members).for_each(|m| inside[m.0] = true);
        let singles = (0..inside.len()).filter(|&i| !inside[i]).map(|i| single(start, i));
        let units: Vec<Unit> = units.into_iter().chain(singles).collect();
        let mut layout = start.clone();
        layout.task = std::sync::Arc::new(task_of(&start.task, &units));
        layout.poses = units.iter().map(|u| u.body.fixed).collect();
        Ok(Nest { start: start.clone(), units, layout })
    }

    /// The original body and terminal behind one of `layout`.
    pub fn origin(&self, body: usize, terminal: usize) -> (usize, usize) {
        self.units[body].from[terminal]
    }

    /// Turns a solution of `layout` into one of the original task.
    pub fn open(&self, solved: &Layout) -> Layout {
        let mut l = self.start.clone();
        std::sync::Arc::make_mut(&mut l.task).space = solved.task.space.clone();
        for (u, pose) in self.units.iter().zip(&solved.poses) {
            for (i, q) in &u.members {
                l.poses[*i] = pose.map(|o| if u.members.len() == 1 && *q == HOME { o } else { o.then(q) });
            }
        }
        l.items.clear();
        for it in solved.items.values() {
            l.add(it.clone());
        }
        l
    }
}

fn single(l: &Layout, i: usize) -> Unit {
    let body = l.task.bodies[i].clone();
    Unit { from: (0..body.terminals.len()).map(|t| (i, t)).collect(), members: vec![(i, HOME)], body }
}

fn solve_all(l: &Layout, clusters: &[Cluster], how: &Compactor) -> Result<Vec<Unit>, Unsolved> {
    clusters.iter().enumerate().map(|(k, c)| {
        let named = |mut u: Unsolved| {
            u.0.insert(0, k);
            u
        };
        let mut units = solve_all(l, &c.inner, how).map_err(named)?;
        units.extend(c.bodies.iter().map(|&i| single(l, i)));
        join(l, units, how).map_err(|e| Unsolved(vec![k], e))
    }).collect()
}

/// `task` with these units for bodies.
fn task_of(task: &Task, units: &[Unit]) -> Task {
    let mut place = HashMap::new();
    for (k, u) in units.iter().enumerate() {
        for (t, &o) in u.from.iter().enumerate() {
            place.insert(o, (k, t));
        }
    }
    let attract = task.attract.iter().filter_map(|[a, b]| Some([*place.get(a)?, *place.get(b)?])).filter(|[a, b]| a.0 != b.0).collect();
    let ties = task.ties.iter().filter_map(|t| Some(Tie { ends: [*place.get(&t.ends[0])?, *place.get(&t.ends[1])?], ..*t })).filter(|t| t.ends[0].0 != t.ends[1].0).collect();
    Task { bodies: units.iter().map(|u| u.body.clone()).collect(), attract, ties, ..task.clone() }
}

/// Arranges and links some units, and makes one of them.
fn join(l: &Layout, units: Vec<Unit>, how: &Compactor) -> Result<Unit, CompactError> {
    let mut task = task_of(&l.task, &units);
    // Whatever ends up on the other side of the rim keeps the same distance.
    let lim = &mut task.limits;
    lim.edge_gap = lim.gap.max(lim.joint_path_gap).max(lim.hole_gap) / 2.0;
    task.later = task.fills.drain(..).map(|f| f.0).collect();
    let count = |bodies: &[Body]| {
        let mut n = vec![0; l.task.groups.len()];
        bodies.iter().flat_map(|b| &b.terminals).filter_map(|t| t.group).for_each(|g| n[g] += 1);
        n
    };
    let (here, all) = (count(&task.bodies), count(&l.task.bodies));
    task.exits = (0..here.len()).filter(|&g| here[g] > 0 && here[g] < all[g] && !task.later.contains(&g)).collect();
    let sizes: Vec<(f64, f64)> = task.bodies.iter().map(|b| (b.room[2] - b.room[0], b.room[3] - b.room[1])).collect();
    let area: f64 = sizes.iter().map(|s| s.0 * s.1).sum();
    let side = (2.0 * area.sqrt() + 2.0 * sizes.iter().map(|s| s.0.max(s.1)).fold(0.0, f64::max)).ceil();
    task.space.boundary = vec![p(0.0, 0.0), p(side, 0.0), p(side, side), p(0.0, side)];
    task.space.holes.clear();
    let s = how.run(&Layout::new(task), |_| {})?;

    let rim = Bbox::of(&s.task.space.boundary);
    let mut out = Unit { body: Body { room: [rim.x0, rim.y0, rim.x1, rim.y1], terminals: vec![], fixed: None, against: None, links: vec![] }, members: vec![], from: vec![] };
    out.body.links = s.items.values().filter(|i| matches!(i, Item::Path { .. } | Item::Joint { .. })).cloned().collect();
    for (u, pose) in units.into_iter().zip(&s.poses) {
        let pose = pose.expect("a solved layout has every pose");
        out.members.extend(u.members.iter().map(|(i, q)| (*i, pose.then(q))));
        out.from.extend(u.from);
        out.body.terminals.extend(u.body.terminals.into_iter().map(|t| Terminal {
            at: pose.apply(t.at),
            shape: t.shape.map(|q: P| pose.apply(q)),
            ..t
        }));
    }
    Ok(out)
}
