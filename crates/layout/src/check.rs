//! Lists every broken limit and missing link, with where it is.
use crate::fill::FillMap;
use crate::model::{Item, Layout, Neck};
use crate::pair::{matches, Match};
use maths::geom::{in_polygon, p, ring, Bbox, Shape, EPS, P};
use maths::graph::DisjointSets;
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum What {
    Body(usize),
    /// Body and terminal number.
    Terminal(usize, usize),
    Item(u32),
    Group(usize),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Rule {
    NotPlaced,
    OutsideSpace,
    BodiesOverlap,
    /// Too far from the side it must sit at.
    AwayFromSide,
    BlockedRegion,
    TooNarrow,
    /// All paths of a group together are too long.
    TooLong,
    /// Two terminals that must be close together aren't.
    TooFar,
    EdgeGap,
    HoleGap,
    /// Things of different groups touch.
    Touching,
    Gap,
    /// Two terminals of one group are not linked.
    NotLinked,
    /// A fill holds a terminal with a hole by a single bridge, and no path helps.
    WeaklyHeld,
    /// The two paths of a pair differ too much in length.
    Unmatched,
    /// The two paths of a pair run apart for too long.
    Apart,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Issue {
    pub rule: Rule,
    pub what: What,
    pub other: Option<What>,
    pub at: Option<P>,
    pub actual: Option<f64>,
    pub required: Option<f64>,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Terminal,
    Path,
    Joint,
}

pub(crate) struct Thing {
    kind: Kind,
    what: What,
    pub group: Option<usize>,
    pub sheet: Option<usize>,
    pub shape: Shape,
    pub bbox: Bbox,
    at: P,
    hole: f64,
}
impl Thing {
    pub fn is_joint(&self) -> bool {
        self.kind == Kind::Joint
    }
}

pub(crate) fn things(l: &Layout) -> Vec<Thing> {
    let lim = &l.task.limits;
    let mut v: Vec<Thing> = l.placed().into_iter().map(|t| Thing {
        kind: Kind::Terminal,
        what: What::Terminal(t.body, t.terminal),
        group: t.group,
        sheet: t.sheet,
        bbox: t.shape.bbox(),
        shape: t.shape,
        at: t.at,
        hole: t.hole_radius,
    }).collect();
    for (id, it) in &l.items {
        let (kind, group, sheet, shape, at, hole) = match it {
            Item::Path { group, sheet, width, points } => (Kind::Path, *group, Some(*sheet), Shape::path(points, *width), points[0], 0.0),
            Item::Joint { group, at } => (Kind::Joint, *group, None, Shape::disc(*at, lim.joint_radius), *at, lim.joint_hole_radius),
            _ => continue,
        };
        v.push(Thing { kind, what: What::Item(*id), group: Some(group), sheet, bbox: shape.bbox(), shape, at, hole });
    }
    v
}

fn share_sheet(a: &Thing, b: &Thing) -> bool {
    a.sheet.is_none() || b.sheet.is_none() || a.sheet == b.sheet
}

fn near_pairs(c: &[Thing], reach: f64) -> Vec<(usize, usize)> {
    let mut order: Vec<usize> = (0..c.len()).collect();
    order.sort_by(|&a, &b| c[a].bbox.x0.total_cmp(&c[b].bbox.x0));
    let mut out = vec![];
    for (k, &i) in order.iter().enumerate() {
        for &j in &order[k + 1..] {
            if c[j].bbox.x0 > c[i].bbox.x1 + reach {
                break;
            }
            if c[i].bbox.gap(&c[j].bbox) <= reach {
                out.push((i.min(j), i.max(j)));
            }
        }
    }
    out.sort_unstable();
    out
}

/// The tightest gap between different groups, if any come close.
pub fn smallest_gap(l: &Layout) -> Option<f64> {
    let c = things(l);
    near_pairs(&c, 20.0 * l.task.limits.gap).into_iter().map(|(i, j)| (&c[i], &c[j]))
        .filter(|(a, b)| share_sheet(a, b) && (a.group != b.group || a.group.is_none()))
        .map(|(a, b)| a.shape.gap(&b.shape))
        .min_by(f64::total_cmp)
}

/// Whether every point of a path is this close to a terminal of its group.
fn within_reach(l: &Layout, group: usize, sheet: usize, points: &[P], reach: f64) -> bool {
    let ends: Vec<Shape> = l.placed().into_iter().filter(|t| t.group == Some(group) && t.on(sheet)).map(|t| t.shape).collect();
    points.windows(2).all(|w| {
        let n = (w[0].dist(w[1]) / 0.1).ceil().max(1.0) as usize;
        (0..=n).all(|k| {
            let f = k as f64 / n as f64;
            let q = p(w[0].x + (w[1].x - w[0].x) * f, w[0].y + (w[1].y - w[0].y) * f);
            ends.iter().any(|s| s.dist_pt(q) <= reach + EPS)
        })
    })
}

pub fn check(l: &Layout) -> Vec<Issue> {
    let (task, sp, lim) = (&l.task, &l.task.space, &l.task.limits);
    let mut out = vec![];
    let mut add = |rule, what, other, at, size: Option<(f64, f64)>| {
        out.push(Issue { rule, what, other, at, actual: size.map(|s| s.0), required: size.map(|s| s.1) })
    };
    let rings: Vec<Shape> = std::iter::once(&sp.boundary).chain(&sp.holes).map(|r| ring(r)).collect();
    let inside = |q: P| in_polygon(&sp.boundary, q) && !sp.holes.iter().any(|c| in_polygon(c, q));

    // Bodies. Rooms are shrunk by a hair so that they may share an edge.
    let mut rooms: Vec<(usize, usize, P, Shape)> = vec![];
    for i in 0..task.bodies.len() {
        match (l.room(i), l.poses[i]) {
            (Some(s), Some(pose)) => {
                let mid = p((s.core[0].x + s.core[2].x) / 2.0, (s.core[0].y + s.core[2].y) / 2.0);
                rooms.push((i, task.face(pose.flipped), mid, s.map(|q| p(q.x + (mid.x - q.x) * 1e-6, q.y + (mid.y - q.y) * 1e-6))));
            }
            _ => add(Rule::NotPlaced, What::Body(i), None, None, None),
        }
    }
    let block = |id: &u32| Some(What::Item(*id));
    for (k, (i, face, mid, s)) in rooms.iter().enumerate() {
        // Whoever fixed a body also chose what holes are beneath it.
        let edges = if task.bodies[*i].fixed.is_some() { &rings[..1] } else { &rings[..] };
        if !inside(*mid) || edges.iter().any(|e| s.gap(e) <= 0.0) {
            add(Rule::OutsideSpace, What::Body(*i), None, Some(*mid), None);
        }
        if let Some(side) = task.bodies[*i].against {
            let d = side.distance(&s.bbox(), &Bbox::of(&sp.boundary));
            if d > lim.side_reach + 1e-3 {
                add(Rule::AwayFromSide, What::Body(*i), None, Some(*mid), Some((d, lim.side_reach)));
            }
        }
        for (j, face2, _, s2) in &rooms[k + 1..] {
            if face == face2 && s.gap(s2) <= 0.0 {
                add(Rule::BodiesOverlap, What::Body(*i), Some(What::Body(*j)), Some(*mid), None);
            }
        }
        for (id, it) in &l.items {
            if let Item::Block { region, sheets, blocks } = it {
                if blocks.bodies && sheets.contains(face) && s.gap(&Shape::polygon(region)) <= 0.0 {
                    add(Rule::BlockedRegion, What::Body(*i), block(id), Some(*mid), None);
                }
            }
        }
    }

    // Paths, joints and terminals one at a time.
    for (id, it) in &l.items {
        if let Item::Path { group, sheet, width, points } = it {
            let need = task.groups[*group].min_width[*sheet];
            let neck = |n: &Neck| *width >= n.width - EPS && within_reach(l, *group, *sheet, points, n.reach);
            if *width < need - EPS && !task.groups[*group].neck.as_ref().is_some_and(neck) {
                add(Rule::TooNarrow, What::Item(*id), None, Some(points[0]), Some((*width, need)));
            }
        }
    }
    let mut length = vec![0.0; task.groups.len()];
    for it in l.items.values() {
        if let Item::Path { group, points, .. } = it {
            length[*group] += points.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>();
        }
    }
    for (g, group) in task.groups.iter().enumerate() {
        if length[g] > group.max_length + EPS {
            add(Rule::TooLong, What::Group(g), None, None, Some((length[g], group.max_length)));
        }
    }
    for tie in &task.ties {
        let at = |(b, t): (usize, usize)| l.poses[b].map(|q| q.apply(task.bodies[b].terminals[t].at));
        if let (Some(a), Some(b)) = (at(tie.ends[0]), at(tie.ends[1])) {
            if a.dist(b) > tie.most + EPS {
                let of = |r: (usize, usize)| What::Terminal(r.0, r.1);
                add(Rule::TooFar, of(tie.ends[0]), Some(of(tie.ends[1])), Some(a), Some((a.dist(b), tie.most)));
            }
        }
    }
    let c = things(l);
    for q in &c {
        let g = rings.iter().map(|e| q.shape.gap(e)).fold(f64::MAX, f64::min);
        if !inside(q.at) || g < lim.edge_gap - EPS {
            add(Rule::EdgeGap, q.what, None, Some(q.at), Some((g, lim.edge_gap)));
        }
        for (id, it) in &l.items {
            if let Item::Block { region, sheets, blocks } = it {
                let here = q.sheet.map_or(true, |s| sheets.contains(&s));
                let barred = match q.kind {
                    Kind::Terminal => false,
                    Kind::Path => blocks.paths,
                    Kind::Joint => blocks.paths || blocks.joints,
                };
                if here && barred && q.shape.gap(&Shape::polygon(region)) <= 0.0 {
                    add(Rule::BlockedRegion, q.what, block(id), Some(q.at), None);
                }
            }
        }
    }

    // Pairs. What touches is joined whatever group it claims to be in.
    let mut sets = DisjointSets::new(c.len());
    for (i, j) in near_pairs(&c, lim.gap.max(lim.joint_path_gap).max(lim.hole_gap)) {
        let (a, b) = (&c[i], &c[j]);
        if a.hole > 0.0 && b.hole > 0.0 {
            let g = a.at.dist(b.at) - a.hole - b.hole;
            if g < lim.hole_gap - EPS {
                add(Rule::HoleGap, a.what, Some(b.what), Some(a.at), Some((g, lim.hole_gap)));
            }
        }
        if !share_sheet(a, b) {
            continue;
        }
        let g = a.shape.gap(&b.shape);
        if g <= EPS {
            sets.join(i, j);
        }
        if a.group == b.group && a.group.is_some() {
            continue;
        }
        let mixed = matches!((a.kind, b.kind), (Kind::Joint, Kind::Path) | (Kind::Path, Kind::Joint));
        let need = if mixed { lim.joint_path_gap.max(lim.gap) } else { lim.gap };
        if g < need - EPS {
            add(if g <= EPS { Rule::Touching } else { Rule::Gap }, a.what, Some(b.what), Some(a.at), Some((g, need)));
        }
    }
    for (group, sheet, region) in l.fills() {
        let m = FillMap::new(l, group, sheet, region.as_deref());
        let mut first = HashMap::new();
        for (i, q) in c.iter().enumerate() {
            if q.group == Some(group) && q.sheet.map_or(true, |s| s == sheet) {
                // Joints are covered by the fill, without a gap.
                let hole = if q.kind == Kind::Terminal { q.hole } else { 0.0 };
                for k in if hole > 0.0 { m.weak(&q.shape, q.at) } else { vec![] } {
                    let helps = |o: &Thing| o.kind == Kind::Path && o.group == q.group && o.sheet == Some(sheet) && o.shape.gap(&q.shape) <= EPS && m.touching(&o.shape).contains(&k);
                    if !c.iter().any(helps) {
                        add(Rule::WeaklyHeld, q.what, None, Some(q.at), Some((1.0, 2.0)));
                    }
                }
                for piece in m.joined_to(&q.shape, q.at, hole) {
                    sets.join(*first.entry(piece).or_insert(i), i);
                }
            }
        }
    }
    let mut anchor: HashMap<usize, usize> = HashMap::new();
    for (i, q) in c.iter().enumerate() {
        if let (Kind::Terminal, Some(g)) = (q.kind, q.group.filter(|g| !task.later.contains(g))) {
            let k = *anchor.entry(g).or_insert(i);
            if !sets.joined(k, i) {
                add(Rule::NotLinked, q.what, Some(c[k].what), Some(q.at), None);
            }
        }
    }
    for pair in &task.pairs {
        let of = |r: (usize, usize)| What::Terminal(r.0, r.1);
        let all = matches(l, pair);
        let add = |rule, m: Option<&Match>, size: fn(&Match) -> f64, most: f64, out: &mut Vec<Issue>| {
            if let Some(m) = m.filter(|m| size(m) > most + EPS) {
                out.push(Issue { rule, what: of(m.from[0]), other: Some(of(m.to[0])), at: None, actual: Some(size(m)), required: Some(most) });
            }
        };
        add(Rule::Unmatched, all.iter().max_by(|a, b| a.skew().total_cmp(&b.skew())), Match::skew, pair.max_skew, &mut out);
        add(Rule::Apart, all.iter().max_by(|a, b| a.loose.total_cmp(&b.loose)), |m| m.loose, pair.max_loose, &mut out);
    }
    out
}
