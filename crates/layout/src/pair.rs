//! Two groups whose paths should run side by side and be equally long.
//!
//! The terminals of a pair are matched into *stages*, one of each group, such
//! as both ends of a cable at one plug. Lengths are compared between stages.
use crate::model::{Item, Layout, Limits, Pair, Placed};
use maths::geom::{p, seg_pt, seg_seg, P};

/// Matches the terminals of the two groups: first within a body, then by distance.
pub fn stages(terminals: &[Placed], pair: &Pair) -> Vec<[usize; 2]> {
    let of = |g: usize| (0..terminals.len()).filter(move |&i| terminals[i].group == Some(g));
    let mut near: Vec<(bool, f64, [usize; 2])> = of(pair.groups[0])
        .flat_map(|i| of(pair.groups[1]).map(move |j| [i, j]))
        .map(|[i, j]| (terminals[i].body != terminals[j].body, terminals[i].at.dist(terminals[j].at), [i, j]))
        .collect();
    near.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.cmp(&b.2)));
    let mut out: Vec<[usize; 2]> = vec![];
    for (_, _, s) in near {
        if out.iter().all(|o| o[0] != s[0] && o[1] != s[1]) {
            out.push(s);
        }
    }
    out
}

/// A straight piece of path.
#[derive(Clone, Copy, Debug)]
pub struct Line {
    pub sheet: usize,
    pub a: P,
    pub b: P,
    pub half: f64,
}

/// The distance along the links of one group between its terminals.
pub struct Lengths {
    lines: Vec<Line>,
    /// Neighbours of each node: node, distance, line. Terminals come first.
    next: Vec<Vec<(usize, f64, Option<usize>)>>,
}

impl Lengths {
    pub fn new(lines: Vec<Line>, joints: &[P], terminals: &[&Placed], lim: &Limits) -> Lengths {
        let mut at: Vec<(P, Option<usize>)> = terminals.iter().map(|t| (t.at, t.sheet)).collect();
        at.extend(joints.iter().map(|&j| (j, None)));
        let first_end = at.len();
        at.extend(lines.iter().flat_map(|l| [(l.a, Some(l.sheet)), (l.b, Some(l.sheet))]));
        let mut next = vec![vec![]; at.len()];
        let mut link = |i: usize, j: usize, d: f64, line: Option<usize>| {
            next[i].push((j, d, line));
            next[j].push((i, d, line));
        };
        let share = |a: Option<usize>, b: Option<usize>| a.is_none() || b.is_none() || a == b;
        // Ends that lie in a terminal or a joint, or on each other.
        for i in first_end..at.len() {
            for (j, q) in at[..i].iter().enumerate() {
                let d = at[i].0.dist(q.0);
                let reach = match j {
                    _ if j < terminals.len() => terminals[j].shape.dist_pt(at[i].0) <= lines[(i - first_end) / 2].half,
                    _ if j < first_end => d <= lim.joint_radius,
                    _ => d <= 1e-6,
                };
                if reach && share(at[i].1, q.1) {
                    link(i, j, d, None);
                }
            }
        }
        // Whatever sits along a line divides it.
        for (k, l) in lines.iter().enumerate() {
            let len = l.a.dist(l.b);
            let along = |q: P| if len == 0.0 { 0.0 } else { (((q.x - l.a.x) * (l.b.x - l.a.x) + (q.y - l.a.y) * (l.b.y - l.a.y)) / len).clamp(0.0, len) };
            let mut stops = vec![(0.0, first_end + 2 * k, 0.0), (len, first_end + 2 * k + 1, 0.0)];
            for (i, q) in at.iter().enumerate().filter(|(i, q)| *i >= terminals.len() && *i != first_end + 2 * k && *i != first_end + 2 * k + 1 && share(q.1, Some(l.sheet))) {
                let off = seg_pt(l.a, l.b, q.0);
                if off <= l.half {
                    stops.push((along(q.0), i, off));
                }
            }
            stops.sort_by(|a, b| a.0.total_cmp(&b.0));
            for w in stops.windows(2) {
                link(w[0].1, w[1].1, w[1].0 - w[0].0 + w[0].2 + w[1].2, Some(k));
            }
        }
        Lengths { lines, next }
    }

    /// Length from one terminal to another, and the lines on the way.
    pub fn between(&self, from: usize, to: usize) -> Option<(f64, Vec<usize>)> {
        let mut best = vec![(f64::MAX, usize::MAX, None); self.next.len()];
        let mut open = vec![from];
        best[from].0 = 0.0;
        while !open.is_empty() {
            let k = (0..open.len()).min_by(|&a, &b| best[open[a]].0.total_cmp(&best[open[b]].0)).unwrap();
            let n = open.swap_remove(k);
            for &(m, d, line) in &self.next[n] {
                let t = best[n].0 + d;
                if t < best[m].0 - 1e-12 {
                    best[m] = (t, n, line);
                    open.push(m);
                }
            }
        }
        if best[to].0 == f64::MAX {
            return None;
        }
        let (mut used, mut n) = (vec![], to);
        while n != from {
            used.extend(best[n].2);
            n = best[n].1;
        }
        used.dedup();
        Some((best[to].0, used))
    }

    pub fn lines(&self) -> &[Line] {
        &self.lines
    }
}

/// How well a pair is matched between two of its stages.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Match {
    /// Terminals, as body and terminal number: from and to, for each group.
    pub from: [(usize, usize); 2],
    pub to: [(usize, usize); 2],
    pub length: [f64; 2],
    /// The longest stretch, added up, that either path runs without the other beside it.
    pub loose: f64,
}
impl Match {
    pub fn skew(&self) -> f64 {
        (self.length[0] - self.length[1]).abs()
    }
}

pub fn links_of(l: &Layout, group: usize) -> (Vec<Line>, Vec<P>) {
    let (mut lines, mut joints) = (vec![], vec![]);
    for it in l.items.values() {
        match it {
            Item::Path { group: g, sheet, width, points } if *g == group => {
                lines.extend(points.windows(2).map(|w| Line { sheet: *sheet, a: w[0], b: w[1], half: width / 2.0 }));
            }
            Item::Joint { group: g, at } if *g == group => joints.push(*at),
            _ => {}
        }
    }
    (lines, joints)
}

/// The length of `line` that has none of `other` within `reach` of it.
fn alone(line: &Line, other: &[Line], reach: f64) -> f64 {
    let len = line.a.dist(line.b);
    let n = (len / 0.1).ceil().max(1.0) as usize;
    let near: Vec<&Line> = other.iter().filter(|o| o.sheet == line.sheet && seg_seg(line.a, line.b, o.a, o.b) <= reach).collect();
    let free = (0..n).filter(|k| {
        let t = (*k as f64 + 0.5) / n as f64;
        let q = p(line.a.x + (line.b.x - line.a.x) * t, line.a.y + (line.b.y - line.a.y) * t);
        near.iter().all(|o| seg_pt(o.a, o.b, q) > reach)
    });
    len * free.count() as f64 / n as f64
}

/// Compares the two groups between every two stages that both link.
pub fn matches(l: &Layout, pair: &Pair) -> Vec<Match> {
    compare(&l.placed(), pair, pair.groups.map(|g| links_of(l, g)), &l.task.limits)
}

/// The same for links that aren't part of a layout yet.
pub fn compare(placed: &[Placed], pair: &Pair, links: [(Vec<Line>, Vec<P>); 2], lim: &Limits) -> Vec<Match> {
    let stages = stages(placed, pair);
    let mine: Vec<Vec<&Placed>> = (0..2).map(|k| stages.iter().map(|s| &placed[s[k]]).collect()).collect();
    let sides: Vec<Lengths> = links.into_iter().zip(&mine).map(|((lines, joints), t)| Lengths::new(lines, &joints, t, lim)).collect();
    let name = |t: &Placed| (t.body, t.terminal);
    let mut out = vec![];
    for i in 0..stages.len() {
        for j in 0..i {
            let (Some(a), Some(b)) = (sides[0].between(j, i), sides[1].between(j, i)) else { continue };
            let loose = |k: usize, used: &[usize]| {
                used.iter().map(|&u| {
                    let line = &sides[k].lines()[u];
                    let other = sides[1 - k].lines();
                    let widest = other.iter().map(|o| o.half).fold(line.half, f64::max);
                    alone(line, other, line.half + widest + pair.gap * 1.25)
                }).sum::<f64>()
            };
            out.push(Match {
                from: [0, 1].map(|k| name(mine[k][j])),
                to: [0, 1].map(|k| name(mine[k][i])),
                length: [a.0, b.0],
                loose: loose(0, &a.1).max(loose(1, &b.1)),
            });
        }
    }
    out
}

/// Makes a straight line longer by `extra` with bumps of up to `high` whose
/// sides are `apart` from each other. They go on the left if `side` is 1 and on
/// the right if it is -1; `place` says where along the line, from 0 to 1. None
/// if they don't fit.
pub fn bumps(a: P, b: P, extra: f64, high: f64, apart: f64, side: f64, place: f64) -> Option<Vec<P>> {
    // Corners are cut off, which costs this much length per bump and cut.
    let lost = 4.0 * (2.0 - 2f64.sqrt());
    let most = apart / 4.0;
    let n = (extra / (2.0 * high - lost * most)).ceil().max(1.0);
    let cut = most.min(extra / n / (4.0 - lost));
    let h = (extra / n + lost * cut) / 2.0;
    let (len, each) = (a.dist(b), 2.0 * apart);
    if n * each > len {
        return None;
    }
    let u = p((b.x - a.x) / len, (b.y - a.y) / len);
    let at = |along: f64, up: f64| a.add(p(u.x * along + u.y * up * side, u.y * along - u.x * up * side));
    let start = (len - n * each) * place + apart / 2.0;
    let mut out = vec![a];
    for k in 0..n as usize {
        let (s, e) = (start + k as f64 * each, start + k as f64 * each + apart);
        out.extend([at(s - cut, 0.0), at(s, cut), at(s, h - cut), at(s + cut, h), at(e - cut, h), at(e, h - cut), at(e, cut), at(e + cut, 0.0)]);
    }
    out.push(b);
    out.dedup_by(|a, b| a.dist(*b) < 1e-9);
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn length(v: &[P]) -> f64 {
        v.windows(2).map(|w| w[0].dist(w[1])).sum()
    }

    #[test]
    fn bumps_add_exactly_what_is_asked() {
        for extra in [0.05, 0.3, 1.0, 2.7, 9.0] {
            let v = bumps(p(1., 1.), p(9., 7.), extra, 0.8, 0.3, 1.0, 0.5).unwrap();
            assert!((length(&v) - 10.0 - extra).abs() < 1e-9);
        }
        assert!(bumps(p(0., 0.), p(1., 0.), 3.0, 0.8, 0.4, 1.0, 0.5).is_none());
    }
}
