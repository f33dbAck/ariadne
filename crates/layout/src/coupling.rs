//! How strongly groups influence each other through the field between them.
//!
//! Each sheet is treated as conductors above the nearest solid or filled sheet.
//! Gaps in that sheet are ignored. On a sheet that is itself filled, the fill
//! around a conductor counts as a plane one fill gap away, which errs high.
use crate::model::{Item, Layout};
use maths::field::{capacitance, Patch, Slab};
use maths::geom::{p, Bbox, Shape, P};

/// Capacitance in pF between each pair of groups, for lengths in mm.
pub fn coupling(l: &Layout, step: f64) -> Vec<Vec<f64>> {
    let task = &l.task;
    let n = task.groups.len();
    let mut out = vec![vec![0.0; n]; n];
    let fills = l.fills();
    let plane = |s: usize| fills.iter().find(|f| f.1 == s && f.2.is_none()).map(|f| f.0);
    let sheets = &task.space.sheets;
    let depth = |s: usize| sheets[..s].iter().map(|q| q.gap_below).sum::<f64>();
    for s in (0..sheets.len()).filter(|&s| sheets[s].solid.is_none()) {
        let below = (0..sheets.len()).filter(|&k| k != s).filter_map(|k| plane(k).map(|g| (g, (depth(k) - depth(s)).abs()))).min_by(|a, b| a.1.total_cmp(&b.1));
        let (reference, thickness) = match plane(s) {
            Some(g) => (Some(g), task.limits.fill_gap),
            None => below.map_or((None, 1e3), |(g, d)| (Some(g), d)),
        };
        let patches = patches(l, s, step);
        // Only the groups present, numbered without gaps.
        let mut here: Vec<usize> = patches.iter().map(|q| q.conductor).collect();
        here.sort_unstable();
        here.dedup();
        let local: Vec<Patch> = patches.iter().map(|q| Patch { conductor: here.binary_search(&q.conductor).unwrap(), ..*q }).collect();
        let Some(c) = capacitance(&local, here.len(), &Slab { thickness, permittivity: task.space.permittivity }) else { continue };
        for (i, &a) in here.iter().enumerate() {
            if a >= n {
                continue; // a terminal without a group
            }
            for (j, &b) in here.iter().enumerate() {
                if a != b && b < n {
                    out[a][b] -= c[i][j];
                }
            }
            if let Some(r) = reference.filter(|&r| r != a) {
                let to_plane: f64 = c[i].iter().sum();
                out[a][r] += to_plane;
                out[r][a] += to_plane;
            }
        }
    }
    out
}

/// The task's couplings added up, with their signs.
pub fn harm(l: &Layout, step: f64) -> f64 {
    if l.task.couplings.is_empty() {
        return 0.0;
    }
    let c = coupling(l, step);
    l.task.couplings.iter().map(|&(a, b, w)| w * c[a][b]).sum()
}

/// Cuts everything on a sheet into patches about `step` across, without
/// covering any spot of a group twice.
fn patches(l: &Layout, sheet: usize, step: f64) -> Vec<Patch> {
    let mut out: Vec<Patch> = vec![];
    let mut solid: Vec<(usize, Shape, Bbox)> = vec![];
    let mut loose = l.task.groups.len();
    for t in l.placed().into_iter().filter(|t| t.on(sheet)) {
        let conductor = t.group.unwrap_or_else(|| {
            loose += 1;
            loose - 1
        });
        let b = t.shape.bbox();
        let cuts = |len: f64| (len / step).round().max(1.0);
        let (nx, ny) = (cuts(b.x1 - b.x0), cuts(b.y1 - b.y0));
        let (dx, dy) = ((b.x1 - b.x0) / nx, (b.y1 - b.y0) / ny);
        for i in 0..nx as usize {
            for j in 0..ny as usize {
                let at = p(b.x0 + (i as f64 + 0.5) * dx, b.y0 + (j as f64 + 0.5) * dy);
                if t.shape.dist_pt(at) <= 0.0 {
                    out.push(Patch { at, area: dx * dy, conductor });
                }
            }
        }
        solid.push((conductor, t.shape, b));
    }
    for it in l.items.values() {
        match it {
            Item::Joint { group, at } => {
                let r = l.task.limits.joint_radius;
                let half = r * std::f64::consts::PI.sqrt() / 4.0;
                add(&mut out, &solid, *group, half * half * 4.0, [(-half, -half), (half, -half), (half, half), (-half, half)].map(|(x, y)| at.add(p(x, y))));
                let s = Shape::disc(*at, r);
                solid.push((*group, s.clone(), s.bbox()));
            }
            Item::Path { group, sheet: s, width, points } if *s == sheet => {
                let across = (width / step).round().max(1.0);
                let size = width / across;
                for w in points.windows(2) {
                    let len = w[0].dist(w[1]);
                    let along = (len / size).round().max(1.0);
                    let (ux, uy) = ((w[1].x - w[0].x) / len, (w[1].y - w[0].y) / len);
                    let cells = (0..along as usize).flat_map(|i| (0..across as usize).map(move |j| (i, j))).map(|(i, j)| {
                        let (a, c) = ((i as f64 + 0.5) * len / along, (j as f64 + 0.5) * size - width / 2.0);
                        p(w[0].x + ux * a - uy * c, w[0].y + uy * a + ux * c)
                    });
                    add(&mut out, &solid, *group, len / along * size, cells);
                    let s = Shape::path(w, *width);
                    solid.push((*group, s.clone(), s.bbox()));
                }
            }
            _ => {}
        }
    }
    out
}

fn add(out: &mut Vec<Patch>, solid: &[(usize, Shape, Bbox)], conductor: usize, area: f64, cells: impl IntoIterator<Item = P>) {
    for at in cells {
        let covered = solid.iter().any(|(g, s, b)| *g == conductor && at.x >= b.x0 && at.x <= b.x1 && at.y >= b.y0 && at.y <= b.y1 && s.dist_pt(at) <= 0.0);
        if !covered {
            out.push(Patch { at, area, conductor });
        }
    }
}
