//! Widens finished paths where there is room. Routing at one narrow width and
//! widening later lets a wide path still squeeze in at a crowded terminal.
//! Pairs keep the width they were matched with.
use crate::check::things;
use crate::model::{Item, Layout};
use maths::geom::{ring, Shape, P};

/// Pieces of path at most this long get a width of their own.
const PIECE: f64 = 1.0;
/// Below this a change of width isn't worth it.
const STEP: f64 = 0.05;

pub fn widen(l: &mut Layout) {
    let task = l.task.clone();
    let (sp, lim) = (&task.space, &task.limits);
    let rims: Vec<Shape> = std::iter::once(&sp.boundary).chain(&sp.holes).map(|r| ring(r)).collect();
    let paths: Vec<u32> = l.items.iter().filter(|(_, i)| matches!(i, Item::Path { group, width, .. } if task.groups[*group].best_width > *width && !task.pairs.iter().any(|q| q.groups.contains(group)))).map(|(k, _)| *k).collect();
    for id in paths {
        // Looked up again each time, as earlier paths may be wider by now.
        let around = things(l);
        let Item::Path { group, sheet, width, points } = l.items[&id].clone() else { unreachable!() };
        let most = task.groups[group].best_width;
        let room = |a: P, b: P| {
            let line = Shape::path(&[a, b], 0.0);
            let mut half = most / 2.0;
            for r in &rims {
                half = half.min(line.gap(r) - lim.edge_gap);
            }
            for t in around.iter().filter(|t| t.group != Some(group) && t.sheet.map_or(true, |s| s == sheet)) {
                let gap = if t.is_joint() { lim.joint_path_gap.max(lim.gap) } else { lim.gap };
                if line.bbox().gap(&t.bbox) < half + gap {
                    half = half.min(line.gap(&t.shape) - gap);
                }
            }
            for it in l.items.values() {
                if let Item::Block { region, sheets, blocks } = it {
                    if blocks.paths && sheets.contains(&sheet) {
                        half = half.min(line.gap(&Shape::polygon(region)));
                    }
                }
            }
            if half >= most / 2.0 {
                return most;
            }
            // Rounded down, and a hair inside every limit.
            (((half - 1e-4) * 2.0 / STEP).floor() * STEP).max(width)
        };
        let mut out: Vec<(f64, Vec<P>)> = vec![];
        for w in points.windows(2) {
            let n = (w[0].dist(w[1]) / PIECE).ceil().max(1.0) as usize;
            let at = |k: usize| if k == n { w[1] } else { P { x: w[0].x + (w[1].x - w[0].x) * k as f64 / n as f64, y: w[0].y + (w[1].y - w[0].y) * k as f64 / n as f64 } };
            for k in 0..n {
                let (a, b) = (at(k), at(k + 1));
                let size = room(a, b);
                match out.last_mut() {
                    // Pieces of one straight line merge; so do corners.
                    Some((s, pts)) if *s == size => {
                        if k > 0 && pts.len() > 1 {
                            pts.pop();
                        }
                        pts.push(b);
                    }
                    _ => out.push((size, vec![a, b])),
                }
            }
        }
        l.items.remove(&id);
        for (width, points) in out {
            l.add(Item::Path { group, sheet, width, points });
        }
    }
}
