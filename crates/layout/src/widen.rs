//! Widens finished paths where there is room. Routing at one narrow width and
//! widening later lets a wide path still squeeze in at a crowded terminal.
//! Pairs keep the width they were matched with.
use crate::check::things;
use crate::model::{Item, Layout};
use maths::geom::{ring, Shape, P};

/// The room is measured for pieces of path at most this long.
const PIECE: f64 = 0.5;
/// Below this a change of width isn't worth it.
const STEP: f64 = 0.05;
/// The widths in use, as shares of the way from the narrowest to the best.
const LEVELS: [f64; 2] = [0.5, 1.0];

/// A path only gets wider where it can stay so for a length of `run`, or from
/// end to end if it is shorter than that. Otherwise it would look lumpy.
pub fn widen(l: &mut Layout, run: f64) {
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
            // A hair inside every limit.
            if half >= most / 2.0 { most } else { (half - 1e-4) * 2.0 }
        };
        let mut pieces: Vec<(P, P)> = vec![];
        for w in points.windows(2) {
            let n = (w[0].dist(w[1]) / PIECE).ceil().max(1.0) as usize;
            let at = |k: usize| if k == n { w[1] } else { P { x: w[0].x + (w[1].x - w[0].x) * k as f64 / n as f64, y: w[0].y + (w[1].y - w[0].y) * k as f64 / n as f64 } };
            pieces.extend((0..n).map(|k| (at(k), at(k + 1))));
        }
        let rooms: Vec<f64> = pieces.iter().map(|q| room(q.0, q.1)).collect();
        let sizes = even(&rooms, &pieces.iter().map(|q| q.0.dist(q.1)).collect::<Vec<_>>(), width, most, run);
        let mut out: Vec<(f64, Vec<P>)> = vec![];
        for (&(a, b), &size) in pieces.iter().zip(&sizes) {
            match out.last_mut() {
                Some((s, pts)) if *s == size => pts.push(b),
                _ => out.push((size, vec![a, b])),
            }
        }
        l.items.remove(&id);
        for (width, pts) in out {
            // Only corners and ends are kept.
            let inner = pts.windows(3).filter(|w| points.contains(&w[1])).map(|w| w[1]);
            let points = [pts[0]].into_iter().chain(inner).chain(pts.last().copied()).collect();
            l.add(Item::Path { group, sheet, width, points });
        }
    }
}

/// One width per piece: each the widest level that fits it and its neighbours
/// for a length of `run`.
fn even(rooms: &[f64], lengths: &[f64], width: f64, most: f64, run: f64) -> Vec<f64> {
    let mut out = vec![width; rooms.len()];
    let run = run.min(lengths.iter().sum::<f64>() - 1e-9);
    for size in LEVELS.map(|q| if q == 1.0 { most } else { ((width + (most - width) * q) * 1e3).floor() / 1e3 }).into_iter().filter(|s| *s == most || s - width >= STEP) {
        let mut k = 0;
        while k < rooms.len() {
            let end = (k..rooms.len()).find(|&i| rooms[i] < size).unwrap_or(rooms.len());
            if lengths[k..end].iter().sum::<f64>() >= run {
                out[k..end].fill(size);
            }
            k = end + 1;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::even;

    #[test]
    fn widths_only_change_for_a_good_stretch() {
        let rooms = [1.0, 1.0, 0.2, 1.0, 0.2, 0.7, 0.7, 0.7, 1.0, 0.7];
        let sizes = even(&rooms, &[1.0; 10], 0.2, 1.0, 2.0);
        // The lone wide pieces are left out; 0.7 only has room for the middle level.
        assert_eq!(sizes, [1.0, 1.0, 0.2, 0.2, 0.2, 0.6, 0.6, 0.6, 0.6, 0.6]);
        // A path shorter than the stretch is one width from end to end.
        assert_eq!(even(&[1.0, 0.7], &[0.5; 2], 0.2, 1.0, 2.0), [0.6, 0.6]);
        assert_eq!(even(&[1.0, 0.3], &[0.5; 2], 0.2, 1.0, 2.0), [0.2, 0.2]);
    }
}
