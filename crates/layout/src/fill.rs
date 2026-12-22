//! Works out what is left of a fill once it keeps its distance from everything
//! else, and which pieces of it hang together, by sampling a fine grid.
use crate::model::{Item, Layout};
use maths::geom::{in_polygon, p, ring, Bbox, Shape, P};

pub struct FillMap {
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    step: f64,
    /// 0 = empty, otherwise the number of the connected piece.
    piece: Vec<u32>,
    half: f64,
}

pub fn grid_dims(b: &Bbox, step: f64) -> (usize, usize) {
    (((b.x1 - b.x0) / step + 1e-6) as usize + 1, ((b.y1 - b.y0) / step + 1e-6) as usize + 1)
}

impl FillMap {
    pub fn new(l: &Layout, group: usize, sheet: usize, region: Option<&[P]>) -> FillMap {
        let (sp, lim) = (&l.task.space, &l.task.limits);
        let half = lim.fill_min_width / 2.0;
        let step = lim.fill_min_width / 2.5;
        let bb = Bbox::of(&sp.boundary);
        let (nx, ny) = grid_dims(&bb, step);
        let mut m = FillMap { x0: bb.x0, y0: bb.y0, nx, ny, step, piece: vec![1; nx * ny], half };
        let edge = lim.edge_gap + half;
        let rings: Vec<Shape> = std::iter::once(&sp.boundary).chain(&sp.holes).map(|r| ring(r)).collect();
        for j in 0..ny {
            for i in 0..nx {
                let q = m.at(i, j);
                let ok = in_polygon(&sp.boundary, q)
                    && !sp.holes.iter().any(|c| in_polygon(c, q))
                    && region.map_or(true, |r| in_polygon(r, q) && ring(r).dist_pt(q) >= half);
                if !ok || rings.iter().any(|r| r.dist_pt(q) < edge) {
                    m.piece[j * nx + i] = 0;
                }
            }
        }
        let gap = lim.fill_gap + half;
        for t in l.placed() {
            if t.group != Some(group) && t.on(sheet) {
                m.clear(&t.shape, gap);
            }
        }
        for it in l.items.values() {
            match it {
                Item::Path { group: g, sheet: s, width, points } if *g != group && *s == sheet => {
                    m.clear(&Shape::path(points, *width), gap)
                }
                Item::Joint { group: g, at } if *g != group => m.clear(&Shape::disc(*at, lim.joint_radius), gap),
                Item::Block { region, sheets, blocks } if sheets.contains(&sheet) && blocks.paths => {
                    m.clear(&Shape::polygon(region), half)
                }
                _ => {}
            }
        }
        m.label();
        m
    }

    fn at(&self, i: usize, j: usize) -> P {
        p(self.x0 + i as f64 * self.step, self.y0 + j as f64 * self.step)
    }

    fn each_near(&self, s: &Shape, d: f64, mut f: impl FnMut(usize)) {
        let b = s.bbox().grow(d);
        let lo = |v: f64| (v / self.step).floor().max(0.0) as usize;
        for j in lo(b.y0 - self.y0)..self.ny.min(lo(b.y1 - self.y0) + 2) {
            for i in lo(b.x0 - self.x0)..self.nx.min(lo(b.x1 - self.x0) + 2) {
                if s.dist_pt(self.at(i, j)) < d {
                    f(j * self.nx + i);
                }
            }
        }
    }

    fn clear(&mut self, s: &Shape, d: f64) {
        let mut hit = vec![];
        self.each_near(s, d, |k| hit.push(k));
        for k in hit {
            self.piece[k] = 0;
        }
    }

    fn label(&mut self) {
        let mut seen = vec![false; self.piece.len()];
        let mut next = 0;
        for s in 0..self.piece.len() {
            if self.piece[s] == 0 || seen[s] {
                continue;
            }
            next += 1;
            let mut stack = vec![s];
            seen[s] = true;
            while let Some(k) = stack.pop() {
                self.piece[k] = next;
                let (i, j) = (k % self.nx, k / self.nx);
                let mut go = |k: usize| {
                    if self.piece[k] != 0 && !seen[k] {
                        seen[k] = true;
                        stack.push(k);
                    }
                };
                if i > 0 { go(k - 1) }
                if i + 1 < self.nx { go(k + 1) }
                if j > 0 { go(k - self.nx) }
                if j + 1 < self.ny { go(k + self.nx) }
            }
        }
    }

    /// Pieces of the fill that a shape of the same group touches.
    pub fn touching(&self, s: &Shape) -> Vec<u32> {
        let mut v = vec![];
        self.each_near(s, self.half, |k| {
            if self.piece[k] != 0 && !v.contains(&self.piece[k]) {
                v.push(self.piece[k]);
            }
        });
        v
    }
}
