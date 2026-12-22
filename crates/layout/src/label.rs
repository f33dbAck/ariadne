//! Finds places for labels, so that each one can be read and clearly belongs to
//! its owner.
//!
//! Every label gets a list of possible places. Choosing one for each, so that
//! none overlap, is point-feature label placement, solved by annealing
//! (Christensen, Marks and Shieber 1995).
use maths::geom::{in_polygon, p, Bbox, Shape, P};
use maths::minimise::{Energy, Minimiser};
use maths::rng::Rng;

#[derive(Clone, Debug)]
pub struct Tag {
    /// The box around what the label names.
    pub owner: Bbox,
    /// The face the owner is on: 0 or 1.
    pub face: usize,
    /// The owner can be seen on the other face too.
    pub through: bool,
    /// Size of the text when it runs along x.
    pub width: f64,
    pub height: f64,
}

/// Where labels can go. Each entry of a pair is one face.
#[derive(Clone, Debug, Default)]
pub struct Scene {
    pub boundary: Vec<P>,
    pub holes: Vec<Vec<P>>,
    pub obstacles: [Vec<Shape>; 2],
    /// Kept free around a label, and between it and the boundary.
    pub gap: f64,
    pub edge_gap: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    pub at: P,
    /// Runs along y instead of x.
    pub upright: bool,
    pub face: usize,
}

/// Farthest a label may be from its owner on the same face.
const REACH: f64 = 1.0;
const GRID: f64 = 0.1;
/// Costs, in units of distance: a missing label is worse than any place, and an
/// overlap is worse than leaving both labels out.
const OTHER_FACE: f64 = 5.0;
const MISSING: f64 = 1e3;
const OVERLAP: f64 = 1e4;

pub fn area(q: &Place, t: &Tag) -> Bbox {
    let (w, h) = if q.upright { (t.height, t.width) } else { (t.width, t.height) };
    Bbox { x0: q.at.x - w / 2.0, y0: q.at.y - h / 2.0, x1: q.at.x + w / 2.0, y1: q.at.y + h / 2.0 }
}

fn corners(b: &Bbox) -> [P; 4] {
    [p(b.x0, b.y0), p(b.x1, b.y0), p(b.x1, b.y1), p(b.x0, b.y1)]
}
fn centre(b: &Bbox) -> P {
    p((b.x0 + b.x1) / 2.0, (b.y0 + b.y1) / 2.0)
}

impl Scene {
    /// Whether a label here is inside the boundary and clear of all obstacles.
    pub fn is_free(&self, q: &Place, t: &Tag) -> bool {
        const TOL: f64 = 1e-6;
        let b = area(q, t);
        let shape = Shape::polygon(&corners(&b));
        self.obstacles[q.face].iter().all(|o| o.bbox().gap(&b) >= self.gap - TOL || o.gap(&shape) >= self.gap - TOL)
            && in_polygon(&self.boundary, q.at)
            && !self.holes.iter().any(|h| in_polygon(h, q.at))
            && std::iter::once(&self.boundary).chain(&self.holes).all(|r| maths::geom::ring(r).gap(&shape) >= self.edge_gap - TOL)
    }

    pub fn overlap(&self, a: (&Place, &Tag), b: (&Place, &Tag)) -> bool {
        a.0.face == b.0.face && area(a.0, a.1).gap(&area(b.0, b.1)) < self.gap - 1e-6
    }

    /// Everywhere label `i` could go, with the cost of each place.
    fn places(&self, tags: &[Tag], i: usize) -> Vec<(Place, f64)> {
        let t = &tags[i];
        let mut out = vec![];
        for (upright, face) in [(false, t.face), (true, t.face), (false, 1 - t.face), (true, 1 - t.face)] {
            let same = face == t.face;
            let half = if upright { (t.height / 2.0, t.width / 2.0) } else { (t.width / 2.0, t.height / 2.0) };
            let middle = centre(&t.owner);
            let span = |a: f64, b: f64, half: f64| ((b - a) / 2.0 + half + REACH) / GRID;
            let (nx, ny) = (span(t.owner.x0, t.owner.x1, half.0), span(t.owner.y0, t.owner.y1, half.1));
            for a in -(nx as i64)..=nx as i64 {
                for b in -(ny as i64)..=ny as i64 {
                    let q = Place { at: p(middle.x + a as f64 * GRID, middle.y + b as f64 * GRID), upright, face };
                    let own = area(&q, t);
                    let inside = |o: &Tag| Bbox::of(&[q.at]).gap(&o.owner) <= 0.0;
                    // Right behind its owner.
                    let behind = !same && inside(t);
                    let d = own.gap(&t.owner);
                    // Or beside it, clearly nearer to it than to anything else
                    // seen on this face, and not behind something else.
                    let near = |o: &Tag| if o.face == face || o.through { own.gap(&o.owner) < d + 2.0 * GRID } else { inside(o) };
                    if !behind && (d > REACH || !(same || t.through) || tags.iter().enumerate().any(|(k, o)| k != i && near(o))) {
                        continue;
                    }
                    let cost = d + if same { 0.1 * q.at.dist(middle) } else { OTHER_FACE + q.at.dist(middle) } + if upright { 0.2 } else { 0.0 };
                    if self.is_free(&q, t) {
                        out.push((q, cost));
                    }
                }
            }
        }
        out
    }

    /// One place per tag, or None where nothing suitable is left.
    pub fn place(&self, tags: &[Tag], method: &dyn Minimiser, seed: u64) -> Vec<Option<Place>> {
        let options: Vec<_> = (0..tags.len()).map(|i| self.places(tags, i)).collect();
        let movable: Vec<usize> = (0..tags.len()).filter(|&i| !options[i].is_empty()).collect();
        let mut s = Search { scene: self, tags, options: &options, movable: &movable, chosen: vec![None; tags.len()], last: (0, None) };
        if !movable.is_empty() {
            method.run(&mut s, &mut Rng::new(seed));
        }
        // Annealing may end with an overlap; a missing label is better.
        for i in 0..tags.len() {
            if s.cost(i) >= OVERLAP {
                s.chosen[i] = None;
            }
        }
        (0..tags.len()).map(|i| s.chosen[i].map(|k| options[i][k].0)).collect()
    }
}

struct Search<'a> {
    scene: &'a Scene,
    tags: &'a [Tag],
    options: &'a [Vec<(Place, f64)>],
    movable: &'a [usize],
    chosen: Vec<Option<usize>>,
    last: (usize, Option<usize>),
}
impl Search<'_> {
    fn cost(&self, i: usize) -> f64 {
        let Some(k) = self.chosen[i] else { return MISSING };
        let (q, c) = &self.options[i][k];
        let hits = self.movable.iter().filter(|&&j| {
            j != i && self.chosen[j].is_some_and(|m| self.scene.overlap((q, &self.tags[i]), (&self.options[j][m].0, &self.tags[j])))
        });
        c + OVERLAP * hits.count() as f64
    }
}
impl Energy for Search<'_> {
    fn change(&mut self, rng: &mut Rng, _: f64) -> f64 {
        let i = self.movable[rng.below(self.movable.len())];
        let before = self.cost(i);
        self.last = (i, self.chosen[i]);
        self.chosen[i] = if rng.f() < 0.02 { None } else { Some(rng.below(self.options[i].len())) };
        self.cost(i) - before
    }
    fn undo(&mut self) {
        self.chosen[self.last.0] = self.last.1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use maths::minimise::Annealing;

    const METHOD: Annealing = Annealing { steps: 40_000, hot: 1e3, cold: 0.02 };
    fn scene(w: f64, h: f64) -> Scene {
        Scene { boundary: vec![p(0., 0.), p(w, 0.), p(w, h), p(0., h)], gap: 0.1, edge_gap: 0.1, ..Default::default() }
    }
    fn tag(x: f64, y: f64) -> Tag {
        Tag { owner: Bbox { x0: x - 1.0, y0: y - 0.5, x1: x + 1.0, y1: y + 0.5 }, face: 0, through: false, width: 1.8, height: 1.2 }
    }
    fn blocked(mut s: Scene, tags: &[Tag]) -> Scene {
        s.obstacles[0] = tags.iter().map(|t| Shape::polygon(&corners(&t.owner))).collect();
        s
    }

    #[test]
    fn labels_sit_beside_their_owners_when_there_is_room() {
        let tags = [tag(4., 4.), tag(10., 4.), tag(4., 9.), tag(10., 9.)];
        let s = blocked(scene(14., 13.), &tags);
        let r: Vec<Place> = s.place(&tags, &METHOD, 1).into_iter().map(|q| q.unwrap()).collect();
        for (i, q) in r.iter().enumerate() {
            assert!(q.face == 0 && s.is_free(q, &tags[i]) && area(q, &tags[i]).gap(&tags[i].owner) < 0.5, "{q:?}");
            assert!((0..i).all(|j| !s.overlap((q, &tags[i]), (&r[j], &tags[j]))));
        }
    }

    #[test]
    fn crowded_labels_go_behind_or_are_left_out() {
        let tags = [tag(1.2, 0.7), tag(1.2, 1.9)];
        let s = blocked(scene(2.4, 3.0), &tags);
        assert!(s.place(&tags, &METHOD, 1).iter().all(|q| q.unwrap().face == 1));
        // Room for only one of the two.
        let tight = blocked(scene(2.4, 1.9), &tags[..1]);
        assert_eq!(tight.place(&[tags[0].clone(), tag(1.2, 1.2)], &METHOD, 1).iter().flatten().count(), 1);
    }
}
