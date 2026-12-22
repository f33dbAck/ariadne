//! Every shape is a "core" (point, line or polygon) grown by a
//! radius. Gaps between shapes are then exact, including round ends/corners.

pub const EPS: f64 = 1e-6;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct P {
    pub x: f64,
    pub y: f64,
}
impl From<[f64; 2]> for P {
    fn from(a: [f64; 2]) -> P {
        P { x: a[0], y: a[1] }
    }
}
impl From<P> for [f64; 2] {
    fn from(p: P) -> Self {
        [p.x, p.y]
    }
}
pub fn p(x: f64, y: f64) -> P {
    P { x, y }
}
impl P {
    pub fn dist(self, o: P) -> f64 {
        let (x, y) = (self.x - o.x, self.y - o.y);
        (x * x + y * y).sqrt()
    }
    /// Rotate about the origin by degrees, counter-clockwise as seen on screen.
    pub fn rot(self, deg: f64) -> P {
        // Exact values at right angles keep parts on the grid.
        let (s, c) = match deg.rem_euclid(360.0) {
            0.0 => (0.0, 1.0),
            90.0 => (1.0, 0.0),
            180.0 => (0.0, -1.0),
            270.0 => (-1.0, 0.0),
            d => d.to_radians().sin_cos(),
        };
        p(self.x * c + self.y * s, -self.x * s + self.y * c)
    }
    pub fn add(self, o: P) -> P {
        p(self.x + o.x, self.y + o.y)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Bbox {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
}
impl Bbox {
    pub fn of(pts: &[P]) -> Bbox {
        let mut b = Bbox { x0: f64::MAX, y0: f64::MAX, x1: f64::MIN, y1: f64::MIN };
        for q in pts {
            b.x0 = b.x0.min(q.x);
            b.y0 = b.y0.min(q.y);
            b.x1 = b.x1.max(q.x);
            b.y1 = b.y1.max(q.y);
        }
        b
    }
    pub fn grow(self, d: f64) -> Bbox {
        Bbox { x0: self.x0 - d, y0: self.y0 - d, x1: self.x1 + d, y1: self.y1 + d }
    }
    /// Lower bound on the distance between anything inside the two boxes.
    pub fn gap(&self, o: &Bbox) -> f64 {
        let dx = (o.x0 - self.x1).max(self.x0 - o.x1).max(0.0);
        let dy = (o.y0 - self.y1).max(self.y0 - o.y1).max(0.0);
        dx.hypot(dy)
    }
}

#[derive(Clone, Debug)]
pub struct Shape {
    pub core: Vec<P>,
    /// true: `core` is a filled polygon; false: an open line (or single point).
    pub closed: bool,
    pub r: f64,
}

impl Shape {
    pub fn disc(c: P, r: f64) -> Shape {
        Shape { core: vec![c], closed: false, r }
    }
    pub fn path(pts: &[P], width: f64) -> Shape {
        Shape { core: pts.to_vec(), closed: false, r: width / 2.0 }
    }
    pub fn polygon(pts: &[P]) -> Shape {
        Shape { core: pts.to_vec(), closed: true, r: 0.0 }
    }
    pub fn bbox(&self) -> Bbox {
        Bbox::of(&self.core).grow(self.r)
    }
    pub fn map(&self, f: impl Fn(P) -> P) -> Shape {
        Shape { core: self.core.iter().map(|&q| f(q)).collect(), closed: self.closed, r: self.r }
    }
    fn edges(&self) -> impl Iterator<Item = (P, P)> + '_ {
        let n = self.core.len();
        let m = if n == 1 { 1 } else if self.closed { n } else { n - 1 };
        (0..m).map(move |i| (self.core[i], self.core[(i + 1) % n]))
    }
    /// Distance from the shape's edge to a point; minus the depth if inside.
    pub fn dist_pt(&self, q: P) -> f64 {
        let d = self.edges().map(|(a, b)| seg_pt(a, b, q)).fold(f64::MAX, f64::min);
        if self.closed && in_polygon(&self.core, q) { -d - self.r } else { d - self.r }
    }
    /// Gap between two shapes; negative or zero means they touch.
    pub fn gap(&self, o: &Shape) -> f64 {
        let r = self.r + o.r;
        if (self.closed && in_polygon(&self.core, o.core[0])) || (o.closed && in_polygon(&o.core, self.core[0])) {
            return -r;
        }
        let mut d = f64::MAX;
        for (a, b) in self.edges() {
            for (c, e) in o.edges() {
                d = d.min(seg_seg(a, b, c, e));
            }
        }
        d - r
    }
}

pub fn seg_pt(a: P, b: P, q: P) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 == 0.0 { 0.0 } else { (((q.x - a.x) * dx + (q.y - a.y) * dy) / l2).clamp(0.0, 1.0) };
    q.dist(p(a.x + t * dx, a.y + t * dy))
}

fn cross(a: P, b: P, c: P) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

pub fn seg_seg(a: P, b: P, c: P, d: P) -> f64 {
    let (s1, s2) = (cross(a, b, c), cross(a, b, d));
    let (s3, s4) = (cross(c, d, a), cross(c, d, b));
    if s1 * s2 < 0.0 && s3 * s4 < 0.0 {
        return 0.0;
    }
    seg_pt(a, b, c).min(seg_pt(a, b, d)).min(seg_pt(c, d, a)).min(seg_pt(c, d, b))
}

/// True if the two segments cross at a point inside both.
pub fn crosses(a: P, b: P, c: P, d: P) -> bool {
    cross(a, b, c) * cross(a, b, d) < 0.0 && cross(c, d, a) * cross(c, d, b) < 0.0
}

/// The boundary line of a polygon, as an open shape with no thickness.
pub fn ring(pts: &[P]) -> Shape {
    let mut c = pts.to_vec();
    c.push(pts[0]);
    Shape { core: c, closed: false, r: 0.0 }
}

pub fn in_polygon(poly: &[P], q: P) -> bool {
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > q.y) != (b.y > q.y) && q.x < (b.x - a.x) * (q.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
        j = i;
    }
    inside
}

pub fn poly_area(poly: &[P]) -> f64 {
    let n = poly.len();
    (0..n).map(|i| poly[i].x * poly[(i + 1) % n].y - poly[(i + 1) % n].x * poly[i].y).sum::<f64>().abs() / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gaps_are_exact() {
        let a = Shape::path(&[p(0.0, 0.0), p(10.0, 0.0)], 0.2);
        assert!((a.gap(&Shape::disc(p(5.0, 1.0), 0.3)) - 0.6).abs() < 1e-12);
        let cross = Shape::path(&[p(5.0, -1.0), p(5.0, 1.0)], 0.2);
        assert!(a.gap(&cross) <= 0.0);
        let sq = Shape::polygon(&[p(0.0, 2.0), p(4.0, 2.0), p(4.0, 6.0), p(0.0, 6.0)]);
        assert!((a.gap(&sq) - 1.9).abs() < 1e-12);
        assert!(sq.gap(&Shape::disc(p(2.0, 4.0), 0.1)) < 0.0); // fully contained
        assert_eq!(sq.dist_pt(p(1.0, 4.0)), -1.0);
        // Corner to round pad is a diagonal distance.
        let g = sq.gap(&Shape::disc(p(7.0, 10.0), 1.0));
        assert!((g - 4.0).abs() < 1e-12);
    }

    #[test]
    fn rotation_matches_screen_direction() {
        let q = p(1.0, 0.0).rot(90.0);
        assert_eq!((q.x, q.y), (0.0, -1.0)); // right -> up, with y pointing down
        let r = p(1.0, 2.0).rot(30.0).rot(-30.0);
        assert!(r.dist(p(1.0, 2.0)) < 1e-12);
    }

    #[test]
    fn collinear_and_touching_segments() {
        assert_eq!(seg_seg(p(0., 0.), p(1., 0.), p(2., 0.), p(3., 0.)), 1.0);
        assert_eq!(seg_seg(p(0., 0.), p(2., 0.), p(1., 0.), p(3., 0.)), 0.0);
        assert_eq!(seg_seg(p(0., 0.), p(2., 0.), p(1., 0.), p(1., 3.)), 0.0);
    }
}
