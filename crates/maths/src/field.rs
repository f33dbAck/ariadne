//! Electrostatics of flat conductors lying on an insulating slab that has a
//! grounded plane on its far side.
//!
//! Method of moments (Harrington 1968): each conductor is cut into small
//! patches of even charge, and the charges that give each conductor its
//! voltage are solved for. The slab and the plane enter through the image
//! series of Silvester 1968, "TEM wave properties of microstrip transmission
//! lines". Lengths are in mm and capacitances in pF.
use crate::geom::P;

/// Permittivity of free space in pF/mm.
pub const EPS0: f64 = 8.854_187_8e-3;

#[derive(Clone, Copy, Debug)]
pub struct Slab {
    pub thickness: f64,
    /// Relative permittivity.
    pub permittivity: f64,
}

/// A small, roughly square piece of a conductor.
#[derive(Clone, Copy, Debug)]
pub struct Patch {
    pub at: P,
    pub area: f64,
    pub conductor: usize,
}

/// Mean of 1/distance from a point to an evenly charged square of side `a`,
/// whose centre is `(x, y, z)` away.
fn square(x: f64, y: f64, z: f64, a: f64) -> f64 {
    if x * x + y * y + z * z > 16.0 * a * a {
        return 1.0 / (x * x + y * y + z * z).sqrt();
    }
    let part = |u: f64, v: f64| {
        let r = (u * u + v * v + z * z).sqrt();
        // Points in line with an edge would otherwise give 0 x log(0).
        u * (v + r).max(1e-300).ln() + v * (u + r).max(1e-300).ln() - if z > 0.0 { z * (u * v / (z * r)).atan() } else { 0.0 }
    };
    let (x0, x1, y0, y1) = (x - a / 2.0, x + a / 2.0, y - a / 2.0, y + a / 2.0);
    (part(x1, y1) - part(x0, y1) - part(x1, y0) + part(x0, y0)) / (a * a)
}

/// Potential of one patch at another per unit charge, times 2 pi eps0 (er + 1).
fn potential(p: &Patch, q: &Patch, s: &Slab, terms: usize) -> f64 {
    let b = (s.permittivity - 1.0) / (s.permittivity + 1.0);
    let (x, y) = ((p.at.x - q.at.x).abs(), (p.at.y - q.at.y).abs());
    let (a, c) = (p.area.sqrt(), q.area.sqrt());
    // Averaged both ways round, which keeps the matrix symmetric.
    let image = |n: usize| {
        let z = 2.0 * n as f64 * s.thickness;
        if a == c { square(x, y, z, a) } else { (square(x, y, z, a) + square(x, y, z, c)) / 2.0 }
    };
    let (mut sum, mut k, mut last) = (0.0, 1.0, image(0));
    for n in 1..=terms {
        let next = image(n);
        sum += k * (last - next);
        k *= -b;
        last = next;
    }
    sum
}

/// The capacitance matrix: entry (i, j) is the charge on conductor i when j is
/// at 1 V and all others are grounded. Off-diagonal entries are negative; a
/// row's sum is the capacitance from that conductor to the plane.
pub fn capacitance(patches: &[Patch], conductors: usize, slab: &Slab) -> Option<Vec<Vec<f64>>> {
    let n = patches.len();
    let b = (slab.permittivity - 1.0) / (slab.permittivity + 1.0);
    // Enough images for the alternating series to settle to about 1e-4.
    let terms = if b < 1e-9 { 1 } else { ((1e-4f64).ln() / b.ln()).ceil().clamp(2.0, 60.0) as usize };
    let mut a = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..=i {
            a[i * n + j] = potential(&patches[i], &patches[j], slab, terms);
        }
    }
    cholesky(&mut a, n)?;
    let scale = 2.0 * std::f64::consts::PI * EPS0 * (slab.permittivity + 1.0);
    let mut c = vec![vec![0.0; conductors]; conductors];
    let mut x = vec![0.0; n];
    for j in 0..conductors {
        for (v, p) in x.iter_mut().zip(patches) {
            *v = if p.conductor == j { 1.0 } else { 0.0 };
        }
        solve(&a, n, &mut x);
        for (v, p) in x.iter().zip(patches) {
            c[p.conductor][j] += v * scale;
        }
    }
    Some(c)
}

/// Replaces the lower half of a symmetric matrix by its Cholesky factor.
fn cholesky(a: &mut [f64], n: usize) -> Option<()> {
    for i in 0..n {
        let (done, row) = a.split_at_mut(i * n);
        let row = &mut row[..n];
        for j in 0..i {
            let other = &done[j * n..j * n + n];
            row[j] = (row[j] - dot(&row[..j], &other[..j])) / other[j];
        }
        let d = row[i] - dot(&row[..i], &row[..i]);
        if d <= 0.0 {
            return None;
        }
        row[i] = d.sqrt();
    }
    Some(())
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut s = [0.0; 8];
    let (ca, cb) = (a.chunks_exact(8), b.chunks_exact(8));
    let rest: f64 = ca.remainder().iter().zip(cb.remainder()).map(|(x, y)| x * y).sum();
    for (x, y) in ca.zip(cb) {
        for k in 0..8 {
            s[k] += x[k] * y[k];
        }
    }
    s.iter().sum::<f64>() + rest
}

fn solve(l: &[f64], n: usize, x: &mut [f64]) {
    for i in 0..n {
        x[i] = (x[i] - dot(&l[i * n..i * n + i], &x[..i])) / l[i * n + i];
    }
    for i in (0..n).rev() {
        x[i] /= l[i * n + i];
        let v = x[i];
        for (k, y) in x[..i].iter_mut().enumerate() {
            *y -= l[i * n + k] * v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::p;

    fn plate(x: f64, y: f64, w: f64, h: f64, step: f64, conductor: usize, out: &mut Vec<Patch>) {
        let (nx, ny) = ((w / step).round() as usize, (h / step).round() as usize);
        let (dx, dy) = (w / nx as f64, h / ny as f64);
        for i in 0..nx {
            for j in 0..ny {
                out.push(Patch { at: p(x + (i as f64 + 0.5) * dx, y + (j as f64 + 0.5) * dy), area: dx * dy, conductor });
            }
        }
    }

    #[test]
    fn square_plate_in_free_space() {
        let mut v = vec![];
        plate(0., 0., 1., 1., 1. / 24., 0, &mut v);
        let c = capacitance(&v, 1, &Slab { thickness: 1e6, permittivity: 1.0 }).unwrap()[0][0];
        // Known to be 0.3667 x 4 pi eps0 x side.
        let known = 0.3667 * 4.0 * std::f64::consts::PI * EPS0;
        assert!((c / known - 1.0).abs() < 0.02, "{}", c / known);
    }

    #[test]
    fn wide_plate_close_to_the_plane() {
        let mut v = vec![];
        plate(0., 0., 10., 10., 0.25, 0, &mut v);
        let c = capacitance(&v, 1, &Slab { thickness: 0.2, permittivity: 4.4 }).unwrap()[0][0];
        let ideal = EPS0 * 4.4 * 100.0 / 0.2;
        assert!(c / ideal > 1.0 && c / ideal < 1.08, "{}", c / ideal);
    }

    /// Per mm, from Hammerstad and Jensen's microstrip formulas.
    fn microstrip(w: f64, h: f64, er: f64) -> f64 {
        let u: f64 = w / h;
        let z = |u: f64| {
            let f = 6.0 + (2.0 * std::f64::consts::PI - 6.0) * (-(30.666 / u).powf(0.7528)).exp();
            376.73 / (2.0 * std::f64::consts::PI) * (f / u + (1.0 + (2.0 / u).powi(2)).sqrt()).ln()
        };
        let a = 1.0 + ((u.powi(4) + (u / 52.0).powi(2)) / (u.powi(4) + 0.432)).ln() / 49.0 + (1.0 + (u / 18.1).powi(3)).ln() / 18.7;
        let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
        let e = (er + 1.0) / 2.0 + (er - 1.0) / 2.0 * (1.0 + 10.0 / u).powf(-a * b);
        e / (0.299792458 * z(u))
    }

    #[test]
    fn long_track_matches_microstrip_formula() {
        for (w, h, cuts) in [(0.2, 0.21, 4.0), (0.2, 1.51, 4.0), (0.8, 0.21, 8.0)] {
            // The difference of two lengths leaves out the ends.
            let c = |l: f64| {
                let mut v = vec![];
                plate(0., 0., l, w, w / cuts, 0, &mut v);
                capacitance(&v, 1, &Slab { thickness: h, permittivity: 4.4 }).unwrap()[0][0]
            };
            let (l1, l2) = (12.0 * f64::max(w, 0.4 * h), 20.0 * f64::max(w, 0.4 * h));
            let ratio = (c(l2) - c(l1)) / (l2 - l1) / microstrip(w, h, 4.4);
            assert!((ratio - 1.0).abs() < 0.05, "w {w} h {h}: {ratio}");
        }
    }

    #[test]
    fn neighbours_couple_symmetrically() {
        let mut v = vec![];
        plate(0., 0., 1., 1., 0.1, 0, &mut v);
        plate(1.3, 0., 1., 2., 0.1, 1, &mut v);
        let c = capacitance(&v, 2, &Slab { thickness: 1.5, permittivity: 4.4 }).unwrap();
        assert!(c[0][1] < 0.0 && (c[0][1] - c[1][0]).abs() < 1e-9);
        assert!(c[0][0] > -c[0][1]);
    }
}
