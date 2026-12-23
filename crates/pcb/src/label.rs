//! Printed part references: where they go, and whether they can be read.
use crate::board::{Board, PoseArgs, Violation};
use crate::circuit::Side;
use layout::label::{Place, Scene, Tag};
use maths::geom::{Bbox, Shape, P};
use maths::minimise::Annealing;

const METHOD: Annealing = Annealing { steps: 60_000, hot: 1e3, cold: 0.02 };

fn face(s: Side) -> usize {
    (s == Side::Bottom) as usize
}

impl Board {
    /// Room for a text in KiCad's font, which most tools match closely. Checked
    /// against KiCad for letters and digits; only runs of W are wider.
    fn text_size(&self, text: &str) -> (f64, f64) {
        let h = self.circuit.rules.label_height;
        (h * (0.95 * text.chars().count() as f64 - 0.1).max(1.05), 1.2 * h)
    }

    /// The pads, holes and printed marks of the placed parts, and one tag per
    /// placed part with its index. With `beside`, labels also stay off the parts
    /// themselves.
    fn scene(&self, beside: bool) -> (Scene, Vec<(usize, Tag)>) {
        let (l, c) = (&self.layout, &self.circuit);
        let last = c.layers.len() - 1;
        let mut s = Scene {
            boundary: l.task.space.boundary.clone(),
            holes: l.task.space.holes.clone(),
            gap: c.rules.label_gap,
            edge_gap: c.rules.label_gap,
            ..Default::default()
        };
        let mut extent: Vec<Vec<P>> = vec![vec![]; c.parts.len()];
        for t in l.placed().into_iter().filter(|t| t.terminal < c.footprints[&c.parts[t.body].footprint].pads.len()) {
            for (f, sheet) in [(0, 0), (1, last)] {
                if t.on(sheet) {
                    s.obstacles[f].push(t.shape.clone());
                }
            }
            let b = t.shape.bbox();
            extent[t.body].extend([P { x: b.x0, y: b.y0 }, P { x: b.x1, y: b.y1 }]);
        }
        for it in l.items.values() {
            if let layout::model::Item::Joint { at, .. } = it {
                let hole = Shape::disc(*at, c.rules.via_drill / 2.0);
                s.obstacles.iter_mut().for_each(|o| o.push(hole.clone()));
            }
        }
        let mut tags = vec![];
        for (i, part) in c.parts.iter().enumerate() {
            let Some(pose) = l.poses[i] else { continue };
            let f = pose.flipped as usize;
            for m in &c.footprints[&part.footprint].marks {
                let path: Vec<P> = m.path.iter().map(|&q| pose.apply(q.into())).collect();
                s.obstacles[f].push(Shape::path(&path, m.width));
                extent[i].extend(path);
            }
            if extent[i].is_empty() {
                extent[i] = l.room(i).unwrap().core;
            }
            let owner = Bbox::of(&extent[i]);
            if beside {
                let P { x: x0, y: y0 } = P { x: owner.x0, y: owner.y0 };
                s.obstacles[f].push(Shape::polygon(&[P { x: x0, y: y0 }, P { x: owner.x1, y: y0 }, P { x: owner.x1, y: owner.y1 }, P { x: x0, y: owner.y1 }]));
            }
            let (width, height) = self.text_size(&part.r#ref);
            tags.push((i, Tag { owner, face: f, through: c.footprints[&part.footprint].pads.iter().any(|d| d.drill > 0.0), width, height }));
        }
        (s, tags)
    }

    /// Replaces all labels. Each goes beside its part where there is room, or
    /// else on the other side of the board, right behind the part.
    pub fn place_labels(&mut self) {
        let (scene, tags) = self.scene(true);
        let (parts, tags): (Vec<usize>, Vec<Tag>) = tags.into_iter().unzip();
        let places = scene.place(&tags, &METHOD, 1);
        self.labels = parts.iter().zip(places).filter_map(|(&i, q)| {
            let q = q?;
            let pose = PoseArgs { x: q.at.x, y: q.at.y, rot: if q.upright { 90.0 } else { 0.0 }, side: if q.face == 1 { Side::Bottom } else { Side::Top } };
            Some((self.circuit.parts[i].r#ref.clone(), pose))
        }).collect();
    }

    pub(crate) fn check_labels(&self) -> Vec<Violation> {
        if self.labels.is_empty() {
            return vec![];
        }
        let (scene, tags) = self.scene(false);
        let placed: Vec<(&String, Place, &Tag)> = tags.iter().filter_map(|(i, t)| {
            let (name, q) = self.labels.get_key_value(&self.circuit.parts[*i].r#ref)?;
            Some((name, Place { at: P { x: q.x, y: q.y }, upright: q.rot.rem_euclid(180.0) != 0.0, face: face(q.side) }, t))
        }).collect();
        let issue = |message, at: P| Violation { rule: "label", message, at: Some(at.into()), actual: None, required: None };
        let mut out = vec![];
        for (k, (name, q, t)) in placed.iter().enumerate() {
            if !scene.is_free(q, t) {
                out.push(issue(format!("the label of {name} is too close to a pad, hole, printed mark or board edge"), q.at));
            }
            for (other, r, u) in &placed[..k] {
                if scene.overlap((q, t), (r, u)) {
                    out.push(issue(format!("the labels of {name} and {other} overlap"), q.at));
                }
            }
        }
        out
    }
}
