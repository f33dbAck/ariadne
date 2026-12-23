//! The input: circuit, board and manufacturing rules.
use maths::geom::{p, Shape};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Rules {
    pub track_width: f64,
    pub clearance: f64,
    pub via_track_clearance: f64,
    pub via_drill: f64,
    pub via_diameter: f64,
    pub edge_clearance: f64,
    pub hole_to_hole: f64,
    /// Gap between a filled area and copper of other nets.
    pub fill_clearance: f64,
    /// Thinnest copper allowed in a filled area.
    pub fill_min_width: f64,
    /// Width the router uses unless the current needs more.
    pub routed_width: f64,
    /// How far from a pad a track may be narrower than its net's `min_width`.
    pub neck_length: f64,
    pub copper_oz: f64,
    pub inner_copper_oz: f64,
    pub temp_rise_c: f64,
    /// How far from its edge a part with an `edge` may be.
    pub edge_part_reach: f64,
    /// Relative permittivity of the board material.
    pub permittivity: f64,
    /// Printed labels: height of the capitals, and the gap kept around the text.
    pub label_height: f64,
    pub label_gap: f64,
}
impl Default for Rules {
    fn default() -> Self {
        Rules {
            track_width: 0.15,
            clearance: 0.15,
            via_track_clearance: 0.20,
            via_drill: 0.30,
            via_diameter: 0.60,
            edge_clearance: 0.30,
            hole_to_hole: 0.25,
            fill_clearance: 0.25,
            fill_min_width: 0.25,
            routed_width: 0.20,
            neck_length: 3.0,
            copper_oz: 1.0,
            inner_copper_oz: 0.5,
            temp_rise_c: 10.0,
            edge_part_reach: 0.5,
            permittivity: 4.4,
            label_height: 1.0,
            label_gap: 0.15,
        }
    }
}
impl Rules {
    /// Track width needed for a current (IPC-2221), never below the minimum.
    pub fn width_for(&self, amps: f64, outer: bool) -> f64 {
        if amps <= 0.0 {
            return self.track_width;
        }
        let (k, oz) = if outer { (0.048, self.copper_oz) } else { (0.024, self.inner_copper_oz) };
        let area_sq_mil = (amps / (k * self.temp_rise_c.powf(0.44))).powf(1.0 / 0.725);
        let width_mm = area_sq_mil / (1.378 * oz) * 0.0254;
        width_mm.max(self.track_width)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LayerKind {
    Signal,
    Plane,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Layer {
    pub name: String,
    pub kind: LayerKind,
    /// The net a plane layer carries.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub net: Option<String>,
    /// Insulation below this layer (mm); recorded for later electrical work.
    #[serde(default)]
    pub gap_below: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Outline {
    pub points: Vec<[f64; 2]>,
    #[serde(default)]
    pub cutouts: Vec<Vec<[f64; 2]>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadShape {
    Rect,
    Roundrect,
    Oval,
    Circle,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pad {
    pub num: String,
    pub shape: PadShape,
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
    #[serde(default)]
    pub angle: f64,
    /// Corner radius for `roundrect`.
    #[serde(default)]
    pub corner: f64,
    /// Hole diameter; 0 for a surface pad. The longer side of a slot.
    #[serde(default)]
    pub drill: f64,
    /// Width and height of a slot, turned along with the pad.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slot: Option<[f64; 2]>,
}
impl Pad {
    /// Copper outline in the footprint's own coordinates.
    pub fn local_shape(&self) -> Shape {
        let (hw, hh) = (self.w / 2.0, self.h / 2.0);
        let r = match self.shape {
            PadShape::Rect => 0.0,
            PadShape::Roundrect => self.corner,
            PadShape::Oval | PadShape::Circle => hw.min(hh),
        };
        let (a, b) = (hw - r, hh - r);
        let (core, closed) = if a < 1e-9 && b < 1e-9 {
            (vec![p(0.0, 0.0)], false)
        } else if a < 1e-9 || b < 1e-9 {
            (vec![p(-a, -b), p(a, b)], false)
        } else {
            (vec![p(-a, -b), p(a, -b), p(a, b), p(-a, b)], true)
        };
        Shape { core, closed, r }.map(|q| q.rot(self.angle).add(p(self.x, self.y)))
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Footprint {
    pub pads: Vec<Pad>,
    /// x0, y0, x1, y1 of the space the part needs.
    pub courtyard: [f64; 4],
    /// What the part itself prints on the board. Labels stay clear of it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub marks: Vec<Mark>,
}

/// A printed line through these points.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mark {
    pub width: f64,
    pub path: Vec<[f64; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    Top,
    Bottom,
}
fn top() -> Side {
    Side::Top
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub rot: f64,
    #[serde(default = "top")]
    pub side: Side,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Edge {
    Left,
    Right,
    Top,
    Bottom,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Part {
    pub r#ref: String,
    pub footprint: String,
    #[serde(default)]
    pub value: String,
    /// Set for parts whose position is dictated by the enclosure.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fixed: Option<Pose>,
    /// The board edge a part must sit at, such as a connector.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge: Option<Edge>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Net {
    pub name: String,
    #[serde(default)]
    pub current: f64,
    /// Tracks are widened up to this where there is room.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub width: f64,
    /// Tracks are at least this wide, except for a short neck at a pad that is
    /// too small or too crowded for it.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub min_width: f64,
    /// Longest that all its tracks may be together, e.g. for a clock.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_length: Option<f64>,
    /// "R1.2" means pad 2 of part R1.
    pub pins: Vec<String>,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

/// Parts that are laid out on their own first, and then placed as one piece.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Block {
    pub name: String,
    #[serde(default)]
    pub parts: Vec<String>,
    /// Blocks can be made of blocks, to any depth.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blocks: Vec<Block>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fill {
    pub net: String,
    pub layer: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Circuit {
    pub name: String,
    pub layers: Vec<Layer>,
    pub outline: Outline,
    #[serde(default)]
    pub rules: Rules,
    pub footprints: HashMap<String, Footprint>,
    pub parts: Vec<Part>,
    pub nets: Vec<Net>,
    /// Extra copper to pour on signal layers once routing is done.
    #[serde(default)]
    pub fills: Vec<Fill>,
    /// Pairs of pins that should end up close together, e.g. a decoupling
    /// capacitor and the supply pin it serves.
    #[serde(default)]
    pub near: Vec<[String; 2]>,
    /// The same with a firm limit.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub max_distance: Vec<Distance>,
    /// Copper that spreads the heat of a part.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub heat: Vec<Heat>,
    /// How much stray capacitance between two nets hurts, from a simulation.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub couplings: Vec<Coupling>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blocks: Vec<Block>,
    /// Nets that run side by side, such as the two lines of a USB port.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pairs: Vec<Pair>,
}

/// The straight distance between the centres of two pads, at most.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Distance {
    pub pins: [String; 2],
    pub mm: f64,
}

/// A rectangle of copper that belongs to a pad and moves with its part. No
/// other part may stand on it.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Heat {
    pub pin: String,
    /// x0, y0, x1, y1 in the footprint's own coordinates.
    pub area: [f64; 4],
    /// The same area on every signal layer, joined by vias.
    #[serde(default)]
    pub all_layers: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pair {
    pub nets: [String; 2],
    /// Between the two tracks.
    pub gap: f64,
    /// Largest difference in length.
    pub max_skew: f64,
    /// How far either track may run without the other beside it.
    pub max_loose: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Coupling {
    pub nets: [String; 2],
    /// Change in the quantity that matters per pF, with its sign.
    pub per_pf: f64,
}

impl Heat {
    pub fn shape(&self) -> Shape {
        let [x0, y0, x1, y1] = self.area;
        Shape::polygon(&[p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)])
    }
}

impl Circuit {
    pub fn parse(text: &str) -> Result<Circuit, String> {
        let pr: Circuit = serde_json::from_str(text).map_err(|e| e.to_string())?;
        pr.validate()?;
        Ok(pr)
    }
    pub fn part(&self, r: &str) -> Option<&Part> {
        self.parts.iter().find(|q| q.r#ref == r)
    }
    pub fn net_index(&self, name: &str) -> Option<usize> {
        self.nets.iter().position(|n| n.name == name)
    }
    pub fn layer_index(&self, name: &str) -> Option<usize> {
        self.layers.iter().position(|l| l.name == name)
    }
    pub fn is_outer(&self, layer: usize) -> bool {
        layer == 0 || layer + 1 == self.layers.len()
    }
    pub fn pad_nets(&self) -> HashMap<String, usize> {
        let mut m = HashMap::new();
        for (i, n) in self.nets.iter().enumerate() {
            for q in &n.pins {
                m.insert(q.clone(), i);
            }
        }
        m
    }
    pub fn validate(&self) -> Result<(), String> {
        if self.layers.is_empty() {
            return Err("the board needs at least one layer".into());
        }
        if self.outline.points.len() < 3 {
            return Err("the outline needs at least three points".into());
        }
        let r = &self.rules;
        for (n, v) in [("track_width", r.track_width), ("via_drill", r.via_drill), ("routed_width", r.routed_width),
                       ("copper_oz", r.copper_oz), ("inner_copper_oz", r.inner_copper_oz), ("temp_rise_c", r.temp_rise_c), ("label_height", r.label_height)] {
            if !(v > 0.0) {
                return Err(format!("rule {n} must be greater than zero"));
            }
        }
        if r.via_diameter <= r.via_drill {
            return Err("via_diameter must be larger than via_drill".into());
        }
        let mut names = HashSet::new();
        for l in &self.layers {
            if !names.insert(&l.name) {
                return Err(format!("layer {} is listed twice", l.name));
            }
            match (l.kind, &l.net) {
                (LayerKind::Plane, None) => return Err(format!("plane layer {} needs a net", l.name)),
                (LayerKind::Plane, Some(n)) if self.net_index(n).is_none() => {
                    return Err(format!("plane layer {} names unknown net {n}", l.name))
                }
                _ => {}
            }
        }
        for end in [self.layers.first(), self.layers.last()].into_iter().flatten() {
            if end.kind == LayerKind::Plane {
                return Err(format!("outer layer {} must be a signal layer", end.name));
            }
        }
        let mut pins = HashSet::new();
        let mut refs = HashSet::new();
        for q in &self.parts {
            if !refs.insert(&q.r#ref) {
                return Err(format!("part {} is listed twice", q.r#ref));
            }
            let f = self.footprints.get(&q.footprint).ok_or(format!("{} uses unknown footprint {}", q.r#ref, q.footprint))?;
            for pad in &f.pads {
                pins.insert(format!("{}.{}", q.r#ref, pad.num));
            }
        }
        let mut used: HashMap<&String, &String> = HashMap::new();
        let mut net_names = HashSet::new();
        for n in &self.nets {
            if !net_names.insert(&n.name) {
                return Err(format!("net {} is listed twice", n.name));
            }
            for q in &n.pins {
                if !pins.contains(q) {
                    return Err(format!("net {} uses {q}, which doesn't exist", n.name));
                }
                if let Some(o) = used.insert(q, &n.name) {
                    return Err(format!("pin {q} is on both {o} and {}", n.name));
                }
            }
        }
        for f in &self.fills {
            if self.net_index(&f.net).is_none() || self.layer_index(&f.layer).is_none() {
                return Err(format!("fill of {} on {} names something unknown", f.net, f.layer));
            }
        }
        for q in self.couplings.iter().flat_map(|c| &c.nets) {
            if self.net_index(q).is_none() {
                return Err(format!("couplings names unknown net {q}"));
            }
        }
        for q in self.near.iter().flatten() {
            if !pins.contains(q) {
                return Err(format!("near uses {q}, which doesn't exist"));
            }
        }
        for q in &self.max_distance {
            if let Some(n) = q.pins.iter().find(|n| !pins.contains(*n)) {
                return Err(format!("max_distance uses {n}, which doesn't exist"));
            }
            if !(q.mm > 0.0) {
                return Err(format!("the distance from {} to {} must be greater than zero", q.pins[0], q.pins[1]));
            }
        }
        for n in &self.nets {
            if n.max_length.is_some_and(|v| !(v > 0.0)) {
                return Err(format!("max_length of net {} must be greater than zero", n.name));
            }
            let filled = self.fills.iter().any(|f| f.net == n.name) || self.layers.iter().any(|l| l.net.as_ref() == Some(&n.name));
            if filled && (n.max_length.is_some() || n.min_width > 0.0) {
                return Err(format!("net {} has a fill or a plane, so limits on its tracks mean little", n.name));
            }
            if n.min_width > 0.0 && self.pairs.iter().any(|q| q.nets.contains(&n.name)) {
                return Err(format!("net {} is in a pair, so it can't have a min_width", n.name));
            }
        }
        let nets = self.pad_nets();
        for h in &self.heat {
            let net = nets.get(&h.pin).ok_or(format!("heat uses {}, which is on no net", h.pin))?;
            let [x0, y0, x1, y1] = h.area;
            if !(x0 < x1 && y0 < y1) {
                return Err(format!("the heat area of {} must be given as x0, y0, x1, y1", h.pin));
            }
            let (name, num) = h.pin.rsplit_once('.').unwrap();
            let shape = h.shape();
            for d in &self.footprints[&self.part(name).unwrap().footprint].pads {
                let gap = shape.gap(&d.local_shape());
                if d.num == num && gap > 0.0 {
                    return Err(format!("the heat area of {} doesn't touch the pad", h.pin));
                }
                if nets.get(&format!("{name}.{}", d.num)) != Some(net) && gap < r.clearance {
                    return Err(format!("the heat area of {} is too close to pad {}", h.pin, d.num));
                }
            }
        }
        let mut paired = HashSet::new();
        for q in &self.pairs {
            for n in &q.nets {
                if self.net_index(n).is_none() {
                    return Err(format!("pairs names unknown net {n}"));
                }
                if !paired.insert(n) {
                    return Err(format!("net {n} is in more than one pair"));
                }
                if self.fills.iter().any(|f| f.net == *n) || self.layers.iter().any(|l| l.net.as_ref() == Some(n)) {
                    return Err(format!("net {n} has a fill or a plane, so it can't be in a pair"));
                }
            }
            if q.gap < self.rules.clearance {
                return Err(format!("the pair {} and {} is closer than the clearance", q.nets[0], q.nets[1]));
            }
        }
        let mut taken = HashSet::new();
        let mut todo: Vec<&Block> = self.blocks.iter().collect();
        while let Some(b) = todo.pop() {
            todo.extend(&b.blocks);
            if b.parts.is_empty() && b.blocks.is_empty() {
                return Err(format!("block {} is empty", b.name));
            }
            for name in &b.parts {
                let q = self.parts.iter().find(|q| q.r#ref == *name).ok_or(format!("block {} uses unknown part {name}", b.name))?;
                if q.fixed.is_some() || q.edge.is_some() {
                    return Err(format!("{name} has a set place on the board, so it can't be in block {}", b.name));
                }
                if !taken.insert(name) {
                    return Err(format!("part {name} is in more than one block"));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn one_amp_needs_about_0_3_mm() {
        let r = Rules::default();
        assert!((r.width_for(1.0, true) - 0.30).abs() < 0.005);
        assert!(r.width_for(1.0, false) > r.width_for(1.0, true));
        assert_eq!(r.width_for(0.001, true), r.track_width);
    }
}
