//! The board being designed, and the atomic operations that change it.
//!
//! Operations are plain JSON, so the solver and an outside agent use exactly
//! the same ones. A finished design is simply the list of operations.
use crate::circuit::*;
use layout::check::{self, Issue, Rule, What};
use layout::pair::{matches, Match};
use layout::model::{self as general, Blocks, Item, Layout};
use maths::geom::{poly_area, P};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Blocked {
    Copper,
    Vias,
    Parts,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
pub enum Op {
    SetLayers { layers: Vec<Layer> },
    SetOutline { outline: Outline },
    PlacePart {
        r#ref: String,
        #[serde(flatten)]
        pose: PoseArgs,
    },
    AddTrack { net: String, layer: String, width: f64, path: Vec<[f64; 2]> },
    AddVia { net: String, at: [f64; 2] },
    /// Without a region the whole layer is filled.
    FillArea {
        net: String,
        layer: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        region: Option<Vec<[f64; 2]>>,
    },
    /// No layers listed means every layer.
    BlockArea {
        region: Vec<[f64; 2]>,
        #[serde(default)]
        layers: Vec<String>,
        blocks: Vec<Blocked>,
    },
    /// Prints a part's reference, centred on this point. Moving the part
    /// removes its label.
    PlaceLabel {
        r#ref: String,
        #[serde(flatten)]
        pose: PoseArgs,
    },
    /// Takes the id an earlier operation returned, or a part's reference.
    Remove { id: String },
    Check,
    Measure,
    /// Reverses the last change.
    Undo,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct PoseArgs {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub rot: f64,
    #[serde(default = "top")]
    pub side: Side,
}
fn top() -> Side {
    Side::Top
}

/// A broken rule or missing connection.
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Violation {
    pub rule: &'static str,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub at: Option<[f64; 2]>,
    /// Measured and required values in mm, where the rule is about a size.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub actual: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub required: Option<f64>,
}

#[derive(Clone, Debug, Default, Serialize, PartialEq)]
pub struct Measures {
    pub board_area_mm2: f64,
    pub parts_placed: usize,
    pub track_length_mm: f64,
    pub vias: usize,
    /// Bends in tracks. Many bends for the length mean untidy tracks.
    pub corners: usize,
    pub labels_placed: usize,
    pub smallest_gap_mm: Option<f64>,
    pub net_length_mm: BTreeMap<String, f64>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pairs: Vec<PairMeasures>,
}

/// The worst figures of a pair over all its stages; none if it isn't linked yet.
#[derive(Clone, Debug, Default, Serialize, PartialEq)]
pub struct PairMeasures {
    pub nets: [String; 2],
    /// Largest difference in length.
    pub skew_mm: Option<f64>,
    /// Longest stretch without the other track beside it.
    pub loose_mm: Option<f64>,
    /// The longest way along either track.
    pub length_mm: Option<f64>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Reply {
    pub ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub id: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub violations: Option<Vec<Violation>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub measures: Option<Measures>,
}

#[derive(Clone, Debug)]
pub struct Board {
    pub circuit: Circuit,
    pub layout: Layout,
    /// One per part, by its reference.
    pub labels: BTreeMap<String, PoseArgs>,
    history: Vec<(Circuit, Layout, BTreeMap<String, PoseArgs>)>,
}

/// Between the vias of an area for heat, in mm.
const HEAT_VIA_STEP: f64 = 2.5;

fn pts(v: &[[f64; 2]]) -> Vec<P> {
    v.iter().map(|&q| q.into()).collect()
}
fn raw(v: &[P]) -> Vec<[f64; 2]> {
    v.iter().map(|&q| q.into()).collect()
}
fn to_general(q: &Pose) -> general::Pose {
    general::Pose { x: q.x, y: q.y, rot: q.rot, flipped: q.side == Side::Bottom }
}

/// States a circuit as a general layout task.
pub fn to_task(c: &Circuit) -> general::Task {
    let r = &c.rules;
    let net_of = c.pad_nets();
    let pin = |name: &String| {
        let (part, num) = name.rsplit_once('.').expect("validated pin");
        let b = c.parts.iter().position(|q| q.r#ref == part).unwrap();
        (b, c.footprints[&c.parts[b].footprint].pads.iter().position(|q| q.num == num).unwrap())
    };
    general::Task {
        space: general::Space {
            boundary: pts(&c.outline.points),
            holes: c.outline.cutouts.iter().map(|q| pts(q)).collect(),
            sheets: c.layers.iter().map(|l| general::Sheet {
                solid: if l.kind == LayerKind::Plane { l.net.as_ref().and_then(|n| c.net_index(n)) } else { None },
                gap_below: l.gap_below,
            }).collect(),
            permittivity: r.permittivity,
        },
        limits: general::Limits {
            gap: r.clearance,
            joint_path_gap: r.via_track_clearance,
            joint_radius: r.via_diameter / 2.0,
            joint_hole_radius: r.via_drill / 2.0,
            hole_gap: r.hole_to_hole,
            edge_gap: r.edge_clearance,
            side_reach: r.edge_part_reach,
            fill_gap: r.fill_clearance,
            fill_min_width: r.fill_min_width,
        },
        bodies: c.parts.iter().map(|q| {
            let f = &c.footprints[&q.footprint];
            let heat = |h: &&Heat| h.pin.rsplit_once('.').is_some_and(|n| n.0 == q.r#ref);
            // Areas for heat come after the pads.
            let areas = c.heat.iter().filter(heat).map(|h| general::Terminal {
                at: { let (b, t) = pin(&h.pin); let d = &c.footprints[&c.parts[b].footprint].pads[t]; P { x: d.x, y: d.y } },
                shape: h.shape(),
                hole_radius: 0.0,
                through: h.all_layers,
                group: net_of.get(&h.pin).copied(),
            });
            general::Body {
                room: c.heat.iter().filter(heat).fold(f.courtyard, |r, h| [r[0].min(h.area[0]), r[1].min(h.area[1]), r[2].max(h.area[2]), r[3].max(h.area[3])]),
                fixed: q.fixed.as_ref().map(to_general),
                against: q.edge.map(|e| match e {
                    Edge::Left => general::Side::Left,
                    Edge::Right => general::Side::Right,
                    Edge::Top => general::Side::Top,
                    Edge::Bottom => general::Side::Bottom,
                }),
                links: vec![],
                terminals: f.pads.iter().map(|d| general::Terminal {
                    at: P { x: d.x, y: d.y },
                    shape: d.local_shape(),
                    hole_radius: d.drill / 2.0,
                    through: false,
                    group: net_of.get(&format!("{}.{}", q.r#ref, d.num)).copied(),
                }).chain(areas).collect(),
            }
        }).collect(),
        groups: c.nets.iter().map(|n| {
            // Nets with a plane or a fill are easy to reach from anywhere.
            let easy = c.layers.iter().any(|l| l.net.as_ref() == Some(&n.name)) || c.fills.iter().any(|f| f.net == n.name);
            let by_current: Vec<f64> = (0..c.layers.len()).map(|l| r.width_for(n.current, c.is_outer(l))).collect();
            general::Group {
                neck: (n.min_width > 0.0).then(|| general::Neck { width: by_current.iter().copied().fold(r.routed_width, f64::max), reach: r.neck_length }),
                min_width: by_current.iter().map(|w| w.max(n.min_width)).collect(),
                width: r.routed_width,
                best_width: n.width.max(n.min_width),
                weight: if easy { 0.2 } else { 1.0 },
                max_length: n.max_length.unwrap_or(f64::INFINITY),
            }
        }).collect(),
        attract: c.near.iter().map(|[a, b]| [pin(a), pin(b)]).collect(),
        ties: c.max_distance.iter().map(|q| general::Tie { ends: [pin(&q.pins[0]), pin(&q.pins[1])], most: q.mm }).collect(),
        fills: c.fills.iter().map(|f| (c.net_index(&f.net).unwrap(), c.layer_index(&f.layer).unwrap())).collect(),
        exits: vec![],
        later: vec![],
        pairs: c.pairs.iter().map(|q| general::Pair { groups: [0, 1].map(|k| c.net_index(&q.nets[k]).unwrap()), gap: q.gap, max_skew: q.max_skew, max_loose: q.max_loose }).collect(),
        couplings: c.couplings.iter().map(|q| (c.net_index(&q.nets[0]).unwrap(), c.net_index(&q.nets[1]).unwrap(), q.per_pf)).collect(),
    }
}

impl Board {
    pub fn new(circuit: Circuit) -> Board {
        let layout = Layout::new(to_task(&circuit));
        Board { circuit, layout, labels: BTreeMap::new(), history: vec![] }
    }

    pub fn load(text: &str) -> Result<Board, String> {
        Ok(Board::new(Circuit::parse(text)?))
    }

    pub fn apply(&mut self, op: &Op) -> Reply {
        let mut reply = Reply { ok: true, id: None, error: None, violations: None, measures: None };
        let done = match op {
            Op::Check => {
                let v = self.check();
                reply.ok = v.is_empty();
                reply.violations = Some(v);
                Ok(None)
            }
            Op::Measure => {
                reply.measures = Some(self.measure());
                Ok(None)
            }
            Op::Undo => match self.history.pop() {
                Some((c, l, t)) => {
                    (self.circuit, self.layout, self.labels) = (c, l, t);
                    Ok(None)
                }
                None => Err("there is nothing to undo".to_string()),
            },
            _ => {
                let before = (self.circuit.clone(), self.layout.clone(), self.labels.clone());
                let r = self.change(op);
                if r.is_ok() {
                    self.history.push(before);
                }
                r
            }
        };
        match done {
            Ok(id) => reply.id = id,
            Err(e) => {
                reply.ok = false;
                reply.error = Some(e);
            }
        }
        reply
    }

    fn net(&self, name: &str) -> Result<usize, String> {
        self.circuit.net_index(name).ok_or(format!("unknown net {name}"))
    }
    fn layer(&self, name: &str) -> Result<usize, String> {
        self.circuit.layer_index(name).ok_or(format!("unknown layer {name}"))
    }
    fn part(&self, name: &str) -> Option<usize> {
        self.circuit.parts.iter().position(|q| q.r#ref == name)
    }
    fn restate(&mut self, c: Circuit) -> Result<(), String> {
        c.validate()?;
        self.layout.task = std::sync::Arc::new(to_task(&c));
        self.circuit = c;
        Ok(())
    }

    fn change(&mut self, op: &Op) -> Result<Option<String>, String> {
        let region_ok = |r: &Vec<[f64; 2]>| if r.len() < 3 { Err("a region needs at least three points".to_string()) } else { Ok(()) };
        let item = match op {
            Op::SetLayers { layers } => {
                if self.layout.items.values().any(|i| !matches!(i, Item::Joint { .. })) {
                    return Err("remove tracks, fills and blocked areas before changing the layers".into());
                }
                let mut c = self.circuit.clone();
                c.layers = layers.clone();
                return self.restate(c).map(|_| None);
            }
            Op::SetOutline { outline } => {
                let mut c = self.circuit.clone();
                c.outline = outline.clone();
                return self.restate(c).map(|_| None);
            }
            Op::PlacePart { r#ref, pose } => {
                let i = self.part(r#ref).ok_or(format!("unknown part {}", r#ref))?;
                let pose = Pose { x: pose.x, y: pose.y, rot: pose.rot, side: pose.side };
                if self.circuit.parts[i].fixed.is_some_and(|f| f != pose) {
                    return Err(format!("{} has a fixed position", r#ref));
                }
                self.layout.poses[i] = Some(to_general(&pose));
                self.labels.remove(r#ref);
                return Ok(Some(r#ref.clone()));
            }
            Op::PlaceLabel { r#ref, pose } => {
                let i = self.part(r#ref).ok_or(format!("unknown part {}", r#ref))?;
                if self.layout.poses[i].is_none() {
                    return Err(format!("{} is not placed", r#ref));
                }
                if pose.rot.rem_euclid(90.0) != 0.0 {
                    return Err("a label can only be turned in steps of 90 degrees".into());
                }
                self.labels.insert(r#ref.clone(), *pose);
                return Ok(None);
            }
            Op::Remove { id } => {
                if let Some(i) = self.part(id) {
                    if self.circuit.parts[i].fixed.is_some() {
                        return Err(format!("{id} has a fixed position"));
                    }
                    self.layout.poses[i].take().ok_or(format!("{id} is not placed"))?;
                    self.labels.remove(id);
                } else {
                    let found = id.parse().ok().and_then(|n: u32| self.layout.items.remove(&n));
                    found.ok_or(format!("nothing has the id {id}"))?;
                }
                return Ok(None);
            }
            Op::AddTrack { net, layer, width, path } => {
                if path.len() < 2 || !(*width > 0.0) {
                    return Err("a track needs two or more points and a width above zero".into());
                }
                let sheet = self.layer(layer)?;
                if self.circuit.layers[sheet].kind == LayerKind::Plane {
                    return Err(format!("{layer} is a plane layer and can't carry tracks"));
                }
                Item::Path { group: self.net(net)?, sheet, width: *width, points: pts(path) }
            }
            Op::AddVia { net, at } => Item::Joint { group: self.net(net)?, at: (*at).into() },
            Op::FillArea { net, layer, region } => {
                region.as_ref().map_or(Ok(()), region_ok)?;
                Item::Fill { group: self.net(net)?, sheet: self.layer(layer)?, region: region.as_ref().map(|r| pts(r)) }
            }
            Op::BlockArea { region, layers, blocks } => {
                region_ok(region)?;
                let sheets = if layers.is_empty() {
                    (0..self.circuit.layers.len()).collect()
                } else {
                    layers.iter().map(|l| self.layer(l)).collect::<Result<_, _>>()?
                };
                let has = |b| blocks.contains(&b);
                Item::Block {
                    region: pts(region),
                    sheets,
                    blocks: Blocks { paths: has(Blocked::Copper), joints: has(Blocked::Vias), bodies: has(Blocked::Parts) },
                }
            }
            Op::Check | Op::Measure | Op::Undo => unreachable!(),
        };
        Ok(Some(self.layout.add(item).to_string()))
    }

    /// What a terminal of the layout is called.
    pub(crate) fn pad_name(&self, body: usize, terminal: usize) -> String {
        let part = &self.circuit.parts[body];
        match self.circuit.footprints[&part.footprint].pads.get(terminal) {
            Some(d) => format!("pad {}.{}", part.r#ref, d.num),
            None => format!("the heat area of {}", part.r#ref),
        }
    }

    /// Where each area for heat lies, if its part is placed: its number in the
    /// circuit's list, corners and layers.
    fn heat_areas(&self) -> Vec<(usize, Vec<P>, Vec<usize>)> {
        let c = &self.circuit;
        c.heat.iter().enumerate().filter_map(|(k, h)| {
            let pose = self.layout.poses[self.part(h.pin.rsplit_once('.')?.0)?]?;
            let sheets = (0..c.layers.len()).filter(|&s| if h.all_layers { c.layers[s].kind == LayerKind::Signal } else { s == self.layout.task.face(pose.flipped) }).collect();
            Some((k, h.shape().core.iter().map(|&q| pose.apply(q)).collect(), sheets))
        }).collect()
    }

    /// Draws the copper and vias of all areas for heat.
    pub fn add_heat_copper(&mut self) {
        let nets = self.circuit.pad_nets();
        let r = self.circuit.rules.clone();
        for (k, corners, sheets) in self.heat_areas() {
            let h = self.circuit.heat[k].clone();
            let group = nets[&h.pin];
            if h.all_layers && sheets.len() > 1 {
                let part = self.part(h.pin.rsplit_once('.').unwrap().0).unwrap();
                let pose = self.layout.poses[part].unwrap();
                // Clear of the pads, as solder would run down the holes.
                let pads: Vec<_> = self.circuit.footprints[&self.circuit.parts[part].footprint].pads.iter().map(|d| d.local_shape()).collect();
                let rim = r.via_diameter / 2.0 + r.clearance;
                let spots = |lo: f64, hi: f64| {
                    let (lo, room) = (lo + rim, hi - lo - 2.0 * rim);
                    let n = (room / HEAT_VIA_STEP).floor().max(0.0);
                    (0..if room < 0.0 { 0 } else { n as usize + 1 }).map(move |i| lo + if n > 0.0 { room * i as f64 / n } else { room / 2.0 }).collect::<Vec<_>>()
                };
                for x in spots(h.area[0], h.area[2]) {
                    for y in spots(h.area[1], h.area[3]) {
                        if pads.iter().all(|s| s.dist_pt(P { x, y }) >= rim) {
                            self.layout.add(Item::Joint { group, at: pose.apply(P { x, y }) });
                        }
                    }
                }
            }
            for sheet in sheets {
                self.layout.add(Item::Fill { group, sheet, region: Some(corners.clone()) });
            }
        }
    }

    /// Areas for heat whose copper or vias haven't been drawn.
    fn check_heat(&self) -> Vec<Violation> {
        let nets = self.circuit.pad_nets();
        let holds = |outer: &[P], q: &P| {
            let b = maths::geom::Bbox::of(outer);
            q.x > b.x0 - 1e-3 && q.x < b.x1 + 1e-3 && q.y > b.y0 - 1e-3 && q.y < b.y1 + 1e-3
        };
        self.heat_areas().into_iter().filter(|(k, corners, sheets)| {
            let h = &self.circuit.heat[*k];
            let group = nets[&h.pin];
            let filled = |s: &usize| self.layout.items.values().any(|i| matches!(i, Item::Fill { group: g, sheet, region } if *g == group && sheet == s && region.as_ref().map_or(true, |r| corners.iter().all(|q| holds(r, q)))));
            let joined = sheets.len() < 2 || self.layout.items.values().any(|i| matches!(i, Item::Joint { group: g, at } if *g == group && holds(corners, at)));
            !(joined && sheets.iter().all(filled))
        }).map(|(k, corners, _)| {
            let pin = &self.circuit.heat[k].pin;
            Violation { rule: "heat_copper", message: format!("the copper for the heat of {pin} is missing or not joined"), at: Some(corners[0].into()), actual: None, required: None }
        }).collect()
    }

    fn name(&self, w: What) -> String {
        let net = |g: Option<usize>| g.map_or("no net", |g| &self.circuit.nets[g].name);
        match w {
            What::Body(i) => self.circuit.parts[i].r#ref.clone(),
            What::Terminal(b, t) => {
                format!("{} ({})", self.pad_name(b, t), net(self.layout.task.bodies[b].terminals[t].group))
            }
            What::Group(g) => format!("net {}", net(Some(g))),
            What::Item(id) => match &self.layout.items[&id] {
                Item::Path { group, .. } => format!("track {id} ({})", net(Some(*group))),
                Item::Joint { group, .. } => format!("via {id} ({})", net(Some(*group))),
                Item::Fill { group, .. } => format!("fill {id} ({})", net(Some(*group))),
                Item::Block { .. } => format!("blocked area {id}"),
            },
        }
    }

    pub fn describe(&self, i: &Issue) -> Violation {
        let a = self.name(i.what);
        let b = i.other.map(|w| self.name(w)).unwrap_or_default();
        let (rule, message) = match i.rule {
            Rule::NotPlaced => ("part_not_placed", format!("{a} has no position")),
            Rule::OutsideSpace => ("part_off_board", format!("{a} is not fully on the board")),
            Rule::BodiesOverlap => ("parts_overlap", format!("{a} and {b} overlap")),
            Rule::AwayFromSide => ("part_not_at_edge", format!("{a} is too far from its board edge")),
            Rule::BlockedRegion => ("blocked_area", format!("{a} is in {b}")),
            Rule::TooNarrow => ("track_width", format!("{a} is too narrow")),
            Rule::WeaklyHeld => ("thermal_bridges", format!("{a} is joined to its filled copper by a single thin bridge")),
            Rule::TooLong => ("net_length", format!("the tracks of {a} are too long")),
            Rule::TooFar => ("distance", format!("{a} is too far from {b}")),
            Rule::EdgeGap => ("edge_clearance", format!("{a} is too close to the board edge")),
            Rule::HoleGap => ("hole_to_hole", format!("the holes of {a} and {b} are too close")),
            Rule::Touching => ("short", format!("{a} touches {b}")),
            Rule::Gap => ("clearance", format!("{a} is too close to {b}")),
            Rule::Unmatched => ("pair_skew", format!("the pair's tracks from {a} to {b} differ too much in length")),
            Rule::Apart => ("pair_apart", format!("the pair's tracks from {a} to {b} run apart for too long")),
            Rule::NotLinked => ("not_connected", format!("{a} is not connected to {b}")),
        };
        Violation { rule, message, at: i.at.map(|q| q.into()), actual: i.actual, required: i.required }
    }

    pub fn check(&self) -> Vec<Violation> {
        let mut v: Vec<Violation> = check::check(&self.layout).iter().map(|i| self.describe(i)).collect();
        v.extend(self.check_heat());
        v.extend(self.check_labels());
        v
    }

    pub fn measure(&self) -> Measures {
        let area = |q: &[[f64; 2]]| poly_area(&pts(q));
        let mut m = Measures {
            board_area_mm2: area(&self.circuit.outline.points) - self.circuit.outline.cutouts.iter().map(|c| area(c)).sum::<f64>(),
            parts_placed: self.layout.poses.iter().flatten().count(),
            labels_placed: self.labels.len(),
            smallest_gap_mm: check::smallest_gap(&self.layout),
            ..Default::default()
        };
        for it in self.layout.items.values() {
            match it {
                Item::Path { group, points, .. } => {
                    m.corners += points.len().saturating_sub(2);
                    let l: f64 = points.windows(2).map(|w| w[0].dist(w[1])).sum();
                    m.track_length_mm += l;
                    *m.net_length_mm.entry(self.circuit.nets[*group].name.clone()).or_default() += l;
                }
                Item::Joint { .. } => m.vias += 1,
                _ => {}
            }
        }
        for (q, pair) in self.circuit.pairs.iter().zip(&self.layout.task.pairs) {
            let all = matches(&self.layout, pair);
            let most = |f: fn(&Match) -> f64| all.iter().map(f).max_by(f64::total_cmp).map(|v| (v * 1e3).round() / 1e3);
            m.pairs.push(PairMeasures { nets: q.nets.clone(), skew_mm: most(Match::skew), loose_mm: most(|m| m.loose), length_mm: most(|m| m.length[0].max(m.length[1])) });
        }
        m
    }

    /// The operations that rebuild this board from its circuit.
    pub fn to_ops(&self) -> Vec<Op> {
        let c = &self.circuit;
        // Tidies values such as 12.300000000000001; far below any tolerance.
        let r = |v: f64| (v * 1e6).round() / 1e6;
        let rp = |v: &[P]| -> Vec<[f64; 2]> { raw(v).into_iter().map(|q| [r(q[0]), r(q[1])]).collect() };
        let net = |g: usize| c.nets[g].name.clone();
        let layer = |s: usize| c.layers[s].name.clone();
        let mut ops = vec![Op::SetLayers { layers: c.layers.clone() }, Op::SetOutline { outline: c.outline.clone() }];
        for (part, q) in c.parts.iter().zip(&self.layout.poses) {
            if let Some(q) = q {
                let side = if q.flipped { Side::Bottom } else { Side::Top };
                let pose = part.fixed.map_or(PoseArgs { x: r(q.x), y: r(q.y), rot: q.rot, side }, |f| PoseArgs { x: f.x, y: f.y, rot: f.rot, side: f.side });
                ops.push(Op::PlacePart { r#ref: part.r#ref.clone(), pose });
            }
        }
        for it in self.layout.items.values() {
            ops.push(match it {
                Item::Path { group, sheet, width, points } => Op::AddTrack { net: net(*group), layer: layer(*sheet), width: r(*width), path: rp(points) },
                Item::Joint { group, at } => Op::AddVia { net: net(*group), at: rp(&[*at])[0] },
                Item::Fill { group, sheet, region } => Op::FillArea { net: net(*group), layer: layer(*sheet), region: region.as_ref().map(|q| rp(q)) },
                Item::Block { region, sheets, blocks } => Op::BlockArea {
                    region: rp(region),
                    layers: sheets.iter().map(|&s| layer(s)).collect(),
                    blocks: [(blocks.paths, Blocked::Copper), (blocks.joints, Blocked::Vias), (blocks.bodies, Blocked::Parts)]
                        .into_iter().filter(|q| q.0).map(|q| q.1).collect(),
                },
            });
        }
        for (part, q) in &self.labels {
            ops.push(Op::PlaceLabel { r#ref: part.clone(), pose: PoseArgs { x: r(q.x), y: r(q.y), ..*q } });
        }
        ops
    }
}
