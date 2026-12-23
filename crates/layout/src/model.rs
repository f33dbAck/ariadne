use maths::geom::{p, Bbox, Shape, P};
use std::collections::BTreeMap;
use std::sync::Arc;

#[derive(Clone, Debug, Default)]
pub struct Sheet {
    /// Set when the whole sheet belongs to one group and carries no paths.
    pub solid: Option<usize>,
    /// Distance to the next sheet.
    pub gap_below: f64,
}

#[derive(Clone, Debug)]
pub struct Space {
    pub boundary: Vec<P>,
    pub holes: Vec<Vec<P>>,
    pub sheets: Vec<Sheet>,
    /// Relative permittivity of what separates the sheets.
    pub permittivity: f64,
}

/// Sizes and smallest gaps.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Between any two things of different groups.
    pub gap: f64,
    /// Between a joint and a path of different groups.
    pub joint_path_gap: f64,
    pub joint_radius: f64,
    pub joint_hole_radius: f64,
    /// Between any two holes, even of the same group.
    pub hole_gap: f64,
    pub edge_gap: f64,
    /// Around a fill.
    pub fill_gap: f64,
    /// How far from its side a body held against it may be.
    pub side_reach: f64,
    /// Fills vanish where they would be thinner than this.
    pub fill_min_width: f64,
}

#[derive(Clone, Debug)]
pub struct Terminal {
    /// Position and shape relative to the body.
    pub at: P,
    pub shape: Shape,
    /// Above zero: the terminal passes through every sheet around a hole.
    pub hole_radius: f64,
    /// It is on every sheet even without a hole of its own.
    pub through: bool,
    pub group: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    /// Degrees.
    pub rot: f64,
    /// Mirrored, and facing the last sheet instead of the first.
    pub flipped: bool,
}
impl Pose {
    pub fn apply(&self, q: P) -> P {
        let q = if self.flipped { p(-q.x, q.y) } else { q };
        q.rot(self.rot).add(p(self.x, self.y))
    }

    /// The pose of something that has the pose `inner` within this one.
    pub fn then(&self, inner: &Pose) -> Pose {
        assert!(!self.flipped, "a body made of others can't be flipped");
        let at = self.apply(p(inner.x, inner.y));
        Pose { x: at.x, y: at.y, rot: (self.rot + inner.rot).rem_euclid(360.0), flipped: inner.flipped }
    }
}

/// A side of the space; `Top` is the one with the smallest y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Side {
    Left,
    Right,
    Top,
    Bottom,
}
impl Side {
    /// How far a box is from this side of the box around it.
    pub fn distance(self, inner: &Bbox, outer: &Bbox) -> f64 {
        match self {
            Side::Left => inner.x0 - outer.x0,
            Side::Right => outer.x1 - inner.x1,
            Side::Top => inner.y0 - outer.y0,
            Side::Bottom => outer.y1 - inner.y1,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Body {
    /// x0, y0, x1, y1 of the room the body needs.
    pub room: [f64; 4],
    pub terminals: Vec<Terminal>,
    pub fixed: Option<Pose>,
    /// The side of the space this body must sit at.
    pub against: Option<Side>,
    /// Paths and joints that already link some of the terminals, relative to
    /// the body. They move and turn with it, and the router keeps them where
    /// it can.
    pub links: Vec<Item>,
}

#[derive(Clone, Debug)]
pub struct Group {
    /// Narrowest path allowed on each sheet.
    pub min_width: Vec<f64>,
    /// Width the router uses.
    pub width: f64,
    /// Finished paths are widened up to this where there is room.
    pub best_width: f64,
    /// How much its length counts when arranging bodies.
    pub weight: f64,
    /// Lets paths be narrower than `min_width` close to where they end.
    pub neck: Option<Neck>,
    /// Longest that all its paths may be together; infinite if it doesn't matter.
    pub max_length: f64,
}

/// A narrower stretch of path, for terminals that a full one can't get to.
#[derive(Clone, Copy, Debug)]
pub struct Neck {
    pub width: f64,
    /// How far from a terminal of the same group it may reach.
    pub reach: f64,
}

/// Two terminals (body, terminal) that must be close together.
#[derive(Clone, Copy, Debug)]
pub struct Tie {
    pub ends: [(usize, usize); 2],
    /// Largest straight distance between them.
    pub most: f64,
}

/// Two groups whose paths run side by side and are about equally long.
#[derive(Clone, Copy, Debug)]
pub struct Pair {
    pub groups: [usize; 2],
    /// Between the two paths where they run together.
    pub gap: f64,
    /// Largest difference in length between any two stages (see `pair`).
    pub max_skew: f64,
    /// How far either path may run without the other beside it.
    pub max_loose: f64,
}

/// What has to be solved. Doesn't change while solving.
#[derive(Clone, Debug)]
pub struct Task {
    pub space: Space,
    pub limits: Limits,
    pub bodies: Vec<Body>,
    pub groups: Vec<Group>,
    /// Pairs of (body, terminal) that should end up close together.
    pub attract: Vec<[(usize, usize); 2]>,
    /// The same with a firm limit.
    pub ties: Vec<Tie>,
    /// (group, sheet) to fill after routing.
    pub fills: Vec<(usize, usize)>,
    /// Groups that go on outside the space. The router makes sure that they can
    /// all reach the boundary at the same time, but leaves the way out open.
    pub exits: Vec<usize>,
    /// Groups that are linked later, by a fill. For now each terminal only
    /// needs a free way to a spot for a joint, or to the boundary.
    pub later: Vec<usize>,
    pub pairs: Vec<Pair>,
    /// Groups that should not influence each other: (group, group, harm per pF
    /// between them). Harm adds up with its sign, so effects can cancel.
    pub couplings: Vec<(usize, usize, f64)>,
}
impl Task {
    pub fn face(&self, flipped: bool) -> usize {
        if flipped { self.space.sheets.len() - 1 } else { 0 }
    }
    pub fn has_solid_sheet(&self, group: usize) -> bool {
        self.space.sheets.iter().any(|s| s.solid == Some(group))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Blocks {
    pub paths: bool,
    pub joints: bool,
    pub bodies: bool,
}

#[derive(Clone, Debug)]
pub enum Item {
    Path { group: usize, sheet: usize, width: f64, points: Vec<P> },
    Joint { group: usize, at: P },
    Fill { group: usize, sheet: usize, region: Option<Vec<P>> },
    Block { region: Vec<P>, sheets: Vec<usize>, blocks: Blocks },
}

impl Item {
    /// The same item under a pose. Fills and blocked regions don't move.
    pub fn posed(&self, q: &Pose) -> Item {
        match self {
            Item::Path { group, sheet, width, points } => {
                Item::Path { group: *group, sheet: *sheet, width: *width, points: points.iter().map(|&a| q.apply(a)).collect() }
            }
            Item::Joint { group, at } => Item::Joint { group: *group, at: q.apply(*at) },
            other => other.clone(),
        }
    }
}

/// A task together with the answer so far.
#[derive(Clone, Debug)]
pub struct Layout {
    pub task: Arc<Task>,
    pub poses: Vec<Option<Pose>>,
    pub items: BTreeMap<u32, Item>,
    next_id: u32,
}

/// A terminal where it sits in the space.
#[derive(Clone, Debug)]
pub struct Placed {
    pub body: usize,
    pub terminal: usize,
    pub group: Option<usize>,
    pub at: P,
    pub shape: Shape,
    pub hole_radius: f64,
    /// None: present on every sheet.
    pub sheet: Option<usize>,
}
impl Placed {
    pub fn on(&self, sheet: usize) -> bool {
        self.sheet.map_or(true, |s| s == sheet)
    }
}

impl Layout {
    pub fn new(task: Task) -> Layout {
        let poses = task.bodies.iter().map(|b| b.fixed).collect();
        Layout { task: Arc::new(task), poses, items: BTreeMap::new(), next_id: 1 }
    }

    pub fn add(&mut self, item: Item) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        self.items.insert(id, item);
        id
    }

    pub fn placed(&self) -> Vec<Placed> {
        let mut out = vec![];
        for (i, (body, pose)) in self.task.bodies.iter().zip(&self.poses).enumerate() {
            let Some(pose) = pose else { continue };
            for (k, t) in body.terminals.iter().enumerate() {
                out.push(Placed {
                    body: i,
                    terminal: k,
                    group: t.group,
                    at: pose.apply(t.at),
                    shape: t.shape.map(|q| pose.apply(q)),
                    hole_radius: t.hole_radius,
                    sheet: if t.hole_radius > 0.0 || t.through { None } else { Some(self.task.face(pose.flipped)) },
                });
            }
        }
        out
    }

    pub fn room(&self, body: usize) -> Option<Shape> {
        let pose = self.poses[body]?;
        let c = self.task.bodies[body].room;
        let pts = [p(c[0], c[1]), p(c[2], c[1]), p(c[2], c[3]), p(c[0], c[3])];
        Some(Shape::polygon(&pts.map(|q| pose.apply(q))))
    }

    /// The fills in force, including those of solid sheets.
    pub fn fills(&self) -> Vec<(usize, usize, Option<Vec<P>>)> {
        let mut v = vec![];
        for (i, s) in self.task.space.sheets.iter().enumerate() {
            if let Some(g) = s.solid {
                v.push((g, i, None));
            }
        }
        for it in self.items.values() {
            if let Item::Fill { group, sheet, region } = it {
                v.push((*group, *sheet, region.clone()));
            }
        }
        v
    }
}
