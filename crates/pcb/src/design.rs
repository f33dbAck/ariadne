//! From circuit to finished board.
use crate::board::{Board, Op};
use crate::circuit::{Block, Circuit};
use layout::arrange::{ArrangeOptions, Shuffle};
use layout::compact::{CompactError, Compactor, Prices, Progress};
use layout::coupling::coupling;
use layout::route::{Negotiated, RouteError, RouteOptions};
use layout::nest::{Cluster, Nest};
use layout::solve::{Failure, Solver};
use maths::graph::Buckets;
use serde_json::{json, Value};

pub const FORMAT: &str = "ariadne/1";

#[derive(Clone, Copy, Debug)]
pub struct Options {
    pub first_seed: u64,
    pub attempts: u64,
    pub threads: usize,
    /// Extra room kept around every part (mm).
    pub margin: f64,
    pub purpose: Purpose,
    /// What one unit of harm from the circuit's `couplings` costs (mm2).
    pub harm_price: f64,
    pub arrange: ArrangeOptions,
    pub route: RouteOptions,
    /// Tries for each of the circuit's blocks; 0 lays everything out at once.
    pub block_attempts: u64,
}
impl Default for Options {
    fn default() -> Self {
        Options {
            first_seed: 0,
            attempts: 32,
            threads: std::thread::available_parallelism().map_or(1, |n| n.get()),
            margin: 0.4,
            purpose: Purpose::Batch,
            harm_price: 0.0,
            arrange: ArrangeOptions { steps: 200_000, grid: 0.1, crossing_cost: 5.0, starts: 4 },
            route: RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 14, loose_cost: 1.5, corner_cost: 0.5 },
            block_attempts: 160,
        }
    }
}

fn solver(opt: &Options) -> Solver {
    Solver {
        margin: opt.margin,
        arranger: Box::new(Shuffle { options: opt.arrange }),
        router: Box::new(Negotiated::<Buckets>::new(opt.route)),
        wide_run: Some(WIDE_RUN),
    }
}

/// Lays out the circuit's blocks, each on its own, as small as it can.
fn nest(b: &Board, opt: &Options) -> Result<Nest, String> {
    let c = &b.circuit;
    fn cluster(c: &Circuit, b: &Block) -> Cluster {
        Cluster {
            bodies: b.parts.iter().map(|n| c.parts.iter().position(|q| q.r#ref == *n).expect("validated part")).collect(),
            inner: b.blocks.iter().map(|q| cluster(c, q)).collect(),
        }
    }
    let blocks: &[Block] = if opt.block_attempts > 0 { &c.blocks } else { &[] };
    let clusters: Vec<Cluster> = blocks.iter().map(|q| cluster(c, q)).collect();
    let how = Compactor {
        // Tracks are widened later, when the whole board is there.
        solver: Solver { wide_run: None, ..solver(&Options { arrange: ArrangeOptions { steps: opt.arrange.steps.min(80_000), ..opt.arrange }, ..*opt }) },
        prices: Purpose::Batch.prices(opt.harm_price),
        grid: opt.arrange.grid,
        keep_space: false,
        tries: opt.block_attempts,
        extra_tries: 7 * opt.block_attempts,
        threads: opt.threads,
        first_seed: opt.first_seed,
    };
    Nest::new(&b.layout, &clusters, &how).map_err(|e| {
        let mut list = blocks;
        let mut names = vec![];
        for &k in &e.0 {
            names.push(list[k].name.clone());
            list = &list[k].blocks;
        }
        format!("no valid layout found for block {}", names.join(", in it "))
    })
}

/// Tracks change width only where the new width holds for this long, in mm.
const WIDE_RUN: f64 = 5.0;

/// What "cheap" means. The figures are equivalent areas in mm2; only their
/// ratios matter. They are stand-ins, not a manufacturer's prices.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Purpose {
    /// Many boards made on large panels: every mm2 counts.
    Batch,
    /// A few boards made one by one, at a price that doesn't depend on size
    /// between about 30 and 100 mm a side, but is higher for smaller ones.
    Prototype,
}
impl Purpose {
    fn prices(self, harm: f64) -> Prices {
        match self {
            Purpose::Batch => Prices { area: 1.0, joint: 0.5, length: 0.02, harm },
            Purpose::Prototype => Prices { area: 0.0, joint: 0.5, length: 0.02, harm },
        }
    }
}
/// JLCPCB adds a charge to single boards of 30 mm or less on either side.
const PROTOTYPE_SIDE: f64 = 30.1;

/// Finds the best board it can within `opt.attempts` tries, no larger than the
/// circuit's outline. The outline is replaced.
pub fn shrink(b: &mut Board, opt: &Options, progress: impl FnMut(&Progress)) -> Result<(), String> {
    let mut start = b.clone();
    if opt.purpose == Purpose::Prototype {
        let o = maths::geom::Bbox::of(&start.layout.task.space.boundary);
        let (w, h) = ((o.x1 - o.x0).min(PROTOTYPE_SIDE), (o.y1 - o.y0).min(PROTOTYPE_SIDE));
        let points = vec![[o.x0, o.y0], [o.x0 + w, o.y0], [o.x0 + w, o.y0 + h], [o.x0, o.y0 + h]];
        let r = start.apply(&Op::SetOutline { outline: crate::circuit::Outline { points, cutouts: start.circuit.outline.cutouts.clone() } });
        r.error.map_or(Ok(()), Err)?;
    }
    let c = Compactor {
        solver: solver(opt),
        prices: opt.purpose.prices(opt.harm_price),
        grid: opt.arrange.grid,
        keep_space: opt.purpose == Purpose::Prototype,
        tries: opt.attempts,
        extra_tries: 0,
        threads: opt.threads,
        first_seed: opt.first_seed,
    };
    let n = nest(&start, opt)?;
    let l = c.run(&n.layout, progress).map_err(|e| match e {
        CompactError::OddSpace => "only a rectangular outline without cut-outs can be shrunk".to_string(),
        CompactError::NothingFound => "no valid layout found".to_string(),
    })?;
    b.circuit.outline.points = l.task.space.boundary.iter().map(|&q| q.into()).collect();
    b.layout = n.open(&l);
    b.add_heat_copper();
    Ok(())
}

/// Stray capacitance between nets in pF, largest first. Smaller `step` (mm) is
/// more exact and much slower.
pub fn stray(b: &Board, step: f64) -> Value {
    let m = coupling(&b.layout, step);
    let name = |i: usize| &b.circuit.nets[i].name;
    let mut v: Vec<(usize, usize, f64)> = (0..m.len()).flat_map(|i| (0..i).map(move |j| (j, i))).map(|(j, i)| (j, i, m[j][i])).filter(|q| q.2 > 1e-5).collect();
    v.sort_by(|a, b| b.2.total_cmp(&a.2));
    v.iter().map(|&(i, j, c)| json!({"nets": [name(i), name(j)], "pf": (c * 1e5).round() / 1e5})).collect()
}

/// Tries with one set of blocks before the blocks are laid out afresh.
const TRIES_PER_SET: u64 = 8;

/// Fills in the board and returns the seed that worked.
pub fn design(b: &mut Board, opt: &Options) -> Result<u64, String> {
    let solver = solver(opt);
    let end = opt.first_seed + opt.attempts.max(1);
    let in_blocks = opt.block_attempts > 0 && !b.circuit.blocks.is_empty();
    let mut why: Vec<(String, u64)> = vec![];
    let mut note = |text: String, tries: u64| match why.iter_mut().find(|w| w.0 == text) {
        Some(w) => w.1 += tries,
        None => why.push((text, tries)),
    };
    let mut from = opt.first_seed;
    while from < end {
        let to = if in_blocks { end.min(from + TRIES_PER_SET) } else { end };
        let seeds = from..to;
        from = to;
        let n = match nest(b, &Options { first_seed: seeds.start, ..*opt }) {
            Ok(n) => n,
            Err(e) => {
                note(e, seeds.end - seeds.start);
                continue;
            }
        };
        match solver.solve(&n.layout, seeds, opt.threads) {
            Ok(s) => {
                b.layout = n.open(&s.layout);
                b.add_heat_copper();
                return Ok(s.seed);
            }
            Err(failed) => {
                for (_, f) in &failed {
                    note(explain(b, &n, f), 1);
                }
            }
        }
    }
    why.sort_by_key(|w| std::cmp::Reverse(w.1));
    let lines: Vec<String> = why.iter().map(|(t, n)| format!("  {n} of {} tries: {t}", opt.attempts.max(1))).collect();
    Err(format!("no valid layout found\n{}", lines.join("\n")))
}

fn explain(b: &Board, n: &Nest, f: &Failure) -> String {
    match f {
        Failure::DoesNotFit => "the parts don't fit on the board without overlapping or breaking a max_distance".into(),
        Failure::Route(RouteError::StillConflicting { tries }) => format!("tracks still conflict after {tries} tries"),
        Failure::Route(RouteError::Unreachable { group, body, terminal }) => {
            let (body, terminal) = n.origin(*body, *terminal);
            format!("no track for {} fits through to {}", b.circuit.nets[*group].name, b.pad_name(body, terminal))
        }
        // Item ids belong to the failed layout, so only the rule is named.
        Failure::Rejected(i) => format!("a finished layout broke a rule: {:?}", i.rule),
    }
}

pub fn to_json(b: &Board, seed: Option<u64>) -> Value {
    json!({
        "format": FORMAT,
        "name": b.circuit.name,
        "seed": seed,
        "violations": b.check(),
        "measures": b.measure(),
        "operations": b.to_ops(),
        "circuit": b.circuit,
    })
}

/// Rebuilds a finished design from its circuit and operations.
pub fn from_json(text: &str) -> Result<Board, String> {
    #[derive(serde::Deserialize)]
    struct Saved {
        format: String,
        circuit: crate::circuit::Circuit,
        operations: Vec<Op>,
    }
    let s: Saved = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if s.format != FORMAT {
        return Err(format!("this file uses the format {}, not {FORMAT}", s.format));
    }
    s.circuit.validate()?;
    let mut b = Board::new(s.circuit);
    for op in &s.operations {
        let r = b.apply(op);
        if let Some(e) = r.error {
            return Err(e);
        }
    }
    Ok(b)
}
