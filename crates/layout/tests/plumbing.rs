//! The layout engine is not about circuit boards: here it connects pumps and
//! taps with pipes, in metres, on the two floors of a building with a stairwell.
use layout::arrange::{ArrangeOptions, Shuffle};
use layout::check::{check, Rule};
use layout::compact::{Compactor, Prices};
use layout::model::*;
use layout::nest::{Cluster, Nest};
use layout::route::{Negotiated, RouteOptions};
use layout::solve::Solver;
use maths::geom::{p, Shape, P};
use maths::graph::{AStar, Dijkstra, ShortestPath};

fn building() -> Task {
    let port = |x, group| Terminal { at: p(x, 0.0), shape: Shape::disc(p(x, 0.0), 0.3), hole_radius: 0.0, through: false, group: Some(group) };
    let machine = |a, b, fixed| Body { room: [-1.5, -0.8, 1.5, 0.8], terminals: vec![port(-1.0, a), port(1.0, b)], fixed, against: None, links: vec![] };
    let at = |x, y| Some(Pose { x, y, rot: 0.0, flipped: false });
    let upstairs = |x, y| Some(Pose { x, y, rot: 0.0, flipped: true });
    Task {
        space: Space {
            boundary: vec![p(0., 0.), p(20., 0.), p(20., 8.), p(12., 8.), p(12., 14.), p(0., 14.)],
            holes: vec![vec![p(8., 4.), p(10., 4.), p(10., 7.), p(8., 7.)]],
            sheets: vec![Sheet::default(), Sheet::default()],
            permittivity: 1.0,
        },
        limits: Limits { gap: 0.2, joint_path_gap: 0.2, joint_radius: 0.3, joint_hole_radius: 0.2, hole_gap: 0.3, edge_gap: 0.2, side_reach: 0.5, fill_gap: 0.2, fill_min_width: 0.25 },
        bodies: vec![machine(0, 1, at(3., 2.)), machine(1, 0, at(17., 3.)), machine(0, 1, upstairs(5., 12.)), machine(2, 2, None), machine(2, 0, None)],
        groups: vec![Group { min_width: vec![0.3, 0.3], width: 0.3, best_width: 0.3, weight: 1.0, neck: None, max_length: f64::INFINITY }; 3],
        attract: vec![],
        ties: vec![],
        fills: vec![],
        exits: vec![],
        later: vec![],
        pairs: vec![],
        couplings: vec![],
    }
}

fn solver<S: ShortestPath + 'static>() -> Solver {
    Solver {
        margin: 0.6,
        arranger: Box::new(Shuffle { options: ArrangeOptions { steps: 30_000, grid: 0.1, crossing_cost: 5.0, starts: 1 } }),
        router: Box::new(Negotiated::<S>::new(RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 30, loose_cost: 1.5, corner_cost: 0.5 })),
        wide_run: None,
    }
}

#[test]
fn pipes_in_a_building() {
    let start = Layout::new(building());
    let s = solver::<AStar>().solve(&start, 0..8, 4).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(check(&s.layout).is_empty());
    // The machine upstairs can only be reached through the floor.
    assert!(s.layout.items.values().any(|i| matches!(i, Item::Joint { .. })));
}

#[test]
fn path_methods_are_interchangeable() {
    let s = solver::<Dijkstra>().solve(&Layout::new(building()), 0..8, 4).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(check(&s.layout).is_empty());
}

#[test]
fn a_pipe_through_the_stairwell_is_refused() {
    let mut l = Layout::new(building());
    l.add(Item::Path { group: 0, sheet: 0, width: 0.3, points: vec![p(7., 5.), p(11., 5.)] });
    assert!(check(&l).iter().any(|i| i.rule == Rule::EdgeGap));
}

fn compactor(tries: u64) -> Compactor {
    Compactor { solver: solver::<AStar>(), prices: Prices { area: 1.0, joint: 0.5, length: 0.02, harm: 0.0 }, grid: 0.1, keep_space: false, tries, extra_tries: 0, threads: 4, first_seed: 0 }
}

/// Six machines in a row of pipes: 0-1, 1-2 and so on, ends open.
fn plant() -> Layout {
    let mut t = building();
    t.space.boundary = vec![p(0., 0.), p(24., 0.), p(24., 16.), p(0., 16.)];
    t.space.holes.clear();
    t.groups = vec![t.groups[0].clone(); 7];
    let shape = t.bodies[3].clone();
    t.bodies = (0..6).map(|k| {
        let mut b = shape.clone();
        (b.terminals[0].group, b.terminals[1].group) = (Some(k), Some(k + 1));
        b
    }).collect();
    Layout::new(t)
}

#[test]
fn clusters_within_clusters_stay_together() {
    let start = plant();
    let inner = |a, b| Cluster { bodies: vec![a, b], inner: vec![] };
    let clusters = [Cluster { bodies: vec![4], inner: vec![inner(0, 1), inner(2, 3)] }];
    let nest = Nest::new(&start, &clusters, &compactor(16)).unwrap_or_else(|e| panic!("{e:?}"));
    // One cluster of five machines, and one machine on its own.
    assert_eq!(nest.layout.task.bodies.len(), 2);
    let brought = &nest.layout.task.bodies[0].links;
    assert!(brought.iter().any(|i| matches!(i, Item::Path { group: 1, .. })));
    assert_eq!(nest.origin(1, 1), (5, 1));

    let s = solver::<AStar>().solve(&nest.layout, 0..8, 4).unwrap_or_else(|e| panic!("{e:?}"));
    let whole = nest.open(&s.layout);
    assert!(check(&whole).is_empty(), "{:?}", check(&whole));
    // Inside the cluster nothing has moved, however the cluster was turned.
    let apart = |l: &Layout, a: usize, b: usize| {
        let at = |i: usize| l.poses[i].map(|q| p(q.x, q.y)).unwrap();
        at(a).dist(at(b))
    };
    let again = nest.open(&solver::<AStar>().solve(&nest.layout, 8..16, 4).unwrap_or_else(|e| panic!("{e:?}")).layout);
    for (a, b) in [(0, 1), (1, 2), (3, 4)] {
        assert!((apart(&whole, a, b) - apart(&again, a, b)).abs() < 1e-6);
    }
    assert_ne!(whole.poses, again.poses);
}

#[test]
fn links_in_the_way_are_made_again() {
    // A body that brings a pipe right across the only way through.
    let mut t = plant().task.as_ref().clone();
    t.space.boundary = vec![p(0., 0.), p(12., 0.), p(12., 6.), p(0., 6.)];
    t.space.sheets.truncate(1);
    t.groups.truncate(2);
    let port = |x, y, group| Terminal { at: p(x, y), shape: Shape::disc(p(x, y), 0.3), hole_radius: 0.0, through: false, group: Some(group) };
    let still = |terminals, links| Body { room: [-0.4, -0.4, 0.4, 0.4], terminals, fixed: Some(Pose { x: 6.0, y: 3.0, rot: 0.0, flipped: false }), against: None, links };
    // The pipe runs from wall to wall below its ends, though it needn't.
    let detour = Item::Path { group: 0, sheet: 0, width: 0.3, points: vec![p(0., -2.), p(-3., -2.), p(-3., 2.5), p(0., 2.5), p(0., 0.)] };
    t.bodies = vec![still(vec![port(0., -2., 0), port(0., 0., 0)], vec![detour]), still(vec![port(-5., 0., 1), port(-1.5, 0., 1)], vec![])];
    t.bodies[1].room = [-5.4, -0.4, -1.1, 0.4];
    let mut l = Layout::new(t);
    use layout::route::Router;
    Negotiated::<AStar>::new(RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 30, loose_cost: 1.5, corner_cost: 0.5 }).route(&mut l).unwrap();
    assert!(check(&l).is_empty(), "{:?}", check(&l));
    // Left alone, the same pipe is kept exactly as it came.
    let mut t = l.task.as_ref().clone();
    t.bodies.truncate(1);
    let mut l = Layout::new(t);
    Negotiated::<AStar>::new(RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 30, loose_cost: 1.5, corner_cost: 0.5 }).route(&mut l).unwrap();
    assert!(matches!(l.items.values().collect::<Vec<_>>()[..], [Item::Path { points, .. }] if points.len() == 5));
}

#[test]
fn paths_widen_only_where_there_is_room() {
    let mut t = building();
    t.groups[0].best_width = 1.0;
    let mut l = Layout::new(t);
    // Runs beside the pump at (3, 2) and then into the open.
    l.add(Item::Path { group: 0, sheet: 0, width: 0.3, points: vec![p(1., 1.3), p(9., 1.3)] });
    let before = check(&l).len();
    layout::widen::widen(&mut l, 1.0);
    assert_eq!(check(&l).len(), before);
    let widths: Vec<f64> = l.items.values().filter_map(|i| if let Item::Path { width, .. } = i { Some(*width) } else { None }).collect();
    assert!(widths.iter().any(|w| *w < 0.9) && widths.iter().any(|w| (*w - 1.0).abs() < 1e-9), "{widths:?}");
}

/// A flow and a return pipe from a boiler, past a wall, to a radiator whose
/// ports are the other way round.
fn heating() -> Layout {
    let mut t = building();
    t.space.boundary = vec![p(0., 0.), p(30., 0.), p(30., 14.), p(0., 14.)];
    t.space.holes = vec![vec![p(12., 0.5), p(14., 0.5), p(14., 9.), p(12., 9.)]];
    let machine = |a, b, x, y, rot| {
        let port = |x, group| Terminal { at: p(x, 0.0), shape: Shape::disc(p(x, 0.0), 0.3), hole_radius: 0.0, through: false, group: Some(group) };
        Body { room: [-1.5, -0.8, 1.5, 0.8], terminals: vec![port(-1.0, a), port(1.0, b)], fixed: Some(Pose { x, y, rot, flipped: false }), against: None, links: vec![] }
    };
    t.bodies = vec![machine(0, 1, 4., 4., 90.0), machine(0, 1, 25., 4., 90.0)];
    t.groups.truncate(2);
    t.pairs = vec![Pair { groups: [0, 1], gap: 0.3, max_skew: 0.3, max_loose: 6.0 }];
    Layout::new(t)
}

#[test]
fn a_pair_runs_side_by_side_and_equally_long() {
    let s = solver::<AStar>().finish(heating()).unwrap_or_else(|e| panic!("{e:?}"));
    let m = layout::pair::matches(&s, &s.task.pairs[0]);
    assert_eq!(m.len(), 1);
    assert!(m[0].skew() <= 0.3 && m[0].loose <= 6.0 && m[0].length[0] > 21.0, "{m:?}");
    // Without the pair they take no notice of each other.
    let mut t = (*heating().task).clone();
    let pair = t.pairs.pop().unwrap();
    let s = solver::<AStar>().finish(Layout::new(t)).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(layout::pair::matches(&s, &pair)[0].loose > 20.0);
}

#[test]
fn a_pair_that_strays_is_refused() {
    let with = |second: Vec<P>| {
        let mut l = heating();
        l.add(Item::Path { group: 0, sheet: 0, width: 0.3, points: vec![p(4., 5.), p(4., 10.), p(25., 10.), p(25., 5.)] });
        l.add(Item::Path { group: 1, sheet: 0, width: 0.3, points: second });
        check(&l).into_iter().map(|i| (i.rule, i.actual.unwrap_or(0.0))).collect::<Vec<_>>()
    };
    let near = [p(4., 3.), p(3.4, 3.), p(3.4, 10.6), p(25.6, 10.6), p(25.6, 3.), p(25., 3.)];
    let size = |v: &[(Rule, f64)], r: Rule| v.iter().find(|q| q.0 == r).map(|q| q.1);
    // 31.0 against 38.6 long.
    let v = with(near.to_vec());
    assert!((size(&v, Rule::Unmatched).unwrap() - 7.6).abs() < 1e-6, "{v:?}");
    assert_eq!(size(&v, Rule::Apart), None, "{v:?}");
    // Two metres off for most of the way.
    let v = with(vec![p(4., 3.), p(2., 3.), p(2., 12.), p(27., 12.), p(27., 3.), p(25., 3.)]);
    assert!(size(&v, Rule::Apart).unwrap() > 20.0, "{v:?}");
}

#[test]
fn finished_paths_have_few_corners() {
    let corners = |corner_cost| {
        let mut s = solver::<AStar>();
        s.router = Box::new(Negotiated::<AStar>::new(RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 30, loose_cost: 1.5, corner_cost }));
        let mut t = building();
        t.bodies.truncate(3);
        let l = s.finish(Layout::new(t)).unwrap_or_else(|e| panic!("{e:?}"));
        let paths: Vec<&Vec<P>> = l.items.values().filter_map(|i| if let Item::Path { points, .. } = i { Some(points) } else { None }).collect();
        let length: f64 = paths.iter().flat_map(|p| p.windows(2)).map(|w| w[0].dist(w[1])).sum();
        (paths.iter().map(|p| p.len() - 2).sum::<usize>(), length)
    };
    let (many, short) = corners(0.0);
    let (few, long) = corners(0.5);
    assert!(few < many && long < short * 1.05, "{few} corners in {long}, {many} in {short}");
}

#[test]
fn ties_and_lengths_are_kept_and_checked() {
    let mut t = plant().task.as_ref().clone();
    // The first and the last machine have no pipe in common.
    t.ties = vec![Tie { ends: [(0, 0), (5, 1)], most: 2.5 }];
    t.groups[2].max_length = 3.0;
    let s = solver::<AStar>().solve(&Layout::new(t), 0..8, 4).unwrap_or_else(|e| panic!("{e:?}"));
    let mut l = s.layout;
    assert!(check(&l).is_empty());
    l.poses[0] = None;
    assert!(!check(&l).iter().any(|i| i.rule == Rule::TooFar));
    l.poses[0] = Some(Pose { x: 23.0, y: 15.0, rot: 0.0, flipped: false });
    l.poses[5] = Some(Pose { x: 2.0, y: 1.0, rot: 0.0, flipped: false });
    l.add(Item::Path { group: 2, sheet: 0, width: 0.3, points: vec![p(2., 14.), p(8., 14.)] });
    let v = check(&l);
    let far = v.iter().find(|i| i.rule == Rule::TooFar).unwrap();
    assert_eq!(far.required, Some(2.5));
    assert!(far.actual.unwrap() > 20.0);
    assert!(v.iter().any(|i| i.rule == Rule::TooLong && i.actual.unwrap() > 6.0));
}

#[test]
fn a_main_narrows_only_close_to_a_crowded_port() {
    // Two ports 0.7 apart, too close for a pipe 1.0 wide, and a main between them.
    let port = |x, y, group| Terminal { at: p(x, y), shape: Shape::disc(p(x, y), 0.15), hole_radius: 0.0, through: false, group: Some(group) };
    let machine = |a, b, x| Body { room: [-1.0, -1.0, 1.0, 1.0], terminals: vec![port(0.0, -0.35, a), port(0.0, 0.35, b)], fixed: Some(Pose { x, y: 4.0, rot: 0.0, flipped: false }), against: None, links: vec![] };
    let mut t = building();
    t.space.boundary = vec![p(0., 0.), p(20., 0.), p(20., 8.), p(0., 8.)];
    t.space.holes.clear();
    t.bodies = vec![machine(0, 1, 2.0), machine(0, 1, 18.0)];
    t.groups.truncate(2);
    t.groups[0] = Group { min_width: vec![1.0; 2], width: 0.3, best_width: 1.0, weight: 1.0, neck: Some(Neck { width: 0.3, reach: 2.0 }), max_length: f64::INFINITY };
    let l = solver::<AStar>().finish(Layout::new(t.clone())).unwrap_or_else(|e| panic!("{e:?}"));
    let long = |wide: bool| l.items.values().filter_map(|i| match i {
        Item::Path { group: 0, width, points, .. } if (*width >= 1.0) == wide => Some(points.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>()),
        _ => None,
    }).sum::<f64>();
    assert!(long(true) > 11.0 && long(false) > 0.1 && long(false) < 4.5, "{} wide, {} narrow", long(true), long(false));
    // Without a neck there is no way in, and a narrow main is refused.
    t.groups[0].neck = None;
    assert!(solver::<AStar>().finish(Layout::new(t)).is_err());
    let mut bad = l.clone();
    bad.items.retain(|_, i| !matches!(i, Item::Path { group: 0, .. }));
    bad.add(Item::Path { group: 0, sheet: 0, width: 0.3, points: vec![p(2., 3.65), p(18., 3.65)] });
    assert_eq!(check(&bad).iter().map(|i| i.rule).collect::<Vec<_>>(), [Rule::TooNarrow]);
}

#[test]
fn a_fill_links_what_it_reaches_and_must_hold_it_well() {
    // Radiators on a heated floor: ports through both floors, in the open.
    let mut t = building();
    t.space.boundary = vec![p(0., 0.), p(20., 0.), p(20., 8.), p(0., 8.)];
    t.space.holes.clear();
    let port = |x, y, group| Terminal { at: p(x, y), shape: Shape::disc(p(x, y), 0.3), hole_radius: 0.1, through: false, group: Some(group) };
    let still = |x, y, group| Body { room: [-0.4, -0.4, 0.4, 0.4], terminals: vec![port(0., 0., group)], fixed: Some(Pose { x, y, rot: 0.0, flipped: false }), against: None, links: vec![] };
    t.bodies = vec![still(4., 4., 0), still(16., 4., 0)];
    t.fills = vec![(0, 0)];
    let l = solver::<AStar>().finish(Layout::new(t.clone())).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(!l.items.values().any(|i| matches!(i, Item::Path { .. } | Item::Joint { .. })), "the floor does it all");
    // Pipes of another group leave only one of its four bridges to the first port.
    let mut l = l;
    let wall = |points| Item::Path { group: 1, sheet: 0, width: 0.3, points };
    l.add(wall(vec![p(4.0, 3.1), p(3.3, 3.1), p(3.1, 3.3), p(3.1, 4.7), p(3.3, 4.9), p(4.3, 4.9)]));
    l.add(wall(vec![p(4.9, 4.2), p(4.9, 5.4), p(4.3, 5.4), p(4.3, 4.9)]));
    let v = check(&l);
    assert_eq!(v.iter().map(|i| i.rule).collect::<Vec<_>>(), [Rule::WeaklyHeld], "{v:?}");
    // The router gives it a pipe of its own.
    l.add(Item::Path { group: 0, sheet: 0, width: 0.3, points: vec![p(4., 4.), p(6., 3.0)] });
    assert!(check(&l).is_empty(), "{:?}", check(&l));
}
