//! The layout engine is not about circuit boards: here it connects pumps and
//! taps with pipes, in metres, on the two floors of a building with a stairwell.
use layout::arrange::{ArrangeOptions, Shuffle};
use layout::check::{check, Rule};
use layout::model::*;
use layout::route::{Negotiated, RouteOptions};
use layout::solve::Solver;
use maths::geom::{p, Shape};
use maths::graph::{AStar, Dijkstra, ShortestPath};

fn building() -> Task {
    let port = |x, group| Terminal { at: p(x, 0.0), shape: Shape::disc(p(x, 0.0), 0.3), hole_radius: 0.0, group: Some(group) };
    let machine = |a, b, fixed| Body { room: [-1.5, -0.8, 1.5, 0.8], terminals: vec![port(-1.0, a), port(1.0, b)], fixed, against: None };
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
        groups: vec![Group { min_width: vec![0.3, 0.3], width: 0.3, weight: 1.0 }; 3],
        attract: vec![],
        fills: vec![],
        couplings: vec![],
    }
}

fn solver<S: ShortestPath + 'static>() -> Solver {
    Solver {
        margin: 0.6,
        arranger: Box::new(Shuffle { options: ArrangeOptions { steps: 30_000, grid: 0.1, crossing_cost: 5.0 } }),
        router: Box::new(Negotiated::<S>::new(RouteOptions { grid: 0.1, joint_cost: 2.0, tries_per_group: 30 })),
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
