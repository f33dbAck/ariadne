use ariadne::board::{Board, Op, Reply};
use ariadne::circuit::{Block, Circuit, Distance, Heat, Pair};
use ariadne::design::{design, from_json, shrink, stray, to_json, Options, Purpose};

fn tiny() -> Board {
    Board::load(include_str!("../../../examples/tiny.json")).unwrap()
}
fn op(b: &mut Board, text: &str) -> Reply {
    b.apply(&serde_json::from_str::<Op>(text).unwrap())
}

#[test]
fn an_agent_can_build_undo_and_remove() {
    let mut b = tiny();
    assert!(op(&mut b, r#"{"op":"place_part","ref":"J1","x":2.2,"y":6.2}"#).ok);
    assert!(op(&mut b, r#"{"op":"place_part","ref":"R1","x":10,"y":5}"#).ok);
    let id = op(&mut b, r#"{"op":"add_track","net":"VCC","layer":"F.Cu","width":0.2,"path":[[2.2,6.2],[9.2,5]]}"#).id.unwrap();
    assert_eq!(op(&mut b, r#"{"op":"measure"}"#).measures.unwrap().parts_placed, 2);
    // VCC now joins J1.1 and R1.1; four parts minus R1 are still to be placed.
    let v = op(&mut b, r#"{"op":"check"}"#).violations.unwrap();
    assert_eq!(v.iter().filter(|v| v.rule == "part_not_placed").count(), 3);
    assert_eq!(v.len(), 3, "{v:?}");
    assert!(op(&mut b, &format!(r#"{{"op":"remove","id":"{id}"}}"#)).ok);
    assert!(b.check().iter().any(|v| v.rule == "not_connected"));
    assert!(op(&mut b, r#"{"op":"undo"}"#).ok);
    assert!(!b.check().iter().any(|v| v.rule == "not_connected"));
}

#[test]
fn mistakes_are_explained_and_change_nothing() {
    let mut b = tiny();
    for (bad, why) in [
        (r#"{"op":"place_part","ref":"R9","x":1,"y":1}"#, "unknown part R9"),
        (r#"{"op":"place_part","ref":"R9","x":1,"y":1,"rot":90}"#, "unknown part"),
        (r#"{"op":"add_via","net":"nope","at":[1,1]}"#, "unknown net nope"),
        (r#"{"op":"remove","id":"77"}"#, "77"),
        (r#"{"op":"fill_area","net":"GND","layer":"B.Cu","region":[[0,0],[1,1]]}"#, "three points"),
        (r#"{"op":"undo"}"#, "nothing to undo"),
    ] {
        let r = op(&mut b, bad);
        assert!(!r.ok && r.error.as_ref().unwrap().contains(why), "{bad}: {r:?}");
    }
    assert!(serde_json::from_str::<Op>(r#"{"op":"add_via","net":"GND","at":[1,1],"size":3}"#).is_err());
}

#[test]
fn blocked_areas_are_respected() {
    let mut b = tiny();
    op(&mut b, r#"{"op":"block_area","region":[[5,0],[12,0],[12,15],[5,15]],"blocks":["parts"]}"#);
    op(&mut b, r#"{"op":"block_area","region":[[5,0],[8,0],[8,12],[5,12]],"layers":["F.Cu"],"blocks":["copper"]}"#);
    design(&mut b, &Options::default()).unwrap();
    assert!(b.check().is_empty());
    assert!(b.layout.poses.iter().flatten().all(|q| q.x < 5.0 || q.x > 12.0));
}

#[test]
fn designs_are_repeatable_and_survive_saving() {
    let run = |threads| {
        let mut b = tiny();
        let seed = design(&mut b, &Options { threads, ..Default::default() }).unwrap();
        to_json(&b, Some(seed))
    };
    let (a, b) = (run(1), run(4));
    assert_eq!(a, b);
    let again = from_json(&a.to_string()).unwrap();
    assert!(again.check().is_empty());
    assert_eq!(again.measure().vias as u64, a["measures"]["vias"].as_u64().unwrap());
}

#[test]
fn impossible_boards_are_refused() {
    let mut b = tiny();
    assert!(op(&mut b, r#"{"op":"set_outline","outline":{"points":[[0,0],[5,0],[5,11],[0,11]]}}"#).ok);
    let e = design(&mut b, &Options { attempts: 2, ..Default::default() }).unwrap_err();
    assert!(e.contains("don't fit"), "{e}");
}

#[test]
fn shrinking_gives_a_much_smaller_board_that_still_passes() {
    let run = |threads| {
        let mut b = tiny();
        let mut opt = Options { attempts: 96, threads, ..Default::default() };
        opt.arrange.steps = 20_000;
        let mut costs = vec![];
        shrink(&mut b, &opt, |p| costs.push(p.cost)).unwrap();
        assert!(costs.windows(2).all(|w| w[1] < w[0]), "{costs:?}");
        b
    };
    let b = run(4);
    assert!(b.check().is_empty());
    // The outline was 300 mm2 and the parts alone need 39.4 mm2.
    let area = b.measure().board_area_mm2;
    assert!(area > 39.4 && area < 60.0, "{area}");
    assert_eq!(to_json(&b, None), to_json(&run(1), None));
    assert!(from_json(&to_json(&b, None).to_string()).unwrap().check().is_empty());
}

#[test]
fn edge_parts_must_be_at_their_edge() {
    let mut b = tiny();
    op(&mut b, r#"{"op":"place_part","ref":"J1","x":10,"y":6}"#);
    assert!(b.check().iter().any(|v| v.rule == "part_not_at_edge" && v.message.contains("J1")));
    op(&mut b, r#"{"op":"place_part","ref":"J1","x":2.2,"y":6}"#);
    assert!(!b.check().iter().any(|v| v.rule == "part_not_at_edge"));
}

#[test]
fn an_impossible_size_limit_is_reported() {
    let mut b = tiny();
    op(&mut b, r#"{"op":"set_outline","outline":{"points":[[0,0],[6,0],[6,6],[0,6]]}}"#);
    let mut opt = Options { attempts: 16, ..Default::default() };
    opt.arrange.steps = 20_000;
    assert!(shrink(&mut b, &opt, |_| {}).unwrap_err().contains("no valid layout"));
}

#[test]
fn fixed_parts_stay_where_they_are() {
    let text = include_str!("../../../examples/tiny.json").replace(r#""edge": "left""#, r#""fixed": {"x": 9, "y": 8, "rot": 90}"#);
    let mut b = Board::load(&text).unwrap();
    assert!(op(&mut b, r#"{"op":"place_part","ref":"J1","x":1,"y":1}"#).error.unwrap().contains("fixed"));
    let mut opt = Options { attempts: 48, ..Default::default() };
    opt.arrange.steps = 20_000;
    shrink(&mut b, &opt, |_| {}).unwrap();
    let q = b.layout.poses[0].unwrap();
    assert_eq!((q.x, q.y, q.rot), (9.0, 8.0, 90.0));
    assert!(b.check().is_empty() && b.measure().board_area_mm2 < 100.0);
}

#[test]
fn stray_capacitance_grows_as_tracks_come_closer() {
    let vcc_gnd = |y: f64| {
        let mut b = tiny();
        for (net, y) in [("VCC", 5.0), ("GND", y)] {
            assert!(op(&mut b, &format!(r#"{{"op":"add_track","net":"{net}","layer":"F.Cu","width":0.2,"path":[[5,{y}],[15,{y}]]}}"#)).ok);
        }
        let v = stray(&b, 0.1);
        assert_eq!(v.as_array().unwrap().len(), 1);
        v[0]["pf"].as_f64().unwrap()
    };
    let (near, far) = (vcc_gnd(5.4), vcc_gnd(9.0));
    assert!(near > 1.5 * far && far > 0.0, "{near} {far}");
}

#[test]
fn couplings_must_name_real_nets() {
    let bad = include_str!("../../../examples/filter_2layer.json").replacen(r#""MID",
    "INV""#, r#""MID",
    "NOPE""#, 1);
    assert!(Board::load(&bad).err().unwrap().contains("NOPE"));
}

#[test]
fn prototypes_keep_an_ordinary_size_and_harm_can_be_priced() {
    let run = |harm_price| {
        let mut b = Board::load(include_str!("../../../examples/filter_2layer.json")).unwrap();
        let mut opt = Options { purpose: Purpose::Prototype, harm_price, attempts: 32, ..Default::default() };
        opt.arrange.steps = 40_000;
        let mut harm = 0.0;
        shrink(&mut b, &opt, |p| harm = p.harm).unwrap();
        assert!(b.check().is_empty());
        assert_eq!(b.circuit.outline.points[2], [30.1, 30.0]);
        harm.abs()
    };
    let (free, priced) = (run(0.0), run(1000.0));
    assert!(priced < free, "{priced} {free}");
}

#[test]
fn labels_can_be_placed_checked_and_moved() {
    let mut b = tiny();
    design(&mut b, &Options::default()).unwrap();
    b.place_labels();
    assert_eq!(b.labels.len(), 5);
    assert!(b.check().is_empty(), "{:?}", b.check());
    let again = from_json(&to_json(&b, None).to_string()).unwrap();
    assert_eq!(again.measure().labels_placed, 5);
    // On top of the part's own pads, and then on another label.
    let q = b.layout.poses[1].unwrap();
    assert!(op(&mut b, &format!(r#"{{"op":"place_label","ref":"R1","x":{},"y":{}}}"#, q.x, q.y)).ok);
    assert!(b.check().iter().any(|v| v.rule == "label" && v.message.contains("R1")));
    let t = b.labels["R2"];
    let side = if t.side == ariadne::circuit::Side::Bottom { "bottom" } else { "top" };
    assert!(op(&mut b, &format!(r#"{{"op":"place_label","ref":"R1","x":{},"y":{},"rot":{},"side":"{side}"}}"#, t.x, t.y, t.rot)).ok);
    assert!(b.check().iter().any(|v| v.message.contains("overlap")));
    // A label goes when its part does, and comes back with it.
    assert!(op(&mut b, r#"{"op":"remove","id":"R1"}"#).ok);
    assert_eq!(b.labels.len(), 4);
    assert!(!op(&mut b, r#"{"op":"place_label","ref":"R1","x":1,"y":1}"#).ok);
    assert!(op(&mut b, r#"{"op":"undo"}"#).ok);
    assert_eq!(b.labels.len(), 5);
}

#[test]
fn blocks_are_checked_and_laid_out_together() {
    let mut c: Circuit = Circuit::parse(include_str!("../../../examples/filter_2layer.json")).unwrap();
    let block = |name: &str, parts: &[&str], blocks: Vec<Block>| Block { name: name.into(), parts: parts.iter().map(|q| q.to_string()).collect(), blocks };
    for (parts, why) in [(vec!["R99"], "unknown part"), (vec!["J1"], "set place"), (vec![], "empty"), (vec!["R1", "R1"], "more than one")] {
        c.blocks = vec![block("a", &parts, vec![])];
        assert!(c.validate().unwrap_err().contains(why), "{parts:?}");
    }
    c.blocks = vec![block("stage", &["R1", "R2", "R3", "C1", "C2"], vec![block("amplifier", &["U1", "C4"], vec![])]), block("reference", &["R4", "R5", "C3"], vec![])];
    let mut b = Board::new(c);
    let opt = Options { block_attempts: 32, ..Default::default() };
    design(&mut b, &opt).unwrap();
    assert!(b.check().is_empty(), "{:?}", b.check());
    // The amplifier's capacitor stayed beside it.
    let at = |name: &str| b.layout.poses[b.circuit.parts.iter().position(|q| q.r#ref == name).unwrap()].unwrap();
    let (u, k) = (at("U1"), at("C4"));
    assert!((u.x - k.x).hypot(u.y - k.y) < 6.0);
}

#[test]
fn pairs_are_matched_measured_and_validated() {
    let mut c = tiny().circuit;
    let names: Vec<String> = c.nets.iter().map(|n| n.name.clone()).filter(|n| !c.fills.iter().any(|f| f.net == *n)).take(2).collect();
    let pair = |a: &str, b: &str, gap| Pair { nets: [a.into(), b.into()], gap, max_skew: 1.0, max_loose: 30.0 };
    for (bad, why) in [
        (vec![pair(&names[0], "nope", 0.3)], "unknown net nope"),
        (vec![pair(&names[0], &names[0], 0.3)], "more than one pair"),
        (vec![pair(&names[0], &names[1], 0.01)], "clearance"),
    ] {
        c.pairs = bad;
        let e = Board::load(&serde_json::to_string(&c).unwrap()).unwrap_err();
        assert!(e.contains(why), "{e}");
    }
    c.pairs = vec![pair(&names[0], &names[1], 0.3)];
    let mut b = Board::load(&serde_json::to_string(&c).unwrap()).unwrap();
    assert_eq!(b.measure().pairs[0].skew_mm, None);
    design(&mut b, &Options::default()).unwrap();
    assert!(b.check().is_empty());
    let again = from_json(&to_json(&b, None).to_string()).unwrap();
    assert!(again.measure().pairs[0].skew_mm.unwrap() <= 1.0);
}

#[test]
fn distance_length_width_and_heat_are_validated_kept_and_checked() {
    let with = |change: &dyn Fn(&mut Circuit)| {
        let mut c = tiny().circuit;
        change(&mut c);
        c.validate().map(|_| Board::new(c))
    };
    let heat = |pin: &str, area, all_layers| Heat { pin: pin.into(), area, all_layers };
    for (change, why) in [
        (&(|c: &mut Circuit| c.max_distance = vec![Distance { pins: ["R1.1".into(), "R9.1".into()], mm: 3.0 }]) as &dyn Fn(&mut Circuit), "R9.1, which doesn't exist"),
        (&|c| c.nets.iter_mut().for_each(|n| n.max_length = Some(0.0)), "greater than zero"),
        (&|c| c.heat = vec![Heat { pin: "R1.1".into(), area: [-9.0, -1.0, -5.0, 1.0], all_layers: false }], "doesn't touch the pad"),
        (&|c| c.heat = vec![Heat { pin: "R1.1".into(), area: [-3.0, -1.0, 3.0, 1.0], all_layers: false }], "too close to pad 2"),
    ] {
        let e = with(change).unwrap_err();
        assert!(e.contains(why), "{e}");
    }
    let vcc = |c: &mut Circuit| {
        c.max_distance = vec![Distance { pins: ["J1.1".into(), "R1.1".into()], mm: 6.0 }];
        let n = c.nets.iter_mut().find(|n| n.name == "VCC").unwrap();
        (n.min_width, n.max_length) = (0.5, Some(12.0));
        c.heat = vec![heat("R1.1", [-4.0, -1.5, -0.6, 1.5], true)];
    };
    let mut b = with(&vcc).unwrap();
    design(&mut b, &Options::default()).unwrap();
    assert!(b.check().is_empty(), "{:?}", b.check());
    let text = to_json(&b, None).to_string();
    assert!(from_json(&text).unwrap().check().is_empty());
    assert!(b.measure().net_length_mm["VCC"] <= 12.0);
    // Without its copper the resistor stays hot.
    let mut bare = b.clone();
    bare.layout.items.retain(|_, i| !matches!(i, layout::model::Item::Fill { region: Some(_), .. }));
    assert!(bare.check().iter().any(|v| v.rule == "heat_copper"));
    let id = op(&mut b, r#"{"op":"add_track","net":"VCC","layer":"F.Cu","width":0.2,"path":[[1,14],[18,14]]}"#).id.unwrap();
    let rules: Vec<_> = b.check().into_iter().map(|v| v.rule).collect();
    assert!(rules.contains(&"net_length") && rules.contains(&"track_width"), "{rules:?}");
    assert!(op(&mut b, &format!(r#"{{"op":"remove","id":"{id}"}}"#)).ok);
}
