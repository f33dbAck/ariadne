use pcb_engine::board::{Board, Op, Reply};
use pcb_engine::design::{design, from_json, to_json, Options};

fn tiny() -> Board {
    Board::load(include_str!("../../../examples/tiny.json")).unwrap()
}
fn op(b: &mut Board, text: &str) -> Reply {
    b.apply(&serde_json::from_str::<Op>(text).unwrap())
}

#[test]
fn an_agent_can_build_undo_and_remove() {
    let mut b = tiny();
    assert!(op(&mut b, r#"{"op":"place_part","ref":"R1","x":10,"y":5}"#).ok);
    let id = op(&mut b, r#"{"op":"add_track","net":"VCC","layer":"F.Cu","width":0.2,"path":[[2.5,6.2],[9.2,5]]}"#).id.unwrap();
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
        (r#"{"op":"place_part","ref":"J1","x":1,"y":1}"#, "fixed"),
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
    assert!(b.layout.poses.iter().flatten().filter(|q| q.x > 12.0).count() == 4);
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
