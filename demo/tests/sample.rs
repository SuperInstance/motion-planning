//! The rooms on the page must show what its captions say.
use serde_json::{json, Value};
use std::sync::Mutex;

/// The random trees share one generator, so a tree repeats only if no other test is growing one.
fn answer(question: &Value) -> Value {
    static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());
    let _turn = ONE_AT_A_TIME.lock().unwrap();
    robo_motion_planning_demo::answer(question)
}

/// The rooms are read from the page itself, so the two cannot drift apart.
fn room(name: &str) -> Value {
    let page = include_str!("../web/index.html");
    let (_, rest) = page.split_once("const ROOMS = ").unwrap();
    let rooms: Value = serde_json::from_str(rest.split_once(";\n").unwrap().0).unwrap();
    let rows = rooms[name]["map"].as_array().unwrap();
    let (mut walls, mut from, mut to) = (vec![], Value::Null, Value::Null);
    for (y, row) in rows.iter().enumerate() {
        for (x, c) in row.as_str().unwrap().chars().enumerate() {
            match c {
                '#' => walls.push(json!([x, y])),
                'S' => from = json!([x, y]),
                'G' => to = json!([x, y]),
                _ => {}
            }
        }
    }
    json!({"walls": walls, "from": from, "to": to, "seed": 1})
}

fn found(answer: &Value) -> [bool; 3] {
    ["a_star", "random_tree", "potential_field"].map(|p| answer[p]["path"].is_array())
}

#[test]
fn everyone_gets_round_a_pillar() {
    assert_eq!(found(&answer(&room("pillar"))), [true, true, true]);
}

#[test]
fn the_pocket_traps_only_the_forces() {
    let a = answer(&room("pocket"));
    assert_eq!(found(&a), [true, true, false]);
    assert!(a["potential_field"]["trail"].as_array().unwrap().len() > 1);
}

#[test]
fn nobody_gets_through_a_closed_wall() {
    assert_eq!(found(&answer(&room("sealed"))), [false, false, false]);
}

#[test]
fn another_seed_gives_another_tree_and_the_same_seed_the_same() {
    let mut q = room("pocket");
    let first = answer(&q);
    assert_eq!(first, answer(&q));
    q["seed"] = json!(2);
    assert_ne!(first["random_tree"], answer(&q)["random_tree"]);
}

#[test]
fn odd_input_is_answered_not_a_crash() {
    for q in [
        json!(null),
        json!({"from": [99, 0], "to": [0, 0]}),
        json!({"from": [1, 1], "to": [1, 1]}),
        json!({"from": [1, 1], "to": [2, 2], "walls": [[1, 1], "x", [-1, 4]]}),
    ] {
        answer(&q);
    }
}
