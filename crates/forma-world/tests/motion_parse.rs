//! The text form of action lists.

use forma_world::math::V3;
use forma_world::motion::{parse_actions, Action, Hand, Speed, Target};
use forma_world::WorldError;

#[test]
fn parses_every_verb() {
    let a = parse_actions(
        "walk(to=(2, 0, 0), speed=slow) > turn(90deg) > turn(to=table) > wait(1.5s) > sit(on=stool) > stand \
         > reach(L, (0.5, 0.2, 0.8)) > reach(hand=R, target=near(cup)) > jump(to=on(box)) > look(at=door) > look(none) \
         > walk(table, speed=1.1m/s)",
    )
    .unwrap();
    assert_eq!(
        a,
        vec![
            Action::Walk {
                to: Target::Point(V3::new(2.0, 0.0, 0.0)),
                speed: Speed::Slow
            },
            Action::Turn {
                to: None,
                angle: Some(90f64.to_radians())
            },
            Action::Turn {
                to: Some(Target::Body("table".into())),
                angle: None
            },
            Action::Wait { seconds: 1.5 },
            Action::Sit { on: "stool".into() },
            Action::Stand,
            Action::Reach {
                hand: Hand::Left,
                target: Target::Point(V3::new(0.5, 0.2, 0.8))
            },
            Action::Reach {
                hand: Hand::Right,
                target: Target::Body("cup".into())
            },
            Action::Jump {
                to: Target::Body("box".into())
            },
            Action::LookAt {
                target: Some(Target::Body("door".into()))
            },
            Action::LookAt { target: None },
            Action::Walk {
                to: Target::Body("table".into()),
                speed: Speed::Mps(1.1)
            },
        ]
    );
}

fn err(text: &str) -> String {
    match parse_actions(text) {
        Err(WorldError::Invalid(m)) => m,
        other => panic!("expected an Invalid error for {text:?}, got {other:?}"),
    }
}

#[test]
fn errors_name_the_action_and_the_problem() {
    let cases = [
        (
            "walk(to=(1,0,0)) > fly(to=moon)",
            "action 2",
            "unknown action 'fly'",
        ),
        ("walk(to=(1,0))", "action 1", "three numbers"),
        ("walk(to=(1,0,0)", "action 1", "missing ')'"),
        ("walk(to=(1,0,0)) > > stand", "action 2", "empty"),
        ("reach(X, (0,0,1))", "action 1", "hand 'x'"),
        ("sit(on=(0,0,0.4))", "action 1", "body name"),
        ("wait(-1)", "action 1", "non-negative"),
        ("walk(to=(1,0,0), speed=warp)", "action 1", "speed 'warp'"),
        ("turn()", "action 1", "angle"),
        (
            "walk(to=(1,0,0), pace=2)",
            "action 1",
            "unknown argument 'pace'",
        ),
    ];
    for (text, idx, what) in cases {
        let m = err(text);
        println!("{text:?} -> {m}");
        assert!(m.contains(idx) && m.contains(what), "{text:?}: {m}");
    }
}
