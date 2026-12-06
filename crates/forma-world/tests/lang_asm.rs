//! One language for worlds and mechanisms: the inline four of the mech track
//! (`bench/world/modeling/assemblies/engine_i4.asm`) written as lang statements builds the
//! same assembly — same content hash — through the mech track's own builder.

use forma_world::assembly::answer::{build, BuildOpts};
use forma_world::graph::derive::Rules;
use forma_world::graph::store::Graph;
use forma_world::graph::tokens::estimate;
use forma_world::lang::LangSession;
use forma_world::math::V3;

/// The inline four in lang: units on every length, `key=value` options, `for` blocks.
pub const ENGINE: &str = "\
make engine_i4 : assembly frames=1..97 fps=24 ground=block
set engine_i4 bore=80mm stroke=86mm crank_radius=43mm rod_length=140mm cylinder_spacing=92mm deck_height=213.54mm valve_lift_max=7.5mm firing_order=(1,3,4,2)
make block : block_i bore=80mm pitch=92mm deck=213.54mm at=(0,0,120)mm
make head : head_i bore=80mm pitch=92mm
make pan : oil_pan_i pitch=92mm height=80mm
make crankshaft : crankshaft_i r=43mm pitch=92mm
make camshaft : camshaft_i pitch=92mm
make flywheel : flywheel r=118mm
make crank_sprocket : sprocket teeth=20 bore=30mm
make cam_sprocket : sprocket teeth=40 bore=21.4mm
mate block.deck to head.deck fixed
mate block.pan to pan.rail fixed
mate block.crank to crankshaft.main revolute
mate head.cam to camshaft.axis revolute
mate crankshaft.rear to flywheel.bore fixed
mate crankshaft.front to crank_sprocket.bore fixed
mate camshaft.front to cam_sprocket.bore fixed
couple camshaft to crankshaft chain 1:2
chain timing on crank_sprocket, cam_sprocket
drive crankshaft speed=7.5deg/frame
fasten head to block with 5 x M10x190 on bolt_*
for k in 1..4
  make rod_{k} : con_rod l=140mm
  make piston_{k} : piston bore=80mm height=29.5mm
  mate crankshaft.pin_{k} to rod_{k}.big revolute
  mate rod_{k}.small to piston_{k}.pin revolute
  mate block.bore_{k} to piston_{k}.axis prismatic
for k in 1..4
  make valve_in_{k} : valve head=34mm
  make bucket_in_{k} : bucket
  make retainer_in_{k} : retainer
  make spring_in_{k} : spring wire=3.5mm d=22mm free=48mm
  mate head.valve_in_{k} to valve_in_{k}.axis prismatic
  mate valve_in_{k}.tip to bucket_in_{k}.seat fixed
  mate valve_in_{k}.keeper to retainer_in_{k}.seat fixed
  spring spring_in_{k} from head.spring_in_{k} to retainer_in_{k}.seat
  cam valve_in_{k} on camshaft.lobe_in_{k} face bucket_in_{k}.face
for k in 1..4
  make valve_ex_{k} : valve head=30mm
  make bucket_ex_{k} : bucket
  make retainer_ex_{k} : retainer
  make spring_ex_{k} : spring wire=3.5mm d=22mm free=48mm
  mate head.valve_ex_{k} to valve_ex_{k}.axis prismatic
  mate valve_ex_{k}.tip to bucket_ex_{k}.seat fixed
  mate valve_ex_{k}.keeper to retainer_ex_{k}.seat fixed
  spring spring_ex_{k} from head.spring_ex_{k} to retainer_ex_{k}.seat
  cam valve_ex_{k} on camshaft.lobe_ex_{k} face bucket_ex_{k}.face
for k in 1..5
  make cap_{k} : main_cap
  make saddle_{k} : cam_saddle
  mate block.cap_{k} to cap_{k}.seat fixed
  mate head.saddle_{k} to saddle_{k}.seat fixed
  fasten cap_{k} to block with 1 x M10x60 on bolt
expect piston_1 travel=86mm
expect camshaft : crankshaft = 1 : 2
expect dof 1
expect clear
";

fn empty() -> LangSession {
    LangSession::new(
        Graph::new("world"),
        Rules::from_gravity(V3::new(0.0, 0.0, -9.81)),
    )
}

fn reference() -> String {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../bench/world/modeling/assemblies/engine_i4.asm");
    std::fs::read_to_string(p).expect("engine_i4.asm")
}

#[test]
fn engine_in_lang_is_the_mech_tracks_engine() {
    let mut s = empty();
    let r = s.call("world", ENGINE);
    println!("{}", r.text);
    assert!(r.ok, "{}", r.text);
    let id = s.gs.g.resolve("engine_i4").expect("assembly node");
    let text = s.gs.g.node(id).params.text["asm"].clone();
    let no_sweep = BuildOpts {
        sweep: false,
        ..Default::default()
    };
    let ours = build(&text, &no_sweep).expect("builds");
    let theirs = build(&reference(), &no_sweep).expect("builds");
    assert_eq!(ours.asm.content_hash(), theirs.asm.content_hash());
    assert_eq!(ours.mobility.dof, 1);
    println!(
        "lang text {} est tokens; mech text {} est tokens; reply {} est tokens",
        estimate(ENGINE),
        estimate(&reference()),
        r.tokens
    );
}

#[test]
fn mechanism_edits_errors_and_dry_run() {
    let mut s = empty();
    assert!(s.call("world", ENGINE).ok);
    // The mech track's answers on it.
    let r = s.call("ask", "assembly dof");
    assert!(r.ok && r.text.contains("dof 1"), "{}", r.text);
    let r = s.call("ask", "assembly ratio camshaft crankshaft");
    assert!(r.ok, "{}", r.text);
    // A part parameter.
    let r = s.call("world", "set engine_i4/flywheel r=120mm");
    assert!(r.ok, "{}", r.text);
    // A unit is required, and the fix is the mech text's own unit.
    let r = s.call("world", "set engine_i4/flywheel r=120");
    assert!(!r.ok);
    assert!(
        r.text.contains("try: set engine_i4/flywheel r=120mm"),
        "{}",
        r.text
    );
    // A connector that does not exist: the mech builder's message, nothing applied.
    let h0 = s.gs.g.content_hash();
    let r = s.call("world", "mate block.nope to head.deck fixed");
    assert!(!r.ok, "{}", r.text);
    assert!(r.text.starts_with("ERR ASSEMBLY L1 mate"), "{}", r.text);
    assert_eq!(s.gs.g.content_hash(), h0);
    // Dropping a part takes the statements that name it: dry run first.
    let r = s.call("world", "drop engine_i4/flywheel");
    assert!(r.text.starts_with("ERR CONFIRM"), "{}", r.text);
    assert_eq!(s.gs.g.content_hash(), h0);
    let r = s.call("world", "confirm");
    assert!(r.ok, "{}", r.text);
    let id = s.gs.g.resolve("engine_i4").expect("assembly");
    assert!(!s.gs.g.node(id).params.text["asm"].contains("flywheel"));
    // A mechanism head with no assembly in the world asks which.
    let mut e = empty();
    let r = e.call("world", "mate a.x to b.y fixed");
    assert!(r.text.starts_with("ERR QUESTION"), "{}", r.text);
}
