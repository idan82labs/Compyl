use forma_world::graph::gen;
use forma_world::lang::LangSession;

#[test]
fn smoke() {
    let w = gen::generate("apartments", 150, 1, false).expect("gen");
    let mut s = LangSession::new(w.graph, w.rules);
    for t in [
        "set apt_1/living/table height=90cm",
        "set building_1/floor_1/apt_1/living/table height=90cm",
        "set building_1/floor_1/apt_1/living/table height=90",
        "make building_1/floor_1/apt_1/kitchen/island : island",
        "make building_1/floor_1/apt_1/living/wall_shelf/books : books count=4 varied seed=7",
        "put building_1/floor_1/apt_1/living/vase on building_1/floor_1/apt_1/living/table",
        "set chairs where material=wood material=oak",
        "set parts where material=wood material=oak",
        "set building_1//chair_* material=oak",
        "drop building_1/floor_1/apt_1/living/chair_4",
        "pattern building_1/floor_1/apt_1/living/chair_1 around building_1/floor_1/apt_1/living/table count=6",
        "rule gravity=1.62m/s2",
        "mate a to b hinge",
        "?set building_1/floor_1/apt_1/living/table height=40cm",
        "make building_1/floor_1/apt_1/kitchen/thing : gizmo",
        "set rooms where stem=kitchen and area>=12m2 floor=tile",
        "set rooms where stem=kitchen and area>=10m2 floor=tile",
        "make each/island2 : island for each rooms where stem=kitchen and area>=14m2",
    ] {
        let r = s.call("world", t);
        println!(">> {t}\n{}[{} tok ok={}]", r.text, r.tokens, r.ok);
    }
    let r = s.call("ask", "defaults building_1/floor_1/apt_1/kitchen/island");
    println!("{}", r.text);
    let r = s.call("ask", "outline building_1/floor_1/apt_1/living depth=2");
    println!("{}", r.text);
}
