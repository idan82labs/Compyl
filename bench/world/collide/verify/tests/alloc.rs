//! "Zero allocations per pass after warm-up" with moving bodies (fails at 2ff12a2).
//! The track's own test repeats one static pose and keeps the minimum over 20 windows.
//! Here, two poses alternate (bodies spread along x, then along y); after warming up on both,
//! every further pass is counted. The sweep-and-prune order is rebuilt with `collect()` when the
//! sweep axis changes (src/broadphase.rs:60), so each axis switch allocates.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};

use forma_collide::{CollideOptions, Collider};

struct Counting;
static ALLOCS: AtomicUsize = AtomicUsize::new(0);
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::SeqCst);
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::SeqCst);
        unsafe { System.realloc(p, l, n) }
    }
}
#[global_allocator]
static GLOBAL: Counting = Counting;

#[test]
fn no_allocation_when_bodies_move() {
    let xml = r#"<mujoco><worldbody>
      <body name="a"><freejoint/><geom type="box" size="0.1 0.1 0.1"/></body>
      <body name="b"><freejoint/><geom type="box" size="0.1 0.1 0.1"/></body>
      <body name="c"><freejoint/><geom type="sphere" size="0.1"/></body>
    </worldbody></mujoco>"#;
    let m = forma_dyn::mjcf::load_str(xml).expect("model");
    let mut c = Collider::new(&m, CollideOptions::default()).expect("collider");
    let rot = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    let poses_x = [[0.0, 0.0, 0.0], [0.15, 0.0, 0.0], [0.5, 0.01, 0.0]];
    let poses_y = [[0.0, 0.0, 0.0], [0.0, 0.15, 0.0], [0.01, 0.5, 0.0]];
    let mut out = Vec::new();
    let mut pass = |c: &mut Collider, p: &[[f64; 3]; 3], out: &mut Vec<_>| {
        // one geom per body; world has none
        c.set_geom_poses(p, &[rot; 3]);
        c.collide(out).expect("collide");
    };
    for _ in 0..3 {
        pass(&mut c, &poses_x, &mut out);
        pass(&mut c, &poses_y, &mut out);
    }
    let before = ALLOCS.load(Ordering::SeqCst);
    for _ in 0..10 {
        pass(&mut c, &poses_x, &mut out);
        pass(&mut c, &poses_y, &mut out);
    }
    let n = ALLOCS.load(Ordering::SeqCst) - before;
    assert_eq!(n, 0, "{n} allocations in 20 warmed-up passes");
}
