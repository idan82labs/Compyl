`dyn_rest.rs` needs the dynamics core's contact solver (`forma_dyn::forward::step_with`), which
lives on the lead's branch (`claude/zealous-archimedes-qailm4`, c1ddb2b at the time of round 3b),
not on this branch. Reproduce: a worktree of that branch, `crates/forma-collide` replaced by this
branch's, this `verify` directory copied in, `dyn_rest.rs` placed in `tests/`, then
`cargo test --release --test dyn_rest -- --nocapture`.
