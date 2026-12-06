# Convex coupled cone vs the Forma model (dyn_contact.md §8)

`cvx_gates.rs` measures the incline (creep and lift), resting penetration and a 2 m/s slide
(stopping distance, lift) under the Forma profile with the elliptic cone.

To build it, copy `crates/forma-dyn` to a scratch directory and drop its `[lints]` table.
Next to it, create a crate with this file as `src/main.rs` and a path dependency on the copy.

The "convex coupled cone" variant takes one change in the copy's `src/solver.rs`, in
`contact_rows`:

    -    if step {
    +    if step && std::env::var("CVX").is_err() {

With `CVX=1` the velocity-level rows (same `R`, `aref = −Jv/h` plus the gap term) are then
assembled as MuJoCo's coupled elliptic cone, which is a convex model of the SAP/MuJoCo class.
Without it they are the Forma model. Results are in §8.
