//! Batched collision for many environments that share one model's geometry.
//!
//! Environments are independent copies of the same scene (same geoms, shapes, filters and
//! explicit pairs) in different states. [`Batch`] keeps one [`Collider`] per worker thread
//! (clones of a template: mesh hulls are shared through `Arc`, per-pass scratch is per worker)
//! and takes geom poses laid out environment-major (`xpos[e * ngeom + g]`), so each worker
//! streams through a contiguous block of memory. Environments are split into contiguous
//! chunks, one per worker, and a worker processes its chunk in order; every environment's
//! contacts are a function of its own poses only (candidate pairs are produced in MuJoCo's
//! signature order, whatever the sweep-and-prune state left by the previous environment), so
//! the output is bit-identical for any number of threads (tested).

use crate::collider::Collider;
use crate::contact::Contact;
use crate::math::{M3, V3};
use crate::CollideError;

/// Per-thread colliders over a shared model.
pub struct Batch {
    workers: Vec<Collider>,
    ngeom: usize,
}

impl Batch {
    /// `threads` workers (at least one), each a clone of `template`.
    pub fn new(template: &Collider, threads: usize) -> Batch {
        Batch {
            workers: (0..threads.max(1)).map(|_| template.clone()).collect(),
            ngeom: template.geoms.len(),
        }
    }

    /// Number of geoms per environment.
    pub fn ngeom(&self) -> usize {
        self.ngeom
    }

    /// Number of worker threads.
    pub fn threads(&self) -> usize {
        self.workers.len()
    }

    /// One collision pass over every environment: `xpos`, `xmat` hold `out.len() * ngeom`
    /// geom poses, environment-major; `out[e]` receives environment `e`'s contacts (cleared
    /// first). With one worker the pass runs on the calling thread and does not allocate after
    /// warm-up; with more, scoped threads are spawned per call.
    pub fn collide(
        &mut self,
        xpos: &[V3],
        xmat: &[M3],
        out: &mut [Vec<Contact>],
    ) -> Result<(), CollideError> {
        let ng = self.ngeom;
        let nenv = out.len();
        if xpos.len() != nenv * ng || xmat.len() != nenv * ng {
            return Err(CollideError::Invalid(format!(
                "batch poses: {} positions and {} rotations for {nenv} environments of {ng} geoms",
                xpos.len(),
                xmat.len()
            )));
        }
        let run = |w: &mut Collider, e0: usize, outs: &mut [Vec<Contact>]| {
            for (k, o) in outs.iter_mut().enumerate() {
                let e = e0 + k;
                w.set_geom_poses(&xpos[e * ng..(e + 1) * ng], &xmat[e * ng..(e + 1) * ng]);
                w.collide(o)?;
            }
            Ok::<(), CollideError>(())
        };
        let nw = self.workers.len().min(nenv.max(1));
        if nw <= 1 {
            return run(&mut self.workers[0], 0, out);
        }
        let chunk = nenv.div_ceil(nw);
        std::thread::scope(|sc| {
            let mut handles = Vec::with_capacity(nw);
            for (j, (w, outs)) in self
                .workers
                .iter_mut()
                .zip(out.chunks_mut(chunk))
                .enumerate()
            {
                let run = &run;
                handles.push(sc.spawn(move || run(w, j * chunk, outs)));
            }
            handles.into_iter().try_for_each(|h| {
                h.join()
                    .unwrap_or_else(|_| Err(CollideError::Invalid("batch worker panicked".into())))
            })
        })
    }
}
