// MuJoCo timing through its C API (no Python call overhead), at the same states as
// `oracle.py timing` / `ctiming` and the harness's `timing` / `ctiming` commands.
//
//   cc -O2 -I<mujoco include> mjc_timing.c <libmujoco.so> -o mjc_timing -lm
//   mjc_timing timing  MODEL.xml   -- stages at a fixed state, all constraints disabled
//   mjc_timing ctiming MODEL.xml   -- forward/step with equality constraints and limits, contact off
//   mjc_timing stiming MODEL.xml OUT.dyno [elliptic] -- contact stepping (S5), see `stiming`
//
// Each figure is the best of 7 repetitions of a loop of N calls, in µs per call; the load
// average is printed before and after.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <mujoco/mujoco.h>

static double now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + 1e-9 * t.tv_nsec;
}

static void load(char* out, size_t n) {
  FILE* f = fopen("/proc/loadavg", "r");
  out[0] = 0;
  if (f) {
    if (!fgets(out, (int)n, f)) out[0] = 0;
    fclose(f);
    char* p = out;
    for (int k = 0; k < 3 && p; k++) p = strchr(p + 1, ' ');
    if (p) *p = 0;
  }
}

typedef void (*stage_fn)(const mjModel*, mjData*);

static const mjModel* G_M;
static mjData* G_D;
static mjtNum* G_Q0;
static mjtNum* G_V0;

static void kin_com(const mjModel* m, mjData* d) { mj_kinematics(m, d); mj_comPos(m, d); }
static void rne(const mjModel* m, mjData* d) { mj_rne(m, d, 1, d->qfrc_inverse); }
static void step_from(const mjModel* m, mjData* d) {
  mju_copy(d->qpos, G_Q0, m->nq);
  mju_copy(d->qvel, G_V0, m->nv);
  mj_step(m, d);
}
static void copy_only(const mjModel* m, mjData* d) {
  mju_copy(d->qpos, G_Q0, m->nq);
  mju_copy(d->qvel, G_V0, m->nv);
}

// --- stiming: K consecutive states of a run from keyframe 0 (contacts with the plane) ---
#define K_STATES 200
static int G_K;
static mjtNum *G_QS, *G_VS, *G_WS;
static int G_I;
static void set_state(const mjModel* m, mjData* d) {
  int k = G_I;
  G_I = (G_I + 1) % G_K;
  mju_copy(d->qpos, G_QS + k * m->nq, m->nq);
  mju_copy(d->qvel, G_VS + k * m->nv, m->nv);
  mju_copy(d->qacc_warmstart, G_WS + k * m->nv, m->nv);
  d->time = 0;
}
static void s_step(const mjModel* m, mjData* d) { set_state(m, d); mj_step(m, d); }
static void s_kin(const mjModel* m, mjData* d) { set_state(m, d); mj_kinematics(m, d); }
static void s_kincol(const mjModel* m, mjData* d) {
  set_state(m, d);
  mj_kinematics(m, d);
  mj_collision(m, d);
}
static void s_fwd(const mjModel* m, mjData* d) { set_state(m, d); mj_forward(m, d); }

static void wr(FILE* f, const double* x, size_t n) { fwrite(x, sizeof(double), n, f); }

static double best(stage_fn f, int n) {
  double b = 1e30;
  for (int r = 0; r < 7; r++) {
    double t0 = now();
    for (int i = 0; i < n; i++) f(G_M, G_D);
    double t = (now() - t0) / n;
    if (t < b) b = t;
  }
  return 1e6 * b;
}

int main(int argc, char** argv) {
  if (argc < 3) {
    fprintf(stderr, "usage: %s timing|ctiming MODEL.xml\n", argv[0]);
    return 2;
  }
  char err[1000];
  mjModel* m = mj_loadXML(argv[2], NULL, err, sizeof(err));
  if (!m) {
    fprintf(stderr, "load: %s\n", err);
    return 1;
  }
  mjData* d = mj_makeData(m);
  G_M = m;
  G_D = d;
  char la0[64], la1[64];
  if (!strcmp(argv[1], "timing")) {
    int it = 20000;
    m->opt.disableflags |= mjDSBL_CONSTRAINT;
    if (m->nkey) mj_resetDataKeyframe(m, d, 0);
    for (int i = 0; i < m->nv; i++) d->qvel[i] = ((i * 7919) % 13) * 0.1 - 0.6;
    mj_forward(m, d);
    for (int i = 0; i < m->nv; i++) d->qacc[i] = ((i * 31) % 7) * 0.3 - 0.9;
    load(la0, sizeof(la0));
    struct { const char* k; stage_fn f; int n; } rows[] = {
        {"kinematics + comPos", kin_com, it},
        {"CRBA", mj_crb, it},
        {"LtDL factor", mj_factorM, it},
        {"velocities (comVel)", mj_comVel, it},
        {"RNEA (mj_rne, given kinematics)", rne, it},
        {"inverse dynamics (mj_inverse)", mj_inverse, it},
        {"forward (mj_forward)", mj_forward, it / 2},
        {"step (mj_step)", mj_step, it / 2},
    };
    double t[8];
    for (int k = 0; k < 8; k++) t[k] = best(rows[k].f, rows[k].n);
    load(la1, sizeof(la1));
    printf("MuJoCo %s C API timing %s (nv %d), us, best of 7; load %s -> %s\n", mj_versionString(),
           argv[2], (int)m->nv, la0, la1);
    for (int k = 0; k < 8; k++) printf("  %-34s %8.3f\n", rows[k].k, t[k]);
  } else if (!strcmp(argv[1], "stiming")) {
    // MuJoCo's default solver settings; the model's own integrator; controls from the
    // keyframe. 0.2 s of settling, then K_STATES consecutive states. Each timed call sets
    // qpos, qvel and qacc_warmstart (the previous step's qacc, as in a run) of the next
    // recorded state, so every call is a realistic warm-started step at a contact state.
    if (argc < 4) {
      fprintf(stderr, "usage: %s stiming MODEL.xml OUT.dyno [elliptic]\n", argv[0]);
      return 2;
    }
    if (argc > 4 && !strcmp(argv[4], "elliptic")) m->opt.cone = mjCONE_ELLIPTIC;
    if (m->nkey) mj_resetDataKeyframe(m, d, 0);
    int nsettle = (int)lround(0.2 / m->opt.timestep);
    for (int k = 0; k < nsettle; k++) mj_step(m, d);
    G_K = K_STATES;
    G_QS = malloc(sizeof(mjtNum) * m->nq * G_K);
    G_VS = malloc(sizeof(mjtNum) * m->nv * G_K);
    G_WS = malloc(sizeof(mjtNum) * m->nv * G_K);
    FILE* f = fopen(argv[3], "wb");
    if (!f) {
      fprintf(stderr, "cannot write %s\n", argv[3]);
      return 1;
    }
    // first pass: count contacts and record the states
    double* con = NULL;
    size_t ncon_tot = 0, cap = 0;
    double* ncon = malloc(sizeof(double) * G_K);
    double* iters = malloc(sizeof(double) * G_K);
    double* nefc = malloc(sizeof(double) * G_K);
    for (int k = 0; k < G_K; k++) {
      mju_copy(G_QS + k * m->nq, d->qpos, m->nq);
      mju_copy(G_VS + k * m->nv, d->qvel, m->nv);
      mju_copy(G_WS + k * m->nv, d->qacc_warmstart, m->nv);
      mj_forward(m, d);
      int it = 0;
      for (int i = 0; i < mjNISLAND && i < (d->nisland > 0 ? d->nisland : 1); i++) {
        it = it > d->solver_niter[i] ? it : d->solver_niter[i];
      }
      iters[k] = it;
      nefc[k] = d->nefc;
      ncon[k] = d->ncon;
      if (ncon_tot + d->ncon > cap) {
        cap = 2 * (ncon_tot + d->ncon) + 64;
        con = realloc(con, sizeof(double) * 32 * cap);
      }
      for (int c = 0; c < d->ncon; c++) {
        const mjContact* x = d->contact + c;
        double* v = con + 32 * (ncon_tot + c);
        v[0] = x->geom1;
        v[1] = x->geom2;
        for (int j = 0; j < 3; j++) v[2 + j] = x->pos[j];
        for (int j = 0; j < 9; j++) v[5 + j] = x->frame[j];
        v[14] = x->dist;
        v[15] = x->includemargin;
        v[16] = x->dim;
        for (int j = 0; j < 5; j++) v[17 + j] = x->friction[j];
        for (int j = 0; j < 2; j++) v[22 + j] = x->solref[j];
        for (int j = 0; j < 2; j++) v[24 + j] = x->solreffriction[j];
        for (int j = 0; j < 5; j++) v[26 + j] = x->solimp[j];
        v[31] = x->exclude;
      }
      ncon_tot += d->ncon;
      mj_step(m, d);
    }
    double hdr[3] = {G_K, m->opt.timestep, m->opt.cone};
    fprintf(f, "DYNO1 nstep:1 h:1 cone:1 qpos:%d qvel:%d qacc_warmstart:%d ctrl:%d ncon:%d nefc:%d iters:%d contacts:%d\n",
            (int)(m->nq * G_K), (int)(m->nv * G_K), (int)(m->nv * G_K), (int)m->nu, G_K, G_K, G_K,
            (int)(32 * (ncon_tot ? ncon_tot : 1)));
    wr(f, hdr, 3);
    wr(f, G_QS, m->nq * G_K);
    wr(f, G_VS, m->nv * G_K);
    wr(f, G_WS, m->nv * G_K);
    wr(f, d->ctrl, m->nu);
    wr(f, ncon, G_K);
    wr(f, nefc, G_K);
    wr(f, iters, G_K);
    double zero = 0;
    if (ncon_tot) wr(f, con, 32 * ncon_tot); else wr(f, &zero, 1);
    fclose(f);
    double sum_it = 0, sum_con = 0, sum_efc = 0, max_it = 0;
    for (int k = 0; k < G_K; k++) {
      sum_it += iters[k];
      sum_con += ncon[k];
      sum_efc += nefc[k];
      if (iters[k] > max_it) max_it = iters[k];
    }
    if (getenv("MJC_PROFILE")) {
      // a fixed workload for an instruction-count profiler: 5 passes over the states
      G_I = 0;
      for (int k = 0; k < 5 * G_K; k++) s_step(m, d);
      return 0;
    }
    // same work as ours: sensors off in every timed call (they do not affect the state)
    m->opt.disableflags |= mjDSBL_SENSOR;
    int it = 20 * G_K;
    load(la0, sizeof(la0));
    G_I = 0;
    double stp = best(s_step, it);
    double fwd = best(s_fwd, it);
    double kin = best(s_kin, it);
    double col = best(s_kincol, it) - kin;
    // solver alone: per state, forward once, then mj_fwdConstraint repeatedly with the same
    // warm start (it does not write qacc_warmstart)
    double slv = 0;
    for (int k = 0; k < G_K; k++) {
      G_I = k;
      set_state(m, d);
      mj_forward(m, d);
      double b = 1e30;
      for (int r = 0; r < 7; r++) {
        double t0 = now();
        for (int i = 0; i < 20; i++) mj_fwdConstraint(m, d);
        double t = (now() - t0) / 20;
        if (t < b) b = t;
      }
      slv += b;
    }
    slv = 1e6 * slv / G_K;
    G_I = 0;
    double cpy = best(set_state, it);
    load(la1, sizeof(la1));
    printf("MuJoCo %s C API contact timing %s (nv %d, %s cone, integrator %d, sensors off, %d states after 0.2 s: "
           "mean %.1f contacts, %.1f rows), us, best of 7; load %s -> %s\n",
           mj_versionString(), argv[2], (int)m->nv, m->opt.cone ? "elliptic" : "pyramidal",
           (int)m->opt.integrator, G_K, sum_con / G_K, sum_efc / G_K, la0, la1);
    printf("  %-48s %8.3f\n", "mj_step (minus state copy)", stp - cpy);
    printf("  %-48s %8.3f\n", "mj_forward (minus state copy)", fwd - cpy);
    printf("  %-48s %8.3f\n", "mj_collision", col);
    printf("  %-48s %8.3f\n", "mj_step minus mj_collision", stp - cpy - col);
    printf("  %-48s %8.3f\n", "mj_fwdConstraint (solver alone)", slv);
    printf("  %-48s %8.2f (max %.0f)\n", "Newton iterations, mean", sum_it / G_K, max_it);
  } else {
    int it = 4000;
    m->opt.disableflags |= mjDSBL_CONTACT;
    m->opt.integrator = mjINT_EULER;
    if (m->nkey) mj_resetDataKeyframe(m, d, 0);
    for (int i = 0; i < m->nv; i++) d->qvel[i] = ((i * 7919) % 13) * 0.05 - 0.3;
    for (int i = 0; i < m->nu; i++) d->ctrl[i] = ((i * 104729) % 11) * 0.1 - 0.5;
    for (int k = 0; k < 50; k++) mj_step(m, d);
    G_Q0 = malloc(sizeof(mjtNum) * m->nq);
    G_V0 = malloc(sizeof(mjtNum) * m->nv);
    mju_copy(G_Q0, d->qpos, m->nq);
    mju_copy(G_V0, d->qvel, m->nv);
    mj_forward(m, d);
    int nefc = (int)d->nefc, neq = 0;
    for (int i = 0; i < nefc; i++) neq += d->efc_type[i] == mjCNSTR_EQUALITY;
    load(la0, sizeof(la0));
    double fwd = best(mj_forward, it);
    double stp = best(step_from, it / 4);
    double cpy = best(copy_only, it);
    m->opt.disableflags |= mjDSBL_CONSTRAINT;
    double off = best(mj_forward, it);
    load(la1, sizeof(la1));
    printf("MuJoCo %s C API constrained timing %s (nv %d, rows %d: %d equality), us, best of 7; load %s -> %s\n",
           mj_versionString(), argv[2], (int)m->nv, nefc, neq, la0, la1);
    printf("  %-48s %8.3f\n", "mj_forward, constraints off", off);
    printf("  %-48s %8.3f\n", "mj_forward, constraints on", fwd);
    printf("  %-48s %8.3f\n", "mj_step Euler, constraints on (minus state copy)", stp - cpy);
  }
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
