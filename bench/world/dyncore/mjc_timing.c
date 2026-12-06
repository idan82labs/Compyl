// MuJoCo timing through its C API (no Python call overhead), at the same states as
// `oracle.py timing` / `ctiming` and the harness's `timing` / `ctiming` commands.
//
//   cc -O2 -I<mujoco include> mjc_timing.c <libmujoco.so> -o mjc_timing -lm
//   mjc_timing timing  MODEL.xml   -- stages at a fixed state, all constraints disabled
//   mjc_timing ctiming MODEL.xml   -- forward/step with equality constraints and limits, contact off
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
