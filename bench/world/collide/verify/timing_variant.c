// Verification copy of bench/world/collide/timing.c: NO_TIMER=1 disables the timer callback;
// CCD_TOL / CCD_IT override opt.ccd_tolerance / opt.ccd_iterations.
// Time MuJoCo's collision stage (mj_collision) through its C API, on the configurations of an
// oracle "contacts" file, single thread. Reference only; build with build_timing.sh.
//
//   timing MODEL.xml CONTACTS.dyno [REPS]
//
// Prints the best-of-REPS mean time per mj_collision call (geom poses computed beforehand by
// mj_kinematics, outside the timed region, as forma-collide's timing is given geom poses),
// and MuJoCo's own broadphase / narrowphase timer split.
#include <mujoco/mujoco.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + 1e-9 * t.tv_nsec;
}
static mjtNum timer_cb(void) { return (mjtNum)(now() * 1e6); }

// read one DYNO1 field (name) into a malloc'ed array; returns count
static long read_field(const char* path, const char* name, double** out) {
  FILE* f = fopen(path, "rb");
  if (!f) { perror(path); exit(2); }
  char header[1 << 16];
  if (!fgets(header, sizeof(header), f)) { fprintf(stderr, "bad header\n"); exit(2); }
  long off = 0, count = -1;
  char* tok = strtok(header, " \n");
  tok = strtok(NULL, " \n");
  while (tok) {
    char* colon = strrchr(tok, ':');
    long n = atol(colon + 1);
    *colon = 0;
    if (!strcmp(tok, name)) { count = n; break; }
    off += n;
    tok = strtok(NULL, " \n");
  }
  if (count < 0) { fprintf(stderr, "field %s not found\n", name); exit(2); }
  fseek(f, 0, SEEK_SET);
  if (!fgets(header, sizeof(header), f)) exit(2);
  fseek(f, ftell(f) + 8 * off, SEEK_SET);
  *out = malloc(8 * (count ? count : 1));
  if (fread(*out, 8, count, f) != (size_t)count) { fprintf(stderr, "short read\n"); exit(2); }
  fclose(f);
  return count;
}

int main(int argc, char** argv) {
  if (argc < 3) { fprintf(stderr, "usage: timing MODEL.xml CONTACTS.dyno [REPS]\n"); return 2; }
  int reps = argc > 3 ? atoi(argv[3]) : 7;
  char err[1000];
  mjModel* m = mj_loadXML(argv[1], NULL, err, sizeof(err));
  if (!m) { fprintf(stderr, "%s\n", err); return 2; }
  mjData* d = mj_makeData(m);
  double* qpos;
  long nqtot = read_field(argv[2], "qpos", &qpos);
  int nconf = (int)(nqtot / m->nq);
  if (!getenv("NO_TIMER")) mjcb_time = timer_cb;
  if (getenv("CCD_TOL")) m->opt.ccd_tolerance = atof(getenv("CCD_TOL"));
  if (getenv("CCD_IT")) m->opt.ccd_iterations = atoi(getenv("CCD_IT"));
  // warm up
  for (int c = 0; c < nconf; c++) {
    mju_copy(d->qpos, qpos + (long)c * m->nq, m->nq);
    mj_kinematics(m, d);
    mj_collision(m, d);
  }
  double best = 1e30, bestbroad = 0, bestnarrow = 0;
  long ncon = 0;
  for (int r = 0; r < reps; r++) {
    double total = 0, broad = 0, narrow = 0;
    ncon = 0;
    for (int c = 0; c < nconf; c++) {
      mju_copy(d->qpos, qpos + (long)c * m->nq, m->nq);
      mj_kinematics(m, d);
      for (int k = 0; k < mjNTIMER; k++) { d->timer[k].duration = 0; d->timer[k].number = 0; }
      double t0 = now();
      mj_collision(m, d);
      total += now() - t0;
      broad += d->timer[mjTIMER_COL_BROAD].duration;
      narrow += d->timer[mjTIMER_COL_NARROW].duration;
      ncon += d->ncon;
    }
    if (total < best) { best = total; bestbroad = broad; bestnarrow = narrow; }
  }
  printf("mujoco %s: mj_collision %.3f us per pass (best of %d, %d configurations, %.1f contacts/pass); "
         "timers broad %.3f us narrow %.3f us\n",
         mj_versionString(), 1e6 * best / nconf, reps, nconf, (double)ncon / nconf,
         bestbroad / nconf, bestnarrow / nconf);
  mj_deleteData(d);
  mj_deleteModel(m);
  free(qpos);
  return 0;
}
