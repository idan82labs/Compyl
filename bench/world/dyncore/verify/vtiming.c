// Independent MuJoCo C-API timing for the forma-dyn verification (not the builder's harness).
//   cc -O2 -I<inc> vtiming.c <libmujoco.so> -o vtiming -lm
//   vtiming MODEL.xml   -> unconstrained stages at the builder's state (keyframe 0, same qvel/qacc
//                          formulas as `dyncore timing`), plus "same work" variants:
//                          id_same  = mj_kinematics + mj_comPos + mj_comVel + mj_rne(1)
//                          (what forma-dyn's "inverse dynamics" row does), and forward/step with
//                          sensors disabled as well as constraints.
//   vtiming MODEL.xml c -> constrained (equality+limits, contact off, Euler) forward/step as the
//                          builder's ctiming, plus the same with sensors off.
// Best of 9 repetitions; each repetition runs N calls.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <mujoco/mujoco.h>
static double now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+1e-9*t.tv_nsec;}
typedef void (*fn)(const mjModel*, mjData*);
static const mjModel* M; static mjData* D; static mjtNum *Q0,*V0;
static void kin(const mjModel*m,mjData*d){mj_kinematics(m,d);mj_comPos(m,d);}
static void rne(const mjModel*m,mjData*d){mj_rne(m,d,1,d->qfrc_inverse);}
static void idsame(const mjModel*m,mjData*d){mj_kinematics(m,d);mj_comPos(m,d);mj_comVel(m,d);mj_rne(m,d,1,d->qfrc_inverse);}
static void stepfrom(const mjModel*m,mjData*d){mju_copy(d->qpos,Q0,m->nq);mju_copy(d->qvel,V0,m->nv);mj_step(m,d);}
static void copyonly(const mjModel*m,mjData*d){mju_copy(d->qpos,Q0,m->nq);mju_copy(d->qvel,V0,m->nv);}
static double best(fn f,int n){double b=1e30;for(int r=0;r<9;r++){double t0=now();for(int i=0;i<n;i++)f(M,D);double t=(now()-t0)/n;if(t<b)b=t;}return 1e6*b;}
static void la(char*o){FILE*f=fopen("/proc/loadavg","r");o[0]=0;if(f){if(!fgets(o,60,f))o[0]=0;fclose(f);o[14]=0;}}
int main(int argc,char**argv){
  char err[1000]; mjModel*m=mj_loadXML(argv[1],NULL,err,1000); if(!m){fprintf(stderr,"%s\n",err);return 1;}
  mjData*d=mj_makeData(m); M=m; D=d; char a[64],b[64]; int it=20000; int base=m->opt.disableflags;
  if(argc<3){
    m->opt.disableflags=base|mjDSBL_CONSTRAINT;
    if(m->nkey) mj_resetDataKeyframe(m,d,0);
    for(int i=0;i<m->nv;i++) d->qvel[i]=((i*7919)%13)*0.1-0.6;
    mj_forward(m,d);
    for(int i=0;i<m->nv;i++) d->qacc[i]=((i*31)%7)*0.3-0.9;
    la(a);
    double t_kin=best(kin,it),t_crb=best(mj_crb,it),t_fac=best(mj_factorM,it),t_vel=best(mj_comVel,it),t_rne=best(rne,it);
    double t_ids=best(idsame,it),t_inv=best(mj_inverse,it);
    double t_fwd=best(mj_forward,it/2);
    mjData*d0=mj_copyData(NULL,m,d);
    double t_stp=best(mj_step,it/2);
    mj_copyData(d,m,d0);
    m->opt.disableflags=base|mjDSBL_CONSTRAINT|mjDSBL_SENSOR;
    double t_inv2=best(mj_inverse,it), t_fwd2=best(mj_forward,it/2);
    double t_stp2=best(mj_step,it/2);
    la(b);
    printf("model %s nv %d nsensor %d nu %d load %s -> %s\n",argv[1],(int)m->nv,(int)m->nsensor,(int)m->nu,a,b);
    printf("  kin+comPos %.3f crb %.3f factorM %.3f comVel %.3f rne %.3f\n",t_kin,t_crb,t_fac,t_vel,t_rne);
    printf("  id_same_work %.3f mj_inverse %.3f mj_inverse_nosensor %.3f\n",t_ids,t_inv,t_inv2);
    printf("  forward %.3f forward_nosensor %.3f step %.3f step_nosensor %.3f\n",t_fwd,t_fwd2,t_stp,t_stp2);
  } else {
    int it=4000;
    m->opt.disableflags=base|mjDSBL_CONTACT; m->opt.integrator=mjINT_EULER;
    if(m->nkey) mj_resetDataKeyframe(m,d,0);
    for(int i=0;i<m->nv;i++) d->qvel[i]=((i*7919)%13)*0.05-0.3;
    for(int i=0;i<m->nu;i++) d->ctrl[i]=((i*104729)%11)*0.1-0.5;
    for(int k=0;k<50;k++) mj_step(m,d);
    Q0=malloc(8*m->nq); V0=malloc(8*m->nv); mju_copy(Q0,d->qpos,m->nq); mju_copy(V0,d->qvel,m->nv);
    mj_forward(m,d); int nefc=d->nefc;
    la(a);
    double f1=best(mj_forward,it), s1=best(stepfrom,it/4), c=best(copyonly,it);
    m->opt.disableflags|=mjDSBL_SENSOR;
    double f2=best(mj_forward,it), s2=best(stepfrom,it/4);
    la(b);
    printf("model %s nv %d nefc %d load %s -> %s\n  cforward %.3f cstep %.3f | nosensor cforward %.3f cstep %.3f\n",argv[1],(int)m->nv,nefc,a,b,f1,s1-c,f2,s2-c);
  }
  return 0;}
