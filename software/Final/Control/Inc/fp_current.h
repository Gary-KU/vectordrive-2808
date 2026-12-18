#ifndef FP_CURRENT_H
#define FP_CURRENT_H
#include "foc.h"
#include "motor_profile.h"
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

/* SI units, electrical radians. The supervisor publishes immutable plans. */
typedef struct {
    float kp, ki_step, omega_l, limit_v, bus_v, slew_a;
    float phase, phase_step, target_a;
    uint16_t arr, max_ccr;
} FpPlan;
typedef struct {
    float sum_d, sum_q, reference_a;
    float id, iq, vd, vq;
    uint16_t ccr[3];
} FpCurrent;
static inline float fp_bound(float x,float lim)
{
    return x>lim ? lim : x < -lim ? -lim : x;
}
static inline float fp_integrate(float old,float e,float raw,float applied,const FpPlan *p)
{
    if ((raw>applied && e>0) || (raw<applied && e<0)) return old;
    return fp_bound(old+e*p->ki_step,p->limit_v);
}
static inline void FpCurrent_Step(FpCurrent *s,const FpPlan *p,float u,float w)
{
    float sn,cs;
    Foc_SinCos(p->phase,&sn,&cs);
    const float beta=-(u+2*w)*0.57735026919f;
    s->id=u*cs+beta*sn;
    s->iq=beta*cs-u*sn;
    s->reference_a=p->slew_a>0 ?
        s->reference_a+fp_bound(p->target_a-s->reference_a,p->slew_a) : p->target_a;
    const float ed=-s->id, eq=s->reference_a-s->iq;
    const float d=p->kp*ed+s->sum_d-p->omega_l*s->iq;
    const float q=p->kp*eq+s->sum_q+p->omega_l*s->id;
    s->vd=fp_bound(d,p->limit_v);
    const float budget=p->limit_v*p->limit_v-s->vd*s->vd;
    s->vq=q*q>budget ? fp_bound(q,sqrtf(budget>0 ? budget : 0)) : q;
    s->sum_d=fp_integrate(s->sum_d,ed,d,s->vd,p);
    s->sum_q=fp_integrate(s->sum_q,eq,q,s->vq,p);
    const float a=s->vd*cs-s->vq*sn, b=s->vd*sn+s->vq*cs;
    const float v[3]={a,-.5f*a+.866025404f*b,-.5f*a-.866025404f*b};
    float hi=a,lo=a;
    for (unsigned i=1;i<3;++i) {
        if (v[i]>hi) hi=v[i];
        if (v[i]<lo) lo=v[i];
    }
    const float k=p->arr/p->bus_v;
    for (unsigned i=0;i<3;++i) {
        float offset=fp_bound((2*v[i]-hi-lo)*k,p->max_ccr);
        s->ccr[i]=(uint16_t)((p->max_ccr+offset+1)*.5f);
    }
}
/* mA^2 samples, independent of foreground timing. Residual heat survives
 * STOP/CLEAR. Disarmed samples cool at zero current, not an instant reset. */
static inline bool Heat_StepMa(uint64_t *energy,int32_t iq,int32_t id,int32_t ref,uint32_t hz)
{
    int32_t load=iq*iq+id*id;
    if (ref*ref>load) load=ref*ref;
    const int32_t cont=MOTOR_THERMAL_CONT_MA;
    const int32_t peak=MOTOR_THERMAL_PEAK_MA;
    const int32_t delta=load-cont*cont;
    const uint64_t trip=(uint64_t)(peak*peak-cont*cont)*hz*MOTOR_THERMAL_PEAK_S;
    if (delta<0 && *energy < (uint32_t)-delta) *energy=0;
    else if (delta<0) *energy-=(uint32_t)-delta;
    else if (*energy < trip) *energy+=(uint32_t)delta;
    return *energy>=trip;
}
static inline int32_t fp_ma(float a)
{
    return (int32_t)(1000*a+(a<0 ? -.5f : .5f));
}
static inline bool Heat_Step(uint64_t *energy,float iq,float id,float ref,uint32_t hz)
{
    return Heat_StepMa(energy,fp_ma(iq),fp_ma(id),fp_ma(ref),hz);
}
#endif
