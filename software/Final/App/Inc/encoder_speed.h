#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/* Type-II phase tracker. Continuous poles: Kp=sqrt(2)*wn, Ki=wn^2.
 * Matched discrete poles avoid Euler instability on late DMA samples.
 * Raw 12-bit angle remains available for zeroing and telemetry. */
typedef struct {
    float angle,velocity;
    uint32_t time_us;
    bool valid;
} EncoderSpeed;
static inline void EncoderSpeed_Reset(EncoderSpeed *s) { *s=(EncoderSpeed){0}; }
static inline float EncoderSpeed_Push(EncoderSpeed *s,uint16_t raw,uint32_t now,
                                      int8_t direction,float bandwidth)
{
    const float turn=6.28318530718f;
    const float angle=(direction*raw)*(turn/4096);
    const uint32_t elapsed=now-s->time_us;
    if (!s->valid || !elapsed || elapsed>8000u) {
        s->velocity=0;
        s->angle=angle;
        s->valid=true;
    } else {
        const float dt=elapsed*1e-6f;
        const float wn=turn*bandwidth,kp=1.41421356f*wn,ki=wn*wn;
        const float a=kp*.5f;
        const float r=expf(-a*dt);
        const float alpha=1-r*r;
        const float beta=1-2*r*cosf(sqrtf(ki-a*a)*dt)+r*r;
        float prediction=s->angle+dt*s->velocity;
        float innovation=remainderf(angle-prediction,turn);
        s->angle=prediction+alpha*innovation;
        s->velocity+=(beta/dt)*innovation;
    }
    s->angle=fmodf(s->angle,turn);
    if (s->angle<0) s->angle+=turn;
    s->time_us=now;
    return s->velocity;
}
