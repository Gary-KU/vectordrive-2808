#include "motor_config.h"
#include "fp_current.h"
#include "encoder_speed.h"
#include "current_slot.h"
#include "compact_fast.h"
#include "fast_feedback_phase.h"
#include <math.h>
#include <assert.h>
#include <stdio.h>

static void test_current(unsigned hz)
{
    FpCurrent s={0};
    FpPlan p={.arr=3000,.max_ccr=2670,.bus_v=14,.limit_v=7.193f,.omega_l=.5f};
    FpCurrent_Step(&s,&p,.3f,-.32320508f);
    assert(fabsf(s.vq-.15f)<1e-5f && fabsf(s.vd+.10f)<1e-5f);
    p.omega_l=0;
    p.kp=10;
    p.ki_step=1;
    p.target_a=2.5f;
    FpCurrent_Step(&s,&p,1,-.5f);
    assert(s.vd==-p.limit_v && !s.vq && !s.sum_d && !s.sum_q);
    for (int n=0;n<1024;n++) {
        p.phase+=6.2831853f/1024;
        FpCurrent_Step(&s,&p,1.7f,-2);
        assert(s.vd*s.vd+s.vq*s.vq<=p.limit_v*p.limit_v+1e-5f);
        for(int j=0;j<3;j++) assert(s.ccr[j]<=p.max_ccr);
    }
    uint64_t e=0;
    const unsigned cool_s=(unsigned)((((uint64_t)MOTOR_THERMAL_PEAK_MA*MOTOR_THERMAL_PEAK_MA-
        (uint64_t)MOTOR_THERMAL_CONT_MA*MOTOR_THERMAL_CONT_MA)*MOTOR_THERMAL_PEAK_S)/
        ((uint64_t)MOTOR_THERMAL_CONT_MA*MOTOR_THERMAL_CONT_MA))+2u;
    for(unsigned i=1;i<hz*MOTOR_THERMAL_PEAK_S;i++) assert(!Heat_StepMa(&e,0,0,-(int)MOTOR_THERMAL_PEAK_MA,hz));
    assert(Heat_StepMa(&e,(int)MOTOR_THERMAL_PEAK_MA,0,0,hz));
    for(unsigned i=0;i<hz*cool_s;i++) (void)Heat_StepMa(&e,0,0,0,hz);
    assert(e==0);
    assert(!Heat_StepMa(&e,(int)MOTOR_THERMAL_CONT_MA,0,0,hz) && !e);
    assert(!Heat_StepMa(&e,0,-(int)(MOTOR_THERMAL_CONT_MA+300u),0,hz) && e);
#if MOTOR_MODEL == MOTOR_MODEL_2808
    /* Exact ZOH, one carrier of actuation delay. Stationary rotor only. */
    assert(MOTOR_PHASE_R_OHM==4.5f && MOTOR_PHASE_L_H==.0017f);
    assert(fabsf(MOTOR_CURRENT_KP-4.272566f)<1e-4f);
    assert(fabsf(MOTOR_CURRENT_KI-11309.734f)<.01f);
    p.kp=MOTOR_CURRENT_KP;
    p.ki_step=MOTOR_CURRENT_KI/hz;
    p.phase=0;
    s=(FpCurrent){0};
    float i=0,voltage=0,a=expf(-MOTOR_PHASE_R_OHM/(MOTOR_PHASE_L_H*hz));
    int t10=-1,t90=-1;
    for(int k=-400;k<400;k++) {
        if (k==0) assert(fabsf(i-1)<.004f);
        p.target_a=k<0 ? 1 : -1;
        FpCurrent_Step(&s,&p,0,-.8660254f*i);
        i=a*i+(1-a)*voltage/MOTOR_PHASE_R_OHM;
        voltage=(float)s.vq;
        if (k>=0 && i<=.8f && t10<0) t10=k+1;
        if (k>=0 && i<=-.8f && t90<0) t90=k+1;
    }
    assert(t10>0 && t90>t10 && (t90-t10)*1000<4*(int)hz && fabsf(i+1)<.004f);
    printf("2808 RL model at %u Hz, +1 to -1 A, 10-90%%: %.3f ms\n",hz,(t90-t10)*1000.0/hz);
#endif
}

static void test_group(void)
{
    uint8_t d[8]={0};
    for(unsigned g=0;g<2;g++) for(unsigned k=0;k<3;k++) {
        const unsigned node=1+4*g+k, id=0x90+g;
        CurrentSlot s={.armed=1,.epoch=5};
        uint32_t now=UINT32_MAX-10;
        for (unsigned i=0;i<3;i++) GroupCurrent_Put(d+2*i,GROUP_CURRENT_SKIP);
        GroupCurrent_Put(d+6,32767);
#define ACCEPT CurrentSlot_Accept(&s,node,id,d,8,now,5,1500)
        assert(!ACCEPT);
        GroupCurrent_Put(d+2*k,(uint16_t)-1501);
        assert(!ACCEPT);
        GroupCurrent_Put(d+2*k,(uint16_t)-1500);
        assert(!CurrentSlot_Accept(&s,node,id,d,7,now,5,1500));
        assert(!CurrentSlot_Accept(&s,node,id^1,d,8,now,5,1500));
        assert(!CurrentSlot_Accept(&s,node,id,d,8,now,6,1500));
        assert(ACCEPT && s.ma==-1500);
        now+=2;
        assert(!ACCEPT);
        GroupCurrent_Put(d+6,0);
        assert(ACCEPT);
        GroupCurrent_Put(d+6,32767); assert(!ACCEPT);
        GroupCurrent_Put(d+6,0x8001); assert(!ACCEPT);
        GroupCurrent_Put(d+6,1);
        now+=100;
        assert(!ACCEPT && now-s.received_ms==100);
#undef ACCEPT
    }
    CompactFast_Pack(d,(CompactFast){4095,-16384,-2500,255});
    CompactFast c=CompactFast_Unpack(d);
    assert(c.angle==4095 && c.speed==-16384 && c.iq==-2500 && c.sequence==255);
    FastFeedbackPhase ph={0};
    uint32_t stamp=UINT32_MAX-400u;
    const uint32_t dt=FastFeedbackPhase_OffsetUs(7)*FAST_PHASE_CYCLES_PER_US;
    assert(dt>0 && dt<FAST_PHASE_PERIOD);
    FastFeedbackPhase_Observe(&ph,stamp,dt);
    assert(!FastFeedbackPhase_Ready(&ph,stamp+dt-1));
    assert(FastFeedbackPhase_Ready(&ph,stamp+dt));
    FastFeedbackPhase_Sent(&ph,stamp+dt);
    assert(!FastFeedbackPhase_Ready(&ph,stamp+dt+1));
    assert(FastFeedbackPhase_Ready(&ph,stamp+FAST_PHASE_HOLD) && !ph.locked);
}

static void test_pll(void)
{
    assert(MOTOR_SPEED_FILTER_HZ==150 && MOTOR_ENCODER_PERIOD_US==250);
    for(unsigned bw=20;bw<=200;bw+=20) {
        EncoderSpeed pll={0};
        float angle=6.2f,noise=0;
        int t90=0;
        for(int n=-40;n<1000;++n) {
            if(n>0) angle+=.005f;
            uint16_t x=(uint16_t)(lroundf(angle*4096/6.2831853f)+(n%3)-1)&4095;
            float v=EncoderSpeed_Push(&pll,x,(uint32_t)(250*n-1500),1,(float)bw);
            if(!t90 && n>0 && v>=18) t90=n;
            if(n>=400) noise+=(v-20)*(v-20);
        }
        float rms=sqrtf(noise/600);
        assert(t90>0 && t90<100 && rms<.6f);
        if(bw==140 || bw==160) {
            assert(t90>=7 && t90<=18 && rms<.25f);
            printf("PLL %u Hz @ 4 kHz: step to 20 rad/s t90=%.2f ms, rms=%.4f rad/s\n",bw,.25*t90,rms);
        }
        EncoderSpeed_Reset(&pll);
        assert(EncoderSpeed_Push(&pll,3000,300,-1,bw)==0);
    }
}

int main(void)
{
    assert(MOTOR_INNER_HZ==MOTOR_PWM_HZ && MOTOR_PWM_HZ==20000);
    test_current(20000);
    test_pll();
    test_group();
    puts("FP32 carrier, I2t and Classic slot checks passed.");
    return 0;
}
