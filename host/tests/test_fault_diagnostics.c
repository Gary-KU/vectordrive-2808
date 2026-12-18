#include "fault_diagnostics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    FocController motor={0};FocOutput out={0};AppFaultDiagContext ctx={0};
    motor.mode=FOC_MODE_CURRENT;motor.config.pole_pairs=7;motor.config.fast_dt_s=.0005f;
    motor.config.vbus_v=14;motor.config.voltage_limit_v=7.2f;motor.config.overcurrent_trip_a=2.5f;
    motor.config.current_kp_v_per_a=1;motor.config.current_ki_v_per_a_s=1000;
    motor.target_iq_a=.1f;motor.iq_reference_a=.05f;motor.integral_d_v=.7f;
    motor.electrical_zero_rad=2.080077f;out.pwm_enabled=true;out.mode=FOC_MODE_CURRENT;
    out.iq_a=.04f;out.iq_reference_a=.05f;out.vd_v=.7f;out.vq_v=.2f;
    const FocController motor_before=motor;const FocOutput out_before=out;
    AppFaultDiag_Init();
    assert(sizeof(AppFaultDiagRecord)==88 && sizeof(AppFaultDiagConfig)==80);
    for(unsigned sample=1;sample<=APP_FAULT_DIAG_CAPACITY+20u;++sample) {
        AppFaultDiag_Begin(sample,sample*500u,2048,2048,&motor,&out,2048,2048,-.0016f,-.0016f,
            APP_FD_SENSOR_VALID|APP_FD_SENSE_CONFIRMED|APP_FD_OFFSET_READY,1,0,20);
        AppFaultDiag_Input(.01f,-.02f,2048,2048);
        AppFaultDiag_Encoder(1,0,20,1);AppFaultDiag_FocComplete(&out);AppFaultDiag_End();
    }
    assert(g_app_fault_diag.count==APP_FAULT_DIAG_CAPACITY && g_app_fault_diag.next_write==20);
    assert(g_app_fault_diag.records[20].sample_count==21);
    /* STOP samples use a private pending row; even a FULL ring is preserved. */
    static AppFaultDiag stopped;memcpy(&stopped,(const void *)&g_app_fault_diag,sizeof(stopped));
    motor.mode=FOC_MODE_STOP;out.pwm_enabled=false;
    for(unsigned n=0;n<300;++n) {
        AppFaultDiag_Begin(500+n,0,2048,2048,&motor,&out,2048,2048,0,0,0,0,0,0);
        AppFaultDiag_FocComplete(&out);AppFaultDiag_End();
    }
    assert(memcmp(&stopped,(const void *)&g_app_fault_diag,sizeof(stopped))==0);
    motor=motor_before;out=out_before;
    const unsigned trigger=APP_FAULT_DIAG_CAPACITY+21u;
    AppFaultDiag_Begin(trigger,trigger*500u,4000,2048,&motor,&out,2048,2048,-.0016f,-.0016f,
        APP_FD_SENSE_CONFIRMED|APP_FD_OFFSET_READY,1,0,400);
    AppFaultDiag_Input(-3.1232f,0,2048,2048);
    ctx.encoder_status=2;ctx.adc_irq_count=trigger;ctx.poll_read_failures=1;
    AppFaultDiag_Freeze(8,&motor,2048,2048,-.0016f,-.0016f,&ctx);
    assert(g_app_fault_diag.frozen && g_app_fault_diag.fault_in_adc);
    assert(g_app_fault_diag.fault_sample_count==trigger && g_app_fault_diag.next_write==21);
    assert(g_app_fault_diag.fault_record.raw_u==4000 && g_app_fault_diag.fault_record.ia_a < -3);
    assert(!(g_app_fault_diag.fault_record.flags&APP_FD_FOC_FRESH));
    assert(g_app_fault_diag.fault_record.flags&APP_FD_TRIGGER_FRAME);
    assert(g_app_fault_diag.config.electrical_zero_rad==motor.electrical_zero_rad);
    assert(g_app_fault_diag.context.poll_read_failures==1 && g_app_fault_diag.integral_d_v==.7f);
    static AppFaultDiag frozen;memcpy(&frozen,(const void *)&g_app_fault_diag,sizeof(frozen));
    AppFaultDiag_End();AppFaultDiag_Freeze(0x80000,&motor,0,0,0,0,&ctx);
    AppFaultDiag_Begin(999,0,0,0,&motor,&out,0,0,0,0,0,0,0,0);AppFaultDiag_End();
    assert(memcmp(&frozen,(const void *)&g_app_fault_diag,sizeof(frozen))==0);
    assert(memcmp(&motor,&motor_before,sizeof(motor))==0 && memcmp(&out,&out_before,sizeof(out))==0);
    AppFaultDiag_Init();
    motor.mode=FOC_MODE_STOP;out.pwm_enabled=false;
    AppFaultDiag_Begin(1,500,2048,2048,&motor,&out,2048,2048,0,0,0,0,0,0);AppFaultDiag_End();
    assert(g_app_fault_diag.count==0);
    AppFaultDiag_Freeze(0x80000,&motor,2048,2048,0,0,&ctx);
    assert(!g_app_fault_diag.fault_in_adc && g_app_fault_diag.fault_sample_count==1 && g_app_fault_diag.count==1);
    puts("PASS:88B ABI, wrap, direct-fault ADC frame, first-fault freeze, config/context and no control mutations");
}
