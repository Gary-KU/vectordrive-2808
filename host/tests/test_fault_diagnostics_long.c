#include "fault_diagnostics.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
static FocController m;
static FocOutput o;
static void frame(unsigned n) {
    AppFaultDiag_Begin(n,n*500u,2048,2048,&m,&o,2048,2048,-.0016f,-.0016f,
        APP_FD_SENSOR_VALID|APP_FD_SENSE_CONFIRMED|APP_FD_OFFSET_READY,1,0,500);
    AppFaultDiag_FocComplete(&o);AppFaultDiag_End();
}
int main(void) {
    assert(APP_FAULT_DIAG_DECIMATION==64);
    m.mode=FOC_MODE_CURRENT;m.target_iq_a=2;o.mode=FOC_MODE_CURRENT;o.pwm_enabled=1;
    AppFaultDiag_Init();
    for(unsigned n=1;n<=8000;n++) {
        o.iq_reference_a=n<4000?n*.0005f:2.0f;
        o.iq_a=o.iq_reference_a*.75f;frame(n);
    }
    assert(g_app_fault_diag.count==125);
    assert(g_app_fault_diag.records[0].sample_count==1);
    assert(g_app_fault_diag.records[124].sample_count==7937);
    assert(g_app_fault_diag.records[124].iq_reference_a==2.0f);
    assert(g_app_fault_diag.records[124].time_us-g_app_fault_diag.records[0].time_us==3968000);
    o.pwm_enabled=0;o.mode=FOC_MODE_STOP;frame(8001);
    assert(g_app_fault_diag.count==126 && g_app_fault_diag.records[125].sample_count==8001);
    static AppFaultDiag saved;memcpy(&saved,(const void*)&g_app_fault_diag,sizeof(saved));
    m.mode=FOC_MODE_STOP;
    for(unsigned n=8002;n<8300;n++)frame(n);
    assert(memcmp(&saved,(const void*)&g_app_fault_diag,sizeof(saved))==0);
    m.mode=FOC_MODE_CURRENT;o.pwm_enabled=1;o.mode=FOC_MODE_CURRENT;
    frame(8300);
    AppFaultDiag_Begin(8301,4150500,4000,2048,&m,&o,2048,2048,-.0016f,-.0016f,6,1,0,100);
    AppFaultDiagContext c={0};AppFaultDiag_Freeze(8,&m,2048,2048,-.0016f,-.0016f,&c);
    assert(g_app_fault_diag.frozen && g_app_fault_diag.fault_record.sample_count==8301);
    assert(g_app_fault_diag.fault_record.raw_u==4000 && g_app_fault_diag.count==128);
    puts("PASS 4s decimated ramp trace, 2A reference retained, off-grid STOP retained, idle preservation, off-grid exact fault frame");
}
