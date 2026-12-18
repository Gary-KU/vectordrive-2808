#include "fault_diagnostics.h"
#if MOTOR_FAULT_DIAGNOSTICS
#include <string.h>
typedef char FaultDiagRecordSize[(sizeof(AppFaultDiagRecord) == 88u) ? 1 : -1];
typedef char FaultDiagConfigSize[(sizeof(AppFaultDiagConfig) == 80u) ? 1 : -1];
volatile AppFaultDiag g_app_fault_diag;
static uint32_t in_adc;
static uint32_t record_active, pending_valid, decimation_counter;
static AppFaultDiagRecord pending_record;

static void output_fields(volatile AppFaultDiagRecord *row, const FocOutput *out)
{
    row->id_a=out->id_a; row->iq_a=out->iq_a; row->iq_reference_a=out->iq_reference_a;
    row->vd_v=out->vd_v; row->vq_v=out->vq_v;
    row->electrical_angle_rad=out->electrical_angle_rad; row->mode=(uint32_t)out->mode;
    for (unsigned i=0;i<3;++i) row->duty[i]=out->duty[i];
    if (out->pwm_enabled) row->flags |= APP_FD_PWM_REQUEST;
    else row->flags &= ~APP_FD_PWM_REQUEST;
}

void AppFaultDiag_Init(void)
{
    memset((void *)&g_app_fault_diag,0,sizeof(g_app_fault_diag));
    g_app_fault_diag.magic=APP_FAULT_DIAG_MAGIC;g_app_fault_diag.version=1u;
    g_app_fault_diag.record_bytes=sizeof(AppFaultDiagRecord);
    g_app_fault_diag.capacity=APP_FAULT_DIAG_CAPACITY;in_adc=record_active=pending_valid=decimation_counter=0u;
    memset(&pending_record,0,sizeof(pending_record));
}

void AppFaultDiag_Begin(uint32_t sample, uint32_t now_us, uint16_t raw_u, uint16_t raw_w,
                       const FocController *motor, const FocOutput *previous,
                       float offset_u, float offset_w, float scale_u, float scale_w,
                       uint32_t flags, float angle, float velocity, uint32_t age_us)
{
    if (g_app_fault_diag.frozen) return;
    volatile AppFaultDiagRecord *r=&pending_record;
    r->sample_count=sample;r->time_us=now_us;r->raw_u=raw_u;r->raw_w=raw_w;
    r->encoder_age_us=age_us;r->flags=flags & ~APP_FD_FOC_FRESH;
    r->offset_u=offset_u;r->offset_w=offset_w;
    r->ia_a=(flags & APP_FD_SENSE_CONFIRMED)?((float)raw_u-offset_u)*scale_u:0.0f;
    r->ic_a=(flags & APP_FD_SENSE_CONFIRMED)?((float)raw_w-offset_w)*scale_w:0.0f;
    r->ib_a=-r->ia_a-r->ic_a;r->mechanical_angle_rad=angle;r->mechanical_velocity_rad_s=velocity;
    output_fields(r,previous);
    /* Before Foc_Step succeeds, dq/duty fields are explicitly last-good. */
    record_active=(motor->mode==FOC_MODE_OPEN_LOOP || motor->mode==FOC_MODE_ALIGNMENT ||
                   motor->mode==FOC_MODE_CURRENT || motor->mode==FOC_MODE_SPEED || previous->pwm_enabled);
    in_adc=pending_valid=1u;
}

void AppFaultDiag_Input(float ia, float ic, float offset_u, float offset_w)
{
    if (!in_adc || g_app_fault_diag.frozen) return;
    volatile AppFaultDiagRecord *r=&pending_record;
    r->ia_a=ia;r->ic_a=ic;r->ib_a=-ia-ic;r->offset_u=offset_u;r->offset_w=offset_w;
}

void AppFaultDiag_Encoder(float angle, float velocity, uint32_t age_us, uint32_t valid)
{
    if (!in_adc || g_app_fault_diag.frozen) return;
    volatile AppFaultDiagRecord *r=&pending_record;
    r->mechanical_angle_rad=angle;r->mechanical_velocity_rad_s=velocity;r->encoder_age_us=age_us;
    if(valid)r->flags|=APP_FD_SENSOR_VALID;else r->flags&=~APP_FD_SENSOR_VALID;
}

void AppFaultDiag_FocComplete(const FocOutput *out)
{
    if (!in_adc || g_app_fault_diag.frozen) return;
    volatile AppFaultDiagRecord *r=&pending_record;
    output_fields(r,out);r->flags|=APP_FD_FOC_FRESH;
    if(out->pwm_enabled)record_active=1u;
}

static void publish_row(void)
{
    g_app_fault_diag.records[g_app_fault_diag.next_write]=pending_record;
    g_app_fault_diag.next_write=(g_app_fault_diag.next_write+1u)%APP_FAULT_DIAG_CAPACITY;
    if(g_app_fault_diag.count<APP_FAULT_DIAG_CAPACITY)++g_app_fault_diag.count;
    ++g_app_fault_diag.total_samples;
}

void AppFaultDiag_End(void)
{
    if(in_adc && record_active && !g_app_fault_diag.frozen) {
        /* Only telemetry is decimated. Every ADC sample still reaches all
         * protections and Freeze always publishes the exact trigger frame.
         * Include the explicit STOP transition even off the decimation grid. */
        if(decimation_counter==0u || !(pending_record.flags & APP_FD_PWM_REQUEST))publish_row();
        decimation_counter=(decimation_counter+1u)%APP_FAULT_DIAG_DECIMATION;
    } else if(!record_active) decimation_counter=0u;
    in_adc=0u;
}

void AppFaultDiag_Freeze(uint32_t fault, const FocController *motor,
                        float offset_u, float offset_w, float scale_u, float scale_w,
                        const AppFaultDiagContext *context)
{
    if(g_app_fault_diag.frozen)return;
    g_app_fault_diag.fault_mask=fault;g_app_fault_diag.fault_in_adc=in_adc;
    if(pending_valid) {
        volatile AppFaultDiagRecord *r=&pending_record;
        r->flags|=APP_FD_TRIGGER_FRAME;g_app_fault_diag.fault_record=*r;
        publish_row();
    }
    g_app_fault_diag.fault_sample_count=g_app_fault_diag.fault_record.sample_count;
    g_app_fault_diag.controller_mode=(uint32_t)motor->mode;g_app_fault_diag.controller_fault=motor->fault;
    g_app_fault_diag.target_iq_a=motor->target_iq_a;g_app_fault_diag.controller_iq_reference_a=motor->iq_reference_a;
    g_app_fault_diag.integral_d_v=motor->integral_d_v;g_app_fault_diag.integral_q_v=motor->integral_q_v;
    g_app_fault_diag.effective_voltage_limit_v=motor->effective_voltage_limit_v;
    AppFaultDiagConfig cfg={MOTOR_MODEL,motor->config.pole_pairs,BOARD_PWM_HZ,MOTOR_ADC_HZ,MOTOR_CONTROL_HZ,
        motor->config.current_kp_v_per_a,motor->config.current_ki_v_per_a_s,
        motor->config.iq_limit_a,motor->config.iq_slew_a_per_s,motor->config.voltage_limit_v,
        motor->config.overcurrent_trip_a,motor->config.vbus_v,motor->config.fast_dt_s,
        motor->config.duty_min,motor->config.duty_max,offset_u,offset_w,scale_u,scale_w,motor->electrical_zero_rad};
    g_app_fault_diag.config=cfg;g_app_fault_diag.context=*context;
    /* Publish freeze last. Further faults and ADC callbacks preserve evidence. */
    g_app_fault_diag.frozen=1u;
}
#else
typedef char FaultDiagnosticsDisabledTranslationUnit;
#endif
