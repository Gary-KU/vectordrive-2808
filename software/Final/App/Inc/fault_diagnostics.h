#ifndef GIMBAL_FAULT_DIAGNOSTICS_H
#define GIMBAL_FAULT_DIAGNOSTICS_H
#include "motor_config.h"

#if MOTOR_FAULT_DIAGNOSTICS
#include "foc.h"
#include <stdint.h>
#define APP_FAULT_DIAG_CAPACITY 128u
#ifndef APP_FAULT_DIAG_DECIMATION
#define APP_FAULT_DIAG_DECIMATION 1u
#endif
#if APP_FAULT_DIAG_DECIMATION < 1
#error Invalid fault diagnostic decimation
#endif
#define APP_FAULT_DIAG_MAGIC 0x31444641u /* AFD1, little endian. */
enum {
    APP_FD_SENSOR_VALID = 1u, APP_FD_OFFSET_READY = 2u,
    APP_FD_SENSE_CONFIRMED = 4u, APP_FD_FOC_FRESH = 8u,
    APP_FD_PWM_REQUEST = 16u, APP_FD_TRIGGER_FRAME = 32u,
    APP_FD_DRIVER_ENABLED_AT_SAMPLE = 64u /* EN at ADC callback entry. */
};
/* Fixed88-byte debugger ABI: all uint32/float except adjacent raw_u/raw_w.
 * Mechanical angle/velocity retain the encoder observation even if invalid;
 * age/flags qualify it. Without FOC_FRESH the dq/duty fields are last-good.
 * Only active rows and the first fault commit; ordinary STOP preserves ring. */
typedef struct {
    uint32_t sample_count, time_us, encoder_age_us, flags;
    uint16_t raw_u, raw_w;
    uint32_t mode;
    float ia_a, ib_a, ic_a, offset_u, offset_w;
    float mechanical_angle_rad, mechanical_velocity_rad_s, electrical_angle_rad;
    float id_a, iq_a, iq_reference_a, vd_v, vq_v, duty[3];
} AppFaultDiagRecord;
/*80bytes; captured at FIRST fault, not at boot or after Foc_Stop. */
typedef struct {
    uint32_t motor_model, pole_pairs, pwm_hz, adc_hz, control_hz;
    float current_kp, current_ki, iq_limit_a, iq_slew_a_per_s;
    float voltage_limit_v, phase_trip_a, vbus_v, fast_dt_s, duty_min, duty_max;
    float offset_u, offset_w, scale_u, scale_w, electrical_zero_rad;
} AppFaultDiagConfig;
typedef struct {
    uint32_t encoder_status, adc_irq_count, adc_isr_last_cycles, adc_isr_max_cycles;
    uint32_t adc_pending_count, adc_overrun_count, adc_sync_error_count, adc_spurious_count;
    uint32_t adc_entry_last_cycles, poll_due_lateness_us, poll_read_duration_us;
    uint32_t poll_read_count, poll_read_failures;
} AppFaultDiagContext;
typedef struct {
    uint32_t magic, version, record_bytes, capacity, count, next_write;
    uint32_t total_samples, frozen, fault_mask, fault_sample_count, fault_in_adc;
    uint32_t controller_mode, controller_fault;
    float target_iq_a, controller_iq_reference_a, integral_d_v, integral_q_v;
    float effective_voltage_limit_v;
    AppFaultDiagConfig config;
    AppFaultDiagContext context;
    AppFaultDiagRecord fault_record;
    AppFaultDiagRecord records[APP_FAULT_DIAG_CAPACITY];
} AppFaultDiag;
extern volatile AppFaultDiag g_app_fault_diag;
void AppFaultDiag_Init(void);
void AppFaultDiag_Begin(uint32_t sample, uint32_t now_us, uint16_t raw_u, uint16_t raw_w,
                       const FocController *motor, const FocOutput *previous,
                       float offset_u, float offset_w, float scale_u, float scale_w,
                       uint32_t flags, float angle, float velocity, uint32_t age_us);
void AppFaultDiag_Input(float ia, float ic, float offset_u, float offset_w);
void AppFaultDiag_Encoder(float angle, float velocity, uint32_t age_us, uint32_t valid);
void AppFaultDiag_FocComplete(const FocOutput *out);
void AppFaultDiag_End(void);
void AppFaultDiag_Freeze(uint32_t fault, const FocController *motor,
                        float offset_u, float offset_w, float scale_u, float scale_w,
                        const AppFaultDiagContext *context);
#else
/* Off builds allocate no trace and do not evaluate diagnostic arguments. */
#define AppFaultDiag_Init() ((void)0)
#define AppFaultDiag_FocComplete(out) ((void)0)
#endif
#endif
