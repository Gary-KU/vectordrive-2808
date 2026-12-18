#define Board_EncoderStatus original_Board_EncoderStatus
#define main original_app_test_main
#include "test_app.c"
#undef main
#undef Board_EncoderStatus
#include "fault_diagnostics.h"

static unsigned diagnostic_context_reads;
BoardEncoderStatus Board_EncoderStatus(void)
{
    /* trip must disable physical EN before any diagnostic context/copy work. */
    CHECK(!driver);
    ++diagnostic_context_reads;
    return original_Board_EncoderStatus();
}

volatile uint32_t board_adc_irq_count,board_adc_isr_last_cycles,board_adc_isr_max_cycles;
volatile uint32_t board_adc_pending_count,board_adc_elapsed_overrun_count;
volatile uint32_t board_adc_sync_error_count,board_adc_spurious_count,board_adc_entry_last_cycles;

static void running_current(void)
{
    ready(true);align_motor(1);
    CHECK(command(APP_CMD_CURRENT,.1f,0)==APP_RESULT_OK);CHECK(driver);
}

int main(void)
{
    running_current();
    const float scale=MOTOR_ADC_REFERENCE_V/(MOTOR_ADC_FULL_SCALE*MOTOR_SHUNT_U_OHM*MOTOR_SENSE_GAIN_U);
    const uint16_t raw=(uint16_t)(2048u+(unsigned)ceilf((MOTOR_OVERCURRENT_TRIP_A+.02f)/scale));
    sample(raw,2048);
    CHECK(state().faults&FOC_FAULT_OVERCURRENT);CHECK(!driver);
    CHECK(diagnostic_context_reads>0u);
    CHECK(g_app_fault_diag.frozen && g_app_fault_diag.fault_mask==FOC_FAULT_OVERCURRENT);
    CHECK(g_app_fault_diag.fault_record.raw_u==raw);
    CHECK(fabsf(g_app_fault_diag.fault_record.ia_a)>MOTOR_OVERCURRENT_TRIP_A);
    CHECK(!(g_app_fault_diag.fault_record.flags&APP_FD_FOC_FRESH));
    CHECK(g_app_fault_diag.fault_in_adc && g_app_fault_diag.controller_mode==FOC_MODE_CURRENT);
    CHECK(g_app_fault_diag.config.phase_trip_a==MOTOR_OVERCURRENT_TRIP_A);
    const uint32_t trigger=g_app_fault_diag.fault_sample_count;
    steady(10);CHECK(g_app_fault_diag.fault_sample_count==trigger);
    running_current();encoder_available=false;
    steady(4);
    CHECK(state().faults&APP_FAULT_ENCODER);CHECK(!driver);
    CHECK(g_app_fault_diag.fault_mask==APP_FAULT_ENCODER);
    CHECK(!(g_app_fault_diag.fault_record.flags&APP_FD_SENSOR_VALID));
    CHECK(g_app_fault_diag.fault_record.encoder_age_us<MOTOR_ENCODER_TIMEOUT_US);
    CHECK(g_app_fault_diag.context.encoder_status==BOARD_ENCODER_BUS_ERROR);
    CHECK(g_app_fault_diag.context.poll_read_failures>0);
    CHECK(!(g_app_fault_diag.fault_record.flags&APP_FD_FOC_FRESH));
    puts("PASS: physical EN low before diagnostic capture; production App raw-overcurrent and immediate encoder-failure frames frozen before Foc_Step");
    /* Existing control/console tests must still pass with capture enabled. */
    return original_app_test_main();
}
