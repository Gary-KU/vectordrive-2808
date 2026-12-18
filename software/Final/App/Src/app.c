#include "app.h"
#include "board.h"
#include "board_calibration.h"
#include "motor_config.h"
#include "app_trace.h"
#include "fault_diagnostics.h"
#include "can_config.h"
#include "fp_current.h"
#include "current_slot.h"
#include "encoder_speed.h"
#include <math.h>
#include <string.h>

/* Open-loop target used by the button and the power-on auto test. */
#if MOTOR_OPEN_AUTOTEST_CONTINUOUS
#define APP_DEFAULT_OPEN_VELOCITY_RAD_S MOTOR_OPEN_SPIN_ELECTRICAL_RAD_S
#define APP_DEFAULT_OPEN_VOLTAGE_V      MOTOR_OPEN_SPIN_VOLTAGE_V
#else
#define APP_DEFAULT_OPEN_VELOCITY_RAD_S MOTOR_OPEN_TEST_ELECTRICAL_RAD_S
#define APP_DEFAULT_OPEN_VOLTAGE_V      MOTOR_OPEN_TEST_VOLTAGE_V
#endif

typedef struct {
    AppCommandKind kind;
    float value, auxiliary;
    AppCommandSource source;
    uint32_t request_tag, received_ms, estop_generation;
} Command;
typedef struct { float angle, predicted, velocity; uint32_t time_us, slot; uint16_t raw12; bool valid; } Encoder;
volatile uint32_t g_bench_encoder_valid, g_bench_encoder_invalid, g_bench_encoder_missed_slots;
#if defined(MOTOR_ENCODER_I2C_DIAGNOSTICS) && MOTOR_ENCODER_I2C_DIAGNOSTICS
volatile uint32_t g_bench_encoder_max_gap_us, g_bench_encoder_gap_over_1500;
static uint32_t encoder_last_valid_us;
#endif

static FocController motor;
static AppStatus status;
static Encoder encoder;
static EncoderSpeed encoder_speed;
static volatile bool command_pending;
static Command command;
static volatile uint32_t sample_count;
static uint32_t offset_sum_u, offset_sum_w, offset_count;
static uint16_t offset_min_u, offset_min_w, offset_max_u, offset_max_w;
static float current_scale_u, current_scale_w;
static uint32_t next_encoder_us, last_command_ms;
static uint32_t alignment_started_ms, alignment_check_started_ms;
static bool alignment_active;
static float alignment_check_angle;
static bool alignment_check_started;
#if MOTOR_FAULT_DIAGNOSTICS
extern volatile uint32_t board_adc_irq_count, board_adc_isr_last_cycles, board_adc_isr_max_cycles;
extern volatile uint32_t board_adc_pending_count, board_adc_elapsed_overrun_count;
extern volatile uint32_t board_adc_sync_error_count, board_adc_spurious_count, board_adc_entry_last_cycles;
static uint32_t diagnostic_poll_lateness, diagnostic_read_duration, diagnostic_read_count, diagnostic_read_failures;
#endif
static uint8_t fast_divider;
static uint32_t active_timeout_ms;
static volatile bool pending_can_fault;
static bool persistent_calibration_usable;

#if MOTOR_OPEN_AUTOTEST
static volatile bool open_autotest_pending;
static uint32_t open_autotest_started_ms;
#endif
#if MOTOR_BOOT_AUTO_ALIGN
static volatile bool boot_align_pending;
static uint32_t boot_align_started_ms;
#endif

/* ADC is the only owner of fast_i, phase and heat. PendSV publishes a plan
 * after the existing App safety checks. No driver enable in the fast ISR. */
static volatile CurrentSlot group_slot;
static volatile bool group_running;
static volatile int32_t group_limit_ma;
static volatile uint32_t carrier_fault;
static volatile uint32_t estop_generation;
static volatile bool regulating;
static FpPlan plans[2];
static volatile unsigned plan_index;
static volatile uint32_t plan_generation;

static FpCurrent fast_i;
static uint64_t heat;

void App_GroupRevoke(void)
{
    uint32_t key=Board_EnterCritical();
    group_slot.armed=group_slot.valid=group_slot.echo=0;
    group_running=false;
    Board_ExitCritical(key);
}

void App_GroupArm(uint32_t epoch)
{
    uint32_t key=Board_EnterCritical();
    if (status.can_session_epoch==epoch && !pending_can_fault && !command_pending &&
        !status.faults && !Board_DriverEnabled() && motor.mode==FOC_MODE_STOP) {
        group_slot=(CurrentSlot){.epoch=epoch,.armed=1};
    }
    Board_ExitCritical(key);
}

void App_ReceiveGroup(unsigned node, uint32_t id, const uint8_t data[8], unsigned dlc, uint32_t now)
{
    uint32_t key=Board_EnterCritical();
    if (!carrier_fault && !pending_can_fault && !command_pending && !status.faults &&
        status.zero_valid && status.offset_ready && status.sensor_valid &&
        (group_running || (motor.mode==FOC_MODE_STOP && status.control_source==APP_SOURCE_NONE)))
        (void)CurrentSlot_Accept(&group_slot,node,id,data,dlc,now,status.can_session_epoch,group_limit_ma);
    Board_ExitCritical(key);
}

static void carrier_stop(uint32_t fault)
{
    Board_SetDriverEnabled(false);
    regulating=false;
    carrier_fault |= fault;
}

void App_OnCarrier(uint16_t u, uint16_t w)
{
    static uint32_t previous_generation;
    static float phase;
    if (!Board_DriverEnabled()) {
        if (heat) (void)Heat_Step(&heat,0,0,0,MOTOR_INNER_HZ);
        return;
    }
    if (carrier_fault) { Board_SetDriverEnabled(false); return; }
    if (!status.sense_confirmed) return;
    uint32_t fault=0;
    if (u<MOTOR_ADC_RAIL_MARGIN_COUNTS || w<MOTOR_ADC_RAIL_MARGIN_COUNTS ||
        u>4095u-MOTOR_ADC_RAIL_MARGIN_COUNTS || w>4095u-MOTOR_ADC_RAIL_MARGIN_COUNTS) {
        fault=APP_FAULT_ADC_RAIL;
    }
    const float ia=(u-status.offset_u)*current_scale_u;
    const float ic=(w-status.offset_w)*current_scale_w;
    if (fabsf(ia)>=MOTOR_OVERCURRENT_TRIP_A || fabsf(ic)>=MOTOR_OVERCURRENT_TRIP_A ||
        fabsf(ia+ic)>=MOTOR_OVERCURRENT_TRIP_A) {
        fault|=FOC_FAULT_OVERCURRENT;
    }
    if (fault) { carrier_stop(fault); return; }
    if (!regulating) {
        /* Clarke magnitude for alignment and open-loop operation. */
        if (Heat_Step(&heat,ia,-(ia+2*ic)*.57735026919f,0,MOTOR_INNER_HZ))
            carrier_stop(APP_FAULT_THERMAL);
        return;
    }
    FpPlan p=plans[plan_index];
    if (previous_generation!=plan_generation) {
        previous_generation=plan_generation;
        phase=p.phase;
    }
    p.phase=phase;
    phase+=p.phase_step;
    if (group_running) {
        if (!group_slot.valid || group_slot.epoch!=status.can_session_epoch) {
            carrier_stop(APP_FAULT_CAN); return;
        }
        if (Board_Millis()-group_slot.received_ms>=CAN_MOTION_TIMEOUT_MS) {
            /* Expired slots cannot be renewed. Drop EN now, leave the slot for
             * the supervisor's normal timeout/epoch path, preserving zero. */
            Board_SetDriverEnabled(false);
            return;
        }
        p.target_a=group_slot.ma*.001f;
    }
    FpCurrent_Step(&fast_i,&p,ia,ic);
    if (Heat_Step(&heat,fast_i.iq,fast_i.id,fast_i.reference_a,MOTOR_INNER_HZ)) {
        carrier_stop(APP_FAULT_THERMAL); return;
    }
    Board_SetPwmTicks(fast_i.ccr[0],fast_i.ccr[1],fast_i.ccr[2]);
    if (group_running && Board_DriverEnabled())
        group_slot.echo=GROUP_CURRENT_APPLIED | (group_slot.seq & GROUP_CURRENT_ECHO_MASK);
}

static int32_t round_i32(float value)
{
    return (int32_t)(value+(value<0 ? -0.5f : 0.5f));
}

static bool carrier_publish(const FocInput *in)
{
    const FocConfig *c=&motor.config;
    const unsigned next=plan_index^1u;
    FpPlan *p=&plans[next];
    const float omega=in->mechanical_velocity_rad_s*c->pole_pairs;
    const float angle=Foc_WrapAngle(in->mechanical_angle_rad*c->pole_pairs-motor.electrical_zero_rad);
    if (motor.mode==FOC_MODE_SPEED) Foc_UpdateSpeed(&motor,in->mechanical_velocity_rad_s);
    if (!isfinite(omega) || fabsf(omega)>5000.0f || !isfinite(in->mechanical_angle_rad) ||
        !isfinite(motor.target_iq_a) || fabsf(motor.target_iq_a)>MOTOR_IQ_REQUEST_MAX_A ||
        !(c->current_kp_v_per_a>=0 && c->current_kp_v_per_a<=10) ||
        !(c->current_ki_v_per_a_s>=0 && c->current_ki_v_per_a_s<=24000) ||
        !(c->vbus_v>=8 && c->vbus_v<=30) || !(motor.effective_voltage_limit_v>0 &&
        motor.effective_voltage_limit_v<=7.2f) || !(c->iq_slew_a_per_s>=0 && c->iq_slew_a_per_s<=1000) ||
        !(fabsf(omega*c->decoupling_h)<=32.0f)) return false;
    p->kp=c->current_kp_v_per_a;
    p->ki_step=c->current_ki_v_per_a_s/MOTOR_INNER_HZ;
    p->omega_l=omega*c->decoupling_h;
    p->limit_v=motor.effective_voltage_limit_v;
    p->bus_v=c->vbus_v;
    p->arr=BOARD_PWM_PERIOD;
    p->max_ccr=BOARD_PWM_MAX_CV;
    p->phase=angle;
    p->phase_step=omega/MOTOR_INNER_HZ;
    p->target_a=motor.target_iq_a;
    p->slew_a=c->iq_slew_a_per_s/MOTOR_INNER_HZ;

    FpCurrent sample;
    if (!regulating) {
        fast_i=(FpCurrent){0};
        Board_SetPwm(0,0,0);
    }
    uint32_t key=Board_EnterCritical();
    if (carrier_fault || pending_can_fault) {
        if (pending_can_fault) carrier_fault |= APP_FAULT_CAN;
        Board_ExitCritical(key); return false;
    }
    if (group_running && Board_Millis()-group_slot.received_ms>=CAN_MOTION_TIMEOUT_MS) {
        Board_SetDriverEnabled(false);
        Board_ExitCritical(key);
        return true;
    }
    sample=fast_i;
    plan_index=next;
    ++plan_generation;
    regulating=true;
#if !MOTOR_OUTPUT_DISABLED
    Board_SetDriverEnabled(true);
#endif
    Board_ExitCritical(key);
    status.foc.mode=motor.mode;
    status.foc.pwm_enabled=true;
    status.foc.fault=0;
    status.foc.electrical_angle_rad=angle;
    status.foc.ia_a=in->ia_a; status.foc.ic_a=in->ic_a; status.foc.ib_a=-in->ia_a-in->ic_a;
    status.foc.id_a=sample.id; status.foc.iq_a=sample.iq;
    status.foc.iq_reference_a=sample.reference_a;
    status.foc.vd_v=sample.vd; status.foc.vq_v=sample.vq;
    for (unsigned j=0;j<3;++j) status.foc.duty[j]=(float)sample.ccr[j]/BOARD_PWM_PERIOD;
    motor.integral_d_v=sample.sum_d;
    motor.integral_q_v=sample.sum_q;
    return true;
}

static bool motion_command(AppCommandKind kind)
{
    return kind == APP_CMD_OPEN || kind == APP_CMD_CURRENT || kind == APP_CMD_SPEED ||
           kind == APP_CMD_ALIGN;
}

static void cancel_pending_command(void)
{
    if (command_pending) status.last_result = APP_RESULT_CANCELLED;
    if (command_pending && command.source == APP_SOURCE_CAN) {
        status.can_completed_tag = command.request_tag;
        status.can_result = APP_RESULT_CANCELLED;
    }
    command_pending = false;
}

static void activate_source(const Command *c)
{
    status.control_source = c->source;
    last_command_ms = c->source == APP_SOURCE_CAN ? c->received_ms : Board_Millis();
    active_timeout_ms = c->source == APP_SOURCE_CAN ? CAN_MOTION_TIMEOUT_MS : MOTOR_COMMAND_TIMEOUT_MS;
    status.command_timed_out = false;
}

#if MOTOR_CURRENT_SENSE_CONFIRMED
static bool configure_current_scale(float shunt, float gain, float polarity,
                                    float reference, float full_scale, float *scale)
{
    float denominator;
    if (!isfinite(shunt) || !isfinite(gain) || !isfinite(reference) ||
        !isfinite(full_scale) || shunt <= 0.0f || gain <= 0.0f ||
        reference <= 0.0f || full_scale <= 0.0f ||
        (polarity != 1.0f && polarity != -1.0f)) return false;
    denominator = full_scale * shunt * gain;
    if (!isfinite(denominator) || denominator <= 0.0f) return false;
    *scale = polarity * reference / denominator;
    return isfinite(*scale) && *scale != 0.0f;
}
#endif

static float angle_delta(float a, float b)
{
    float d = a - b;
    if (d > FOC_PI_F) d -= FOC_TWO_PI_F;
    if (d < -FOC_PI_F) d += FOC_TWO_PI_F;
    return d;
}

static FocConfig default_config(void)
{
    FocConfig c;
    memset(&c, 0, sizeof(c));
    FocParameters_SetDefaults(&c);
    c.decoupling_h = MOTOR_DECOUPLE ? MOTOR_PHASE_L_H : 0.0f;
    c.fast_dt_s = 1.0f / (float)MOTOR_CONTROL_HZ;
    c.speed_loop_divider = MOTOR_SPEED_LOOP_DIVIDER;
    c.pole_pairs = MOTOR_POLE_PAIRS;
    c.duty_min = MOTOR_PWM_DUTY_MIN; c.duty_max = MOTOR_PWM_DUTY_MAX;
    c.overcurrent_trip_a = MOTOR_OVERCURRENT_TRIP_A;
    c.open_voltage_slew_v_per_s = MOTOR_OPEN_VOLTAGE_SLEW_V_PER_S;
    c.open_velocity_slew_rad_s2 = 20.0f;
    c.open_velocity_limit_rad_s = 100.0f;
    return c;
}

static void begin_offset_calibration(void)
{
    Board_SetDriverEnabled(false);
    Foc_Stop(&motor);
    status.control_source = APP_SOURCE_NONE;
    status.offset_ready = false;
    status.zero_valid = false;
    alignment_active = false;
    alignment_check_started = false;
    offset_count = offset_sum_u = offset_sum_w = 0u;
    offset_min_u = offset_min_w = 4095u;
    offset_max_u = offset_max_w = 0u;
}

static void trip(uint32_t fault)
{
    regulating=false;
    App_GroupRevoke();
#if MOTOR_FAULT_DIAGNOSTICS
    /* Remove drive before capture work, while preserving pre-stop integrals. */
    Board_SetDriverEnabled(false);
    const AppFaultDiagContext context={(uint32_t)Board_EncoderStatus(),board_adc_irq_count,
        board_adc_isr_last_cycles,board_adc_isr_max_cycles,board_adc_pending_count,
        board_adc_elapsed_overrun_count,board_adc_sync_error_count,board_adc_spurious_count,
        board_adc_entry_last_cycles,diagnostic_poll_lateness,diagnostic_read_duration,
        diagnostic_read_count,diagnostic_read_failures};
    AppFaultDiag_Freeze(fault,&motor,status.offset_u,status.offset_w,current_scale_u,current_scale_w,&context);
#endif
#if MOTOR_OPEN_AUTOTEST
    open_autotest_pending = false;
#endif
#if MOTOR_BOOT_AUTO_ALIGN
    boot_align_pending = false;
#endif
#if !MOTOR_FAULT_DIAGNOSTICS
    Board_SetDriverEnabled(false);
#endif
    Foc_Stop(&motor);
    if (status.faults == 0u) ++status.can_session_epoch;
    status.faults |= fault;
    status.control_source = APP_SOURCE_NONE;
    if (command_pending && motion_command(command.kind)) cancel_pending_command();
    status.foc.mode = FOC_MODE_FAULT;
    status.foc.pwm_enabled = false;
    status.foc.fault = status.faults;
    /* Every physical/numeric fault invalidates electrical calibration. */
    status.zero_valid = false;
    persistent_calibration_usable = false;
    alignment_active = false;
    alignment_check_started = false;
}

bool App_Init(void)
{
    FocConfig c = default_config();
    BoardCalibrationInfo saved;
    bool calibration_matches;
    AppFaultDiag_Init();
#if MOTOR_FAULT_DIAGNOSTICS
    diagnostic_poll_lateness=diagnostic_read_duration=diagnostic_read_count=diagnostic_read_failures=0u;
#endif
    BoardCalibration_Load();
    saved = BoardCalibration_GetInfo();
    calibration_matches = saved.valid && saved.motor_model == (uint16_t)MOTOR_MODEL &&
        saved.pole_pairs == (uint8_t)MOTOR_POLE_PAIRS &&
        (saved.sensor_direction == 1 || saved.sensor_direction == -1);
    group_slot=(CurrentSlot){0};
    group_running=regulating=false;
    group_limit_ma=0;
    carrier_fault=0;
    estop_generation = 0u;
    heat=0;
    memset(&status, 0, sizeof(status));
    memset(&encoder, 0, sizeof(encoder));
    EncoderSpeed_Reset(&encoder_speed);
    command_pending = false; sample_count = 0u; fast_divider = 0u;
    pending_can_fault = false; alignment_active = false; alignment_check_started = false;
    alignment_started_ms = alignment_check_started_ms = 0u;
#if MOTOR_OPEN_AUTOTEST
    open_autotest_started_ms = Board_Millis();
#if MOTOR_OPEN_AUTOTEST_IGNORE_RESET
    /* Bring-up spin build: run after any reset so a SWD flash + reset spins. */
    open_autotest_pending = true;
#else
    open_autotest_pending = (Board_ResetCause() & BOARD_RESET_POWER_ON_MASK) != 0u &&
        (Board_ResetCause() & BOARD_RESET_AUTOTEST_INHIBIT_MASK) == 0u;
#endif
#endif
#if MOTOR_BOOT_AUTO_ALIGN
    boot_align_started_ms = Board_Millis();
    boot_align_pending = (Board_ResetCause() & BOARD_RESET_POWER_ON_MASK) != 0u &&
        (Board_ResetCause() & BOARD_RESET_AUTOTEST_INHIBIT_MASK) == 0u &&
        !saved.valid && !saved.storage_error;
#endif
    active_timeout_ms = MOTOR_COMMAND_TIMEOUT_MS;
    next_encoder_us = Board_Micros32();
    persistent_calibration_usable = calibration_matches;
    status.calibration_stored = saved.valid;
    status.calibration_storage_error = saved.storage_error;
    status.calibration_mismatch = saved.valid && !calibration_matches;
    status.sensor_direction = calibration_matches ? saved.sensor_direction :
        MOTOR_SENSOR_DIRECTION_DEFAULT;
    /* The direction is a board wiring property, not the requested torque
     * sign.  Production auto-alignment uses the verified compile-time value. */
    status.direction_confirmed = calibration_matches ||
        (MOTOR_BOOT_AUTO_ALIGN != 0 && !saved.storage_error && !status.calibration_mismatch);
    status.bus_voltage_v = c.vbus_v;
    status.sense_confirmed = MOTOR_CURRENT_SENSE_CONFIRMED != 0;
    current_scale_u = current_scale_w = 0.0f;
    if (!(c.iq_limit_a <= MOTOR_IQ_REQUEST_MAX_A) || !Foc_Init(&motor, &c)) {
        trip(APP_FAULT_CONFIG); return false;
    }
    group_limit_ma=round_i32(c.iq_limit_a*1000);
#if MOTOR_CURRENT_SENSE_CONFIRMED
    {
        if (!configure_current_scale(MOTOR_SHUNT_U_OHM, MOTOR_SENSE_GAIN_U,
                                    MOTOR_SENSE_POLARITY_U, MOTOR_ADC_REFERENCE_V,
                                    MOTOR_ADC_FULL_SCALE, &current_scale_u) ||
            !configure_current_scale(MOTOR_SHUNT_W_OHM, MOTOR_SENSE_GAIN_W,
                                    MOTOR_SENSE_POLARITY_W, MOTOR_ADC_REFERENCE_V,
                                    MOTOR_ADC_FULL_SCALE, &current_scale_w)) {
            trip(APP_FAULT_CONFIG); return false;
        }
    }
#endif
    begin_offset_calibration();
    if (calibration_matches) {
        if (!Foc_SetElectricalZero(&motor, saved.electrical_zero_rad)) {
            trip(APP_FAULT_CONFIG); return false;
        }
        status.electrical_zero_rad = motor.electrical_zero_rad;
    }
    return true;
}

static AppResult submit_command(AppCommandKind kind, float value, float auxiliary,
                                AppCommandSource source, uint32_t request_tag,
                                uint32_t received_ms)
{
    uint32_t mask;
    if (!isfinite(value) || !isfinite(auxiliary)) return APP_RESULT_RANGE;
    mask = Board_EnterCritical();
#if MOTOR_OPEN_AUTOTEST
    /* Explicit local/CAN control always takes precedence over a startup test.
     * Even a request rejected as BUSY prevents a later surprise startup. */
    open_autotest_pending = false;
#endif
#if MOTOR_BOOT_AUTO_ALIGN
    boot_align_pending = false;
#endif
    if (kind == APP_CMD_ESTOP) {
        App_LatchEmergencyStop();
        cancel_pending_command();
    } else if (kind == APP_CMD_STOP) {
        App_GroupRevoke();
        regulating=false;
        /* Stop takes priority over any command not yet consumed by the ISR. */
        Board_SetDriverEnabled(false);
        cancel_pending_command();
        if (source == APP_SOURCE_LOCAL) ++status.can_session_epoch;
    } else if (command_pending) {
        Board_ExitCritical(mask); return APP_RESULT_BUSY;
    }
    command.kind = kind; command.value = value; command.auxiliary = auxiliary;
    command.source = source; command.request_tag = request_tag;
    command.received_ms = received_ms;
    command.estop_generation = estop_generation;
    command_pending = true;
    status.last_result = APP_RESULT_PENDING;
    Board_ExitCritical(mask);
    return APP_RESULT_PENDING;
}

AppResult App_Submit(AppCommandKind kind, float value, float auxiliary)
{
    return submit_command(kind, value, auxiliary, APP_SOURCE_LOCAL, 0u, Board_Millis());
}

void App_CancelStartupMotion(void)
{
#if MOTOR_OPEN_AUTOTEST || MOTOR_BOOT_AUTO_ALIGN
    const uint32_t mask = Board_EnterCritical();
#if MOTOR_OPEN_AUTOTEST
    open_autotest_pending = false;
#endif
#if MOTOR_BOOT_AUTO_ALIGN
    boot_align_pending = false;
#endif
    Board_ExitCritical(mask);
#endif
}

AppResult App_SubmitCan(AppCommandKind kind, float value, float auxiliary,
                        uint32_t request_tag, uint32_t received_ms)
{
    if (request_tag == 0u) return APP_RESULT_RANGE;
    return submit_command(kind, value, auxiliary, APP_SOURCE_CAN, request_tag, received_ms);
}

void App_LatchEmergencyStop(void)
{
    const uint32_t mask = Board_EnterCritical();
#if MOTOR_OPEN_AUTOTEST
    open_autotest_pending = false;
#endif
#if MOTOR_BOOT_AUTO_ALIGN
    boot_align_pending = false;
#endif
    App_GroupRevoke();
    regulating = false;
    Board_SetDriverEnabled(false);
    carrier_fault |= APP_FAULT_ESTOP;
    ++estop_generation;
    ++status.can_session_epoch;
    if (command_pending && (command.kind == APP_CMD_CLEAR || motion_command(command.kind))) {
        cancel_pending_command();
    }
    Board_ExitCritical(mask);
}

void App_NotifyCanTransportFault(void)
{
    const uint32_t mask = Board_EnterCritical();
    App_GroupRevoke();
    if (status.control_source == APP_SOURCE_CAN ||
        (command_pending && command.source == APP_SOURCE_CAN && motion_command(command.kind))) {
        Board_SetDriverEnabled(false);
        pending_can_fault = true;
        cancel_pending_command();
    }
    Board_ExitCritical(mask);
}

static AppResult execute_command(const Command *c)
{
    const bool stopped = motor.mode == FOC_MODE_STOP && !Board_DriverEnabled();
    if (c->kind == APP_CMD_PARAM_READ) {
        const unsigned id = c->auxiliary >= 1.0f && c->auxiliary <= (float)APP_PARAM_COUNT ?
            (unsigned)c->auxiliary : 0u;
        if ((float)id != c->auxiliary || c->value != 0.0f ||
            !FocParameters_Read(&motor.config,id,&status.can_parameter_value))
            return APP_RESULT_RANGE;
        return APP_RESULT_OK; /* Read-only, including during motion/fault; no keepalive. */
    }
    if (c->kind == APP_CMD_STOP) {
        Foc_Stop(&motor); Board_SetDriverEnabled(false);
        if (alignment_active) status.zero_valid = false;
        alignment_active = false; alignment_check_started = false;
        status.control_source = APP_SOURCE_NONE;
        return APP_RESULT_OK;
    }
    if (c->kind == APP_CMD_ESTOP) {
        trip(APP_FAULT_ESTOP);
        return APP_RESULT_OK;
    }
    if (status.control_source != APP_SOURCE_NONE && status.control_source != c->source)
        return APP_RESULT_CONTROL_OWNED;
    if (c->source == APP_SOURCE_CAN && motion_command(c->kind) &&
        (uint32_t)(Board_Millis() - c->received_ms) > CAN_COMMAND_MAX_AGE_MS)
        return APP_RESULT_STALE;
    if (c->kind == APP_CMD_CLEAR) {
        if (c->estop_generation != estop_generation) return APP_RESULT_CANCELLED;
        if (Board_DriverEnabled() || (motor.mode != FOC_MODE_STOP && motor.mode != FOC_MODE_FAULT))
            return APP_RESULT_NEED_STOP;
        if (Board_FaultFlags() != 0u) return APP_RESULT_FAULT;
        Board_SetDriverEnabled(false);
        if (!Foc_ClearFault(&motor)) return APP_RESULT_FAULT;
        /* An ESTOP can interrupt the FOC reset above. Check and clear under
         * the same IRQ mask so an earlier CLEAR cannot erase the new latch. */
        const uint32_t key = Board_EnterCritical();
        if (c->estop_generation != estop_generation) {
            Board_ExitCritical(key);
            return APP_RESULT_CANCELLED;
        }
        if (Board_FaultFlags() != 0u) {
            Board_ExitCritical(key);
            return APP_RESULT_FAULT;
        }
        status.faults = 0u;
        status.command_timed_out = false;
        carrier_fault = 0u;
        Board_ExitCritical(key);
        begin_offset_calibration();
        return APP_RESULT_OK;
    }
    if (status.faults != 0u) return APP_RESULT_FAULT;
    if (c->kind == APP_CMD_PARAM_WRITE) {
        FocConfig config = motor.config;
        const float previous_zero = motor.electrical_zero_rad;
        const bool zero_valid = status.zero_valid;
        const unsigned id = c->auxiliary >= 1.0f && c->auxiliary <= (float)APP_PARAM_COUNT ?
            (unsigned)c->auxiliary : 0u;
        const FocParameterDescriptor *parameter = FocParameters_Find(id);
        if (!stopped) return APP_RESULT_NEED_STOP;
        if (parameter == NULL || (float)id != c->auxiliary ||
            !FocParameters_WriteConfig(&config,id,c->value))
            return APP_RESULT_RANGE;
        /* Request range comes from the selected motor descriptor. A higher
         * request does not raise the independent, non-writable phase trip. */
        if (!Foc_Init(&motor, &config)) { trip(APP_FAULT_CONFIG); return APP_RESULT_FAULT; }
        /* Reinitialization clears all PI integrals and cached voltage constants.
         * Gain/limit changes preserve a real alignment; BUS follows its original rule. */
        if (parameter->invalidates_zero) {
            status.bus_voltage_v = config.vbus_v;
            status.zero_valid = false;
            persistent_calibration_usable = false;
        } else {
            if (!Foc_SetElectricalZero(&motor, previous_zero)) {
                trip(APP_FAULT_CONFIG); return APP_RESULT_FAULT;
            }
            status.zero_valid = zero_valid;
            status.electrical_zero_rad = motor.electrical_zero_rad;
        }
        return APP_RESULT_OK;
    }
    if (c->kind == APP_CMD_CALIBRATE) {
        if (!stopped) return APP_RESULT_NEED_STOP;
        persistent_calibration_usable = false;
        begin_offset_calibration(); return APP_RESULT_OK;
    }
    if (c->kind == APP_CMD_BUS) {
        FocConfig config;
        if (!stopped) return APP_RESULT_NEED_STOP;
        config = motor.config;
        if (!FocParameters_WriteConfig(&config,FOC_PARAMETER_BUS_VOLTAGE,c->value))
            return APP_RESULT_RANGE;
        if (!Foc_Init(&motor, &config)) return APP_RESULT_FAULT;
        status.bus_voltage_v = c->value; status.zero_valid = false;
        persistent_calibration_usable = false;
        return APP_RESULT_OK;
    }
    if (c->kind == APP_CMD_DIRECTION) {
        if (!stopped) return APP_RESULT_NEED_STOP;
        if (c->value != 1.0f && c->value != -1.0f) return APP_RESULT_RANGE;
        status.sensor_direction = c->value > 0.0f ? 1 : -1;
        status.direction_confirmed = true; status.zero_valid = false;
        persistent_calibration_usable = false;
        encoder.valid = false;
        return APP_RESULT_OK;
    }
    if (!status.offset_ready) return APP_RESULT_CALIBRATING;
    if (c->kind == APP_CMD_OPEN) {
        if (!stopped && motor.mode != FOC_MODE_OPEN_LOOP) return APP_RESULT_NEED_STOP;
        if (fabsf(c->value) > 100.0f || c->auxiliary < 0.0f ||
            c->auxiliary > motor.config.voltage_limit_v) return APP_RESULT_RANGE;
        if (!Foc_SetOpenLoop(&motor, c->value, c->auxiliary)) return APP_RESULT_FAULT;
        activate_source(c);
        return APP_RESULT_OK;
    }
    if (c->kind == APP_CMD_ALIGN) {
        /* CAN alignment is kept alive with fresh ALIGN frames; repeated frames
         * continue the same alignment and do not restart its settling timer. */
        if (c->source == APP_SOURCE_CAN && motor.mode == FOC_MODE_ALIGNMENT) {
            if (!status.sensor_valid) return APP_RESULT_SENSOR;
            activate_source(c); return APP_RESULT_OK;
        }
        if (!stopped) return APP_RESULT_NEED_STOP;
        if (!status.direction_confirmed) return APP_RESULT_NEED_DIRECTION;
        if (!status.sensor_valid) return APP_RESULT_SENSOR;
        if (!status.sense_confirmed) return APP_RESULT_SENSE_UNKNOWN;
        if (c->source == APP_SOURCE_CAN && status.zero_valid) return APP_RESULT_OK;
        status.zero_valid = false;
        if (!Foc_SetAlignment(&motor, 0.0f, MOTOR_ALIGN_VOLTAGE_V,
                              MOTOR_ALIGN_CURRENT_A)) return APP_RESULT_FAULT;
        alignment_started_ms = Board_Millis();
        alignment_active = true; alignment_check_started = false;
        activate_source(c);
        return APP_RESULT_OK;
    }
    if (c->kind == APP_CMD_CURRENT || c->kind == APP_CMD_SPEED) {
        const FocMode wanted = c->kind == APP_CMD_CURRENT ? FOC_MODE_CURRENT : FOC_MODE_SPEED;
        if (!stopped && motor.mode != wanted) return APP_RESULT_NEED_STOP;
        if (!status.sense_confirmed) return APP_RESULT_SENSE_UNKNOWN;
        if (!status.direction_confirmed) return APP_RESULT_NEED_DIRECTION;
        if (!status.zero_valid) return APP_RESULT_NEED_ZERO;
        if (!status.sensor_valid) return APP_RESULT_SENSOR;
        if (c->kind == APP_CMD_CURRENT) {
            if (fabsf(c->value) > motor.config.iq_limit_a) return APP_RESULT_RANGE;
            if (!Foc_SetCurrent(&motor, c->value)) return APP_RESULT_FAULT;
        } else {
            if (fabsf(c->value) > motor.config.speed_limit_rad_s) return APP_RESULT_RANGE;
            if (!Foc_SetSpeed(&motor, c->value)) return APP_RESULT_FAULT;
        }
        activate_source(c);
        return APP_RESULT_OK;
    }
    return APP_RESULT_RANGE;
}

static void collect_offset(uint16_t u, uint16_t w)
{
    if (status.offset_ready || status.faults != 0u) return;
    offset_sum_u += u; offset_sum_w += w; ++offset_count;
    if (u < offset_min_u) offset_min_u = u;
    if (w < offset_min_w) offset_min_w = w;
    if (u > offset_max_u) offset_max_u = u;
    if (w > offset_max_w) offset_max_w = w;
    if (offset_count == MOTOR_OFFSET_SAMPLE_COUNT) {
        status.offset_u = (float)offset_sum_u / (float)offset_count;
        status.offset_w = (float)offset_sum_w / (float)offset_count;
        if (status.offset_u < 512.0f || status.offset_u > 3583.0f ||
            status.offset_w < 512.0f || status.offset_w > 3583.0f ||
            (uint32_t)(offset_max_u - offset_min_u) > MOTOR_OFFSET_MAX_NOISE_COUNTS ||
            (uint32_t)(offset_max_w - offset_min_w) > MOTOR_OFFSET_MAX_NOISE_COUNTS) {
            trip(APP_FAULT_OFFSET);
        } else {
            if (fabsf(current_scale_u)>.01f || fabsf(current_scale_w)>.01f) {
                trip(APP_FAULT_CONFIG); return;
            }
            status.offset_ready = true;
            if (persistent_calibration_usable) {
                /* Consume one-shot boot restoration so later CLEAR/CALIBRATE
                 * never silently resurrects an invalidated electrical zero. */
                persistent_calibration_usable = false;
                if (!Foc_SetElectricalZero(&motor, status.electrical_zero_rad)) {
                    trip(APP_FAULT_CONFIG); return;
                }
                status.zero_valid = true;
            }
        }
    }
}

static void check_alignment_completion(void)
{
    const uint32_t now_ms = Board_Millis();
    const uint32_t elapsed = now_ms - alignment_started_ms;
    const float current_tolerance = fmaxf(0.02f, MOTOR_ALIGN_CURRENT_A * 0.2f);
    if (!alignment_active || elapsed >= MOTOR_ALIGN_TIMEOUT_MS) {
        trip(APP_FAULT_ALIGNMENT); return;
    }
    if (elapsed < MOTOR_ALIGN_DURATION_MS - MOTOR_ALIGN_SETTLE_MS) return;
    /* A stationary encoder alone is not proof of alignment: disconnected
     * windings or an insufficient voltage cap must not create a valid zero. */
    if (fabsf(status.foc.id_reference_a - MOTOR_ALIGN_CURRENT_A) > 0.001f ||
        fabsf(status.foc.id_a - MOTOR_ALIGN_CURRENT_A) > current_tolerance ||
        fabsf(status.foc.iq_a) > current_tolerance) {
        alignment_check_started = false;
        return;
    }
    if (!alignment_check_started) {
        alignment_check_started = true;
        alignment_check_started_ms = now_ms;
        alignment_check_angle = encoder.angle;
    }
    if (fabsf(angle_delta(encoder.angle, alignment_check_angle)) > 0.04f) {
        trip(APP_FAULT_ALIGNMENT); return;
    }
    if (elapsed >= MOTOR_ALIGN_DURATION_MS &&
        (uint32_t)(now_ms - alignment_check_started_ms) >= MOTOR_ALIGN_SETTLE_MS) {
        if (!Foc_SetElectricalZero(&motor, (float)MOTOR_POLE_PAIRS * encoder.angle)) {
            trip(FOC_FAULT_COMMAND); return;
        }
        Foc_Stop(&motor); Board_SetDriverEnabled(false);
        alignment_active = false; alignment_check_started = false;
        status.control_source = APP_SOURCE_NONE;
        status.zero_valid = true;
        status.electrical_zero_rad = motor.electrical_zero_rad;
        /* Publish a stopped/neutral output in the same ADC callback. */
        (void)Foc_Step(&motor, NULL, &status.foc);
    }
}

#if MOTOR_FAULT_DIAGNOSTICS
static void app_adc_sample_impl(uint16_t u, uint16_t w);
void App_OnAdcSample(uint16_t u, uint16_t w)
{
    const uint32_t now=Board_Micros32(), age=now-encoder.time_us;
    const uint32_t flags=(encoder.valid && age<=MOTOR_ENCODER_TIMEOUT_US?APP_FD_SENSOR_VALID:0u) |
        (status.offset_ready?APP_FD_OFFSET_READY:0u) | (status.sense_confirmed?APP_FD_SENSE_CONFIRMED:0u) |
        (Board_DriverEnabled()?APP_FD_DRIVER_ENABLED_AT_SAMPLE:0u);
    AppFaultDiag_Begin(sample_count+1u,now,u,w,&motor,&status.foc,
        status.offset_u,status.offset_w,current_scale_u,current_scale_w,flags,
        encoder.angle,encoder.velocity,age);
    app_adc_sample_impl(u,w);
    AppFaultDiag_End();
}
static void app_adc_sample_impl(uint16_t u, uint16_t w)
#else
void App_OnAdcSample(uint16_t u, uint16_t w)
#endif
{
    const uint32_t started = Board_CycleCount();
    FocInput in;
    uint32_t age, cycles;
    ++sample_count;
    status.raw_u = u; status.raw_w = w;
    if (carrier_fault && (status.faults & carrier_fault) != carrier_fault) trip(carrier_fault);
    if (pending_can_fault) { pending_can_fault = false; trip(APP_FAULT_CAN); }
    if (Board_FaultFlags() != 0u) trip(APP_FAULT_BOARD);
    collect_offset(u, w);
    /* Check ADC saturation and phase overcurrent on EVERY synchronized ADC sample. */
    if (status.sense_confirmed) {
        in.ia_a = ((float)u - status.offset_u) * current_scale_u;
        in.ic_a = ((float)w - status.offset_w) * current_scale_w;
    } else {
        /* An unknown shunt/gain has no amperes conversion. Avoid software
         * floating-point work on every ADC sample in voltage-only bring-up. */
        in.ia_a = 0.0f;
        in.ic_a = 0.0f;
    }
#if MOTOR_FAULT_DIAGNOSTICS
    AppFaultDiag_Input(in.ia_a,in.ic_a,status.offset_u,status.offset_w);
#endif
    if (Board_DriverEnabled() && status.sense_confirmed) {
        if (u < MOTOR_ADC_RAIL_MARGIN_COUNTS || w < MOTOR_ADC_RAIL_MARGIN_COUNTS ||
            u > 4095u - MOTOR_ADC_RAIL_MARGIN_COUNTS ||
            w > 4095u - MOTOR_ADC_RAIL_MARGIN_COUNTS) trip(APP_FAULT_ADC_RAIL);
        if (fabsf(in.ia_a) > MOTOR_OVERCURRENT_TRIP_A ||
            fabsf(in.ic_a) > MOTOR_OVERCURRENT_TRIP_A ||
            fabsf(in.ia_a + in.ic_a) > MOTOR_OVERCURRENT_TRIP_A) trip(FOC_FAULT_OVERCURRENT);
    }
    if (++fast_divider < (MOTOR_ADC_HZ / MOTOR_CONTROL_HZ)) return;
    fast_divider = 0u;
    age = Board_Micros32() - encoder.time_us;
    status.sensor_valid = encoder.valid && age <= MOTOR_ENCODER_TIMEOUT_US;
    in.sensor_valid = status.sensor_valid;
    in.mechanical_velocity_rad_s = status.sensor_valid ? encoder.velocity : 0.0f;
    in.mechanical_angle_rad = status.sensor_valid ? Foc_WrapAngle(encoder.predicted +
        encoder.velocity * ((float)age * 0.000001f)) : 0.0f;
#if MOTOR_FAULT_DIAGNOSTICS
    /* Keep the last encoder observation even when the controller input is
     * invalidated to zero; age+valid explain why the fault was raised. */
    AppFaultDiag_Encoder(encoder.angle,encoder.velocity,age,in.sensor_valid);
#endif
    status.angle_rad = encoder.angle; status.velocity_rad_s = encoder.velocity;
    if (command_pending) {
        const Command next = command;
        command_pending = false;
        if (group_running && motion_command(next.kind))
            status.last_result = APP_RESULT_NEED_STOP;
        else
            status.last_result = execute_command(&next);
        if (status.last_result==APP_RESULT_OK) {
            if (motion_command(next.kind) ||
                (next.source==APP_SOURCE_LOCAL && next.kind!=APP_CMD_PARAM_READ))
                App_GroupRevoke();
            else if (next.kind==APP_CMD_PARAM_WRITE) {
                /* H7 may lower voltage under STOP after its handshake. Drop
                 * queued targets, keep the already-authorized stopped epoch. */
                group_slot.valid=group_slot.echo=0;
            }
        }
        group_limit_ma=round_i32(motor.config.iq_limit_a*1000);
        if (next.source == APP_SOURCE_CAN) {
            if (next.kind == APP_CMD_PARAM_READ || next.kind == APP_CMD_PARAM_WRITE) {
                const unsigned id = next.auxiliary >= 1.0f && next.auxiliary <= (float)APP_PARAM_COUNT ?
                    (unsigned)next.auxiliary : 0u;
                status.can_parameter_value = 0.0f;
                (void)FocParameters_Read(&motor.config,id,&status.can_parameter_value);
            }
            status.can_completed_tag = next.request_tag;
            status.can_result = status.last_result;
        }
    }
    if (status.faults != 0u) return;
    /* Only first ownership needs the normal direction/zero/offset gates.
     * Further updates are consumed at the next carrier interrupt. */
    if (group_slot.valid && group_slot.armed && group_slot.epoch==status.can_session_epoch) {
        if (!group_running) {
            const Command start = {
                .kind = APP_CMD_CURRENT, .value = (float)group_slot.ma / 1000.0f,
                .source = APP_SOURCE_CAN, .received_ms = group_slot.received_ms
            };
            if (execute_command(&start)==APP_RESULT_OK) group_running=true;
            else App_GroupRevoke();
        }
        if (group_running) last_command_ms=group_slot.received_ms;
    }
    if ((motor.mode == FOC_MODE_CURRENT || motor.mode == FOC_MODE_SPEED ||
         motor.mode == FOC_MODE_ALIGNMENT) && !status.sensor_valid) {
        trip(APP_FAULT_ENCODER); return;
    }
#if MOTOR_OPEN_AUTOTEST_CONTINUOUS
    /* Spin build: open loop keeps running until an explicit STOP or a fault. */
    const bool continuous_open_loop = (motor.mode == FOC_MODE_OPEN_LOOP);
#else
    const bool continuous_open_loop = false;
#endif
    if ((motor.mode == FOC_MODE_OPEN_LOOP || motor.mode == FOC_MODE_CURRENT ||
         motor.mode == FOC_MODE_SPEED ||
         (motor.mode == FOC_MODE_ALIGNMENT && status.control_source == APP_SOURCE_CAN)) &&
        !continuous_open_loop &&
        (uint32_t)(Board_Millis() - last_command_ms) >= active_timeout_ms) {
        regulating=false; App_GroupRevoke();
        Foc_Stop(&motor); Board_SetDriverEnabled(false);
        if (status.control_source == APP_SOURCE_CAN) ++status.can_session_epoch;
        if (alignment_active) status.zero_valid = false;
        alignment_active = false; alignment_check_started = false;
        status.control_source = APP_SOURCE_NONE;
        status.command_timed_out = true;
    }
    if (motor.mode==FOC_MODE_CURRENT || motor.mode==FOC_MODE_SPEED) {
        if (!carrier_publish(&in)) { trip(carrier_fault ? carrier_fault : APP_FAULT_CONFIG); return; }
        AppFaultDiag_FocComplete(&status.foc);
    } else {
        regulating=false;
        /* ALIGN still runs at 2 kHz. Do not reuse 20 kHz PI gains here. */
        const float kp=motor.config.current_kp_v_per_a, ki=motor.config.current_ki_v_per_a_s;
        if (motor.mode==FOC_MODE_ALIGNMENT) {
            if (kp>1.0f) motor.config.current_kp_v_per_a=1.0f;
            if (ki>1000.0f) motor.config.current_ki_v_per_a_s=1000.0f;
        }
        const bool ok=Foc_Step(&motor, &in, &status.foc);
        motor.config.current_kp_v_per_a=kp;
        motor.config.current_ki_v_per_a_s=ki;
        if (!ok) {
            trip(status.foc.fault); return;
        }
        if (motor.mode == FOC_MODE_ALIGNMENT) {
            check_alignment_completion();
            if (status.faults != 0u) return;
        }
        AppFaultDiag_FocComplete(&status.foc);
#if MOTOR_OUTPUT_DISABLED
        /* Output disabled for bring-up: hold the driver off and PWM neutral. */
        Board_SetDriverEnabled(false);
        Board_SetPwm(0.45f, 0.45f, 0.45f);
#else
        if (status.foc.pwm_enabled && status.offset_ready) {
            Board_SetPwm(status.foc.duty[0], status.foc.duty[1], status.foc.duty[2]);
            const uint32_t key=Board_EnterCritical();
            if (!carrier_fault && !pending_can_fault) Board_SetDriverEnabled(true);
            Board_ExitCritical(key);
        } else {
            Board_SetDriverEnabled(false);
            Board_SetPwm(0.45f, 0.45f, 0.45f);
        }
#endif
    }
#if MOTOR_CONTROL_TRACE
    AppTrace_Record(sample_count, u, w, &status.foc,
                    in.mechanical_angle_rad, in.mechanical_velocity_rad_s);
#endif
    cycles = Board_CycleCount() - started;
    if (cycles > status.max_isr_cycles) status.max_isr_cycles = cycles;
#if !MOTOR_ADC_OVERRUN_TOLERANT
    if (cycles >= MOTOR_CPU_HZ / MOTOR_ADC_HZ) trip(APP_FAULT_OVERRUN);
#endif
}

static void poll_encoder(uint32_t now)
{
    float raw;
    Encoder next, previous;
    uint32_t mask, dt;
    int8_t direction;
    float speed_filter_hz;
    if ((int32_t)(now - next_encoder_us) < 0) return;
#if MOTOR_FAULT_DIAGNOSTICS
    diagnostic_poll_lateness=now-next_encoder_us;
    const uint32_t diagnostic_started=Board_CycleCount();
    ++diagnostic_read_count;
#endif
    const uint32_t elapsed_slots = (now - next_encoder_us) / MOTOR_ENCODER_PERIOD_US + 1u;
    next_encoder_us += elapsed_slots * MOTOR_ENCODER_PERIOD_US;
    g_bench_encoder_missed_slots += elapsed_slots - 1u;
    mask = Board_EnterCritical();
    previous = encoder; direction = status.sensor_direction;
    speed_filter_hz = motor.config.speed_filter_hz;
    Board_ExitCritical(mask);
    next = previous;
    next.slot += elapsed_slots;
    const BoardEncoderStatus read_status = Board_ReadEncoder(&raw);
    if (read_status == BOARD_ENCODER_OK && isfinite(raw)) {
        /* Timestamp belongs to this angle observation, not the delayed return
         * from I2C. Age still includes the full data/STOP transfer time. */
        next.time_us = Board_EncoderSampleMicros();
        next.raw12 = Board_EncoderRaw12();
        next.angle = Foc_WrapAngle(raw * (float)direction);
        dt = next.time_us - previous.time_us;
        next.velocity = 0.0f;
        next.valid = (uint32_t)(Board_Micros32()-next.time_us) <= MOTOR_ENCODER_TIMEOUT_US &&
                     (!previous.valid || dt > 0u);
        if (next.valid && previous.valid && dt > 0u && dt <= MOTOR_ENCODER_TIMEOUT_US) {
            const float seconds = (float)dt * 0.000001f;
            const float measured = angle_delta(next.angle, previous.angle) / seconds;
            /* Wheel profile admits higher mechanical speed; joint profile retains
             * its existing sanity bound. This is not a speed command limit. */
            if (fabsf(measured) > (MOTOR_MODEL == 2808 ? 300.0f : 200.0f)) next.valid = false;
        }
        if (!previous.valid || dt > MOTOR_ENCODER_TIMEOUT_US) EncoderSpeed_Reset(&encoder_speed);
        if (next.valid) {
            next.velocity = EncoderSpeed_Push(&encoder_speed, next.raw12, next.time_us, direction,
                                              speed_filter_hz);
            next.predicted=encoder_speed.angle;
        }
    } else if (read_status == BOARD_ENCODER_BUSY && previous.valid &&
               (uint32_t)(now - previous.time_us) <= MOTOR_ENCODER_TIMEOUT_US) {
        /* Transfer still in flight within the 5 ms validity window: retain the
         * previous valid sample so App_OnAdcSample enforces the true timeout. */
        next.valid = true;
    } else next.valid = false;
#if MOTOR_FAULT_DIAGNOSTICS
    diagnostic_read_duration=(uint32_t)(Board_CycleCount()-diagnostic_started)/(BOARD_CORE_HZ/1000000u);
    if(!next.valid)++diagnostic_read_failures;
#endif
    mask = Board_EnterCritical();
    if (status.sensor_direction == direction) encoder = next;
    else { encoder.slot = next.slot; encoder.valid = false; }
    /* The next read can complete before PendSV sees this error. Drop EN and
     * retain the fault when a read reports an error during closed-loop drive. */
    if (read_status != BOARD_ENCODER_OK && read_status != BOARD_ENCODER_BUSY &&
        (motor.mode == FOC_MODE_CURRENT || motor.mode == FOC_MODE_SPEED ||
         motor.mode == FOC_MODE_ALIGNMENT)) {
        carrier_stop(APP_FAULT_ENCODER);
    }
    if (encoder.valid) {
#if defined(MOTOR_ENCODER_I2C_DIAGNOSTICS) && MOTOR_ENCODER_I2C_DIAGNOSTICS
        if (g_bench_encoder_valid != 0u) {
            const uint32_t gap = encoder.time_us - encoder_last_valid_us;
            if (gap > g_bench_encoder_max_gap_us) g_bench_encoder_max_gap_us = gap;
            if (gap > 1500u) ++g_bench_encoder_gap_over_1500;
        }
        encoder_last_valid_us = encoder.time_us;
#endif
        ++g_bench_encoder_valid;
    } else ++g_bench_encoder_invalid;
    Board_ExitCritical(mask);
}

void App_Poll(void)
{
    static uint32_t last_feed_samples, button_change_ms;
    static bool button_raw, button_stable;
    const uint32_t now_ms = Board_Millis();
    const bool pressed = Board_ButtonPressed();
    {
        const uint32_t mask = Board_EnterCritical();
        const uint32_t alignment_now_ms = Board_Millis();
        /* Independent foreground deadline also removes drive if ADC callbacks
         * stop before the alignment controller can complete its own checks. */
        if (motor.mode == FOC_MODE_ALIGNMENT && alignment_active &&
            (uint32_t)(alignment_now_ms - alignment_started_ms) >= MOTOR_ALIGN_TIMEOUT_MS) {
            trip(APP_FAULT_ALIGNMENT);
        }
        Board_ExitCritical(mask);
    }
    poll_encoder(Board_Micros32());
#if MOTOR_BOOT_AUTO_ALIGN
    {
        bool start_alignment = false;
        const uint32_t mask = Board_EnterCritical();
        if (boot_align_pending) {
            const uint32_t elapsed = now_ms - boot_align_started_ms;
            if (elapsed >= MOTOR_BOOT_ALIGN_START_TIMEOUT_MS) {
                /* Consume the one-shot.  A missing encoder/ADC must not cause
                 * an unexpected start minutes later after a wiring repair. */
                boot_align_pending = false;
            } else if (status.offset_ready && status.sensor_valid &&
                       status.faults == 0u && Board_FaultFlags() == 0u &&
                       motor.mode == FOC_MODE_STOP &&
                       status.control_source == APP_SOURCE_NONE &&
                       !command_pending) {
                boot_align_pending = false;
                start_alignment = true;
            }
        }
        Board_ExitCritical(mask);
        if (start_alignment) {
            /* Reuse the same checked command path as manual/CAN alignment.
             * Completion stores the electrical zero in RAM, disables EN and
             * returns to STOP; it never writes Flash or starts torque mode. */
            (void)App_Submit(APP_CMD_ALIGN, 0.0f, 0.0f);
        }
    }
#endif
    if (pressed != button_raw) { button_raw = pressed; button_change_ms = now_ms; }
    if (button_stable != button_raw && (uint32_t)(now_ms - button_change_ms) >= 30u) {
        button_stable = button_raw;
        if (button_stable) {
            if (Board_DriverEnabled()) (void)App_Submit(APP_CMD_STOP, 0.0f, 0.0f);
            else (void)App_Submit(APP_CMD_OPEN, APP_DEFAULT_OPEN_VELOCITY_RAD_S,
                                 APP_DEFAULT_OPEN_VOLTAGE_V);
        }
    }
#if MOTOR_OPEN_AUTOTEST
    if (open_autotest_pending &&
        (uint32_t)(now_ms - open_autotest_started_ms) >= MOTOR_OPEN_AUTOTEST_DELAY_MS) {
        const uint32_t mask = Board_EnterCritical();
        if (open_autotest_pending) {
            /* Consume the attempt even when a prerequisite is missing.
             * CLEAR, later calibration, timeout and idle cannot re-arm it. */
            open_autotest_pending = false;
            if (status.offset_ready && status.faults == 0u && Board_FaultFlags() == 0u &&
                motor.mode == FOC_MODE_STOP && status.control_source == APP_SOURCE_NONE &&
                !command_pending) {
                (void)App_Submit(APP_CMD_OPEN, APP_DEFAULT_OPEN_VELOCITY_RAD_S,
                                 APP_DEFAULT_OPEN_VOLTAGE_V);
            }
        }
        Board_ExitCritical(mask);
    }
#endif
    Board_SetLed(status.faults != 0u ? ((now_ms / 100u) & 1u) != 0u :
                 (Board_DriverEnabled() || ((now_ms / 500u) & 1u) != 0u));
    if (sample_count != last_feed_samples) {
        last_feed_samples = sample_count;
        Board_FeedWatchdog();
    }
}

bool App_CanReinitializeCan(void)
{
    const uint32_t mask = Board_EnterCritical();
    bool allowed = (motor.mode == FOC_MODE_STOP || motor.mode == FOC_MODE_FAULT) &&
        !Board_DriverEnabled() && !command_pending && !pending_can_fault &&
        status.control_source == APP_SOURCE_NONE;
#if MOTOR_OPEN_AUTOTEST
    allowed = allowed && !open_autotest_pending;
#endif
#if MOTOR_BOOT_AUTO_ALIGN
    allowed = allowed && !boot_align_pending;
#endif
    Board_ExitCritical(mask);
    return allowed;
}

void App_GetStatus(AppStatus *destination)
{
    const uint32_t mask = Board_EnterCritical();
    const bool live = regulating && Board_DriverEnabled();
    const float iq = fast_i.iq;
    if (destination != 0) {
        *destination = status;
        destination->group_echo=group_slot.echo;
        destination->encoder_raw12 = encoder.raw12;
        destination->encoder_slot = encoder.slot;
        destination->encoder_sample_valid = encoder.valid;
        destination->adc_samples = sample_count;
        destination->board_faults = Board_FaultFlags();
        destination->driver_enabled = Board_DriverEnabled();
        /* The CAN poll takes this snapshot frequently. Copy the catalog fields
         * directly so ADC is masked only for a fixed set of loads/stores. */
#define FOC_PARAMETER(symbol,id,field,default_macro,minimum,maximum,invalidates_zero) \
        destination->parameters[(id) - 1u] = motor.config.field;
#include "parameter_catalog.def"
#undef FOC_PARAMETER
    }
    Board_ExitCritical(mask);
    if (destination && live) destination->foc.iq_a = iq;
}

const char *App_ModeName(FocMode mode)
{
    switch (mode) {
    case FOC_MODE_STOP: return "STOP";
    case FOC_MODE_OPEN_LOOP: return "OPEN";
    case FOC_MODE_ALIGNMENT: return "ALIGN";
    case FOC_MODE_CURRENT: return "CURRENT";
    case FOC_MODE_SPEED: return "SPEED";
    default: return "FAULT";
    }
}

const char *App_ResultName(AppResult result)
{
    switch (result) {
    case APP_RESULT_OK: return "OK";
    case APP_RESULT_PENDING: return "QUEUED";
    case APP_RESULT_BUSY: return "BUSY: retry";
    case APP_RESULT_FAULT: return "FAULT: stop, inspect status, then clear";
    case APP_RESULT_CALIBRATING: return "WAIT: offset calibration";
    case APP_RESULT_NEED_STOP: return "STOP_REQUIRED";
    case APP_RESULT_SENSE_UNKNOWN: return "SENSE_UNKNOWN: configure shunts/gain/polarity";
    case APP_RESULT_NEED_DIRECTION: return "DIRECTION_REQUIRED: verify open-loop direction, then dir +/-1";
    case APP_RESULT_NEED_ZERO: return "ZERO_REQUIRED: run align";
    case APP_RESULT_SENSOR: return "ENCODER_INVALID: check AS5600 magnet/bus";
    case APP_RESULT_CANCELLED: return "CANCELLED_BY_STOP";
    case APP_RESULT_CONTROL_OWNED: return "CONTROL_OWNED: stop current controller first";
    case APP_RESULT_STALE: return "STALE_CAN_COMMAND";
    default: return "RANGE_OR_SYNTAX";
    }
}
