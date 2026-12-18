#ifndef GIMBAL_MOTOR_PROFILE_H
#define GIMBAL_MOTOR_PROFILE_H

/* GCC: build.ps1 -Motor 2808 / -Motor 4015.
 * These profiles identify the two motors used on this bench; a model number
 * alone does not guarantee the pole count of another manufacturer's motor.
 */
#define MOTOR_MODEL_2808 2808
#define MOTOR_MODEL_4015 4015
#ifndef MOTOR_MODEL
#define MOTOR_MODEL MOTOR_MODEL_2808
#endif

/* Peak requests are distinct from the non-writable phase trip. */
#ifndef MOTOR_DECOUPLE
#define MOTOR_DECOUPLE 0
#endif
#ifndef MOTOR_IQ_SLEW_A_PER_S
#define MOTOR_IQ_SLEW_A_PER_S 0.0f
#endif
#if MOTOR_MODEL == MOTOR_MODEL_2808
#define MOTOR_MODEL_NAME "2808"
#define MOTOR_POLE_PAIRS 7u
#ifndef MOTOR_PHASE_R_OHM
/* 2808 measured line-to-line 9 ohm. Use the confirmed per-phase
 * equivalent 4.5 ohm exactly once for the dq plant and current PI. */
#define MOTOR_PHASE_R_OHM 4.5f
#endif
#ifndef MOTOR_PHASE_L_H
#define MOTOR_PHASE_L_H 0.0017f
#endif
#ifndef MOTOR_CURRENT_BANDWIDTH_HZ
#define MOTOR_CURRENT_BANDWIDTH_HZ 400.0f
#endif
#define MOTOR_IQ_REQUEST_MAX_MA 2500u
#define MOTOR_THERMAL_CONT_MA   1200
#define MOTOR_THERMAL_PEAK_MA   2500
#define MOTOR_THERMAL_PEAK_S    3u
#define MOTOR_VOLTAGE_LIMIT_MAX_V 7.2f
#ifndef MOTOR_VOLTAGE_LIMIT_V
/*20kHz,0..89%:physical vector cap7.19378V at14V.
 * Requested7.2V remains subject to the physical PWM span. */
#define MOTOR_VOLTAGE_LIMIT_V 7.2f
#endif
#ifndef MOTOR_CURRENT_LIMIT_A
#define MOTOR_CURRENT_LIMIT_A 2.5f
#endif
#elif MOTOR_MODEL == MOTOR_MODEL_4015
#define MOTOR_MODEL_NAME "4015"
#define MOTOR_POLE_PAIRS 11u
#define MOTOR_IQ_REQUEST_MAX_MA 2300u
#define MOTOR_THERMAL_CONT_MA   1608
#define MOTOR_THERMAL_PEAK_MA   2300
#define MOTOR_THERMAL_PEAK_S    2u
/* 4015 delta-wound: R_LL=3.6 ohm (R_delta=5.4 ohm) -> Y-equivalent 1.8 ohm;
 * L_delta=1.3 mH -> Y-equivalent L_delta/3 = 0.4333 mH (L/R=0.241 ms). */
#ifndef MOTOR_PHASE_L_H
#define MOTOR_PHASE_L_H 0.0004333f
#endif
#ifndef MOTOR_PHASE_R_OHM
#define MOTOR_PHASE_R_OHM 1.8f
#endif
#ifndef MOTOR_CURRENT_BANDWIDTH_HZ
#define MOTOR_CURRENT_BANDWIDTH_HZ 400.0f
#endif
#define MOTOR_VOLTAGE_LIMIT_MAX_V 7.2f
#ifndef MOTOR_VOLTAGE_LIMIT_V
#define MOTOR_VOLTAGE_LIMIT_V 7.2f
#endif
#ifndef MOTOR_CURRENT_LIMIT_A
#define MOTOR_CURRENT_LIMIT_A 2.3f
#endif
#else
#error Unsupported MOTOR_MODEL: select 2808 or 4015
#endif

/* Request encoding/parameter ceiling only, not a measured current capability.
 * Keep the independent fixed phase-current trip in motor_setup.h unchanged.
 * A request above the trip can saturate in voltage or trigger a real fault;
 * it is never silently reduced to the phase-protection threshold. */
#ifndef MOTOR_CURRENT_KP
#define MOTOR_CURRENT_KP ((MOTOR_PHASE_L_H > 0 && MOTOR_PHASE_R_OHM > 0) ? (6.283185307f * MOTOR_CURRENT_BANDWIDTH_HZ * MOTOR_PHASE_L_H) : 1.0f)
#endif
#ifndef MOTOR_CURRENT_KI
#define MOTOR_CURRENT_KI ((MOTOR_PHASE_L_H > 0 && MOTOR_PHASE_R_OHM > 0) ? (6.283185307f * MOTOR_CURRENT_BANDWIDTH_HZ * MOTOR_PHASE_R_OHM) : 1000.0f)
#endif
#define MOTOR_IQ_REQUEST_MAX_A ((float)MOTOR_IQ_REQUEST_MAX_MA / 1000.0f)

/* Direction still depends on phase wiring and encoder mounting.  This board's
 * verified U/V/W and AS5600 mounting use +1 for both profiles; override
 * MOTOR_SENSOR_DIRECTION_DEFAULT at build time if the wiring is changed. */
#endif
