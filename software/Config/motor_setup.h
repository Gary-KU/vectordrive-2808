#ifndef GIMBAL_MOTOR_SETUP_H
#define GIMBAL_MOTOR_SETUP_H

#include "board_config.h"
#include "motor_profile.h"

/* Board/motor setup and fixed safeguards, not the nine CAN tuning parameters. */
#define MOTOR_OPEN_TEST_VOLTAGE_V        0.8f
#define MOTOR_OPEN_TEST_ELECTRICAL_RAD_S  20.0f
#ifndef MOTOR_ALIGN_VOLTAGE_V
#define MOTOR_ALIGN_VOLTAGE_V            3.0f
#endif
#define MOTOR_ALIGN_DURATION_MS          4000u

/* Production startup calibration.  After a true power-on reset the driver
 * first finishes zero-current ADC calibration, then applies the normal ALIGN
 * vector once and returns to STOP.  Software/watchdog resets never re-arm it.
 * Any explicit local/CAN request cancels a still-pending startup alignment. */
#ifndef MOTOR_BOOT_AUTO_ALIGN
#define MOTOR_BOOT_AUTO_ALIGN            1
#endif
#ifndef MOTOR_SENSOR_DIRECTION_DEFAULT
#define MOTOR_SENSOR_DIRECTION_DEFAULT   1
#endif
#ifndef MOTOR_BOOT_ALIGN_START_TIMEOUT_MS
#define MOTOR_BOOT_ALIGN_START_TIMEOUT_MS 2000u
#endif

#if MOTOR_SENSOR_DIRECTION_DEFAULT != 1 && MOTOR_SENSOR_DIRECTION_DEFAULT != -1
#error MOTOR_SENSOR_DIRECTION_DEFAULT must be +1 or -1
#endif
#if MOTOR_BOOT_ALIGN_START_TIMEOUT_MS < 1000u
#error Startup alignment timeout must leave time for ADC offset calibration
#endif

/* Fixed phase-current protection; never writable through the parameter API. */
#ifndef MOTOR_OVERCURRENT_TRIP_A
#if MOTOR_MODEL == MOTOR_MODEL_2808
#define MOTOR_OVERCURRENT_TRIP_A         2.0f
#else
#define MOTOR_OVERCURRENT_TRIP_A         2.2f
#endif
#endif
/* Speed estimation in the 1 kHz foreground encoder loop:
 * Default: 1st-order LPF at 25 Hz (tau = 1/(2*pi*25) = 6.37 ms, ~6.87 ms total
 * group delay including 0.5 ms 1 kHz difference delay) — lower lag than a
 * 2nd-order critically damped PLL at 200 rad/s (2/200 = 10.0 ms group delay).
 * Set MOTOR_SPEED_USE_PLL=1 to select the 2nd-order PLL (default 314 rad/s,
 * 2/314 = 6.37 ms group delay, -40 dB/dec HF rolloff). */
#ifndef MOTOR_SPEED_USE_PLL
#define MOTOR_SPEED_USE_PLL              0
#endif
#ifndef MOTOR_SPEED_FILTER_TAU_S
#define MOTOR_SPEED_FILTER_TAU_S         0.0063662f /* 25 Hz 1st-order LPF */
#endif
#ifndef MOTOR_SPEED_PLL_BW_RAD_S
#define MOTOR_SPEED_PLL_BW_RAD_S         314.0f
#endif
#define MOTOR_ENCODER_PERIOD_US          1000u
#define MOTOR_ENCODER_TIMEOUT_US         5000u

/* Wheel-only (2808) 1 kHz foreground momentum Disturbance Observer (DOB) in Iq
 * units [A]. Cancels lumped static friction & cogging locally with zero CAN
 * latency and zero ISR overhead. Disabled by default on 4015 hip joints. */
#ifndef MOTOR_WHEEL_DOB_ENABLE
#if MOTOR_MODEL == MOTOR_MODEL_2808
#define MOTOR_WHEEL_DOB_ENABLE           1
#else
#define MOTOR_WHEEL_DOB_ENABLE           0
#endif
#endif
#ifndef MOTOR_WHEEL_DOB_BW_RAD_S
#define MOTOR_WHEEL_DOB_BW_RAD_S         40.0f
#endif
#ifndef MOTOR_WHEEL_DOB_INERTIA_A_S2_RAD
#define MOTOR_WHEEL_DOB_INERTIA_A_S2_RAD 0.0133f
#endif
#ifndef MOTOR_WHEEL_DOB_LIMIT_A
#define MOTOR_WHEEL_DOB_LIMIT_A          0.18f
#endif
#ifndef MOTOR_WHEEL_DOB_GAIN
#define MOTOR_WHEEL_DOB_GAIN             0.85f
#endif

#define MOTOR_CPU_HZ                     BOARD_CORE_HZ
#define MOTOR_PWM_HZ                     BOARD_PWM_HZ
#define MOTOR_ADC_HZ                     BOARD_ADC_HZ
#define MOTOR_CONTROL_HZ                 2000u
#define MOTOR_SPEED_LOOP_DIVIDER         2u
#define MOTOR_PWM_DUTY_MIN               BOARD_PWM_MIN_DUTY
#define MOTOR_PWM_DUTY_MAX               BOARD_PWM_MAX_DUTY
#ifndef MOTOR_COMMAND_TIMEOUT_MS
#define MOTOR_COMMAND_TIMEOUT_MS         2000u
#endif
/* Refresh local open/iq/speed commands at <2 s intervals. CAN has its own 100 ms deadline. */

#if MOTOR_CONTROL_HZ > MOTOR_ADC_HZ || MOTOR_ADC_HZ % MOTOR_CONTROL_HZ != 0
#error Control rate must divide the ADC sampling rate exactly
#endif
#if MOTOR_CONTROL_HZ % MOTOR_SPEED_LOOP_DIVIDER != 0
#error Speed loop divider must divide the control rate exactly
#endif

#endif
