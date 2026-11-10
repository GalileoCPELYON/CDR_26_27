/*
 * What only the actuator board knows of its mechanisms: the robot-wide
 * strokes and speeds come from robot.yaml (robot_params.h), these do not
 * concern the Pi. HYPOTHESIS: every value marked so is to measure on the
 * mechanism or the bench before the match.
 */
#ifndef CORE_BOARD_CONFIG_H
#define CORE_BOARD_CONFIG_H

/* Lift: stepper ST4118M1206-A (200 full steps a turn) on the TMC2209 at 16
 * microsteps, GT2 belt on a 20-tooth pulley: 40 mm a turn. HYPOTHESIS: the
 * pulley of ascenseur_transmission. */
#define LIFT_FULL_STEPS_PER_TURN 200
#define LIFT_MICROSTEPS 16
#define LIFT_METRES_PER_TURN 0.040f
#define LIFT_STEPS_PER_M ((float)(LIFT_FULL_STEPS_PER_TURN * LIFT_MICROSTEPS) / LIFT_METRES_PER_TURN)
/* HYPOTHESIS: acceleration the carriage and a held stack follow without
 * losing steps. */
#define LIFT_ACCELERATION 0.5f      /* m/s^2 */
#define LIFT_HOMING_SPEED 0.02f     /* m/s, down onto the switch */
#define LIFT_BACKOFF 0.003f         /* m, up off a switch pressed when homing starts */
#define LIFT_BACKOFF_MAX 0.010f     /* m: still pressed after this, the switch is cut or stuck */
#define LIFT_HOMING_MARGIN 0.015f   /* m, travelled beyond the stroke before giving up */
/* Pressed this far above zero, the lift lost steps: it is homed again. */
#define LIFT_LOST_STEPS 0.003f      /* m */
/* HYPOTHESIS: DIR high drives the carriage up. */
#define LIFT_DIR_UP 1

/* TMC2209 run and hold currents, in 32ths of the current the module's
 * potentiometer sets (I_scale_analog): run at full, hold at half. */
#define TMC_IRUN 31u
#define TMC_IHOLD 16u

/* Plate: AX-12A at its factory settings, ID 1 at 1 Mbit/s. 0 to 300 deg over
 * 0 to 1023. HYPOTHESIS: the position of the horn with the rows lying across,
 * and the way it counts; to set on the robot. */
#define AX12_ID 1u
#define AX12_BAUD 1000000u
#define AX12_ZERO_TICKS 358
#define AX12_DIRECTION 1
#define AX12_RAD_PER_TICK (5.235987756f / 1023.0f)
/* Moving speed unit: 0.111 rpm. */
#define AX12_RAD_S_PER_SPEED_UNIT (0.111f * 6.283185307f / 60.0f)

/* Suction circuits. Pumps start one after the other: six 370 pumps together
 * would trip the 12 V regulator's current limit (Carte_Actionneurs). */
#define PUMP_STAGGER_MS 40u
/* A release opens the vent valve this long, then closes it: the cup is at
 * atmospheric pressure, and the coil does not heat for nothing. HYPOTHESIS. */
#define VENT_MS 500u

/* Supplies: dividers of the board (Carte_Actionneurs, alimentation). */
#define VBAT_DIVIDER 11.0f          /* 100 k / 10 k */
#define V12_DIVIDER 5.7f            /* 47 k / 10 k */
#define VBAT_MIN_V 18.0f            /* below: warning (6S nominal 22.2 V) */
#define VBAT_MAX_V 26.0f
#define VBAT_ABSENT_V 5.0f          /* below: no battery, the probe powers the board */
#define V12_MIN_V 11.4f
#define V12_MAX_V 13.0f

#endif
