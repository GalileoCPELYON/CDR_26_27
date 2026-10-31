/*
 * Bench console on USART1 (J4, 115200 8N1). Parses one line into a command;
 * the application executes it. Motion commands carry a lease so a motor never
 * keeps turning after the operator walks away or the cable drops.
 *
 *   help                      list the commands
 *   status                    pose, battery, encoders, motors
 *   selftest                  run the self-test again and print it
 *   en <l|r|all> <0|1>        enable or disable the SERVO42D
 *   spd <l|r|all> <rpm> [acc] speed command, valid for the lease time
 *   stop                      ramp every motor to 0
 *   lease <ms>                lease length for spd and motions (100..10000, default 2000)
 *   goto <x> <y> <deg>        three-phase move to a table pose (m, m, degrees)
 *   rot <deg>                 relative rotation
 *   tr <m>                    straight translation, negative = backwards
 *   pose <x> <y> <deg>        declare the current table pose
 *   zero                      declare pose (0, 0, 0)
 *   alive                     renew an active lease, silently (dead-man of a
 *                             bench tool that keeps a motion going)
 *   cal                       recalibrate the gyro bias (robot at rest)
 */
#ifndef CORE_CLI_H
#define CORE_CLI_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    CLI_NONE = 0,  /* empty line */
    CLI_ERROR,     /* unknown command or bad arguments; see error text */
    CLI_HELP,
    CLI_STATUS,
    CLI_SELFTEST,
    CLI_ENABLE,
    CLI_SPEED,
    CLI_STOP,
    CLI_LEASE,
    CLI_ZERO,
    CLI_CALIBRATE,
    CLI_GOTO,
    CLI_ROTATE,
    CLI_TRANSLATE,
    CLI_POSE,
    CLI_ALIVE,
} cli_kind_t;

#define CLI_MOTOR_LEFT 0x1u
#define CLI_MOTOR_RIGHT 0x2u

typedef struct {
    cli_kind_t kind;
    uint8_t motors;  /* CLI_MOTOR_* mask */
    int32_t value;   /* enable flag, rpm or lease ms */
    uint8_t acc;
    float arg[3];    /* goto/pose: x m, y m, theta deg; rot: deg; tr: m */
    const char *error;
} cli_command_t;

cli_command_t cli_parse(const char *line);

/* Accumulates received bytes; returns a complete line (without CR/LF) or
 * NULL. Lines longer than the buffer are discarded. */
typedef struct {
    char buf[64];
    size_t len;
    int overflow;
} cli_line_t;

const char *cli_feed(cli_line_t *l, char c);

extern const char cli_help_text[];

#endif
