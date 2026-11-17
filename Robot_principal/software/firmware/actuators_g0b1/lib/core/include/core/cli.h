/*
 * Bench console of the actuator board (USART3, debug header J2, 115200 8N1).
 * It drives the mechanisms only while no Pi link is open: once the Pi has
 * opened it, the Pi alone commands, as on the motor board (ADR-050).
 */
#ifndef CORE_CLI_H
#define CORE_CLI_H

#include <stddef.h>
#include <stdint.h>

#include "core/vacuum.h"

typedef enum {
    CLI_NONE = 0,  /* empty line */
    CLI_ERROR,     /* see error */
    CLI_HELP,
    CLI_STATUS,
    CLI_SELFTEST,
    CLI_HOME,      /* home the lift, then hold at zero */
    CLI_LIFT,      /* value: mm */
    CLI_PLATE,     /* value: degrees */
    CLI_VACUUM,    /* circuit 0..5, or CLI_ALL_CIRCUITS; mode */
    CLI_STOP,      /* lift and plate hold, pumps off */
} cli_kind_t;

#define CLI_ALL_CIRCUITS 0xFFu

typedef struct {
    cli_kind_t kind;
    float value;
    uint8_t circuit;
    vacuum_mode_t mode;
    const char *error;
} cli_command_t;

cli_command_t cli_parse(const char *line);

typedef struct {
    char buf[64];
    size_t len;
    int overflow;
} cli_line_t;

/* Feed one character; returns the completed line, or NULL. */
const char *cli_feed(cli_line_t *l, char c);

extern const char cli_help_text[];

#endif
