#include "core/cli.h"

#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define MAX_TOKENS 4
#define DEFAULT_ACC 200u

const char cli_help_text[] =
    "help | status | selftest | en <l|r|all> <0|1> | spd <l|r|all> <rpm> [acc]\r\n"
    "stop | lease <ms> | zero | cal | goto <x> <y> <deg> | rot <deg> | tr <m>\r\n"
    "pose <x> <y> <deg> | alive\r\n";

static bool parse_int(const char *s, long lo, long hi, int32_t *out)
{
    char *end;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < lo || v > hi) {
        return false;
    }
    *out = (int32_t)v;
    return true;
}

static bool parse_float(const char *s, float lo, float hi, float *out)
{
    char *end;
    errno = 0;
    float v = strtof(s, &end);
    if (errno != 0 || end == s || *end != '\0' || !(v >= lo && v <= hi)) {
        return false;
    }
    *out = v;
    return true;
}

/* x, y within a table and its surroundings, theta in degrees. */
static bool parse_pose(char **tok, float out[3])
{
    return parse_float(tok[0], -5.0f, 5.0f, &out[0]) && parse_float(tok[1], -5.0f, 5.0f, &out[1]) &&
           parse_float(tok[2], -360.0f, 360.0f, &out[2]);
}

static bool parse_motors(const char *s, uint8_t *mask)
{
    if (strcmp(s, "l") == 0) {
        *mask = CLI_MOTOR_LEFT;
    } else if (strcmp(s, "r") == 0) {
        *mask = CLI_MOTOR_RIGHT;
    } else if (strcmp(s, "all") == 0) {
        *mask = CLI_MOTOR_LEFT | CLI_MOTOR_RIGHT;
    } else {
        return false;
    }
    return true;
}

static cli_command_t error(const char *why)
{
    cli_command_t c = {.kind = CLI_ERROR, .error = why};
    return c;
}

cli_command_t cli_parse(const char *line)
{
    char copy[64];
    const size_t n = strlen(line);
    if (n >= sizeof copy) {
        return error("line too long");
    }
    memcpy(copy, line, n + 1);

    char *tok[MAX_TOKENS + 1];
    int count = 0;
    for (char *p = strtok(copy, " \t"); p != NULL; p = strtok(NULL, " \t")) {
        if (count == MAX_TOKENS) {
            return error("too many arguments");
        }
        tok[count++] = p;
    }
    cli_command_t c = {.kind = CLI_NONE};
    if (count == 0) {
        return c;
    }

    struct {
        const char *name;
        cli_kind_t kind;
    } simple[] = {
        {"help", CLI_HELP}, {"status", CLI_STATUS}, {"selftest", CLI_SELFTEST},
        {"stop", CLI_STOP}, {"zero", CLI_ZERO},     {"cal", CLI_CALIBRATE},
        {"alive", CLI_ALIVE},
    };
    for (size_t i = 0; i < sizeof simple / sizeof simple[0]; i++) {
        if (strcmp(tok[0], simple[i].name) == 0) {
            if (count != 1) {
                return error("no argument expected");
            }
            c.kind = simple[i].kind;
            return c;
        }
    }

    if (strcmp(tok[0], "en") == 0) {
        if (count != 3 || !parse_motors(tok[1], &c.motors) || !parse_int(tok[2], 0, 1, &c.value)) {
            return error("usage: en <l|r|all> <0|1>");
        }
        c.kind = CLI_ENABLE;
        return c;
    }
    if (strcmp(tok[0], "spd") == 0) {
        int32_t acc = DEFAULT_ACC;
        if (count < 3 || !parse_motors(tok[1], &c.motors) ||
            !parse_int(tok[2], -3000, 3000, &c.value) ||
            (count == 4 && !parse_int(tok[3], 0, 255, &acc))) {
            return error("usage: spd <l|r|all> <rpm -3000..3000> [acc 0..255]");
        }
        c.acc = (uint8_t)acc;
        c.kind = CLI_SPEED;
        return c;
    }
    if (strcmp(tok[0], "goto") == 0 || strcmp(tok[0], "pose") == 0) {
        const bool go = tok[0][0] == 'g';
        if (count != 4 || !parse_pose(&tok[1], c.arg)) {
            return error(go ? "usage: goto <x m> <y m> <theta deg>" : "usage: pose <x m> <y m> <theta deg>");
        }
        c.kind = go ? CLI_GOTO : CLI_POSE;
        return c;
    }
    if (strcmp(tok[0], "rot") == 0) {
        if (count != 2 || !parse_float(tok[1], -720.0f, 720.0f, &c.arg[0])) {
            return error("usage: rot <-720..720 deg>");
        }
        c.kind = CLI_ROTATE;
        return c;
    }
    if (strcmp(tok[0], "tr") == 0) {
        if (count != 2 || !parse_float(tok[1], -3.0f, 3.0f, &c.arg[0])) {
            return error("usage: tr <-3..3 m>");
        }
        c.kind = CLI_TRANSLATE;
        return c;
    }
    if (strcmp(tok[0], "lease") == 0) {
        if (count != 2 || !parse_int(tok[1], 100, 10000, &c.value)) {
            return error("usage: lease <100..10000 ms>");
        }
        c.kind = CLI_LEASE;
        return c;
    }
    return error("unknown command, try help");
}

const char *cli_feed(cli_line_t *l, char ch)
{
    if (ch == '\r' || ch == '\n') {
        if (l->overflow) {
            l->overflow = 0;
            l->len = 0;
            return NULL;
        }
        if (l->len == 0) {
            return NULL;
        }
        l->buf[l->len] = '\0';
        l->len = 0;
        return l->buf;
    }
    if (l->len + 1 >= sizeof l->buf) {
        l->overflow = 1;
        return NULL;
    }
    if (!l->overflow) {
        l->buf[l->len++] = ch;
    }
    return NULL;
}
