#include "core/cli.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

const char cli_help_text[] =
    "commands (only while no Pi link is open, except help, status, selftest):\r\n"
    "  help | status | selftest\r\n"
    "  home                     home the lift again on its switch\r\n"
    "  lift <mm>                lift set-point above the switch (homes first)\r\n"
    "  plate <deg>              plate set-point, 0 = rows across\r\n"
    "  vac <1-6|all> <release|hold|suction>\r\n"
    "  stop                     lift and plate hold, pumps off\r\n";

static const char *word(const char **p)
{
    static char buf[16];
    while (**p == ' ') {
        (*p)++;
    }
    size_t n = 0;
    while (**p != '\0' && **p != ' ' && n + 1 < sizeof buf) {
        buf[n++] = *(*p)++;
    }
    buf[n] = '\0';
    return buf;
}

static int number(const char *text, float *out)
{
    char *end = NULL;
    const float v = strtof(text, &end);
    if (end == text || *end != '\0' || !isfinite(v)) {
        return 0;
    }
    *out = v;
    return 1;
}

cli_command_t cli_parse(const char *line)
{
    cli_command_t c = {.kind = CLI_ERROR, .value = 0.0f, .circuit = 0, .mode = VACUUM_RELEASE, .error = NULL};
    const char *p = line;
    char verb[16];
    strcpy(verb, word(&p));
    if (verb[0] == '\0') {
        c.kind = CLI_NONE;
        return c;
    }
    static const struct {
        const char *name;
        cli_kind_t kind;
    } plain[] = {{"help", CLI_HELP}, {"status", CLI_STATUS}, {"selftest", CLI_SELFTEST},
                 {"home", CLI_HOME}, {"stop", CLI_STOP}};
    for (size_t i = 0; i < sizeof plain / sizeof plain[0]; i++) {
        if (strcmp(verb, plain[i].name) == 0) {
            c.kind = plain[i].kind;
            if (word(&p)[0] != '\0') {
                c.kind = CLI_ERROR;
                c.error = "no argument expected";
            }
            return c;
        }
    }
    if (strcmp(verb, "lift") == 0 || strcmp(verb, "plate") == 0) {
        if (!number(word(&p), &c.value) || word(&p)[0] != '\0') {
            c.error = verb[0] == 'l' ? "usage: lift <mm>" : "usage: plate <deg>";
            return c;
        }
        c.kind = verb[0] == 'l' ? CLI_LIFT : CLI_PLATE;
        return c;
    }
    if (strcmp(verb, "vac") == 0) {
        const char *which = word(&p);
        if (strcmp(which, "all") == 0) {
            c.circuit = CLI_ALL_CIRCUITS;
        } else if (which[0] >= '1' && which[0] <= '6' && which[1] == '\0') {
            c.circuit = (uint8_t)(which[0] - '1');
        } else {
            c.error = "usage: vac <1-6|all> <release|hold|suction>";
            return c;
        }
        const char *mode = word(&p);
        if (strcmp(mode, "release") == 0) {
            c.mode = VACUUM_RELEASE;
        } else if (strcmp(mode, "hold") == 0) {
            c.mode = VACUUM_HOLD;
        } else if (strcmp(mode, "suction") == 0) {
            c.mode = VACUUM_SUCTION;
        } else {
            c.error = "usage: vac <1-6|all> <release|hold|suction>";
            return c;
        }
        if (word(&p)[0] != '\0') {
            c.error = "usage: vac <1-6|all> <release|hold|suction>";
            return c;
        }
        c.kind = CLI_VACUUM;
        return c;
    }
    c.error = "unknown command, type help";
    return c;
}

const char *cli_feed(cli_line_t *l, char c)
{
    if (c == '\r' || c == '\n') {
        if (l->len == 0 && !l->overflow) {
            return NULL;
        }
        l->buf[l->len] = '\0';
        const int overflow = l->overflow;
        l->len = 0;
        l->overflow = 0;
        return overflow ? "" : l->buf;
    }
    if (c == '\b' || c == 0x7F) {
        if (l->len > 0) {
            l->len--;
        }
        return NULL;
    }
    if (l->len + 1 < sizeof l->buf) {
        l->buf[l->len++] = c;
    } else {
        l->overflow = 1;
    }
    return NULL;
}
