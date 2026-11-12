/* Shared between app.c and app_link.c, not part of the board's interface. */
#ifndef CORE_APP_INTERNAL_H
#define CORE_APP_INTERNAL_H

#include "core/app.h"

void app_out(app_t *app, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* The commands both the Pi and the console give. */
void app_lift_target(app_t *app, float metres);
/* Forget the lift's zero, then drive to metres: it homes on the way. */
void app_lift_home(app_t *app, float metres);
void app_plate_target(app_t *app, float radians);
void app_circuit(app_t *app, unsigned circuit, vacuum_mode_t mode);
/* Everything stops where it is, every pump off (link lost, console stop). */
void app_hold_all(app_t *app);

void app_link_init(app_t *app);
void app_link_on_frame(app_t *app, const can_frame_t *f);
void app_link_tick(app_t *app);

#endif
