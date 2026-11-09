/*
 * What app.c (console, estimation, control) and app_link.c (the Pi protocol)
 * share inside the application. Not part of the library interface.
 */
#ifndef CORE_APP_INTERNAL_H
#define CORE_APP_INTERNAL_H

#include "core/app.h"

/* Print on the bench console. */
void app_out(app_t *app, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

bool app_motors_online(const app_t *app);

/* Enable the motors and start a motion under cfg from the current table
 * pose. arg: goto x, y, theta (rad); rotate angle (rad); translate distance. */
void app_start_motion(app_t *app, const motion_config_t *cfg, motion_kind_t kind, const float arg[3]);

/* Face the contact's edge under cfg, then push towards it (ADR-053). */
void app_start_dock(app_t *app, const motion_config_t *cfg, const dock_contact_t *contact);

/* Drive distance ahead under cfg, until the ToF sensors see the face (ADR-066). */
void app_start_approach(app_t *app, const motion_config_t *cfg, float distance, const approach_target_t *target);

/* Stop the motion and the wheels at once: no ramp (ADR-027). */
void app_end_motion(app_t *app, uint8_t acc);

/* The whole change lands in map -> odom (ADR-012). */
void app_declare_pose(app_t *app, pose2d_t table);

/* Pi link (app_link.c). */
void app_link_init(app_t *app);
void app_link_on_frame(app_t *app, const can_frame_t *f);
/* Every millisecond, after the control: deadlines, periodic frames, transmission. */
void app_link_tick(app_t *app);
/* Whether the running motion is the Pi's. */
bool app_link_drives(const app_t *app);
/* Every control step of the Pi's motion, running or final. */
void app_link_motion_step(app_t *app, const motion_step_t *s);
/* The Pi's motion ended on the board's side. */
void app_link_motion_ended(app_t *app, cc_motion_state_t state, cc_motion_cause_t cause);
/* The Pi's docking ended at the table pose at, with its verdict. */
void app_link_dock_concluded(app_t *app, const dock_contact_t *contact, dock_verdict_t verdict, pose2d_t at);
/* The Pi's approach ended at the table pose at, with its verdict: across and
 * residual as approach_judge sets them, rows the sensors that saw the face. */
void app_link_approach_concluded(app_t *app, const approach_target_t *target, approach_verdict_t verdict,
                                 pose2d_t at, float across, float residual, uint8_t rows);
/* The bench console declared a pose: new revision, nothing vouched for. */
void app_link_console_declared(app_t *app);

#endif
