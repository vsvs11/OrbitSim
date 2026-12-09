#ifndef SIM_TOUCH_H
#define SIM_TOUCH_H

#include "sim_core.h"
#include "sim_vessel.h"
#include "sim_world.h"
#include "sim_hud_gpu.h"
#include "sim_iva.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_TOUCH_MAX_FINGERS 8U

typedef enum {
    SIM_TOUCH_ACT_NONE = 0,
    SIM_TOUCH_ACT_STAGE,
    SIM_TOUCH_ACT_CAM_CYCLE,
    SIM_TOUCH_ACT_MAP_TOGGLE,
    SIM_TOUCH_ACT_GNC_TOGGLE,
    SIM_TOUCH_ACT_SAS_TOGGLE,
    SIM_TOUCH_ACT_RCS_TOGGLE,
    SIM_TOUCH_ACT_LEGS_TOGGLE,
    SIM_TOUCH_ACT_SOLAR_TOGGLE,
    SIM_TOUCH_ACT_WARP_DOWN,
    SIM_TOUCH_ACT_WARP_UP,
    SIM_TOUCH_ACT_VAB_OPEN,
    SIM_TOUCH_ACT_MENU_OPEN,
    SIM_TOUCH_ACT_THROTTLE_FULL,
    SIM_TOUCH_ACT_THROTTLE_CUT,
    SIM_TOUCH_ACT_IVA_EXIT,
    SIM_TOUCH_ACT_IVA_VIEW_1,
    SIM_TOUCH_ACT_IVA_VIEW_2,
    SIM_TOUCH_ACT_IVA_VIEW_3,
    SIM_TOUCH_ACT_IVA_VIEW_4,
    SIM_TOUCH_ACT_SWITCH_VESSEL
} SimTouchAction;

typedef struct {
    bool active;
    int64_t finger_id;
    float x_px;
    float y_px;
    bool owns_ui;       /* True if finger began on virtual stick, throttle or button */
} SimTouchFinger;

typedef struct {
    bool enabled;       /* True on Android (or desktop --mobile preview) */

    /* Continuous Virtual Analog Stick (Pitch / Yaw) + Roll Q/E + Throttle Drag */
    int64_t stick_finger;
    bool stick_active;
    float stick_x;      /* [-1..1] -> Yaw */
    float stick_y;      /* [-1..1] -> Pitch */

    int64_t roll_finger;
    float roll_cmd;     /* -1 (Q) / 0 / +1 (E) */

    int64_t thr_finger;
    bool thr_active;
    float thr_value;    /* [0..1] */
    bool rover_brake_toggle;
    bool rover_turbo_toggle;

    /* Multi-touch tracking for 2-finger pinch zoom & UI-ownership filtering */
    SimTouchFinger fingers[SIM_TOUCH_MAX_FINGERS];
    bool pinch_active;
    float last_pinch_dist_px;
    float last_pinch_mid_x;
    float last_pinch_mid_y;
    float pending_zoom_delta; /* Positive = zoom in, negative = zoom out */
    float pending_pan_dx;     /* 2-finger drag X delta (px) -> RMB pan equivalent */
    float pending_pan_dy;     /* 2-finger drag Y delta (px) -> RMB pan equivalent */
} SimTouchState;

void sim_touch_init(SimTouchState *t, bool enabled);

/* Resets transient finger holds (e.g. when entering Menu / VAB / background) */
void sim_touch_reset_holds(SimTouchState *t);

/* Returns true if the touch event was consumed by an on-screen mobile control or pinch gesture */
bool sim_touch_handle_finger_down(SimTouchState *t,
                                  int64_t finger_id,
                                  float x_px, float y_px,
                                  float win_w, float win_h,
                                  bool in_flight, bool in_map, bool in_iva,
                                  SimTouchAction *out_action);

bool sim_touch_handle_finger_motion(SimTouchState *t,
                                    int64_t finger_id,
                                    float x_px, float y_px,
                                    float win_w, float win_h,
                                    bool in_flight, bool in_map, bool in_iva);

bool sim_touch_handle_finger_up(SimTouchState *t, int64_t finger_id);

/* Claims a touch finger as UI-owned (e.g. vertical scrollbar drag) so camera orbit ignores it */
void sim_touch_claim_ui_finger(SimTouchState *t, int64_t finger_id, float x_px, float y_px);

/* Returns true if any active finger currently owns a touch HUD widget or pinch gesture */
bool sim_touch_is_ui_busy(const SimTouchState *t);

/* Consumes accumulated 2-finger pinch zoom delta (wheel-equivalent units) */
float sim_touch_consume_zoom(SimTouchState *t);

/* Consumes accumulated 2-finger pan delta in screen pixels (RMB drag equivalent on mobile) */
bool sim_touch_consume_pan(SimTouchState *t, float *out_dx, float *out_dy);

/* Applies active virtual stick / roll / throttle drag into flight SimControlInput & vessel throttle */
void sim_touch_apply_controls(const SimTouchState *t, SimControlInput *io_ctl, SimVessel *opt_vessel);

/* Appends clean, thumb-friendly mobile flight / IVA controls to GPU HUD batch (never overlaps side NavBall!) */
void sim_touch_append_hud(const SimTouchState *t,
                          const SimWorld *w,
                          const SimIvaState *iva,
                          SimHudGpuBatch *batch,
                          float win_w, float win_h,
                          bool in_map, bool in_iva);

#endif /* SIM_TOUCH_H */
