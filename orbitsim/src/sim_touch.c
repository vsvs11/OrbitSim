#include "sim_touch.h"
#include "sim_i18n.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static float st_clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float st_ui_scale(float win_h) {
    return st_clampf(win_h / 720.0f, 0.85f, 1.75f);
}

static bool st_in_rect(float x, float y, float rx, float ry, float rw, float rh) {
    return (x >= rx && x <= rx + rw && y >= ry && y <= ry + rh);
}

/* Shared responsive layout coordinates for mobile controls (strictly clear of bottom-right NavBall!) */
typedef struct {
    float sc;
    /* Left analog stick */
    float stick_cx, stick_cy, stick_r;
    /* Roll Q / E pills above stick */
    float roll_q[4];
    float roll_e[4];
    /* Throttle touch drag zone + FULL / CUT pills */
    float thr_rect[4];
    float thr_full[4];
    float thr_cut[4];
    /* Right-side action grid (strictly above bottom-right NavBall!) */
    float btn_menu[4];
    float btn_vab[4];
    float btn_map[4];
    float btn_iva[4];
    float btn_gnc[4];
    float btn_sas[4];
    float btn_w_dn[4];
    float btn_w_up[4];
    float btn_rcs[4];
    float btn_legs[4];
    float btn_solar[4];
    float btn_stage[4];
    /* Top-right IVA preset strip (used only in SIM_CAM_IVA) */
    float iva_v[4][4];
    float iva_ext[4];
    float iva_menu[4];
} TouchLayout;

static void st_compute_layout(float win_w, float win_h, TouchLayout *L) {
    memset(L, 0, sizeof(*L));
    float sc = st_ui_scale(win_h);
    L->sc = sc;

    /* Left side: virtual pitch/yaw analog stick comfortably above the Stage/Fuel panel */
    L->stick_r  = 66.0f * sc;
    L->stick_cx = 18.0f * sc + L->stick_r;
    L->stick_cy = win_h - 196.0f - L->stick_r - 12.0f * sc;
    if (L->stick_cy < 118.0f + L->stick_r) {
        L->stick_cy = 118.0f + L->stick_r;
    }

    float rbw = 58.0f * sc, rbh = 28.0f * sc;
    float rby = L->stick_cy - L->stick_r - rbh - 8.0f * sc;
    L->roll_q[0] = L->stick_cx - L->stick_r;     L->roll_q[1] = rby; L->roll_q[2] = rbw; L->roll_q[3] = rbh;
    L->roll_e[0] = L->stick_cx + L->stick_r - rbw; L->roll_e[1] = rby; L->roll_e[2] = rbw; L->roll_e[3] = rbh;

    /* Throttle draggable strip overlaying bottom-left THR bar + Z/X quick taps beside stick */
    L->thr_rect[0] = 10.0f;
    L->thr_rect[1] = win_h - 186.0f;
    L->thr_rect[2] = 56.0f;
    L->thr_rect[3] = 172.0f;

    float tbx = L->stick_cx + L->stick_r + 12.0f * sc;
    float tbw = 56.0f * sc, tbh = 36.0f * sc;
    L->thr_full[0] = tbx; L->thr_full[1] = L->stick_cy - tbh - 5.0f * sc; L->thr_full[2] = tbw; L->thr_full[3] = tbh;
    L->thr_cut[0]  = tbx; L->thr_cut[1]  = L->stick_cy + 5.0f * sc;       L->thr_cut[2]  = tbw; L->thr_cut[3]  = tbh;

    /* Right side: compact 2-column tactical buttons strictly LEFT of far-right vertical scrollbar */
    float bw = 74.0f * sc;
    float bh = 32.0f * sc;
    float gap = 6.0f * sc;
    float sb_reserve = 38.0f * sc;
    float x1 = win_w - 12.0f * sc - sb_reserve - bw;
    float x0 = x1 - gap - bw;
    float y0 = 68.0f;

    L->btn_menu[0]  = x0; L->btn_menu[1]  = y0;                  L->btn_menu[2]  = bw; L->btn_menu[3]  = bh;
    L->btn_vab[0]   = x1; L->btn_vab[1]   = y0;                  L->btn_vab[2]   = bw; L->btn_vab[3]   = bh;

    float y1 = y0 + bh + gap;
    L->btn_map[0]   = x0; L->btn_map[1]   = y1;                  L->btn_map[2]   = bw; L->btn_map[3]   = bh;
    L->btn_iva[0]   = x1; L->btn_iva[1]   = y1;                  L->btn_iva[2]   = bw; L->btn_iva[3]   = bh;

    float y2 = y1 + bh + gap;
    L->btn_gnc[0]   = x0; L->btn_gnc[1]   = y2;                  L->btn_gnc[2]   = bw; L->btn_gnc[3]   = bh;
    L->btn_sas[0]   = x1; L->btn_sas[1]   = y2;                  L->btn_sas[2]   = bw; L->btn_sas[3]   = bh;

    float y3 = y2 + bh + gap;
    float hw = (bw - 4.0f * sc) * 0.5f;
    L->btn_w_dn[0]  = x0;              L->btn_w_dn[1] = y3; L->btn_w_dn[2] = hw; L->btn_w_dn[3] = bh;
    L->btn_w_up[0]  = x0 + hw + 4.0f * sc; L->btn_w_up[1] = y3; L->btn_w_up[2] = hw; L->btn_w_up[3] = bh;
    L->btn_rcs[0]   = x1;              L->btn_rcs[1]  = y3; L->btn_rcs[2]  = bw; L->btn_rcs[3]  = bh;

    float y4 = y3 + bh + gap;
    float ut_h = 26.0f * sc;
    L->btn_legs[0]  = x0; L->btn_legs[1]  = y4; L->btn_legs[2]  = bw; L->btn_legs[3]  = ut_h;
    L->btn_solar[0] = x1; L->btn_solar[1] = y4; L->btn_solar[2] = bw; L->btn_solar[3] = ut_h;

    float y5 = y4 + ut_h + gap;
    float stg_h = 40.0f * sc;
    L->btn_stage[0] = x0; L->btn_stage[1] = y5; L->btn_stage[2] = bw * 2.0f + gap; L->btn_stage[3] = stg_h;

    /* Top-right IVA quick strip (V1..V4, EXT, MENU) */
    float ibw = 42.0f * sc, ibh = 30.0f * sc, ig = 5.0f * sc;
    float ix_end = win_w - 12.0f * sc;
    L->iva_menu[0] = ix_end - 62.0f * sc; L->iva_menu[1] = 10.0f; L->iva_menu[2] = 62.0f * sc; L->iva_menu[3] = ibh;
    L->iva_ext[0]  = L->iva_menu[0] - ig - 56.0f * sc; L->iva_ext[1] = 10.0f; L->iva_ext[2] = 56.0f * sc; L->iva_ext[3] = ibh;
    for (int i = 3; i >= 0; --i) {
        float prev_x = (i == 3) ? L->iva_ext[0] : L->iva_v[i + 1][0];
        L->iva_v[i][0] = prev_x - ig - ibw;
        L->iva_v[i][1] = 10.0f;
        L->iva_v[i][2] = ibw;
        L->iva_v[i][3] = ibh;
    }
}

void sim_touch_init(SimTouchState *t, bool enabled) {
    if (!t) return;
    memset(t, 0, sizeof(*t));
    t->enabled = enabled;
}

void sim_touch_reset_holds(SimTouchState *t) {
    if (!t) return;
    t->stick_active = false;
    t->stick_x = 0.0f;
    t->stick_y = 0.0f;
    t->roll_cmd = 0.0f;
    t->thr_active = false;
    t->pinch_active = false;
    t->pending_zoom_delta = 0.0f;
    t->pending_pan_dx = 0.0f;
    t->pending_pan_dy = 0.0f;
    for (uint32_t i = 0; i < SIM_TOUCH_MAX_FINGERS; ++i) {
        t->fingers[i].active = false;
        t->fingers[i].owns_ui = false;
    }
}

static SimTouchFinger *st_find_or_alloc_finger(SimTouchState *t, int64_t fid, bool alloc_if_missing) {
    SimTouchFinger *empty = NULL;
    for (uint32_t i = 0; i < SIM_TOUCH_MAX_FINGERS; ++i) {
        if (t->fingers[i].active && t->fingers[i].finger_id == fid) return &t->fingers[i];
        if (!t->fingers[i].active && !empty) empty = &t->fingers[i];
    }
    if (alloc_if_missing && empty) {
        empty->active = true;
        empty->finger_id = fid;
        empty->owns_ui = false;
        return empty;
    }
    return NULL;
}

static void st_update_pinch(SimTouchState *t, float win_h) {
    SimTouchFinger *f[2] = { NULL, NULL };
    int cnt = 0;
    for (uint32_t i = 0; i < SIM_TOUCH_MAX_FINGERS && cnt < 2; ++i) {
        if (t->fingers[i].active && !t->fingers[i].owns_ui) {
            f[cnt++] = &t->fingers[i];
        }
    }
    if (cnt == 2) {
        float dx = f[0]->x_px - f[1]->x_px;
        float dy = f[0]->y_px - f[1]->y_px;
        float dist = sqrtf(dx * dx + dy * dy);
        float mid_x = 0.5f * (f[0]->x_px + f[1]->x_px);
        float mid_y = 0.5f * (f[0]->y_px + f[1]->y_px);
        if (t->pinch_active && dist > 8.0f && t->last_pinch_dist_px > 8.0f) {
            float delta = (dist - t->last_pinch_dist_px) / fmaxf(win_h * 0.055f, 18.0f);
            t->pending_zoom_delta += st_clampf(delta, -4.0f, 4.0f);
            (void)mid_x; (void)mid_y; /* Pure pinch-to-zoom; vertical scrollbar handles pan cleanly! */
        }
        t->pinch_active = true;
        t->last_pinch_dist_px = dist;
        t->last_pinch_mid_x = mid_x;
        t->last_pinch_mid_y = mid_y;
    } else {
        t->pinch_active = false;
        t->last_pinch_dist_px = 0.0f;
    }
}

static void st_update_stick_pos(SimTouchState *t, const TouchLayout *L, float x, float y) {
    float dx = (x - L->stick_cx) / fmaxf(L->stick_r, 1.0f);
    float dy = (y - L->stick_cy) / fmaxf(L->stick_r, 1.0f);
    float mag = sqrtf(dx * dx + dy * dy);
    if (mag > 1.0f) { dx /= mag; dy /= mag; }
    /* Small deadzone in center */
    if (mag < 0.08f) { dx = 0.0f; dy = 0.0f; }
    t->stick_x = dx;
    t->stick_y = -dy; /* Up on stick = pitch up (+1) */
}

static void st_update_thr_pos(SimTouchState *t, const TouchLayout *L, float y) {
    float top = L->thr_rect[1] + 24.0f;
    float bot = L->thr_rect[1] + L->thr_rect[3] - 24.0f;
    float f = 1.0f - (y - top) / fmaxf(bot - top, 1.0f);
    t->thr_value = st_clampf(f, 0.0f, 1.0f);
}

bool sim_touch_handle_finger_down(SimTouchState *t,
                                  int64_t finger_id,
                                  float x_px, float y_px,
                                  float win_w, float win_h,
                                  bool in_flight, bool in_map, bool in_iva,
                                  SimTouchAction *out_action) {
    if (out_action) *out_action = SIM_TOUCH_ACT_NONE;
    if (!t || !t->enabled) return false;

    SimTouchFinger *fg = st_find_or_alloc_finger(t, finger_id, true);
    if (fg) {
        fg->x_px = x_px;
        fg->y_px = y_px;
        fg->owns_ui = false;
    }

    if (!in_flight) {
        st_update_pinch(t, win_h);
        return t->pinch_active;
    }

    TouchLayout L;
    st_compute_layout(win_w, win_h, &L);

    /* 1. Orion IVA compact top-right strip + left virtual RHC joystick */
    if (in_iva) {
        for (int i = 0; i < 4; ++i) {
            if (st_in_rect(x_px, y_px, L.iva_v[i][0], L.iva_v[i][1], L.iva_v[i][2], L.iva_v[i][3])) {
                if (fg) fg->owns_ui = true;
                if (out_action) *out_action = (SimTouchAction)(SIM_TOUCH_ACT_IVA_VIEW_1 + i);
                return true;
            }
        }
        if (st_in_rect(x_px, y_px, L.iva_ext[0], L.iva_ext[1], L.iva_ext[2], L.iva_ext[3])) {
            if (fg) fg->owns_ui = true;
            if (out_action) *out_action = SIM_TOUCH_ACT_IVA_EXIT;
            return true;
        }
        if (st_in_rect(x_px, y_px, L.iva_menu[0], L.iva_menu[1], L.iva_menu[2], L.iva_menu[3])) {
            if (fg) fg->owns_ui = true;
            if (out_action) *out_action = SIM_TOUCH_ACT_MENU_OPEN;
            return true;
        }
        /* Left-edge virtual RHC stick inside Orion IVA */
        float dxs = x_px - L.stick_cx, dys = y_px - L.stick_cy;
        if (!t->stick_active && (dxs * dxs + dys * dys <= (L.stick_r * 1.15f) * (L.stick_r * 1.15f))) {
            t->stick_active = true;
            t->stick_finger = finger_id;
            st_update_stick_pos(t, &L, x_px, y_px);
            if (fg) fg->owns_ui = true;
            return true;
        }
        st_update_pinch(t, win_h);
        return t->pinch_active;
    }

    /* 2. Right-side flight action buttons (always clear of the bottom-right NavBall!) */
    SimTouchAction hit_act = SIM_TOUCH_ACT_NONE;
    if      (st_in_rect(x_px, y_px, L.btn_menu[0],  L.btn_menu[1],  L.btn_menu[2],  L.btn_menu[3]))  hit_act = SIM_TOUCH_ACT_MENU_OPEN;
    else if (st_in_rect(x_px, y_px, L.btn_vab[0],   L.btn_vab[1],   L.btn_vab[2],   L.btn_vab[3]))   hit_act = SIM_TOUCH_ACT_VAB_OPEN;
    else if (st_in_rect(x_px, y_px, L.btn_map[0],   L.btn_map[1],   L.btn_map[2],   L.btn_map[3]))   hit_act = SIM_TOUCH_ACT_MAP_TOGGLE;
    else if (st_in_rect(x_px, y_px, L.btn_iva[0],   L.btn_iva[1],   L.btn_iva[2],   L.btn_iva[3]))   hit_act = SIM_TOUCH_ACT_CAM_CYCLE;
    else if (st_in_rect(x_px, y_px, L.btn_gnc[0],   L.btn_gnc[1],   L.btn_gnc[2],   L.btn_gnc[3]))   hit_act = SIM_TOUCH_ACT_GNC_TOGGLE;
    else if (st_in_rect(x_px, y_px, L.btn_sas[0],   L.btn_sas[1],   L.btn_sas[2],   L.btn_sas[3]))   hit_act = SIM_TOUCH_ACT_SAS_TOGGLE;
    else if (st_in_rect(x_px, y_px, L.btn_w_dn[0],  L.btn_w_dn[1],  L.btn_w_dn[2],  L.btn_w_dn[3]))  hit_act = SIM_TOUCH_ACT_WARP_DOWN;
    else if (st_in_rect(x_px, y_px, L.btn_w_up[0],  L.btn_w_up[1],  L.btn_w_up[2],  L.btn_w_up[3]))  hit_act = SIM_TOUCH_ACT_WARP_UP;
    else if (st_in_rect(x_px, y_px, L.btn_rcs[0],   L.btn_rcs[1],   L.btn_rcs[2],   L.btn_rcs[3]))   hit_act = SIM_TOUCH_ACT_RCS_TOGGLE;
    else if (st_in_rect(x_px, y_px, L.btn_legs[0],  L.btn_legs[1],  L.btn_legs[2],  L.btn_legs[3]))  hit_act = SIM_TOUCH_ACT_LEGS_TOGGLE;
    else if (st_in_rect(x_px, y_px, L.btn_solar[0], L.btn_solar[1], L.btn_solar[2], L.btn_solar[3])) hit_act = SIM_TOUCH_ACT_SOLAR_TOGGLE;
    else if (st_in_rect(x_px, y_px, L.btn_stage[0], L.btn_stage[1], L.btn_stage[2], L.btn_stage[3])) hit_act = SIM_TOUCH_ACT_STAGE;

    if (hit_act != SIM_TOUCH_ACT_NONE) {
        if (fg) fg->owns_ui = true;
        if (out_action) *out_action = hit_act;
        return true;
    }

    /* 3. Left-side continuous flight controls (hidden in orbital MAP so map clicks stay wide open) */
    if (!in_map) {
        if (st_in_rect(x_px, y_px, L.thr_full[0], L.thr_full[1], L.thr_full[2], L.thr_full[3])) {
            if (fg) fg->owns_ui = true;
            if (out_action) *out_action = SIM_TOUCH_ACT_THROTTLE_FULL;
            return true;
        }
        if (st_in_rect(x_px, y_px, L.thr_cut[0], L.thr_cut[1], L.thr_cut[2], L.thr_cut[3])) {
            if (fg) fg->owns_ui = true;
            if (out_action) *out_action = SIM_TOUCH_ACT_THROTTLE_CUT;
            return true;
        }
        if (st_in_rect(x_px, y_px, L.roll_q[0], L.roll_q[1], L.roll_q[2], L.roll_q[3])) {
            t->roll_finger = finger_id;
            t->roll_cmd = -1.0f;
            if (fg) fg->owns_ui = true;
            return true;
        }
        if (st_in_rect(x_px, y_px, L.roll_e[0], L.roll_e[1], L.roll_e[2], L.roll_e[3])) {
            t->roll_finger = finger_id;
            t->roll_cmd = 1.0f;
            if (fg) fg->owns_ui = true;
            return true;
        }
        if (!t->thr_active && st_in_rect(x_px, y_px, L.thr_rect[0], L.thr_rect[1], L.thr_rect[2], L.thr_rect[3])) {
            t->thr_active = true;
            t->thr_finger = finger_id;
            st_update_thr_pos(t, &L, y_px);
            if (fg) fg->owns_ui = true;
            return true;
        }
        float dxs = x_px - L.stick_cx, dys = y_px - L.stick_cy;
        if (!t->stick_active && (dxs * dxs + dys * dys <= (L.stick_r * 1.18f) * (L.stick_r * 1.18f))) {
            t->stick_active = true;
            t->stick_finger = finger_id;
            st_update_stick_pos(t, &L, x_px, y_px);
            if (fg) fg->owns_ui = true;
            return true;
        }
    }

    st_update_pinch(t, win_h);
    return t->pinch_active;
}

bool sim_touch_handle_finger_motion(SimTouchState *t,
                                    int64_t finger_id,
                                    float x_px, float y_px,
                                    float win_w, float win_h,
                                    bool in_flight, bool in_map, bool in_iva) {
    (void)in_flight; (void)in_map; (void)in_iva;
    if (!t || !t->enabled) return false;

    SimTouchFinger *fg = st_find_or_alloc_finger(t, finger_id, false);
    if (fg) {
        fg->x_px = x_px;
        fg->y_px = y_px;
    }

    TouchLayout L;
    st_compute_layout(win_w, win_h, &L);

    if (t->stick_active && t->stick_finger == finger_id) {
        st_update_stick_pos(t, &L, x_px, y_px);
        return true;
    }
    if (t->thr_active && t->thr_finger == finger_id) {
        st_update_thr_pos(t, &L, y_px);
        return true;
    }
    if (fg && fg->owns_ui) {
        return true;
    }

    st_update_pinch(t, win_h);
    return t->pinch_active;
}

bool sim_touch_handle_finger_up(SimTouchState *t, int64_t finger_id) {
    if (!t || !t->enabled) return false;
    bool was_ui = false;
    if (t->stick_active && t->stick_finger == finger_id) {
        t->stick_active = false;
        t->stick_x = 0.0f;
        t->stick_y = 0.0f;
        was_ui = true;
    }
    if (t->roll_cmd != 0.0f && t->roll_finger == finger_id) {
        t->roll_cmd = 0.0f;
        was_ui = true;
    }
    if (t->thr_active && t->thr_finger == finger_id) {
        t->thr_active = false;
        was_ui = true;
    }
    SimTouchFinger *fg = st_find_or_alloc_finger(t, finger_id, false);
    if (fg) {
        if (fg->owns_ui) was_ui = true;
        fg->active = false;
        fg->owns_ui = false;
    }
    t->pinch_active = false;
    t->last_pinch_dist_px = 0.0f;
    return was_ui;
}

void sim_touch_claim_ui_finger(SimTouchState *t, int64_t finger_id, float x_px, float y_px) {
    if (!t) return;
    SimTouchFinger *fg = st_find_or_alloc_finger(t, finger_id, true);
    if (fg) {
        fg->x_px = x_px;
        fg->y_px = y_px;
        fg->owns_ui = true;
    }
    t->pinch_active = false;
    t->last_pinch_dist_px = 0.0f;
}

bool sim_touch_is_ui_busy(const SimTouchState *t) {
    if (!t || !t->enabled) return false;
    if (t->stick_active || t->thr_active || t->roll_cmd != 0.0f || t->pinch_active) return true;
    for (uint32_t i = 0; i < SIM_TOUCH_MAX_FINGERS; ++i) {
        if (t->fingers[i].active && t->fingers[i].owns_ui) return true;
    }
    return false;
}

float sim_touch_consume_zoom(SimTouchState *t) {
    if (!t) return 0.0f;
    float d = t->pending_zoom_delta;
    t->pending_zoom_delta = 0.0f;
    return d;
}

bool sim_touch_consume_pan(SimTouchState *t, float *out_dx, float *out_dy) {
    if (!t) return false;
    float dx = t->pending_pan_dx;
    float dy = t->pending_pan_dy;
    t->pending_pan_dx = 0.0f;
    t->pending_pan_dy = 0.0f;
    if (out_dx) *out_dx = dx;
    if (out_dy) *out_dy = dy;
    return (fabsf(dx) > 0.05f || fabsf(dy) > 0.05f);
}

void sim_touch_apply_controls(const SimTouchState *t, SimControlInput *io_ctl, SimVessel *opt_vessel) {
    if (!t || !t->enabled) return;
    if (io_ctl) {
        if (t->stick_active) {
            io_ctl->pitch += (double)t->stick_y;
            io_ctl->yaw   -= (double)t->stick_x;
        }
        if (t->roll_cmd != 0.0f) {
            io_ctl->roll += (double)t->roll_cmd;
        }
        if (opt_vessel && opt_vessel->is_rover) {
            if (t->rover_brake_toggle) io_ctl->roll = 1.0;
            if (t->rover_turbo_toggle) io_ctl->trans_y = 1.0;
        }
    }
    if (opt_vessel && !opt_vessel->is_rover && t->thr_active) {
        opt_vessel->throttle = (double)t->thr_value;
    }
}

static void st_draw_btn(SimHudGpuBatch *b, const float r[4], float fs,
                        float br, float bg, float bb, float ba,
                        float tr, float tg, float tb, const char *lbl) {
    sim_hud_gpu_rect(b, r[0], r[1], r[2], r[3], br, bg, bb, ba);
    sim_hud_gpu_rect(b, r[0], r[1], r[2], 1.5f, 0.45f, 0.72f, 0.94f, 0.75f);
    float tw = (float)sim_hud_utf8_len(lbl) * fs * 0.64f;
    float tx = r[0] + fmaxf(4.0f, (r[2] - tw) * 0.5f);
    float ty = r[1] + (r[3] - fs) * 0.5f;
    sim_hud_gpu_text(b, tx, ty, fs, tr, tg, tb, 1.0f, lbl);
}

static void st_draw_stick(const SimTouchState *t, const TouchLayout *L, SimHudGpuBatch *b) {
    float cx = L->stick_cx, cy = L->stick_cy, rad = L->stick_r;
    sim_hud_gpu_ring(b, cx, cy, rad, 2.5f * L->sc, 32, 0.30f, 0.76f, 0.96f, 0.72f);
    sim_hud_gpu_ring(b, cx, cy, rad * 0.48f, 1.2f * L->sc, 24, 0.24f, 0.52f, 0.72f, 0.36f);
    sim_hud_gpu_line(b, cx - rad * 0.8f, cy, cx + rad * 0.8f, cy, 1.2f, 0.28f, 0.62f, 0.82f, 0.36f);
    sim_hud_gpu_line(b, cx, cy - rad * 0.8f, cx, cy + rad * 0.8f, 1.2f, 0.28f, 0.62f, 0.82f, 0.36f);

    float kx = cx + t->stick_x * rad * 0.78f;
    float ky = cy - t->stick_y * rad * 0.78f;
    float kr = 20.0f * L->sc;
    sim_hud_gpu_ring(b, kx, ky, kr, 4.0f * L->sc, 20,
                     t->stick_active ? 1.00f : 0.42f,
                     t->stick_active ? 0.72f : 0.88f,
                     t->stick_active ? 0.18f : 1.00f, 0.95f);
}

void sim_touch_append_hud(const SimTouchState *t,
                          const SimWorld *w,
                          const SimIvaState *iva,
                          SimHudGpuBatch *batch,
                          float win_w, float win_h,
                          bool in_map, bool in_iva) {
    if (!t || !t->enabled || !batch || win_w < 320.0f || win_h < 200.0f) return;

    TouchLayout L;
    st_compute_layout(win_w, win_h, &L);
    float fs = 12.0f * L.sc;

    if (in_iva) {
        static const char *vl[4] = { "V1", "V2", "V3", "V4" };
        for (int i = 0; i < 4; ++i) {
            bool sel = (iva && (int)iva->view_preset == i);
            st_draw_btn(batch, L.iva_v[i], fs * 0.95f,
                        sel ? 0.18f : 0.06f, sel ? 0.48f : 0.12f, sel ? 0.72f : 0.20f, 0.88f,
                        0.96f, 0.98f, 1.0f, vl[i]);
        }
        st_draw_btn(batch, L.iva_ext,  fs * 0.92f, 0.14f, 0.36f, 0.56f, 0.88f, 0.96f, 0.98f, 1.0f, SIM_TR("EXT", "НАРУЖ"));
        st_draw_btn(batch, L.iva_menu, fs * 0.92f, 0.12f, 0.18f, 0.28f, 0.88f, 0.96f, 0.98f, 1.0f, SIM_TR("MENU", "МЕНЮ"));
        st_draw_stick(t, &L, batch);
        return;
    }

    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    bool sas_on = (act && act->vessel.sas_damp);
    bool rcs_on = (act && act->rcs.enabled);
    bool chute_ready = (act && act->vessel.state == SIM_FLIGHT_FLYING &&
                        act->vessel.stage_ignited &&
                        act->vessel.current_stage + 1 >= act->vessel.bp.stage_count &&
                        act->vessel.altitude_m < 25000.0 &&
                        sim_vessel_has_chute(&act->vessel) &&
                        (act->vessel.chute_state == SIM_CHUTE_STOWED ||
                         act->vessel.chute_state == SIM_CHUTE_REEFED));

    /* Right-side flight control grid (strictly ABOVE bottom-right NavBall) */
    st_draw_btn(batch, L.btn_menu, fs, 0.08f, 0.14f, 0.22f, 0.86f, 0.92f, 0.96f, 1.0f, SIM_TR("MENU", "МЕНЮ"));
    st_draw_btn(batch, L.btn_vab,  fs, 0.10f, 0.22f, 0.36f, 0.86f, 0.92f, 0.96f, 1.0f, SIM_TR("VAB", "АНГАР"));

    st_draw_btn(batch, L.btn_map,  fs, in_map ? 0.18f : 0.08f, in_map ? 0.46f : 0.14f, in_map ? 0.68f : 0.22f, 0.88f,
                0.96f, 0.98f, 1.0f, in_map ? SIM_TR("FLY", "ПОЛЕТ") : SIM_TR("MAP", "КАРТА"));
    st_draw_btn(batch, L.btn_iva,  fs, 0.10f, 0.26f, 0.42f, 0.86f, 0.82f, 0.96f, 1.0f, SIM_TR("CAM/IVA", "КАМ/ИВА"));

    st_draw_btn(batch, L.btn_gnc,  fs, 0.08f, 0.22f, 0.32f, 0.86f, 0.72f, 0.96f, 1.0f, SIM_TR("GNC", "БЦВМ"));
    st_draw_btn(batch, L.btn_sas,  fs, sas_on ? 0.12f : 0.10f, sas_on ? 0.46f : 0.12f, sas_on ? 0.24f : 0.16f, 0.88f,
                0.95f, 1.0f, 0.95f, sas_on ? SIM_TR("SAS:ON", "САС:ВКЛ") : SIM_TR("SAS", "САС"));

    st_draw_btn(batch, L.btn_w_dn, fs, 0.08f, 0.14f, 0.22f, 0.86f, 0.95f, 0.95f, 1.0f, SIM_TR("W-", "У-"));
    st_draw_btn(batch, L.btn_w_up, fs, 0.08f, 0.14f, 0.22f, 0.86f, 0.95f, 0.95f, 1.0f, SIM_TR("W+", "У+"));
    st_draw_btn(batch, L.btn_rcs,  fs, rcs_on ? 0.10f : 0.10f, rcs_on ? 0.38f : 0.12f, rcs_on ? 0.56f : 0.16f, 0.88f,
                0.94f, 0.98f, 1.0f, rcs_on ? SIM_TR("RCS:ON", "РСУ:ВКЛ") : SIM_TR("RCS", "РСУ"));
    bool is_rov = (act && act->vessel.is_rover);
    bool is_sta = (act && act->vessel.is_station);
    bool legs_on  = (act && sim_vessel_has_legs(&act->vessel) && act->vessel.gear_deployed);
    bool solar_on = (act && sim_vessel_has_solar(&act->vessel) && act->vessel.solar_deployed);

    if (is_rov || is_sta) {
        st_draw_btn(batch, L.btn_legs, fs * 0.84f, 0.16f, 0.34f, 0.52f, 0.90f, 0.96f, 0.98f, 1.0f,
                    SIM_TR("SWAP", "СМЕНА"));
    } else {
        st_draw_btn(batch, L.btn_legs, fs * 0.88f,
                    legs_on ? 0.14f : 0.08f, legs_on ? 0.48f : 0.12f, legs_on ? 0.24f : 0.17f, 0.88f,
                    0.95f, 1.0f, 0.95f, SIM_TR("LEGS", "ОПОР"));
    }
    st_draw_btn(batch, L.btn_solar, fs * 0.86f,
                solar_on ? 0.12f : 0.08f, solar_on ? 0.34f : 0.12f, solar_on ? 0.60f : 0.17f, 0.88f,
                0.92f, 0.96f, 1.0f, SIM_TR("SOLAR", "ПАНЕЛ"));

    if (is_rov) {
        bool brk = t->rover_brake_toggle;
        st_draw_btn(batch, L.btn_stage, fs * 1.08f,
                    brk ? 0.72f : 0.46f, brk ? 0.16f : 0.18f, 0.14f, 0.92f,
                    1.0f, 0.96f, 0.92f, brk ? SIM_TR("BRAKE:ON", "ТОРМ:ВКЛ") : SIM_TR("BRAKE", "ТОРМОЗ"));
    } else {
        st_draw_btn(batch, L.btn_stage, fs * 1.12f,
                    chute_ready ? 0.16f : 0.68f,
                    chute_ready ? 0.52f : 0.24f,
                    chute_ready ? 0.26f : 0.10f, 0.92f,
                    1.0f, 0.96f, 0.92f, chute_ready ? SIM_TR("CHUTE", "ПАРАШУТ") : SIM_TR("STAGE", "СТУПЕНЬ"));
    }

    if (!in_map) {
        st_draw_stick(t, &L, batch);
        if (is_rov) {
            st_draw_btn(batch, L.thr_full, fs * 0.82f,
                        t->rover_turbo_toggle ? 0.68f : 0.16f,
                        t->rover_turbo_toggle ? 0.44f : 0.32f,
                        0.12f, 0.90f, 1.0f, 0.98f, 0.90f,
                        SIM_TR("TURBO", "ТУРБО"));
            st_draw_btn(batch, L.thr_cut, fs * 0.82f,
                        t->rover_brake_toggle ? 0.68f : 0.44f, 0.14f, 0.14f, 0.90f,
                        1.0f, 0.92f, 0.92f, SIM_TR("STOP", "СТОП"));
        } else {
            st_draw_btn(batch, L.roll_q, fs * 0.92f,
                        (t->roll_cmd < -0.5f) ? 0.28f : 0.08f, (t->roll_cmd < -0.5f) ? 0.48f : 0.14f, 0.24f, 0.86f,
                        0.94f, 0.98f, 1.0f, SIM_TR("ROL-", "КРН-"));
            st_draw_btn(batch, L.roll_e, fs * 0.92f,
                        (t->roll_cmd > 0.5f) ? 0.28f : 0.08f, (t->roll_cmd > 0.5f) ? 0.48f : 0.14f, 0.24f, 0.86f,
                        0.94f, 0.98f, 1.0f, SIM_TR("ROL+", "КРН+"));
            st_draw_btn(batch, L.thr_full, fs * 0.90f, 0.14f, 0.42f, 0.20f, 0.86f, 0.95f, 1.0f, 0.92f, "100%");
            st_draw_btn(batch, L.thr_cut,  fs * 0.90f, 0.46f, 0.14f, 0.14f, 0.86f, 1.0f, 0.92f, 0.92f, SIM_TR("CUT", "СТОП"));
        }
    }
}
