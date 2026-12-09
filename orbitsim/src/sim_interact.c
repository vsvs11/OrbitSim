#include "sim_interact.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ============================================================================
 * Internal Math & Projection Helpers
 * ============================================================================ */

static const char *si_part_type_name(SimPartType t) {
    switch (t) {
    case SIM_PART_CAPSULE:   return "CAPSULE";
    case SIM_PART_TANK:      return "PROP TANK";
    case SIM_PART_ENGINE:    return "ENGINE";
    case SIM_PART_BOOSTER:   return "BOOSTER";
    case SIM_PART_DECOUPLER: return "DECOUPLER";
    case SIM_PART_FAIRING:   return "FAIRING";
    case SIM_PART_FIN:       return "AERO FIN";
    case SIM_PART_PARACHUTE:        return "PARACHUTE";
    case SIM_PART_LANDING_LEG:      return "LANDING LEG";
    case SIM_PART_SOLAR_PANEL:      return "SOLAR ARRAY";
    case SIM_PART_HEAT_SHIELD:      return "HEAT SHIELD";
    case SIM_PART_RADIAL_DECOUPLER: return "RADIAL PYLON";
    case SIM_PART_DOCKING_PORT:     return "DOCKING PORT";
    case SIM_PART_SCIENCE_LAB:      return "SCIENCE LAB";
    case SIM_PART_HAB_MODULE:       return "HABITAT MODULE";
    case SIM_PART_RTG:              return "NUCLEAR RTG";
    case SIM_PART_RCS_BLOCK:        return "RCS THRUSTER";
    default:                        return "PART";
    }
}

static const char *si_chute_state_name(SimChuteState cs) {
    switch (cs) {
    case SIM_CHUTE_STOWED:   return "STOWED";
    case SIM_CHUTE_ARMED:    return "ARMED";
    case SIM_CHUTE_REEFED:   return "REEFED";
    case SIM_CHUTE_DEPLOYED:   return "OPEN";
    case SIM_CHUTE_COLLAPSING: return "DEFLATING";
    case SIM_CHUTE_RIPPED:     return "RIPPED!";
    case SIM_CHUTE_CUT:        return "CUT";
    default:                 return "---";
    }
}

static bool si_project_to_px(const Mat4f *vp, float x, float y, float z,
                             float win_w, float win_h,
                             float *out_px, float *out_py, float *out_w) {
    float cx = vp->m[0] * x + vp->m[4] * y + vp->m[8]  * z + vp->m[12];
    float cy = vp->m[1] * x + vp->m[5] * y + vp->m[9]  * z + vp->m[13];
    float cw = vp->m[3] * x + vp->m[7] * y + vp->m[11] * z + vp->m[15];
    if (cw <= 0.05f) return false;
    float ndc_x = cx / cw;
    float ndc_y = cy / cw;
    if (ndc_x < -1.2f || ndc_x > 1.2f || ndc_y < -1.2f || ndc_y > 1.2f) return false;
    *out_px = (ndc_x * 0.5f + 0.5f) * win_w;
    *out_py = (ndc_y * 0.5f + 0.5f) * win_h;
    if (out_w) *out_w = cw;
    return true;
}

static bool si_ray_sphere_hit(Vec3d ro, Vec3d rd, Vec3d center, double radius, double *out_t) {
    Vec3d oc = vec3d_sub(ro, center);
    double b = vec3d_dot(oc, rd);
    double c = vec3d_dot(oc, oc) - radius * radius;
    double disc = b * b - c;
    if (disc < 0.0) return false;
    double s = sqrt(disc);
    double t = -b - s;
    if (t < 0.05) t = -b + s;
    if (t < 0.05) return false;
    if (out_t) *out_t = t;
    return true;
}

/* Ray vs vertical finite cylinder along local +Y in [y0, y1] centered at (cx, cz) */
static bool si_ray_cylinder_hit(Vec3d ro, Vec3d rd, double cx, double cz,
                                double y0, double y1, double rad, double *out_t) {
    double ox = ro.x - cx, oz = ro.z - cz;
    double a = rd.x * rd.x + rd.z * rd.z;
    double b = 2.0 * (ox * rd.x + oz * rd.z);
    double c = ox * ox + oz * oz - rad * rad;

    double best_t = 1.0e30;
    bool hit = false;

    if (a > 1.0e-9) {
        double disc = b * b - 4.0 * a * c;
        if (disc >= 0.0) {
            double sd = sqrt(disc);
            double ts[2] = { (-b - sd) / (2.0 * a), (-b + sd) / (2.0 * a) };
            for (int k = 0; k < 2; ++k) {
                if (ts[k] > 0.05 && ts[k] < best_t) {
                    double hy = ro.y + rd.y * ts[k];
                    if (hy >= y0 && hy <= y1) {
                        best_t = ts[k];
                        hit = true;
                    }
                }
            }
        }
    }

    /* Check top & bottom endcaps */
    if (fabs(rd.y) > 1.0e-7) {
        double ys[2] = { y0, y1 };
        for (int k = 0; k < 2; ++k) {
            double t = (ys[k] - ro.y) / rd.y;
            if (t > 0.05 && t < best_t) {
                double hx = (ro.x + rd.x * t) - cx;
                double hz = (ro.z + rd.z * t) - cz;
                if (hx * hx + hz * hz <= rad * rad) {
                    best_t = t;
                    hit = true;
                }
            }
        }
    }

    if (hit && out_t) *out_t = best_t;
    return hit;
}

static void si_menu_reset(SimContextMenu *m, SimPickKind kind, float mx, float my,
                          float win_w, float win_h, const char *title, const char *subtitle) {
    memset(m, 0, sizeof(*m));
    m->open = true;
    m->kind = kind;
    m->width_px = 244.0f;
    m->row_h_px = 24.0f;
    m->entity_idx = -1;
    m->part_idx = -1;
    m->body_idx = -1;
    m->hovered_item = -1;
    snprintf(m->title, sizeof(m->title), "%s", title ? title : "MENU");
    snprintf(m->subtitle, sizeof(m->subtitle), "%s", subtitle ? subtitle : "");

    /* Keep menu comfortably inside viewport */
    float x = mx + 10.0f;
    float y = my + 8.0f;
    if (x + m->width_px > win_w - 10.0f) x = win_w - m->width_px - 10.0f;
    if (y + 185.0f > win_h - 10.0f) y = win_h - 185.0f;
    if (x < 10.0f) x = 10.0f;
    if (y < 68.0f) y = 68.0f;
    m->x_px = x;
    m->y_px = y;
}

static void si_menu_add_item(SimContextMenu *m, SimCtxAction act, const char *label) {
    if (m->item_count >= SIM_CTX_MAX_ITEMS) return;
    SimCtxItem *it = &m->items[m->item_count++];
    it->action = act;
    snprintf(it->label, sizeof(it->label), "%s", label ? label : "");
}

static void si_vessel_list_rect(float win_w, float *out_x, float *out_y, float *out_w, float *out_h) {
    *out_w = 336.0f;
    *out_h = 268.0f;
    *out_x = win_w - (*out_w) - 38.0f;
    *out_y = 258.0f;
}

/* ============================================================================
 * Camera Controller (ORBIT / FREE / CHASE)
 * ============================================================================ */

void sim_interact_init(SimInteractState *st) {
    memset(st, 0, sizeof(*st));
    st->cam.mode = SIM_CAM_ORBIT;
    st->cam.orbit_dist_m = 105.0;
    st->cam.orbit_yaw = 0.55;
    st->cam.orbit_pitch = 0.22;
    st->cam.free_offset_m = vec3d_make(35.0, 22.0, 55.0);
    st->cam.free_speed_mps = 36.0;
    st->target_body_idx = -1;
    st->list_show_debris = true;
}

const char *sim_cam_mode_name(SimFlightCamMode mode) {
    switch (mode) {
    case SIM_CAM_ORBIT: return "ORBIT";
    case SIM_CAM_FREE:  return "FREE";
    case SIM_CAM_CHASE: return "CHASE";
    case SIM_CAM_IVA:   return "IVA";
    default:            return "ORBIT";
    }
}

SimFlightCamMode sim_interact_cycle_camera(SimInteractState *st,
                                           const SimWorld *w,
                                           Vec3d current_cam_pos_m) {
    SimFlightCamMode next = (SimFlightCamMode)(((int)st->cam.mode + 1) % 4);
    const SimWorldEntity *act = sim_world_active_const(w);
    if (next == SIM_CAM_IVA && !act) {
        next = SIM_CAM_ORBIT;
    }
    if (next == SIM_CAM_IVA) {
        sim_interact_close_menu(st);
    }

    if (next == SIM_CAM_FREE && act) {
        /* Seamlessly seed FREE camera at the exact current camera position facing the rocket */
        Vec3d east, north, up;
        sim_vessel_enu_basis(&act->vessel, &w->solar, &east, &north, &up);
        Vec3d rel = vec3d_sub(current_cam_pos_m, act->vessel.pos_m);
        st->cam.free_offset_m = vec3d_make(vec3d_dot(rel, east),
                                           vec3d_dot(rel, up),
                                           vec3d_dot(rel, north));
        Vec3d to_v = vec3d_norm(vec3d_scale(st->cam.free_offset_m, -1.0));
        if (vec3d_len(to_v) > 0.5) {
            st->cam.free_yaw = atan2(to_v.x, to_v.z);
            st->cam.free_pitch = asin(sim_clampf((float)to_v.y, -0.99f, 0.99f));
        }
    }

    st->cam.mode = next;
    return next;
}

void sim_cam_ctrl_mouse_look(SimCamController *c, double dx_px, double dy_px) {
    if (c->mode == SIM_CAM_FREE) {
        c->free_yaw -= dx_px * 0.0055;
        c->free_pitch -= dy_px * 0.0055;
        if (c->free_pitch >  1.48) c->free_pitch =  1.48;
        if (c->free_pitch < -1.48) c->free_pitch = -1.48;
    } else {
        c->orbit_yaw -= dx_px * 0.006;
        c->orbit_pitch += dy_px * 0.006;
        if (c->orbit_pitch >  1.48) c->orbit_pitch =  1.48;
        if (c->orbit_pitch < -1.48) c->orbit_pitch = -1.48;
    }
}

void sim_cam_ctrl_zoom(SimCamController *c, double wheel_y) {
    if (c->mode == SIM_CAM_FREE) {
        if (wheel_y > 0.0) c->free_speed_mps *= 1.25;
        if (wheel_y < 0.0) c->free_speed_mps *= 0.80;
        if (c->free_speed_mps < 4.0)    c->free_speed_mps = 4.0;
        if (c->free_speed_mps > 1200.0) c->free_speed_mps = 1200.0;
    } else {
        if (wheel_y > 0.0) c->orbit_dist_m *= 0.86;
        if (wheel_y < 0.0) c->orbit_dist_m *= 1.16;
        if (c->orbit_dist_m < 4.5)    c->orbit_dist_m = 4.5;
        if (c->orbit_dist_m > 4500.0) c->orbit_dist_m = 4500.0;
    }
}

static void si_cam_pan_bounds(const SimWorld *w, double *out_lo, double *out_hi) {
    double active_h = 35.0;
    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    if (act && act->vessel.bp.stage_count > 0) {
        active_h = act->vessel.bp.stage_top_y_m[act->vessel.bp.stage_count - 1] -
                   sim_vessel_active_bottom_y(&act->vessel);
        if (active_h < 6.0) active_h = 6.0;
    }
    *out_lo = -active_h * 0.55 - 8.0;
    *out_hi =  active_h * 0.72 + 12.0;
}

void sim_cam_ctrl_pan_y(SimCamController *c, const SimWorld *w, double dy_px) {
    if (!c) return;
    double lo = -20.0, hi = 30.0;
    si_cam_pan_bounds(w, &lo, &hi);
    double pan_scale = 0.055 * fmax(c->orbit_dist_m / 36.0, 0.25);
    c->orbit_pan_y_m += dy_px * pan_scale;
    if (c->orbit_pan_y_m < lo) c->orbit_pan_y_m = lo;
    if (c->orbit_pan_y_m > hi) c->orbit_pan_y_m = hi;
}

float sim_cam_ctrl_get_pan_y_01(const SimCamController *c, const SimWorld *w) {
    if (!c) return 0.5f;
    if (c->mode == SIM_CAM_FREE) {
        double t = 0.5 - c->free_offset_m.y / 300.0;
        return sim_clampf((float)t, 0.0f, 1.0f);
    }
    double lo = -20.0, hi = 30.0;
    si_cam_pan_bounds(w, &lo, &hi);
    double span = fmax(hi - lo, 1.0);
    return sim_clampf((float)((hi - c->orbit_pan_y_m) / span), 0.0f, 1.0f);
}

void sim_cam_ctrl_set_pan_y_01(SimCamController *c, const SimWorld *w, float pos_01) {
    if (!c) return;
    float p = sim_clampf(pos_01, 0.0f, 1.0f);
    if (c->mode == SIM_CAM_FREE) {
        c->free_offset_m.y = (0.5 - (double)p) * 300.0;
        return;
    }
    double lo = -20.0, hi = 30.0;
    si_cam_pan_bounds(w, &lo, &hi);
    c->orbit_pan_y_m = hi - (double)p * (hi - lo);
}

void sim_cam_ctrl_step_free(SimCamController *c, const SimWorld *w, double dt_s,
                            double fwd_in, double right_in, double up_in, bool boost) {
    (void)w;
    if (c->mode != SIM_CAM_FREE) return;

    double cp = cos(c->free_pitch);
    Vec3d fwd = vec3d_make(cp * sin(c->free_yaw), sin(c->free_pitch), cp * cos(c->free_yaw));
    Vec3d up  = vec3d_make(0.0, 1.0, 0.0);
    Vec3d right = vec3d_norm(vec3d_cross(fwd, up));

    double spd = c->free_speed_mps * (boost ? 7.5 : 1.0);
    Vec3d move = vec3d_add(vec3d_scale(fwd, fwd_in),
                 vec3d_add(vec3d_scale(right, right_in), vec3d_scale(up, up_in)));
    double mlen = vec3d_len(move);
    if (mlen > 1.0) move = vec3d_scale(move, 1.0 / mlen);

    c->free_offset_m = vec3d_add(c->free_offset_m, vec3d_scale(move, spd * dt_s));
    /* Keep within 12 km of vessel to preserve local meter-scale precision */
    double d = vec3d_len(c->free_offset_m);
    if (d > 12000.0) {
        c->free_offset_m = vec3d_scale(c->free_offset_m, 12000.0 / d);
    }
}

void sim_cam_ctrl_compute_view(const SimCamController *c, const SimWorld *w,
                               Vec3d *out_cam_pos_m, Mat4f *out_view_mat) {
    const SimWorldEntity *act = sim_world_active_const(w);
    if (!act) {
        *out_cam_pos_m = vec3d_make(0.0, 0.0, 100.0);
        *out_view_mat = mat4f_identity();
        return;
    }
    const SimVessel *v = &act->vessel;
    Vec3d east, north, up;
    sim_vessel_enu_basis(v, &w->solar, &east, &north, &up);

    if (c->mode == SIM_CAM_FREE) {
        Vec3d world_off = vec3d_add(
            vec3d_scale(east,  c->free_offset_m.x),
            vec3d_add(vec3d_scale(up, c->free_offset_m.y),
                      vec3d_scale(north, c->free_offset_m.z)));
        *out_cam_pos_m = vec3d_add(v->pos_m, world_off);

        double cp = cos(c->free_pitch);
        Vec3d fwd_enu = vec3d_make(cp * sin(c->free_yaw), sin(c->free_pitch), cp * cos(c->free_yaw));
        Vec3d fwd_w = vec3d_add(
            vec3d_scale(east,  fwd_enu.x),
            vec3d_add(vec3d_scale(up, fwd_enu.y),
                      vec3d_scale(north, fwd_enu.z)));
        *out_view_mat = mat4f_look_dir_origin(fwd_w, up);
        return;
    }

    double active_h = v->bp.stage_top_y_m[v->bp.stage_count - 1] - sim_vessel_active_bottom_y(v);
    double pan_lo = -active_h * 0.55 - 8.0;
    double pan_hi =  active_h * 0.72 + 12.0;
    double clamped_pan = c->orbit_pan_y_m;
    if (clamped_pan < pan_lo) clamped_pan = pan_lo;
    if (clamped_pan > pan_hi) clamped_pan = pan_hi;
    Vec3d nose_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
    double tgt_h = v->is_rover ? 1.15 : (active_h * 0.42);
    Vec3d target_m = vec3d_add(v->pos_m, vec3d_scale(nose_w, tgt_h + clamped_pan));

    /* Subtle tactile buffeting shake during reentry plasma, Max-Q, liftoff & impacts */
    if (!w->solar.paused && w->cam_shake_amp > 0.015) {
        double t = w->solar.sim_time_s;
        double amp = fmin(c->orbit_dist_m * 0.0075, 0.78) * w->cam_shake_amp;
        double sx = sin(t * 47.3) * 0.65 + cos(t * 79.1) * 0.35;
        double sy = cos(t * 53.7) * 0.60 + sin(t * 91.3) * 0.40;
        double sz = sin(t * 61.9 + 1.1) * 0.65 + cos(t * 83.7) * 0.35;
        Vec3d jitter = vec3d_add(vec3d_scale(east, sx * amp),
                       vec3d_add(vec3d_scale(up, sy * amp),
                                 vec3d_scale(north, sz * amp)));
        target_m = vec3d_add(target_m, jitter);
    }

    if (c->mode == SIM_CAM_CHASE) {
        /* Chase frame rotates with the spacecraft hull */
        Vec3d bx = quatd_rotate_vec3(v->att, vec3d_make(1.0, 0.0, 0.0));
        Vec3d by = nose_w;
        Vec3d bz = quatd_rotate_vec3(v->att, vec3d_make(0.0, 0.0, 1.0));
        double cp = cos(c->orbit_pitch);
        Vec3d off = vec3d_add(
            vec3d_scale(bx, c->orbit_dist_m * cp * sin(c->orbit_yaw)),
            vec3d_add(vec3d_scale(by, c->orbit_dist_m * sin(c->orbit_pitch)),
                      vec3d_scale(bz, c->orbit_dist_m * cp * cos(c->orbit_yaw))));
        *out_cam_pos_m = vec3d_add(target_m, off);
        *out_view_mat = mat4f_look_dir_origin(vec3d_sub(target_m, *out_cam_pos_m), by);
        return;
    }

    /* Default SIM_CAM_ORBIT: ENU horizon-locked orbital camera around vessel */
    double cp = cos(c->orbit_pitch);
    Vec3d off = vec3d_add(
        vec3d_scale(east,  c->orbit_dist_m * cp * sin(c->orbit_yaw)),
        vec3d_add(vec3d_scale(up, c->orbit_dist_m * sin(c->orbit_pitch)),
                  vec3d_scale(north, c->orbit_dist_m * cp * cos(c->orbit_yaw))));
    Vec3d cp_m = vec3d_add(target_m, off);
    const SimCelestialBody *cb = &w->solar.bodies[v->soi_body];
    if (sim_body_is_solid(cb->surface_type) && v->altitude_m < 5000.0) {
        Vec3d crel = vec3d_sub(cp_m, cb->pos_m);
        double cr = vec3d_len(crel);
        if (cr > 100.0 && cr < cb->radius_m + 5200.0) {
            Vec3d cu_w = vec3d_scale(crel, 1.0 / cr);
            Vec3d cu_l = quatd_rotate_vec3(sim_quatd_conj(cb->rot_quat), cu_w);
            double gh = sim_terrain_height_dir_m(v->soi_body, cb->surface_type, cb->radius_m, cu_l);
            double min_cr = cb->radius_m + gh + 1.25;
            if (cr < min_cr) {
                cp_m = vec3d_add(cb->pos_m, vec3d_scale(cu_w, min_cr));
            }
        }
    }
    *out_cam_pos_m = cp_m;
    *out_view_mat = mat4f_look_dir_origin(vec3d_sub(target_m, cp_m), up);
}

/* ============================================================================
 * Screen-to-World Ray & Interactive Picking (MAP Orbit/Bodies + 3D Parts/Vessels)
 * ============================================================================ */

Vec3d sim_interact_screen_ray(float mx, float my, float win_w, float win_h,
                              const Mat4f *view_mat, double fov_y_rad) {
    double ndc_x = ((double)mx / fmax((double)win_w, 1.0)) * 2.0 - 1.0;
    double ndc_y = ((double)my / fmax((double)win_h, 1.0)) * 2.0 - 1.0;
    double aspect = fmax((double)win_w, 1.0) / fmax((double)win_h, 1.0);
    double tan_half = tan(fov_y_rad * 0.5);

    Vec3d right = vec3d_make((double)view_mat->m[0],  (double)view_mat->m[4],  (double)view_mat->m[8]);
    Vec3d up    = vec3d_make((double)view_mat->m[1],  (double)view_mat->m[5],  (double)view_mat->m[9]);
    Vec3d fwd   = vec3d_make(-(double)view_mat->m[2], -(double)view_mat->m[6], -(double)view_mat->m[10]);

    /* Note: Vulkan screen Y goes top->down, matching -up in sky.frag */
    Vec3d dir = vec3d_add(fwd, vec3d_add(vec3d_scale(right, ndc_x * aspect * tan_half),
                                         vec3d_scale(up,   -ndc_y * tan_half)));
    return vec3d_norm(dir);
}

void sim_interact_close_menu(SimInteractState *st) {
    st->menu.open = false;
    st->menu.hovered_item = -1;
}

void sim_interact_update(SimInteractState *st, SimWorld *w, float mx, float my) {
    st->mouse_x = mx;
    st->mouse_y = my;

    /* Update hover state on open context menu */
    st->menu.hovered_item = -1;
    if (st->menu.open) {
        float y0 = st->menu.y_px + 42.0f;
        if (mx >= st->menu.x_px && mx <= st->menu.x_px + st->menu.width_px && my >= y0) {
            int idx = (int)((my - y0) / st->menu.row_h_px);
            if (idx >= 0 && (uint32_t)idx < st->menu.item_count) {
                st->menu.hovered_item = idx;
            }
        }
    }

    /* Progressive auto-slowdown for MAP "Warp to Point" */
    if (st->warp_to_active && w) {
        double rem = st->warp_target_ut_s - w->solar.sim_time_s;
        if (rem <= 1.0) {
            w->solar.warp_index = 0;
            st->warp_to_active = false;
        } else {
            /* Pick highest safe warp index whose 2-second step stays below remaining time */
            int32_t best = 0;
            for (int32_t i = 0; i < 6; ++i) {
                if (SIM_WARP_TABLE[i] * 2.5 < rem) best = i;
            }
            if (w->solar.warp_index > best) {
                w->solar.warp_index = best;
            }
        }
    }
}

static bool si_execute_menu_action(SimInteractState *st, SimWorld *w, SimCtxAction act,
                                   SimInteractEvent *out_ev) {
    SimInteractEvent ev;
    memset(&ev, 0, sizeof(ev));
    ev.action = act;
    ev.entity_idx = st->menu.entity_idx;
    ev.part_idx = st->menu.part_idx;
    ev.body_idx = st->menu.body_idx;
    ev.orbit_dt_s = st->menu.orbit_dt_s;
    ev.orbit_nu_rad = st->menu.orbit_nu_rad;
    ev.orbit_rel_pos_m = st->menu.orbit_rel_pos_m;

    SimWorldEntity *active_e = sim_world_active(w);

    switch (act) {
    case SIM_ACT_CREATE_MANEUVER:
        st->has_orbit_marker = true;
        st->orbit_marker_rel_m = ev.orbit_rel_pos_m;
        st->orbit_marker_soi = active_e ? active_e->vessel.soi_body : SIM_BODY_EARTH;
        break;
    case SIM_ACT_WARP_TO_POINT:
        if (ev.orbit_dt_s > 2.0) {
            st->warp_to_active = true;
            st->warp_target_ut_s = w->solar.sim_time_s + ev.orbit_dt_s;
            w->solar.paused = false;
            /* Step up warp safely */
            int32_t best = 1;
            for (int32_t i = 1; i < 6; ++i) {
                if (SIM_WARP_TABLE[i] * 3.0 < ev.orbit_dt_s) best = i;
            }
            w->solar.warp_index = best;
        }
        break;
    case SIM_ACT_SET_TARGET_BODY:
        w->target_idx = -1;
        st->target_body_idx = ev.body_idx;
        break;
    case SIM_ACT_SET_TARGET_ENTITY:
    case SIM_ACT_GNC_DOCK_ENTITY:
        if (sim_world_set_target(w, ev.entity_idx)) {
            st->target_body_idx = -1;
        }
        break;
    case SIM_ACT_SWITCH_ENTITY:
        sim_world_switch_active(w, ev.entity_idx);
        break;
    case SIM_ACT_PART_STAGE:
        sim_world_stage_active(w);
        break;
    case SIM_ACT_PART_TRANSFER_FUEL:
        if (active_e && ev.part_idx >= 0 && ev.part_idx < active_e->vessel.bp.part_count) {
            int32_t src_stg = active_e->vessel.bp.parts[ev.part_idx].stage_idx;
            int32_t dst_stg = active_e->vessel.current_stage;
            if (src_stg != dst_stg && active_e->vessel.stage_fuel_kg[src_stg] > 1.0) {
                double room = active_e->vessel.bp.stage_fuel_cap_kg[dst_stg] -
                              active_e->vessel.stage_fuel_kg[dst_stg];
                double xfer = fmin(room, active_e->vessel.stage_fuel_kg[src_stg] * 0.25);
                if (xfer > 1.0) {
                    active_e->vessel.stage_fuel_kg[src_stg] -= xfer;
                    active_e->vessel.stage_fuel_kg[dst_stg] += xfer;
                    sim_vessel_refresh_telemetry(&active_e->vessel, &w->solar);
                }
            }
        }
        break;
    case SIM_ACT_PART_DECOUPLE:
        sim_world_decouple_part(w, ev.part_idx);
        break;
    case SIM_ACT_PART_CHUTE_DEPLOY:
        sim_world_deploy_chute_active(w);
        break;
    case SIM_ACT_PART_CHUTE_CUT:
        sim_world_cut_chute_active(w);
        break;
    case SIM_ACT_PART_ENGINE_TOGGLE:
        sim_world_toggle_engine_active(w);
        break;
    case SIM_ACT_PART_TVC_TOGGLE:
        sim_world_toggle_tvc_active(w);
        break;
    case SIM_ACT_PART_DUMP_FUEL:
        sim_world_dump_fuel_part(w, ev.part_idx);
        break;
    case SIM_ACT_PART_TOGGLE_RCS:
        if (active_e) active_e->rcs.enabled = !active_e->rcs.enabled;
        break;
    case SIM_ACT_PART_TOGGLE_SAS:
        if (active_e) active_e->vessel.sas_damp = !active_e->vessel.sas_damp;
        break;
    case SIM_ACT_FOCUS_BODY:
    default:
        break;
    }

    sim_interact_close_menu(st);
    if (out_ev) *out_ev = ev;
    return true;
}

static bool si_handle_vessel_list_click(SimInteractState *st, SimWorld *w,
                                        float mx, float my, float win_w,
                                        SimInteractEvent *out_ev) {
    if (!st->show_vessel_list) return false;
    float lx, ly, lw, lh;
    si_vessel_list_rect(win_w, &lx, &ly, &lw, &lh);
    if (mx < lx || mx > lx + lw || my < ly || my > ly + lh) return false;

    /* Header: [<] [>] paging + DEBRIS filter toggle */
    if (my < ly + 26.0f) {
        if (mx >= lx + lw - 142.0f && mx < lx + lw - 120.0f) {
            if (st->list_scroll > 0) st->list_scroll--;
        } else if (mx >= lx + lw - 118.0f && mx < lx + lw - 96.0f) {
            st->list_scroll++;
        } else if (mx >= lx + lw - 94.0f) {
            st->list_show_debris = !st->list_show_debris;
            st->list_scroll = 0;
        }
        return true;
    }

    int row = (int)((my - (ly + 30.0f)) / 22.0f);
    if (row < 0 || row >= (int)SIM_LIST_MAX_VISIBLE) return true;

    int seen = 0;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        const SimWorldEntity *e = &w->entities[i];
        if (!e->active) continue;
        if (!st->list_show_debris && e->kind != SIM_ENTITY_VESSEL) continue;
        if (seen == row + st->list_scroll) {
            bool click_dock = (mx >= lx + lw - 48.0f);
            bool click_tgt  = (mx >= lx + lw - 88.0f && mx < lx + lw - 48.0f);
            if (click_dock && (int32_t)i != w->active_idx) {
                sim_world_set_target(w, (int32_t)i);
                st->target_body_idx = -1;
                if (out_ev) {
                    memset(out_ev, 0, sizeof(*out_ev));
                    out_ev->action = SIM_ACT_GNC_DOCK_ENTITY;
                    out_ev->entity_idx = (int32_t)i;
                }
            } else if (click_tgt && (int32_t)i != w->active_idx) {
                sim_world_set_target(w, (int32_t)i);
                st->target_body_idx = -1;
                if (out_ev) {
                    memset(out_ev, 0, sizeof(*out_ev));
                    out_ev->action = SIM_ACT_SET_TARGET_ENTITY;
                    out_ev->entity_idx = (int32_t)i;
                }
            } else {
                sim_world_switch_active(w, (int32_t)i);
                if (out_ev) {
                    memset(out_ev, 0, sizeof(*out_ev));
                    out_ev->action = SIM_ACT_SWITCH_ENTITY;
                    out_ev->entity_idx = (int32_t)i;
                }
            }
            return true;
        }
        seen++;
    }
    return true;
}

static bool si_pick_map_orbit(SimInteractState *st, const SimWorld *w,
                              float mx, float my, float win_w, float win_h,
                              Vec3d cam_pos_m, const Mat4f *vp_macro, double render_scale) {
    const SimWorldEntity *act = sim_world_active_const(w);
    if (!act || !act->vessel.orbit.valid) return false;
    const SimVessel *v = &act->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
    if (!sim_orbit_can_rails(&v->orbit)) return false;

    double span_s = v->orbit.period_s;
    if (v->orbit.is_hyperbolic) {
        double v_approx = fmax(v->orb_speed_mps, 200.0);
        span_s = fmax(600.0, fmin((b->soi_radius_m * 1.1) / v_approx, 30.0 * SIM_DAY_S));
    }
    if (span_s < 10.0) return false;

    const int N = 128;
    double best_d2 = 16.0 * 16.0; /* 16 px screen pick radius */
    double best_dt = 0.0;
    Vec3d best_rel = {0, 0, 0};
    bool found = false;

    for (int i = 1; i <= N; ++i) {
        double dt = span_s * ((double)i / (double)N);
        Vec3d r_rel, v_rel;
        sim_orbit_propagate_on_rails(&v->orbit, b->mu_m3s2, dt, &r_rel, &v_rel);
        Vec3d world_p = vec3d_add(b->pos_m, r_rel);
        Vec3d sc_p = vec3d_scale(vec3d_sub(world_p, cam_pos_m), render_scale);

        float sx, sy, sw;
        if (!si_project_to_px(vp_macro, (float)sc_p.x, (float)sc_p.y, (float)sc_p.z,
                              win_w, win_h, &sx, &sy, &sw)) {
            continue;
        }
        double dx = (double)sx - (double)mx;
        double dy = (double)sy - (double)my;
        double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            best_dt = dt;
            best_rel = r_rel;
            found = true;
        }
    }

    if (!found) return false;

    double alt_km = (vec3d_len(best_rel) - b->radius_m) * 1.0e-3;
    char sub[48];
    snprintf(sub, sizeof(sub), "T+%.0fS  ALT %.1f KM", best_dt, alt_km);
    si_menu_reset(&st->menu, SIM_PICK_ORBIT_POINT, mx, my, win_w, win_h, "ORBIT NODE", sub);
    st->menu.body_idx = v->soi_body;
    st->menu.orbit_dt_s = best_dt;
    st->menu.orbit_rel_pos_m = best_rel;
    st->menu.orbit_nu_rad = atan2(vec3d_dot(best_rel, v->orbit.q_hat),
                                  vec3d_dot(best_rel, v->orbit.p_hat));

    si_menu_add_item(&st->menu, SIM_ACT_CREATE_MANEUVER, "[ CREATE MANEUVER ]");
    si_menu_add_item(&st->menu, SIM_ACT_WARP_TO_POINT,   "[ WARP TO POINT ]");
    si_menu_add_item(&st->menu, SIM_ACT_SET_TARGET_BODY, "[ TARGET SOI BODY ]");
    return true;
}

static bool si_pick_map_entity_or_body(SimInteractState *st, const SimWorld *w,
                                       float mx, float my, float win_w, float win_h,
                                       Vec3d cam_pos_m, const Mat4f *vp_macro, double render_scale) {
    /* 1. Check non-active world entities first */
    double best_d2 = 18.0 * 18.0;
    int32_t best_ent = -1;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (!w->entities[i].active || (int32_t)i == w->active_idx) continue;
        Vec3d sc_p = vec3d_scale(vec3d_sub(w->entities[i].vessel.pos_m, cam_pos_m), render_scale);
        float sx, sy, sw;
        if (!si_project_to_px(vp_macro, (float)sc_p.x, (float)sc_p.y, (float)sc_p.z,
                              win_w, win_h, &sx, &sy, &sw)) continue;
        double dx = (double)sx - (double)mx, dy = (double)sy - (double)my;
        double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best_d2 = d2; best_ent = (int32_t)i; }
    }
    if (best_ent >= 0) {
        const SimWorldEntity *e = &w->entities[best_ent];
        char sub[48];
        snprintf(sub, sizeof(sub), "ALT %.1f KM  %s", e->vessel.altitude_m * 1.0e-3,
                 w->solar.bodies[e->vessel.soi_body].name);
        si_menu_reset(&st->menu, SIM_PICK_WORLD_ENTITY, mx, my, win_w, win_h, e->name, sub);
        st->menu.entity_idx = best_ent;
        si_menu_add_item(&st->menu, SIM_ACT_SWITCH_ENTITY,     "[ SWITCH VESSEL ]");
        si_menu_add_item(&st->menu, SIM_ACT_SET_TARGET_ENTITY, "[ SET AS TARGET ]");
        si_menu_add_item(&st->menu, SIM_ACT_GNC_DOCK_ENTITY,   "[ GNC DOCK / RDV ]");
        return true;
    }

    /* 2. Check celestial bodies */
    best_d2 = 22.0 * 22.0;
    int32_t best_body = -1;
    for (int32_t i = 0; i < SIM_BODY_COUNT; ++i) {
        const SimCelestialBody *b = &w->solar.bodies[i];
        Vec3d sc_p = vec3d_scale(vec3d_sub(b->pos_m, cam_pos_m), render_scale);
        float sx, sy, sw;
        if (!si_project_to_px(vp_macro, (float)sc_p.x, (float)sc_p.y, (float)sc_p.z,
                              win_w, win_h, &sx, &sy, &sw)) continue;
        double dx = (double)sx - (double)mx, dy = (double)sy - (double)my;
        double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best_d2 = d2; best_body = i; }
    }
    if (best_body >= 0) {
        const SimCelestialBody *b = &w->solar.bodies[best_body];
        char sub[48];
        snprintf(sub, sizeof(sub), "R=%.0f KM", b->radius_m * 1.0e-3);
        si_menu_reset(&st->menu, SIM_PICK_BODY, mx, my, win_w, win_h, b->name, sub);
        st->menu.body_idx = best_body;
        si_menu_add_item(&st->menu, SIM_ACT_FOCUS_BODY,      "[ FOCUS MAP CAM ]");
        si_menu_add_item(&st->menu, SIM_ACT_SET_TARGET_BODY, "[ SET TARGET BODY ]");
        return true;
    }
    return false;
}

static bool si_pick_fly_3d(SimInteractState *st, const SimWorld *w,
                           float mx, float my, float win_w, float win_h,
                           Vec3d cam_pos_m, const Mat4f *view_mat, double fov_y_rad) {
    Vec3d ray_w = sim_interact_screen_ray(mx, my, win_w, win_h, view_mat, fov_y_rad);
    const SimWorldEntity *act = sim_world_active_const(w);

    /* 1. Raycast against active vessel's individual parts in vessel-local space */
    if (act) {
        const SimVessel *v = &act->vessel;
        Quatd inv_q = sim_quatd_conj(v->att);
        Vec3d ro_l = quatd_rotate_vec3(inv_q, vec3d_sub(cam_pos_m, v->pos_m));
        Vec3d rd_l = quatd_rotate_vec3(inv_q, ray_w);
        double y_shift = sim_vessel_active_bottom_y(v);

        double best_t = 1.0e30;
        int32_t best_part = -1;
        for (int i = 0; i < v->bp.part_count; ++i) {
            const SimPartSpec *p = &v->bp.parts[i];
            if (p->stage_idx < v->current_stage) continue;

            /* Skip upper-stage engines that are completely shrouded inside an interstage skirt */
            if (p->type == SIM_PART_ENGINE && p->stage_idx > v->current_stage) {
                bool shrouded = false;
                for (int j = 0; j < v->bp.part_count; ++j) {
                    const SimPartSpec *d = &v->bp.parts[j];
                    if (d->type == SIM_PART_DECOUPLER && d->stage_idx == p->stage_idx - 1) {
                        shrouded = true;
                        break;
                    }
                }
                if (shrouded) continue;
            }

            double y0 = (double)p->y_bottom_m - y_shift;
            double h_pick = (double)p->height_m;
            if (p->type == SIM_PART_DECOUPLER) {
                /* Match full visual interstage skirt height up to next tank */
                for (int j = 0; j < v->bp.part_count; ++j) {
                    const SimPartSpec *up = &v->bp.parts[j];
                    if (up->stage_idx == p->stage_idx + 1 && up->type == SIM_PART_TANK) {
                        double up_y0 = (double)up->y_bottom_m - y_shift;
                        if (up_y0 > y0 + h_pick) h_pick = up_y0 - y0;
                        break;
                    }
                }
            } else if (p->type == SIM_PART_PARACHUTE) {
                if (h_pick < 1.15) h_pick = 1.15;
            }
            double r_bot = (double)p->radius_m * 1.08;
            double r_top = (double)p->top_radius_m * 1.08;
            if (p->type == SIM_PART_PARACHUTE) {
                if (r_bot < 0.90) r_bot = 0.90;
                if (r_top < 0.90) r_top = 0.90;
            }
            if (r_bot < 0.45) r_bot = 0.45;
            if (r_top < 0.45) r_top = 0.45;

            /* Split strongly tapered parts (capsule/fairing) into 3 stepped cylinders matching cone silhouette */
            bool tapered = (fabs(r_bot - r_top) > 0.35);
            int slices = tapered ? 3 : 1;

            for (int s = 0; s < p->symmetry; ++s) {
                double ang = 2.0 * SIM_PI * (double)s / (double)p->symmetry;
                double cx = (double)p->radial_offset_m * cos(ang);
                double cz = (double)p->radial_offset_m * sin(ang);
                for (int sl = 0; sl < slices; ++sl) {
                    double f0 = (double)sl / (double)slices;
                    double f1 = (double)(sl + 1) / (double)slices;
                    double sy0 = y0 + h_pick * f0;
                    double sy1 = y0 + h_pick * f1;
                    double srad = tapered ? (r_bot + (r_top - r_bot) * (0.5 * (f0 + f1))) : fmax(r_bot, r_top);
                    double t_hit = 0.0;
                    if (si_ray_cylinder_hit(ro_l, rd_l, cx, cz, sy0, sy1, srad, &t_hit) && t_hit < best_t) {
                        best_t = t_hit;
                        best_part = i;
                    }
                }
            }
        }

        if (best_part >= 0) {
            const SimPartSpec *p = &v->bp.parts[best_part];
            char title[48], sub[48];
            snprintf(title, sizeof(title), "%s (STG %d)", si_part_type_name(p->type), p->stage_idx + 1);

            if (p->type == SIM_PART_DECOUPLER) {
                snprintf(sub, sizeof(sub), "PYRO RING  SEP -> STG %d", p->stage_idx + 2);
                si_menu_reset(&st->menu, SIM_PICK_VESSEL_PART, mx, my, win_w, win_h, title, sub);
                st->menu.entity_idx = w->active_idx;
                st->menu.part_idx = best_part;
                si_menu_add_item(&st->menu, SIM_ACT_PART_DECOUPLE, "[ DECOUPLE / FIRE ]");
                if (!v->stage_ignited) {
                    si_menu_add_item(&st->menu, SIM_ACT_PART_STAGE, "[ IGNITE STAGE ]");
                }
            } else if (p->type == SIM_PART_BOOSTER) {
                double cap = fmax(v->bp.stage_fuel_cap_kg[p->stage_idx], 1.0);
                double pct = (v->stage_fuel_kg[p->stage_idx] / cap) * 100.0;
                snprintf(sub, sizeof(sub), "FUEL %.0f%%  (X%d BOOST)", pct, p->symmetry);
                si_menu_reset(&st->menu, SIM_PICK_VESSEL_PART, mx, my, win_w, win_h, title, sub);
                st->menu.entity_idx = w->active_idx;
                st->menu.part_idx = best_part;
                si_menu_add_item(&st->menu, SIM_ACT_PART_DECOUPLE,  "[ JETTISON BOOSTERS ]");
                si_menu_add_item(&st->menu, SIM_ACT_PART_DUMP_FUEL, "[ DUMP FUEL (-25%) ]");
            } else if (p->type == SIM_PART_PARACHUTE) {
                double w_spd = vec3d_len(v->chute_wind_w);
                if (v->chute_state == SIM_CHUTE_RIPPED) {
                    const char *rr = (v->chute_rip_reason == 3U) ? "HEAT BURN"
                                   : ((v->chute_rip_reason == 2U) ? "MASS OVERLOAD" : "EXCESS SPEED");
                    snprintf(sub, sizeof(sub), "RIPPED (%s) | W:%.1f M/S", rr, w_spd);
                } else if (v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED) {
                    snprintf(sub, sizeof(sub), "%.0f/%.0fKN (%.0f%%) | W:%.1fM/S",
                             v->chute_load_n * 1e-3, v->chute_max_load_n * 1e-3,
                             v->chute_stress * 100.0, w_spd);
                } else if (v->chute_state == SIM_CHUTE_COLLAPSING) {
                    snprintf(sub, sizeof(sub), "DEFLATING %.0f%% | W:%.1fM/S",
                             v->chute_collapse * 100.0, w_spd);
                } else {
                    snprintf(sub, sizeof(sub), "CHUTE: %s | W:%.1fM/S",
                             si_chute_state_name(v->chute_state), w_spd);
                }
                si_menu_reset(&st->menu, SIM_PICK_VESSEL_PART, mx, my, win_w, win_h, title, sub);
                st->menu.entity_idx = w->active_idx;
                st->menu.part_idx = best_part;
                if (v->chute_state == SIM_CHUTE_STOWED || v->chute_state == SIM_CHUTE_REEFED) {
                    si_menu_add_item(&st->menu, SIM_ACT_PART_CHUTE_DEPLOY, "[ DEPLOY PARACHUTE ]");
                }
                if (v->chute_state == SIM_CHUTE_ARMED || v->chute_state == SIM_CHUTE_REEFED ||
                    v->chute_state == SIM_CHUTE_DEPLOYED || v->chute_state == SIM_CHUTE_COLLAPSING) {
                    si_menu_add_item(&st->menu, SIM_ACT_PART_CHUTE_CUT, "[ CUT CANOPY ]");
                }
            } else if (p->type == SIM_PART_ENGINE) {
                snprintf(sub, sizeof(sub), "THR %.0f KN | TVC:%s",
                         v->current_thrust_n * 1.0e-3, v->tvc_disabled ? "LOCK" : "FREE");
                si_menu_reset(&st->menu, SIM_PICK_VESSEL_PART, mx, my, win_w, win_h, title, sub);
                st->menu.entity_idx = w->active_idx;
                st->menu.part_idx = best_part;
                si_menu_add_item(&st->menu, SIM_ACT_PART_ENGINE_TOGGLE,
                                 v->engine_shutdown ? "[ ENGINE: OFF -> ON ]" : "[ ENGINE: ON -> OFF ]");
                si_menu_add_item(&st->menu, SIM_ACT_PART_TVC_TOGGLE,
                                 v->tvc_disabled ? "[ TVC GIMBAL: OFF ]" : "[ TVC GIMBAL: ON ]");
                if (!v->stage_ignited) {
                    si_menu_add_item(&st->menu, SIM_ACT_PART_STAGE, "[ IGNITE ENGINE ]");
                }
            } else if (p->type == SIM_PART_TANK) {
                double cap = fmax(v->bp.stage_fuel_cap_kg[p->stage_idx], 1.0);
                double pct = (v->stage_fuel_kg[p->stage_idx] / cap) * 100.0;
                snprintf(sub, sizeof(sub), "FUEL %.0f KG (%.0f%%)", v->stage_fuel_kg[p->stage_idx], pct);
                si_menu_reset(&st->menu, SIM_PICK_VESSEL_PART, mx, my, win_w, win_h, title, sub);
                st->menu.entity_idx = w->active_idx;
                st->menu.part_idx = best_part;
                if (p->stage_idx != v->current_stage) {
                    si_menu_add_item(&st->menu, SIM_ACT_PART_TRANSFER_FUEL, "[ XFER FUEL -> STG ]");
                }
                si_menu_add_item(&st->menu, SIM_ACT_PART_DUMP_FUEL, "[ DUMP FUEL (-25%) ]");
            } else if (p->type == SIM_PART_CAPSULE) {
                snprintf(sub, sizeof(sub), "SCORCH %.0f%% | RCS:%s",
                         v->heat_scorch * 100.0, act->rcs.enabled ? "ON" : "OFF");
                si_menu_reset(&st->menu, SIM_PICK_VESSEL_PART, mx, my, win_w, win_h, title, sub);
                st->menu.entity_idx = w->active_idx;
                st->menu.part_idx = best_part;
                si_menu_add_item(&st->menu, SIM_ACT_PART_TOGGLE_RCS,
                                 act->rcs.enabled ? "[ RCS: ON -> OFF ]" : "[ RCS: OFF -> ON ]");
                si_menu_add_item(&st->menu, SIM_ACT_PART_TOGGLE_SAS,
                                 v->sas_damp ? "[ SAS: ON -> OFF ]" : "[ SAS: OFF -> ON ]");
                if (sim_vessel_has_chute(v) && v->chute_state != SIM_CHUTE_CUT &&
                    v->chute_state != SIM_CHUTE_DEPLOYED) {
                    si_menu_add_item(&st->menu, SIM_ACT_PART_CHUTE_DEPLOY, "[ DEPLOY PARACHUTE ]");
                }
            } else {
                snprintf(sub, sizeof(sub), "DRY %.0f KG", p->dry_mass_kg);
                si_menu_reset(&st->menu, SIM_PICK_VESSEL_PART, mx, my, win_w, win_h, title, sub);
                st->menu.entity_idx = w->active_idx;
                st->menu.part_idx = best_part;
                si_menu_add_item(&st->menu, SIM_ACT_PART_STAGE, "[ STAGE / ACTIVATE ]");
            }
            return true;
        }
    }

    /* 2. Raycast against other physical vessels & debris in 3D space (up to 35 km) */
    double best_t = 35000.0;
    int32_t best_ent = -1;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (!w->entities[i].active || (int32_t)i == w->active_idx) continue;
        Vec3d rel = vec3d_sub(w->entities[i].vessel.pos_m, cam_pos_m);
        double dist = vec3d_len(rel);
        if (dist > 35000.0) continue;
        double pick_r = fmax(8.0, dist * 0.032);
        double t_hit = 0.0;
        if (si_ray_sphere_hit(vec3d_make(0.0, 0.0, 0.0), ray_w, rel, pick_r, &t_hit) && t_hit < best_t) {
            best_t = t_hit;
            best_ent = (int32_t)i;
        }
    }
    if (best_ent >= 0) {
        const SimWorldEntity *e = &w->entities[best_ent];
        char sub[48];
        snprintf(sub, sizeof(sub), "DIST %.0f M", best_t);
        si_menu_reset(&st->menu, SIM_PICK_WORLD_ENTITY, mx, my, win_w, win_h, e->name, sub);
        st->menu.entity_idx = best_ent;
        si_menu_add_item(&st->menu, SIM_ACT_SWITCH_ENTITY,     "[ SWITCH VESSEL ]");
        si_menu_add_item(&st->menu, SIM_ACT_SET_TARGET_ENTITY, "[ SET AS TARGET ]");
        si_menu_add_item(&st->menu, SIM_ACT_GNC_DOCK_ENTITY,   "[ GNC DOCK / RDV ]");
        return true;
    }

    return false;
}

bool sim_interact_handle_click(SimInteractState *st,
                               SimWorld *w,
                               float mx, float my,
                               float win_w, float win_h,
                               bool map_mode,
                               Vec3d cam_pos_m,
                               const Mat4f *view_mat,
                               const Mat4f *vp_macro,
                               const Mat4f *vp_local,
                               double fov_y_rad,
                               double render_scale,
                               SimInteractEvent *out_event) {
    (void)vp_local;
    if (out_event) memset(out_event, 0, sizeof(*out_event));

    /* 1. If a context menu is open, handle button hit or dismiss */
    if (st->menu.open) {
        float y0 = st->menu.y_px + 42.0f;
        float h_tot = 46.0f + (float)st->menu.item_count * st->menu.row_h_px;
        if (mx >= st->menu.x_px && mx <= st->menu.x_px + st->menu.width_px &&
            my >= st->menu.y_px && my <= st->menu.y_px + h_tot) {
            int idx = (int)((my - y0) / st->menu.row_h_px);
            if (idx >= 0 && (uint32_t)idx < st->menu.item_count) {
                return si_execute_menu_action(st, w, st->menu.items[idx].action, out_event);
            }
            return true;
        }
        sim_interact_close_menu(st);
    }

    /* 2. Check World Vessels & Debris browser panel */
    if (si_handle_vessel_list_click(st, w, mx, my, win_w, out_event)) {
        return true;
    }

    /* 3. Scene raycast / screen pick */
    if (map_mode) {
        if (si_pick_map_orbit(st, w, mx, my, win_w, win_h, cam_pos_m, vp_macro, render_scale)) return true;
        if (si_pick_map_entity_or_body(st, w, mx, my, win_w, win_h, cam_pos_m, vp_macro, render_scale)) return true;
    } else {
        if (si_pick_fly_3d(st, w, mx, my, win_w, win_h, cam_pos_m, view_mat, fov_y_rad)) return true;
    }
    return false;
}

/* ============================================================================
 * GPU HUD Overlays: Camera Mode Badge, World Vessel List & Context Menu
 * ============================================================================ */

void sim_interact_append_hud(const SimInteractState *st,
                             const SimWorld *w,
                             SimHudGpuBatch *batch,
                             float win_w, float win_h) {
    if (!st || !w || !batch || win_w < 320.0f) return;

    /* 1. Camera Mode + World Name + RCS / MonoProp compact badge (hidden in IVA for clean cockpit) */
    const SimWorldEntity *act = sim_world_active_const(w);
    if (st->cam.mode != SIM_CAM_IVA) {
        char badge[144];
        char ch_info[40];
        if (!act) {
            snprintf(ch_info, sizeof(ch_info), "---");
        } else if (act->vessel.chute_state == SIM_CHUTE_REEFED || act->vessel.chute_state == SIM_CHUTE_DEPLOYED) {
            snprintf(ch_info, sizeof(ch_info), "%s %.0fKN W:%.0f",
                     si_chute_state_name(act->vessel.chute_state),
                     act->vessel.chute_load_n * 1e-3,
                     vec3d_len(act->vessel.chute_wind_w));
        } else if (act->vessel.chute_state == SIM_CHUTE_RIPPED) {
            snprintf(ch_info, sizeof(ch_info), "RIP:%s",
                     act->vessel.chute_rip_reason == 3U ? "HEAT"
                     : (act->vessel.chute_rip_reason == 2U ? "MASS" : "SPD"));
        } else {
            snprintf(ch_info, sizeof(ch_info), "%s", si_chute_state_name(act->vessel.chute_state));
        }
        char wind_str[36] = "";
        if (act && act->vessel.atmo_pressure_atm > 0.004) {
            Vec3d ew, nw, uw;
            sim_vessel_enu_basis(&act->vessel, &w->solar, &ew, &nw, &uw);
            double we = vec3d_dot(act->vessel.chute_wind_w, ew);
            double wn = vec3d_dot(act->vessel.chute_wind_w, nw);
            double wspd = hypot(we, wn);
            double az = atan2(we, wn) * (180.0 / SIM_PI);
            if (az < 0.0) az += 360.0;
            static const char *dirs[8] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
            int di = ((int)((az + 22.5) / 45.0)) & 7;
            snprintf(wind_str, sizeof(wind_str), " | WIND:%.1fM/S %s", wspd, dirs[di]);
        }
        snprintf(badge, sizeof(badge), "CAM:%s | %s (%u) | RCS:%s %.0fKG | CHUTE:%s%s",
                 sim_cam_mode_name(st->cam.mode),
                 w->name,
                 sim_world_count_active(w),
                 (act && act->rcs.enabled) ? "ON" : "OFF",
                 act ? act->rcs.monoprop_kg : 0.0,
                 ch_info,
                 wind_str);
        sim_hud_gpu_panel(batch, 14.0f, 68.0f, wind_str[0] ? 684.0f : 548.0f, 24.0f, 0.30f, 0.82f, 0.68f);
        sim_hud_gpu_text(batch, 24.0f, 74.0f, 11.8f, 0.86f, 0.96f, 0.94f, 1.0f, badge);
    }

    /* Live Parachute Structural Overload / Ripped Warning Pill */
    if (act && act->vessel.state == SIM_FLIGHT_FLYING &&
        ((act->vessel.chute_state == SIM_CHUTE_REEFED || act->vessel.chute_state == SIM_CHUTE_DEPLOYED) &&
         act->vessel.chute_stress > 0.72)) {
        char cbuf[72];
        snprintf(cbuf, sizeof(cbuf), "CHUTE LOAD %.0f/%.0f KN (%.0f%%) | DMG %.0f%%",
                 act->vessel.chute_load_n * 1e-3, act->vessel.chute_max_load_n * 1e-3,
                 act->vessel.chute_stress * 100.0, act->vessel.chute_damage * 100.0);
        sim_hud_gpu_panel(batch, win_w * 0.5f - 178.0f, 126.0f, 356.0f, 24.0f, 0.98f, 0.44f, 0.12f);
        sim_hud_gpu_text(batch, win_w * 0.5f - 166.0f, 132.0f, 11.6f, 1.00f, 0.88f, 0.42f, 1.0f, cbuf);
    } else if (act && act->vessel.state == SIM_FLIGHT_FLYING && act->vessel.chute_state == SIM_CHUTE_RIPPED) {
        const char *rr = (act->vessel.chute_rip_reason == 3U) ? "THERMAL BURN"
                       : ((act->vessel.chute_rip_reason == 2U) ? "MASS OVERLOAD" : "EXCESS SPEED");
        char cbuf[64];
        snprintf(cbuf, sizeof(cbuf), "CHUTE RIPPED OFF: %s!", rr);
        sim_hud_gpu_panel(batch, win_w * 0.5f - 154.0f, 126.0f, 308.0f, 24.0f, 0.96f, 0.18f, 0.14f);
        sim_hud_gpu_text(batch, win_w * 0.5f - 140.0f, 132.0f, 11.8f, 1.00f, 0.82f, 0.80f, 1.0f, cbuf);
    }

    /* Live Atmospheric Reentry Heating Warning Pill */
    if (act && act->vessel.reentry_heat > 0.12) {
        char hbuf[64];
        snprintf(hbuf, sizeof(hbuf), "REENTRY PLASMA %.0f%% | SCORCH %.0f%%",
                 act->vessel.reentry_heat * 100.0, act->vessel.heat_scorch * 100.0);
        sim_hud_gpu_panel(batch, win_w * 0.5f - 148.0f, 98.0f, 296.0f, 24.0f, 1.00f, 0.34f, 0.08f);
        sim_hud_gpu_text(batch, win_w * 0.5f - 134.0f, 104.0f, 12.0f, 1.00f, 0.78f, 0.36f, 1.0f, hbuf);
    }

    /* Warp-to-point countdown pill if active */
    if (st->warp_to_active) {
        double rem = st->warp_target_ut_s - w->solar.sim_time_s;
        if (rem < 0.0) rem = 0.0;
        char wbuf[64];
        snprintf(wbuf, sizeof(wbuf), "WARP TO NODE: T-%.0fS", rem);
        sim_hud_gpu_panel(batch, win_w * 0.5f - 108.0f, 68.0f, 216.0f, 24.0f, 0.98f, 0.72f, 0.18f);
        sim_hud_gpu_text(batch, win_w * 0.5f - 94.0f, 74.0f, 12.5f, 1.00f, 0.88f, 0.42f, 1.0f, wbuf);
    }

    /* 2. World Vessels & Debris Tracking List (right side, with [FLY] [TGT] [DOCK -> GNC]) */
    if (st->show_vessel_list) {
        float lx, ly, lw, lh;
        si_vessel_list_rect(win_w, &lx, &ly, &lw, &lh);
        sim_hud_gpu_panel(batch, lx, ly, lw, lh, 0.34f, 0.76f, 0.98f);

        char hdr[40];
        snprintf(hdr, sizeof(hdr), "WORLD CRAFT (%u)", sim_world_count_active(w));
        sim_hud_gpu_text(batch, lx + 10.0f, ly + 8.0f, 12.5f, 0.92f, 0.97f, 1.00f, 1.0f, hdr);

        /* Paging buttons [<] [>] */
        sim_hud_gpu_rect(batch, lx + lw - 142.0f, ly + 5.0f, 20.0f, 18.0f, 0.10f, 0.16f, 0.24f, 0.94f);
        sim_hud_gpu_text(batch, lx + lw - 136.0f, ly + 8.0f, 11.0f, 0.86f, 0.94f, 1.00f, 1.0f, "<");
        sim_hud_gpu_rect(batch, lx + lw - 118.0f, ly + 5.0f, 20.0f, 18.0f, 0.10f, 0.16f, 0.24f, 0.94f);
        sim_hud_gpu_text(batch, lx + lw - 112.0f, ly + 8.0f, 11.0f, 0.86f, 0.94f, 1.00f, 1.0f, ">");

        /* Debris filter toggle */
        sim_hud_gpu_rect(batch, lx + lw - 94.0f, ly + 5.0f, 86.0f, 18.0f, 0.10f, 0.16f, 0.24f, 0.95f);
        sim_hud_gpu_text(batch, lx + lw - 89.0f, ly + 8.5f, 10.8f,
                         st->list_show_debris ? 0.56f : 0.65f,
                         st->list_show_debris ? 0.92f : 0.68f,
                         0.98f, 1.0f,
                         st->list_show_debris ? "DEBRIS:ON" : "DEBRIS:OFF");

        int row = 0, seen = 0;
        for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS && row < (int)SIM_LIST_MAX_VISIBLE; ++i) {
            const SimWorldEntity *e = &w->entities[i];
            if (!e->active) continue;
            if (!st->list_show_debris && e->kind != SIM_ENTITY_VESSEL) continue;
            if (seen++ < st->list_scroll) continue;

            float ry = ly + 30.0f + (float)row * 22.0f;
            bool is_act = ((int32_t)i == w->active_idx);
            bool is_tgt = ((int32_t)i == w->target_idx);

            if (is_act) {
                sim_hud_gpu_rect(batch, lx + 4.0f, ry - 1.0f, lw - 8.0f, 20.0f, 0.12f, 0.32f, 0.46f, 0.65f);
            } else if (is_tgt) {
                sim_hud_gpu_rect(batch, lx + 4.0f, ry - 1.0f, lw - 8.0f, 20.0f, 0.42f, 0.14f, 0.30f, 0.55f);
            }

            const char *btag = (e->vessel.soi_body >= 0 && e->vessel.soi_body < SIM_BODY_COUNT)
                                   ? w->solar.bodies[e->vessel.soi_body].name : "?";
            char rtxt[48];
            snprintf(rtxt, sizeof(rtxt), "%c %.13s %.3s",
                     (e->kind == SIM_ENTITY_VESSEL) ? '>' : '-', e->name, btag);
            sim_hud_gpu_text(batch, lx + 8.0f, ry + 3.0f, 11.0f,
                             is_act ? 0.52f : (e->kind == SIM_ENTITY_VESSEL ? 0.88f : 0.66f),
                             is_act ? 0.98f : (e->kind == SIM_ENTITY_VESSEL ? 0.94f : 0.72f),
                             0.98f, 1.0f, rtxt);

            /* [FLY], [TGT], and [DOCK -> GNC] quick action badges */
            sim_hud_gpu_rect(batch, lx + lw - 128.0f, ry + 1.0f, 36.0f, 16.0f, 0.10f, 0.22f, 0.34f, 0.90f);
            sim_hud_gpu_text(batch, lx + lw - 122.0f, ry + 3.5f, 10.2f, 0.76f, 0.94f, 1.00f, 1.0f, "FLY");

            sim_hud_gpu_rect(batch, lx + lw - 88.0f, ry + 1.0f, 36.0f, 16.0f,
                             is_tgt ? 0.58f : 0.16f, is_tgt ? 0.16f : 0.14f, is_tgt ? 0.38f : 0.24f, 0.92f);
            sim_hud_gpu_text(batch, lx + lw - 82.0f, ry + 3.5f, 10.2f, 1.00f, 0.72f, 0.86f, 1.0f, "TGT");

            if (!is_act) {
                sim_hud_gpu_rect(batch, lx + lw - 48.0f, ry + 1.0f, 40.0f, 16.0f, 0.12f, 0.40f, 0.28f, 0.92f);
                sim_hud_gpu_text(batch, lx + lw - 44.0f, ry + 3.5f, 10.0f, 0.72f, 1.00f, 0.84f, 1.0f, "DOCK");
            }
            row++;
        }
    }

    /* 3. Floating Context Menu at Mouse Click */
    if (st->menu.open) {
        const SimContextMenu *m = &st->menu;
        float mh = 46.0f + (float)m->item_count * m->row_h_px;
        if (m->y_px + mh > win_h - 6.0f) mh = win_h - 6.0f - m->y_px;

        sim_hud_gpu_panel(batch, m->x_px, m->y_px, m->width_px, mh, 0.98f, 0.68f, 0.18f);
        sim_hud_gpu_text(batch, m->x_px + 10.0f, m->y_px + 7.0f, 13.0f, 0.98f, 0.88f, 0.45f, 1.0f, m->title);
        sim_hud_gpu_text(batch, m->x_px + 10.0f, m->y_px + 23.0f, 11.0f, 0.68f, 0.84f, 0.96f, 0.95f, m->subtitle);

        for (uint32_t i = 0; i < m->item_count; ++i) {
            float iy = m->y_px + 42.0f + (float)i * m->row_h_px;
            bool hov = ((int32_t)i == m->hovered_item);
            sim_hud_gpu_rect(batch, m->x_px + 6.0f, iy, m->width_px - 12.0f, m->row_h_px - 3.0f,
                             hov ? 0.22f : 0.08f, hov ? 0.44f : 0.13f, hov ? 0.64f : 0.20f, 0.92f);
            sim_hud_gpu_text(batch, m->x_px + 14.0f, iy + 5.0f, 12.0f,
                             hov ? 1.00f : 0.88f, hov ? 1.00f : 0.94f, 1.00f, 1.0f, m->items[i].label);
        }
    }
}
