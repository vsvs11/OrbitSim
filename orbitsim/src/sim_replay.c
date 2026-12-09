#include "sim_replay.h"
#include "sim_i18n.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * Internal Utilities & POD Snapshot Capture / Restore
 * ============================================================================ */

static void sr_copy(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static bool sr_pt_in(float x, float y, float rx, float ry, float rw, float rh) {
    return (x >= rx && x <= rx + rw && y >= ry && y <= ry + rh);
}

static void sr_set_toast(SimReplaySystem *rp, const char *msg) {
    sr_copy(rp->toast_msg, sizeof(rp->toast_msg), msg);
    rp->toast_timer_s = 3.2f;
}

void sim_replay_init(SimReplaySystem *rp) {
    if (!rp) return;
    memset(rp, 0, sizeof(*rp));
    rp->initialized       = true;
    rp->record_interval_s = SIM_REPLAY_INTERVAL_S;
    rp->last_record_sim_s = -1.0e9;
    rp->prev_soi_body     = -1;
}

void sim_replay_reset(SimReplaySystem *rp) {
    if (!rp) return;
    sim_replay_init(rp);
}

void sim_replay_capture_snapshot(const SimWorld *w, double real_time_s,
                                 SimAnchorKind kind, const char *label,
                                 SimWorldSnapshot *out_snap) {
    if (!w || !out_snap) return;
    memset(out_snap, 0, sizeof(*out_snap));
    out_snap->valid          = true;
    out_snap->sim_time_s     = w->solar.sim_time_s;
    out_snap->real_time_s    = real_time_s;
    out_snap->anchor_kind    = kind;
    sr_copy(out_snap->label, sizeof(out_snap->label), (label && label[0]) ? label : "SNAPSHOT");

    sr_copy(out_snap->world_name, sizeof(out_snap->world_name), w->name);
    out_snap->next_entity_id  = w->next_entity_id;
    out_snap->rng_state       = w->rng_state;
    out_snap->solar           = w->solar;
    memcpy(out_snap->entities, w->entities, sizeof(out_snap->entities));
    out_snap->active_idx      = w->active_idx;
    out_snap->target_idx      = w->target_idx;
    memcpy(out_snap->sites, w->sites, sizeof(out_snap->sites));
    out_snap->site_count      = w->site_count;
    out_snap->collision_count = w->collision_count;
}

bool sim_replay_restore_snapshot(const SimWorldSnapshot *snap, SimWorld *w) {
    if (!snap || !snap->valid || !w) return false;

    sr_copy(w->name, sizeof(w->name), snap->world_name);
    w->next_entity_id  = snap->next_entity_id;
    w->rng_state       = snap->rng_state;
    w->solar           = snap->solar;
    memcpy(w->entities, snap->entities, sizeof(w->entities));
    w->active_idx      = snap->active_idx;
    w->target_idx      = snap->target_idx;
    memcpy(w->sites, snap->sites, sizeof(w->sites));
    w->site_count      = snap->site_count;
    w->collision_count = snap->collision_count;

    /* Clear ephemeral explosion smoke/sparks and camera shake on rewind */
    memset(w->particles, 0, sizeof(w->particles));
    w->particle_cursor       = 0;
    w->active_particle_count = 0;
    w->cam_shake_amp         = 0.0;
    w->solar.warp_index      = 0;
    w->solar.paused          = false;

    sim_world_sync_terrain_craters(w);

    /* CRITICAL: Rebind every entity's bp.name pointer to its local bp_name_storage! */
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        SimWorldEntity *e = &w->entities[i];
        e->vessel.bp.name = e->bp_name_storage;
        if (e->active) {
            e->vessel.mesh_dirty = true;
            sim_vessel_refresh_telemetry(&e->vessel, &w->solar);
        }
    }
    return true;
}

static void sr_push_ring(SimReplaySystem *rp, const SimWorld *w) {
    SimWorldSnapshot *slot = &rp->ring[rp->ring_head];
    sim_replay_capture_snapshot(w, rp->real_clock_s, SIM_ANCHOR_NONE, "AUTO-RING", slot);
    rp->ring_head = (rp->ring_head + 1U) % SIM_REPLAY_RING_CAP;
    if (rp->ring_count < SIM_REPLAY_RING_CAP) rp->ring_count++;
    rp->last_record_sim_s = w->solar.sim_time_s;
}

void sim_replay_record_anchor(SimReplaySystem *rp, const SimWorld *w,
                              SimAnchorKind kind, const char *label) {
    if (!rp || !rp->initialized || !w) return;
    if (!sim_world_active_const(w)) return;

    SimWorldSnapshot *slot = &rp->anchors[rp->anchor_head];
    sim_replay_capture_snapshot(w, rp->real_clock_s, kind, label, slot);
    rp->anchor_head = (rp->anchor_head + 1U) % SIM_REPLAY_ANCHOR_CAP;
    if (rp->anchor_count < SIM_REPLAY_ANCHOR_CAP) rp->anchor_count++;
    fprintf(stdout, "[REPLAY] Auto-anchor recorded: %s (UT=%.1fs)\n", slot->label, slot->sim_time_s);
}

const SimWorldSnapshot *sim_replay_latest_anchor(const SimReplaySystem *rp) {
    if (!rp || rp->anchor_count == 0) return NULL;
    uint32_t idx = (rp->anchor_head + SIM_REPLAY_ANCHOR_CAP - 1U) % SIM_REPLAY_ANCHOR_CAP;
    return rp->anchors[idx].valid ? &rp->anchors[idx] : NULL;
}

/* ============================================================================
 * Directed Crash Scene Timeline & Auto-Detection
 * ============================================================================ */

void sim_replay_trigger_crash(SimReplaySystem *rp, const SimWorld *w,
                              const char *craft_name, int32_t body_idx,
                              double impact_speed_mps, double met_s,
                              bool thermal_burnup) {
    if (!rp || !w) return;
    SimCrashScene *cs = &rp->crash;
    memset(cs, 0, sizeof(*cs));

    cs->active         = true;
    cs->just_triggered = true;
    cs->elapsed_s      = 0.0;
    cs->blackout_alpha = 1.0f; /* Instant shock blackout at t = 0.00 s */
    cs->menu_alpha     = 0.0f;

    sr_copy(cs->craft_name, sizeof(cs->craft_name),
            (craft_name && craft_name[0]) ? craft_name : "VESSEL");
    cs->body_idx = (body_idx >= 0 && body_idx < SIM_BODY_COUNT) ? body_idx : SIM_BODY_EARTH;
    sr_copy(cs->body_name, sizeof(cs->body_name), w->solar.bodies[cs->body_idx].name);
    sr_copy(cs->cause_label, sizeof(cs->cause_label),
            thermal_burnup ? "THERMAL DISINTEGRATION" : "CATASTROPHIC SURFACE IMPACT");

    cs->impact_speed_mps = fmax(impact_speed_mps, 14.0);
    cs->peak_g_est       = fmin(999.0, (cs->impact_speed_mps / 0.14) / SIM_G0_MPS2);
    cs->met_s            = fmax(met_s, 0.0);

    /* Lock cinematic crater camera coordinates from the latest recorded surface crater */
    cs->has_crater_coords = false;
    if (w->site_count > 0) {
        const SimSurfaceSite *ls = &w->sites[(w->site_count - 1U) % SIM_WORLD_MAX_SITES];
        if (ls->active && ls->is_crater) {
            cs->body_idx          = ls->body_idx;
            cs->crater_lat_rad    = ls->lat_rad;
            cs->crater_lon_rad    = ls->lon_rad;
            cs->has_crater_coords = true;
            sr_copy(cs->body_name, sizeof(cs->body_name), w->solar.bodies[cs->body_idx].name);
        }
    }
    if (!cs->has_crater_coords) {
        cs->crater_lat_rad    = rp->last_pad_lat_rad;
        cs->crater_lon_rad    = rp->last_pad_lon_rad;
        cs->has_crater_coords = true;
    }

    cs->cam_yaw_rad   = 0.65;
    cs->cam_pitch_rad = 0.34;
    double cr_dist = 48.0;
    if (w->site_count > 0) {
        const SimSurfaceSite *ls = &w->sites[(w->site_count - 1U) % SIM_WORLD_MAX_SITES];
        if (ls->active && ls->is_crater) cr_dist = fmax((double)ls->radius_m * 2.35, 38.0);
    }
    cs->cam_dist_m    = cr_dist;

    fprintf(stdout, "[CRASH SCENE] Triggered for %s on %s (%.1f m/s, %s)\n",
            cs->craft_name, cs->body_name, cs->impact_speed_mps, cs->cause_label);
}

void sim_replay_clear_crash(SimReplaySystem *rp) {
    if (!rp) return;
    rp->crash.active         = false;
    rp->crash.just_triggered = false;
    rp->crash.blackout_alpha = 0.0f;
    rp->crash.menu_alpha     = 0.0f;
}

bool sim_replay_skip_intro(SimReplaySystem *rp) {
    if (!rp || !rp->crash.active) return false;
    if (rp->crash.elapsed_s < 3.85) {
        rp->crash.elapsed_s      = 3.90;
        rp->crash.blackout_alpha = 0.42f;
        rp->crash.menu_alpha     = 0.55f;
        return true;
    }
    return false;
}

void sim_replay_step(SimReplaySystem *rp, const SimWorld *w,
                     double dt_real_s, bool in_flight) {
    if (!rp || !rp->initialized || !w) return;
    rp->real_clock_s += dt_real_s;
    rp->crash.just_triggered = false;

    if (rp->toast_timer_s > 0.0f) {
        rp->toast_timer_s -= (float)dt_real_s;
        if (rp->toast_timer_s < 0.0f) rp->toast_timer_s = 0.0f;
    }

    const SimWorldEntity *act = sim_world_active_const(w);

    /* 1. If crash scene is running, advance cinematic timeline (0 -> 1.8 -> 3.8 -> orbit) */
    if (rp->crash.active) {
        if (act && act->vessel.state != SIM_FLIGHT_CRASHED) {
            /* Player respawned or switched to a living craft externally -> dismiss crash scene */
            sim_replay_clear_crash(rp);
        } else {
            SimCrashScene *cs = &rp->crash;
            cs->elapsed_s += dt_real_s;
            float t = (float)cs->elapsed_s;

            if (t < 1.8f) {
                /* 0.0 .. 1.8s: pitch-black concussive blackout */
                cs->blackout_alpha = 1.0f;
                cs->menu_alpha     = 0.0f;
            } else if (t < 3.8f) {
                /* 1.8 .. 3.8s: smooth transition from full blackout into 0.42 twilight dim */
                float k = sim_smoothstepf(1.8f, 3.8f, t);
                cs->blackout_alpha = sim_lerpf(1.0f, 0.42f, k);
                cs->menu_alpha     = sim_smoothstepf(3.35f, 4.35f, t);
            } else {
                cs->blackout_alpha = 0.42f;
                cs->menu_alpha     = sim_smoothstepf(3.35f, 4.35f, t);
            }

            /* Slow sweeping orbit around the smoking impact crater */
            cs->cam_yaw_rad += 0.11 * dt_real_s;
            return;
        }
    }

    if (!in_flight) return;

    /* 2. Detect sudden destruction of active craft (obliterated & removed by sim_world_step) */
    if (!act) {
        if (rp->prev_had_active && !rp->crash.active) {
            bool thermal = (rp->last_thermal_load > 0.80 || rp->last_reentry_heat > 0.85);
            sim_replay_trigger_crash(rp, w, rp->last_craft_name, rp->prev_soi_body,
                                     rp->last_surf_speed_mps, rp->last_met_s, thermal);
        }
        rp->prev_had_active = false;
        return;
    }

    const SimVessel *v = &act->vessel;
    if (v->state == SIM_FLIGHT_CRASHED) {
        sim_replay_trigger_crash(rp, w, act->name, v->soi_body,
                                 fmax(v->last_impact_mps, rp->last_surf_speed_mps),
                                 v->met_s, v->thermal_exploded);
        rp->prev_had_active = false;
        return;
    }

    /* 3. Detect automatic mission anchors (Liftoff, SOI Entry, Atmosphere Entry) */
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
    bool cur_in_atmo = (b->atmo_height_m > 100.0 && v->altitude_m < b->atmo_height_m);

    if (rp->prev_had_active && rp->prev_entity_id == act->id) {
        if (rp->prev_flight_state == SIM_FLIGHT_LANDED && v->state == SIM_FLIGHT_FLYING) {
            char lbl[SIM_REPLAY_LABEL_MAX];
            snprintf(lbl, sizeof(lbl), "LIFTOFF (%s)", b->name);
            sim_replay_record_anchor(rp, w, SIM_ANCHOR_LAUNCH, lbl);
        } else if (rp->prev_soi_body >= 0 && rp->prev_soi_body != v->soi_body) {
            char lbl[SIM_REPLAY_LABEL_MAX];
            snprintf(lbl, sizeof(lbl), "SOI ENTRY (%s)", b->name);
            sim_replay_record_anchor(rp, w, SIM_ANCHOR_SOI_ENTRY, lbl);
        } else if (!rp->prev_in_atmo && cur_in_atmo && v->vert_speed_mps < -5.0) {
            char lbl[SIM_REPLAY_LABEL_MAX];
            snprintf(lbl, sizeof(lbl), "ATMO ENTRY (%s)", b->name);
            sim_replay_record_anchor(rp, w, SIM_ANCHOR_ATMO_ENTRY, lbl);
        }
    } else if (rp->anchor_count == 0) {
        /* Always ensure at least one baseline mission anchor exists on start */
        char lbl[SIM_REPLAY_LABEL_MAX];
        snprintf(lbl, sizeof(lbl), "START (%s)", b->name);
        sim_replay_record_anchor(rp, w, SIM_ANCHOR_LAUNCH, lbl);
    }

    /* 4. Periodic POD snapshot into ring buffer every record_interval_s (4s default) */
    if (!w->solar.paused) {
        double dt_since = w->solar.sim_time_s - rp->last_record_sim_s;
        if (rp->ring_count == 0 || dt_since >= rp->record_interval_s || dt_since < -1.0) {
            sr_push_ring(rp, w);
        }
    }

    /* 5. Update last-known active vessel state for next frame's transition & impact checks */
    rp->prev_had_active     = true;
    rp->prev_entity_id      = act->id;
    rp->prev_flight_state   = v->state;
    rp->prev_soi_body       = v->soi_body;
    rp->prev_in_atmo        = cur_in_atmo;
    sr_copy(rp->last_craft_name, sizeof(rp->last_craft_name), act->name);
    rp->last_surf_speed_mps = v->surf_speed_mps;
    rp->last_met_s          = v->met_s;
    rp->last_reentry_heat   = v->reentry_heat;
    rp->last_thermal_load   = v->thermal_load;
    rp->last_pad_lat_rad    = v->pad_lat_rad;
    rp->last_pad_lon_rad    = v->pad_lon_rad;
}

/* ============================================================================
 * Rewind & Anchor Restoration
 * ============================================================================ */

bool sim_replay_rewind_seconds(SimReplaySystem *rp, SimWorld *w, double target_back_s) {
    if (!rp || !w || rp->ring_count == 0) return false;
    double cur_ut = w->solar.sim_time_s;
    double want_ut = cur_ut - fmax(target_back_s, 1.0);

    const SimWorldSnapshot *best = NULL;
    double best_err = 1.0e30;
    const SimWorldSnapshot *oldest = NULL;

    for (uint32_t i = 0; i < rp->ring_count; ++i) {
        uint32_t idx = (rp->ring_head + SIM_REPLAY_RING_CAP - 1U - i) % SIM_REPLAY_RING_CAP;
        const SimWorldSnapshot *s = &rp->ring[idx];
        if (!s->valid) continue;
        /* Only pick snapshots where an active living craft exists */
        if (s->active_idx < 0 || s->active_idx >= (int32_t)SIM_WORLD_MAX_VESSELS) continue;
        if (!s->entities[s->active_idx].active) continue;
        if (s->entities[s->active_idx].vessel.state == SIM_FLIGHT_CRASHED) continue;

        oldest = s;
        if (s->sim_time_s <= want_ut + 1.5) {
            double err = fabs(s->sim_time_s - want_ut);
            if (err < best_err) {
                best_err = err;
                best = s;
            }
        }
    }

    if (!best) best = oldest;
    if (!best) return false;

    double rewound_s = fmax(0.0, cur_ut - best->sim_time_s);
    if (!sim_replay_restore_snapshot(best, w)) return false;

    sim_replay_clear_crash(rp);
    rp->last_record_sim_s = w->solar.sim_time_s;
    const SimWorldEntity *act = sim_world_active_const(w);
    rp->prev_had_active = (act != NULL);
    if (act) {
        rp->prev_entity_id    = act->id;
        rp->prev_flight_state = act->vessel.state;
        rp->prev_soi_body     = act->vessel.soi_body;
    }

    char msg[64];
    snprintf(msg, sizeof(msg), "REWOUND -%.0f SEC (UT %.0fS)", rewound_s, w->solar.sim_time_s);
    sr_set_toast(rp, msg);
    fprintf(stdout, "[REPLAY] %s\n", msg);
    return true;
}

bool sim_replay_restore_last_anchor(SimReplaySystem *rp, SimWorld *w,
                                    char *out_label, size_t label_cap) {
    const SimWorldSnapshot *anc = sim_replay_latest_anchor(rp);
    if (!anc || !w) return false;
    if (!sim_replay_restore_snapshot(anc, w)) return false;

    sim_replay_clear_crash(rp);
    rp->last_record_sim_s = w->solar.sim_time_s;
    const SimWorldEntity *act = sim_world_active_const(w);
    rp->prev_had_active = (act != NULL);
    if (act) {
        rp->prev_entity_id    = act->id;
        rp->prev_flight_state = act->vessel.state;
        rp->prev_soi_body     = act->vessel.soi_body;
    }

    if (out_label && label_cap > 0) sr_copy(out_label, label_cap, anc->label);
    char msg[64];
    snprintf(msg, sizeof(msg), "RESTORED ANCHOR: %.40s", anc->label);
    sr_set_toast(rp, msg);
    fprintf(stdout, "[REPLAY] %s\n", msg);
    return true;
}

/* ============================================================================
 * Cinematic Crater Camera & Full-Screen Crash Overlay GPU HUD
 * ============================================================================ */

bool sim_replay_compute_crash_camera(const SimReplaySystem *rp, const SimWorld *w,
                                     Vec3d *out_cam_pos, Mat4f *out_view) {
    if (!rp || !w || !rp->crash.active || !out_cam_pos || !out_view) return false;
    const SimCrashScene *cs = &rp->crash;
    int32_t bidx = (cs->body_idx >= 0 && cs->body_idx < SIM_BODY_COUNT) ? cs->body_idx : SIM_BODY_EARTH;
    const SimCelestialBody *b = &w->solar.bodies[bidx];

    double cl = cos(cs->crater_lat_rad);
    Vec3d n_loc = vec3d_make(cl * sin(cs->crater_lon_rad),
                             sin(cs->crater_lat_rad),
                             cl * cos(cs->crater_lon_rad));
    double terr_h = sim_terrain_height_dir_m(bidx, b->surface_type, b->radius_m, n_loc);
    Vec3d up_w = quatd_rotate_vec3(b->rot_quat, n_loc);
    Vec3d crater_m = vec3d_add(b->pos_m, vec3d_scale(up_w, b->radius_m + terr_h + 3.5));

    Vec3d pole = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
    Vec3d east = vec3d_cross(pole, up_w);
    east = (vec3d_len(east) > 1.0e-5) ? vec3d_norm(east) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d north = vec3d_norm(vec3d_cross(up_w, east));

    double cp = cos(cs->cam_pitch_rad);
    double sp = sin(cs->cam_pitch_rad);
    double d  = cs->cam_dist_m;
    Vec3d off = vec3d_add(vec3d_scale(east,  d * cp * sin(cs->cam_yaw_rad)),
                vec3d_add(vec3d_scale(up_w,  d * sp),
                          vec3d_scale(north, d * cp * cos(cs->cam_yaw_rad))));
    *out_cam_pos = vec3d_add(crater_m, off);
    *out_view    = mat4f_look_dir_origin(vec3d_sub(crater_m, *out_cam_pos), up_w);
    return true;
}

static void sr_menu_rect(float win_w, float win_h, float *ox, float *oy, float *ow, float *oh) {
    *ow = 440.0f;
    *oh = 326.0f;
    *ox = (win_w - *ow) * 0.5f;
    *oy = (win_h - *oh) * 0.5f;
}

void sim_replay_append_hud(const SimReplaySystem *rp, SimHudGpuBatch *batch,
                           float win_w, float win_h) {
    if (!rp || !batch || win_w < 320.0f || win_h < 240.0f) return;

    /* Status toast after rewind/anchor restore */
    if (!rp->crash.active && rp->toast_timer_s > 0.01f && rp->toast_msg[0]) {
        float tw = 380.0f, tx = (win_w - tw) * 0.5f, ty = 68.0f;
        sim_hud_gpu_panel(batch, tx, ty, tw, 30.0f, 0.22f, 0.88f, 0.54f);
        sim_hud_gpu_text(batch, tx + 16.0f, ty + 8.0f, 13.0f, 0.72f, 1.00f, 0.82f, 1.0f, rp->toast_msg);
        return;
    }

    if (!rp->crash.active) return;
    const SimCrashScene *cs = &rp->crash;

    /* 1. Full-screen shock blackout (alpha = 1.0) -> cinematic twilight dim (alpha = 0.42) */
    if (cs->blackout_alpha > 0.01f) {
        sim_hud_gpu_rect(batch, 0.0f, 0.0f, win_w, win_h, 0.0f, 0.0f, 0.0f, cs->blackout_alpha);
    }

    /* Subtle "SIGNAL LOST" pulse during initial concussive blackout (0.4 .. 3.4s) */
    if (cs->elapsed_s > 0.35 && cs->menu_alpha < 0.85f) {
        float a_sig = sim_smoothstepf(0.35f, 0.90f, (float)cs->elapsed_s) * (1.0f - cs->menu_alpha);
        if (a_sig > 0.02f) {
            sim_hud_gpu_text(batch, win_w * 0.5f - 124.0f, win_h * 0.46f, 18.0f,
                             0.95f, 0.24f, 0.14f, a_sig, SIM_TR("TELEMETRY SIGNAL LOST", "СВЯЗЬ С КОРАБЛЕМ ПОТЕРЯНА"));
            sim_hud_gpu_text(batch, win_w * 0.5f - 114.0f, win_h * 0.52f, 12.0f,
                             0.65f, 0.68f, 0.72f, a_sig * 0.85f, SIM_TR("[CLICK OR SPACE TO SKIP]", "[КЛИК ИЛИ ПРОБЕЛ - ПРОПУСТИТЬ]"));
        }
    }

    /* 2. Recovery Menu + Impact Telemetry (fades smoothly in at 3.4 .. 4.4s) */
    float ma = cs->menu_alpha;
    if (ma < 0.02f) return;

    float px, py, pw, ph;
    sr_menu_rect(win_w, win_h, &px, &py, &pw, &ph);

    /* Dark glass backdrop + red warning accent bar */
    sim_hud_gpu_rect(batch, px, py, pw, ph, 0.03f, 0.04f, 0.07f, 0.88f * ma);
    sim_hud_gpu_rect(batch, px, py, pw, 3.0f, 0.96f, 0.24f, 0.14f, 0.95f * ma);
    sim_hud_gpu_rect(batch, px, py + ph - 2.0f, pw, 2.0f, 0.96f, 0.24f, 0.14f, 0.55f * ma);

    sim_hud_gpu_text(batch, px + 18.0f, py + 14.0f, 16.0f, 1.00f, 0.36f, 0.22f, ma,
                     SIM_TR("MISSION FAILURE - CRAFT LOST", "АВАРИЯ - КОРАБЛЬ УНИЧТОЖЕН"));
    sim_hud_gpu_text(batch, px + 18.0f, py + 36.0f, 12.0f, 0.94f, 0.74f, 0.46f, ma, cs->cause_label);

    /* Impact Telemetry Box */
    sim_hud_gpu_rect(batch, px + 16.0f, py + 58.0f, pw - 32.0f, 76.0f, 0.07f, 0.09f, 0.13f, 0.90f * ma);
    char l1[96], l2[96], l3[96];
    int mh = (int)(cs->met_s / 3600.0);
    int mm = ((int)(cs->met_s / 60.0)) % 60;
    int ms = ((int)cs->met_s) % 60;
    snprintf(l1, sizeof(l1), "%s: %.20s | %s: %s", SIM_TR("CRAFT", "АППАРАТ"), cs->craft_name, SIM_TR("BODY", "ТЕЛО"), cs->body_name);
    snprintf(l2, sizeof(l2), "%s: %.1f %s | %.0f G", SIM_TR("IMPACT", "УДАР"), cs->impact_speed_mps, SIM_TR("M/S", "М/С"), cs->peak_g_est);
    snprintf(l3, sizeof(l3), "%s: T+%02d:%02d:%02d", SIM_TR("MISSION TIME", "ВРЕМЯ ПОЛЕТА"), mh, mm, ms);
    sim_hud_gpu_text(batch, px + 26.0f, py + 68.0f,  12.0f, 0.92f, 0.96f, 1.00f, ma, l1);
    sim_hud_gpu_text(batch, px + 26.0f, py + 88.0f,  12.0f, 1.00f, 0.62f, 0.36f, ma, l2);
    sim_hud_gpu_text(batch, px + 26.0f, py + 108.0f, 11.5f, 0.72f, 0.84f, 0.94f, ma, l3);

    /* 4 Recovery Action Buttons */
    const SimWorldSnapshot *anc = sim_replay_latest_anchor(rp);
    char anc_btn[80];
    if (anc) {
        snprintf(anc_btn, sizeof(anc_btn), "%s: %.22s", SIM_TR("LOAD ANCHOR", "ТОЧКА"), anc->label);
    } else {
        snprintf(anc_btn, sizeof(anc_btn), "%s", SIM_TR("LOAD LAST ANCHOR (NONE)", "ТОЧКА СОХРАНЕНИЯ (НЕТ)"));
    }

    const char *labels[4] = {
        SIM_TR("REWIND 15 SECONDS BACK", "ОТМОТАТЬ НА 15 СЕК НАЗАД"),
        anc_btn,
        SIM_TR("REVERT TO LAUNCHPAD", "ВЕРНУТЬСЯ НА СТАРТ"),
        SIM_TR("RETURN TO VAB HANGAR", "ВЕРНУТЬСЯ В АНГАР VAB")
    };
    const bool enabled[4] = {
        (rp->ring_count > 0),
        (anc != NULL),
        true,
        true
    };
    const float br[4] = { 0.14f, 0.14f, 0.22f, 0.16f };
    const float bg[4] = { 0.44f, 0.32f, 0.24f, 0.26f };
    const float bb[4] = { 0.28f, 0.52f, 0.12f, 0.42f };

    float by = py + 148.0f;
    for (int i = 0; i < 4; ++i) {
        float y = by + (float)i * 41.0f;
        float en = enabled[i] ? 1.0f : 0.38f;
        sim_hud_gpu_rect(batch, px + 18.0f, y, pw - 36.0f, 34.0f,
                         br[i] * en, bg[i] * en, bb[i] * en, 0.94f * ma);
        sim_hud_gpu_text(batch, px + 34.0f, y + 10.0f, 13.0f,
                         0.96f * en, 0.98f * en, 1.00f * en, ma, labels[i]);
    }
}

SimCrashAction sim_replay_handle_click(SimReplaySystem *rp, float mx, float my,
                                       float win_w, float win_h) {
    if (!rp || !rp->crash.active) return SIM_CRASH_ACT_NONE;

    /* Click anywhere during 0..3.8s shock intro skips smoothly to the menu */
    if (rp->crash.elapsed_s < 3.65) {
        sim_replay_skip_intro(rp);
        return SIM_CRASH_ACT_SKIPPED_INTRO;
    }

    float px, py, pw, ph;
    sr_menu_rect(win_w, win_h, &px, &py, &pw, &ph);
    float by = py + 148.0f;
    for (int i = 0; i < 4; ++i) {
        float y = by + (float)i * 41.0f;
        if (sr_pt_in(mx, my, px + 18.0f, y, pw - 36.0f, 34.0f)) {
            if (i == 0 && rp->ring_count > 0)           return SIM_CRASH_ACT_REWIND_15S;
            if (i == 1 && sim_replay_latest_anchor(rp)) return SIM_CRASH_ACT_LOAD_ANCHOR;
            if (i == 2)                                 return SIM_CRASH_ACT_REVERT_PAD;
            if (i == 3)                                 return SIM_CRASH_ACT_OPEN_VAB;
        }
    }
    return SIM_CRASH_ACT_NONE;
}
