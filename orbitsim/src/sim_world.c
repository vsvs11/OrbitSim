#define _POSIX_C_SOURCE 200809L

#include "sim_world.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/* ============================================================================
 * Internal Helpers (Deterministic RNG, Path Sanitization, FNV-1a Checksum)
 * ============================================================================ */

static uint32_t sw_rand_u32(SimWorld *w) {
    uint32_t x = w->rng_state;
    if (x == 0) x = 0xA511E9B3U;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    w->rng_state = x;
    return x;
}

static float sw_rand_range(SimWorld *w, float lo, float hi) {
    float t = (float)(sw_rand_u32(w) & 0x00FFFFFFU) * (1.0f / 16777216.0f);
    return lo + (hi - lo) * t;
}

static void sw_sanitize_name(const char *in, char *out, size_t cap) {
    if (cap == 0) return;
    size_t j = 0;
    if (in) {
        for (size_t i = 0; in[i] != '\0' && j + 1 < cap; ++i) {
            unsigned char c = (unsigned char)in[i];
            if (isalnum(c) || c == '_' || c == '-') {
                out[j++] = (char)c;
            } else if (c == ' ') {
                out[j++] = '_';
            }
        }
    }
    if (j == 0 && cap >= 8) {
        memcpy(out, "default", 8);
    } else {
        out[j] = '\0';
    }
}

static uint32_t sw_fnv1a(const void *data, size_t len, uint32_t seed) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t h = seed;
    for (size_t i = 0; i < len; ++i) {
        h ^= (uint32_t)p[i];
        h *= 16777619U;
    }
    return h;
}

static bool sw_mkdir_p(const char *path) {
    if (mkdir(path, 0755) == 0 || errno == EEXIST) return true;
    return false;
}

static void sw_init_entity_defaults(SimWorldEntity *e, const char *name, SimEntityKind kind, uint32_t id) {
    e->active = true;
    e->id = id;
    e->kind = kind;
    e->age_s = 0.0;
    snprintf(e->name, sizeof(e->name), "%s", name ? name : "Craft");
    snprintf(e->bp_name_storage, sizeof(e->bp_name_storage), "%s",
             e->vessel.bp.name ? e->vessel.bp.name : e->name);
    e->vessel.bp.name = e->bp_name_storage;

    memset(&e->tvc, 0, sizeof(e->tvc));
    e->tvc.max_gimbal_rad = (float)(6.0 * SIM_DEG2RAD); /* +/- 6 deg live TVC */

    memset(&e->rcs, 0, sizeof(e->rcs));
    if (kind == SIM_ENTITY_VESSEL) {
        e->rcs.enabled = false;
        e->rcs.monoprop_cap_kg = 450.0;
        e->rcs.monoprop_kg = 450.0;
        e->rcs.thruster_n = 2800.0;
        e->rcs.isp_s = 240.0;
    }
}

static int32_t sw_alloc_slot(SimWorld *w) {
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (!w->entities[i].active) return (int32_t)i;
    }
    /* Recycle oldest crashed or distant debris slot if world hits 64-entity cap */
    int32_t best = -1;
    double best_age = -1.0;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if ((int32_t)i == w->active_idx || (int32_t)i == w->target_idx) continue;
        if (w->entities[i].kind != SIM_ENTITY_VESSEL && w->entities[i].age_s > best_age) {
            best_age = w->entities[i].age_s;
            best = (int32_t)i;
        }
    }
    if (best >= 0) {
        memset(&w->entities[best], 0, sizeof(w->entities[best]));
    }
    return best;
}

/* ============================================================================
 * World Lifecycle & Entity Spawning / Focus / Targeting
 * ============================================================================ */

void sim_world_init(SimWorld *w, const char *world_name, int32_t initial_preset_idx) {
    memset(w, 0, sizeof(*w));
    sw_sanitize_name(world_name, w->name, sizeof(w->name));
    w->next_entity_id = 1U;
    w->rng_state = 0x51A7BEEFU;
    w->active_idx = -1;
    w->target_idx = -1;
    w->difficulty = 1; /* NORMAL */

    sim_solar_init(&w->solar);
    sim_world_spawn_on_pad(w, SIM_BODY_EARTH, initial_preset_idx, NULL, true);
}

void sim_world_set_difficulty(SimWorld *w, int32_t difficulty) {
    if (!w) return;
    if (difficulty < 0) difficulty = 0;
    if (difficulty > 2) difficulty = 2;
    w->difficulty = difficulty;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (w->entities[i].active) {
            sim_vessel_apply_difficulty(&w->entities[i].vessel, difficulty);
        }
    }
}

SimWorldEntity *sim_world_active(SimWorld *w) {
    if (!w || w->active_idx < 0 || w->active_idx >= (int32_t)SIM_WORLD_MAX_VESSELS) return NULL;
    if (!w->entities[w->active_idx].active) return NULL;
    return &w->entities[w->active_idx];
}

const SimWorldEntity *sim_world_active_const(const SimWorld *w) {
    if (!w || w->active_idx < 0 || w->active_idx >= (int32_t)SIM_WORLD_MAX_VESSELS) return NULL;
    if (!w->entities[w->active_idx].active) return NULL;
    return &w->entities[w->active_idx];
}

const SimWorldEntity *sim_world_target_const(const SimWorld *w) {
    if (!w || w->target_idx < 0 || w->target_idx >= (int32_t)SIM_WORLD_MAX_VESSELS) return NULL;
    if (!w->entities[w->target_idx].active) return NULL;
    return &w->entities[w->target_idx];
}

static int32_t sw_place_pad_vessel(SimWorld *w, int32_t body_idx, const SimVessel *src_v,
                                   const char *custom_name, bool make_active) {
    SimVessel fresh_v = *src_v;
    sim_vessel_apply_difficulty(&fresh_v, w->difficulty);

    /* Stage 5.0.3: Purge old launchpad clones & crashed wrecks before spawning fresh craft
     * (preserves genuinely orbiting vessels and actively flying decoupled stages!) */
    const SimCelestialBody *pb = &w->solar.bodies[body_idx];
    int32_t reuse_slot = -1;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        SimWorldEntity *cur = &w->entities[i];
        if (!cur->active) continue;
        bool same_body = (cur->vessel.soi_body == body_idx);
        bool on_pad_zone = false;
        if (same_body) {
            Vec3d d = vec3d_sub(cur->vessel.rel_pos_m, fresh_v.rel_pos_m);
            on_pad_zone = (vec3d_dot(d, d) <= 600.0 * 600.0);
        }
        bool is_crashed = (cur->vessel.state == SIM_FLIGHT_CRASHED);
        bool is_suborb_vessel = (make_active && same_body && cur->kind == SIM_ENTITY_VESSEL &&
                                 (cur->vessel.state == SIM_FLIGHT_LANDED ||
                                  cur->vessel.altitude_m < 100000.0 ||
                                  !cur->vessel.orbit.valid ||
                                  cur->vessel.orbit.pe_m < pb->radius_m + 50000.0));
        if (on_pad_zone || is_crashed || is_suborb_vessel) {
            if (reuse_slot < 0 || (int32_t)i == w->active_idx) {
                reuse_slot = (int32_t)i;
            }
            if (w->target_idx == (int32_t)i) w->target_idx = -1;
            if (w->active_idx == (int32_t)i) w->active_idx = -1;
            memset(cur, 0, sizeof(*cur));
        }
    }
    if (make_active) {
        w->cam_shake_amp = 0.0;
    }

    int32_t slot = (reuse_slot >= 0) ? reuse_slot : sw_alloc_slot(w);
    if (slot < 0) return -1;

    SimWorldEntity *e = &w->entities[slot];
    memset(e, 0, sizeof(*e));
    e->vessel = fresh_v;
    uint32_t id = w->next_entity_id++;
    char label[SIM_WORLD_NAME_MAX];
    if (custom_name && custom_name[0]) {
        snprintf(label, sizeof(label), "%s", custom_name);
    } else {
        snprintf(label, sizeof(label), "%s #%u", e->vessel.bp.name ? e->vessel.bp.name : "Vessel", id);
    }
    sw_init_entity_defaults(e, label, SIM_ENTITY_VESSEL, id);

    if (make_active || w->active_idx < 0) {
        w->active_idx = slot;
        if (w->target_idx == slot) w->target_idx = -1;
    }
    return slot;
}

int32_t sim_world_spawn_on_pad(SimWorld *w, int32_t body_idx, int32_t preset_idx,
                               const char *custom_name, bool make_active) {
    SimVessel fresh_v;
    sim_vessel_spawn_on_pad(&fresh_v, &w->solar, body_idx, preset_idx);
    return sw_place_pad_vessel(w, body_idx, &fresh_v, custom_name, make_active);
}

int32_t sim_world_spawn_blueprint(SimWorld *w, int32_t body_idx, const SimCraftBlueprint *bp,
                                  const char *custom_name, bool make_active) {
    if (!w || !bp || bp->part_count <= 0) return -1;
    SimVessel fresh_v;
    sim_vessel_spawn_custom_on_pad(&fresh_v, &w->solar, body_idx, bp);
    const char *lbl = (custom_name && custom_name[0]) ? custom_name : bp->name;
    return sw_place_pad_vessel(w, body_idx, &fresh_v, lbl, make_active);
}

int32_t sim_world_spawn_in_orbit(SimWorld *w, int32_t body_idx, double alt_m, int32_t preset_idx,
                                 const char *custom_name, bool make_active) {
    int32_t slot = sw_alloc_slot(w);
    if (slot < 0) return -1;

    SimWorldEntity *e = &w->entities[slot];
    memset(e, 0, sizeof(*e));
    sim_vessel_spawn_in_orbit(&e->vessel, &w->solar, body_idx, alt_m, preset_idx);
    sim_vessel_apply_difficulty(&e->vessel, w->difficulty);
    uint32_t id = w->next_entity_id++;
    char label[SIM_WORLD_NAME_MAX];
    if (custom_name && custom_name[0]) {
        snprintf(label, sizeof(label), "%s", custom_name);
    } else {
        snprintf(label, sizeof(label), "%s #%u", e->vessel.bp.name ? e->vessel.bp.name : "Vessel", id);
    }
    sw_init_entity_defaults(e, label, SIM_ENTITY_VESSEL, id);

    if (make_active || w->active_idx < 0) {
        w->active_idx = slot;
        if (w->target_idx == slot) w->target_idx = -1;
    }
    return slot;
}

bool sim_world_switch_active(SimWorld *w, int32_t entity_idx) {
    if (!w || entity_idx < 0 || entity_idx >= (int32_t)SIM_WORLD_MAX_VESSELS) return false;
    if (!w->entities[entity_idx].active) return false;
    w->active_idx = entity_idx;
    if (w->target_idx == entity_idx) w->target_idx = -1;
    w->entities[entity_idx].vessel.mesh_dirty = true;
    return true;
}

int32_t sim_world_cycle_active(SimWorld *w, int32_t delta, bool include_debris) {
    if (!w || delta == 0) return w ? w->active_idx : -1;
    int32_t start = (w->active_idx >= 0) ? w->active_idx : 0;
    int32_t dir = (delta > 0) ? 1 : -1;

    for (int32_t step = 1; step <= (int32_t)SIM_WORLD_MAX_VESSELS; ++step) {
        int32_t idx = (start + dir * step) % (int32_t)SIM_WORLD_MAX_VESSELS;
        if (idx < 0) idx += (int32_t)SIM_WORLD_MAX_VESSELS;
        const SimWorldEntity *e = &w->entities[idx];
        if (!e->active) continue;
        if (!include_debris && e->kind != SIM_ENTITY_VESSEL) continue;
        sim_world_switch_active(w, idx);
        return idx;
    }
    return w->active_idx;
}

bool sim_world_set_target(SimWorld *w, int32_t entity_idx) {
    if (!w) return false;
    if (entity_idx < 0) {
        w->target_idx = -1;
        return true;
    }
    if (entity_idx >= (int32_t)SIM_WORLD_MAX_VESSELS || !w->entities[entity_idx].active) return false;
    if (entity_idx == w->active_idx) return false;
    w->target_idx = entity_idx;
    return true;
}

uint32_t sim_world_count_active(const SimWorld *w) {
    if (!w) return 0;
    uint32_t n = 0;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (w->entities[i].active) n++;
    }
    return n;
}

/* ============================================================================
 * Particles & Surface Crater / Landing Sites
 * ============================================================================ */

void sim_world_emit_particle(SimWorld *w, SimParticleKind kind, int32_t soi_body,
                             Vec3d rel_pos_m, Vec3d rel_vel_mps,
                             float size_m, float grow_rate, float max_age_s,
                             float r, float g, float b, float a) {
    if (!w) return;
    SimParticle *p = &w->particles[w->particle_cursor];
    w->particle_cursor = (w->particle_cursor + 1U) % SIM_WORLD_MAX_PARTICLES;

    p->active = true;
    p->kind = kind;
    p->soi_body = soi_body;
    p->rel_pos_m = rel_pos_m;
    p->rel_vel_mps = rel_vel_mps;
    p->size_m = size_m;
    p->grow_rate = grow_rate;
    p->age_s = 0.0f;
    p->max_age_s = (max_age_s > 0.05f) ? max_age_s : 0.05f;
    p->color[0] = r; p->color[1] = g; p->color[2] = b; p->color[3] = a;
}

int32_t sim_world_record_site(SimWorld *w, int32_t body_idx, double lat_rad, double lon_rad,
                              float radius_m, bool is_crater, const char *label) {
    if (!w || body_idx < 0 || body_idx >= SIM_BODY_COUNT) return -1;
    uint32_t slot = w->site_count % SIM_WORLD_MAX_SITES;
    SimSurfaceSite *s = &w->sites[slot];
    s->active = true;
    s->body_idx = body_idx;
    s->lat_rad = lat_rad;
    s->lon_rad = lon_rad;
    s->radius_m = radius_m;
    s->ut_s = w->solar.sim_time_s;
    s->is_crater = is_crater;
    snprintf(s->label, sizeof(s->label), "%s", label ? label : (is_crater ? "Crater" : "Site"));
    if (w->site_count < SIM_WORLD_MAX_SITES) w->site_count++;
    return (int32_t)slot;
}

static void sw_emit_pyro_burst(SimWorld *w, int32_t soi_body, Vec3d rel_pos_m,
                               Vec3d rel_vel_mps, Quatd att, float ring_radius) {
    Vec3d right = quatd_rotate_vec3(att, vec3d_make(1.0, 0.0, 0.0));
    Vec3d nose  = quatd_rotate_vec3(att, vec3d_make(0.0, 1.0, 0.0));
    Vec3d dors  = quatd_rotate_vec3(att, vec3d_make(0.0, 0.0, 1.0));

    /* 22 dense expanding pyrobolt smoke puffs around the separation ring */
    for (int i = 0; i < 22; ++i) {
        double ang = (2.0 * SIM_PI * (double)i / 22.0) + (double)sw_rand_range(w, -0.15f, 0.15f);
        Vec3d radial = vec3d_add(vec3d_scale(right, cos(ang)), vec3d_scale(dors, sin(ang)));
        Vec3d p = vec3d_add(rel_pos_m, vec3d_scale(radial, (double)ring_radius * 0.95));
        double spd = (double)sw_rand_range(w, 4.0f, 11.5f);
        Vec3d dv = vec3d_add(vec3d_scale(radial, spd),
                             vec3d_scale(nose, (double)sw_rand_range(w, -2.5f, 1.8f)));
        sim_world_emit_particle(w, SIM_PARTICLE_PYRO_SMOKE, soi_body,
                                p, vec3d_add(rel_vel_mps, dv),
                                0.55f, 2.8f, sw_rand_range(w, 1.4f, 2.8f),
                                0.86f, 0.88f, 0.92f, 0.82f);
    }

    /* 16 bright incandescent pyrobolt sparks */
    for (int i = 0; i < 16; ++i) {
        double ang = (double)sw_rand_range(w, 0.0f, (float)(2.0 * SIM_PI));
        Vec3d radial = vec3d_add(vec3d_scale(right, cos(ang)), vec3d_scale(dors, sin(ang)));
        Vec3d p = vec3d_add(rel_pos_m, vec3d_scale(radial, (double)ring_radius));
        Vec3d dv = vec3d_add(vec3d_scale(radial, (double)sw_rand_range(w, 12.0f, 26.0f)),
                             vec3d_scale(nose, (double)sw_rand_range(w, -8.0f, 4.0f)));
        sim_world_emit_particle(w, SIM_PARTICLE_PYRO_SPARK, soi_body,
                                p, vec3d_add(rel_vel_mps, dv),
                                0.18f, -0.10f, sw_rand_range(w, 0.45f, 1.15f),
                                1.00f, 0.72f, 0.22f, 1.00f);
    }
}

/* ============================================================================
 * Real Physical Stage Separation (Spawns Core Stage + Radial Boosters as Debris)
 * ============================================================================ */

static int32_t sw_spawn_debris_from_parts(SimWorld *w, const SimWorldEntity *parent,
                                          SimEntityKind kind, const char *suffix,
                                          const SimPartSpec *parts, int32_t part_count,
                                          double remaining_fuel_kg,
                                          Vec3d offset_local_m, Vec3d dv_local_mps,
                                          Vec3d spin_local_rads) {
    if (part_count <= 0) return -1;
    int32_t slot = sw_alloc_slot(w);
    if (slot < 0) return -1;

    SimWorldEntity *d = &w->entities[slot];
    memset(d, 0, sizeof(*d));

    SimVessel *dv = &d->vessel;
    const SimVessel *pv = &parent->vessel;

    /* Copy single-stage blueprint containing strictly the detached parts */
    dv->bp.name = d->bp_name_storage;
    dv->preset_idx = pv->preset_idx;
    double min_y = 1.0e9;
    for (int32_t i = 0; i < part_count; ++i) {
        if (parts[i].y_bottom_m < min_y) min_y = parts[i].y_bottom_m;
    }
    for (int32_t i = 0; i < part_count && dv->bp.part_count < SIM_MAX_PARTS; ++i) {
        SimPartSpec cp = parts[i];
        cp.stage_idx = 0;
        cp.y_bottom_m = (float)((double)cp.y_bottom_m - min_y);
        dv->bp.parts[dv->bp.part_count++] = cp;
    }
    sim_bp_finalize(&dv->bp);

    dv->current_stage = 0;
    dv->stage_ignited = false;
    dv->throttle = 0.0;
    dv->sas_damp = false;
    dv->on_rails = false;
    dv->mesh_dirty = true;
    dv->stage_fuel_kg[0] = (remaining_fuel_kg > 0.0) ? remaining_fuel_kg : 0.0;
    if (dv->stage_fuel_kg[0] > dv->bp.stage_fuel_cap_kg[0]) {
        dv->stage_fuel_kg[0] = dv->bp.stage_fuel_cap_kg[0];
    }

    dv->soi_body = pv->soi_body;
    dv->state = (pv->state == SIM_FLIGHT_LANDED) ? SIM_FLIGHT_FLYING : pv->state;
    dv->met_s = pv->met_s;
    dv->pad_lat_rad = pv->pad_lat_rad;
    dv->pad_lon_rad = pv->pad_lon_rad;

    Vec3d off_w = quatd_rotate_vec3(pv->att, offset_local_m);
    Vec3d dv_w  = quatd_rotate_vec3(pv->att, dv_local_mps);
    dv->rel_pos_m = vec3d_add(pv->rel_pos_m, off_w);
    dv->rel_vel_mps = vec3d_add(pv->rel_vel_mps, dv_w);
    dv->att = pv->att;
    dv->ang_vel_rad = vec3d_add(pv->ang_vel_rad, spin_local_rads);
    dv->engine_heat = pv->engine_heat * 0.75; /* Spent nozzle cools down naturally */

    sim_vessel_refresh_telemetry(dv, &w->solar);

    uint32_t id = w->next_entity_id++;
    char label[SIM_WORLD_NAME_MAX];
    snprintf(label, sizeof(label), "%.24s %s", parent->name, suffix);
    sw_init_entity_defaults(d, label, kind, id);
    return slot;
}

int32_t sim_world_stage_active(SimWorld *w) {
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) return 0;
    SimVessel *v = &ent->vessel;
    if (v->state == SIM_FLIGHT_CRASHED) return 0;

    /* Case 1: First press ignites active stage engines + launch smoke burst */
    if (!v->stage_ignited) {
        sim_vessel_stage_action(v);
        if (v->altitude_m < 80.0) {
            Vec3d up = vec3d_norm(v->rel_pos_m);
            Vec3d right = quatd_rotate_vec3(v->att, vec3d_make(1.0, 0.0, 0.0));
            Vec3d dors  = quatd_rotate_vec3(v->att, vec3d_make(0.0, 0.0, 1.0));
            for (int i = 0; i < 24; ++i) {
                double ang = 2.0 * SIM_PI * (double)i / 24.0;
                Vec3d rad = vec3d_add(vec3d_scale(right, cos(ang)), vec3d_scale(dors, sin(ang)));
                Vec3d dv = vec3d_add(vec3d_scale(rad, (double)sw_rand_range(w, 8.0f, 18.0f)),
                                     vec3d_scale(up, (double)sw_rand_range(w, 1.0f, 4.5f)));
                sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, v->soi_body,
                                        v->rel_pos_m, vec3d_add(v->rel_vel_mps, dv),
                                        2.2f, 4.5f, sw_rand_range(w, 2.2f, 4.2f),
                                        0.92f, 0.90f, 0.86f, 0.72f);
            }
        }
        return 0;
    }

    /* Case 2: Separate spent stage into physical debris entities with pyrobolt impulse */
    if (v->current_stage + 1 >= v->bp.stage_count) {
        fprintf(stdout, "[STAGE] Final stage already active on %s.\n", ent->name);
        return 0;
    }

    const int32_t old_stg = v->current_stage;
    const double old_bottom_y = sim_vessel_active_bottom_y(v);
    const double new_bottom_y = v->bp.stage_bottom_y_m[old_stg + 1];
    const double stack_shift_y = fmax(new_bottom_y - old_bottom_y, 1.0);
    const double old_fuel_kg = v->stage_fuel_kg[old_stg];

    SimPartSpec core_parts[SIM_MAX_PARTS];
    int32_t core_count = 0;
    int32_t spawned = 0;
    double detached_mass_total = 0.0;
    float sep_radius = 1.85f;

    /* Separate radial boosters individually (flying outward + aft), collect core parts */
    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx != old_stg) continue;

        if (p->type == SIM_PART_DECOUPLER) {
            sep_radius = p->top_radius_m;
        }

        if (p->type == SIM_PART_BOOSTER && p->symmetry > 1) {
            double per_fuel = (v->bp.stage_fuel_cap_kg[old_stg] > 1.0)
                                  ? (old_fuel_kg * (p->fuel_cap_kg / v->bp.stage_fuel_cap_kg[old_stg]))
                                  : 0.0;
            for (int s = 0; s < p->symmetry; ++s) {
                double ang = 2.0 * SIM_PI * (double)s / (double)p->symmetry;
                float ca = (float)cos(ang), sa = (float)sin(ang);
                SimPartSpec single = *p;
                single.symmetry = 1;
                single.radial_offset_m = 0.0f;

                Vec3d off_loc = vec3d_make((double)(p->radial_offset_m * ca),
                                           (double)p->y_bottom_m - old_bottom_y,
                                           (double)(p->radial_offset_m * sa));
                Vec3d dv_loc = vec3d_make((double)(3.2f * ca), -2.4, (double)(3.2f * sa));
                Vec3d spin = vec3d_make((double)(-0.22f * sa), 0.05, (double)(0.22f * ca));
                int32_t bs = sw_spawn_debris_from_parts(w, ent, SIM_ENTITY_BOOSTER_DEBRIS, "Booster",
                                                        &single, 1, per_fuel, off_loc, dv_loc, spin);
                if (bs >= 0) {
                    detached_mass_total += w->entities[bs].vessel.current_mass_kg;
                    spawned++;
                }
            }
        } else {
            core_parts[core_count++] = *p;
        }
    }

    /* Spawn main core spent stage at exact old bottom position with aft pyrobolt kick */
    double core_fuel = old_fuel_kg * 0.5;
    if (core_count > 0) {
        Vec3d core_off = vec3d_make(0.0, -0.35, 0.0);
        Vec3d core_dv  = vec3d_make((double)sw_rand_range(w, -0.15f, 0.15f),
                                    -2.8,
                                    (double)sw_rand_range(w, -0.15f, 0.15f));
        Vec3d core_spin = vec3d_make((double)sw_rand_range(w, -0.12f, 0.12f),
                                     (double)sw_rand_range(w, -0.06f, 0.06f),
                                     (double)sw_rand_range(w, -0.12f, 0.12f));
        int32_t cs = sw_spawn_debris_from_parts(w, ent, SIM_ENTITY_STAGE_DEBRIS, "Stage",
                                                core_parts, core_count, core_fuel,
                                                core_off, core_dv, core_spin);
        if (cs >= 0) {
            detached_mass_total += w->entities[cs].vessel.current_mass_kg;
            spawned++;
        }
    }

    /* Advance upper stage position to its real physical place along +Y & conserve momentum */
    Vec3d nose_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
    Vec3d sep_ring_rel = vec3d_add(v->rel_pos_m, vec3d_scale(nose_w, stack_shift_y));

    v->current_stage++;
    v->stage_fuel_kg[old_stg] = 0.0;
    v->engine_heat = 0.0; /* Fresh upper-stage engine starts cold! */
    v->mesh_dirty = true;
    v->rel_pos_m = vec3d_add(v->rel_pos_m, vec3d_scale(nose_w, stack_shift_y));

    double upper_mass = sim_vessel_total_mass(v);
    double recoil_dv = (upper_mass > 10.0) ? fmin(2.8 * (detached_mass_total / upper_mass), 4.5) : 0.6;
    if (recoil_dv < 0.45) recoil_dv = 0.45;
    v->rel_vel_mps = vec3d_add(v->rel_vel_mps, vec3d_scale(nose_w, recoil_dv));
    sim_vessel_refresh_telemetry(v, &w->solar);

    /* Burst pyro smoke + hot sparks at the separation ring */
    sw_emit_pyro_burst(w, v->soi_body, sep_ring_rel, v->rel_vel_mps, v->att, sep_radius);
    w->stage_event_count++;

    fprintf(stdout, "[WORLD STAGE] %s separated -> Stage %d/%d (+%.2f m/s kick, spawned %d physical debris)\n",
            ent->name, v->current_stage + 1, v->bp.stage_count, recoil_dv, spawned);
    return spawned;
}

/* Re-packs active stages after individual part removal (boosters / partial breakup) */
static void sw_compact_vessel_parts(SimVessel *v, const SimPartSpec *keep, int32_t keep_cnt) {
    if (keep_cnt <= 0) return;
    double saved_fuel[SIM_MAX_STAGES];
    memcpy(saved_fuel, v->stage_fuel_kg, sizeof(saved_fuel));

    int32_t min_stg = 999;
    for (int32_t i = 0; i < keep_cnt; ++i) {
        if (keep[i].stage_idx < min_stg) min_stg = keep[i].stage_idx;
    }
    if (min_stg < 0 || min_stg >= SIM_MAX_STAGES) min_stg = 0;

    double min_y = 1.0e9;
    for (int32_t i = 0; i < keep_cnt; ++i) {
        if (keep[i].y_bottom_m < min_y) min_y = keep[i].y_bottom_m;
    }

    const char *bp_name = v->bp.name;
    memset(&v->bp, 0, sizeof(v->bp));
    v->bp.name = bp_name;
    for (int32_t i = 0; i < keep_cnt && v->bp.part_count < SIM_MAX_PARTS; ++i) {
        SimPartSpec p = keep[i];
        p.stage_idx -= min_stg;
        if (p.stage_idx < 0) p.stage_idx = 0;
        if (p.stage_idx >= SIM_MAX_STAGES) p.stage_idx = SIM_MAX_STAGES - 1;
        p.y_bottom_m = (float)((double)p.y_bottom_m - min_y);
        v->bp.parts[v->bp.part_count++] = p;
    }
    sim_bp_finalize(&v->bp);

    for (int s = 0; s < SIM_MAX_STAGES; ++s) {
        int old_s = s + min_stg;
        double f = (old_s >= 0 && old_s < SIM_MAX_STAGES) ? saved_fuel[old_s] : 0.0;
        if (f > v->bp.stage_fuel_cap_kg[s]) f = v->bp.stage_fuel_cap_kg[s];
        v->stage_fuel_kg[s] = f;
    }
    v->current_stage = 0;
    v->mesh_dirty = true;
}

int32_t sim_world_decouple_part(SimWorld *w, int32_t part_idx) {
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) return 0;
    SimVessel *v = &ent->vessel;
    if (v->state == SIM_FLIGHT_CRASHED) return 0;
    if (part_idx < 0 || part_idx >= v->bp.part_count) return 0;

    const SimPartSpec clicked = v->bp.parts[part_idx];
    if (clicked.stage_idx < v->current_stage) return 0;

    /* Case A: Clicking radial boosters jettisons just those boosters immediately */
    if (clicked.type == SIM_PART_BOOSTER && clicked.symmetry > 1) {
        int32_t stg = clicked.stage_idx;
        double old_bottom_y = sim_vessel_active_bottom_y(v);
        double per_fuel = (v->bp.stage_fuel_cap_kg[stg] > 1.0)
                              ? (v->stage_fuel_kg[stg] * (clicked.fuel_cap_kg / v->bp.stage_fuel_cap_kg[stg]))
                              : 0.0;
        int32_t spawned = 0;
        for (int s = 0; s < clicked.symmetry; ++s) {
            double ang = 2.0 * SIM_PI * (double)s / (double)clicked.symmetry;
            float ca = (float)cos(ang), sa = (float)sin(ang);
            SimPartSpec single = clicked;
            single.symmetry = 1;
            single.radial_offset_m = 0.0f;

            Vec3d off_loc = vec3d_make((double)(clicked.radial_offset_m * ca),
                                       (double)clicked.y_bottom_m - old_bottom_y,
                                       (double)(clicked.radial_offset_m * sa));
            Vec3d dv_loc = vec3d_make((double)(4.2f * ca), -1.8, (double)(4.2f * sa));
            Vec3d spin = vec3d_make((double)(-0.28f * sa), 0.04, (double)(0.28f * ca));
            int32_t bs = sw_spawn_debris_from_parts(w, ent, SIM_ENTITY_BOOSTER_DEBRIS, "Booster",
                                                    &single, 1, per_fuel, off_loc, dv_loc, spin);
            if (bs >= 0) spawned++;
            Vec3d puff_pos = vec3d_add(v->rel_pos_m, quatd_rotate_vec3(v->att, off_loc));
            sw_emit_pyro_burst(w, v->soi_body, puff_pos, v->rel_vel_mps, v->att, clicked.radius_m);
        }

        v->stage_fuel_kg[stg] = fmax(0.0, v->stage_fuel_kg[stg] - per_fuel * (double)clicked.symmetry);
        SimPartSpec keep[SIM_MAX_PARTS];
        int32_t kcnt = 0;
        for (int i = 0; i < v->bp.part_count; ++i) {
            if (i == part_idx || v->bp.parts[i].stage_idx < v->current_stage) continue;
            keep[kcnt++] = v->bp.parts[i];
        }
        sw_compact_vessel_parts(v, keep, kcnt);
        sim_vessel_refresh_telemetry(v, &w->solar);
        fprintf(stdout, "[DECOUPLE] Jettisoned %d radial boosters from %s\n", spawned, ent->name);
        return spawned;
    }

    /* Case B: Clicking any interstage decoupler fires it immediately (even out of sequence!) */
    if (clicked.type != SIM_PART_DECOUPLER) return 0;
    int32_t cut_stg = clicked.stage_idx;
    if (cut_stg + 1 >= v->bp.stage_count) return 0;

    const double old_bottom_y = sim_vessel_active_bottom_y(v);
    const double new_bottom_y = v->bp.stage_bottom_y_m[cut_stg + 1];
    const double stack_shift_y = fmax(new_bottom_y - old_bottom_y, 1.0);

    SimPartSpec lower_parts[SIM_MAX_PARTS];
    int32_t lower_cnt = 0;
    double lower_fuel = 0.0;
    int32_t spawned = 0;
    double detached_mass_total = 0.0;

    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage || p->stage_idx > cut_stg) continue;

        if (p->type == SIM_PART_BOOSTER && p->symmetry > 1) {
            double per_fuel = (v->bp.stage_fuel_cap_kg[p->stage_idx] > 1.0)
                                  ? (v->stage_fuel_kg[p->stage_idx] * (p->fuel_cap_kg / v->bp.stage_fuel_cap_kg[p->stage_idx]))
                                  : 0.0;
            for (int s = 0; s < p->symmetry; ++s) {
                double ang = 2.0 * SIM_PI * (double)s / (double)p->symmetry;
                float ca = (float)cos(ang), sa = (float)sin(ang);
                SimPartSpec single = *p;
                single.symmetry = 1;
                single.radial_offset_m = 0.0f;
                Vec3d off_loc = vec3d_make((double)(p->radial_offset_m * ca),
                                           (double)p->y_bottom_m - old_bottom_y,
                                           (double)(p->radial_offset_m * sa));
                Vec3d dv_loc = vec3d_make((double)(3.4f * ca), -2.4, (double)(3.4f * sa));
                Vec3d spin = vec3d_make((double)(-0.22f * sa), 0.05, (double)(0.22f * ca));
                int32_t bs = sw_spawn_debris_from_parts(w, ent, SIM_ENTITY_BOOSTER_DEBRIS, "Booster",
                                                        &single, 1, per_fuel, off_loc, dv_loc, spin);
                if (bs >= 0) {
                    detached_mass_total += w->entities[bs].vessel.current_mass_kg;
                    spawned++;
                }
            }
        } else if (lower_cnt < SIM_MAX_PARTS) {
            lower_parts[lower_cnt++] = *p;
        }
    }

    for (int s = v->current_stage; s <= cut_stg; ++s) {
        lower_fuel += v->stage_fuel_kg[s];
        v->stage_fuel_kg[s] = 0.0;
    }

    if (lower_cnt > 0) {
        Vec3d core_off = vec3d_make(0.0, -0.40, 0.0);
        Vec3d core_dv  = vec3d_make((double)sw_rand_range(w, -0.20f, 0.20f),
                                    -3.0,
                                    (double)sw_rand_range(w, -0.20f, 0.20f));
        Vec3d core_spin = vec3d_make((double)sw_rand_range(w, -0.14f, 0.14f),
                                     (double)sw_rand_range(w, -0.06f, 0.06f),
                                     (double)sw_rand_range(w, -0.14f, 0.14f));
        int32_t cs = sw_spawn_debris_from_parts(w, ent, SIM_ENTITY_STAGE_DEBRIS, "Stage",
                                                lower_parts, lower_cnt, lower_fuel,
                                                core_off, core_dv, core_spin);
        if (cs >= 0) {
            detached_mass_total += w->entities[cs].vessel.current_mass_kg;
            spawned++;
        }
    }

    Vec3d nose_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
    Vec3d sep_ring_rel = vec3d_add(v->rel_pos_m, vec3d_scale(nose_w, stack_shift_y));

    v->current_stage = cut_stg + 1;
    v->engine_heat = 0.0;
    v->mesh_dirty = true;
    if (v->state == SIM_FLIGHT_LANDED) v->state = SIM_FLIGHT_FLYING;
    v->rel_pos_m = vec3d_add(v->rel_pos_m, vec3d_scale(nose_w, stack_shift_y));

    double upper_mass = sim_vessel_total_mass(v);
    double recoil_dv = (upper_mass > 10.0) ? fmin(3.0 * (detached_mass_total / upper_mass), 5.0) : 0.8;
    if (recoil_dv < 0.65) recoil_dv = 0.65;
    v->rel_vel_mps = vec3d_add(v->rel_vel_mps, vec3d_scale(nose_w, recoil_dv));
    sim_vessel_refresh_telemetry(v, &w->solar);

    sw_emit_pyro_burst(w, v->soi_body, sep_ring_rel, v->rel_vel_mps, v->att, clicked.top_radius_m);
    w->cam_shake_amp = fmax(w->cam_shake_amp, 0.35);
    w->stage_event_count++;

    fprintf(stdout, "[DECOUPLE] Fired decoupler (part #%d) on %s -> Stage %d/%d (+%.2f m/s, %d debris)\n",
            part_idx, ent->name, v->current_stage + 1, v->bp.stage_count, recoil_dv, spawned);
    return spawned;
}

bool sim_world_deploy_chute_active(SimWorld *w) {
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) return false;
    bool ok = sim_vessel_deploy_chute(&ent->vessel);
    if (ok) w->chute_event_count++;
    return ok;
}

bool sim_world_cut_chute_active(SimWorld *w) {
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) return false;
    return sim_vessel_cut_chute(&ent->vessel);
}

void sim_world_toggle_engine_active(SimWorld *w) {
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) return;
    ent->vessel.engine_shutdown = !ent->vessel.engine_shutdown;
    if (!ent->vessel.engine_shutdown && !ent->vessel.stage_ignited) {
        ent->vessel.stage_ignited = true;
    }
    sim_vessel_refresh_telemetry(&ent->vessel, &w->solar);
    fprintf(stdout, "[PART] %s Engine: %s\n", ent->name,
            ent->vessel.engine_shutdown ? "SHUTDOWN" : "ACTIVE");
}

void sim_world_toggle_tvc_active(SimWorld *w) {
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) return;
    ent->vessel.tvc_disabled = !ent->vessel.tvc_disabled;
    fprintf(stdout, "[PART] %s TVC Gimbal: %s\n", ent->name,
            ent->vessel.tvc_disabled ? "LOCKED" : "FREE");
}

bool sim_world_dump_fuel_part(SimWorld *w, int32_t part_idx) {
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) return false;
    SimVessel *v = &ent->vessel;
    if (part_idx < 0 || part_idx >= v->bp.part_count) return false;
    int32_t stg = v->bp.parts[part_idx].stage_idx;
    if (stg < v->current_stage || stg >= v->bp.stage_count) return false;
    if (v->stage_fuel_kg[stg] <= 1.0) return false;

    double dump = fmax(v->bp.stage_fuel_cap_kg[stg] * 0.25, 1000.0);
    if (dump > v->stage_fuel_kg[stg]) dump = v->stage_fuel_kg[stg];
    v->stage_fuel_kg[stg] -= dump;
    sim_vessel_refresh_telemetry(v, &w->solar);

    /* Emit venting propellant cloud from tank */
    double y_loc = (double)v->bp.parts[part_idx].y_bottom_m - sim_vessel_active_bottom_y(v) +
                   (double)v->bp.parts[part_idx].height_m * 0.5;
    Vec3d right = quatd_rotate_vec3(v->att, vec3d_make(1.0, 0.0, 0.0));
    Vec3d nose  = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
    Vec3d vent_p = vec3d_add(v->rel_pos_m, vec3d_scale(nose, y_loc));
    for (int i = 0; i < 10; ++i) {
        double sgn = (i & 1) ? 1.0 : -1.0;
        Vec3d dv = vec3d_scale(right, sgn * (double)sw_rand_range(w, 6.0f, 14.0f));
        sim_world_emit_particle(w, SIM_PARTICLE_RCS_GAS, v->soi_body,
                                vent_p, vec3d_add(v->rel_vel_mps, dv),
                                0.65f, 2.6f, 1.1f, 0.90f, 0.95f, 1.00f, 0.72f);
    }
    fprintf(stdout, "[PART] Dumped %.0f kg propellant from Stage %d on %s\n", dump, stg + 1, ent->name);
    return true;
}

/* ============================================================================
 * Honest TVC + RCS Physics & Parallel Multi-Vessel Simulation Step
 * ============================================================================ */

static void sw_step_entity_tvc_and_rcs(SimWorldEntity *ent, const SimControlInput *in,
                                       double dt_sim, double dt_real) {
    SimVessel *v = &ent->vessel;
    memset(ent->rcs.jet_fire, 0, sizeof(ent->rcs.jet_fire));

    if (v->state != SIM_FLIGHT_FLYING || v->on_rails) {
        ent->tvc.pitch_rad *= (float)fmax(0.0, 1.0 - 10.0 * dt_real);
        ent->tvc.yaw_rad   *= (float)fmax(0.0, 1.0 - 10.0 * dt_real);
        ent->tvc.roll_rad  *= (float)fmax(0.0, 1.0 - 10.0 * dt_real);
        return;
    }

    /* 1. Live TVC Gimbal Actuator (+/- 6 deg) + physical engine-gimbal torque */
    bool thrusting = (v->current_thrust_n > 10.0 && !v->tvc_disabled);
    float max_g = (ent->tvc.max_gimbal_rad > 1e-4f) ? ent->tvc.max_gimbal_rad : (float)(6.0 * SIM_DEG2RAD);
    float tgt_p = thrusting ? (float)in->pitch * max_g : 0.0f;
    float tgt_y = thrusting ? (float)in->yaw   * max_g : 0.0f;
    float tgt_r = thrusting ? (float)in->roll  * max_g : 0.0f;
    float slew = (float)fmin(1.0, dt_real * 14.0);
    ent->tvc.pitch_rad += (tgt_p - ent->tvc.pitch_rad) * slew;
    ent->tvc.yaw_rad   += (tgt_y - ent->tvc.yaw_rad)   * slew;
    ent->tvc.roll_rad  += (tgt_r - ent->tvc.roll_rad)  * slew;

    if (thrusting && v->current_mass_kg > 100.0) {
        double active_h = v->bp.stage_top_y_m[v->bp.stage_count - 1] - sim_vessel_active_bottom_y(v);
        if (active_h < 4.0) active_h = 4.0;
        double lever_arm = active_h * 0.42;
        double moi_pitch = v->current_mass_kg * (active_h * active_h) / 12.0;
        double moi_roll  = v->current_mass_kg * 3.5;
        double tau_p = v->current_thrust_n * sin((double)ent->tvc.pitch_rad) * lever_arm;
        double tau_y = v->current_thrust_n * sin((double)ent->tvc.yaw_rad)   * lever_arm;
        double tau_r = v->current_thrust_n * sin((double)ent->tvc.roll_rad)  * 0.85;
        v->ang_vel_rad.x += (tau_p / fmax(moi_pitch, 100.0)) * dt_sim * 0.35;
        v->ang_vel_rad.z += (tau_y / fmax(moi_pitch, 100.0)) * dt_sim * 0.35;
        v->ang_vel_rad.y += (tau_r / fmax(moi_roll,  100.0)) * dt_sim * 0.25;
    }

    /* 2. Honest RCS Thruster Contribution (Rotational WASDQE + Linear Docking IJKLHN + MonoProp) */
    if (!ent->rcs.enabled || ent->rcs.monoprop_kg <= 1.0e-4 || ent->rcs.thruster_n <= 1.0) {
        return;
    }

    double f_each = ent->rcs.thruster_n;
    double active_h = v->bp.stage_top_y_m[v->bp.stage_count - 1] - sim_vessel_active_bottom_y(v);
    if (active_h < 3.0) active_h = 3.0;
    double rcs_arm = active_h * 0.44;

    /* Map linear translation & rotational commands onto 16 individual micro-nozzles */
    float tx = (float)sim_clampf((float)in->trans_x, -1.0f, 1.0f);
    float ty = (float)sim_clampf((float)in->trans_y, -1.0f, 1.0f);
    float tz = (float)sim_clampf((float)in->trans_z, -1.0f, 1.0f);
    float rp = (float)sim_clampf((float)in->pitch,   -1.0f, 1.0f);
    float ry = (float)sim_clampf((float)in->yaw,     -1.0f, 1.0f);
    float rr = (float)sim_clampf((float)in->roll,    -1.0f, 1.0f);

    /* Upper quad (0:+X, 1:-X, 2:+Z, 3:-Z) & Lower quad (4:+X, 5:-X, 6:+Z, 7:-Z) */
    ent->rcs.jet_fire[0] = sim_clampf( fmaxf(0.0f, -tx) + fmaxf(0.0f, -ry), 0.0f, 1.0f);
    ent->rcs.jet_fire[1] = sim_clampf( fmaxf(0.0f,  tx) + fmaxf(0.0f,  ry), 0.0f, 1.0f);
    ent->rcs.jet_fire[2] = sim_clampf( fmaxf(0.0f, -tz) + fmaxf(0.0f, -rp), 0.0f, 1.0f);
    ent->rcs.jet_fire[3] = sim_clampf( fmaxf(0.0f,  tz) + fmaxf(0.0f,  rp), 0.0f, 1.0f);

    ent->rcs.jet_fire[4] = sim_clampf( fmaxf(0.0f, -tx) + fmaxf(0.0f,  ry), 0.0f, 1.0f);
    ent->rcs.jet_fire[5] = sim_clampf( fmaxf(0.0f,  tx) + fmaxf(0.0f, -ry), 0.0f, 1.0f);
    ent->rcs.jet_fire[6] = sim_clampf( fmaxf(0.0f, -tz) + fmaxf(0.0f,  rp), 0.0f, 1.0f);
    ent->rcs.jet_fire[7] = sim_clampf( fmaxf(0.0f,  tz) + fmaxf(0.0f, -rp), 0.0f, 1.0f);

    /* Fore / aft axial docking nozzles (8..9 push +Y, 10..11 push -Y) */
    ent->rcs.jet_fire[8]  = fmaxf(0.0f,  ty);
    ent->rcs.jet_fire[9]  = fmaxf(0.0f,  ty);
    ent->rcs.jet_fire[10] = fmaxf(0.0f, -ty);
    ent->rcs.jet_fire[11] = fmaxf(0.0f, -ty);

    /* Tangential roll couples (12..13 CW, 14..15 CCW) */
    ent->rcs.jet_fire[12] = fmaxf(0.0f,  rr);
    ent->rcs.jet_fire[13] = fmaxf(0.0f,  rr);
    ent->rcs.jet_fire[14] = fmaxf(0.0f, -rr);
    ent->rcs.jet_fire[15] = fmaxf(0.0f, -rr);

    double total_fire = 0.0;
    for (uint32_t j = 0; j < SIM_RCS_NOZZLE_COUNT; ++j) {
        total_fire += (double)ent->rcs.jet_fire[j];
    }
    if (total_fire < 1.0e-4) return;

    /* Net linear force (local body frame) from all active RCS jets */
    double fx = ((double)(ent->rcs.jet_fire[1] + ent->rcs.jet_fire[5]) -
                 (double)(ent->rcs.jet_fire[0] + ent->rcs.jet_fire[4])) * f_each;
    double fy = ((double)(ent->rcs.jet_fire[8] + ent->rcs.jet_fire[9]) -
                 (double)(ent->rcs.jet_fire[10] + ent->rcs.jet_fire[11])) * f_each;
    double fz = ((double)(ent->rcs.jet_fire[3] + ent->rcs.jet_fire[7]) -
                 (double)(ent->rcs.jet_fire[2] + ent->rcs.jet_fire[6])) * f_each;

    double mass = fmax(v->current_mass_kg, 50.0);
    Vec3d acc_loc = vec3d_make(fx / mass, fy / mass, fz / mass);
    Vec3d acc_w = quatd_rotate_vec3(v->att, acc_loc);
    v->rel_vel_mps = vec3d_add(v->rel_vel_mps, vec3d_scale(acc_w, dt_sim));

    /* Net rotational torque from upper/lower couples + roll jets */
    double tau_pitch = ((double)(ent->rcs.jet_fire[3] + ent->rcs.jet_fire[6]) -
                        (double)(ent->rcs.jet_fire[2] + ent->rcs.jet_fire[7])) * f_each * rcs_arm;
    double tau_yaw   = ((double)(ent->rcs.jet_fire[1] + ent->rcs.jet_fire[4]) -
                        (double)(ent->rcs.jet_fire[0] + ent->rcs.jet_fire[5])) * f_each * rcs_arm;
    double tau_roll  = ((double)(ent->rcs.jet_fire[12] + ent->rcs.jet_fire[13]) -
                        (double)(ent->rcs.jet_fire[14] + ent->rcs.jet_fire[15])) * f_each * 2.0;

    double moi_p = mass * (active_h * active_h) / 12.0;
    double moi_r = mass * 3.5;
    v->ang_vel_rad.x += (tau_pitch / fmax(moi_p, 80.0)) * dt_sim;
    v->ang_vel_rad.z += (tau_yaw   / fmax(moi_p, 80.0)) * dt_sim;
    v->ang_vel_rad.y += (tau_roll  / fmax(moi_r, 40.0)) * dt_sim;

    /* Tsiolkovsky MonoPropellant consumption */
    double mdot = (total_fire * f_each) / (fmax(ent->rcs.isp_s, 100.0) * SIM_G0_MPS2);
    ent->rcs.monoprop_kg -= mdot * dt_sim;
    if (ent->rcs.monoprop_kg < 0.0) ent->rcs.monoprop_kg = 0.0;
}

typedef struct {
    SimWorld *world;
    uint32_t entity_indices[SIM_WORLD_MAX_VESSELS];
    uint8_t crashed_now[SIM_WORLD_MAX_VESSELS];
    SimControlInput active_input;
    double dt_real;
    double dt_sim;
} SimWorldStepCtx;

static void sw_parallel_entity_step(uint32_t start, uint32_t end, uint32_t thread_idx, void *ud) {
    (void)thread_idx;
    SimWorldStepCtx *ctx = (SimWorldStepCtx *)ud;
    SimWorld *w = ctx->world;
    /* Stack-local snapshot of solar state ensures zero data races in sim_vessel_step */
    SimSolarSystem solar_snap = w->solar;

    for (uint32_t k = start; k < end; ++k) {
        uint32_t idx = ctx->entity_indices[k];
        SimWorldEntity *e = &w->entities[idx];
        SimFlightState prev_state = e->vessel.state;
        bool is_active = ((int32_t)idx == w->active_idx);

        if (is_active) {
            if (e->vessel.state == SIM_FLIGHT_LANDED && !e->vessel.on_launchpad &&
                e->rcs.enabled && e->rcs.monoprop_kg > 1e-4 &&
                (fabs(ctx->active_input.trans_x) > 0.05 || fabs(ctx->active_input.trans_y) > 0.05 ||
                 fabs(ctx->active_input.trans_z) > 0.05)) {
                e->vessel.state = SIM_FLIGHT_FLYING;
                e->vessel.rest_timer_s = 0.0;
            }
            sim_vessel_step(&e->vessel, &solar_snap, ctx->dt_real,
                            ctx->active_input.pitch, ctx->active_input.yaw, ctx->active_input.roll);
            sw_step_entity_tvc_and_rcs(e, &ctx->active_input, ctx->dt_sim, ctx->dt_real);
        } else {
            sim_vessel_step(&e->vessel, &solar_snap, ctx->dt_real, 0.0, 0.0, 0.0);
            SimControlInput zero_in = {0};
            sw_step_entity_tvc_and_rcs(e, &zero_in, ctx->dt_sim, ctx->dt_real);
        }

        e->age_s += ctx->dt_sim;
        ctx->crashed_now[k] = (prev_state != SIM_FLIGHT_CRASHED &&
                               e->vessel.state == SIM_FLIGHT_CRASHED) ? 1U : 0U;
    }
}

static void sw_step_particles(SimWorld *w, double dt_sim) {
    uint32_t alive = 0;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_PARTICLES; ++i) {
        SimParticle *p = &w->particles[i];
        if (!p->active) continue;
        p->age_s += (float)dt_sim;
        if (p->age_s >= p->max_age_s) {
            p->active = false;
            continue;
        }

        /* Simple central gravity + atmospheric drag for debris/smoke realism */
        const SimCelestialBody *b = &w->solar.bodies[p->soi_body];
        double r2 = vec3d_dot(p->rel_pos_m, p->rel_pos_m);
        double r = sqrt(r2);
        if (r > 100.0) {
            Vec3d grav = vec3d_scale(p->rel_pos_m, -b->mu_m3s2 / (r2 * r));
            p->rel_vel_mps = vec3d_add(p->rel_vel_mps, vec3d_scale(grav, dt_sim));
            if (p->kind == SIM_PARTICLE_LAUNCH_SMOKE || p->kind == SIM_PARTICLE_PYRO_SMOKE ||
                p->kind == SIM_PARTICLE_IMPACT_DEBRIS) {
                double alt = r - b->radius_m;
                double rho = 0.0, patm = 0.0;
                sim_sample_atmosphere(p->soi_body, alt, &rho, &patm);
                if (rho > 0.01) {
                    Vec3d up_p = vec3d_scale(p->rel_pos_m, 1.0 / r);
                    Vec3d v_air = vec3d_cross(sim_vessel_body_omega(b), p->rel_pos_m);
                    Vec3d dv = vec3d_sub(p->rel_vel_mps, v_air);
                    double drag_k = (p->kind == SIM_PARTICLE_IMPACT_DEBRIS) ? 1.8 : 1.4;
                    double damp = exp(-rho * drag_k * dt_sim);
                    Vec3d next_v = vec3d_add(v_air, vec3d_scale(dv, damp));
                    if (p->kind == SIM_PARTICLE_IMPACT_DEBRIS) {
                        /* Thermal plume buoyancy makes hot black explosion smoke rise above crater */
                        next_v = vec3d_add(next_v, vec3d_scale(up_p, 11.5 * dt_sim));
                    }
                    p->rel_vel_mps = next_v;
                }
            }
        }
        p->rel_pos_m = vec3d_add(p->rel_pos_m, vec3d_scale(p->rel_vel_mps, dt_sim));
        p->size_m += p->grow_rate * (float)dt_sim;
        if (p->size_m < 0.05f) p->size_m = 0.05f;
        alive++;
    }
    w->active_particle_count = alive;
}

/* ============================================================================
 * Partial Destruction (Bottom-First Breakup) & Vessel-vs-Vessel Collisions
 * ============================================================================ */

/* Full multi-layer physical explosion: blinding orange-white fireball flash, flying sparks & thick black smoke */
static void sw_emit_impact_explosion(SimWorld *w, int32_t soi_body, Vec3d rel_pos_m,
                                     Vec3d base_vel_mps, Vec3d normal_w, int count, float scale) {
    w->explosion_event_count++;
    /* 1. Core blinding fireball flash (bright orange-white Bloom-visible plasma core) */
    for (int f = 0; f < 5; ++f) {
        Vec3d jitter = vec3d_make((double)sw_rand_range(w, -2.5f, 2.5f) * scale,
                                  (double)sw_rand_range(w, -2.5f, 2.5f) * scale,
                                  (double)sw_rand_range(w, -2.5f, 2.5f) * scale);
        Vec3d dv = vec3d_add(jitter, vec3d_scale(normal_w, (double)sw_rand_range(w, 2.0f, 9.0f) * scale));
        sim_world_emit_particle(w, SIM_PARTICLE_REENTRY_PLASMA, soi_body,
                                vec3d_add(rel_pos_m, jitter), vec3d_add(base_vel_mps, dv),
                                (3.8f + 1.8f * (float)f) * scale, 11.0f * scale,
                                sw_rand_range(w, 0.35f, 0.72f),
                                1.00f, 0.68f - 0.08f * (float)f, 0.18f, 1.00f);
    }

    /* 2. High-velocity incandescent sparks + thick dark rising smoke & fiery debris clouds */
    int n = (count < 12) ? 12 : count;
    for (int i = 0; i < n; ++i) {
        Vec3d rnd = vec3d_make((double)sw_rand_range(w, -18.0f, 18.0f) * scale,
                               (double)sw_rand_range(w, -18.0f, 18.0f) * scale,
                               (double)sw_rand_range(w, -18.0f, 18.0f) * scale);
        Vec3d dv = vec3d_add(rnd, vec3d_scale(normal_w, (double)sw_rand_range(w, 7.0f, 30.0f) * scale));
        int mode = i % 3;
        if (mode == 0) {
            /* Bright white-amber burning sparks */
            sim_world_emit_particle(w, SIM_PARTICLE_PYRO_SPARK, soi_body,
                                    rel_pos_m, vec3d_add(base_vel_mps, vec3d_scale(dv, 1.45)),
                                    0.42f * scale, 0.15f * scale,
                                    sw_rand_range(w, 0.75f, 1.85f),
                                    1.00f, 0.74f, 0.22f, 1.00f);
        } else if (mode == 1) {
            /* Secondary orange flame licks */
            sim_world_emit_particle(w, SIM_PARTICLE_REENTRY_PLASMA, soi_body,
                                    rel_pos_m, vec3d_add(base_vel_mps, vec3d_scale(dv, 0.80)),
                                    1.9f * scale, 5.2f * scale,
                                    sw_rand_range(w, 0.65f, 1.35f),
                                    1.00f, 0.38f, 0.06f, 0.92f);
        } else {
            /* Dense dark soot-grey/black smoke plume billowing upward */
            float soot = sw_rand_range(w, 0.10f, 0.22f);
            sim_world_emit_particle(w, SIM_PARTICLE_IMPACT_DEBRIS, soi_body,
                                    rel_pos_m, vec3d_add(base_vel_mps, vec3d_scale(dv, 0.55)),
                                    2.4f * scale, 5.8f * scale,
                                    sw_rand_range(w, 2.8f, 5.6f),
                                    soot, soot * 0.96f, soot * 0.94f, 0.92f);
        }
    }
}

/* Permanently removes an exploded entity from SimWorld.entities[] (active = false) */
static void sw_remove_exploded_entity(SimWorld *w, uint32_t ent_idx) {
    if (!w || ent_idx >= SIM_WORLD_MAX_VESSELS) return;
    bool was_active = ((int32_t)ent_idx == w->active_idx);
    int32_t soi = w->entities[ent_idx].vessel.soi_body;
    Vec3d last_rel = w->entities[ent_idx].vessel.rel_pos_m;

    memset(&w->entities[ent_idx], 0, sizeof(w->entities[ent_idx]));
    if (w->target_idx == (int32_t)ent_idx) {
        w->target_idx = -1;
    }
    if (was_active) {
        /* Switch only if another intact vessel exists nearby in the same SOI; else stay on crater (-1) */
        int32_t fallback = -1;
        double best_d2 = 5000.0 * 5000.0;
        for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
            if (!w->entities[i].active || w->entities[i].kind != SIM_ENTITY_VESSEL) continue;
            if (w->entities[i].vessel.soi_body != soi) continue;
            Vec3d d = vec3d_sub(w->entities[i].vessel.rel_pos_m, last_rel);
            double d2 = vec3d_dot(d, d);
            if (d2 < best_d2) {
                best_d2 = d2;
                fallback = (int32_t)i;
            }
        }
        w->active_idx = fallback;
        if (w->target_idx == fallback) w->target_idx = -1;
    }
}

/* Destroys damaged lower parts/stages OR vaporizes entire entity with real explosion & immediate removal */
static bool sw_apply_partial_breakup(SimWorld *w, uint32_t ent_idx, double impact_mps,
                                     Vec3d normal_w, bool ground_contact) {
    if (ent_idx >= SIM_WORLD_MAX_VESSELS) return false;
    SimWorldEntity *e = &w->entities[ent_idx];
    if (!e->active) return false;
    SimVessel *v = &e->vessel;

    /* Detached stages / booster debris ALWAYS explode completely and are IMMEDIATELY removed! */
    if (e->kind != SIM_ENTITY_VESSEL) {
        fprintf(stdout, "[EXPLOSION] Debris '%s' destroyed at %.1f m/s — removed from world!\n",
                e->name, impact_mps);
        sw_emit_impact_explosion(w, v->soi_body, v->rel_pos_m, v->rel_vel_mps, normal_w, 28, 1.15f);
        sw_remove_exploded_entity(w, ent_idx);
        return false;
    }

    int32_t active_parts[SIM_MAX_PARTS];
    int32_t active_cnt = 0;
    for (int i = 0; i < v->bp.part_count; ++i) {
        if (v->bp.parts[i].stage_idx >= v->current_stage) {
            active_parts[active_cnt++] = i;
        }
    }

    /* Total catastrophic explosion: thermal burn-up, high-speed slam (> 68 m/s), or single remaining part */
    if (v->thermal_exploded || active_cnt <= 1 || impact_mps > 68.0) {
        fprintf(stdout, "[EXPLOSION] %s obliterated (%.1f m/s%s) — removed from world!\n",
                e->name, impact_mps, v->thermal_exploded ? ", OVERHEAT" : "");
        float escale = (v->current_mass_kg > 50000.0) ? 1.85f : 1.35f;
        sw_emit_impact_explosion(w, v->soi_body, v->rel_pos_m, v->rel_vel_mps, normal_w, 42, escale);
        if ((int32_t)ent_idx == w->active_idx) w->cam_shake_amp = 1.0;
        sw_remove_exploded_entity(w, ent_idx);
        return false;
    }

    /* Case 1: Multi-stage vehicle on moderate impact (14..68 m/s) -> lower stage EXPLODES & disappears,
     * upper stage + capsule bounce free and survive as a live vessel! */
    if (v->current_stage + 1 < v->bp.stage_count) {
        int32_t lost_stg = v->current_stage;
        double old_bot = sim_vessel_active_bottom_y(v);
        double new_bot = v->bp.stage_bottom_y_m[lost_stg + 1];
        double shift_y = fmax(new_bot - old_bot, 2.0);
        Vec3d blast_pos = v->rel_pos_m;

        Vec3d nose_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
        v->current_stage++;
        v->stage_fuel_kg[lost_stg] = 0.0;
        v->throttle = 0.0;
        v->stage_ignited = false;
        v->engine_heat = 0.0;
        v->reentry_heat = 0.0;
        v->thermal_load = 0.0;
        v->state = SIM_FLIGHT_FLYING;
        v->mesh_dirty = true;

        double bounce = fmin(5.0 + impact_mps * 0.14, 13.0);
        Vec3d lift = vec3d_add(vec3d_scale(nose_w, shift_y * 0.55),
                               vec3d_scale(normal_w, ground_contact ? 4.2 : 2.5));
        v->rel_pos_m = vec3d_add(v->rel_pos_m, lift);
        Vec3d side = vec3d_make((double)sw_rand_range(w, -4.5f, 4.5f),
                                (double)sw_rand_range(w, -4.5f, 4.5f),
                                (double)sw_rand_range(w, -4.5f, 4.5f));
        v->rel_vel_mps = vec3d_add(v->rel_vel_mps, vec3d_add(vec3d_scale(normal_w, bounce), side));
        v->ang_vel_rad = vec3d_add(v->ang_vel_rad, vec3d_make((double)sw_rand_range(w, -0.7f, 0.7f),
                                                              (double)sw_rand_range(w, -0.4f, 0.4f),
                                                              (double)sw_rand_range(w, -0.7f, 0.7f)));
        sim_vessel_refresh_telemetry(v, &w->solar);
        sw_emit_impact_explosion(w, v->soi_body, blast_pos, v->rel_vel_mps, normal_w, 34, 1.35f);
        if ((int32_t)ent_idx == w->active_idx) w->cam_shake_amp = fmax(w->cam_shake_amp, 0.90);
        fprintf(stdout, "[BREAKUP] %s lower stage exploded at %.1f m/s — upper stage survived!\n",
                e->name, impact_mps);
        return true;
    }

    /* Case 2: Single-stage craft with multiple parts -> lowest part (engine/tank) EXPLODES & disappears,
     * remaining upper parts (capsule/chute) survive! */
    int32_t lowest_idx = active_parts[0];
    for (int32_t k = 1; k < active_cnt; ++k) {
        int32_t pi = active_parts[k];
        if (v->bp.parts[pi].y_bottom_m < v->bp.parts[lowest_idx].y_bottom_m) {
            lowest_idx = pi;
        }
    }
    if (v->bp.parts[lowest_idx].type == SIM_PART_CAPSULE ||
        v->bp.parts[lowest_idx].type == SIM_PART_PARACHUTE) {
        fprintf(stdout, "[EXPLOSION] %s capsule destroyed at %.1f m/s — removed from world!\n",
                e->name, impact_mps);
        sw_emit_impact_explosion(w, v->soi_body, v->rel_pos_m, v->rel_vel_mps, normal_w, 36, 1.25f);
        if ((int32_t)ent_idx == w->active_idx) w->cam_shake_amp = 1.0;
        sw_remove_exploded_entity(w, ent_idx);
        return false;
    }

    double drop_h = fmax((double)v->bp.parts[lowest_idx].height_m, 1.5);
    Vec3d blast_pos = v->rel_pos_m;
    SimPartSpec keep[SIM_MAX_PARTS];
    int32_t kcnt = 0;
    for (int32_t k = 0; k < active_cnt; ++k) {
        int32_t pi = active_parts[k];
        if (pi == lowest_idx) continue;
        keep[kcnt++] = v->bp.parts[pi];
    }

    Vec3d nose_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
    sw_compact_vessel_parts(v, keep, kcnt);
    v->throttle = 0.0;
    v->stage_ignited = false;
    v->engine_heat = 0.0;
    v->reentry_heat = 0.0;
    v->thermal_load = 0.0;
    v->state = SIM_FLIGHT_FLYING;
    v->rel_pos_m = vec3d_add(v->rel_pos_m, vec3d_add(vec3d_scale(nose_w, drop_h * 0.6),
                                                     vec3d_scale(normal_w, ground_contact ? 3.2 : 2.0)));
    double bounce = fmin(4.5 + impact_mps * 0.12, 10.5);
    Vec3d scatter = vec3d_make((double)sw_rand_range(w, -4.0f, 4.0f),
                               (double)sw_rand_range(w, -4.0f, 4.0f),
                               (double)sw_rand_range(w, -4.0f, 4.0f));
    v->rel_vel_mps = vec3d_add(v->rel_vel_mps, vec3d_add(vec3d_scale(normal_w, bounce), scatter));
    v->ang_vel_rad = vec3d_add(v->ang_vel_rad, vec3d_make((double)sw_rand_range(w, -1.1f, 1.1f),
                                                          (double)sw_rand_range(w, -0.5f, 0.5f),
                                                          (double)sw_rand_range(w, -1.1f, 1.1f)));
    sim_vessel_refresh_telemetry(v, &w->solar);
    sw_emit_impact_explosion(w, v->soi_body, blast_pos, v->rel_vel_mps, normal_w, 28, 1.05f);
    if ((int32_t)ent_idx == w->active_idx) w->cam_shake_amp = fmax(w->cam_shake_amp, 0.80);
    fprintf(stdout, "[BREAKUP] %s bottom part exploded at %.1f m/s — %d upper part(s) survived!\n",
            e->name, impact_mps, kcnt);
    return true;
}

static void sw_entity_capsule(const SimVessel *v, Vec3d *out_p0, Vec3d *out_p1, double *out_rad) {
    double bot_y = sim_vessel_active_bottom_y(v);
    double top_y = bot_y + 2.0;
    double max_r = 1.2;
    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage) continue;
        double py1 = (double)(p->y_bottom_m + p->height_m);
        if (py1 > top_y) top_y = py1;
        double er = (double)(fmaxf(p->radius_m, p->top_radius_m) + p->radial_offset_m);
        if (er > max_r) max_r = er;
    }
    double h = fmax(top_y - bot_y, 2.0);
    Vec3d nose = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
    double r = fmin(max_r, h * 0.48);
    *out_p0 = vec3d_add(v->rel_pos_m, vec3d_scale(nose, r));
    *out_p1 = vec3d_add(v->rel_pos_m, vec3d_scale(nose, fmax(r, h - r)));
    *out_rad = max_r;
}

static void sw_closest_seg_pts(Vec3d p1, Vec3d q1, Vec3d p2, Vec3d q2, Vec3d *c1, Vec3d *c2) {
    Vec3d d1 = vec3d_sub(q1, p1);
    Vec3d d2 = vec3d_sub(q2, p2);
    Vec3d r  = vec3d_sub(p1, p2);
    double a = vec3d_dot(d1, d1);
    double e = vec3d_dot(d2, d2);
    double f = vec3d_dot(d2, r);
    double s = 0.0, t = 0.0;

    if (a <= 1.0e-8 && e <= 1.0e-8) {
        *c1 = p1; *c2 = p2;
        return;
    }
    if (a <= 1.0e-8) {
        t = sim_clampf((float)(f / e), 0.0f, 1.0f);
    } else {
        double c = vec3d_dot(d1, r);
        if (e <= 1.0e-8) {
            s = sim_clampf((float)(-c / a), 0.0f, 1.0f);
        } else {
            double b = vec3d_dot(d1, d2);
            double denom = a * e - b * b;
            s = (denom > 1.0e-8) ? sim_clampf((float)((b * f - c * e) / denom), 0.0f, 1.0f) : 0.0;
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = sim_clampf((float)(-c / a), 0.0f, 1.0f);
            } else if (t > 1.0) {
                t = 1.0;
                s = sim_clampf((float)((b - c) / a), 0.0f, 1.0f);
            }
        }
    }
    *c1 = vec3d_add(p1, vec3d_scale(d1, s));
    *c2 = vec3d_add(p2, vec3d_scale(d2, t));
}

static void sw_resolve_entity_collisions(SimWorld *w, const uint32_t *indices, uint32_t count) {
    if (count < 2 || w->solar.warp_index > 1) return;

    for (uint32_t ia = 0; ia < count; ++ia) {
        uint32_t idx_a = indices[ia];
        SimWorldEntity *ea = &w->entities[idx_a];
        if (!ea->active || ea->vessel.on_rails) continue;

        Vec3d a0, a1;
        double ra = 1.5;
        sw_entity_capsule(&ea->vessel, &a0, &a1, &ra);
        Vec3d ca = vec3d_scale(vec3d_add(a0, a1), 0.5);

        for (uint32_t ib = ia + 1; ib < count; ++ib) {
            uint32_t idx_b = indices[ib];
            SimWorldEntity *eb = &w->entities[idx_b];
            if (!eb->active || eb->vessel.on_rails) continue;
            if (ea->vessel.soi_body != eb->vessel.soi_body) continue;

            /* Ignore freshly separated stage debris for the first 0.65 s so pyro kick clears cleanly */
            if (ea->age_s < 0.65 || eb->age_s < 0.65) continue;

            Vec3d d_coarse = vec3d_sub(eb->vessel.rel_pos_m, ea->vessel.rel_pos_m);
            if (vec3d_dot(d_coarse, d_coarse) > 150.0 * 150.0) continue;

            Vec3d b0, b1;
            double rb = 1.5;
            sw_entity_capsule(&eb->vessel, &b0, &b1, &rb);
            Vec3d cb = vec3d_scale(vec3d_add(b0, b1), 0.5);

            Vec3d pa, pb;
            sw_closest_seg_pts(a0, a1, b0, b1, &pa, &pb);
            Vec3d diff = vec3d_sub(pb, pa);
            double dist = vec3d_len(diff);
            double min_dist = ra + rb;
            if (dist >= min_dist) continue;

            Vec3d n = (dist > 1.0e-5) ? vec3d_scale(diff, 1.0 / dist) : vec3d_make(1.0, 0.0, 0.0);
            double pen = min_dist - dist;

            if (ea->vessel.state == SIM_FLIGHT_LANDED && !ea->vessel.on_launchpad) {
                ea->vessel.state = SIM_FLIGHT_FLYING;
                ea->vessel.rest_timer_s = 0.0;
            }
            if (eb->vessel.state == SIM_FLIGHT_LANDED && !eb->vessel.on_launchpad) {
                eb->vessel.state = SIM_FLIGHT_FLYING;
                eb->vessel.rest_timer_s = 0.0;
            }
            double inv_ma = (ea->vessel.state == SIM_FLIGHT_LANDED && ea->vessel.on_launchpad) ? 0.0 : (1.0 / fmax(ea->vessel.current_mass_kg, 50.0));
            double inv_mb = (eb->vessel.state == SIM_FLIGHT_LANDED && eb->vessel.on_launchpad) ? 0.0 : (1.0 / fmax(eb->vessel.current_mass_kg, 50.0));
            double inv_sum = inv_ma + inv_mb;
            if (inv_sum <= 1.0e-12) continue;

            /* Separate overlapping capsules along contact normal */
            ea->vessel.rel_pos_m = vec3d_sub(ea->vessel.rel_pos_m, vec3d_scale(n, pen * (inv_ma / inv_sum)));
            eb->vessel.rel_pos_m = vec3d_add(eb->vessel.rel_pos_m, vec3d_scale(n, pen * (inv_mb / inv_sum)));

            Vec3d rv = vec3d_sub(eb->vessel.rel_vel_mps, ea->vessel.rel_vel_mps);
            double vn = vec3d_dot(rv, n);
            if (vn < 0.0) {
                double impact_spd = -vn;
                double e_rest = 0.25;
                double j_imp = -(1.0 + e_rest) * vn / inv_sum;

                ea->vessel.rel_vel_mps = vec3d_sub(ea->vessel.rel_vel_mps, vec3d_scale(n, j_imp * inv_ma));
                eb->vessel.rel_vel_mps = vec3d_add(eb->vessel.rel_vel_mps, vec3d_scale(n, j_imp * inv_mb));

                /* Add realistic off-center tumble spin from collision lever arms */
                Vec3d r_a = vec3d_sub(pa, ca);
                Vec3d r_b = vec3d_sub(pb, cb);
                Vec3d spin_a = quatd_rotate_vec3(sim_quatd_conj(ea->vessel.att),
                                                 vec3d_cross(r_a, vec3d_scale(n, -j_imp * inv_ma * 0.035)));
                Vec3d spin_b = quatd_rotate_vec3(sim_quatd_conj(eb->vessel.att),
                                                 vec3d_cross(r_b, vec3d_scale(n,  j_imp * inv_mb * 0.035)));
                if (inv_ma > 0.0) ea->vessel.ang_vel_rad = vec3d_add(ea->vessel.ang_vel_rad, spin_a);
                if (inv_mb > 0.0) eb->vessel.ang_vel_rad = vec3d_add(eb->vessel.ang_vel_rad, spin_b);

                w->collision_count++;
                Vec3d mid_p = vec3d_scale(vec3d_add(pa, pb), 0.5);
                Vec3d mid_v = vec3d_scale(vec3d_add(ea->vessel.rel_vel_mps, eb->vessel.rel_vel_mps), 0.5);
                sw_emit_impact_explosion(w, ea->vessel.soi_body, mid_p, mid_v, n,
                                         impact_spd > 14.0 ? 18 : 8,
                                         impact_spd > 14.0 ? 0.85f : 0.40f);

                if ((int32_t)idx_a == w->active_idx || (int32_t)idx_b == w->active_idx) {
                    w->cam_shake_amp = fmax(w->cam_shake_amp, fmin(1.0, impact_spd / 25.0));
                }

                sim_vessel_refresh_telemetry(&ea->vessel, &w->solar);
                sim_vessel_refresh_telemetry(&eb->vessel, &w->solar);

                /* Destructive collision (> 12 m/s): real explosion & removal of shattered parts/debris */
                if (impact_spd > 12.0) {
                    fprintf(stdout, "[COLLISION] %s <-> %s impact at %.1f m/s!\n",
                            ea->name, eb->name, impact_spd);
                    sw_apply_partial_breakup(w, idx_a, impact_spd, vec3d_scale(n, -1.0), false);
                    sw_apply_partial_breakup(w, idx_b, impact_spd, n, false);
                }
            }
        }
    }
}

void sim_world_step(SimWorld *w, SimJobSystem *jobs, double dt_real_s,
                    const SimControlInput *input) {
    if (!w) return;
    SimControlInput in = {0};
    if (input) in = *input;

    /* 1. Clamp time warp on main thread for the active vessel before parallel stepping */
    SimWorldEntity *act = sim_world_active(w);
    int32_t act_prev_soi = act ? act->vessel.soi_body : -1;
    if (act) {
        const SimVessel *v = &act->vessel;
        const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
        bool in_atmo = (v->state == SIM_FLIGHT_FLYING && v->altitude_m < b->atmo_height_m);
        bool thrusting = (v->stage_ignited && !v->engine_shutdown && v->throttle > 1.0e-3 &&
                          v->stage_fuel_kg[v->current_stage] > 1.0e-3);
        bool rcs_firing = (act->rcs.enabled && act->rcs.monoprop_kg > 1e-4 &&
                           (fabs(in.trans_x) > 0.01 || fabs(in.trans_y) > 0.01 || fabs(in.trans_z) > 0.01));
        if (v->state == SIM_FLIGHT_LANDED && !thrusting && !rcs_firing && w->solar.warp_index > 4) {
            w->solar.warp_index = 4; /* Allow up to 10000x on pad for launch windows */
        }
        if (in_atmo && w->solar.warp_index > 1) {
            w->solar.warp_index = 1; /* Max 10x while flying in atmosphere */
        }
        if ((thrusting || rcs_firing) && w->solar.warp_index > 0) {
            w->solar.warp_index = 0; /* 1x during active burn or RCS */
        }
    }

    sim_solar_update(&w->solar, dt_real_s);
    double dt_sim = w->solar.paused ? 0.0 : (dt_real_s * SIM_WARP_TABLE[w->solar.warp_index]);

    /* 2. Gather active entities and step physics/TVC/RCS in parallel across CPU cores */
    SimWorldStepCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.world = w;
    ctx.active_input = in;
    ctx.dt_real = dt_real_s;
    ctx.dt_sim = dt_sim;

    uint32_t count = 0;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (w->entities[i].active) {
            ctx.entity_indices[count++] = i;
        }
    }

    if (count > 0) {
        sim_jobs_parallel_for(jobs, count, 1U, sw_parallel_entity_step, &ctx);
    }

    if (w->solar.paused) return;

    /* 2b. Sync post-step active vessel safety warp limits (SOI transition / atmo entry) */
    act = sim_world_active(w);
    if (act) {
        const SimVessel *v = &act->vessel;
        const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
        if (act_prev_soi >= 0 && v->soi_body != act_prev_soi && w->solar.warp_index > 0) {
            w->solar.warp_index = 0; /* Drop cleanly to 1x on SOI boundary crossing */
        }
        if (v->state == SIM_FLIGHT_FLYING && v->altitude_m < b->atmo_height_m && w->solar.warp_index > 1) {
            w->solar.warp_index = 1;
        }
    }

    /* 3. Main-thread post-step events: partial breakup, craters, vessel collisions & reentry plasma */
    w->cam_shake_amp *= exp(-4.5 * dt_real_s);
    if (act) {
        w->cam_shake_amp = fmax(w->cam_shake_amp, act->vessel.cam_shake);
    }

    for (uint32_t k = 0; k < count; ++k) {
        if (!ctx.crashed_now[k]) continue;
        uint32_t eidx = ctx.entity_indices[k];
        SimWorldEntity *e = &w->entities[eidx];
        if (!e->active) continue;

        bool ground_hit = (!e->vessel.thermal_exploded && e->vessel.altitude_m < 120.0);
        if (ground_hit) {
            const SimCelestialBody *b = &w->solar.bodies[e->vessel.soi_body];
            Vec3d n_local = vec3d_norm(quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), e->vessel.rel_pos_m));
            double lat = asin(sim_clampf((float)n_local.y, -1.0f, 1.0f));
            double lon = atan2(n_local.x, n_local.z);
            float crater_r = (e->vessel.current_mass_kg > 50000.0) ? 26.0f
                           : ((e->kind != SIM_ENTITY_VESSEL) ? 14.0f : 19.0f);
            sim_world_record_site(w, e->vessel.soi_body, lat, lon, crater_r, true, e->name);
        }

        Vec3d up = vec3d_norm(e->vessel.rel_pos_m);
        double imp_spd = (e->vessel.last_impact_mps > 1.0) ? e->vessel.last_impact_mps : 35.0;
        sw_apply_partial_breakup(w, eidx, imp_spd, up, ground_hit);
    }

    /* Vessel-to-vessel & stage-to-stage 3D capsule collision resolution */
    sw_resolve_entity_collisions(w, ctx.entity_indices, count);

    /* Refresh active pointer in case active craft exploded & was removed */
    act = sim_world_active(w);

    /* Emit incandescent orange-red reentry plasma wake particles for hot atmospheric vessels */
    for (uint32_t k = 0; k < count; ++k) {
        SimWorldEntity *e = &w->entities[ctx.entity_indices[k]];
        if (!e->active || e->vessel.state != SIM_FLIGHT_FLYING) continue;
        if (e->vessel.reentry_heat < 0.08 || e->vessel.surf_speed_mps < 200.0) continue;

        double rh = e->vessel.reentry_heat;
        Vec3d vdir = vec3d_scale(e->vessel.surf_vel_mps, 1.0 / e->vessel.surf_speed_mps);
        Vec3d nose = quatd_rotate_vec3(e->vessel.att, vec3d_make(0.0, 1.0, 0.0));
        double h_act = e->vessel.bp.stage_top_y_m[e->vessel.bp.stage_count - 1] -
                       sim_vessel_active_bottom_y(&e->vessel);
        /* Lead stagnation point: nose if prograde, base/heatshield if retrograde */
        double align = vec3d_dot(nose, vdir);
        Vec3d stag_p = vec3d_add(e->vessel.rel_pos_m,
                                 vec3d_scale(nose, (align >= 0.0) ? h_act : 0.4));
        int n_p = (rh > 0.55) ? 3 : 2;
        for (int ip = 0; ip < n_p; ++ip) {
            Vec3d jitter = vec3d_make((double)sw_rand_range(w, -1.8f, 1.8f),
                                      (double)sw_rand_range(w, -1.8f, 1.8f),
                                      (double)sw_rand_range(w, -1.8f, 1.8f));
            Vec3d wake_v = vec3d_sub(e->vessel.rel_vel_mps,
                                     vec3d_scale(vdir, (double)sw_rand_range(w, 35.0f, 85.0f)));
            float hot = (float)rh;
            sim_world_emit_particle(w, SIM_PARTICLE_REENTRY_PLASMA, e->vessel.soi_body,
                                    vec3d_add(stag_p, jitter), vec3d_add(wake_v, jitter),
                                    1.2f + 1.4f * hot, 3.8f, sw_rand_range(w, 0.16f, 0.34f),
                                    1.00f, 0.34f + 0.42f * hot, 0.06f + 0.16f * hot, 0.85f * hot);
        }
    }

    /* Emit RCS cold-gas plumes for active firing nozzles */
    if (act && act->rcs.enabled && act->vessel.state == SIM_FLIGHT_FLYING) {
        static const float jet_dirs[12][3] = {
            { 1, 0, 0}, {-1, 0, 0}, {0, 0,  1}, {0, 0, -1},
            { 1, 0, 0}, {-1, 0, 0}, {0, 0,  1}, {0, 0, -1},
            { 0,-1, 0}, { 0,-1, 0}, {0, 1,  0}, {0, 1,  0}
        };
        double h_act = act->vessel.bp.stage_top_y_m[act->vessel.bp.stage_count - 1] -
                       sim_vessel_active_bottom_y(&act->vessel);
        for (int j = 0; j < 12; ++j) {
            if (act->rcs.jet_fire[j] < 0.15f) continue;
            double y_off = (j < 4 || j >= 8) ? (h_act * 0.84) : (h_act * 0.16);
            Vec3d dir_l = vec3d_make(jet_dirs[j][0], jet_dirs[j][1], jet_dirs[j][2]);
            Vec3d pos_l = vec3d_make(dir_l.x * 1.9, y_off, dir_l.z * 1.9);
            Vec3d pos_w = vec3d_add(act->vessel.rel_pos_m, quatd_rotate_vec3(act->vessel.att, pos_l));
            Vec3d vel_w = vec3d_add(act->vessel.rel_vel_mps,
                                    vec3d_scale(quatd_rotate_vec3(act->vessel.att, dir_l), 24.0));
            sim_world_emit_particle(w, SIM_PARTICLE_RCS_GAS, act->vessel.soi_body,
                                    pos_w, vel_w,
                                    0.18f, 1.4f, 0.24f,
                                    0.88f, 0.94f, 1.00f, 0.65f * act->rcs.jet_fire[j]);
        }
    }

    /* Emit centered, symmetric launch pad exhaust smoke strictly beneath the rocket axis! */
    if (act && act->vessel.current_thrust_n > 10.0 && act->vessel.altitude_m < 85.0) {
        const SimVessel *av = &act->vessel;
        const SimCelestialBody *ab = &w->solar.bodies[av->soi_body];
        Vec3d up_w = vec3d_norm(av->rel_pos_m);
        Vec3d right = quatd_rotate_vec3(av->att, vec3d_make(1.0, 0.0, 0.0));
        Vec3d dors  = quatd_rotate_vec3(av->att, vec3d_make(0.0, 0.0, 1.0));
        Vec3d v_air = vec3d_cross(sim_vessel_body_omega(ab), av->rel_pos_m);

        double drop_m = fmin(fmax(av->altitude_m, 0.0), 42.0);
        Vec3d base_p = vec3d_sub(av->rel_pos_m, vec3d_scale(up_w, drop_m));
        double thr_f = sim_clampf((float)av->throttle, 0.25f, 1.0f);
        double ang0 = (double)sw_rand_range(w, 0.0f, (float)SIM_PI);

        for (int pair = 0; pair < 2; ++pair) {
            double ang = ang0 + (double)pair * SIM_PI;
            Vec3d rad = vec3d_add(vec3d_scale(right, cos(ang)), vec3d_scale(dors, sin(ang)));
            double out_spd = (double)sw_rand_range(w, 9.0f, 19.0f) * thr_f;
            Vec3d spawn_p = vec3d_add(base_p, vec3d_scale(rad, 0.65));
            Vec3d dv = vec3d_add(vec3d_scale(rad, out_spd),
                                 vec3d_scale(up_w, (double)sw_rand_range(w, 0.6f, 2.8f)));
            sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, av->soi_body,
                                    spawn_p, vec3d_add(v_air, dv),
                                    1.65f, 4.4f, sw_rand_range(w, 1.5f, 2.8f),
                                    0.94f, 0.92f, 0.88f, 0.52f * (float)thr_f);
        }
    }

    /* Emit regolith/dust puffs when a vessel or stage skids across solid terrain */
    if (act && act->vessel.ground_contact_count > 0 && !act->vessel.in_water &&
        act->vessel.surf_speed_mps > 1.8) {
        const SimVessel *av = &act->vessel;
        const SimCelestialBody *ab = &w->solar.bodies[av->soi_body];
        Vec3d up_w = vec3d_norm(av->rel_pos_m);
        Vec3d v_air = vec3d_cross(sim_vessel_body_omega(ab), av->rel_pos_m);
        float sf = sim_clampf((float)(av->surf_speed_mps / 18.0), 0.15f, 1.0f);
        Vec3d jitter = vec3d_make((double)sw_rand_range(w, -1.8f, 1.8f),
                                  (double)sw_rand_range(w, -1.8f, 1.8f),
                                  (double)sw_rand_range(w, -1.8f, 1.8f));
        Vec3d dvel = vec3d_add(v_air, vec3d_add(vec3d_scale(up_w, 1.5 + 2.5 * sf), jitter));
        float gcol = (ab->surface_type == SIM_SURF_MARS_LIKE) ? 0.56f : 0.40f;
        float rcol = (ab->surface_type == SIM_SURF_MARS_LIKE) ? 0.72f : gcol;
        float bcol = (ab->surface_type == SIM_SURF_MARS_LIKE) ? 0.34f : gcol;
        sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, av->soi_body,
                                vec3d_add(av->rel_pos_m, jitter), dvel,
                                0.65f + 0.55f * sf, 2.2f, sw_rand_range(w, 0.8f, 1.8f),
                                rcol, gcol, bcol, 0.48f * sf);
    }

    sw_step_particles(w, dt_sim);
}

/* ============================================================================
 * Independent World Save / Load & Directory Listing (worlds/<name>/world.dat)
 * ============================================================================ */

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t payload_checksum;
    uint32_t next_entity_id;
    uint32_t rng_state;
    int32_t active_idx;
    int32_t target_idx;
    uint32_t entity_count;
    uint32_t site_count;
    char world_name[SIM_WORLD_NAME_MAX];
} SimWorldFileHeader;

bool sim_world_save(const SimWorld *w, const char *base_dir) {
    if (!w) return false;
    const char *root = (base_dir && base_dir[0]) ? base_dir : "worlds";
    char safe[SIM_WORLD_NAME_MAX];
    sw_sanitize_name(w->name, safe, sizeof(safe));

    if (!sw_mkdir_p(root)) return false;
    char dir_path[256], file_path[320];
    snprintf(dir_path, sizeof(dir_path), "%s/%s", root, safe);
    if (!sw_mkdir_p(dir_path)) return false;
    snprintf(file_path, sizeof(file_path), "%s/world.dat", dir_path);

    SimWorldFileHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = SIM_WORLD_SAVE_MAGIC;
    hdr.version = SIM_WORLD_SAVE_VERSION;
    hdr.next_entity_id = w->next_entity_id;
    hdr.rng_state = w->rng_state;
    hdr.active_idx = w->active_idx;
    hdr.target_idx = w->target_idx;
    hdr.site_count = w->site_count;
    snprintf(hdr.world_name, sizeof(hdr.world_name), "%s", safe);

    uint32_t active_indices[SIM_WORLD_MAX_VESSELS];
    uint32_t ent_cnt = 0;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (w->entities[i].active) active_indices[ent_cnt++] = i;
    }
    hdr.entity_count = ent_cnt;

    /* Normalize ALL pointers (solar.bodies[i].name & vessel.bp.name) to NULL before checksum & write!
     * Prevents PIE/ASLR stale-pointer segfaults when loading world.dat in a new process. */
    SimSolarSystem clean_solar = w->solar;
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        clean_solar.bodies[i].name = NULL;
    }

    uint32_t csum = 2166136261U;
    csum = sw_fnv1a(&clean_solar, sizeof(clean_solar), csum);
    for (uint32_t k = 0; k < ent_cnt; ++k) {
        uint32_t idx = active_indices[k];
        SimWorldEntity clean = w->entities[idx];
        clean.vessel.bp.name = NULL;
        csum = sw_fnv1a(&idx, sizeof(idx), csum);
        csum = sw_fnv1a(&clean, sizeof(clean), csum);
    }
    if (w->site_count > 0) {
        csum = sw_fnv1a(w->sites, (size_t)w->site_count * sizeof(SimSurfaceSite), csum);
    }
    hdr.payload_checksum = csum;

    FILE *f = fopen(file_path, "wb");
    if (!f) return false;

    bool ok = (fwrite(&hdr, sizeof(hdr), 1, f) == 1) &&
              (fwrite(&clean_solar, sizeof(clean_solar), 1, f) == 1);
    for (uint32_t k = 0; ok && k < ent_cnt; ++k) {
        uint32_t idx = active_indices[k];
        SimWorldEntity clean = w->entities[idx];
        clean.vessel.bp.name = NULL;
        ok = (fwrite(&idx, sizeof(idx), 1, f) == 1) &&
             (fwrite(&clean, sizeof(clean), 1, f) == 1);
    }
    if (ok && w->site_count > 0) {
        ok = (fwrite(w->sites, sizeof(SimSurfaceSite), w->site_count, f) == w->site_count);
    }
    fclose(f);
    return ok;
}

bool sim_world_load(SimWorld *w, const char *base_dir, const char *world_name) {
    if (!w || !world_name) return false;
    const char *root = (base_dir && base_dir[0]) ? base_dir : "worlds";
    char safe[SIM_WORLD_NAME_MAX];
    sw_sanitize_name(world_name, safe, sizeof(safe));

    char file_path[320];
    snprintf(file_path, sizeof(file_path), "%s/%s/world.dat", root, safe);
    FILE *f = fopen(file_path, "rb");
    if (!f) return false;

    SimWorldFileHeader hdr;
    if (fread(&hdr, sizeof(hdr), 1, f) != 1 ||
        hdr.magic != SIM_WORLD_SAVE_MAGIC ||
        hdr.version != SIM_WORLD_SAVE_VERSION ||
        hdr.entity_count > SIM_WORLD_MAX_VESSELS ||
        hdr.site_count > SIM_WORLD_MAX_SITES) {
        fclose(f);
        return false;
    }

    SimWorld *tmp = (SimWorld *)calloc(1, sizeof(SimWorld));
    if (!tmp) { fclose(f); return false; }

    snprintf(tmp->name, sizeof(tmp->name), "%s", hdr.world_name);
    tmp->next_entity_id = hdr.next_entity_id;
    tmp->rng_state = hdr.rng_state;
    tmp->active_idx = hdr.active_idx;
    tmp->target_idx = hdr.target_idx;
    tmp->site_count = hdr.site_count;

    bool ok = (fread(&tmp->solar, sizeof(tmp->solar), 1, f) == 1);
    uint32_t csum_raw = 2166136261U;
    uint32_t csum_norm = 2166136261U;
    if (ok) {
        /* Support BOTH newly normalized saves and legacy saves containing raw .rodata pointers */
        csum_raw = sw_fnv1a(&tmp->solar, sizeof(tmp->solar), csum_raw);
        SimSolarSystem norm_sol = tmp->solar;
        for (int i = 0; i < SIM_BODY_COUNT; ++i) norm_sol.bodies[i].name = NULL;
        csum_norm = sw_fnv1a(&norm_sol, sizeof(norm_sol), csum_norm);
    }

    for (uint32_t k = 0; ok && k < hdr.entity_count; ++k) {
        uint32_t idx = 0;
        SimWorldEntity loaded;
        ok = (fread(&idx, sizeof(idx), 1, f) == 1) &&
             (fread(&loaded, sizeof(loaded), 1, f) == 1) &&
             (idx < SIM_WORLD_MAX_VESSELS);
        if (!ok) break;
        csum_raw  = sw_fnv1a(&idx, sizeof(idx), csum_raw);
        csum_raw  = sw_fnv1a(&loaded, sizeof(loaded), csum_raw);
        csum_norm = sw_fnv1a(&idx, sizeof(idx), csum_norm);
        csum_norm = sw_fnv1a(&loaded, sizeof(loaded), csum_norm);

        /* Rebind persistent pointer & mark GPU mesh dirty for fresh upload */
        loaded.vessel.bp.name = tmp->entities[idx].bp_name_storage;
        loaded.vessel.mesh_dirty = true;
        tmp->entities[idx] = loaded;
        tmp->entities[idx].vessel.bp.name = tmp->entities[idx].bp_name_storage;
    }

    if (ok && hdr.site_count > 0) {
        ok = (fread(tmp->sites, sizeof(SimSurfaceSite), hdr.site_count, f) == hdr.site_count);
        if (ok) {
            csum_raw  = sw_fnv1a(tmp->sites, (size_t)hdr.site_count * sizeof(SimSurfaceSite), csum_raw);
            csum_norm = sw_fnv1a(tmp->sites, (size_t)hdr.site_count * sizeof(SimSurfaceSite), csum_norm);
        }
    }
    fclose(f);

    if (!ok || (csum_raw != hdr.payload_checksum && csum_norm != hdr.payload_checksum)) {
        free(tmp);
        return false;
    }

    /* Validate active_idx and ALWAYS rebind every pointer (solar.bodies[i].name + vessel.bp.name)
     * into the current process's valid address space (ASLR/PIE safe!) */
    memcpy(w, tmp, sizeof(SimWorld));
    free(tmp);

    SimSolarSystem ref_solar;
    sim_solar_init(&ref_solar);
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        w->solar.bodies[i].name = ref_solar.bodies[i].name;
    }
    if (w->solar.warp_index < 0 || w->solar.warp_index >= SIM_WARP_LEVEL_COUNT) {
        w->solar.warp_index = 0;
    }

    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (w->entities[i].active) {
            w->entities[i].vessel.bp.name = w->entities[i].bp_name_storage;
            if (w->entities[i].vessel.soi_body < 0 || w->entities[i].vessel.soi_body >= SIM_BODY_COUNT) {
                w->entities[i].vessel.soi_body = SIM_BODY_EARTH;
            }
        }
    }
    if (!sim_world_active(w)) {
        w->active_idx = -1;
        for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
            if (w->entities[i].active) { w->active_idx = (int32_t)i; break; }
        }
    }
    return true;
}

uint32_t sim_world_list_saved(const char *base_dir,
                              char out_names[][SIM_WORLD_NAME_MAX],
                              uint32_t max_out) {
    if (!out_names || max_out == 0) return 0;
    const char *root = (base_dir && base_dir[0]) ? base_dir : "worlds";
    DIR *dir = opendir(root);
    if (!dir) return 0;

    uint32_t found = 0;
    struct dirent *de = NULL;
    while ((de = readdir(dir)) != NULL && found < max_out) {
        if (de->d_name[0] == '.') continue;
        char check_path[512];
        snprintf(check_path, sizeof(check_path), "%s/%s/world.dat", root, de->d_name);
        struct stat st;
        if (stat(check_path, &st) == 0 && S_ISREG(st.st_mode)) {
            snprintf(out_names[found], SIM_WORLD_NAME_MAX, "%.*s", (int)(SIM_WORLD_NAME_MAX - 1U), de->d_name);
            found++;
        }
    }
    closedir(dir);
    return found;
}
