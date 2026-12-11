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
    sim_world_sync_terrain_craters(w);
    sim_world_spawn_on_pad(w, SIM_BODY_EARTH, initial_preset_idx, NULL, true);
}

int32_t sim_world_spawn_rover(SimWorld *w, int32_t body_idx, uint8_t rover_variant,
                              double lat_rad, double lon_rad, double heading_rad,
                              const char *custom_name, bool make_active) {
    int32_t slot = sw_alloc_slot(w);
    if (slot < 0) return -1;

    SimWorldEntity *e = &w->entities[slot];
    memset(e, 0, sizeof(*e));
    sim_vessel_spawn_rover(&e->vessel, &w->solar, body_idx, rover_variant, lat_rad, lon_rad, heading_rad);
    sim_vessel_apply_difficulty(&e->vessel, w->difficulty);
    uint32_t id = w->next_entity_id++;
    char label[SIM_WORLD_NAME_MAX];
    if (custom_name && custom_name[0]) {
        snprintf(label, sizeof(label), "%s", custom_name);
    } else {
        snprintf(label, sizeof(label), "%s #%u", e->vessel.bp.name ? e->vessel.bp.name : "Rover", id);
    }
    sw_init_entity_defaults(e, label, SIM_ENTITY_VESSEL, id);
    if (make_active || w->active_idx < 0) {
        w->active_idx = slot;
        if (w->target_idx == slot) w->target_idx = -1;
    }
    return slot;
}

int32_t sim_world_spawn_station(SimWorld *w, int32_t body_idx, double alt_m,
                                uint8_t station_variant, double angle_offset_rad,
                                const char *custom_name, bool make_active) {
    int32_t slot = sw_alloc_slot(w);
    if (slot < 0) return -1;

    SimWorldEntity *e = &w->entities[slot];
    memset(e, 0, sizeof(*e));
    sim_vessel_spawn_station(&e->vessel, &w->solar, body_idx, alt_m, station_variant, angle_offset_rad);
    sim_vessel_apply_difficulty(&e->vessel, w->difficulty);
    uint32_t id = w->next_entity_id++;
    char label[SIM_WORLD_NAME_MAX];
    if (custom_name && custom_name[0]) {
        snprintf(label, sizeof(label), "%s", custom_name);
    } else {
        snprintf(label, sizeof(label), "%s #%u", e->vessel.bp.name ? e->vessel.bp.name : "Station", id);
    }
    sw_init_entity_defaults(e, label, SIM_ENTITY_VESSEL, id);
    if (make_active || w->active_idx < 0) {
        w->active_idx = slot;
        if (w->target_idx == slot) w->target_idx = -1;
    }
    return slot;
}

static void sw_pick_sunlit_site(const SimWorld *w, int32_t body_idx, double sun_off_rad,
                                double *out_lat, double *out_lon) {
    const SimCelestialBody *b = &w->solar.bodies[body_idx];
    Vec3d sun_w   = vec3d_norm(vec3d_sub(w->solar.bodies[SIM_BODY_SUN].pos_m, b->pos_m));
    Vec3d pole    = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
    Vec3d sub_sun = vec3d_norm(vec3d_sub(sun_w, vec3d_scale(pole, vec3d_dot(sun_w, pole))));
    if (vec3d_len(sub_sun) < 0.5) sub_sun = vec3d_make(1.0, 0.0, 0.0);
    Vec3d side_sun = vec3d_norm(vec3d_cross(pole, sub_sun));
    Vec3d site_w   = vec3d_norm(vec3d_add(vec3d_scale(sub_sun, cos(sun_off_rad)),
                                          vec3d_scale(side_sun, sin(sun_off_rad))));
    Vec3d site_loc = vec3d_norm(quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), site_w));
    *out_lat = asin(sim_clampf((float)site_loc.y, -0.85f, 0.85f));
    *out_lon = atan2(site_loc.x, site_loc.z);
}

static int32_t sw_spawn_parked_lander(SimWorld *w, int32_t body_idx, double lat, double lon,
                                      const char *name) {
    int32_t slot = sw_alloc_slot(w);
    if (slot < 0) return -1;
    const SimCelestialBody *b = &w->solar.bodies[body_idx];
    SimWorldEntity *le = &w->entities[slot];
    memset(le, 0, sizeof(*le));
    sim_vessel_spawn_on_pad(&le->vessel, &w->solar, body_idx, 3);
    if (le->vessel.bp.stage_count > 1) {
        le->vessel.current_stage = le->vessel.bp.stage_count - 1;
    }
    le->vessel.on_launchpad   = false;
    le->vessel.state          = SIM_FLIGHT_LANDED;
    le->vessel.pad_lat_rad    = lat;
    le->vessel.pad_lon_rad    = lon;
    le->vessel.gear_deployed  = true;
    le->vessel.gear_deploy    = 1.0;
    le->vessel.solar_deployed = true;
    le->vessel.solar_deploy   = 1.0;
    le->vessel.mesh_dirty     = true;

    double cl = cos(lat);
    Vec3d nl = vec3d_make(cl * sin(lon), sin(lat), cl * cos(lon));
    double lh = sim_terrain_height_dir_m(body_idx, b->surface_type, b->radius_m, nl);
    Vec3d up_w = quatd_rotate_vec3(b->rot_quat, nl);
    le->vessel.rel_pos_m   = vec3d_scale(up_w, b->radius_m + lh + 0.48);
    le->vessel.rel_vel_mps = vec3d_cross(sim_vessel_body_omega(b), le->vessel.rel_pos_m);
    Vec3d ee, nn, uu;
    sim_vessel_enu_basis(&le->vessel, &w->solar, &ee, &nn, &uu);
    le->vessel.att = sim_quatd_from_basis(nn, uu, ee);
    Quatd inv_bq = sim_quatd_conj(b->rot_quat);
    le->vessel.rest_pos_local = quatd_rotate_vec3(inv_bq, le->vessel.rel_pos_m);
    le->vessel.rest_att_local = quatd_norm(quatd_mul(inv_bq, le->vessel.att));
    sim_vessel_refresh_telemetry(&le->vessel, &w->solar);
    sw_init_entity_defaults(le, name, SIM_ENTITY_VESSEL, w->next_entity_id++);
    return slot;
}

static int32_t sw_spawn_parked_apollo_lm(SimWorld *w, int32_t body_idx, double lat, double lon,
                                         const char *name) {
    int32_t slot = sw_alloc_slot(w);
    if (slot < 0) return -1;
    const SimCelestialBody *b = &w->solar.bodies[body_idx];
    SimWorldEntity *le = &w->entities[slot];
    memset(le, 0, sizeof(*le));
    sim_vessel_spawn_on_pad(&le->vessel, &w->solar, body_idx, 12);
    le->vessel.current_stage  = 0;
    le->vessel.stage_fuel_kg[0] = le->vessel.bp.stage_fuel_cap_kg[0] * 0.18;
    le->vessel.on_launchpad   = false;
    le->vessel.state          = SIM_FLIGHT_LANDED;
    le->vessel.pad_lat_rad    = lat;
    le->vessel.pad_lon_rad    = lon;
    le->vessel.gear_deployed  = true;
    le->vessel.gear_deploy    = 1.0;
    le->vessel.mesh_dirty     = true;

    double cl = cos(lat);
    Vec3d nl = vec3d_make(cl * sin(lon), sin(lat), cl * cos(lon));
    double lh = sim_terrain_height_dir_m(body_idx, b->surface_type, b->radius_m, nl);
    Vec3d up_w = quatd_rotate_vec3(b->rot_quat, nl);
    le->vessel.rel_pos_m   = vec3d_scale(up_w, b->radius_m + lh + 0.56);
    le->vessel.rel_vel_mps = vec3d_cross(sim_vessel_body_omega(b), le->vessel.rel_pos_m);
    Vec3d ee, nn, uu;
    sim_vessel_enu_basis(&le->vessel, &w->solar, &ee, &nn, &uu);
    le->vessel.att = sim_quatd_from_basis(nn, uu, ee);
    Quatd inv_bq = sim_quatd_conj(b->rot_quat);
    le->vessel.rest_pos_local = quatd_rotate_vec3(inv_bq, le->vessel.rel_pos_m);
    le->vessel.rest_att_local = quatd_norm(quatd_mul(inv_bq, le->vessel.att));
    sim_vessel_refresh_telemetry(&le->vessel, &w->solar);
    sw_init_entity_defaults(le, name, SIM_ENTITY_VESSEL, w->next_entity_id++);
    le->rcs.enabled = true;
    return slot;
}

void sim_world_load_mission(SimWorld *w, SimMissionId mission) {
    if (!w) return;
    int32_t saved_diff = w->difficulty;
    memset(w, 0, sizeof(*w));
    w->next_entity_id = 1U;
    w->rng_state = 0x51A7BEEFU ^ ((uint32_t)mission * 2654435761U);
    w->active_idx = -1;
    w->target_idx = -1;
    w->difficulty = saved_diff;

    sim_solar_init(&w->solar);
    sim_world_sync_terrain_craters(w);

    switch (mission) {
    case SIM_MISSION_MOON_ROVER: {
        sw_sanitize_name("Moon_Rover", w->name, sizeof(w->name));
        double lat = 0.0, lon = 0.0;
        sw_pick_sunlit_site(w, SIM_BODY_MOON, 1.24, &lat, &lon);
        double d_lon = 34.0 / fmax(w->solar.bodies[SIM_BODY_MOON].radius_m * cos(lat), 1000.0);
        int32_t l_slot = sw_spawn_parked_lander(w, SIM_BODY_MOON, lat, lon + d_lon, "Selena-2 Lander");
        int32_t r_slot = sim_world_spawn_rover(w, SIM_BODY_MOON, 0U, lat, lon, 0.55, "Lunokhod-X1", true);
        if (l_slot >= 0 && r_slot >= 0) w->target_idx = l_slot;
        sim_world_record_site(w, SIM_BODY_MOON, lat, lon + d_lon, 14.0f, false, "Luna Base");
        break;
    }
    case SIM_MISSION_MARS_ROVER: {
        sw_sanitize_name("Mars_Rover", w->name, sizeof(w->name));
        double lat = 0.0, lon = 0.0;
        sw_pick_sunlit_site(w, SIM_BODY_MARS, 1.12, &lat, &lon);
        double d_lon = 38.0 / fmax(w->solar.bodies[SIM_BODY_MARS].radius_m * cos(lat), 1000.0);
        int32_t l_slot = sw_spawn_parked_lander(w, SIM_BODY_MARS, lat, lon + d_lon, "Mars Descent Stage");
        int32_t r_slot = sim_world_spawn_rover(w, SIM_BODY_MARS, 1U, lat, lon, 0.42, "Perseverance-X", true);
        if (l_slot >= 0 && r_slot >= 0) w->target_idx = l_slot;
        sim_world_record_site(w, SIM_BODY_MARS, lat, lon + d_lon, 14.0f, false, "Jezero Base");
        break;
    }
    case SIM_MISSION_ISS_LEO: {
        sw_sanitize_name("ISS_Orbit", w->name, sizeof(w->name));
        int32_t s_slot = sim_world_spawn_station(w, SIM_BODY_EARTH, 408000.0, 0U, 0.0, "ISS Station", true);
        int32_t c_slot = sim_world_spawn_in_orbit(w, SIM_BODY_EARTH, 408000.0, 0, "Orion Crew Ship", false);
        if (s_slot >= 0 && c_slot >= 0) {
            const SimVessel *sv = &w->entities[s_slot].vessel;
            SimVessel *cv = &w->entities[c_slot].vessel;
            Vec3d prog = vec3d_norm(sv->rel_vel_mps);
            cv->rel_pos_m = vec3d_add(sv->rel_pos_m, vec3d_scale(prog, -115.0));
            cv->rel_vel_mps = sv->rel_vel_mps;
            cv->att = sv->att;
            w->entities[c_slot].rcs.enabled = true;
            sim_vessel_refresh_telemetry(cv, &w->solar);
            w->target_idx = c_slot;
        }
        break;
    }
    case SIM_MISSION_LUNAR_GATEWAY: {
        sw_sanitize_name("Lunar_Gateway", w->name, sizeof(w->name));
        int32_t s_slot = sim_world_spawn_station(w, SIM_BODY_MOON, 120000.0, 1U, 0.28, "Lunar Gateway", true);
        int32_t c_slot = sim_world_spawn_in_orbit(w, SIM_BODY_MOON, 120000.0, 3, "Selena-2 Lander", false);
        if (s_slot >= 0 && c_slot >= 0) {
            const SimVessel *sv = &w->entities[s_slot].vessel;
            SimVessel *cv = &w->entities[c_slot].vessel;
            Vec3d prog = vec3d_norm(sv->rel_vel_mps);
            cv->rel_pos_m = vec3d_add(sv->rel_pos_m, vec3d_scale(prog, -110.0));
            cv->rel_vel_mps = sv->rel_vel_mps;
            cv->att = sv->att;
            cv->solar_deployed = true;
            cv->solar_deploy = 1.0;
            w->entities[c_slot].rcs.enabled = true;
            sim_vessel_refresh_telemetry(cv, &w->solar);
            w->target_idx = c_slot;
        }
        break;
    }
    case SIM_MISSION_APOLLO_DESCENT: {
        sw_sanitize_name("Apollo_11_Eagle", w->name, sizeof(w->name));
        int32_t csm_slot = sim_world_spawn_in_orbit(w, SIM_BODY_MOON, 110000.0, 13, "Apollo CSM Columbia", false);
        int32_t lm_slot  = sim_world_spawn_in_orbit(w, SIM_BODY_MOON, 15000.0,  12, "Apollo LM Eagle", true);
        if (lm_slot >= 0) {
            w->entities[lm_slot].vessel.current_stage = 0;
            w->entities[lm_slot].vessel.gear_deployed = true;
            w->entities[lm_slot].vessel.gear_deploy   = 1.0;
            w->entities[lm_slot].vessel.mesh_dirty    = true;
            w->entities[lm_slot].rcs.enabled          = true;
            sim_vessel_refresh_telemetry(&w->entities[lm_slot].vessel, &w->solar);
        }
        if (csm_slot >= 0) {
            w->entities[csm_slot].vessel.current_stage = 0;
            w->entities[csm_slot].vessel.mesh_dirty    = true;
            sim_vessel_refresh_telemetry(&w->entities[csm_slot].vessel, &w->solar);
            w->target_idx = csm_slot;
        }
        break;
    }
    case SIM_MISSION_MARS_FLYBY: {
        sw_sanitize_name("Mars_Flyby", w->name, sizeof(w->name));
        sim_world_spawn_in_orbit(w, SIM_BODY_MARS, 25000.0, 2, "Mars Explorer", true);
        break;
    }
    case SIM_MISSION_EUROPA_ROVER: {
        sw_sanitize_name("Europa_Base", w->name, sizeof(w->name));
        double lat = 0.0, lon = 0.0;
        sw_pick_sunlit_site(w, SIM_BODY_EUROPA, 1.15, &lat, &lon);
        double d_lon = 36.0 / fmax(w->solar.bodies[SIM_BODY_EUROPA].radius_m * cos(lat), 1000.0);
        int32_t l_slot = sw_spawn_parked_lander(w, SIM_BODY_EUROPA, lat, lon + d_lon, "Europa Cryo-Lander");
        int32_t r_slot = sim_world_spawn_rover(w, SIM_BODY_EUROPA, 2U, lat, lon, 0.70, "Europa Cryo-Rover", true);
        if (l_slot >= 0 && r_slot >= 0) w->target_idx = l_slot;
        sim_world_record_site(w, SIM_BODY_EUROPA, lat, lon + d_lon, 14.0f, false, "Europa Outpost");
        break;
    }
    case SIM_MISSION_STARSHIP_PAD: {
        sw_sanitize_name("Starship_Heavy", w->name, sizeof(w->name));
        sim_world_spawn_on_pad(w, SIM_BODY_EARTH, 9, "Starship-Heavy", true);
        break;
    }
    case SIM_MISSION_SOYUZ_ISS: {
        sw_sanitize_name("Soyuz_to_ISS", w->name, sizeof(w->name));
        int32_t s_slot = sim_world_spawn_station(w, SIM_BODY_EARTH, 408000.0, 0U, 0.0, "ISS Station", false);
        int32_t r_slot = sim_world_spawn_on_pad(w, SIM_BODY_EARTH, 10, "Soyuz-MS", true);
        if (s_slot >= 0 && r_slot >= 0) w->target_idx = s_slot;
        break;
    }
    case SIM_MISSION_APOLLO15_LRV: {
        sw_sanitize_name("Apollo_15_LRV", w->name, sizeof(w->name));
        double lat = 0.0, lon = 0.0;
        sw_pick_sunlit_site(w, SIM_BODY_MOON, 1.18, &lat, &lon);
        double d_lon = 24.0 / fmax(w->solar.bodies[SIM_BODY_MOON].radius_m * cos(lat), 1000.0);
        int32_t lm_slot  = sw_spawn_parked_apollo_lm(w, SIM_BODY_MOON, lat, lon + d_lon, "Apollo LM Falcon");
        int32_t lrv_slot = sim_world_spawn_rover(w, SIM_BODY_MOON, 3U, lat, lon, 0.58, "Apollo LRV-1", true);
        int32_t csm_slot = sim_world_spawn_in_orbit(w, SIM_BODY_MOON, 110000.0, 13, "Apollo CSM Endeavour", false);
        if (csm_slot >= 0) {
            w->entities[csm_slot].vessel.current_stage = 0;
            w->entities[csm_slot].vessel.mesh_dirty = true;
            sim_vessel_refresh_telemetry(&w->entities[csm_slot].vessel, &w->solar);
        }
        if (lm_slot >= 0 && lrv_slot >= 0) w->target_idx = lm_slot;
        sim_world_record_site(w, SIM_BODY_MOON, lat, lon + d_lon, 14.0f, false, "Hadley Base");
        break;
    }
    case SIM_MISSION_APOLLO11_SATURN: {
        sw_sanitize_name("Apollo_11_SaturnV", w->name, sizeof(w->name));
        sim_world_spawn_on_pad(w, SIM_BODY_EARTH, 1, "Apollo 11 Saturn V", true);
        break;
    }
    case SIM_MISSION_APOLLO13_RETURN: {
        sw_sanitize_name("Apollo_13_Reentry", w->name, sizeof(w->name));
        int32_t c_slot = sim_world_spawn_in_orbit(w, SIM_BODY_EARTH, 74000.0, 13, "Apollo 13 Odyssey", true);
        if (c_slot >= 0) {
            SimVessel *cv = &w->entities[c_slot].vessel;
            const SimCelestialBody *eb = &w->solar.bodies[SIM_BODY_EARTH];
            cv->current_stage = 0;
            cv->stage_fuel_kg[0] = cv->bp.stage_fuel_cap_kg[0] * 0.08;
            Vec3d up_e = vec3d_norm(cv->rel_pos_m);
            Vec3d pro  = vec3d_norm(cv->rel_vel_mps);
            double v_orb = sqrt(eb->mu_m3s2 / vec3d_len(cv->rel_pos_m));
            cv->rel_vel_mps = vec3d_add(vec3d_scale(pro, v_orb * 0.88), vec3d_scale(up_e, -920.0));
            Vec3d retro = vec3d_scale(vec3d_norm(cv->rel_vel_mps), -1.0);
            Vec3d ref_r = (fabs(retro.y) < 0.9) ? vec3d_make(0.0, 1.0, 0.0) : vec3d_make(1.0, 0.0, 0.0);
            Vec3d rx = vec3d_norm(vec3d_cross(ref_r, retro));
            Vec3d rz = vec3d_norm(vec3d_cross(retro, rx));
            cv->att = sim_quatd_from_basis(rx, retro, rz);
            cv->mesh_dirty = true;
            w->entities[c_slot].rcs.enabled = true;
            sim_vessel_refresh_telemetry(cv, &w->solar);
        }
        break;
    }
    case SIM_MISSION_APOLLO17_VALLEY: {
        sw_sanitize_name("Apollo_17_Valley", w->name, sizeof(w->name));
        double lat = 0.0, lon = 0.0;
        sw_pick_sunlit_site(w, SIM_BODY_MOON, 1.38, &lat, &lon);
        double d_lon = 28.0 / fmax(w->solar.bodies[SIM_BODY_MOON].radius_m * cos(lat), 1000.0);
        int32_t lm_slot  = sw_spawn_parked_apollo_lm(w, SIM_BODY_MOON, lat, lon + d_lon, "Apollo LM Challenger");
        int32_t lrv_slot = sim_world_spawn_rover(w, SIM_BODY_MOON, 3U, lat, lon, -0.45, "Apollo LRV-3", true);
        if (lm_slot >= 0 && lrv_slot >= 0) w->target_idx = lm_slot;
        sim_world_record_site(w, SIM_BODY_MOON, lat, lon + d_lon, 14.0f, false, "Taurus-Littrow");
        break;
    }
    case SIM_MISSION_EARTH_PAD:
    default: {
        sw_sanitize_name("Earth_Launch", w->name, sizeof(w->name));
        sim_world_spawn_on_pad(w, SIM_BODY_EARTH, 3, "Selena-2 Heavy", true);
        break;
    }
    }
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
    /* Purge nearby wreckage/rock debris and launchpad craters so fresh pad rollouts stay spotless */
    bool cleared_crater = false;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        SimWorldEntity *cur = &w->entities[i];
        if (!cur->active) continue;
        if (cur->kind == SIM_ENTITY_WRECK_DEBRIS || cur->kind == SIM_ENTITY_ROCK_DEBRIS) {
            if (cur->vessel.soi_body == body_idx) {
                Vec3d d = vec3d_sub(cur->vessel.rel_pos_m, fresh_v.rel_pos_m);
                if (vec3d_dot(d, d) <= 450.0 * 450.0) {
                    if (w->target_idx == (int32_t)i) w->target_idx = -1;
                    memset(cur, 0, sizeof(*cur));
                }
            }
        }
    }
    uint32_t slim = (w->site_count < SIM_WORLD_MAX_SITES) ? w->site_count : SIM_WORLD_MAX_SITES;
    Vec3d pad_u_loc = vec3d_norm(quatd_rotate_vec3(sim_quatd_conj(pb->rot_quat), fresh_v.rel_pos_m));
    for (uint32_t i = 0; i < slim; ++i) {
        SimSurfaceSite *st = &w->sites[i];
        if (!st->active || !st->is_crater || st->body_idx != body_idx) continue;
        double cl = cos(st->lat_rad);
        Vec3d su = vec3d_make(cl * sin(st->lon_rad), sin(st->lat_rad), cl * cos(st->lon_rad));
        double d_m = vec3d_len(vec3d_sub(su, pad_u_loc)) * pb->radius_m;
        if (d_m < 320.0) {
            st->active = false;
            cleared_crater = true;
        }
    }
    if (cleared_crater) {
        sim_world_sync_terrain_craters(w);
        /* Re-seat fresh rocket cleanly on restored uncarved pad elevation */
        double th = sim_terrain_height_dir_m(body_idx, pb->surface_type, pb->radius_m, pad_u_loc);
        Vec3d up_p = vec3d_norm(fresh_v.rel_pos_m);
        fresh_v.ground_height_m = th;
        fresh_v.rel_pos_m = vec3d_scale(up_p, pb->radius_m + th + 0.04);
        fresh_v.rel_vel_mps = vec3d_cross(sim_vessel_body_omega(pb), fresh_v.rel_pos_m);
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

void sim_world_sync_terrain_craters(const SimWorld *w) {
    if (!w) {
        sim_terrain_set_impact_craters(NULL, 0U);
        return;
    }
    SimImpactCrater buf[SIM_MAX_IMPACT_CRATERS];
    uint32_t cnt = 0U;
    uint32_t lim = (w->site_count < SIM_WORLD_MAX_SITES) ? w->site_count : SIM_WORLD_MAX_SITES;
    /* Keep the most recent SIM_MAX_IMPACT_CRATERS craters active in terrain carving */
    uint32_t start = (lim > SIM_MAX_IMPACT_CRATERS) ? (lim - SIM_MAX_IMPACT_CRATERS) : 0U;
    for (uint32_t i = start; i < lim && cnt < SIM_MAX_IMPACT_CRATERS; ++i) {
        const SimSurfaceSite *s = &w->sites[i];
        if (!s->active || !s->is_crater) continue;
        if (s->body_idx < 0 || s->body_idx >= SIM_BODY_COUNT) continue;
        const SimCelestialBody *b = &w->solar.bodies[s->body_idx];
        double cl = cos(s->lat_rad);
        Vec3d dir_l = vec3d_norm(vec3d_make(cl * sin(s->lon_rad), sin(s->lat_rad), cl * cos(s->lon_rad)));
        double rad = fmax((double)s->radius_m, 4.0);
        double dep = (s->depth_m > 0.2f) ? (double)s->depth_m : (rad * 0.22);
        double rim = (s->rim_h_m > 0.1f) ? (double)s->rim_h_m : (dep * 0.36);

        SimImpactCrater *cr = &buf[cnt++];
        cr->active     = true;
        cr->body_idx   = s->body_idx;
        cr->surf_type  = b->surface_type;
        cr->dir_local  = dir_l;
        cr->radius_m   = rad;
        cr->depth_m    = dep;
        cr->rim_h_m    = rim;
        double cut_ang = fmin(1.75 * rad / fmax(b->radius_m, 100.0), 1.4);
        cr->cos_cutoff = cos(cut_ang);
    }
    sim_terrain_set_impact_craters(buf, cnt);
}

int32_t sim_world_record_crater(SimWorld *w, int32_t body_idx, double lat_rad, double lon_rad,
                                float radius_m, float depth_m, float rim_h_m, const char *label) {
    if (!w || body_idx < 0 || body_idx >= SIM_BODY_COUNT) return -1;
    uint32_t slot = w->site_count % SIM_WORLD_MAX_SITES;
    SimSurfaceSite *s = &w->sites[slot];
    s->active    = true;
    s->body_idx  = body_idx;
    s->lat_rad   = lat_rad;
    s->lon_rad   = lon_rad;
    s->radius_m  = radius_m;
    s->depth_m   = depth_m;
    s->rim_h_m   = rim_h_m;
    s->ut_s      = w->solar.sim_time_s;
    s->is_crater = true;
    snprintf(s->label, sizeof(s->label), "%s", label ? label : "Crater");
    if (w->site_count < SIM_WORLD_MAX_SITES) w->site_count++;
    sim_world_sync_terrain_craters(w);
    return (int32_t)slot;
}

int32_t sim_world_record_site(SimWorld *w, int32_t body_idx, double lat_rad, double lon_rad,
                              float radius_m, bool is_crater, const char *label) {
    if (is_crater) {
        return sim_world_record_crater(w, body_idx, lat_rad, lon_rad,
                                       radius_m, radius_m * 0.22f, radius_m * 0.08f, label);
    }
    if (!w || body_idx < 0 || body_idx >= SIM_BODY_COUNT) return -1;
    uint32_t slot = w->site_count % SIM_WORLD_MAX_SITES;
    SimSurfaceSite *s = &w->sites[slot];
    s->active    = true;
    s->body_idx  = body_idx;
    s->lat_rad   = lat_rad;
    s->lon_rad   = lon_rad;
    s->radius_m  = radius_m;
    s->depth_m   = 0.0f;
    s->rim_h_m   = 0.0f;
    s->ut_s      = w->solar.sim_time_s;
    s->is_crater = false;
    snprintf(s->label, sizeof(s->label), "%s", label ? label : "Site");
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
    const double raw_shift_y = new_bottom_y - old_bottom_y;
    const double stack_shift_y = (raw_shift_y > 0.25) ? raw_shift_y : 0.0;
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
                bool is_conical = (p->radius_m > p->top_radius_m * 1.35f);
                Vec3d dv_loc = vec3d_make((double)((is_conical ? 4.4f : 3.2f) * ca), is_conical ? -3.2 : -2.4, (double)((is_conical ? 4.4f : 3.2f) * sa));
                float sp_k = is_conical ? 0.42f : 0.22f;
                Vec3d spin = vec3d_make((double)(-sp_k * sa), 0.04, (double)(sp_k * ca));
                int32_t bs = sw_spawn_debris_from_parts(w, ent, SIM_ENTITY_BOOSTER_DEBRIS, "Booster",
                                                        &single, 1, per_fuel, off_loc, dv_loc, spin);
                if (bs >= 0) {
                    detached_mass_total += w->entities[bs].vessel.current_mass_kg;
                    spawned++;
                }
            }
        } else if (p->type == SIM_PART_RADIAL_DECOUPLER) {
            /* Radial decoupler pylons jettison cleanly with their attached boosters! */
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

/* Spawns a real physical 3D detached/torn parachute canopy flying freely away in the wind! */
static int32_t sw_spawn_detached_chute(SimWorld *w, SimWorldEntity *parent) {
    if (!w || !parent) return -1;
    SimVessel *pv = &parent->vessel;
    int32_t slot = sw_alloc_slot(w);
    if (slot < 0) return -1;

    SimWorldEntity *d = &w->entities[slot];
    memset(d, 0, sizeof(*d));
    SimVessel *dv = &d->vessel;

    double eq_r = (pv->chute_detach_rad_m > 1.0) ? pv->chute_detach_rad_m : 12.1;
    double riser_m = (pv->chute_detach_riser_m > 2.0) ? pv->chute_detach_riser_m : 24.5;
    double attach_y = 0.0;
    sim_vessel_chute_specs(pv, NULL, NULL, NULL, &attach_y);

    Vec3d c_dir = (vec3d_len(pv->chute_detach_dir_w) > 0.5)
                      ? vec3d_norm(pv->chute_detach_dir_w)
                      : quatd_rotate_vec3(pv->att, vec3d_make(0.0, 1.0, 0.0));
    Vec3d att_pt_rel = vec3d_add(pv->rel_pos_m, quatd_rotate_vec3(pv->att, vec3d_make(0.0, attach_y, 0.0)));
    Vec3d canopy_rel = vec3d_add(att_pt_rel, vec3d_scale(c_dir, riser_m * 0.85));

    SimPartSpec cp;
    memset(&cp, 0, sizeof(cp));
    cp.type = SIM_PART_CHUTE_DEBRIS;
    cp.stage_idx = 0;
    cp.radius_m = (float)eq_r;
    cp.top_radius_m = pv->chute_detach_torn ? 1.0f : 0.0f;
    cp.height_m = (float)(eq_r * 0.55);
    cp.symmetry = 1;
    cp.dry_mass_kg = 55.0;
    cp.color[0] = 0.92f; cp.color[1] = 0.36f; cp.color[2] = 0.14f;

    dv->bp.name = d->bp_name_storage;
    dv->bp.parts[0] = cp;
    dv->bp.part_count = 1;
    sim_bp_finalize(&dv->bp);

    dv->is_chute_debris   = true;
    dv->chute_detach_torn = pv->chute_detach_torn;
    dv->soi_body          = pv->soi_body;
    dv->state             = SIM_FLIGHT_FLYING;
    dv->rel_pos_m         = canopy_rel;

    Vec3d v_air = vec3d_sub(pv->surf_vel_mps, pv->chute_wind_w);
    Vec3d whip = vec3d_add(vec3d_scale(c_dir, pv->chute_detach_torn ? 14.0 : 5.5),
                           vec3d_sub(vec3d_scale(pv->chute_wind_w, 0.65), vec3d_scale(v_air, 0.35)));
    dv->rel_vel_mps = vec3d_add(pv->rel_vel_mps, whip);

    Vec3d ref_x = (fabs(c_dir.y) < 0.9) ? vec3d_make(0.0, 1.0, 0.0) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d rx = vec3d_norm(vec3d_cross(ref_x, c_dir));
    Vec3d rz = vec3d_norm(vec3d_cross(c_dir, rx));
    dv->att = sim_quatd_from_basis(rx, c_dir, rz);
    dv->ang_vel_rad = vec3d_make(
        (double)sw_rand_range(w, pv->chute_detach_torn ? -1.8f : -0.45f, pv->chute_detach_torn ? 1.8f : 0.45f),
        (double)sw_rand_range(w, -0.8f, 0.8f),
        (double)sw_rand_range(w, pv->chute_detach_torn ? -1.8f : -0.45f, pv->chute_detach_torn ? 1.8f : 0.45f));
    dv->chute_wind_w = pv->chute_wind_w;
    dv->chute_flutter_phase = pv->chute_flutter_phase;
    dv->mesh_dirty = true;
    sim_vessel_refresh_telemetry(dv, &w->solar);

    uint32_t id = w->next_entity_id++;
    char label[SIM_WORLD_NAME_MAX];
    snprintf(label, sizeof(label), "%s", pv->chute_detach_torn ? "Torn Chute" : "Released Chute");
    sw_init_entity_defaults(d, label, SIM_ENTITY_CHUTE_DEBRIS, id);

    /* Burst of orange/white nylon rip shreds at tear point */
    int n_shred = pv->chute_detach_torn ? 18 : 8;
    for (int i = 0; i < n_shred; ++i) {
        Vec3d jv = vec3d_make((double)sw_rand_range(w, -7.5f, 7.5f),
                              (double)sw_rand_range(w, -5.0f, 8.5f),
                              (double)sw_rand_range(w, -7.5f, 7.5f));
        bool org = ((i & 1) == 0);
        sim_world_emit_particle(w, SIM_PARTICLE_PYRO_SMOKE, pv->soi_body,
                                vec3d_add(att_pt_rel, vec3d_scale(c_dir, sw_rand_range(w, 2.0f, (float)riser_m * 0.7f))),
                                vec3d_add(dv->rel_vel_mps, jv),
                                pv->chute_detach_torn ? 0.95f : 0.65f, 2.2f,
                                sw_rand_range(w, 1.2f, 2.8f),
                                0.94f, org ? 0.42f : 0.95f, org ? 0.16f : 0.96f, 0.75f);
    }
    w->chute_event_count++;
    fprintf(stdout, "[CHUTE] Spawned detached %s canopy (R=%.1fm) drifting downwind!\n",
            pv->chute_detach_torn ? "TORN" : "RELEASED", eq_r);
    return slot;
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
    bool ok = sim_vessel_cut_chute(&ent->vessel);
    if (ok && ent->vessel.chute_detach_pending) {
        ent->vessel.chute_detach_pending = false;
        sw_spawn_detached_chute(w, ent);
    }
    return ok;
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
            if (e->vessel.is_rover) {
                e->vessel.rover_brake = (ctx->active_input.roll > 0.5);
                e->vessel.rover_turbo = (ctx->active_input.trans_y > 0.5);
            }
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
                    Vec3d wind_p = sim_sample_wind_world(&w->solar, p->soi_body, p->rel_pos_m, alt, w->solar.sim_time_s);
                    Vec3d v_air = vec3d_add(vec3d_cross(sim_vessel_body_omega(b), p->rel_pos_m), wind_p);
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

/* Computes realistic impact crater radius, depth & rim height from kinetic + propellant energy,
 * local gravity g = mu/r^2, and planetary bedrock/regolith/ice geology (Pi-group scaling) */
static void sw_compute_crater_spec(const SimCelestialBody *b, double mass_kg, double fuel_kg,
                                   double impact_mps, float *out_rad, float *out_depth, float *out_rim) {
    double m = fmax(mass_kg, 250.0);
    double v = fmax(impact_mps, 12.0);
    double g = fmax(b->mu_m3s2 / fmax(b->radius_m * b->radius_m, 1000.0), 0.15);
    /* Kinetic energy + partial explosive yield of remaining propellant */
    double e_kin  = 0.5 * m * v * v;
    double e_chem = fmax(fuel_kg, 0.0) * 1.4e6;
    double e_tot  = e_kin + e_chem;

    /* Planetary geology factors: loose regolith/ice excavates wider & deeper than dense granite */
    double geo_rad = 1.0, dep_ratio = 0.22, rim_ratio = 0.085;
    switch (b->surface_type) {
    case SIM_SURF_ROCKY_CRATERED: geo_rad = 1.18; dep_ratio = 0.24; rim_ratio = 0.095; break; /* Moon/Mercury/Phobos */
    case SIM_SURF_MARS_LIKE:      geo_rad = 1.06; dep_ratio = 0.21; rim_ratio = 0.085; break; /* Mars basalt/dust */
    case SIM_SURF_ICE_EUROPA:     geo_rad = 1.24; dep_ratio = 0.26; rim_ratio = 0.105; break; /* Brittle cryo-ice */
    case SIM_SURF_VOLCANIC_IO:    geo_rad = 1.12; dep_ratio = 0.23; rim_ratio = 0.090; break; /* Thin sulfur over magma */
    case SIM_SURF_VENUS_CLOUD:    geo_rad = 0.88; dep_ratio = 0.18; rim_ratio = 0.075; break; /* Dense basalt */
    case SIM_SURF_EARTH_LIKE:
    default:                      geo_rad = 0.94; dep_ratio = 0.20; rim_ratio = 0.080; break; /* Earth soil/granite */
    }

    /* Pi-group gravity-scaled crater radius: R ~ (E / g)^0.22, clamped to [10..62 m] */
    double raw_r = 0.36 * geo_rad * pow(e_tot / fmax(g, 0.25), 0.215);
    if (raw_r < 10.0) raw_r = 10.0;
    if (raw_r > 62.0) raw_r = 62.0;

    *out_rad   = (float)raw_r;
    *out_depth = (float)fmin(raw_r * dep_ratio, 13.5);
    *out_rim   = (float)fmin(raw_r * rim_ratio, 4.8);
}

/* Planetary-Geology-Aware Impact Explosion:
 *   - Vacuum worlds (Moon/Mercury/Phobos/Europa/Io): clean ballistic conical ejecta curtains
 *     colored to the host planet's bedrock/ice/sulfur + brief propellant flash (ZERO rising Earth smoke!)
 *   - Mars: rusty iron-oxide dust plume + red rock clods
 *   - Earth land: fireballs + thick rising buoyant black smoke column
 *   - Earth ocean: towering white water-spray geyser + foaming sea spray */
static void sw_emit_impact_explosion(SimWorld *w, int32_t soi_body, Vec3d rel_pos_m,
                                     Vec3d base_vel_mps, Vec3d normal_w, int count, float scale) {
    w->explosion_event_count++;
    const SimCelestialBody *b = &w->solar.bodies[soi_body];
    Vec3d up_n = (vec3d_len(normal_w) > 0.1) ? vec3d_norm(normal_w) : vec3d_norm(rel_pos_m);
    Vec3d t1 = vec3d_cross(vec3d_make(0.0, 1.0, 0.0), up_n);
    t1 = (vec3d_len(t1) > 1e-4) ? vec3d_norm(t1) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d t2 = vec3d_norm(vec3d_cross(up_n, t1));

    /* Detect Earth ocean splashdown vs solid terrain */
    bool is_water_hit = false;
    if (b->surface_type == SIM_SURF_EARTH_LIKE) {
        Vec3d u_loc = vec3d_norm(quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), rel_pos_m));
        SimTerrainSample smp;
        sim_terrain_sample_dir(soi_body, b->surface_type, b->radius_m, u_loc, &smp);
        is_water_hit = smp.is_water;
    }

    int n = (count < 14) ? 14 : count;
    if (is_water_hit) {
        /* Massive white ocean splashdown geyser & foaming radial spray */
        for (int i = 0; i < n; ++i) {
            double ang = (2.0 * SIM_PI * (double)i / (double)n) + (double)sw_rand_range(w, -0.2f, 0.2f);
            Vec3d rad = vec3d_add(vec3d_scale(t1, cos(ang)), vec3d_scale(t2, sin(ang)));
            bool geyser = (i % 3 == 0);
            Vec3d dv = vec3d_add(vec3d_scale(rad, (double)sw_rand_range(w, geyser ? 2.0f : 12.0f, geyser ? 8.0f : 28.0f) * scale),
                                 vec3d_scale(up_n, (double)sw_rand_range(w, geyser ? 18.0f : 5.0f, geyser ? 42.0f : 14.0f) * scale));
            sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, soi_body,
                                    rel_pos_m, vec3d_add(base_vel_mps, dv),
                                    (geyser ? 2.8f : 2.0f) * scale, 5.2f * scale,
                                    sw_rand_range(w, 1.8f, 3.8f),
                                    0.88f, 0.94f, 0.98f, 0.85f);
        }
        return;
    }

    bool is_vacuum = (b->atmo_height_m < 100.0);

    /* 1. Propellant Flash Core (brief & sharp in vacuum, fuller orange fireball in atmosphere) */
    int n_flash = is_vacuum ? 4 : 6;
    for (int f = 0; f < n_flash; ++f) {
        Vec3d jitter = vec3d_make((double)sw_rand_range(w, -2.2f, 2.2f) * scale,
                                  (double)sw_rand_range(w, -2.2f, 2.2f) * scale,
                                  (double)sw_rand_range(w, -2.2f, 2.2f) * scale);
        Vec3d dv = vec3d_add(jitter, vec3d_scale(up_n, (double)sw_rand_range(w, 2.5f, 10.0f) * scale));
        float fr = (b->surface_type == SIM_SURF_ICE_EUROPA && f == 0) ? 0.72f : 1.00f;
        float fg = (b->surface_type == SIM_SURF_ICE_EUROPA && f == 0) ? 0.90f : (0.70f - 0.08f * (float)f);
        float fb = (b->surface_type == SIM_SURF_ICE_EUROPA && f == 0) ? 1.00f : 0.18f;
        sim_world_emit_particle(w, SIM_PARTICLE_REENTRY_PLASMA, soi_body,
                                vec3d_add(rel_pos_m, jitter), vec3d_add(base_vel_mps, dv),
                                (3.4f + 1.6f * (float)f) * scale, (is_vacuum ? 14.0f : 10.5f) * scale,
                                sw_rand_range(w, is_vacuum ? 0.22f : 0.40f, is_vacuum ? 0.48f : 0.85f),
                                fr, fg, fb, 1.00f);
    }

    /* 2. Planetary-Geology Ballistic Ejecta Curtain + Sparks + Atmospheric Smoke */
    float er = 0.28f, eg = 0.28f, eb = 0.28f; /* Default lunar grey regolith */
    if (b->surface_type == SIM_SURF_MARS_LIKE)       { er = 0.68f; eg = 0.34f; eb = 0.16f; }
    else if (b->surface_type == SIM_SURF_ICE_EUROPA) { er = 0.68f; eg = 0.88f; eb = 0.98f; }
    else if (b->surface_type == SIM_SURF_VOLCANIC_IO){ er = 0.92f; eg = 0.70f; eb = 0.14f; }
    else if (b->surface_type == SIM_SURF_EARTH_LIKE) { er = 0.14f; eg = 0.13f; eb = 0.12f; }
    else if (b->surface_type == SIM_SURF_VENUS_CLOUD){ er = 0.45f; eg = 0.30f; eb = 0.14f; }
    else if (soi_body == SIM_BODY_PHOBOS)            { er = 0.32f; eg = 0.27f; eb = 0.23f; }
    else                                             { er = 0.46f; eg = 0.45f; eb = 0.44f; } /* Moon/Mercury bright dust */

    for (int i = 0; i < n; ++i) {
        double ang = (2.0 * SIM_PI * (double)i / (double)n) + (double)sw_rand_range(w, -0.25f, 0.25f);
        Vec3d rad = vec3d_add(vec3d_scale(t1, cos(ang)), vec3d_scale(t2, sin(ang)));
        int mode = i % 3;

        if (mode == 0) {
            /* Bright white-amber burning metal / volcanic sparks (Io throws molten lava droplets!) */
            double sp_r = (double)sw_rand_range(w, 12.0f, 34.0f) * scale;
            double sp_u = (double)sw_rand_range(w, 10.0f, 32.0f) * scale;
            Vec3d dv = vec3d_add(vec3d_scale(rad, sp_r), vec3d_scale(up_n, sp_u));
            sim_world_emit_particle(w, SIM_PARTICLE_PYRO_SPARK, soi_body,
                                    rel_pos_m, vec3d_add(base_vel_mps, dv),
                                    0.44f * scale, 0.08f * scale,
                                    sw_rand_range(w, 0.85f, 2.20f),
                                    1.00f, (b->surface_type == SIM_SURF_VOLCANIC_IO) ? 0.42f : 0.76f, 0.18f, 1.00f);
        } else if (mode == 1) {
            /* 45-deg Conical Ballistic Ejecta Curtain (rock dust / cryo-ice / sulfur plume!) */
            double ej_r = (double)sw_rand_range(w, 8.0f, 24.0f) * scale;
            double ej_u = (double)sw_rand_range(w, 8.0f, 22.0f) * scale;
            Vec3d dv = vec3d_add(vec3d_scale(rad, ej_r), vec3d_scale(up_n, ej_u));
            float var = sw_rand_range(w, 0.80f, 1.20f);
            sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, soi_body,
                                    vec3d_add(rel_pos_m, vec3d_scale(rad, 1.8 * scale)),
                                    vec3d_add(base_vel_mps, dv),
                                    1.8f * scale, (is_vacuum ? 2.6f : 4.8f) * scale,
                                    sw_rand_range(w, is_vacuum ? 1.8f : 2.6f, is_vacuum ? 4.2f : 5.2f),
                                    fminf(er * var, 1.0f), fminf(eg * var, 1.0f), fminf(eb * var, 1.0f),
                                    is_vacuum ? 0.68f : 0.86f);
        } else {
            /* Secondary flame OR thick rising atmospheric smoke / planetary dust column */
            double sm_r = (double)sw_rand_range(w, 4.0f, 16.0f) * scale;
            double sm_u = (double)sw_rand_range(w, 5.0f, 18.0f) * scale;
            Vec3d dv = vec3d_add(vec3d_scale(rad, sm_r), vec3d_scale(up_n, sm_u));
            if (is_vacuum) {
                /* In vacuum: slower inner curtain of darker excavated breccia dust */
                float shade = sw_rand_range(w, 0.45f, 0.72f);
                sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, soi_body,
                                        rel_pos_m, vec3d_add(base_vel_mps, vec3d_scale(dv, 0.65)),
                                        1.4f * scale, 1.8f * scale,
                                        sw_rand_range(w, 2.2f, 4.8f),
                                        er * shade, eg * shade, eb * shade, 0.62f);
            } else {
                float soot = (b->surface_type == SIM_SURF_MARS_LIKE) ? sw_rand_range(w, 0.75f, 1.05f)
                                                                      : sw_rand_range(w, 0.65f, 1.15f);
                sim_world_emit_particle(w, SIM_PARTICLE_IMPACT_DEBRIS, soi_body,
                                        rel_pos_m, vec3d_add(base_vel_mps, vec3d_scale(dv, 0.60)),
                                        2.5f * scale, 5.8f * scale,
                                        sw_rand_range(w, 3.0f, 6.2f),
                                        er * soot, eg * soot, eb * soot, 0.90f);
            }
        }
    }
}

/* Spawns physical 6-DOF 3D rocket hull wreckage chunks + excavated planetary rock/ice boulders!
 * Every fragment flies along real planet-g ballistic arcs, bounces off crater rims, rolls into the pit & rests! */
static int32_t sw_alloc_debris_slot(SimWorld *w) {
    /* Keep at most 12 small wreck/rock fragments alive in world (preserves 50-60 FPS on Pi 5!) */
    uint32_t small_cnt = 0;
    int32_t oldest_idx = -1;
    double oldest_age = -1.0;
    for (uint32_t i = 0; i < SIM_WORLD_MAX_VESSELS; ++i) {
        if (!w->entities[i].active) continue;
        if (w->entities[i].kind == SIM_ENTITY_WRECK_DEBRIS ||
            w->entities[i].kind == SIM_ENTITY_ROCK_DEBRIS) {
            small_cnt++;
            if (w->entities[i].age_s > oldest_age) {
                oldest_age = w->entities[i].age_s;
                oldest_idx = (int32_t)i;
            }
        }
    }
    if (small_cnt >= 12U && oldest_idx >= 0) {
        if (w->target_idx == oldest_idx) w->target_idx = -1;
        memset(&w->entities[oldest_idx], 0, sizeof(w->entities[oldest_idx]));
        return oldest_idx;
    }
    return sw_alloc_slot(w);
}

static void sw_spawn_crash_debris(SimWorld *w, int32_t soi_body, Vec3d blast_rel_m,
                                  Vec3d parent_vel_mps, Vec3d normal_w,
                                  double impact_mps, float crater_rad,
                                  const float hull_rgb[3], bool ground_contact,
                                  int n_wreck, int n_rocks) {
    const SimCelestialBody *b = &w->solar.bodies[soi_body];
    Vec3d up_n = (vec3d_len(normal_w) > 0.1) ? vec3d_norm(normal_w) : vec3d_norm(blast_rel_m);
    Vec3d t1 = vec3d_cross(vec3d_make(0.0, 1.0, 0.0), up_n);
    t1 = (vec3d_len(t1) > 1e-4) ? vec3d_norm(t1) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d t2 = vec3d_norm(vec3d_cross(up_n, t1));

    Vec3d v_rot = vec3d_cross(sim_vessel_body_omega(b), blast_rel_m);
    /* Keep a fraction of horizontal skid velocity so wreckage scatters naturally downrange! */
    Vec3d v_srf = vec3d_sub(parent_vel_mps, v_rot);
    Vec3d v_tan = vec3d_sub(v_srf, vec3d_scale(up_n, vec3d_dot(v_srf, up_n)));
    double tan_len = vec3d_len(v_tan);
    if (tan_len > 22.0) v_tan = vec3d_scale(v_tan, 22.0 / tan_len);

    double g_loc = b->mu_m3s2 / fmax(b->radius_m * b->radius_m, 1000.0);
    /* Scale ejection speed by sqrt(g) so boulders land cleanly around crater rim on both Moon & Earth! */
    double g_scale = sim_clampf((float)sqrt(g_loc / SIM_G0_MPS2), 0.14f, 1.35f);
    double spd_base = fmin(4.5 + impact_mps * 0.12, 18.0) * g_scale;

    /* 1. Twisted & charred 3D rocket hull wreckage chunks */
    for (int k = 0; k < n_wreck; ++k) {
        int32_t slot = sw_alloc_debris_slot(w);
        if (slot < 0) break;
        SimWorldEntity *d = &w->entities[slot];
        memset(d, 0, sizeof(*d));

        SimVessel *dv = &d->vessel;
        dv->bp.name = d->bp_name_storage;
        dv->preset_idx = -1;

        SimPartSpec p;
        memset(&p, 0, sizeof(p));
        p.type         = SIM_PART_WRECK_CHUNK;
        p.stage_idx    = 0;
        p.radius_m     = sw_rand_range(w, 0.72f, 1.48f);
        p.top_radius_m = (float)(k % 4); /* 0=nozzle, 1=torn tank, 2=ring, 3=capsule shell */
        p.height_m     = p.radius_m * sw_rand_range(w, 1.2f, 2.0f);
        p.symmetry     = 1;
        p.color[0]     = hull_rgb ? hull_rgb[0] : 0.85f;
        p.color[1]     = hull_rgb ? hull_rgb[1] : 0.85f;
        p.color[2]     = hull_rgb ? hull_rgb[2] : 0.88f;
        p.dry_mass_kg  = 180.0 + 260.0 * (double)p.radius_m;
        dv->bp.parts[dv->bp.part_count++] = p;
        sim_bp_finalize(&dv->bp);

        dv->soi_body = soi_body;
        dv->state    = SIM_FLIGHT_FLYING;
        dv->sas_damp = false;
        dv->mesh_dirty = true;
        dv->heat_scorch = sw_rand_range(w, 0.75f, 1.00f);
        dv->engine_heat = sw_rand_range(w, 0.55f, 0.95f); /* Hot glowing wreckage right after blast */
        dv->crash_speed_limit_mps = 140.0; /* Wreckage tumbles & settles instead of vanishing on first bounce */

        double ang = (2.0 * SIM_PI * (double)k / (double)fmax(n_wreck, 1)) + (double)sw_rand_range(w, -0.35f, 0.35f);
        Vec3d rad = vec3d_add(vec3d_scale(t1, cos(ang)), vec3d_scale(t2, sin(ang)));
        double r_off = (double)sw_rand_range(w, 1.2f, fmaxf(crater_rad * 0.25f, 3.0f));
        double h_off = ground_contact ? (double)sw_rand_range(w, 1.8f, 4.2f) : (double)sw_rand_range(w, -1.5f, 2.5f);
        Vec3d cand_p = vec3d_add(blast_rel_m, vec3d_add(vec3d_scale(rad, r_off), vec3d_scale(up_n, h_off)));
        if (ground_contact) {
            Vec3d cu_w = vec3d_norm(cand_p);
            double gh = sim_terrain_height_dir_m(soi_body, b->surface_type, b->radius_m,
                                                 quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), cu_w));
            double min_r = b->radius_m + gh + (double)p.radius_m + 1.2;
            if (vec3d_len(cand_p) < min_r) cand_p = vec3d_scale(cu_w, min_r);
        }
        dv->rel_pos_m = cand_p;

        double v_out = spd_base * (double)sw_rand_range(w, 0.65f, 1.55f);
        double v_up  = spd_base * (double)sw_rand_range(w, 0.75f, 1.65f);
        dv->rel_vel_mps = vec3d_add(v_rot, vec3d_add(vec3d_scale(v_tan, 0.32),
                          vec3d_add(vec3d_scale(rad, v_out), vec3d_scale(up_n, v_up))));
        dv->att = quatd_from_axis_angle(vec3d_norm(vec3d_add(rad, up_n)), (double)sw_rand_range(w, 0.0f, 6.28f));
        dv->ang_vel_rad = vec3d_make((double)sw_rand_range(w, -2.6f, 2.6f),
                                     (double)sw_rand_range(w, -2.2f, 2.2f),
                                     (double)sw_rand_range(w, -2.6f, 2.6f));
        sim_vessel_refresh_telemetry(dv, &w->solar);

        uint32_t id = w->next_entity_id++;
        char lbl[SIM_WORLD_NAME_MAX];
        snprintf(lbl, sizeof(lbl), "Wreck #%u", id);
        sw_init_entity_defaults(d, lbl, SIM_ENTITY_WRECK_DEBRIS, id);
    }

    /* 2. Ejected Planetary Bedrock / Regolith / Cryo-Ice / Lava Boulders! */
    if (!ground_contact || n_rocks <= 0) return;
    for (int k = 0; k < n_rocks; ++k) {
        int32_t slot = sw_alloc_debris_slot(w);
        if (slot < 0) break;
        SimWorldEntity *d = &w->entities[slot];
        memset(d, 0, sizeof(*d));

        SimVessel *dv = &d->vessel;
        dv->bp.name = d->bp_name_storage;
        dv->preset_idx = -1;

        SimPartSpec p;
        memset(&p, 0, sizeof(p));
        p.type         = SIM_PART_ROCK_BOULDER;
        p.stage_idx    = 0;
        p.radius_m     = sw_rand_range(w, 0.45f, fminf(crater_rad * 0.065f, 1.55f));
        p.top_radius_m = (float)(1 + (sw_rand_u32(w) % 97U)); /* Deterministic angular rock facet seed */
        p.height_m     = p.radius_m * sw_rand_range(w, 1.05f, 1.55f);
        p.symmetry     = 1;
        p.dry_mass_kg  = 450.0 * (double)(p.radius_m * p.radius_m * p.radius_m);
        p.isp_sl_s     = (double)b->surface_type; /* Encodes exact planetary bedrock geology */
        p.isp_vac_s    = (double)soi_body;
        dv->bp.parts[dv->bp.part_count++] = p;
        sim_bp_finalize(&dv->bp);

        dv->soi_body = soi_body;
        dv->state    = SIM_FLIGHT_FLYING;
        dv->sas_damp = false;
        dv->mesh_dirty = true;
        dv->heat_scorch = 0.0;
        dv->engine_heat = (b->surface_type == SIM_SURF_VOLCANIC_IO) ? 0.90 : 0.0;
        dv->crash_speed_limit_mps = 160.0;

        double ang = (2.0 * SIM_PI * ((double)k + 0.5) / (double)n_rocks) + (double)sw_rand_range(w, -0.30f, 0.30f);
        Vec3d rad = vec3d_add(vec3d_scale(t1, cos(ang)), vec3d_scale(t2, sin(ang)));
        double r_off = (double)sw_rand_range(w, crater_rad * 0.15f, crater_rad * 0.42f);
        double h_off = (double)sw_rand_range(w, 1.4f, 3.8f);
        Vec3d cand_p = vec3d_add(blast_rel_m, vec3d_add(vec3d_scale(rad, r_off), vec3d_scale(up_n, h_off)));
        if (ground_contact) {
            Vec3d cu_w = vec3d_norm(cand_p);
            double gh = sim_terrain_height_dir_m(soi_body, b->surface_type, b->radius_m,
                                                 quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), cu_w));
            double min_r = b->radius_m + gh + (double)p.radius_m + 1.2;
            if (vec3d_len(cand_p) < min_r) cand_p = vec3d_scale(cu_w, min_r);
        }
        dv->rel_pos_m = cand_p;

        double v_out = spd_base * (double)sw_rand_range(w, 0.75f, 1.75f);
        double v_up  = spd_base * (double)sw_rand_range(w, 0.85f, 1.85f);
        dv->rel_vel_mps = vec3d_add(v_rot, vec3d_add(vec3d_scale(rad, v_out), vec3d_scale(up_n, v_up)));
        dv->att = quatd_from_axis_angle(vec3d_norm(vec3d_add(rad, t1)), (double)sw_rand_range(w, 0.0f, 6.28f));
        dv->ang_vel_rad = vec3d_make((double)sw_rand_range(w, -3.2f, 3.2f),
                                     (double)sw_rand_range(w, -2.5f, 2.5f),
                                     (double)sw_rand_range(w, -3.2f, 3.2f));
        sim_vessel_refresh_telemetry(dv, &w->solar);

        uint32_t id = w->next_entity_id++;
        char lbl[SIM_WORLD_NAME_MAX];
        snprintf(lbl, sizeof(lbl), "%s Rock #%u", b->name, id);
        sw_init_entity_defaults(d, lbl, SIM_ENTITY_ROCK_DEBRIS, id);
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

    /* Small wreck/rock fragments shatter quietly without recursive infinite explosions */
    if (e->kind == SIM_ENTITY_WRECK_DEBRIS || e->kind == SIM_ENTITY_ROCK_DEBRIS) {
        sw_emit_impact_explosion(w, v->soi_body, v->rel_pos_m, v->rel_vel_mps, normal_w, 12, 0.45f);
        sw_remove_exploded_entity(w, ent_idx);
        return false;
    }

    /* Detached spent stages / boosters shatter into charred metal chunks + planetary boulders! */
    if (e->kind != SIM_ENTITY_VESSEL) {
        int32_t d_soi = v->soi_body;
        Vec3d d_pos = v->rel_pos_m, d_vel = v->rel_vel_mps;
        float hcol[3] = { 0.85f, 0.85f, 0.88f };
        if (v->bp.part_count > 0) memcpy(hcol, v->bp.parts[0].color, sizeof(hcol));
        fprintf(stdout, "[EXPLOSION] Stage debris '%s' shattered at %.1f m/s!\n", e->name, impact_mps);
        sw_emit_impact_explosion(w, d_soi, d_pos, d_vel, normal_w, 30, 1.15f);
        sw_remove_exploded_entity(w, ent_idx);
        sw_spawn_crash_debris(w, d_soi, d_pos, d_vel, normal_w, impact_mps, 16.0f, hcol, ground_contact, 2, ground_contact ? 2 : 0);
        return false;
    }

    int32_t active_parts[SIM_MAX_PARTS];
    int32_t active_cnt = 0;
    for (int i = 0; i < v->bp.part_count; ++i) {
        if (v->bp.parts[i].stage_idx >= v->current_stage) {
            active_parts[active_cnt++] = i;
        }
    }

    /* Total catastrophic explosion: spawns real 3D hull wreckage + excavated planetary rock/ice boulders! */
    if (v->thermal_exploded || active_cnt <= 1 || impact_mps > 68.0) {
        int32_t c_soi = v->soi_body;
        Vec3d c_pos = v->rel_pos_m, c_vel = v->rel_vel_mps;
        float escale = (v->current_mass_kg > 50000.0) ? 1.85f : 1.35f;
        float hcol[3] = { 0.88f, 0.88f, 0.90f };
        if (active_cnt > 0) memcpy(hcol, v->bp.parts[active_parts[0]].color, sizeof(hcol));
        float cr_rad = 18.0f, cr_dep = 4.0f, cr_rim = 1.5f;
        double rem_fuel = 0.0;
        for (int s = v->current_stage; s < v->bp.stage_count; ++s) rem_fuel += v->stage_fuel_kg[s];
        sw_compute_crater_spec(&w->solar.bodies[c_soi], v->current_mass_kg, rem_fuel, impact_mps, &cr_rad, &cr_dep, &cr_rim);

        fprintf(stdout, "[EXPLOSION] %s destroyed (%.1f m/s%s) — spawning 3D wreckage & planetary boulders!\n",
                e->name, impact_mps, v->thermal_exploded ? ", OVERHEAT" : "");
        sw_emit_impact_explosion(w, c_soi, c_pos, c_vel, normal_w, 46, escale);
        if ((int32_t)ent_idx == w->active_idx) w->cam_shake_amp = 1.0;
        sw_remove_exploded_entity(w, ent_idx);

        bool solid_ground = (ground_contact && sim_body_is_solid(w->solar.bodies[c_soi].surface_type));
        if (solid_ground && w->solar.bodies[c_soi].surface_type == SIM_SURF_EARTH_LIKE) {
            Vec3d ul = vec3d_norm(quatd_rotate_vec3(sim_quatd_conj(w->solar.bodies[c_soi].rot_quat), c_pos));
            SimTerrainSample wsmp;
            sim_terrain_sample_dir(c_soi, w->solar.bodies[c_soi].surface_type, w->solar.bodies[c_soi].radius_m, ul, &wsmp);
            if (wsmp.is_water) solid_ground = false;
        }
        sw_spawn_crash_debris(w, c_soi, c_pos, c_vel, normal_w, impact_mps, cr_rad, hcol,
                              solid_ground, 5, solid_ground ? 5 : 0);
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
        float c1_col[3] = { 0.88f, 0.88f, 0.90f };
        sw_spawn_crash_debris(w, v->soi_body, blast_pos, v->rel_vel_mps, normal_w, impact_mps, 18.0f, c1_col,
                              ground_contact, 2, ground_contact ? 2 : 0);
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
    if (count < 2 || w->solar.warp_index > SIM_WARP_IDX_10X) return;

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

            bool a_small = (ea->kind == SIM_ENTITY_WRECK_DEBRIS || ea->kind == SIM_ENTITY_ROCK_DEBRIS);
            bool b_small = (eb->kind == SIM_ENTITY_WRECK_DEBRIS || eb->kind == SIM_ENTITY_ROCK_DEBRIS);
            /* Small wreckage chunks & boulders resting in the same crater never trigger explosive loops! */
            if (a_small && b_small) continue;
            /* Ignore freshly separated stage/wreck debris for the first 0.85 s so separation clears cleanly */
            if (ea->age_s < 0.85 || eb->age_s < 0.85) continue;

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

            Vec3d rv = vec3d_sub(eb->vessel.rel_vel_mps, ea->vessel.rel_vel_mps);
            Vec3d n = (dist > 1.0e-5) ? vec3d_scale(diff, 1.0 / dist) : vec3d_make(1.0, 0.0, 0.0);
            double vn = vec3d_dot(rv, n);
            double impact_spd = (vn < 0.0) ? (-vn) : 0.0;
            double pen = min_dist - dist;

            /* Only wake sleeping landed vessels on meaningful impact (> 0.6 m/s) */
            if (impact_spd > 0.6 || pen > 0.15) {
                if (ea->vessel.state == SIM_FLIGHT_LANDED && !ea->vessel.on_launchpad) {
                    ea->vessel.state = SIM_FLIGHT_FLYING;
                    ea->vessel.rest_timer_s = 0.0;
                }
                if (eb->vessel.state == SIM_FLIGHT_LANDED && !eb->vessel.on_launchpad) {
                    eb->vessel.state = SIM_FLIGHT_FLYING;
                    eb->vessel.rest_timer_s = 0.0;
                }
            }
            double inv_ma = (ea->vessel.state == SIM_FLIGHT_LANDED) ? 0.0 : (1.0 / fmax(ea->vessel.current_mass_kg, 50.0));
            double inv_mb = (eb->vessel.state == SIM_FLIGHT_LANDED) ? 0.0 : (1.0 / fmax(eb->vessel.current_mass_kg, 50.0));
            double inv_sum = inv_ma + inv_mb;
            if (inv_sum <= 1.0e-12) continue;

            /* Separate horizontally/upward only (never push a grounded body down into bedrock!) */
            Vec3d up_a = vec3d_norm(ea->vessel.rel_pos_m);
            Vec3d push_a = vec3d_scale(n, -pen * (inv_ma / inv_sum));
            Vec3d push_b = vec3d_scale(n,  pen * (inv_mb / inv_sum));
            if (ea->vessel.ground_contact_count > 0 && vec3d_dot(push_a, up_a) < 0.0) {
                push_a = vec3d_sub(push_a, vec3d_scale(up_a, vec3d_dot(push_a, up_a)));
            }
            if (eb->vessel.ground_contact_count > 0 && vec3d_dot(push_b, up_a) < 0.0) {
                push_b = vec3d_sub(push_b, vec3d_scale(up_a, vec3d_dot(push_b, up_a)));
            }
            ea->vessel.rel_pos_m = vec3d_add(ea->vessel.rel_pos_m, push_a);
            eb->vessel.rel_pos_m = vec3d_add(eb->vessel.rel_pos_m, push_b);

            if (vn < -0.15) {
                double e_rest = 0.22;
                double j_imp = -(1.0 + e_rest) * vn / inv_sum;

                ea->vessel.rel_vel_mps = vec3d_sub(ea->vessel.rel_vel_mps, vec3d_scale(n, j_imp * inv_ma));
                eb->vessel.rel_vel_mps = vec3d_add(eb->vessel.rel_vel_mps, vec3d_scale(n, j_imp * inv_mb));

                Vec3d r_a = vec3d_sub(pa, ca);
                Vec3d r_b = vec3d_sub(pb, cb);
                Vec3d spin_a = quatd_rotate_vec3(sim_quatd_conj(ea->vessel.att),
                                                 vec3d_cross(r_a, vec3d_scale(n, -j_imp * inv_ma * 0.030)));
                Vec3d spin_b = quatd_rotate_vec3(sim_quatd_conj(eb->vessel.att),
                                                 vec3d_cross(r_b, vec3d_scale(n,  j_imp * inv_mb * 0.030)));
                if (inv_ma > 0.0) ea->vessel.ang_vel_rad = vec3d_add(ea->vessel.ang_vel_rad, spin_a);
                if (inv_mb > 0.0) eb->vessel.ang_vel_rad = vec3d_add(eb->vessel.ang_vel_rad, spin_b);

                w->collision_count++;
                /* ONLY emit sparks/explosions on genuine high-speed collisions (> 9 m/s), NEVER on gentle bumps! */
                if (impact_spd > 9.0 && !a_small && !b_small) {
                    Vec3d mid_p = vec3d_scale(vec3d_add(pa, pb), 0.5);
                    Vec3d mid_v = vec3d_scale(vec3d_add(ea->vessel.rel_vel_mps, eb->vessel.rel_vel_mps), 0.5);
                    sw_emit_impact_explosion(w, ea->vessel.soi_body, mid_p, mid_v, n,
                                             impact_spd > 16.0 ? 18 : 10,
                                             impact_spd > 16.0 ? 0.85f : 0.45f);
                }

                if (impact_spd > 3.0 && ((int32_t)idx_a == w->active_idx || (int32_t)idx_b == w->active_idx)) {
                    w->cam_shake_amp = fmax(w->cam_shake_amp, fmin(0.85, impact_spd / 28.0));
                }

                sim_vessel_refresh_telemetry(&ea->vessel, &w->solar);
                sim_vessel_refresh_telemetry(&eb->vessel, &w->solar);

                /* Destructive collision (> 16 m/s) between full vessels/stages (never endless debris chain!) */
                if (impact_spd > 16.0 && !a_small && !b_small) {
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
        if (v->state == SIM_FLIGHT_LANDED && !thrusting && !rcs_firing && w->solar.warp_index > SIM_WARP_IDX_10KX) {
            w->solar.warp_index = SIM_WARP_IDX_10KX; /* Allow up to 10000x on pad for launch windows */
        }
        if (in_atmo && w->solar.warp_index > SIM_WARP_IDX_10X) {
            w->solar.warp_index = SIM_WARP_IDX_10X; /* Max 10x while flying in atmosphere */
        }
        if ((thrusting || rcs_firing) && w->solar.warp_index > SIM_WARP_IDX_5X) {
            w->solar.warp_index = SIM_WARP_IDX_5X; /* Allow 1x / 2x / 5x physics warp during active burn or RCS! */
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
        if (v->state == SIM_FLIGHT_FLYING && v->altitude_m < b->atmo_height_m && w->solar.warp_index > SIM_WARP_IDX_10X) {
            w->solar.warp_index = SIM_WARP_IDX_10X;
        }
    }

    /* 3. Advance existing particles from (t - dt) -> t FIRST so newly emitted particles at t
     *    are NEVER double-stepped by planetary rotation (465 m/s * dt = 8..15m sideways shift)! */
    sw_step_particles(w, dt_sim);

    /* 4. Main-thread post-step events: partial breakup, craters, vessel collisions & emissions at t */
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
        if (ground_hit && e->kind != SIM_ENTITY_WRECK_DEBRIS && e->kind != SIM_ENTITY_ROCK_DEBRIS) {
            const SimCelestialBody *b = &w->solar.bodies[e->vessel.soi_body];
            if (sim_body_is_solid(b->surface_type)) {
                Vec3d n_local = vec3d_norm(quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), e->vessel.rel_pos_m));
                SimTerrainSample csmp;
                sim_terrain_sample_dir(e->vessel.soi_body, b->surface_type, b->radius_m, n_local, &csmp);
                if (!csmp.is_water) {
                    double lat = asin(sim_clampf((float)n_local.y, -1.0f, 1.0f));
                    double lon = atan2(n_local.x, n_local.z);
                    double imp_s = (e->vessel.last_impact_mps > 1.0) ? e->vessel.last_impact_mps : 35.0;
                    double rem_f = 0.0;
                    for (int s = e->vessel.current_stage; s < e->vessel.bp.stage_count; ++s) {
                        rem_f += e->vessel.stage_fuel_kg[s];
                    }
                    float cr_r = 16.0f, cr_d = 3.5f, cr_rim = 1.4f;
                    sw_compute_crater_spec(b, e->vessel.current_mass_kg, rem_f, imp_s, &cr_r, &cr_d, &cr_rim);
                    sim_world_record_crater(w, e->vessel.soi_body, lat, lon, cr_r, cr_d, cr_rim, e->name);
                    fprintf(stdout, "[CRATER] Carved %.1fm crater (depth=%.1fm, rim=+%.1fm) into %s bedrock!\n",
                            cr_r, cr_d, cr_rim, b->name);
                }
            }
        }

        Vec3d up = vec3d_norm(e->vessel.rel_pos_m);
        double imp_spd = (e->vessel.last_impact_mps > 1.0) ? e->vessel.last_impact_mps : 35.0;
        sw_apply_partial_breakup(w, eidx, imp_spd, up, ground_hit);
    }

    /* Spawn physical detached/ripped flying parachute canopies whenever any craft snaps/rips its chute! */
    for (uint32_t k = 0; k < count; ++k) {
        SimWorldEntity *e = &w->entities[ctx.entity_indices[k]];
        if (!e->active || !e->vessel.chute_detach_pending) continue;
        e->vessel.chute_detach_pending = false;
        sw_spawn_detached_chute(w, e);
    }

    /* Vessel-to-vessel & stage-to-stage 3D capsule collision resolution */
    sw_resolve_entity_collisions(w, ctx.entity_indices, count);

    /* Refresh active pointer in case active craft exploded & was removed */
    act = sim_world_active(w);

    /* Emit subtle wind-blown atmospheric dust/mist motes near ground so wind is visibly alive! */
    if (act && act->active && !w->solar.paused && w->solar.warp_index <= SIM_WARP_IDX_5X &&
        act->vessel.atmo_pressure_atm > 0.004 && act->vessel.altitude_m < 260.0) {
        double w_spd = vec3d_len(act->vessel.chute_wind_w);
        if (w_spd > 2.8) {
            static double wind_mote_acc = 0.0;
            wind_mote_acc += dt_real_s * fmin(w_spd / 7.5, 2.4);
            if (wind_mote_acc >= 0.16) {
                wind_mote_acc = 0.0;
                const SimCelestialBody *wb = &w->solar.bodies[act->vessel.soi_body];
                Vec3d up_w = vec3d_norm(act->vessel.rel_pos_m);
                Vec3d w_h  = vec3d_sub(act->vessel.chute_wind_w, vec3d_scale(up_w, vec3d_dot(act->vessel.chute_wind_w, up_w)));
                double whl = vec3d_len(w_h);
                if (whl > 1.0) {
                    Vec3d wd = vec3d_scale(w_h, 1.0 / whl);
                    Vec3d sd = vec3d_norm(vec3d_cross(up_w, wd));
                    /* Spawn upwind of craft so motes blow visibly past capsule/rocket/chute! */
                    double back_m = (double)sw_rand_range(w, -42.0f, -12.0f);
                    double side_m = (double)sw_rand_range(w, -36.0f,  36.0f);
                    double h_off  = (double)sw_rand_range(w,   1.2f,  28.0f);
                    Vec3d m_pos = vec3d_add(act->vessel.rel_pos_m,
                                  vec3d_add(vec3d_scale(wd, back_m),
                                  vec3d_add(vec3d_scale(sd, side_m), vec3d_scale(up_w, h_off))));
                    Vec3d v_rot = vec3d_cross(sim_vessel_body_omega(wb), m_pos);
                    Vec3d m_vel = vec3d_add(v_rot, vec3d_scale(act->vessel.chute_wind_w, 1.05));
                    bool is_mars = (wb->surface_type == SIM_SURF_MARS_LIKE);
                    sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, act->vessel.soi_body,
                                            m_pos, m_vel,
                                            is_mars ? 1.4f : 1.1f, 0.45f,
                                            sw_rand_range(w, 2.2f, 3.8f),
                                            is_mars ? 0.78f : 0.86f,
                                            is_mars ? 0.44f : 0.90f,
                                            is_mars ? 0.26f : 0.94f,
                                            is_mars ? 0.22f : 0.14f);
                }
            }
        }
    }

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

    /* Realistic Exhaust Ground-Blast Smoke/Dust (Earth steam, Mars red dust, Moon radial regolith sheet)
     * + Atmospheric SRB & Stage-0 Ascent Smoke Trails! */
    if (act && act->vessel.current_thrust_n > 10.0) {
        const SimVessel *av = &act->vessel;
        const SimCelestialBody *ab = &w->solar.bodies[av->soi_body];
        Vec3d up_w  = vec3d_norm(av->rel_pos_m);
        Vec3d nose  = quatd_rotate_vec3(av->att, vec3d_make(0.0, 1.0, 0.0));
        Vec3d right = quatd_rotate_vec3(av->att, vec3d_make(1.0, 0.0, 0.0));
        Vec3d dors  = quatd_rotate_vec3(av->att, vec3d_make(0.0, 0.0, 1.0));
        Vec3d v_air = vec3d_cross(sim_vessel_body_omega(ab), av->rel_pos_m);
        double thr_f = sim_clampf((float)av->throttle, 0.20f, 1.0f);
        bool is_vac = (ab->atmo_height_m < 100.0);

        /* A. Ground impingement plume when engine fires within 105 m of surface */
        if (av->altitude_m < 105.0 && sim_body_is_solid(ab->surface_type)) {
            double h_agl = fmax(av->altitude_m, 0.0);
            double prox  = sim_clampf((float)(1.0 - h_agl / 105.0), 0.0f, 1.0f);
            Vec3d ground_p = vec3d_sub(av->rel_pos_m, vec3d_scale(up_w, fmin(h_agl, 65.0)));
            double ang0 = (double)sw_rand_range(w, 0.0f, (float)SIM_PI);

            /* Planet-accurate ground dust / steam palette */
            float sr = 0.92f, sg = 0.91f, sb = 0.88f;
            if (is_vac) {
                if (ab->surface_type == SIM_SURF_ICE_EUROPA)      { sr = 0.72f; sg = 0.88f; sb = 0.98f; }
                else if (ab->surface_type == SIM_SURF_VOLCANIC_IO){ sr = 0.86f; sg = 0.68f; sb = 0.16f; }
                else                                              { sr = 0.44f; sg = 0.43f; sb = 0.42f; } /* Lunar dust */
            } else if (ab->surface_type == SIM_SURF_MARS_LIKE) {
                sr = 0.68f; sg = 0.34f; sb = 0.16f; /* Rusty Martian dust storm */
            } else if (ab->surface_type == SIM_SURF_VENUS_CLOUD) {
                sr = 0.64f; sg = 0.46f; sb = 0.20f;
            }

            int n_pair = (h_agl < 35.0) ? 3 : 2;
            for (int pair = 0; pair < n_pair; ++pair) {
                double ang = ang0 + (2.0 * SIM_PI * (double)pair / (double)n_pair) + (double)sw_rand_range(w, -0.3f, 0.3f);
                Vec3d rad = vec3d_add(vec3d_scale(right, cos(ang)), vec3d_scale(dors, sin(ang)));
                /* In vacuum (Moon/Apollo LM): supersonic radial dust sheet skims low across craters at 25-55 m/s! */
                double out_spd = is_vac
                    ? ((double)sw_rand_range(w, 24.0f, 52.0f) * thr_f * (0.45 + 0.55 * prox))
                    : ((double)sw_rand_range(w, 11.0f, 25.0f) * thr_f * (0.40 + 0.60 * prox));
                double up_spd = is_vac
                    ? ((double)sw_rand_range(w, 0.4f, 2.8f) * thr_f)
                    : ((double)sw_rand_range(w, 1.5f, 6.0f) * thr_f);
                Vec3d spawn_p = vec3d_add(ground_p, vec3d_add(vec3d_scale(rad, 1.2), vec3d_scale(up_w, 0.5)));
                Vec3d dv = vec3d_add(vec3d_scale(rad, out_spd), vec3d_scale(up_w, up_spd));
                float sz0   = is_vac ? (1.25f + 0.9f * (float)prox) : (2.1f + 1.4f * (float)prox);
                float grow  = is_vac ? 3.2f : 5.8f;
                float age_s = is_vac ? sw_rand_range(w, 0.85f, 1.65f) : sw_rand_range(w, 2.0f, 3.8f);
                float op    = (is_vac ? 0.48f : 0.68f) * (float)(thr_f * (0.35 + 0.65 * prox));
                sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, av->soi_body,
                                        spawn_p, vec3d_add(v_air, dv),
                                        sz0, grow, age_s, sr, sg, sb, op);
            }
        }

        /* B. Atmospheric Ascent Exhaust Trail (thick white-grey SRB trails & soft kerosene contrail) */
        if (!is_vac && av->atmo_density > 0.015 && av->altitude_m < 24000.0 && av->state == SIM_FLIGHT_FLYING) {
            bool has_srb = false;
            for (int pi = 0; pi < av->bp.part_count; ++pi) {
                if (av->bp.parts[pi].stage_idx == av->current_stage &&
                    av->bp.parts[pi].type == SIM_PART_BOOSTER) {
                    has_srb = true;
                    break;
                }
            }
            float atmo_w = sim_clampf((float)(av->atmo_density / 0.35), 0.12f, 1.0f);
            Vec3d tail_p = vec3d_sub(av->rel_pos_m, vec3d_scale(nose, has_srb ? 9.5 : 7.0));
            Vec3d jitter = vec3d_add(vec3d_scale(right, (double)sw_rand_range(w, -0.9f, 0.9f)),
                                     vec3d_scale(dors,  (double)sw_rand_range(w, -0.9f, 0.9f)));
            Vec3d trail_v = vec3d_sub(av->rel_vel_mps, vec3d_scale(nose, 34.0 * thr_f));
            float tr_a = (has_srb ? 0.64f : 0.36f) * (float)thr_f * atmo_w;
            float tr_c = has_srb ? 0.91f : 0.78f;
            sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, av->soi_body,
                                    vec3d_add(tail_p, jitter), vec3d_add(trail_v, vec3d_scale(jitter, 1.4)),
                                    has_srb ? 2.6f : 1.8f,
                                    has_srb ? 5.4f : 3.8f,
                                    has_srb ? sw_rand_range(w, 3.0f, 5.0f) : sw_rand_range(w, 1.5f, 2.8f),
                                    tr_c, tr_c * 0.98f, tr_c * 0.95f, tr_a);
        }
    }

    /* Hot 3D hull wreckage chunks smolder with black smoke (atmo) or faint ember sparks (vacuum) */
    for (uint32_t k = 0; k < count; ++k) {
        SimWorldEntity *we = &w->entities[ctx.entity_indices[k]];
        if (!we->active || we->kind != SIM_ENTITY_WRECK_DEBRIS) continue;
        if (we->age_s > 28.0) {
            we->vessel.engine_heat = 0.0;
            continue;
        }
        we->vessel.engine_heat = fmax(0.0, 0.90 * exp(-we->age_s / 14.0));
        if ((sw_rand_u32(w) & 7U) == 0U) {
            const SimCelestialBody *wb = &w->solar.bodies[we->vessel.soi_body];
            Vec3d up_w = vec3d_norm(we->vessel.rel_pos_m);
            Vec3d v_air = vec3d_cross(sim_vessel_body_omega(wb), we->vessel.rel_pos_m);
            if (wb->atmo_height_m > 100.0) {
                Vec3d svel = vec3d_add(v_air, vec3d_scale(up_w, (double)sw_rand_range(w, 1.5f, 4.0f)));
                float s = sw_rand_range(w, 0.09f, 0.18f);
                sim_world_emit_particle(w, SIM_PARTICLE_IMPACT_DEBRIS, we->vessel.soi_body,
                                        vec3d_add(we->vessel.rel_pos_m, vec3d_scale(up_w, 0.5)), svel,
                                        0.75f, 2.2f, sw_rand_range(w, 1.4f, 2.8f), s, s, s, 0.65f);
            } else if (we->age_s < 10.0) {
                Vec3d spv = vec3d_add(we->vessel.rel_vel_mps,
                            vec3d_make((double)sw_rand_range(w, -2.5f, 2.5f),
                                       (double)sw_rand_range(w, -2.5f, 2.5f),
                                       (double)sw_rand_range(w, -2.5f, 2.5f)));
                sim_world_emit_particle(w, SIM_PARTICLE_PYRO_SPARK, we->vessel.soi_body,
                                        we->vessel.rel_pos_m, spv, 0.16f, -0.05f, 0.55f,
                                        1.00f, 0.62f, 0.14f, 0.85f);
            }
        }
    }

    /* Emit planet-colored dust/ice rooster-tails kicked up by rover rear wheels! */
    if (act && act->vessel.is_rover && act->vessel.rover_grounded &&
        fabs(act->vessel.rover_speed_mps) > 2.2) {
        const SimVessel *rv = &act->vessel;
        const SimCelestialBody *rb = &w->solar.bodies[rv->soi_body];
        Vec3d r_left = quatd_rotate_vec3(rv->att, vec3d_make(1.0, 0.0, 0.0));
        Vec3d r_up   = quatd_rotate_vec3(rv->att, vec3d_make(0.0, 1.0, 0.0));
        Vec3d r_fwd  = quatd_rotate_vec3(rv->att, vec3d_make(0.0, 0.0, 1.0));
        Vec3d v_air  = vec3d_cross(sim_vessel_body_omega(rb), rv->rel_pos_m);
        double spd   = fabs(rv->rover_speed_mps);
        double sgn   = (rv->rover_speed_mps >= 0.0) ? -1.0 : 1.0;
        float df     = sim_clampf((float)(spd / 16.0), 0.15f, 1.0f);

        float dr = 0.44f, dg = 0.43f, db = 0.42f;
        if (rb->surface_type == SIM_SURF_MARS_LIKE)       { dr = 0.70f; dg = 0.35f; db = 0.16f; }
        else if (rb->surface_type == SIM_SURF_ICE_EUROPA) { dr = 0.72f; dg = 0.88f; db = 0.98f; }

        double trk_x = (rv->rover_variant == 3U) ? 0.92 : 1.08;
        for (int side = -1; side <= 1; side += 2) {
            Vec3d wpos = vec3d_add(rv->rel_pos_m,
                         vec3d_add(vec3d_scale(r_left, (double)side * trk_x),
                         vec3d_add(vec3d_scale(r_fwd,  sgn * 1.16),
                                   vec3d_scale(r_up,   0.24))));
            Vec3d dvel = vec3d_add(v_air,
                         vec3d_add(vec3d_scale(r_fwd, sgn * spd * 0.36),
                         vec3d_add(vec3d_scale(r_up,  1.2 + spd * 0.17),
                                   vec3d_scale(r_left, (double)sw_rand_range(w, -0.8f, 0.8f)))));
            float var = sw_rand_range(w, 0.85f, 1.12f);
            sim_world_emit_particle(w, SIM_PARTICLE_LAUNCH_SMOKE, rv->soi_body,
                                    wpos, dvel,
                                    0.38f + 0.34f * df, 2.0f, sw_rand_range(w, 0.55f, 1.35f),
                                    fminf(dr * var, 1.0f), fminf(dg * var, 1.0f), fminf(db * var, 1.0f), 0.52f * df);
            if (spd > 5.0 && (w->rng_state & 3U) == 0U) {
                Vec3d clod_v = vec3d_add(v_air,
                               vec3d_add(vec3d_scale(r_fwd, sgn * spd * 0.55),
                               vec3d_add(vec3d_scale(r_up,  2.2 + spd * 0.28),
                                         vec3d_scale(r_left, (double)side * sw_rand_range(w, 0.2f, 1.4f)))));
                sim_world_emit_particle(w, SIM_PARTICLE_IMPACT_DEBRIS, rv->soi_body,
                                        wpos, clod_v,
                                        0.16f, 0.05f, sw_rand_range(w, 0.9f, 1.8f),
                                        dr * 0.65f, dg * 0.65f, db * 0.65f, 0.85f);
            }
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
    sim_world_sync_terrain_craters(w);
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
