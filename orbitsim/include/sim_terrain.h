#ifndef SIM_TERRAIN_H
#define SIM_TERRAIN_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_jobs.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef SIM_EARTH_PAD_LAT_RAD
#define SIM_EARTH_PAD_LAT_RAD 0.0400
#endif
#ifndef SIM_EARTH_PAD_LON_RAD
#define SIM_EARTH_PAD_LON_RAD 1.0952
#endif

#define SIM_TERRAIN_ACTIVE_ALT_M   80000.0
#define SIM_TERRAIN_RAD_RINGS      30U
#define SIM_TERRAIN_ANG_SEGS       48U
#define SIM_TERRAIN_SKIRT_COUNT    6U
#define SIM_TERRAIN_MAX_VERTS      4096U
#define SIM_TERRAIN_MAX_INDICES    16384U

/* 48-byte PBR vertex layout matching SimCraftVertex 1:1 (for shared pbr_pipeline rendering) */
typedef struct {
    float pos[3];
    float normal[3];
    float tangent[4]; /* xyz = tangent, w = -4.0f - biome_param (<= -4.0f signals planetary terrain) */
    float uv[2];      /* x = signed elevation_m (< 0 for Earth ocean depth), y = radial_norm [0..1] */
} SimTerrainVertex;

typedef struct {
    SimTerrainVertex *vertices;
    uint32_t vertex_count;
    uint32_t vertex_cap;
    uint32_t *indices;
    uint32_t index_count;
    uint32_t index_cap;
} SimTerrainMesh;

typedef struct {
    double height_m;      /* Physical & visual surface altitude above b->radius_m (m) */
    float biome_param;    /* Normalized biome weight [0..1] for fragment shader */
    bool is_water;        /* True on Earth ocean surface (height_m == 0.0, sea floor below) */
    float water_depth_m;  /* Ocean depth in meters (>0 when is_water == true) */
} SimTerrainSample;

typedef struct {
    bool valid;
    int32_t body_idx;
    SimSurfaceType surf_type;
    Vec3d anchor_dir_local;  /* Unit vector on planet surface (body-local) at patch center */
    double anchor_alt_ref_m; /* Camera/vessel altitude when patch was generated */
    double max_radius_m;     /* Geodesic outer radius of concentric patch (m) */
    double rebuild_step_m;   /* Horizontal drift threshold before rebuilding */
} SimTerrainPatch;

static inline void sim_terrain_mesh_free(SimTerrainMesh *m) {
    if (!m) return;
    free(m->vertices);
    free(m->indices);
    memset(m, 0, sizeof(*m));
}

/* ============================================================================
 * Universal Deterministic 3D Terrain Height & Biome Evaluator
 * Shared 1:1 between 3D local terrain clipmap AND vessel/debris landing physics
 * ============================================================================ */

static inline void sim_terrain_sample_dir(int32_t body_id, SimSurfaceType surf,
                                          double radius_m, Vec3d unit_dir_local,
                                          SimTerrainSample *out) {
    memset(out, 0, sizeof(*out));
    double len = vec3d_len(unit_dir_local);
    if (len < 1.0e-9) return;
    float nx = (float)(unit_dir_local.x / len);
    float ny = (float)(unit_dir_local.y / len);
    float nz = (float)(unit_dir_local.z / len);
    float lat = fabsf(ny);

    uint32_t seed = 0x13579BDFU + (uint32_t)body_id * 7919U;
    /* Scale local fine-detail frequencies gently for tiny moons (e.g. Phobos R=11.3 km) */
    float r_scale = sim_clampf((float)(radius_m / 6371000.0), 0.004f, 1.5f);

    switch (surf) {
    case SIM_SURF_STAR:
    case SIM_SURF_GAS_JUPITER:
    case SIM_SURF_GAS_SATURN:
    case SIM_SURF_ICE_URANUS:
    case SIM_SURF_ICE_NEPTUNE: {
        float band = 0.5f + 0.35f * sinf(ny * 20.0f) + 0.15f * sim_fbm3d(nx * 5.0f, ny * 6.0f, nz * 5.0f, 3, seed);
        out->height_m = 0.0;
        out->biome_param = sim_clampf(band, 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_EARTH_LIKE: {
        /* Exact match to sim_gfx_proc.h continent & mountain macro noise */
        float wx = sim_fbm3d(nx * 2.1f + 2.1f, ny * 2.1f, nz * 2.1f, 3, seed + 17U);
        float wy = sim_fbm3d(nx * 2.1f, ny * 2.1f + 3.7f, nz * 2.1f, 3, seed + 31U);
        float cont = sim_fbm3d(nx * 2.5f + wx * 0.65f, ny * 2.5f + wy * 0.65f, nz * 2.5f, 6, seed);
        float mtn  = sim_ridged3d(nx * 8.5f, ny * 8.5f, nz * 8.5f, 4, seed + 71U);
        float moist = sim_fbm3d(nx * 4.0f - 1.3f, ny * 4.0f, nz * 4.0f + 0.8f, 3, seed + 113U);

        /* Medium & local coastal hills (~15 km and ~2.5 km wavelengths) for vivid low-altitude flight */
        float hills_med  = sim_fbm3d(nx * 95.0f,  ny * 95.0f,  nz * 95.0f,  3, seed + 521U);
        float hills_fine = sim_fbm3d(nx * 420.0f, ny * 420.0f, nz * 420.0f, 2, seed + 613U);

        const float sea_level = 0.025f;
        float polar_ice = sim_smoothstepf(0.84f, 0.91f, lat + cont * 0.07f);

        /* Smoothly flatten coastal spaceport apron around (SIM_EARTH_PAD_LAT_RAD, SIM_EARTH_PAD_LON_RAD) */
        double pad_flat = 0.0;
        if (body_id == SIM_BODY_EARTH) {
            double cl = cos(SIM_EARTH_PAD_LAT_RAD);
            Vec3d pad_dir = vec3d_make(cl * sin(SIM_EARTH_PAD_LON_RAD),
                                       sin(SIM_EARTH_PAD_LAT_RAD),
                                       cl * cos(SIM_EARTH_PAD_LON_RAD));
            Vec3d diff = vec3d_sub(vec3d_make((double)nx, (double)ny, (double)nz), pad_dir);
            double dist_m = vec3d_len(diff) * radius_m;
            if (dist_m < 1400.0) {
                pad_flat = 1.0 - (double)sim_smoothstepf(240.0f, 1400.0f, (float)dist_m);
            }
        }

        if (cont < sea_level && pad_flat < 0.01) {
            float depth_n = sim_clampf((sea_level - cont) * 3.0f, 0.0f, 1.0f);
            out->height_m = 0.0; /* Flat ocean water surface at exact sea level R_earth */
            out->is_water = true;
            out->water_depth_m = 4.0f + depth_n * 1800.0f;
            out->biome_param = (polar_ice > 0.5f) ? 0.96f : (0.10f * depth_n);
            if (polar_ice > 0.55f) {
                out->is_water = false;
                out->height_m = 6.0;
                out->biome_param = 0.96f;
            }
        } else {
            float elev = sim_clampf((cont - sea_level) * 2.4f, 0.0f, 1.0f);
            float peak = elev * (0.42f + 1.05f * mtn);
            double h_macro = (double)elev * 680.0 + (double)(peak * peak) * 2750.0;
            double h_local = ((double)hills_med * 38.0 + (double)hills_fine * 9.5) *
                             (0.25 + 0.75 * (double)sim_smoothstepf(0.01f, 0.25f, elev));
            double h_tot = h_macro + h_local;
            if (h_tot < 1.5) h_tot = 1.5;

            /* Flatten smoothly to exact 0.0 m inside the 240 m spaceport pad footprint */
            h_tot *= (1.0 - pad_flat);
            out->height_m = h_tot;
            out->is_water = false;

            float arid_belt = expf(-((lat - 0.34f) * (lat - 0.34f)) / 0.052f);
            float dryness = sim_clampf(arid_belt * 0.88f - moist * 0.55f, 0.0f, 1.0f);
            float beach = 1.0f - sim_smoothstepf(0.0f, 0.045f, elev);
            float snow_m = sim_clampf(sim_smoothstepf(0.64f, 0.82f, peak + lat * 0.28f) + polar_ice, 0.0f, 1.0f);
            float rock_m = sim_smoothstepf(0.40f, 0.68f, peak);

            /* Pack dominant Earth land biome into [0..1]:
             * 0.00..0.30 = lush meadow/forest, 0.35..0.55 = arid/desert,
             * 0.62 = coastal sand, 0.78 = alpine rock, 0.96 = snow/ice */
            float bp = sim_lerpf(0.08f, 0.48f, dryness);
            bp = sim_lerpf(bp, 0.62f, beach * 0.85f);
            bp = sim_lerpf(bp, 0.78f, rock_m * 0.85f);
            bp = sim_lerpf(bp, 0.96f, snow_m);
            bp = sim_lerpf(bp, 0.06f, (float)pad_flat);
            out->biome_param = sim_clampf(bp, 0.0f, 1.0f);
        }
        return;
    }

    case SIM_SURF_MARS_LIKE: {
        float base = sim_fbm3d(nx * 3.2f, ny * 3.2f, nz * 3.2f, 5, seed);
        float ridge = sim_ridged3d(nx * 9.0f, ny * 9.0f, nz * 9.0f, 4, seed + 41U);
        float rim1 = 0.0f, rim2 = 0.0f, rim3 = 0.0f;
        float cr1 = sim_craters3d(nx, ny, nz, 5.5f,  seed + 83U,  &rim1);
        float cr2 = sim_craters3d(nx, ny, nz, 14.0f, seed + 139U, &rim2) * 0.48f;
        float cr3 = sim_craters3d(nx, ny, nz, 68.0f, seed + 317U, &rim3) * 0.18f;
        float fine = sim_fbm3d(nx * 240.0f, ny * 240.0f, nz * 240.0f, 2, seed + 419U);

        double h = (double)base * 1150.0 + (double)(ridge - 0.42f) * 1400.0 +
                   (double)(cr1 + cr2 + cr3) * 1100.0 + (double)fine * 26.0;
        out->height_m = h;

        float ice = sim_smoothstepf(0.89f, 0.94f, lat + base * 0.04f);
        float dark_reg = sim_smoothstepf(0.16f, -0.32f, base);
        float bp = sim_lerpf(0.52f, 0.16f, dark_reg);
        bp = sim_lerpf(bp, 0.78f, sim_clampf((rim1 + rim2 * 0.6f + rim3 * 0.4f) * 0.7f, 0.0f, 1.0f));
        bp = sim_lerpf(bp, 0.96f, ice);
        out->biome_param = sim_clampf(bp, 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_VENUS_CLOUD: {
        float b1 = sim_fbm3d(nx * 3.5f, ny * 3.5f, nz * 3.5f, 4, seed + 19U);
        float r1 = sim_ridged3d(nx * 11.0f, ny * 11.0f, nz * 11.0f, 3, seed + 73U);
        float fine = sim_fbm3d(nx * 180.0f, ny * 180.0f, nz * 180.0f, 2, seed + 191U);
        out->height_m = (double)b1 * 650.0 + (double)(r1 - 0.4f) * 820.0 + (double)fine * 22.0;
        out->biome_param = sim_clampf(0.45f + 0.35f * r1 + 0.20f * b1, 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_VOLCANIC_IO: {
        float sulf = sim_fbm3d(nx * 3.8f, ny * 3.8f, nz * 3.8f, 5, seed);
        float flow = sim_ridged3d(nx * 8.0f, ny * 8.0f, nz * 8.0f, 3, seed + 53U);
        float rim = 0.0f;
        float cald = sim_craters3d(nx, ny, nz, 5.0f, seed + 97U, &rim);
        float fine = sim_fbm3d(nx * 160.0f, ny * 160.0f, nz * 160.0f, 2, seed + 251U);
        out->height_m = (double)sulf * 580.0 + (double)(flow - 0.4f) * 620.0 +
                        (double)cald * 780.0 + (double)fine * 18.0;
        float hot = (cald < -0.32f) ? sim_smoothstepf(-0.32f, -0.58f, cald) : 0.0f;
        out->biome_param = sim_clampf(sim_lerpf(0.32f + 0.30f * sulf, 0.96f, hot), 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_ICE_EUROPA: {
        float base = sim_fbm3d(nx * 3.2f, ny * 3.2f, nz * 3.2f, 4, seed);
        float l1 = fabsf(sinf(nx * 11.0f + ny * 7.5f + base * 2.8f));
        float l2 = fabsf(sinf(nz * 13.0f - ny * 9.0f + base * 2.4f));
        float crack = 1.0f - sim_smoothstepf(0.02f, 0.10f, (l1 < l2) ? l1 : l2);
        float fine = sim_fbm3d(nx * 180.0f, ny * 180.0f, nz * 180.0f, 2, seed + 293U);
        out->height_m = (double)base * 140.0 - (double)crack * 110.0 + (double)fine * 10.0;
        out->biome_param = sim_clampf(sim_lerpf(0.18f, 0.88f, crack), 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_ROCKY_CRATERED:
    default: {
        /* Moon, Mercury, Phobos: maria basins + sharp multi-scale craters + fine regolith boulders */
        float maria  = sim_fbm3d(nx * 2.5f, ny * 2.5f, nz * 2.5f, 5, seed);
        float ridge  = sim_ridged3d(nx * 9.5f, ny * 9.5f, nz * 9.5f, 4, seed + 47U);
        float rim1 = 0.0f, rim2 = 0.0f, rim3 = 0.0f, rim4 = 0.0f;
        float cr1 = sim_craters3d(nx, ny, nz, 4.5f,  seed + 101U, &rim1);
        float cr2 = sim_craters3d(nx, ny, nz, 12.5f, seed + 193U, &rim2) * 0.58f;
        float cr3 = sim_craters3d(nx, ny, nz, 28.0f, seed + 281U, &rim3) * 0.30f;
        float cr4 = sim_craters3d(nx, ny, nz, 95.0f, seed + 409U, &rim4) * 0.12f;
        float fine = sim_fbm3d(nx * 260.0f, ny * 260.0f, nz * 260.0f, 2, seed + 503U);

        double amp = (body_id == SIM_BODY_PHOBOS) ? 240.0 : (double)(1550.0f * fmaxf(r_scale * 2.6f, 0.35f));
        if (amp > 1950.0) amp = 1950.0;
        double h = (double)maria * (amp * 0.32) +
                   (double)(ridge - 0.45f) * (amp * 0.42) +
                   (double)(cr1 + cr2 + cr3 + cr4) * (amp * 0.72) +
                   (double)fine * (amp * 0.014);
        out->height_m = h;

        float mare_mask = sim_smoothstepf(-0.02f, -0.26f, maria);
        float rim_bright = sim_clampf(rim1 * 0.55f + rim2 * 0.35f + rim3 * 0.25f + rim4 * 0.20f, 0.0f, 1.0f);
        float bp = sim_lerpf(0.54f, 0.14f, mare_mask);
        bp = sim_lerpf(bp, 0.92f, rim_bright);
        out->biome_param = sim_clampf(bp, 0.0f, 1.0f);
        return;
    }
    }
}

static inline double sim_terrain_height_dir_m(int32_t body_id, SimSurfaceType surf,
                                              double radius_m, Vec3d unit_dir_local) {
    SimTerrainSample s;
    sim_terrain_sample_dir(body_id, surf, radius_m, unit_dir_local, &s);
    return s.height_m;
}

static inline double sim_terrain_height_m(int32_t body_id, SimSurfaceType surf,
                                          double radius_m, double lat_rad, double lon_rad) {
    double cl = cos(lat_rad);
    Vec3d dir = vec3d_make(cl * sin(lon_rad), sin(lat_rad), cl * cos(lon_rad));
    return sim_terrain_height_dir_m(body_id, surf, radius_m, dir);
}

/* Convenience helper: evaluates terrain height (m above b->radius_m) directly from world SOI-relative position */
static inline double sim_terrain_height_body_rel(const SimCelestialBody *b, int32_t body_id,
                                                 Vec3d rel_pos_world) {
    if (!b) return 0.0;
    Vec3d u_world = vec3d_norm(rel_pos_world);
    if (vec3d_len(u_world) < 0.5) return 0.0;
    Vec3d u_local = quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), u_world);
    return sim_terrain_height_dir_m(body_id, b->surface_type, b->radius_m, u_local);
}

/* ============================================================================
 * Concentric Curved Spherical Clipmap Generator (Implemented in src/sim_terrain.c)
 * ============================================================================ */

void sim_terrain_patch_reset(SimTerrainPatch *p);

/* Returns true when patch needs rebuild (body change, horizontal drift, or major altitude change) */
bool sim_terrain_needs_rebuild(const SimTerrainPatch *p, int32_t body_idx,
                               Vec3d unit_dir_local, double radius_m, double cam_alt_m);

/* Computes world anchor position (on exact body radius) & ENU orientation quaternion for rendering */
void sim_terrain_patch_basis(const SimCelestialBody *b, Vec3d anchor_dir_local,
                             Vec3d *out_anchor_pos_m, Quatd *out_q, Vec3d *out_up_w);

/* Builds concentric curved spherical terrain patch (0..180 km, exact sphere curvature + seam skirts) */
bool sim_terrain_build_patch(SimTerrainPatch *p, int32_t body_idx, const SimCelestialBody *b,
                             Vec3d center_dir_local, double cam_alt_m,
                             SimJobSystem *jobs, SimTerrainMesh *out_mesh);

#endif /* SIM_TERRAIN_H */
