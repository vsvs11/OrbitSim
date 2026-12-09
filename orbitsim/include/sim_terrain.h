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

#define SIM_TERRAIN_ACTIVE_ALT_M   54000.0
#define SIM_TERRAIN_CLIP_N         16U /* 16x16 cells (17x17 verts) per nested CDLOD level */
#define SIM_TERRAIN_CLIP_VERTS_SIDE (SIM_TERRAIN_CLIP_N + 1U)
#define SIM_TERRAIN_CLIP_VERTS_LVL  (SIM_TERRAIN_CLIP_VERTS_SIDE * SIM_TERRAIN_CLIP_VERTS_SIDE)
#define SIM_TERRAIN_MAX_LEVELS     12U
#define SIM_TERRAIN_MAX_VERTS      4608U
#define SIM_TERRAIN_MAX_INDICES    24576U
#define SIM_TERRAIN_WRAP_PERIOD_M  131072.0
#define SIM_TERRAIN_DETAIL_SIZE    512U
#define SIM_MAX_IMPACT_CRATERS     32U

/* Dynamic player/vessel impact crater physically carved into 3D CDLOD terrain & 6-DOF physics */
typedef struct {
    bool active;
    int32_t body_idx;
    SimSurfaceType surf_type;
    Vec3d dir_local;      /* Unit vector in body-local space at crater center */
    double radius_m;      /* Rim-to-center crater radius (m) */
    double depth_m;       /* Parabolic bowl depth below original terrain (m) */
    double rim_h_m;       /* Raised ejecta rim crest height (m) */
    double cos_cutoff;    /* Precomputed cos(1.75 * radius_m / body_radius_m) for 1-dot reject */
} SimImpactCrater;

extern SimImpactCrater g_sim_impact_craters[SIM_MAX_IMPACT_CRATERS];
extern uint32_t g_sim_impact_crater_count;
extern uint32_t g_sim_impact_crater_version;

void sim_terrain_set_impact_craters(const SimImpactCrater *craters, uint32_t count);

/* 48-byte PBR vertex layout matching SimCraftVertex 1:1:
 *   tangent.xy = planet-fixed equal-angle (u, v) meters wrapped mod 32768 m (ZERO swim & ZERO 45-deg stretch!)
 *   tangent.z  = real 3D horizon self-shadowing visibility [0..1]
 *   tangent.w  = -4.0f - biome_param (<= -4.0f signals planetary terrain)
 *   uv.x       = signed elevation_m (< 0 for Earth ocean depth)
 *   uv.y       = radial_norm [0..1] for smooth circular horizon dissolve */
typedef struct {
    float pos[3];
    float normal[3];
    float tangent[4];
    float uv[2];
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

/* Cached planet-fixed body-local vertex for a single CDLOD grid point (100% camera-independent!) */
typedef struct {
    Vec3d pos_body_m;
    Vec3d norm_body;
    double u_m;
    double v_m;
    float height_m;
    float uv_elev;
    float biome_param;
    float sun_vis;
} SimTerrainRawVert;

typedef struct {
    bool valid;
    int32_t body_idx;
    int32_t proj_face;
    double step_m;
    double ox_m;
    double oy_m;
    SimTerrainRawVert verts[SIM_TERRAIN_CLIP_VERTS_LVL];
} SimTerrainLevelCache;

typedef struct {
    bool valid;
    int32_t body_idx;
    SimSurfaceType surf_type;
    Vec3d anchor_dir_local;     /* Snapped planet-fixed anchor direction (body-local) */
    double anchor_alt_ref_m;    /* Last camera/vessel altitude */
    double max_radius_m;        /* Outer half-extent of coarsest clipmap level (m) */
    double rebuild_step_m;      /* Snap cell step of finest level */
    int32_t proj_face;          /* Dominant equal-angle cube face [0..5] with hysteresis */
    double base_step_m;         /* Power-of-2 grid spacing of level 0 (4, 8, 16, ..., 256 m) */
    double origin_u0_m;         /* Snapped origin u of level 0 */
    double origin_v0_m;         /* Snapped origin v of level 0 */
    float alt_morph_0;          /* Continuous CDLOD morph [0..1] for level 0 */
    uint32_t level_count;       /* Active nested clipmap levels [4..10] */
    Vec3d cached_sun_dir_local; /* Sun dir when level caches were shadowed */
    double wrap_origin_uv[2];   /* Double-precision 32768m periodic (u,v) anchor */
    uint32_t crater_version;    /* Tracks g_sim_impact_crater_version to force instant 3D carving */
    SimTerrainLevelCache *cache;/* Heap-allocated cache[SIM_TERRAIN_MAX_LEVELS] (zero frame alloc) */
} SimTerrainPatch;

static inline void sim_terrain_mesh_free(SimTerrainMesh *m) {
    if (!m) return;
    free(m->vertices);
    free(m->indices);
    memset(m, 0, sizeof(*m));
}

static inline double sim_terrain_max_active_alt(double radius_m) {
    double cap = radius_m * 0.24;
    if (cap > SIM_TERRAIN_ACTIVE_ALT_M) cap = SIM_TERRAIN_ACTIVE_ALT_M;
    if (cap < 3000.0) cap = 3000.0;
    return cap;
}

/* Smooth Nyquist band-limiting weight: fades high-frequency features out smoothly
 * BEFORE grid spacing becomes too coarse -> ZERO vertex aliasing, ZERO popping! */
static inline float sim_terrain_nyquist_w(double radius_m, float scale, float grid_step_m) {
    if (grid_step_m <= 0.5f) return 1.0f;
    float wl = (float)(radius_m / (double)scale);
    return sim_smoothstepf(wl * 0.42f, wl * 0.14f, grid_step_m);
}

/* ============================================================================
 * Apollo/LRO Realistic Impact Crater Morphology (Parabolic Bowls, Eroded Rims, Sparse Power-Law)
 * ============================================================================ */

static inline float sim_craters3d_apollo(float x, float y, float z, float scale,
                                         uint32_t seed, uint32_t occ_thresh,
                                         bool allow_peak,
                                         float *out_rim, float *out_ejecta) {
    float sx = x * scale;
    float sy = y * scale;
    float sz = z * scale;
    int32_t ix = (int32_t)floorf(sx);
    int32_t iy = (int32_t)floorf(sy);
    int32_t iz = (int32_t)floorf(sz);

    float min_d2 = 1.65f;
    float chosen_sz = 1.0f;
    uint32_t chosen_h = 0U;

    for (int32_t dz = -1; dz <= 1; ++dz) {
        int32_t cz = iz + dz;
        for (int32_t dy = -1; dy <= 1; ++dy) {
            int32_t cy = iy + dy;
            for (int32_t dx = -1; dx <= 1; ++dx) {
                int32_t cx = ix + dx;
                uint32_t h = sim_hash3i(cx, cy, cz, seed);
                if ((h >> 24) > occ_thresh) continue;
                float px = (float)cx + 0.14f + (float)(h & 0xFFU) * (0.72f / 255.0f) - sx;
                float py = (float)cy + 0.14f + (float)((h >> 8) & 0xFFU) * (0.72f / 255.0f) - sy;
                float pz = (float)cz + 0.14f + (float)((h >> 16) & 0xFFU) * (0.72f / 255.0f) - sz;
                float d2 = px * px + py * py + pz * pz;
                if (d2 < min_d2) {
                    min_d2 = d2;
                    chosen_h = h;
                    float u_sz = (float)((h >> 20) & 0xFU) * (1.0f / 15.0f);
                    chosen_sz = 0.42f + 0.68f * (u_sz * u_sz);
                }
            }
        }
    }

    if (out_rim) *out_rim = 0.0f;
    if (out_ejecta) *out_ejecta = 0.0f;
    if (min_d2 >= 1.55f) return 0.0f;

    float d = sqrtf(min_d2);
    float r = d / (0.48f * chosen_sz);
    if (r >= 1.75f) return 0.0f;

    float age = (float)((chosen_h >> 12) & 0xFU) * (1.0f / 15.0f);
    float depth_k = 0.48f + 0.62f * age;
    float rim_k   = 0.18f + 0.24f * age;

    if (r < 1.0f) {
        float r2 = r * r;
        float bowl = (r2 - 1.0f) * depth_k;
        float lip = sim_smoothstepf(0.72f, 1.0f, r) * rim_k;
        float peak = 0.0f;
        if (allow_peak && chosen_sz > 0.78f && age > 0.45f && r < 0.30f) {
            float pk = 1.0f - (r / 0.30f);
            peak = pk * pk * (3.0f - 2.0f * pk) * 0.28f * depth_k;
            if (out_rim) *out_rim = pk * 0.40f;
        }
        if (out_rim) *out_rim = fmaxf(*out_rim, sim_smoothstepf(0.70f, 1.0f, r) * (0.35f + 0.50f * age));
        return bowl + lip + peak;
    } else {
        float t = (r - 1.0f) / 0.75f;
        float omt = 1.0f - t;
        float omt2 = omt * omt;
        if (out_rim) *out_rim = omt2 * (0.30f + 0.45f * age);
        if (out_ejecta && age > 0.68f) {
            *out_ejecta = omt2 * 0.65f;
        }
        return omt2 * omt * rim_k;
    }
}

/* ============================================================================
 * Universal Deterministic 3D Terrain Height & Biome Evaluator (Nyquist Band-Limited!)
 * grid_step_m: cell spacing in meters (0.0f = full physics resolution, >0 = CDLOD level step)
 * ============================================================================ */

/* Applies real 3D physical carving of dynamic crash craters (1-dot-product fast reject!) */
static inline void sim_terrain_apply_dynamic_craters(int32_t body_id, double radius_m,
                                                     Vec3d unit_dir_local, SimTerrainSample *out) {
    uint32_t cnt = g_sim_impact_crater_count;
    if (cnt == 0U || !out || out->is_water) return;
    /* Keep reinforced concrete launchpad deck on Earth intact */
    if (body_id == SIM_BODY_EARTH) {
        double clp = cos(SIM_EARTH_PAD_LAT_RAD);
        Vec3d pad_d = vec3d_make(clp * sin(SIM_EARTH_PAD_LON_RAD), sin(SIM_EARTH_PAD_LAT_RAD), clp * cos(SIM_EARTH_PAD_LON_RAD));
        if (vec3d_len(vec3d_sub(unit_dir_local, pad_d)) * radius_m < 95.0) return;
    }
    if (cnt > SIM_MAX_IMPACT_CRATERS) cnt = SIM_MAX_IMPACT_CRATERS;

    for (uint32_t i = 0; i < cnt; ++i) {
        const SimImpactCrater *cr = &g_sim_impact_craters[i];
        if (!cr->active || cr->body_idx != body_id) continue;
        double dot = vec3d_dot(unit_dir_local, cr->dir_local);
        if (dot < cr->cos_cutoff) continue;

        double ang = (dot >= 1.0) ? 0.0 : acos(dot);
        double dist_m = ang * radius_m;
        double r = dist_m / fmax(cr->radius_m, 1.0);
        if (r >= 1.70) continue;

        if (r < 1.0) {
            /* Deep parabolic excavated crater bowl + sharp lip at r -> 1.0 */
            double r2 = r * r;
            double bowl = -cr->depth_m * (1.0 - r2);
            double lip  = cr->rim_h_m * (double)sim_smoothstepf(0.68f, 1.00f, (float)r);
            out->height_m += bowl + lip;
            /* Expose fresh sub-surface rock/regolith biome inside pit */
            float pit_b = (cr->surf_type == SIM_SURF_MARS_LIKE) ? 0.14f
                        : ((cr->surf_type == SIM_SURF_ICE_EUROPA) ? 0.88f
                        : ((cr->surf_type == SIM_SURF_VOLCANIC_IO) ? 0.96f : 0.78f));
            out->biome_param = sim_lerpf(out->biome_param, pit_b, (float)(1.0 - r2) * 0.72f);
        } else {
            /* Raised hummocky ejecta rim sloping back into native bedrock */
            double t = (r - 1.0) / 0.70;
            double omt = 1.0 - t;
            out->height_m += cr->rim_h_m * (omt * omt * omt);
        }
    }
}

static inline void sim_terrain_sample_dir_base_step(int32_t body_id, SimSurfaceType surf,
                                                    double radius_m, Vec3d unit_dir_local,
                                                    float grid_step_m, SimTerrainSample *out) {
    memset(out, 0, sizeof(*out));
    double len = vec3d_len(unit_dir_local);
    if (len < 1.0e-9) return;
    float nx = (float)(unit_dir_local.x / len);
    float ny = (float)(unit_dir_local.y / len);
    float nz = (float)(unit_dir_local.z / len);
    float lat = fabsf(ny);

    uint32_t seed = 0x13579BDFU + (uint32_t)body_id * 7919U;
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
        float wx = sim_fbm3d(nx * 2.1f + 2.1f, ny * 2.1f, nz * 2.1f, 3, seed + 17U);
        float wy = sim_fbm3d(nx * 2.1f, ny * 2.1f + 3.7f, nz * 2.1f, 3, seed + 31U);
        float cont = sim_fbm3d(nx * 2.5f + wx * 0.65f, ny * 2.5f + wy * 0.65f, nz * 2.5f, 6, seed);
        float mtn  = sim_ridged3d(nx * 8.5f, ny * 8.5f, nz * 8.5f, 4, seed + 71U);
        float moist = sim_fbm3d(nx * 4.0f - 1.3f, ny * 4.0f, nz * 4.0f + 0.8f, 3, seed + 113U);

        float w_sp = sim_terrain_nyquist_w(radius_m, 42.0f,   grid_step_m);
        float w_hl = sim_terrain_nyquist_w(radius_m, 240.0f,  grid_step_m);
        float w_mc = sim_terrain_nyquist_w(radius_m, 1100.0f, grid_step_m);

        float spine_med  = (w_sp > 0.01f) ? sim_ridged3d(nx * 42.0f, ny * 42.0f, nz * 42.0f, 3, seed + 521U) : 0.35f;
        float hills_fine = (w_hl > 0.01f) ? (sim_fbm3d(nx * 240.0f, ny * 240.0f, nz * 240.0f, 2, seed + 613U) * w_hl) : 0.0f;
        float micro_und  = (w_mc > 0.01f) ? (sim_fbm3d(nx * 1100.0f, ny * 1100.0f, nz * 1100.0f, 2, seed + 709U) * w_mc) : 0.0f;

        const float sea_level = 0.025f;
        float polar_ice = sim_smoothstepf(0.84f, 0.91f, lat + cont * 0.07f);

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
            out->height_m = 0.0;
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
            double h_macro = (double)elev * 680.0 + (double)(peak * peak) * 2700.0;
            double h_local = ((double)(spine_med - 0.35f) * 185.0 * (double)(elev * w_sp) +
                              (double)hills_fine * 38.0 + (double)micro_und * 10.0) *
                             (0.25 + 0.75 * (double)sim_smoothstepf(0.01f, 0.25f, elev));
            double h_tot = h_macro + h_local;
            if (h_tot < 1.5) h_tot = 1.5;
            if (h_tot > 4800.0) h_tot = 4800.0;

            h_tot *= (1.0 - pad_flat);
            out->height_m = h_tot;
            out->is_water = false;

            float arid_belt = expf(-((lat - 0.34f) * (lat - 0.34f)) / 0.052f);
            float dryness = sim_clampf(arid_belt * 0.88f - moist * 0.55f, 0.0f, 1.0f);
            float beach = 1.0f - sim_smoothstepf(0.0f, 0.045f, elev);
            float snow_m = sim_clampf(sim_smoothstepf(0.64f, 0.82f, peak + lat * 0.28f) + polar_ice, 0.0f, 1.0f);
            float rock_m = sim_smoothstepf(0.38f, 0.68f, peak + (spine_med - 0.45f) * 0.28f * w_sp);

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
        float w_ms = sim_terrain_nyquist_w(radius_m, 32.0f,  grid_step_m);
        float w_hl = sim_terrain_nyquist_w(radius_m, 140.0f, grid_step_m);
        float w_mc = sim_terrain_nyquist_w(radius_m, 640.0f, grid_step_m);
        float w_c3 = sim_terrain_nyquist_w(radius_m, 64.0f,  grid_step_m);
        float w_c4 = sim_terrain_nyquist_w(radius_m, 220.0f, grid_step_m);

        float base  = sim_fbm3d(nx * 3.0f, ny * 3.0f, nz * 3.0f, 5, seed);
        float ridge = sim_ridged3d(nx * 9.0f, ny * 9.0f, nz * 9.0f, 4, seed + 41U);
        float mesa  = (w_ms > 0.01f) ? sim_ridged3d(nx * 32.0f, ny * 32.0f, nz * 32.0f, 3, seed + 173U) : 0.42f;
        float hills = (w_hl > 0.01f) ? (sim_fbm3d(nx * 140.0f, ny * 140.0f, nz * 140.0f, 3, seed + 419U) * w_hl) : 0.0f;
        float micro = (w_mc > 0.01f) ? (sim_fbm3d(nx * 640.0f, ny * 640.0f, nz * 640.0f, 2, seed + 677U) * w_mc) : 0.0f;

        float south_hi = sim_smoothstepf(0.28f, -0.35f, ny + base * 0.22f);

        float rw = sim_fbm3d(nx * 5.2f + 1.4f, ny * 5.2f, nz * 5.2f - 0.9f, 3, seed + 257U);
        float rift_raw = fabsf(sim_fbm3d(nx * 2.3f + rw * 0.35f, ny * 2.8f, nz * 2.3f - rw * 0.35f, 3, seed + 293U));
        float eq_mask = 1.0f - sim_smoothstepf(0.24f, 0.62f, lat);
        float canyon_t = (1.0f - sim_smoothstepf(0.012f, 0.095f, rift_raw)) * eq_mask;
        float canyon_step = canyon_t - 0.10f * sinf(canyon_t * 18.85f) * canyon_t;
        double h_canyon = -(double)canyon_step * 2250.0;

        float r1 = 0, r2 = 0, r3 = 0, r4 = 0;
        float e1 = 0, e2 = 0, e3 = 0, e4 = 0;
        float cr1 = sim_craters3d_apollo(nx, ny, nz, 5.5f,   seed + 83U,  108U, true,  &r1, &e1);
        float cr2 = sim_craters3d_apollo(nx, ny, nz, 18.0f,  seed + 139U, 114U, true,  &r2, &e2) * 0.56f;
        float cr3 = (w_c3 > 0.01f) ? (sim_craters3d_apollo(nx, ny, nz, 64.0f,  seed + 317U, 112U, false, &r3, &e3) * (0.28f * w_c3)) : 0.0f;
        float cr4 = (w_c4 > 0.01f) ? (sim_craters3d_apollo(nx, ny, nz, 220.0f, seed + 509U, 102U, false, &r4, &e4) * (0.12f * w_c4)) : 0.0f;

        float cr_amp = sim_lerpf(0.70f, 1.15f, south_hi);
        double h = (double)base * 1100.0 +
                   (double)(south_hi - 0.45f) * 900.0 +
                   (double)(ridge - 0.42f) * 1600.0 +
                   (double)(mesa - 0.42f) * 520.0 * (double)w_ms +
                   h_canyon +
                   (double)(cr1 + cr2 + cr3 + cr4) * 1350.0 * (double)cr_amp +
                   (double)hills * 85.0 +
                   (double)micro * 18.0;
        if (h < -2700.0) h = -2700.0;
        if (h >  4700.0) h =  4700.0;
        out->height_m = h;

        float ice = sim_smoothstepf(0.88f, 0.94f, lat + base * 0.04f);
        float dark_basalt = sim_clampf(sim_smoothstepf(0.14f, -0.32f, base) + canyon_t * 0.55f, 0.0f, 1.0f);
        float bright_dust = sim_clampf((r1 * 0.45f + r2 * 0.40f + r3 * 0.35f * w_c3 + r4 * 0.30f * w_c4) +
                                       (e1 + e2 + e3 * w_c3) * 0.35f + (mesa - 0.5f) * 0.30f * w_ms, 0.0f, 1.0f);
        float bp = sim_lerpf(0.48f, 0.12f, dark_basalt);
        bp = sim_lerpf(bp, 0.80f, bright_dust * 0.80f);
        bp = sim_lerpf(bp, 0.96f, ice);
        out->biome_param = sim_clampf(bp, 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_VENUS_CLOUD: {
        float w_ts = sim_terrain_nyquist_w(radius_m, 64.0f,  grid_step_m);
        float w_fn = sim_terrain_nyquist_w(radius_m, 260.0f, grid_step_m);
        float b1 = sim_fbm3d(nx * 3.5f, ny * 3.5f, nz * 3.5f, 4, seed + 19U);
        float r1 = sim_ridged3d(nx * 11.0f, ny * 11.0f, nz * 11.0f, 4, seed + 73U);
        float tess = (w_ts > 0.01f) ? sim_ridged3d(nx * 64.0f, ny * 64.0f, nz * 64.0f, 3, seed + 191U) : 0.45f;
        float fine = (w_fn > 0.01f) ? (sim_fbm3d(nx * 260.0f, ny * 260.0f, nz * 260.0f, 2, seed + 349U) * w_fn) : 0.0f;
        double h = (double)b1 * 760.0 + (double)(r1 - 0.4f) * 1250.0 +
                   (double)(tess - 0.45f) * 320.0 * (double)w_ts + (double)fine * 42.0;
        out->height_m = h;
        out->biome_param = sim_clampf(0.42f + 0.36f * r1 + 0.18f * tess * w_ts + 0.14f * b1, 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_VOLCANIC_IO: {
        float w_c2 = sim_terrain_nyquist_w(radius_m, 28.0f,  grid_step_m);
        float w_fn = sim_terrain_nyquist_w(radius_m, 240.0f, grid_step_m);
        float sulf = sim_fbm3d(nx * 3.8f, ny * 3.8f, nz * 3.8f, 5, seed);
        float flow = sim_ridged3d(nx * 10.0f, ny * 10.0f, nz * 10.0f, 4, seed + 53U);
        float r1 = 0, e1 = 0, r2 = 0, e2 = 0;
        float cald1 = sim_craters3d_apollo(nx, ny, nz, 5.5f,  seed + 97U,  68U, false, &r1, &e1);
        float cald2 = (w_c2 > 0.01f) ? (sim_craters3d_apollo(nx, ny, nz, 28.0f, seed + 199U, 64U, false, &r2, &e2) * (0.45f * w_c2)) : 0.0f;
        float fine  = (w_fn > 0.01f) ? (sim_fbm3d(nx * 240.0f, ny * 240.0f, nz * 240.0f, 2, seed + 251U) * w_fn) : 0.0f;
        double h = (double)sulf * 620.0 + (double)(flow - 0.42f) * 1150.0 +
                   (double)(cald1 + cald2) * 980.0 + (double)fine * 38.0;
        if (h < -2400.0) h = -2400.0;
        if (h >  4500.0) h =  4500.0;
        out->height_m = h;
        float hot = (cald1 < -0.35f) ? sim_smoothstepf(-0.35f, -0.62f, cald1)
                  : ((cald2 < -0.20f) ? sim_smoothstepf(-0.20f, -0.32f, cald2) * 0.85f : 0.0f);
        out->biome_param = sim_clampf(sim_lerpf(0.28f + 0.34f * sulf + 0.16f * flow, 0.96f, hot), 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_ICE_EUROPA: {
        float w_l3 = sim_terrain_nyquist_w(radius_m, 38.0f,  grid_step_m);
        float w_fn = sim_terrain_nyquist_w(radius_m, 300.0f, grid_step_m);
        float base  = sim_fbm3d(nx * 3.2f, ny * 3.2f, nz * 3.2f, 4, seed);
        float l1    = fabsf(sinf(nx * 11.0f + ny * 7.5f + base * 2.8f));
        float l2    = fabsf(sinf(nz * 13.0f - ny * 9.0f + base * 2.4f));
        float l3    = (w_l3 > 0.01f) ? fabsf(sinf((nx - nz) * 38.0f + ny * 22.0f + base * 3.2f)) : 1.0f;
        float m12   = (l1 < l2) ? l1 : l2;
        float crack = 1.0f - sim_smoothstepf(0.015f, 0.085f, m12);
        float dbl_ridge = expf(-((m12 - 0.075f) * (m12 - 0.075f)) * 750.0f);
        float micro_cr  = (1.0f - sim_smoothstepf(0.01f, 0.06f, l3)) * (0.42f * w_l3);
        float fine  = (w_fn > 0.01f) ? (sim_fbm3d(nx * 300.0f, ny * 300.0f, nz * 300.0f, 2, seed + 293U) * w_fn) : 0.0f;
        out->height_m = (double)base * 130.0 - (double)crack * 190.0 +
                        (double)dbl_ridge * 110.0 - (double)micro_cr * 60.0 + (double)fine * 16.0;
        out->biome_param = sim_clampf(sim_lerpf(0.16f, 0.90f, fmaxf(crack, micro_cr * 0.85f)), 0.0f, 1.0f);
        return;
    }

    case SIM_SURF_ROCKY_CRATERED:
    default: {
        /* Authentic LRO/Apollo Lunar Topography with smooth Nyquist band-limiting per octave!
         * Every octave fades smoothly BEFORE grid aliasing -> ROCK-SOLID mountains at 1700+ m/s! */
        float w_ms = sim_terrain_nyquist_w(radius_m, 28.0f,  grid_step_m);
        float w_hl = sim_terrain_nyquist_w(radius_m, 115.0f, grid_step_m);
        float w_hm = sim_terrain_nyquist_w(radius_m, 520.0f, grid_step_m);
        float w_c3 = sim_terrain_nyquist_w(radius_m, 58.0f,  grid_step_m);
        float w_c4 = sim_terrain_nyquist_w(radius_m, 215.0f, grid_step_m);
        float w_c5 = sim_terrain_nyquist_w(radius_m, 780.0f, grid_step_m);

        float wx     = sim_fbm3d(nx * 4.0f + 1.7f, ny * 4.0f, nz * 4.0f - 2.3f, 2, seed + 13U);
        float maria  = sim_fbm3d(nx * 2.5f, ny * 2.5f, nz * 2.5f, 5, seed);
        float ridge  = sim_ridged3d(nx * 9.0f + wx * 0.35f, ny * 9.0f, nz * 9.0f - wx * 0.35f, 4, seed + 47U);
        float massif = (w_ms > 0.01f) ? sim_ridged3d(nx * 28.0f + wx * 0.40f, ny * 28.0f, nz * 28.0f, 3, seed + 613U) : 0.44f;
        float hills  = (w_hl > 0.01f) ? (sim_fbm3d(nx * 115.0f, ny * 115.0f, nz * 115.0f, 3, seed + 503U) * w_hl) : 0.0f;
        float humm   = (w_hm > 0.01f) ? (sim_fbm3d(nx * 520.0f, ny * 520.0f, nz * 520.0f, 2, seed + 773U) * w_hm) : 0.0f;

        float mare_mask = sim_smoothstepf(-0.04f, -0.28f, maria);
        float hi_w = sim_lerpf(1.05f, 0.30f, mare_mask);

        float r1 = 0, r2 = 0, r3 = 0, r4 = 0, r5 = 0;
        float e1 = 0, e2 = 0, e3 = 0, e4 = 0, e5 = 0;
        float cr1 = sim_craters3d_apollo(nx, ny, nz, 4.5f,   seed + 101U, 128U, true,  &r1, &e1) * hi_w;
        float cr2 = sim_craters3d_apollo(nx, ny, nz, 16.0f,  seed + 193U, 138U, true,  &r2, &e2) * (0.68f * sim_lerpf(1.0f, 0.46f, mare_mask));
        float cr3 = (w_c3 > 0.01f) ? (sim_craters3d_apollo(nx, ny, nz, 58.0f,  seed + 281U, 144U, true,  &r3, &e3) * (0.42f * w_c3 * sim_lerpf(1.0f, 0.62f, mare_mask))) : 0.0f;
        float cr4 = (w_c4 > 0.01f) ? (sim_craters3d_apollo(nx, ny, nz, 215.0f, seed + 409U, 136U, false, &r4, &e4) * (0.22f * w_c4)) : 0.0f;
        float cr5 = (w_c5 > 0.01f) ? (sim_craters3d_apollo(nx, ny, nz, 780.0f, seed + 641U, 124U, false, &r5, &e5) * (0.095f * w_c5)) : 0.0f;

        bool is_phobos = (body_id == SIM_BODY_PHOBOS);
        double amp = is_phobos ? 340.0 : (double)(2850.0f * fmaxf(r_scale * 3.4f, 0.96f));
        if (amp > 3100.0) amp = 3100.0;

        double h_macro = (double)sim_lerpf(maria * 0.42f + (ridge - 0.38f) * 0.88f + (massif - 0.42f) * 0.42f * w_ms,
                                           -0.28f + (massif - 0.45f) * 0.14f * w_ms,
                                           mare_mask) * amp;
        double h_crat  = (double)(cr1 + cr2 + cr3 + cr4 + cr5) * (amp * 0.96);
        double h_hills = (double)hills * (amp * (double)sim_lerpf(0.075f, 0.028f, mare_mask))
                       + (double)humm * (amp * 0.016);
        double h = h_macro + h_crat + h_hills;
        if (h < -2750.0) h = -2750.0;
        if (h >  4750.0) h =  4750.0;
        out->height_m = h;

        float rim_bright = sim_clampf(r1 * 0.40f + r2 * 0.40f + r3 * 0.36f * w_c3 + r4 * 0.30f * w_c4 + r5 * 0.24f * w_c5 +
                                      (e1 + e2 + e3 * w_c3 + e4 * w_c4) * 0.45f, 0.0f, 1.0f);
        float bp = sim_lerpf(0.56f, 0.10f, mare_mask);
        bp += (ridge - 0.44f) * 0.18f * (1.0f - mare_mask);
        bp = sim_lerpf(bp, 0.94f, rim_bright * 0.82f);
        out->biome_param = sim_clampf(bp, 0.0f, 1.0f);
        return;
    }
    }
}

static inline void sim_terrain_sample_dir_step(int32_t body_id, SimSurfaceType surf,
                                               double radius_m, Vec3d unit_dir_local,
                                               float grid_step_m, SimTerrainSample *out) {
    sim_terrain_sample_dir_base_step(body_id, surf, radius_m, unit_dir_local, grid_step_m, out);
    if (g_sim_impact_crater_count > 0U) {
        double len = vec3d_len(unit_dir_local);
        if (len > 1.0e-9) {
            sim_terrain_apply_dynamic_craters(body_id, radius_m, vec3d_scale(unit_dir_local, 1.0 / len), out);
        }
    }
}

static inline double sim_terrain_height_dir_base_m(int32_t body_id, SimSurfaceType surf,
                                                   double radius_m, Vec3d unit_dir_local) {
    SimTerrainSample s;
    sim_terrain_sample_dir_base_step(body_id, surf, radius_m, unit_dir_local, 0.0f, &s);
    return s.height_m;
}

static inline void sim_terrain_sample_dir(int32_t body_id, SimSurfaceType surf,
                                          double radius_m, Vec3d unit_dir_local,
                                          SimTerrainSample *out) {
    sim_terrain_sample_dir_step(body_id, surf, radius_m, unit_dir_local, 0.0f, out);
}

static inline double sim_terrain_height_dir_m(int32_t body_id, SimSurfaceType surf,
                                              double radius_m, Vec3d unit_dir_local) {
    SimTerrainSample s;
    sim_terrain_sample_dir_step(body_id, surf, radius_m, unit_dir_local, 0.0f, &s);
    return s.height_m;
}

static inline double sim_terrain_height_m(int32_t body_id, SimSurfaceType surf,
                                          double radius_m, double lat_rad, double lon_rad) {
    double cl = cos(lat_rad);
    Vec3d dir = vec3d_make(cl * sin(lon_rad), sin(lat_rad), cl * cos(lon_rad));
    return sim_terrain_height_dir_m(body_id, surf, radius_m, dir);
}

static inline double sim_terrain_height_body_rel(const SimCelestialBody *b, int32_t body_id,
                                                 Vec3d rel_pos_world) {
    if (!b) return 0.0;
    Vec3d u_world = vec3d_norm(rel_pos_world);
    if (vec3d_len(u_world) < 0.5) return 0.0;
    Vec3d u_local = quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), u_world);
    return sim_terrain_height_dir_m(body_id, b->surface_type, b->radius_m, u_local);
}

/* ============================================================================
 * Planet-Fixed Snapped CDLOD Clipmap + Apollo Dual Texture Bakers (src/sim_terrain.c)
 * ============================================================================ */

bool sim_terrain_generate_detail_tex(SimDetailTexture *out, uint32_t size, SimJobSystem *jobs);
bool sim_terrain_generate_macro_tex(SimDetailTexture *out, uint32_t size, SimJobSystem *jobs);

void sim_terrain_patch_reset(SimTerrainPatch *p);
void sim_terrain_patch_free(SimTerrainPatch *p);

bool sim_terrain_needs_rebuild(const SimTerrainPatch *p, int32_t body_idx,
                               Vec3d unit_dir_local, double radius_m, double cam_alt_m);

void sim_terrain_patch_basis(const SimCelestialBody *b, Vec3d anchor_dir_local,
                             Vec3d *out_anchor_pos_m, Quatd *out_q, Vec3d *out_up_w);

bool sim_terrain_build_patch_vel(SimTerrainPatch *p, int32_t body_idx, const SimCelestialBody *b,
                                 Vec3d center_dir_local, double cam_alt_m,
                                 Vec3d surf_vel_world, Vec3d sun_dir_local,
                                 SimJobSystem *jobs, SimTerrainMesh *out_mesh);

bool sim_terrain_build_patch(SimTerrainPatch *p, int32_t body_idx, const SimCelestialBody *b,
                             Vec3d center_dir_local, double cam_alt_m,
                             SimJobSystem *jobs, SimTerrainMesh *out_mesh);

#endif /* SIM_TERRAIN_H */
