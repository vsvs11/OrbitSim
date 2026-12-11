#ifndef SIM_CRAFT_GFX_H
#define SIM_CRAFT_GFX_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_vessel.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define SIM_CRAFT_ATLAS_SIZE 2048U
#define SIM_CRAFT_TILE_GRID  4U
#define SIM_CRAFT_TILE_PX    (SIM_CRAFT_ATLAS_SIZE / SIM_CRAFT_TILE_GRID)
#define SIM_SHADOW_MAP_SIZE  2048U

/* ============================================================================
 * GPU Structs for Stage 4.5C (Vulkan 1.2 / ARM VideoCore VII)
 * ============================================================================ */

/* 48 bytes aligned: exact tangent-space PBR vertex */
typedef struct {
    float pos[3];
    float normal[3];
    float tangent[4]; /* xyz = tangent, w = bitangent sign (+1/-1) */
    float uv[2];
} SimCraftVertex;

/* Thrust Vector Control (TVC) nozzle gimbal state (radians) */
typedef struct {
    float pitch_rad;
    float yaw_rad;
    float roll_rad;
    float max_gimbal_rad;
} SimTvcState;

typedef struct {
    SimCraftVertex *vertices;
    uint32_t vertex_count;
    uint32_t vertex_cap;
    uint32_t *indices;
    uint32_t index_count;
    uint32_t index_cap;
    uint32_t nozzle_first_index;
    uint32_t nozzle_index_count;
    float nozzle_pivot_y;
} SimCraftMesh;

/* 64 bytes: shadow depth pass push constant */
typedef struct {
    float light_mvp[16];
} SimShadowPush;

/* 256 bytes std140: craft & terrain shadow MVPs + dynamic engine plume point-light */
typedef struct {
    float light_mvp[3][16];    /* [0]=active rocket, [1]=launchpad, [2]=local planetary terrain */
    float plume_light_pad[4];  /* xyz = plume light pos (pad-local m),     w = intensity [0..3] */
    float plume_light_ter[4];  /* xyz = plume light pos (terrain-local m), w = radius_m */
    float plume_light_ves[4];  /* xyz = plume light pos (rocket-local m),  w = terrainShadowOn [0/1] */
    float plume_color[4];      /* rgb = engine fire color,                 w = 1/SIM_SHADOW_MAP_SIZE */
    float eclipse_light[4];    /* rgb = eclipse-modulated Sun color,       w = eclipse sunVis [0..1] */
} SimCraftShadowUBO;

/* 128 bytes exact: main PBR craft push constant */
typedef struct {
    float mvp[16];
    float light_dir[4]; /* xyz = sun dir (local), w = engineHeat [0..1] */
    float cam_pos[4];   /* xyz = cam pos (local), w = mode (0=rocket, 1=pad/terrain) */
    float up_dir[4];    /* xyz = planet up (local), w = atmoPressureAtm [0..1] */
    float fx_params[4]; /* x = time, y = shadowEnable, z = shadowTexelSize, w = shadowBias */
} SimCraftPush;

typedef struct {
    uint32_t size;
    uint8_t *albedo; /* RGBA8: RGB = sRGB albedo, A = detail/blend */
    uint8_t *normal; /* RGBA8: RGB = tangent-space normal [0..255], A = 255 */
    uint8_t *orm;    /* RGBA8: R = AO, G = Roughness, B = Metallic, A = Heat/Emissive mask */
} SimCraftAtlas;

typedef enum {
    SIM_TILE_HULL_WHITE = 0,
    SIM_TILE_INTERSTAGE = 1,
    SIM_TILE_NOZZLE     = 2,
    SIM_TILE_ORANGE     = 3,
    SIM_TILE_CAPSULE    = 4,
    SIM_TILE_BOOSTER    = 5,
    SIM_TILE_STEEL      = 6,
    SIM_TILE_TOWER_RED  = 7,
    SIM_TILE_TOWER_WHT  = 8,
    SIM_TILE_CONCRETE   = 9,
    SIM_TILE_ASPHALT    = 10,
    SIM_TILE_CHUTE_WHT  = 10,
    SIM_TILE_GRASS      = 11,
    SIM_TILE_GOLD_MLI   = 11,
    SIM_TILE_SAND       = 12,
    SIM_TILE_CHUTE_ORG  = 12,
    SIM_TILE_WATER      = 13,
    SIM_TILE_SOLAR_CELL = 13,
    SIM_TILE_VAB_WALL   = 14,
    SIM_TILE_HEAT_SHIELD = 14,
    SIM_TILE_CRYO_TANK  = 15
} SimCraftTileId;

static inline void sim_craft_mesh_free(SimCraftMesh *m) {
    free(m->vertices);
    free(m->indices);
    memset(m, 0, sizeof(*m));
}

static inline void sim_craft_atlas_free(SimCraftAtlas *a) {
    free(a->albedo);
    free(a->normal);
    free(a->orm);
    memset(a, 0, sizeof(*a));
}

static inline bool sim_craft_mesh_reserve(SimCraftMesh *m, uint32_t add_v, uint32_t add_i) {
    if (m->vertex_count + add_v > m->vertex_cap) {
        uint32_t ncap = m->vertex_cap ? m->vertex_cap * 2U : 4096U;
        while (ncap < m->vertex_count + add_v) ncap *= 2U;
        SimCraftVertex *nv = (SimCraftVertex *)realloc(m->vertices, (size_t)ncap * sizeof(SimCraftVertex));
        if (!nv) return false;
        m->vertices = nv;
        m->vertex_cap = ncap;
    }
    if (m->index_count + add_i > m->index_cap) {
        uint32_t ncap = m->index_cap ? m->index_cap * 2U : 12288U;
        while (ncap < m->index_count + add_i) ncap *= 2U;
        uint32_t *ni = (uint32_t *)realloc(m->indices, (size_t)ncap * sizeof(uint32_t));
        if (!ni) return false;
        m->indices = ni;
        m->index_cap = ncap;
    }
    return true;
}

static inline void sim_craft_tile_uv(SimCraftTileId tile, float u_local, float v_local,
                                     float *out_u, float *out_v) {
    uint32_t tx = (uint32_t)tile % SIM_CRAFT_TILE_GRID;
    uint32_t ty = (uint32_t)tile / SIM_CRAFT_TILE_GRID;
    const float cell = 1.0f / (float)SIM_CRAFT_TILE_GRID;
    const float pad = 8.0f / (float)SIM_CRAFT_ATLAS_SIZE; /* Prevents mipmap bleed across tiles */
    float span = cell - 2.0f * pad;
    *out_u = (float)tx * cell + pad + sim_clampf(u_local, 0.0f, 1.0f) * span;
    *out_v = (float)ty * cell + pad + sim_clampf(v_local, 0.0f, 1.0f) * span;
}

/* ============================================================================
 * Orthographic Shadow Matrix Builder (Vulkan NDC: Y-down, Z in [0, 1])
 * ============================================================================ */

static inline Mat4f sim_mat4f_ortho_vk(float half_extent, float znear, float zfar) {
    Mat4f r;
    memset(&r, 0, sizeof(r));
    r.m[0]  =  1.0f / half_extent;
    r.m[5]  = -1.0f / half_extent; /* Vulkan clip-space Y flip */
    r.m[10] = -1.0f / (zfar - znear);
    r.m[14] = -znear / (zfar - znear);
    r.m[15] =  1.0f;
    return r;
}

static inline void sim_shadow_build_matrices_ex(Vec3d sun_dir_w, Vec3d anchor_pos_m,
                                                Vec3d rocket_pos_m, Quatd rocket_att,
                                                Vec3d pad_pos_m, Quatd pad_att,
                                                bool has_terrain, Vec3d ter_pos_m, Quatd ter_att,
                                                double half_extent_m, double depth_span_m,
                                                SimCraftShadowUBO *out_ubo,
                                                Vec3d *out_light_eye_m, Mat4f *out_light_vp) {
    memset(out_ubo, 0, sizeof(*out_ubo));
    Vec3d L = vec3d_norm(sun_dir_w);
    if (vec3d_len(L) < 0.5) L = vec3d_make(0.0, 1.0, 0.0);

    Vec3d ref_up = (fabs(L.y) < 0.92) ? vec3d_make(0.0, 1.0, 0.0) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d fwd = vec3d_scale(L, -1.0); /* Light shines along -L */
    Vec3d right = vec3d_norm(vec3d_cross(fwd, ref_up));
    Vec3d up = vec3d_cross(right, fwd);

    /* Snap anchor to shadow texel grid in light space to eliminate shimmering */
    double texel_m = (2.0 * half_extent_m) / (double)SIM_SHADOW_MAP_SIZE;
    double half_z = depth_span_m * 0.5;
    Vec3d light_eye = vec3d_add(anchor_pos_m, vec3d_scale(L, half_z));
    double sx = floor(vec3d_dot(light_eye, right) / texel_m) * texel_m - vec3d_dot(light_eye, right);
    double sy = floor(vec3d_dot(light_eye, up)    / texel_m) * texel_m - vec3d_dot(light_eye, up);
    light_eye = vec3d_add(light_eye, vec3d_add(vec3d_scale(right, sx), vec3d_scale(up, sy)));

    Mat4f lv = mat4f_look_dir_origin(fwd, up);
    Mat4f lp = sim_mat4f_ortho_vk((float)half_extent_m, 1.0f, (float)depth_span_m);
    Mat4f lvp = mat4f_mul(lp, lv);

    /* Object 0: Active Rocket */
    Vec3d r_rel = vec3d_sub(rocket_pos_m, light_eye);
    Mat4f r_mod = mat4f_mul(mat4f_translate((float)r_rel.x, (float)r_rel.y, (float)r_rel.z),
                            sim_mat4f_from_quatd(rocket_att));
    Mat4f r_lmvp = mat4f_mul(lvp, r_mod);
    memcpy(out_ubo->light_mvp[0], r_lmvp.m, sizeof(r_lmvp.m));

    /* Object 1: Launchpad */
    Vec3d p_rel = vec3d_sub(pad_pos_m, light_eye);
    Mat4f p_mod = mat4f_mul(mat4f_translate((float)p_rel.x, (float)p_rel.y, (float)p_rel.z),
                            sim_mat4f_from_quatd(pad_att));
    Mat4f p_lmvp = mat4f_mul(lvp, p_mod);
    memcpy(out_ubo->light_mvp[1], p_lmvp.m, sizeof(p_lmvp.m));

    /* Object 2: Local 3D Planetary Terrain Patch (real rocket shadows on Moon/Mars/Earth/etc.!) */
    if (has_terrain) {
        Vec3d t_rel = vec3d_sub(ter_pos_m, light_eye);
        Mat4f t_mod = mat4f_mul(mat4f_translate((float)t_rel.x, (float)t_rel.y, (float)t_rel.z),
                                sim_mat4f_from_quatd(ter_att));
        Mat4f t_lmvp = mat4f_mul(lvp, t_mod);
        memcpy(out_ubo->light_mvp[2], t_lmvp.m, sizeof(t_lmvp.m));
    } else {
        Mat4f id = mat4f_identity();
        memcpy(out_ubo->light_mvp[2], id.m, sizeof(id.m));
    }

    out_ubo->plume_color[3] = 1.0f / (float)SIM_SHADOW_MAP_SIZE;
    out_ubo->eclipse_light[0] = 1.0f;
    out_ubo->eclipse_light[1] = 1.0f;
    out_ubo->eclipse_light[2] = 1.0f;
    out_ubo->eclipse_light[3] = 1.0f;
    if (out_light_eye_m) *out_light_eye_m = light_eye;
    if (out_light_vp)    *out_light_vp    = lvp;
}

static inline void sim_shadow_build_matrices(Vec3d sun_dir_w, Vec3d anchor_pos_m,
                                             Vec3d rocket_pos_m, Quatd rocket_att,
                                             Vec3d pad_pos_m, Quatd pad_att,
                                             double half_extent_m, double depth_span_m,
                                             SimCraftShadowUBO *out_ubo) {
    sim_shadow_build_matrices_ex(sun_dir_w, anchor_pos_m, rocket_pos_m, rocket_att,
                                 pad_pos_m, pad_att, false, pad_pos_m, pad_att,
                                 half_extent_m, depth_span_m, out_ubo, NULL, NULL);
}

/* ============================================================================
 * Procedural 1024x1024 PBR Atlas Generator (Albedo + Tangent Normal + ORM)
 * ============================================================================ */

static inline void sim_craft_bake_tile(SimCraftAtlas *atlas, SimCraftTileId tile) {
    const uint32_t T = SIM_CRAFT_TILE_PX;
    const uint32_t ox = ((uint32_t)tile % SIM_CRAFT_TILE_GRID) * T;
    const uint32_t oy = ((uint32_t)tile / SIM_CRAFT_TILE_GRID) * T;
    const uint32_t stride = atlas->size;

    float *hbuf = (float *)malloc((size_t)T * (size_t)T * sizeof(float));
    if (!hbuf) return;

    uint32_t seed = 0x771234U + (uint32_t)tile * 4099U;
    float inv_t = 1.0f / (float)T;

    for (uint32_t y = 0; y < T; ++y) {
        float v = ((float)y + 0.5f) * inv_t;
        for (uint32_t x = 0; x < T; ++x) {
            float u = ((float)x + 0.5f) * inv_t;

            float cr = 0.8f, cg = 0.8f, cb = 0.8f, ca = 1.0f;
            float ao = 1.0f, rough = 0.45f, metal = 0.10f, heat = 0.0f;
            float h = 0.5f;

            float n_lo = sim_fbm2p(u, v, 8, 3, seed);
            float n_hi = sim_fbm2p(u, v, 32, 2, seed + 97U);

            switch (tile) {
            case SIM_TILE_HULL_WHITE: {
                float sx = fabsf(fmodf(u * 4.0f, 1.0f) - 0.5f);
                float sy = fabsf(fmodf(v * 6.0f, 1.0f) - 0.5f);
                float seam = (sx > 0.482f || sy > 0.474f) ? 1.0f : 0.0f;
                float edge_wear = ((sx > 0.455f && sx <= 0.482f) || (sy > 0.445f && sy <= 0.474f))
                                      ? sim_smoothstepf(0.45f, 0.78f, n_hi) : 0.0f;
                float rx = fabsf(fmodf(u * 48.0f, 1.0f) - 0.5f);
                float ry = fabsf(sy - 0.425f);
                float rivet = (rx < 0.13f && ry < 0.022f) ? 1.0f : 0.0f;
                float n_micro = sim_fbm2p(u, v, 64, 2, seed + 193U);
                float pid = (float)(sim_hash2p((int32_t)(u * 4.0f), (int32_t)(v * 6.0f), 16, seed) & 0xFFU) / 255.0f;
                float tone = 0.87f + 0.065f * pid + 0.03f * n_lo + 0.015f * n_micro - 0.22f * seam - 0.06f * rivet;
                float grime = sim_smoothstepf(0.36f, 0.0f, v) * sim_clampf(0.35f + 0.65f * n_lo, 0.0f, 1.0f) * 0.22f;
                tone = sim_lerpf(tone - grime, 0.62f, edge_wear * 0.45f);
                cr = tone; cg = tone * 1.005f; cb = tone * 1.018f;
                ao = 1.0f - 0.48f * seam - 0.14f * grime;
                rough = sim_lerpf(0.56f + 0.20f * seam + 0.22f * grime + 0.08f * n_hi, 0.30f, edge_wear * 0.65f);
                metal = sim_lerpf(0.03f, 0.68f, edge_wear * 0.55f);
                h = 0.50f - 0.36f * seam + 0.16f * rivet + 0.04f * n_micro;
                break;
            }
            case SIM_TILE_INTERSTAGE: {
                /* Solid aerospace carbon-composite interstage skirt with stringer seams & sep band */
                float sx = fabsf(fmodf(u * 8.0f, 1.0f) - 0.5f);
                float sy = fabsf(fmodf(v * 3.0f, 1.0f) - 0.5f);
                float seam = (sx > 0.478f || sy > 0.470f) ? 1.0f : 0.0f;
                float ring = (v < 0.085f || v > 0.915f) ? 1.0f : 0.0f;
                float sep_band = (v > 0.845f && v < 0.895f) ? 1.0f : 0.0f;
                float chev = (fmodf(u * 16.0f + v * 6.0f, 1.0f) > 0.5f) ? 1.0f : 0.0f;
                float pid = (float)(sim_hash2p((int32_t)(u * 8.0f), (int32_t)(v * 3.0f), 16, seed) & 0xFFU) / 255.0f;
                float base = 0.15f + 0.035f * pid + 0.025f * n_lo + 0.11f * ring - 0.07f * seam;
                cr = base; cg = base * 1.02f; cb = base * 1.06f;
                if (sep_band > 0.5f) {
                    if (chev > 0.5f) { cr = 0.76f; cg = 0.58f; cb = 0.12f; }
                    else             { cr = 0.08f; cg = 0.09f; cb = 0.10f; }
                }
                ao = 1.0f - 0.38f * seam;
                rough = 0.56f - 0.08f * ring + 0.16f * seam + 0.08f * n_hi;
                metal = (sep_band > 0.5f) ? 0.05f : (0.24f + 0.22f * ring);
                h = 0.50f - 0.28f * seam + 0.20f * ring + 0.04f * n_hi;
                break;
            }
            case SIM_TILE_NOZZLE: {
                /* Regenerative cooling tubes + horizontal stiffening bands + glowing heat mask */
                float tube = sinf(u * 64.0f * (float)(2.0 * SIM_PI));
                float band = (fabsf(v - 0.25f) < 0.025f || fabsf(v - 0.55f) < 0.025f || fabsf(v - 0.85f) < 0.03f) ? 1.0f : 0.0f;
                float soot = sim_smoothstepf(0.5f, 0.0f, v) * 0.08f;
                float base = 0.17f + 0.05f * tube + 0.07f * band - soot + 0.03f * n_hi;
                cr = base * 1.08f; cg = base * 0.98f; cb = base * 0.92f;
                ao = 0.72f + 0.24f * (0.5f + 0.5f * tube);
                rough = 0.38f + 0.24f * soot + 0.08f * n_lo;
                metal = 0.86f - 0.22f * soot;
                /* ORM.a = thermal glow weight (hottest near bell exit v -> 0) */
                heat = sim_smoothstepf(0.85f, 0.05f, v) * (0.85f + 0.15f * tube);
                h = 0.50f + 0.22f * tube + 0.24f * band;
                break;
            }
            case SIM_TILE_ORANGE: {
                /* Cryogenic spray-on foam insulation (SLS / S-II) */
                float str = sinf(u * 24.0f * (float)(2.0 * SIM_PI));
                float weld = (fabsf(fmodf(v * 4.0f, 1.0f) - 0.5f) > 0.46f) ? 1.0f : 0.0f;
                float foam = 0.5f + 0.35f * n_lo + 0.25f * n_hi;
                cr = 0.74f + 0.14f * foam - 0.12f * weld;
                cg = 0.35f + 0.10f * foam - 0.08f * weld;
                cb = 0.13f + 0.05f * foam;
                ao = 1.0f - 0.25f * weld;
                rough = 0.84f + 0.10f * n_hi;
                metal = 0.01f;
                h = 0.50f + 0.14f * str + 0.18f * n_hi - 0.16f * weld;
                break;
            }
            case SIM_TILE_CAPSULE: {
                /* Crew capsule: white upper thermal skin, dark TPS base, recessed dark windows */
                float base_band = sim_smoothstepf(0.24f, 0.18f, v);
                float hatch = (fabsf(u - 0.50f) < 0.08f && v > 0.32f && v < 0.62f) ? 1.0f : 0.0f;
                float win = ((fabsf(u - 0.25f) < 0.045f || fabsf(u - 0.75f) < 0.045f) &&
                             v > 0.45f && v < 0.58f) ? 1.0f : 0.0f;
                float tile_g = (fabsf(fmodf(u * 12.0f, 1.0f) - 0.5f) > 0.46f ||
                                fabsf(fmodf(v * 12.0f, 1.0f) - 0.5f) > 0.46f) ? 1.0f : 0.0f;
                cr = sim_lerpf(0.86f, 0.14f, base_band) - 0.08f * tile_g;
                cg = sim_lerpf(0.88f, 0.15f, base_band) - 0.08f * tile_g;
                cb = sim_lerpf(0.91f, 0.17f, base_band) - 0.08f * tile_g;
                if (hatch > 0.5f) { cr *= 0.86f; cg *= 0.87f; cb *= 0.89f; }
                if (win > 0.5f)   { cr = 0.04f; cg = 0.07f; cb = 0.13f; rough = 0.08f; metal = 0.16f; }
                else              { rough = sim_lerpf(0.62f, 0.84f, base_band) + 0.05f * n_hi; metal = 0.04f; }
                ao = 1.0f - 0.30f * tile_g;
                h = 0.50f - 0.20f * tile_g - 0.18f * win;
                break;
            }
            case SIM_TILE_BOOSTER: {
                /* High-vis red/orange booster body with crisp black/white roll markings */
                float stripe = (v > 0.76f && v < 0.88f) ? 1.0f : 0.0f;
                float chk = (((int)(u * 8.0f) + (int)(v * 8.0f)) & 1) ? 1.0f : 0.0f;
                float roll_band = (v > 0.64f && v < 0.74f) ? 1.0f : 0.0f;
                float seam = (fabsf(fmodf(v * 5.0f, 1.0f) - 0.5f) > 0.47f) ? 1.0f : 0.0f;
                cr = 0.84f; cg = 0.28f; cb = 0.12f;
                if (stripe > 0.5f) { cr = 0.92f; cg = 0.93f; cb = 0.95f; }
                if (roll_band > 0.5f) { float c = chk > 0.5f ? 0.90f : 0.12f; cr = cg = cb = c; }
                cr -= 0.15f * seam; cg -= 0.12f * seam; cb -= 0.10f * seam;
                ao = 1.0f - 0.35f * seam;
                rough = 0.66f + 0.16f * seam + 0.06f * n_hi;
                metal = 0.03f;
                h = 0.50f - 0.25f * seam + 0.05f * n_hi;
                break;
            }
            case SIM_TILE_STEEL: {
                float brush = sim_fbm2p(u * 0.22f, v * 6.0f, 24, 3, seed);
                float weld_ring = (fabsf(fmodf(v * 6.0f, 1.0f) - 0.5f) > 0.482f) ? 1.0f : 0.0f;
                float ring_id = (float)(sim_hash2p(1, (int32_t)(v * 6.0f), 16, seed + 17U) & 0xFFU) / 255.0f;
                float base = 0.32f + 0.08f * ring_id + 0.09f * brush + 0.03f * n_hi - 0.12f * weld_ring;
                cr = base * (1.02f + 0.08f * weld_ring);
                cg = base * 1.01f;
                cb = base * (1.06f - 0.05f * weld_ring);
                ao = (0.84f + 0.16f * brush) * (1.0f - 0.32f * weld_ring);
                rough = 0.28f + 0.14f * n_lo + 0.08f * (1.0f - brush) + 0.22f * weld_ring;
                metal = 0.92f - 0.18f * weld_ring;
                h = 0.50f + 0.16f * brush + 0.14f * weld_ring + 0.06f * n_hi;
                break;
            }
            case SIM_TILE_TOWER_RED:
            case SIM_TILE_TOWER_WHT: {
                bool is_red = (tile == SIM_TILE_TOWER_RED);
                float bolt = (fabsf(fmodf(u * 8.0f, 1.0f) - 0.5f) < 0.09f &&
                              fabsf(fmodf(v * 8.0f, 1.0f) - 0.5f) < 0.09f) ? 1.0f : 0.0f;
                float wear = sim_clampf(0.5f + 0.5f * n_lo, 0.0f, 1.0f);
                if (is_red) {
                    cr = 0.72f + 0.10f * wear; cg = 0.16f + 0.05f * wear; cb = 0.12f + 0.04f * wear;
                } else {
                    cr = 0.82f + 0.08f * wear; cg = 0.83f + 0.08f * wear; cb = 0.85f + 0.08f * wear;
                }
                cr -= 0.10f * bolt; cg -= 0.10f * bolt; cb -= 0.10f * bolt;
                rough = 0.72f + 0.14f * n_hi;
                metal = 0.05f;
                h = 0.50f + 0.18f * bolt + 0.08f * n_hi;
                break;
            }
            case SIM_TILE_CONCRETE: {
                float sx = fabsf(fmodf(u * 4.0f, 1.0f) - 0.5f);
                float sy = fabsf(fmodf(v * 4.0f, 1.0f) - 0.5f);
                float joint = (sx > 0.475f || sy > 0.475f) ? 1.0f : 0.0f;
                float grain = 0.46f + 0.10f * n_lo + 0.08f * n_hi - 0.18f * joint;
                cr = grain * 1.02f; cg = grain * 1.00f; cb = grain * 0.97f;
                ao = 1.0f - 0.45f * joint;
                rough = 0.91f + 0.06f * n_hi;
                metal = 0.00f;
                h = 0.50f - 0.35f * joint + 0.18f * n_hi + 0.10f * n_lo;
                break;
            }
            case SIM_TILE_CHUTE_WHT:
            case SIM_TILE_CHUTE_ORG: {
                bool is_org = (tile == SIM_TILE_CHUTE_ORG);
                float gx = fabsf(fmodf(u * 48.0f, 1.0f) - 0.5f);
                float gy = fabsf(fmodf(v * 48.0f, 1.0f) - 0.5f);
                float rip_grid = (gx > 0.42f || gy > 0.42f) ? 1.0f : 0.0f;
                float weave = sinf(u * 192.0f * (float)(2.0 * SIM_PI)) * sinf(v * 192.0f * (float)(2.0 * SIM_PI));
                float gore_tape = (u < 0.045f || u > 0.955f || fabsf(fmodf(v * 5.0f, 1.0f) - 0.5f) > 0.47f) ? 1.0f : 0.0f;
                float fold_var = 0.92f + 0.10f * n_lo + 0.04f * n_hi;
                if (is_org) { cr = 0.90f * fold_var; cg = 0.31f * fold_var; cb = 0.10f * fold_var; }
                else        { cr = 0.90f * fold_var; cg = 0.91f * fold_var; cb = 0.92f * fold_var; }
                if (gore_tape > 0.5f) { cr *= 0.82f; cg *= 0.82f; cb *= 0.84f; }
                ao = (1.0f - 0.16f * gore_tape) * (0.94f + 0.06f * rip_grid);
                rough = 0.78f + 0.08f * rip_grid + 0.06f * n_hi;
                metal = 0.00f;
                h = 0.50f + 0.10f * rip_grid + 0.04f * weave + 0.14f * gore_tape + 0.06f * n_lo;
                break;
            }
            case SIM_TILE_GOLD_MLI: {
                float c1 = fabsf(sim_fbm2p(u, v, 10, 3, seed) - 0.5f) * 2.0f;
                float c2 = fabsf(sim_fbm2p(u + 0.37f, v + 0.19f, 22, 3, seed + 53U) - 0.5f) * 2.0f;
                float c3 = fabsf(sim_fbm2p(u + 0.11f, v + 0.61f, 44, 2, seed + 131U) - 0.5f) * 2.0f;
                float crinkle = 1.0f - (0.48f * c1 + 0.34f * c2 + 0.18f * c3);
                float tape = (fabsf(fmodf(u * 4.0f, 1.0f) - 0.5f) > 0.482f ||
                              fabsf(fmodf(v * 4.0f, 1.0f) - 0.5f) > 0.482f) ? 1.0f : 0.0f;
                float foil_tint = 0.84f + 0.24f * crinkle;
                cr = sim_clampf(0.95f * foil_tint, 0.0f, 1.0f);
                cg = sim_clampf(0.68f * foil_tint, 0.0f, 1.0f);
                cb = sim_clampf(0.16f * foil_tint, 0.0f, 1.0f);
                if (tape > 0.5f) { cr *= 0.72f; cg *= 0.58f; cb *= 0.32f; }
                ao = 0.68f + 0.32f * crinkle;
                rough = 0.20f + 0.24f * (1.0f - crinkle) + 0.20f * tape;
                metal = 0.95f - 0.25f * tape;
                h = 0.18f + 0.72f * crinkle - 0.12f * tape;
                break;
            }
            case SIM_TILE_SOLAR_CELL: {
                /* Deep sapphire-indigo monocrystalline silicon solar cells + silver busbars */
                float gu = fmodf(u * 8.0f, 1.0f);
                float gv = fmodf(v * 12.0f, 1.0f);
                float frame = (gu < 0.055f || gu > 0.945f || gv < 0.065f || gv > 0.935f) ? 1.0f : 0.0f;
                float fine_bus = (fabsf(fmodf(u * 32.0f, 1.0f) - 0.5f) < 0.06f) ? 1.0f : 0.0f;
                float cell_var = 0.88f + 0.22f * sim_hash3f((int32_t)(u * 8.0f), (int32_t)(v * 12.0f), 7, 91U);
                cr = 0.032f * cell_var;
                cg = 0.078f * cell_var;
                cb = 0.245f * cell_var;
                if (fine_bus > 0.5f) { cr = sim_lerpf(cr, 0.42f, 0.45f); cg = sim_lerpf(cg, 0.48f, 0.45f); cb = sim_lerpf(cb, 0.58f, 0.45f); }
                if (frame > 0.5f)    { cr = 0.58f; cg = 0.62f; cb = 0.68f; }
                rough = (frame > 0.5f) ? 0.34f : 0.14f;
                metal = (frame > 0.5f) ? 0.78f : 0.52f;
                ao    = (frame > 0.5f) ? 0.88f : 1.0f;
                h     = (frame > 0.5f) ? 0.62f : (0.48f + 0.04f * fine_bus);
                break;
            }
            case SIM_TILE_HEAT_SHIELD: {
                /* Phenolic-carbon ablative TPS tiles (Orion/Apollo heat shield bronze-charcoal) */
                float gu = fmodf(u * 10.0f, 1.0f);
                float gv = fmodf(v * 6.0f, 1.0f);
                float seam = (gu < 0.04f || gv < 0.045f) ? 1.0f : 0.0f;
                float tile_v = 0.86f + 0.24f * sim_hash3f((int32_t)(u * 10.0f), (int32_t)(v * 6.0f), 3, 47U);
                float base = (0.24f + 0.08f * n_lo + 0.04f * n_hi) * tile_v;
                cr = base * 1.18f;
                cg = base * 0.78f;
                cb = base * 0.50f;
                if (seam > 0.5f) { cr *= 0.42f; cg *= 0.42f; cb *= 0.42f; }
                ao = (seam > 0.5f) ? 0.58f : 0.96f;
                rough = 0.80f;
                metal = 0.08f;
                h = (seam > 0.5f) ? 0.34f : (0.52f + 0.10f * n_hi);
                break;
            }
            case SIM_TILE_CRYO_TANK:
            default: {
                float eq = (fabsf(v - 0.5f) < 0.025f) ? 1.0f : 0.0f;
                float mer = (fabsf(fmodf(u * 8.0f, 1.0f) - 0.5f) > 0.475f) ? 1.0f : 0.0f;
                float seam = (eq > 0.5f || mer > 0.5f) ? 1.0f : 0.0f;
                float tone = 0.88f + 0.04f * n_lo - 0.14f * seam;
                cr = tone; cg = tone * 1.01f; cb = tone * 1.03f;
                ao = 1.0f - 0.30f * seam;
                rough = 0.22f + 0.15f * seam;
                metal = 0.45f;
                h = 0.50f - 0.22f * seam;
                break;
            }
            }

            hbuf[(size_t)y * T + x] = h;

            size_t out_off = ((size_t)(oy + y) * stride + (ox + x)) * 4;
            atlas->albedo[out_off + 0] = sim_f2u8(cr);
            atlas->albedo[out_off + 1] = sim_f2u8(cg);
            atlas->albedo[out_off + 2] = sim_f2u8(cb);
            atlas->albedo[out_off + 3] = sim_f2u8(ca);

            atlas->orm[out_off + 0] = sim_f2u8(ao);
            atlas->orm[out_off + 1] = sim_f2u8(rough);
            atlas->orm[out_off + 2] = sim_f2u8(metal);
            atlas->orm[out_off + 3] = sim_f2u8(heat);
        }
    }

    /* Bake tangent-space normal map from tile heightfield via Sobel */
    const float n_strength = 3.2f;
    for (uint32_t y = 0; y < T; ++y) {
        uint32_t ym = (y + T - 1) % T;
        uint32_t yp = (y + 1) % T;
        for (uint32_t x = 0; x < T; ++x) {
            uint32_t xm = (x + T - 1) % T;
            uint32_t xp = (x + 1) % T;
            float gx = (hbuf[(size_t)ym * T + xp] + 2.0f * hbuf[(size_t)y * T + xp] + hbuf[(size_t)yp * T + xp]) -
                       (hbuf[(size_t)ym * T + xm] + 2.0f * hbuf[(size_t)y * T + xm] + hbuf[(size_t)yp * T + xm]);
            float gy = (hbuf[(size_t)yp * T + xm] + 2.0f * hbuf[(size_t)yp * T + x ] + hbuf[(size_t)yp * T + xp]) -
                       (hbuf[(size_t)ym * T + xm] + 2.0f * hbuf[(size_t)ym * T + x ] + hbuf[(size_t)ym * T + xp]);

            float nx = -gx * n_strength;
            float ny = -gy * n_strength;
            float nz = 1.0f;
            float inv = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz);

            size_t out_off = ((size_t)(oy + y) * stride + (ox + x)) * 4;
            atlas->normal[out_off + 0] = sim_f2u8(nx * inv * 0.5f + 0.5f);
            atlas->normal[out_off + 1] = sim_f2u8(ny * inv * 0.5f + 0.5f);
            atlas->normal[out_off + 2] = sim_f2u8(nz * inv * 0.5f + 0.5f);
            atlas->normal[out_off + 3] = 255U;
        }
    }

    free(hbuf);
}

static inline bool sim_craft_generate_atlas(SimCraftAtlas *out) {
    memset(out, 0, sizeof(*out));
    const uint32_t sz = SIM_CRAFT_ATLAS_SIZE;
    size_t bytes = (size_t)sz * (size_t)sz * 4;
    out->albedo = (uint8_t *)malloc(bytes);
    out->normal = (uint8_t *)malloc(bytes);
    out->orm    = (uint8_t *)malloc(bytes);
    if (!out->albedo || !out->normal || !out->orm) {
        sim_craft_atlas_free(out);
        return false;
    }
    out->size = sz;
    for (int t = 0; t < 16; ++t) {
        sim_craft_bake_tile(out, (SimCraftTileId)t);
    }
    return true;
}

/* ============================================================================
 * High-Detail PBR Geometry Builders (Frustum, Parabolic Nozzle, Strut, GridFin)
 * ============================================================================ */

static inline void sim_craft_add_frustum(SimCraftMesh *m, float cx, float y0, float cz,
                                         float r_bot, float r_top, float h,
                                         uint32_t segs, SimCraftTileId tile,
                                         bool cap_top, bool cap_bot) {
    uint32_t est_v = (segs + 1) * 2 + (cap_top ? (segs + 2) : 0) + (cap_bot ? (segs + 2) : 0);
    uint32_t est_i = segs * 6 + (cap_top ? segs * 3 : 0) + (cap_bot ? segs * 3 : 0);
    if (!sim_craft_mesh_reserve(m, est_v, est_i)) return;

    float dr = r_bot - r_top;
    float nlen = sqrtf(h * h + dr * dr);
    float ny_s = (nlen > 1e-5f) ? (dr / nlen) : 0.0f;
    float nr_s = (nlen > 1e-5f) ? (h / nlen) : 1.0f;

    uint32_t base = m->vertex_count;
    for (uint32_t i = 0; i <= segs; ++i) {
        float u_loc = (float)i / (float)segs;
        double a = 2.0 * SIM_PI * (double)u_loc;
        float sa = (float)sin(a);
        float ca = (float)cos(a);

        float u0, v0, u1, v1;
        sim_craft_tile_uv(tile, u_loc, 0.0f, &u0, &v0);
        sim_craft_tile_uv(tile, u_loc, 1.0f, &u1, &v1);

        SimCraftVertex *vb = &m->vertices[m->vertex_count++];
        vb->pos[0] = cx + r_bot * sa; vb->pos[1] = y0; vb->pos[2] = cz + r_bot * ca;
        vb->normal[0] = nr_s * sa; vb->normal[1] = ny_s; vb->normal[2] = nr_s * ca;
        vb->tangent[0] = ca; vb->tangent[1] = 0.0f; vb->tangent[2] = -sa; vb->tangent[3] = 1.0f;
        vb->uv[0] = u0; vb->uv[1] = v0;

        SimCraftVertex *vt = &m->vertices[m->vertex_count++];
        vt->pos[0] = cx + r_top * sa; vt->pos[1] = y0 + h; vt->pos[2] = cz + r_top * ca;
        vt->normal[0] = nr_s * sa; vt->normal[1] = ny_s; vt->normal[2] = nr_s * ca;
        vt->tangent[0] = ca; vt->tangent[1] = 0.0f; vt->tangent[2] = -sa; vt->tangent[3] = 1.0f;
        vt->uv[0] = u1; vt->uv[1] = v1;
    }

    for (uint32_t i = 0; i < segs; ++i) {
        uint32_t b0 = base + i * 2;
        uint32_t t0 = b0 + 1;
        uint32_t b1 = b0 + 2;
        uint32_t t1 = b0 + 3;
        m->indices[m->index_count++] = b0; m->indices[m->index_count++] = b1; m->indices[m->index_count++] = t1;
        m->indices[m->index_count++] = b0; m->indices[m->index_count++] = t1; m->indices[m->index_count++] = t0;
    }

    if (cap_top && r_top > 0.015f) {
        uint32_t c_idx = m->vertex_count;
        float cu, cv;
        sim_craft_tile_uv(tile, 0.5f, 0.5f, &cu, &cv);
        SimCraftVertex *vc = &m->vertices[m->vertex_count++];
        vc->pos[0] = cx; vc->pos[1] = y0 + h; vc->pos[2] = cz;
        vc->normal[0] = 0.0f; vc->normal[1] = 1.0f; vc->normal[2] = 0.0f;
        vc->tangent[0] = 1.0f; vc->tangent[1] = 0.0f; vc->tangent[2] = 0.0f; vc->tangent[3] = 1.0f;
        vc->uv[0] = cu; vc->uv[1] = cv;

        uint32_t rim = m->vertex_count;
        for (uint32_t i = 0; i <= segs; ++i) {
            double a = 2.0 * SIM_PI * (double)i / (double)segs;
            float sa = (float)sin(a), ca = (float)cos(a);
            float ru, rv;
            sim_craft_tile_uv(tile, 0.5f + 0.45f * sa, 0.5f + 0.45f * ca, &ru, &rv);
            SimCraftVertex *vr = &m->vertices[m->vertex_count++];
            vr->pos[0] = cx + r_top * sa; vr->pos[1] = y0 + h; vr->pos[2] = cz + r_top * ca;
            vr->normal[0] = 0.0f; vr->normal[1] = 1.0f; vr->normal[2] = 0.0f;
            vr->tangent[0] = 1.0f; vr->tangent[1] = 0.0f; vr->tangent[2] = 0.0f; vr->tangent[3] = 1.0f;
            vr->uv[0] = ru; vr->uv[1] = rv;
        }
        for (uint32_t i = 0; i < segs; ++i) {
            m->indices[m->index_count++] = c_idx;
            m->indices[m->index_count++] = rim + i;
            m->indices[m->index_count++] = rim + i + 1;
        }
    }

    if (cap_bot && r_bot > 0.015f) {
        uint32_t c_idx = m->vertex_count;
        float cu, cv;
        sim_craft_tile_uv(tile, 0.5f, 0.5f, &cu, &cv);
        SimCraftVertex *vc = &m->vertices[m->vertex_count++];
        vc->pos[0] = cx; vc->pos[1] = y0; vc->pos[2] = cz;
        vc->normal[0] = 0.0f; vc->normal[1] = -1.0f; vc->normal[2] = 0.0f;
        vc->tangent[0] = 1.0f; vc->tangent[1] = 0.0f; vc->tangent[2] = 0.0f; vc->tangent[3] = 1.0f;
        vc->uv[0] = cu; vc->uv[1] = cv;

        uint32_t rim = m->vertex_count;
        for (uint32_t i = 0; i <= segs; ++i) {
            double a = 2.0 * SIM_PI * (double)i / (double)segs;
            float sa = (float)sin(a), ca = (float)cos(a);
            float ru, rv;
            sim_craft_tile_uv(tile, 0.5f + 0.45f * sa, 0.5f + 0.45f * ca, &ru, &rv);
            SimCraftVertex *vr = &m->vertices[m->vertex_count++];
            vr->pos[0] = cx + r_bot * sa; vr->pos[1] = y0; vr->pos[2] = cz + r_bot * ca;
            vr->normal[0] = 0.0f; vr->normal[1] = -1.0f; vr->normal[2] = 0.0f;
            vr->tangent[0] = 1.0f; vr->tangent[1] = 0.0f; vr->tangent[2] = 0.0f; vr->tangent[3] = 1.0f;
            vr->uv[0] = ru; vr->uv[1] = rv;
        }
        for (uint32_t i = 0; i < segs; ++i) {
            m->indices[m->index_count++] = c_idx;
            m->indices[m->index_count++] = rim + i + 1;
            m->indices[m->index_count++] = rim + i;
        }
    }
}

/* Marks vertices [start_v..end) for world-space textureGrad tiling in vessel.frag (tangent.w = -2.0) */
static inline void sim_craft_mark_world_tiled(SimCraftMesh *m, uint32_t start_v, SimCraftTileId tile) {
    float cu, cv;
    sim_craft_tile_uv(tile, 0.5f, 0.5f, &cu, &cv);
    for (uint32_t i = start_v; i < m->vertex_count; ++i) {
        m->vertices[i].tangent[3] = -2.0f;
        m->vertices[i].uv[0] = cu;
        m->vertices[i].uv[1] = cv;
    }
}

static inline void sim_craft_rot_xy(float *x, float *y, float *z,
                                    float cp, float sp, float cy, float sy) {
    /* Pitch around +X, then yaw around +Z */
    float y1 = (*y) * cp - (*z) * sp;
    float z1 = (*y) * sp + (*z) * cp;
    float x2 = (*x) * cy - y1 * sy;
    float y2 = (*x) * sy + y1 * cy;
    *x = x2; *y = y2; *z = z1;
}

/* Encodes active stage nozzle flag into tangent.w (>= 2.0) so ONLY active stage nozzles glow */
static inline void sim_craft_tag_stage_nozzle(SimCraftMesh *m, uint32_t start_v,
                                              int32_t stage_idx, bool heat_active) {
    float tag = heat_active ? (2.0f + (float)stage_idx) : 1.0f;
    for (uint32_t i = start_v; i < m->vertex_count; ++i) {
        m->vertices[i].tangent[3] = tag;
    }
}

/* High-Detail 7-Ring Rao Parabolic Nozzle Bell + 3 Raised Regenerative Cooling Stiffener Bands */
static inline void sim_craft_add_parabolic_nozzle_tvc(SimCraftMesh *m, float cx, float y_exit, float cz,
                                                      float r_exit, float h_bell, uint32_t segs,
                                                      float gimbal_pitch_rad, float gimbal_yaw_rad) {
    const uint32_t rings = 7U;
    const float prof_t[8] = { 0.00f, 0.08f, 0.22f, 0.40f, 0.58f, 0.74f, 0.88f, 1.00f };
    const float prof_r[8] = { 1.00f, 0.96f, 0.86f, 0.71f, 0.54f, 0.39f, 0.33f, 0.48f };

    if (!sim_craft_mesh_reserve(m, 2U * (rings + 1U) * (segs + 1U) + 3U * (segs + 1U) * 4U,
                                2U * rings * segs * 6U + 3U * segs * 18U)) return;

    bool do_rot = (fabsf(gimbal_pitch_rad) > 1.0e-4f || fabsf(gimbal_yaw_rad) > 1.0e-4f);
    float cp = cosf(gimbal_pitch_rad), sp = sinf(gimbal_pitch_rad);
    float cy = cosf(gimbal_yaw_rad),   sy = sinf(gimbal_yaw_rad);
    float y_piv = y_exit + h_bell * 0.86f;

    for (int side = 0; side < 2; ++side) {
        bool inner = (side == 1);
        float r_scale = inner ? 0.925f : 1.0f;
        float n_sign = inner ? -1.0f : 1.0f;
        uint32_t base = m->vertex_count;

        for (uint32_t ry = 0; ry <= rings; ++ry) {
            float y = y_exit + prof_t[ry] * h_bell;
            float r = r_exit * prof_r[ry] * r_scale;

            uint32_t rp = (ry < rings) ? (ry + 1U) : ry;
            uint32_t rm = (ry > 0U) ? (ry - 1U) : 0U;
            float dr = r_exit * (prof_r[rp] - prof_r[rm]);
            float dy = (prof_t[rp] - prof_t[rm]) * h_bell;
            float nl = sqrtf(dr * dr + dy * dy + 1e-10f);
            float nr = (dy / nl) * n_sign;
            float ny = (-dr / nl) * n_sign;

            for (uint32_t ix = 0; ix <= segs; ++ix) {
                float ul = (float)ix / (float)segs;
                double a = 2.0 * SIM_PI * (double)ul;
                float sa = (float)sin(a), ca = (float)cos(a);
                float tu, tv;
                sim_craft_tile_uv(SIM_TILE_NOZZLE, ul, prof_t[ry], &tu, &tv);

                float lx = r * sa, ly = y - y_piv, lz = r * ca;
                float nx = nr * sa, nyy = ny, nz = nr * ca;
                float tx = ca, ty = 0.0f, tz = -sa;
                if (do_rot) {
                    sim_craft_rot_xy(&lx, &ly, &lz, cp, sp, cy, sy);
                    sim_craft_rot_xy(&nx, &nyy, &nz, cp, sp, cy, sy);
                    sim_craft_rot_xy(&tx, &ty, &tz, cp, sp, cy, sy);
                }

                SimCraftVertex *v = &m->vertices[m->vertex_count++];
                v->pos[0] = cx + lx; v->pos[1] = y_piv + ly; v->pos[2] = cz + lz;
                v->normal[0] = nx; v->normal[1] = nyy; v->normal[2] = nz;
                v->tangent[0] = tx; v->tangent[1] = ty; v->tangent[2] = tz; v->tangent[3] = 1.0f;
                v->uv[0] = tu; v->uv[1] = tv;
            }
        }

        for (uint32_t ry = 0; ry < rings; ++ry) {
            for (uint32_t ix = 0; ix < segs; ++ix) {
                uint32_t v00 = base + ry * (segs + 1U) + ix;
                uint32_t v10 = base + (ry + 1U) * (segs + 1U) + ix;
                uint32_t v01 = v00 + 1U;
                uint32_t v11 = v10 + 1U;
                if (!inner) {
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v01; m->indices[m->index_count++] = v11;
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v11; m->indices[m->index_count++] = v10;
                } else {
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v11; m->indices[m->index_count++] = v01;
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v10; m->indices[m->index_count++] = v11;
                }
            }
        }
    }

    /* 3 Raised Circumferential Regenerative-Cooling Stiffener Bands (F-1 / J-2 / Merlin style!) */
    static const float band_t[3] = { 0.04f, 0.34f, 0.62f };
    static const float band_r[3] = { 0.99f, 0.76f, 0.50f };
    float bw = h_bell * 0.036f;
    float bt = fmaxf(r_exit * 0.055f, 0.022f);
    for (int b = 0; b < 3; ++b) {
        float y0 = y_exit + band_t[b] * h_bell - bw * 0.5f;
        float y1 = y0 + bw;
        float rb = r_exit * band_r[b] + bt;
        uint32_t bb = m->vertex_count;
        for (uint32_t ix = 0; ix <= segs; ++ix) {
            float ul = (float)ix / (float)segs;
            double a = 2.0 * SIM_PI * (double)ul;
            float sa = (float)sin(a), ca = (float)cos(a);
            float tu, tv;
            sim_craft_tile_uv(SIM_TILE_STEEL, ul, 0.5f, &tu, &tv);
            for (int k = 0; k < 2; ++k) {
                float lx = rb * sa, ly = ((k == 0) ? y0 : y1) - y_piv, lz = rb * ca;
                float nx = sa, nyy = 0.0f, nz = ca;
                float tx = ca, ty = 0.0f, tz = -sa;
                if (do_rot) {
                    sim_craft_rot_xy(&lx, &ly, &lz, cp, sp, cy, sy);
                    sim_craft_rot_xy(&nx, &nyy, &nz, cp, sp, cy, sy);
                    sim_craft_rot_xy(&tx, &ty, &tz, cp, sp, cy, sy);
                }
                SimCraftVertex *v = &m->vertices[m->vertex_count++];
                v->pos[0] = cx + lx; v->pos[1] = y_piv + ly; v->pos[2] = cz + lz;
                v->normal[0] = nx; v->normal[1] = nyy; v->normal[2] = nz;
                v->tangent[0] = tx; v->tangent[1] = ty; v->tangent[2] = tz; v->tangent[3] = 1.0f;
                v->uv[0] = tu; v->uv[1] = tv;
            }
        }
        for (uint32_t ix = 0; ix < segs; ++ix) {
            uint32_t p0 = bb + ix * 2U;
            m->indices[m->index_count++] = p0; m->indices[m->index_count++] = p0 + 2U; m->indices[m->index_count++] = p0 + 3U;
            m->indices[m->index_count++] = p0; m->indices[m->index_count++] = p0 + 3U; m->indices[m->index_count++] = p0 + 1U;
        }
    }
}

static inline void sim_craft_add_parabolic_nozzle(SimCraftMesh *m, float cx, float y_exit, float cz,
                                                  float r_exit, float h_bell, uint32_t segs) {
    sim_craft_add_parabolic_nozzle_tvc(m, cx, y_exit, cz, r_exit, h_bell, segs, 0.0f, 0.0f);
}

static inline void sim_craft_add_box(SimCraftMesh *m, float cx, float cy, float cz,
                                     float sx, float sy, float sz, SimCraftTileId tile) {
    if (!sim_craft_mesh_reserve(m, 24, 36)) return;
    static const float fn[6][3] = {
        { 1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}
    };
    static const float ft[6][3] = {
        {0, 0, -1}, {0, 0, 1}, {1, 0, 0}, {1, 0, 0}, {1, 0, 0}, {-1, 0, 0}
    };
    static const float fv[6][4][3] = {
        {{ 0.5f,-0.5f, 0.5f},{ 0.5f,-0.5f,-0.5f},{ 0.5f, 0.5f,-0.5f},{ 0.5f, 0.5f, 0.5f}},
        {{-0.5f,-0.5f,-0.5f},{-0.5f,-0.5f, 0.5f},{-0.5f, 0.5f, 0.5f},{-0.5f, 0.5f,-0.5f}},
        {{-0.5f, 0.5f, 0.5f},{ 0.5f, 0.5f, 0.5f},{ 0.5f, 0.5f,-0.5f},{-0.5f, 0.5f,-0.5f}},
        {{-0.5f,-0.5f,-0.5f},{ 0.5f,-0.5f,-0.5f},{ 0.5f,-0.5f, 0.5f},{-0.5f,-0.5f, 0.5f}},
        {{-0.5f,-0.5f, 0.5f},{ 0.5f,-0.5f, 0.5f},{ 0.5f, 0.5f, 0.5f},{-0.5f, 0.5f, 0.5f}},
        {{ 0.5f,-0.5f,-0.5f},{-0.5f,-0.5f,-0.5f},{-0.5f, 0.5f,-0.5f},{ 0.5f, 0.5f,-0.5f}}
    };
    static const float fuv[4][2] = { {0,0}, {1,0}, {1,1}, {0,1} };

    for (int f = 0; f < 6; ++f) {
        uint32_t base = m->vertex_count;
        for (int k = 0; k < 4; ++k) {
            float tu, tv;
            sim_craft_tile_uv(tile, fuv[k][0], fuv[k][1], &tu, &tv);
            SimCraftVertex *v = &m->vertices[m->vertex_count++];
            v->pos[0] = cx + fv[f][k][0] * sx;
            v->pos[1] = cy + fv[f][k][1] * sy;
            v->pos[2] = cz + fv[f][k][2] * sz;
            v->normal[0] = fn[f][0]; v->normal[1] = fn[f][1]; v->normal[2] = fn[f][2];
            v->tangent[0] = ft[f][0]; v->tangent[1] = ft[f][1]; v->tangent[2] = ft[f][2]; v->tangent[3] = 1.0f;
            v->uv[0] = tu; v->uv[1] = tv;
        }
        m->indices[m->index_count++] = base + 0; m->indices[m->index_count++] = base + 1; m->indices[m->index_count++] = base + 2;
        m->indices[m->index_count++] = base + 0; m->indices[m->index_count++] = base + 2; m->indices[m->index_count++] = base + 3;
    }
}

/* Oriented 3D square/hex strut connecting p0 -> p1 (for truss towers, legs & pipes) */
static inline void sim_craft_add_strut(SimCraftMesh *m, Vec3f p0, Vec3f p1, float radius,
                                       uint32_t segs, SimCraftTileId tile) {
    Vec3d a = vec3d_make(p0.x, p0.y, p0.z);
    Vec3d b = vec3d_make(p1.x, p1.y, p1.z);
    Vec3d d = vec3d_sub(b, a);
    double len = vec3d_len(d);
    if (len < 1.0e-4) return;
    Vec3d ax = vec3d_scale(d, 1.0 / len);
    Vec3d up = (fabs(ax.y) < 0.9) ? vec3d_make(0.0, 1.0, 0.0) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d r0 = vec3d_norm(vec3d_cross(up, ax));
    Vec3d r1 = vec3d_cross(ax, r0);

    if (!sim_craft_mesh_reserve(m, (segs + 1) * 2, segs * 6)) return;
    uint32_t base = m->vertex_count;

    for (uint32_t i = 0; i <= segs; ++i) {
        float ul = (float)i / (float)segs;
        double ang = 2.0 * SIM_PI * (double)ul;
        double ca = cos(ang), sa = sin(ang);
        Vec3d n = vec3d_add(vec3d_scale(r0, ca), vec3d_scale(r1, sa));
        Vec3d tan_v = vec3d_add(vec3d_scale(r0, -sa), vec3d_scale(r1, ca));

        float u0, v0, u1, v1;
        sim_craft_tile_uv(tile, ul, 0.0f, &u0, &v0);
        sim_craft_tile_uv(tile, ul, 1.0f, &u1, &v1);

        SimCraftVertex *va = &m->vertices[m->vertex_count++];
        va->pos[0] = (float)(a.x + n.x * radius);
        va->pos[1] = (float)(a.y + n.y * radius);
        va->pos[2] = (float)(a.z + n.z * radius);
        va->normal[0] = (float)n.x; va->normal[1] = (float)n.y; va->normal[2] = (float)n.z;
        va->tangent[0] = (float)tan_v.x; va->tangent[1] = (float)tan_v.y; va->tangent[2] = (float)tan_v.z; va->tangent[3] = 1.0f;
        va->uv[0] = u0; va->uv[1] = v0;

        SimCraftVertex *vb = &m->vertices[m->vertex_count++];
        vb->pos[0] = (float)(b.x + n.x * radius);
        vb->pos[1] = (float)(b.y + n.y * radius);
        vb->pos[2] = (float)(b.z + n.z * radius);
        vb->normal[0] = (float)n.x; vb->normal[1] = (float)n.y; vb->normal[2] = (float)n.z;
        vb->tangent[0] = (float)tan_v.x; vb->tangent[1] = (float)tan_v.y; vb->tangent[2] = (float)tan_v.z; vb->tangent[3] = 1.0f;
        vb->uv[0] = u1; vb->uv[1] = v1;
    }

    for (uint32_t i = 0; i < segs; ++i) {
        uint32_t b0 = base + i * 2;
        uint32_t t0 = b0 + 1;
        uint32_t b1 = b0 + 2;
        uint32_t t1 = b0 + 3;
        m->indices[m->index_count++] = b0; m->indices[m->index_count++] = t1; m->indices[m->index_count++] = b1;
        m->indices[m->index_count++] = b0; m->indices[m->index_count++] = t0; m->indices[m->index_count++] = t1;
    }
}

static inline void sim_craft_add_sphere(SimCraftMesh *m, float cx, float cy, float cz,
                                        float radius, uint32_t stacks, uint32_t slices,
                                        SimCraftTileId tile) {
    if (!sim_craft_mesh_reserve(m, (stacks + 1) * (slices + 1), stacks * slices * 6)) return;
    uint32_t base = m->vertex_count;
    for (uint32_t iy = 0; iy <= stacks; ++iy) {
        float vl = (float)iy / (float)stacks;
        double th = SIM_PI * (double)vl;
        float st = (float)sin(th), ct = (float)cos(th);
        for (uint32_t ix = 0; ix <= slices; ++ix) {
            float ul = (float)ix / (float)slices;
            double ph = 2.0 * SIM_PI * (double)ul;
            float sp = (float)sin(ph), cp = (float)cos(ph);
            float nx = st * sp, ny = ct, nz = st * cp;
            float tu, tv;
            sim_craft_tile_uv(tile, ul, vl, &tu, &tv);

            SimCraftVertex *v = &m->vertices[m->vertex_count++];
            v->pos[0] = cx + nx * radius; v->pos[1] = cy + ny * radius; v->pos[2] = cz + nz * radius;
            v->normal[0] = nx; v->normal[1] = ny; v->normal[2] = nz;
            v->tangent[0] = cp; v->tangent[1] = 0.0f; v->tangent[2] = -sp; v->tangent[3] = 1.0f;
            v->uv[0] = tu; v->uv[1] = tv;
        }
    }
    for (uint32_t iy = 0; iy < stacks; ++iy) {
        for (uint32_t ix = 0; ix < slices; ++ix) {
            uint32_t v00 = base + iy * (slices + 1) + ix;
            uint32_t v10 = base + (iy + 1) * (slices + 1) + ix;
            m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v10; m->indices[m->index_count++] = v10 + 1;
            m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v10 + 1; m->indices[m->index_count++] = v00 + 1;
        }
    }
}

/* Ultra-Detailed Titanium Waffle Grid Fin (Falcon 9 / SuperHeavy style w/ hydraulic actuator pod) */
static inline void sim_craft_add_gridfin(SimCraftMesh *m, float hull_r, float y_center, int quad_idx) {
    float span  = hull_r * 0.86f;
    float width = hull_r * 0.60f;
    float depth = 0.26f;
    float bar   = 0.052f;

    bool along_x = (quad_idx % 2 == 0);
    float sgn = (quad_idx < 2) ? 1.0f : -1.0f;
    float r_mid = hull_r + span * 0.5f + 0.16f;

    /* Sloped aerodynamic hydraulic actuator fairing pod + titanium shaft */
    float hx = along_x ? sgn * (hull_r + 0.06f) : 0.0f;
    float hz = along_x ? 0.0f : sgn * (hull_r + 0.06f);
    sim_craft_add_box(m, hx, y_center - 0.12f, hz,
                      along_x ? 0.34f : 0.44f, 0.88f, along_x ? 0.44f : 0.34f, SIM_TILE_INTERSTAGE);
    sim_craft_add_box(m, hx, y_center, hz,
                      along_x ? 0.42f : 0.24f, 0.24f, along_x ? 0.24f : 0.42f, SIM_TILE_STEEL);

    /* Outer waffle frame + 4x4 internal titanium lattice blades */
    for (int i = 0; i < 5; ++i) {
        float t = -0.5f + (float)i / 4.0f;
        float cx = along_x ? sgn * r_mid : t * width;
        float cz = along_x ? t * width : sgn * r_mid;
        float sx = along_x ? span : bar;
        float sz = along_x ? bar : span;
        sim_craft_add_box(m, cx, y_center, cz, sx, depth, sz, SIM_TILE_INTERSTAGE);
    }
    for (int j = 0; j < 5; ++j) {
        float t = (float)j / 4.0f;
        float r_pos = hull_r + 0.16f + t * span;
        float cx = along_x ? sgn * r_pos : 0.0f;
        float cz = along_x ? 0.0f : sgn * r_pos;
        float sx = along_x ? bar : width;
        float sz = along_x ? width : bar;
        sim_craft_add_box(m, cx, y_center, cz, sx, depth, sz, SIM_TILE_STEEL);
    }
}

/* Multi-Segment Bent Cryogenic Pipe Path with Spherical Elbow Couplings */
static inline void sim_craft_add_pipe_path(SimCraftMesh *m, const Vec3f *pts, int count,
                                           float radius, uint32_t segs, SimCraftTileId pipe_tile,
                                           SimCraftTileId elbow_tile) {
    if (!pts || count < 2) return;
    for (int i = 0; i + 1 < count; ++i) {
        sim_craft_add_strut(m, pts[i], pts[i + 1], radius, segs, pipe_tile);
        if (i > 0) {
            sim_craft_add_sphere(m, pts[i].x, pts[i].y, pts[i].z, radius * 1.28f, 4, 6, elbow_tile);
        }
    }
}

/* Segmented Circumferential Pressurized Propellant Manifold Torus Ring around Chamber / Nozzle Bell */
static inline void sim_craft_add_manifold_ring(SimCraftMesh *m, float cx, float cy, float cz,
                                               float ring_r, float tube_r, int segs,
                                               SimCraftTileId tile) {
    for (int i = 0; i < segs; ++i) {
        double a0 = 2.0 * SIM_PI * (double)i / (double)segs;
        double a1 = 2.0 * SIM_PI * (double)(i + 1) / (double)segs;
        Vec3f p0 = { cx + ring_r * (float)cos(a0), cy, cz + ring_r * (float)sin(a0) };
        Vec3f p1 = { cx + ring_r * (float)cos(a1), cy, cz + ring_r * (float)sin(a1) };
        sim_craft_add_strut(m, p0, p1, tube_r, 5, tile);
    }
}

/* ULTRA-DETAILED Rocket Engine Plumbing (Merlin / Raptor / RS-25 / F-1 / RD-180 Engineering Fidelity) */
static inline void sim_craft_add_engine_plumbing(SimCraftMesh *m, float cx, float y_exit, float cz,
                                                 float r_bell, float h_bell, float r_bulk,
                                                 bool is_vacuum, bool add_copv) {
    float y_throat = y_exit + h_bell * 0.80f;
    float y_mid    = y_exit + h_bell * 0.42f;
    float y_top    = y_exit + h_bell * 1.04f;
    float r_th     = r_bell * 0.42f;
    float r_mid_b  = r_bell * 0.72f;
    float pr_main  = sim_clampf(r_bell * 0.082f, 0.030f, 0.125f);
    float pr_sub   = pr_main * 0.64f;

    /* 1. Stepped Combustion Chamber Barrel + Injector Powerhead Dome + Gimbal Mount Collar */
    sim_craft_add_frustum(m, cx, y_throat, cz, r_th * 1.18f, r_th * 1.32f, h_bell * 0.22f, 14, SIM_TILE_STEEL, true, true);
    sim_craft_add_frustum(m, cx, y_throat + h_bell * 0.18f, cz, r_th * 1.44f, r_th * 1.44f, h_bell * 0.06f, 14, SIM_TILE_INTERSTAGE, true, true);

    /* 2. Circumferential Regenerative-Cooling Manifold Torus Rings (Upper Chamber + Mid-Bell Collector!) */
    sim_craft_add_manifold_ring(m, cx, y_throat + h_bell * 0.05f, cz, r_th * 1.26f, pr_main * 0.88f, 10, SIM_TILE_STEEL);
    sim_craft_add_manifold_ring(m, cx, y_mid,                     cz, r_mid_b + pr_sub * 0.85f, pr_sub * 0.92f, 12, SIM_TILE_STEEL);

    /* 3. Dual High-Pressure Turbopump Volute Housings (LOX TNA + Preburner, Fuel TNA + Volute) */
    float tp_r = sim_clampf(r_bell * 0.24f, 0.09f, 0.34f);
    float lox_x = cx - r_th * 1.15f - tp_r * 0.68f;
    float lox_z = cz + r_th * 0.45f;
    sim_craft_add_frustum(m, lox_x, y_throat - tp_r * 0.45f, lox_z, tp_r, tp_r * 0.86f, tp_r * 1.45f, 10, SIM_TILE_STEEL, true, true);
    sim_craft_add_frustum(m, lox_x, y_throat + tp_r * 0.90f, lox_z, tp_r * 0.72f, tp_r * 0.56f, tp_r * 0.65f, 8, SIM_TILE_INTERSTAGE, true, true);
    float fl_x = cx + r_th * 1.12f + tp_r * 0.58f;
    float fl_z = cz - r_th * 0.48f;
    sim_craft_add_frustum(m, fl_x, y_throat - tp_r * 0.35f, fl_z, tp_r * 0.92f, tp_r * 0.82f, tp_r * 1.28f, 10, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_sphere(m, fl_x, y_throat + tp_r * 0.32f, fl_z, tp_r * 0.78f, 5, 8, SIM_TILE_STEEL);

    /* 4. Multi-Bend Gas-Generator Exhaust Duct with Flared Scarf Outlet running down Bell! */
    Vec3f gg_pts[4] = {
        { lox_x, y_throat + tp_r * 0.35f, lox_z },
        { cx - r_bell * 0.86f, y_throat - h_bell * 0.14f, cz + r_bell * 0.34f },
        { cx - r_bell * (is_vacuum ? 0.96f : 1.06f), y_mid, cz + r_bell * 0.28f },
        { cx - r_bell * (is_vacuum ? 1.04f : 1.14f), y_exit + h_bell * (is_vacuum ? 0.16f : 0.03f), cz + r_bell * 0.22f }
    };
    sim_craft_add_pipe_path(m, gg_pts, 4, pr_main * 1.15f, 7, SIM_TILE_INTERSTAGE, SIM_TILE_STEEL);
    sim_craft_add_frustum(m, gg_pts[3].x, gg_pts[3].y - pr_main * 1.2f, gg_pts[3].z,
                          pr_main * 1.55f, pr_main * 1.15f, pr_main * 1.3f, 8, SIM_TILE_NOZZLE, false, false);

    /* 5. Multi-Bend Cryogenic Feed Piping Network (LOX Suction + Fuel Regen Downcomer + Crossover + Gold Flex!) */
    Vec3f lox_pts[4] = {
        { cx - fminf(r_bulk * 0.74f, r_bell * 1.05f), y_top, cz + r_th * 0.85f },
        { lox_x - tp_r * 0.35f, y_throat + tp_r * 0.85f, lox_z + tp_r * 0.25f },
        { lox_x, y_throat + tp_r * 0.15f, lox_z },
        { cx - r_th * 1.05f, y_throat + h_bell * 0.06f, cz + r_th * 0.25f }
    };
    sim_craft_add_pipe_path(m, lox_pts, 4, pr_main, 6, SIM_TILE_HULL_WHITE, SIM_TILE_STEEL);

    Vec3f fl_pts[5] = {
        { cx + fminf(r_bulk * 0.72f, r_bell * 1.02f), y_top, cz - r_th * 0.85f },
        { fl_x, y_throat + tp_r * 0.70f, fl_z },
        { cx + r_bell * 0.76f, y_throat - h_bell * 0.14f, cz - r_bell * 0.36f },
        { cx + r_mid_b + pr_main * 1.2f, y_mid + h_bell * 0.08f, cz - r_mid_b * 0.35f },
        { cx + r_mid_b + pr_sub * 0.85f, y_mid, cz }
    };
    sim_craft_add_pipe_path(m, fl_pts, 5, pr_main * 0.92f, 6, SIM_TILE_STEEL, SIM_TILE_ORANGE);

    Vec3f xo_pts[4] = {
        { lox_x, y_throat - tp_r * 0.15f, lox_z - tp_r * 0.55f },
        { cx - r_th * 0.75f, y_throat - h_bell * 0.08f, cz - r_th * 1.38f },
        { cx + r_th * 0.75f, y_throat - h_bell * 0.08f, cz - r_th * 1.38f },
        { fl_x, y_throat - tp_r * 0.15f, fl_z }
    };
    sim_craft_add_pipe_path(m, xo_pts, 4, pr_sub * 1.10f, 5, SIM_TILE_STEEL, SIM_TILE_INTERSTAGE);

    Vec3f au_pts[4] = {
        { cx + r_th * 0.45f, y_top, cz + fminf(r_bulk * 0.65f, r_bell * 0.88f) },
        { cx + r_th * 0.30f, y_throat + h_bell * 0.04f, cz + r_th * 1.48f },
        { cx - r_th * 0.45f, y_mid + h_bell * 0.14f, cz + r_mid_b * 0.85f },
        { cx, y_mid, cz + r_mid_b + pr_sub * 0.85f }
    };
    sim_craft_add_pipe_path(m, au_pts, 4, pr_sub * 0.78f, 5, SIM_TILE_ORANGE, SIM_TILE_STEEL);

    /* 6. Twin Hydraulic TVC Gimbal Actuators w/ Spherical Clevises */
    for (int k = 0; k < 2; ++k) {
        float ax = (k == 0) ? 1.0f : 0.0f;
        float az = (k == 0) ? 0.0f : 1.0f;
        Vec3f p_bulk = { cx + ax * fminf(r_bulk * 0.88f, r_bell * 1.18f), y_top, cz + az * fminf(r_bulk * 0.88f, r_bell * 1.18f) };
        Vec3f p_bell = { cx + ax * (r_bell * 0.64f), y_exit + h_bell * 0.56f, cz + az * (r_bell * 0.64f) };
        Vec3f p_mid  = { 0.46f * p_bulk.x + 0.54f * p_bell.x, 0.46f * p_bulk.y + 0.54f * p_bell.y, 0.46f * p_bulk.z + 0.54f * p_bell.z };
        float ar = sim_clampf(r_bell * 0.078f, 0.032f, 0.10f);
        sim_craft_add_strut(m, p_bulk, p_mid,  ar * 1.38f, 6, SIM_TILE_INTERSTAGE);
        sim_craft_add_strut(m, p_mid,  p_bell, ar * 0.78f, 6, SIM_TILE_STEEL);
        sim_craft_add_sphere(m, p_bell.x, p_bell.y, p_bell.z, ar * 1.45f, 4, 6, SIM_TILE_ORANGE);
    }

    /* 7. Helium COPV Pressurization Spheres + Valve Controller Box */
    if (add_copv && r_bulk > r_bell * 0.82f) {
        float cr = sim_clampf(r_bulk * 0.16f, 0.09f, 0.28f);
        float c_rad = fmaxf(r_bulk * 0.74f, r_th + cr * 1.15f);
        for (int c = 0; c < 2; ++c) {
            float sgn = (c == 0) ? 1.0f : -1.0f;
            sim_craft_add_sphere(m, cx + sgn * c_rad * 0.56f, y_top - cr * 0.42f, cz - c_rad * 0.70f,
                                 cr, 6, 10, SIM_TILE_GOLD_MLI);
        }
        sim_craft_add_box(m, cx, y_top - cr * 0.55f, cz + c_rad * 0.68f, cr * 1.4f, cr * 0.9f, cr * 0.8f, SIM_TILE_STEEL);
    }
}

/* Compact Per-Bell Plumbing for Dense Multi-Engine Clusters (Super Heavy 13x, Starship 6x, F9 9x, Saturn V 5x, Soyuz 4x) */
static inline void sim_craft_add_cluster_bell_plumbing(SimCraftMesh *m,
                                                       float cx_hub, float cz_hub,
                                                       float ex, float y_exit, float ez,
                                                       float r_bell, float h_bell,
                                                       bool add_actuator) {
    float dx = ex - cx_hub;
    float dz = ez - cz_hub;
    float dl = sqrtf(dx * dx + dz * dz + 1e-6f);
    float rx = (dl > 0.05f) ? (dx / dl) : 1.0f;
    float rz = (dl > 0.05f) ? (dz / dl) : 0.0f;
    float tx = -rz, tz = rx;

    float y_th  = y_exit + h_bell * 0.78f;
    float y_top = y_exit + h_bell * 1.04f;
    float pr    = sim_clampf(r_bell * 0.11f, 0.028f, 0.10f);

    Vec3f p_hub = { cx_hub + rx * fmaxf(dl - r_bell * 1.15f, 0.08f), y_top - pr * 1.2f, cz_hub + rz * fmaxf(dl - r_bell * 1.15f, 0.08f) };
    Vec3f p_elb = { ex - rx * (r_bell * 0.45f), y_th + h_bell * 0.10f, ez - rz * (r_bell * 0.45f) };
    Vec3f p_in  = { ex - rx * (r_bell * 0.34f), y_exit + h_bell * 0.56f, ez - rz * (r_bell * 0.34f) };
    Vec3f f_pts[3] = { p_hub, p_elb, p_in };
    sim_craft_add_pipe_path(m, f_pts, 3, pr, 5, SIM_TILE_STEEL, SIM_TILE_ORANGE);

    float tp_r = sim_clampf(r_bell * 0.25f, 0.06f, 0.24f);
    float tpx  = ex + tx * (r_bell * 0.58f);
    float tpz  = ez + tz * (r_bell * 0.58f);
    sim_craft_add_frustum(m, tpx, y_th - tp_r * 0.4f, tpz, tp_r, tp_r * 0.85f, tp_r * 1.35f, 8, SIM_TILE_INTERSTAGE, true, true);
    Vec3f bp0 = { tpx, y_th, tpz };
    Vec3f bp1 = { ex + tx * (r_bell * 0.88f), y_exit + h_bell * 0.34f, ez + tz * (r_bell * 0.88f) };
    sim_craft_add_strut(m, bp0, bp1, pr * 0.82f, 5, SIM_TILE_STEEL);

    if (add_actuator) {
        Vec3f a0 = { ex + rx * (r_bell * 0.85f), y_top, ez + rz * (r_bell * 0.85f) };
        Vec3f a1 = { ex + rx * (r_bell * 0.62f), y_exit + h_bell * 0.54f, ez + rz * (r_bell * 0.62f) };
        sim_craft_add_strut(m, a0, a1, pr * 0.88f, 5, SIM_TILE_ORANGE);
    }
}

static inline SimCraftTileId sim_craft_pick_part_tile(const SimPartSpec *p) {
    if (p->type == SIM_PART_CAPSULE)          return SIM_TILE_CAPSULE;
    if (p->type == SIM_PART_DECOUPLER)        return SIM_TILE_INTERSTAGE;
    if (p->type == SIM_PART_ENGINE)           return SIM_TILE_NOZZLE;
    if (p->type == SIM_PART_BOOSTER)          return SIM_TILE_BOOSTER;
    if (p->type == SIM_PART_FIN)              return SIM_TILE_INTERSTAGE;
    if (p->type == SIM_PART_PARACHUTE)        return SIM_TILE_TOWER_RED;
    if (p->type == SIM_PART_LANDING_LEG)      return SIM_TILE_STEEL;
    if (p->type == SIM_PART_SOLAR_PANEL)      return SIM_TILE_SOLAR_CELL;
    if (p->type == SIM_PART_HEAT_SHIELD)      return SIM_TILE_HEAT_SHIELD;
    if (p->type == SIM_PART_RADIAL_DECOUPLER) return SIM_TILE_STEEL;
    if (p->type == SIM_PART_DOCKING_PORT)     return SIM_TILE_STEEL;
    if (p->type == SIM_PART_SCIENCE_LAB)      return SIM_TILE_HULL_WHITE;
    if (p->type == SIM_PART_HAB_MODULE)       return SIM_TILE_ORANGE;
    if (p->type == SIM_PART_RTG)              return SIM_TILE_INTERSTAGE;
    if (p->type == SIM_PART_RCS_BLOCK)        return SIM_TILE_STEEL;
    if (p->color[0] > 0.65f && p->color[1] < 0.55f && p->color[2] < 0.30f) return SIM_TILE_ORANGE;
    if (p->color[0] < 0.28f && p->color[1] < 0.28f && p->color[2] < 0.30f) return SIM_TILE_INTERSTAGE;
    if (p->color[0] < 0.68f && p->color[1] < 0.70f && p->color[2] < 0.74f && p->color[0] > 0.45f) return SIM_TILE_STEEL;
    return SIM_TILE_HULL_WHITE;
}

/* Real 3D Surface Clearance Context for Parachute Cloth & Shroud Lines:
 * Queries EXACT planetary terrain elevation (hills, craters, slopes) + Earth concrete launchpad deck
 * at EVERY vertex so cloth drapes over real 3D ground and NEVER sinks underground! */
typedef struct {
    const SimSolarSystem *sys;
    const SimVessel      *v;
    const SimCelestialBody *b;
    Quatd inv_bq;
    bool  valid;
    bool  is_earth;
    Vec3d pad_dir_local;
} SimChuteGroundCtx;

static inline void sim_chute_ground_ctx_init(SimChuteGroundCtx *ctx,
                                             const SimSolarSystem *sys,
                                             const SimVessel *v) {
    memset(ctx, 0, sizeof(*ctx));
    if (!sys || !v || v->soi_body < 0 || v->soi_body >= SIM_BODY_COUNT) return;
    const SimCelestialBody *b = &sys->bodies[v->soi_body];
    if (!sim_body_is_solid(b->surface_type)) return;
    if (v->altitude_m > 160.0 && v->chute_state != SIM_CHUTE_COLLAPSING) return;
    ctx->sys    = sys;
    ctx->v      = v;
    ctx->b      = b;
    ctx->inv_bq = sim_quatd_conj(b->rot_quat);
    ctx->valid  = true;
    ctx->is_earth = (v->soi_body == SIM_BODY_EARTH);
    if (ctx->is_earth) {
        double cl = cos(SIM_EARTH_PAD_LAT_RAD);
        ctx->pad_dir_local = vec3d_make(cl * sin(SIM_EARTH_PAD_LON_RAD),
                                        sin(SIM_EARTH_PAD_LAT_RAD),
                                        cl * cos(SIM_EARTH_PAD_LON_RAD));
    }
}

/* Returns exact height (meters) of vessel-local point `p_loc` above the real 3D rendered surface
 * (hills, craters, water, OR Earth's raised +0.73 m concrete launchpad deck!). */
static inline float sim_chute_surface_clearance(const SimChuteGroundCtx *ctx,
                                                Vec3f p_loc, Vec3f g_up, float fallback_ground_d) {
    if (!ctx || !ctx->valid) {
        return (p_loc.x * g_up.x + p_loc.y * g_up.y + p_loc.z * g_up.z) - fallback_ground_d;
    }
    Vec3d p_rel = vec3d_add(ctx->v->rel_pos_m,
                            quatd_rotate_vec3(ctx->v->att, vec3d_make((double)p_loc.x, (double)p_loc.y, (double)p_loc.z)));
    double r_p = vec3d_len(p_rel);
    if (r_p < 100.0) return 0.0f;
    Vec3d u_loc = quatd_rotate_vec3(ctx->inv_bq, vec3d_scale(p_rel, 1.0 / r_p));
    double surf_h = sim_terrain_height_dir_m(ctx->v->soi_body, ctx->b->surface_type, ctx->b->radius_m, u_loc);
    if (surf_h < 0.0) surf_h = 0.0; /* Water ocean surface at R + 0.0 */

    /* Match Earth's raised 3D concrete launchpad deck (+0.35 base + 0.38 apron = +0.73 m above R)! */
    if (ctx->is_earth) {
        double d_pad = vec3d_len(vec3d_sub(u_loc, ctx->pad_dir_local)) * ctx->b->radius_m;
        if (d_pad < 168.0) {
            double pad_h = (d_pad <= 84.0)
                               ? 0.76
                               : (0.35 + 0.34 * (1.0 - (double)sim_smoothstepf(84.0f, 154.0f, (float)d_pad)));
            if (pad_h > surf_h) surf_h = pad_h;
        }
    }
    return (float)(r_p - (ctx->b->radius_m + surf_h));
}

/* Snaps or clamps a local point `p` so its true height above the 3D surface is either exact (`exact=true`)
 * or at least `target_h` (`exact=false`). Works at any capsule tilt, hillside, crater, or launchpad! */
static inline Vec3f sim_chute_conform_surface(const SimChuteGroundCtx *ctx,
                                              Vec3f p, Vec3f g_up, float fallback_ground_d,
                                              float target_h, bool exact) {
    float cur_h = sim_chute_surface_clearance(ctx, p, g_up, fallback_ground_d);
    if (exact || cur_h < target_h) {
        float dh = target_h - cur_h;
        p.x += g_up.x * dh;
        p.y += g_up.y * dh;
        p.z += g_up.z * dh;
    }
    return p;
}

/* Evaluates a single cloth point on the animated 3D parachute canopy:
 * - In flight (collapse == 0): full 27 m bell with 16 puffed gores, radial seams & wind ripples
 * - On landing (collapse 0 -> 1): smoothly loses air, falls straight DOWN under true gravity `g_up`,
 *   and drapes directly onto the EXACT 3D terrain / concrete pad surface (ZERO sinking underground!) */
static inline Vec3f sim_chute_cloth_pt(const SimChuteGroundCtx *gctx,
                                       Vec3f skirt_c, Vec3f ax_u, Vec3f ax_dir, Vec3f ax_v,
                                       Vec3f rag_c, Vec3f g_fwd, Vec3f g_up, Vec3f g_side,
                                       float ground_d, float r_canopy, float h_dome,
                                       float vt, float ang, float flutter_phase,
                                       float stress, float collapse,
                                       bool reefed, bool torn) {
    /* ---- 1. AIRBORNE INFLATED BELL POSITION (p_air) ---- */
    double phi = (double)vt * (0.475 * SIM_PI);
    float cp = (float)cos(phi), sp = (float)sin(phi);
    float ca = cosf(ang), sa = sinf(ang);

    float gore_wave = fabsf(sinf(ang * 8.0f));
    float seam_tuck = powf(gore_wave, 0.72f);
    float puff = (0.068f + 0.045f * (1.0f - collapse)) * (0.22f + 0.78f * seam_tuck) * (1.0f - vt * 0.62f);

    float w1 = sinf(ang * 16.0f + vt * 7.8f  - flutter_phase * 2.3f);
    float w2 = cosf(ang * 5.0f  - vt * 5.4f  + flutter_phase * 1.4f);
    float w3 = sinf(ang * 11.0f + vt * 11.5f - flutter_phase * 3.8f);
    float wrinkle_amp = (0.026f + 0.048f * sim_clampf(stress, 0.0f, 1.25f) + 0.055f * collapse) * (1.0f - vt * 0.50f);
    float ripple = (0.52f * w1 + 0.30f * w2 + 0.18f * w3) * wrinkle_amp;

    float reef_pinch = reefed ? (1.0f - 0.25f * (1.0f - vt) * (1.0f - vt)) : 1.0f;
    float tear_mod   = torn ? (0.80f + 0.30f * sinf(ang * 3.0f + flutter_phase * 1.8f) * (1.0f - vt * 0.38f)) : 1.0f;

    float r_ring = r_canopy * (0.13f + 0.87f * cp) * reef_pinch * tear_mod;
    float r_eff  = r_ring * (1.0f + puff + ripple);
    float d_ax   = h_dome * sp + (r_canopy * 0.030f) * (w1 * 0.45f + 0.65f * seam_tuck * (1.0f - vt));
    float lat_sh = r_canopy * 0.036f * sinf(flutter_phase * 1.15f + vt * 3.2f) * (1.0f - vt);

    Vec3f p_air = {
        skirt_c.x + ax_dir.x * d_ax + ax_u.x * (r_eff * ca + lat_sh) + ax_v.x * (r_eff * sa),
        skirt_c.y + ax_dir.y * d_ax + ax_u.y * (r_eff * ca + lat_sh) + ax_v.y * (r_eff * sa),
        skirt_c.z + ax_dir.z * d_ax + ax_u.z * (r_eff * ca + lat_sh) + ax_v.z * (r_eff * sa)
    };

    if (collapse <= 0.005f) {
        /* Even in low-altitude flight, never allow canopy rim to clip beneath terrain! */
        if (gctx && gctx->valid) {
            p_air = sim_chute_conform_surface(gctx, p_air, g_up, ground_d, 0.12f, false);
        }
        return p_air;
    }

    /* ---- 2. FALLEN GROUND RAG HEAP POSITION (p_rag) CONFORMED 1:1 TO REAL 3D TERRAIN ---- */
    float rag_lobe = 0.76f + 0.20f * sinf(ang * 3.0f + 0.85f) + 0.14f * cosf(ang * 5.0f - 1.15f) + 0.07f * sinf(ang * 8.0f + 0.4f);
    float r_rag = r_canopy * (0.10f + 0.90f * (1.0f - vt * 0.84f)) * rag_lobe;
    float along_w = r_rag * ca * 0.86f + r_canopy * 0.14f * vt;
    float cross_w = r_rag * sa * 0.56f;
    /* Crumpled cloth heap height above real dirt/concrete: ~0.10..0.58 m with crisp fabric ridges */
    float fold_a  = fabsf(sinf(ang * 8.0f + vt * 4.5f));
    float fold_b  = 0.5f + 0.5f * cosf(ang * 5.0f - vt * 8.5f + 1.1f);
    float heap_h  = 0.10f + (0.26f * vt + 0.14f * fold_a + 0.12f * fold_b * (0.35f + 0.65f * vt));

    Vec3f p_rag = {
        rag_c.x + g_fwd.x * along_w + g_side.x * cross_w,
        rag_c.y + g_fwd.y * along_w + g_side.y * cross_w,
        rag_c.z + g_fwd.z * along_w + g_side.z * cross_w
    };
    /* Seat p_rag onto the EXACT 3D planetary hill/crater/concrete height right at this vertex! */
    p_rag = sim_chute_conform_surface(gctx, p_rag, g_up, ground_d, heap_h, true);

    /* ---- 3. STAGGERED GRAVITY SILK-FALL BLEND (skirt settles first, crown floats down behind!) ---- */
    float c_loc = sim_clampf((collapse * 1.18f - 0.16f * vt), 0.0f, 1.0f);
    float fall_t = c_loc * c_loc * (3.0f - 2.0f * c_loc);
    float mid_air = 4.0f * fall_t * (1.0f - fall_t);
    float billow_n = r_canopy * 0.075f * mid_air * (0.6f * w2 + 0.4f * w1);

    Vec3f p = {
        p_air.x + (p_rag.x - p_air.x) * fall_t + g_side.x * billow_n,
        p_air.y + (p_rag.y - p_air.y) * fall_t + g_side.y * billow_n,
        p_air.z + (p_rag.z - p_air.z) * fall_t + g_side.z * billow_n
    };

    /* Hard non-clipping 3D floor clamp at EVERY single cloth vertex! */
    float min_h = 0.08f + 0.06f * fold_a;
    p = sim_chute_conform_surface(gctx, p, g_up, ground_d, min_h, false);
    return p;
}

/* Builds Ultra-Detailed, Real-Scale (27 m), Wind-Wrinkled 3D Cloth Parachute Canopy with Exact
 * Finite-Difference Self-Shadowing Normals, Curved Catenary Shroud Lines & True 3D Ground Draping! */
static inline void sim_craft_add_parachute_canopy_ex(SimCraftMesh *m,
                                                     const SimChuteGroundCtx *gctx,
                                                     float cx, float y_attach, float cz,
                                                     float pack_r, float deploy_frac,
                                                     bool reefed, Vec3f dir_loc,
                                                     Vec3f up_loc, Vec3f wind_loc,
                                                     float flutter_phase, float stress,
                                                     float collapse, bool torn,
                                                     bool draw_lines, float ground_d) {
    float df = sim_clampf(deploy_frac, 0.02f, 1.0f);
    float d_len = sqrtf(dir_loc.x * dir_loc.x + dir_loc.y * dir_loc.y + dir_loc.z * dir_loc.z);
    Vec3f ax_dir = (d_len > 1e-4f) ? (Vec3f){ dir_loc.x / d_len, dir_loc.y / d_len, dir_loc.z / d_len }
                                   : (Vec3f){ 0.0f, 1.0f, 0.0f };
    Vec3f ref = (fabsf(ax_dir.y) < 0.90f) ? (Vec3f){ 0.0f, 1.0f, 0.0f } : (Vec3f){ 1.0f, 0.0f, 0.0f };
    Vec3f ax_u = { ref.y * ax_dir.z - ref.z * ax_dir.y,
                   ref.z * ax_dir.x - ref.x * ax_dir.z,
                   ref.x * ax_dir.y - ref.y * ax_dir.x };
    float ul_n = sqrtf(ax_u.x * ax_u.x + ax_u.y * ax_u.y + ax_u.z * ax_u.z + 1e-8f);
    ax_u.x /= ul_n; ax_u.y /= ul_n; ax_u.z /= ul_n;
    Vec3f ax_v = { ax_dir.y * ax_u.z - ax_dir.z * ax_u.y,
                   ax_dir.z * ax_u.x - ax_dir.x * ax_u.z,
                   ax_dir.x * ax_u.y - ax_dir.y * ax_u.x };

    /* Build true local ground plane basis (g_fwd = downwind, g_up = planet vertical, g_side = crosswind) */
    float ulen = sqrtf(up_loc.x * up_loc.x + up_loc.y * up_loc.y + up_loc.z * up_loc.z);
    Vec3f g_up = (ulen > 1e-4f) ? (Vec3f){ up_loc.x / ulen, up_loc.y / ulen, up_loc.z / ulen }
                                : (Vec3f){ 0.0f, 1.0f, 0.0f };
    float w_dot = wind_loc.x * g_up.x + wind_loc.y * g_up.y + wind_loc.z * g_up.z;
    Vec3f g_fwd = { wind_loc.x - g_up.x * w_dot, wind_loc.y - g_up.y * w_dot, wind_loc.z - g_up.z * w_dot };
    float flen = sqrtf(g_fwd.x * g_fwd.x + g_fwd.y * g_fwd.y + g_fwd.z * g_fwd.z);
    if (flen < 0.05f) {
        float a_dot = ax_dir.x * g_up.x + ax_dir.y * g_up.y + ax_dir.z * g_up.z;
        g_fwd = (Vec3f){ ax_dir.x - g_up.x * a_dot, ax_dir.y - g_up.y * a_dot, ax_dir.z - g_up.z * a_dot };
        flen = sqrtf(g_fwd.x * g_fwd.x + g_fwd.y * g_fwd.y + g_fwd.z * g_fwd.z);
        if (flen < 0.05f) {
            Vec3f fb = (fabsf(g_up.x) < 0.85f) ? (Vec3f){ 1.0f, 0.0f, 0.0f } : (Vec3f){ 0.0f, 0.0f, 1.0f };
            float fd = fb.x * g_up.x + fb.y * g_up.y + fb.z * g_up.z;
            g_fwd = (Vec3f){ fb.x - g_up.x * fd, fb.y - g_up.y * fd, fb.z - g_up.z * fd };
            flen = sqrtf(g_fwd.x * g_fwd.x + g_fwd.y * g_fwd.y + g_fwd.z * g_fwd.z + 1e-8f);
        }
    }
    g_fwd.x /= flen; g_fwd.y /= flen; g_fwd.z /= flen;
    Vec3f g_side = { g_up.y * g_fwd.z - g_up.z * g_fwd.y,
                     g_up.z * g_fwd.x - g_up.x * g_fwd.z,
                     g_up.x * g_fwd.y - g_up.y * g_fwd.x };

    bool is_drogue_pack = (pack_r <= 0.38f);
    float scale_base = sim_clampf(pack_r / (is_drogue_pack ? 0.36f : 0.44f), 0.72f, 1.85f);
    float r_full   = (reefed || is_drogue_pack ? 4.20f : 13.5f) * scale_base;
    float r_canopy = sim_lerpf(pack_r * 1.8f, r_full, powf(df, 0.85f));
    float h_dome   = r_canopy * (reefed ? 0.56f : 0.46f);
    float riser_h  = draw_lines
                         ? (sim_lerpf(3.8f, (reefed || is_drogue_pack) ? 14.5f : 24.5f, sqrtf(df)) * scale_base)
                         : 0.0f;

    Vec3f att_p   = { cx, y_attach, cz };
    Vec3f skirt_c = { att_p.x + ax_dir.x * riser_h,
                      att_p.y + ax_dir.y * riser_h,
                      att_p.z + ax_dir.z * riser_h };

    /* Exact ground projection of attachment point -> fallen rag center lies downwind on 3D surface! */
    Vec3f att_g   = sim_chute_conform_surface(gctx, att_p, g_up, ground_d, 0.0f, true);
    float rag_dist = draw_lines ? fmaxf(riser_h * 0.66f, r_canopy * 0.72f) : 0.0f;
    Vec3f rag_c   = { att_g.x + g_fwd.x * rag_dist,
                      att_g.y + g_fwd.y * rag_dist,
                      att_g.z + g_fwd.z * rag_dist };

    float c_sm = collapse * collapse * (3.0f - 2.0f * collapse);
    Vec3f bridle_air = { att_p.x + ax_dir.x * fminf(riser_h * 0.22f, 3.2f),
                         att_p.y + ax_dir.y * fminf(riser_h * 0.22f, 3.2f),
                         att_p.z + ax_dir.z * fminf(riser_h * 0.22f, 3.2f) };
    Vec3f bridle_gnd = { att_g.x + g_fwd.x * fminf(riser_h * 0.18f, 3.2f),
                         att_g.y + g_fwd.y * fminf(riser_h * 0.18f, 3.2f),
                         att_g.z + g_fwd.z * fminf(riser_h * 0.18f, 3.2f) };
    bridle_gnd = sim_chute_conform_surface(gctx, bridle_gnd, g_up, ground_d, 0.12f, true);
    Vec3f bridle = {
        bridle_air.x + (bridle_gnd.x - bridle_air.x) * c_sm,
        bridle_air.y + (bridle_gnd.y - bridle_air.y) * c_sm,
        bridle_air.z + (bridle_gnd.z - bridle_air.z) * c_sm
    };
    if (collapse > 0.02f || (gctx && gctx->valid)) {
        bridle = sim_chute_conform_surface(gctx, bridle, g_up, ground_d, 0.10f, false);
    }

    /* 1. Swivel Bridle Harness + 16 Curved Catenary Shroud Lines (conform strictly above 3D ground!) */
    if (draw_lines) {
        sim_craft_add_strut(m, att_p, bridle, 0.068f, 6, SIM_TILE_ORANGE);
        sim_craft_add_sphere(m, bridle.x, bridle.y, bridle.z, 0.13f, 4, 6, SIM_TILE_STEEL);

        const uint32_t lines = 16U;
        for (uint32_t i = 0; i < lines; ++i) {
            float ang = (float)(2.0 * SIM_PI * (double)i / (double)lines);
            Vec3f p_rim = sim_chute_cloth_pt(gctx, skirt_c, ax_u, ax_dir, ax_v,
                                             rag_c, g_fwd, g_up, g_side, ground_d,
                                             r_canopy, h_dome, 0.0f, ang,
                                             flutter_phase, stress, collapse, reefed, torn);
            float bow_r = r_canopy * (reefed ? 0.045f : 0.065f) * (1.0f - c_sm);
            float ca = cosf(ang), sa = sinf(ang);
            Vec3f p_mid = {
                0.48f * bridle.x + 0.52f * p_rim.x + (ax_u.x * ca + ax_v.x * sa) * bow_r - g_up.x * (c_sm * 2.4f),
                0.48f * bridle.y + 0.52f * p_rim.y + (ax_u.y * ca + ax_v.y * sa) * bow_r - g_up.y * (c_sm * 2.4f),
                0.48f * bridle.z + 0.52f * p_rim.z + (ax_u.z * ca + ax_v.z * sa) * bow_r - g_up.z * (c_sm * 2.4f)
            };
            if (collapse > 0.02f || (gctx && gctx->valid)) {
                p_mid = sim_chute_conform_surface(gctx, p_mid, g_up, ground_d, 0.08f, false);
            }
            sim_craft_add_strut(m, bridle, p_mid, 0.026f, 4, SIM_TILE_TOWER_WHT);
            sim_craft_add_strut(m, p_mid,  p_rim, 0.024f, 4, SIM_TILE_TOWER_WHT);
        }
    } else {
        /* Detached flying/landed canopy: 12 loose shroud lines (drape on ground when landed!) */
        const uint32_t lines = 12U;
        for (uint32_t i = 0; i < lines; ++i) {
            if (torn && (i == 2U || i == 3U || i == 9U)) continue;
            float ang = (float)(2.0 * SIM_PI * (double)i / (double)lines);
            Vec3f p_rim = sim_chute_cloth_pt(gctx, skirt_c, ax_u, ax_dir, ax_v,
                                             rag_c, g_fwd, g_up, g_side, ground_d,
                                             r_canopy, h_dome, 0.0f, ang,
                                             flutter_phase, stress, collapse, reefed, torn);
            float trail_l = r_canopy * (0.72f + 0.34f * sinf((float)i * 2.1f)) * (1.0f - 0.55f * c_sm);
            float whip_x  = sinf(flutter_phase * 2.2f + (float)i * 1.3f) * r_canopy * 0.24f * (1.0f - c_sm);
            float whip_z  = cosf(flutter_phase * 1.8f - (float)i * 0.9f) * r_canopy * 0.24f * (1.0f - c_sm);
            Vec3f p_end = {
                p_rim.x - ax_dir.x * trail_l * (1.0f - c_sm) - g_fwd.x * (trail_l * c_sm) + ax_u.x * whip_x + ax_v.x * whip_z,
                p_rim.y - ax_dir.y * trail_l * (1.0f - c_sm) - g_fwd.y * (trail_l * c_sm) + ax_u.y * whip_x + ax_v.y * whip_z,
                p_rim.z - ax_dir.z * trail_l * (1.0f - c_sm) - g_fwd.z * (trail_l * c_sm) + ax_u.z * whip_x + ax_v.z * whip_z
            };
            if (collapse > 0.02f || (gctx && gctx->valid)) {
                p_end = sim_chute_conform_surface(gctx, p_end, g_up, ground_d, 0.07f, false);
            }
            sim_craft_add_strut(m, p_rim, p_end, 0.026f, 4, SIM_TILE_TOWER_WHT);
        }
    }

    /* 2. High-Resolution Double-Sided Cloth Grid (10 rings x 32 segs) with Exact Finite-Difference Normals! */
    const uint32_t rings = 10U;
    const uint32_t segs  = 32U;
    if (!sim_craft_mesh_reserve(m, 2U * (rings + 1U) * (segs + 1U) + 64U, 2U * rings * segs * 6U + 192U)) return;

    Vec3f grid[11][33];
    for (uint32_t ry = 0; ry <= rings; ++ry) {
        float vt = (float)ry / (float)rings;
        for (uint32_t ix = 0; ix <= segs; ++ix) {
            uint32_t ix_w = (ix == segs) ? 0U : ix;
            float ang = (float)(2.0 * SIM_PI * (double)ix_w / (double)segs);
            grid[ry][ix] = sim_chute_cloth_pt(gctx, skirt_c, ax_u, ax_dir, ax_v,
                                              rag_c, g_fwd, g_up, g_side, ground_d,
                                              r_canopy, h_dome, vt, ang,
                                              flutter_phase, stress, collapse, reefed, torn);
        }
    }

    for (int side = 0; side < 2; ++side) {
        bool inner = (side == 1);
        float n_sign = inner ? -1.0f : 1.0f;
        uint32_t base = m->vertex_count;

        for (uint32_t ry = 0; ry <= rings; ++ry) {
            float vt = (float)ry / (float)rings;
            uint32_t r0 = (ry > 0U) ? (ry - 1U) : 0U;
            uint32_t r1 = (ry < rings) ? (ry + 1U) : rings;
            for (uint32_t ix = 0; ix <= segs; ++ix) {
                float ul = (float)ix / (float)segs;
                uint32_t i0 = (ix == 0U) ? (segs - 1U) : (ix - 1U);
                uint32_t i1 = (ix == segs) ? 1U : (ix + 1U);

                Vec3f p  = grid[ry][ix];
                Vec3f pu = { grid[ry][i1].x - grid[ry][i0].x,
                             grid[ry][i1].y - grid[ry][i0].y,
                             grid[ry][i1].z - grid[ry][i0].z };
                Vec3f pv = { grid[r1][ix].x - grid[r0][ix].x,
                             grid[r1][ix].y - grid[r0][ix].y,
                             grid[r1][ix].z - grid[r0][ix].z };

                float nx = (pv.y * pu.z - pv.z * pu.y) * n_sign;
                float ny = (pv.z * pu.x - pv.x * pu.z) * n_sign;
                float nz = (pv.x * pu.y - pv.y * pu.x) * n_sign;
                float ninv = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz + 1e-10f);
                nx *= ninv; ny *= ninv; nz *= ninv;

                float t_inv = 1.0f / sqrtf(pu.x * pu.x + pu.y * pu.y + pu.z * pu.z + 1e-10f);
                float tx = pu.x * t_inv, ty = pu.y * t_inv, tz = pu.z * t_inv;

                SimCraftTileId gore_tile;
                if (ry == 0U && reefed) {
                    gore_tile = SIM_TILE_INTERSTAGE;
                } else if (ry == rings) {
                    gore_tile = SIM_TILE_STEEL;
                } else {
                    gore_tile = (((ix / 2U) & 1U) == 0U) ? SIM_TILE_CHUTE_ORG : SIM_TILE_CHUTE_WHT;
                }
                float tu, tv;
                sim_craft_tile_uv(gore_tile, 0.14f + 0.72f * fmodf(ul * 16.0f, 1.0f), 0.12f + 0.76f * vt, &tu, &tv);

                float off = inner ? -0.025f : 0.0f;
                SimCraftVertex *v = &m->vertices[m->vertex_count++];
                v->pos[0] = p.x + nx * off;
                v->pos[1] = p.y + ny * off;
                v->pos[2] = p.z + nz * off;
                v->normal[0] = nx; v->normal[1] = ny; v->normal[2] = nz;
                v->tangent[0] = tx; v->tangent[1] = ty; v->tangent[2] = tz; v->tangent[3] = 1.0f;
                v->uv[0] = tu; v->uv[1] = tv;
            }
        }

        for (uint32_t ry = 0; ry < rings; ++ry) {
            for (uint32_t ix = 0; ix < segs; ++ix) {
                if (torn && ((ix >= 4U && ix <= 7U && ry <= 6U) || (ix >= 20U && ix <= 22U && ry <= 4U))) {
                    continue;
                }
                uint32_t v00 = base + ry * (segs + 1U) + ix;
                uint32_t v10 = base + (ry + 1U) * (segs + 1U) + ix;
                uint32_t v01 = v00 + 1U;
                uint32_t v11 = v10 + 1U;
                if (!inner) {
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v11; m->indices[m->index_count++] = v01;
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v10; m->indices[m->index_count++] = v11;
                } else {
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v01; m->indices[m->index_count++] = v11;
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v11; m->indices[m->index_count++] = v10;
                }
            }
        }
    }
}

static inline void sim_craft_add_parachute_canopy(SimCraftMesh *m, float cx, float y_attach, float cz,
                                                  float pack_r, float deploy_frac, bool reefed) {
    Vec3f up = { 0.0f, 1.0f, 0.0f };
    Vec3f wd = { 1.0f, 0.0f, 0.0f };
    sim_craft_add_parachute_canopy_ex(m, NULL, cx, y_attach, cz, pack_r, deploy_frac, reefed,
                                      up, up, wd, 0.0f, 0.15f, 0.0f, false, true, -9999.0f);
}

/* Oriented 3D box along arbitrary local orthonormal basis (ax, ay, az) for animated legs & solar wings */
static inline void sim_craft_add_obox(SimCraftMesh *m, Vec3f center,
                                      Vec3f ax, Vec3f ay, Vec3f az,
                                      float hx, float hy, float hz,
                                      SimCraftTileId tile) {
    static const float fn[6][3] = {
        { 1,0,0}, {-1,0,0}, {0, 1,0}, {0,-1,0}, {0,0, 1}, {0,0,-1}
    };
    static const float fv[6][4][3] = {
        { { 1,-1,-1}, { 1,-1, 1}, { 1, 1, 1}, { 1, 1,-1} },
        { {-1,-1, 1}, {-1,-1,-1}, {-1, 1,-1}, {-1, 1, 1} },
        { {-1, 1,-1}, { 1, 1,-1}, { 1, 1, 1}, {-1, 1, 1} },
        { {-1,-1, 1}, { 1,-1, 1}, { 1,-1,-1}, {-1,-1,-1} },
        { {-1,-1, 1}, { 1,-1, 1}, { 1, 1, 1}, {-1, 1, 1} },
        { { 1,-1,-1}, {-1,-1,-1}, {-1, 1,-1}, { 1, 1,-1} }
    };
    static const float fuv[4][2] = { {0,0}, {1,0}, {1,1}, {0,1} };
    if (!sim_craft_mesh_reserve(m, 24, 36)) return;

    for (int f = 0; f < 6; ++f) {
        uint32_t base = m->vertex_count;
        Vec3f n = {
            ax.x * fn[f][0] + ay.x * fn[f][1] + az.x * fn[f][2],
            ax.y * fn[f][0] + ay.y * fn[f][1] + az.y * fn[f][2],
            ax.z * fn[f][0] + ay.z * fn[f][1] + az.z * fn[f][2]
        };
        Vec3f t = (fabsf(fn[f][1]) > 0.5f) ? ax : ay;
        for (int k = 0; k < 4; ++k) {
            float lx = fv[f][k][0] * hx;
            float ly = fv[f][k][1] * hy;
            float lz = fv[f][k][2] * hz;
            SimCraftVertex *v = &m->vertices[m->vertex_count++];
            v->pos[0] = center.x + ax.x * lx + ay.x * ly + az.x * lz;
            v->pos[1] = center.y + ax.y * lx + ay.y * ly + az.y * lz;
            v->pos[2] = center.z + ax.z * lx + ay.z * ly + az.z * lz;
            v->normal[0] = n.x; v->normal[1] = n.y; v->normal[2] = n.z;
            v->tangent[0] = t.x; v->tangent[1] = t.y; v->tangent[2] = t.z; v->tangent[3] = 1.0f;
            sim_craft_tile_uv(tile, fuv[k][0], fuv[k][1], &v->uv[0], &v->uv[1]);
        }
        m->indices[m->index_count++] = base + 0;
        m->indices[m->index_count++] = base + 1;
        m->indices[m->index_count++] = base + 2;
        m->indices[m->index_count++] = base + 0;
        m->indices[m->index_count++] = base + 2;
        m->indices[m->index_count++] = base + 3;
    }
}

/* Swept Tapered Aerodynamic Delta Stabilizer Fin (Saturn V S-IC / Ariane / Soyuz style!) */
static inline void sim_craft_add_delta_fin(SimCraftMesh *m, float cx, float y0, float cz,
                                           float dir_x, float dir_z, float fin_h, float span_m) {
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };

    float thick_root = sim_clampf(span_m * 0.13f, 0.11f, 0.34f);
    float thick_tip  = thick_root * 0.45f;

    /* 1. Aerodynamic root fairing fillet hugging the booster hull */
    Vec3f root_c = { cx - rad.x * (span_m * 0.38f), y0 + fin_h * 0.52f, cz - rad.z * (span_m * 0.38f) };
    sim_craft_add_obox(m, root_c, rad, up, tan, span_m * 0.36f, fin_h * 0.54f, thick_root * 1.35f, SIM_TILE_HULL_WHITE);

    /* 2. Swept Tapered Airfoil Delta Blade built from 3 stacked swept chord panels (clean tapered silhouette!) */
    for (int k = 0; k < 3; ++k) {
        float t0 = (float)k / 3.0f;
        float t1 = (float)(k + 1) / 3.0f;
        float tm = 0.5f * (t0 + t1);
        float seg_span = span_m * (t1 - t0);
        float chord    = fin_h * sim_lerpf(0.96f, 0.34f, tm);
        float thick    = sim_lerpf(thick_root, thick_tip, tm);
        float r_off    = -span_m * 0.25f + span_m * tm;
        float y_mid    = y0 + chord * 0.50f + fin_h * 0.04f * tm;
        Vec3f pc = { cx + rad.x * r_off, y_mid, cz + rad.z * r_off };
        SimCraftTileId ft = (k == 2) ? SIM_TILE_TOWER_RED : SIM_TILE_INTERSTAGE;
        sim_craft_add_obox(m, pc, rad, up, tan, seg_span * 1.06f, chord * 0.50f, thick * 0.50f, ft);
    }

    /* 3. Swept Leading-Edge Titanium Thermal Spar & Aft Control Elevon Flap */
    Vec3f le_root = { cx - rad.x * (span_m * 0.26f), y0 + fin_h * 0.98f, cz - rad.z * (span_m * 0.26f) };
    Vec3f le_tip  = { cx + rad.x * (span_m * 0.78f), y0 + fin_h * 0.38f, cz + rad.z * (span_m * 0.78f) };
    sim_craft_add_strut(m, le_root, le_tip, thick_tip * 0.65f, 6, SIM_TILE_STEEL);

    Vec3f flap_c = { cx + rad.x * (span_m * 0.28f), y0 - 0.06f, cz + rad.z * (span_m * 0.28f) };
    sim_craft_add_obox(m, flap_c, rad, up, tan, span_m * 0.78f, 0.14f, thick_tip * 0.55f, SIM_TILE_STEEL);
}

/* Ultra-Detailed Telescopic Planetary Landing Leg (Apollo LM / Blue Moon / Falcon 9 style)
 * Uses shared sim_landing_leg_kinematics(...) -> 100% 1:1 visual-to-6DOF physics alignment! */
static inline void sim_craft_add_landing_leg(SimCraftMesh *m, float cx, float y0, float cz,
                                             float dir_x, float dir_z, float leg_r, float leg_h,
                                             float deploy) {
    float df = sim_clampf(deploy, 0.0f, 1.0f);
    float s_df = df * df * (3.0f - 2.0f * df);
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };

    float piv_a[3], knee_a[3], foot_a[3], pad_bot_y = 0.0f;
    sim_landing_leg_kinematics(cx, y0, cz, dir_x, dir_z, leg_r, leg_h, deploy,
                               piv_a, knee_a, foot_a, &pad_bot_y);
    Vec3f pivot = { piv_a[0], piv_a[1], piv_a[2] };
    Vec3f knee  = { knee_a[0], knee_a[1], knee_a[2] };
    Vec3f foot  = { foot_a[0], foot_a[1], foot_a[2] };

    /* 1. Aerodynamic Fairing Housing Pod + Gold MLI Thermal Hinge Collar */
    float pod_h = leg_h * 0.44f;
    Vec3f pod_c = { cx - rad.x * (leg_r * 0.30f), y0 + leg_h * 0.62f, cz - rad.z * (leg_r * 0.30f) };
    sim_craft_add_obox(m, pod_c, rad, up, tan, leg_r * 0.78f, pod_h * 0.50f, leg_r * 0.76f, SIM_TILE_HULL_WHITE);
    Vec3f mli_c = { pivot.x - rad.x * (leg_r * 0.14f), pivot.y - leg_h * 0.06f, pivot.z - rad.z * (leg_r * 0.14f) };
    sim_craft_add_obox(m, mli_c, rad, up, tan, leg_r * 0.86f, leg_h * 0.10f, leg_r * 0.84f, SIM_TILE_ORANGE);
    sim_craft_add_sphere(m, pivot.x, pivot.y, pivot.z, leg_r * 0.44f, 6, 8, SIM_TILE_STEEL);

    /* 2. Primary Telescopic Shock Strut: Carbon/Titanium Outer Cylinder + Oleo Chrome Inner Piston */
    sim_craft_add_strut(m, pivot, knee, leg_r * 0.40f, 10, SIM_TILE_INTERSTAGE);
    sim_craft_add_strut(m, knee,  foot, leg_r * 0.25f, 10, SIM_TILE_STEEL);
    /* Dust-bellows compression collar at knee joint */
    sim_craft_add_sphere(m, knee.x, knee.y, knee.z, leg_r * 0.46f, 6, 8, SIM_TILE_ORANGE);

    /* 3. Secondary Upper Pneumatic Deployment Actuator Jack (top of pod -> mid outer strut) */
    Vec3f jack_hi = { cx + rad.x * (leg_r * 0.18f), y0 + leg_h * 1.06f, cz + rad.z * (leg_r * 0.18f) };
    Vec3f mid_leg = { 0.35f * pivot.x + 0.65f * knee.x, 0.35f * pivot.y + 0.65f * knee.y, 0.35f * pivot.z + 0.65f * knee.z };
    sim_craft_add_strut(m, jack_hi, mid_leg, leg_r * 0.16f, 6, SIM_TILE_STEEL);

    /* 4. Dual Lower A-Frame Diagonal Drag Braces + Horizontal Cross-Tie Bar */
    Vec3f brace_lo = { cx - rad.x * (leg_r * 0.08f), y0 + leg_h * 0.16f, cz - rad.z * (leg_r * 0.08f) };
    Vec3f h_left  = { brace_lo.x - tan.x * (leg_r * 1.05f), brace_lo.y, brace_lo.z - tan.z * (leg_r * 1.05f) };
    Vec3f h_right = { brace_lo.x + tan.x * (leg_r * 1.05f), brace_lo.y, brace_lo.z + tan.z * (leg_r * 1.05f) };
    sim_craft_add_strut(m, h_left,  knee,    leg_r * 0.17f, 6, SIM_TILE_STEEL);
    sim_craft_add_strut(m, h_right, knee,    leg_r * 0.17f, 6, SIM_TILE_STEEL);
    /* Mid-span cross tie between lower A-frame arms */
    Vec3f ml = { 0.5f * (h_left.x  + knee.x), 0.5f * (h_left.y  + knee.y), 0.5f * (h_left.z  + knee.z) };
    Vec3f mr = { 0.5f * (h_right.x + knee.x), 0.5f * (h_right.y + knee.y), 0.5f * (h_right.z + knee.z) };
    sim_craft_add_strut(m, ml, mr, leg_r * 0.11f, 6, SIM_TILE_INTERSTAGE);

    /* 5. Articulated Gimbal Ankle + Dish-Shaped Crushable Honeycomb Footpad + Apollo Contact Probe! */
    float pad_r = leg_r * sim_lerpf(0.95f, 1.95f, s_df);
    sim_craft_add_frustum(m, foot.x, pad_bot_y, foot.z,
                          pad_r, pad_r * 0.82f, 0.09f, 14, SIM_TILE_ORANGE, true, true);
    sim_craft_add_frustum(m, foot.x, pad_bot_y + 0.08f, foot.z,
                          pad_r * 0.82f, pad_r * 0.42f, 0.08f, 14, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_sphere(m, foot.x, foot.y + 0.05f, foot.z, leg_r * 0.34f, 6, 8, SIM_TILE_STEEL);

    /* Apollo LM surface-contact sensor probe whisker extending angled off the deployed footpad */
    if (s_df > 0.45f) {
        Vec3f pr0 = { foot.x + rad.x * (pad_r * 0.88f), foot.y, foot.z + rad.z * (pad_r * 0.88f) };
        Vec3f pr1 = { pr0.x  + rad.x * 0.16f, pad_bot_y + 0.04f, pr0.z + rad.z * 0.16f };
        sim_craft_add_strut(m, pr0, pr1, 0.018f, 4, SIM_TILE_TOWER_WHT);
    }
}

/* Ultra-Detailed Folding Accordion Solar Array (Twin-Rail Truss Mast + Panel Frames + Gimbal Yoke) */
static inline void sim_craft_add_solar_panel(SimCraftMesh *m, float cx, float y0, float cz,
                                             float dir_x, float dir_z, float rad_m, float span_h,
                                             float deploy) {
    float df = sim_clampf(deploy, 0.0f, 1.0f);
    float s_df = df * df * (3.0f - 2.0f * df);
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };
    float cy = y0 + span_h * 0.5f;

    if (span_h < 1.10f) {
        /* Compact hull-mounted static PV array with silver perimeter bezel & terminal box */
        Vec3f pc = { cx + rad.x * 0.04f, cy, cz + rad.z * 0.04f };
        sim_craft_add_obox(m, pc, rad, up, tan, 0.03f, span_h * 0.50f, span_h * 0.39f, SIM_TILE_STEEL);
        Vec3f cell_c = { cx + rad.x * 0.06f, cy, cz + rad.z * 0.06f };
        sim_craft_add_obox(m, cell_c, rad, up, tan, 0.025f, span_h * 0.45f, span_h * 0.34f, SIM_TILE_SOLAR_CELL);
        return;
    }

    /* Protective launch fairing shroud canister + gold sun-tracking rotary drive hub */
    float panel_w = sim_clampf(span_h * 0.38f, 0.46f, 1.32f);
    Vec3f box_c = { cx - rad.x * 0.05f, cy, cz - rad.z * 0.05f };
    sim_craft_add_obox(m, box_c, rad, up, tan, rad_m * 0.60f, panel_w * 0.56f, 0.22f, SIM_TILE_HULL_WHITE);
    Vec3f hub_c = { cx + rad.x * (rad_m * 0.32f), cy, cz + rad.z * (rad_m * 0.32f) };
    sim_craft_add_sphere(m, hub_c.x, hub_c.y, hub_c.z, sim_clampf(rad_m * 0.55f, 0.09f, 0.16f), 6, 8, SIM_TILE_ORANGE);

    if (s_df < 0.02f) {
        Vec3f cap_c = { cx + rad.x * (rad_m * 0.54f), cy, cz + rad.z * (rad_m * 0.54f) };
        sim_craft_add_obox(m, cap_c, rad, up, tan, 0.035f, panel_w * 0.48f, 0.18f, SIM_TILE_STEEL);
        return;
    }

    int segs = (span_h > 2.4f) ? 6 : 4;
    float seg_len = sim_clampf(span_h * 0.46f, 0.60f, 1.50f);
    float full_reach = (float)segs * seg_len;
    float boom_len = 0.34f + full_reach * s_df;

    /* Twin-rail triangular truss deployment mast + yoke struts! */
    Vec3f b_root = { cx + rad.x * (rad_m * 0.42f), cy, cz + rad.z * (rad_m * 0.42f) };
    float rail_off = panel_w * 0.24f;
    for (int r = -1; r <= 1; r += 2) {
        Vec3f p0 = { b_root.x, cy + (float)r * 0.06f, b_root.z };
        Vec3f p1 = { b_root.x + rad.x * 0.34f, cy + (float)r * rail_off, b_root.z + rad.z * 0.34f };
        Vec3f p2 = { b_root.x + rad.x * boom_len, cy + (float)r * rail_off, b_root.z + rad.z * boom_len };
        sim_craft_add_strut(m, p0, p1, 0.026f, 6, SIM_TILE_ORANGE);
        sim_craft_add_strut(m, p1, p2, 0.024f, 6, SIM_TILE_STEEL);
    }

    float fold_ang = (1.0f - s_df) * 1.42f;
    float step_r = seg_len * cosf(fold_ang);
    float cur_r = 0.34f;
    for (int k = 0; k < segs; ++k) {
        float sgn = ((k & 1) == 0) ? 1.0f : -1.0f;
        float ca = cosf(fold_ang), sa = sinf(fold_ang) * sgn;
        Vec3f seg_ax = { rad.x * ca + tan.x * sa, 0.0f, rad.z * ca + tan.z * sa };
        Vec3f seg_az = { -rad.x * sa + tan.x * ca, 0.0f, -rad.z * sa + tan.z * ca };

        float mid_r = cur_r + step_r * 0.5f;
        float z_zig = 0.26f * seg_len * sinf(fold_ang);
        Vec3f pc = { b_root.x + rad.x * mid_r + tan.x * z_zig, cy, b_root.z + rad.z * mid_r + tan.z * z_zig };
        /* Structural titanium outer frame + sapphire-blue PV blanket inset + gold hinge knuckle */
        sim_craft_add_obox(m, pc, seg_ax, up, seg_az, seg_len * 0.49f, panel_w * 0.52f, 0.018f, SIM_TILE_STEEL);
        sim_craft_add_obox(m, pc, seg_ax, up, seg_az, seg_len * 0.45f, panel_w * 0.46f, 0.028f, SIM_TILE_SOLAR_CELL);

        Vec3f h_pt = { b_root.x + rad.x * (cur_r + step_r), cy, b_root.z + rad.z * (cur_r + step_r) };
        sim_craft_add_obox(m, h_pt, rad, up, tan, 0.035f, panel_w * 0.54f, 0.045f, SIM_TILE_ORANGE);
        cur_r += step_r;
    }
}

/* Ultra-Detailed 4-Ring Curved Ablative TPS Reentry Heat Shield (Orion AVCOAT / Dragon PICA-X) */
static inline void sim_craft_add_heat_shield(SimCraftMesh *m, float cx, float y0, float cz,
                                             float r_bot, float r_top, float h) {
    float r_rim = fmaxf(r_bot, r_top) * 1.032f;
    float dome_h = h * 0.52f;
    /* Smooth 4-ring convex spherical-cap ablator profile */
    sim_craft_add_frustum(m, cx, y0 - dome_h * 0.36f, cz, r_rim * 0.06f, r_rim * 0.34f, dome_h * 0.14f, 20, SIM_TILE_HEAT_SHIELD, true, true);
    sim_craft_add_frustum(m, cx, y0 - dome_h * 0.22f, cz, r_rim * 0.34f, r_rim * 0.68f, dome_h * 0.22f, 28, SIM_TILE_HEAT_SHIELD, true, false);
    sim_craft_add_frustum(m, cx, y0,                  cz, r_rim * 0.68f, r_rim * 0.94f, dome_h * 0.42f, 32, SIM_TILE_HEAT_SHIELD, true, false);
    sim_craft_add_frustum(m, cx, y0 + dome_h * 0.42f, cz, r_rim * 0.94f, r_rim,         dome_h * 0.32f, 32, SIM_TILE_HEAT_SHIELD, true, false);
    /* Dark carbon edge compression seal + brushed titanium separation flange + 8 perimeter latch bolts */
    sim_craft_add_frustum(m, cx, y0 + dome_h * 0.72f, cz, r_rim * 1.008f, r_rim * 1.008f, h * 0.16f, 32, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, cx, y0 + dome_h * 0.86f, cz, r_rim * 0.995f, r_top,          fmaxf(h - dome_h * 0.86f, 0.08f), 32, SIM_TILE_STEEL, true, true);
    for (int k = 0; k < 8; ++k) {
        double a = 2.0 * SIM_PI * (double)k / 8.0;
        sim_craft_add_box(m, cx + r_rim * 0.98f * (float)cos(a), y0 + dome_h * 0.82f, cz + r_rim * 0.98f * (float)sin(a),
                          0.09f, 0.12f, 0.09f, SIM_TILE_STEEL);
    }
}

/* Ultra-Detailed Hydraulic Radial Decoupler Pylon (TT-38K / TT-70) with Gussets & Dual Pistons */
static inline void sim_craft_add_radial_decoupler(SimCraftMesh *m, float cx, float y0, float cz,
                                                  float dir_x, float dir_z, float rad_m, float h) {
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };
    float cy = y0 + h * 0.5f;
    Vec3f c_main = { cx - rad.x * (rad_m * 0.22f), cy, cz - rad.z * (rad_m * 0.22f) };
    sim_craft_add_obox(m, c_main, rad, up, tan, rad_m * 0.95f, h * 0.48f, rad_m * 0.56f, SIM_TILE_STEEL);
    sim_craft_add_obox(m, c_main, rad, up, tan, rad_m * 1.08f, h * 0.12f, rad_m * 0.62f, SIM_TILE_TOWER_RED);
    /* Dual hydraulic pneumatic separation push-rods + angled diagonal shear struts */
    Vec3f p_lo = { cx - rad.x * (rad_m * 0.95f), y0 + h * 0.16f, cz - rad.z * (rad_m * 0.95f) };
    Vec3f q_lo = { cx + rad.x * (rad_m * 1.12f), y0 + h * 0.16f, cz + rad.z * (rad_m * 1.12f) };
    Vec3f p_hi = { cx - rad.x * (rad_m * 0.95f), y0 + h * 0.84f, cz - rad.z * (rad_m * 0.95f) };
    Vec3f q_hi = { cx + rad.x * (rad_m * 1.12f), y0 + h * 0.84f, cz + rad.z * (rad_m * 1.12f) };
    sim_craft_add_strut(m, p_lo, q_lo, rad_m * 0.24f, 8, SIM_TILE_INTERSTAGE);
    sim_craft_add_strut(m, p_hi, q_hi, rad_m * 0.24f, 8, SIM_TILE_INTERSTAGE);
    sim_craft_add_strut(m, p_lo, q_hi, rad_m * 0.12f, 6, SIM_TILE_STEEL);
    sim_craft_add_strut(m, p_hi, q_lo, rad_m * 0.12f, 6, SIM_TILE_STEEL);
}

/* Authentic 4-Nozzle Apollo / Orion RV-105 Quad RCS Thruster Cluster */
static inline void sim_craft_add_rcs_quad(SimCraftMesh *m, float cx, float cy, float cz,
                                          float dir_x, float dir_z, float scale) {
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };
    float s = sim_clampf(scale, 0.08f, 0.36f);

    /* Chamfered white/titanium manifold pod mounted flush against hull */
    Vec3f pod_c = { cx + rad.x * (s * 0.52f), cy, cz + rad.z * (s * 0.52f) };
    sim_craft_add_obox(m, pod_c, rad, up, tan, s * 0.65f, s * 0.72f, s * 0.72f, SIM_TILE_HULL_WHITE);
    Vec3f base_c = { cx + rad.x * (s * 0.14f), cy, cz + rad.z * (s * 0.14f) };
    sim_craft_add_obox(m, base_c, rad, up, tan, s * 0.22f, s * 0.92f, s * 0.92f, SIM_TILE_STEEL);

    /* 4 Miniature Conical Thruster Nozzles (+Up, -Down, +Left, -Right) */
    Vec3f dirs[4] = {
        {  up.x,   up.y,   up.z },
        { -up.x,  -up.y,  -up.z },
        {  tan.x,  tan.y,  tan.z },
        { -tan.x, -tan.y, -tan.z }
    };
    Vec3f hub = { cx + rad.x * (s * 0.78f), cy, cz + rad.z * (s * 0.78f) };
    for (int k = 0; k < 4; ++k) {
        Vec3f p0 = { hub.x + dirs[k].x * (s * 0.24f), hub.y + dirs[k].y * (s * 0.24f), hub.z + dirs[k].z * (s * 0.24f) };
        Vec3f p1 = { hub.x + dirs[k].x * (s * 1.10f), hub.y + dirs[k].y * (s * 1.10f), hub.z + dirs[k].z * (s * 1.10f) };
        sim_craft_add_strut(m, p0, p1, s * 0.20f, 8, SIM_TILE_NOZZLE);
    }
}

/* Authentic NASA IDSS / International Docking Adapter (3 Alignment Petals + Capture Ring + Hatch) */
static inline void sim_craft_add_docking_port(SimCraftMesh *m, float cx, float y0, float cz,
                                              float r_bot, float r_top, float h) {
    float r_out = fmaxf(r_bot, r_top);
    float r_in  = r_out * 0.74f;
    /* Bolted structural base flange + main cylindrical tunnel collar */
    sim_craft_add_frustum(m, cx, y0, cz, r_out * 1.03f, r_out * 1.01f, h * 0.28f, 24, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, cx, y0 + h * 0.28f, cz, r_out * 0.95f, r_out * 0.88f, h * 0.44f, 24, SIM_TILE_STEEL, true, true);
    /* Soft-capture ring + recessed inner pressurized hatch with glass viewport */
    sim_craft_add_frustum(m, cx, y0 + h * 0.72f, cz, r_in * 1.08f, r_in * 1.04f, h * 0.22f, 24, SIM_TILE_HULL_WHITE, true, true);
    sim_craft_add_frustum(m, cx, y0 + h * 0.74f, cz, r_in * 0.78f, r_in * 0.78f, h * 0.14f, 18, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, cx, y0 + h * 0.86f, cz, r_in * 0.28f, r_in * 0.24f, 0.05f, 12, SIM_TILE_CAPSULE, true, false);

    /* 3 Iconic NASA IDSS Angled Alignment Guide Petals (120 deg apart) + Docking Target Cross */
    for (int k = 0; k < 3; ++k) {
        double a = (double)k * (2.0 * SIM_PI / 3.0) + 0.5236;
        float ca = (float)cos(a), sa = (float)sin(a);
        Vec3f rad = { ca, 0.0f, sa };
        Vec3f tan = { -sa, 0.0f, ca };
        Vec3f p_tilt = { -ca * 0.34f, 0.94f, -sa * 0.34f };
        Vec3f r_tilt = {  ca * 0.94f, 0.34f,  sa * 0.94f };
        Vec3f pc = { cx + ca * (r_in * 0.90f), y0 + h * 0.98f, cz + sa * (r_in * 0.90f) };
        sim_craft_add_obox(m, pc, r_tilt, p_tilt, tan, 0.045f, fmaxf(h * 0.32f, 0.12f), r_in * 0.38f, SIM_TILE_STEEL);
        /* Status alignment strobe latch at petal base */
        sim_craft_add_box(m, cx + ca * (r_out * 0.92f), y0 + h * 0.68f, cz + sa * (r_out * 0.92f),
                          0.07f, 0.07f, 0.07f, SIM_TILE_ORANGE);
        (void)rad;
    }
}

/* 5-Ring Aerodynamic von Karman Ogive Clamshell Payload Fairing (Falcon 9 / Ariane / Vulcan style) */
static inline void sim_craft_add_fairing(SimCraftMesh *m, float cx, float y0, float cz,
                                         float r_bot, float r_top, float h) {
    /* Bolted metallic acoustic base ring */
    float h_base = sim_clampf(h * 0.05f, 0.18f, 0.38f);
    sim_craft_add_frustum(m, cx, y0, cz, r_bot * 1.02f, r_bot * 1.02f, h_base, 32, SIM_TILE_STEEL, true, true);

    /* Smooth 5-segment von Karman ogive nose profile (straight payload cylinder -> curved ogive tip) */
    static const float t_prof[6] = { 0.00f, 0.34f, 0.56f, 0.74f, 0.89f, 1.00f };
    static const float r_prof[6] = { 1.00f, 1.00f, 0.89f, 0.68f, 0.38f, 0.06f };
    float h_og = h - h_base;
    for (int k = 0; k < 5; ++k) {
        float ya = y0 + h_base + h_og * t_prof[k];
        float hb = h_og * (t_prof[k + 1] - t_prof[k]);
        float ra = r_bot * r_prof[k];
        float rb = (k == 4) ? fmaxf(r_top * 0.45f, 0.06f) : (r_bot * r_prof[k + 1]);
        SimCraftTileId ft = (k == 4) ? SIM_TILE_STEEL : SIM_TILE_HULL_WHITE;
        sim_craft_add_frustum(m, cx, ya, cz, ra, rb, hb, 32, ft, (k == 4), (k == 0));
    }

    /* Twin vertical clamshell separation seam ribs & acoustic vent ports (at +/-X) */
    for (int s = -1; s <= 1; s += 2) {
        float sx = (float)s;
        for (int k = 0; k < 4; ++k) {
            Vec3f p0 = { cx + sx * (r_bot * r_prof[k] + 0.02f),     y0 + h_base + h_og * t_prof[k],     cz };
            Vec3f p1 = { cx + sx * (r_bot * r_prof[k + 1] + 0.02f), y0 + h_base + h_og * t_prof[k + 1], cz };
            sim_craft_add_strut(m, p0, p1, 0.036f, 4, SIM_TILE_INTERSTAGE);
        }
        /* Acoustic pressure-equalization vent port near lower fairing */
        sim_craft_add_box(m, cx, y0 + h_base + h_og * 0.16f, cz + sx * (r_bot * 0.99f),
                          0.34f, 0.24f, 0.08f, SIM_TILE_INTERSTAGE);
    }
}

/* Authentic 8-Fin NASA MMRTG / PB-NUK Radioisotope Nuclear Generator */
static inline void sim_craft_add_rtg(SimCraftMesh *m, float cx, float y0, float cz,
                                     float dir_x, float dir_z, float rad_m, float h) {
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };
    float r_core = sim_clampf(rad_m * 0.68f, 0.10f, 0.22f);
    float rx = cx + dir_x * (r_core * 0.95f);
    float rz = cz + dir_z * (r_core * 0.95f);

    /* Bolted mounting saddle connecting RTG body to spacecraft hull */
    Vec3f brk_c = { cx - dir_x * (r_core * 0.15f), y0 + h * 0.5f, cz - dir_z * (r_core * 0.15f) };
    sim_craft_add_obox(m, brk_c, rad, up, tan, r_core * 0.95f, h * 0.34f, r_core * 0.62f, SIM_TILE_STEEL);

    /* Dark plutonium-238 pressure casing + gold end caps */
    sim_craft_add_frustum(m, rx, y0, cz + (rz - cz), r_core, r_core, h, 14, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, rx, y0 + h, rz, r_core * 0.94f, r_core * 0.65f, 0.10f, 14, SIM_TILE_ORANGE, true, true);
    sim_craft_add_frustum(m, rx, y0 - 0.08f, rz, r_core * 0.68f, r_core * 0.94f, 0.08f, 14, SIM_TILE_STEEL, true, true);

    /* 8 Radial Aluminum Heat-Rejection Cooling Fins */
    for (int f = 0; f < 8; ++f) {
        double fa = 2.0 * SIM_PI * (double)f / 8.0;
        float ca = (float)cos(fa), sa = (float)sin(fa);
        Vec3f fr = { ca, 0.0f, sa };
        Vec3f ft = { -sa, 0.0f, ca };
        float fin_span = r_core * 0.92f;
        Vec3f fc = { rx + ca * (r_core + fin_span * 0.45f), y0 + h * 0.50f, rz + sa * (r_core + fin_span * 0.45f) };
        sim_craft_add_obox(m, fc, fr, up, ft, fin_span * 0.52f, h * 0.44f, 0.016f, SIM_TILE_STEEL);
    }
}

/* ISS-Class Pressurized Orbital Science Lab (Cupola Viewport + Twin White Radiators + Handrails + Dish) */
static inline void sim_craft_add_science_lab(SimCraftMesh *m, float cx, float y0, float cz,
                                             float r_bot, float r_top, float h) {
    float r = fmaxf(r_bot, r_top);
    bool is_large = (h > 2.2f);
    SimCraftTileId main_tile = is_large ? SIM_TILE_HULL_WHITE : SIM_TILE_ORANGE;

    /* Main pressurized cylinder + gold MLI thermal end cones + heavy docking end rings */
    sim_craft_add_frustum(m, cx, y0, cz, r * 1.02f, r * 1.02f, 0.18f, 28, SIM_TILE_STEEL, true, true);
    sim_craft_add_frustum(m, cx, y0 + 0.16f, cz, r, r, h - 0.32f, 28, main_tile, true, true);
    sim_craft_add_frustum(m, cx, y0 + h - 0.18f, cz, r * 1.02f, r * 1.02f, 0.18f, 28, SIM_TILE_STEEL, true, true);
    sim_craft_add_frustum(m, cx, y0 + 0.18f, cz, r * 1.015f, r * 1.015f, h * 0.10f, 28, SIM_TILE_ORANGE, true, true);
    sim_craft_add_frustum(m, cx, y0 + h - 0.18f - h * 0.10f, cz, r * 1.015f, r * 1.015f, h * 0.10f, 28, SIM_TILE_ORANGE, true, true);

    /* Side Cupola / Science Observation Window Bay (+Z) & Experiment Pallet (-Z) */
    sim_craft_add_box(m, cx, y0 + h * 0.50f, cz + r * 0.96f, r * 0.62f, fminf(h * 0.42f, 1.15f), 0.28f, SIM_TILE_STEEL);
    sim_craft_add_box(m, cx, y0 + h * 0.50f, cz + r * 1.08f, r * 0.44f, fminf(h * 0.28f, 0.72f), 0.10f, SIM_TILE_CAPSULE);
    sim_craft_add_box(m, cx, y0 + h * 0.50f, cz - r * 0.98f, r * 0.72f, fminf(h * 0.50f, 1.45f), 0.32f, SIM_TILE_INTERSTAGE);

    /* Twin White Thermal Rejection Radiator Panels + EVA Handrails on +/-X */
    if (is_large) {
        for (int s = -1; s <= 1; s += 2) {
            float sx = (float)s;
            sim_craft_add_box(m, cx + sx * (r + 0.42f), y0 + h * 0.50f, cz, 0.78f, h * 0.64f, 0.05f, SIM_TILE_TOWER_WHT);
            /* Longitudinal EVA astronaut handrail bars */
            Vec3f hr0 = { cx + sx * (r + 0.10f), y0 + h * 0.20f, cz + r * 0.42f };
            Vec3f hr1 = { cx + sx * (r + 0.10f), y0 + h * 0.80f, cz + r * 0.42f };
            sim_craft_add_strut(m, hr0, hr1, 0.025f, 4, SIM_TILE_ORANGE);
        }
        /* Compact High-Gain Telemetry Dish mounted on top shoulder */
        sim_craft_add_frustum(m, cx, y0 + h * 0.76f, cz + r * 1.06f, 0.06f, 0.34f, 0.14f, 12, SIM_TILE_HULL_WHITE, true, true);
    }
}

/* Pressurized Lunar / Deep-Space Habitat Base Module (Gold MLI + Airlock Porch + O2 Spheres + Windows) */
static inline void sim_craft_add_hab_module(SimCraftMesh *m, float cx, float y0, float cz,
                                            float r_bot, float r_top, float h) {
    float r = fmaxf(r_bot, r_top);
    /* Whipple micrometeoroid outer barrel wrapped in alternating gold MLI & white thermal blankets */
    sim_craft_add_frustum(m, cx, y0, cz, r * 1.03f, r * 1.03f, 0.22f, 28, SIM_TILE_STEEL, true, true);
    sim_craft_add_frustum(m, cx, y0 + 0.20f, cz, r, r, h * 0.28f, 28, SIM_TILE_ORANGE, true, true);
    sim_craft_add_frustum(m, cx, y0 + 0.20f + h * 0.28f, cz, r * 1.015f, r * 1.015f, h * 0.42f, 28, SIM_TILE_HULL_WHITE, true, true);
    sim_craft_add_frustum(m, cx, y0 + 0.20f + h * 0.70f, cz, r, r, h * 0.30f - 0.40f, 28, SIM_TILE_ORANGE, true, true);
    sim_craft_add_frustum(m, cx, y0 + h - 0.22f, cz, r * 1.03f, r * 1.03f, 0.22f, 28, SIM_TILE_STEEL, true, true);

    /* Forward Airlock Vestibule Hatch (+Z) + Twin Side Crew Observation Windows (+/-X) */
    sim_craft_add_box(m, cx, y0 + h * 0.42f, cz + r * 1.02f, r * 0.72f, h * 0.46f, 0.42f, SIM_TILE_STEEL);
    sim_craft_add_box(m, cx, y0 + h * 0.44f, cz + r * 1.24f, r * 0.50f, h * 0.34f, 0.08f, SIM_TILE_INTERSTAGE);
    sim_craft_add_box(m, cx, y0 + h * 0.52f, cz + r * 1.28f, r * 0.22f, 0.26f, 0.05f, SIM_TILE_CAPSULE);
    for (int s = -1; s <= 1; s += 2) {
        sim_craft_add_box(m, cx + (float)s * (r * 0.98f), y0 + h * 0.54f, cz, 0.14f, 0.56f, 0.72f, SIM_TILE_STEEL);
        sim_craft_add_box(m, cx + (float)s * (r * 1.04f), y0 + h * 0.54f, cz, 0.06f, 0.40f, 0.54f, SIM_TILE_CAPSULE);
    }

    /* 4 External Pressurized Oxygen / Water ECLSS Cryo Spheres tucked along aft bulkhead (-Z) */
    for (int k = 0; k < 4; ++k) {
        float sx = ((k & 1) ? 1.0f : -1.0f) * (r * 0.40f);
        float sy = y0 + h * ((k < 2) ? 0.32f : 0.68f);
        sim_craft_add_sphere(m, cx + sx, sy, cz - r * 1.04f, r * 0.24f, 6, 10, SIM_TILE_CRYO_TANK);
    }
}

/* Ultra-Detailed Crew Capsules, Apollo LM Lander Cabins & Gold-MLI Autonomous Probe Cores */
static inline void sim_craft_add_capsule_detailed(SimCraftMesh *m, float cx, float y0, float cz,
                                                  float r_bot, float r_top, float h) {
    /* Archetype 1: Compact Autonomous Satellite / Probe Core (OKTO / Voyager style) */
    if (h < 0.85f) {
        sim_craft_add_frustum(m, cx, y0, cz, r_bot * 1.02f, r_bot * 1.02f, h * 0.16f, 8, SIM_TILE_STEEL, true, true);
        sim_craft_add_frustum(m, cx, y0 + h * 0.14f, cz, r_bot, r_top, h * 0.72f, 8, SIM_TILE_ORANGE, true, true);
        sim_craft_add_frustum(m, cx, y0 + h * 0.84f, cz, r_top * 1.02f, r_top * 1.02f, h * 0.16f, 8, SIM_TILE_STEEL, true, true);
        /* Star-tracker optical baffle + top mini HGA dish + 4 telemetry whip antennas */
        sim_craft_add_frustum(m, cx, y0 + h, cz, r_top * 0.14f, r_top * 0.58f, 0.18f, 12, SIM_TILE_HULL_WHITE, true, true);
        for (int k = 0; k < 4; ++k) {
            double a = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)k;
            float ca = (float)cos(a), sa = (float)sin(a);
            Vec3f p0 = { cx + r_top * 0.90f * ca, y0 + h * 0.85f, cz + r_top * 0.90f * sa };
            Vec3f p1 = { cx + (r_top + 0.45f) * ca, y0 + h + 0.35f, cz + (r_top + 0.45f) * sa };
            sim_craft_add_strut(m, p0, p1, 0.015f, 4, SIM_TILE_STEEL);
        }
        return;
    }

    /* Archetype 2: Wide-Top Apollo LM-Style Lunar Lander Cabin (Mk2 Lander Can) */
    if (r_top > r_bot * 0.70f) {
        sim_craft_add_frustum(m, cx, y0, cz, r_bot, r_bot * 0.98f, h * 0.28f, 12, SIM_TILE_ORANGE, true, true);
        sim_craft_add_frustum(m, cx, y0 + h * 0.28f, cz, r_bot * 0.98f, r_top, h * 0.58f, 12, SIM_TILE_HULL_WHITE, true, true);
        sim_craft_add_docking_port(m, cx, y0 + h * 0.84f, cz, r_top * 0.65f, r_top * 0.58f, h * 0.18f);
        /* Twin slanted Apollo LM forward observation windows + crew hatch + porch rail */
        for (int s = -1; s <= 1; s += 2) {
            sim_craft_add_box(m, cx + (float)s * (r_bot * 0.36f), y0 + h * 0.64f, cz + r_bot * 0.92f,
                              r_bot * 0.28f, h * 0.18f, 0.10f, SIM_TILE_CAPSULE);
        }
        sim_craft_add_box(m, cx, y0 + h * 0.38f, cz + r_bot * 0.95f, r_bot * 0.46f, h * 0.32f, 0.14f, SIM_TILE_INTERSTAGE);
        /* 4 Authentic 4-Nozzle Apollo LM RCS Quads on outer corners */
        for (int q = 0; q < 4; ++q) {
            double qa = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)q;
            float ca = (float)cos(qa), sa = (float)sin(qa);
            sim_craft_add_rcs_quad(m, cx + r_bot * 0.96f * ca, y0 + h * 0.56f, cz + r_bot * 0.96f * sa,
                                   ca, sa, sim_clampf(r_bot * 0.14f, 0.12f, 0.22f));
        }
        return;
    }

    /* Archetype 3: Conical Orion / Crew Dragon / Apollo Command Module */
    float sm_h   = h * 0.20f;
    float cap_h  = h * 0.68f;
    float dock_h = h * 0.12f;
    float r_mid  = r_bot * 0.97f;
    float r_neck = fmaxf(r_top * 1.25f, r_bot * 0.32f);

    /* 1. Service Module Adapter Collar + Umbilical Panel + 4 True 4-Nozzle RCS Thruster Quads */
    sim_craft_add_frustum(m, cx, y0, cz, r_bot, r_mid, sm_h, 32, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, cx, y0 + sm_h - 0.08f, cz, r_mid * 1.02f, r_mid * 1.02f, 0.10f, 32, SIM_TILE_STEEL, true, true);
    sim_craft_add_box(m, cx, y0 + sm_h * 0.52f, cz - r_mid * 0.98f, r_mid * 0.34f, sm_h * 0.62f, 0.12f, SIM_TILE_STEEL);
    for (int q = 0; q < 4; ++q) {
        double qa = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)q;
        float ca = (float)cos(qa), sa = (float)sin(qa);
        sim_craft_add_rcs_quad(m, cx + r_mid * 0.96f * ca, y0 + sm_h * 0.52f, cz + r_mid * 0.96f * sa,
                               ca, sa, sim_clampf(r_bot * 0.12f, 0.09f, 0.24f));
    }

    /* 2. Conical Crew Pressure Vessel (32-seg smooth hull) */
    sim_craft_add_frustum(m, cx, y0 + sm_h, cz, r_mid, r_neck, cap_h, 32, SIM_TILE_CAPSULE, true, true);

    /* 3. Beveled Cockpit Observation Windows (Front Pilot Pair + 2 Side Viewports) & Recessed Crew Hatch! */
    float slope_r = r_mid - r_neck;
    float sl_len  = sqrtf(slope_r * slope_r + cap_h * cap_h + 1e-6f);
    float sin_s   = slope_r / sl_len;
    float cos_s   = cap_h   / sl_len;

    /* Forward pilot windows at +Z (y = 60% of cabin) + 2 side windows at +/-70 deg */
    static const float win_ang[3] = { 0.0f, 1.22f, -1.22f };
    for (int w = 0; w < 3; ++w) {
        float sa = sinf(win_ang[w]), ca = cosf(win_ang[w]);
        float wt = (w == 0) ? 0.56f : 0.46f;
        float rw = sim_lerpf(r_mid, r_neck, wt);
        float yw = y0 + sm_h + cap_h * wt;
        Vec3f w_nrm = { sa * cos_s, sin_s, ca * cos_s };
        Vec3f w_up  = { -sa * sin_s, cos_s, -ca * sin_s };
        Vec3f w_tan = { ca, 0.0f, -sa };
        Vec3f wc    = { cx + sa * (rw + 0.015f), yw, cz + ca * (rw + 0.015f) };
        float ww = r_bot * ((w == 0) ? 0.26f : 0.18f);
        float wh = cap_h * 0.13f;
        sim_craft_add_obox(m, wc, w_nrm, w_up, w_tan, 0.045f, wh * 1.18f, ww * 1.18f, SIM_TILE_STEEL);
        Vec3f wg = { wc.x + w_nrm.x * 0.025f, wc.y + w_nrm.y * 0.025f, wc.z + w_nrm.z * 0.025f };
        sim_craft_add_obox(m, wg, w_nrm, w_up, w_tan, 0.028f, wh * 0.88f, ww * 0.88f, SIM_TILE_INTERSTAGE);
    }

    /* Side Crew Ingress Hatch at +180 deg (-Z) with titanium perimeter frame & handle */
    {
        float ht = 0.38f;
        float rh = sim_lerpf(r_mid, r_neck, ht);
        float yh = y0 + sm_h + cap_h * ht;
        Vec3f h_nrm = { 0.0f, sin_s, -cos_s };
        Vec3f h_up  = { 0.0f, cos_s,  sin_s };
        Vec3f h_tan = { -1.0f, 0.0f,  0.0f };
        Vec3f hc    = { cx, yh, cz - (rh + 0.018f) };
        sim_craft_add_obox(m, hc, h_nrm, h_up, h_tan, 0.05f, cap_h * 0.24f, r_bot * 0.26f, SIM_TILE_STEEL);
        Vec3f hi = { hc.x + h_nrm.x * 0.026f, hc.y + h_nrm.y * 0.026f, hc.z + h_nrm.z * 0.026f };
        sim_craft_add_obox(m, hi, h_nrm, h_up, h_tan, 0.03f, cap_h * 0.19f, r_bot * 0.21f, SIM_TILE_HULL_WHITE);
    }

    /* 4. Top NASA IDSS Docking Collar + S-Band Telemetry Whip Antenna */
    sim_craft_add_docking_port(m, cx, y0 + sm_h + cap_h, cz, r_neck * 0.96f, r_top * 0.95f, dock_h);
    Vec3f ant0 = { cx + r_neck * 0.88f, y0 + sm_h + cap_h * 0.92f, cz };
    Vec3f ant1 = { cx + r_neck * 1.18f, y0 + h + 0.35f,            cz };
    sim_craft_add_strut(m, ant0, ant1, 0.018f, 4, SIM_TILE_STEEL);
}

/* Authentic NERVA / DRACO Nuclear Thermal Rocket Engine (Reactor Drum + Shadow Shield + Long Carbon Bell) */
static inline void sim_craft_add_nuclear_engine(SimCraftMesh *m, float cx, float y0, float cz,
                                                float r_bot, float r_top, float h,
                                                float gp, float gy) {
    /* 1. Tungsten Shadow Radiation Shield Disc + Reactor Pressure Vessel Drum */
    float h_shield = h * 0.14f;
    float h_react  = h * 0.32f;
    float h_bell   = h * 0.56f;
    float y_react  = y0 + h_bell;
    float y_shield = y_react + h_react - 0.04f;
    float r_react  = r_top * 0.78f;

    sim_craft_add_frustum(m, cx, y_shield, cz, r_top * 0.98f, r_top, h_shield, 24, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, cx, y_react,  cz, r_react, r_react * 1.04f, h_react, 24, SIM_TILE_STEEL, true, true);
    /* Yellow-gold nuclear warning band + 8 external control-drum actuator housings around reactor */
    sim_craft_add_frustum(m, cx, y_react + h_react * 0.42f, cz, r_react * 1.045f, r_react * 1.045f, h_react * 0.16f, 24, SIM_TILE_ORANGE, true, true);
    for (int k = 0; k < 8; ++k) {
        double a = 2.0 * SIM_PI * (double)k / 8.0;
        float ca = (float)cos(a), sa = (float)sin(a);
        sim_craft_add_frustum(m, cx + r_react * 1.02f * ca, y_react + 0.06f, cz + r_react * 1.02f * sa,
                              r_react * 0.11f, r_react * 0.11f, h_react * 0.88f, 6, SIM_TILE_INTERSTAGE, true, true);
    }

    /* 2. Extra-Long High-Expansion Liquid-Hydrogen Carbon-Carbon Nozzle + Turbopump Loop */
    sim_craft_add_parabolic_nozzle_tvc(m, cx, y0, cz, r_bot * 0.82f, h_bell, 20, gp, gy);
    sim_craft_add_engine_plumbing(m, cx, y0, cz, r_bot * 0.82f, h_bell, r_react, true, false);
}

/* Authentic Dawn / Hall-Effect Deep-Space Ion Thruster (Xenon Collar + Ceramic Channel + Cathode) */
static inline void sim_craft_add_ion_engine(SimCraftMesh *m, float cx, float y0, float cz,
                                            float r_bot, float r_top, float h) {
    float r = fmaxf(r_bot, r_top);
    /* Power-processing unit collar + xenon feed manifold */
    sim_craft_add_frustum(m, cx, y0 + h * 0.44f, cz, r * 0.96f, r, h * 0.56f, 20, SIM_TILE_STEEL, true, true);
    /* Concentric magnetic keeper outer shroud + glowing ceramic Hall discharge channel */
    sim_craft_add_frustum(m, cx, y0 + h * 0.06f, cz, r * 0.92f, r * 0.96f, h * 0.38f, 20, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, cx, y0,             cz, r * 0.72f, r * 0.78f, h * 0.14f, 20, SIM_TILE_SOLAR_CELL, true, true);
    /* Central hollow cathode neutralizer + 6 radial magnetic pole radiator fins */
    sim_craft_add_frustum(m, cx, y0 - 0.04f, cz, r * 0.18f, r * 0.24f, h * 0.36f, 10, SIM_TILE_ORANGE, true, true);
    for (int k = 0; k < 6; ++k) {
        double a = 2.0 * SIM_PI * (double)k / 6.0;
        float ca = (float)cos(a), sa = (float)sin(a);
        Vec3f fr = { ca, 0.0f, sa };
        Vec3f ft = { -sa, 0.0f, ca };
        Vec3f up = { 0.0f, 1.0f, 0.0f };
        Vec3f fc = { cx + ca * (r * 1.02f), y0 + h * 0.52f, cz + sa * (r * 1.02f) };
        sim_craft_add_obox(m, fc, fr, up, ft, r * 0.16f, h * 0.34f, 0.025f, SIM_TILE_STEEL);
    }
}

/* Faceted angular 3D planetary rock / cryo-ice / volcanic boulder (tagged tangent.w = -4.5 - surfType) */
static inline void sim_craft_add_rock_boulder(SimCraftMesh *m, float cx, float cy, float cz,
                                              float rx, float ry, float rz,
                                              uint32_t seed, int surf_type) {
    const uint32_t stacks = 5U;
    const uint32_t slices = 9U;
    uint32_t base = m->vertex_count;
    float tag_w = -4.5f - (float)surf_type;

    for (uint32_t iy = 0; iy <= stacks; ++iy) {
        float v = (float)iy / (float)stacks;
        float theta = v * (float)SIM_PI;
        float st = sinf(theta), ct = cosf(theta);
        for (uint32_t ix = 0; ix <= slices; ++ix) {
            uint32_t ix_w = (ix == slices) ? 0U : ix;
            float u = (float)ix_w / (float)slices;
            float phi = u * (float)(2.0 * SIM_PI);
            float dx = st * cosf(phi);
            float dy = ct;
            float dz = st * sinf(phi);

            /* Angular multi-frequency rock faceting unique per boulder seed */
            float ph1 = (float)(seed & 63U) * 0.37f;
            float ph2 = (float)((seed >> 6) & 63U) * 0.51f;
            float n = 0.76f
                    + 0.16f * sinf(dx * 3.2f + dy * 2.5f + ph1) * cosf(dz * 2.9f - ph2)
                    + 0.12f * cosf(dx * 5.4f - dz * 4.7f + ph2)
                    + 0.08f * sinf(dy * 6.8f + ph1);
            if (dy < -0.35f) n *= 0.78f; /* Slightly flatter base so boulders seat naturally */

            SimCraftVertex *vt = &m->vertices[m->vertex_count++];
            vt->pos[0] = cx + dx * rx * n;
            vt->pos[1] = cy + dy * ry * n;
            vt->pos[2] = cz + dz * rz * n;
            vt->normal[0] = dx;
            vt->normal[1] = dy;
            vt->normal[2] = dz;
            vt->tangent[0] = -sinf(phi);
            vt->tangent[1] = 0.0f;
            vt->tangent[2] = cosf(phi);
            vt->tangent[3] = tag_w;
            vt->uv[0] = u;
            vt->uv[1] = v;
        }
    }

    for (uint32_t iy = 0; iy < stacks; ++iy) {
        for (uint32_t ix = 0; ix < slices; ++ix) {
            uint32_t a = base + iy * (slices + 1U) + ix;
            uint32_t b = a + (slices + 1U);
            m->indices[m->index_count++] = a;
            m->indices[m->index_count++] = b + 1U;
            m->indices[m->index_count++] = a + 1U;
            m->indices[m->index_count++] = a;
            m->indices[m->index_count++] = b;
            m->indices[m->index_count++] = b + 1U;
        }
    }
}

/* Twisted, charred 3D rocket hull wreckage fragments (4 distinct structural silhouettes) */
static inline void sim_craft_add_wreck_chunk(SimCraftMesh *m, const SimPartSpec *p) {
    int variant = ((int)p->top_radius_m) & 3;
    float r = fmaxf(p->radius_m, 0.55f);
    float h = fmaxf(p->height_m, 0.90f);
    SimCraftTileId hull_tile = (p->color[0] > 0.75f && p->color[1] < 0.55f) ? SIM_TILE_ORANGE
                             : ((p->color[0] < 0.30f) ? SIM_TILE_INTERSTAGE : SIM_TILE_HULL_WHITE);

    if (variant == 0) {
        /* 0: Crushed rocket engine bell + torn turbopump manifold & bent pipes */
        sim_craft_add_parabolic_nozzle_tvc(m, 0.0f, 0.0f, 0.0f, r * 0.85f, h * 0.78f, 12, 0.22f, -0.18f);
        sim_craft_add_box(m, 0.12f * r, h * 0.82f, -0.08f * r, r * 1.15f, h * 0.26f, r * 0.95f, SIM_TILE_INTERSTAGE);
        Vec3f p0 = { -r * 0.6f, h * 0.3f, 0.2f * r }, p1 = { r * 0.7f, h * 0.98f, -0.35f * r };
        sim_craft_add_strut(m, p0, p1, r * 0.09f, 6, SIM_TILE_STEEL);
    } else if (variant == 1) {
        /* 1: Torn curved propellant tank fuselage plate + jagged exposed internal stringer ribs */
        Vec3f c0 = { 0.0f, h * 0.45f, 0.0f };
        Vec3f ax = { 0.94f, 0.18f, -0.29f }, ay = { -0.16f, 0.98f, 0.10f }, az = { 0.30f, -0.05f, 0.95f };
        sim_craft_add_obox(m, c0, ax, ay, az, r * 1.75f, h * 0.44f, r * 0.22f, hull_tile);
        Vec3f c1 = { r * 0.48f, h * 0.58f, r * 0.32f };
        Vec3f bx = { 0.62f, -0.22f, 0.75f }, by = { 0.20f, 0.97f, 0.12f }, bz = { -0.76f, 0.08f, 0.65f };
        sim_craft_add_obox(m, c1, bx, by, bz, r * 1.15f, h * 0.36f, r * 0.16f, SIM_TILE_STEEL);
        Vec3f s0 = { -r * 0.8f, h * 0.12f, -r * 0.2f }, s1 = { r * 0.95f, h * 0.92f, r * 0.45f };
        Vec3f s2 = { -r * 0.5f, h * 0.85f,  r * 0.3f }, s3 = { r * 0.70f, h * 0.15f, -r * 0.35f };
        sim_craft_add_strut(m, s0, s1, r * 0.07f, 6, SIM_TILE_INTERSTAGE);
        sim_craft_add_strut(m, s2, s3, r * 0.06f, 6, SIM_TILE_STEEL);
    } else if (variant == 2) {
        /* 2: Shattered interstage ring bulkhead + torn flange + protruding cables/trusses */
        sim_craft_add_frustum(m, 0.0f, 0.0f, 0.0f, r * 0.95f, r * 0.82f, h * 0.48f, 10, SIM_TILE_INTERSTAGE, true, true);
        sim_craft_add_box(m, r * 0.55f, h * 0.42f, 0.0f, r * 0.85f, h * 0.52f, r * 0.28f, hull_tile);
        Vec3f t0 = { -r * 0.6f, h * 0.25f, 0.0f }, t1 = { -r * 1.1f, h * 0.95f, r * 0.35f };
        Vec3f t2 = {  r * 0.3f, h * 0.25f, -r * 0.5f }, t3 = { r * 0.8f, h * 1.02f, -r * 0.9f };
        sim_craft_add_strut(m, t0, t1, r * 0.08f, 6, SIM_TILE_STEEL);
        sim_craft_add_strut(m, t2, t3, r * 0.07f, 6, SIM_TILE_ORANGE);
    } else {
        /* 3: Cracked capsule/fairing nose shell + sheared avionics box */
        sim_craft_add_frustum(m, 0.0f, 0.0f, 0.0f, r * 0.92f, r * 0.36f, h * 0.86f, 9, SIM_TILE_CAPSULE, true, true);
        sim_craft_add_box(m, -r * 0.35f, h * 0.30f, r * 0.35f, r * 0.55f, h * 0.32f, r * 0.48f, SIM_TILE_STEEL);
        Vec3f a0 = { 0.0f, h * 0.72f, 0.0f }, a1 = { r * 0.65f, h * 1.15f, -r * 0.40f };
        sim_craft_add_strut(m, a0, a1, r * 0.055f, 6, SIM_TILE_STEEL);
    }
}


/* ============================================================================
 * Authentic Round 3D Planetary Rover Wheels & Articulated Rocker-Bogie Builder
 *   - True 20-segment hollow titanium/aluminum wheel rims (outer wall + inner barrel + side flanges)
 *   - 3 Space-Agency Wheel Designs:
 *       0 = Lunokhod-X1 (titanium mesh rim, 12 chevron grousers, 8 radial wire spokes, gold hub)
 *       1 = Perseverance-X (wide JPL aluminum barrel, 14 angled grousers, 6 S-curved titanium spokes)
 *       2 = Europa Cryo-Rover (reinforced steel rim, 12 spiked ice cleats, 6 heavy Y-spokes)
 *   - Independent 6-wheel rocker-bogie linkage + differential equalizer bar!
 * ============================================================================ */

static inline void sim_craft_add_hollow_wheel_rim(SimCraftMesh *m,
                                                  Vec3f center, Vec3f ax, Vec3f u_dir, Vec3f v_dir,
                                                  float r_outer, float r_inner, float width,
                                                  uint32_t segs, float spin_rad,
                                                  SimCraftTileId tread_tile, SimCraftTileId side_tile) {
    uint32_t need_v = (segs + 1U) * 8U;
    uint32_t need_i = segs * 24U;
    if (!sim_craft_mesh_reserve(m, need_v, need_i)) return;

    float hw = width * 0.5f;

    /* 1. Outer cylindrical tire barrel (outward radial normals) */
    uint32_t b_out = m->vertex_count;
    for (uint32_t i = 0; i <= segs; ++i) {
        float u_t = (float)i / (float)segs;
        float a = spin_rad + u_t * (float)(2.0 * SIM_PI);
        float ca = cosf(a), sa = sinf(a);
        Vec3f r_hat = { u_dir.x * ca + v_dir.x * sa, u_dir.y * ca + v_dir.y * sa, u_dir.z * ca + v_dir.z * sa };
        Vec3f t_hat = { -u_dir.x * sa + v_dir.x * ca, -u_dir.y * sa + v_dir.y * ca, -u_dir.z * sa + v_dir.z * ca };

        float u0, v0, u1, v1;
        sim_craft_tile_uv(tread_tile, u_t, 0.0f, &u0, &v0);
        sim_craft_tile_uv(tread_tile, u_t, 1.0f, &u1, &v1);

        SimCraftVertex *vl = &m->vertices[m->vertex_count++];
        vl->pos[0] = center.x - ax.x * hw + r_hat.x * r_outer;
        vl->pos[1] = center.y - ax.y * hw + r_hat.y * r_outer;
        vl->pos[2] = center.z - ax.z * hw + r_hat.z * r_outer;
        vl->normal[0] = r_hat.x; vl->normal[1] = r_hat.y; vl->normal[2] = r_hat.z;
        vl->tangent[0] = t_hat.x; vl->tangent[1] = t_hat.y; vl->tangent[2] = t_hat.z; vl->tangent[3] = 1.0f;
        vl->uv[0] = u0; vl->uv[1] = v0;

        SimCraftVertex *vr = &m->vertices[m->vertex_count++];
        vr->pos[0] = center.x + ax.x * hw + r_hat.x * r_outer;
        vr->pos[1] = center.y + ax.y * hw + r_hat.y * r_outer;
        vr->pos[2] = center.z + ax.z * hw + r_hat.z * r_outer;
        vr->normal[0] = r_hat.x; vr->normal[1] = r_hat.y; vr->normal[2] = r_hat.z;
        vr->tangent[0] = t_hat.x; vr->tangent[1] = t_hat.y; vr->tangent[2] = t_hat.z; vr->tangent[3] = 1.0f;
        vr->uv[0] = u1; vr->uv[1] = v1;
    }
    for (uint32_t i = 0; i < segs; ++i) {
        uint32_t p0 = b_out + i * 2U;
        m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 1U; m->indices[m->index_count++] = p0 + 3U;
        m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 3U; m->indices[m->index_count++] = p0 + 2U;
    }

    /* 2. Inner cylindrical rim barrel (inward radial normals -> hollow wheel!) */
    uint32_t b_in = m->vertex_count;
    for (uint32_t i = 0; i <= segs; ++i) {
        float u_t = (float)i / (float)segs;
        float a = spin_rad + u_t * (float)(2.0 * SIM_PI);
        float ca = cosf(a), sa = sinf(a);
        Vec3f r_hat = { u_dir.x * ca + v_dir.x * sa, u_dir.y * ca + v_dir.y * sa, u_dir.z * ca + v_dir.z * sa };
        Vec3f t_hat = { -u_dir.x * sa + v_dir.x * ca, -u_dir.y * sa + v_dir.y * ca, -u_dir.z * sa + v_dir.z * ca };

        float u0, v0, u1, v1;
        sim_craft_tile_uv(side_tile, u_t, 0.0f, &u0, &v0);
        sim_craft_tile_uv(side_tile, u_t, 1.0f, &u1, &v1);

        SimCraftVertex *vl = &m->vertices[m->vertex_count++];
        vl->pos[0] = center.x - ax.x * hw + r_hat.x * r_inner;
        vl->pos[1] = center.y - ax.y * hw + r_hat.y * r_inner;
        vl->pos[2] = center.z - ax.z * hw + r_hat.z * r_inner;
        vl->normal[0] = -r_hat.x; vl->normal[1] = -r_hat.y; vl->normal[2] = -r_hat.z;
        vl->tangent[0] = t_hat.x; vl->tangent[1] = t_hat.y; vl->tangent[2] = t_hat.z; vl->tangent[3] = 1.0f;
        vl->uv[0] = u0; vl->uv[1] = v0;

        SimCraftVertex *vr = &m->vertices[m->vertex_count++];
        vr->pos[0] = center.x + ax.x * hw + r_hat.x * r_inner;
        vr->pos[1] = center.y + ax.y * hw + r_hat.y * r_inner;
        vr->pos[2] = center.z + ax.z * hw + r_hat.z * r_inner;
        vr->normal[0] = -r_hat.x; vr->normal[1] = -r_hat.y; vr->normal[2] = -r_hat.z;
        vr->tangent[0] = t_hat.x; vr->tangent[1] = t_hat.y; vr->tangent[2] = t_hat.z; vr->tangent[3] = 1.0f;
        vr->uv[0] = u1; vr->uv[1] = v1;
    }
    for (uint32_t i = 0; i < segs; ++i) {
        uint32_t p0 = b_in + i * 2U;
        m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 3U; m->indices[m->index_count++] = p0 + 1U;
        m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 2U; m->indices[m->index_count++] = p0 + 3U;
    }

    /* 3. Left & Right Annular Rim Flanges (closes rim wall cleanly on both sides) */
    for (int side = -1; side <= 1; side += 2) {
        float sgn = (float)side;
        Vec3f n_s = { ax.x * sgn, ax.y * sgn, ax.z * sgn };
        uint32_t b_fl = m->vertex_count;
        for (uint32_t i = 0; i <= segs; ++i) {
            float u_t = (float)i / (float)segs;
            float a = spin_rad + u_t * (float)(2.0 * SIM_PI);
            float ca = cosf(a), sa = sinf(a);
            Vec3f r_hat = { u_dir.x * ca + v_dir.x * sa, u_dir.y * ca + v_dir.y * sa, u_dir.z * ca + v_dir.z * sa };
            float u0, v0, u1, v1;
            sim_craft_tile_uv(side_tile, 0.5f + 0.45f * ca, 0.5f + 0.45f * sa, &u0, &v0);
            sim_craft_tile_uv(side_tile, 0.5f + 0.35f * ca, 0.5f + 0.35f * sa, &u1, &v1);

            SimCraftVertex *vo = &m->vertices[m->vertex_count++];
            vo->pos[0] = center.x + n_s.x * hw + r_hat.x * r_outer;
            vo->pos[1] = center.y + n_s.y * hw + r_hat.y * r_outer;
            vo->pos[2] = center.z + n_s.z * hw + r_hat.z * r_outer;
            vo->normal[0] = n_s.x; vo->normal[1] = n_s.y; vo->normal[2] = n_s.z;
            vo->tangent[0] = u_dir.x; vo->tangent[1] = u_dir.y; vo->tangent[2] = u_dir.z; vo->tangent[3] = 1.0f;
            vo->uv[0] = u0; vo->uv[1] = v0;

            SimCraftVertex *vi = &m->vertices[m->vertex_count++];
            vi->pos[0] = center.x + n_s.x * hw + r_hat.x * r_inner;
            vi->pos[1] = center.y + n_s.y * hw + r_hat.y * r_inner;
            vi->pos[2] = center.z + n_s.z * hw + r_hat.z * r_inner;
            vi->normal[0] = n_s.x; vi->normal[1] = n_s.y; vi->normal[2] = n_s.z;
            vi->tangent[0] = u_dir.x; vi->tangent[1] = u_dir.y; vi->tangent[2] = u_dir.z; vi->tangent[3] = 1.0f;
            vi->uv[0] = u1; vi->uv[1] = v1;
        }
        for (uint32_t i = 0; i < segs; ++i) {
            uint32_t p0 = b_fl + i * 2U;
            if (side > 0) {
                m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 1U; m->indices[m->index_count++] = p0 + 3U;
                m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 3U; m->indices[m->index_count++] = p0 + 2U;
            } else {
                m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 3U; m->indices[m->index_count++] = p0 + 1U;
                m->indices[m->index_count++] = p0;      m->indices[m->index_count++] = p0 + 2U; m->indices[m->index_count++] = p0 + 3U;
            }
        }
    }
}

static inline void sim_craft_add_wheel_hub_drum(SimCraftMesh *m,
                                                Vec3f center, Vec3f ax, Vec3f u_dir, Vec3f v_dir,
                                                float rad, float width, uint32_t segs, float spin_rad,
                                                SimCraftTileId barrel_tile, SimCraftTileId cap_tile) {
    uint32_t need_v = (segs + 1U) * 4U + 2U;
    uint32_t need_i = segs * 12U;
    if (!sim_craft_mesh_reserve(m, need_v, need_i)) return;
    float hw = width * 0.5f;

    uint32_t b_bar = m->vertex_count;
    for (uint32_t i = 0; i <= segs; ++i) {
        float u_t = (float)i / (float)segs;
        float a = spin_rad + u_t * (float)(2.0 * SIM_PI);
        float ca = cosf(a), sa = sinf(a);
        Vec3f r_hat = { u_dir.x * ca + v_dir.x * sa, u_dir.y * ca + v_dir.y * sa, u_dir.z * ca + v_dir.z * sa };
        float u0, v0, u1, v1;
        sim_craft_tile_uv(barrel_tile, u_t, 0.0f, &u0, &v0);
        sim_craft_tile_uv(barrel_tile, u_t, 1.0f, &u1, &v1);

        SimCraftVertex *vl = &m->vertices[m->vertex_count++];
        vl->pos[0] = center.x - ax.x * hw + r_hat.x * rad;
        vl->pos[1] = center.y - ax.y * hw + r_hat.y * rad;
        vl->pos[2] = center.z - ax.z * hw + r_hat.z * rad;
        vl->normal[0] = r_hat.x; vl->normal[1] = r_hat.y; vl->normal[2] = r_hat.z;
        vl->tangent[0] = u_dir.x; vl->tangent[1] = u_dir.y; vl->tangent[2] = u_dir.z; vl->tangent[3] = 1.0f;
        vl->uv[0] = u0; vl->uv[1] = v0;

        SimCraftVertex *vr = &m->vertices[m->vertex_count++];
        vr->pos[0] = center.x + ax.x * hw + r_hat.x * rad;
        vr->pos[1] = center.y + ax.y * hw + r_hat.y * rad;
        vr->pos[2] = center.z + ax.z * hw + r_hat.z * rad;
        vr->normal[0] = r_hat.x; vr->normal[1] = r_hat.y; vr->normal[2] = r_hat.z;
        vr->tangent[0] = u_dir.x; vr->tangent[1] = u_dir.y; vr->tangent[2] = u_dir.z; vr->tangent[3] = 1.0f;
        vr->uv[0] = u1; vr->uv[1] = v1;
    }
    for (uint32_t i = 0; i < segs; ++i) {
        uint32_t p0 = b_bar + i * 2U;
        m->indices[m->index_count++] = p0; m->indices[m->index_count++] = p0 + 1U; m->indices[m->index_count++] = p0 + 3U;
        m->indices[m->index_count++] = p0; m->indices[m->index_count++] = p0 + 3U; m->indices[m->index_count++] = p0 + 2U;
    }

    for (int side = -1; side <= 1; side += 2) {
        float sgn = (float)side;
        Vec3f n_s = { ax.x * sgn, ax.y * sgn, ax.z * sgn };
        uint32_t c_idx = m->vertex_count;
        float cu, cv;
        sim_craft_tile_uv(cap_tile, 0.5f, 0.5f, &cu, &cv);
        SimCraftVertex *vc = &m->vertices[m->vertex_count++];
        vc->pos[0] = center.x + n_s.x * hw; vc->pos[1] = center.y + n_s.y * hw; vc->pos[2] = center.z + n_s.z * hw;
        vc->normal[0] = n_s.x; vc->normal[1] = n_s.y; vc->normal[2] = n_s.z;
        vc->tangent[0] = u_dir.x; vc->tangent[1] = u_dir.y; vc->tangent[2] = u_dir.z; vc->tangent[3] = 1.0f;
        vc->uv[0] = cu; vc->uv[1] = cv;

        uint32_t rim_b = m->vertex_count;
        for (uint32_t i = 0; i <= segs; ++i) {
            float a = spin_rad + ((float)i / (float)segs) * (float)(2.0 * SIM_PI);
            float ca = cosf(a), sa = sinf(a);
            Vec3f r_hat = { u_dir.x * ca + v_dir.x * sa, u_dir.y * ca + v_dir.y * sa, u_dir.z * ca + v_dir.z * sa };
            float ru, rv;
            sim_craft_tile_uv(cap_tile, 0.5f + 0.42f * ca, 0.5f + 0.42f * sa, &ru, &rv);
            SimCraftVertex *vr = &m->vertices[m->vertex_count++];
            vr->pos[0] = vc->pos[0] + r_hat.x * rad;
            vr->pos[1] = vc->pos[1] + r_hat.y * rad;
            vr->pos[2] = vc->pos[2] + r_hat.z * rad;
            vr->normal[0] = n_s.x; vr->normal[1] = n_s.y; vr->normal[2] = n_s.z;
            vr->tangent[0] = u_dir.x; vr->tangent[1] = u_dir.y; vr->tangent[2] = u_dir.z; vr->tangent[3] = 1.0f;
            vr->uv[0] = ru; vr->uv[1] = rv;
        }
        for (uint32_t i = 0; i < segs; ++i) {
            if (side > 0) {
                m->indices[m->index_count++] = c_idx; m->indices[m->index_count++] = rim_b + i; m->indices[m->index_count++] = rim_b + i + 1U;
            } else {
                m->indices[m->index_count++] = c_idx; m->indices[m->index_count++] = rim_b + i + 1U; m->indices[m->index_count++] = rim_b + i;
            }
        }
    }
}

/* Builds one complete high-detail round 3D planetary rover wheel (variant 0=Lunokhod, 1=Perseverance, 2=Europa) */
static inline void sim_craft_add_rover_wheel(SimCraftMesh *m,
                                             Vec3f wc, Vec3f ax, Vec3f uy, Vec3f fz,
                                             float w_rad, float w_width, float spin,
                                             float side_sign, uint8_t var) {
    /* Orient wheel tangent plane so cross(uy, fz) aligns with ax */
    Vec3f u_dir = fz;
    Vec3f v_dir = uy;
    float r_in  = (var == 1U) ? (w_rad * 0.84f) : (w_rad * 0.81f);
    float r_hub = (var == 1U) ? (w_rad * 0.34f) : (w_rad * 0.31f);

    SimCraftTileId tread_tile = (var == 3U) ? SIM_TILE_STEEL
                              : ((var == 1U) ? SIM_TILE_NOZZLE : ((var == 2U) ? SIM_TILE_INTERSTAGE : SIM_TILE_NOZZLE));
    SimCraftTileId flange_tile = (var == 3U) ? SIM_TILE_INTERSTAGE
                               : ((var == 0U) ? SIM_TILE_STEEL : ((var == 1U) ? SIM_TILE_HULL_WHITE : SIM_TILE_STEEL));
    SimCraftTileId hub_tile = (var == 3U) ? SIM_TILE_ORANGE
                            : ((var == 0U) ? SIM_TILE_ORANGE : ((var == 1U) ? SIM_TILE_STEEL : SIM_TILE_HULL_WHITE));
    SimCraftTileId spoke_tile = (var == 3U) ? SIM_TILE_STEEL
                              : ((var == 0U) ? SIM_TILE_STEEL : ((var == 1U) ? SIM_TILE_ORANGE : SIM_TILE_STEEL));

    /* 1. Smooth 20-segment hollow cylindrical outer rim & side flanges */
    sim_craft_add_hollow_wheel_rim(m, wc, ax, u_dir, v_dir, w_rad * 0.96f, r_in, w_width, 20U, spin, tread_tile, flange_tile);

    /* 2. Central sealed electric hub-motor drum + outer bolted hubcap */
    sim_craft_add_wheel_hub_drum(m, wc, ax, u_dir, v_dir, r_hub, w_width * 0.92f, 12U, spin, SIM_TILE_INTERSTAGE, hub_tile);
    Vec3f cap_c = { wc.x + ax.x * (side_sign * w_width * 0.48f),
                    wc.y + ax.y * (side_sign * w_width * 0.48f),
                    wc.z + ax.z * (side_sign * w_width * 0.48f) };
    sim_craft_add_wheel_hub_drum(m, cap_c, ax, u_dir, v_dir, r_hub * 0.62f, 0.05f, 10U, spin, hub_tile, SIM_TILE_STEEL);

    /* 3. Circumferential Grousers / Chevron Treads / Cryo-Ice Spikes (spin visibly with tire!) */
    int n_grousers = (var == 1U) ? 14 : 12;
    float g_h = (var == 2U) ? 0.058f : ((var == 0U) ? 0.044f : 0.036f);
    float g_t = (var == 2U) ? 0.036f : 0.046f;
    float g_r = w_rad * 0.96f + g_h * 0.45f;
    for (int g = 0; g < n_grousers; ++g) {
        float th = spin + ((float)g / (float)n_grousers) * (float)(2.0 * SIM_PI);
        float ct = cosf(th), st = sinf(th);
        Vec3f r_hat = { u_dir.x * ct + v_dir.x * st, u_dir.y * ct + v_dir.y * st, u_dir.z * ct + v_dir.z * st };
        Vec3f t_hat = { -u_dir.x * st + v_dir.x * ct, -u_dir.y * st + v_dir.y * ct, -u_dir.z * st + v_dir.z * ct };
        Vec3f gc = { wc.x + r_hat.x * g_r, wc.y + r_hat.y * g_r, wc.z + r_hat.z * g_r };

        if (var == 1U) {
            /* Perseverance angled chevron grouser cleats */
            float skew = (g & 1) ? 0.24f : -0.24f;
            float ck = cosf(skew), sk = sinf(skew);
            Vec3f g_ax = { ax.x * ck + t_hat.x * sk, ax.y * ck + t_hat.y * sk, ax.z * ck + t_hat.z * sk };
            Vec3f g_tn = { t_hat.x * ck - ax.x * sk, t_hat.y * ck - ax.y * sk, t_hat.z * ck - ax.z * sk };
            sim_craft_add_obox(m, gc, g_ax, r_hat, g_tn, w_width * 0.98f, g_h, g_t, SIM_TILE_STEEL);
        } else {
            sim_craft_add_obox(m, gc, ax, r_hat, t_hat, w_width * 1.03f, g_h, g_t,
                               (var == 2U) ? SIM_TILE_HULL_WHITE : SIM_TILE_STEEL);
        }
    }

    /* 4. Interior Structural Spokes (Lunokhod 8 wire spokes / Perseverance 6 curved flexures / Europa 6 Y-spokes) */
    int n_spokes = (var == 0U) ? 8 : 6;
    float r_mid_sp = 0.5f * (r_hub + r_in);
    for (int s = 0; s < n_spokes; ++s) {
        float th = spin + ((float)s / (float)n_spokes) * (float)(2.0 * SIM_PI);
        float ct = cosf(th), st = sinf(th);
        Vec3f r_hat = { u_dir.x * ct + v_dir.x * st, u_dir.y * ct + v_dir.y * st, u_dir.z * ct + v_dir.z * st };
        Vec3f t_hat = { -u_dir.x * st + v_dir.x * ct, -u_dir.y * st + v_dir.y * ct, -u_dir.z * st + v_dir.z * ct };

        if (var == 1U) {
            /* Perseverance iconic S-curved titanium flexure spokes (2 bent segments per spoke!) */
            float th_m = th + 0.28f;
            float cm = cosf(th_m), sm = sinf(th_m);
            Vec3f r_mid = { u_dir.x * cm + v_dir.x * sm, u_dir.y * cm + v_dir.y * sm, u_dir.z * cm + v_dir.z * sm };
            Vec3f p0 = { wc.x + r_hat.x * (r_hub * 0.90f), wc.y + r_hat.y * (r_hub * 0.90f), wc.z + r_hat.z * (r_hub * 0.90f) };
            Vec3f pm = { wc.x + r_mid.x * r_mid_sp,        wc.y + r_mid.y * r_mid_sp,        wc.z + r_mid.z * r_mid_sp };
            Vec3f p1 = { wc.x + r_hat.x * (r_in * 1.01f),  wc.y + r_hat.y * (r_in * 1.01f),  wc.z + r_hat.z * (r_in * 1.01f) };
            sim_craft_add_strut(m, p0, pm, 0.024f, 6, spoke_tile);
            sim_craft_add_strut(m, pm, p1, 0.024f, 6, spoke_tile);
        } else if (var == 0U) {
            /* Lunokhod classic crossed bicycle-style double-flange titanium spokes */
            float ax_off = ((s & 1) ? 1.0f : -1.0f) * (w_width * 0.28f);
            Vec3f p0 = { wc.x + ax.x * ax_off + r_hat.x * (r_hub * 0.88f),
                         wc.y + ax.y * ax_off + r_hat.y * (r_hub * 0.88f),
                         wc.z + ax.z * ax_off + r_hat.z * (r_hub * 0.88f) };
            Vec3f p1 = { wc.x - ax.x * (ax_off * 0.65f) + r_hat.x * (r_in * 1.01f),
                         wc.y - ax.y * (ax_off * 0.65f) + r_hat.y * (r_in * 1.01f),
                         wc.z - ax.z * (ax_off * 0.65f) + r_hat.z * (r_in * 1.01f) };
            sim_craft_add_strut(m, p0, p1, 0.018f, 6, spoke_tile);
        } else {
            /* Europa Cryo-Rover sturdy machined spokes */
            Vec3f sc = { wc.x + r_hat.x * r_mid_sp, wc.y + r_hat.y * r_mid_sp, wc.z + r_hat.z * r_mid_sp };
            sim_craft_add_obox(m, sc, ax, r_hat, t_hat, w_width * 0.42f, (r_in - r_hub) * 1.05f, 0.048f, spoke_tile);
        }
    }
}

/* Detailed 6-Wheel Planetary Rover (0=Lunokhod-X1 Moon, 1=Perseverance-X Mars, 2=Europa Cryo)
 * with True Round 3D Wheels & Independent Articulated Rocker-Bogie Suspension! */
static inline void sim_craft_add_rover_mesh(SimCraftMesh *m, const SimVessel *v) {
    float steer = (float)v->rover_steer_rad;
    float spin_l = (float)((fabs(v->rover_wheel_spin_l) > 1e-6 || fabs(v->rover_wheel_spin_r) > 1e-6)
                               ? v->rover_wheel_spin_l : v->rover_wheel_phase);
    float spin_r = (float)((fabs(v->rover_wheel_spin_l) > 1e-6 || fabs(v->rover_wheel_spin_r) > 1e-6)
                               ? v->rover_wheel_spin_r : v->rover_wheel_phase);
    float sol_f = sim_clampf((float)v->solar_deploy, 0.0f, 1.0f);
    uint8_t var = v->rover_variant;

    if (var == 3U) {
        /* ==================== APOLLO LRV ("MOON BUGGY" — APOLLO 15 / 16 / 17) ==================== */
        sim_craft_add_box(m, 0.0f, 0.56f,  0.00f, 1.24f, 0.08f, 2.38f, SIM_TILE_STEEL);
        sim_craft_add_box(m, 0.0f, 0.52f,  0.00f, 1.14f, 0.05f, 2.26f, SIM_TILE_INTERSTAGE);
        for (int s = -1; s <= 1; s += 2) {
            float sx = (float)s * 0.62f;
            Vec3f f0 = { sx, 0.60f, -1.24f }, f1 = { sx, 0.60f, 1.32f };
            sim_craft_add_strut(m, f0, f1, 0.036f, 6, SIM_TILE_STEEL);
        }
        sim_craft_add_box(m, 0.0f, 0.58f,  1.38f, 1.16f, 0.07f, 0.08f, SIM_TILE_STEEL);
        sim_craft_add_box(m, 0.0f, 0.58f, -1.28f, 1.18f, 0.07f, 0.08f, SIM_TILE_STEEL);

        sim_craft_add_box(m,  0.26f, 0.78f, 1.02f, 0.44f, 0.36f, 0.52f, SIM_TILE_GOLD_MLI);
        sim_craft_add_box(m, -0.26f, 0.78f, 1.02f, 0.44f, 0.36f, 0.52f, SIM_TILE_GOLD_MLI);
        sim_craft_add_box(m,  0.00f, 0.97f, 1.02f, 0.94f, 0.04f, 0.48f, SIM_TILE_STEEL);

        for (int s = -1; s <= 1; s += 2) {
            float sx = (float)s * 0.34f;
            sim_craft_add_box(m, sx, 0.72f, -0.14f, 0.50f, 0.07f, 0.54f, SIM_TILE_STEEL);
            sim_craft_add_box(m, sx, 1.08f, -0.42f, 0.48f, 0.64f, 0.07f, SIM_TILE_HULL_WHITE);
            sim_craft_add_box(m, sx + (float)s * 0.26f, 0.88f, -0.10f, 0.05f, 0.05f, 0.54f, SIM_TILE_STEEL);
            sim_craft_add_box(m, sx, 0.62f,  0.48f, 0.42f, 0.05f, 0.28f, SIM_TILE_INTERSTAGE);

            /* Seated Apollo A7L Spacesuit Astronaut w/ Gold Visor & PLSS */
            sim_craft_add_box(m, sx, 1.18f, -0.30f, 0.32f, 0.46f, 0.18f, SIM_TILE_HULL_WHITE);
            sim_craft_add_box(m, sx, 1.43f, -0.30f, 0.26f, 0.09f, 0.14f, SIM_TILE_INTERSTAGE);
            sim_craft_add_frustum(m, sx, 0.78f, -0.06f, 0.20f, 0.18f, 0.50f, 10, SIM_TILE_HULL_WHITE, true, true);
            sim_craft_add_box(m, sx, 0.84f,  0.18f, 0.30f, 0.16f, 0.36f, SIM_TILE_HULL_WHITE);
            sim_craft_add_box(m, sx, 0.72f,  0.44f, 0.28f, 0.24f, 0.18f, SIM_TILE_STEEL);
            sim_craft_add_sphere(m, sx, 1.44f, -0.04f, 0.165f, 8, 12, SIM_TILE_HULL_WHITE);
            sim_craft_add_sphere(m, sx, 1.44f,  0.045f, 0.125f, 6, 10, SIM_TILE_GOLD_MLI);
            if (s > 0) {
                sim_craft_add_box(m, sx, 1.59f, -0.04f, 0.06f, 0.04f, 0.22f, SIM_TILE_TOWER_RED);
            }
        }

        sim_craft_add_box(m, 0.0f, 0.92f, 0.42f, 0.22f, 0.34f, 0.26f, SIM_TILE_INTERSTAGE);
        sim_craft_add_box(m, 0.0f, 1.06f, 0.32f, 0.18f, 0.14f, 0.05f, SIM_TILE_CAPSULE);
        Vec3f st_b = { 0.0f, 0.78f, 0.16f };
        Vec3f st_t = { -steer * 0.22f, 1.08f, 0.20f };
        sim_craft_add_strut(m, st_b, st_t, 0.022f, 6, SIM_TILE_STEEL);
        sim_craft_add_box(m, st_t.x, st_t.y, st_t.z, 0.18f, 0.035f, 0.035f, SIM_TILE_INTERSTAGE);

        Vec3f hg0 = { -0.46f, 0.96f, 1.10f };
        Vec3f hg1 = { -0.50f, 1.88f, 1.12f };
        sim_craft_add_strut(m, hg0, hg1, 0.032f, 6, SIM_TILE_STEEL);
        sim_craft_add_frustum(m, hg1.x, hg1.y - 0.06f, hg1.z, 0.10f, 0.54f, 0.22f, 16, SIM_TILE_GOLD_MLI, false, false);
        sim_craft_add_frustum(m, hg1.x, hg1.y + 0.04f, hg1.z, 0.04f, 0.025f, 0.32f, 8, SIM_TILE_STEEL, true, true);
        for (int rb = 0; rb < 8; ++rb) {
            double ra = 2.0 * SIM_PI * (double)rb / 8.0;
            Vec3f rp = { hg1.x + 0.54f * (float)cos(ra), hg1.y + 0.16f, hg1.z + 0.54f * (float)sin(ra) };
            sim_craft_add_strut(m, hg1, rp, 0.012f, 4, SIM_TILE_STEEL);
        }

        Vec3f tv0 = { 0.46f, 0.96f, 1.14f };
        Vec3f tv1 = { 0.48f, 1.48f, 1.20f };
        sim_craft_add_strut(m, tv0, tv1, 0.028f, 6, SIM_TILE_STEEL);
        sim_craft_add_box(m, tv1.x, tv1.y + 0.10f, tv1.z + 0.06f, 0.20f, 0.18f, 0.34f, SIM_TILE_HULL_WHITE);
        sim_craft_add_box(m, tv1.x, tv1.y + 0.10f, tv1.z + 0.24f, 0.12f, 0.12f, 0.05f, SIM_TILE_CAPSULE);
        Vec3f lg0 = { 0.48f, 0.62f, -0.55f };
        Vec3f lg1 = { 0.52f, 2.05f, -0.62f };
        sim_craft_add_strut(m, lg0, lg1, 0.018f, 6, SIM_TILE_STEEL);

        sim_craft_add_box(m,  0.00f, 0.84f, -0.92f, 1.12f, 0.42f, 0.48f, SIM_TILE_STEEL);
        sim_craft_add_box(m, -0.32f, 0.90f, -0.94f, 0.36f, 0.36f, 0.36f, SIM_TILE_HULL_WHITE);
        sim_craft_add_box(m,  0.30f, 0.88f, -0.92f, 0.38f, 0.32f, 0.36f, SIM_TILE_ORANGE);
        sim_craft_add_strut(m, (Vec3f){ -0.44f, 0.72f, -1.16f }, (Vec3f){ -0.52f, 1.42f, -1.24f }, 0.016f, 5, SIM_TILE_STEEL);
        sim_craft_add_strut(m, (Vec3f){ -0.26f, 0.72f, -1.16f }, (Vec3f){ -0.30f, 1.38f, -1.22f }, 0.016f, 5, SIM_TILE_STEEL);

        const float wz4[2]    = {  1.14f, -1.14f };
        const float w_rad     = 0.41f;
        const float w_width   = 0.23f;
        const float w_track_x = 0.92f;
        for (int si = 0; si < 2; ++si) {
            float sx = (si == 0) ? 1.0f : -1.0f;
            float xw = sx * w_track_x;
            float xh = sx * 0.58f;
            float side_spin = (si == 0) ? spin_l : spin_r;
            for (int a = 0; a < 2; ++a) {
                int susp_idx = si * 3 + (a == 0 ? 0 : 2);
                float sp = sim_clampf(v->rover_wheel_susp[susp_idx], -0.22f, 0.24f);
                float wy = w_rad + sp;
                float st_ang = (a == 0) ? steer : (-steer * 0.85f);
                float cs = cosf(st_ang), ss = sinf(st_ang);
                Vec3f ax = {  cs, 0.0f, -ss };
                Vec3f uy = { 0.0f, 1.0f, 0.0f };
                Vec3f fz = {  ss, 0.0f,  cs };
                Vec3f wc = { xw, wy, wz4[a] };

                Vec3f ch_up = { xh, 0.64f, wz4[a] };
                Vec3f ch_lo = { xh, 0.46f, wz4[a] };
                Vec3f kn_up = { xw - sx * 0.14f, wy + 0.16f, wz4[a] };
                Vec3f kn_lo = { xw - sx * 0.14f, wy - 0.06f, wz4[a] };
                sim_craft_add_strut(m, ch_up, kn_up, 0.024f, 6, SIM_TILE_STEEL);
                sim_craft_add_strut(m, ch_lo, kn_lo, 0.026f, 6, SIM_TILE_STEEL);
                sim_craft_add_strut(m, kn_up, kn_lo, 0.032f, 6, SIM_TILE_INTERSTAGE);

                Vec3f fd_top = { xw, wy + w_rad + 0.08f, wz4[a] };
                Vec3f fd_bk  = { xw - fz.x * 0.34f, wy + w_rad * 0.62f, wz4[a] - fz.z * 0.34f };
                Vec3f fd_fr  = { xw + fz.x * 0.32f, wy + w_rad * 0.68f, wz4[a] + fz.z * 0.32f };
                sim_craft_add_obox(m, fd_top, ax, uy, fz, w_width * 1.18f, 0.032f, 0.42f, SIM_TILE_HULL_WHITE);
                sim_craft_add_obox(m, fd_bk,  ax, uy, fz, w_width * 1.18f, 0.24f,  0.04f, SIM_TILE_ORANGE);
                sim_craft_add_obox(m, fd_fr,  ax, uy, fz, w_width * 1.16f, 0.18f,  0.04f, SIM_TILE_HULL_WHITE);

                sim_craft_add_rover_wheel(m, wc, ax, uy, fz, w_rad, w_width, side_spin, sx, var);
            }
        }
        return;
    }

    SimCraftTileId body_tile = (var == 1U) ? SIM_TILE_HULL_WHITE
                             : ((var == 2U) ? SIM_TILE_STEEL : SIM_TILE_ORANGE);
    SimCraftTileId deck_tile = (var == 1U) ? SIM_TILE_STEEL : SIM_TILE_HULL_WHITE;

    /* 1. Main Warm-Electronics Chassis, Bumpers, Headlights & Rear MMRTG Nuclear Generator */
    sim_craft_add_box(m, 0.0f, 0.98f, -0.05f, 1.40f, 0.46f, 2.34f, body_tile);
    sim_craft_add_box(m, 0.0f, 1.26f, -0.05f, 1.48f, 0.09f, 2.44f, deck_tile);
    sim_craft_add_box(m, 0.0f, 0.73f, -0.05f, 1.24f, 0.08f, 2.16f, SIM_TILE_INTERSTAGE);
    sim_craft_add_box(m, 0.0f, 0.90f,  1.20f, 1.36f, 0.10f, 0.12f, SIM_TILE_STEEL);
    sim_craft_add_box(m,  0.48f, 1.06f, 1.16f, 0.22f, 0.14f, 0.08f, SIM_TILE_TOWER_WHT);
    sim_craft_add_box(m, -0.48f, 1.06f, 1.16f, 0.22f, 0.14f, 0.08f, SIM_TILE_TOWER_WHT);
    sim_craft_add_box(m, 0.0f, 1.12f, -1.36f, 0.56f, 0.44f, 0.52f, SIM_TILE_INTERSTAGE);
    for (int f = -1; f <= 1; f += 2) {
        sim_craft_add_box(m, (float)f * 0.38f, 1.14f, -1.42f, 0.22f, 0.40f, 0.05f, SIM_TILE_STEEL);
        sim_craft_add_box(m, (float)f * 0.56f, 1.06f, -1.24f, 0.14f, 0.10f, 0.06f, SIM_TILE_TOWER_RED);
    }

    if (var == 1U) {
        /* Perseverance-X: Front Robotic Sample Arm + Tall MastCam-Z Laser Head */
        Vec3f sh = { -0.42f, 0.98f, 1.18f };
        Vec3f el = { -0.68f, 1.30f, 1.64f };
        Vec3f wr = { -0.18f, 1.12f, 1.98f };
        sim_craft_add_strut(m, sh, el, 0.055f, 8, SIM_TILE_STEEL);
        sim_craft_add_strut(m, el, wr, 0.050f, 8, SIM_TILE_HULL_WHITE);
        sim_craft_add_box(m, wr.x, wr.y, wr.z, 0.30f, 0.26f, 0.26f, SIM_TILE_ORANGE);
        sim_craft_add_frustum(m, 0.42f, 1.30f, 0.72f, 0.075f, 0.060f, 1.12f, 10, SIM_TILE_HULL_WHITE, true, true);
        sim_craft_add_box(m, 0.42f, 2.50f, 0.78f, 0.48f, 0.26f, 0.28f, SIM_TILE_HULL_WHITE);
        sim_craft_add_box(m, 0.42f, 2.52f, 0.94f, 0.16f, 0.16f, 0.06f, SIM_TILE_CAPSULE);
        if (sol_f > 0.05f) {
            float ww = 0.68f * sol_f;
            for (int sg = -1; sg <= 1; sg += 2) {
                sim_craft_add_box(m, (float)sg * (0.76f + ww * 0.5f), 1.26f, -0.22f, ww, 0.04f, 1.24f, SIM_TILE_SOLAR_CELL);
            }
        }
    } else {
        /* Lunokhod-X1 & Europa Cryo-Rover: Hinged Solar Deck Lid + Twin Stereo Camera Mast */
        float open_ang = 0.08f + sol_f * 0.44f;
        float co = cosf(open_ang), so = sinf(open_ang);
        Vec3f ax = { 1.0f, 0.0f, 0.0f };
        Vec3f ay = { 0.0f,  co, -so };
        Vec3f az = { 0.0f,  so,  co };
        Vec3f hinge = { 0.0f, 1.32f, -1.08f };
        Vec3f c_pan = { hinge.x, hinge.y + az.y * 0.84f + ay.y * 0.03f, hinge.z + az.z * 0.84f + ay.z * 0.03f };
        sim_craft_add_obox(m, c_pan, ax, ay, az, 1.40f, 0.05f, 1.70f, SIM_TILE_SOLAR_CELL);
        if (sol_f > 0.05f) {
            float wing_w = 0.74f * sol_f;
            for (int sg = -1; sg <= 1; sg += 2) {
                Vec3f wc = { (float)sg * (0.74f + wing_w * 0.5f), c_pan.y, c_pan.z };
                sim_craft_add_obox(m, wc, ax, ay, az, wing_w, 0.04f, 1.48f, SIM_TILE_SOLAR_CELL);
            }
        }
        sim_craft_add_frustum(m, 0.44f, 1.30f, 0.76f, 0.065f, 0.055f, 0.96f, 10, SIM_TILE_STEEL, true, true);
        sim_craft_add_box(m, 0.44f, 2.32f, 0.82f, 0.44f, 0.22f, 0.24f, SIM_TILE_HULL_WHITE);
        sim_craft_add_box(m, 0.56f, 2.32f, 0.95f, 0.10f, 0.10f, 0.05f, SIM_TILE_CAPSULE);
        sim_craft_add_box(m, 0.32f, 2.32f, 0.95f, 0.10f, 0.10f, 0.05f, SIM_TILE_CAPSULE);
    }

    /* Parabolic High-Gain Earth Comms Dish */
    sim_craft_add_frustum(m, -0.46f, 1.30f, -0.78f, 0.05f, 0.04f, 0.64f, 8, SIM_TILE_STEEL, true, true);
    sim_craft_add_frustum(m, -0.46f, 1.94f, -0.78f, 0.08f, 0.46f, 0.18f, 16, SIM_TILE_HULL_WHITE, true, true);
    sim_craft_add_frustum(m, -0.46f, 2.04f, -0.78f, 0.04f, 0.02f, 0.24f, 8, SIM_TILE_ORANGE, true, true);

    /* 2. Articulated 6-Wheel Rocker-Bogie Suspension + Differential Bar + Real Round 3D Wheels */
    const float wz[3]     = {  1.15f,  0.00f, -1.15f };
    const float w_rad     = (var == 1U) ? 0.46f : ((var == 2U) ? 0.45f : 0.44f);
    const float w_width   = (var == 1U) ? 0.36f : ((var == 2U) ? 0.34f : 0.30f);
    const float w_track_x = 1.08f;

    /* Top chassis differential equalizer bar tilts smoothly with left vs right rocker suspension! */
    {
        float diff_l = (v->rover_wheel_susp[0] - 0.5f * (v->rover_wheel_susp[1] + v->rover_wheel_susp[2])) * 0.45f;
        float diff_r = (v->rover_wheel_susp[3] - 0.5f * (v->rover_wheel_susp[4] + v->rover_wheel_susp[5])) * 0.45f;
        Vec3f d_piv  = {  0.00f, 1.33f,  0.22f };
        Vec3f d_l    = {  0.66f, 1.33f,  0.22f + diff_l };
        Vec3f d_r    = { -0.66f, 1.33f,  0.22f + diff_r };
        sim_craft_add_strut(m, d_l, d_r, 0.036f, 6, SIM_TILE_STEEL);
        sim_craft_add_sphere(m, d_piv.x, d_piv.y, d_piv.z, 0.075f, 6, 8, SIM_TILE_INTERSTAGE);
    }

    for (int si = 0; si < 2; ++si) {
        float sx = (si == 0) ? 1.0f : -1.0f; /* 0 = Left (+X), 1 = Right (-X) */
        float xw = sx * w_track_x;
        float xh = sx * 0.72f;
        float side_spin = (si == 0) ? spin_l : spin_r;

        float sf = sim_clampf(v->rover_wheel_susp[si * 3 + 0], -0.24f, 0.26f);
        float sm = sim_clampf(v->rover_wheel_susp[si * 3 + 1], -0.24f, 0.26f);
        float sr = sim_clampf(v->rover_wheel_susp[si * 3 + 2], -0.24f, 0.26f);

        float yf = w_rad + sf;
        float ym = w_rad + sm;
        float yr = w_rad + sr;

        /* Articulated titanium rocker-bogie joints follow real wheel travel! */
        Vec3f pivot   = { xh, 0.96f, 0.22f };
        Vec3f f_knuck = { xw, yf + 0.34f, wz[0] };
        Vec3f m_knuck = { xw, ym + 0.34f, wz[1] };
        Vec3f r_knuck = { xw, yr + 0.34f, wz[2] };
        Vec3f bogie   = { sx * 0.92f, 0.44f + 0.5f * (ym + yr), -0.56f };
        Vec3f f_elbow = { sx * 0.92f, 0.5f * (pivot.y + f_knuck.y) + 0.12f, 0.74f };

        /* Rocker main beam (chassis differential pivot -> front elbow -> front steering motor & bogie pivot) */
        sim_craft_add_strut(m, pivot,   f_elbow, 0.052f, 8, SIM_TILE_STEEL);
        sim_craft_add_strut(m, f_elbow, f_knuck, 0.048f, 8, SIM_TILE_STEEL);
        sim_craft_add_strut(m, pivot,   bogie,   0.052f, 8, SIM_TILE_STEEL);
        sim_craft_add_strut(m, bogie,   m_knuck, 0.046f, 8, SIM_TILE_STEEL);
        sim_craft_add_strut(m, bogie,   r_knuck, 0.046f, 8, SIM_TILE_STEEL);
        sim_craft_add_sphere(m, pivot.x, pivot.y, pivot.z, 0.085f, 6, 8, SIM_TILE_INTERSTAGE);
        sim_craft_add_sphere(m, bogie.x, bogie.y, bogie.z, 0.075f, 6, 8, SIM_TILE_INTERSTAGE);

        float wy_arr[3] = { yf, ym, yr };
        for (int a = 0; a < 3; ++a) {
            float wy = wy_arr[a];
            float st_ang = (a == 0) ? steer : ((a == 2) ? (-steer * 0.45f) : 0.0f);
            float cs = cosf(st_ang), ss = sinf(st_ang);
            Vec3f ax = {  cs, 0.0f, -ss };
            Vec3f uy = { 0.0f, 1.0f, 0.0f };
            Vec3f fz = {  ss, 0.0f,  cs };
            Vec3f wc = { xw, wy, wz[a] };

            /* Steering actuator motor cylinder + offset fork bracket connecting knuckle to wheel hub */
            Vec3f top_k = { xw, wy + 0.36f, wz[a] };
            Vec3f fork_i = { xw - sx * (w_width * 0.56f), wy + 0.24f, wz[a] };
            Vec3f hub_i  = { xw - sx * (w_width * 0.52f), wy,         wz[a] };
            sim_craft_add_frustum(m, top_k.x, top_k.y - 0.14f, top_k.z, 0.072f, 0.068f, 0.20f, 10, SIM_TILE_INTERSTAGE, true, true);
            sim_craft_add_strut(m, top_k,  fork_i, 0.042f, 8, SIM_TILE_STEEL);
            sim_craft_add_strut(m, fork_i, hub_i,  0.042f, 8, SIM_TILE_STEEL);

            /* True Round 3D Planetary Rover Wheel! */
            sim_craft_add_rover_wheel(m, wc, ax, uy, fz, w_rad, w_width, side_spin, sx, var);
        }
    }
}

/* Ultra-Detailed Modular Orbital Space Stations (0 = ISS 38m, 1 = Lunar Gateway 24m)
 * Features: open X-braced steel space-frame truss, Canadarm2/3 robotic arm, NASA IDSS ports,
 * berthed visiting crew spacecraft, 7-window Cupola & ribbed articulated solar wings! */
static inline void sim_craft_add_station_mesh(SimCraftMesh *m, const SimVessel *v) {
    float sol_f = sim_clampf((float)v->solar_deploy, 0.05f, 1.0f);

    if (v->station_variant == 1U) {
        /* ==================== LUNAR GATEWAY (DEEP-SPACE LUNAR STATION) ==================== */
        sim_craft_add_frustum(m, 0.0f, 0.0f, 0.0f, 1.55f, 1.68f, 4.4f, 24, SIM_TILE_GOLD_MLI, true, true);
        sim_craft_add_frustum(m, 0.0f, 0.0f, 0.0f, 1.62f, 1.62f, 0.25f, 24, SIM_TILE_STEEL, true, true);
        for (int ie = 0; ie < 4; ++ie) {
            double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)ie;
            sim_craft_add_ion_engine(m, 0.85f * (float)cos(ea), -0.68f, 0.85f * (float)sin(ea), 0.34f, 0.38f, 0.72f);
        }

        sim_craft_add_frustum(m, 0.0f, 4.4f, 0.0f, 1.68f, 1.68f, 5.8f, 28, SIM_TILE_HULL_WHITE, true, true);
        sim_craft_add_frustum(m, 0.0f, 4.4f, 0.0f, 1.76f, 1.76f, 0.34f, 28, SIM_TILE_STEEL, true, true);
        sim_craft_add_frustum(m, 0.0f, 9.85f, 0.0f, 1.76f, 1.76f, 0.34f, 28, SIM_TILE_STEEL, true, true);
        sim_craft_add_box(m, 0.0f, 7.2f,  2.35f, 1.40f, 1.40f, 1.75f, SIM_TILE_STEEL);
        sim_craft_add_box(m, 0.0f, 7.2f, -2.15f, 1.25f, 1.25f, 1.50f, SIM_TILE_INTERSTAGE);
        for (int s = -1; s <= 1; s += 2) {
            float sx = (float)s;
            sim_craft_add_box(m, sx * 3.8f, 8.2f, 0.0f, 4.0f, 0.06f, 1.75f, SIM_TILE_TOWER_WHT);
            sim_craft_add_box(m, sx * 3.8f, 8.2f, 0.0f, 4.0f, 0.11f, 0.14f, SIM_TILE_STEEL);
        }

        sim_craft_add_frustum(m, 0.0f, 10.2f, 0.0f, 1.78f, 1.78f, 4.6f, 28, SIM_TILE_HULL_WHITE, true, true);
        sim_craft_add_box(m, 0.0f, 12.4f, 1.78f, 0.72f, 0.56f, 0.16f, SIM_TILE_STEEL);
        sim_craft_add_box(m, 0.0f, 12.4f, 1.85f, 0.52f, 0.38f, 0.08f, SIM_TILE_CAPSULE);
        /* Canadarm3 articulated robotic arm along +X side of I-HAB */
        Vec3f g_sh = { 1.82f, 11.4f, 0.4f };
        Vec3f g_el = { 3.65f, 13.8f, 1.8f };
        Vec3f g_wr = { 2.45f, 16.0f, 2.2f };
        sim_craft_add_strut(m, g_sh, g_el, 0.12f, 8, SIM_TILE_HULL_WHITE);
        sim_craft_add_strut(m, g_el, g_wr, 0.11f, 8, SIM_TILE_HULL_WHITE);
        sim_craft_add_sphere(m, g_el.x, g_el.y, g_el.z, 0.19f, 6, 8, SIM_TILE_ORANGE);
        sim_craft_add_sphere(m, g_wr.x, g_wr.y, g_wr.z, 0.16f, 6, 8, SIM_TILE_STEEL);

        /* Forward NASA IDSS Docking Adapter + Berthed Visiting Orion Crew Capsule! */
        sim_craft_add_docking_port(m, 0.0f, 14.8f, 0.0f, 1.20f, 0.92f, 0.95f);
        sim_craft_add_frustum(m, 0.0f, 15.75f, 0.0f, 0.85f, 1.78f, 2.25f, 24, SIM_TILE_CAPSULE, true, true);
        sim_craft_add_frustum(m, 0.0f, 18.00f, 0.0f, 1.78f, 1.74f, 1.95f, 24, SIM_TILE_INTERSTAGE, true, true);
        for (int ow = 0; ow < 4; ++ow) {
            double a = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)ow;
            float ca = (float)cos(a), sa = (float)sin(a);
            Vec3f r0 = { ca, 0.0f, sa }, t0 = { -sa, 0.0f, ca }, u0 = { 0.0f, 1.0f, 0.0f };
            Vec3f wc = { ca * (1.85f + 1.8f * sol_f), 19.0f, sa * (1.85f + 1.8f * sol_f) };
            sim_craft_add_obox(m, wc, r0, u0, t0, 1.8f * sol_f, 0.42f, 0.05f, SIM_TILE_SOLAR_CELL);
        }

        /* Twin Giant Roll-Out Solar Arrays (ROSA, 26m span with tensioned ribs & gold gimbals) */
        float wing_len = 11.4f * sol_f;
        for (int sg = -1; sg <= 1; sg += 2) {
            float sx = (float)sg;
            sim_craft_add_box(m, sx * 2.25f, 2.6f, 0.0f, 1.5f, 0.55f, 0.55f, SIM_TILE_ORANGE);
            sim_craft_add_box(m, sx * (2.65f + wing_len * 0.5f), 2.6f, 0.0f, wing_len, 0.07f, 3.35f, SIM_TILE_SOLAR_CELL);
            sim_craft_add_box(m, sx * (2.65f + wing_len * 0.5f), 2.6f,  1.62f, wing_len, 0.14f, 0.14f, SIM_TILE_STEEL);
            sim_craft_add_box(m, sx * (2.65f + wing_len * 0.5f), 2.6f, -1.62f, wing_len, 0.14f, 0.14f, SIM_TILE_STEEL);
            for (int rib = 1; rib <= 4; ++rib) {
                float rx = sx * (2.65f + wing_len * ((float)rib / 4.0f));
                sim_craft_add_box(m, rx, 2.6f, 0.0f, 0.14f, 0.14f, 3.45f, SIM_TILE_ORANGE);
            }
        }
        sim_craft_add_frustum(m, 0.0f, 3.2f, 2.3f, 0.10f, 0.98f, 0.36f, 16, SIM_TILE_HULL_WHITE, true, true);
        return;
    }

    /* ==================== INTERNATIONAL SPACE STATION (ISS — 38m ULTRA-DETAIL) ==================== */
    /* Berthed Soyuz-MS Crew Spacecraft docked to Zvezda aft port */
    sim_craft_add_frustum(m, 0.0f, -4.1f, 0.0f, 0.85f, 0.95f, 1.5f, 18, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_frustum(m, 0.0f, -2.6f, 0.0f, 0.95f, 0.65f, 1.3f, 18, SIM_TILE_CAPSULE,    true, true);
    sim_craft_add_sphere(m,  0.0f, -0.7f, 0.0f, 0.82f, 8, 12, SIM_TILE_HULL_WHITE);
    for (int sg = -1; sg <= 1; sg += 2) {
        sim_craft_add_box(m, (float)sg * (1.0f + 1.85f * sol_f), -3.3f, 0.0f, 3.5f * sol_f, 0.85f, 0.05f, SIM_TILE_SOLAR_CELL);
    }

    sim_craft_add_frustum(m, 0.0f,  0.0f, 0.0f, 1.55f, 1.85f, 5.2f, 24, SIM_TILE_HULL_WHITE, true, true);
    sim_craft_add_frustum(m, 0.0f,  5.2f, 0.0f, 1.75f, 1.75f, 4.6f, 24, SIM_TILE_STEEL,      true, true);
    sim_craft_add_sphere(m,  0.0f, 11.2f, 0.0f, 2.15f, 10, 16, SIM_TILE_HULL_WHITE);
    sim_craft_add_frustum(m, 0.0f, 12.6f, 0.0f, 1.95f, 1.95f, 5.4f, 28, SIM_TILE_HULL_WHITE, true, true);
    sim_craft_add_frustum(m, 0.0f, 18.0f, 0.0f, 1.90f, 1.90f, 3.4f, 28, SIM_TILE_STEEL,      true, true);
    sim_craft_add_docking_port(m, 0.0f, 21.4f, 0.0f, 1.35f, 0.95f, 1.15f);

    sim_craft_add_box(m,  4.0f, 19.6f, 0.0f, 4.8f, 2.5f, 2.5f, SIM_TILE_HULL_WHITE);
    sim_craft_add_box(m, -4.6f, 19.6f, 0.0f, 6.0f, 2.7f, 2.7f, SIM_TILE_HULL_WHITE);
    sim_craft_add_box(m, -8.5f, 19.6f, -0.3f, 2.2f, 1.9f, 1.2f, SIM_TILE_STEEL);
    sim_craft_add_frustum(m, 0.0f, 11.2f, -2.55f, 1.10f, 0.72f, 0.85f, 12, SIM_TILE_STEEL, true, true);
    sim_craft_add_frustum(m, 0.0f, 11.2f, -2.70f, 0.82f, 0.54f, 0.65f, 12, SIM_TILE_CAPSULE, true, true);

    /* Canadarm2 Articulated 17m Robotic Arm mounted on Destiny Lab */
    Vec3f c_sh = { 1.6f, 14.8f, -1.8f };
    Vec3f c_el = { 5.4f, 16.4f, -3.6f };
    Vec3f c_wr = { 3.2f, 19.8f, -2.8f };
    sim_craft_add_strut(m, c_sh, c_el, 0.16f, 8, SIM_TILE_HULL_WHITE);
    sim_craft_add_strut(m, c_el, c_wr, 0.15f, 8, SIM_TILE_HULL_WHITE);
    sim_craft_add_sphere(m, c_el.x, c_el.y, c_el.z, 0.28f, 6, 8, SIM_TILE_ORANGE);
    sim_craft_add_sphere(m, c_wr.x, c_wr.y, c_wr.z, 0.24f, 6, 8, SIM_TILE_STEEL);

    /* Open 3D X-Braced Integrated Steel Space-Frame Truss (36m span, 10 structural bays!) */
    const float ty = 13.8f, tz = 1.90f, th = 0.78f;
    const float bay_w = 3.6f;
    for (int iy = -1; iy <= 1; iy += 2) {
        for (int iz = -1; iz <= 1; iz += 2) {
            Vec3f p0 = { -18.0f, ty + (float)iy * th, tz + (float)iz * th };
            Vec3f p1 = {  18.0f, ty + (float)iy * th, tz + (float)iz * th };
            sim_craft_add_strut(m, p0, p1, 0.11f, 6, SIM_TILE_STEEL);
        }
    }
    for (int b = 0; b < 10; ++b) {
        float x0 = -18.0f + (float)b * bay_w;
        float x1 = x0 + bay_w;
        sim_craft_add_box(m, x0, ty, tz, 0.16f, th * 2.15f, th * 2.15f, SIM_TILE_INTERSTAGE);
        Vec3f a0 = { x0, ty - th, tz + th }, a1 = { x1, ty + th, tz + th };
        Vec3f b0 = { x0, ty + th, tz - th }, b1 = { x1, ty - th, tz - th };
        sim_craft_add_strut(m, a0, a1, 0.065f, 4, SIM_TILE_STEEL);
        sim_craft_add_strut(m, b0, b1, 0.065f, 4, SIM_TILE_STEEL);
    }
    sim_craft_add_box(m, 0.0f, ty, tz - 0.55f, 3.2f, 2.2f, 1.4f, SIM_TILE_STEEL);
    sim_craft_add_frustum(m, -9.2f, ty - 1.15f, tz, 1.25f, 1.25f, 2.3f, 14, SIM_TILE_ORANGE, true, true);
    sim_craft_add_frustum(m,  9.2f, ty - 1.15f, tz, 1.25f, 1.25f, 2.3f, 14, SIM_TILE_ORANGE, true, true);

    /* Eight Massive ISS Double-Wing Photovoltaic Arrays */
    const float array_x[4] = { -16.8f, -12.6f, 12.6f, 16.8f };
    float wing_h = 11.2f * sol_f;
    for (int a = 0; a < 4; ++a) {
        float ax = array_x[a];
        sim_craft_add_box(m, ax, ty, tz, 0.92f, 2.3f, 2.3f, SIM_TILE_ORANGE);
        for (int dir = -1; dir <= 1; dir += 2) {
            float cy_w = ty + (float)dir * (1.25f + wing_h * 0.5f);
            sim_craft_add_box(m, ax, cy_w, tz, 2.65f, wing_h, 0.08f, SIM_TILE_SOLAR_CELL);
            sim_craft_add_box(m, ax, cy_w, tz, 0.22f, wing_h, 0.16f, SIM_TILE_STEEL);
            sim_craft_add_box(m, ax, ty + (float)dir * (1.25f + wing_h), tz, 2.80f, 0.18f, 0.18f, SIM_TILE_ORANGE);
        }
    }

    const float rad_x[2] = { -5.8f, 5.8f };
    for (int r = 0; r < 2; ++r) {
        sim_craft_add_box(m, rad_x[r], ty - 4.4f, tz + 0.35f, 2.5f, 6.2f, 0.07f, SIM_TILE_TOWER_WHT);
        sim_craft_add_box(m, rad_x[r], ty + 4.4f, tz + 0.35f, 2.5f, 5.0f, 0.07f, SIM_TILE_TOWER_WHT);
    }

    float rus_w = 4.6f * sol_f;
    for (int sg = -1; sg <= 1; sg += 2) {
        sim_craft_add_box(m, (float)sg * (2.0f + rus_w * 0.5f), 2.8f, 0.0f, rus_w, 1.55f, 0.07f, SIM_TILE_SOLAR_CELL);
        sim_craft_add_box(m, (float)sg * (2.0f + rus_w * 0.5f), 7.2f, 0.0f, rus_w * 0.85f, 1.35f, 0.07f, SIM_TILE_SOLAR_CELL);
    }
}

static inline bool sim_craft_build_vessel_mesh_sys(const SimVessel *v,
                                                   const SimTvcState *tvc,
                                                   const SimSolarSystem *sys,
                                                   SimCraftMesh *out) {
    memset(out, 0, sizeof(*out));
    float y_shift = (float)sim_vessel_active_bottom_y(v);
    float max_g = (tvc && tvc->max_gimbal_rad > 1e-4f) ? tvc->max_gimbal_rad : 0.122f;
    float gp_base = tvc ? sim_clampf(tvc->pitch_rad, -max_g, max_g) : 0.0f;
    float gy_base = tvc ? sim_clampf(tvc->yaw_rad,   -max_g, max_g) : 0.0f;
    float gr_base = tvc ? sim_clampf(tvc->roll_rad,  -max_g, max_g) : 0.0f;

    if (v->is_rover) {
        if (!sim_craft_mesh_reserve(out, 6144U, 12288U)) return false;
        sim_craft_add_rover_mesh(out, v);
        return (out->index_count > 0);
    }
    if (v->is_station) {
        if (!sim_craft_mesh_reserve(out, 8192U, 18432U)) return false;
        sim_craft_add_station_mesh(out, v);
        return (out->index_count > 0);
    }

    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage) continue;

        float y0 = p->y_bottom_m - y_shift;
        SimCraftTileId tile = sim_craft_pick_part_tile(p);

        for (int s = 0; s < p->symmetry; ++s) {
            double ang = 2.0 * SIM_PI * (double)s / (double)p->symmetry;
            float cx = p->radial_offset_m * (float)cos(ang);
            float cz = p->radial_offset_m * (float)sin(ang);

            if (p->type == SIM_PART_CHUTE_DEBRIS) {
                SimChuteGroundCtx gctx;
                sim_chute_ground_ctx_init(&gctx, sys, v);
                Quatd inv_att = sim_quatd_conj(v->att);
                Vec3d up_w_v = (vec3d_len(v->rel_pos_m) > 100.0) ? vec3d_norm(v->rel_pos_m) : vec3d_make(0.0, 1.0, 0.0);
                Vec3d ul = quatd_rotate_vec3(inv_att, up_w_v);
                Vec3d wl = (vec3d_len(v->chute_wind_w) > 0.1) ? quatd_rotate_vec3(inv_att, v->chute_wind_w) : vec3d_make(1.0, 0.0, 0.0);
                Vec3f up_d = { 0.0f, 1.0f, 0.0f };
                Vec3f up_l = { (float)ul.x, (float)ul.y, (float)ul.z };
                Vec3f wd_l = { (float)wl.x, (float)wl.y, (float)wl.z };
                bool is_torn = (p->top_radius_m > 0.5f);
                float eq_pack = sim_clampf((p->radius_m / 13.5f) * 0.44f, 0.25f, 1.2f);
                float col_d = (v->chute_state == SIM_CHUTE_COLLAPSING) ? (float)v->chute_collapse : 0.0f;
                sim_craft_add_parachute_canopy_ex(out, &gctx, 0.0f, 0.0f, 0.0f, eq_pack, 1.0f, false,
                                                  up_d, up_l, wd_l, (float)v->chute_flutter_phase, 0.85f,
                                                  col_d, is_torn, false, -(float)fmin(v->altitude_m, 500.0));
                continue;
            } else if (p->type == SIM_PART_WRECK_CHUNK) {
                sim_craft_add_wreck_chunk(out, p);
                continue;
            } else if (p->type == SIM_PART_ROCK_BOULDER) {
                uint32_t bseed = (uint32_t)(p->top_radius_m * 131.0f) + 17U;
                int stype = (int)(p->isp_sl_s + 0.5);
                float r = fmaxf(p->radius_m, 0.35f);
                float hy = fmaxf(p->height_m * 0.5f, r * 0.72f);
                if (!sim_craft_mesh_reserve(out, out->vertex_count + 80U, out->index_count + 320U)) return false;
                sim_craft_add_rock_boulder(out, 0.0f, hy, 0.0f, r * 1.12f, hy, r * 0.92f, bseed, stype);
                continue;
            } else if (p->type == SIM_PART_ENGINE) {
                bool active_eng = (p->stage_idx == v->current_stage);
                bool shrouded = false;
                if (!active_eng) {
                    bool open_hotstage = ((v->preset_idx == 9 && p->stage_idx == 1) ||
                                          (v->preset_idx == 10 && p->stage_idx == 2));
                    if (!open_hotstage) {
                        for (int j = 0; j < v->bp.part_count; ++j) {
                            const SimPartSpec *d = &v->bp.parts[j];
                            if (d->type == SIM_PART_DECOUPLER && d->stage_idx == p->stage_idx - 1) {
                                shrouded = true;
                                break;
                            }
                        }
                    }
                }
                if (shrouded) continue;

                /* Detailed Thrust Structure Bulkhead + Recessed Dark Thermal Base Heatshield */
                float r_bulk = p->top_radius_m;
                float h_bulk = p->height_m * 0.34f;
                float y_bulk = y0 + p->height_m - h_bulk;
                sim_craft_add_frustum(out, cx, y_bulk, cz, r_bulk * 0.94f, r_bulk, h_bulk, 28, SIM_TILE_INTERSTAGE, true, true);
                sim_craft_add_frustum(out, cx, y_bulk + h_bulk - 0.18f, cz, r_bulk * 1.028f, r_bulk * 1.028f, 0.18f, 28, SIM_TILE_STEEL, true, true);
                sim_craft_add_frustum(out, cx, y_bulk - 0.08f, cz, r_bulk * 0.90f, r_bulk * 0.94f, 0.12f, 24, SIM_TILE_NOZZLE, true, true);

                float bell_h = p->height_m * 0.78f;
                float gp = active_eng ? gp_base : 0.0f;
                float gy = active_eng ? gy_base : 0.0f;
                float gr = active_eng ? gr_base : 0.0f;
                uint32_t noz_v0 = out->vertex_count;
                if (active_eng && out->nozzle_index_count == 0) {
                    out->nozzle_first_index = out->index_count;
                    out->nozzle_pivot_y = y0 + bell_h * 0.86f;
                }

                if (p->isp_vac_s >= 1500.0) {
                    /* Deep-Space Hall / Dawn Ion Thruster (always checked FIRST so VAB builds never misfire!) */
                    sim_craft_add_ion_engine(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m);
                } else if (p->isp_vac_s >= 700.0) {
                    /* NERVA / DRACO Nuclear Thermal Engine */
                    sim_craft_add_nuclear_engine(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m, gp, gy);
                } else if (v->preset_idx == 9 && p->stage_idx == 0) {
                    /* Starship Super Heavy: 13-bell Raptor Ring + Dual Cryo Distribution Rings & Per-Bell Piping! */
                    float r_bell = r_bulk * 0.165f;
                    sim_craft_add_manifold_ring(out, cx, y0 + bell_h * 0.88f, cz, r_bulk * 0.46f, 0.13f, 14, SIM_TILE_STEEL);
                    sim_craft_add_manifold_ring(out, cx, y0 + bell_h * 0.84f, cz, r_bulk * 0.86f, 0.11f, 16, SIM_TILE_INTERSTAGE);
                    for (int e = 0; e < 3; ++e) {
                        double ea = 2.0 * SIM_PI * (double)e / 3.0;
                        float ex = cx + r_bulk * 0.24f * (float)cos(ea);
                        float ez = cz + r_bulk * 0.24f * (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0, ez, r_bell, bell_h, 10, gp, gy);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, ex, y0, ez, r_bell, bell_h, true);
                    }
                    for (int e = 0; e < 10; ++e) {
                        double ea = 2.0 * SIM_PI * (double)e / 10.0;
                        float ca = (float)cos(ea), sa = (float)sin(ea);
                        float ex = cx + r_bulk * 0.72f * ca, ez = cz + r_bulk * 0.72f * sa;
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0, ez, r_bell * 0.96f, bell_h, 10,
                                                           gp + gr * ca * 0.55f, gy - gr * sa * 0.55f);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, ex, y0, ez, r_bell * 0.96f, bell_h, (e & 1) == 0);
                    }
                } else if (v->preset_idx == 9 && p->stage_idx == 1) {
                    /* Starship Upper Stage: 3 Inner SL Raptors + 3 Massive Outer RVac Bells + Full Cryo Feed Manifold! */
                    float r_sl  = r_bulk * 0.18f;
                    float r_vac = r_bulk * 0.30f;
                    sim_craft_add_manifold_ring(out, cx, y0 + bell_h * 0.90f, cz, r_bulk * 0.42f, 0.12f, 12, SIM_TILE_STEEL);
                    for (int e = 0; e < 3; ++e) {
                        double ea = 2.0 * SIM_PI * (double)e / 3.0;
                        float ex = cx + r_bulk * 0.22f * (float)cos(ea);
                        float ez = cz + r_bulk * 0.22f * (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0 + 0.35f, ez, r_sl, bell_h * 0.85f, 12, gp, gy);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, ex, y0 + 0.35f, ez, r_sl, bell_h * 0.85f, true);
                        double ev = ea + SIM_PI / 3.0;
                        float vx = cx + r_bulk * 0.58f * (float)cos(ev);
                        float vz = cz + r_bulk * 0.58f * (float)sin(ev);
                        sim_craft_add_parabolic_nozzle_tvc(out, vx, y0, vz, r_vac, bell_h * 1.05f, 14, 0.0f, 0.0f);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, vx, y0, vz, r_vac, bell_h * 1.05f, false);
                    }
                } else if (v->preset_idx == 10 && (p->stage_idx == 1 || p->stage_idx == 2)) {
                    /* Soyuz-MS: Classic 4-Chamber RD-108 (Blok A) & RD-0110 (Blok I) + Central TNA + 4 Verniers + Feed Pipes! */
                    float r_bell = r_bulk * 0.26f;
                    float ring_r = r_bulk * 0.48f;
                    sim_craft_add_frustum(out, cx, y0 + bell_h * 0.56f, cz, r_bulk * 0.22f, r_bulk * 0.26f, bell_h * 0.46f, 12, SIM_TILE_STEEL, true, true);
                    sim_craft_add_manifold_ring(out, cx, y0 + bell_h * 0.82f, cz, r_bulk * 0.62f, 0.055f, 12, SIM_TILE_ORANGE);
                    for (int e = 0; e < 4; ++e) {
                        double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)e;
                        float ex = cx + ring_r * (float)cos(ea), ez = cz + ring_r * (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0, ez, r_bell, bell_h, 12, 0.0f, 0.0f);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, ex, y0, ez, r_bell, bell_h, false);
                        double va = 0.5 * SIM_PI * (double)e;
                        float vca = (float)cos(va), vsa = (float)sin(va);
                        sim_craft_add_parabolic_nozzle_tvc(out, cx + r_bulk * 0.86f * vca, y0 + bell_h * 0.25f, cz + r_bulk * 0.86f * vsa,
                                                           r_bell * 0.38f, bell_h * 0.55f, 8, gp, gy);
                    }
                } else if (p->stage_idx == 0 && p->thrust_vac_n > 6.5e6 && r_bulk >= 1.65f &&
                           v->preset_idx != 1 && v->preset_idx != 3) {
                    /* Falcon-9 / Octa-9 Heavy Cluster + Radial Octaweb Firewalls + Per-Merlin Plumbing! */
                    float r_bell = r_bulk * 0.245f;
                    sim_craft_add_parabolic_nozzle_tvc(out, cx, y0, cz, r_bell, bell_h, 12, gp, gy);
                    sim_craft_add_manifold_ring(out, cx, y0 + bell_h * 0.88f, cz, r_bulk * 0.44f, 0.075f, 12, SIM_TILE_STEEL);
                    float ring_r = r_bulk * 0.62f;
                    for (int e = 0; e < 8; ++e) {
                        double ea = 2.0 * SIM_PI * (double)e / 8.0;
                        float ca = (float)cos(ea), sa = (float)sin(ea);
                        float ex = cx + ring_r * ca, ez = cz + ring_r * sa;
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0, ez, r_bell, bell_h, 12,
                                                           gp + gr * ca * 0.65f, gy - gr * sa * 0.65f);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, ex, y0, ez, r_bell, bell_h, (e & 1) == 0);
                        Vec3f p0 = { cx + r_bell * 0.8f * ca, y_bulk + 0.05f, cz + r_bell * 0.8f * sa };
                        Vec3f p1 = { cx + r_bulk * 0.95f * ca, y_bulk + 0.05f, cz + r_bulk * 0.95f * sa };
                        sim_craft_add_strut(out, p0, p1, 0.06f, 4, SIM_TILE_STEEL);
                    }
                    sim_craft_add_engine_plumbing(out, cx, y0, cz, r_bell, bell_h, r_bulk, false, false);
                } else if (p->stage_idx <= 1 && v->preset_idx == 1) {
                    /* Saturn V (Lunar-V S-IC / S-II): 5-engine F-1 / J-2 + Full Plumbing & Turbine Shrouds! */
                    float r_bell = r_bulk * 0.295f;
                    sim_craft_add_parabolic_nozzle_tvc(out, cx, y0, cz, r_bell, bell_h, 14, 0.0f, 0.0f);
                    sim_craft_add_engine_plumbing(out, cx, y0, cz, r_bell, bell_h, r_bulk, p->stage_idx > 0, true);
                    float ring_r = r_bulk * 0.68f;
                    for (int e = 0; e < 4; ++e) {
                        double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)e;
                        float ca = (float)cos(ea), sa = (float)sin(ea);
                        float ex = cx + ring_r * ca, ez = cz + ring_r * sa;
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0, ez, r_bell, bell_h, 14,
                                                           gp + gr * ca * 0.70f, gy - gr * sa * 0.70f);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, ex, y0, ez, r_bell, bell_h, true);
                        if (p->stage_idx == 0) {
                            sim_craft_add_frustum(out, cx + (r_bulk * 0.96f) * ca, y_bulk - 0.15f, cz + (r_bulk * 0.96f) * sa,
                                                  r_bell * 0.95f, r_bell * 0.28f, h_bulk * 2.8f, 10, SIM_TILE_HULL_WHITE, true, true);
                        }
                    }
                } else if (p->stage_idx == 0 && v->preset_idx == 2) {
                    /* Aero-X1: 3-engine triangular TVC cluster + per-bell piping */
                    float r_bell = r_bulk * 0.35f;
                    float ring_r = r_bulk * 0.44f;
                    for (int e = 0; e < 3; ++e) {
                        double ea = 2.0 * SIM_PI * (double)e / 3.0;
                        float ex = cx + ring_r * (float)cos(ea), ez = cz + ring_r * (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0, ez, r_bell, bell_h, 14,
                                                           gp + gr * (float)cos(ea) * 0.70f, gy - gr * (float)sin(ea) * 0.70f);
                        sim_craft_add_cluster_bell_plumbing(out, cx, cz, ex, y0, ez, r_bell, bell_h, true);
                    }
                    sim_craft_add_engine_plumbing(out, cx, y0, cz, r_bell, bell_h, r_bulk, false, false);
                } else {
                    /* Single Large Vacuum / Core Engine: 7-ring Rao bell + full turbopump, TVC actuators & COPVs! */
                    float r_bell = p->radius_m * 0.85f;
                    float h_vac  = p->height_m * 0.90f;
                    sim_craft_add_parabolic_nozzle_tvc(out, cx, y0, cz, r_bell, h_vac, 20, gp, gy);
                    sim_craft_add_engine_plumbing(out, cx, y0, cz, r_bell, h_vac, r_bulk, p->stage_idx > 0, p->stage_idx > 0);
                }
                sim_craft_tag_stage_nozzle(out, noz_v0, p->stage_idx, active_eng);
                if (active_eng) {
                    out->nozzle_index_count = out->index_count - out->nozzle_first_index;
                }
            } else if (p->type == SIM_PART_TANK) {
                if (v->preset_idx == 12 && p->stage_idx == 0) {
                    /* Apollo LM "Eagle/Falcon": Octagonal Gold Kapton MLI Foil Descent Stage + Porch & Ladder! */
                    sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m, 8, SIM_TILE_GOLD_MLI, true, true);
                    for (int k = 0; k < 4; ++k) {
                        double a = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)k;
                        float ca = (float)cos(a), sa = (float)sin(a);
                        Vec3f rr = { ca, 0.0f, sa }, tt = { -sa, 0.0f, ca }, uu = { 0.0f, 1.0f, 0.0f };
                        Vec3f pc = { cx + ca * (p->radius_m * 0.93f), y0 + p->height_m * 0.50f, cz + sa * (p->radius_m * 0.93f) };
                        sim_craft_add_obox(out, pc, rr, uu, tt, 0.10f, p->height_m * 0.78f, p->radius_m * 0.62f, SIM_TILE_INTERSTAGE);
                    }
                    sim_craft_add_frustum(out, cx, y0 + p->height_m - 0.16f, cz, p->radius_m * 1.03f, p->radius_m * 1.03f, 0.18f, 8, SIM_TILE_STEEL, true, true);
                    sim_craft_add_box(out, cx, y0 + p->height_m + 0.04f, cz + p->radius_m * 1.06f, 0.92f, 0.08f, 0.72f, SIM_TILE_STEEL);
                    for (int s = -1; s <= 1; s += 2) {
                        Vec3f l0 = { cx + (float)s * 0.24f, y0 + p->height_m, cz + p->radius_m * 1.18f };
                        Vec3f l1 = { cx + (float)s * 0.24f, y0 - 0.75f,       cz + p->radius_m * 1.48f };
                        sim_craft_add_strut(out, l0, l1, 0.024f, 6, SIM_TILE_STEEL);
                    }
                    for (int rg = 0; rg < 7; ++rg) {
                        float f = (float)rg / 6.0f;
                        float ry = sim_lerpf(y0 + p->height_m - 0.15f, y0 - 0.60f, f);
                        float rz = cz + sim_lerpf(p->radius_m * 1.20f, p->radius_m * 1.46f, f);
                        sim_craft_add_box(out, cx, ry, rz, 0.48f, 0.025f, 0.035f, SIM_TILE_HULL_WHITE);
                    }
                    continue;
                }
                /* Ultra-Detailed Cryogenic Propellant Tank (32-seg barrel + welded seam rings + insulated raceways) */
                sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m, 32, tile, true, true);
                if (v->preset_idx == 13 && p->stage_idx == 0) {
                    /* Apollo CSM Service Module: 4 White Radiator Panels + 4 Quad-RCS Thruster Pods + 4-Dish High-Gain Antenna! */
                    for (int q = 0; q < 4; ++q) {
                        double a = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)q;
                        float ca = (float)cos(a), sa = (float)sin(a);
                        Vec3f rr = { ca, 0.0f, sa }, tt = { -sa, 0.0f, ca }, uu = { 0.0f, 1.0f, 0.0f };
                        Vec3f rad_c = { cx + ca * (p->radius_m + 0.05f), y0 + p->height_m * 0.48f, cz + sa * (p->radius_m + 0.05f) };
                        sim_craft_add_obox(out, rad_c, rr, uu, tt, 0.06f, p->height_m * 0.62f, 0.82f, SIM_TILE_HULL_WHITE);
                        Vec3f rcs_c = { cx + ca * (p->radius_m + 0.18f), y0 + p->height_m * 0.72f, cz + sa * (p->radius_m + 0.18f) };
                        sim_craft_add_obox(out, rcs_c, rr, uu, tt, 0.24f, 0.52f, 0.32f, SIM_TILE_INTERSTAGE);
                    }
                    Vec3f b0 = { cx + p->radius_m * 0.92f, y0 + 0.35f, cz };
                    Vec3f b1 = { cx + p->radius_m + 1.45f, y0 - 0.55f, cz };
                    sim_craft_add_strut(out, b0, b1, 0.045f, 6, SIM_TILE_STEEL);
                    for (int d = 0; d < 4; ++d) {
                        double da = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)d;
                        sim_craft_add_frustum(out, b1.x + 0.26f * (float)cos(da), b1.y - 0.18f, b1.z + 0.26f * (float)sin(da),
                                              0.24f, 0.06f, 0.14f, 10, SIM_TILE_HULL_WHITE, true, true);
                    }
                }
                /* Bolted bottom & top dome interstage adapter flanges */
                float fl_h = sim_clampf(p->height_m * 0.035f, 0.14f, 0.34f);
                sim_craft_add_frustum(out, cx, y0 + 0.03f, cz, p->radius_m * 1.028f, p->radius_m * 1.028f, fl_h, 32, SIM_TILE_STEEL, true, true);
                sim_craft_add_frustum(out, cx, y0 + p->height_m - fl_h - 0.03f, cz, p->top_radius_m * 1.028f, p->top_radius_m * 1.028f, fl_h, 32, SIM_TILE_STEEL, true, true);

                /* Friction-stir welded intermediate barrel seam rings (every ~7m on tall tanks) */
                int n_seams = (int)(p->height_m / 7.2f);
                if (n_seams > 4) n_seams = 4;
                for (int sm = 1; sm <= n_seams; ++sm) {
                    float f = (float)sm / (float)(n_seams + 1);
                    float r_s = sim_lerpf(p->radius_m, p->top_radius_m, f) * 1.014f;
                    sim_craft_add_frustum(out, cx, y0 + p->height_m * f - 0.06f, cz, r_s, r_s, 0.12f, 28, SIM_TILE_INTERSTAGE, true, true);
                }

                /* Twin Opposing Insulated LOX/Fuel Raceway Tunnels + Clamp Brackets + 90-deg Avionics Conduit */
                float pipe_r = sim_clampf(p->radius_m * 0.058f, 0.055f, 0.20f);
                for (int pp = 0; pp < 2; ++pp) {
                    float sgn = (pp == 0) ? 1.0f : -1.0f;
                    float px = cx + sgn * (p->radius_m + pipe_r * 0.72f);
                    /* Aerodynamic rectangular raceway shroud + round feed pipe core */
                    sim_craft_add_box(out, cx + sgn * (p->radius_m + pipe_r * 0.38f), y0 + p->height_m * 0.5f, cz,
                                      pipe_r * 1.35f, p->height_m - fl_h * 2.4f, pipe_r * 1.95f,
                                      (pp == 0) ? SIM_TILE_HULL_WHITE : SIM_TILE_STEEL);
                    sim_craft_add_frustum(out, px, y0 + fl_h, cz, pipe_r * 0.72f, pipe_r * 0.72f, p->height_m - fl_h * 2.0f, 8, SIM_TILE_STEEL, true, true);
                    int clamps = (p->height_m > 16.0f) ? 5 : 3;
                    for (int cl = 1; cl <= clamps; ++cl) {
                        float cy = y0 + p->height_m * ((float)cl / (float)(clamps + 1));
                        sim_craft_add_box(out, cx + sgn * (p->radius_m + pipe_r * 0.48f), cy, cz,
                                          pipe_r * 2.25f, 0.22f, pipe_r * 2.65f, SIM_TILE_INTERSTAGE);
                    }
                }
                /* Dorsal (+Z) Avionics Cable Conduit + Cryo Quick-Disconnect Umbilical Panel at base */
                float av_r = pipe_r * 0.65f;
                sim_craft_add_box(out, cx, y0 + p->height_m * 0.5f, cz + p->radius_m + av_r * 0.45f,
                                  av_r * 1.8f, p->height_m - fl_h * 2.5f, av_r * 1.1f, SIM_TILE_INTERSTAGE);
                sim_craft_add_box(out, cx, y0 + fl_h + 0.45f, cz - p->radius_m - av_r * 0.55f,
                                  av_r * 4.2f, 0.62f, av_r * 1.8f, SIM_TILE_STEEL);

                /* Deployed Titanium Grid Fins near top of Stage 0 booster (skip on Soyuz Blok A) */
                if (p->stage_idx == 0 && p->height_m > 15.0f && v->preset_idx != 10) {
                    float gf_y = y0 + p->height_m - 1.4f;
                    for (int gf = 0; gf < 4; ++gf) {
                        sim_craft_add_gridfin(out, p->top_radius_m, gf_y, gf);
                    }
                }
                /* Starship Stage 1 signature: Black Ceramic TPS Belly Shield + Twin Massive Aft Aero Body-Flaps! */
                if (v->preset_idx == 9 && p->stage_idx == 1) {
                    sim_craft_add_box(out, cx, y0 + p->height_m * 0.50f, cz - p->radius_m * 0.86f,
                                      p->radius_m * 1.42f, p->height_m * 0.96f, p->radius_m * 0.34f, SIM_TILE_INTERSTAGE);
                    for (int sg = -1; sg <= 1; sg += 2) {
                        float sx = (float)sg;
                        sim_craft_add_box(out, sx * (p->radius_m + 1.85f), y0 + 5.8f, cz - 0.55f,
                                          3.85f, 11.4f, 0.52f, SIM_TILE_INTERSTAGE);
                        sim_craft_add_box(out, sx * (p->radius_m + 0.12f), y0 + 5.8f, cz - 0.55f,
                                          0.65f, 11.8f, 0.88f, SIM_TILE_STEEL);
                    }
                }
            } else if (p->type == SIM_PART_BOOSTER) {
                float dx = (float)cos(ang), dz = (float)sin(ang);
                Vec3f rad_b = { dx, 0.0f, dz };
                Vec3f tan_b = { -dz, 0.0f, dx };
                Vec3f up_b  = { 0.0f, 1.0f, 0.0f };

                if (p->radius_m > p->top_radius_m * 1.35f) {
                    /* Authentic Russian Soyuz Tapered Conical Booster ("Морковка" — Blok B/V/G/D)! */
                    uint32_t bnoz_v0 = out->vertex_count;
                    float rb = p->radius_m * 0.28f;
                    float rr = p->radius_m * 0.44f;
                    sim_craft_add_manifold_ring(out, cx, y0 - 0.10f, cz, p->radius_m * 0.56f, 0.045f, 10, SIM_TILE_STEEL);
                    for (int e = 0; e < 4; ++e) {
                        double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)e;
                        float ex = cx + rr * (float)cos(ea), ez = cz + rr * (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, ex, y0 - 0.95f, ez, rb, 1.15f, 10, 0.0f, 0.0f);
                    }
                    sim_craft_tag_stage_nozzle(out, bnoz_v0, p->stage_idx, p->stage_idx == v->current_stage);

                    /* Iconic Soyuz Livery: bright orange base collar + frosted white LOX cone + dark-grey upper cone! */
                    float r_mid1 = sim_lerpf(p->radius_m, p->top_radius_m, 0.14f);
                    float r_mid2 = sim_lerpf(p->radius_m, p->top_radius_m, 0.64f);
                    sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, r_mid1, p->height_m * 0.14f, 24, SIM_TILE_BOOSTER, true, true);
                    sim_craft_add_frustum(out, cx, y0 + p->height_m * 0.14f, cz, r_mid1, r_mid2, p->height_m * 0.50f, 24, SIM_TILE_HULL_WHITE, true, true);
                    sim_craft_add_frustum(out, cx, y0 + p->height_m * 0.64f, cz, r_mid2, p->top_radius_m, p->height_m * 0.36f, 24, SIM_TILE_INTERSTAGE, true, true);
                    /* Upper Korolev-Cross Ball-Joint Thrust Cone + Steel Socket Strut into Blok A Core */
                    float y_top_b = y0 + p->height_m;
                    sim_craft_add_frustum(out, cx - dx * 0.18f, y_top_b, cz - dz * 0.18f,
                                          p->top_radius_m, 0.08f, 1.35f, 16, SIM_TILE_BOOSTER, false, false);
                    Vec3f soc_core = { dx * 1.24f, y_top_b + 0.92f, dz * 1.24f };
                    Vec3f soc_tip  = { cx - dx * 0.14f, y_top_b + 0.82f, cz - dz * 0.14f };
                    sim_craft_add_strut(out, soc_core, soc_tip, 0.18f, 8, SIM_TILE_STEEL);
                    sim_craft_add_sphere(out, soc_core.x, soc_core.y, soc_core.z, 0.24f, 6, 8, SIM_TILE_BOOSTER);

                    /* Mid & Lower Steel Structural Struts + Orange Triangular Aerodynamic Fin */
                    Vec3f core_lo  = { dx * 1.12f, y0 + 1.10f, dz * 1.12f };
                    Vec3f bst_lo   = { cx - dx * (p->radius_m * 0.62f), y0 + 1.10f, cz - dz * (p->radius_m * 0.62f) };
                    Vec3f core_mid = { dx * 1.20f, y0 + 10.5f, dz * 1.20f };
                    Vec3f bst_mid  = { cx - dx * (r_mid2 * 0.65f), y0 + 10.5f, cz - dz * (r_mid2 * 0.65f) };
                    sim_craft_add_strut(out, core_lo,  bst_lo,  0.14f, 6, SIM_TILE_STEEL);
                    sim_craft_add_strut(out, core_mid, bst_mid, 0.11f, 6, SIM_TILE_STEEL);
                    Vec3f fin_c = { cx + dx * (p->radius_m + 0.34f), y0 + 1.05f, cz + dz * (p->radius_m + 0.34f) };
                    sim_craft_add_obox(out, fin_c, rad_b, up_b, tan_b, 0.44f, 0.80f, 0.08f, SIM_TILE_BOOSTER);
                } else {
                    /* Ultra-Detailed SLS / Shuttle-Style Segmented Solid Rocket Booster (SRB) */
                    uint32_t bnoz_v0 = out->vertex_count;
                    sim_craft_add_parabolic_nozzle_tvc(out, cx, y0 - 1.25f, cz, p->radius_m * 0.72f, 1.40f, 14,
                                                       (p->stage_idx == v->current_stage) ? gp_base * 0.6f : 0.0f,
                                                       (p->stage_idx == v->current_stage) ? gy_base * 0.6f : 0.0f);
                    sim_craft_tag_stage_nozzle(out, bnoz_v0, p->stage_idx, p->stage_idx == v->current_stage);
                    sim_craft_add_frustum(out, cx, y0 - 0.42f, cz, p->radius_m * 1.18f, p->radius_m * 1.02f, 1.05f, 20, SIM_TILE_HULL_WHITE, true, true);

                    sim_craft_add_frustum(out, cx, y0 + 0.55f, cz, p->radius_m, p->top_radius_m, p->height_m - 0.55f, 22, SIM_TILE_BOOSTER, true, true);
                    for (int sg = 1; sg <= 4; ++sg) {
                        float fy = y0 + p->height_m * ((float)sg / 5.0f);
                        sim_craft_add_frustum(out, cx, fy - 0.11f, cz, p->radius_m * 1.036f, p->radius_m * 1.036f, 0.22f, 22, SIM_TILE_INTERSTAGE, true, true);
                    }
                    Vec3f tun_c = { cx + dx * (p->radius_m + 0.06f), y0 + p->height_m * 0.52f, cz + dz * (p->radius_m + 0.06f) };
                    sim_craft_add_obox(out, tun_c, rad_b, up_b, tan_b, 0.12f, p->height_m * 0.46f, 0.18f, SIM_TILE_STEEL);

                    float nc_h = p->radius_m * 2.45f;
                    sim_craft_add_frustum(out, cx, y0 + p->height_m, cz, p->top_radius_m, p->top_radius_m * 0.45f, nc_h * 0.62f, 22, SIM_TILE_HULL_WHITE, true, true);
                    sim_craft_add_frustum(out, cx, y0 + p->height_m + nc_h * 0.62f, cz, p->top_radius_m * 0.45f, 0.05f, nc_h * 0.38f, 18, SIM_TILE_INTERSTAGE, false, false);
                    Vec3f bsm_hi = { cx + dx * (p->top_radius_m * 0.88f), y0 + p->height_m + nc_h * 0.24f, cz + dz * (p->top_radius_m * 0.88f) };
                    Vec3f bsm_lo = { cx + dx * (p->radius_m * 1.12f),     y0 + 0.25f,                      cz + dz * (p->radius_m * 1.12f) };
                    sim_craft_add_obox(out, bsm_hi, rad_b, up_b, tan_b, 0.22f, 0.46f, 0.34f, SIM_TILE_INTERSTAGE);
                    sim_craft_add_obox(out, bsm_lo, rad_b, up_b, tan_b, 0.24f, 0.48f, 0.38f, SIM_TILE_INTERSTAGE);

                    Vec3f core_hi = { cx * 0.56f, y0 + p->height_m - 1.2f, cz * 0.56f };
                    Vec3f bst_hi  = { cx * 0.94f, y0 + p->height_m - 1.2f, cz * 0.94f };
                    sim_craft_add_strut(out, core_hi, bst_hi, 0.16f, 8, SIM_TILE_STEEL);
                    sim_craft_add_sphere(out, bst_hi.x, bst_hi.y, bst_hi.z, 0.22f, 6, 8, SIM_TILE_INTERSTAGE);

                    Vec3f bst_lo  = { cx * 0.94f, y0 + 1.85f, cz * 0.94f };
                    Vec3f core_lo = { cx * 0.56f, y0 + 1.85f, cz * 0.56f };
                    Vec3f core_d1 = { cx * 0.56f + tan_b.x * 0.72f, y0 + 0.95f, cz * 0.56f + tan_b.z * 0.72f };
                    Vec3f core_d2 = { cx * 0.56f - tan_b.x * 0.72f, y0 + 0.95f, cz * 0.56f - tan_b.z * 0.72f };
                    sim_craft_add_strut(out, core_lo, bst_lo, 0.14f, 6, SIM_TILE_STEEL);
                    sim_craft_add_strut(out, core_d1, bst_lo, 0.11f, 6, SIM_TILE_INTERSTAGE);
                    sim_craft_add_strut(out, core_d2, bst_lo, 0.11f, 6, SIM_TILE_INTERSTAGE);
                }
            } else if (p->type == SIM_PART_FIN) {
                float dx = (float)cos(ang), dz = (float)sin(ang);
                float span = sim_clampf(p->height_m * 0.62f, 1.35f, 3.10f);
                sim_craft_add_delta_fin(out, cx, y0, cz, dx, dz, p->height_m, span);
            } else if (p->type == SIM_PART_CAPSULE) {
                if (v->preset_idx == 9) {
                    static const float st_t[5] = { 0.00f, 0.34f, 0.64f, 0.86f, 1.00f };
                    static const float st_r[5] = { 1.00f, 0.89f, 0.64f, 0.32f, 0.06f };
                    for (int k = 0; k < 4; ++k) {
                        float ya = y0 + p->height_m * st_t[k];
                        float hb = p->height_m * (st_t[k + 1] - st_t[k]);
                        sim_craft_add_frustum(out, cx, ya, cz, p->radius_m * st_r[k], p->radius_m * st_r[k + 1], hb,
                                              32, SIM_TILE_STEEL, (k == 3), (k == 0));
                    }
                    for (int w = -1; w <= 1; ++w) {
                        sim_craft_add_box(out, (float)w * 1.35f, y0 + p->height_m * 0.24f, p->radius_m * 0.90f,
                                          0.88f, 1.45f, 0.25f, SIM_TILE_INTERSTAGE);
                    }
                    for (int sg = -1; sg <= 1; sg += 2) {
                        float sx = (float)sg;
                        sim_craft_add_box(out, sx * (p->radius_m * 0.80f + 1.15f), y0 + p->height_m * 0.50f, cz - 0.45f,
                                          2.55f, 5.40f, 0.42f, SIM_TILE_INTERSTAGE);
                        sim_craft_add_box(out, sx * (p->radius_m * 0.78f), y0 + p->height_m * 0.50f, cz - 0.45f,
                                          0.55f, 5.60f, 0.72f, SIM_TILE_STEEL);
                    }
                } else if (v->preset_idx == 12) {
                    /* Apollo LM "Eagle/Falcon": Faceted Grumman Ascent Cabin + Twin Windows + Radar Dishes + 4 Quad RCS! */
                    sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, p->top_radius_m * 1.15f, p->height_m, 8, SIM_TILE_STEEL, true, true);
                    sim_craft_add_box(out, cx, y0 + p->height_m * 0.48f, cz + p->radius_m * 0.72f, 1.56f, p->height_m * 0.84f, 0.78f, SIM_TILE_INTERSTAGE);
                    sim_craft_add_box(out, cx - 0.42f, y0 + p->height_m * 0.62f, cz + p->radius_m * 1.06f, 0.38f, 0.42f, 0.10f, SIM_TILE_CAPSULE);
                    sim_craft_add_box(out, cx + 0.42f, y0 + p->height_m * 0.62f, cz + p->radius_m * 1.06f, 0.38f, 0.42f, 0.10f, SIM_TILE_CAPSULE);
                    sim_craft_add_box(out, cx, y0 + p->height_m * 0.24f, cz + p->radius_m * 1.06f, 0.68f, 0.64f, 0.08f, SIM_TILE_HULL_WHITE);
                    for (int s = -1; s <= 1; s += 2) {
                        sim_craft_add_sphere(out, cx + (float)s * (p->radius_m * 0.92f), y0 + p->height_m * 0.42f, cz - 0.15f,
                                             0.68f, 8, 12, SIM_TILE_HULL_WHITE);
                        for (int fb = -1; fb <= 1; fb += 2) {
                            sim_craft_add_box(out, cx + (float)s * (p->radius_m * 1.05f), y0 + p->height_m * 0.64f,
                                              cz + (float)fb * 0.82f, 0.24f, 0.30f, 0.24f, SIM_TILE_INTERSTAGE);
                        }
                    }
                    sim_craft_add_frustum(out, cx, y0 + p->height_m + 0.04f, cz + 0.88f, 0.06f, 0.38f, 0.18f, 12, SIM_TILE_HULL_WHITE, true, true);
                    sim_craft_add_frustum(out, cx + 0.92f, y0 + p->height_m + 0.08f, cz + 0.15f, 0.08f, 0.44f, 0.20f, 12, SIM_TILE_ORANGE, true, true);
                } else {
                    sim_craft_add_capsule_detailed(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m);
                }
            } else if (p->type == SIM_PART_FAIRING) {
                sim_craft_add_fairing(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m);
            } else if (p->type == SIM_PART_DOCKING_PORT) {
                sim_craft_add_docking_port(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m);
            } else if (p->type == SIM_PART_SCIENCE_LAB) {
                sim_craft_add_science_lab(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m);
            } else if (p->type == SIM_PART_HAB_MODULE) {
                sim_craft_add_hab_module(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m);
            } else if (p->type == SIM_PART_RTG) {
                float dx = (float)cos(ang), dz = (float)sin(ang);
                sim_craft_add_rtg(out, cx, y0, cz, dx, dz, p->radius_m, p->height_m);
            } else if (p->type == SIM_PART_RCS_BLOCK) {
                float dx = (float)cos(ang), dz = (float)sin(ang);
                sim_craft_add_rcs_quad(out, cx, y0 + p->height_m * 0.5f, cz, dx, dz, fmaxf(p->radius_m, 0.14f));
            } else if (p->type == SIM_PART_LANDING_LEG) {
                if (v->preset_idx == 9 && (v->current_stage == 0 || v->gear_deploy < 0.02)) {
                    continue;
                }
                float dx = (float)cos(ang), dz = (float)sin(ang);
                sim_craft_add_landing_leg(out, cx, y0, cz, dx, dz,
                                          p->radius_m, p->height_m, (float)v->gear_deploy);
            } else if (p->type == SIM_PART_SOLAR_PANEL) {
                float dx = (float)cos(ang), dz = (float)sin(ang);
                sim_craft_add_solar_panel(out, cx, y0, cz, dx, dz,
                                          p->radius_m, p->height_m, (float)v->solar_deploy);
            } else if (p->type == SIM_PART_HEAT_SHIELD) {
                sim_craft_add_heat_shield(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m);
            } else if (p->type == SIM_PART_RADIAL_DECOUPLER) {
                float dx = (float)cos(ang), dz = (float)sin(ang);
                sim_craft_add_radial_decoupler(out, cx, y0, cz, dx, dz, p->radius_m, p->height_m);
            } else if (p->type == SIM_PART_PARACHUTE) {
                /* Detailed Parachute Recovery Canister (bolted flange + ribbed mortar cap + lanyard ring) */
                sim_craft_add_frustum(out, cx, y0, cz, p->radius_m * 1.03f, p->radius_m * 0.96f, p->height_m * 0.30f,
                                      20, SIM_TILE_STEEL, true, true);
                sim_craft_add_frustum(out, cx, y0 + p->height_m * 0.28f, cz,
                                      p->radius_m * 0.96f, p->top_radius_m, p->height_m * 0.64f,
                                      20, SIM_TILE_TOWER_RED, true, false);
                sim_craft_add_frustum(out, cx, y0 + p->height_m * 0.90f, cz,
                                      p->top_radius_m * 0.72f, p->top_radius_m * 0.52f, p->height_m * 0.14f,
                                      14, SIM_TILE_INTERSTAGE, true, false);
                if ((v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED ||
                     v->chute_state == SIM_CHUTE_COLLAPSING) && v->chute_deploy > 0.01) {
                    Quatd inv_att = sim_quatd_conj(v->att);
                    Vec3d dl = (vec3d_len(v->chute_dir_w) > 0.5)
                                   ? quatd_rotate_vec3(inv_att, v->chute_dir_w)
                                   : vec3d_make(0.0, 1.0, 0.0);
                    Vec3d up_w_v = (vec3d_len(v->rel_pos_m) > 100.0) ? vec3d_norm(v->rel_pos_m) : vec3d_make(0.0, 1.0, 0.0);
                    Vec3d ul = quatd_rotate_vec3(inv_att, up_w_v);
                    Vec3d wl = (vec3d_len(v->chute_wind_w) > 0.1)
                                   ? quatd_rotate_vec3(inv_att, v->chute_wind_w)
                                   : vec3d_make(1.0, 0.0, 0.0);
                    Vec3f dir_l  = { (float)dl.x, (float)dl.y, (float)dl.z };
                    Vec3f up_l   = { (float)ul.x, (float)ul.y, (float)ul.z };
                    Vec3f wind_l = { (float)wl.x, (float)wl.y, (float)wl.z };
                    /* True local ground-plane height along up_l (exact even if capsule rolled onto its side!) */
                    float ground_d = -(float)fmin(v->altitude_m, 500.0);
                    if (v->chute_state == SIM_CHUTE_COLLAPSING) {
                        /* Compute lowest vessel hull projection along true planetary up_l */
                        float r_side = fmaxf(p->radius_m * 1.4f, 0.85f);
                        float side_drop = r_side * sqrtf(fmaxf(0.0f, 1.0f - up_l.y * up_l.y));
                        ground_d = -side_drop;
                        if (up_l.y < 0.0f) ground_d = up_l.y * (y0 + p->height_m) - side_drop;
                    }
                    SimChuteGroundCtx gctx;
                    sim_chute_ground_ctx_init(&gctx, sys, v);
                    sim_craft_add_parachute_canopy_ex(out, &gctx, cx, y0 + p->height_m * 0.96f, cz,
                                                      p->radius_m, (float)v->chute_deploy,
                                                      v->chute_state == SIM_CHUTE_REEFED,
                                                      dir_l, up_l, wind_l,
                                                      (float)v->chute_flutter_phase,
                                                      (float)v->chute_stress,
                                                      (float)v->chute_collapse,
                                                      false, true, ground_d);
                }
            } else {
                /* Solid aerodynamic interstage skirt enclosing upper engine bay up to next tank */
                float skirt_h = p->height_m;
                float r_bot = p->radius_m;
                float r_top = p->top_radius_m;
                for (int j = 0; j < v->bp.part_count; ++j) {
                    const SimPartSpec *up = &v->bp.parts[j];
                    if (up->stage_idx == p->stage_idx + 1 && up->type == SIM_PART_TANK) {
                        float up_y0 = up->y_bottom_m - y_shift;
                        if (up_y0 > y0 + skirt_h) {
                            skirt_h = up_y0 - y0 + 0.08f;
                        }
                        r_top = up->radius_m;
                        break;
                    }
                }

                /* Authentic Open Hot-Staging Interstages (upper engine bells + plumbing visible inside!): */
                if (v->preset_idx == 9 && p->stage_idx == 0) {
                    /* SpaceX Starship Hot-Stage Ring: solid stainless blast dome + 24 dense dark rectangular vent baffles! */
                    sim_craft_add_frustum(out, cx, y0, cz, r_bot * 1.01f, r_bot * 1.01f, skirt_h * 0.34f, 32, SIM_TILE_INTERSTAGE, true, true);
                    sim_craft_add_frustum(out, cx, y0 + skirt_h * 0.32f, cz, r_bot * 0.96f, r_bot * 0.48f, skirt_h * 0.18f, 24, SIM_TILE_STEEL, true, false);
                    sim_craft_add_frustum(out, cx, y0 + skirt_h * 0.84f, cz, r_top * 1.01f, r_top * 1.01f, skirt_h * 0.16f, 32, SIM_TILE_INTERSTAGE, true, true);
                    for (int t = 0; t < 24; ++t) {
                        double a = 2.0 * SIM_PI * (double)t / 24.0;
                        float ca = (float)cos(a), sa = (float)sin(a);
                        Vec3f rr = { ca, 0.0f, sa }, tt = { -sa, 0.0f, ca }, uu = { 0.0f, 1.0f, 0.0f };
                        Vec3f pc = { cx + r_bot * 0.99f * ca, y0 + skirt_h * 0.60f, cz + r_bot * 0.99f * sa };
                        sim_craft_add_obox(out, pc, rr, uu, tt, 0.16f, skirt_h * 0.25f, 0.28f, SIM_TILE_INTERSTAGE);
                    }
                    continue;
                }
                if (v->preset_idx == 10 && p->stage_idx == 1) {
                    /* Authentic Soyuz-MS Diagonal Lattice Hot-Stage Truss wrapping visible RD-0110! */
                    sim_craft_add_frustum(out, cx, y0, cz, r_bot * 1.01f, r_bot * 1.01f, 0.28f, 28, SIM_TILE_BOOSTER, true, true);
                    sim_craft_add_frustum(out, cx, y0 + skirt_h - 0.28f, cz, r_top * 1.01f, r_top * 1.01f, 0.28f, 28, SIM_TILE_INTERSTAGE, true, true);
                    for (int t = 0; t < 12; ++t) {
                        double a0 = 2.0 * SIM_PI * (double)t / 12.0;
                        double a1 = 2.0 * SIM_PI * (double)(t + 1) / 12.0;
                        Vec3f b0 = { cx + r_bot * 0.97f * (float)cos(a0), y0 + 0.22f, cz + r_bot * 0.97f * (float)sin(a0) };
                        Vec3f b1 = { cx + r_bot * 0.97f * (float)cos(a1), y0 + 0.22f, cz + r_bot * 0.97f * (float)sin(a1) };
                        Vec3f t0 = { cx + r_top * 0.97f * (float)cos(a0), y0 + skirt_h - 0.22f, cz + r_top * 0.97f * (float)sin(a0) };
                        Vec3f t1 = { cx + r_top * 0.97f * (float)cos(a1), y0 + skirt_h - 0.22f, cz + r_top * 0.97f * (float)sin(a1) };
                        sim_craft_add_strut(out, b0, t1, 0.048f, 5, SIM_TILE_INTERSTAGE);
                        sim_craft_add_strut(out, b1, t0, 0.048f, 5, SIM_TILE_INTERSTAGE);
                    }
                    continue;
                }
                /* Solid smooth outer shell + heavy bottom/mid/top structural adapter rings */
                sim_craft_add_frustum(out, cx, y0, cz, r_bot, r_top, skirt_h, 28, SIM_TILE_INTERSTAGE, true, true);
                sim_craft_add_frustum(out, cx, y0, cz, r_bot * 1.028f, r_bot * 1.028f, 0.28f, 28, SIM_TILE_STEEL, true, true);
                sim_craft_add_frustum(out, cx, y0 + skirt_h - 0.30f, cz, r_top * 1.028f, r_top * 1.028f, 0.30f, 28, SIM_TILE_STEEL, true, true);

                /* Mid stiffening ring + 12 corrugated external stringers + 4 solid ullage retrorocket pods! */
                float r_mid = 0.5f * (r_bot + r_top);
                sim_craft_add_frustum(out, cx, y0 + skirt_h * 0.5f - 0.08f, cz,
                                      r_mid * 1.022f, r_mid * 1.022f, 0.16f, 28, SIM_TILE_STEEL, true, true);
                float str_r = sim_clampf(r_bot * 0.020f, 0.040f, 0.10f);
                for (int k = 0; k < 12; ++k) {
                    double ka = 2.0 * SIM_PI * (double)k / 12.0;
                    float ca = (float)cos(ka), sa = (float)sin(ka);
                    Vec3f p_lo = { cx + (r_bot + str_r * 0.45f) * ca, y0 + 0.26f, cz + (r_bot + str_r * 0.45f) * sa };
                    Vec3f p_hi = { cx + (r_top + str_r * 0.45f) * ca, y0 + skirt_h - 0.28f, cz + (r_top + str_r * 0.45f) * sa };
                    sim_craft_add_strut(out, p_lo, p_hi, str_r, 4, SIM_TILE_STEEL);

                    if ((k % 3) == 0) {
                        /* Solid Ullage / Retro-Rocket Blister Pod (Saturn V / Soyuz interstage detail!) */
                        Vec3f ur = { ca, 0.0f, sa };
                        Vec3f ut = { -sa, 0.0f, ca };
                        Vec3f uu = { 0.0f, 1.0f, 0.0f };
                        float pr = r_mid + str_r * 1.5f;
                        Vec3f pc = { cx + pr * ca, y0 + skirt_h * 0.52f, cz + pr * sa };
                        sim_craft_add_obox(out, pc, ur, uu, ut, str_r * 2.4f, fminf(skirt_h * 0.26f, 0.55f), str_r * 2.8f, SIM_TILE_HULL_WHITE);
                        sim_craft_add_frustum(out, pc.x + ca * str_r * 0.4f, pc.y - fminf(skirt_h * 0.34f, 0.72f), pc.z + sa * str_r * 0.4f,
                                              str_r * 1.35f, str_r * 0.75f, 0.24f, 8, SIM_TILE_NOZZLE, false, false);
                    }
                    float lx = cx + (r_top + str_r * 0.8f) * ca;
                    float lz = cz + (r_top + str_r * 0.8f) * sa;
                    sim_craft_add_box(out, lx, y0 + skirt_h - 0.38f, lz,
                                      str_r * 2.8f, 0.36f, str_r * 2.8f, SIM_TILE_TOWER_RED);
                }
            }
        }
    }

    /* Automatic Conical Diameter Tapering (smooth aerodynamic adapters between mismatched diameters!) */
    {
        int inline_idx[SIM_MAX_PARTS];
        int inline_cnt = 0;
        for (int i = 0; i < v->bp.part_count; ++i) {
            const SimPartSpec *p = &v->bp.parts[i];
            if (p->stage_idx < v->current_stage) continue;
            if (p->radial_offset_m > 0.05f || p->symmetry > 1) continue;
            if (p->type == SIM_PART_PARACHUTE || p->type == SIM_PART_DOCKING_PORT || p->type == SIM_PART_FAIRING) continue;
            inline_idx[inline_cnt++] = i;
        }
        for (int a = 1; a < inline_cnt; ++a) {
            int key = inline_idx[a];
            float ky = v->bp.parts[key].y_bottom_m;
            int b = a - 1;
            while (b >= 0 && v->bp.parts[inline_idx[b]].y_bottom_m > ky) {
                inline_idx[b + 1] = inline_idx[b];
                b--;
            }
            inline_idx[b + 1] = key;
        }
        for (int k = 0; k + 1 < inline_cnt; ++k) {
            const SimPartSpec *lo = &v->bp.parts[inline_idx[k]];
            const SimPartSpec *hi = &v->bp.parts[inline_idx[k + 1]];
            float y_join = (lo->y_bottom_m + lo->height_m) - y_shift;
            float hi_y0  = hi->y_bottom_m - y_shift;
            if (fabsf(hi_y0 - y_join) > 0.30f) continue;

            if (lo->type == SIM_PART_ENGINE && hi->radius_m > lo->top_radius_m) continue;
            if (hi->type == SIM_PART_ENGINE && lo->type == SIM_PART_DECOUPLER) continue;

            float r_lo = lo->top_radius_m;
            float r_hi = hi->radius_m;
            float dr = fabsf(r_lo - r_hi);
            if (dr < 0.07f) continue;

            if (r_lo > r_hi) {
                float max_h = fminf(hi->height_m * 0.62f, 2.25f);
                if (hi->type == SIM_PART_CAPSULE || hi->type == SIM_PART_HEAT_SHIELD) {
                    float h_sk = sim_clampf(dr * 1.10f, 0.25f, fminf(lo->height_m * 0.35f, 1.35f));
                    sim_craft_add_frustum(out, 0.0f, y_join - h_sk, 0.0f,
                                          r_lo * 1.012f, r_hi * 1.015f, h_sk + 0.04f,
                                          28, SIM_TILE_HULL_WHITE, true, true);
                    sim_craft_add_frustum(out, 0.0f, y_join - h_sk, 0.0f,
                                          r_lo * 1.026f, r_lo * 1.026f, 0.16f,
                                          28, SIM_TILE_STEEL, true, true);
                } else if (max_h > 0.22f) {
                    float h_sk = sim_clampf(dr * 1.15f, 0.28f, max_h);
                    SimCraftTileId sk_tile = (lo->type == SIM_PART_DECOUPLER) ? SIM_TILE_INTERSTAGE : SIM_TILE_HULL_WHITE;
                    sim_craft_add_frustum(out, 0.0f, y_join - 0.04f, 0.0f,
                                          r_lo * 1.010f, r_hi * 1.012f, h_sk + 0.04f,
                                          28, sk_tile, true, true);
                    sim_craft_add_frustum(out, 0.0f, y_join + h_sk - 0.14f, 0.0f,
                                          r_hi * 1.028f, r_hi * 1.028f, 0.16f,
                                          28, SIM_TILE_STEEL, true, true);
                }
            } else {
                float max_h = fminf(lo->height_m * 0.55f, 2.00f);
                if (max_h > 0.22f) {
                    float h_sk = sim_clampf(dr * 1.15f, 0.26f, max_h);
                    SimCraftTileId sk_tile = (hi->type == SIM_PART_DECOUPLER) ? SIM_TILE_INTERSTAGE : SIM_TILE_HULL_WHITE;
                    sim_craft_add_frustum(out, 0.0f, y_join - h_sk, 0.0f,
                                          r_lo * 1.012f, r_hi * 1.010f, h_sk + 0.04f,
                                          28, sk_tile, true, true);
                    sim_craft_add_frustum(out, 0.0f, y_join - h_sk, 0.0f,
                                          r_lo * 1.028f, r_lo * 1.028f, 0.16f,
                                          28, SIM_TILE_STEEL, true, true);
                }
            }
        }
    }
    return (out->vertex_count > 0 && out->index_count > 0);
}

/* Collects exact 3D nozzle exit coordinates & radii for EVERY individual engine bell on a part,
 * matching sim_craft_build_vessel_mesh_tvc 1:1 so fire exits EVERY nozzle with ZERO gap! */
/* Propellant exhaust spectral classes for Waterfall-style volumetric plumes:
 * 0=RP-1/LOX, 1=Methalox CH4/LOX (Starship Raptor), 2=Hydrolox LH2/LOX, 3=SRB, 4=Xenon Ion, 5=NERVA Nuclear */
typedef struct {
    float   x, y, z;
    float   r_bell;
    bool    is_srb;
    bool    gimbal;
    uint8_t fuel_type;
} SimNozzlePlumePoint;

static inline uint8_t sim_craft_classify_fuel(const SimVessel *v, const SimPartSpec *p, bool is_srb) {
    if (is_srb) return 3U;
    if (p->isp_vac_s >= 1500.0) return 4U; /* Hall / Dawn Xenon Ion */
    if (p->isp_vac_s >= 700.0)  return 5U; /* NERVA / DRACO Nuclear Thermal */
    if (v && v->preset_idx == 9) return 1U; /* SpaceX Starship Raptor Methalox */
    if (p->isp_vac_s >= 395.0 || (v && v->preset_idx == 1 && p->stage_idx >= 1)) return 2U; /* Hydrolox J-2 / RL10 */
    return 0U; /* RP-1 / LOX (F-1, Merlin, RD-107/108) */
}

static inline int sim_craft_collect_part_nozzles(const SimVessel *v,
                                                 const SimPartSpec *p,
                                                 float y_shift,
                                                 SimNozzlePlumePoint *out,
                                                 int max_out) {
    if (!v || !p || !out || max_out <= 0) return 0;
    int cnt = 0;
    int sym = (p->symmetry > 0) ? p->symmetry : 1;
    float y0 = p->y_bottom_m - y_shift;
    float r_bulk = p->top_radius_m;

    for (int s = 0; s < sym && cnt < max_out; ++s) {
        double ang = 2.0 * SIM_PI * (double)s / (double)sym;
        float cx = p->radial_offset_m * (float)cos(ang);
        float cz = p->radial_offset_m * (float)sin(ang);

        if (p->type == SIM_PART_BOOSTER) {
            if (p->radius_m > p->top_radius_m * 1.35f) {
                /* Soyuz conical booster: 4 individual RD-107 nozzles */
                float rb = p->radius_m * 0.28f;
                float rr = p->radius_m * 0.44f;
                for (int e = 0; e < 4 && cnt < max_out; ++e) {
                    double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)e;
                    out[cnt++] = (SimNozzlePlumePoint){
                        cx + rr * (float)cos(ea), y0 - 0.95f + rb * 0.28f, cz + rr * (float)sin(ea),
                        rb * 1.04f, false, false, 0U
                    };
                }
            } else {
                float rb = p->radius_m * 0.72f;
                out[cnt++] = (SimNozzlePlumePoint){ cx, y0 - 1.25f + rb * 0.26f, cz, rb * 1.04f, true, true, 0U };
            }
            continue;
        }

        if (v->preset_idx == 9 && p->stage_idx == 0) {
            /* Starship Super Heavy: 3 inner + 10 outer = 13 individual Raptor plumes */
            float rb = r_bulk * 0.165f;
            for (int e = 0; e < 3 && cnt < max_out; ++e) {
                double ea = 2.0 * SIM_PI * (double)e / 3.0;
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + r_bulk * 0.24f * (float)cos(ea), y0 + rb * 0.28f, cz + r_bulk * 0.24f * (float)sin(ea),
                    rb * 1.04f, false, true, 0U
                };
            }
            for (int e = 0; e < 10 && cnt < max_out; ++e) {
                double ea = 2.0 * SIM_PI * (double)e / 10.0;
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + r_bulk * 0.72f * (float)cos(ea), y0 + rb * 0.28f, cz + r_bulk * 0.72f * (float)sin(ea),
                    rb * 1.00f, false, true, 0U
                };
            }
        } else if (v->preset_idx == 9 && p->stage_idx == 1) {
            /* Starship Stage 1: 3 inner SL + 3 outer RVac = 6 individual Raptor plumes */
            float r_sl  = r_bulk * 0.18f;
            float r_vac = r_bulk * 0.30f;
            for (int e = 0; e < 3 && cnt + 1 < max_out; ++e) {
                double ea = 2.0 * SIM_PI * (double)e / 3.0;
                double ev = ea + SIM_PI / 3.0;
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + r_bulk * 0.22f * (float)cos(ea), y0 + 0.35f + r_sl * 0.26f, cz + r_bulk * 0.22f * (float)sin(ea),
                    r_sl * 1.04f, false, true, 0U
                };
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + r_bulk * 0.58f * (float)cos(ev), y0 + r_vac * 0.26f, cz + r_bulk * 0.58f * (float)sin(ev),
                    r_vac * 1.04f, false, false, 0U
                };
            }
        } else if (v->preset_idx == 10 && (p->stage_idx == 1 || p->stage_idx == 2)) {
            /* Soyuz-MS: 4 individual RD-108 / RD-0110 chamber plumes */
            float rb = r_bulk * 0.26f;
            float rr = r_bulk * 0.48f;
            for (int e = 0; e < 4 && cnt < max_out; ++e) {
                double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)e;
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + rr * (float)cos(ea), y0 + rb * 0.28f, cz + rr * (float)sin(ea),
                    rb * 1.04f, false, false, 0U
                };
            }
        } else if (p->stage_idx == 0 && p->thrust_vac_n > 6.5e6 && r_bulk >= 1.65f &&
                   v->preset_idx != 1 && v->preset_idx != 3 && p->isp_vac_s < 700.0) {
            /* Falcon-9 / Octa-9: 1 center + 8 outer = 9 individual Merlin plumes */
            float rb = r_bulk * 0.245f;
            out[cnt++] = (SimNozzlePlumePoint){ cx, y0 + rb * 0.28f, cz, rb * 1.04f, false, true, 0U };
            float rr = r_bulk * 0.62f;
            for (int e = 0; e < 8 && cnt < max_out; ++e) {
                double ea = 2.0 * SIM_PI * (double)e / 8.0;
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + rr * (float)cos(ea), y0 + rb * 0.28f, cz + rr * (float)sin(ea),
                    rb * 1.02f, false, true, 0U
                };
            }
        } else if (p->stage_idx <= 1 && v->preset_idx == 1) {
            /* Saturn V (Lunar-V): 1 center + 4 outer = 5 individual F-1 / J-2 plumes */
            float rb = r_bulk * 0.295f;
            out[cnt++] = (SimNozzlePlumePoint){ cx, y0 + rb * 0.28f, cz, rb * 1.04f, false, false, 0U };
            float rr = r_bulk * 0.68f;
            for (int e = 0; e < 4 && cnt < max_out; ++e) {
                double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)e;
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + rr * (float)cos(ea), y0 + rb * 0.28f, cz + rr * (float)sin(ea),
                    rb * 1.04f, false, true, 0U
                };
            }
        } else if (p->stage_idx == 0 && v->preset_idx == 2) {
            /* Aero-X1: 3 core triangular plumes */
            float rb = r_bulk * 0.35f;
            float rr = r_bulk * 0.44f;
            for (int e = 0; e < 3 && cnt < max_out; ++e) {
                double ea = 2.0 * SIM_PI * (double)e / 3.0;
                out[cnt++] = (SimNozzlePlumePoint){
                    cx + rr * (float)cos(ea), y0 + rb * 0.28f, cz + rr * (float)sin(ea),
                    rb * 1.04f, false, true, 0U
                };
            }
        } else {
            /* Single core / vacuum / nuclear / ion nozzle */
            float rb = fmaxf(p->radius_m * 0.85f, 0.22f);
            out[cnt++] = (SimNozzlePlumePoint){ cx, y0 + rb * 0.26f, cz, rb * 1.02f, false, true, 0U };
        }
    }
    for (int k = 0; k < cnt; ++k) {
        out[k].fuel_type = sim_craft_classify_fuel(v, p, out[k].is_srb);
    }
    return cnt;
}

static inline bool sim_craft_build_vessel_mesh_tvc(const SimVessel *v, const SimTvcState *tvc, SimCraftMesh *out) {
    return sim_craft_build_vessel_mesh_sys(v, tvc, NULL, out);
}

static inline bool sim_craft_build_vessel_mesh(const SimVessel *v, SimCraftMesh *out) {
    return sim_craft_build_vessel_mesh_sys(v, NULL, NULL, out);
}

/* ============================================================================
 * Compact 180 m Spaceport Launch Complex (Flush on Earth Sphere, Zero Blue Square)
 * + Procedural Charred Impact Crater Mesh for Stage 5.0.3 Explosions
 * ============================================================================ */

/* Compact ~180 m embankment height profile (sloped concrete-gravel apron tucked into Earth sphere) */
static inline float sim_pad_terrain_eval(float x, float z, float *out_water_w, float *out_sand_w) {
    float rad2 = x * x + z * z;
    float rad = sqrtf(rad2);
    float curv_drop = -rad2 / (2.0f * (float)SIM_EARTH_RADIUS_M);

    /* Raised concrete pad (+0.34 m above Earth terrain 0.0 m -> clean depth separation!) */
    float ramp_t = sim_smoothstepf(80.0f, 154.0f, rad);
    float edge_t = sim_smoothstepf(142.0f, 182.0f, rad);
    float h = 0.34f - 1.45f * ramp_t - 2.20f * edge_t * edge_t;

    /* uv.x = normalized radial distance [0..1] (182 m), uv.y = embankment shoulder weight */
    if (out_water_w) *out_water_w = sim_clampf(rad / 182.0f, 0.0f, 1.0f);
    if (out_sand_w)  *out_sand_w  = ramp_t;
    return h + curv_drop;
}

static inline bool sim_craft_build_launchpad_mesh(SimCraftMesh *out) {
    memset(out, 0, sizeof(*out));

    /* 1. Compact 182 m Sloped Concrete-Gravel Embankment Ramp seated cleanly on Earth's sphere */
    const uint32_t rad_rings = 8U;
    const uint32_t ang_segs  = 48U;
    const float r_steps[9] = {
        74.0f, 82.0f, 94.0f, 108.0f, 124.0f, 140.0f, 156.0f, 170.0f, 182.0f
    };

    uint32_t est_v = (rad_rings + 1U) * (ang_segs + 1U) + (ang_segs + 1U) * 2U;
    uint32_t est_i = rad_rings * ang_segs * 6U + ang_segs * 6U;
    if (!sim_craft_mesh_reserve(out, est_v, est_i)) return false;
    uint32_t t_base = out->vertex_count;

    for (uint32_t ir = 0; ir <= rad_rings; ++ir) {
        float rad = r_steps[ir];
        float eps = 2.0f;
        for (uint32_t ia = 0; ia <= ang_segs; ++ia) {
            uint32_t ia_w = (ia == ang_segs) ? 0U : ia;
            double a = 2.0 * SIM_PI * (double)ia_w / (double)ang_segs;
            float x = floorf(rad * (float)cos(a) * 100.0f + 0.5f) * 0.01f;
            float z = floorf(rad * (float)sin(a) * 100.0f + 0.5f) * 0.01f;

            float radial_n = 0.0f, ramp_w = 0.0f;
            float y   = sim_pad_terrain_eval(x, z, &radial_n, &ramp_w);
            float hx0 = sim_pad_terrain_eval(x - eps, z, NULL, NULL);
            float hx1 = sim_pad_terrain_eval(x + eps, z, NULL, NULL);
            float hz0 = sim_pad_terrain_eval(x, z - eps, NULL, NULL);
            float hz1 = sim_pad_terrain_eval(x, z + eps, NULL, NULL);

            float dhdx = (hx1 - hx0) / (2.0f * eps);
            float dhdz = (hz1 - hz0) / (2.0f * eps);
            float nx = -dhdx, ny = 1.0f, nz = -dhdz;
            float ninv = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz);
            nx *= ninv; ny *= ninv; nz *= ninv;

            float tx = 1.0f, ty = dhdx, tz = 0.0f;
            float tinv = 1.0f / sqrtf(tx * tx + ty * ty + tz * tz);
            tx *= tinv; ty *= tinv; tz *= tinv;

            SimCraftVertex *v = &out->vertices[out->vertex_count++];
            v->pos[0] = x; v->pos[1] = y; v->pos[2] = z;
            v->normal[0] = nx; v->normal[1] = ny; v->normal[2] = nz;
            /* tangent.w = -1.0 signals compact concrete-gravel embankment blending cleanly into Earth */
            v->tangent[0] = tx; v->tangent[1] = ty; v->tangent[2] = tz; v->tangent[3] = -1.0f;
            v->uv[0] = radial_n;
            v->uv[1] = ramp_w;
        }
    }

    for (uint32_t ir = 0; ir < rad_rings; ++ir) {
        for (uint32_t ia = 0; ia < ang_segs; ++ia) {
            uint32_t v00 = t_base + ir * (ang_segs + 1U) + ia;
            uint32_t v10 = t_base + (ir + 1U) * (ang_segs + 1U) + ia;
            out->indices[out->index_count++] = v00; out->indices[out->index_count++] = v00 + 1U; out->indices[out->index_count++] = v10 + 1U;
            out->indices[out->index_count++] = v00; out->indices[out->index_count++] = v10 + 1U; out->indices[out->index_count++] = v10;
        }
    }

    /* Downward tucked foundation skirt (-6 m) on outer rim so embankment never floats */
    {
        uint32_t sk_base = out->vertex_count;
        for (uint32_t ia = 0; ia <= ang_segs; ++ia) {
            SimCraftVertex top_v = out->vertices[t_base + rad_rings * (ang_segs + 1U) + ia];
            SimCraftVertex bot_v = top_v;
            bot_v.pos[1] -= 6.0f;
            out->vertices[out->vertex_count++] = top_v;
            out->vertices[out->vertex_count++] = bot_v;
        }
        for (uint32_t ia = 0; ia < ang_segs; ++ia) {
            uint32_t t0 = sk_base + ia * 2U;
            uint32_t b0 = t0 + 1U;
            uint32_t t1 = t0 + 2U;
            uint32_t b1 = t0 + 3U;
            out->indices[out->index_count++] = t0; out->indices[out->index_count++] = t1; out->indices[out->index_count++] = b1;
            out->indices[out->index_count++] = t0; out->indices[out->index_count++] = b1; out->indices[out->index_count++] = b0;
        }
    }

    /* 2. Octagonal Reinforced Concrete Pad Apron (r = 82 m, world-space 6.5 m slabs) + Flame Trench */
    uint32_t apron_v0 = out->vertex_count;
    sim_craft_add_frustum(out, 0.0f, -0.58f, 0.0f, 84.0f, 78.0f, 0.96f, 24, SIM_TILE_CONCRETE, true, false);
    sim_craft_mark_world_tiled(out, apron_v0, SIM_TILE_CONCRETE);
    /* Left & right heavy concrete flame trench walls */
    sim_craft_add_box(out, -7.2f, 0.25f, 0.0f, 5.4f, 2.2f, 24.0f, SIM_TILE_CONCRETE);
    sim_craft_add_box(out,  7.2f, 0.25f, 0.0f, 5.4f, 2.2f, 24.0f, SIM_TILE_CONCRETE);
    /* Steel launch ring deck spanning over trench */
    sim_craft_add_box(out, 0.0f, 1.05f, -7.0f, 9.6f, 0.65f, 5.5f, SIM_TILE_STEEL);
    sim_craft_add_box(out, 0.0f, 1.05f,  7.0f, 9.6f, 0.65f, 5.5f, SIM_TILE_STEEL);
    /* Sloped dual-ramp steel blast deflector wedge inside trench */
    for (int s = 0; s < 5; ++s) {
        float dz = (float)s * 1.9f;
        float hy = 0.85f - (float)s * 0.22f;
        sim_craft_add_box(out, 0.0f, hy - 0.55f,  dz, 8.2f, 0.45f, 2.1f, SIM_TILE_STEEL);
        if (s > 0) {
            sim_craft_add_box(out, 0.0f, hy - 0.55f, -dz, 8.2f, 0.45f, 2.1f, SIM_TILE_STEEL);
        }
    }
    /* 4 Articulated Hold-Down Clamps */
    for (int k = 0; k < 4; ++k) {
        double a = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)k;
        float px = 5.0f * (float)cos(a);
        float pz = 5.0f * (float)sin(a);
        sim_craft_add_box(out, px, 1.95f, pz, 1.15f, 2.1f, 1.15f, SIM_TILE_STEEL);
        sim_craft_add_box(out, px * 0.86f, 2.85f, pz * 0.86f, 1.2f, 0.45f, 0.65f, SIM_TILE_TOWER_RED);
    }

    /* 3. Open-Lattice Steel Truss Umbilical Service Tower (7 bays, corner columns + X-bracing) */
    const float tx = -16.5f;
    const float tz = 0.0f;
    const float half_w = 2.8f;
    const float bay_h = 9.2f;
    const int bays = 7;
    const float c_off[4][2] = { {-half_w, -half_w}, {half_w, -half_w}, {half_w, half_w}, {-half_w, half_w} };

    sim_craft_add_box(out, tx, 0.1f, tz, 7.2f, 1.2f, 7.2f, SIM_TILE_CONCRETE);

    for (int b = 0; b < bays; ++b) {
        SimCraftTileId bt = (b % 2 == 0) ? SIM_TILE_TOWER_RED : SIM_TILE_TOWER_WHT;
        float y_lo = 0.7f + (float)b * bay_h;
        float y_hi = y_lo + bay_h;

        for (int c = 0; c < 4; ++c) {
            Vec3f p0 = { tx + c_off[c][0], y_lo, tz + c_off[c][1] };
            Vec3f p1 = { tx + c_off[c][0], y_hi, tz + c_off[c][1] };
            sim_craft_add_strut(out, p0, p1, 0.34f, 6, bt);
        }
        for (int f = 0; f < 4; ++f) {
            int f2 = (f + 1) % 4;
            Vec3f bl = { tx + c_off[f ][0], y_lo, tz + c_off[f ][1] };
            Vec3f br = { tx + c_off[f2][0], y_lo, tz + c_off[f2][1] };
            Vec3f tl = { tx + c_off[f ][0], y_hi, tz + c_off[f ][1] };
            Vec3f tr = { tx + c_off[f2][0], y_hi, tz + c_off[f2][1] };
            sim_craft_add_strut(out, tl, tr, 0.22f, 4, bt);
            sim_craft_add_strut(out, bl, tr, 0.14f, 4, bt);
            sim_craft_add_strut(out, br, tl, 0.14f, 4, bt);
        }
        sim_craft_add_box(out, tx, y_hi - 0.15f, tz, half_w * 2.05f, 0.28f, half_w * 2.05f, SIM_TILE_STEEL);
    }

    /* Lightning arrestor mast + crew access arm (44 m) & cryogenic umbilical truss arm (24.5 m) */
    float tower_top = 0.7f + (float)bays * bay_h;
    sim_craft_add_frustum(out, tx, tower_top, tz, 0.45f, 0.06f, 16.0f, 8, SIM_TILE_STEEL, false, false);
    sim_craft_add_box(out, tx + 7.2f, 44.0f, tz, 11.2f, 2.2f, 2.2f, SIM_TILE_TOWER_WHT);
    sim_craft_add_box(out, tx + 6.4f, 24.5f, tz, 9.6f, 1.1f, 1.3f, SIM_TILE_STEEL);

    /* 4. Two Elevated Spherical Cryogenic LOX/LH2 Storage Tanks + Support Legs + Feedlines */
    const float tank_z[2] = { -30.0f, 30.0f };
    for (int t = 0; t < 2; ++t) {
        float cx = 44.0f;
        float cy = 11.5f;
        float cz = tank_z[t];
        float tr = 7.4f;
        sim_craft_add_sphere(out, cx, cy, cz, tr, 14, 24, SIM_TILE_CRYO_TANK);
        for (int lg = 0; lg < 6; ++lg) {
            double la = 2.0 * SIM_PI * (double)lg / 6.0;
            Vec3f top_p = { cx + tr * 0.94f * (float)cos(la), cy - 0.6f, cz + tr * 0.94f * (float)sin(la) };
            Vec3f bot_p = { cx + tr * 1.08f * (float)cos(la), -0.4f,     cz + tr * 1.08f * (float)sin(la) };
            sim_craft_add_strut(out, bot_p, top_p, 0.36f, 6, SIM_TILE_STEEL);
        }
        Vec3f pipe_a = { cx - tr * 0.4f, 1.2f, cz };
        Vec3f pipe_b = { 12.0f, 1.2f, cz * 0.25f };
        sim_craft_add_strut(out, pipe_a, pipe_b, 0.42f, 8, SIM_TILE_CRYO_TANK);
    }

    /* 5. Compact Perimeter Lightning Masts & Crawlerway Ramp Stub (strictly inside 155 m radius!) */
    for (int m = 0; m < 4; ++m) {
        double a = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)m;
        float mx = 68.0f * (float)cos(a);
        float mz = 68.0f * (float)sin(a);
        sim_craft_add_frustum(out, mx, -0.30f, mz, 0.55f, 0.14f, 36.0f, 8, SIM_TILE_STEEL, true, false);
    }
    {
        uint32_t cw_v0 = out->vertex_count;
        sim_craft_add_box(out, 0.0f, 0.12f, -108.0f, 24.0f, 0.45f, 68.0f, SIM_TILE_CONCRETE);
        sim_craft_mark_world_tiled(out, cw_v0, SIM_TILE_CONCRETE);
    }

    return (out->vertex_count > 0 && out->index_count > 0);
}

/* Unit-radius 3D recessed impact crater mesh (scaled by (R, depth_m, R)):
 *   - True excavated parabolic pit (-1.00 at center) + jagged upturned rim (+0.38 at r=1.0)
 *   - Tapering ejecta skirt out to r=1.68 (blends seamlessly into carved CDLOD terrain!)
 *   - 14 integrated angular planetary rim boulders (tangent.w = -4.2) */
static inline bool sim_craft_build_crater_mesh(SimCraftMesh *out) {
    memset(out, 0, sizeof(*out));
    const uint32_t rings = 10U;
    const uint32_t segs  = 32U;
    const float r_prof[11] = { 0.00f, 0.16f, 0.34f, 0.54f, 0.72f, 0.88f, 1.00f, 1.14f, 1.32f, 1.50f, 1.68f };
    const float y_prof[11] = {-0.96f,-0.92f,-0.80f,-0.58f,-0.28f, 0.12f, 0.38f, 0.24f, 0.11f, 0.04f, 0.00f };

    const uint32_t boulder_cnt = 14U;
    uint32_t need_v = (rings + 1U) * (segs + 1U) + boulder_cnt * 64U;
    uint32_t need_i = rings * segs * 6U + boulder_cnt * 300U;
    if (!sim_craft_mesh_reserve(out, need_v, need_i)) return false;

    for (uint32_t ir = 0; ir <= rings; ++ir) {
        float rr = r_prof[ir];
        float yy = y_prof[ir];
        uint32_t rm = (ir > 0U) ? (ir - 1U) : 0U;
        uint32_t rp = (ir < rings) ? (ir + 1U) : rings;
        float dr = fmaxf(r_prof[rp] - r_prof[rm], 1e-4f);
        float dy = y_prof[rp] - y_prof[rm];
        float slope = dy / dr;

        for (uint32_t ia = 0; ia <= segs; ++ia) {
            uint32_t ia_w = (ia == segs) ? 0U : ia;
            double a = 2.0 * SIM_PI * (double)ia_w / (double)segs;
            float ca = (float)cos(a), sa = (float)sin(a);

            /* Natural angular jaggedness on crater wall & raised ejecta rim */
            float jag = 0.07f * sinf((float)a * 5.0f + 0.6f) + 0.045f * cosf((float)a * 9.0f - 1.1f);
            float r_eff = (ir == 0U) ? 0.0f : (rr * (1.0f + jag * sim_smoothstepf(0.15f, 1.0f, rr)));
            float y_eff = yy + jag * 0.22f * sim_smoothstepf(0.45f, 1.05f, rr) * (1.0f - sim_smoothstepf(1.10f, 1.65f, rr));

            float nx = -slope * ca, ny = 1.0f, nz = -slope * sa;
            float ninv = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz);
            nx *= ninv; ny *= ninv; nz *= ninv;

            SimCraftVertex *v = &out->vertices[out->vertex_count++];
            v->pos[0] = r_eff * ca;
            v->pos[1] = y_eff;
            v->pos[2] = r_eff * sa;
            v->normal[0] = nx;
            v->normal[1] = ny;
            v->normal[2] = nz;
            /* tangent.w = -3.0 signals planetary-geology impact crater shader in vessel.frag */
            v->tangent[0] = -sa;
            v->tangent[1] = 0.0f;
            v->tangent[2] = ca;
            v->tangent[3] = -3.0f;
            v->uv[0] = rr; /* [0..1.68]: <1 inside pit, ~1 rim crest, >1 ejecta blanket */
            v->uv[1] = (float)ia / (float)segs;
        }
    }

    for (uint32_t ir = 0; ir < rings; ++ir) {
        for (uint32_t ia = 0; ia < segs; ++ia) {
            uint32_t v00 = ir * (segs + 1U) + ia;
            uint32_t v10 = (ir + 1U) * (segs + 1U) + ia;
            out->indices[out->index_count++] = v00; out->indices[out->index_count++] = v00 + 1U; out->indices[out->index_count++] = v10 + 1U;
            out->indices[out->index_count++] = v00; out->indices[out->index_count++] = v10 + 1U; out->indices[out->index_count++] = v10;
        }
    }

    /* 14 scattered jagged planetary rim boulders & ejecta blocks around the crater rim! */
    for (uint32_t b = 0; b < boulder_cnt; ++b) {
        uint32_t h = (b * 2654435761U) ^ 0x9E3779B9U;
        double ang = 2.0 * SIM_PI * ((double)b / (double)boulder_cnt) + (double)(h & 255U) * (0.30 / 255.0);
        float rad_b = 0.88f + 0.56f * (float)((h >> 8) & 255U) * (1.0f / 255.0f);
        float sz    = 0.055f + 0.065f * (float)((h >> 16) & 255U) * (1.0f / 255.0f);
        float bx = rad_b * (float)cos(ang);
        float bz = rad_b * (float)sin(ang);
        /* Seat boulder cleanly onto the raised rim slope */
        float by = (rad_b < 1.05f) ? 0.34f : (0.34f * (1.0f - (rad_b - 1.05f) / 0.65f));
        if (by < 0.03f) by = 0.03f;
        /* Use surf_type = 0 here; vessel.frag decodes the real planet surfType from pc.camPos.w! */
        uint32_t v0_b = out->vertex_count;
        sim_craft_add_rock_boulder(out, bx, by + sz * 0.45f, bz, sz * 1.15f, sz * 1.55f, sz * 0.90f, h, 0);
        for (uint32_t vi = v0_b; vi < out->vertex_count; ++vi) {
            out->vertices[vi].tangent[3] = -4.2f; /* Crater-embedded planetary boulder tag */
        }
    }
    return (out->vertex_count > 0 && out->index_count > 0);
}


/* ============================================================================
 * 3D PBR Vehicle Assembly Building (VAB / SPH) Hangar Interior (140m x 140m x 142m)
 * Features: concrete slab floor w/ crawler turntable & safety stripes, 8 structural
 * steel columns, 3 tiered gantry catwalk balconies, open bay doorway, roof trusses
 * and a giant yellow-orange overhead bridge crane with trolley & hooks!
 * ============================================================================ */
static inline bool sim_craft_build_hangar_mesh(SimCraftMesh *out) {
    memset(out, 0, sizeof(*out));
    if (!sim_craft_mesh_reserve(out, 6144U, 12288U)) return false;

    /* 1. Reinforced Concrete Hangar Floor (140m x 140m, world-tiled 6.5m slabs at y = -0.30..0.0) */
    uint32_t fl_v0 = out->vertex_count;
    sim_craft_add_box(out, 0.0f, -0.35f, 0.0f, 140.0f, 0.70f, 140.0f, SIM_TILE_CONCRETE);
    sim_craft_mark_world_tiled(out, fl_v0, SIM_TILE_CONCRETE);

    /* Central Launch-Table Steel Assembly Turntable Ring + 8 Yellow-Orange Safety Hazard Markers */
    sim_craft_add_frustum(out, 0.0f, -0.04f, 0.0f, 11.2f, 10.6f, 0.14f, 32, SIM_TILE_INTERSTAGE, true, false);
    sim_craft_add_frustum(out, 0.0f,  0.02f, 0.0f,  9.6f,  9.4f, 0.09f, 32, SIM_TILE_STEEL,      true, false);
    for (int k = 0; k < 8; ++k) {
        double a = 2.0 * SIM_PI * (double)k / 8.0;
        float ca = (float)cos(a), sa = (float)sin(a);
        Vec3f r0 = { ca, 0.0f, sa }, t0 = { -sa, 0.0f, ca }, u0 = { 0.0f, 1.0f, 0.0f };
        Vec3f hc = { ca * 13.8f, 0.05f, sa * 13.8f };
        sim_craft_add_obox(out, hc, r0, u0, t0, 1.15f, 0.04f, 2.8f, SIM_TILE_ORANGE);
    }
    /* Crawlerway Steel Rail Tracks leading straight out through the open +Z hangar bay door! */
    for (int s = -1; s <= 1; s += 2) {
        sim_craft_add_box(out, (float)s * 12.0f, 0.06f, 34.0f, 1.6f, 0.12f, 68.0f, SIM_TILE_STEEL);
        sim_craft_add_box(out, (float)s * 14.5f, 0.04f, 34.0f, 0.45f, 0.06f, 68.0f, SIM_TILE_ORANGE);
    }

    /* 2. Massive Vertical Steel Wall Columns, Side Bay Walls & Rear Structural Wall (y = 0..138 m) */
    const float wall_x = 64.0f;
    const float wall_z = 64.0f;
    const float h_roof = 138.0f;

    /* Solid insulated back wall (-Z) & side walls (+/-X) with contrasting steel ribs */
    sim_craft_add_box(out,  0.0f,          h_roof * 0.5f, -wall_z - 1.5f, wall_x * 2.04f, h_roof, 2.5f, SIM_TILE_HULL_WHITE);
    sim_craft_add_box(out, -wall_x - 1.5f, h_roof * 0.5f,  0.0f,          2.5f, h_roof, wall_z * 2.04f, SIM_TILE_HULL_WHITE);
    sim_craft_add_box(out,  wall_x + 1.5f, h_roof * 0.5f,  0.0f,          2.5f, h_roof, wall_z * 2.04f, SIM_TILE_HULL_WHITE);
    /* Upper front lintel header above the giant open +Z rocket rollout doorway (open 0..118 m, 54 m wide!) */
    sim_craft_add_box(out,  0.0f,          128.0f, wall_z + 1.2f, wall_x * 2.04f, 20.0f, 2.4f, SIM_TILE_STEEL);
    sim_craft_add_box(out, -46.0f,         59.0f,  wall_z + 1.2f, 36.0f, 118.0f, 2.4f, SIM_TILE_HULL_WHITE);
    sim_craft_add_box(out,  46.0f,         59.0f,  wall_z + 1.2f, 36.0f, 118.0f, 2.4f, SIM_TILE_HULL_WHITE);
    /* Iconic orange-red doorway framing pillars flanking the rollout bay */
    sim_craft_add_box(out, -27.5f,         59.0f,  wall_z,        1.8f, 118.0f, 3.2f, SIM_TILE_TOWER_RED);
    sim_craft_add_box(out,  27.5f,         59.0f,  wall_z,        1.8f, 118.0f, 3.2f, SIM_TILE_TOWER_RED);

    /* Heavy Steel Wall Pilasters + X-Braced Truss Columns along Left/Right & Rear Walls */
    const float col_z[4] = { -54.0f, -18.0f, 18.0f, 54.0f };
    for (int s = -1; s <= 1; s += 2) {
        float sx = (float)s * (wall_x - 1.2f);
        for (int i = 0; i < 4; ++i) {
            sim_craft_add_box(out, sx, h_roof * 0.5f, col_z[i], 2.4f, h_roof, 2.4f, SIM_TILE_STEEL);
        }
        /* Horizontal structural steel crane-rail beam running at Y = 122 m */
        sim_craft_add_box(out, (float)s * (wall_x - 3.0f), 122.0f, 0.0f, 3.2f, 3.6f, wall_z * 1.98f, SIM_TILE_ORANGE);
    }
    for (int c = -2; c <= 2; ++c) {
        sim_craft_add_box(out, (float)c * 24.0f, h_roof * 0.5f, -wall_z + 1.0f, 2.4f, h_roof, 2.4f, SIM_TILE_STEEL);
    }

    /* 3. Three Tiered Steel Assembly Gantry Catwalk Balconies (Y = 26 m, 58 m, 92 m) + Swing-Arm Platforms! */
    const float deck_y[3] = { 26.0f, 58.0f, 92.0f };
    for (int d = 0; d < 3; ++d) {
        float yd = deck_y[d];
        /* Rear & side steel catwalk walkways wrapping the assembly bay */
        sim_craft_add_box(out,  0.0f,          yd, -wall_z + 6.5f, wall_x * 1.92f, 1.1f, 11.0f, SIM_TILE_INTERSTAGE);
        sim_craft_add_box(out, -wall_x + 6.5f, yd,  0.0f,          11.0f, 1.1f, wall_z * 1.88f, SIM_TILE_INTERSTAGE);
        sim_craft_add_box(out,  wall_x - 6.5f, yd,  0.0f,          11.0f, 1.1f, wall_z * 1.88f, SIM_TILE_INTERSTAGE);
        /* Bright orange safety toe-kick / handrail bands along inner balcony edge */
        sim_craft_add_box(out,  0.0f,          yd + 1.4f, -wall_z + 11.8f, wall_x * 1.72f, 0.35f, 0.35f, SIM_TILE_ORANGE);
        sim_craft_add_box(out, -wall_x + 11.8f, yd + 1.4f,  0.0f,          0.35f, 0.35f, wall_z * 1.70f, SIM_TILE_ORANGE);
        sim_craft_add_box(out,  wall_x - 11.8f, yd + 1.4f,  0.0f,          0.35f, 0.35f, wall_z * 1.70f, SIM_TILE_ORANGE);

        /* Retracted Service Work-Platform Arms pointing inward toward center bay (safe 26 m clearance!) */
        for (int s = -1; s <= 1; s += 2) {
            float sx = (float)s;
            sim_craft_add_box(out, sx * 42.0f, yd, -12.0f, 22.0f, 1.4f, 8.5f, SIM_TILE_STEEL);
            sim_craft_add_box(out, sx * 31.2f, yd + 1.2f, -12.0f, 0.6f, 0.45f, 8.6f, SIM_TILE_TOWER_RED);
        }
    }

    /* 4. Giant Overhead Yellow-Orange Bridge Crane (Y = 127 m) with Trolley & Twin Hoist Cables */
    const float cr_z = -8.0f;
    sim_craft_add_box(out, 0.0f, 127.0f, cr_z - 3.5f, wall_x * 1.92f, 4.2f, 2.2f, SIM_TILE_ORANGE);
    sim_craft_add_box(out, 0.0f, 127.0f, cr_z + 3.5f, wall_x * 1.92f, 4.2f, 2.2f, SIM_TILE_ORANGE);
    /* Central hoist trolley carriage + operator cab + twin vertical steel hoist cables */
    sim_craft_add_box(out, 0.0f, 129.8f, cr_z, 11.5f, 3.4f, 10.0f, SIM_TILE_STEEL);
    sim_craft_add_box(out, 8.0f, 124.2f, cr_z + 4.8f, 3.8f, 3.2f, 3.2f, SIM_TILE_CAPSULE);
    for (int s = -1; s <= 1; s += 2) {
        Vec3f c0 = { (float)s * 2.2f, 128.0f, cr_z };
        Vec3f c1 = { (float)s * 2.2f, 116.0f, cr_z };
        sim_craft_add_strut(out, c0, c1, 0.14f, 6, SIM_TILE_INTERSTAGE);
    }
    sim_craft_add_box(out, 0.0f, 115.2f, cr_z, 5.8f, 1.8f, 2.2f, SIM_TILE_ORANGE);

    /* 5. Roof Truss Grid & Overhead High-Bay Skylight Panels (Y = 138 m) */
    for (int r = -2; r <= 2; ++r) {
        float rz = (float)r * 26.0f;
        sim_craft_add_box(out, 0.0f, h_roof, rz, wall_x * 2.02f, 2.4f, 2.2f, SIM_TILE_STEEL);
        /* Bright white high-bay LED lighting bars suspended under roof girders */
        sim_craft_add_box(out, -28.0f, h_roof - 1.6f, rz, 18.0f, 0.6f, 2.6f, SIM_TILE_TOWER_WHT);
        sim_craft_add_box(out,  28.0f, h_roof - 1.6f, rz, 18.0f, 0.6f, 2.6f, SIM_TILE_TOWER_WHT);
    }
    /* Solid roof deck above trusses */
    sim_craft_add_box(out, 0.0f, h_roof + 2.2f, 0.0f, wall_x * 2.06f, 1.8f, wall_z * 2.06f, SIM_TILE_INTERSTAGE);

    return (out->vertex_count > 0 && out->index_count > 0);
}

#endif /* SIM_CRAFT_GFX_H */
