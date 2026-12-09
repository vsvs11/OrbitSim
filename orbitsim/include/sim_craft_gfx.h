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

#define SIM_CRAFT_ATLAS_SIZE 1024U
#define SIM_CRAFT_TILE_GRID  4U
#define SIM_CRAFT_TILE_PX    256U
#define SIM_SHADOW_MAP_SIZE  1024U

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
    SIM_TILE_GRASS      = 11,
    SIM_TILE_SAND       = 12,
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
    const float pad = 4.0f / (float)SIM_CRAFT_ATLAS_SIZE; /* Prevents mipmap bleed across tiles */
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
                float seam = (sx > 0.475f || sy > 0.465f) ? 1.0f : 0.0f;
                /* Rivets along horizontal panel seams */
                float rx = fabsf(fmodf(u * 32.0f, 1.0f) - 0.5f);
                float ry = fabsf(sy - 0.41f);
                float rivet = (rx < 0.14f && ry < 0.03f) ? 1.0f : 0.0f;
                float pid = (float)(sim_hash2p((int32_t)(u * 4.0f), (int32_t)(v * 6.0f), 16, seed) & 0xFFU) / 255.0f;
                float tone = 0.88f + 0.06f * pid + 0.03f * n_lo - 0.18f * seam - 0.05f * rivet;
                /* Subtle vertical soot streaks near bottom */
                float grime = sim_smoothstepf(0.35f, 0.0f, v) * sim_clampf(0.4f + 0.6f * n_lo, 0.0f, 1.0f) * 0.20f;
                tone -= grime;
                cr = tone; cg = tone * 1.005f; cb = tone * 1.015f;
                ao = 1.0f - 0.42f * seam - 0.12f * grime;
                rough = 0.24f + 0.24f * seam + 0.30f * grime + 0.08f * n_hi;
                metal = 0.22f;
                h = 0.50f - 0.32f * seam + 0.14f * rivet + 0.04f * n_hi;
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
                rough = 0.38f - 0.10f * ring + 0.16f * seam + 0.06f * n_hi;
                metal = (sep_band > 0.5f) ? 0.12f : (0.58f + 0.28f * ring);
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
                rough = 0.32f + 0.18f * soot + 0.06f * n_lo;
                metal = 0.88f;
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
                rough = 0.74f + 0.12f * n_hi;
                metal = 0.04f;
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
                if (win > 0.5f)   { cr = 0.05f; cg = 0.08f; cb = 0.14f; rough = 0.08f; metal = 0.25f; }
                else              { rough = sim_lerpf(0.28f, 0.62f, base_band); metal = 0.20f; }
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
                rough = 0.32f + 0.18f * seam;
                metal = 0.18f;
                h = 0.50f - 0.25f * seam + 0.05f * n_hi;
                break;
            }
            case SIM_TILE_STEEL: {
                /* Brushed dark titanium/steel for grid fins, pipes, clamps & blast deflector */
                float brush = sim_fbm2p(u * 0.25f, v * 3.0f, 16, 3, seed);
                float base = 0.26f + 0.08f * brush + 0.04f * n_hi;
                cr = base; cg = base * 1.02f; cb = base * 1.07f;
                ao = 0.85f + 0.15f * brush;
                rough = 0.30f + 0.14f * n_lo;
                metal = 0.90f;
                h = 0.50f + 0.15f * brush + 0.08f * n_hi;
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
                rough = 0.44f + 0.16f * n_hi;
                metal = 0.55f;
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
                rough = 0.84f + 0.10f * n_hi;
                metal = 0.02f;
                h = 0.50f - 0.35f * joint + 0.18f * n_hi + 0.10f * n_lo;
                break;
            }
            case SIM_TILE_ASPHALT: {
                float stripe = (fabsf(u - 0.5f) < 0.03f && fmodf(v * 4.0f, 1.0f) < 0.55f) ? 1.0f : 0.0f;
                float base = 0.18f + 0.06f * n_hi + 0.04f * n_lo;
                cr = sim_lerpf(base, 0.85f, stripe);
                cg = sim_lerpf(base * 1.02f, 0.85f, stripe);
                cb = sim_lerpf(base * 1.05f, 0.84f, stripe);
                rough = 0.86f;
                metal = 0.02f;
                h = 0.50f + 0.22f * n_hi;
                break;
            }
            case SIM_TILE_GRASS: {
                /* Even organic meadow grain (macro color variation applied in world space to prevent tiling grid) */
                float tuft = 0.5f + 0.30f * n_lo + 0.42f * n_hi;
                cr = 0.155f + 0.055f * tuft;
                cg = 0.285f + 0.085f * tuft;
                cb = 0.105f + 0.032f * tuft;
                rough = 0.90f + 0.05f * n_hi;
                metal = 0.0f;
                h = 0.50f + 0.14f * n_lo + 0.20f * n_hi;
                break;
            }
            case SIM_TILE_SAND: {
                float rip = sinf((u * 14.0f + n_lo * 0.8f) * (float)(2.0 * SIM_PI));
                cr = 0.68f + 0.06f * rip + 0.04f * n_hi;
                cg = 0.60f + 0.05f * rip + 0.04f * n_hi;
                cb = 0.42f + 0.04f * rip + 0.03f * n_hi;
                rough = 0.86f;
                metal = 0.0f;
                h = 0.50f + 0.18f * rip + 0.12f * n_hi;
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

/* Multi-ring Rao parabolic nozzle bell with TVC gimbal rotation around throat pivot */
static inline void sim_craft_add_parabolic_nozzle_tvc(SimCraftMesh *m, float cx, float y_exit, float cz,
                                                      float r_exit, float h_bell, uint32_t segs,
                                                      float gimbal_pitch_rad, float gimbal_yaw_rad) {
    const uint32_t rings = 5;
    const float prof_t[6] = { 0.00f, 0.20f, 0.44f, 0.70f, 0.87f, 1.00f };
    const float prof_r[6] = { 1.00f, 0.88f, 0.68f, 0.42f, 0.34f, 0.48f };

    if (!sim_craft_mesh_reserve(m, 2 * (rings + 1) * (segs + 1), 2 * rings * segs * 6)) return;

    bool do_rot = (fabsf(gimbal_pitch_rad) > 1.0e-4f || fabsf(gimbal_yaw_rad) > 1.0e-4f);
    float cp = cosf(gimbal_pitch_rad), sp = sinf(gimbal_pitch_rad);
    float cy = cosf(gimbal_yaw_rad),   sy = sinf(gimbal_yaw_rad);
    float y_piv = y_exit + h_bell * 0.86f;

    for (int side = 0; side < 2; ++side) {
        bool inner = (side == 1);
        float r_scale = inner ? 0.93f : 1.0f;
        float n_sign = inner ? -1.0f : 1.0f;
        uint32_t base = m->vertex_count;

        for (uint32_t ry = 0; ry <= rings; ++ry) {
            float y = y_exit + prof_t[ry] * h_bell;
            float r = r_exit * prof_r[ry] * r_scale;

            uint32_t rp = (ry < rings) ? (ry + 1) : ry;
            uint32_t rm = (ry > 0) ? (ry - 1) : 0;
            float dr = r_exit * (prof_r[rp] - prof_r[rm]);
            float dy = (prof_t[rp] - prof_t[rm]) * h_bell;
            float nl = sqrtf(dr * dr + dy * dy);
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
                uint32_t v00 = base + ry * (segs + 1) + ix;
                uint32_t v10 = base + (ry + 1) * (segs + 1) + ix;
                uint32_t v01 = v00 + 1;
                uint32_t v11 = v10 + 1;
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

/* Titanium waffle grid fin (4 deployed around upper booster interstage) */
static inline void sim_craft_add_gridfin(SimCraftMesh *m, float hull_r, float y_center, int quad_idx) {
    float span = hull_r * 0.82f;
    float width = hull_r * 0.56f;
    float depth = 0.24f;
    float bar = 0.055f;

    /* Axis-aligned placement at 0, 90, 180, 270 deg */
    bool along_x = (quad_idx % 2 == 0);
    float sgn = (quad_idx < 2) ? 1.0f : -1.0f;
    float r_mid = hull_r + span * 0.5f + 0.14f;

    /* Actuator hinge mount */
    float hx = along_x ? sgn * (hull_r + 0.08f) : 0.0f;
    float hz = along_x ? 0.0f : sgn * (hull_r + 0.08f);
    sim_craft_add_box(m, hx, y_center, hz, 0.26f, 0.34f, 0.26f, SIM_TILE_STEEL);

    /* Outer waffle frame + 3x3 internal titanium lattice blades */
    for (int i = 0; i < 4; ++i) {
        float t = -0.5f + (float)i / 3.0f;
        float cx = along_x ? sgn * r_mid : t * width;
        float cz = along_x ? t * width : sgn * r_mid;
        float sx = along_x ? span : bar;
        float sz = along_x ? bar : span;
        sim_craft_add_box(m, cx, y_center, cz, sx, depth, sz, SIM_TILE_STEEL);
    }
    for (int j = 0; j < 4; ++j) {
        float t = (float)j / 3.0f;
        float rad = hull_r + 0.14f + t * span;
        float cx = along_x ? sgn * rad : 0.0f;
        float cz = along_x ? 0.0f : sgn * rad;
        float sx = along_x ? bar : width;
        float sz = along_x ? width : bar;
        sim_craft_add_box(m, cx, y_center, cz, sx, depth, sz, SIM_TILE_STEEL);
    }
}

/* ============================================================================
 * High-Detail Multi-Stage Rocket Mesh (Clusters, Parabolic Bells, Pipes, GridFins)
 * ============================================================================ */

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
    if (p->color[0] > 0.65f && p->color[1] < 0.55f && p->color[2] < 0.30f) return SIM_TILE_ORANGE;
    if (p->color[0] < 0.28f && p->color[1] < 0.28f && p->color[2] < 0.30f) return SIM_TILE_INTERSTAGE;
    if (p->color[0] < 0.68f && p->color[1] < 0.70f && p->color[2] < 0.74f && p->color[0] > 0.45f) return SIM_TILE_STEEL;
    return SIM_TILE_HULL_WHITE;
}

/* Smoothly inflating 3D ribbed recovery parachute canopy (double-sided orange/white gores + 12 shroud lines) */
static inline void sim_craft_add_parachute_canopy(SimCraftMesh *m, float cx, float y_attach, float cz,
                                                  float pack_r, float deploy_frac, bool reefed) {
    float df = sim_clampf(deploy_frac, 0.02f, 1.0f);
    float scale_base = sim_clampf(pack_r * 2.2f, 0.75f, 1.45f);
    float r_full = (reefed ? 2.4f : 7.8f) * scale_base;
    float r_canopy = sim_lerpf(pack_r * 1.6f, r_full, df);
    float h_dome   = r_canopy * (reefed ? 0.52f : 0.44f);
    float riser_h  = sim_lerpf(3.2f, reefed ? 9.5f : 14.5f, sqrtf(df)) * scale_base;
    float y_skirt  = y_attach + riser_h;

    /* 12 taut suspension shroud lines from pack collar to canopy skirt rim */
    const uint32_t lines = 12U;
    for (uint32_t i = 0; i < lines; ++i) {
        double a = 2.0 * SIM_PI * (double)i / (double)lines;
        float ca = (float)cos(a), sa = (float)sin(a);
        Vec3f p0 = { cx + pack_r * 0.75f * ca, y_attach, cz + pack_r * 0.75f * sa };
        Vec3f p1 = { cx + r_canopy * 0.96f * ca, y_skirt, cz + r_canopy * 0.96f * sa };
        sim_craft_add_strut(m, p0, p1, 0.028f, 4, SIM_TILE_TOWER_WHT);
    }

    /* Double-sided ribbed hemispherical canopy with alternating orange/white recovery gores */
    const uint32_t rings = 6U;
    const uint32_t segs  = 24U;
    if (!sim_craft_mesh_reserve(m, 2U * (rings + 1U) * (segs + 1U), 2U * rings * segs * 6U)) return;

    for (int side = 0; side < 2; ++side) {
        bool inner = (side == 1);
        float n_sign = inner ? -1.0f : 1.0f;
        uint32_t base = m->vertex_count;

        for (uint32_t ry = 0; ry <= rings; ++ry) {
            float vt = (float)ry / (float)rings; /* 0 = skirt rim, 1 = apex vent */
            double phi = (double)vt * (0.46 * SIM_PI);
            float cp = (float)cos(phi), sp = (float)sin(phi);
            float r_ring = r_canopy * (0.14f + 0.86f * cp);
            float y_ring = y_skirt + h_dome * sp;

            for (uint32_t ix = 0; ix <= segs; ++ix) {
                float ul = (float)ix / (float)segs;
                double ang = 2.0 * SIM_PI * (double)ul;
                float ca = (float)cos(ang), sa = (float)sin(ang);
                /* Subtle billowing gore scalloping between the 12 suspension lines */
                float billow = 1.0f + 0.045f * fabsf(sinf((float)ang * 6.0f)) * (1.0f - vt * 0.7f);
                float rr = r_ring * billow * (inner ? 0.985f : 1.0f);

                float nx = cp * ca * n_sign;
                float ny = sp * n_sign;
                float nz = cp * sa * n_sign;
                float ninv = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz + 1e-6f);

                /* Alternate orange & white recovery panels every 2 segments */
                SimCraftTileId gore_tile = (((ix / 2U) & 1U) == 0U) ? SIM_TILE_BOOSTER : SIM_TILE_TOWER_WHT;
                float tu, tv;
                sim_craft_tile_uv(gore_tile, 0.15f + 0.70f * fmodf(ul * 12.0f, 1.0f), 0.12f + 0.76f * vt, &tu, &tv);

                SimCraftVertex *v = &m->vertices[m->vertex_count++];
                v->pos[0] = cx + rr * ca;
                v->pos[1] = y_ring;
                v->pos[2] = cz + rr * sa;
                v->normal[0] = nx * ninv; v->normal[1] = ny * ninv; v->normal[2] = nz * ninv;
                v->tangent[0] = -sa; v->tangent[1] = 0.0f; v->tangent[2] = ca; v->tangent[3] = 1.0f;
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
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v11; m->indices[m->index_count++] = v01;
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v10; m->indices[m->index_count++] = v11;
                } else {
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v01; m->indices[m->index_count++] = v11;
                    m->indices[m->index_count++] = v00; m->indices[m->index_count++] = v11; m->indices[m->index_count++] = v10;
                }
            }
        }
    }

    /* Apex vent reinforcement ring for realistic recovery chute silhouette */
    float vent_r = r_canopy * 0.16f;
    float y_apex = y_skirt + h_dome * (float)sin(0.46 * SIM_PI);
    sim_craft_add_frustum(m, cx, y_apex - 0.08f, cz, vent_r * 1.15f, vent_r, 0.16f, 16, SIM_TILE_STEEL, false, false);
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

/* Kinematic Lunar/Planetary Telescopic Landing Leg (smoothly unfolds & extends deploy in [0..1]) */
static inline void sim_craft_add_landing_leg(SimCraftMesh *m, float cx, float y0, float cz,
                                             float dir_x, float dir_z, float leg_r, float leg_h,
                                             float deploy) {
    float df = sim_clampf(deploy, 0.0f, 1.0f);
    float s_df = df * df * (3.0f - 2.0f * df);
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };

    float pod_h = leg_h * 0.42f;
    Vec3f pod_c = { cx - rad.x * (leg_r * 0.35f), y0 + leg_h * 0.58f, cz - rad.z * (leg_r * 0.35f) };
    sim_craft_add_obox(m, pod_c, rad, up, tan, leg_r * 0.72f, pod_h * 0.5f, leg_r * 0.68f, SIM_TILE_HULL_WHITE);

    Vec3f pivot    = { cx + rad.x * (leg_r * 0.25f), y0 + leg_h * 0.78f, cz + rad.z * (leg_r * 0.25f) };
    Vec3f brace_lo = { cx - rad.x * (leg_r * 0.10f), y0 + leg_h * 0.16f, cz - rad.z * (leg_r * 0.10f) };

    float swing = sim_lerpf(0.11f, 0.80f, s_df);
    float total_len = leg_h * sim_lerpf(0.76f, 1.38f, s_df);
    float upper_len = total_len * 0.56f;
    float sin_a = sinf(swing), cos_a = cosf(swing);

    Vec3f leg_dir = { rad.x * sin_a, -cos_a, rad.z * sin_a };
    Vec3f knee = {
        pivot.x + leg_dir.x * upper_len,
        pivot.y + leg_dir.y * upper_len,
        pivot.z + leg_dir.z * upper_len
    };
    Vec3f foot = {
        pivot.x + leg_dir.x * total_len,
        pivot.y + leg_dir.y * total_len,
        pivot.z + leg_dir.z * total_len
    };

    sim_craft_add_strut(m, pivot, knee, leg_r * 0.44f, 8, SIM_TILE_INTERSTAGE);
    sim_craft_add_strut(m, knee, foot, leg_r * 0.28f, 8, SIM_TILE_STEEL);

    for (int side = -1; side <= 1; side += 2) {
        float s = (float)side;
        Vec3f hull_pt = {
            brace_lo.x + tan.x * (leg_r * 0.85f * s),
            brace_lo.y,
            brace_lo.z + tan.z * (leg_r * 0.85f * s)
        };
        sim_craft_add_strut(m, hull_pt, knee, leg_r * 0.18f, 6, SIM_TILE_STEEL);
    }

    float pad_r = leg_r * sim_lerpf(0.95f, 1.65f, s_df);
    sim_craft_add_frustum(m, foot.x, foot.y - 0.10f, foot.z,
                          pad_r, pad_r * 0.72f, 0.14f, 12, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_sphere(m, foot.x, foot.y + 0.04f, foot.z, leg_r * 0.34f, 6, 8, SIM_TILE_STEEL);
}

/* Animated Folding Accordion Solar Array */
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
        Vec3f pc = { cx + rad.x * 0.04f, cy, cz + rad.z * 0.04f };
        sim_craft_add_obox(m, pc, rad, up, tan, 0.04f, span_h * 0.48f, span_h * 0.36f, SIM_TILE_SOLAR_CELL);
        return;
    }

    Vec3f box_c = { cx - rad.x * 0.06f, cy, cz - rad.z * 0.06f };
    float panel_w = sim_clampf(span_h * 0.36f, 0.42f, 1.25f);
    sim_craft_add_obox(m, box_c, rad, up, tan, rad_m * 0.55f, panel_w * 0.52f, 0.18f, SIM_TILE_HULL_WHITE);

    if (s_df < 0.02f) {
        Vec3f cap_c = { cx + rad.x * (rad_m * 0.50f), cy, cz + rad.z * (rad_m * 0.50f) };
        sim_craft_add_obox(m, cap_c, rad, up, tan, 0.03f, panel_w * 0.46f, 0.16f, SIM_TILE_STEEL);
        return;
    }

    int segs = (span_h > 2.4f) ? 6 : 4;
    float seg_len = sim_clampf(span_h * 0.44f, 0.58f, 1.45f);
    float full_reach = (float)segs * seg_len;
    float boom_len = 0.28f + full_reach * s_df;

    Vec3f boom_start = { cx + rad.x * (rad_m * 0.45f), cy, cz + rad.z * (rad_m * 0.45f) };
    Vec3f boom_end   = { boom_start.x + rad.x * boom_len, cy, boom_start.z + rad.z * boom_len };
    sim_craft_add_strut(m, boom_start, boom_end, 0.045f, 6, SIM_TILE_STEEL);

    float fold_ang = (1.0f - s_df) * 1.42f;
    float step_r = seg_len * cosf(fold_ang);
    float cur_r = 0.28f;
    for (int k = 0; k < segs; ++k) {
        float sgn = ((k & 1) == 0) ? 1.0f : -1.0f;
        float ca = cosf(fold_ang), sa = sinf(fold_ang) * sgn;
        Vec3f seg_ax = { rad.x * ca + tan.x * sa, 0.0f, rad.z * ca + tan.z * sa };
        Vec3f seg_az = { -rad.x * sa + tan.x * ca, 0.0f, -rad.z * sa + tan.z * ca };

        float mid_r = cur_r + step_r * 0.5f;
        float z_zig = 0.28f * seg_len * sinf(fold_ang);
        Vec3f pc = {
            boom_start.x + rad.x * mid_r + tan.x * z_zig,
            cy,
            boom_start.z + rad.z * mid_r + tan.z * z_zig
        };
        sim_craft_add_obox(m, pc, seg_ax, up, seg_az,
                           seg_len * 0.48f, panel_w * 0.50f, 0.024f, SIM_TILE_SOLAR_CELL);
        cur_r += step_r;
    }
}

/* Ablative Domed Reentry Heat Shield (Orion / Apollo TPS geometry) */
static inline void sim_craft_add_heat_shield(SimCraftMesh *m, float cx, float y0, float cz,
                                             float r_bot, float r_top, float h) {
    float r_rim = fmaxf(r_bot, r_top) * 1.025f;
    float dome_h = h * 0.42f;
    sim_craft_add_frustum(m, cx, y0, cz, r_rim * 0.62f, r_rim, dome_h, 28, SIM_TILE_HEAT_SHIELD, true, false);
    sim_craft_add_frustum(m, cx, y0 - dome_h * 0.28f, cz, r_rim * 0.22f, r_rim * 0.62f, dome_h * 0.30f, 24, SIM_TILE_HEAT_SHIELD, true, false);
    sim_craft_add_frustum(m, cx, y0 + dome_h, cz, r_rim, r_top, h - dome_h, 28, SIM_TILE_STEEL, true, true);
}

/* Hydraulic Radial Decoupler Pylon (TT-38K / TT-70) with pyrotechnic warning band */
static inline void sim_craft_add_radial_decoupler(SimCraftMesh *m, float cx, float y0, float cz,
                                                  float dir_x, float dir_z, float rad_m, float h) {
    Vec3f rad = { dir_x, 0.0f, dir_z };
    Vec3f tan = { -dir_z, 0.0f, dir_x };
    Vec3f up  = { 0.0f, 1.0f, 0.0f };
    float cy = y0 + h * 0.5f;
    Vec3f c_main = { cx - rad.x * (rad_m * 0.2f), cy, cz - rad.z * (rad_m * 0.2f) };
    sim_craft_add_obox(m, c_main, rad, up, tan, rad_m * 0.95f, h * 0.46f, rad_m * 0.52f, SIM_TILE_STEEL);
    sim_craft_add_obox(m, c_main, rad, up, tan, rad_m * 1.05f, h * 0.14f, rad_m * 0.58f, SIM_TILE_TOWER_RED);
    Vec3f p_lo = { cx - rad.x * (rad_m * 0.9f), y0 + h * 0.18f, cz - rad.z * (rad_m * 0.9f) };
    Vec3f q_lo = { cx + rad.x * (rad_m * 1.1f), y0 + h * 0.18f, cz + rad.z * (rad_m * 1.1f) };
    Vec3f p_hi = { cx - rad.x * (rad_m * 0.9f), y0 + h * 0.82f, cz - rad.z * (rad_m * 0.9f) };
    Vec3f q_hi = { cx + rad.x * (rad_m * 1.1f), y0 + h * 0.82f, cz + rad.z * (rad_m * 1.1f) };
    sim_craft_add_strut(m, p_lo, q_lo, rad_m * 0.24f, 6, SIM_TILE_INTERSTAGE);
    sim_craft_add_strut(m, p_hi, q_hi, rad_m * 0.24f, 6, SIM_TILE_INTERSTAGE);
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

    SimCraftTileId tread_tile = (var == 1U) ? SIM_TILE_NOZZLE
                              : ((var == 2U) ? SIM_TILE_INTERSTAGE : SIM_TILE_NOZZLE);
    SimCraftTileId flange_tile = (var == 0U) ? SIM_TILE_STEEL
                               : ((var == 1U) ? SIM_TILE_HULL_WHITE : SIM_TILE_STEEL);
    SimCraftTileId hub_tile = (var == 0U) ? SIM_TILE_ORANGE
                            : ((var == 1U) ? SIM_TILE_STEEL : SIM_TILE_HULL_WHITE);
    SimCraftTileId spoke_tile = (var == 0U) ? SIM_TILE_STEEL
                              : ((var == 1U) ? SIM_TILE_ORANGE : SIM_TILE_STEEL);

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

/* Detailed Modular Orbital Space Stations (0 = ISS 38m, 1 = Lunar Gateway 24m) */
static inline void sim_craft_add_station_mesh(SimCraftMesh *m, const SimVessel *v) {
    float sol_f = sim_clampf((float)v->solar_deploy, 0.05f, 1.0f);

    if (v->station_variant == 1U) {
        sim_craft_add_frustum(m, 0.0f, 0.0f, 0.0f, 1.55f, 1.65f, 4.4f, 20, SIM_TILE_ORANGE, true, true);
        sim_craft_add_parabolic_nozzle(m,  0.55f, -0.75f,  0.0f, 0.35f, 0.80f, 10);
        sim_craft_add_parabolic_nozzle(m, -0.55f, -0.75f,  0.0f, 0.35f, 0.80f, 10);
        sim_craft_add_frustum(m, 0.0f, 4.4f, 0.0f, 1.65f, 1.65f, 5.8f, 24, SIM_TILE_HULL_WHITE, true, true);
        sim_craft_add_frustum(m, 0.0f, 4.4f, 0.0f, 1.72f, 1.72f, 0.35f, 24, SIM_TILE_STEEL, true, true);
        sim_craft_add_frustum(m, 0.0f, 9.8f, 0.0f, 1.72f, 1.72f, 0.35f, 24, SIM_TILE_STEEL, true, true);
        sim_craft_add_box(m, 0.0f, 7.2f,  2.4f, 1.35f, 1.35f, 1.9f, SIM_TILE_STEEL);
        sim_craft_add_box(m, 0.0f, 7.2f, -2.2f, 1.20f, 1.20f, 1.6f, SIM_TILE_INTERSTAGE);
        sim_craft_add_frustum(m, 0.0f, 10.2f, 0.0f, 1.75f, 1.75f, 4.6f, 24, SIM_TILE_HULL_WHITE, true, true);
        sim_craft_add_frustum(m, 0.0f, 14.8f, 0.0f, 1.15f, 0.82f, 1.1f, 20, SIM_TILE_STEEL, true, true);
        float wing_len = 11.2f * sol_f;
        for (int sg = -1; sg <= 1; sg += 2) {
            float sx = (float)sg;
            sim_craft_add_box(m, sx * 2.2f, 2.6f, 0.0f, 1.6f, 0.42f, 0.42f, SIM_TILE_STEEL);
            sim_craft_add_box(m, sx * (2.6f + wing_len * 0.5f), 2.6f, 0.0f, wing_len, 0.08f, 3.2f, SIM_TILE_SOLAR_CELL);
            sim_craft_add_box(m, sx * (2.6f + wing_len * 0.5f), 2.6f, 0.0f, wing_len, 0.14f, 0.18f, SIM_TILE_STEEL);
        }
        sim_craft_add_frustum(m, 0.0f, 3.2f, 2.3f, 0.10f, 0.95f, 0.35f, 16, SIM_TILE_HULL_WHITE, true, true);
        sim_craft_add_box(m,  3.4f, 8.2f, 0.0f, 3.6f, 0.06f, 1.6f, SIM_TILE_TOWER_WHT);
        sim_craft_add_box(m, -3.4f, 8.2f, 0.0f, 3.6f, 0.06f, 1.6f, SIM_TILE_TOWER_WHT);
        return;
    }

    sim_craft_add_frustum(m, 0.0f,  0.0f, 0.0f, 1.55f, 1.85f, 5.2f, 22, SIM_TILE_HULL_WHITE, true, true);
    sim_craft_add_frustum(m, 0.0f,  5.2f, 0.0f, 1.75f, 1.75f, 4.6f, 22, SIM_TILE_STEEL,      true, true);
    sim_craft_add_sphere(m,  0.0f, 11.2f, 0.0f, 2.15f, 10, 14, SIM_TILE_HULL_WHITE);
    sim_craft_add_frustum(m, 0.0f, 12.6f, 0.0f, 1.95f, 1.95f, 5.4f, 24, SIM_TILE_HULL_WHITE, true, true);
    sim_craft_add_frustum(m, 0.0f, 18.0f, 0.0f, 1.90f, 1.90f, 3.4f, 24, SIM_TILE_STEEL,      true, true);
    sim_craft_add_frustum(m, 0.0f, 21.4f, 0.0f, 1.25f, 0.85f, 1.2f, 18, SIM_TILE_INTERSTAGE, true, true);
    sim_craft_add_box(m,  3.8f, 19.6f, 0.0f, 4.6f, 2.4f, 2.4f, SIM_TILE_HULL_WHITE);
    sim_craft_add_box(m, -4.4f, 19.6f, 0.0f, 5.8f, 2.6f, 2.6f, SIM_TILE_HULL_WHITE);
    sim_craft_add_frustum(m, 0.0f, 11.2f, -2.5f, 1.05f, 0.72f, 0.85f, 12, SIM_TILE_CAPSULE, true, true);

    sim_craft_add_box(m, 0.0f, 13.8f, 1.85f, 36.0f, 1.45f, 1.45f, SIM_TILE_STEEL);
    for (int t = -3; t <= 3; ++t) {
        sim_craft_add_box(m, (float)t * 5.2f, 13.8f, 1.85f, 0.45f, 1.95f, 1.95f, SIM_TILE_INTERSTAGE);
    }

    const float array_x[4] = { -16.8f, -12.6f, 12.6f, 16.8f };
    float wing_h = 10.8f * sol_f;
    for (int a = 0; a < 4; ++a) {
        float ax = array_x[a];
        sim_craft_add_box(m, ax, 13.8f, 1.85f, 0.85f, 2.1f, 2.1f, SIM_TILE_ORANGE);
        sim_craft_add_box(m, ax, 13.8f + 1.2f + wing_h * 0.5f, 1.85f, 2.55f, wing_h, 0.09f, SIM_TILE_SOLAR_CELL);
        sim_craft_add_box(m, ax, 13.8f - 1.2f - wing_h * 0.5f, 1.85f, 2.55f, wing_h, 0.09f, SIM_TILE_SOLAR_CELL);
        sim_craft_add_box(m, ax, 13.8f + 1.2f + wing_h * 0.5f, 1.85f, 0.22f, wing_h, 0.16f, SIM_TILE_STEEL);
        sim_craft_add_box(m, ax, 13.8f - 1.2f - wing_h * 0.5f, 1.85f, 0.22f, wing_h, 0.16f, SIM_TILE_STEEL);
    }

    const float rad_x[2] = { -5.8f, 5.8f };
    for (int r = 0; r < 2; ++r) {
        sim_craft_add_box(m, rad_x[r], 13.8f - 4.4f, 2.15f, 2.4f, 6.2f, 0.07f, SIM_TILE_TOWER_WHT);
        sim_craft_add_box(m, rad_x[r], 13.8f + 4.4f, 2.15f, 2.4f, 5.0f, 0.07f, SIM_TILE_TOWER_WHT);
    }

    float rus_w = 4.6f * sol_f;
    for (int sg = -1; sg <= 1; sg += 2) {
        sim_craft_add_box(m, (float)sg * (2.0f + rus_w * 0.5f), 2.8f, 0.0f, rus_w, 1.55f, 0.07f, SIM_TILE_SOLAR_CELL);
        sim_craft_add_box(m, (float)sg * (2.0f + rus_w * 0.5f), 7.2f, 0.0f, rus_w * 0.85f, 1.35f, 0.07f, SIM_TILE_SOLAR_CELL);
    }
}

static inline bool sim_craft_build_vessel_mesh_tvc(const SimVessel *v, const SimTvcState *tvc, SimCraftMesh *out) {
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
        if (!sim_craft_mesh_reserve(out, 3072U, 6144U)) return false;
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

            if (p->type == SIM_PART_WRECK_CHUNK) {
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
                /* Check if an interstage decoupler below fully shrouds this upper-stage engine */
                bool shrouded = false;
                if (!active_eng) {
                    for (int j = 0; j < v->bp.part_count; ++j) {
                        const SimPartSpec *d = &v->bp.parts[j];
                        if (d->type == SIM_PART_DECOUPLER && d->stage_idx == p->stage_idx - 1) {
                            shrouded = true;
                            break;
                        }
                    }
                }
                if (shrouded) {
                    /* Hidden inside solid interstage skirt until staging -> zero wasted shadow/vertex cost */
                    continue;
                }

                /* Octaweb / thrust structure bulkhead */
                float r_bulk = p->top_radius_m;
                float h_bulk = p->height_m * 0.34f;
                sim_craft_add_frustum(out, cx, y0 + p->height_m - h_bulk, cz,
                                      r_bulk * 0.94f, r_bulk, h_bulk, 20, SIM_TILE_INTERSTAGE, true, true);

                float bell_h = p->height_m * 0.78f;
                float gp = active_eng ? gp_base : 0.0f;
                float gy = active_eng ? gy_base : 0.0f;
                float gr = active_eng ? gr_base : 0.0f;
                uint32_t noz_v0 = out->vertex_count;
                if (active_eng && out->nozzle_index_count == 0) {
                    out->nozzle_first_index = out->index_count;
                    out->nozzle_pivot_y = y0 + bell_h * 0.86f;
                }
                if (p->stage_idx == 0 && v->preset_idx == 0) {
                    /* Orbital-9: 9-engine Octaweb parabolic bell cluster with differential roll TVC */
                    float r_bell = r_bulk * 0.25f;
                    sim_craft_add_parabolic_nozzle_tvc(out, cx, y0, cz, r_bell, bell_h, 12, gp, gy);
                    float ring_r = r_bulk * 0.62f;
                    for (int e = 0; e < 8; ++e) {
                        double ea = 2.0 * SIM_PI * (double)e / 8.0;
                        float ca = (float)cos(ea), sa = (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, cx + ring_r * ca, y0, cz + ring_r * sa,
                                                           r_bell, bell_h, 12,
                                                           gp + gr * ca * 0.65f, gy - gr * sa * 0.65f);
                    }
                } else if (p->stage_idx <= 1 && v->preset_idx == 1) {
                    /* Lunar-V: 5-engine F-1 / J-2 parabolic cluster (outer 4 gimbal + roll) */
                    float r_bell = r_bulk * 0.30f;
                    sim_craft_add_parabolic_nozzle_tvc(out, cx, y0, cz, r_bell, bell_h, 14, 0.0f, 0.0f);
                    float ring_r = r_bulk * 0.68f;
                    for (int e = 0; e < 4; ++e) {
                        double ea = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)e;
                        float ca = (float)cos(ea), sa = (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, cx + ring_r * ca, y0, cz + ring_r * sa,
                                                           r_bell, bell_h, 14,
                                                           gp + gr * ca * 0.70f, gy - gr * sa * 0.70f);
                    }
                } else if (p->stage_idx == 0 && v->preset_idx == 2) {
                    /* Aero-X1: 3-engine triangular TVC cluster */
                    float r_bell = r_bulk * 0.36f;
                    float ring_r = r_bulk * 0.44f;
                    for (int e = 0; e < 3; ++e) {
                        double ea = 2.0 * SIM_PI * (double)e / 3.0;
                        float ca = (float)cos(ea), sa = (float)sin(ea);
                        sim_craft_add_parabolic_nozzle_tvc(out, cx + ring_r * ca, y0, cz + ring_r * sa,
                                                           r_bell, bell_h, 14,
                                                           gp + gr * ca * 0.70f, gy - gr * sa * 0.70f);
                    }
                } else {
                    /* Single large high-expansion vacuum parabolic nozzle */
                    sim_craft_add_parabolic_nozzle_tvc(out, cx, y0, cz, p->radius_m * 0.85f,
                                                       p->height_m * 0.90f, 18, gp, gy);
                }
                sim_craft_tag_stage_nozzle(out, noz_v0, p->stage_idx, active_eng);
                if (active_eng) {
                    out->nozzle_index_count = out->index_count - out->nozzle_first_index;
                }
            } else if (p->type == SIM_PART_TANK) {
                /* Main propellant tank + structural ring flanges + external raceway feedline pipes */
                sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m, 28, tile, true, true);
                sim_craft_add_frustum(out, cx, y0 + 0.05f, cz, p->radius_m * 1.03f, p->radius_m * 1.03f, 0.32f, 28, SIM_TILE_STEEL, true, true);
                sim_craft_add_frustum(out, cx, y0 + p->height_m - 0.36f, cz, p->top_radius_m * 1.03f, p->top_radius_m * 1.03f, 0.32f, 28, SIM_TILE_STEEL, true, true);

                /* 2 opposing LOX/fuel downcomer pipes + clamp brackets along tank exterior */
                float pipe_r = sim_clampf(p->radius_m * 0.055f, 0.08f, 0.22f);
                for (int pp = 0; pp < 2; ++pp) {
                    float sgn = (pp == 0) ? 1.0f : -1.0f;
                    float px = cx + sgn * (p->radius_m + pipe_r * 0.85f);
                    sim_craft_add_frustum(out, px, y0 + 0.2f, cz, pipe_r, pipe_r, p->height_m - 0.4f, 8, SIM_TILE_STEEL, true, true);
                    int clamps = (p->height_m > 18.0f) ? 4 : 2;
                    for (int cl = 1; cl <= clamps; ++cl) {
                        float cy = y0 + p->height_m * ((float)cl / (float)(clamps + 1));
                        sim_craft_add_box(out, cx + sgn * (p->radius_m + pipe_r * 0.3f), cy, cz,
                                          pipe_r * 2.2f, 0.26f, pipe_r * 2.6f, SIM_TILE_INTERSTAGE);
                    }
                }

                /* Deployed Titanium Grid Fins near top of Stage 0 booster */
                if (p->stage_idx == 0 && p->height_m > 15.0f) {
                    float gf_y = y0 + p->height_m - 1.4f;
                    for (int gf = 0; gf < 4; ++gf) {
                        sim_craft_add_gridfin(out, p->top_radius_m, gf_y, gf);
                    }
                }
            } else if (p->type == SIM_PART_BOOSTER) {
                /* Radial booster + parabolic nozzle (active-stage tagged) + nosecone + attach struts */
                uint32_t bnoz_v0 = out->vertex_count;
                sim_craft_add_parabolic_nozzle_tvc(out, cx, y0 - 1.2f, cz, p->radius_m * 0.72f, 1.35f, 12,
                                                   (p->stage_idx == v->current_stage) ? gp_base * 0.6f : 0.0f,
                                                   (p->stage_idx == v->current_stage) ? gy_base * 0.6f : 0.0f);
                sim_craft_tag_stage_nozzle(out, bnoz_v0, p->stage_idx, p->stage_idx == v->current_stage);
                sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m, 20, SIM_TILE_BOOSTER, true, true);
                sim_craft_add_frustum(out, cx, y0 + p->height_m, cz, p->top_radius_m, 0.06f, p->radius_m * 2.3f, 20, SIM_TILE_HULL_WHITE, false, false);
                /* Upper & lower decoupler struts to core */
                Vec3f core_lo = { cx * 0.62f, y0 + 2.0f, cz * 0.62f };
                Vec3f bst_lo  = { cx * 0.96f, y0 + 2.0f, cz * 0.96f };
                Vec3f core_hi = { cx * 0.62f, y0 + p->height_m - 1.5f, cz * 0.62f };
                Vec3f bst_hi  = { cx * 0.96f, y0 + p->height_m - 1.5f, cz * 0.96f };
                sim_craft_add_strut(out, core_lo, bst_lo, 0.14f, 6, SIM_TILE_STEEL);
                sim_craft_add_strut(out, core_hi, bst_hi, 0.14f, 6, SIM_TILE_STEEL);
            } else if (p->type == SIM_PART_FIN) {
                float sx = (fabsf((float)cos(ang)) > 0.5f) ? 1.85f : 0.20f;
                float sz = (fabsf((float)sin(ang)) > 0.5f) ? 1.85f : 0.20f;
                sim_craft_add_box(out, cx, y0 + p->height_m * 0.5f, cz, sx, p->height_m, sz, SIM_TILE_INTERSTAGE);
            } else if (p->type == SIM_PART_CAPSULE) {
                /* Service module adapter + tapered crew capsule + docking port + RCS pods */
                float sm_h = p->height_m * 0.22f;
                float cap_h = p->height_m * 0.68f;
                float dock_h = p->height_m * 0.10f;
                sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, p->radius_m * 0.96f, sm_h, 28, SIM_TILE_INTERSTAGE, true, true);
                sim_craft_add_frustum(out, cx, y0 + sm_h, cz, p->radius_m * 0.96f, p->top_radius_m * 1.45f, cap_h, 28, SIM_TILE_CAPSULE, true, true);
                sim_craft_add_frustum(out, cx, y0 + sm_h + cap_h, cz, p->top_radius_m * 1.15f, p->top_radius_m * 0.85f, dock_h, 20, SIM_TILE_STEEL, true, true);
                for (int q = 0; q < 4; ++q) {
                    double qa = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)q;
                    float rx = cx + p->radius_m * 0.96f * (float)cos(qa);
                    float rz = cz + p->radius_m * 0.96f * (float)sin(qa);
                    sim_craft_add_box(out, rx, y0 + sm_h * 0.55f, rz, 0.24f, 0.42f, 0.24f, SIM_TILE_STEEL);
                }
            } else if (p->type == SIM_PART_LANDING_LEG) {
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
                /* Parachute canister cap + live inflating 3D canopy & shroud lines */
                sim_craft_add_frustum(out, cx, y0, cz, p->radius_m, p->radius_m * 0.95f, p->height_m * 0.28f,
                                      16, SIM_TILE_STEEL, true, true);
                sim_craft_add_frustum(out, cx, y0 + p->height_m * 0.28f, cz,
                                      p->radius_m * 0.95f, p->top_radius_m, p->height_m * 0.72f,
                                      16, SIM_TILE_TOWER_RED, true, false);
                if ((v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED) &&
                    v->chute_deploy > 0.01) {
                    sim_craft_add_parachute_canopy(out, cx, y0 + p->height_m * 0.92f, cz,
                                                   p->radius_m, (float)v->chute_deploy,
                                                   v->chute_state == SIM_CHUTE_REEFED);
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

                /* Solid smooth outer shell + heavy bottom/mid/top structural adapter rings */
                sim_craft_add_frustum(out, cx, y0, cz, r_bot, r_top, skirt_h, 28, SIM_TILE_INTERSTAGE, true, true);
                sim_craft_add_frustum(out, cx, y0, cz, r_bot * 1.028f, r_bot * 1.028f, 0.28f, 28, SIM_TILE_STEEL, true, true);
                sim_craft_add_frustum(out, cx, y0 + skirt_h - 0.30f, cz, r_top * 1.028f, r_top * 1.028f, 0.30f, 28, SIM_TILE_STEEL, true, true);

                /* 8 low-profile external structural stringers + 8 separation pyro latches */
                float str_r = sim_clampf(r_bot * 0.022f, 0.045f, 0.11f);
                for (int k = 0; k < 8; ++k) {
                    double ka = 2.0 * SIM_PI * (double)k / 8.0;
                    float ca = (float)cos(ka), sa = (float)sin(ka);
                    Vec3f p_lo = { cx + (r_bot + str_r * 0.45f) * ca, y0 + 0.26f, cz + (r_bot + str_r * 0.45f) * sa };
                    Vec3f p_hi = { cx + (r_top + str_r * 0.45f) * ca, y0 + skirt_h - 0.28f, cz + (r_top + str_r * 0.45f) * sa };
                    sim_craft_add_strut(out, p_lo, p_hi, str_r, 4, SIM_TILE_STEEL);

                    float lx = cx + (r_top + str_r * 0.8f) * ca;
                    float lz = cz + (r_top + str_r * 0.8f) * sa;
                    sim_craft_add_box(out, lx, y0 + skirt_h - 0.42f, lz,
                                      str_r * 3.0f, 0.44f, str_r * 3.0f, SIM_TILE_STEEL);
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
            if (p->type == SIM_PART_PARACHUTE) continue;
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

static inline bool sim_craft_build_vessel_mesh(const SimVessel *v, SimCraftMesh *out) {
    return sim_craft_build_vessel_mesh_tvc(v, NULL, out);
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

    /* Flat reinforced concrete pad to 82 m, gentle graded shoulder to 150 m, tucked rim to 182 m */
    float ramp_t = sim_smoothstepf(80.0f, 152.0f, rad);
    float edge_t = sim_smoothstepf(142.0f, 182.0f, rad);
    float h = -0.28f - 1.35f * ramp_t - 3.60f * edge_t * edge_t;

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
    sim_craft_add_frustum(out, 0.0f, -1.20f, 0.0f, 84.0f, 78.0f, 0.96f, 24, SIM_TILE_CONCRETE, true, false);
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
        sim_craft_add_box(out, 0.0f, -0.78f, -108.0f, 24.0f, 0.45f, 68.0f, SIM_TILE_CONCRETE);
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

#endif /* SIM_CRAFT_GFX_H */
