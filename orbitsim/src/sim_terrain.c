#include "sim_terrain.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

SimImpactCrater g_sim_impact_craters[SIM_MAX_IMPACT_CRATERS];
uint32_t g_sim_impact_crater_count = 0U;
uint32_t g_sim_impact_crater_version = 1U;

void sim_terrain_set_impact_craters(const SimImpactCrater *craters, uint32_t count) {
    if (count > SIM_MAX_IMPACT_CRATERS) count = SIM_MAX_IMPACT_CRATERS;
    if (craters && count > 0U) {
        memcpy(g_sim_impact_craters, craters, (size_t)count * sizeof(SimImpactCrater));
    }
    if (count < SIM_MAX_IMPACT_CRATERS) {
        memset(&g_sim_impact_craters[count], 0, (size_t)(SIM_MAX_IMPACT_CRATERS - count) * sizeof(SimImpactCrater));
    }
    g_sim_impact_crater_count = count;
    g_sim_impact_crater_version++;
}

/* ============================================================================
 * Seamless 512x512 Apollo Dual-Layer GPU Detail Textures (Baked ONCE at Startup!)
 *   1) Macro Texture (sampled at 8192m & 1024m):
 *      Power-law lunar craters, bright ejecta rays, irregular domain-warped rims & mare ridges.
 *   2) Micro Texture (sampled at 128m & 16m):
 *      Undulating lunar regolith blanket, small weathered depressions & angular boulders.
 *   RGBA8: R,G = strong Sobel tangent normal, B = height [0..1] (for real shadows!), A = albedo
 * ============================================================================ */

static float st_apollo_crater2p(float u, float v, int32_t period, uint32_t seed,
                                uint32_t occ_thresh, bool allow_peak,
                                float *out_rim, float *out_ray) {
    float sx = u * (float)period;
    float sy = v * (float)period;
    int32_t ix = (int32_t)floorf(sx);
    int32_t iy = (int32_t)floorf(sy);

    float min_d2 = 1.85f;
    float c_sz = 1.0f;
    uint32_t c_h = 0U;
    float best_dx = 0.0f, best_dy = 0.0f;

    for (int32_t dy = -1; dy <= 1; ++dy) {
        for (int32_t dx = -1; dx <= 1; ++dx) {
            int32_t cx = ix + dx;
            int32_t cy = iy + dy;
            uint32_t h = sim_hash2p(cx, cy, period, seed);
            if ((h >> 24) > occ_thresh) continue;
            float ox = 0.14f + (float)(h & 0xFFU) * (0.72f / 255.0f);
            float oy = 0.14f + (float)((h >> 8) & 0xFFU) * (0.72f / 255.0f);
            float px = sx - ((float)cx + ox);
            float py = sy - ((float)cy + oy);
            float d2 = px * px + py * py;
            if (d2 < min_d2) {
                min_d2 = d2;
                c_h = h;
                best_dx = px;
                best_dy = py;
                float u_r = (float)((h >> 16) & 0xFFU) * (1.0f / 255.0f);
                c_sz = 0.44f + 0.62f * (u_r * u_r);
            }
        }
    }
    if (out_rim) *out_rim = 0.0f;
    if (out_ray) *out_ray = 0.0f;
    if (min_d2 >= 1.65f) return 0.0f;

    float d = sqrtf(min_d2);
    float r = d / (0.47f * c_sz);
    if (r >= 2.10f) return 0.0f;

    float age = (float)((c_h >> 12) & 0xFU) * (1.0f / 15.0f);
    float d_k = 0.55f + 0.65f * age;
    float r_k = 0.22f + 0.24f * age;

    if (r < 1.0f) {
        float r2 = r * r;
        float bowl = (r2 * r2 * 0.45f + r2 * 0.55f - 1.0f) * d_k;
        float lip  = sim_smoothstepf(0.70f, 1.0f, r) * r_k;
        float pk = 0.0f;
        if (allow_peak && c_sz > 0.72f && age > 0.40f && r < 0.28f) {
            float t = 1.0f - r / 0.28f;
            pk = t * t * (3.0f - 2.0f * t) * 0.26f * d_k;
        }
        if (out_rim) *out_rim = sim_smoothstepf(0.68f, 1.0f, r) * (0.40f + 0.55f * age);
        return bowl + lip + pk;
    }

    float t = (r - 1.0f) / 0.72f;
    float h_out = 0.0f;
    if (t < 1.0f) {
        float omt = 1.0f - t;
        float omt2 = omt * omt;
        h_out = omt2 * omt * r_k;
        if (out_rim) *out_rim = omt2 * (0.35f + 0.50f * age);
    }
    if (out_ray && age > 0.62f && r < 2.10f) {
        float ang = atan2f(best_dy, best_dx);
        float streak = 0.5f + 0.5f * sinf(ang * 7.0f + (float)(c_h & 31U)) *
                                     cosf(ang * 11.0f - (float)((c_h >> 5) & 31U));
        float decay = 1.0f - sim_smoothstepf(0.95f, 2.10f, r);
        *out_ray = decay * decay * (0.35f + 0.65f * streak * streak) * 0.70f;
    }
    return h_out;
}

typedef struct {
    uint32_t size;
    bool is_macro;
    float *hmap;
    float *alb;
    uint8_t *rgba;
} StDetailBakeCtx;

static void st_bake_detail_rows(uint32_t y0, uint32_t y1, uint32_t tid, void *ud) {
    (void)tid;
    StDetailBakeCtx *ctx = (StDetailBakeCtx *)ud;
    const uint32_t S = ctx->size;
    const float inv_s = 1.0f / (float)S;
    const uint32_t seed = ctx->is_macro ? 0xAF011001U : 0xAF011017U;

    for (uint32_t y = y0; y < y1; ++y) {
        float v = ((float)y + 0.5f) * inv_s;
        for (uint32_t x = 0; x < S; ++x) {
            float u = ((float)x + 0.5f) * inv_s;
            size_t idx = (size_t)y * S + x;

            float wx = sim_fbm2p(u, v, 4, 2, seed + 17U) * 0.038f;
            float wy = sim_fbm2p(u + 0.31f, v + 0.17f, 4, 2, seed + 53U) * 0.038f;

            if (ctx->is_macro) {
                float hills = sim_fbm2p(u + wx, v + wy, 4, 4, seed + 97U);
                float rdg   = sim_ridged2p(u + wx * 0.8f, v + wy * 0.8f, 6, 3, seed + 163U);
                float fine  = sim_fbm2p(u, v, 24, 3, seed + 271U);

                float r1 = 0, r2 = 0, r3 = 0, y1r = 0, y2r = 0, y3r = 0;
                /* Natural sparse crater spacing (no uniform wallpaper polka-dot grid from orbit!) */
                float c1 = st_apollo_crater2p(u + wx * 0.55f, v + wy * 0.55f, 3,  seed + 331U, 78U, true,  &r1, &y1r) * 0.48f;
                float c2 = st_apollo_crater2p(u + wx * 0.35f, v + wy * 0.35f, 7,  seed + 419U, 74U, true,  &r2, &y2r) * 0.28f;
                float c3 = st_apollo_crater2p(u + wx * 0.18f, v + wy * 0.18f, 15, seed + 547U, 66U, false, &r3, &y3r) * 0.14f;

                float h = 0.52f + hills * 0.21f + (rdg - 0.46f) * 0.22f + fine * 0.07f + (c1 + c2 + c3) * 0.50f;
                float rim_b = sim_clampf(r1 * 0.55f + r2 * 0.48f + r3 * 0.35f, 0.0f, 1.0f);
                float ray_b = sim_clampf(y1r * 0.65f + y2r * 0.45f + y3r * 0.25f, 0.0f, 1.0f);

                ctx->hmap[idx] = sim_clampf(h, 0.02f, 0.98f);
                ctx->alb[idx]  = sim_clampf(0.46f + hills * 0.16f + (rdg - 0.45f) * 0.14f + fine * 0.12f +
                                            rim_b * 0.28f + ray_b * 0.24f + (c1 + c2) * 0.18f,
                                            0.14f, 0.96f);
            } else {
                float und  = sim_fbm2p(u + wx, v + wy, 6, 4, seed + 97U);
                float rdg  = sim_ridged2p(u + wx * 0.5f, v + wy * 0.5f, 12, 3, seed + 163U);
                float grit = sim_fbm2p(u, v, 32, 3, seed + 271U);
                float rock_raw = sim_ridged2p(u, v, 24, 3, seed + 619U);
                float boulder  = sim_smoothstepf(0.68f, 0.90f, rock_raw);

                float r1 = 0, r2 = 0;
                float c1 = st_apollo_crater2p(u + wx * 0.25f, v + wy * 0.25f, 5,  seed + 331U, 72U, false, &r1, NULL) * 0.34f;
                float c2 = st_apollo_crater2p(u, v,                           13, seed + 419U, 66U, false, &r2, NULL) * 0.16f;

                float h = 0.50f + und * 0.22f + (rdg - 0.45f) * 0.16f + grit * 0.12f +
                          boulder * 0.26f + (c1 + c2) * 0.44f;
                ctx->hmap[idx] = sim_clampf(h, 0.02f, 0.98f);
                ctx->alb[idx]  = sim_clampf(0.48f + und * 0.18f + grit * 0.22f + boulder * 0.34f +
                                            (r1 * 0.24f + r2 * 0.18f) + c1 * 0.16f,
                                            0.12f, 0.96f);
            }
        }
    }
}

static void st_bake_detail_normals(uint32_t y0, uint32_t y1, uint32_t tid, void *ud) {
    (void)tid;
    StDetailBakeCtx *ctx = (StDetailBakeCtx *)ud;
    const uint32_t S = ctx->size;
    const float gain = ctx->is_macro ? 5.2f : 4.6f;

    for (uint32_t y = y0; y < y1; ++y) {
        uint32_t ym = (y + S - 1U) % S;
        uint32_t yp = (y + 1U) % S;
        for (uint32_t x = 0; x < S; ++x) {
            uint32_t xm = (x + S - 1U) % S;
            uint32_t xp = (x + 1U) % S;

            float tl = ctx->hmap[(size_t)ym * S + xm];
            float tc = ctx->hmap[(size_t)ym * S + x ];
            float tr = ctx->hmap[(size_t)ym * S + xp];
            float ml = ctx->hmap[(size_t)y  * S + xm];
            float mc = ctx->hmap[(size_t)y  * S + x ];
            float mr = ctx->hmap[(size_t)y  * S + xp];
            float bl = ctx->hmap[(size_t)yp * S + xm];
            float bc = ctx->hmap[(size_t)yp * S + x ];
            float br = ctx->hmap[(size_t)yp * S + xp];

            float gx = (tr + 2.0f * mr + br) - (tl + 2.0f * ml + bl);
            float gy = (bl + 2.0f * bc + br) - (tl + 2.0f * tc + tr);

            size_t off = ((size_t)y * S + x) * 4U;
            ctx->rgba[off + 0] = sim_f2u8(0.5f + gx * gain);
            ctx->rgba[off + 1] = sim_f2u8(0.5f + gy * gain);
            ctx->rgba[off + 2] = sim_f2u8(mc);
            ctx->rgba[off + 3] = sim_f2u8(ctx->alb[(size_t)y * S + x]);
        }
    }
}

static bool st_generate_tex_internal(SimDetailTexture *out, uint32_t size,
                                     bool is_macro, SimJobSystem *jobs) {
    if (!out || size < 64U) return false;
    memset(out, 0, sizeof(*out));
    size_t n = (size_t)size * (size_t)size;
    float *hmap = (float *)malloc(n * sizeof(float));
    float *alb  = (float *)malloc(n * sizeof(float));
    out->rgba   = (uint8_t *)malloc(n * 4U);
    if (!hmap || !alb || !out->rgba) {
        free(hmap);
        free(alb);
        sim_detail_texture_free(out);
        return false;
    }
    out->size = size;

    StDetailBakeCtx ctx = { size, is_macro, hmap, alb, out->rgba };
    if (jobs && jobs->initialized) {
        sim_jobs_parallel_for(jobs, size, 16U, st_bake_detail_rows, &ctx);
        sim_jobs_parallel_for(jobs, size, 16U, st_bake_detail_normals, &ctx);
    } else {
        st_bake_detail_rows(0U, size, 0U, &ctx);
        st_bake_detail_normals(0U, size, 0U, &ctx);
    }

    free(hmap);
    free(alb);
    return true;
}

bool sim_terrain_generate_detail_tex(SimDetailTexture *out, uint32_t size, SimJobSystem *jobs) {
    return st_generate_tex_internal(out, size, false, jobs);
}

bool sim_terrain_generate_macro_tex(SimDetailTexture *out, uint32_t size, SimJobSystem *jobs) {
    return st_generate_tex_internal(out, size, true, jobs);
}

/* ============================================================================
 * Planet-Fixed Snapped Equal-Angle Cube-Sphere CDLOD Clipmaps (ZERO Vertex Dancing!)
 *   - Equal-angle projection u = R*atan2(a,w), v = R*atan2(b,w) (1:1 isotropic meters!)
 *   - Up to 10 nested 16x16 snapped levels with power-of-2 spacing (4m .. 131 km)
 *   - Per-level body-local vertex cache: unchanged outer levels reuse cached verts (0 evals!)
 *   - Coarsest-to-finest CDLOD outer-band morphing + altitude morph on level 0:
 *     100% watertight, ZERO T-junctions, ZERO popping, ZERO dancing mountains!
 * ============================================================================ */

static bool st_mesh_reserve(SimTerrainMesh *m, uint32_t need_v, uint32_t need_i) {
    if (need_v > m->vertex_cap) {
        SimTerrainVertex *nv = (SimTerrainVertex *)realloc(m->vertices, (size_t)need_v * sizeof(SimTerrainVertex));
        if (!nv) return false;
        m->vertices = nv;
        m->vertex_cap = need_v;
    }
    if (need_i > m->index_cap) {
        uint32_t *ni = (uint32_t *)realloc(m->indices, (size_t)need_i * sizeof(uint32_t));
        if (!ni) return false;
        m->indices = ni;
        m->index_cap = need_i;
    }
    return true;
}

static void st_local_enu_axes(Vec3d up_loc, Vec3d *out_north, Vec3d *out_east) {
    Vec3d pole = vec3d_make(0.0, 1.0, 0.0);
    Vec3d east = vec3d_cross(pole, up_loc);
    if (vec3d_len(east) < 1.0e-5) {
        east = vec3d_make(1.0, 0.0, 0.0);
    } else {
        east = vec3d_norm(east);
    }
    Vec3d north = vec3d_norm(vec3d_cross(up_loc, east));
    *out_north = north;
    *out_east  = east;
}

static Quatd st_quat_from_basis(Vec3d x_ax, Vec3d y_ax, Vec3d z_ax) {
    double m00 = x_ax.x, m01 = y_ax.x, m02 = z_ax.x;
    double m10 = x_ax.y, m11 = y_ax.y, m12 = z_ax.y;
    double m20 = x_ax.z, m21 = y_ax.z, m22 = z_ax.z;

    Quatd q;
    double tr = m00 + m11 + m22;
    if (tr > 0.0) {
        double s = sqrt(tr + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        double s = sqrt(1.0 + m00 - m11 - m22) * 2.0;
        q.w = (m21 - m12) / s;
        q.x = 0.25 * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        double s = sqrt(1.0 + m11 - m00 - m22) * 2.0;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25 * s;
        q.z = (m12 + m21) / s;
    } else {
        double s = sqrt(1.0 + m22 - m00 - m11) * 2.0;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25 * s;
    }
    return quatd_norm(q);
}

/* Picks dominant cube face with 8% hysteresis so face switches almost never occur during flight */
static int32_t st_pick_proj_face_hyst(Vec3d up_loc, int32_t prev_face, bool has_prev) {
    double ax = fabs(up_loc.x), ay = fabs(up_loc.y), az = fabs(up_loc.z);
    if (has_prev && prev_face >= 0 && prev_face < 6) {
        double cur_w = 0.0;
        if (prev_face == 0)      cur_w =  up_loc.y;
        else if (prev_face == 1) cur_w = -up_loc.y;
        else if (prev_face == 2) cur_w =  up_loc.x;
        else if (prev_face == 3) cur_w = -up_loc.x;
        else if (prev_face == 4) cur_w =  up_loc.z;
        else                     cur_w = -up_loc.z;
        double max_ax = fmax(ax, fmax(ay, az));
        if (cur_w > 0.35 && cur_w * 1.08 >= max_ax) {
            return prev_face;
        }
    }
    if (ay >= ax && ay >= az) return (up_loc.y >= 0.0) ? 0 : 1;
    if (ax >= az)             return (up_loc.x >= 0.0) ? 2 : 3;
    return (up_loc.z >= 0.0) ? 4 : 5;
}

/* Equal-angle spherical cube-sphere forward projection: u,v in true meters (ZERO 45-deg stretch!) */
static void st_dir_to_face_uv(int32_t face, Vec3d dir, double R, double *out_u, double *out_v) {
    double a, b, w;
    switch (face) {
    case 0: a =  dir.x; b = -dir.z; w =  dir.y; break;
    case 1: a =  dir.x; b =  dir.z; w = -dir.y; break;
    case 2: a = -dir.z; b =  dir.y; w =  dir.x; break;
    case 3: a =  dir.z; b =  dir.y; w = -dir.x; break;
    case 4: a =  dir.x; b =  dir.y; w =  dir.z; break;
    default:a = -dir.x; b =  dir.y; w = -dir.z; break;
    }
    if (w < 1.0e-5) w = 1.0e-5;
    *out_u = R * atan2(a, w);
    *out_v = R * atan2(b, w);
}

/* Exact inverse equal-angle projection: (u,v) meters -> outward unit vector on planet sphere */
static Vec3d st_face_uv_to_dir(int32_t face, double u_m, double v_m, double R) {
    double au = u_m / R;
    double av = v_m / R;
    if (au >  1.22) au =  1.22;
    if (au < -1.22) au = -1.22;
    if (av >  1.22) av =  1.22;
    if (av < -1.22) av = -1.22;
    double ta = tan(au);
    double tb = tan(av);
    Vec3d v;
    switch (face) {
    case 0: v = vec3d_make( ta,  1.0, -tb); break;
    case 1: v = vec3d_make( ta, -1.0,  tb); break;
    case 2: v = vec3d_make( 1.0,  tb, -ta); break;
    case 3: v = vec3d_make(-1.0,  tb,  ta); break;
    case 4: v = vec3d_make( ta,  tb,  1.0); break;
    default:v = vec3d_make(-ta,  tb, -1.0); break;
    }
    return vec3d_norm(v);
}

/* Power-of-2 discrete base grid spacing + continuous altitude morph [0..1] for level 0 */
static void st_choose_base_lod(double radius_m, double cam_alt_m,
                               double *out_base_step, float *out_alt_morph,
                               uint32_t *out_levels) {
    double alt = fmax(cam_alt_m, 12.0);
    /* Ideal level-0 cell spacing ~ alt / 26 (e.g., 4m @ 100m, 16m @ 400m, 32m @ 1km, 128m @ 5km) */
    double ideal = alt / 26.0;
    if (ideal < 4.0)   ideal = 4.0;
    if (ideal > 256.0) ideal = 256.0;

    double p2 = floor(log2(ideal));
    if (p2 < 2.0) p2 = 2.0;   /* min 4 m */
    if (p2 > 8.0) p2 = 8.0;   /* max 256 m */
    double base_step = pow(2.0, p2);

    /* Smooth altitude morph [0..1] in upper 38% of each octave so level 0 dissolves seamlessly */
    double ratio = ideal / base_step; /* [1.0 .. 2.0) */
    float m_alt = sim_smoothstepf(1.52f, 1.98f, (float)ratio);

    /* Determine how many nested levels are needed to clear the geometric horizon (64+ km even at 0 m AGL!) */
    double horiz = sqrt(2.0 * radius_m * fmax(alt, 650.0)) * 1.48;
    double want_r = fmax(62000.0, horiz);
    double cap_r  = fmin(360000.0, radius_m * 0.56);
    if (want_r > cap_r) want_r = cap_r;

    uint32_t lvls = 4U;
    while (lvls < SIM_TERRAIN_MAX_LEVELS) {
        double half_ext = 8.0 * base_step * (double)(1U << (lvls - 1U));
        if (half_ext >= want_r) break;
        double next_ext = half_ext * 2.0;
        if (next_ext > radius_m * 0.62) break;
        lvls++;
    }

    *out_base_step = base_step;
    *out_alt_morph = m_alt;
    *out_levels    = lvls;
}

static void st_snap_level_origin(double u_focus, double v_focus, double step_m,
                                 double *out_ox, double *out_oy) {
    double snap = 2.0 * step_m;
    double cu = floor(u_focus / snap + 0.5) * snap;
    double cv = floor(v_focus / snap + 0.5) * snap;
    *out_ox = cu - 8.0 * step_m;
    *out_oy = cv - 8.0 * step_m;
}

void sim_terrain_patch_reset(SimTerrainPatch *p) {
    if (!p) return;
    SimTerrainLevelCache *saved_cache = p->cache;
    memset(p, 0, sizeof(*p));
    p->body_idx = -1;
    p->proj_face = -1;
    p->cache = saved_cache;
    if (p->cache) {
        for (uint32_t k = 0; k < SIM_TERRAIN_MAX_LEVELS; ++k) {
            p->cache[k].valid = false;
        }
    }
}

void sim_terrain_patch_free(SimTerrainPatch *p) {
    if (!p) return;
    free(p->cache);
    memset(p, 0, sizeof(*p));
    p->body_idx = -1;
    p->proj_face = -1;
}

bool sim_terrain_needs_rebuild(const SimTerrainPatch *p, int32_t body_idx,
                               Vec3d unit_dir_local, double radius_m, double cam_alt_m) {
    if (!p || !p->valid || p->body_idx != body_idx || p->crater_version != g_sim_impact_crater_version) return true;
    Vec3d u = vec3d_norm(unit_dir_local);
    if (vec3d_len(u) < 0.5) return false;

    int32_t face = st_pick_proj_face_hyst(u, p->proj_face, true);
    if (face != p->proj_face) return true;

    double base_step = 32.0;
    float alt_morph = 0.0f;
    uint32_t lvls = 8U;
    st_choose_base_lod(radius_m, cam_alt_m, &base_step, &alt_morph, &lvls);
    if (fabs(base_step - p->base_step_m) > 0.5 || lvls != p->level_count) return true;
    if (fabsf(alt_morph - p->alt_morph_0) > 0.045f) return true;

    double uf = 0.0, vf = 0.0;
    st_dir_to_face_uv(face, u, radius_m, &uf, &vf);
    double ox0 = 0.0, oy0 = 0.0;
    st_snap_level_origin(uf, vf, base_step, &ox0, &oy0);
    if (fabs(ox0 - p->origin_u0_m) > 0.5 || fabs(oy0 - p->origin_v0_m) > 0.5) return true;
    return false;
}

void sim_terrain_patch_basis(const SimCelestialBody *b, Vec3d anchor_dir_local,
                             Vec3d *out_anchor_pos_m, Quatd *out_q, Vec3d *out_up_w) {
    Vec3d up_loc = vec3d_norm(anchor_dir_local);
    Vec3d n_loc, e_loc;
    st_local_enu_axes(up_loc, &n_loc, &e_loc);

    Vec3d up_w    = quatd_rotate_vec3(b->rot_quat, up_loc);
    Vec3d north_w = quatd_rotate_vec3(b->rot_quat, n_loc);
    Vec3d east_w  = quatd_rotate_vec3(b->rot_quat, e_loc);

    if (out_anchor_pos_m) {
        *out_anchor_pos_m = vec3d_add(b->pos_m, vec3d_scale(up_w, b->radius_m));
    }
    if (out_q) {
        *out_q = st_quat_from_basis(north_w, up_w, east_w);
    }
    if (out_up_w) {
        *out_up_w = up_w;
    }
}

/* ============================================================================
 * Parallel Evaluation of Dirty CDLOD Level Caches (100% Planet-Fixed!)
 * ============================================================================ */

typedef struct {
    int32_t body_idx;
    SimSurfaceType surf_type;
    double radius_m;
    int32_t proj_face;
    Vec3d sun_dir_local;
    bool cast_shadows;
    SimTerrainLevelCache *dst;
} StLevelEvalCtx;

static void st_eval_level_rows(uint32_t j0, uint32_t j1, uint32_t tid, void *ud) {
    (void)tid;
    const StLevelEvalCtx *ctx = (const StLevelEvalCtx *)ud;
    const uint32_t S = SIM_TERRAIN_CLIP_VERTS_SIDE;
    const double R = ctx->radius_m;
    const double inv_R = 1.0 / R;
    const double step = ctx->dst->step_m;
    const float step_f = (float)step;

    for (uint32_t j = j0; j < j1; ++j) {
        double v_m = ctx->dst->oy_m + (double)j * step;
        for (uint32_t i = 0; i < S; ++i) {
            double u_m = ctx->dst->ox_m + (double)i * step;
            Vec3d p_dir = st_face_uv_to_dir(ctx->proj_face, u_m, v_m, R);

            SimTerrainSample smp;
            sim_terrain_sample_dir_step(ctx->body_idx, ctx->surf_type, R, p_dir, step_f, &smp);

            /* Full 5-Step Geometric 3D Horizon Self-Shadowing (near crater rims -> 18 km mountain massifs!)
             * Baked per cached CDLOD vertex on 4 CPU threads -> ZERO GPU cost! */
            float sun_vis = 1.0f;
            if (ctx->cast_shadows && !smp.is_water) {
                double sin_el = vec3d_dot(p_dir, ctx->sun_dir_local);
                if (sin_el > 0.005 && sin_el < 0.88) {
                    Vec3d sun_h = vec3d_sub(ctx->sun_dir_local, vec3d_scale(p_dir, sin_el));
                    double sh_len = vec3d_len(sun_h);
                    if (sh_len > 0.08) {
                        Vec3d sh_hat = vec3d_scale(sun_h, 1.0 / sh_len);
                        double tan_el = sin_el / sh_len;
                        /* 4-step geometric horizon march: catches both 40m crater rims & 18km mountain ranges! */
                        double d0 = fmax(step * 2.0, 48.0);
                        if (d0 > 1800.0) d0 = 1800.0;
                        static const double mult[4] = { 1.0, 3.2, 10.5, 32.0 };
                        for (int k = 0; k < 4; ++k) {
                            double sd = d0 * mult[k];
                            if (sd > R * 0.045) break;
                            double ray_h = smp.height_m + sd * tan_el + (sd * sd) * (0.5 * inv_R);
                            if (ray_h > 4850.0) break;

                            Vec3d q_dir = vec3d_norm(vec3d_add(p_dir, vec3d_scale(sh_hat, sd * inv_R)));
                            float q_grid = (k < 2) ? (step_f * 1.5f) : (float)fmax(step * 2.5, sd * 0.11);
                            SimTerrainSample qs;
                            sim_terrain_sample_dir_step(ctx->body_idx, ctx->surf_type, R, q_dir, q_grid, &qs);
                            double occ = (qs.height_m - ray_h) / fmax(sd * 0.022, 6.0);
                            if (occ > 0.0) {
                                float vis_k = 1.0f - sim_clampf((float)occ, 0.0f, 1.0f);
                                if (vis_k < sun_vis) sun_vis = vis_k;
                                if (sun_vis < 0.02f) { sun_vis = 0.0f; break; }
                            }
                        }
                    }
                } else if (sin_el <= 0.005) {
                    sun_vis = sim_smoothstepf(-0.035f, 0.005f, (float)sin_el);
                }
            }

            SimTerrainRawVert *rv = &ctx->dst->verts[j * S + i];
            rv->pos_body_m  = vec3d_scale(p_dir, R + smp.height_m);
            rv->norm_body   = p_dir;
            rv->u_m         = u_m;
            rv->v_m         = v_m;
            rv->height_m    = (float)smp.height_m;
            rv->uv_elev     = smp.is_water ? (-10000.0f - smp.water_depth_m) : (float)smp.height_m;
            rv->biome_param = smp.biome_param;
            rv->sun_vis     = sun_vis;
        }
    }
}

static void st_eval_level_normals(SimTerrainLevelCache *lvl) {
    const uint32_t S = SIM_TERRAIN_CLIP_VERTS_SIDE;
    for (uint32_t j = 0; j < S; ++j) {
        uint32_t jm = (j > 0U) ? (j - 1U) : 0U;
        uint32_t jp = (j + 1U < S) ? (j + 1U) : (S - 1U);
        for (uint32_t i = 0; i < S; ++i) {
            uint32_t im = (i > 0U) ? (i - 1U) : 0U;
            uint32_t ip = (i + 1U < S) ? (i + 1U) : (S - 1U);

            Vec3d du = vec3d_sub(lvl->verts[j * S + ip].pos_body_m, lvl->verts[j * S + im].pos_body_m);
            Vec3d dv = vec3d_sub(lvl->verts[jp * S + i].pos_body_m, lvl->verts[jm * S + i].pos_body_m);
            /* Right-handed outward normal: cross(du, dv) points outward on ALL 6 cube faces! */
            Vec3d n = vec3d_cross(du, dv);
            double nl = vec3d_len(n);
            lvl->verts[j * S + i].norm_body = (nl > 1.0e-6)
                ? vec3d_scale(n, 1.0 / nl)
                : vec3d_norm(lvl->verts[j * S + i].pos_body_m);
        }
    }
}

/* Exact bilinear/barycentric interpolation from parent coarse level (matches parent diagonal split!) */
static SimTerrainVertex st_sample_parent_vertex(const SimTerrainVertex *parent_verts,
                                                int32_t hx, int32_t hy,
                                                uint32_t i, uint32_t j) {
    const uint32_t S = SIM_TERRAIN_CLIP_VERTS_SIDE;
    uint32_t pi = (uint32_t)hx + (i >> 1);
    uint32_t pj = (uint32_t)hy + (j >> 1);
    bool oi = ((i & 1U) != 0U);
    bool oj = ((j & 1U) != 0U);

    if (!oi && !oj) {
        return parent_verts[pj * S + pi];
    }
    const SimTerrainVertex *a = NULL;
    const SimTerrainVertex *b = NULL;
    if (oi && !oj) {
        a = &parent_verts[pj * S + pi];
        b = &parent_verts[pj * S + (pi + 1U)];
    } else if (!oi && oj) {
        a = &parent_verts[pj * S + pi];
        b = &parent_verts[(pj + 1U) * S + pi];
    } else {
        /* Diagonal matches Tri1(v00, v10, v11) / Tri2(v00, v11, v01) -> exact diagonal (v00, v11)! */
        a = &parent_verts[pj * S + pi];
        b = &parent_verts[(pj + 1U) * S + (pi + 1U)];
    }

    SimTerrainVertex out;
    for (int c = 0; c < 3; ++c) {
        out.pos[c]    = 0.5f * (a->pos[c] + b->pos[c]);
        out.normal[c] = 0.5f * (a->normal[c] + b->normal[c]);
    }
    float nl = sqrtf(out.normal[0]*out.normal[0] + out.normal[1]*out.normal[1] + out.normal[2]*out.normal[2] + 1e-12f);
    out.normal[0] /= nl; out.normal[1] /= nl; out.normal[2] /= nl;
    for (int c = 0; c < 4; ++c) out.tangent[c] = 0.5f * (a->tangent[c] + b->tangent[c]);
    out.uv[0] = 0.5f * (a->uv[0] + b->uv[0]);
    out.uv[1] = 0.5f * (a->uv[1] + b->uv[1]);
    return out;
}

static SimTerrainVertex st_lerp_vertex(const SimTerrainVertex *a, const SimTerrainVertex *b, float t) {
    if (t <= 0.0001f) return *a;
    if (t >= 0.9999f) return *b;
    float om = 1.0f - t;
    SimTerrainVertex out;
    for (int c = 0; c < 3; ++c) {
        out.pos[c]    = a->pos[c] * om + b->pos[c] * t;
        out.normal[c] = a->normal[c] * om + b->normal[c] * t;
    }
    float nl = sqrtf(out.normal[0]*out.normal[0] + out.normal[1]*out.normal[1] + out.normal[2]*out.normal[2] + 1e-12f);
    out.normal[0] /= nl; out.normal[1] /= nl; out.normal[2] /= nl;
    for (int c = 0; c < 4; ++c) out.tangent[c] = a->tangent[c] * om + b->tangent[c] * t;
    out.uv[0] = a->uv[0] * om + b->uv[0] * t;
    out.uv[1] = a->uv[1] * om + b->uv[1] * t;
    return out;
}

bool sim_terrain_build_patch_vel(SimTerrainPatch *p, int32_t body_idx, const SimCelestialBody *b,
                                 Vec3d center_dir_local, double cam_alt_m,
                                 Vec3d surf_vel_world, Vec3d sun_dir_local,
                                 SimJobSystem *jobs, SimTerrainMesh *out_mesh) {
    (void)surf_vel_world; /* Planet-fixed snapped grid requires ZERO velocity-shift jitter! */
    if (!p || !b || !out_mesh) return false;
    Vec3d up_focus = vec3d_norm(center_dir_local);
    if (vec3d_len(up_focus) < 0.5) return false;

    if (!p->cache) {
        p->cache = (SimTerrainLevelCache *)calloc(SIM_TERRAIN_MAX_LEVELS, sizeof(SimTerrainLevelCache));
        if (!p->cache) return false;
    }

    const double R = b->radius_m;
    int32_t face = st_pick_proj_face_hyst(up_focus, p->proj_face, p->valid && p->body_idx == body_idx);

    double base_step = 32.0;
    float alt_morph = 0.0f;
    uint32_t level_count = 8U;
    st_choose_base_lod(R, cam_alt_m, &base_step, &alt_morph, &level_count);

    double uf = 0.0, vf = 0.0;
    st_dir_to_face_uv(face, up_focus, R, &uf, &vf);

    Vec3d s_norm = vec3d_norm(sun_dir_local);
    bool sun_moved = (vec3d_len(s_norm) > 0.5 && vec3d_dot(s_norm, p->cached_sun_dir_local) < 0.9993) ||
                     (p->crater_version != g_sim_impact_crater_version);

    /* 1. Compute snapped power-of-2 origins for all active levels & match against per-level cache!
     *    Because origins & steps are planet-fixed, a power-of-2 altitude change REUSES 9/10 cached levels! */
    double steps[SIM_TERRAIN_MAX_LEVELS];
    double ox[SIM_TERRAIN_MAX_LEVELS];
    double oy[SIM_TERRAIN_MAX_LEVELS];
    for (uint32_t k = 0; k < level_count; ++k) {
        steps[k] = base_step * (double)(1U << k);
        st_snap_level_origin(uf, vf, steps[k], &ox[k], &oy[k]);
    }

    /* Reuse matching cached levels even across altitude LOD shifts (e.g., old level k -> new level k+1!) */
    SimTerrainLevelCache *next_cache = (SimTerrainLevelCache *)calloc(SIM_TERRAIN_MAX_LEVELS, sizeof(SimTerrainLevelCache));
    if (!next_cache) return false;

    bool dirty[SIM_TERRAIN_MAX_LEVELS];
    for (uint32_t k = 0; k < level_count; ++k) {
        dirty[k] = true;
        if (!sun_moved) {
            for (uint32_t old_k = 0; old_k < SIM_TERRAIN_MAX_LEVELS; ++old_k) {
                const SimTerrainLevelCache *oc = &p->cache[old_k];
                if (oc->valid && oc->body_idx == body_idx && oc->proj_face == face &&
                    fabs(oc->step_m - steps[k]) < 0.25 &&
                    fabs(oc->ox_m   - ox[k])    < 0.25 &&
                    fabs(oc->oy_m   - oy[k])    < 0.25) {
                    next_cache[k] = *oc;
                    dirty[k] = false;
                    break;
                }
            }
        }
        if (dirty[k]) {
            next_cache[k].valid     = true;
            next_cache[k].body_idx  = body_idx;
            next_cache[k].proj_face = face;
            next_cache[k].step_m    = steps[k];
            next_cache[k].ox_m      = ox[k];
            next_cache[k].oy_m      = oy[k];
        }
    }
    free(p->cache);
    p->cache = next_cache;
    if (sun_moved || !p->valid) p->cached_sun_dir_local = s_norm;

    /* 2. Evaluate ONLY dirty levels in parallel across SimJobSystem! */
    for (uint32_t k = 0; k < level_count; ++k) {
        if (!dirty[k]) continue;
        StLevelEvalCtx ectx;
        ectx.body_idx      = body_idx;
        ectx.surf_type     = b->surface_type;
        ectx.radius_m      = R;
        ectx.proj_face     = face;
        ectx.sun_dir_local = p->cached_sun_dir_local;
        ectx.cast_shadows  = (vec3d_len(ectx.sun_dir_local) > 0.5 && b->surface_type != SIM_SURF_STAR);
        ectx.dst           = &p->cache[k];

        if (jobs && jobs->initialized) {
            sim_jobs_parallel_for(jobs, SIM_TERRAIN_CLIP_VERTS_SIDE, 2U, st_eval_level_rows, &ectx);
        } else {
            st_eval_level_rows(0U, SIM_TERRAIN_CLIP_VERTS_SIDE, 0U, &ectx);
        }
        st_eval_level_normals(&p->cache[k]);
    }

    /* 3. Assemble final GPU vertex/index buffers from COARSEST level down to FINEST level
     *    with exact CDLOD outer-band morphing + watertight T-junction elimination! */
    const uint32_t N = SIM_TERRAIN_CLIP_N;
    const uint32_t S = SIM_TERRAIN_CLIP_VERTS_SIDE;
    const uint32_t grid_v  = level_count * SIM_TERRAIN_CLIP_VERTS_LVL;
    const uint32_t skirt_v = 4U * N * 4U; /* Outer horizon downward skirt */
    const uint32_t tot_v   = grid_v + skirt_v;
    const uint32_t tot_i   = (N * N + (level_count - 1U) * (N * N - (N / 2U) * (N / 2U)) + 4U * N) * 6U;

    if (!st_mesh_reserve(out_mesh, tot_v, tot_i)) return false;

    /* Anchor ENU frame at snapped center of level 0 for maximum float32 precision near ship */
    double cu0 = ox[0] + 8.0 * steps[0];
    double cv0 = oy[0] + 8.0 * steps[0];
    Vec3d anchor_dir = st_face_uv_to_dir(face, cu0, cv0, R);
    Vec3d anchor_body_m = vec3d_scale(anchor_dir, R);
    Vec3d n_loc, e_loc;
    st_local_enu_axes(anchor_dir, &n_loc, &e_loc);

    double outer_half = 8.0 * steps[level_count - 1U];
    double outer_cu   = ox[level_count - 1U] + outer_half;
    double outer_cv   = oy[level_count - 1U] + outer_half;

    const double wp = SIM_TERRAIN_WRAP_PERIOD_M;
    double wrap_u = floor(cu0 / wp) * wp;
    double wrap_v = floor(cv0 / wp) * wp;

    /* Build vertices coarsest -> finest so every child level morphs seamlessly into its exact parent! */
    for (int32_t k = (int32_t)level_count - 1; k >= 0; --k) {
        const SimTerrainLevelCache *lc = &p->cache[k];
        SimTerrainVertex *dst = &out_mesh->vertices[(uint32_t)k * SIM_TERRAIN_CLIP_VERTS_LVL];
        bool is_outer = (k == (int32_t)level_count - 1);

        int32_t hx = 0, hy = 0;
        const SimTerrainVertex *parent_v = NULL;
        if (!is_outer) {
            hx = (int32_t)llround((ox[k] - ox[k + 1]) / steps[k + 1]);
            hy = (int32_t)llround((oy[k] - oy[k + 1]) / steps[k + 1]);
            if (hx < 1) hx = 1;
            if (hx > 7) hx = 7;
            if (hy < 1) hy = 1;
            if (hy > 7) hy = 7;
            parent_v = &out_mesh->vertices[(uint32_t)(k + 1) * SIM_TERRAIN_CLIP_VERTS_LVL];
        }

        for (uint32_t j = 0; j < S; ++j) {
            for (uint32_t i = 0; i < S; ++i) {
                const SimTerrainRawVert *rv = &lc->verts[j * S + i];

                /* Circular radial fraction [0..1] across outermost clipmap extent for smooth horizon fade */
                double du_out = rv->u_m - outer_cu;
                double dv_out = rv->v_m - outer_cv;
                float rad_n = sim_clampf((float)(sqrt(du_out * du_out + dv_out * dv_out) / fmax(outer_half, 1.0)),
                                         0.0f, 1.0f);

                /* Subtle outer rim tuck only at high orbital altitudes (never sags horizon at 0 m AGL!) */
                Vec3d p_body = rv->pos_body_m;
                if (is_outer && rad_n > 0.92f && cam_alt_m > 3500.0) {
                    float rim_t = sim_smoothstepf(0.92f, 1.00f, rad_n);
                    float alt_k = sim_smoothstepf(3500.0f, 18000.0f, (float)cam_alt_m);
                    double drop = (double)(rim_t * rim_t * alt_k) * fmin(outer_half * 0.0030, 220.0);
                    Vec3d p_dir = vec3d_norm(p_body);
                    p_body = vec3d_sub(p_body, vec3d_scale(p_dir, drop));
                }

                /* Transform body-local meters -> patch-local ENU (+X=north, +Y=up, +Z=east) */
                Vec3d rel = vec3d_sub(p_body, anchor_body_m);
                SimTerrainVertex vtx;
                vtx.pos[0]    = (float)vec3d_dot(rel, n_loc);
                vtx.pos[1]    = (float)vec3d_dot(rel, anchor_dir);
                vtx.pos[2]    = (float)vec3d_dot(rel, e_loc);
                vtx.normal[0] = (float)vec3d_dot(rv->norm_body, n_loc);
                vtx.normal[1] = (float)vec3d_dot(rv->norm_body, anchor_dir);
                vtx.normal[2] = (float)vec3d_dot(rv->norm_body, e_loc);
                vtx.tangent[0] = (float)(rv->u_m - wrap_u);
                vtx.tangent[1] = (float)(rv->v_m - wrap_v);
                vtx.tangent[2] = rv->sun_vis;
                vtx.tangent[3] = -4.0f - sim_clampf(rv->biome_param, 0.0f, 0.99f);
                vtx.uv[0]      = rv->uv_elev;
                vtx.uv[1]      = rad_n;

                /* CDLOD Smooth Border Morph + Exact T-Junction Stitching into Parent Level k+1 */
                if (!is_outer && parent_v) {
                    uint32_t di = (i < N - i) ? i : (N - i);
                    uint32_t dj = (j < N - j) ? j : (N - j);
                    uint32_t d_edge = (di < dj) ? di : dj;
                    float m_border = (d_edge < 3U) ? (1.0f - (float)d_edge * (1.0f / 3.0f)) : 0.0f;
                    float m = (k == 0) ? fmaxf(m_border, alt_morph) : m_border;
                    if (m > 0.001f) {
                        SimTerrainVertex pv = st_sample_parent_vertex(parent_v, hx, hy, i, j);
                        vtx = st_lerp_vertex(&vtx, &pv, m);
                    }
                }
                dst[j * S + i] = vtx;
            }
        }
    }

    /* 4. Emit triangle indices (CCW outward: (v00, v10, v11) & (v00, v11, v01)) */
    uint32_t ic = 0;
    for (uint32_t k = 0; k < level_count; ++k) {
        uint32_t base = k * SIM_TERRAIN_CLIP_VERTS_LVL;
        int32_t hx = -1, hy = -1;
        if (k > 0U) {
            hx = (int32_t)llround((ox[k - 1U] - ox[k]) / steps[k]);
            hy = (int32_t)llround((oy[k - 1U] - oy[k]) / steps[k]);
            if (hx < 1) hx = 1;
            if (hx > 7) hx = 7;
            if (hy < 1) hy = 1;
            if (hy > 7) hy = 7;
        }
        for (uint32_t j = 0; j < N; ++j) {
            for (uint32_t i = 0; i < N; ++i) {
                /* Skip the exact 8x8 inner square covered watertightly by child level k-1 */
                if (k > 0U &&
                    (int32_t)i >= hx && (int32_t)i < hx + (int32_t)(N / 2U) &&
                    (int32_t)j >= hy && (int32_t)j < hy + (int32_t)(N / 2U)) {
                    continue;
                }
                uint32_t v00 = base + j * S + i;
                uint32_t v10 = v00 + 1U;
                uint32_t v01 = v00 + S;
                uint32_t v11 = v01 + 1U;
                out_mesh->indices[ic++] = v00;
                out_mesh->indices[ic++] = v10;
                out_mesh->indices[ic++] = v11;
                out_mesh->indices[ic++] = v00;
                out_mesh->indices[ic++] = v11;
                out_mesh->indices[ic++] = v01;
            }
        }
    }

    /* 5. Single outer horizon skirt around outermost level perimeter (closes any sub-pixel rim gap) */
    uint32_t vc = grid_v;
    uint32_t out_base = (level_count - 1U) * SIM_TERRAIN_CLIP_VERTS_LVL;
    float sk_drop = fminf((float)(outer_half * 0.014), 1100.0f);
    for (int edge = 0; edge < 4; ++edge) {
        for (uint32_t step_i = 0; step_i < N; ++step_i) {
            uint32_t i0, j0, i1, j1;
            if (edge == 0)      { i0 = step_i;     j0 = 0U;         i1 = step_i + 1U; j1 = 0U; }
            else if (edge == 1) { i0 = N;          j0 = step_i;     i1 = N;           j1 = step_i + 1U; }
            else if (edge == 2) { i0 = N - step_i; j0 = N;          i1 = N - step_i - 1U; j1 = N; }
            else                { i0 = 0U;         j0 = N - step_i; i1 = 0U;          j1 = N - step_i - 1U; }

            SimTerrainVertex t0 = out_mesh->vertices[out_base + j0 * S + i0];
            SimTerrainVertex t1 = out_mesh->vertices[out_base + j1 * S + i1];
            SimTerrainVertex b0 = t0;
            SimTerrainVertex b1 = t1;
            b0.pos[0] -= t0.normal[0] * sk_drop; b0.pos[1] -= t0.normal[1] * sk_drop; b0.pos[2] -= t0.normal[2] * sk_drop;
            b1.pos[0] -= t1.normal[0] * sk_drop; b1.pos[1] -= t1.normal[1] * sk_drop; b1.pos[2] -= t1.normal[2] * sk_drop;

            uint32_t idx_t0 = vc++; out_mesh->vertices[idx_t0] = t0;
            uint32_t idx_b0 = vc++; out_mesh->vertices[idx_b0] = b0;
            uint32_t idx_t1 = vc++; out_mesh->vertices[idx_t1] = t1;
            uint32_t idx_b1 = vc++; out_mesh->vertices[idx_b1] = b1;
            /* Outward-facing skirt quad */
            out_mesh->indices[ic++] = idx_t0; out_mesh->indices[ic++] = idx_b0; out_mesh->indices[ic++] = idx_b1;
            out_mesh->indices[ic++] = idx_t0; out_mesh->indices[ic++] = idx_b1; out_mesh->indices[ic++] = idx_t1;
        }
    }

    out_mesh->vertex_count = vc;
    out_mesh->index_count  = ic;

    p->valid             = true;
    p->body_idx          = body_idx;
    p->surf_type         = b->surface_type;
    p->anchor_dir_local  = anchor_dir;
    p->anchor_alt_ref_m  = cam_alt_m;
    p->max_radius_m      = outer_half;
    p->rebuild_step_m    = 2.0 * base_step;
    p->proj_face         = face;
    p->base_step_m       = base_step;
    p->origin_u0_m       = ox[0];
    p->origin_v0_m       = oy[0];
    p->alt_morph_0       = alt_morph;
    p->level_count       = level_count;
    p->wrap_origin_uv[0] = wrap_u;
    p->wrap_origin_uv[1] = wrap_v;
    p->crater_version    = g_sim_impact_crater_version;
    return true;
}

bool sim_terrain_build_patch(SimTerrainPatch *p, int32_t body_idx, const SimCelestialBody *b,
                             Vec3d center_dir_local, double cam_alt_m,
                             SimJobSystem *jobs, SimTerrainMesh *out_mesh) {
    return sim_terrain_build_patch_vel(p, body_idx, b, center_dir_local, cam_alt_m,
                                       vec3d_make(0.0, 0.0, 0.0), vec3d_make(0.0, 0.0, 0.0),
                                       jobs, out_mesh);
}
