#ifndef SIM_GFX_PROC_H
#define SIM_GFX_PROC_H

#include "sim_core.h"
#include "sim_solar.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * Stage 4.5B GPU Vertex, Push Constants (strictly <= 128B), LOD & Frustum Data
 * ============================================================================ */

typedef struct {
    float pos[3];
    float normal[3];
    float uv[2];
} SimTexVertex;

typedef struct {
    SimTexVertex *vertices;
    uint32_t vertex_count;
    uint32_t *indices;
    uint32_t index_count;
} SimTexMesh;

/* 128 bytes exact (Vulkan 1.2 / ARM VideoCore VII guaranteed limit) */
typedef struct {
    float mvp[16];
    float light_dir[4];   /* xyz = sun dir (body-local), w = ambient */
    float cam_pos[4];     /* xyz = cam pos (unit planet radii), w = surface_mode (>0.5 star, <-0.5 earth) */
    float atmo_tint[4];   /* rgb = Rayleigh horizon/terminator tint, w = atmo_strength */
    float aux_params[4];  /* x = detail_scale0 / cloud_u, y = detail_blend / cloud_op, z = bump_str, w = night_str */
} SimPlanetPush;

/* 128 bytes exact */
typedef struct {
    float mvp[16];
    float light_dir[4];   /* xyz = sun dir (body-local), w = mie_g */
    float cam_pos[4];     /* xyz = cam pos (unit planet radii), w = outer_radius_ratio */
    float rayleigh[4];    /* rgb = beta_R scattering coeffs, w = scale_height_norm */
    float mie_params[4];  /* rgb = mie forward-scatter tint, w = intensity */
} SimAtmoPush;

/* 96 bytes exact */
typedef struct {
    float mvp[16];
    float light_dir[4];   /* xyz = sun dir (body-local for rings), w = ring_shadow_enable */
    float tint[4];        /* rgb = multiplier, w = unused */
} SimUnlitPush;

typedef struct {
    bool enabled;
    float outer_radius_ratio;
    float rayleigh_rgb[3];
    float scale_height;
    float mie_rgb[3];
    float mie_g;
    float intensity;
    float cloud_opacity;
    float cloud_speed;
    float bump_strength;
    float night_strength;
    bool night_is_lava;
} SimAtmoConfig;

typedef struct {
    uint32_t width;
    uint32_t height;
    uint8_t *albedo_spec; /* RGBA8: RGB = albedo, A = specular/smoothness mask */
    uint8_t *detail_aux;  /* RGBA8: R = tangent dX, G = tangent dY, B = clouds, A = night/lava */
} SimPlanetTextures;

typedef struct {
    uint32_t size;
    uint8_t *rgba;        /* RGBA8: R=normal dX, G=normal dY, B=albedo detail, A=rough/wave */
} SimDetailTexture;

/* View-space bounding sphere frustum culler (zero matrix-sign ambiguity) */
typedef struct {
    Vec3d right;
    Vec3d up;
    Vec3d fwd;
    double sin_v;
    double cos_v;
    double sin_h;
    double cos_h;
    double znear;
    double zfar;
} SimFrustum;

static inline void sim_frustum_from_view(SimFrustum *fr, const Mat4f *view_mat,
                                         double fov_y_rad, double aspect,
                                         double znear, double zfar) {
    fr->right = vec3d_make((double)view_mat->m[0], (double)view_mat->m[4], (double)view_mat->m[8]);
    fr->up    = vec3d_make((double)view_mat->m[1], (double)view_mat->m[5], (double)view_mat->m[9]);
    fr->fwd   = vec3d_make(-(double)view_mat->m[2], -(double)view_mat->m[6], -(double)view_mat->m[10]);

    double half_v = fov_y_rad * 0.5;
    double half_h = atan(tan(half_v) * aspect);
    fr->sin_v = sin(half_v);
    fr->cos_v = cos(half_v);
    fr->sin_h = sin(half_h);
    fr->cos_h = cos(half_h);
    fr->znear = znear;
    fr->zfar  = zfar;
}

static inline bool sim_frustum_sphere_visible(const SimFrustum *fr, Vec3d rel_pos, double radius) {
    double vz = vec3d_dot(rel_pos, fr->fwd);
    if (vz + radius < fr->znear) return false;
    if (vz - radius > fr->zfar)  return false;

    double vx = fabs(vec3d_dot(rel_pos, fr->right));
    if (vx * fr->cos_h - vz * fr->sin_h > radius) return false;

    double vy = fabs(vec3d_dot(rel_pos, fr->up));
    if (vy * fr->cos_v - vz * fr->sin_v > radius) return false;

    return true;
}

static inline void sim_tex_mesh_free(SimTexMesh *mesh) {
    free(mesh->vertices);
    free(mesh->indices);
    mesh->vertices = NULL;
    mesh->indices = NULL;
    mesh->vertex_count = 0;
    mesh->index_count = 0;
}

static inline void sim_planet_textures_free(SimPlanetTextures *tex) {
    free(tex->albedo_spec);
    free(tex->detail_aux);
    tex->albedo_spec = NULL;
    tex->detail_aux = NULL;
    tex->width = 0;
    tex->height = 0;
}

static inline void sim_detail_texture_free(SimDetailTexture *tex) {
    free(tex->rgba);
    tex->rgba = NULL;
    tex->size = 0;
}

/* ============================================================================
 * Fast Deterministic 3D & Periodic 2D Noise (Zero Seams, High Contrast)
 * ============================================================================ */

static inline float sim_clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline float sim_lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

static inline float sim_smoothstepf(float e0, float e1, float x) {
    float t = sim_clampf((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline uint8_t sim_f2u8(float x) {
    float c = sim_clampf(x, 0.0f, 1.0f);
    return (uint8_t)(c * 255.0f + 0.5f);
}

static inline uint32_t sim_hash3i(int32_t x, int32_t y, int32_t z, uint32_t seed) {
    uint32_t h = (uint32_t)x * 374761393U ^ (uint32_t)y * 668265263U ^
                 (uint32_t)z * 2147483647U ^ (seed * 1274126177U);
    h = (h ^ (h >> 13)) * 1274126177U;
    return h ^ (h >> 16);
}

static inline float sim_hash3f(int32_t x, int32_t y, int32_t z, uint32_t seed) {
    return (float)(sim_hash3i(x, y, z, seed) & 0x00FFFFFFU) * (1.0f / 16777216.0f);
}

static inline float sim_vnoise3d(float x, float y, float z, uint32_t seed) {
    int32_t xi = (int32_t)floorf(x);
    int32_t yi = (int32_t)floorf(y);
    int32_t zi = (int32_t)floorf(z);
    float xf = x - (float)xi;
    float yf = y - (float)yi;
    float zf = z - (float)zi;

    float u = xf * xf * (3.0f - 2.0f * xf);
    float v = yf * yf * (3.0f - 2.0f * yf);
    float w = zf * zf * (3.0f - 2.0f * zf);

    float c000 = sim_hash3f(xi,     yi,     zi,     seed);
    float c100 = sim_hash3f(xi + 1, yi,     zi,     seed);
    float c010 = sim_hash3f(xi,     yi + 1, zi,     seed);
    float c110 = sim_hash3f(xi + 1, yi + 1, zi,     seed);
    float c001 = sim_hash3f(xi,     yi,     zi + 1, seed);
    float c101 = sim_hash3f(xi + 1, yi,     zi + 1, seed);
    float c011 = sim_hash3f(xi,     yi + 1, zi + 1, seed);
    float c111 = sim_hash3f(xi + 1, yi + 1, zi + 1, seed);

    float x00 = c000 + (c100 - c000) * u;
    float x10 = c010 + (c110 - c010) * u;
    float x01 = c001 + (c101 - c001) * u;
    float x11 = c011 + (c111 - c011) * u;

    float y0 = x00 + (x10 - x00) * v;
    float y1 = x01 + (x11 - x01) * v;
    return y0 + (y1 - y0) * w;
}

static inline float sim_fbm3d(float x, float y, float z, int octaves, uint32_t seed) {
    float sum = 0.0f;
    float amp = 0.5f;
    float freq = 1.0f;
    float norm = 0.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * (sim_vnoise3d(x * freq, y * freq, z * freq, seed + (uint32_t)i * 1013U) * 2.0f - 1.0f);
        norm += amp;
        amp *= 0.5f;
        freq *= 2.04f;
    }
    return (norm > 0.0f) ? (sum / norm) : 0.0f;
}

static inline float sim_ridged3d(float x, float y, float z, int octaves, uint32_t seed) {
    float sum = 0.0f;
    float amp = 0.5f;
    float freq = 1.0f;
    float norm = 0.0f;
    for (int i = 0; i < octaves; ++i) {
        float n = sim_vnoise3d(x * freq, y * freq, z * freq, seed + (uint32_t)i * 1973U) * 2.0f - 1.0f;
        float r = 1.0f - fabsf(n);
        r = r * r;
        sum += amp * r;
        norm += amp;
        amp *= 0.5f;
        freq *= 2.11f;
    }
    return (norm > 0.0f) ? (sum / norm) : 0.0f;
}

/* Crisp 3D Worley impact crater bowl + sharp raised ejecta rim + bright ray halo */
static inline float sim_craters3d(float x, float y, float z, float scale, uint32_t seed, float *out_rim) {
    float sx = x * scale;
    float sy = y * scale;
    float sz = z * scale;
    int32_t ix = (int32_t)floorf(sx);
    int32_t iy = (int32_t)floorf(sy);
    int32_t iz = (int32_t)floorf(sz);

    float min_d2 = 9.0f;
    float chosen_sz = 1.0f;
    for (int32_t dz = -1; dz <= 1; ++dz) {
        for (int32_t dy = -1; dy <= 1; ++dy) {
            for (int32_t dx = -1; dx <= 1; ++dx) {
                int32_t cx = ix + dx;
                int32_t cy = iy + dy;
                int32_t cz = iz + dz;
                uint32_t h = sim_hash3i(cx, cy, cz, seed);
                /* Keep ~70% of cells populated for natural crater distribution */
                if ((h >> 24) > 185U) continue;
                float ox = (float)(h & 0xFFU) * (1.0f / 255.0f);
                float oy = (float)((h >> 8) & 0xFFU) * (1.0f / 255.0f);
                float oz = (float)((h >> 16) & 0xFFU) * (1.0f / 255.0f);
                float px = (float)cx + ox - sx;
                float py = (float)cy + oy - sy;
                float pz = (float)cz + oz - sz;
                float d2 = px * px + py * py + pz * pz;
                if (d2 < min_d2) {
                    min_d2 = d2;
                    chosen_sz = 0.65f + 0.55f * (float)((h >> 20) & 0xFU) * (1.0f / 15.0f);
                }
            }
        }
    }

    if (out_rim) *out_rim = 0.0f;
    if (min_d2 > 1.2f) return 0.0f;

    float d = sqrtf(min_d2);
    float r = d / (0.48f * chosen_sz);
    if (r < 0.82f) {
        /* Sharp bowl with flat-ish floor and steep crater wall */
        float t = r / 0.82f;
        float wall = t * t * t * t;
        return (wall - 1.0f) * 0.78f;
    } else if (r < 1.18f) {
        /* Crisp raised crater rim + ejecta collar */
        float t = (r - 0.82f) / 0.36f;
        float rim = (1.0f - t) * (1.0f - t) * sinf(t * (float)SIM_PI * 0.85f + 0.25f);
        if (out_rim) *out_rim = rim;
        return rim * 0.42f;
    }
    return 0.0f;
}

/* Periodic tileable 2D hash & value noise (period MUST be power of 2 or positive integer) */
static inline uint32_t sim_hash2p(int32_t x, int32_t y, int32_t period, uint32_t seed) {
    int32_t px = x % period; if (px < 0) px += period;
    int32_t py = y % period; if (py < 0) py += period;
    return sim_hash3i(px, py, period, seed);
}

static inline float sim_vnoise2p(float u, float v, int32_t period, uint32_t seed) {
    float sx = u * (float)period;
    float sy = v * (float)period;
    int32_t xi = (int32_t)floorf(sx);
    int32_t yi = (int32_t)floorf(sy);
    float xf = sx - (float)xi;
    float yf = sy - (float)yi;
    float tx = xf * xf * (3.0f - 2.0f * xf);
    float ty = yf * yf * (3.0f - 2.0f * yf);

    float c00 = (float)(sim_hash2p(xi,     yi,     period, seed) & 0xFFFFU) * (1.0f / 65535.0f);
    float c10 = (float)(sim_hash2p(xi + 1, yi,     period, seed) & 0xFFFFU) * (1.0f / 65535.0f);
    float c01 = (float)(sim_hash2p(xi,     yi + 1, period, seed) & 0xFFFFU) * (1.0f / 65535.0f);
    float c11 = (float)(sim_hash2p(xi + 1, yi + 1, period, seed) & 0xFFFFU) * (1.0f / 65535.0f);

    float x0 = c00 + (c10 - c00) * tx;
    float x1 = c01 + (c11 - c01) * tx;
    return x0 + (x1 - x0) * ty;
}

static inline float sim_fbm2p(float u, float v, int32_t base_period, int octaves, uint32_t seed) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    int32_t p = base_period;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * (sim_vnoise2p(u, v, p, seed + (uint32_t)i * 733U) * 2.0f - 1.0f);
        norm += amp;
        amp *= 0.5f;
        p *= 2;
    }
    return sum / norm;
}

static inline float sim_ridged2p(float u, float v, int32_t base_period, int octaves, uint32_t seed) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    int32_t p = base_period;
    for (int i = 0; i < octaves; ++i) {
        float n = sim_vnoise2p(u, v, p, seed + (uint32_t)i * 1559U) * 2.0f - 1.0f;
        float r = 1.0f - fabsf(n);
        sum += amp * (r * r);
        norm += amp;
        amp *= 0.5f;
        p *= 2;
    }
    return sum / norm;
}

static inline float sim_craters2p(float u, float v, int32_t period, uint32_t seed) {
    float sx = u * (float)period;
    float sy = v * (float)period;
    int32_t ix = (int32_t)floorf(sx);
    int32_t iy = (int32_t)floorf(sy);

    float min_d2 = 9.0f;
    float c_sz = 1.0f;
    for (int32_t dy = -1; dy <= 1; ++dy) {
        for (int32_t dx = -1; dx <= 1; ++dx) {
            int32_t cx = ix + dx;
            int32_t cy = iy + dy;
            uint32_t h = sim_hash2p(cx, cy, period, seed);
            if ((h >> 24) > 165U) continue;
            float ox = (float)(h & 0xFFU) * (1.0f / 255.0f);
            float oy = (float)((h >> 8) & 0xFFU) * (1.0f / 255.0f);
            float px = (float)cx + ox - sx;
            float py = (float)cy + oy - sy;
            float d2 = px * px + py * py;
            if (d2 < min_d2) {
                min_d2 = d2;
                c_sz = 0.55f + 0.55f * (float)((h >> 16) & 0xFFU) * (1.0f / 255.0f);
            }
        }
    }
    if (min_d2 > 1.0f) return 0.0f;
    float r = sqrtf(min_d2) / (0.44f * c_sz);
    if (r < 0.80f) {
        float t = r / 0.80f;
        return (t * t * t * t - 1.0f) * 0.75f;
    } else if (r < 1.18f) {
        float t = (r - 0.80f) / 0.38f;
        return (1.0f - t) * (1.0f - t) * sinf(t * (float)SIM_PI) * 0.40f;
    }
    return 0.0f;
}

/* ============================================================================
 * Seamless Tileable 512x512 Detail Textures (Rock/Craters + Terrain/Water)
 * RGBA8: R = tangent dX, G = tangent dY, B = albedo detail, A = secondary wave/grit
 * ============================================================================ */

static inline bool sim_generate_detail_texture(SimDetailTexture *out, uint32_t size, bool is_rock_type) {
    memset(out, 0, sizeof(*out));
    size_t n = (size_t)size * (size_t)size;
    float *hmap = (float *)malloc(n * sizeof(float));
    float *aux  = (float *)malloc(n * sizeof(float));
    out->rgba = (uint8_t *)malloc(n * 4);
    if (!hmap || !aux || !out->rgba) {
        free(hmap);
        free(aux);
        sim_detail_texture_free(out);
        return false;
    }
    out->size = size;

    uint32_t seed = is_rock_type ? 0xA11CE42U : 0xEA77B01U;
    float inv_s = 1.0f / (float)size;

    for (uint32_t y = 0; y < size; ++y) {
        float v = ((float)y + 0.5f) * inv_s;
        for (uint32_t x = 0; x < size; ++x) {
            float u = ((float)x + 0.5f) * inv_s;
            size_t idx = (size_t)y * (size_t)size + (size_t)x;

            if (is_rock_type) {
                /* High-contrast lunar/martian rock: sharp micro-craters + fractured ridges + regolith grit */
                float c1 = sim_craters2p(u, v, 8,  seed + 11U) * 0.55f;
                float c2 = sim_craters2p(u, v, 16, seed + 37U) * 0.32f;
                float c3 = sim_craters2p(u, v, 32, seed + 79U) * 0.16f;
                float rdg = sim_ridged2p(u, v, 8, 4, seed + 131U) * 0.35f;
                float grit = sim_fbm2p(u, v, 16, 4, seed + 227U) * 0.22f;
                hmap[idx] = 0.50f + (c1 + c2 + c3) * 0.45f + (rdg - 0.17f) + grit;
                /* Secondary channel: sharp fine micro-pitting albedo contrast */
                aux[idx] = sim_clampf(0.50f + (c1 + c2) * 0.32f + grit * 0.95f + (rdg - 0.17f) * 0.65f, 0.08f, 0.94f);
            } else {
                /* Organic terrain grain (forests/hills/coastline) + tileable ocean wave field in A */
                float ridge = sim_ridged2p(u, v, 6, 4, seed + 19U);
                float grain = sim_fbm2p(u, v, 12, 4, seed + 83U);
                float fine  = sim_fbm2p(u, v, 48, 3, seed + 199U);
                hmap[idx] = 0.50f + (ridge - 0.5f) * 0.45f + grain * 0.32f + fine * 0.14f;
                /* A channel stores crisp periodic ocean swell + capillary ripple height for ocean wave normals */
                float w1 = sinf((u * 8.0f + v * 4.0f + grain * 0.4f) * (float)(2.0 * SIM_PI)) * 0.22f;
                float w2 = sim_fbm2p(u, v, 16, 4, seed + 353U) * 0.42f;
                aux[idx] = sim_clampf(0.50f + w1 + w2, 0.0f, 1.0f);
            }
        }
    }

    /* Convert heightfield to smooth tangent-space normal perturbation via Sobel gradient */
    float n_gain = is_rock_type ? 2.8f : 2.0f;
    for (uint32_t y = 0; y < size; ++y) {
        uint32_t ym = (y + size - 1) % size;
        uint32_t yp = (y + 1) % size;
        for (uint32_t x = 0; x < size; ++x) {
            uint32_t xm = (x + size - 1) % size;
            uint32_t xp = (x + 1) % size;

            float tl = hmap[(size_t)ym * size + xm];
            float tc = hmap[(size_t)ym * size + x ];
            float tr = hmap[(size_t)ym * size + xp];
            float ml = hmap[(size_t)y  * size + xm];
            float mc = hmap[(size_t)y  * size + x ];
            float mr = hmap[(size_t)y  * size + xp];
            float bl = hmap[(size_t)yp * size + xm];
            float bc = hmap[(size_t)yp * size + x ];
            float br = hmap[(size_t)yp * size + xp];

            float gx = (tr + 2.0f * mr + br) - (tl + 2.0f * ml + bl);
            float gy = (bl + 2.0f * bc + br) - (tl + 2.0f * tc + tr);

            float dx_n = sim_clampf(0.5f + gx * n_gain, 0.0f, 1.0f);
            float dy_n = sim_clampf(0.5f + gy * n_gain, 0.0f, 1.0f);

            /* Balanced micro-albedo variation centered cleanly at 0.5 (zero dark/blotchy noise) */
            float avg = (tl + tc + tr + ml + mr + bl + bc + br) * 0.125f;
            float hp = (mc - avg) * 1.35f;
            float alb_det = is_rock_type
                                ? sim_clampf(0.50f + (aux[(size_t)y * size + x] - 0.50f) * 0.58f + hp, 0.22f, 0.82f)
                                : sim_clampf(0.50f + (mc - 0.50f) * 0.45f + hp * 0.65f, 0.26f, 0.78f);

            size_t off = ((size_t)y * size + x) * 4;
            out->rgba[off + 0] = sim_f2u8(dx_n);
            out->rgba[off + 1] = sim_f2u8(dy_n);
            out->rgba[off + 2] = sim_f2u8(alb_det);
            out->rgba[off + 3] = sim_f2u8(aux[(size_t)y * size + x]);
        }
    }

    free(hmap);
    free(aux);
    return true;
}

/* ============================================================================
 * Per-Body Physical Atmosphere & Visual Configuration
 * ============================================================================ */

static inline SimAtmoConfig sim_atmo_config_for_body(SimBodyId id) {
    SimAtmoConfig c;
    memset(&c, 0, sizeof(c));
    c.bump_strength = 0.45f;

    switch (id) {
    case SIM_BODY_SUN:
        c.enabled = true;
        c.outer_radius_ratio = 1.14f;
        c.rayleigh_rgb[0] = 1.00f; c.rayleigh_rgb[1] = 0.52f; c.rayleigh_rgb[2] = 0.14f;
        c.scale_height = 0.36f;
        c.mie_rgb[0] = 1.00f; c.mie_rgb[1] = 0.78f; c.mie_rgb[2] = 0.35f;
        c.mie_g = 0.65f;
        c.intensity = 1.40f;
        c.bump_strength = 0.0f;
        break;

    case SIM_BODY_VENUS:
        c.enabled = true;
        c.outer_radius_ratio = 1.055f;
        c.rayleigh_rgb[0] = 0.96f; c.rayleigh_rgb[1] = 0.74f; c.rayleigh_rgb[2] = 0.34f;
        c.scale_height = 0.32f;
        c.mie_rgb[0] = 1.00f; c.mie_rgb[1] = 0.86f; c.mie_rgb[2] = 0.56f;
        c.mie_g = 0.78f;
        c.intensity = 1.35f;
        c.cloud_opacity = 0.65f;
        c.cloud_speed = 0.18f;
        c.bump_strength = 0.14f;
        break;

    case SIM_BODY_EARTH:
        c.enabled = true;
        c.outer_radius_ratio = 1.0165f; /* ~105 km Kármán line -> crisp blue limb well BELOW 200 km LEO! */
        c.rayleigh_rgb[0] = 0.11f; c.rayleigh_rgb[1] = 0.34f; c.rayleigh_rgb[2] = 1.00f;
        c.scale_height = 0.20f;
        c.mie_rgb[0] = 1.00f; c.mie_rgb[1] = 0.72f; c.mie_rgb[2] = 0.42f;
        c.mie_g = 0.78f;
        c.intensity = 1.45f;
        c.cloud_opacity = 0.86f;
        c.cloud_speed = 0.09f;
        c.bump_strength = 0.55f;
        c.night_strength = 1.00f;
        c.night_is_lava = false;
        break;

    case SIM_BODY_MARS:
        c.enabled = true;
        c.outer_radius_ratio = 1.034f;
        c.rayleigh_rgb[0] = 0.86f; c.rayleigh_rgb[1] = 0.44f; c.rayleigh_rgb[2] = 0.22f;
        c.scale_height = 0.26f;
        c.mie_rgb[0] = 0.94f; c.mie_rgb[1] = 0.60f; c.mie_rgb[2] = 0.40f;
        c.mie_g = 0.72f;
        c.intensity = 0.78f;
        c.cloud_opacity = 0.14f;
        c.cloud_speed = 0.12f;
        c.bump_strength = 0.72f;
        break;

    case SIM_BODY_JUPITER:
        c.enabled = true;
        c.outer_radius_ratio = 1.032f;
        c.rayleigh_rgb[0] = 0.82f; c.rayleigh_rgb[1] = 0.68f; c.rayleigh_rgb[2] = 0.50f;
        c.scale_height = 0.28f;
        c.mie_rgb[0] = 0.96f; c.mie_rgb[1] = 0.84f; c.mie_rgb[2] = 0.68f;
        c.mie_g = 0.74f;
        c.intensity = 0.82f;
        c.cloud_opacity = 0.20f;
        c.cloud_speed = 0.24f;
        c.bump_strength = 0.10f;
        break;

    case SIM_BODY_IO:
        c.enabled = false;
        c.bump_strength = 0.62f;
        c.night_strength = 0.90f;
        c.night_is_lava = true;
        break;

    case SIM_BODY_SATURN:
        c.enabled = true;
        c.outer_radius_ratio = 1.034f;
        c.rayleigh_rgb[0] = 0.88f; c.rayleigh_rgb[1] = 0.78f; c.rayleigh_rgb[2] = 0.52f;
        c.scale_height = 0.30f;
        c.mie_rgb[0] = 0.98f; c.mie_rgb[1] = 0.90f; c.mie_rgb[2] = 0.68f;
        c.mie_g = 0.74f;
        c.intensity = 0.86f;
        c.cloud_opacity = 0.16f;
        c.cloud_speed = 0.20f;
        c.bump_strength = 0.08f;
        break;

    case SIM_BODY_URANUS:
        c.enabled = true;
        c.outer_radius_ratio = 1.040f;
        c.rayleigh_rgb[0] = 0.42f; c.rayleigh_rgb[1] = 0.86f; c.rayleigh_rgb[2] = 0.94f;
        c.scale_height = 0.30f;
        c.mie_rgb[0] = 0.72f; c.mie_rgb[1] = 0.96f; c.mie_rgb[2] = 1.00f;
        c.mie_g = 0.72f;
        c.intensity = 1.05f;
        c.bump_strength = 0.05f;
        break;

    case SIM_BODY_NEPTUNE:
        c.enabled = true;
        c.outer_radius_ratio = 1.042f;
        c.rayleigh_rgb[0] = 0.22f; c.rayleigh_rgb[1] = 0.48f; c.rayleigh_rgb[2] = 1.00f;
        c.scale_height = 0.30f;
        c.mie_rgb[0] = 0.55f; c.mie_rgb[1] = 0.78f; c.mie_rgb[2] = 1.00f;
        c.mie_g = 0.75f;
        c.intensity = 1.18f;
        c.cloud_opacity = 0.24f;
        c.cloud_speed = 0.35f;
        c.bump_strength = 0.08f;
        break;

    default:
        /* Mercury, Moon, Phobos, Europa: crisp high-contrast crater relief */
        c.enabled = false;
        c.bump_strength = (id == SIM_BODY_EUROPA) ? 0.42f : 0.85f;
        break;
    }
    return c;
}

/* ============================================================================
 * High-Resolution Procedural Equirectangular Planet Texture Synthesizer
 * Precomputes longitude sin/cos LUT + applies crisp unsharp-mask sharpening!
 * ============================================================================ */

static inline void sim_sharpen_rgba_inplace(uint8_t *rgba, uint32_t w, uint32_t h,
                                            float amount, bool only_r_channel) {
    size_t n = (size_t)w * (size_t)h * 4;
    uint8_t *src = (uint8_t *)malloc(n);
    if (!src) return;
    memcpy(src, rgba, n);

    for (uint32_t y = 1; y + 1 < h; ++y) {
        size_t row  = (size_t)y * w;
        size_t rowm = (size_t)(y - 1) * w;
        size_t rowp = (size_t)(y + 1) * w;
        for (uint32_t x = 0; x < w; ++x) {
            uint32_t xm = (x == 0) ? (w - 1) : (x - 1);
            uint32_t xp = (x + 1 == w) ? 0 : (x + 1);
            size_t c_off = (row + x) * 4;
            size_t l_off = (row + xm) * 4;
            size_t r_off = (row + xp) * 4;
            size_t u_off = (rowm + x) * 4;
            size_t d_off = (rowp + x) * 4;

            int ch_max = only_r_channel ? 1 : 3;
            for (int c = 0; c < ch_max; ++c) {
                float center = (float)src[c_off + c];
                float blur = 0.25f * ((float)src[l_off + c] + (float)src[r_off + c] +
                                      (float)src[u_off + c] + (float)src[d_off + c]);
                float sharp = center + (center - blur) * amount;
                if (sharp < 0.0f) sharp = 0.0f;
                if (sharp > 255.0f) sharp = 255.0f;
                rgba[c_off + c] = (uint8_t)(sharp + 0.5f);
            }
        }
    }
    free(src);
}

static inline bool sim_generate_planet_textures(SimPlanetTextures *out,
                                                SimBodyId id, SimSurfaceType surf,
                                                uint32_t width, uint32_t height) {
    memset(out, 0, sizeof(*out));
    size_t px_count = (size_t)width * (size_t)height;
    out->albedo_spec = (uint8_t *)malloc(px_count * 4);
    out->detail_aux  = (uint8_t *)malloc(px_count * 4);
    float *hbuf      = (float *)malloc(px_count * sizeof(float));
    float *sin_phi   = (float *)malloc((size_t)width * sizeof(float));
    float *cos_phi   = (float *)malloc((size_t)width * sizeof(float));
    if (!out->albedo_spec || !out->detail_aux || !hbuf || !sin_phi || !cos_phi) {
        free(hbuf);
        free(sin_phi);
        free(cos_phi);
        sim_planet_textures_free(out);
        return false;
    }
    out->width = width;
    out->height = height;

    for (uint32_t x = 0; x < width; ++x) {
        double phi = (((double)x + 0.5) / (double)width) * 2.0 * SIM_PI;
        sin_phi[x] = (float)sin(phi);
        cos_phi[x] = (float)cos(phi);
    }

    uint32_t seed = 0x13579BDFU + (uint32_t)id * 7919U;

    for (uint32_t y = 0; y < height; ++y) {
        double theta = (((double)y + 0.5) / (double)height) * SIM_PI;
        float st = (float)sin(theta);
        float ny = (float)cos(theta);
        float lat = fabsf(ny);

        for (uint32_t x = 0; x < width; ++x) {
            float nx = st * sin_phi[x];
            float nz = st * cos_phi[x];

            float r = 0.5f, g = 0.5f, b = 0.5f;
            float spec = 0.04f;
            float height_val = 0.5f;
            float cloud_val = 0.0f;
            float night_val = 0.0f;

            switch (surf) {
            case SIM_SURF_STAR: {
                float gran = sim_fbm3d(nx * 10.0f, ny * 10.0f, nz * 10.0f, 4, seed);
                float cell = sim_ridged3d(nx * 18.0f, ny * 18.0f, nz * 18.0f, 3, seed + 55U);
                float spot = sim_fbm3d(nx * 4.5f, ny * 4.5f, nz * 4.5f, 3, seed + 99U);
                float t = sim_clampf(0.55f + 0.30f * gran + 0.25f * cell, 0.0f, 1.0f);
                if (spot < -0.46f && lat < 0.45f) {
                    float s = sim_smoothstepf(-0.46f, -0.62f, spot);
                    t *= (1.0f - 0.65f * s);
                }
                r = sim_lerpf(0.95f, 1.00f, t);
                g = sim_lerpf(0.36f, 0.92f, t);
                b = sim_lerpf(0.06f, 0.58f, t * t);
                height_val = 0.5f;
                break;
            }

            case SIM_SURF_EARTH_LIKE: {
                /* Exact match to sim_terrain.h macro continents + rich multi-biome Earth palettes */
                float wx = sim_fbm3d(nx * 2.1f + 2.1f, ny * 2.1f, nz * 2.1f, 3, seed + 17U);
                float wy = sim_fbm3d(nx * 2.1f, ny * 2.1f + 3.7f, nz * 2.1f, 3, seed + 31U);
                float cont = sim_fbm3d(nx * 2.5f + wx * 0.65f, ny * 2.5f + wy * 0.65f, nz * 2.5f, 6, seed);
                float mtn = sim_ridged3d(nx * 8.5f, ny * 8.5f, nz * 8.5f, 4, seed + 71U);
                float moist = sim_fbm3d(nx * 4.0f - 1.3f, ny * 4.0f, nz * 4.0f + 0.8f, 3, seed + 113U);
                float micro = sim_fbm3d(nx * 26.0f, ny * 26.0f, nz * 26.0f, 2, seed + 163U);

                const float sea_level = 0.025f;
                float polar_ice = sim_smoothstepf(0.84f, 0.91f, lat + cont * 0.07f);

                if (cont < sea_level) {
                    /* Deep navy abyss -> rich cobalt -> turquoise coastal shelf (zero flat cyan!) */
                    float depth = sim_clampf((sea_level - cont) * 3.2f, 0.0f, 1.0f);
                    float shelf = 1.0f - sim_smoothstepf(0.0f, 0.14f, depth);
                    float mid   = 1.0f - sim_smoothstepf(0.10f, 0.55f, depth);
                    r = sim_lerpf(0.012f, 0.024f, mid);
                    g = sim_lerpf(0.044f, 0.115f, mid);
                    b = sim_lerpf(0.145f, 0.275f, mid);
                    r = sim_lerpf(r, 0.055f, shelf * 0.85f);
                    g = sim_lerpf(g, 0.305f, shelf * 0.85f);
                    b = sim_lerpf(b, 0.445f, shelf * 0.85f);
                    /* Subtle ocean bathymetry nuance */
                    float bathy = 0.94f + 0.06f * micro;
                    r *= bathy; g *= bathy; b *= bathy;
                    spec = 0.94f;
                    height_val = 0.24f;
                } else {
                    float elev = sim_clampf((cont - sea_level) * 2.4f, 0.0f, 1.0f);
                    float peak = elev * (0.42f + 1.05f * mtn);
                    height_val = sim_clampf(0.28f + peak * 0.72f + micro * 0.025f, 0.28f, 1.0f);

                    /* Realistic climate belts: tropical rainforest -> subtropical desert -> temperate -> boreal/tundra */
                    float arid_belt = expf(-((lat - 0.33f) * (lat - 0.33f)) / 0.045f);
                    float dryness = sim_clampf(arid_belt * 0.92f - moist * 0.52f + micro * 0.08f, 0.0f, 1.0f);
                    float tropical = 1.0f - sim_smoothstepf(0.12f, 0.32f, lat);
                    float boreal = sim_smoothstepf(0.56f, 0.78f, lat);

                    /* Lush rainforest vs temperate olive-green vs steppe */
                    float gr_r = sim_lerpf(0.125f, 0.068f, tropical);
                    float gr_g = sim_lerpf(0.275f, 0.215f, tropical);
                    float gr_b = sim_lerpf(0.088f, 0.062f, tropical);

                    /* Subtle elevation + moisture patchiness (natural satellite view) */
                    float patch = sim_clampf(0.5f + moist * 0.45f + micro * 0.30f, 0.0f, 1.0f);
                    float veg_r = sim_lerpf(gr_r * 1.38f, gr_r * 0.78f, patch);
                    float veg_g = sim_lerpf(gr_g * 1.15f, gr_g * 0.84f, patch);
                    float veg_b = sim_lerpf(gr_b * 1.18f, gr_b * 0.85f, patch);

                    /* Subarctic tundra olive-brown tint */
                    veg_r = sim_lerpf(veg_r, 0.26f, boreal * 0.60f);
                    veg_g = sim_lerpf(veg_g, 0.27f, boreal * 0.60f);
                    veg_b = sim_lerpf(veg_b, 0.19f, boreal * 0.60f);

                    /* Warm ochre / terracotta deserts with dune tone variation */
                    float d_var = 0.88f + 0.22f * micro;
                    float dr = 0.64f * d_var, dg = 0.50f * d_var, db = 0.30f * d_var;
                    r = sim_lerpf(veg_r, dr, sim_smoothstepf(0.22f, 0.78f, dryness));
                    g = sim_lerpf(veg_g, dg, sim_smoothstepf(0.22f, 0.78f, dryness));
                    b = sim_lerpf(veg_b, db, sim_smoothstepf(0.22f, 0.78f, dryness));

                    /* Thin coastal sand rim */
                    float beach = 1.0f - sim_smoothstepf(0.0f, 0.030f, elev);
                    r = sim_lerpf(r, 0.64f, beach * 0.55f);
                    g = sim_lerpf(g, 0.57f, beach * 0.55f);
                    b = sim_lerpf(b, 0.40f, beach * 0.55f);

                    /* Rugged mountain granite spines */
                    float rock_m = sim_smoothstepf(0.38f, 0.68f, peak);
                    float r_var = 0.86f + 0.28f * mtn;
                    r = sim_lerpf(r, 0.34f * r_var, rock_m);
                    g = sim_lerpf(g, 0.31f * r_var, rock_m);
                    b = sim_lerpf(b, 0.29f * r_var, rock_m);

                    /* Crisp alpine snowlines */
                    float snow_m = sim_smoothstepf(0.64f, 0.82f, peak + lat * 0.28f);
                    r = sim_lerpf(r, 0.90f, snow_m);
                    g = sim_lerpf(g, 0.93f, snow_m);
                    b = sim_lerpf(b, 0.97f, snow_m);
                    spec = sim_lerpf(0.04f, 0.34f, snow_m);

                    /* Coastal & temperate urban night light clusters */
                    float coast = 1.0f - sim_smoothstepf(0.0f, 0.24f, elev);
                    float hab_lat = 1.0f - sim_smoothstepf(0.55f, 0.78f, lat);
                    float urban_raw = sim_fbm3d(nx * 18.0f, ny * 18.0f, nz * 18.0f, 3, seed + 241U);
                    float urban_fine = sim_vnoise3d(nx * 56.0f, ny * 56.0f, nz * 56.0f, seed + 307U);
                    float cluster = sim_smoothstepf(0.16f, 0.54f, urban_raw + coast * 0.28f - dryness * 0.36f);
                    night_val = sim_clampf(cluster * urban_fine * urban_fine * hab_lat * 1.65f, 0.0f, 1.0f);
                }

                if (polar_ice > 0.01f) {
                    r = sim_lerpf(r, 0.90f, polar_ice);
                    g = sim_lerpf(g, 0.93f, polar_ice);
                    b = sim_lerpf(b, 0.97f, polar_ice);
                    spec = sim_lerpf(spec, 0.42f, polar_ice);
                    night_val *= (1.0f - polar_ice);
                }

                /* Realistic curled global weather bands + mid-latitude cyclones */
                float sw1 = sim_fbm3d(nx * 2.8f, ny * 3.4f, nz * 2.8f, 3, seed + 401U);
                float sw2 = sim_fbm3d(nx * 2.8f + 4.3f, ny * 3.4f - 1.9f, nz * 2.8f, 2, seed + 433U);
                float cl = sim_fbm3d(nx * 4.8f + sw1 * 1.25f, ny * 6.0f + sw2 * 0.65f, nz * 4.8f - sw1 * 1.25f, 5, seed + 467U);
                float itcz = 0.08f * expf(-(lat * lat) / 0.025f) + 0.09f * expf(-((lat - 0.56f) * (lat - 0.56f)) / 0.032f);
                cloud_val = sim_smoothstepf(0.05f, 0.48f, cl + itcz);
                break;
            }

            case SIM_SURF_MARS_LIKE: {
                float base = sim_fbm3d(nx * 3.2f, ny * 3.2f, nz * 3.2f, 5, seed);
                float ridge = sim_ridged3d(nx * 9.0f, ny * 9.0f, nz * 9.0f, 4, seed + 41U);
                float dust_n = sim_fbm3d(nx * 22.0f, ny * 22.0f, nz * 22.0f, 2, seed + 177U);
                float rim1 = 0.0f, rim2 = 0.0f;
                float cr1 = sim_craters3d(nx, ny, nz, 5.5f, seed + 83U, &rim1);
                float cr2 = sim_craters3d(nx, ny, nz, 14.0f, seed + 139U, &rim2) * 0.48f;
                float h = sim_clampf(0.50f + 0.24f * base + 0.26f * (ridge - 0.4f) + 0.30f * (cr1 + cr2) + 0.04f * dust_n, 0.0f, 1.0f);
                height_val = h;

                float dark_reg = sim_smoothstepf(0.14f, -0.34f, base);
                float ejecta = sim_clampf((rim1 + rim2 * 0.6f) * 0.42f, 0.0f, 0.24f);
                r = sim_clampf(sim_lerpf(0.70f, 0.30f, dark_reg) * (0.74f + 0.42f * h) + ejecta, 0.0f, 1.0f);
                g = sim_clampf(sim_lerpf(0.32f, 0.15f, dark_reg) * (0.72f + 0.38f * h) + ejecta * 0.62f, 0.0f, 1.0f);
                b = sim_clampf(sim_lerpf(0.16f, 0.10f, dark_reg) * (0.70f + 0.34f * h) + ejecta * 0.42f, 0.0f, 1.0f);

                float ice = sim_smoothstepf(0.89f, 0.94f, lat + base * 0.04f);
                r = sim_lerpf(r, 0.92f, ice);
                g = sim_lerpf(g, 0.89f, ice);
                b = sim_lerpf(b, 0.86f, ice);
                spec = sim_lerpf(0.03f, 0.28f, ice);

                float dust = sim_fbm3d(nx * 4.5f, ny * 4.5f, nz * 4.5f, 3, seed + 211U);
                cloud_val = sim_smoothstepf(0.32f, 0.74f, dust);
                break;
            }

            case SIM_SURF_VENUS_CLOUD: {
                float swirl = sim_fbm3d(nx * 3.2f, ny * 2.2f, nz * 3.2f, 4, seed + 19U);
                float chevron = sinf(ny * 12.0f + swirl * 3.6f + nx * 1.5f);
                float fine = sim_fbm3d(nx * 8.0f + swirl, ny * 6.0f, nz * 8.0f, 4, seed + 73U);
                float t = sim_clampf(0.52f + 0.26f * chevron + 0.22f * fine, 0.0f, 1.0f);
                r = sim_lerpf(0.68f, 0.96f, t);
                g = sim_lerpf(0.49f, 0.85f, t);
                b = sim_lerpf(0.24f, 0.54f, t);
                height_val = t;
                cloud_val = sim_smoothstepf(0.15f, 0.85f, t);
                spec = 0.06f;
                break;
            }

            case SIM_SURF_GAS_JUPITER: {
                float turb = sim_fbm3d(nx * 4.5f, ny * 7.0f, nz * 4.5f, 4, seed + 29U);
                float y_w = ny + turb * 0.065f;
                float band1 = sinf(y_w * 26.0f);
                float band2 = cosf(y_w * 11.0f + 0.7f);
                float eddy = sim_fbm3d(nx * 10.0f + turb * 1.4f, ny * 16.0f, nz * 10.0f, 4, seed + 61U);
                float t = sim_clampf(0.50f + 0.28f * band1 + 0.14f * band2 + 0.14f * eddy, 0.0f, 1.0f);
                r = sim_lerpf(0.54f, 0.92f, t);
                g = sim_lerpf(0.35f, 0.82f, t);
                b = sim_lerpf(0.22f, 0.66f, t);

                float dlat = (ny + 0.37f) * 7.5f;
                float dlon = (float)atan2((double)nx, (double)nz) - 0.55f;
                if (dlon > (float)SIM_PI) dlon -= 2.0f * (float)SIM_PI;
                if (dlon < -(float)SIM_PI) dlon += 2.0f * (float)SIM_PI;
                float r_spot = sqrtf(dlat * dlat + (dlon * 3.8f) * (dlon * 3.8f));
                if (r_spot < 1.15f) {
                    float sp = 1.0f - sim_smoothstepf(0.35f, 1.15f, r_spot);
                    float ring = 0.85f + 0.15f * sinf(r_spot * 12.0f + eddy * 3.0f);
                    r = sim_lerpf(r, 0.84f * ring, sp);
                    g = sim_lerpf(g, 0.28f * ring, sp);
                    b = sim_lerpf(b, 0.16f * ring, sp);
                }
                height_val = t;
                cloud_val = sim_smoothstepf(0.45f, 0.90f, t);
                break;
            }

            case SIM_SURF_GAS_SATURN: {
                float turb = sim_fbm3d(nx * 3.5f, ny * 5.0f, nz * 3.5f, 3, seed + 17U);
                float y_w = ny + turb * 0.032f;
                float band = 0.5f + 0.34f * sinf(y_w * 24.0f) + 0.16f * cosf(y_w * 9.0f);
                float polar = sim_smoothstepf(0.84f, 0.96f, lat);
                r = sim_lerpf(0.68f, 0.92f, band);
                g = sim_lerpf(0.60f, 0.84f, band);
                b = sim_lerpf(0.38f, 0.62f, band);
                r = sim_lerpf(r, 0.45f, polar * 0.5f);
                g = sim_lerpf(g, 0.52f, polar * 0.5f);
                b = sim_lerpf(b, 0.56f, polar * 0.5f);
                height_val = band;
                cloud_val = sim_smoothstepf(0.55f, 0.92f, band);
                break;
            }

            case SIM_SURF_ICE_URANUS: {
                float band = 0.5f + 0.28f * sinf(ny * 8.0f) + 0.12f * sim_fbm3d(nx * 4.0f, ny * 6.0f, nz * 4.0f, 3, seed);
                r = sim_lerpf(0.40f, 0.62f, band);
                g = sim_lerpf(0.74f, 0.90f, band);
                b = sim_lerpf(0.80f, 0.95f, band);
                height_val = band;
                break;
            }

            case SIM_SURF_ICE_NEPTUNE: {
                float turb = sim_fbm3d(nx * 4.0f, ny * 6.0f, nz * 4.0f, 4, seed);
                float band = 0.5f + 0.30f * sinf((ny + turb * 0.05f) * 16.0f) + 0.18f * turb;
                r = sim_lerpf(0.11f, 0.28f, band);
                g = sim_lerpf(0.24f, 0.52f, band);
                b = sim_lerpf(0.68f, 0.98f, band);
                float streak = sim_smoothstepf(0.45f, 0.78f, sim_fbm3d(nx * 6.0f, ny * 22.0f, nz * 6.0f, 3, seed + 89U));
                cloud_val = streak;
                height_val = band;
                break;
            }

            case SIM_SURF_VOLCANIC_IO: {
                float sulf = sim_fbm3d(nx * 3.8f, ny * 3.8f, nz * 3.8f, 5, seed);
                float flow = sim_ridged3d(nx * 8.0f, ny * 8.0f, nz * 8.0f, 3, seed + 53U);
                float rim = 0.0f;
                float cald = sim_craters3d(nx, ny, nz, 5.0f, seed + 97U, &rim);
                float t = sim_clampf(0.50f + 0.35f * sulf + 0.20f * flow, 0.0f, 1.0f);
                r = sim_lerpf(0.68f, 0.98f, t);
                g = sim_lerpf(0.50f, 0.88f, t);
                b = sim_lerpf(0.12f, 0.30f, t);
                if (cald < -0.32f) {
                    float hot = sim_smoothstepf(-0.32f, -0.58f, cald);
                    r = sim_lerpf(r, 0.14f, hot);
                    g = sim_lerpf(g, 0.10f, hot);
                    b = sim_lerpf(b, 0.07f, hot);
                    night_val = hot;
                }
                height_val = sim_clampf(0.50f + 0.25f * sulf + 0.38f * cald, 0.0f, 1.0f);
                break;
            }

            case SIM_SURF_ICE_EUROPA: {
                float base = sim_fbm3d(nx * 3.2f, ny * 3.2f, nz * 3.2f, 4, seed);
                float l1 = fabsf(sinf(nx * 11.0f + ny * 7.5f + base * 2.8f));
                float l2 = fabsf(sinf(nz * 13.0f - ny * 9.0f + base * 2.4f));
                float crack = 1.0f - sim_smoothstepf(0.02f, 0.10f, (l1 < l2) ? l1 : l2);
                r = sim_lerpf(0.76f + 0.12f * base, 0.48f, crack);
                g = sim_lerpf(0.81f + 0.10f * base, 0.32f, crack);
                b = sim_lerpf(0.86f + 0.08f * base, 0.22f, crack);
                spec = sim_lerpf(0.52f, 0.10f, crack);
                height_val = sim_clampf(0.62f - 0.38f * crack + 0.12f * base, 0.0f, 1.0f);
                break;
            }

            case SIM_SURF_ROCKY_CRATERED:
            default: {
                /* Photorealistic Moon / Mercury / Phobos: dark basalt maria + crisp multi-scale craters & rays */
                float maria  = sim_fbm3d(nx * 2.5f, ny * 2.5f, nz * 2.5f, 5, seed);
                float ridge  = sim_ridged3d(nx * 9.5f, ny * 9.5f, nz * 9.5f, 4, seed + 47U);
                float detail = sim_fbm3d(nx * 22.0f, ny * 22.0f, nz * 22.0f, 3, seed + 67U);
                float rim1 = 0.0f, rim2 = 0.0f, rim3 = 0.0f;
                float cr1 = sim_craters3d(nx, ny, nz, 4.5f,  seed + 101U, &rim1);
                float cr2 = sim_craters3d(nx, ny, nz, 12.5f, seed + 193U, &rim2) * 0.58f;
                float cr3 = sim_craters3d(nx, ny, nz, 28.0f, seed + 281U, &rim3) * 0.32f;
                float cr = cr1 + cr2 + cr3;
                float rims = rim1 * 0.52f + rim2 * 0.34f + rim3 * 0.20f;

                float mare_mask = sim_smoothstepf(-0.02f, -0.26f, maria);
                float albedo = sim_lerpf(0.56f, 0.21f, mare_mask)
                             + 0.12f * (ridge - 0.45f)
                             + 0.08f * detail
                             + 0.14f * cr
                             + 0.20f * rims;
                albedo = sim_clampf(albedo, 0.11f, 0.88f);

                float warm = (id == SIM_BODY_PHOBOS) ? 1.08f : ((id == SIM_BODY_MERCURY) ? 1.04f : 1.00f);
                float cool = (id == SIM_BODY_PHOBOS) ? 0.85f : ((id == SIM_BODY_MERCURY) ? 0.94f : 1.02f);
                r = sim_clampf(albedo * warm, 0.0f, 1.0f);
                g = sim_clampf(albedo, 0.0f, 1.0f);
                b = sim_clampf(albedo * cool, 0.0f, 1.0f);

                height_val = sim_clampf(0.52f + 0.16f * maria + 0.16f * (ridge - 0.4f) + 0.44f * cr + 0.03f * detail, 0.0f, 1.0f);
                spec = 0.02f;
                break;
            }
            }

            size_t idx = (size_t)y * (size_t)width + (size_t)x;
            hbuf[idx] = height_val;

            size_t off = idx * 4U;
            out->albedo_spec[off + 0] = sim_f2u8(r);
            out->albedo_spec[off + 1] = sim_f2u8(g);
            out->albedo_spec[off + 2] = sim_f2u8(b);
            out->albedo_spec[off + 3] = sim_f2u8(spec);

            /* RG filled below with pre-baked latitude-corrected Sobel tangent-space normal! */
            out->detail_aux[off + 0] = 128U;
            out->detail_aux[off + 1] = 128U;
            out->detail_aux[off + 2] = sim_f2u8(cloud_val);
            out->detail_aux[off + 3] = sim_f2u8(night_val);
        }
    }

    /* Pre-bake clean float32 Sobel tangent-space normal map into detail_aux.rg!
     * Saves 2 texture taps/pixel in planet.frag AND eliminates 8-bit height stair-stepping! */
    bool bake_normals = (surf != SIM_SURF_STAR);
    if (bake_normals) {
        /* Scale normal gain gently by map resolution so 2048x1024 and 512x256 have matching relief */
        float res_scale = (float)width / 1024.0f;
        float base_gain = (surf == SIM_SURF_ROCKY_CRATERED || surf == SIM_SURF_MARS_LIKE) ? 2.45f
                        : ((surf == SIM_SURF_EARTH_LIKE || surf == SIM_SURF_VOLCANIC_IO || surf == SIM_SURF_ICE_EUROPA) ? 2.05f : 0.45f);
        float gain = base_gain * res_scale;

        for (uint32_t y = 0; y < height; ++y) {
            uint32_t ym = (y > 0) ? (y - 1U) : 0U;
            uint32_t yp = (y + 1U < height) ? (y + 1U) : (height - 1U);
            double theta = (((double)y + 0.5) / (double)height) * SIM_PI;
            float sin_t = (float)sin(theta);
            /* Gently damp horizontal gradient right at the poles to prevent pinch artifacts */
            float pole_atten = sim_smoothstepf(0.06f, 0.24f, sin_t);
            float inv_sin = (sin_t > 0.18f) ? (1.0f / sin_t) : (1.0f / 0.18f);
            /* Equirectangular pixel aspect: dPhi = 2*pi/W, dTheta = pi/H (exact 1:1 when W=2H) */
            float gx_scale = gain * 0.25f * inv_sin * pole_atten;
            float gy_scale = gain * 0.25f;

            const float *r_m = hbuf + (size_t)ym * width;
            const float *r_c = hbuf + (size_t)y  * width;
            const float *r_p = hbuf + (size_t)yp * width;

            for (uint32_t x = 0; x < width; ++x) {
                uint32_t xm = (x > 0) ? (x - 1U) : (width - 1U);
                uint32_t xp = (x + 1U < width) ? (x + 1U) : 0U;

                float gx = (r_m[xp] + 2.0f * r_c[xp] + r_p[xp]) - (r_m[xm] + 2.0f * r_c[xm] + r_p[xm]);
                float gy = (r_p[xm] + 2.0f * r_p[x ] + r_p[xp]) - (r_m[xm] + 2.0f * r_m[x ] + r_m[xp]);

                float dx = sim_clampf(gx * gx_scale, -1.0f, 1.0f);
                float dy = sim_clampf(gy * gy_scale, -1.0f, 1.0f);

                size_t off = ((size_t)y * (size_t)width + (size_t)x) * 4U;
                out->detail_aux[off + 0] = sim_f2u8(dx * 0.5f + 0.5f);
                out->detail_aux[off + 1] = sim_f2u8(dy * 0.5f + 0.5f);
            }
        }
    }

    free(hbuf);
    free(sin_phi);
    free(cos_phi);
    return true;
}

/* ============================================================================
 * Shared Textured Unit-Sphere Builder (Used for LOD0 64x32, LOD1 32x16, LOD2 16x8)
 * ============================================================================ */

static inline bool sim_mesh_build_uv_sphere(SimTexMesh *out_mesh, uint32_t stacks, uint32_t slices) {
    uint32_t vert_count = (stacks + 1) * (slices + 1);
    uint32_t idx_count = stacks * slices * 6;
    out_mesh->vertices = (SimTexVertex *)calloc(vert_count, sizeof(SimTexVertex));
    out_mesh->indices = (uint32_t *)calloc(idx_count, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_tex_mesh_free(out_mesh);
        return false;
    }

    uint32_t v = 0;
    for (uint32_t iy = 0; iy <= stacks; ++iy) {
        double v_coord = (double)iy / (double)stacks;
        double theta = SIM_PI * v_coord;
        double st = sin(theta);
        double ct = cos(theta);
        for (uint32_t ix = 0; ix <= slices; ++ix) {
            double u_coord = (double)ix / (double)slices;
            double phi = 2.0 * SIM_PI * u_coord;
            double nx = st * sin(phi);
            double ny = ct;
            double nz = st * cos(phi);

            SimTexVertex *sv = &out_mesh->vertices[v++];
            sv->pos[0] = (float)nx;
            sv->pos[1] = (float)ny;
            sv->pos[2] = (float)nz;
            sv->normal[0] = (float)nx;
            sv->normal[1] = (float)ny;
            sv->normal[2] = (float)nz;
            sv->uv[0] = (float)u_coord;
            sv->uv[1] = (float)v_coord;
        }
    }

    uint32_t idx = 0;
    for (uint32_t iy = 0; iy < stacks; ++iy) {
        for (uint32_t ix = 0; ix < slices; ++ix) {
            uint32_t v00 = iy * (slices + 1) + ix;
            uint32_t v10 = (iy + 1) * (slices + 1) + ix;
            uint32_t v01 = v00 + 1;
            uint32_t v11 = v10 + 1;

            out_mesh->indices[idx++] = v00;
            out_mesh->indices[idx++] = v10;
            out_mesh->indices[idx++] = v11;

            out_mesh->indices[idx++] = v00;
            out_mesh->indices[idx++] = v11;
            out_mesh->indices[idx++] = v01;
        }
    }

    out_mesh->vertex_count = v;
    out_mesh->index_count = idx;
    return true;
}

#endif /* SIM_GFX_PROC_H */
