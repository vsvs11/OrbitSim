#ifndef SIM_HUD_GPU_H
#define SIM_HUD_GPU_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_vessel.h"
#include "sim_i18n.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SIM_FONT_ATLAS_W    512U
#define SIM_FONT_ATLAS_H    512U
#define SIM_FONT_COLS       16U
#define SIM_FONT_ROWS       16U
#define SIM_FONT_CELL_PX    32U
#define SIM_FONT_CYR_BASE   128  /* Slots 128..159: А..Я, 160: Ё, 161: Δ, 162: °, 163: № */

#define SIM_NAVBALL_TEX_W   512U
#define SIM_NAVBALL_TEX_H   256U
#define SIM_HUD_GPU_MAX_VERTS 16384U

/* Icon glyph slots in atlas (indices 96..107, cell = slot) */
typedef enum {
    SIM_HUD_ICON_PROGRADE   = 96,
    SIM_HUD_ICON_RETROGRADE = 97,
    SIM_HUD_ICON_NORMAL     = 98,
    SIM_HUD_ICON_ANTINORMAL = 99,
    SIM_HUD_ICON_RADIAL_OUT = 100,
    SIM_HUD_ICON_RADIAL_IN  = 101,
    SIM_HUD_ICON_TARGET     = 102,
    SIM_HUD_ICON_ANTITARGET = 103
} SimHudIconSlot;

/* ============================================================================
 * GPU Structs (all push constants strictly <= 128B for Vulkan 1.2 / V3D)
 * ============================================================================ */

/* 32 bytes: unified 2D HUD vertex (uv.x < 0 => flat/gradient UI shape, uv.x >= 0 => SDF atlas) */
typedef struct {
    float pos[2];
    float uv[2];
    float color[4];
} SimHudGpuVertex;

/* 32 bytes: 2D GPU HUD push constant */
typedef struct {
    float screen_size[2]; /* width, height in px */
    float sdf_softness;   /* default ~0.07 */
    float shadow_alpha;   /* subtle dark text halo [0..1] */
    float pad[4];
} SimHudGpuPush;

/* 32 bytes: 3D NavBall sphere vertex */
typedef struct {
    float pos[3];
    float normal[3];
    float uv[2];
} SimNavBallVertex;

typedef struct {
    SimNavBallVertex *vertices;
    uint32_t vertex_count;
    uint32_t *indices;
    uint32_t index_count;
} SimNavBallMesh;

/* 96 bytes: 3D GPU NavBall push constant */
typedef struct {
    float rot_mat[16];    /* ENU -> NavBall camera rotation matrix */
    float ndc_rect[4];    /* xy = center NDC, zw = radius in NDC (rx, ry) */
    float shade_params[4];/* xyz = key light dir, w = bezel highlight */
} SimNavBallPush;

typedef struct {
    uint32_t width;
    uint32_t height;
    uint8_t *r8;          /* Single-channel R8_UNORM SDF atlas (512x256) */
} SimSdfFontAtlas;

typedef struct {
    uint32_t width;
    uint32_t height;
    uint8_t *rgba;        /* RGBA8 512x256 equirectangular NavBall texture */
} SimNavBallTex;

typedef struct {
    SimHudGpuVertex *verts;
    uint32_t count;
    uint32_t capacity;
    /* NavBall screen layout computed each frame so GPU 3D sphere & HUD bezel match 1:1 */
    float nav_cx_px;
    float nav_cy_px;
    float nav_rad_px;
} SimHudGpuBatch;

typedef struct {
    bool map_mode;
    bool show_help;
    bool shadows_on;
    bool bloom_on;
    bool has_target;
    bool mobile_layout;   /* Android/phone HUD: shifts 3D NavBall off to right side ("в сторонку") */
    Vec3d target_dir_w;   /* Unit direction toward target if has_target == true */
    double fps;
} SimHudUiState;

static inline void sim_sdf_font_free(SimSdfFontAtlas *f) {
    free(f->r8);
    memset(f, 0, sizeof(*f));
}

static inline void sim_navball_tex_free(SimNavBallTex *t) {
    free(t->rgba);
    memset(t, 0, sizeof(*t));
}

static inline void sim_navball_mesh_free(SimNavBallMesh *m) {
    free(m->vertices);
    free(m->indices);
    memset(m, 0, sizeof(*m));
}

/* ============================================================================
 * Pure-C Geometric SDF Font & HUD Icon Synthesizer (Zero External Dependencies)
 * ============================================================================ */

static inline float sim_sdf_seg(float px, float py, float ax, float ay, float bx, float by) {
    float pax = px - ax, pay = py - ay;
    float bax = bx - ax, bay = by - ay;
    float denom = bax * bax + bay * bay;
    float h = (denom > 1e-8f) ? sim_clampf((pax * bax + pay * bay) / denom, 0.0f, 1.0f) : 0.0f;
    float dx = pax - bax * h;
    float dy = pay - bay * h;
    return sqrtf(dx * dx + dy * dy);
}

static inline float sim_sdf_ring(float px, float py, float cx, float cy, float rad) {
    float dx = px - cx, dy = py - cy;
    return fabsf(sqrtf(dx * dx + dy * dy) - rad);
}

static inline float sim_sdf_ellipse_ring(float px, float py, float cx, float cy, float rx, float ry) {
    float ex = (px - cx) / rx;
    float ey = (py - cy) / ry;
    float r = sqrtf(ex * ex + ey * ey);
    return fabsf(r - 1.0f) * fminf(rx, ry);
}

static inline float sim_sdf_arc_box(float px, float py, float cx, float cy, float rx, float ry,
                                    float a_min, float a_max) {
    float ex = (px - cx) / rx;
    float ey = (py - cy) / ry;
    float ang = atan2f(ey, ex);
    /* Clamp angle to [a_min, a_max] */
    float best = ang;
    if (best < a_min) {
        if (best + 6.2831853f <= a_max) best += 6.2831853f;
        else best = (fabsf(best - a_min) < fabsf(best + 6.2831853f - a_max)) ? a_min : a_max;
    } else if (best > a_max) {
        if (best - 6.2831853f >= a_min) best -= 6.2831853f;
        else best = (fabsf(best - a_max) < fabsf(best - 6.2831853f - a_min)) ? a_max : a_min;
    }
    float qx = cx + rx * cosf(best);
    float qy = cy + ry * sinf(best);
    float dx = px - qx, dy = py - qy;
    return sqrtf(dx * dx + dy * dy);
}

/* Evaluates unsigned stroke centerline distance for ASCII 32..126 and HUD icons 96..103 */
static inline float sim_glyph_centerline_dist(int slot, float x, float y) {
    float d = 10.0f;
    #define SEG(x0,y0,x1,y1) do { float dd__ = sim_sdf_seg(x,y,(x0),(y0),(x1),(y1)); if (dd__ < d) d = dd__; } while(0)
    #define DOT(cx,cy)       do { float dd__ = sim_sdf_seg(x,y,(cx),(cy),(cx),(cy)); if (dd__ < d) d = dd__; } while(0)
    #define ARC(cx,cy,rx,ry,a0,a1) do { float dd__ = sim_sdf_arc_box(x,y,(cx),(cy),(rx),(ry),(a0),(a1)); if (dd__ < d) d = dd__; } while(0)

    /* Cyrillic uppercase А..Я (128..159), Ё (160), Δ (161), ° (162), № (163) */
    if (slot >= SIM_FONT_CYR_BASE) {
        const float L = 0.22f, R = 0.78f, MX = 0.50f;
        const float T = 0.17f, B = 0.83f, MY = 0.50f;
        int c = slot - SIM_FONT_CYR_BASE;
        switch (c) {
        case 0:  /* А */ SEG(L, B, MX, T); SEG(MX, T, R, B); SEG(0.32f, 0.62f, 0.68f, 0.62f); break;
        case 1:  /* Б */ SEG(L, T, L, B); SEG(L, T, R, T); SEG(L, 0.48f, 0.58f, 0.48f); SEG(L, B, 0.58f, B);
                         ARC(0.58f, 0.655f, 0.20f, 0.175f, -1.57f, 1.57f); break;
        case 2:  /* В */ SEG(L, T, L, B); SEG(L, T, 0.56f, T); SEG(L, 0.49f, 0.58f, 0.49f); SEG(L, B, 0.58f, B);
                         ARC(0.56f, 0.33f, 0.19f, 0.16f, -1.57f, 1.57f);
                         ARC(0.58f, 0.66f, 0.20f, 0.17f, -1.57f, 1.57f); break;
        case 3:  /* Г */ SEG(L, T, L, B); SEG(L, T, R, T); break;
        case 4:  /* Д */ SEG(0.28f, 0.74f, 0.38f, T); SEG(0.38f, T, 0.70f, T); SEG(0.70f, T, 0.70f, 0.74f);
                         SEG(0.18f, 0.74f, 0.82f, 0.74f); SEG(0.18f, 0.74f, 0.18f, 0.86f); SEG(0.82f, 0.74f, 0.82f, 0.86f); break;
        case 5:  /* Е */ SEG(L, T, L, B); SEG(L, T, R, T); SEG(L, MY, 0.68f, MY); SEG(L, B, R, B); break;
        case 6:  /* Ж */ SEG(MX, T, MX, B); SEG(0.17f, T, MX, MY); SEG(0.83f, T, MX, MY);
                         SEG(0.17f, B, MX, MY); SEG(0.83f, B, MX, MY); break;
        case 7:  /* З */ ARC(MX, 0.33f, 0.25f, 0.16f, -2.65f, 1.57f);
                         ARC(MX, 0.66f, 0.26f, 0.17f, -1.57f, 2.65f); break;
        case 8:  /* И */ SEG(L, T, L, B); SEG(L, B, R, T); SEG(R, T, R, B); break;
        case 9:  /* Й */ SEG(L, 0.25f, L, B); SEG(L, B, R, 0.25f); SEG(R, 0.25f, R, B);
                         ARC(MX, 0.10f, 0.14f, 0.08f, 0.2f, 2.94f); break;
        case 10: /* К */ SEG(L, T, L, B); SEG(R, T, L, 0.54f); SEG(0.42f, 0.45f, R, B); break;
        case 11: /* Л */ SEG(0.22f, B, 0.36f, T); SEG(0.36f, T, R, T); SEG(R, T, R, B); break;
        case 12: /* М */ SEG(0.18f, B, 0.18f, T); SEG(0.18f, T, MX, 0.58f);
                         SEG(MX, 0.58f, 0.82f, T); SEG(0.82f, T, 0.82f, B); break;
        case 13: /* Н */ SEG(L, T, L, B); SEG(R, T, R, B); SEG(L, MY, R, MY); break;
        case 14: /* О */ d = sim_sdf_ellipse_ring(x, y, MX, MY, 0.27f, 0.33f); break;
        case 15: /* П */ SEG(L, B, L, T); SEG(L, T, R, T); SEG(R, T, R, B); break;
        case 16: /* Р */ SEG(L, T, L, B); SEG(L, T, 0.56f, T); SEG(L, 0.52f, 0.56f, 0.52f);
                         ARC(0.56f, 0.345f, 0.20f, 0.175f, -1.57f, 1.57f); break;
        case 17: /* С */ ARC(MX + 0.03f, MY, 0.27f, 0.33f, 0.55f, 5.73f); break;
        case 18: /* Т */ SEG(0.18f, T, 0.82f, T); SEG(MX, T, MX, B); break;
        case 19: /* У */ SEG(L, T, MX, 0.56f); SEG(R, T, 0.34f, B); break;
        case 20: /* Ф */ SEG(MX, 0.14f, MX, 0.86f);
                         d = fminf(d, sim_sdf_ellipse_ring(x, y, MX, 0.48f, 0.30f, 0.21f)); break;
        case 21: /* Х */ SEG(L, T, R, B); SEG(R, T, L, B); break;
        case 22: /* Ц */ SEG(L, T, L, 0.76f); SEG(L, 0.76f, 0.82f, 0.76f);
                         SEG(0.72f, T, 0.72f, 0.76f); SEG(0.82f, 0.76f, 0.82f, 0.88f); break;
        case 23: /* Ч */ SEG(L, T, L, 0.48f); SEG(L, 0.48f, R, 0.48f); SEG(R, T, R, B); break;
        case 24: /* Ш */ SEG(0.18f, T, 0.18f, B); SEG(MX, T, MX, B); SEG(0.82f, T, 0.82f, B);
                         SEG(0.18f, B, 0.82f, B); break;
        case 25: /* Щ */ SEG(0.16f, T, 0.16f, 0.76f); SEG(0.46f, T, 0.46f, 0.76f); SEG(0.76f, T, 0.76f, 0.76f);
                         SEG(0.16f, 0.76f, 0.85f, 0.76f); SEG(0.85f, 0.76f, 0.85f, 0.88f); break;
        case 26: /* Ъ */ SEG(0.16f, T, 0.34f, T); SEG(0.34f, T, 0.34f, B);
                         SEG(0.34f, 0.48f, 0.60f, 0.48f); SEG(0.34f, B, 0.60f, B);
                         ARC(0.60f, 0.655f, 0.18f, 0.175f, -1.57f, 1.57f); break;
        case 27: /* Ы */ SEG(0.18f, T, 0.18f, B); SEG(0.18f, 0.48f, 0.42f, 0.48f); SEG(0.18f, B, 0.42f, B);
                         ARC(0.42f, 0.655f, 0.16f, 0.175f, -1.57f, 1.57f);
                         SEG(0.80f, T, 0.80f, B); break;
        case 28: /* Ь */ SEG(0.26f, T, 0.26f, B); SEG(0.26f, 0.48f, 0.56f, 0.48f); SEG(0.26f, B, 0.56f, B);
                         ARC(0.56f, 0.655f, 0.19f, 0.175f, -1.57f, 1.57f); break;
        case 29: /* Э */ ARC(MX - 0.03f, MY, 0.26f, 0.33f, -2.55f, 2.55f); SEG(0.36f, MY, 0.74f, MY); break;
        case 30: /* Ю */ SEG(0.18f, T, 0.18f, B); SEG(0.18f, MY, 0.36f, MY);
                         d = fminf(d, sim_sdf_ellipse_ring(x, y, 0.60f, MY, 0.22f, 0.31f)); break;
        case 31: /* Я */ SEG(R, T, R, B); SEG(R, T, 0.44f, T); SEG(R, 0.52f, 0.44f, 0.52f);
                         ARC(0.44f, 0.345f, 0.20f, 0.175f, 1.57f, 4.71f);
                         SEG(0.48f, 0.52f, L, B); break;
        case 32: /* Ё */ SEG(L, 0.25f, L, B); SEG(L, 0.25f, R, 0.25f); SEG(L, 0.54f, 0.68f, 0.54f);
                         SEG(L, B, R, B); DOT(0.36f, 0.12f); DOT(0.64f, 0.12f); break;
        case 33: /* Δ */ SEG(L, B, MX, T); SEG(MX, T, R, B); SEG(L, B, R, B); break;
        case 34: /* ° */ d = sim_sdf_ring(x, y, MX, 0.28f, 0.11f); break;
        case 35: /* № */ SEG(0.16f, B, 0.16f, T); SEG(0.16f, T, 0.50f, B); SEG(0.50f, B, 0.50f, T);
                         d = fminf(d, sim_sdf_ring(x, y, 0.72f, 0.36f, 0.12f));
                         SEG(0.60f, 0.60f, 0.84f, 0.60f); break;
        default: return 10.0f;
        }
        return d;
    }

    /* Vector HUD Icons (slots 96..103) */
    if (slot >= 96) {
        switch (slot) {
        case SIM_HUD_ICON_PROGRADE:
            d = sim_sdf_ring(x, y, 0.50f, 0.50f, 0.22f);
            SEG(0.10f, 0.50f, 0.28f, 0.50f);
            SEG(0.72f, 0.50f, 0.90f, 0.50f);
            SEG(0.50f, 0.10f, 0.50f, 0.28f);
            DOT(0.50f, 0.50f);
            return d;
        case SIM_HUD_ICON_RETROGRADE:
            d = sim_sdf_ring(x, y, 0.50f, 0.50f, 0.22f);
            SEG(0.35f, 0.35f, 0.65f, 0.65f);
            SEG(0.65f, 0.35f, 0.35f, 0.65f);
            SEG(0.50f, 0.72f, 0.50f, 0.90f);
            SEG(0.16f, 0.26f, 0.31f, 0.38f);
            SEG(0.84f, 0.26f, 0.69f, 0.38f);
            return d;
        case SIM_HUD_ICON_NORMAL:
            SEG(0.50f, 0.16f, 0.84f, 0.78f);
            SEG(0.84f, 0.78f, 0.16f, 0.78f);
            SEG(0.16f, 0.78f, 0.50f, 0.16f);
            DOT(0.50f, 0.56f);
            return d;
        case SIM_HUD_ICON_ANTINORMAL:
            SEG(0.50f, 0.84f, 0.84f, 0.22f);
            SEG(0.84f, 0.22f, 0.16f, 0.22f);
            SEG(0.16f, 0.22f, 0.50f, 0.84f);
            SEG(0.32f, 0.08f, 0.42f, 0.22f);
            SEG(0.68f, 0.08f, 0.58f, 0.22f);
            return d;
        case SIM_HUD_ICON_RADIAL_OUT:
            d = sim_sdf_ring(x, y, 0.50f, 0.50f, 0.22f);
            SEG(0.50f, 0.08f, 0.50f, 0.28f);
            SEG(0.50f, 0.72f, 0.50f, 0.92f);
            SEG(0.08f, 0.50f, 0.28f, 0.50f);
            SEG(0.72f, 0.50f, 0.92f, 0.50f);
            return d;
        case SIM_HUD_ICON_RADIAL_IN:
            d = sim_sdf_ring(x, y, 0.50f, 0.50f, 0.28f);
            SEG(0.28f, 0.28f, 0.44f, 0.44f);
            SEG(0.72f, 0.28f, 0.56f, 0.44f);
            SEG(0.28f, 0.72f, 0.44f, 0.56f);
            SEG(0.72f, 0.72f, 0.56f, 0.56f);
            return d;
        case SIM_HUD_ICON_TARGET:
            d = sim_sdf_ring(x, y, 0.50f, 0.50f, 0.26f);
            DOT(0.50f, 0.50f);
            return d;
        case SIM_HUD_ICON_ANTITARGET:
            SEG(0.22f, 0.22f, 0.78f, 0.78f);
            SEG(0.78f, 0.22f, 0.22f, 0.78f);
            SEG(0.50f, 0.14f, 0.50f, 0.86f);
            return d;
        default:
            return 10.0f;
        }
    }

    int ch = slot + 32;
    if (ch >= 'a' && ch <= 'z') ch = ch - 'a' + 'A';

    /* Clean aerospace geometric sans-serif proportions: x in [0.22..0.78], y in [0.16..0.84] */
    const float L = 0.23f, R = 0.77f, MX = 0.50f;
    const float T = 0.17f, B = 0.83f, MY = 0.50f;

    switch (ch) {
    case ' ': return 10.0f;
    case '0':
        d = sim_sdf_ellipse_ring(x, y, MX, MY, 0.26f, 0.33f);
        SEG(0.34f, 0.68f, 0.66f, 0.32f);
        break;
    case '1':
        SEG(0.34f, 0.30f, MX, T);
        SEG(MX, T, MX, B);
        SEG(0.32f, B, 0.68f, B);
        break;
    case '2':
        ARC(MX, 0.34f, 0.25f, 0.17f, -3.14159f, 0.35f);
        SEG(0.73f, 0.40f, L, B);
        SEG(L, B, R, B);
        break;
    case '3':
        ARC(MX, 0.33f, 0.25f, 0.16f, -2.65f, 1.57f);
        ARC(MX, 0.66f, 0.26f, 0.17f, -1.57f, 2.65f);
        break;
    case '4':
        SEG(0.64f, B, 0.64f, T);
        SEG(0.64f, T, L, 0.62f);
        SEG(L, 0.62f, R, 0.62f);
        break;
    case '5':
        SEG(R, T, 0.26f, T);
        SEG(0.26f, T, 0.24f, 0.47f);
        SEG(0.24f, 0.47f, MX, 0.47f);
        ARC(MX, 0.65f, 0.26f, 0.18f, -1.57f, 2.55f);
        break;
    case '6':
        ARC(MX, 0.34f, 0.25f, 0.17f, -3.14159f, -0.45f);
        SEG(0.25f, 0.34f, 0.25f, 0.65f);
        d = fminf(d, sim_sdf_ellipse_ring(x, y, MX, 0.65f, 0.25f, 0.18f));
        break;
    case '7':
        SEG(L, T, R, T);
        SEG(R, T, 0.38f, B);
        break;
    case '8':
        d = fminf(sim_sdf_ellipse_ring(x, y, MX, 0.33f, 0.22f, 0.16f),
                  sim_sdf_ellipse_ring(x, y, MX, 0.66f, 0.25f, 0.17f));
        break;
    case '9':
        d = sim_sdf_ellipse_ring(x, y, MX, 0.35f, 0.25f, 0.18f);
        SEG(0.75f, 0.35f, 0.75f, 0.66f);
        ARC(MX, 0.66f, 0.25f, 0.17f, 0.0f, 2.65f);
        break;

    case 'A':
        SEG(L, B, MX, T); SEG(MX, T, R, B); SEG(0.32f, 0.62f, 0.68f, 0.62f);
        break;
    case 'B':
        SEG(L, T, L, B); SEG(L, T, 0.56f, T); SEG(L, 0.49f, 0.58f, 0.49f); SEG(L, B, 0.58f, B);
        ARC(0.56f, 0.33f, 0.19f, 0.16f, -1.57f, 1.57f);
        ARC(0.58f, 0.66f, 0.20f, 0.17f, -1.57f, 1.57f);
        break;
    case 'C':
        ARC(MX + 0.03f, MY, 0.27f, 0.33f, 0.55f, 5.73f);
        break;
    case 'D':
        SEG(L, T, L, B); SEG(L, T, 0.48f, T); SEG(L, B, 0.48f, B);
        ARC(0.48f, MY, 0.28f, 0.33f, -1.57f, 1.57f);
        break;
    case 'E':
        SEG(L, T, L, B); SEG(L, T, R, T); SEG(L, MY, 0.68f, MY); SEG(L, B, R, B);
        break;
    case 'F':
        SEG(L, T, L, B); SEG(L, T, R, T); SEG(L, MY, 0.66f, MY);
        break;
    case 'G':
        ARC(MX + 0.02f, MY, 0.27f, 0.33f, 0.10f, 5.65f);
        SEG(MX + 0.02f, 0.53f, 0.79f, 0.53f);
        SEG(0.79f, 0.53f, 0.79f, 0.80f);
        break;
    case 'H':
        SEG(L, T, L, B); SEG(R, T, R, B); SEG(L, MY, R, MY);
        break;
    case 'I':
        SEG(MX, T, MX, B); SEG(0.36f, T, 0.64f, T); SEG(0.36f, B, 0.64f, B);
        break;
    case 'J':
        SEG(0.34f, T, 0.72f, T); SEG(0.66f, T, 0.66f, 0.66f);
        ARC(0.46f, 0.66f, 0.20f, 0.17f, 0.0f, 2.75f);
        break;
    case 'K':
        SEG(L, T, L, B); SEG(R, T, L, 0.54f); SEG(0.42f, 0.45f, R, B);
        break;
    case 'L':
        SEG(L, T, L, B); SEG(L, B, R, B);
        break;
    case 'M':
        SEG(0.19f, B, 0.19f, T); SEG(0.19f, T, MX, 0.58f);
        SEG(MX, 0.58f, 0.81f, T); SEG(0.81f, T, 0.81f, B);
        break;
    case 'N':
        SEG(L, B, L, T); SEG(L, T, R, B); SEG(R, B, R, T);
        break;
    case 'O':
        d = sim_sdf_ellipse_ring(x, y, MX, MY, 0.27f, 0.33f);
        break;
    case 'P':
        SEG(L, T, L, B); SEG(L, T, 0.56f, T); SEG(L, 0.52f, 0.56f, 0.52f);
        ARC(0.56f, 0.345f, 0.20f, 0.175f, -1.57f, 1.57f);
        break;
    case 'Q':
        d = sim_sdf_ellipse_ring(x, y, MX, MY, 0.27f, 0.33f);
        SEG(0.56f, 0.66f, 0.80f, 0.86f);
        break;
    case 'R':
        SEG(L, T, L, B); SEG(L, T, 0.56f, T); SEG(L, 0.51f, 0.56f, 0.51f);
        ARC(0.56f, 0.34f, 0.20f, 0.17f, -1.57f, 1.57f);
        SEG(0.52f, 0.51f, R, B);
        break;
    case 'S':
        ARC(MX, 0.33f, 0.24f, 0.16f, 1.57f, 5.75f);
        ARC(MX, 0.66f, 0.25f, 0.17f, -1.57f, 2.65f);
        break;
    case 'T':
        SEG(0.20f, T, 0.80f, T); SEG(MX, T, MX, B);
        break;
    case 'U':
        SEG(L, T, L, 0.62f); SEG(R, T, R, 0.62f);
        ARC(MX, 0.62f, 0.27f, 0.21f, 0.0f, 3.14159f);
        break;
    case 'V':
        SEG(L, T, MX, B); SEG(MX, B, R, T);
        break;
    case 'W':
        SEG(0.16f, T, 0.30f, B); SEG(0.30f, B, MX, 0.42f);
        SEG(MX, 0.42f, 0.70f, B); SEG(0.70f, B, 0.84f, T);
        break;
    case 'X':
        SEG(L, T, R, B); SEG(R, T, L, B);
        break;
    case 'Y':
        SEG(L, T, MX, 0.52f); SEG(R, T, MX, 0.52f); SEG(MX, 0.52f, MX, B);
        break;
    case 'Z':
        SEG(L, T, R, T); SEG(R, T, L, B); SEG(L, B, R, B);
        break;

    case '.': DOT(MX, 0.80f); break;
    case ',': SEG(0.52f, 0.78f, 0.44f, 0.90f); break;
    case ':': DOT(MX, 0.36f); DOT(MX, 0.72f); break;
    case ';': DOT(MX, 0.36f); SEG(0.52f, 0.74f, 0.44f, 0.88f); break;
    case '-': SEG(0.26f, MY, 0.74f, MY); break;
    case '_': SEG(0.20f, 0.86f, 0.80f, 0.86f); break;
    case '+': SEG(0.26f, MY, 0.74f, MY); SEG(MX, 0.26f, MX, 0.74f); break;
    case '=': SEG(0.26f, 0.40f, 0.74f, 0.40f); SEG(0.26f, 0.60f, 0.74f, 0.60f); break;
    case '/': SEG(0.30f, B, 0.70f, T); break;
    case '%':
        SEG(0.28f, B, 0.72f, T);
        d = fminf(d, sim_sdf_ring(x, y, 0.32f, 0.30f, 0.09f));
        d = fminf(d, sim_sdf_ring(x, y, 0.68f, 0.70f, 0.09f));
        break;
    case '|': SEG(MX, 0.12f, MX, 0.88f); break;
    case '[': SEG(0.62f, T, 0.38f, T); SEG(0.38f, T, 0.38f, B); SEG(0.38f, B, 0.62f, B); break;
    case ']': SEG(0.38f, T, 0.62f, T); SEG(0.62f, T, 0.62f, B); SEG(0.62f, B, 0.38f, B); break;
    case '(': ARC(0.64f, MY, 0.26f, 0.36f, 1.95f, 4.33f); break;
    case ')': ARC(0.36f, MY, 0.26f, 0.36f, -1.19f, 1.19f); break;
    case '!': SEG(MX, T, MX, 0.62f); DOT(MX, 0.80f); break;
    case '?':
        ARC(MX, 0.31f, 0.22f, 0.15f, -2.90f, 1.57f);
        SEG(MX, 0.46f, MX, 0.62f); DOT(MX, 0.80f);
        break;
    case '<': SEG(0.70f, 0.24f, 0.28f, MY); SEG(0.28f, MY, 0.70f, 0.76f); break;
    case '>': SEG(0.30f, 0.24f, 0.72f, MY); SEG(0.72f, MY, 0.30f, 0.76f); break;
    case '^': SEG(0.26f, 0.48f, MX, 0.20f); SEG(MX, 0.20f, 0.74f, 0.48f); break;
    case '*':
        SEG(MX, 0.26f, MX, 0.74f);
        SEG(0.28f, 0.36f, 0.72f, 0.64f);
        SEG(0.72f, 0.36f, 0.28f, 0.64f);
        break;
    case '\'': SEG(MX, 0.16f, MX, 0.34f); break;
    case '"':  SEG(0.40f, 0.16f, 0.40f, 0.34f); SEG(0.60f, 0.16f, 0.60f, 0.34f); break;
    default:
        d = sim_sdf_ring(x, y, MX, 0.30f, 0.10f); /* degree-like fallback */
        break;
    }

    #undef SEG
    #undef DOT
    #undef ARC
    return d;
}

/* Generates 512x256 R8_UNORM SDF atlas containing ASCII 32..126 + 8 HUD NavBall icons */
static inline bool sim_sdf_font_generate(SimSdfFontAtlas *out) {
    memset(out, 0, sizeof(*out));
    out->width  = SIM_FONT_ATLAS_W;
    out->height = SIM_FONT_ATLAS_H;
    out->r8 = (uint8_t *)calloc((size_t)out->width * (size_t)out->height, 1);
    if (!out->r8) return false;

    const float stroke_r = 0.056f;
    const float spread   = 0.18f;
    const float inv_c    = 1.0f / (float)SIM_FONT_CELL_PX;

    for (int slot = 0; slot < 164; ++slot) {
        if (slot == 95 || (slot >= 104 && slot < SIM_FONT_CYR_BASE)) continue;
        uint32_t col = (uint32_t)slot % SIM_FONT_COLS;
        uint32_t row = (uint32_t)slot / SIM_FONT_COLS;
        uint32_t ox = col * SIM_FONT_CELL_PX;
        uint32_t oy = row * SIM_FONT_CELL_PX;
        float r_use = (slot >= 96 && slot < 104) ? 0.044f : stroke_r;

        for (uint32_t py = 0; py < SIM_FONT_CELL_PX; ++py) {
            float ny = ((float)py + 0.5f) * inv_c;
            for (uint32_t px = 0; px < SIM_FONT_CELL_PX; ++px) {
                float nx = ((float)px + 0.5f) * inv_c;
                float dist = sim_glyph_centerline_dist(slot, nx, ny) - r_use;
                float sdf = sim_clampf(0.5f - dist / spread, 0.0f, 1.0f);
                out->r8[(size_t)(oy + py) * out->width + (ox + px)] = sim_f2u8(sdf);
            }
        }
    }
    return true;
}

/* ============================================================================
 * High-Resolution 3D GPU NavBall Texture (512x256 RGBA8) + Sphere Mesh
 * ============================================================================ */

static inline void sim_navball_stamp_label(uint8_t *rgba, uint32_t w, uint32_t h,
                                           const SimSdfFontAtlas *font,
                                           float u_center, float v_center,
                                           float char_w_px, float char_h_px,
                                           float cr, float cg, float cb,
                                           const char *text) {
    size_t len = strlen(text);
    if (len == 0) return;
    float total_w = (float)len * char_w_px * 0.78f;
    float x0 = u_center * (float)w - total_w * 0.5f;
    float y0 = v_center * (float)h - char_h_px * 0.5f;

    for (size_t k = 0; k < len; ++k) {
        int ch = (int)(unsigned char)text[k];
        if (ch < 32 || ch > 126) continue;
        int slot = ch - 32;
        uint32_t f_ox = ((uint32_t)slot % SIM_FONT_COLS) * SIM_FONT_CELL_PX;
        uint32_t f_oy = ((uint32_t)slot / SIM_FONT_COLS) * SIM_FONT_CELL_PX;
        float cx0 = x0 + (float)k * char_w_px * 0.78f;

        int iy0 = (int)floorf(y0), iy1 = (int)ceilf(y0 + char_h_px);
        int ix0 = (int)floorf(cx0), ix1 = (int)ceilf(cx0 + char_w_px);
        for (int py = iy0; py <= iy1; ++py) {
            if (py < 0 || py >= (int)h) continue;
            float fv = ((float)py + 0.5f - y0) / char_h_px;
            if (fv < 0.0f || fv >= 1.0f) continue;
            uint32_t fy = f_oy + (uint32_t)(fv * (float)(SIM_FONT_CELL_PX - 1));
            for (int px = ix0; px <= ix1; ++px) {
                float fu = ((float)px + 0.5f - cx0) / char_w_px;
                if (fu < 0.0f || fu >= 1.0f) continue;
                uint32_t fx = f_ox + (uint32_t)(fu * (float)(SIM_FONT_CELL_PX - 1));
                float sdf = (float)font->r8[(size_t)fy * font->width + fx] * (1.0f / 255.0f);
                float alpha = sim_smoothstepf(0.42f, 0.58f, sdf);
                if (alpha <= 0.01f) continue;

                int wx = px % (int)w;
                if (wx < 0) wx += (int)w;
                size_t o = ((size_t)py * w + (size_t)wx) * 4;
                float dr = (float)rgba[o + 0] * (1.0f / 255.0f);
                float dg = (float)rgba[o + 1] * (1.0f / 255.0f);
                float db = (float)rgba[o + 2] * (1.0f / 255.0f);
                rgba[o + 0] = sim_f2u8(sim_lerpf(dr, cr, alpha));
                rgba[o + 1] = sim_f2u8(sim_lerpf(dg, cg, alpha));
                rgba[o + 2] = sim_f2u8(sim_lerpf(db, cb, alpha));
            }
        }
    }
}

/* Equirectangular NavBall texture: +Y=Up(+90 deg), +Z=North(0 deg, u=0), +X=East(90 deg, u=0.25) */
static inline bool sim_navball_generate_texture(SimNavBallTex *out, const SimSdfFontAtlas *font) {
    memset(out, 0, sizeof(*out));
    const uint32_t w = SIM_NAVBALL_TEX_W;
    const uint32_t h = SIM_NAVBALL_TEX_H;
    out->rgba = (uint8_t *)malloc((size_t)w * (size_t)h * 4);
    if (!out->rgba) return false;
    out->width = w;
    out->height = h;

    for (uint32_t y = 0; y < h; ++y) {
        float v = ((float)y + 0.5f) / (float)h;
        float pitch_deg = 90.0f - v * 180.0f; /* +90 top (sky) .. -90 bottom (ground) */
        float abs_p = fabsf(pitch_deg);
        float cos_lat = fmaxf(cosf(pitch_deg * (float)SIM_DEG2RAD), 0.12f);

        for (uint32_t x = 0; x < w; ++x) {
            float u = ((float)x + 0.5f) / (float)w;
            float hdg_deg = u * 360.0f; /* 0=N, 90=E, 180=S, 270=W */

            /* Sky blue upper hemisphere vs warm terracotta ground hemisphere */
            float cr, cg, cb;
            if (pitch_deg >= 0.0f) {
                float t = sim_clampf(pitch_deg / 90.0f, 0.0f, 1.0f);
                cr = sim_lerpf(0.14f, 0.07f, t);
                cg = sim_lerpf(0.46f, 0.25f, t);
                cb = sim_lerpf(0.76f, 0.52f, t);
            } else {
                float t = sim_clampf(-pitch_deg / 90.0f, 0.0f, 1.0f);
                cr = sim_lerpf(0.58f, 0.34f, t);
                cg = sim_lerpf(0.32f, 0.17f, t);
                cb = sim_lerpf(0.14f, 0.08f, t);
            }

            /* Pitch rings every 15 deg (stronger at 0, 30, 60) */
            float p_mod15 = fabsf(fmodf(abs_p + 7.5f, 15.0f) - 7.5f);
            float p_mod30 = fabsf(fmodf(abs_p + 15.0f, 30.0f) - 15.0f);
            float line_w = (p_mod30 < 2.0f) ? 0.72f : 0.48f;
            float ring_a = (1.0f - sim_smoothstepf(line_w * 0.5f, line_w * 1.4f, p_mod15)) *
                           ((p_mod30 < 2.0f) ? 0.62f : 0.32f);

            /* Heading meridians every 30 deg (scaled by cos_lat for uniform pixel width) */
            float h_mod30 = fabsf(fmodf(hdg_deg + 15.0f, 30.0f) - 15.0f) * cos_lat;
            float merid_a = (1.0f - sim_smoothstepf(0.35f, 1.05f, h_mod30)) * 0.42f *
                            (1.0f - sim_smoothstepf(76.0f, 86.0f, abs_p));

            /* Fine 5-deg horizon compass ticks */
            float h_mod5 = fabsf(fmodf(hdg_deg + 2.5f, 5.0f) - 2.5f);
            float tick_a = (abs_p < 4.5f) ? ((1.0f - sim_smoothstepf(0.35f, 0.90f, h_mod5)) * 0.55f) : 0.0f;

            /* Bright white horizon equator band */
            float horiz_a = 1.0f - sim_smoothstepf(0.9f, 1.9f, abs_p);

            float white_a = sim_clampf(fmaxf(fmaxf(ring_a, merid_a), fmaxf(tick_a, horiz_a)), 0.0f, 0.95f);
            cr = sim_lerpf(cr, 0.94f, white_a);
            cg = sim_lerpf(cg, 0.96f, white_a);
            cb = sim_lerpf(cb, 0.98f, white_a);

            /* Bold red North (0 / 360 deg) meridian line */
            float d_north = fminf(hdg_deg, 360.0f - hdg_deg) * cos_lat;
            float north_a = (1.0f - sim_smoothstepf(0.65f, 1.65f, d_north)) *
                            (1.0f - sim_smoothstepf(76.0f, 87.0f, abs_p));
            if (north_a > 0.01f) {
                cr = sim_lerpf(cr, 0.96f, north_a);
                cg = sim_lerpf(cg, 0.24f, north_a);
                cb = sim_lerpf(cb, 0.18f, north_a);
            }

            size_t o = ((size_t)y * w + x) * 4;
            out->rgba[o + 0] = sim_f2u8(cr);
            out->rgba[o + 1] = sim_f2u8(cg);
            out->rgba[o + 2] = sim_f2u8(cb);
            out->rgba[o + 3] = 255U;
        }
    }

    if (font && font->r8) {
        /* Stamp crisp cardinal headings & pitch numbers along horizon and meridians */
        sim_navball_stamp_label(out->rgba, w, h, font, 0.00f, 0.44f, 15.0f, 15.0f, 1.00f, 0.34f, 0.26f, "N");
        sim_navball_stamp_label(out->rgba, w, h, font, 0.25f, 0.44f, 15.0f, 15.0f, 0.96f, 0.98f, 1.00f, "E");
        sim_navball_stamp_label(out->rgba, w, h, font, 0.50f, 0.44f, 15.0f, 15.0f, 0.96f, 0.98f, 1.00f, "S");
        sim_navball_stamp_label(out->rgba, w, h, font, 0.75f, 0.44f, 15.0f, 15.0f, 0.96f, 0.98f, 1.00f, "W");

        sim_navball_stamp_label(out->rgba, w, h, font, 0.125f, 0.45f, 11.0f, 11.0f, 0.88f, 0.92f, 0.96f, "45");
        sim_navball_stamp_label(out->rgba, w, h, font, 0.375f, 0.45f, 11.0f, 11.0f, 0.88f, 0.92f, 0.96f, "135");
        sim_navball_stamp_label(out->rgba, w, h, font, 0.625f, 0.45f, 11.0f, 11.0f, 0.88f, 0.92f, 0.96f, "225");
        sim_navball_stamp_label(out->rgba, w, h, font, 0.875f, 0.45f, 11.0f, 11.0f, 0.88f, 0.92f, 0.96f, "315");

        /* Pitch angle labels (+30, +60, -30, -60) on cardinal meridians */
        const float u_pos[4] = { 0.00f, 0.25f, 0.50f, 0.75f };
        for (int i = 0; i < 4; ++i) {
            sim_navball_stamp_label(out->rgba, w, h, font, u_pos[i], 0.333f, 10.0f, 10.0f, 0.92f, 0.96f, 1.00f, "30");
            sim_navball_stamp_label(out->rgba, w, h, font, u_pos[i], 0.167f, 10.0f, 10.0f, 0.92f, 0.96f, 1.00f, "60");
            sim_navball_stamp_label(out->rgba, w, h, font, u_pos[i], 0.667f, 10.0f, 10.0f, 0.98f, 0.90f, 0.80f, "30");
            sim_navball_stamp_label(out->rgba, w, h, font, u_pos[i], 0.833f, 10.0f, 10.0f, 0.98f, 0.90f, 0.80f, "60");
        }
    }
    return true;
}

/* Builds unit 3D NavBall sphere (+Y=Up, +Z=North u=0, +X=East u=0.25) */
static inline bool sim_navball_build_mesh(SimNavBallMesh *out, uint32_t stacks, uint32_t slices) {
    memset(out, 0, sizeof(*out));
    uint32_t vc = (stacks + 1) * (slices + 1);
    uint32_t ic = stacks * slices * 6;
    out->vertices = (SimNavBallVertex *)calloc(vc, sizeof(SimNavBallVertex));
    out->indices  = (uint32_t *)calloc(ic, sizeof(uint32_t));
    if (!out->vertices || !out->indices) {
        sim_navball_mesh_free(out);
        return false;
    }

    uint32_t v = 0;
    for (uint32_t iy = 0; iy <= stacks; ++iy) {
        double vc_f = (double)iy / (double)stacks;
        double th = SIM_PI * vc_f;
        double st = sin(th), ct = cos(th);
        for (uint32_t ix = 0; ix <= slices; ++ix) {
            double uc_f = (double)ix / (double)slices;
            double ph = 2.0 * SIM_PI * uc_f;
            double nx = st * sin(ph);
            double ny = ct;
            double nz = st * cos(ph);
            SimNavBallVertex *sv = &out->vertices[v++];
            sv->pos[0] = (float)nx; sv->pos[1] = (float)ny; sv->pos[2] = (float)nz;
            sv->normal[0] = (float)nx; sv->normal[1] = (float)ny; sv->normal[2] = (float)nz;
            sv->uv[0] = (float)uc_f; sv->uv[1] = (float)vc_f;
        }
    }

    uint32_t idx = 0;
    for (uint32_t iy = 0; iy < stacks; ++iy) {
        for (uint32_t ix = 0; ix < slices; ++ix) {
            uint32_t v00 = iy * (slices + 1) + ix;
            uint32_t v10 = (iy + 1) * (slices + 1) + ix;
            out->indices[idx++] = v00; out->indices[idx++] = v10; out->indices[idx++] = v10 + 1;
            out->indices[idx++] = v00; out->indices[idx++] = v10 + 1; out->indices[idx++] = v00 + 1;
        }
    }
    out->vertex_count = v;
    out->index_count = idx;
    return true;
}

/* Computes 3D NavBall rotation matrix (NavBall ENU sphere -> screen space where +X=right, +Y=down, +Z=toward viewer) */
static inline Mat4f sim_navball_compute_rot_matrix(const SimVessel *v, const SimSolarSystem *sys) {
    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    Quatd inv_att = sim_quatd_conj(v->att);

    /* Transform ENU sphere basis (X=East, Y=Up, Z=North) into vessel-local frame
     * Vessel-local frame: X=right (+screen X), Y=nose (+viewer Z), Z=dorsal (+screen Y down) */
    Vec3d e_loc = quatd_rotate_vec3(inv_att, east);
    Vec3d u_loc = quatd_rotate_vec3(inv_att, up);
    Vec3d n_loc = quatd_rotate_vec3(inv_att, north);

    Mat4f m = mat4f_identity();
    /* Column 0 (NavBall +X = East) -> screen (x = loc.x, y = loc.z, z = loc.y) */
    m.m[0] = (float)e_loc.x; m.m[1] = (float)e_loc.z; m.m[2]  = (float)e_loc.y;
    /* Column 1 (NavBall +Y = Up) */
    m.m[4] = (float)u_loc.x; m.m[5] = (float)u_loc.z; m.m[6]  = (float)u_loc.y;
    /* Column 2 (NavBall +Z = North) */
    m.m[8] = (float)n_loc.x; m.m[9] = (float)n_loc.z; m.m[10] = (float)n_loc.y;
    return m;
}

/* ============================================================================
 * Modern GPU HUD Batch Builder (Single-Batch Textured Quads + Shapes)
 * ============================================================================ */

static inline void sim_hud_gpu_push_tri(SimHudGpuBatch *b,
                                        float x0, float y0, float u0, float v0,
                                        float x1, float y1, float u1, float v1,
                                        float x2, float y2, float u2, float v2,
                                        float r, float g, float bl, float a) {
    if (b->count + 3 > b->capacity) return;
    SimHudGpuVertex *v = &b->verts[b->count];
    v[0].pos[0] = x0; v[0].pos[1] = y0; v[0].uv[0] = u0; v[0].uv[1] = v0;
    v[0].color[0] = r; v[0].color[1] = g; v[0].color[2] = bl; v[0].color[3] = a;
    v[1].pos[0] = x1; v[1].pos[1] = y1; v[1].uv[0] = u1; v[1].uv[1] = v1;
    v[1].color[0] = r; v[1].color[1] = g; v[1].color[2] = bl; v[1].color[3] = a;
    v[2].pos[0] = x2; v[2].pos[1] = y2; v[2].uv[0] = u2; v[2].uv[1] = v2;
    v[2].color[0] = r; v[2].color[1] = g; v[2].color[2] = bl; v[2].color[3] = a;
    b->count += 3;
}

static inline void sim_hud_gpu_rect(SimHudGpuBatch *b, float x, float y, float w, float h,
                                    float r, float g, float bl, float a) {
    sim_hud_gpu_push_tri(b, x, y, -1.0f, 0.0f, x + w, y, -1.0f, 0.0f, x + w, y + h, -1.0f, 0.0f, r, g, bl, a);
    sim_hud_gpu_push_tri(b, x, y, -1.0f, 0.0f, x + w, y + h, -1.0f, 0.0f, x, y + h, -1.0f, 0.0f, r, g, bl, a);
}

static inline void sim_hud_gpu_panel(SimHudGpuBatch *b, float x, float y, float w, float h,
                                     float ac_r, float ac_g, float ac_b) {
    /* Dark translucent glass panel + subtle 1px border + top accent bar */
    sim_hud_gpu_rect(b, x, y, w, h, 0.03f, 0.05f, 0.09f, 0.78f);
    sim_hud_gpu_rect(b, x, y, w, 2.0f, ac_r, ac_g, ac_b, 0.90f);
    sim_hud_gpu_rect(b, x, y + h - 1.0f, w, 1.0f, 0.25f, 0.36f, 0.52f, 0.40f);
    sim_hud_gpu_rect(b, x, y, 1.0f, h, 0.25f, 0.36f, 0.52f, 0.35f);
    sim_hud_gpu_rect(b, x + w - 1.0f, y, 1.0f, h, 0.25f, 0.36f, 0.52f, 0.35f);
}

static inline void sim_hud_gpu_line(SimHudGpuBatch *b, float x0, float y0, float x1, float y1,
                                    float thick, float r, float g, float bl, float a) {
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 0.25f) return;
    float nx = (-dy / len) * (thick * 0.5f);
    float ny = ( dx / len) * (thick * 0.5f);
    sim_hud_gpu_push_tri(b, x0 + nx, y0 + ny, -1.0f, 0.0f,
                            x1 + nx, y1 + ny, -1.0f, 0.0f,
                            x1 - nx, y1 - ny, -1.0f, 0.0f, r, g, bl, a);
    sim_hud_gpu_push_tri(b, x0 + nx, y0 + ny, -1.0f, 0.0f,
                            x1 - nx, y1 - ny, -1.0f, 0.0f,
                            x0 - nx, y0 - ny, -1.0f, 0.0f, r, g, bl, a);
}

static inline void sim_hud_gpu_ring(SimHudGpuBatch *b, float cx, float cy, float rad, float thick,
                                    int segs, float r, float g, float bl, float a) {
    for (int i = 0; i < segs; ++i) {
        double a0 = 2.0 * SIM_PI * (double)i / (double)segs;
        double a1 = 2.0 * SIM_PI * (double)(i + 1) / (double)segs;
        sim_hud_gpu_line(b,
                         cx + rad * (float)cos(a0), cy + rad * (float)sin(a0),
                         cx + rad * (float)cos(a1), cy + rad * (float)sin(a1),
                         thick, r, g, bl, a);
    }
}

static inline void sim_hud_gpu_glyph(SimHudGpuBatch *b, int slot, float x, float y, float w, float h,
                                     float r, float g, float bl, float a) {
    uint32_t col = (uint32_t)slot % SIM_FONT_COLS;
    uint32_t row = (uint32_t)slot / SIM_FONT_COLS;
    const float du = 1.0f / (float)SIM_FONT_COLS;
    const float dv = 1.0f / (float)SIM_FONT_ROWS;
    const float pu = 0.5f / (float)SIM_FONT_ATLAS_W;
    const float pv = 0.5f / (float)SIM_FONT_ATLAS_H;
    float u0 = (float)col * du + pu;
    float v0 = (float)row * dv + pv;
    float u1 = (float)(col + 1) * du - pu;
    float v1 = (float)(row + 1) * dv - pv;
    sim_hud_gpu_push_tri(b, x, y, u0, v0, x + w, y, u1, v0, x + w, y + h, u1, v1, r, g, bl, a);
    sim_hud_gpu_push_tri(b, x, y, u0, v0, x + w, y + h, u1, v1, x, y + h, u0, v1, r, g, bl, a);
}

static inline uint32_t sim_hud_utf8_next(const char **p) {
    const unsigned char *s = (const unsigned char *)(*p);
    if (!s || !s[0]) return 0U;
    unsigned char c0 = s[0];
    if (c0 < 0x80U) {
        *p += 1;
        return (uint32_t)c0;
    }
    if ((c0 & 0xE0U) == 0xC0U && s[1]) {
        uint32_t cp = (((uint32_t)(c0 & 0x1FU)) << 6) | (uint32_t)(s[1] & 0x3FU);
        *p += 2;
        return cp;
    }
    if ((c0 & 0xF0U) == 0xE0U && s[1] && s[2]) {
        uint32_t cp = (((uint32_t)(c0 & 0x0FU)) << 12) |
                      (((uint32_t)(s[1] & 0x3FU)) << 6) |
                      (uint32_t)(s[2] & 0x3FU);
        *p += 3;
        return cp;
    }
    if ((c0 & 0xF8U) == 0xF0U && s[1] && s[2] && s[3]) {
        uint32_t cp = (((uint32_t)(c0 & 0x07U)) << 18) |
                      (((uint32_t)(s[1] & 0x3FU)) << 12) |
                      (((uint32_t)(s[2] & 0x3FU)) << 6) |
                      (uint32_t)(s[3] & 0x3FU);
        *p += 4;
        return cp;
    }
    *p += 1;
    return '?';
}

static inline uint32_t sim_hud_utf8_len(const char *text) {
    if (!text) return 0U;
    uint32_t n = 0U;
    const char *p = text;
    while (*p) {
        sim_hud_utf8_next(&p);
        n++;
    }
    return n;
}

static inline int sim_hud_codepoint_to_slot(uint32_t cp) {
    if (cp >= 33U && cp <= 126U) return (int)(cp - 32U);
    if (cp >= 0x0410U && cp <= 0x042FU) return SIM_FONT_CYR_BASE + (int)(cp - 0x0410U); /* А..Я */
    if (cp >= 0x0430U && cp <= 0x044FU) return SIM_FONT_CYR_BASE + (int)(cp - 0x0430U); /* а..я */
    if (cp == 0x0401U || cp == 0x0451U) return SIM_FONT_CYR_BASE + 32; /* Ё / ё */
    if (cp == 0x0394U) return SIM_FONT_CYR_BASE + 33; /* Δ */
    if (cp == 0x00B0U) return SIM_FONT_CYR_BASE + 34; /* ° */
    if (cp == 0x2116U) return SIM_FONT_CYR_BASE + 35; /* № */
    if (cp == 0x2013U || cp == 0x2014U) return (int)('-' - 32);
    if (cp == 0x2192U) return (int)('>' - 32);
    return -1;
}

static inline void sim_hud_gpu_text(SimHudGpuBatch *b, float x, float y, float size_px,
                                    float r, float g, float bl, float a, const char *text) {
    if (!text) return;
    float cx = x;
    float adv = size_px * 0.64f;
    const char *p = text;
    while (*p) {
        uint32_t cp = sim_hud_utf8_next(&p);
        int slot = sim_hud_codepoint_to_slot(cp);
        if (slot >= 0) {
            sim_hud_gpu_glyph(b, slot, cx, y, size_px, size_px, r, g, bl, a);
        }
        cx += adv;
    }
}

static inline void sim_hud_gpu_icon(SimHudGpuBatch *b, SimHudIconSlot icon,
                                    float cx, float cy, float size_px,
                                    float r, float g, float bl, float a) {
    sim_hud_gpu_glyph(b, (int)icon, cx - size_px * 0.5f, cy - size_px * 0.5f,
                      size_px, size_px, r, g, bl, a);
}


/* Browser-style vertical scrollbar widget (track + thumb + optional center tick & [C] reset cap) */
static inline void sim_hud_gpu_scrollbar(SimHudGpuBatch *b,
                                         float x, float y, float w, float h,
                                         float pos_01, float thumb_frac,
                                         bool active, bool show_center_tick,
                                         bool show_reset_btn, const char *top_lbl) {
    if (!b || w < 6.0f || h < 36.0f) return;
    float p = sim_clampf(pos_01, 0.0f, 1.0f);
    float btn_h = show_reset_btn ? fmaxf(w, 20.0f) : 0.0f;
    float track_h = show_reset_btn ? (h - btn_h - 4.0f) : h;
    if (track_h < 24.0f) return;

    /* Optional tiny readout above scrollbar (e.g. "42M" or "+12M") */
    if (top_lbl && top_lbl[0]) {
        float fs = fminf(10.5f, w * 0.48f);
        float tw = (float)sim_hud_utf8_len(top_lbl) * fs * 0.64f;
        float lx = x + (w - tw) * 0.5f;
        sim_hud_gpu_text(b, lx, y - fs - 4.0f, fs, 0.68f, 0.88f, 1.00f, 0.92f, top_lbl);
    }

    /* Glass browser track + crisp border */
    sim_hud_gpu_rect(b, x, y, w, track_h, 0.03f, 0.06f, 0.11f, active ? 0.92f : 0.78f);
    float br = active ? 0.42f : 0.24f, bg = active ? 0.84f : 0.46f, bb = active ? 1.00f : 0.68f;
    sim_hud_gpu_rect(b, x, y, w, 1.2f, br, bg, bb, 0.85f);
    sim_hud_gpu_rect(b, x, y + track_h - 1.2f, w, 1.2f, br, bg, bb, 0.85f);
    sim_hud_gpu_rect(b, x, y, 1.2f, track_h, br, bg, bb, 0.72f);
    sim_hud_gpu_rect(b, x + w - 1.2f, y, 1.2f, track_h, br, bg, bb, 0.72f);

    /* Center notch for bidirectional bars (Flight / Map / IVA) */
    if (show_center_tick) {
        float cy = y + track_h * 0.5f;
        sim_hud_gpu_rect(b, x + 2.0f, cy - 0.8f, w - 4.0f, 1.6f, 0.96f, 0.78f, 0.24f, 0.72f);
    }

    /* Draggable browser thumb */
    float pad = 2.5f;
    float th = sim_clampf(track_h * thumb_frac, 26.0f, track_h * 0.48f);
    if (th > track_h - pad * 2.0f) th = track_h - pad * 2.0f;
    float usable = fmaxf(track_h - pad * 2.0f - th, 1.0f);
    float ty = y + pad + p * usable;

    sim_hud_gpu_rect(b, x + pad, ty, w - pad * 2.0f, th,
                     active ? 0.36f : 0.18f,
                     active ? 0.84f : 0.58f,
                     active ? 1.00f : 0.86f,
                     active ? 0.98f : 0.90f);
    /* Tactile 3-line grip in center of thumb */
    if (w >= 14.0f && th >= 24.0f) {
        float gx = x + pad + 3.0f;
        float gw = fmaxf(w - (pad + 3.0f) * 2.0f, 3.0f);
        float gm = ty + th * 0.5f;
        sim_hud_gpu_rect(b, gx, gm - 4.5f, gw, 1.2f, 0.95f, 0.99f, 1.0f, 0.75f);
        sim_hud_gpu_rect(b, gx, gm - 0.6f, gw, 1.2f, 0.95f, 0.99f, 1.0f, 0.85f);
        sim_hud_gpu_rect(b, gx, gm + 3.3f, gw, 1.2f, 0.95f, 0.99f, 1.0f, 0.75f);
    }

    /* Optional [C] quick-center reset cap at bottom of bar */
    if (show_reset_btn) {
        float by = y + track_h + 4.0f;
        sim_hud_gpu_rect(b, x, by, w, btn_h, 0.10f, 0.18f, 0.28f, 0.92f);
        sim_hud_gpu_rect(b, x, by, w, 1.2f, 0.36f, 0.68f, 0.92f, 0.85f);
        float fs = fminf(11.5f, btn_h * 0.52f);
        sim_hud_gpu_text(b, x + (w - fs * 0.64f) * 0.5f, by + (btn_h - fs) * 0.5f,
                         fs, 0.96f, 0.92f, 0.58f, 1.0f, "C");
    }
}

static inline void sim_hud_gpu_build(SimHudGpuBatch *b, const SimVessel *v, const SimSolarSystem *sys,
                                     float win_w, float win_h, const SimHudUiState *ui) {
    b->count = 0;
    if (win_w < 320.0f || win_h < 200.0f) return;

    const SimCelestialBody *body = &sys->bodies[v->soi_body];
    float fs = (win_h >= 900.0f) ? 17.0f : 15.0f;

    /* 1. Top Telemetry Bar */
    sim_hud_gpu_panel(b, 14.0f, 10.0f, win_w - 28.0f, 52.0f, 0.22f, 0.72f, 0.98f);

    const char *u_km  = SIM_TR("KM", "КМ");
    const char *u_m   = SIM_TR("M", "М");
    const char *u_mps = SIM_TR("M/S", "М/С");
    char alt_s[32], ap_s[32], pe_s[32];
    if (v->altitude_m >= 1.0e5) snprintf(alt_s, sizeof(alt_s), "%.1f %s", v->altitude_m * 1.0e-3, u_km);
    else snprintf(alt_s, sizeof(alt_s), "%.0f %s", v->altitude_m, u_m);

    double ap_alt = (v->orbit.valid && !v->orbit.is_hyperbolic) ? (v->orbit.ap_m - body->radius_m) : -1.0;
    double pe_alt = v->orbit.valid ? (v->orbit.pe_m - body->radius_m) : -1.0;
    if (v->orbit.is_hyperbolic) snprintf(ap_s, sizeof(ap_s), "%s", SIM_TR("ESC", "ОТЛЕТ"));
    else if (ap_alt > 0.0) snprintf(ap_s, sizeof(ap_s), "%.1f %s", ap_alt * 1.0e-3, u_km);
    else snprintf(ap_s, sizeof(ap_s), "---");

    if (v->orbit.valid && pe_alt > -body->radius_m * 0.5) snprintf(pe_s, sizeof(pe_s), "%.1f %s", pe_alt * 1.0e-3, u_km);
    else snprintf(pe_s, sizeof(pe_s), "---");

    bool use_orb = (v->altitude_m > body->atmo_height_m * 0.75 || body->atmo_height_m < 1.0);
    double disp_v = use_orb ? v->orb_speed_mps : v->surf_speed_mps;

    int mh = (int)(v->met_s / 3600.0);
    int mm = ((int)(v->met_s / 60.0)) % 60;
    int ms = ((int)v->met_s) % 60;

    char line1[192], line2[192];
    snprintf(line1, sizeof(line1), "%s:%s | %s:%s | %s:%.0f %s | %s:%s | %s:%s",
             SIM_TR("SOI", "ТЕЛО"), body->name,
             SIM_TR("ALT", "ВЫС"), alt_s,
             use_orb ? SIM_TR("ORB", "ОРБ") : SIM_TR("SRF", "ПОВ"), disp_v, u_mps,
             SIM_TR("AP", "АП"), ap_s, SIM_TR("PE", "ПЕ"), pe_s);
    sim_hud_gpu_text(b, 26.0f, 16.0f, fs, 0.92f, 0.97f, 1.00f, 1.0f, line1);

    const char *st_str = (v->state == SIM_FLIGHT_LANDED)
                             ? (v->on_launchpad ? SIM_TR("PAD", "СТАРТ") : SIM_TR("LANDED", "ПОСАДКА"))
                       : ((v->state == SIM_FLIGHT_CRASHED) ? SIM_TR("CRASH", "АВАРИЯ")
                       : (v->in_water ? SIM_TR("SPLASH", "ВОДА")
                       : (v->is_rover ? (v->rover_grounded ? SIM_TR("ROVER", "РОУВЕР") : SIM_TR("JUMP!", "ПРЫЖОК!")) : (v->is_station ? SIM_TR("STATION", "СТАНЦИЯ") : ((v->ground_contact_count > 0) ? SIM_TR("GROUND", "ГРУНТ")
                       : (v->on_rails ? SIM_TR("RAILS", "ОРБИТА") : SIM_TR("FLY", "ПОЛЕТ")))))));
    snprintf(line2, sizeof(line2), "%s | T+%02d:%02d:%02d | %s:%.0fX%s | Q:%.1f %s | %s | %.0f FPS",
             v->bp.name, mh, mm, ms,
             SIM_TR("WARP", "УСК"), sim_solar_current_warp(sys),
             sys->paused ? SIM_TR(" PAUSE", " ПАУЗА") : "",
             v->dyn_pressure_pa * 1.0e-3, SIM_TR("KPA", "КПА"),
             ui->map_mode ? SIM_TR("MAP", "КАРТА") : st_str,
             ui->fps);
    sim_hud_gpu_text(b, 26.0f, 38.0f, fs * 0.84f, 0.62f, 0.85f, 0.98f, 0.95f, line2);

    /* 2. Bottom-Left Stage / Throttle / Fuel Panel (OR Dedicated Rover Speedometer Dashboard!) */
    float px = 14.0f, py = win_h - 186.0f;
    sim_hud_gpu_panel(b, px, py, 276.0f, 172.0f, v->is_rover ? 0.94f : 0.22f, 0.72f, v->is_rover ? 0.22f : 0.98f);

    char buf[96];
    if (v->is_rover) {
        double kmh = fabs(v->rover_speed_mps) * 3.6;
        sim_hud_gpu_text(b, px + 14.0f, py + 12.0f, 15.0f, 1.00f, 0.82f, 0.30f, 1.0f, v->bp.name);
        snprintf(buf, sizeof(buf), "%s: %4.1f KM/H (%.1f %s)",
                 SIM_TR("SPD", "СКОР"), kmh, v->rover_speed_mps, u_mps);
        sim_hud_gpu_text(b, px + 14.0f, py + 38.0f, 14.0f, 0.94f, 0.98f, 1.00f, 1.0f, buf);

        float sp_f = sim_clampf((float)(fabs(v->rover_speed_mps) / 26.0), 0.0f, 1.0f);
        sim_hud_gpu_rect(b, px + 14.0f, py + 60.0f, 246.0f, 12.0f, 0.08f, 0.11f, 0.17f, 0.95f);
        if (sp_f > 0.005f) {
            sim_hud_gpu_rect(b, px + 16.0f, py + 62.0f, 242.0f * sp_f, 8.0f,
                             v->rover_turbo ? 1.00f : 0.24f, v->rover_turbo ? 0.56f : 0.86f, 0.22f, 0.98f);
        }

        snprintf(buf, sizeof(buf), "%s: %+.1f DEG  |  g: %.2f",
                 SIM_TR("SLOPE", "УКЛОН"), v->rover_slope_deg, v->surface_g_mps2);
        sim_hud_gpu_text(b, px + 14.0f, py + 82.0f, 13.0f, 0.78f, 0.90f, 0.98f, 1.0f, buf);

        snprintf(buf, sizeof(buf), "%s: %s  |  %s",
                 SIM_TR("MODE", "РЕЖ"),
                 v->rover_grounded ? SIM_TR("GRIP", "ГРУНТ") : SIM_TR("AIRBORNE!", "ПРЫЖОК!"),
                 v->rover_brake ? SIM_TR("BRAKE", "ТОРМОЗ") : (v->rover_turbo ? SIM_TR("TURBO", "ТУРБО") : SIM_TR("DRIVE", "ЕЗДА")));
        sim_hud_gpu_text(b, px + 14.0f, py + 104.0f, 13.0f,
                         v->rover_grounded ? 0.42f : 1.00f, v->rover_grounded ? 0.96f : 0.72f, 0.48f, 1.0f, buf);

        sim_hud_gpu_text(b, px + 14.0f, py + 128.0f, 11.2f, 0.70f, 0.84f, 0.96f, 0.95f,
                         SIM_TR("W/S:DRIVE  A/D:STEER  SHFT:TURBO", "W/S:ГАЗ  A/D:РУЛЬ  SHIFT:ТУРБО"));
        sim_hud_gpu_text(b, px + 14.0f, py + 148.0f, 11.2f, 0.70f, 0.84f, 0.96f, 0.95f,
                         SIM_TR("SPACE:BRAKE  L:SOLAR  ]:SWAP", "ПРОБЕЛ:ТОРМ  L:ПАНЕЛ  ]:СМЕНА"));
    } else {

    /* Smooth vertical throttle gauge with tick marks */
    float tx = px + 14.0f, ty = py + 28.0f, tw = 18.0f, th = 114.0f;
    sim_hud_gpu_rect(b, tx, ty, tw, th, 0.08f, 0.11f, 0.17f, 0.95f);
    float fill_h = th * (float)v->throttle;
    if (fill_h > 0.5f) {
        float tr = (v->throttle > 0.85) ? 1.00f : 0.96f;
        float tg = (v->throttle > 0.85) ? 0.44f : 0.72f;
        sim_hud_gpu_rect(b, tx + 2.0f, ty + th - fill_h, tw - 4.0f, fill_h, tr, tg, 0.14f, 0.98f);
    }
    sim_hud_gpu_text(b, tx - 3.0f, py + 10.0f, 11.5f, 0.95f, 0.82f, 0.42f, 1.0f, SIM_TR("THR", "ТЯГА"));
    snprintf(buf, sizeof(buf), "%3.0f%%", v->throttle * 100.0);
    sim_hud_gpu_text(b, tx - 4.0f, ty + th + 6.0f, 12.0f, 0.95f, 0.88f, 0.58f, 1.0f, buf);

    float sx = px + 48.0f;
    snprintf(buf, sizeof(buf), "%s %d/%d  %s",
             SIM_TR("STAGE", "СТУП"), v->current_stage + 1, v->bp.stage_count,
             v->stage_ignited ? SIM_TR("ACTIVE", "АКТИВ") : SIM_TR("SAFE", "СТОП"));
    sim_hud_gpu_text(b, sx, py + 12.0f, 15.0f,
                     v->stage_ignited ? 0.34f : 0.96f,
                     v->stage_ignited ? 0.96f : 0.76f,
                     0.44f, 1.0f, buf);

    int32_t cs = v->current_stage;
    double fuel_f = (v->bp.stage_fuel_cap_kg[cs] > 1.0)
                        ? (v->stage_fuel_kg[cs] / v->bp.stage_fuel_cap_kg[cs])
                        : 0.0;
    sim_hud_gpu_rect(b, sx, py + 34.0f, 210.0f, 14.0f, 0.08f, 0.11f, 0.17f, 0.95f);
    if (fuel_f > 0.001) {
        float fc_r = (fuel_f < 0.15) ? 0.96f : 0.20f;
        float fc_g = (fuel_f < 0.15) ? 0.28f : 0.86f;
        float fc_b = (fuel_f < 0.15) ? 0.16f : 0.46f;
        sim_hud_gpu_rect(b, sx + 2.0f, py + 36.0f, 206.0f * (float)fuel_f, 10.0f, fc_r, fc_g, fc_b, 0.98f);
    }

    snprintf(buf, sizeof(buf), "%s:%3.0f%%  TWR:%.2f", SIM_TR("FUEL", "ТОПЛ"), fuel_f * 100.0, v->current_twr);
    sim_hud_gpu_text(b, sx, py + 56.0f, 13.5f, 0.88f, 0.94f, 1.00f, 1.0f, buf);

    snprintf(buf, sizeof(buf), "%s: %5.0f %s", SIM_TR("STG DV", "СТП ΔV"), v->stage_dv_mps, u_mps);
    sim_hud_gpu_text(b, sx, py + 76.0f, 13.5f, 0.56f, 0.92f, 1.00f, 1.0f, buf);

    snprintf(buf, sizeof(buf), "%s: %5.0f %s", SIM_TR("TOT DV", "ВСЕ ΔV"), v->total_dv_mps, u_mps);
    sim_hud_gpu_text(b, sx, py + 96.0f, 13.5f, 0.44f, 0.84f, 0.98f, 1.0f, buf);

    snprintf(buf, sizeof(buf), "%s:%.1f %s  G:%.1f", SIM_TR("MASS", "МАСС"), v->current_mass_kg * 1.0e-3, SIM_TR("T", "Т"), v->g_force);
    sim_hud_gpu_text(b, sx, py + 116.0f, 13.5f, 0.78f, 0.85f, 0.94f, 1.0f, buf);

    snprintf(buf, sizeof(buf), "%s:%+.0f %s", SIM_TR("V/S", "ВЕРТ"), v->vert_speed_mps, u_mps);
    sim_hud_gpu_text(b, sx, py + 136.0f, 13.5f, 0.76f, 0.88f, 0.96f, 1.0f, buf);

    /* Status indicator pills (SAS / SHD / BLM) */
    float pill_y = py + 154.0f;
    sim_hud_gpu_text(b, sx,         pill_y, 11.5f, v->sas_damp ? 0.30f : 0.92f, v->sas_damp ? 0.96f : 0.42f, 0.40f, 1.0f,
                     v->sas_damp ? SIM_TR("SAS:ON", "САС:ВКЛ") : SIM_TR("SAS:OFF", "САС:ВЫК"));
    sim_hud_gpu_text(b, sx + 74.0f, pill_y, 11.5f, ui->shadows_on ? 0.38f : 0.65f, ui->shadows_on ? 0.88f : 0.68f, 0.98f, 1.0f,
                     ui->shadows_on ? SIM_TR("SHD:ON", "ТЕН:ВКЛ") : SIM_TR("SHD:OFF", "ТЕН:ВЫК"));
    sim_hud_gpu_text(b, sx + 148.0f,pill_y, 11.5f, ui->bloom_on ? 0.98f : 0.65f, ui->bloom_on ? 0.78f : 0.68f, 0.36f, 1.0f,
                     ui->bloom_on ? SIM_TR("BLM:ON", "БЛМ:ВКЛ") : SIM_TR("BLM:OFF", "БЛМ:ВЫК"));

    }

    /* 3. 3D NavBall Bezel, Vector Markers & Digital Readout
     *    Desktop : Bottom-Center (classic KSP position)
     *    Android / Mobile : Shifted off to the right side ("в сторонку") so center view & touch stay 100% open! */
    float nb_sc = sim_clampf(win_h / 720.0f, 0.85f, 1.75f);
    float nb_r  = ui->mobile_layout
                      ? sim_clampf(win_h * 0.105f, 52.0f, 112.0f)
                      : sim_clampf(win_h * 0.125f, 68.0f, 102.0f);
    float sb_reserve = ui->mobile_layout ? (38.0f * nb_sc) : 0.0f;
    float nb_cx = ui->mobile_layout
                      ? (win_w - nb_r - 18.0f * nb_sc - sb_reserve)
                      : (win_w * 0.5f);
    float nb_cy = ui->mobile_layout
                      ? (win_h - nb_r - 32.0f * nb_sc)
                      : (win_h - nb_r - 26.0f);
    b->nav_cx_px  = nb_cx;
    b->nav_cy_px  = nb_cy;
    b->nav_rad_px = nb_r;

    /* Crisp aerospace metallic bezel ring around the GPU 3D NavBall sphere */
    sim_hud_gpu_ring(b, nb_cx, nb_cy, nb_r + 3.5f, 5.5f, 48, 0.08f, 0.11f, 0.16f, 0.95f);
    sim_hud_gpu_ring(b, nb_cx, nb_cy, nb_r + 1.0f, 2.0f, 48, 0.46f, 0.62f, 0.80f, 0.92f);

    /* Projected SDF vector icons on front hemisphere of the 3D NavBall */
    float mx, my;
    Vec3d vel_ref = use_orb ? v->rel_vel_mps : v->surf_vel_mps;
    if (vec3d_len(vel_ref) > 1.0) {
        if (sim_navball_project(v, vel_ref, nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_PROGRADE, mx, my, 22.0f, 0.56f, 1.00f, 0.18f, 1.0f);
        }
        if (sim_navball_project(v, vec3d_scale(vel_ref, -1.0), nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_RETROGRADE, mx, my, 22.0f, 0.56f, 1.00f, 0.18f, 1.0f);
        }
    }

    if (v->orbit.valid) {
        if (sim_navball_project(v, v->orbit.h_hat, nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_NORMAL, mx, my, 20.0f, 0.94f, 0.30f, 0.98f, 1.0f);
        }
        if (sim_navball_project(v, vec3d_scale(v->orbit.h_hat, -1.0), nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_ANTINORMAL, mx, my, 20.0f, 0.78f, 0.22f, 0.84f, 1.0f);
        }
        Vec3d rad_out = vec3d_norm(v->rel_pos_m);
        if (sim_navball_project(v, rad_out, nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_RADIAL_OUT, mx, my, 19.0f, 0.18f, 0.88f, 0.96f, 1.0f);
        }
        if (sim_navball_project(v, vec3d_scale(rad_out, -1.0), nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_RADIAL_IN, mx, my, 19.0f, 0.18f, 0.88f, 0.96f, 1.0f);
        }
    }

    if (ui->has_target) {
        if (sim_navball_project(v, ui->target_dir_w, nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_TARGET, mx, my, 21.0f, 1.00f, 0.32f, 0.72f, 1.0f);
        }
        if (sim_navball_project(v, vec3d_scale(ui->target_dir_w, -1.0), nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            sim_hud_gpu_icon(b, SIM_HUD_ICON_ANTITARGET, mx, my, 21.0f, 1.00f, 0.32f, 0.72f, 1.0f);
        }
    }

    /* Fixed orange spacecraft nose reticle (- v -) */
    sim_hud_gpu_line(b, nb_cx - 22.0f, nb_cy, nb_cx - 7.0f, nb_cy, 3.0f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_gpu_line(b, nb_cx - 7.0f,  nb_cy, nb_cx,        nb_cy + 8.0f, 3.0f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_gpu_line(b, nb_cx,         nb_cy + 8.0f, nb_cx + 7.0f, nb_cy, 3.0f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_gpu_line(b, nb_cx + 7.0f,  nb_cy, nb_cx + 22.0f, nb_cy, 3.0f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_gpu_rect(b, nb_cx - 2.0f, nb_cy - 2.0f, 4.0f, 4.0f, 1.00f, 0.86f, 0.25f, 1.0f);

    /* Digital Heading & Pitch box under NavBall (right-clamped on mobile so it never clips off-screen) */
    snprintf(buf, sizeof(buf), "%s %03.0f  %s %+03.0f", SIM_TR("HDG", "КУР"), v->heading_deg, SIM_TR("PIT", "ТАН"), v->pitch_deg);
    float hdg_w = ui->mobile_layout ? (176.0f * nb_sc) : 192.0f;
    float hdg_h = ui->mobile_layout ? (20.0f  * nb_sc) : 20.0f;
    float hdg_x = nb_cx - hdg_w * 0.5f;
    float hdg_right_lim = win_w - (ui->mobile_layout ? (44.0f * nb_sc) : 8.0f);
    if (hdg_x + hdg_w > hdg_right_lim) hdg_x = hdg_right_lim - hdg_w;
    if (hdg_x < 8.0f) hdg_x = 8.0f;
    float hdg_y = win_h - hdg_h - 4.0f;
    float hdg_fs = ui->mobile_layout ? (12.0f * nb_sc) : 13.5f;
    sim_hud_gpu_panel(b, hdg_x, hdg_y, hdg_w, hdg_h, 0.96f, 0.68f, 0.18f);
    sim_hud_gpu_text(b, hdg_x + 12.0f * (ui->mobile_layout ? nb_sc : 1.0f),
                     hdg_y + 3.5f * (ui->mobile_layout ? nb_sc : 1.0f),
                     hdg_fs, 0.98f, 0.86f, 0.38f, 1.0f, buf);

    /* 4. Compact Collapsible Controls Card (Top-Right, toggle with H) */
    if (ui->show_help) {
        float hx = win_w - 278.0f, hy = 72.0f;
        sim_hud_gpu_panel(b, hx, hy, 238.0f, 178.0f, 0.22f, 0.72f, 0.98f);
        const char *lines_en[10] = {
            "SPACE : STAGE / IGNITE",
            "Z / X : FULL / CUT THR",
            "SHFT/CTL : THROTTLE",
            "WASDQE : PITCH YAW ROLL",
            "T : SAS    M : MAP/FLY",
            "F1-F3 : ROCKET PRESET",
            "F6:PAD F7:LEO F8:MOON",
            ", / . : WARP  P : PAUSE",
            "V : VAB   C : CAM / IVA",
            "H : HIDE HELP  K : GNC"
        };
        const char *lines_ru[10] = {
            "ПРОБЕЛ : СТУПЕНЬ / ПУСК",
            "Z / X : 100% / СТОП ТЯГИ",
            "SHIFT/CTRL : ТЯГА +/-",
            "WASDQE : ОРИЕНТАЦИЯ",
            "T : САС   M : КАРТА",
            "F1-F3 : ПРЕСЕТЫ РАКЕТ",
            "F6:СТАРТ F7:НОО F8:ЛУНА",
            ", / . : УСКОР  P : ПАУЗА",
            "V : АНГАР  C : КАМЕРА/ИВА",
            "H : СКРЫТЬ  K : БЦВМ GNC"
        };
        const char **lines = sim_lang_is_ru() ? lines_ru : lines_en;
        for (int i = 0; i < 10; ++i) {
            sim_hud_gpu_text(b, hx + 10.0f, hy + 8.0f + (float)i * 16.5f,
                             12.5f, 0.80f, 0.90f, 0.98f, 0.95f, lines[i]);
        }
    }
}

#endif /* SIM_HUD_GPU_H */
