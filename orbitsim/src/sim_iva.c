#include "sim_iva.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * NASA Orion (Artemis II) 3D IVA Cockpit — COMPLETE (IVA-2B-3)
 * Static 3D Interior Architecture:
 *   1. Truncated-cone Crew Module Pressure Vessel with 4 real window cutouts,
 *      circumferential ribs (шпангоуты), longitudinal stringers & liner seams
 *   2. Round Forward Docking Hatch (tunnel, 12 radial latches, equalization
 *      mechanism, peephole viewport & yellow-black hazard placards)
 *   3. Four Cast-Frame Orion Windows (2 upper-forward + 2 side) with rounded
 *      milled frames, inner seals & 24 perimeter bolts each (96 bolts total)
 *   4. Cable harnesses with black/blue ties, connectors & 4 LED floodlights
 *   5. Heavy milled aluminum Honeywell console suspension struts & truss frame
 *   6. Commander & Pilot crew seats with perforated aluminum backs, blue
 *      headrests, harness straps & side-arm THC/RHC armrests
 *
 * Local Cockpit Frame (meters): +X = Right, +Y = Up, -Z = Forward (Nose)
 * ============================================================================ */

static float iva_clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static double iva_clampd(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static Vec3f iva_v3(float x, float y, float z) {
    Vec3f r = { x, y, z };
    return r;
}

static Vec3f iva_add(Vec3f a, Vec3f b) {
    return iva_v3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static Vec3f iva_sub(Vec3f a, Vec3f b) {
    return iva_v3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static Vec3f iva_scale(Vec3f a, float s) {
    return iva_v3(a.x * s, a.y * s, a.z * s);
}

static float iva_dot(Vec3f a, Vec3f b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static Vec3f iva_cross(Vec3f a, Vec3f b) {
    return iva_v3(a.y * b.z - a.z * b.y,
                  a.z * b.x - a.x * b.z,
                  a.x * b.y - a.y * b.x);
}

static Vec3f iva_norm(Vec3f a) {
    float l = sqrtf(iva_dot(a, a));
    if (l < 1e-6f) return iva_v3(0.0f, 1.0f, 0.0f);
    return iva_scale(a, 1.0f / l);
}

static Vec3f iva_rot_xyz(Vec3f v, float rx, float ry, float rz) {
    float cx = cosf(rx), sx = sinf(rx);
    float y1 = v.y * cx - v.z * sx;
    float z1 = v.y * sx + v.z * cx;
    float x1 = v.x;

    float cy = cosf(ry), sy = sinf(ry);
    float x2 = x1 * cy + z1 * sy;
    float z2 = -x1 * sy + z1 * cy;
    float y2 = y1;

    float cz = cosf(rz), sz = sinf(rz);
    return iva_v3(x2 * cz - y2 * sz, x2 * sz + y2 * cz, z2);
}

/* ============================================================================
 * Low-Level PBR Mesh & Emissive Geometry Primitives (Zero Dynamic Per-Frame Alloc)
 * ============================================================================ */

static void iva_add_quad_pbr(SimCraftMesh *m, Vec3f p0, Vec3f p1, Vec3f p2, Vec3f p3,
                             Vec3f nrm, Vec3f tan_dir, SimCraftTileId tile,
                             float u0, float v0, float u1, float v1) {
    if (!sim_craft_mesh_reserve(m, 4, 6)) return;
    uint32_t base = m->vertex_count;
    Vec3f pts[4] = { p0, p1, p2, p3 };
    float us[4]  = { u0, u1, u1, u0 };
    float vs[4]  = { v1, v1, v0, v0 };
    Vec3f n = iva_norm(nrm);
    Vec3f t = iva_norm(iva_sub(tan_dir, iva_scale(n, iva_dot(tan_dir, n))));
    if (iva_dot(t, t) < 1e-4f) t = iva_v3(1.0f, 0.0f, 0.0f);

    for (int k = 0; k < 4; ++k) {
        SimCraftVertex *v = &m->vertices[m->vertex_count++];
        v->pos[0] = pts[k].x; v->pos[1] = pts[k].y; v->pos[2] = pts[k].z;
        v->normal[0] = n.x;   v->normal[1] = n.y;   v->normal[2] = n.z;
        v->tangent[0] = t.x;  v->tangent[1] = t.y;  v->tangent[2] = t.z;
        v->tangent[3] = 1.0f;
        sim_craft_tile_uv(tile, us[k], vs[k], &v->uv[0], &v->uv[1]);
    }
    m->indices[m->index_count++] = base + 0;
    m->indices[m->index_count++] = base + 1;
    m->indices[m->index_count++] = base + 2;
    m->indices[m->index_count++] = base + 0;
    m->indices[m->index_count++] = base + 2;
    m->indices[m->index_count++] = base + 3;
}

static void iva_add_box_basis(SimCraftMesh *m, Vec3f center, Vec3f ax, Vec3f ay, Vec3f az,
                              Vec3f size, SimCraftTileId tile) {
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
    static const float fuv[4][2] = { {0, 1}, {1, 1}, {1, 0}, {0, 0} };

    for (int f = 0; f < 6; ++f) {
        uint32_t base = m->vertex_count;
        Vec3f n = iva_norm(iva_add(iva_scale(ax, fn[f][0]),
                           iva_add(iva_scale(ay, fn[f][1]), iva_scale(az, fn[f][2]))));
        Vec3f t = iva_norm(iva_add(iva_scale(ax, ft[f][0]),
                           iva_add(iva_scale(ay, ft[f][1]), iva_scale(az, ft[f][2]))));
        for (int k = 0; k < 4; ++k) {
            Vec3f p = iva_add(center,
                      iva_add(iva_scale(ax, fv[f][k][0] * size.x),
                      iva_add(iva_scale(ay, fv[f][k][1] * size.y),
                              iva_scale(az, fv[f][k][2] * size.z))));
            SimCraftVertex *v = &m->vertices[m->vertex_count++];
            v->pos[0] = p.x; v->pos[1] = p.y; v->pos[2] = p.z;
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

static void iva_add_box_euler(SimCraftMesh *m, Vec3f center, Vec3f size,
                              float rx, float ry, float rz, SimCraftTileId tile) {
    Vec3f ax = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), rx, ry, rz));
    Vec3f ay = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), rx, ry, rz));
    Vec3f az = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), rx, ry, rz));
    iva_add_box_basis(m, center, ax, ay, az, size, tile);
}

/* Adds a circular/polygonal ring tube around axis_z with rectangular cross section */
static void iva_add_ring_collar(SimCraftMesh *m, Vec3f center, Vec3f ax, Vec3f ay, Vec3f az,
                                float r_in, float r_out, float depth, uint32_t segs,
                                SimCraftTileId tile) {
    if (segs < 6U) segs = 6U;
    for (uint32_t i = 0; i < segs; ++i) {
        float a0 = (float)(2.0 * SIM_PI * (double)i / (double)segs);
        float a1 = (float)(2.0 * SIM_PI * (double)(i + 1U) / (double)segs);
        float c0 = cosf(a0), s0 = sinf(a0), c1 = cosf(a1), s1 = sinf(a1);
        Vec3f d0 = iva_add(iva_scale(ax, c0), iva_scale(ay, s0));
        Vec3f d1 = iva_add(iva_scale(ax, c1), iva_scale(ay, s1));
        Vec3f t_dir = iva_norm(iva_sub(d1, d0));

        Vec3f f_in0  = iva_add(center, iva_add(iva_scale(d0, r_in),  iva_scale(az,  depth * 0.5f)));
        Vec3f f_in1  = iva_add(center, iva_add(iva_scale(d1, r_in),  iva_scale(az,  depth * 0.5f)));
        Vec3f f_out0 = iva_add(center, iva_add(iva_scale(d0, r_out), iva_scale(az,  depth * 0.5f)));
        Vec3f f_out1 = iva_add(center, iva_add(iva_scale(d1, r_out), iva_scale(az,  depth * 0.5f)));
        Vec3f b_in0  = iva_add(center, iva_add(iva_scale(d0, r_in),  iva_scale(az, -depth * 0.5f)));
        Vec3f b_in1  = iva_add(center, iva_add(iva_scale(d1, r_in),  iva_scale(az, -depth * 0.5f)));
        Vec3f b_out0 = iva_add(center, iva_add(iva_scale(d0, r_out), iva_scale(az, -depth * 0.5f)));
        Vec3f b_out1 = iva_add(center, iva_add(iva_scale(d1, r_out), iva_scale(az, -depth * 0.5f)));

        float u0 = (float)i / (float)segs;
        float u1 = (float)(i + 1U) / (float)segs;
        /* Front face (+az) */
        iva_add_quad_pbr(m, f_in0, f_out0, f_out1, f_in1, az, t_dir, tile, u0, 0.0f, u1, 1.0f);
        /* Inner cylindrical wall (facing inward toward center) */
        Vec3f n_in = iva_norm(iva_scale(iva_add(d0, d1), -0.5f));
        iva_add_quad_pbr(m, b_in0, f_in0, f_in1, b_in1, n_in, t_dir, tile, u0, 0.0f, u1, 1.0f);
        /* Outer cylindrical wall (facing outward) */
        Vec3f n_out = iva_norm(iva_scale(iva_add(d0, d1), 0.5f));
        iva_add_quad_pbr(m, f_out0, b_out0, b_out1, f_out1, n_out, t_dir, tile, u0, 0.0f, u1, 1.0f);
    }
}

/* Adds a circular solid disc facing +az */
static void iva_add_disc(SimCraftMesh *m, Vec3f center, Vec3f ax, Vec3f ay, Vec3f az,
                         float rad, uint32_t segs, SimCraftTileId tile) {
    if (!sim_craft_mesh_reserve(m, segs + 2U, segs * 3U)) return;
    uint32_t c_idx = m->vertex_count;
    SimCraftVertex *vc = &m->vertices[m->vertex_count++];
    vc->pos[0] = center.x; vc->pos[1] = center.y; vc->pos[2] = center.z;
    vc->normal[0] = az.x;  vc->normal[1] = az.y;  vc->normal[2] = az.z;
    vc->tangent[0] = ax.x; vc->tangent[1] = ax.y; vc->tangent[2] = ax.z; vc->tangent[3] = 1.0f;
    sim_craft_tile_uv(tile, 0.5f, 0.5f, &vc->uv[0], &vc->uv[1]);

    uint32_t rim = m->vertex_count;
    for (uint32_t i = 0; i <= segs; ++i) {
        float a = (float)(2.0 * SIM_PI * (double)i / (double)segs);
        float ca = cosf(a), sa = sinf(a);
        Vec3f p = iva_add(center, iva_add(iva_scale(ax, ca * rad), iva_scale(ay, sa * rad)));
        SimCraftVertex *v = &m->vertices[m->vertex_count++];
        v->pos[0] = p.x; v->pos[1] = p.y; v->pos[2] = p.z;
        v->normal[0] = az.x; v->normal[1] = az.y; v->normal[2] = az.z;
        v->tangent[0] = ax.x; v->tangent[1] = ax.y; v->tangent[2] = ax.z; v->tangent[3] = 1.0f;
        sim_craft_tile_uv(tile, 0.5f + ca * 0.45f, 0.5f + sa * 0.45f, &v->uv[0], &v->uv[1]);
    }
    for (uint32_t i = 0; i < segs; ++i) {
        m->indices[m->index_count++] = c_idx;
        m->indices[m->index_count++] = rim + i;
        m->indices[m->index_count++] = rim + i + 1U;
    }
}

static void iva_push_emissive_tri(SimIvaState *iva, Vec3f a, Vec3f b, Vec3f c,
                                  float r, float g, float bl) {
    if (!iva->emissive_tri_verts || iva->emissive_tri_count + 3U > SIM_IVA_MAX_EMISSIVE_VERTS) return;
    SimVertex *v = &iva->emissive_tri_verts[iva->emissive_tri_count];
    v[0].pos[0] = a.x; v[0].pos[1] = a.y; v[0].pos[2] = a.z;
    v[1].pos[0] = b.x; v[1].pos[1] = b.y; v[1].pos[2] = b.z;
    v[2].pos[0] = c.x; v[2].pos[1] = c.y; v[2].pos[2] = c.z;
    for (int i = 0; i < 3; ++i) {
        v[i].normal[0] = 0.0f; v[i].normal[1] = 0.0f; v[i].normal[2] = 1.0f;
        v[i].color[0] = r; v[i].color[1] = g; v[i].color[2] = bl;
    }
    iva->emissive_tri_count += 3U;
}

static void iva_push_emissive_quad(SimIvaState *iva, Vec3f p0, Vec3f p1, Vec3f p2, Vec3f p3,
                                   float r, float g, float bl) {
    iva_push_emissive_tri(iva, p0, p1, p2, r, g, bl);
    iva_push_emissive_tri(iva, p0, p2, p3, r, g, bl);
}

static void iva_push_emissive_line(SimIvaState *iva, Vec3f a, Vec3f b, float r, float g, float bl) {
    if (!iva->emissive_line_verts || iva->emissive_line_count + 2U > SIM_IVA_MAX_EMISSIVE_LINES) return;
    SimVertex *v = &iva->emissive_line_verts[iva->emissive_line_count];
    v[0].pos[0] = a.x; v[0].pos[1] = a.y; v[0].pos[2] = a.z;
    v[1].pos[0] = b.x; v[1].pos[1] = b.y; v[1].pos[2] = b.z;
    for (int i = 0; i < 2; ++i) {
        v[i].normal[0] = 0.0f; v[i].normal[1] = 0.0f; v[i].normal[2] = 1.0f;
        v[i].color[0] = r; v[i].color[1] = g; v[i].color[2] = bl;
    }
    iva->emissive_line_count += 2U;
}

/* ============================================================================
 * Orion Pressure Cone Helpers & Window Cutout Tests
 * ============================================================================ */

static float iva_cone_z_fwd(const SimIvaConeSpec *c) {
    (void)c;
    return -1.04f;
}

static float iva_cone_z_aft(const SimIvaConeSpec *c) {
    return iva_cone_z_fwd(c) + c->length_m;
}

static float iva_cone_radius_at_z(const SimIvaConeSpec *c, float z) {
    float zf = iva_cone_z_fwd(c);
    float t = iva_clampf((z - zf) / fmaxf(c->length_m, 0.1f), 0.0f, 1.0f);
    return c->radius_fwd_m + (c->radius_aft_m - c->radius_fwd_m) * t;
}

/* Evaluates a window's orthonormal local basis (right, up, inward_normal facing pilot) */
static void iva_window_basis(const SimIvaWindowSpec *w, Vec3f *out_r, Vec3f *out_u, Vec3f *out_n) {
    *out_r = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), w->pitch_rad, w->yaw_rad, w->roll_rad));
    *out_u = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), w->pitch_rad, w->yaw_rad, w->roll_rad));
    *out_n = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), w->pitch_rad, w->yaw_rad, w->roll_rad));
}

/* Returns true if point p lies inside the clear daylight opening of any of the 4 Orion windows */
static bool iva_point_in_any_window_cutout(const SimIvaState *iva, Vec3f p) {
    for (uint32_t i = 0; i < SIM_IVA_WINDOW_COUNT; ++i) {
        const SimIvaWindowSpec *w = &iva->windows[i];
        Vec3f wr, wu, wn;
        iva_window_basis(w, &wr, &wu, &wn);
        Vec3f d = iva_sub(p, w->center);
        float dn = fabsf(iva_dot(d, wn));
        if (dn > 0.24f) continue;
        float du = fabsf(iva_dot(d, wr));
        float dv = fabsf(iva_dot(d, wu));
        /* Slightly inset inside cast frame so zero gap appears between cone wall and frame */
        if (du < w->width_m * 0.49f && dv < w->height_m * 0.49f) {
            return true;
        }
    }
    return false;
}

/* ============================================================================
 * Orion Hardware Layout Initialization (Cone, Hatch, 4 Windows, DUs, Seats)
 * ============================================================================ */

static void iva_init_layout(SimIvaState *iva) {
    /* 1. Truncated-cone Crew Module Pressure Vessel */
    iva->cone.radius_aft_m       = 2.02f;
    iva->cone.radius_fwd_m       = 1.18f;
    iva->cone.length_m           = 2.00f; /* z from -1.04 (fwd bulkhead) to +0.96 (aft) */
    iva->cone.ring_ribs          = 5U;
    iva->cone.stringers          = 12U;
    iva->cone.radial_segs        = 48U;
    iva->cone.seam_depth_m       = 0.012f;
    iva->cone.vertex_ao_strength = 0.72f;

    /* 2. Round Forward Docking Hatch centered below the Honeywell console */
    iva->hatch.center            = iva_v3(0.00f, -0.44f, -1.00f);
    iva->hatch.radius_m          = 0.39f;
    iva->hatch.tunnel_depth_m    = 0.14f;
    iva->hatch.viewport_radius_m = 0.068f;
    iva->hatch.latch_count       = SIM_IVA_HATCH_LATCHES;
    iva->hatch.eq_valve_pos      = iva_v3(0.00f, -0.58f, -0.96f);
    iva->hatch.placard_pos[0]    = iva_v3(-0.22f, -0.05f, -0.985f);
    iva->hatch.placard_pos[1]    = iva_v3( 0.22f, -0.05f, -0.985f);

    /* 3. Four Orion Windows (2 upper-forward + 2 side) seated flush on the conical wall */
    const float slope_pitch = -0.39f; /* Matches atan2(r_aft - r_fwd, length) = ~22.8 deg cone slope */
    {
        /* Upper-Forward Left & Right windows (looking forward-up over the Honeywell console) */
        float z_f = -0.58f;
        float r_f = iva_cone_radius_at_z(&iva->cone, z_f) - 0.02f;
        float ang_f = 0.44f; /* +/- 25 deg from top center */
        for (int s = 0; s < 2; ++s) {
            float sgn = (s == 0) ? -1.0f : 1.0f;
            SimIvaWindowSpec *w = &iva->windows[s];
            w->id              = (s == 0) ? SIM_IVA_WIN_FWD_LEFT : SIM_IVA_WIN_FWD_RIGHT;
            w->center          = iva_v3(sgn * r_f * sinf(ang_f), r_f * cosf(ang_f) - 0.56f, z_f);
            w->yaw_rad         = -sgn * 0.36f;
            w->pitch_rad       = slope_pitch - 0.22f;
            w->roll_rad        = -sgn * 0.20f;
            w->width_m         = 0.44f;
            w->height_m        = 0.31f;
            w->frame_thick_m   = 0.052f;
            w->frame_depth_m   = 0.068f;
            w->corner_radius_m = 0.045f;
            w->bolt_count      = SIM_IVA_WINDOW_BOLTS;
            w->glass_tint[0] = 0.16f; w->glass_tint[1] = 0.24f;
            w->glass_tint[2] = 0.46f; w->glass_tint[3] = 0.14f;
        }

        /* Left & Right Side Horizon Windows */
        float z_s = -0.32f;
        float r_s = iva_cone_radius_at_z(&iva->cone, z_s) - 0.02f;
        for (int s = 0; s < 2; ++s) {
            float sgn = (s == 0) ? -1.0f : 1.0f;
            SimIvaWindowSpec *w = &iva->windows[2 + s];
            w->id              = (s == 0) ? SIM_IVA_WIN_SIDE_LEFT : SIM_IVA_WIN_SIDE_RIGHT;
            w->center          = iva_v3(sgn * (r_s * 0.96f), 0.18f, z_s);
            w->yaw_rad         = -sgn * 1.18f; /* Angled ~68 deg outward to left/right */
            w->pitch_rad       = -0.14f;
            w->roll_rad        = 0.0f;
            w->width_m         = 0.40f;
            w->height_m        = 0.28f;
            w->frame_thick_m   = 0.050f;
            w->frame_depth_m   = 0.064f;
            w->corner_radius_m = 0.042f;
            w->bolt_count      = SIM_IVA_WINDOW_BOLTS;
            w->glass_tint[0] = 0.14f; w->glass_tint[1] = 0.22f;
            w->glass_tint[2] = 0.44f; w->glass_tint[3] = 0.14f;
        }
    }

    /* 4. Four Articulated Cabin LED Floodlights */
    {
        const Vec3f fpos[4] = {
            { -0.46f,  0.64f, -0.30f },
            {  0.46f,  0.64f, -0.30f },
            { -0.96f,  0.34f, -0.05f },
            {  0.96f,  0.34f, -0.05f }
        };
        const Vec3f fdir[4] = {
            {  0.22f, -0.82f, -0.52f },
            { -0.22f, -0.82f, -0.52f },
            {  0.76f, -0.45f, -0.46f },
            { -0.76f, -0.45f, -0.46f }
        };
        for (uint32_t i = 0; i < SIM_IVA_FLOODLIGHT_COUNT; ++i) {
            iva->floodlights[i].pos       = fpos[i];
            iva->floodlights[i].dir       = iva_norm(fdir[i]);
            iva->floodlights[i].size      = iva_v3(0.16f, 0.036f, 0.046f);
            iva->floodlights[i].intensity = 1.0f;
            iva->floodlights[i].rgb[0]    = 0.94f;
            iva->floodlights[i].rgb[1]    = 0.97f;
            iva->floodlights[i].rgb[2]    = 1.00f;
            iva->floodlights[i].enabled   = true;
        }
    }

    /* 5. Structural Cable Harnesses & Avionics Conduits */
    {
        static const SimIvaCableRun cruns[10] = {
            /* Forward bulkhead ring harnesses left & right of docking hatch */
            { { -0.94f,  0.46f, -0.94f }, { -0.86f, -0.58f, -0.94f }, 0.015f, 8U, true  },
            { {  0.94f,  0.46f, -0.94f }, {  0.86f, -0.58f, -0.94f }, 0.015f, 8U, true  },
            { { -0.88f,  0.48f, -0.94f }, { -0.80f, -0.56f, -0.94f }, 0.010f, 6U, false },
            { {  0.88f,  0.48f, -0.94f }, {  0.80f, -0.56f, -0.94f }, 0.010f, 6U, false },
            /* Overhead power bus bundles feeding Honeywell console struts */
            { { -0.68f,  0.62f, -0.25f }, { -0.58f,  0.22f, -0.64f }, 0.014f, 6U, true  },
            { {  0.68f,  0.62f, -0.25f }, {  0.58f,  0.22f, -0.64f }, 0.014f, 6U, true  },
            /* Lower umbilical bundles to Commander & Pilot THC/RHC side-arm consoles */
            { { -0.62f, -0.34f, -0.78f }, { -0.66f, -0.38f,  0.12f }, 0.013f, 7U, false },
            { {  0.62f, -0.34f, -0.78f }, {  0.66f, -0.38f,  0.12f }, 0.013f, 7U, false },
            /* Cross-cabin overhead avionics trunk behind forward windows */
            { { -0.64f,  0.65f, -0.34f }, {  0.64f,  0.65f, -0.34f }, 0.014f, 9U, true  },
            { { -0.64f,  0.62f, -0.31f }, {  0.64f,  0.62f, -0.31f }, 0.009f, 7U, false }
        };
        iva->cable_count = 10U;
        for (uint32_t i = 0; i < iva->cable_count; ++i) {
            iva->cables[i] = cruns[i];
        }
    }

    /* 6. Commander (Left) & Pilot (Right) Crew Seats + Side-Arm THC/RHC Anchor Coords */
    for (uint32_t s = 0; s < SIM_IVA_SEAT_COUNT; ++s) {
        float sgn = (s == 0) ? -1.0f : 1.0f;
        iva->seats[s].origin        = iva_v3(sgn * 0.42f, -0.60f, 0.24f);
        iva->seats[s].recline_rad   = 0.24f;
        iva->seats[s].width_m       = 0.46f;
        iva->seats[s].back_height_m = 0.72f;
        iva->seats[s].hole_rows     = 4U;
        iva->seats[s].hole_cols     = 3U;
        iva->seats[s].is_commander  = (s == 0);
    }
    iva->ctrl.thc_base = iva_v3(-0.62f, -0.26f, -0.18f);
    iva->ctrl.rhc_base = iva_v3( 0.62f, -0.26f, -0.18f);

    /* 7. Honeywell 3-DU Display Planes + 60 Physical Tactile Bezel Buttons (20 per DU) */
    static const char *du_btn_lbl[3][SIM_IVA_DU_BEZEL_COUNT] = {
        /* LEFT DU (PFD) */
        { "PFD", "NAV", "ORB", "SRF", "TGT", "HDG",
          "ALT", "VEL", "AOA", "G-L", "THR", "TVC",
          "L-1", "L-2", "L-3", "BRT",
          "SAS", "RCS", "PRO", "RET" },
        /* CENTER DU (Orbit & GNC) */
        { "MAP", "ASC", "MNV", "DCK", "AP+", "AP-",
          "DV+", "DV-", "ATAP", "EXEC", "ABRT", "CLR",
          "ORBT", "ASCN", "MANV", "DOCK",
          "PRO", "RET", "LAND", "TGT" },
        /* RIGHT DU (Systems / ECLSS) */
        { "PROP", "TPS", "ECLS", "ELEC", "RCS", "CHUT",
          "BUSA", "BUSB", "FAN", "PUMP", "VENT", "TEST",
          "SYS", "FUEL", "THRM", "PWR",
          "ENG", "DRG", "MAIN", "ACK" }
    };
    const float du_x[3]   = { -0.420f, 0.000f,  0.420f };
    const float du_yaw[3] = {  0.11f,  0.00f,  -0.11f  };
    const float du_tilt   = -0.22f;
    for (uint32_t d = 0; d < SIM_IVA_DU_COUNT; ++d) {
        SimIvaDuDisplay *du = &iva->dus[d];
        du->id             = (SimIvaDuId)d;
        du->housing_center = iva_v3(du_x[d], -0.015f, -0.640f + (d == 1 ? 0.0f : 0.022f));
        du->housing_size   = iva_v3(0.282f, 0.342f, 0.036f);
        du->tilt_rad       = du_tilt;
        du->yaw_rad        = du_yaw[d];
        du->brightness     = 1.0f;

        Vec3f r = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), du_tilt, du_yaw[d], 0.0f));
        Vec3f u = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), du_tilt, du_yaw[d], 0.0f));
        Vec3f n = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), du_tilt, du_yaw[d], 0.0f));
        du->screen.right  = r;
        du->screen.down   = iva_scale(u, -1.0f);
        du->screen.normal = n;
        du->screen.width  = 0.222f;
        du->screen.height = 0.280f;
        Vec3f face_c = iva_add(du->housing_center, iva_scale(n, du->housing_size.z * 0.5f + 0.003f));
        du->screen.origin = iva_sub(iva_sub(face_c, iva_scale(r, du->screen.width * 0.5f)),
                                    iva_scale(du->screen.down, du->screen.height * 0.5f));

        /* Populate 20 physical bezel buttons: 6 left, 6 right, 4 top, 4 bottom */
        float bx_edge = du->housing_size.x * 0.5f - 0.015f;
        float by_edge = du->housing_size.y * 0.5f - 0.015f;
        uint32_t bi = 0;
        for (uint8_t s = 0; s < 6; ++s) {
            float fy = 0.110f - (float)s * 0.044f;
            SimIvaBezelButton *bt = &du->buttons[bi];
            bt->pos  = iva_add(face_c, iva_add(iva_scale(r, -bx_edge), iva_scale(u, fy)));
            bt->side = 0; bt->slot = s;
            snprintf(bt->label, sizeof(bt->label), "%s", du_btn_lbl[d][bi]);
            bi++;
        }
        for (uint8_t s = 0; s < 6; ++s) {
            float fy = 0.110f - (float)s * 0.044f;
            SimIvaBezelButton *bt = &du->buttons[bi];
            bt->pos  = iva_add(face_c, iva_add(iva_scale(r,  bx_edge), iva_scale(u, fy)));
            bt->side = 1; bt->slot = s;
            snprintf(bt->label, sizeof(bt->label), "%s", du_btn_lbl[d][bi]);
            bi++;
        }
        for (uint8_t s = 0; s < 4; ++s) {
            float fx = -0.075f + (float)s * 0.050f;
            SimIvaBezelButton *bt = &du->buttons[bi];
            bt->pos  = iva_add(face_c, iva_add(iva_scale(r, fx), iva_scale(u,  by_edge)));
            bt->side = 2; bt->slot = s;
            snprintf(bt->label, sizeof(bt->label), "%s", du_btn_lbl[d][bi]);
            bi++;
        }
        for (uint8_t s = 0; s < 4; ++s) {
            float fx = -0.075f + (float)s * 0.050f;
            SimIvaBezelButton *bt = &du->buttons[bi];
            bt->pos  = iva_add(face_c, iva_add(iva_scale(r, fx), iva_scale(u, -by_edge)));
            bt->side = 3; bt->slot = s;
            snprintf(bt->label, sizeof(bt->label), "%s", du_btn_lbl[d][bi]);
            bi++;
        }
    }

    /* 7B. 64 Physical Cockpit Switches, Rotary Selectors & Guarded STAGE Assembly
     *   - Left Inter-DU vertical panel  (16 toggles w/ metallic U-guards)
     *   - Right Inter-DU vertical panel (14 toggles + guarded STAGE cover & fire button = 16)
     *   - Lower angled console bridge   (4 knurled rotaries + 28 switches/breakers = 32) */
    {
        iva->switch_count = 0;
        const float col_tilt = -0.22f;
        const float low_tilt = -0.55f;

        /* Helper lambda-style macro to register a physical switch */
        #define IVA_ADD_SW(id_, kind_, px_, py_, pz_, tlt_, yw_, rad_, guard_, on_, rpos_, rsteps_, lbl_, tip_) \
            do {                                                                                                \
                if (iva->switch_count < SIM_IVA_MAX_SWITCHES) {                                                 \
                    SimIvaSwitchControl *sw_ = &iva->switches[iva->switch_count++];                             \
                    memset(sw_, 0, sizeof(*sw_));                                                               \
                    sw_->id           = (uint16_t)(id_);                                                        \
                    sw_->kind         = (kind_);                                                                \
                    sw_->pos          = iva_v3((px_), (py_), (pz_));                                            \
                    sw_->tilt_rad     = (tlt_);                                                                 \
                    sw_->yaw_rad      = (yw_);                                                                  \
                    sw_->hit_radius_m = (rad_);                                                                 \
                    sw_->has_u_guard  = (guard_);                                                               \
                    sw_->state_on     = (on_);                                                                  \
                    sw_->rotary_pos   = (rpos_);                                                                \
                    sw_->rotary_steps = (rsteps_);                                                              \
                    sw_->anim         = (on_) ? 1.0f : 0.0f;                                                    \
                    snprintf(sw_->label,   sizeof(sw_->label),   "%s", (lbl_));                                 \
                    snprintf(sw_->tooltip, sizeof(sw_->tooltip), "%s", (tip_));                                 \
                }                                                                                               \
            } while (0)

        /* Left Inter-DU Vertical Panel (x = -0.210 +/- 0.025, 2 cols x 8 rows = 16 switches) */
        const float lc_x[2] = { -0.236f, -0.184f };
        static const uint16_t lc_ids[16] = {
            SIM_IVA_SW_MAIN_BUS_A,  SIM_IVA_SW_MAIN_BUS_B,
            SIM_IVA_SW_SAS_GNC,     SIM_IVA_SW_RCS_ROT,
            SIM_IVA_SW_RCS_TRANS,   SIM_IVA_SW_ENG_ARM,
            SIM_IVA_SW_DROGUE_CHUTE,SIM_IVA_SW_MAIN_CHUTE,
            100, 101, 102, 103, 104, 105, 106, 107
        };
        static const char *lc_lbl[16] = {
            "BUS A",  "BUS B",  "SAS/GNC","RCS ROT",
            "RCS TRN","ENG ARM","DRG CHT","MN CHT",
            "GNC A",  "GNC B",  "IMU 1",  "IMU 2",
            "PYRO A", "PYRO B", "HTR 1",  "ANT"
        };
        static const char *lc_tip[16] = {
            "[LMB] MAIN BUS A POWER",   "[LMB] MAIN BUS B POWER",
            "[LMB] TOGGLE SAS / GNC",   "[LMB] RCS ROTATION",
            "[LMB] RCS TRANSLATION",    "[LMB] MAIN ENGINE ARM",
            "[LMB] DROGUE PARACHUTE",   "[LMB] MAIN PARACHUTE",
            "[LMB] GNC CHANNEL A",      "[LMB] GNC CHANNEL B",
            "[LMB] IMU PLATFORM 1",     "[LMB] IMU PLATFORM 2",
            "[LMB] PYRO BUS A",         "[LMB] PYRO BUS B",
            "[LMB] RCS HEATER",         "[LMB] HIGH-GAIN ANTENNA"
        };
        static const bool lc_def[16] = {
            true, true, true, true, true, true, false, false,
            true, true, true, true, true, true, false, true
        };
        for (int row = 0; row < 8; ++row) {
            float py = 0.128f - (float)row * 0.038f;
            float pz = -0.630f + (0.015f - py) * tanf(-col_tilt);
            for (int col = 0; col < 2; ++col) {
                int idx = row * 2 + col;
                IVA_ADD_SW(lc_ids[idx], SIM_IVA_SWK_GUARDED_TOGGLE,
                           lc_x[col], py, pz, col_tilt, 0.05f, 0.018f, true,
                           lc_def[idx], 0, 2, lc_lbl[idx], lc_tip[idx]);
            }
        }

        /* Right Inter-DU Vertical Panel (x = +0.210 +/- 0.025, 6 rows of toggles + Guarded STAGE at bottom) */
        const float rc_x[2] = { 0.184f, 0.236f };
        static const uint16_t rc_ids[12] = {
            SIM_IVA_SW_LANDING_GEAR, SIM_IVA_SW_CABIN_LIGHTS,
            SIM_IVA_SW_MASTER_ALARM_RST, 110,
            111, 112, 113, 114, 115, 116, 117, 118
        };
        static const char *rc_lbl[12] = {
            "GEAR",   "LIGHTS", "ALM RST","O2 FAN",
            "CO2 SCR","COOL A", "COOL B", "S-BAND",
            "KA-BND", "VENT",   "PUMP A", "PUMP B"
        };
        static const char *rc_tip[12] = {
            "[LMB] LANDING GEAR",        "[LMB] CABIN FLOODLIGHTS",
            "[LMB] ACK MASTER ALARM",    "[LMB] O2 CIRCULATION FAN",
            "[LMB] CO2 SCRUBBER",        "[LMB] COOLANT LOOP A",
            "[LMB] COOLANT LOOP B",      "[LMB] S-BAND COMM",
            "[LMB] KA-BAND TELEMETRY",   "[LMB] CABIN VENT VALVE",
            "[LMB] PROP PUMP A",         "[LMB] PROP PUMP B"
        };
        static const bool rc_def[12] = {
            true, true, false, true, true, true, true, true, true, false, true, true
        };
        for (int row = 0; row < 6; ++row) {
            float py = 0.128f - (float)row * 0.038f;
            float pz = -0.630f + (0.015f - py) * tanf(-col_tilt);
            for (int col = 0; col < 2; ++col) {
                int idx = row * 2 + col;
                SimIvaSwitchKind knd = (rc_ids[idx] == SIM_IVA_SW_MASTER_ALARM_RST)
                                           ? SIM_IVA_SWK_PUSHBUTTON : SIM_IVA_SWK_GUARDED_TOGGLE;
                bool guard = (knd == SIM_IVA_SWK_GUARDED_TOGGLE);
                IVA_ADD_SW(rc_ids[idx], knd,
                           rc_x[col], py, pz, col_tilt, -0.05f, 0.018f, guard,
                           rc_def[idx], 0, 2, rc_lbl[idx], rc_tip[idx]);
            }
        }
        /* Guarded Red Flip-Up STAGE Safety Cover & Illuminated STAGE Pyro Button (bottom of Right Inter-DU) */
        {
            float spy = -0.118f;
            float spz = -0.630f + (0.015f - spy) * tanf(-col_tilt);
            IVA_ADD_SW(SIM_IVA_SW_STAGE_GUARD, SIM_IVA_SWK_GUARDED_STAGE,
                       0.210f, spy, spz, col_tilt, -0.05f, 0.036f, false,
                       false, 0, 2, "STAGE GRD", "[LMB] FLIP UP STAGE GUARD");
            IVA_ADD_SW(SIM_IVA_SW_STAGE_FIRE, SIM_IVA_SWK_GUARDED_STAGE,
                       0.210f, spy, spz - 0.002f, col_tilt, -0.05f, 0.034f, false,
                       false, 0, 2, "STAGE", "[LMB] FIRE STAGE PYRO!");
        }

        /* Lower Angled Console Bridge: Row 0 = 4 Knurled Rotaries + 14 Guarded Toggles; Row 1 = 16 Breakers */
        static const uint16_t rot_ids[4] = {
            SIM_IVA_SW_ROT_ATT_MODE, SIM_IVA_SW_ROT_DU_BRIGHT,
            SIM_IVA_SW_ROT_FLOOD_LVL, SIM_IVA_SW_ROT_RCS_AUTH
        };
        static const char *rot_lbl[4] = { "ATT MD", "DU BRT", "FLD LVL", "RCS AUT" };
        static const char *rot_tip[4] = {
            "[LMB] ATTITUDE MODE ROTARY", "[LMB] DU BRIGHTNESS ROTARY",
            "[LMB] FLOODLIGHT LEVEL",     "[LMB] RCS AUTHORITY ROTARY"
        };
        const float rot_x[4] = { -0.495f, -0.425f, 0.425f, 0.495f };
        for (int i = 0; i < 4; ++i) {
            IVA_ADD_SW(rot_ids[i], SIM_IVA_SWK_ROTARY,
                       rot_x[i], -0.222f, -0.556f, low_tilt, 0.0f, 0.024f, false,
                       true, 2, 4, rot_lbl[i], rot_tip[i]);
        }

        static const char *low_lbl[14] = {
            "SOLAR","BATT1","BATT2","DCK L","EQ VL","TVC A","TVC B",
            "UHF",  "BCN",  "REC",  "TANK1","TANK2","DUMP", "TEST"
        };
        for (int i = 0; i < 14; ++i) {
            float lx = -0.340f + (float)i * (0.680f / 13.0f);
            IVA_ADD_SW(130 + i, SIM_IVA_SWK_GUARDED_TOGGLE,
                       lx, -0.222f, -0.556f, low_tilt, 0.0f, 0.017f, true,
                       (i < 9), 0, 2, low_lbl[i], "[LMB] AUX SYSTEMS SWITCH");
        }
        /* Lower row: 16 avionics circuit breakers / panel switches (reaches 64 total physical controls!) */
        for (int i = 0; i < 16; ++i) {
            float bx = -0.505f + (float)i * (1.010f / 15.0f);
            char clbl[16];
            snprintf(clbl, sizeof(clbl), "CB%02d", i + 1);
            IVA_ADD_SW(150 + i, SIM_IVA_SWK_BREAKER,
                       bx, -0.268f, -0.528f, low_tilt, 0.0f, 0.014f, false,
                       true, 0, 2, clbl, "[LMB] CIRCUIT BREAKER");
        }
        #undef IVA_ADD_SW
    }

    /* 7C. 6 Glare-Shield Caution & Warning Annunciator Matrix Lamps */
    {
        static const char *an_lbl[SIM_IVA_ANNUN_COUNT] = {
            "MSTR ALM", "MAX-Q", "TPS HEAT", "LOW FUEL", "CHUTE ARM", "DOCK RDY"
        };
        static const float an_rgb[SIM_IVA_ANNUN_COUNT][3] = {
            { 1.00f, 0.12f, 0.08f }, /* Red Master Alarm */
            { 1.00f, 0.66f, 0.08f }, /* Amber Max-Q */
            { 1.00f, 0.34f, 0.06f }, /* Orange-Red TPS Heat */
            { 1.00f, 0.42f, 0.08f }, /* Amber Low Fuel */
            { 0.18f, 0.96f, 0.38f }, /* Green Chute Arm */
            { 0.20f, 0.86f, 1.00f }  /* Cyan Dock Ready */
        };
        for (uint32_t i = 0; i < SIM_IVA_ANNUN_COUNT; ++i) {
            SimIvaAnnunciator *an = &iva->annunciators[i];
            an->id        = (SimIvaAnnunciatorId)i;
            an->pos       = iva_v3(-0.425f + (float)i * 0.170f, 0.190f, -0.580f);
            an->size      = iva_v3(0.145f, 0.026f, 0.016f);
            an->lit       = false;
            an->blink     = (i == SIM_IVA_ANNUN_MASTER_ALARM || i == SIM_IVA_ANNUN_LOW_FUEL);
            an->rgb_on[0] = an_rgb[i][0];
            an->rgb_on[1] = an_rgb[i][1];
            an->rgb_on[2] = an_rgb[i][2];
            snprintf(an->label, sizeof(an->label), "%s", an_lbl[i]);
        }
    }

    /* 8. Pilot Kneeboard / Cue Card Plane mounted on left-lower console bracket */
    {
        Vec3f kc = iva_v3(-0.34f, -0.34f, -0.34f);
        Vec3f kr = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), 0.52f, 0.38f, 0.0f));
        Vec3f ku = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), 0.52f, 0.38f, 0.0f));
        Vec3f kn = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), 0.52f, 0.38f, 0.0f));
        iva->kneeboard.plane.right  = kr;
        iva->kneeboard.plane.down   = iva_scale(ku, -1.0f);
        iva->kneeboard.plane.normal = kn;
        iva->kneeboard.plane.width  = 0.165f;
        iva->kneeboard.plane.height = 0.215f;
        iva->kneeboard.plane.origin = iva_sub(iva_sub(kc, iva_scale(kr, 0.0825f)),
                                              iva_scale(iva->kneeboard.plane.down, 0.1075f));
    }
}

/* ============================================================================
 * STEP IVA-2A Static 3D Mesh Builders (Built ONCE -> Single Static VBO @ 60 FPS)
 * ============================================================================ */

/* 1. Truncated-Cone Pressure Vessel + Ribs + Stringers + Panel Seams + Floor/Aft Bulkhead */
static void iva_build_pressure_cone(const SimIvaState *iva, SimCraftMesh *m) {
    const SimIvaConeSpec *c = &iva->cone;
    const float z_fwd = iva_cone_z_fwd(c);
    const float z_aft = iva_cone_z_aft(c);
    const uint32_t z_rings = 22U;
    const uint32_t r_segs  = c->radial_segs;
    const float y_center   = -0.56f; /* Shifts cone center so pilot sits in upper crew volume */

    /* Conical wall with genuine window cutouts & alternating NASA thermal-liner tiles */
    for (uint32_t iz = 0; iz < z_rings; ++iz) {
        float t0 = (float)iz / (float)z_rings;
        float t1 = (float)(iz + 1U) / (float)z_rings;
        float z0 = z_fwd + (z_aft - z_fwd) * t0;
        float z1 = z_fwd + (z_aft - z_fwd) * t1;
        float r0 = iva_cone_radius_at_z(c, z0);
        float r1 = iva_cone_radius_at_z(c, z1);

        for (uint32_t ir = 0; ir < r_segs; ++ir) {
            float a0 = (float)(2.0 * SIM_PI * (double)ir / (double)r_segs);
            float a1 = (float)(2.0 * SIM_PI * (double)(ir + 1U) / (double)r_segs);

            Vec3f p00 = iva_v3(r0 * sinf(a0), y_center + r0 * cosf(a0), z0);
            Vec3f p10 = iva_v3(r0 * sinf(a1), y_center + r0 * cosf(a1), z0);
            Vec3f p11 = iva_v3(r1 * sinf(a1), y_center + r1 * cosf(a1), z1);
            Vec3f p01 = iva_v3(r1 * sinf(a0), y_center + r1 * cosf(a0), z1);

            /* Skip floor sub-deck below y = -0.82 and skip all 4 window apertures! */
            Vec3f mid = iva_scale(iva_add(iva_add(p00, p10), iva_add(p11, p01)), 0.25f);
            if (mid.y < -0.86f) continue;
            if (iva_point_in_any_window_cutout(iva, mid)) continue;

            /* Inward-pointing cone normal (CCW winding as seen from inside capsule) */
            Vec3f e1 = iva_sub(p01, p00);
            Vec3f e2 = iva_sub(p10, p00);
            Vec3f nrm = iva_norm(iva_cross(e1, e2));
            SimCraftTileId tile = ((iz % 4U == 0U) || (ir % 6U == 0U))
                                      ? SIM_TILE_TOWER_WHT : SIM_TILE_HULL_WHITE;
            if (mid.y < -0.52f) tile = SIM_TILE_CAPSULE;
            iva_add_quad_pbr(m, p00, p01, p11, p10, nrm, e2, tile, 0.0f, 0.0f, 1.0f, 1.0f);
        }
    }

    /* Circumferential Structural Ring Ribs (шпангоуты) around the cone interior */
    for (uint32_t rb = 0; rb < c->ring_ribs; ++rb) {
        float frac = 0.06f + 0.86f * ((float)rb / (float)(c->ring_ribs - 1U));
        float zr = z_fwd + (z_aft - z_fwd) * frac;
        float rr = iva_cone_radius_at_z(c, zr) - 0.028f;
        const uint32_t segs = 36U;
        for (uint32_t i = 0; i < segs; ++i) {
            float a0 = (float)(2.0 * SIM_PI * (double)i / (double)segs);
            float a1 = (float)(2.0 * SIM_PI * (double)(i + 1U) / (double)segs);
            float am = 0.5f * (a0 + a1);
            Vec3f p0 = iva_v3(rr * sinf(a0), y_center + rr * cosf(a0), zr);
            Vec3f p1 = iva_v3(rr * sinf(a1), y_center + rr * cosf(a1), zr);
            Vec3f pm = iva_scale(iva_add(p0, p1), 0.5f);
            if (pm.y < -0.76f) continue;
            if (iva_point_in_any_window_cutout(iva, pm)) continue;

            Vec3f t_seg = iva_norm(iva_sub(p1, p0));
            Vec3f r_in  = iva_norm(iva_v3(-sinf(am), -cosf(am), 0.0f));
            Vec3f z_ax  = iva_norm(iva_cross(t_seg, r_in));
            float len = sqrtf(iva_dot(iva_sub(p1, p0), iva_sub(p1, p0)));
            iva_add_box_basis(m, pm, t_seg, r_in, z_ax,
                              iva_v3(len * 1.04f, 0.036f, 0.032f), SIM_TILE_STEEL);
        }
    }

    /* Longitudinal Structural Stringers (стрингеры) running forward -> aft */
    for (uint32_t st = 0; st < c->stringers; ++st) {
        float ang = (float)(2.0 * SIM_PI * (double)st / (double)c->stringers);
        float sa = sinf(ang), ca = cosf(ang);
        for (int seg = 0; seg < 6; ++seg) {
            float f0 = (float)seg / 6.0f;
            float f1 = (float)(seg + 1) / 6.0f;
            float z0 = z_fwd + 0.06f + (z_aft - z_fwd - 0.12f) * f0;
            float z1 = z_fwd + 0.06f + (z_aft - z_fwd - 0.12f) * f1;
            float r0 = iva_cone_radius_at_z(c, z0) - 0.022f;
            float r1 = iva_cone_radius_at_z(c, z1) - 0.022f;
            Vec3f p0 = iva_v3(r0 * sa, y_center + r0 * ca, z0);
            Vec3f p1 = iva_v3(r1 * sa, y_center + r1 * ca, z1);
            Vec3f pm = iva_scale(iva_add(p0, p1), 0.5f);
            if (pm.y < -0.76f) continue;
            if (iva_point_in_any_window_cutout(iva, pm)) continue;
            sim_craft_add_strut(m, p0, p1, 0.015f, 6, SIM_TILE_STEEL);
        }
    }

    /* Forward Pressure Bulkhead Wall (surrounding the circular Docking Hatch opening) */
    {
        const uint32_t b_segs = 32U;
        const float r_in  = iva->hatch.radius_m - 0.01f;
        const float r_out = c->radius_fwd_m + 0.08f;
        Vec3f hc = iva->hatch.center;
        Vec3f ax = iva_v3(1.0f, 0.0f, 0.0f);
        Vec3f ay = iva_v3(0.0f, 1.0f, 0.0f);
        Vec3f az = iva_v3(0.0f, 0.0f, 1.0f); /* Facing aft toward pilot */
        for (uint32_t i = 0; i < b_segs; ++i) {
            float a0 = (float)(2.0 * SIM_PI * (double)i / (double)b_segs);
            float a1 = (float)(2.0 * SIM_PI * (double)(i + 1U) / (double)b_segs);
            Vec3f d0 = iva_v3(cosf(a0), sinf(a0), 0.0f);
            Vec3f d1 = iva_v3(cosf(a1), sinf(a1), 0.0f);
            Vec3f q0 = iva_add(hc, iva_scale(d0, r_in));
            Vec3f q1 = iva_add(hc, iva_scale(d0, r_out));
            Vec3f q2 = iva_add(hc, iva_scale(d1, r_out));
            Vec3f q3 = iva_add(hc, iva_scale(d1, r_in));
            /* Clamp upper bulkhead so it never blocks the upper forward windows */
            if (q1.y > 0.62f) q1.y = 0.62f;
            if (q2.y > 0.62f) q2.y = 0.62f;
            iva_add_quad_pbr(m, q0, q1, q2, q3, az, ax, SIM_TILE_HULL_WHITE, 0.0f, 0.0f, 1.0f, 1.0f);
        }
        /* Padded white insulation ring collar around the docking hatch frame */
        iva_add_ring_collar(m, iva_add(hc, iva_v3(0.0f, 0.0f, 0.025f)), ax, ay, az,
                            iva->hatch.radius_m + 0.02f, iva->hatch.radius_m + 0.14f, 0.045f,
                            24U, SIM_TILE_CRYO_TANK);
    }

    /* Cabin Floor Deck (gridded structural deck plates) & Aft Pressure Bulkhead */
    iva_add_box_euler(m, iva_v3(0.0f, -0.82f, -0.04f), iva_v3(2.90f, 0.06f, 2.08f),
                      0, 0, 0, SIM_TILE_INTERSTAGE);
    iva_add_box_euler(m, iva_v3(0.0f,  0.02f,  z_aft), iva_v3(3.40f, 2.20f, 0.08f),
                      0, 0, 0, SIM_TILE_CAPSULE);
}

/* 2. Round Forward Docking Hatch (Tunnel, 12 Latches, Eq Mechanism, Peephole & Placards) */
static void iva_build_docking_hatch(const SimIvaState *iva, SimCraftMesh *m) {
    const SimIvaHatchSpec *h = &iva->hatch;
    Vec3f ax = iva_v3(1.0f, 0.0f, 0.0f);
    Vec3f ay = iva_v3(0.0f, 1.0f, 0.0f);
    Vec3f az = iva_v3(0.0f, 0.0f, 1.0f);

    /* Recessed cylindrical docking tunnel barrel & milled titanium lip */
    Vec3f tun_c = iva_add(h->center, iva_v3(0.0f, 0.0f, -h->tunnel_depth_m * 0.5f));
    iva_add_ring_collar(m, tun_c, ax, ay, az, h->radius_m - 0.025f, h->radius_m + 0.035f,
                        h->tunnel_depth_m + 0.04f, 24U, SIM_TILE_STEEL);

    /* Inner pressure hatch door disc recessed inside the docking tunnel */
    Vec3f door_c = iva_add(h->center, iva_v3(0.0f, 0.0f, -h->tunnel_depth_m + 0.02f));
    iva_add_disc(m, door_c, ax, ay, az, h->radius_m - 0.02f, 24U, SIM_TILE_TOWER_WHT);
    /* Structural reinforcement spider ribs across hatch door */
    for (int k = 0; k < 3; ++k) {
        float ang = (float)(k * SIM_PI / 3.0);
        iva_add_box_euler(m, iva_add(door_c, iva_v3(0.0f, 0.0f, 0.014f)),
                          iva_v3((h->radius_m - 0.05f) * 2.0f, 0.026f, 0.020f),
                          0.0f, 0.0f, ang, SIM_TILE_STEEL);
    }

    /* 12 Radial Locking Latches / Dogs with Red-Tipped Release Dogs around Perimeter */
    for (uint32_t i = 0; i < h->latch_count; ++i) {
        float ang = (float)(2.0 * SIM_PI * (double)i / (double)h->latch_count);
        float ca = cosf(ang), sa = sinf(ang);
        Vec3f r_dir = iva_v3(ca, sa, 0.0f);
        Vec3f t_dir = iva_v3(-sa, ca, 0.0f);
        Vec3f lpos  = iva_add(h->center, iva_add(iva_scale(r_dir, h->radius_m - 0.015f),
                                                 iva_v3(0.0f, 0.0f, 0.026f)));
        /* Machined latch housing block */
        iva_add_box_basis(m, lpos, r_dir, t_dir, az, iva_v3(0.058f, 0.028f, 0.028f), SIM_TILE_STEEL);
        /* Locking cam bolt */
        Vec3f pin = iva_add(lpos, iva_scale(r_dir, -0.028f));
        iva_add_box_basis(m, pin, r_dir, t_dir, az, iva_v3(0.024f, 0.014f, 0.018f), SIM_TILE_NOZZLE);
        if (i % 3U == 0U) {
            /* High-vis red manual override dog every 90 deg */
            Vec3f dog = iva_add(lpos, iva_v3(0.0f, 0.0f, 0.018f));
            iva_add_box_basis(m, dog, r_dir, t_dir, az, iva_v3(0.030f, 0.012f, 0.014f), SIM_TILE_TOWER_RED);
        }
    }

    /* Central Docking Inspection Peephole (смотровой глазок) + Bezel */
    Vec3f peep_c = iva_add(door_c, iva_v3(0.0f, 0.045f, 0.024f));
    iva_add_ring_collar(m, peep_c, ax, ay, az,
                        h->viewport_radius_m, h->viewport_radius_m + 0.026f, 0.026f,
                        16U, SIM_TILE_STEEL);
    iva_add_disc(m, iva_add(peep_c, iva_v3(0.0f, 0.0f, -0.004f)), ax, ay, az,
                 h->viewport_radius_m, 16U, SIM_TILE_NOZZLE);

    /* Central Pressure Equalization Gearbox & T-Handle Crank */
    Vec3f eq_c = iva_add(door_c, iva_v3(0.0f, -0.145f, 0.032f));
    iva_add_ring_collar(m, eq_c, ax, ay, az, 0.012f, 0.055f, 0.032f, 12U, SIM_TILE_STEEL);
    iva_add_box_euler(m, iva_add(eq_c, iva_v3(0.045f, 0.0f, 0.024f)),
                      iva_v3(0.115f, 0.018f, 0.018f), 0, 0, 0.18f, SIM_TILE_TOWER_RED);
    iva_add_box_euler(m, iva_add(eq_c, iva_v3(-0.085f, 0.01f, 0.012f)),
                      iva_v3(0.042f, 0.024f, 0.020f), 0, 0, 0, SIM_TILE_ORANGE);

    /* Two Yellow-Black Hazard Placards ("DOCKING HATCH / KEEP CLEAR") flanking top of hatch */
    for (int p = 0; p < 2; ++p) {
        iva_add_box_euler(m, h->placard_pos[p], iva_v3(0.155f, 0.042f, 0.010f),
                          0, 0, 0, SIM_TILE_ORANGE);
        iva_add_box_euler(m, iva_add(h->placard_pos[p], iva_v3(0.0f, 0.0f, 0.0055f)),
                          iva_v3(0.135f, 0.028f, 0.003f), 0, 0, 0, SIM_TILE_INTERSTAGE);
    }
}

/* 3. Four Cast-Frame Orion Windows (Multi-layer Frame, Seal & 24 Perimeter Bolts Each = 96 Bolts) */
static void iva_build_windows(const SimIvaState *iva, SimCraftMesh *m) {
    for (uint32_t wi = 0; wi < SIM_IVA_WINDOW_COUNT; ++wi) {
        const SimIvaWindowSpec *w = &iva->windows[wi];
        Vec3f wr, wu, wn;
        iva_window_basis(w, &wr, &wu, &wn);

        float hw = w->width_m * 0.5f;
        float hh = w->height_m * 0.5f;
        float ft = w->frame_thick_m;
        float fd = w->frame_depth_m;

        /* 4 Main Cast White/Aluminum Frame Rails (Top, Bottom, Left, Right) */
        iva_add_box_basis(m, iva_add(w->center, iva_scale(wu,  hh + ft * 0.45f)), wr, wu, wn,
                          iva_v3(w->width_m + ft * 1.9f, ft, fd), SIM_TILE_TOWER_WHT);
        iva_add_box_basis(m, iva_add(w->center, iva_scale(wu, -hh - ft * 0.45f)), wr, wu, wn,
                          iva_v3(w->width_m + ft * 1.9f, ft, fd), SIM_TILE_TOWER_WHT);
        iva_add_box_basis(m, iva_add(w->center, iva_scale(wr, -hw - ft * 0.45f)), wr, wu, wn,
                          iva_v3(ft, w->height_m + ft * 0.2f, fd), SIM_TILE_TOWER_WHT);
        iva_add_box_basis(m, iva_add(w->center, iva_scale(wr,  hw + ft * 0.45f)), wr, wu, wn,
                          iva_v3(ft, w->height_m + ft * 0.2f, fd), SIM_TILE_TOWER_WHT);

        /* 4 Rounded/Chamfered Corner Gussets for authentic Orion cast-frame look */
        for (int cy = -1; cy <= 1; cy += 2) {
            for (int cx = -1; cx <= 1; cx += 2) {
                Vec3f cpos = iva_add(w->center,
                             iva_add(iva_scale(wr, (float)cx * (hw - 0.010f)),
                                     iva_scale(wu, (float)cy * (hh - 0.010f))));
                float c_ang = (cx * cy > 0) ? 0.7854f : -0.7854f;
                Vec3f gr = iva_norm(iva_add(iva_scale(wr, cosf(c_ang)), iva_scale(wu, sinf(c_ang))));
                Vec3f gu = iva_norm(iva_cross(wn, gr));
                iva_add_box_basis(m, cpos, gr, gu, wn,
                                  iva_v3(0.068f, 0.024f, fd * 0.92f), SIM_TILE_TOWER_WHT);
            }
        }

        /* Dark Inner Pressure-Seal Retainer Ring (recessed inside cast aluminum frame) */
        Vec3f seal_c = iva_sub(w->center, iva_scale(wn, fd * 0.16f));
        float st = 0.015f;
        iva_add_box_basis(m, iva_add(seal_c, iva_scale(wu,  hh)), wr, wu, wn,
                          iva_v3(w->width_m + st, st, fd * 0.65f), SIM_TILE_NOZZLE);
        iva_add_box_basis(m, iva_add(seal_c, iva_scale(wu, -hh)), wr, wu, wn,
                          iva_v3(w->width_m + st, st, fd * 0.65f), SIM_TILE_NOZZLE);
        iva_add_box_basis(m, iva_add(seal_c, iva_scale(wr, -hw)), wr, wu, wn,
                          iva_v3(st, w->height_m, fd * 0.65f), SIM_TILE_NOZZLE);
        iva_add_box_basis(m, iva_add(seal_c, iva_scale(wr,  hw)), wr, wu, wn,
                          iva_v3(st, w->height_m, fd * 0.65f), SIM_TILE_NOZZLE);

        /* 24 3D Perimeter Frame Bolts (7 top + 7 bottom + 5 left + 5 right = 24 bolts!) */
        float bx_span = hw + ft * 0.45f;
        float by_span = hh + ft * 0.45f;
        Vec3f bolt_z  = iva_scale(wn, fd * 0.52f);
        Vec3f bsize   = iva_v3(0.011f, 0.011f, 0.008f);
        for (int i = 0; i < 7; ++i) {
            float u = -1.0f + 2.0f * ((float)i / 6.0f);
            Vec3f bt = iva_add(w->center, iva_add(iva_scale(wr, u * bx_span), iva_add(iva_scale(wu,  by_span), bolt_z)));
            Vec3f bb = iva_add(w->center, iva_add(iva_scale(wr, u * bx_span), iva_add(iva_scale(wu, -by_span), bolt_z)));
            iva_add_box_basis(m, bt, wr, wu, wn, bsize, SIM_TILE_STEEL);
            iva_add_box_basis(m, bb, wr, wu, wn, bsize, SIM_TILE_STEEL);
        }
        for (int i = 1; i <= 5; ++i) {
            float v = -1.0f + 2.0f * ((float)i / 6.0f);
            Vec3f bl = iva_add(w->center, iva_add(iva_scale(wr, -bx_span), iva_add(iva_scale(wu, v * by_span), bolt_z)));
            Vec3f br = iva_add(w->center, iva_add(iva_scale(wr,  bx_span), iva_add(iva_scale(wu, v * by_span), bolt_z)));
            iva_add_box_basis(m, bl, wr, wu, wn, bsize, SIM_TILE_STEEL);
            iva_add_box_basis(m, br, wr, wu, wn, bsize, SIM_TILE_STEEL);
        }
    }
}

/* 4. Cable Harnesses with Black/Blue Ties + 4 Cabin LED Floodlights on Brackets */
static void iva_build_cables_and_lights(const SimIvaState *iva, SimCraftMesh *m) {
    /* Routed avionics cable harnesses + tie wraps + end connectors */
    for (uint32_t i = 0; i < iva->cable_count; ++i) {
        const SimIvaCableRun *cr = &iva->cables[i];
        sim_craft_add_strut(m, cr->p0, cr->p1, cr->radius_m, 6, SIM_TILE_NOZZLE);
        Vec3f dir = iva_sub(cr->p1, cr->p0);
        Vec3f ax  = iva_norm(dir);
        Vec3f up_ref = (fabsf(ax.y) > 0.9f) ? iva_v3(1.0f, 0.0f, 0.0f) : iva_v3(0.0f, 1.0f, 0.0f);
        Vec3f ay  = iva_norm(iva_cross(ax, up_ref));
        Vec3f az  = iva_norm(iva_cross(ax, ay));

        SimCraftTileId tie_tile = cr->blue_ties ? SIM_TILE_WATER : SIM_TILE_STEEL;
        for (uint32_t t = 0; t < cr->tie_count; ++t) {
            float f = ((float)t + 0.5f) / (float)cr->tie_count;
            Vec3f tp = iva_add(cr->p0, iva_scale(dir, f));
            iva_add_box_basis(m, tp, ax, ay, az,
                              iva_v3(0.012f, cr->radius_m * 2.55f, cr->radius_m * 2.55f), tie_tile);
        }
        /* Cylindrical bulkhead cannon-plug connectors at ends */
        iva_add_box_basis(m, cr->p0, ax, ay, az,
                          iva_v3(0.036f, cr->radius_m * 3.1f, cr->radius_m * 3.1f), SIM_TILE_STEEL);
        iva_add_box_basis(m, cr->p1, ax, ay, az,
                          iva_v3(0.036f, cr->radius_m * 3.1f, cr->radius_m * 3.1f), SIM_TILE_STEEL);
    }

    /* 4 LED Cabin Floodlights on Articulated Aluminum Brackets with Power Cords */
    for (uint32_t i = 0; i < SIM_IVA_FLOODLIGHT_COUNT; ++i) {
        const SimIvaFloodlightSpec *fl = &iva->floodlights[i];
        Vec3f az = iva_norm(fl->dir);
        Vec3f up_r = (fabsf(az.y) > 0.92f) ? iva_v3(0.0f, 0.0f, 1.0f) : iva_v3(0.0f, 1.0f, 0.0f);
        Vec3f ax = iva_norm(iva_cross(up_r, az));
        Vec3f ay = iva_norm(iva_cross(az, ax));

        /* Floodlight housing body */
        iva_add_box_basis(m, fl->pos, ax, ay, az, fl->size, SIM_TILE_TOWER_WHT);
        /* Articulated mounting bracket anchored into adjacent wall/ceiling */
        Vec3f wall_anchor = iva_sub(fl->pos, iva_scale(az, 0.095f));
        sim_craft_add_strut(m, wall_anchor, fl->pos, 0.010f, 6, SIM_TILE_STEEL);
        iva_add_box_basis(m, wall_anchor, ax, ay, az, iva_v3(0.055f, 0.038f, 0.014f), SIM_TILE_STEEL);
        /* Power cord loop */
        Vec3f cord_end = iva_add(wall_anchor, iva_scale(ax, 0.055f));
        sim_craft_add_strut(m, iva_add(fl->pos, iva_scale(ax, 0.065f)), cord_end, 0.0055f, 5, SIM_TILE_NOZZLE);
    }
}

/* 5. Suspended Honeywell Console Structural Frame & Milled Aluminum Suspension Struts */
static void iva_build_console_struts(const SimIvaState *iva, SimCraftMesh *m) {
    (void)iva;
    /* Heavy left & right tubular aluminum support trusses suspending console from bulkhead */
    const Vec3f strut_pairs[8][2] = {
        /* Left upper & lower diagonal tubular arms */
        { { -0.60f,  0.22f, -0.64f }, { -0.88f,  0.34f, -0.94f } },
        { { -0.60f, -0.22f, -0.58f }, { -0.84f, -0.42f, -0.94f } },
        { { -0.60f,  0.22f, -0.64f }, { -0.60f, -0.22f, -0.58f } },
        { { -0.58f, -0.22f, -0.58f }, { -0.66f, -0.44f, -0.34f } },
        /* Right upper & lower diagonal tubular arms */
        { {  0.60f,  0.22f, -0.64f }, {  0.88f,  0.34f, -0.94f } },
        { {  0.60f, -0.22f, -0.58f }, {  0.84f, -0.42f, -0.94f } },
        { {  0.60f,  0.22f, -0.64f }, {  0.60f, -0.22f, -0.58f } },
        { {  0.58f, -0.22f, -0.58f }, {  0.66f, -0.44f, -0.34f } }
    };
    for (int i = 0; i < 8; ++i) {
        sim_craft_add_strut(m, strut_pairs[i][0], strut_pairs[i][1], 0.019f, 8, SIM_TILE_STEEL);
        /* Machined clevis anchor blocks at both ends of primary struts */
        iva_add_box_euler(m, strut_pairs[i][0], iva_v3(0.048f, 0.048f, 0.048f), 0, 0, 0, SIM_TILE_TOWER_WHT);
        iva_add_box_euler(m, strut_pairs[i][1], iva_v3(0.056f, 0.056f, 0.036f), 0, 0, 0, SIM_TILE_STEEL);
    }

    /* Upper & lower structural crossbars of the suspended Honeywell console chassis */
    sim_craft_add_strut(m, iva_v3(-0.62f,  0.21f, -0.65f), iva_v3(0.62f,  0.21f, -0.65f), 0.022f, 8, SIM_TILE_STEEL);
    sim_craft_add_strut(m, iva_v3(-0.62f, -0.22f, -0.58f), iva_v3(0.62f, -0.22f, -0.58f), 0.022f, 8, SIM_TILE_STEEL);

    /* Glare shield brow & backplane structural skeleton (DU displays & 60+ switches mount here in IVA-2B) */
    iva_add_box_euler(m, iva_v3(0.0f,  0.205f, -0.635f), iva_v3(1.24f, 0.032f, 0.145f),
                      -0.06f, 0, 0, SIM_TILE_NOZZLE);
    iva_add_box_euler(m, iva_v3(0.0f, -0.020f, -0.675f), iva_v3(1.22f, 0.425f, 0.028f),
                      -0.22f, 0, 0, SIM_TILE_INTERSTAGE);
    /* Angled lower switch/rotary pedestal bridge above the round docking hatch */
    iva_add_box_euler(m, iva_v3(0.0f, -0.245f, -0.560f), iva_v3(1.16f, 0.105f, 0.036f),
                      -0.55f, 0, 0, SIM_TILE_NOZZLE);

    /* Pilot kneeboard mounting arm & rigid backing plate */
    sim_craft_add_strut(m, iva_v3(-0.56f, -0.34f, -0.44f), iva_v3(-0.36f, -0.35f, -0.36f),
                        0.011f, 6, SIM_TILE_STEEL);
    iva_add_box_basis(m,
                      iva_sub(iva_add(iva->kneeboard.plane.origin,
                                      iva_add(iva_scale(iva->kneeboard.plane.right, iva->kneeboard.plane.width * 0.5f),
                                              iva_scale(iva->kneeboard.plane.down,  iva->kneeboard.plane.height * 0.5f))),
                              iva_scale(iva->kneeboard.plane.normal, 0.008f)),
                      iva->kneeboard.plane.right,
                      iva_scale(iva->kneeboard.plane.down, -1.0f),
                      iva->kneeboard.plane.normal,
                      iva_v3(iva->kneeboard.plane.width + 0.020f, iva->kneeboard.plane.height + 0.022f, 0.012f),
                      SIM_TILE_INTERSTAGE);
}

/* 6. Commander & Pilot Crew Seats (Perforated Aluminum Backs, Blue Headrests, Straps & Armrests) */
static void iva_build_crew_seats(const SimIvaState *iva, SimCraftMesh *m) {
    for (uint32_t s = 0; s < SIM_IVA_SEAT_COUNT; ++s) {
        const SimIvaSeatSpec *st = &iva->seats[s];
        Vec3f o = st->origin;
        float w = st->width_m;
        float h = st->back_height_m;
        float rec = st->recline_rad;

        Vec3f ax = iva_v3(1.0f, 0.0f, 0.0f);
        Vec3f ay = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), rec, 0.0f, 0.0f));
        Vec3f az = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), rec, 0.0f, 0.0f));

        /* Shock-absorbing tubular seat floor struts (energy attenuation struts for splashdown!) */
        for (int sx = -1; sx <= 1; sx += 2) {
            sim_craft_add_strut(m,
                                iva_v3(o.x + (float)sx * w * 0.42f, -0.80f, o.z - 0.16f),
                                iva_v3(o.x + (float)sx * w * 0.42f,  o.y,   o.z - 0.12f),
                                0.018f, 6, SIM_TILE_STEEL);
            sim_craft_add_strut(m,
                                iva_v3(o.x + (float)sx * w * 0.42f, -0.80f, o.z + 0.18f),
                                iva_v3(o.x + (float)sx * w * 0.42f,  o.y + 0.12f, o.z + 0.22f),
                                0.018f, 6, SIM_TILE_STEEL);
        }

        /* Seat pan aluminum shell + dark cushion */
        iva_add_box_euler(m, iva_v3(o.x, o.y, o.z - 0.02f), iva_v3(w, 0.055f, 0.44f),
                          0.12f, 0, 0, SIM_TILE_STEEL);
        iva_add_box_euler(m, iva_v3(o.x, o.y + 0.042f, o.z - 0.02f), iva_v3(w - 0.04f, 0.038f, 0.40f),
                          0.12f, 0, 0, SIM_TILE_WATER);

        /* Contoured Aluminum Side Rails of Backrest */
        Vec3f back_base = iva_v3(o.x, o.y + 0.04f, o.z + 0.18f);
        for (int sx = -1; sx <= 1; sx += 2) {
            Vec3f rail_c = iva_add(back_base, iva_add(iva_scale(ax, (float)sx * w * 0.46f),
                                                      iva_scale(ay, h * 0.5f)));
            iva_add_box_basis(m, rail_c, ax, ay, az, iva_v3(0.036f, h, 0.055f), SIM_TILE_TOWER_WHT);
        }

        /* Perforated Aluminum Backrest Panel with Circular/Octagonal Lightening Holes! */
        uint32_t rows = st->hole_rows;
        uint32_t cols = st->hole_cols;
        float cell_w = (w - 0.08f) / (float)cols;
        float cell_h = (h - 0.14f) / (float)rows;
        for (uint32_t r = 0; r < rows; ++r) {
            float cy = 0.08f + ((float)r + 0.5f) * cell_h;
            /* Horizontal structural rib bar between hole rows */
            Vec3f hbar = iva_add(back_base, iva_scale(ay, cy - cell_h * 0.48f));
            iva_add_box_basis(m, hbar, ax, ay, az, iva_v3(w - 0.06f, 0.020f, 0.024f), SIM_TILE_TOWER_WHT);
            for (uint32_t c = 0; c < cols; ++c) {
                float cx = -(w - 0.08f) * 0.5f + ((float)c + 0.5f) * cell_w;
                Vec3f hc = iva_add(back_base, iva_add(iva_scale(ax, cx), iva_scale(ay, cy)));
                /* Milled octagonal lightening-hole ring collar (authentic Orion seat look!) */
                iva_add_ring_collar(m, hc, ax, ay, az,
                                    fminf(cell_w, cell_h) * 0.28f,
                                    fminf(cell_w, cell_h) * 0.44f,
                                    0.022f, 8U, SIM_TILE_TOWER_WHT);
            }
        }
        /* Top backrest crossbar */
        iva_add_box_basis(m, iva_add(back_base, iva_scale(ay, h)), ax, ay, az,
                          iva_v3(w, 0.038f, 0.048f), SIM_TILE_TOWER_WHT);

        /* Cushioned NASA Cobalt Blue Headrest with Side Bolsters */
        Vec3f head_c = iva_add(back_base, iva_add(iva_scale(ay, h + 0.105f), iva_scale(az, -0.028f)));
        iva_add_box_basis(m, head_c, ax, ay, az, iva_v3(0.24f, 0.17f, 0.085f), SIM_TILE_WATER);
        for (int sx = -1; sx <= 1; sx += 2) {
            Vec3f bol = iva_add(head_c, iva_add(iva_scale(ax, (float)sx * 0.125f), iva_scale(az, -0.025f)));
            iva_add_box_basis(m, bol, ax, ay, az, iva_v3(0.036f, 0.15f, 0.075f), SIM_TILE_WATER);
        }

        /* 4-Point Crew Harness Shoulder Straps + Rotary Quick-Release Buckle */
        for (int sx = -1; sx <= 1; sx += 2) {
            Vec3f st_c = iva_add(back_base, iva_add(iva_scale(ax, (float)sx * 0.115f),
                                            iva_add(iva_scale(ay, h * 0.52f), iva_scale(az, -0.032f))));
            iva_add_box_basis(m, st_c, ax, ay, az, iva_v3(0.044f, h * 0.84f, 0.010f), SIM_TILE_NOZZLE);
        }
        iva_add_box_euler(m, iva_v3(o.x, o.y + 0.14f, o.z - 0.06f), iva_v3(0.065f, 0.065f, 0.024f),
                          0, 0, 0, SIM_TILE_STEEL);

        /* Outboard Structural Armrest Console (mounts THC on left, RHC on right) */
        float out_sgn = st->is_commander ? -1.0f : 1.0f;
        Vec3f arm_c = iva_v3(o.x + out_sgn * (w * 0.52f), o.y + 0.26f, o.z - 0.18f);
        iva_add_box_euler(m, arm_c, iva_v3(0.145f, 0.065f, 0.52f), 0.06f, 0, 0, SIM_TILE_INTERSTAGE);
        /* Armrest elbow pad (blue fabric) */
        iva_add_box_euler(m, iva_v3(arm_c.x, arm_c.y + 0.042f, arm_c.z + 0.10f),
                          iva_v3(0.115f, 0.026f, 0.24f), 0.06f, 0, 0, SIM_TILE_WATER);
        /* Vertical armrest stanchion to floor */
        sim_craft_add_strut(m, iva_v3(arm_c.x, -0.80f, arm_c.z - 0.14f),
                            iva_v3(arm_c.x, arm_c.y - 0.02f, arm_c.z - 0.14f),
                            0.018f, 6, SIM_TILE_STEEL);
    }
}

/* 7. Honeywell 3x Vertical DU Housings (Milled Bezels, Corner Screws & 60 Bezel Button Sockets) */
static void iva_build_honeywell_dus(const SimIvaState *iva, SimCraftMesh *m) {
    for (uint32_t d = 0; d < SIM_IVA_DU_COUNT; ++d) {
        const SimIvaDuDisplay *du = &iva->dus[d];
        Vec3f r = du->screen.right;
        Vec3f u = iva_scale(du->screen.down, -1.0f);
        Vec3f n = du->screen.normal;

        float hw = du->housing_size.x * 0.5f;
        float hh = du->housing_size.y * 0.5f;
        float hd = du->housing_size.z;
        float sw = du->screen.width;
        float sh = du->screen.height;
        float rw = (du->housing_size.x - sw) * 0.5f;
        float rh = (du->housing_size.y - sh) * 0.5f;

        /* Recessed dark LCD backplate inside milled aluminum housing */
        Vec3f back_c = iva_sub(du->housing_center, iva_scale(n, hd * 0.25f));
        iva_add_box_basis(m, back_c, r, u, n, iva_v3(du->housing_size.x, du->housing_size.y, hd * 0.50f),
                          SIM_TILE_NOZZLE);

        /* 4 Milled Metallic Bezel Frame Rails creating a real deep recess around LCD glass */
        Vec3f front_c = iva_add(du->housing_center, iva_scale(n, hd * 0.25f));
        iva_add_box_basis(m, iva_add(front_c, iva_scale(u,  sh * 0.5f + rh * 0.5f)), r, u, n,
                          iva_v3(du->housing_size.x, rh, hd * 0.55f), SIM_TILE_STEEL);
        iva_add_box_basis(m, iva_add(front_c, iva_scale(u, -sh * 0.5f - rh * 0.5f)), r, u, n,
                          iva_v3(du->housing_size.x, rh, hd * 0.55f), SIM_TILE_STEEL);
        iva_add_box_basis(m, iva_add(front_c, iva_scale(r, -sw * 0.5f - rw * 0.5f)), r, u, n,
                          iva_v3(rw, sh + 0.002f, hd * 0.55f), SIM_TILE_STEEL);
        iva_add_box_basis(m, iva_add(front_c, iva_scale(r,  sw * 0.5f + rw * 0.5f)), r, u, n,
                          iva_v3(rw, sh + 0.002f, hd * 0.55f), SIM_TILE_STEEL);

        /* 4 Corner Socket-Head Mounting Screws on DU housing */
        Vec3f screw_z = iva_scale(n, hd * 0.54f);
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sx = -1; sx <= 1; sx += 2) {
                Vec3f sc = iva_add(du->housing_center,
                           iva_add(iva_scale(r, (float)sx * (hw - 0.011f)),
                           iva_add(iva_scale(u, (float)sy * (hh - 0.011f)), screw_z)));
                iva_add_box_basis(m, sc, r, u, n, iva_v3(0.009f, 0.009f, 0.006f), SIM_TILE_HULL_WHITE);
            }
        }

        /* 20 Recessed Tactile Bezel Button Collars around each DU perimeter (60 total) */
        for (uint32_t bi = 0; bi < SIM_IVA_DU_BEZEL_COUNT; ++bi) {
            const SimIvaBezelButton *bt = &du->buttons[bi];
            bool horiz = (bt->side >= 2);
            Vec3f bsz = horiz ? iva_v3(0.022f, 0.014f, 0.008f) : iva_v3(0.015f, 0.020f, 0.008f);
            iva_add_box_basis(m, iva_add(bt->pos, iva_scale(n, 0.003f)), r, u, n, bsz, SIM_TILE_INTERSTAGE);
        }
    }
}

/* 8. Switch Panel Sub-Plates, 64 Switch Bases, Metallic П-Shaped U-Guards & Annunciator Housings */
static void iva_build_switch_panels_static(const SimIvaState *iva, SimCraftMesh *m) {
    /* Two Vertical Inter-DU Recessed Switch Sub-Panel Faceplates */
    const float col_x[2]   = { -0.210f, 0.210f };
    const float col_yaw[2] = {  0.05f, -0.05f  };
    for (int c = 0; c < 2; ++c) {
        iva_add_box_euler(m, iva_v3(col_x[c], -0.015f, -0.642f), iva_v3(0.118f, 0.340f, 0.022f),
                          -0.22f, col_yaw[c], 0.0f, SIM_TILE_NOZZLE);
    }

    /* 6 Glare-Shield Caution & Warning Annunciator Recessed Housings */
    for (uint32_t i = 0; i < SIM_IVA_ANNUN_COUNT; ++i) {
        const SimIvaAnnunciator *an = &iva->annunciators[i];
        iva_add_box_euler(m, an->pos,
                          iva_v3(an->size.x + 0.012f, an->size.y + 0.010f, an->size.z),
                          -0.08f, 0.0f, 0.0f, SIM_TILE_STEEL);
    }

    /* 64 Physical Switch Mounts + Metallic П-Shaped Switch Guards (U-Guards) + Rotary Collars */
    for (uint32_t i = 0; i < iva->switch_count; ++i) {
        const SimIvaSwitchControl *sw = &iva->switches[i];
        /* Skip duplicate STAGE_FIRE base (shares housing with STAGE_GUARD) */
        if (sw->id == SIM_IVA_SW_STAGE_FIRE) continue;

        Vec3f ax = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));
        Vec3f ay = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));
        Vec3f az = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));

        if (sw->kind == SIM_IVA_SWK_GUARDED_STAGE) {
            /* High-vis yellow-orange hazard housing collar for guarded STAGE pyro button */
            iva_add_box_basis(m, iva_add(sw->pos, iva_scale(az, 0.008f)), ax, ay, az,
                              iva_v3(0.064f, 0.060f, 0.018f), SIM_TILE_ORANGE);
            /* Top hinge knuckle bracket for red flip-up cover */
            iva_add_box_basis(m, iva_add(sw->pos, iva_add(iva_scale(ay, 0.032f), iva_scale(az, 0.016f))),
                              ax, ay, az, iva_v3(0.044f, 0.009f, 0.012f), SIM_TILE_STEEL);
        } else if (sw->kind == SIM_IVA_SWK_ROTARY) {
            /* Machined circular detent bezel around rotary selector */
            iva_add_ring_collar(m, iva_add(sw->pos, iva_scale(az, 0.006f)), ax, ay, az,
                                0.016f, 0.024f, 0.010f, 10U, SIM_TILE_STEEL);
        } else if (sw->kind == SIM_IVA_SWK_PUSHBUTTON) {
            /* Recessed square bezel for Master Alarm Ack pushbutton */
            iva_add_box_basis(m, iva_add(sw->pos, iva_scale(az, 0.006f)), ax, ay, az,
                              iva_v3(0.028f, 0.024f, 0.012f), SIM_TILE_STEEL);
        } else if (sw->kind == SIM_IVA_SWK_BREAKER) {
            /* Circular circuit breaker collar nut */
            iva_add_box_basis(m, iva_add(sw->pos, iva_scale(az, 0.006f)), ax, ay, az,
                              iva_v3(0.014f, 0.014f, 0.012f), SIM_TILE_HULL_WHITE);
        } else {
            /* Threaded hex toggle bushing nut */
            iva_add_box_basis(m, iva_add(sw->pos, iva_scale(az, 0.005f)), ax, ay, az,
                              iva_v3(0.015f, 0.015f, 0.010f), SIM_TILE_HULL_WHITE);

            /* Authentic Orion Metallic П-Shaped Switch Guards flanking guarded toggles! */
            if (sw->has_u_guard) {
                for (int sg = -1; sg <= 1; sg += 2) {
                    Vec3f side_c = iva_add(sw->pos, iva_scale(ax, (float)sg * 0.0155f));
                    /* Vertical U-hoop post + top bridge cap */
                    iva_add_box_basis(m, iva_add(side_c, iva_scale(az, 0.014f)), ax, ay, az,
                                      iva_v3(0.0032f, 0.028f, 0.024f), SIM_TILE_TOWER_WHT);
                }
            }
        }
    }
}

/* 9. Static Gimbal Base Housings for Left THC (IJKLHN) & Right RHC (WASDQE) Controllers */
static void iva_build_controller_bases(const SimIvaState *iva, SimCraftMesh *m) {
    Vec3f ax = iva_v3(1.0f, 0.0f, 0.0f);
    Vec3f ay = iva_v3(0.0f, 1.0f, 0.0f);
    Vec3f az = iva_v3(0.0f, 0.0f, 1.0f);

    /* Left Armrest THC (Translational Hand Controller) Milled Aluminum Housing & Protective Guard Bar */
    Vec3f tb = iva->ctrl.thc_base;
    iva_add_box_euler(m, iva_v3(tb.x, tb.y - 0.045f, tb.z), iva_v3(0.115f, 0.068f, 0.145f),
                      0.06f, 0, 0, SIM_TILE_STEEL);
    iva_add_ring_collar(m, iva_v3(tb.x, tb.y - 0.005f, tb.z), ax, az, ay,
                        0.022f, 0.036f, 0.020f, 10U, SIM_TILE_NOZZLE);
    /* Protective tubular guard rail around THC base */
    sim_craft_add_strut(m, iva_v3(tb.x - 0.055f, tb.y - 0.02f, tb.z - 0.068f),
                        iva_v3(tb.x + 0.055f, tb.y - 0.02f, tb.z - 0.068f), 0.006f, 6, SIM_TILE_TOWER_WHT);

    /* Right Armrest RHC (Rotational Hand Controller) Gimbal Dome Housing & Palm Rest */
    Vec3f rb = iva->ctrl.rhc_base;
    iva_add_box_euler(m, iva_v3(rb.x, rb.y - 0.045f, rb.z), iva_v3(0.115f, 0.068f, 0.145f),
                      0.06f, 0, 0, SIM_TILE_STEEL);
    iva_add_ring_collar(m, iva_v3(rb.x, rb.y - 0.005f, rb.z), ax, az, ay,
                        0.026f, 0.042f, 0.024f, 12U, SIM_TILE_NOZZLE);
    /* Contoured palm rest cradle behind RHC joystick */
    iva_add_box_euler(m, iva_v3(rb.x, rb.y + 0.008f, rb.z + 0.058f), iva_v3(0.088f, 0.020f, 0.048f),
                      0.22f, 0, 0, SIM_TILE_WATER);
}

/* Emissive static accents: LED floodlight diffusers & subtle blue-violet window anti-glare edge */
static void iva_append_static_emissive(SimIvaState *iva) {
    /* 1. 4 LED Floodlight Diffusers */
    for (uint32_t i = 0; i < SIM_IVA_FLOODLIGHT_COUNT; ++i) {
        const SimIvaFloodlightSpec *fl = &iva->floodlights[i];
        float fmul = fl->enabled ? (0.20f + 0.80f * fl->intensity) : 0.08f;
        Vec3f az = iva_norm(fl->dir);
        Vec3f up_r = (fabsf(az.y) > 0.92f) ? iva_v3(0.0f, 0.0f, 1.0f) : iva_v3(0.0f, 1.0f, 0.0f);
        Vec3f ax = iva_norm(iva_cross(up_r, az));
        Vec3f ay = iva_norm(iva_cross(az, ax));
        Vec3f fc = iva_add(fl->pos, iva_scale(az, fl->size.z * 0.52f));
        float hw = fl->size.x * 0.42f;
        float hh = fl->size.y * 0.36f;
        Vec3f q0 = iva_add(fc, iva_add(iva_scale(ax, -hw), iva_scale(ay, -hh)));
        Vec3f q1 = iva_add(fc, iva_add(iva_scale(ax,  hw), iva_scale(ay, -hh)));
        Vec3f q2 = iva_add(fc, iva_add(iva_scale(ax,  hw), iva_scale(ay,  hh)));
        Vec3f q3 = iva_add(fc, iva_add(iva_scale(ax, -hw), iva_scale(ay,  hh)));
        iva_push_emissive_quad(iva, q0, q1, q2, q3,
                               fl->rgb[0] * fmul, fl->rgb[1] * fmul, fl->rgb[2] * fmul);
    }

    /* 2. Subtle Blue-Violet Anti-Glare Optical Coating Glint Lines inside all 4 Orion Windows */
    for (uint32_t wi = 0; wi < SIM_IVA_WINDOW_COUNT; ++wi) {
        const SimIvaWindowSpec *w = &iva->windows[wi];
        Vec3f wr, wu, wn;
        iva_window_basis(w, &wr, &wu, &wn);
        float hw = w->width_m * 0.485f;
        float hh = w->height_m * 0.485f;
        Vec3f gc = iva_sub(w->center, iva_scale(wn, w->frame_depth_m * 0.08f));
        Vec3f p0 = iva_add(gc, iva_add(iva_scale(wr, -hw), iva_scale(wu, -hh)));
        Vec3f p1 = iva_add(gc, iva_add(iva_scale(wr,  hw), iva_scale(wu, -hh)));
        Vec3f p2 = iva_add(gc, iva_add(iva_scale(wr,  hw), iva_scale(wu,  hh)));
        Vec3f p3 = iva_add(gc, iva_add(iva_scale(wr, -hw), iva_scale(wu,  hh)));
        float gr = w->glass_tint[0], gg = w->glass_tint[1], gb = w->glass_tint[2];
        iva_push_emissive_line(iva, p0, p1, gr, gg, gb);
        iva_push_emissive_line(iva, p1, p2, gr, gg, gb);
        iva_push_emissive_line(iva, p2, p3, gr, gg, gb);
        iva_push_emissive_line(iva, p3, p0, gr, gg, gb);
        /* Faint diagonal optical reflection streak in upper-left glass corner */
        Vec3f r0 = iva_add(gc, iva_add(iva_scale(wr, -hw * 0.85f), iva_scale(wu, hh * 0.35f)));
        Vec3f r1 = iva_add(gc, iva_add(iva_scale(wr, -hw * 0.20f), iva_scale(wu, hh * 0.88f)));
        iva_push_emissive_line(iva, r0, r1, gr * 0.85f, gg * 0.90f, gb * 1.15f);
    }
}

/* ============================================================================
 * Public Lifecycle, Camera Presets, Static Geometry & IVA-2B Placeholders
 * ============================================================================ */

bool sim_iva_init(SimIvaState *iva) {
    if (!iva) return false;
    memset(iva, 0, sizeof(*iva));
    iva->fov_y_deg          = 64.0;
    iva->target_fov_deg     = 64.0;
    iva->bus_a_on           = true;
    iva->bus_b_on           = true;
    iva->rcs_rot_on         = true;
    iva->rcs_trans_on       = true;
    iva->engine_armed       = true;
    iva->gear_deployed      = true;
    iva->cabin_lights       = true;
    iva->cabin_pressure_kpa = 101.3f;
    iva->mfd_tab            = SIM_IVA_MFD_ORBMAP;
    iva->last_view_cockpit  = mat4f_identity();
    iva->last_vp_cockpit    = mat4f_identity();
    iva->last_aspect        = 16.0f / 9.0f;

    iva->emissive_tri_verts  = (SimVertex *)calloc(SIM_IVA_MAX_EMISSIVE_VERTS, sizeof(SimVertex));
    iva->emissive_line_verts = (SimVertex *)calloc(SIM_IVA_MAX_EMISSIVE_LINES, sizeof(SimVertex));
    if (!iva->emissive_tri_verts || !iva->emissive_line_verts) {
        sim_iva_shutdown(iva);
        return false;
    }

    iva_init_layout(iva);
    sim_iva_reset_look(iva);
    return sim_iva_build_static_geometry(iva);
}

void sim_iva_shutdown(SimIvaState *iva) {
    if (!iva) return;
    sim_craft_mesh_free(&iva->static_mesh);
    sim_craft_mesh_free(&iva->dynamic_mesh);
    sim_craft_mesh_free(&iva->pbr_mesh);
    free(iva->emissive_tri_verts);
    free(iva->emissive_line_verts);
    memset(iva, 0, sizeof(*iva));
}

void sim_iva_set_view_preset(SimIvaState *iva, SimIvaViewPreset preset) {
    if (!iva) return;
    iva->view_preset = preset;
    switch (preset) {
    case SIM_IVA_VIEW_CONSOLE: /* Key 2: Close-up Honeywell 3x DU displays */
        iva->seat_eye_base    = iva_v3(0.00f,  0.02f, -0.02f);
        iva->target_yaw_rad   = 0.0;
        iva->target_pitch_rad = -0.10;
        iva->target_fov_deg   = 48.0;
        break;
    case SIM_IVA_VIEW_WINDOWS: /* Key 3: Looking up-forward through 2 upper windows */
        iva->seat_eye_base    = iva_v3(0.00f,  0.20f, -0.04f);
        iva->target_yaw_rad   = 0.0;
        iva->target_pitch_rad = 0.32;
        iva->target_fov_deg   = 60.0;
        break;
    case SIM_IVA_VIEW_HATCH_LOWER: /* Key 4: Forward Docking Hatch & lower console */
        iva->seat_eye_base    = iva_v3(0.00f, -0.08f,  0.06f);
        iva->target_yaw_rad   = 0.0;
        iva->target_pitch_rad = -0.44;
        iva->target_fov_deg   = 62.0;
        break;
    case SIM_IVA_VIEW_OVERVIEW: /* Key 1: Wide Orion Flight Deck Overview */
    default:
        iva->seat_eye_base    = iva_v3(-0.06f, 0.10f,  0.24f);
        iva->target_yaw_rad   = 0.0;
        iva->target_pitch_rad = -0.08;
        iva->target_fov_deg   = 64.0;
        break;
    }
}

void sim_iva_reset_look(SimIvaState *iva) {
    if (!iva) return;
    sim_iva_set_view_preset(iva, SIM_IVA_VIEW_OVERVIEW);
    iva->look_yaw_rad   = iva->target_yaw_rad;
    iva->look_pitch_rad = iva->target_pitch_rad;
    iva->fov_y_deg      = iva->target_fov_deg;
    iva->eye_local      = iva->seat_eye_base;
}

void sim_iva_mouse_look(SimIvaState *iva, double dx_px, double dy_px) {
    if (!iva) return;
    /* Wide free-look across all 4 Orion windows, hatch, side controllers & overhead */
    iva->target_yaw_rad   = iva_clampd(iva->target_yaw_rad   - dx_px * 0.0044, -1.75, 1.75);
    iva->target_pitch_rad = iva_clampd(iva->target_pitch_rad - dy_px * 0.0044, -1.05, 0.92);
    iva->look_yaw_rad     = iva->target_yaw_rad;
    iva->look_pitch_rad   = iva->target_pitch_rad;
}

void sim_iva_mouse_zoom(SimIvaState *iva, double wheel_y) {
    if (!iva) return;
    iva->target_fov_deg = iva_clampd(iva->target_fov_deg - wheel_y * 4.5, 28.0, 76.0);
}

bool sim_iva_build_static_geometry(SimIvaState *iva) {
    if (!iva) return false;
    iva->static_mesh.vertex_count = 0;
    iva->static_mesh.index_count  = 0;

    if (!sim_craft_mesh_reserve(&iva->static_mesh, 28672U, 57344U)) {
        return false;
    }

    iva_build_pressure_cone(iva, &iva->static_mesh);
    iva_build_docking_hatch(iva, &iva->static_mesh);
    iva_build_windows(iva, &iva->static_mesh);
    iva_build_cables_and_lights(iva, &iva->static_mesh);
    iva_build_console_struts(iva, &iva->static_mesh);
    iva_build_crew_seats(iva, &iva->static_mesh);
    iva_build_honeywell_dus(iva, &iva->static_mesh);
    iva_build_switch_panels_static(iva, &iva->static_mesh);
    iva_build_controller_bases(iva, &iva->static_mesh);

    iva->static_mesh_built = true;
    iva->static_mesh_version++;
    return (iva->static_mesh.index_count > 0);
}

static Vec3f iva_plane_pt(const SimIvaPlane3D *p, float u, float v) {
    return iva_add(p->origin, iva_add(iva_scale(p->right, u * p->width),
                                      iva_scale(p->down,  v * p->height)));
}

static const SimIvaSwitchControl *iva_find_switch_const(const SimIvaState *iva, uint16_t id) {
    for (uint32_t i = 0; i < iva->switch_count; ++i) {
        if (iva->switches[i].id == id) return &iva->switches[i];
    }
    return NULL;
}

void sim_iva_step(SimIvaState *iva, const SimWorld *w, const SimControlInput *ctl, double dt_real_s) {
    if (!iva) return;
    float dt = (float)iva_clampd(dt_real_s, 0.0, 0.05);
    iva->blink_phase_s += dt;
    float cam_slew = fminf(1.0f, dt * 10.0f);
    float ctl_slew = fminf(1.0f, dt * 15.0f);
    float sw_slew  = fminf(1.0f, dt * 18.0f);

    /* 1. Smooth head look & zoom interpolation for view presets 1..4 */
    iva->look_yaw_rad   += (iva->target_yaw_rad   - iva->look_yaw_rad)   * (double)cam_slew;
    iva->look_pitch_rad += (iva->target_pitch_rad - iva->look_pitch_rad) * (double)cam_slew;
    iva->fov_y_deg      += (iva->target_fov_deg   - iva->fov_y_deg)      * (double)cam_slew;

    /* 2. G-load helmet press-back + subtle engine/reentry cockpit vibration */
    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    const SimVessel *v = act ? &act->vessel : NULL;
    float g_back = v ? iva_clampf((float)v->g_force * 0.0040f, 0.0f, 0.025f) : 0.0f;
    float sh = v ? (float)fmax(v->cam_shake, w ? w->cam_shake_amp : 0.0) : 0.0f;
    float vx = (sh > 0.01f) ? (sinf(iva->blink_phase_s * 54.0f) * 0.006f * sh) : 0.0f;
    float vy = (sh > 0.01f) ? (cosf(iva->blink_phase_s * 67.0f) * 0.005f * sh) : 0.0f;
    Vec3f tgt_eye = iva_add(iva->seat_eye_base, iva_v3(vx, vy, g_back));
    iva->eye_local.x += (tgt_eye.x - iva->eye_local.x) * cam_slew;
    iva->eye_local.y += (tgt_eye.y - iva->eye_local.y) * cam_slew;
    iva->eye_local.z += (tgt_eye.z - iva->eye_local.z) * cam_slew;

    /* 3. Animate Side-Arm Controllers: Left THC (IJKLHN + throttle) & Right RHC (WASDQE) */
    float tgt_tx = ctl ? iva_clampf((float)ctl->trans_x, -1.0f, 1.0f) : 0.0f;
    float tgt_ty = ctl ? iva_clampf((float)ctl->trans_y, -1.0f, 1.0f) : 0.0f;
    float tgt_tz = ctl ? iva_clampf((float)ctl->trans_z, -1.0f, 1.0f) : 0.0f;
    iva->ctrl.thc_deflect.x += (tgt_tx - iva->ctrl.thc_deflect.x) * ctl_slew;
    iva->ctrl.thc_deflect.y += (tgt_ty - iva->ctrl.thc_deflect.y) * ctl_slew;
    iva->ctrl.thc_deflect.z += (tgt_tz - iva->ctrl.thc_deflect.z) * ctl_slew;

    float tgt_rp = ctl ? iva_clampf((float)ctl->pitch, -1.0f, 1.0f) : 0.0f;
    float tgt_ry = ctl ? iva_clampf((float)ctl->yaw,   -1.0f, 1.0f) : 0.0f;
    float tgt_rr = ctl ? iva_clampf((float)ctl->roll,  -1.0f, 1.0f) : 0.0f;
    iva->ctrl.rhc_pitch += (tgt_rp - iva->ctrl.rhc_pitch) * ctl_slew;
    iva->ctrl.rhc_yaw   += (tgt_ry - iva->ctrl.rhc_yaw)   * ctl_slew;
    iva->ctrl.rhc_roll  += (tgt_rr - iva->ctrl.rhc_roll)  * ctl_slew;

    float tgt_thr = v ? (float)iva_clampd(v->throttle, 0.0, 1.0) : 0.0f;
    iva->ctrl.throttle_anim += (tgt_thr - iva->ctrl.throttle_anim) * ctl_slew;

    iva->throttle_anim    = iva->ctrl.throttle_anim;
    iva->stick_pitch_anim = iva->ctrl.rhc_pitch;
    iva->stick_yaw_anim   = iva->ctrl.rhc_yaw;
    iva->stick_roll_anim  = iva->ctrl.rhc_roll;

    /* 4. Hinged Red STAGE Safety Cover auto-close timer & button spring return */
    if (iva->stage_cover_open) {
        iva->stage_cover_timer -= dt;
        if (iva->stage_cover_timer <= 0.0f) {
            iva->stage_cover_open = false;
            iva->stage_cover_timer = 0.0f;
        }
    }
    float cov_tgt = iva->stage_cover_open ? 1.0f : 0.0f;
    iva->stage_cover_anim += (cov_tgt - iva->stage_cover_anim) * fminf(1.0f, dt * 12.0f);
    iva->stage_btn_anim   *= fmaxf(0.0f, 1.0f - dt * 9.0f);

    /* 5. Sync 64 physical switches with live spacecraft avionics & smoothly slew animations */
    for (uint32_t i = 0; i < iva->switch_count; ++i) {
        SimIvaSwitchControl *sw = &iva->switches[i];
        switch (sw->id) {
        case SIM_IVA_SW_MAIN_BUS_A:   sw->state_on = iva->bus_a_on; break;
        case SIM_IVA_SW_MAIN_BUS_B:   sw->state_on = iva->bus_b_on; break;
        case SIM_IVA_SW_SAS_GNC:      if (v) sw->state_on = v->sas_damp; break;
        case SIM_IVA_SW_RCS_ROT:      if (act) sw->state_on = (act->rcs.enabled && iva->rcs_rot_on); break;
        case SIM_IVA_SW_RCS_TRANS:    if (act) sw->state_on = (act->rcs.enabled && iva->rcs_trans_on); break;
        case SIM_IVA_SW_ENG_ARM:      if (v) sw->state_on = (!v->engine_shutdown && iva->engine_armed); break;
        case SIM_IVA_SW_DROGUE_CHUTE:
            if (v) sw->state_on = (v->chute_state == SIM_CHUTE_ARMED || v->chute_state == SIM_CHUTE_REEFED ||
                                   v->chute_state == SIM_CHUTE_DEPLOYED);
            break;
        case SIM_IVA_SW_MAIN_CHUTE:
            if (v) sw->state_on = (v->chute_state == SIM_CHUTE_DEPLOYED);
            break;
        case SIM_IVA_SW_LANDING_GEAR: sw->state_on = iva->gear_deployed; break;
        case SIM_IVA_SW_CABIN_LIGHTS: sw->state_on = iva->cabin_lights; break;
        case SIM_IVA_SW_STAGE_GUARD:  sw->state_on = iva->stage_cover_open; break;
        case SIM_IVA_SW_STAGE_FIRE:   sw->state_on = (iva->stage_btn_anim > 0.1f); break;
        default: break;
        }

        if (sw->kind == SIM_IVA_SWK_ROTARY) {
            float denom = (sw->rotary_steps > 1) ? (float)(sw->rotary_steps - 1) : 1.0f;
            float rtgt = iva_clampf((float)sw->rotary_pos / denom, 0.0f, 1.0f);
            sw->anim += (rtgt - sw->anim) * sw_slew;
        } else if (sw->kind == SIM_IVA_SWK_PUSHBUTTON) {
            sw->anim *= fmaxf(0.0f, 1.0f - dt * 9.0f);
        } else {
            float tgt = sw->state_on ? 1.0f : 0.0f;
            sw->anim += (tgt - sw->anim) * sw_slew;
        }
    }

    /* Update DU display brightness & cabin floodlight level from physical rotary selectors */
    bool bus_ok = (iva->bus_a_on || iva->bus_b_on);
    const SimIvaSwitchControl *rot_brt = iva_find_switch_const(iva, SIM_IVA_SW_ROT_DU_BRIGHT);
    const SimIvaSwitchControl *rot_fld = iva_find_switch_const(iva, SIM_IVA_SW_ROT_FLOOD_LVL);
    float du_brt = bus_ok ? (0.35f + 0.65f * (rot_brt ? rot_brt->anim : 1.0f)) : 0.0f;
    float fl_lvl = (bus_ok && iva->cabin_lights) ? (0.25f + 0.75f * (rot_fld ? rot_fld->anim : 1.0f)) : 0.05f;
    for (uint32_t d = 0; d < SIM_IVA_DU_COUNT; ++d) {
        iva->dus[d].brightness = du_brt;
        for (uint32_t bi = 0; bi < SIM_IVA_DU_BEZEL_COUNT; ++bi) {
            iva->dus[d].buttons[bi].press_anim *= fmaxf(0.0f, 1.0f - dt * 11.0f);
        }
    }
    for (uint32_t f = 0; f < SIM_IVA_FLOODLIGHT_COUNT; ++f) {
        iva->floodlights[f].enabled   = (bus_ok && iva->cabin_lights);
        iva->floodlights[f].intensity = fl_lvl;
    }

    /* Sync legacy 5-switch mirror array */
    const SimIvaSwitchControl *s0 = iva_find_switch_const(iva, SIM_IVA_SW_SAS_GNC);
    const SimIvaSwitchControl *s1 = iva_find_switch_const(iva, SIM_IVA_SW_RCS_ROT);
    const SimIvaSwitchControl *s2 = iva_find_switch_const(iva, SIM_IVA_SW_DROGUE_CHUTE);
    const SimIvaSwitchControl *s3 = iva_find_switch_const(iva, SIM_IVA_SW_LANDING_GEAR);
    const SimIvaSwitchControl *s4 = iva_find_switch_const(iva, SIM_IVA_SW_CABIN_LIGHTS);
    iva->sw_anim[0] = s0 ? s0->anim : 0.0f;
    iva->sw_anim[1] = s1 ? s1->anim : 0.0f;
    iva->sw_anim[2] = s2 ? s2->anim : 0.0f;
    iva->sw_anim[3] = s3 ? s3->anim : 0.0f;
    iva->sw_anim[4] = s4 ? s4->anim : 0.0f;

    /* 6. Live Caution & Warning Annunciator Matrix (6 glare-shield lamps) + Kneeboard Phase */
    if (v) {
        int32_t cs = v->current_stage;
        double ffrac = (cs >= 0 && cs < v->bp.stage_count && v->bp.stage_fuel_cap_kg[cs] > 1.0)
                           ? (v->stage_fuel_kg[cs] / v->bp.stage_fuel_cap_kg[cs]) : 1.0;
        bool max_q   = (v->dyn_pressure_pa > 18000.0);
        bool tps_hot = (v->reentry_heat > 0.12 || v->thermal_load > 0.15);
        bool low_fl  = (v->stage_ignited && ffrac < 0.15);
        bool chute_w = (v->chute_state == SIM_CHUTE_CUT || v->chute_state == SIM_CHUTE_RIPPED ||
                        (v->state == SIM_FLIGHT_FLYING && v->altitude_m < 3500.0 &&
                         v->vert_speed_mps < -45.0 && v->chute_state == SIM_CHUTE_STOWED));
        bool chute_a = (v->chute_state == SIM_CHUTE_ARMED || v->chute_state == SIM_CHUTE_REEFED ||
                        v->chute_state == SIM_CHUTE_DEPLOYED);

        bool dock_rdy = false;
        const SimWorldEntity *tgt = w ? sim_world_target_const(w) : NULL;
        if (tgt && act) {
            double dist_m = vec3d_len(vec3d_sub(tgt->vessel.pos_m, v->pos_m));
            dock_rdy = (dist_m < 2500.0);
        }

        bool raw_master = (v->thermal_load > 0.30 || v->reentry_heat > 0.55 || chute_w ||
                           (low_fl && v->throttle > 0.1) || !bus_ok);
        if (!raw_master) {
            iva->master_alarm_acked = false;
        }

        iva->alarm_max_q      = max_q;
        iva->alarm_low_fuel   = low_fl;
        iva->alarm_chute_warn = chute_w;
        iva->alarm_master     = (raw_master && !iva->master_alarm_acked);

        iva->annunciators[SIM_IVA_ANNUN_MASTER_ALARM].lit = iva->alarm_master;
        iva->annunciators[SIM_IVA_ANNUN_MAX_Q].lit        = max_q;
        iva->annunciators[SIM_IVA_ANNUN_TPS_HEAT].lit     = tps_hot;
        iva->annunciators[SIM_IVA_ANNUN_LOW_FUEL].lit     = low_fl;
        iva->annunciators[SIM_IVA_ANNUN_CHUTE_ARM].lit    = (chute_a || chute_w);
        iva->annunciators[SIM_IVA_ANNUN_DOCK_READY].lit   = dock_rdy;

        /* Subtle cabin ECLSS pressure fluctuation around 101.3 kPa */
        iva->cabin_pressure_kpa = bus_ok ? (101.3f + 0.08f * sinf(iva->blink_phase_s * 0.7f)) : 99.8f;

        /* Auto-advance pilot kneeboard mission phase */
        if (v->state == SIM_FLIGHT_LANDED) {
            iva->kneeboard.active_phase = (v->met_s > 60.0) ? 4U : 0U;
        } else if (chute_a) {
            iva->kneeboard.active_phase = 4U;
        } else if (tps_hot || (v->vert_speed_mps < -80.0 && v->altitude_m < 85000.0)) {
            iva->kneeboard.active_phase = 3U;
        } else if (v->orbit.valid && !v->orbit.is_hyperbolic &&
                   (v->orbit.pe_m > w->solar.bodies[v->soi_body].radius_m + 60000.0)) {
            iva->kneeboard.active_phase = 2U;
        } else {
            iva->kneeboard.active_phase = 1U;
        }
    } else {
        iva->alarm_master = iva->alarm_max_q = iva->alarm_low_fuel = iva->alarm_chute_warn = false;
        for (uint32_t i = 0; i < SIM_IVA_ANNUN_COUNT; ++i) iva->annunciators[i].lit = false;
    }
}

void sim_iva_compute_camera(SimIvaState *iva, const SimWorld *w, float aspect,
                            Vec3d *out_world_cam_pos_m, Mat4f *out_world_view,
                            Mat4f *out_cockpit_view, Mat4f *out_cockpit_vp) {
    double cy = cos(iva->look_yaw_rad),   sy = sin(iva->look_yaw_rad);
    double cp = cos(iva->look_pitch_rad), sp = sin(iva->look_pitch_rad);
    Vec3d fwd_loc = vec3d_make(-sy * cp, sp, -cy * cp);
    Vec3d up_loc  = vec3d_make(0.0, 1.0, 0.0);

    Mat4f v_cockpit = mat4f_look_dir_origin(fwd_loc, up_loc);
    Mat4f v_cockpit_t = mat4f_mul(v_cockpit,
                                  mat4f_translate(-iva->eye_local.x, -iva->eye_local.y, -iva->eye_local.z));
    float safe_asp = (aspect > 0.1f) ? aspect : 1.77f;
    Mat4f proj_cockpit = mat4f_perspective_vk((float)(iva->fov_y_deg * SIM_DEG2RAD),
                                              safe_asp, 0.04f, 8.0f);
    Mat4f vp_cockpit = mat4f_mul(proj_cockpit, v_cockpit_t);

    iva->last_view_cockpit = v_cockpit_t;
    iva->last_vp_cockpit   = vp_cockpit;
    iva->last_aspect       = safe_asp;

    if (out_cockpit_view) *out_cockpit_view = v_cockpit_t;
    if (out_cockpit_vp)   *out_cockpit_vp   = vp_cockpit;

    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    if (act) {
        const SimVessel *v = &act->vessel;
        double top_y = v->bp.stage_top_y_m[v->bp.stage_count - 1] - sim_vessel_active_bottom_y(v);
        if (top_y < 2.5) top_y = 2.5;
        double seat_y = fmax(top_y - 2.0, 1.2);

        Vec3d c_right = quatd_rotate_vec3(v->att, vec3d_make(1.0, 0.0, 0.0));
        Vec3d c_up    = quatd_rotate_vec3(v->att, vec3d_make(0.0, 0.0, 1.0));
        Vec3d c_fwd   = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));

        Vec3d world_eye = vec3d_add(v->pos_m, vec3d_scale(c_fwd, seat_y));
        world_eye = vec3d_add(world_eye, vec3d_scale(c_right, (double)iva->eye_local.x));
        world_eye = vec3d_add(world_eye, vec3d_scale(c_up,    (double)iva->eye_local.y));
        world_eye = vec3d_add(world_eye, vec3d_scale(c_fwd,  -(double)iva->eye_local.z));

        Vec3d world_fwd = vec3d_add(vec3d_scale(c_right,  fwd_loc.x),
                          vec3d_add(vec3d_scale(c_up,     fwd_loc.y),
                                    vec3d_scale(c_fwd,   -fwd_loc.z)));
        if (out_world_cam_pos_m) *out_world_cam_pos_m = world_eye;
        if (out_world_view)      *out_world_view      = mat4f_look_dir_origin(world_fwd, c_up);
    } else {
        if (out_world_cam_pos_m) *out_world_cam_pos_m = vec3d_make(0.0, 0.0, 0.0);
        if (out_world_view)      *out_world_view      = v_cockpit;
    }
}

/* ============================================================================
 * STEP IVA-2B-2 Dynamic 3D Controls & Emissive Cockpit Indicators (60 FPS V3D)
 *   - 64 animated switches (toggle bats, knurled rotaries, breakers, Alarm PB)
 *   - Hinged red flip-up STAGE safety guard (0..104 deg) + illuminated plunger
 *   - 60 moving DU tactile bezel button caps
 *   - Animated Left Armrest THC (T-handle) & Right Armrest RHC (3-axis grip)
 *   - Emissive 3x DU LCD glass planes, 6 Caution/Warning lamps, LEDs & hover
 * ============================================================================ */

static void iva_build_dynamic_switches(const SimIvaState *iva, SimCraftMesh *m) {
    for (uint32_t i = 0; i < iva->switch_count; ++i) {
        const SimIvaSwitchControl *sw = &iva->switches[i];
        if (sw->id == SIM_IVA_SW_STAGE_FIRE) continue;

        Vec3f ax = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));
        Vec3f ay = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));
        Vec3f az = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));

        if (sw->kind == SIM_IVA_SWK_GUARDED_STAGE) {
            /* 1. Recessed red STAGE pushbutton plunger (depresses inward on press) */
            float push_d = 0.015f - iva->stage_btn_anim * 0.007f;
            Vec3f pl_c = iva_add(sw->pos, iva_scale(az, push_d));
            iva_add_box_basis(m, pl_c, ax, ay, az, iva_v3(0.036f, 0.034f, 0.014f), SIM_TILE_TOWER_RED);

            /* 2. Top-hinged red flip-up safety guard (0 deg closed -> 104 deg open!) */
            Vec3f hinge = iva_add(sw->pos, iva_add(iva_scale(ay, 0.032f), iva_scale(az, 0.022f)));
            float open_rad = iva->stage_cover_anim * 1.82f;
            float co = cosf(open_rad), so = sinf(open_rad);
            Vec3f cay = iva_norm(iva_add(iva_scale(ay, co), iva_scale(az, so)));
            Vec3f caz = iva_norm(iva_sub(iva_scale(az, co), iva_scale(ay, so)));

            Vec3f lid_c = iva_add(hinge, iva_add(iva_scale(cay, -0.032f), iva_scale(caz, 0.008f)));
            iva_add_box_basis(m, lid_c, ax, cay, caz, iva_v3(0.052f, 0.064f, 0.007f), SIM_TILE_TOWER_RED);
            /* Left & right protective cover cheeks */
            for (int sg = -1; sg <= 1; sg += 2) {
                Vec3f chk = iva_add(hinge, iva_add(iva_scale(ax, (float)sg * 0.024f),
                                           iva_add(iva_scale(cay, -0.032f), iva_scale(caz, -0.002f))));
                iva_add_box_basis(m, chk, ax, cay, caz, iva_v3(0.005f, 0.064f, 0.019f), SIM_TILE_TOWER_RED);
            }
        } else if (sw->kind == SIM_IVA_SWK_ROTARY) {
            /* Knurled rotary selector knob rotating -115 deg .. +115 deg around panel normal +az */
            float ang = (2.00f - sw->anim * 4.00f) * 0.50f; /* +1.0 rad .. -1.0 rad */
            float ca = cosf(ang), sa = sinf(ang);
            Vec3f rx = iva_add(iva_scale(ax, ca), iva_scale(ay, sa));
            Vec3f ry = iva_sub(iva_scale(ay, ca), iva_scale(ax, sa));
            Vec3f kc = iva_add(sw->pos, iva_scale(az, 0.016f));
            iva_add_box_basis(m, kc, rx, ry, az, iva_v3(0.022f, 0.022f, 0.018f), SIM_TILE_NOZZLE);
            /* White pointer bar across knob face */
            iva_add_box_basis(m, iva_add(kc, iva_add(iva_scale(ry, 0.004f), iva_scale(az, 0.010f))),
                              rx, ry, az, iva_v3(0.006f, 0.024f, 0.005f), SIM_TILE_HULL_WHITE);
        } else if (sw->kind == SIM_IVA_SWK_PUSHBUTTON) {
            float push_d = 0.014f - sw->anim * 0.006f;
            iva_add_box_basis(m, iva_add(sw->pos, iva_scale(az, push_d)), ax, ay, az,
                              iva_v3(0.021f, 0.017f, 0.012f), SIM_TILE_TOWER_RED);
        } else if (sw->kind == SIM_IVA_SWK_BREAKER) {
            /* Circuit breaker button: popped out when OFF, seated flush when ON */
            float ext = sw->state_on ? 0.010f : 0.019f;
            iva_add_box_basis(m, iva_add(sw->pos, iva_scale(az, ext)), ax, ay, az,
                              iva_v3(0.009f, 0.009f, 0.012f),
                              sw->state_on ? SIM_TILE_NOZZLE : SIM_TILE_TOWER_WHT);
        } else {
            /* Metallic toggle bat flipping smoothly DOWN (-0.52 rad) <-> UP (+0.52 rad) */
            float bat_ang = -0.52f + sw->anim * 1.04f;
            float cb = cosf(bat_ang), sb = sinf(bat_ang);
            Vec3f bay = iva_norm(iva_add(iva_scale(ay, cb), iva_scale(az, -sb)));
            Vec3f baz = iva_norm(iva_add(iva_scale(az, cb), iva_scale(ay,  sb)));
            Vec3f bat_c = iva_add(sw->pos, iva_scale(baz, 0.017f));
            iva_add_box_basis(m, bat_c, ax, bay, baz,
                              iva_v3(0.0055f, 0.0055f, 0.026f), SIM_TILE_HULL_WHITE);
        }
    }
}

static void iva_build_dynamic_bezel_buttons(const SimIvaState *iva, SimCraftMesh *m) {
    for (uint32_t d = 0; d < SIM_IVA_DU_COUNT; ++d) {
        const SimIvaDuDisplay *du = &iva->dus[d];
        Vec3f r = du->screen.right;
        Vec3f u = iva_scale(du->screen.down, -1.0f);
        Vec3f n = du->screen.normal;

        for (uint32_t bi = 0; bi < SIM_IVA_DU_BEZEL_COUNT; ++bi) {
            const SimIvaBezelButton *bt = &du->buttons[bi];
            bool horiz = (bt->side >= 2);
            bool hov = (iva->hover_detail.kind == SIM_IVA_HIT_DU_BEZEL_BTN &&
                        iva->hover_detail.du_id == (SimIvaDuId)d &&
                        iva->hover_detail.bezel_btn_idx == (int32_t)bi);
            float travel = 0.0085f - bt->press_anim * 0.0042f;
            Vec3f bsz = horiz ? iva_v3(0.018f, 0.010f, 0.007f) : iva_v3(0.011f, 0.016f, 0.007f);
            iva_add_box_basis(m, iva_add(bt->pos, iva_scale(n, travel)), r, u, n, bsz,
                              hov ? SIM_TILE_TOWER_WHT : SIM_TILE_NOZZLE);
        }
    }
}

static void iva_build_dynamic_controllers(const SimIvaState *iva, SimCraftMesh *m) {
    /* 1. Left Armrest THC (Translational Hand Controller — Orion T-Handle for IJKLHN + Throttle) */
    {
        Vec3f base = iva->ctrl.thc_base;
        /* Translate T-handle physically in 3D space with RCS linear translation & throttle */
        Vec3f shift = iva_v3(iva->ctrl.thc_deflect.x * 0.022f,
                             iva->ctrl.thc_deflect.z * 0.018f,
                             -iva->ctrl.thc_deflect.y * 0.024f - (iva->ctrl.throttle_anim - 0.5f) * 0.026f);
        Vec3f stem_top = iva_add(base, iva_add(iva_v3(0.0f, 0.092f, 0.0f), shift));
        Vec3f tilt_dir = iva_norm(iva_sub(stem_top, base));
        Vec3f tx = iva_v3(1.0f, 0.0f, 0.0f);
        Vec3f tz = iva_norm(iva_cross(tx, tilt_dir));
        Vec3f ty = tilt_dir;
        tx = iva_norm(iva_cross(ty, tz));

        /* Vertical stalk */
        Vec3f stem_mid = iva_scale(iva_add(base, stem_top), 0.5f);
        iva_add_box_basis(m, stem_mid, tx, ty, tz, iva_v3(0.016f, 0.095f, 0.016f), SIM_TILE_STEEL);
        /* Ergonomic horizontal T-bar grip */
        iva_add_box_basis(m, stem_top, tx, ty, tz, iva_v3(0.108f, 0.028f, 0.032f), SIM_TILE_NOZZLE);
        /* High-vis orange left/right grip end-caps & thumb push-button */
        iva_add_box_basis(m, iva_add(stem_top, iva_scale(tx,  0.056f)), tx, ty, tz,
                          iva_v3(0.010f, 0.026f, 0.030f), SIM_TILE_ORANGE);
        iva_add_box_basis(m, iva_add(stem_top, iva_scale(tx, -0.056f)), tx, ty, tz,
                          iva_v3(0.010f, 0.026f, 0.030f), SIM_TILE_STEEL);
        iva_add_box_basis(m, iva_add(stem_top, iva_add(iva_scale(ty, 0.016f), iva_scale(tx, 0.026f))),
                          tx, ty, tz, iva_v3(0.012f, 0.008f, 0.012f), SIM_TILE_TOWER_RED);
    }

    /* 2. Right Armrest RHC (Rotational Hand Controller — 3-Axis Orion Flight Joystick for WASDQE) */
    {
        Vec3f base = iva->ctrl.rhc_base;
        float rp = -iva->ctrl.rhc_pitch * 0.28f; /* Pitch forward/aft (+/- 16 deg) */
        float rr = -iva->ctrl.rhc_roll  * 0.26f; /* Bank left/right (+/- 15 deg) */
        float ry = -iva->ctrl.rhc_yaw   * 0.24f; /* Wrist twist (+/- 14 deg) */

        Vec3f rx = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), rp, ry, rr));
        Vec3f ry_ax = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), rp, ry, rr));
        Vec3f rz = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), rp, ry, rr));

        /* Gimbal shaft */
        Vec3f shaft_c = iva_add(base, iva_scale(ry_ax, 0.048f));
        iva_add_box_basis(m, shaft_c, rx, ry_ax, rz, iva_v3(0.018f, 0.088f, 0.018f), SIM_TILE_STEEL);
        /* Contoured pistol-style Orion flight grip */
        Vec3f grip_c = iva_add(base, iva_add(iva_scale(ry_ax, 0.118f), iva_scale(rz, 0.006f)));
        iva_add_box_basis(m, grip_c, rx, ry_ax, rz, iva_v3(0.036f, 0.105f, 0.044f), SIM_TILE_NOZZLE);
        /* Top thumb head plate + 4-way trim castle switch + red PTT/trigger button */
        Vec3f head_c = iva_add(base, iva_add(iva_scale(ry_ax, 0.174f), iva_scale(rz, -0.004f)));
        iva_add_box_basis(m, head_c, rx, ry_ax, rz, iva_v3(0.044f, 0.022f, 0.048f), SIM_TILE_STEEL);
        Vec3f hat_c  = iva_add(head_c, iva_add(iva_scale(ry_ax, 0.015f), iva_scale(rx, -0.008f)));
        iva_add_box_basis(m, hat_c, rx, ry_ax, rz, iva_v3(0.014f, 0.012f, 0.014f), SIM_TILE_TOWER_WHT);
        Vec3f trig_c = iva_add(grip_c, iva_add(iva_scale(ry_ax, 0.022f), iva_scale(rz, -0.026f)));
        iva_add_box_basis(m, trig_c, rx, ry_ax, rz, iva_v3(0.012f, 0.020f, 0.010f), SIM_TILE_TOWER_RED);
    }
}

static void iva_append_dynamic_emissive(SimIvaState *iva) {
    bool bus_ok = (iva->bus_a_on || iva->bus_b_on);
    bool blink_on = (fmodf(iva->blink_phase_s * 3.8f, 1.0f) < 0.55f);

    /* 1. Three Recessed Honeywell DU LCD Glass Backplanes & Glowing Frame Outlines */
    for (uint32_t d = 0; d < SIM_IVA_DU_COUNT; ++d) {
        const SimIvaDuDisplay *du = &iva->dus[d];
        const SimIvaPlane3D *pl = &du->screen;
        Vec3f off = iva_scale(pl->normal, 0.0015f);
        Vec3f q0 = iva_add(iva_plane_pt(pl, 0.0f, 0.0f), off);
        Vec3f q1 = iva_add(iva_plane_pt(pl, 1.0f, 0.0f), off);
        Vec3f q2 = iva_add(iva_plane_pt(pl, 1.0f, 1.0f), off);
        Vec3f q3 = iva_add(iva_plane_pt(pl, 0.0f, 1.0f), off);

        float br = du->brightness;
        iva_push_emissive_quad(iva, q0, q1, q2, q3,
                               0.016f * br + 0.004f,
                               0.032f * br + 0.006f,
                               0.056f * br + 0.010f);

        bool hov = (iva->hover_detail.kind == SIM_IVA_HIT_DU_SCREEN &&
                    iva->hover_detail.du_id == (SimIvaDuId)d);
        float er = hov ? 0.38f : (0.14f * br);
        float eg = hov ? 0.96f : (0.58f * br);
        float eb = hov ? 1.00f : (0.86f * br);
        iva_push_emissive_line(iva, q0, q1, er, eg, eb);
        iva_push_emissive_line(iva, q1, q2, er, eg, eb);
        iva_push_emissive_line(iva, q2, q3, er, eg, eb);
        iva_push_emissive_line(iva, q3, q0, er, eg, eb);
    }

    /* 2. Pilot Kneeboard / Cue Card Backlit Screen Plane */
    {
        const SimIvaPlane3D *kp = &iva->kneeboard.plane;
        Vec3f off = iva_scale(kp->normal, 0.0015f);
        Vec3f q0 = iva_add(iva_plane_pt(kp, 0.0f, 0.0f), off);
        Vec3f q1 = iva_add(iva_plane_pt(kp, 1.0f, 0.0f), off);
        Vec3f q2 = iva_add(iva_plane_pt(kp, 1.0f, 1.0f), off);
        Vec3f q3 = iva_add(iva_plane_pt(kp, 0.0f, 1.0f), off);
        float kb = bus_ok ? 0.85f : 0.20f;
        iva_push_emissive_quad(iva, q0, q1, q2, q3, 0.030f * kb, 0.044f * kb, 0.062f * kb);
        float kr = iva->kneeboard.hovered ? 0.98f : 0.28f;
        float kg = iva->kneeboard.hovered ? 0.84f : 0.66f;
        float kb_c = iva->kneeboard.hovered ? 0.28f : 0.88f;
        iva_push_emissive_line(iva, q0, q1, kr, kg, kb_c);
        iva_push_emissive_line(iva, q1, q2, kr, kg, kb_c);
        iva_push_emissive_line(iva, q2, q3, kr, kg, kb_c);
        iva_push_emissive_line(iva, q3, q0, kr, kg, kb_c);
    }

    /* 3. Six Glare-Shield Caution & Warning Annunciator Illuminated Lenses */
    for (uint32_t i = 0; i < SIM_IVA_ANNUN_COUNT; ++i) {
        const SimIvaAnnunciator *an = &iva->annunciators[i];
        Vec3f ax = iva_v3(1.0f, 0.0f, 0.0f);
        Vec3f ay = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), -0.08f, 0.0f, 0.0f));
        Vec3f az = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), -0.08f, 0.0f, 0.0f));

        float r = 0.055f, g = 0.060f, b = 0.068f;
        if (an->lit) {
            float mult = (an->blink && !blink_on) ? 0.34f : 1.00f;
            r = an->rgb_on[0] * mult;
            g = an->rgb_on[1] * mult;
            b = an->rgb_on[2] * mult;
        }
        float hw = an->size.x * 0.48f;
        float hh = an->size.y * 0.44f;
        Vec3f fc = iva_add(an->pos, iva_scale(az, an->size.z * 0.54f));
        Vec3f q0 = iva_add(fc, iva_add(iva_scale(ax, -hw), iva_scale(ay, -hh)));
        Vec3f q1 = iva_add(fc, iva_add(iva_scale(ax,  hw), iva_scale(ay, -hh)));
        Vec3f q2 = iva_add(fc, iva_add(iva_scale(ax,  hw), iva_scale(ay,  hh)));
        Vec3f q3 = iva_add(fc, iva_add(iva_scale(ax, -hw), iva_scale(ay,  hh)));
        iva_push_emissive_quad(iva, q0, q1, q2, q3, r, g, b);
    }

    /* 4. Status LED Jewels for Primary Switches + Glowing STAGE Pyro Face + Hover Highlight */
    for (uint32_t i = 0; i < iva->switch_count; ++i) {
        const SimIvaSwitchControl *sw = &iva->switches[i];
        if (sw->id == SIM_IVA_SW_STAGE_FIRE) continue;

        Vec3f ax = iva_norm(iva_rot_xyz(iva_v3(1.0f, 0.0f, 0.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));
        Vec3f ay = iva_norm(iva_rot_xyz(iva_v3(0.0f, 1.0f, 0.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));
        Vec3f az = iva_norm(iva_rot_xyz(iva_v3(0.0f, 0.0f, 1.0f), sw->tilt_rad, sw->yaw_rad, 0.0f));

        if (sw->id == SIM_IVA_SW_STAGE_GUARD) {
            /* Illuminated red STAGE pushbutton face underneath hinged safety guard */
            float glow = iva->stage_cover_open ? (blink_on ? 1.00f : 0.62f) : 0.24f;
            Vec3f pc = iva_add(sw->pos, iva_scale(az, 0.023f - iva->stage_btn_anim * 0.007f));
            Vec3f q0 = iva_add(pc, iva_add(iva_scale(ax, -0.015f), iva_scale(ay, -0.014f)));
            Vec3f q1 = iva_add(pc, iva_add(iva_scale(ax,  0.015f), iva_scale(ay, -0.014f)));
            Vec3f q2 = iva_add(pc, iva_add(iva_scale(ax,  0.015f), iva_scale(ay,  0.014f)));
            Vec3f q3 = iva_add(pc, iva_add(iva_scale(ax, -0.015f), iva_scale(ay,  0.014f)));
            iva_push_emissive_quad(iva, q0, q1, q2, q3, 1.00f * glow, 0.16f * glow, 0.10f * glow);
        } else if (sw->id < SIM_IVA_SW_FUNC_COUNT && sw->kind != SIM_IVA_SWK_ROTARY) {
            /* Small status LED jewel above each functional switch */
            Vec3f lc = iva_add(sw->pos, iva_add(iva_scale(ay, 0.015f), iva_scale(az, 0.012f)));
            bool lit = sw->state_on && (bus_ok || sw->id == SIM_IVA_SW_MAIN_BUS_A || sw->id == SIM_IVA_SW_MAIN_BUS_B);
            float lr = lit ? ((sw->id == SIM_IVA_SW_MASTER_ALARM_RST || sw->id == SIM_IVA_SW_ENG_ARM) ? 0.98f : 0.18f) : 0.08f;
            float lg = lit ? ((sw->id == SIM_IVA_SW_RCS_ROT || sw->id == SIM_IVA_SW_RCS_TRANS) ? 0.84f : 0.96f) : 0.09f;
            float lb = lit ? ((sw->id == SIM_IVA_SW_RCS_ROT || sw->id == SIM_IVA_SW_RCS_TRANS ||
                               sw->id == SIM_IVA_SW_CABIN_LIGHTS) ? 1.00f : 0.34f) : 0.11f;
            Vec3f q0 = iva_add(lc, iva_add(iva_scale(ax, -0.005f), iva_scale(ay, -0.0035f)));
            Vec3f q1 = iva_add(lc, iva_add(iva_scale(ax,  0.005f), iva_scale(ay, -0.0035f)));
            Vec3f q2 = iva_add(lc, iva_add(iva_scale(ax,  0.005f), iva_scale(ay,  0.0035f)));
            Vec3f q3 = iva_add(lc, iva_add(iva_scale(ax, -0.005f), iva_scale(ay,  0.0035f)));
            iva_push_emissive_quad(iva, q0, q1, q2, q3, lr, lg, lb);
        }

        /* Crisp amber highlight square around currently hovered 3D switch */
        if (iva->hover_detail.switch_idx == (int32_t)i ||
            (sw->id == SIM_IVA_SW_STAGE_GUARD &&
             (iva->hovered_hit == SIM_IVA_HIT_STAGE_COVER || iva->hovered_hit == SIM_IVA_HIT_STAGE_BTN))) {
            float hr = fmaxf(sw->hit_radius_m, 0.018f);
            Vec3f hc = iva_add(sw->pos, iva_scale(az, 0.024f));
            Vec3f p0 = iva_add(hc, iva_add(iva_scale(ax, -hr), iva_scale(ay, -hr)));
            Vec3f p1 = iva_add(hc, iva_add(iva_scale(ax,  hr), iva_scale(ay, -hr)));
            Vec3f p2 = iva_add(hc, iva_add(iva_scale(ax,  hr), iva_scale(ay,  hr)));
            Vec3f p3 = iva_add(hc, iva_add(iva_scale(ax, -hr), iva_scale(ay,  hr)));
            iva_push_emissive_line(iva, p0, p1, 1.00f, 0.86f, 0.24f);
            iva_push_emissive_line(iva, p1, p2, 1.00f, 0.86f, 0.24f);
            iva_push_emissive_line(iva, p2, p3, 1.00f, 0.86f, 0.24f);
            iva_push_emissive_line(iva, p3, p0, 1.00f, 0.86f, 0.24f);
        }
    }
}

void sim_iva_build_dynamic_geometry(SimIvaState *iva, const SimWorld *w) {
    (void)w;
    if (!iva) return;
    iva->dynamic_mesh.vertex_count = 0;
    iva->dynamic_mesh.index_count  = 0;
    iva->emissive_tri_count  = 0;
    iva->emissive_line_count = 0;

    if (!sim_craft_mesh_reserve(&iva->dynamic_mesh, 4096U, 8192U)) {
        return;
    }

    iva_build_dynamic_switches(iva, &iva->dynamic_mesh);
    iva_build_dynamic_bezel_buttons(iva, &iva->dynamic_mesh);
    iva_build_dynamic_controllers(iva, &iva->dynamic_mesh);

    iva_append_static_emissive(iva);
    iva_append_dynamic_emissive(iva);
}

void sim_iva_build_geometry(SimIvaState *iva, const SimWorld *w) {
    if (!iva) return;
    if (!iva->static_mesh_built) {
        sim_iva_build_static_geometry(iva);
    }
    sim_iva_build_dynamic_geometry(iva, w);
}

/* ============================================================================
 * STEP IVA-2B-3: Full 3D Raycast Picking (64 Switches, 60 Bezel Btns, 3 DUs, Kneeboard)
 * ============================================================================ */

static void iva_screen_ray(const SimIvaState *iva, float mx, float my, float win_w, float win_h,
                           Vec3f *out_ro, Vec3f *out_rd) {
    float ndc_x = (mx / fmaxf(win_w, 1.0f)) * 2.0f - 1.0f;
    float ndc_y = (my / fmaxf(win_h, 1.0f)) * 2.0f - 1.0f;
    float tan_h = tanf((float)(iva->fov_y_deg * 0.5 * SIM_DEG2RAD));
    float asp   = (win_h > 1.0f) ? (win_w / win_h) : iva->last_aspect;

    const float *m = iva->last_view_cockpit.m;
    Vec3f cam_r = iva_v3( m[0],  m[4],  m[8]);
    Vec3f cam_u = iva_v3( m[1],  m[5],  m[9]);
    Vec3f cam_f = iva_v3(-m[2], -m[6], -m[10]);

    Vec3f rd = iva_add(cam_f, iva_sub(iva_scale(cam_r, ndc_x * asp * tan_h),
                                      iva_scale(cam_u, ndc_y * tan_h)));
    *out_ro = iva->eye_local;
    *out_rd = iva_norm(rd);
}

static bool iva_ray_sphere(Vec3f ro, Vec3f rd, Vec3f c, float rad, float *out_t) {
    Vec3f oc = iva_sub(ro, c);
    float b = iva_dot(oc, rd);
    float cc = iva_dot(oc, oc) - rad * rad;
    float disc = b * b - cc;
    if (disc < 0.0f) return false;
    float t = -b - sqrtf(disc);
    if (t < 0.04f) return false;
    *out_t = t;
    return true;
}

static bool iva_ray_plane_uv(Vec3f ro, Vec3f rd, const SimIvaPlane3D *pl,
                             float *out_t, float *out_u, float *out_v) {
    float denom = iva_dot(rd, pl->normal);
    if (fabsf(denom) < 1e-5f) return false;
    float t = iva_dot(iva_sub(pl->origin, ro), pl->normal) / denom;
    if (t < 0.04f) return false;
    Vec3f hit = iva_add(ro, iva_scale(rd, t));
    Vec3f d   = iva_sub(hit, pl->origin);
    float u   = iva_dot(d, pl->right) / pl->width;
    float v   = iva_dot(d, pl->down)  / pl->height;
    if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f) return false;
    *out_t = t;
    *out_u = u;
    *out_v = v;
    return true;
}

static SimIvaHitKind iva_classify_switch_hit(const SimIvaState *iva, const SimIvaSwitchControl *sw) {
    switch (sw->id) {
    case SIM_IVA_SW_SAS_GNC:      return SIM_IVA_HIT_SW_SAS;
    case SIM_IVA_SW_RCS_ROT:
    case SIM_IVA_SW_RCS_TRANS:    return SIM_IVA_HIT_SW_RCS;
    case SIM_IVA_SW_DROGUE_CHUTE:
    case SIM_IVA_SW_MAIN_CHUTE:   return SIM_IVA_HIT_SW_CHUTE;
    case SIM_IVA_SW_LANDING_GEAR: return SIM_IVA_HIT_SW_GEAR;
    case SIM_IVA_SW_CABIN_LIGHTS: return SIM_IVA_HIT_SW_LIGHTS;
    case SIM_IVA_SW_STAGE_GUARD:
    case SIM_IVA_SW_STAGE_FIRE:
        return iva->stage_cover_open ? SIM_IVA_HIT_STAGE_BTN : SIM_IVA_HIT_STAGE_COVER;
    default:
        return SIM_IVA_HIT_SWITCH;
    }
}

static SimIvaHitResult iva_raycast_cockpit(const SimIvaState *iva, float mx, float my,
                                           float win_w, float win_h) {
    SimIvaHitResult res;
    memset(&res, 0, sizeof(res));
    res.kind          = SIM_IVA_HIT_NONE;
    res.switch_idx    = -1;
    res.bezel_btn_idx = -1;
    res.hit_dist_m    = 1.0e6f;

    Vec3f ro, rd;
    iva_screen_ray(iva, mx, my, win_w, win_h, &ro, &rd);

    /* 1. Check all 64 physical cockpit switches, rotaries, breakers & guarded STAGE */
    for (uint32_t i = 0; i < iva->switch_count; ++i) {
        const SimIvaSwitchControl *sw = &iva->switches[i];
        if (sw->id == SIM_IVA_SW_STAGE_FIRE) continue; /* Handled cleanly via STAGE_GUARD anchor */
        float t = 0.0f;
        if (iva_ray_sphere(ro, rd, sw->pos, sw->hit_radius_m, &t) && t < res.hit_dist_m) {
            res.hit_dist_m    = t;
            res.kind          = iva_classify_switch_hit(iva, sw);
            res.switch_idx    = (int32_t)i;
            res.bezel_btn_idx = -1;
        }
    }

    /* 2. Check all 60 physical DU bezel buttons (20 per DU) */
    for (uint32_t d = 0; d < SIM_IVA_DU_COUNT; ++d) {
        const SimIvaDuDisplay *du = &iva->dus[d];
        for (uint32_t bi = 0; bi < SIM_IVA_DU_BEZEL_COUNT; ++bi) {
            float t = 0.0f;
            if (iva_ray_sphere(ro, rd, du->buttons[bi].pos, 0.0135f, &t) && t < res.hit_dist_m) {
                res.hit_dist_m    = t;
                res.kind          = SIM_IVA_HIT_DU_BEZEL_BTN;
                res.du_id         = (SimIvaDuId)d;
                res.bezel_btn_idx = (int32_t)bi;
                res.switch_idx    = -1;
            }
        }
    }

    /* 3. Check the 3 Honeywell DU LCD display planes */
    for (uint32_t d = 0; d < SIM_IVA_DU_COUNT; ++d) {
        float t = 0.0f, u = 0.0f, v = 0.0f;
        if (iva_ray_plane_uv(ro, rd, &iva->dus[d].screen, &t, &u, &v) && t < res.hit_dist_m) {
            res.hit_dist_m    = t;
            res.kind          = SIM_IVA_HIT_DU_SCREEN;
            res.du_id         = (SimIvaDuId)d;
            res.screen_u      = u;
            res.screen_v      = v;
            res.switch_idx    = -1;
            res.bezel_btn_idx = -1;
        }
    }

    /* 4. Check Pilot Kneeboard / Cue Card tablet */
    {
        float t = 0.0f, u = 0.0f, v = 0.0f;
        if (iva_ray_plane_uv(ro, rd, &iva->kneeboard.plane, &t, &u, &v) && t < res.hit_dist_m) {
            res.hit_dist_m    = t;
            res.kind          = SIM_IVA_HIT_KNEEBOARD;
            res.screen_u      = u;
            res.screen_v      = v;
            res.switch_idx    = -1;
            res.bezel_btn_idx = -1;
        }
    }

    return res;
}

SimIvaHitKind sim_iva_update_hover(SimIvaState *iva, float mx, float my, float win_w, float win_h) {
    if (!iva) return SIM_IVA_HIT_NONE;
    SimIvaHitResult hr = iva_raycast_cockpit(iva, mx, my, win_w, win_h);
    iva->hover_detail = hr;
    iva->hovered_hit  = hr.kind;

    iva->mfd_hover = (hr.kind == SIM_IVA_HIT_DU_SCREEN && hr.du_id == SIM_IVA_DU_CENTER);
    iva->mfd_hover_u = iva->mfd_hover ? hr.screen_u : 0.0f;
    iva->mfd_hover_v = iva->mfd_hover ? hr.screen_v : 0.0f;

    iva->kneeboard.hovered = (hr.kind == SIM_IVA_HIT_KNEEBOARD);
    iva->kneeboard.hover_u = iva->kneeboard.hovered ? hr.screen_u : 0.0f;
    iva->kneeboard.hover_v = iva->kneeboard.hovered ? hr.screen_v : 0.0f;

    if (hr.kind == SIM_IVA_HIT_STAGE_COVER) {
        snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "[LMB] FLIP UP RED STAGE GUARD");
    } else if (hr.kind == SIM_IVA_HIT_STAGE_BTN) {
        snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "[LMB] FIRE STAGE PYRO!");
    } else if (hr.switch_idx >= 0 && (uint32_t)hr.switch_idx < iva->switch_count) {
        const SimIvaSwitchControl *sw = &iva->switches[hr.switch_idx];
        if (sw->kind == SIM_IVA_SWK_ROTARY) {
            snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "%s (%d/%d)",
                     sw->tooltip, sw->rotary_pos + 1, sw->rotary_steps);
        } else {
            snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "%s [%s]",
                     sw->tooltip, sw->state_on ? "ON" : "OFF");
        }
    } else if (hr.kind == SIM_IVA_HIT_DU_BEZEL_BTN && hr.bezel_btn_idx >= 0 &&
               (uint32_t)hr.bezel_btn_idx < SIM_IVA_DU_BEZEL_COUNT) {
        static const char *du_names[3] = { "LEFT DU", "CTR DU", "RIGHT DU" };
        snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "[LMB] %s KEY: %s",
                 du_names[hr.du_id], iva->dus[hr.du_id].buttons[hr.bezel_btn_idx].label);
    } else if (hr.kind == SIM_IVA_HIT_DU_SCREEN) {
        if (hr.du_id == SIM_IVA_DU_LEFT) {
            snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "[LMB] LEFT DU: PFD / ATTITUDE");
        } else if (hr.du_id == SIM_IVA_DU_CENTER) {
            snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "[LMB] CENTER DU: ORBIT MAP / GNC");
        } else {
            snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "[LMB] RIGHT DU: PROPULSION / ECLSS");
        }
    } else if (hr.kind == SIM_IVA_HIT_KNEEBOARD) {
        snprintf(iva->hover_tooltip, sizeof(iva->hover_tooltip), "[LMB] CREW CUE CARD / VIEW PRESETS");
    } else {
        iva->hover_tooltip[0] = '\0';
    }
    return hr.kind;
}

static void iva_set_node_at_ap(SimIvaState *iva, SimWorld *w, SimGncState *gnc) {
    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    if (!gnc || !act || !act->vessel.orbit.valid) return;
    double M = fmod(act->vessel.orbit.M_rad, 2.0 * SIM_PI);
    if (M < 0.0) M += 2.0 * SIM_PI;
    double dM = SIM_PI - M;
    if (dM <= 0.02) dM += 2.0 * SIM_PI;
    double dt_ap = dM / fmax(act->vessel.orbit.n_rads, 1e-9);
    sim_gnc_set_node_from_click(gnc, w, dt_ap);
    gnc->open = false; /* Keep cockpit unobstructed — show inside CENTER DU! */
    iva->mfd_tab = SIM_IVA_MFD_MANV;
}

static SimIvaEventKind iva_handle_center_du_click(SimIvaState *iva, SimWorld *w, SimGncState *gnc,
                                                  float u, float v) {
    /* Top tab bar: v <= 0.14 (ORBMAP | ASCENT | MANV | DOCK) */
    if (v <= 0.14f) {
        int tab = (int)(u * 4.0f);
        if (tab < 0) tab = 0;
        if (tab > 3) tab = 3;
        iva->mfd_tab = (SimIvaMfdTab)tab;
        return SIM_IVA_EVT_MFD_CLICK;
    }
    if (!gnc || !w) return SIM_IVA_EVT_MFD_CLICK;

    if (iva->mfd_tab == SIM_IVA_MFD_ORBMAP) {
        if (v >= 0.80f) {
            if (u < 0.34f) {
                iva_set_node_at_ap(iva, w, gnc);
            } else if (u < 0.67f) {
                gnc->hold_mode = SIM_HOLD_PROGRADE;
                gnc->mode = SIM_GNC_ATTITUDE;
            } else {
                gnc->hold_mode = SIM_HOLD_RETROGRADE;
                gnc->mode = SIM_GNC_ATTITUDE;
            }
        }
        return SIM_IVA_EVT_MFD_CLICK;
    }

    if (iva->mfd_tab == SIM_IVA_MFD_ASCENT) {
        if (v >= 0.28f && v <= 0.46f) {
            if (u >= 0.54f && u < 0.76f) gnc->asc_target_ap_km = iva_clampd(gnc->asc_target_ap_km - 20.0, 80.0, 2000.0);
            else if (u >= 0.76f)         gnc->asc_target_ap_km = iva_clampd(gnc->asc_target_ap_km + 20.0, 80.0, 2000.0);
        } else if (v >= 0.48f && v <= 0.64f) {
            if (u < 0.50f) gnc->asc_auto_stage = !gnc->asc_auto_stage;
            else           gnc->asc_auto_circ  = !gnc->asc_auto_circ;
        } else if (v >= 0.74f) {
            if (u < 0.56f) {
                gnc->mode = SIM_GNC_ASCENT;
                gnc->asc_phase = SIM_ASC_VERTICAL;
            } else {
                sim_gnc_abort(gnc);
            }
        }
        return SIM_IVA_EVT_MFD_CLICK;
    }

    if (iva->mfd_tab == SIM_IVA_MFD_MANV) {
        /* Full 3-axis 3D Maneuver Editing inside Orion CENTER DU: PRO, NRM, RAD */
        if (v >= 0.16f && v < 0.30f) {
            if (u >= 0.54f && u < 0.77f) { gnc->node_dv_pro_mps -= 50.0; gnc->node_active = true; }
            else if (u >= 0.77f)         { gnc->node_dv_pro_mps += 50.0; gnc->node_active = true; }
            sim_gnc_recompute_solutions(gnc, w);
        } else if (v >= 0.30f && v < 0.44f) {
            if (u >= 0.54f && u < 0.77f) { gnc->node_dv_nrm_mps -= 25.0; gnc->node_active = true; }
            else if (u >= 0.77f)         { gnc->node_dv_nrm_mps += 25.0; gnc->node_active = true; }
            sim_gnc_recompute_solutions(gnc, w);
        } else if (v >= 0.44f && v < 0.58f) {
            if (u >= 0.54f && u < 0.77f) { gnc->node_dv_rad_mps -= 25.0; gnc->node_active = true; }
            else if (u >= 0.77f)         { gnc->node_dv_rad_mps += 25.0; gnc->node_active = true; }
            sim_gnc_recompute_solutions(gnc, w);
        } else if (v >= 0.60f && v < 0.74f) {
            if (u < 0.34f) {
                sim_gnc_plan_3d_transfer(gnc, w);
                gnc->open = false;
            } else if (u < 0.67f) {
                iva_set_node_at_ap(iva, w, gnc);
            } else {
                gnc->node_dv_pro_mps = gnc->node_dv_nrm_mps = gnc->node_dv_rad_mps = 0.0;
                gnc->node_active = false;
                gnc->node_burning = false;
                if (gnc->mode == SIM_GNC_MANEUVER) gnc->mode = SIM_GNC_OFF;
                sim_gnc_recompute_solutions(gnc, w);
            }
        } else if (v >= 0.75f) {
            if (u < 0.56f) {
                gnc->node_active = true;
                gnc->node_burning = false;
                gnc->mode = SIM_GNC_MANEUVER;
                sim_gnc_recompute_solutions(gnc, w);
            } else {
                sim_gnc_abort(gnc);
            }
        }
        return SIM_IVA_EVT_MFD_CLICK;
    }

    /* SIM_IVA_MFD_DOCK */
    if (v >= 0.46f && v <= 0.66f) {
        if (u < 0.34f)      { gnc->hold_mode = SIM_HOLD_PROGRADE;   gnc->mode = SIM_GNC_ATTITUDE; }
        else if (u < 0.67f) { gnc->hold_mode = SIM_HOLD_RETROGRADE; gnc->mode = SIM_GNC_ATTITUDE; }
        else                { gnc->mode = SIM_GNC_LANDING; gnc->land_burning = false; }
    } else if (v >= 0.74f) {
        if (u < 0.58f) {
            sim_gnc_dock_target(gnc, w);
            gnc->open = false;
        } else {
            sim_gnc_abort(gnc);
        }
    }
    return SIM_IVA_EVT_MFD_CLICK;
}

static SimIvaEventKind iva_handle_bezel_click(SimIvaState *iva, SimWorld *w, SimGncState *gnc,
                                              SimIvaDuId du_id, int32_t bi) {
    if (bi < 0 || (uint32_t)bi >= SIM_IVA_DU_BEZEL_COUNT) return SIM_IVA_EVT_NONE;
    SimIvaBezelButton *bt = &iva->dus[du_id].buttons[bi];
    bt->press_anim = 1.0f;
    SimWorldEntity *act = w ? sim_world_active(w) : NULL;

    if (du_id == SIM_IVA_DU_CENTER && gnc) {
        /* Top 4 & Left 0..3 switch tabs; Right 6..11 & Bottom 16..19 operate GNC directly */
        if (bi == 0 || bi == 12)      iva->mfd_tab = SIM_IVA_MFD_ORBMAP;
        else if (bi == 1 || bi == 13) iva->mfd_tab = SIM_IVA_MFD_ASCENT;
        else if (bi == 2 || bi == 14) iva->mfd_tab = SIM_IVA_MFD_MANV;
        else if (bi == 3 || bi == 15) iva->mfd_tab = SIM_IVA_MFD_DOCK;
        else if (bi == 4)             gnc->asc_target_ap_km = iva_clampd(gnc->asc_target_ap_km + 25.0, 80.0, 2000.0);
        else if (bi == 5)             gnc->asc_target_ap_km = iva_clampd(gnc->asc_target_ap_km - 25.0, 80.0, 2000.0);
        else if (bi == 6) { gnc->node_dv_pro_mps += 50.0; gnc->node_active = true; sim_gnc_recompute_solutions(gnc, w); }
        else if (bi == 7) { gnc->node_dv_pro_mps -= 50.0; gnc->node_active = true; sim_gnc_recompute_solutions(gnc, w); }
        else if (bi == 8) { iva_set_node_at_ap(iva, w, gnc); }
        else if (bi == 9) {
            if (iva->mfd_tab == SIM_IVA_MFD_ASCENT) { gnc->mode = SIM_GNC_ASCENT; gnc->asc_phase = SIM_ASC_VERTICAL; }
            else { gnc->node_active = true; gnc->node_burning = false; gnc->mode = SIM_GNC_MANEUVER; sim_gnc_recompute_solutions(gnc, w); }
        } else if (bi == 10) { sim_gnc_abort(gnc); }
        else if (bi == 11) {
            gnc->node_dv_pro_mps = gnc->node_dv_nrm_mps = gnc->node_dv_rad_mps = 0.0;
            gnc->node_active = false;
            sim_gnc_recompute_solutions(gnc, w);
        } else if (bi == 16) { gnc->hold_mode = SIM_HOLD_PROGRADE;   gnc->mode = SIM_GNC_ATTITUDE; }
        else if (bi == 17)   { gnc->hold_mode = SIM_HOLD_RETROGRADE; gnc->mode = SIM_GNC_ATTITUDE; }
        else if (bi == 18)   { gnc->mode = SIM_GNC_LANDING; gnc->land_burning = false; }
        else if (bi == 19)   { sim_gnc_dock_target(gnc, w); gnc->open = false; }
    } else if (du_id == SIM_IVA_DU_LEFT) {
        if (bi == 16 && act)       act->vessel.sas_damp = !act->vessel.sas_damp;
        else if (bi == 17 && act)  act->rcs.enabled = !act->rcs.enabled;
        else if (bi == 18 && gnc)  { gnc->hold_mode = SIM_HOLD_PROGRADE; gnc->mode = SIM_GNC_ATTITUDE; }
        else if (bi == 19 && gnc)  { gnc->hold_mode = SIM_HOLD_RETROGRADE; gnc->mode = SIM_GNC_ATTITUDE; }
        else if (bi == 15) {
            for (uint32_t i = 0; i < iva->switch_count; ++i) {
                if (iva->switches[i].id == SIM_IVA_SW_ROT_DU_BRIGHT) {
                    iva->switches[i].rotary_pos = (iva->switches[i].rotary_pos + 1) % iva->switches[i].rotary_steps;
                    break;
                }
            }
        }
    } else if (du_id == SIM_IVA_DU_RIGHT) {
        if (bi == 6)       iva->bus_a_on = !iva->bus_a_on;
        else if (bi == 7)  iva->bus_b_on = !iva->bus_b_on;
        else if (bi == 16) sim_world_toggle_engine_active(w);
        else if (bi == 17) sim_world_deploy_chute_active(w);
        else if (bi == 18) sim_world_deploy_chute_active(w);
        else if (bi == 19) { iva->master_alarm_acked = true; iva->alarm_master = false; }
    }
    return SIM_IVA_EVT_BEZEL_CLICK;
}

SimIvaEventKind sim_iva_handle_click(SimIvaState *iva, SimWorld *w, SimGncState *gnc,
                                     float mx, float my, float win_w, float win_h) {
    if (!iva || !w) return SIM_IVA_EVT_NONE;
    SimIvaHitResult hr = iva_raycast_cockpit(iva, mx, my, win_w, win_h);
    SimWorldEntity *act = sim_world_active(w);

    /* 1. Guarded STAGE Safety Cover & Illuminated Pyro Button */
    if (hr.kind == SIM_IVA_HIT_STAGE_COVER) {
        iva->stage_cover_open  = true;
        iva->stage_cover_timer = 5.5f;
        fprintf(stdout, "[ORION IVA] STAGE safety guard flipped OPEN — click button to fire!\n");
        return SIM_IVA_EVT_TOGGLE_COVER;
    }
    if (hr.kind == SIM_IVA_HIT_STAGE_BTN) {
        iva->stage_btn_anim    = 1.0f;
        iva->stage_cover_timer = 3.0f;
        sim_world_stage_active(w);
        return SIM_IVA_EVT_FIRE_STAGE;
    }

    /* 2. Physical Switches, Rotaries, Master Alarm Ack & Circuit Breakers */
    if (hr.switch_idx >= 0 && (uint32_t)hr.switch_idx < iva->switch_count) {
        SimIvaSwitchControl *sw = &iva->switches[hr.switch_idx];

        if (sw->kind == SIM_IVA_SWK_ROTARY) {
            sw->rotary_pos = (sw->rotary_pos + 1) % (sw->rotary_steps > 0 ? sw->rotary_steps : 4);
            if (sw->id == SIM_IVA_SW_ROT_ATT_MODE && gnc) {
                static const SimGncHoldMode rmodes[4] = {
                    SIM_HOLD_MANUAL_PYR, SIM_HOLD_PROGRADE, SIM_HOLD_RETROGRADE, SIM_HOLD_NORMAL
                };
                if (sw->rotary_pos == 0) {
                    if (gnc->mode == SIM_GNC_ATTITUDE) gnc->mode = SIM_GNC_OFF;
                } else {
                    gnc->hold_mode = rmodes[sw->rotary_pos & 3];
                    gnc->mode = SIM_GNC_ATTITUDE;
                }
            }
            fprintf(stdout, "[ORION IVA] Rotary '%s' -> pos %d/%d\n", sw->label, sw->rotary_pos + 1, sw->rotary_steps);
            return SIM_IVA_EVT_ROTARY_TURN;
        }

        if (sw->id == SIM_IVA_SW_MASTER_ALARM_RST) {
            sw->anim = 1.0f;
            iva->master_alarm_acked = true;
            iva->alarm_master = false;
            iva->annunciators[SIM_IVA_ANNUN_MASTER_ALARM].lit = false;
            fprintf(stdout, "[ORION IVA] MASTER ALARM acknowledged\n");
            return SIM_IVA_EVT_ALARM_ACK;
        }

        sw->state_on = !sw->state_on;
        switch (sw->id) {
        case SIM_IVA_SW_MAIN_BUS_A:   iva->bus_a_on = sw->state_on; break;
        case SIM_IVA_SW_MAIN_BUS_B:   iva->bus_b_on = sw->state_on; break;
        case SIM_IVA_SW_SAS_GNC:
            if (act) act->vessel.sas_damp = !act->vessel.sas_damp;
            break;
        case SIM_IVA_SW_RCS_ROT:
            iva->rcs_rot_on = sw->state_on;
            if (act) act->rcs.enabled = (iva->rcs_rot_on || iva->rcs_trans_on);
            break;
        case SIM_IVA_SW_RCS_TRANS:
            iva->rcs_trans_on = sw->state_on;
            if (act) act->rcs.enabled = (iva->rcs_rot_on || iva->rcs_trans_on);
            break;
        case SIM_IVA_SW_ENG_ARM:
            iva->engine_armed = sw->state_on;
            if (act) act->vessel.engine_shutdown = !iva->engine_armed;
            break;
        case SIM_IVA_SW_DROGUE_CHUTE:
        case SIM_IVA_SW_MAIN_CHUTE:
            if (act) {
                if (act->vessel.chute_state == SIM_CHUTE_DEPLOYED) {
                    sim_world_cut_chute_active(w);
                } else {
                    sim_world_deploy_chute_active(w);
                }
            }
            break;
        case SIM_IVA_SW_LANDING_GEAR: iva->gear_deployed = sw->state_on; break;
        case SIM_IVA_SW_CABIN_LIGHTS: iva->cabin_lights  = sw->state_on; break;
        default: break;
        }
        fprintf(stdout, "[ORION IVA] Switch '%s' -> %s\n", sw->label, sw->state_on ? "ON" : "OFF");
        return SIM_IVA_EVT_CLICK_SWITCH;
    }

    /* 3. Physical Honeywell DU Bezel Buttons (60 buttons) */
    if (hr.kind == SIM_IVA_HIT_DU_BEZEL_BTN) {
        return iva_handle_bezel_click(iva, w, gnc, hr.du_id, hr.bezel_btn_idx);
    }

    /* 4. Direct Touch/Click on the 3 Honeywell DU Screens */
    if (hr.kind == SIM_IVA_HIT_DU_SCREEN) {
        if (hr.du_id == SIM_IVA_DU_CENTER) {
            return iva_handle_center_du_click(iva, w, gnc, hr.screen_u, hr.screen_v);
        }
        if (hr.du_id == SIM_IVA_DU_LEFT && act) {
            if (hr.screen_v > 0.82f) {
                if (hr.screen_u < 0.5f) act->vessel.sas_damp = !act->vessel.sas_damp;
                else                    act->rcs.enabled = !act->rcs.enabled;
            }
            return SIM_IVA_EVT_MFD_CLICK;
        }
        if (hr.du_id == SIM_IVA_DU_RIGHT) {
            if (hr.screen_v > 0.82f) {
                if (hr.screen_u < 0.5f) sim_world_toggle_engine_active(w);
                else { iva->master_alarm_acked = true; iva->alarm_master = false; }
            }
            return SIM_IVA_EVT_MFD_CLICK;
        }
    }

    /* 5. Pilot Kneeboard / Cue Card Quick View Preset Bar */
    if (hr.kind == SIM_IVA_HIT_KNEEBOARD) {
        if (hr.screen_v >= 0.76f) {
            int p = (int)(hr.screen_u * 4.0f);
            if (p < 0) p = 0;
            if (p > 3) p = 3;
            sim_iva_set_view_preset(iva, (SimIvaViewPreset)p);
        } else if (gnc && hr.screen_v >= 0.56f && hr.screen_v < 0.76f) {
            if (hr.screen_u < 0.5f) { gnc->mode = SIM_GNC_ASCENT; gnc->asc_phase = SIM_ASC_VERTICAL; }
            else                    { sim_gnc_abort(gnc); }
        }
        return SIM_IVA_EVT_MFD_CLICK;
    }

    return SIM_IVA_EVT_NONE;
}

/* ============================================================================
 * STEP IVA-2B-3: Projected SDF Glass Cockpit (LEFT DU, CENTER DU, RIGHT DU & Kneeboard)
 * ============================================================================ */

static bool iva_project_3d(const Mat4f *vp, Vec3f p, float win_w, float win_h,
                           float *out_x, float *out_y) {
    const float *m = vp->m;
    float cx = m[0] * p.x + m[4] * p.y + m[8]  * p.z + m[12];
    float cy = m[1] * p.x + m[5] * p.y + m[9]  * p.z + m[13];
    float cz = m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14];
    float cw = m[3] * p.x + m[7] * p.y + m[11] * p.z + m[15];
    if (cw <= 0.02f || cz < 0.0f || cz > cw) return false;
    *out_x = ((cx / cw) * 0.5f + 0.5f) * win_w;
    *out_y = ((cy / cw) * 0.5f + 0.5f) * win_h;
    return true;
}

static bool iva_plane_screen_rect(const Mat4f *vp, const SimIvaPlane3D *pl,
                                  float win_w, float win_h,
                                  float *ox, float *oy, float *ow, float *oh) {
    float x0, y0, x1, y1, x2, y2, x3, y3;
    if (!iva_project_3d(vp, iva_plane_pt(pl, 0.0f, 0.0f), win_w, win_h, &x0, &y0) ||
        !iva_project_3d(vp, iva_plane_pt(pl, 1.0f, 0.0f), win_w, win_h, &x1, &y1) ||
        !iva_project_3d(vp, iva_plane_pt(pl, 1.0f, 1.0f), win_w, win_h, &x2, &y2) ||
        !iva_project_3d(vp, iva_plane_pt(pl, 0.0f, 1.0f), win_w, win_h, &x3, &y3)) {
        return false;
    }
    float min_x = fminf(fminf(x0, x1), fminf(x2, x3));
    float max_x = fmaxf(fmaxf(x0, x1), fmaxf(x2, x3));
    float min_y = fminf(fminf(y0, y1), fminf(y2, y3));
    float max_y = fmaxf(fmaxf(y0, y1), fmaxf(y2, y3));
    float w = max_x - min_x;
    float h = max_y - min_y;
    if (w < 68.0f || h < 68.0f || min_x > win_w || max_x < 0.0f || min_y > win_h || max_y < 0.0f) {
        return false;
    }
    *ox = min_x + 3.0f;
    *oy = min_y + 3.0f;
    *ow = w - 6.0f;
    *oh = h - 6.0f;
    return true;
}

static void iva_compute_pyr_aoa(const SimVessel *v, const SimSolarSystem *sys,
                                float *out_pitch_deg, float *out_hdg_deg,
                                float *out_roll_deg, float *out_aoa_deg) {
    *out_pitch_deg = 0.0f; *out_hdg_deg = 0.0f; *out_roll_deg = 0.0f; *out_aoa_deg = 0.0f;
    if (!v || !sys) return;

    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    Vec3d nose = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
    Vec3d stbd = quatd_rotate_vec3(v->att, vec3d_make(1.0, 0.0, 0.0));
    Vec3d dors = quatd_rotate_vec3(v->att, vec3d_make(0.0, 0.0, 1.0));

    double pitch = asin(iva_clampd(vec3d_dot(nose, up), -1.0, 1.0));
    double hdg   = atan2(vec3d_dot(nose, east), vec3d_dot(nose, north));
    if (hdg < 0.0) hdg += 2.0 * SIM_PI;
    double roll  = atan2(vec3d_dot(stbd, up), vec3d_dot(dors, up));

    *out_pitch_deg = (float)(pitch * (180.0 / SIM_PI));
    *out_hdg_deg   = (float)(hdg   * (180.0 / SIM_PI));
    *out_roll_deg  = (float)(roll  * (180.0 / SIM_PI));

    if (v->surf_speed_mps > 5.0) {
        Vec3d vdir = vec3d_scale(v->surf_vel_mps, 1.0 / v->surf_speed_mps);
        double ca = iva_clampd(vec3d_dot(nose, vdir), -1.0, 1.0);
        *out_aoa_deg = (float)(acos(ca) * (180.0 / SIM_PI));
    }
}

/* LEFT DU: Orion Primary Flight Display (3D NavBall + ALT/VEL/VS/G/AoA/P-Y-R/GNC MODE) */
static void iva_draw_left_du_pfd(const SimIvaState *iva, const SimWorld *w,
                                 const SimGncState *gnc, SimHudGpuBatch *b,
                                 float win_w, float win_h) {
    const SimIvaDuDisplay *du = &iva->dus[SIM_IVA_DU_LEFT];
    float px, py, pw, ph;
    if (du->brightness <= 0.02f ||
        !iva_plane_screen_rect(&iva->last_vp_cockpit, &du->screen, win_w, win_h, &px, &py, &pw, &ph)) {
        b->nav_rad_px = 0.0f;
        return;
    }

    float br = du->brightness;
    float fs = iva_clampf(pw * 0.056f, 7.5f, 11.5f);
    sim_hud_gpu_rect(b, px, py, pw, ph, 0.015f, 0.030f, 0.055f, 0.90f);

    /* Top PFD Banner */
    sim_hud_gpu_rect(b, px, py, pw, ph * 0.10f, 0.06f, 0.16f, 0.28f, 0.95f);
    sim_hud_gpu_text(b, px + 5.0f, py + ph * 0.025f, fs * 0.92f, 0.48f * br, 0.92f * br, 1.00f * br, 1.0f,
                     "ORION PFD");
    const char *gmode = "MAN";
    if (gnc) {
        if (gnc->mode == SIM_GNC_ASCENT)          gmode = "ASCENT";
        else if (gnc->mode == SIM_GNC_MANEUVER)   gmode = "MANV";
        else if (gnc->mode == SIM_GNC_RENDEZVOUS) gmode = "DOCK";
        else if (gnc->mode == SIM_GNC_ATTITUDE)   gmode = "HOLD";
        else if (gnc->mode == SIM_GNC_LANDING)    gmode = "LAND";
    }
    sim_hud_gpu_text(b, px + pw * 0.56f, py + ph * 0.025f, fs * 0.90f,
                     0.36f * br, 1.00f * br, 0.54f * br, 1.0f, gmode);

    /* Embed True 3D GPU NavBall Sphere centered inside LEFT DU upper-middle area! */
    float ncx = px + pw * 0.50f;
    float ncy = py + ph * 0.40f;
    float nrad = fminf(pw * 0.30f, ph * 0.21f);
    if (nrad >= 18.0f) {
        b->nav_cx_px  = ncx;
        b->nav_cy_px  = ncy;
        b->nav_rad_px = nrad;
        sim_hud_gpu_ring(b, ncx, ncy, nrad + 2.0f, 1.6f, 24, 0.32f * br, 0.80f * br, 0.98f * br, 0.90f);
        /* Orion Orange Gull-Wing Aircraft Attitude Reticle */
        sim_hud_gpu_line(b, ncx - 12.0f, ncy, ncx - 4.0f, ncy, 2.0f, 1.00f, 0.56f, 0.10f, 1.0f);
        sim_hud_gpu_line(b, ncx - 4.0f,  ncy, ncx,        ncy + 4.0f, 2.0f, 1.00f, 0.56f, 0.10f, 1.0f);
        sim_hud_gpu_line(b, ncx,         ncy + 4.0f, ncx + 4.0f, ncy, 2.0f, 1.00f, 0.56f, 0.10f, 1.0f);
        sim_hud_gpu_line(b, ncx + 4.0f,  ncy, ncx + 12.0f, ncy, 2.0f, 1.00f, 0.56f, 0.10f, 1.0f);
    } else {
        b->nav_rad_px = 0.0f;
    }

    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    const SimVessel *v = act ? &act->vessel : NULL;
    if (!v) return;

    char buf[48];
    /* Left Vertical Speed Tape (VEL) & Right Vertical Altitude Tape (ALT) flanking 3D NavBall */
    float tape_y = py + ph * 0.14f;
    float tape_h = ph * 0.48f;
    sim_hud_gpu_rect(b, px + 3.0f, tape_y, pw * 0.16f, tape_h, 0.03f, 0.08f, 0.14f, 0.85f);
    sim_hud_gpu_rect(b, px + pw * 0.81f, tape_y, pw * 0.16f, tape_h, 0.03f, 0.08f, 0.14f, 0.85f);

    float vel_f = iva_clampf((float)(v->orb_speed_mps / 11200.0), 0.0f, 1.0f);
    float alt_f = iva_clampf(log10f(fmaxf((float)v->altitude_m, 1.0f)) / 6.0f, 0.0f, 1.0f);
    sim_hud_gpu_rect(b, px + 4.0f, tape_y + tape_h * (1.0f - vel_f), pw * 0.14f, tape_h * vel_f,
                     0.18f * br, 0.62f * br, 0.88f * br, 0.72f);
    sim_hud_gpu_rect(b, px + pw * 0.82f, tape_y + tape_h * (1.0f - alt_f), pw * 0.14f, tape_h * alt_f,
                     0.18f * br, 0.78f * br, 0.46f * br, 0.72f);

    /* Digital PFD Telemetry Block below NavBall */
    float y0 = py + ph * 0.65f;
    float dy = ph * 0.082f;
    if (v->altitude_m >= 10000.0) snprintf(buf, sizeof(buf), "ALT %6.1fK", v->altitude_m * 1e-3);
    else                          snprintf(buf, sizeof(buf), "ALT %6.0fM", v->altitude_m);
    sim_hud_gpu_text(b, px + 5.0f, y0, fs, 0.56f * br, 0.98f * br, 0.76f * br, 1.0f, buf);

    snprintf(buf, sizeof(buf), "VEL %5.0f", v->orb_speed_mps);
    sim_hud_gpu_text(b, px + pw * 0.52f, y0, fs, 0.56f * br, 0.90f * br, 1.00f * br, 1.0f, buf);

    snprintf(buf, sizeof(buf), "V/S %+5.0f", v->vert_speed_mps);
    sim_hud_gpu_text(b, px + 5.0f, y0 + dy, fs, 0.88f * br, 0.96f * br, 0.98f * br, 1.0f, buf);

    float p_deg, h_deg, r_deg, aoa_deg;
    iva_compute_pyr_aoa(v, &w->solar, &p_deg, &h_deg, &r_deg, &aoa_deg);
    snprintf(buf, sizeof(buf), "G%.1f AOA%.0f", v->g_force, aoa_deg);
    sim_hud_gpu_text(b, px + pw * 0.50f, y0 + dy, fs * 0.92f, 1.00f * br, 0.78f * br, 0.30f * br, 1.0f, buf);

    snprintf(buf, sizeof(buf), "P%+3.0f Y%03.0f R%+3.0f", p_deg, h_deg, r_deg);
    sim_hud_gpu_text(b, px + 5.0f, y0 + dy * 2.0f, fs * 0.92f, 0.76f * br, 0.90f * br, 1.00f * br, 1.0f, buf);

    /* Bottom Status Strip: SAS / RCS / THROTTLE bar */
    float by = py + ph * 0.89f;
    sim_hud_gpu_rect(b, px + 3.0f, by, pw * 0.45f, ph * 0.09f,
                     v->sas_damp ? 0.12f : 0.14f, v->sas_damp ? 0.44f : 0.14f, v->sas_damp ? 0.26f : 0.18f, 0.95f);
    sim_hud_gpu_text(b, px + 8.0f, by + 2.0f, fs * 0.88f, 0.95f * br, 1.0f * br, 0.95f * br, 1.0f,
                     v->sas_damp ? "SAS:ON" : "SAS:OFF");

    sim_hud_gpu_rect(b, px + pw * 0.51f, by, pw * 0.46f, ph * 0.09f,
                     act->rcs.enabled ? 0.10f : 0.14f, act->rcs.enabled ? 0.36f : 0.14f,
                     act->rcs.enabled ? 0.54f : 0.18f, 0.95f);
    snprintf(buf, sizeof(buf), "THR:%3.0f%%", v->throttle * 100.0);
    sim_hud_gpu_text(b, px + pw * 0.54f, by + 2.0f, fs * 0.88f, 0.95f * br, 0.98f * br, 1.0f * br, 1.0f, buf);
}

/* CENTER DU: Live Vector Orbital Map + Interactive Honeywell GNC Flight Computer */
static void iva_draw_center_du_gnc(const SimIvaState *iva, const SimWorld *w,
                                   const SimGncState *gnc, SimHudGpuBatch *b,
                                   float win_w, float win_h) {
    const SimIvaDuDisplay *du = &iva->dus[SIM_IVA_DU_CENTER];
    float px, py, pw, ph;
    if (du->brightness <= 0.02f ||
        !iva_plane_screen_rect(&iva->last_vp_cockpit, &du->screen, win_w, win_h, &px, &py, &pw, &ph)) {
        return;
    }

    float br = du->brightness;
    float fs = iva_clampf(pw * 0.056f, 7.5f, 11.5f);
    sim_hud_gpu_rect(b, px, py, pw, ph, 0.015f, 0.032f, 0.060f, 0.90f);

    /* Top 4 Interactive Tabs: ORB | ASC | MNV | DCK */
    static const char *tabs[4] = { "ORB", "ASC", "MNV", "DCK" };
    float tw = pw * 0.25f;
    float tab_h = ph * 0.12f;
    for (int i = 0; i < 4; ++i) {
        bool sel = ((int)iva->mfd_tab == i);
        sim_hud_gpu_rect(b, px + (float)i * tw, py, tw - 1.5f, tab_h,
                         sel ? 0.14f : 0.05f, sel ? 0.42f : 0.10f, sel ? 0.66f : 0.18f, 0.96f);
        sim_hud_gpu_text(b, px + (float)i * tw + 5.0f, py + tab_h * 0.24f, fs * 0.92f,
                         (sel ? 1.00f : 0.72f) * br, (sel ? 1.00f : 0.86f) * br, 1.00f * br, 1.0f, tabs[i]);
    }

    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    const SimVessel *v = act ? &act->vessel : NULL;
    char buf[64];

    if (iva->mfd_tab == SIM_IVA_MFD_ORBMAP && v && w) {
        const SimCelestialBody *body = &w->solar.bodies[v->soi_body];
        float map_cx = px + pw * 0.50f;
        float map_cy = py + tab_h + (ph - tab_h) * 0.42f;
        float map_r  = fminf(pw, ph - tab_h) * 0.34f;

        double max_r_m = body->radius_m * 1.65;
        if (v->orbit.valid && !v->orbit.is_hyperbolic && v->orbit.ap_m > max_r_m) {
            max_r_m = v->orbit.ap_m * 1.12;
        } else {
            double cur_r = vec3d_len(v->rel_pos_m);
            if (cur_r * 1.2 > max_r_m) max_r_m = cur_r * 1.2;
        }
        double sc = (double)map_r / fmax(max_r_m, 1000.0);

        float body_px = fmaxf((float)(body->radius_m * sc), 5.0f);
        sim_hud_gpu_ring(b, map_cx, map_cy, body_px, fmaxf(body_px * 0.42f, 2.0f), 20,
                         0.16f * br, 0.50f * br, 0.88f * br, 0.92f);
        if (body->atmo_height_m > 1000.0) {
            float atmo_px = (float)((body->radius_m + body->atmo_height_m) * sc);
            sim_hud_gpu_ring(b, map_cx, map_cy, atmo_px, 1.2f, 20, 0.36f * br, 0.74f * br, 1.00f * br, 0.55f);
        }

        if (v->orbit.valid) {
            const SimOrbitFull *o = &v->orbit;
            double p_semi = o->is_hyperbolic
                                ? (fabs(o->a_m) * (o->ecc * o->ecc - 1.0))
                                : (o->a_m * (1.0 - o->ecc * o->ecc));
            double nu_min = o->is_hyperbolic ? (-acos(-1.0 / o->ecc) * 0.72) : 0.0;
            double nu_max = o->is_hyperbolic ? ( acos(-1.0 / o->ecc) * 0.72) : (2.0 * SIM_PI);
            const int segs = 36;
            float prev_x = 0.0f, prev_y = 0.0f;
            for (int i = 0; i <= segs; ++i) {
                double nu = nu_min + (nu_max - nu_min) * ((double)i / (double)segs);
                double rr = p_semi / fmax(1.0 + o->ecc * cos(nu), 0.08);
                float sx = map_cx + (float)(rr * cos(nu) * sc);
                float sy = map_cy - (float)(rr * sin(nu) * sc);
                if (i > 0) {
                    sim_hud_gpu_line(b, prev_x, prev_y, sx, sy, 1.6f, 0.24f * br, 0.96f * br, 0.74f * br, 0.95f);
                }
                prev_x = sx; prev_y = sy;
            }
            /* Ship marker */
            double r_cur = vec3d_len(v->rel_pos_m);
            float sh_x = map_cx + (float)(r_cur * cos(o->nu_rad) * sc);
            float sh_y = map_cy - (float)(r_cur * sin(o->nu_rad) * sc);
            sim_hud_gpu_rect(b, sh_x - 3.0f, sh_y - 3.0f, 6.0f, 6.0f, 0.38f * br, 1.00f * br, 0.44f * br, 1.0f);

            /* PE & AP markers + maneuver node indicator */
            float pe_x = map_cx + (float)(o->pe_m * sc);
            sim_hud_gpu_text(b, pe_x + 2.0f, map_cy - 5.0f, fs * 0.82f, 1.00f * br, 0.76f * br, 0.24f * br, 1.0f, "PE");
            if (!o->is_hyperbolic) {
                float ap_x = map_cx - (float)(o->ap_m * sc);
                sim_hud_gpu_text(b, ap_x - 14.0f, map_cy - 5.0f, fs * 0.82f, 0.38f * br, 0.92f * br, 1.00f * br, 1.0f, "AP");
                if (gnc && gnc->node_active) {
                    sim_hud_gpu_ring(b, ap_x, map_cy, 5.5f, 1.5f, 10, 1.00f * br, 0.36f * br, 0.86f * br, 1.0f);
                }
                snprintf(buf, sizeof(buf), "AP:%5.0fK PE:%5.0fK",
                         (o->ap_m - body->radius_m) * 1e-3, (o->pe_m - body->radius_m) * 1e-3);
            } else {
                snprintf(buf, sizeof(buf), "ESCAPE  PE:%5.0fK", (o->pe_m - body->radius_m) * 1e-3);
            }
            sim_hud_gpu_text(b, px + 5.0f, py + tab_h + 4.0f, fs * 0.88f, 0.76f * br, 0.95f * br, 1.00f * br, 1.0f, buf);
        }

        /* Bottom quick buttons */
        float by = py + ph * 0.83f;
        float bh = ph * 0.15f;
        float bw3 = pw / 3.0f;
        static const char *bl[3] = { "ND AP", "PRO", "RET" };
        for (int i = 0; i < 3; ++i) {
            sim_hud_gpu_rect(b, px + (float)i * bw3 + 1.0f, by, bw3 - 2.0f, bh, 0.10f, 0.24f, 0.40f, 0.94f);
            sim_hud_gpu_text(b, px + (float)i * bw3 + 5.0f, by + bh * 0.24f, fs * 0.88f,
                             0.94f * br, 0.98f * br, 1.00f * br, 1.0f, bl[i]);
        }
    } else if (gnc) {
        float y1 = py + tab_h + 8.0f;
        if (iva->mfd_tab == SIM_IVA_MFD_ASCENT) {
            snprintf(buf, sizeof(buf), "TGT AP: %.0f KM", gnc->asc_target_ap_km);
            sim_hud_gpu_text(b, px + 6.0f, y1, fs, 0.88f * br, 0.96f * br, 1.0f * br, 1.0f, buf);
            sim_hud_gpu_rect(b, px + pw * 0.56f, py + ph * 0.28f, pw * 0.19f, ph * 0.14f, 0.12f, 0.24f, 0.36f, 0.95f);
            sim_hud_gpu_text(b, px + pw * 0.63f, py + ph * 0.31f, fs, 1.0f * br, 1.0f * br, 1.0f * br, 1.0f, "-");
            sim_hud_gpu_rect(b, px + pw * 0.78f, py + ph * 0.28f, pw * 0.19f, ph * 0.14f, 0.12f, 0.24f, 0.36f, 0.95f);
            sim_hud_gpu_text(b, px + pw * 0.85f, py + ph * 0.31f, fs, 1.0f * br, 1.0f * br, 1.0f * br, 1.0f, "+");

            snprintf(buf, sizeof(buf), "%s STG  %s CIRC",
                     gnc->asc_auto_stage ? "[X]" : "[ ]", gnc->asc_auto_circ ? "[X]" : "[ ]");
            sim_hud_gpu_text(b, px + 6.0f, py + ph * 0.52f, fs * 0.92f, 0.42f * br, 0.96f * br, 0.62f * br, 1.0f, buf);

            sim_hud_gpu_rect(b, px + 3.0f, py + ph * 0.76f, pw * 0.53f, ph * 0.19f, 0.12f, 0.48f, 0.28f, 0.95f);
            sim_hud_gpu_text(b, px + 8.0f, py + ph * 0.81f, fs * 0.94f, 0.96f * br, 1.0f * br, 0.96f * br, 1.0f, "AUTO ASC");
            sim_hud_gpu_rect(b, px + pw * 0.59f, py + ph * 0.76f, pw * 0.38f, ph * 0.19f, 0.52f, 0.14f, 0.16f, 0.95f);
            sim_hud_gpu_text(b, px + pw * 0.64f, py + ph * 0.81f, fs * 0.94f, 1.0f * br, 0.90f * br, 0.90f * br, 1.0f, "ABORT");
        } else if (iva->mfd_tab == SIM_IVA_MFD_MANV) {
            static const char *ax_lbl[3] = { "PRO", "NRM", "RAD" };
            double ax_val[3] = { gnc->node_dv_pro_mps, gnc->node_dv_nrm_mps, gnc->node_dv_rad_mps };
            float ax_col[3][3] = { {1.00f,0.88f,0.36f}, {0.92f,0.44f,1.00f}, {0.38f,0.92f,1.00f} };
            for (int r = 0; r < 3; ++r) {
                float ry = py + ph * (0.17f + (float)r * 0.14f);
                snprintf(buf, sizeof(buf), "%s %+.0f", ax_lbl[r], ax_val[r]);
                sim_hud_gpu_text(b, px + 5.0f, ry + 3.0f, fs * 0.90f,
                                 ax_col[r][0] * br, ax_col[r][1] * br, ax_col[r][2] * br, 1.0f, buf);
                sim_hud_gpu_rect(b, px + pw * 0.55f, ry, pw * 0.19f, ph * 0.115f, 0.12f, 0.24f, 0.36f, 0.95f);
                sim_hud_gpu_text(b, px + pw * 0.62f, ry + 2.0f, fs * 0.92f, 1.0f * br, 1.0f * br, 1.0f * br, 1.0f, "-");
                sim_hud_gpu_rect(b, px + pw * 0.77f, ry, pw * 0.19f, ph * 0.115f, 0.12f, 0.24f, 0.36f, 0.95f);
                sim_hud_gpu_text(b, px + pw * 0.84f, ry + 2.0f, fs * 0.92f, 1.0f * br, 1.0f * br, 1.0f * br, 1.0f, "+");
            }
            float bw3 = pw / 3.0f;
            static const char *ql[3] = { "3D XF", "AT AP", "CLR" };
            for (int i = 0; i < 3; ++i) {
                sim_hud_gpu_rect(b, px + (float)i * bw3 + 1.5f, py + ph * 0.61f, bw3 - 3.0f, ph * 0.12f,
                                 (i == 0) ? 0.16f : ((i == 2) ? 0.28f : 0.12f),
                                 (i == 0) ? 0.42f : ((i == 2) ? 0.16f : 0.26f),
                                 (i == 0) ? 0.58f : ((i == 2) ? 0.20f : 0.44f), 0.95f);
                sim_hud_gpu_text(b, px + (float)i * bw3 + 4.0f, py + ph * 0.635f, fs * 0.84f,
                                 0.94f * br, 0.98f * br, 1.0f * br, 1.0f, ql[i]);
            }
            sim_hud_gpu_rect(b, px + 3.0f, py + ph * 0.77f, pw * 0.53f, ph * 0.18f, 0.14f, 0.44f, 0.70f, 0.95f);
            sim_hud_gpu_text(b, px + 8.0f, py + ph * 0.82f, fs * 0.94f, 0.96f * br, 1.0f * br, 1.0f * br, 1.0f, "EXEC ND");
            sim_hud_gpu_rect(b, px + pw * 0.59f, py + ph * 0.77f, pw * 0.38f, ph * 0.18f, 0.52f, 0.14f, 0.16f, 0.95f);
            sim_hud_gpu_text(b, px + pw * 0.64f, py + ph * 0.82f, fs * 0.94f, 1.0f * br, 0.90f * br, 0.90f * br, 1.0f, "ABORT");
        } else {
            sim_hud_gpu_text(b, px + 6.0f, y1, fs * 0.88f, 0.48f * br, 0.98f * br, 0.70f * br, 1.0f, gnc->status_line);
            float bw3 = pw / 3.0f;
            static const char *al[3] = { "PRO", "RET", "LAND" };
            for (int i = 0; i < 3; ++i) {
                sim_hud_gpu_rect(b, px + (float)i * bw3 + 1.0f, py + ph * 0.48f, bw3 - 2.0f, ph * 0.16f,
                                 (i == 2) ? 0.56f : 0.14f, (i == 2) ? 0.34f : 0.32f, (i == 2) ? 0.10f : 0.48f, 0.95f);
                sim_hud_gpu_text(b, px + (float)i * bw3 + 5.0f, py + ph * 0.52f, fs * 0.88f,
                                 0.96f * br, 0.98f * br, 1.0f * br, 1.0f, al[i]);
            }
            sim_hud_gpu_rect(b, px + 3.0f, py + ph * 0.76f, pw * 0.54f, ph * 0.19f, 0.14f, 0.46f, 0.36f, 0.95f);
            sim_hud_gpu_text(b, px + 8.0f, py + ph * 0.81f, fs * 0.94f, 0.96f * br, 1.0f * br, 0.96f * br, 1.0f, "DOCK TGT");
            sim_hud_gpu_rect(b, px + pw * 0.60f, py + ph * 0.76f, pw * 0.37f, ph * 0.19f, 0.52f, 0.14f, 0.16f, 0.95f);
            sim_hud_gpu_text(b, px + pw * 0.64f, py + ph * 0.81f, fs * 0.94f, 1.0f * br, 0.90f * br, 0.90f * br, 1.0f, "ABORT");
        }
    }
}

/* RIGHT DU: Systems / Propulsion / TPS / ECLSS Synoptic */
static void iva_draw_right_du_sys(const SimIvaState *iva, const SimWorld *w,
                                  SimHudGpuBatch *b, float win_w, float win_h) {
    const SimIvaDuDisplay *du = &iva->dus[SIM_IVA_DU_RIGHT];
    float px, py, pw, ph;
    if (du->brightness <= 0.02f ||
        !iva_plane_screen_rect(&iva->last_vp_cockpit, &du->screen, win_w, win_h, &px, &py, &pw, &ph)) {
        return;
    }

    float br = du->brightness;
    float fs = iva_clampf(pw * 0.056f, 7.5f, 11.2f);
    sim_hud_gpu_rect(b, px, py, pw, ph, 0.015f, 0.032f, 0.052f, 0.90f);

    sim_hud_gpu_rect(b, px, py, pw, ph * 0.10f, 0.06f, 0.20f, 0.24f, 0.95f);
    sim_hud_gpu_text(b, px + 5.0f, py + ph * 0.025f, fs * 0.92f, 0.48f * br, 0.96f * br, 0.84f * br, 1.0f,
                     "PROP / ECLSS");

    const SimWorldEntity *act = w ? sim_world_active_const(w) : NULL;
    const SimVessel *v = act ? &act->vessel : NULL;

    /* Compute live tank fractions: Stage 0 = LOX / RP-1, Upper/SM = MMH/NTO, RCS = MONOPROP */
    float f_lox = 0.0f, f_rp1 = 0.0f, f_mmh = 0.0f, f_mono = 0.0f;
    float tps_c = 22.0f;
    if (v && act) {
        int32_t cs = v->current_stage;
        if (cs >= 0 && cs < v->bp.stage_count && v->bp.stage_fuel_cap_kg[cs] > 1.0) {
            float cf = (float)(v->stage_fuel_kg[cs] / v->bp.stage_fuel_cap_kg[cs]);
            f_lox = iva_clampf(cf, 0.0f, 1.0f);
            f_rp1 = iva_clampf(cf * 0.98f, 0.0f, 1.0f);
        }
        int32_t top_s = v->bp.stage_count - 1;
        if (top_s >= 0 && v->bp.stage_fuel_cap_kg[top_s] > 1.0) {
            f_mmh = iva_clampf((float)(v->stage_fuel_kg[top_s] / v->bp.stage_fuel_cap_kg[top_s]), 0.0f, 1.0f);
        }
        if (act->rcs.monoprop_cap_kg > 1.0) {
            f_mono = iva_clampf((float)(act->rcs.monoprop_kg / act->rcs.monoprop_cap_kg), 0.0f, 1.0f);
        }
        tps_c = 24.0f + (float)(v->reentry_heat * 1850.0 + v->heat_scorch * 180.0);
    }

    /* 4 Horizontal Propellant Tank Bars (LOX, RP-1, MMH/NTO, MONOPROP) */
    static const char *t_lbl[4] = { "LOX", "RP-1", "MMH", "MONO" };
    float t_val[4] = { f_lox, f_rp1, f_mmh, f_mono };
    float t_col[4][3] = {
        { 0.24f, 0.78f, 1.00f },
        { 0.98f, 0.68f, 0.22f },
        { 0.74f, 0.44f, 0.98f },
        { 0.28f, 0.94f, 0.64f }
    };
    char buf[48];
    float y = py + ph * 0.14f;
    float row_h = ph * 0.105f;
    for (int i = 0; i < 4; ++i) {
        sim_hud_gpu_text(b, px + 5.0f, y, fs * 0.90f, 0.86f * br, 0.94f * br, 1.0f * br, 1.0f, t_lbl[i]);
        float bx = px + pw * 0.32f;
        float bw = pw * 0.44f;
        float bh = row_h * 0.56f;
        sim_hud_gpu_rect(b, bx, y + 1.0f, bw, bh, 0.06f, 0.10f, 0.15f, 0.92f);
        sim_hud_gpu_rect(b, bx + 1.0f, y + 2.0f, (bw - 2.0f) * t_val[i], bh - 2.0f,
                         t_col[i][0] * br, t_col[i][1] * br, t_col[i][2] * br, 0.95f);
        snprintf(buf, sizeof(buf), "%3.0f%%", t_val[i] * 100.0f);
        sim_hud_gpu_text(b, bx + bw + 4.0f, y, fs * 0.86f, 0.92f * br, 0.96f * br, 1.0f * br, 1.0f, buf);
        y += row_h;
    }

    /* TPS Heatshield Temperature & ECLSS Cabin Pressure (101.3 kPa) */
    float ty = py + ph * 0.58f;
    float t_frac = iva_clampf(tps_c / 1900.0f, 0.0f, 1.0f);
    snprintf(buf, sizeof(buf), "TPS %4.0f C", tps_c);
    sim_hud_gpu_text(b, px + 5.0f, ty, fs * 0.92f,
                     (t_frac > 0.25f ? 1.00f : 0.72f) * br,
                     (t_frac > 0.25f ? 0.42f : 0.94f) * br,
                     (t_frac > 0.25f ? 0.18f : 0.86f) * br, 1.0f, buf);
    sim_hud_gpu_rect(b, px + pw * 0.52f, ty + 2.0f, pw * 0.44f, ph * 0.045f, 0.08f, 0.10f, 0.14f, 0.92f);
    sim_hud_gpu_rect(b, px + pw * 0.52f, ty + 2.0f, pw * 0.44f * t_frac, ph * 0.045f,
                     1.00f * br, (0.72f - 0.52f * t_frac) * br, 0.14f * br, 0.95f);

    snprintf(buf, sizeof(buf), "CAB %5.1f KPA", iva->cabin_pressure_kpa);
    sim_hud_gpu_text(b, px + 5.0f, ty + ph * 0.095f, fs * 0.92f, 0.42f * br, 0.96f * br, 0.68f * br, 1.0f, buf);

    snprintf(buf, sizeof(buf), "BUS A:%s  B:%s",
             iva->bus_a_on ? "OK" : "--", iva->bus_b_on ? "OK" : "--");
    sim_hud_gpu_text(b, px + 5.0f, ty + ph * 0.180f, fs * 0.90f, 0.72f * br, 0.92f * br, 1.00f * br, 1.0f, buf);

    /* Bottom Action Strip: ENG ARM + ALARM ACK */
    float by = py + ph * 0.86f;
    bool eng_ok = (v && !v->engine_shutdown && iva->engine_armed);
    sim_hud_gpu_rect(b, px + 3.0f, by, pw * 0.46f, ph * 0.11f,
                     eng_ok ? 0.12f : 0.42f, eng_ok ? 0.44f : 0.16f, 0.22f, 0.95f);
    sim_hud_gpu_text(b, px + 7.0f, by + 2.0f, fs * 0.88f, 0.96f * br, 1.0f * br, 0.96f * br, 1.0f,
                     eng_ok ? "ENG:ARM" : "ENG:OFF");

    sim_hud_gpu_rect(b, px + pw * 0.52f, by, pw * 0.45f, ph * 0.11f,
                     iva->alarm_master ? 0.64f : 0.14f, 0.16f, 0.18f, 0.95f);
    sim_hud_gpu_text(b, px + pw * 0.56f, by + 2.0f, fs * 0.88f, 1.0f * br, 0.92f * br, 0.92f * br, 1.0f, "ACK ALM");
}

/* Pilot Kneeboard / Cue Card Checklist Tablet */
static void iva_draw_kneeboard_hud(const SimIvaState *iva, SimHudGpuBatch *b,
                                   float win_w, float win_h) {
    float px, py, pw, ph;
    if (!iva_plane_screen_rect(&iva->last_vp_cockpit, &iva->kneeboard.plane, win_w, win_h, &px, &py, &pw, &ph)) {
        return;
    }
    float fs = iva_clampf(pw * 0.072f, 7.2f, 10.5f);
    sim_hud_gpu_rect(b, px, py, pw, ph, 0.03f, 0.05f, 0.08f, 0.90f);
    sim_hud_gpu_text(b, px + 5.0f, py + 4.0f, fs, 0.98f, 0.84f, 0.36f, 1.0f, "ARTEMIS II CUE");

    static const char *phases[5] = { "1.PAD CHK", "2.ASCENT", "3.ORBIT", "4.REENTRY", "5.CHUTE" };
    for (uint32_t i = 0; i < 5U; ++i) {
        bool cur = (iva->kneeboard.active_phase == i);
        float ry = py + ph * (0.14f + (float)i * 0.082f);
        if (cur) sim_hud_gpu_rect(b, px + 3.0f, ry - 1.0f, pw - 6.0f, ph * 0.078f, 0.14f, 0.38f, 0.24f, 0.90f);
        sim_hud_gpu_text(b, px + 6.0f, ry, fs * 0.90f,
                         cur ? 0.56f : 0.72f, cur ? 1.00f : 0.80f, cur ? 0.68f : 0.88f, 1.0f, phases[i]);
    }

    /* Quick GNC buttons (AUTO ASC / ABORT) + 4 Camera Preset buttons (1..4) */
    sim_hud_gpu_rect(b, px + 3.0f, py + ph * 0.58f, pw * 0.46f, ph * 0.15f, 0.12f, 0.42f, 0.26f, 0.95f);
    sim_hud_gpu_text(b, px + 7.0f, py + ph * 0.62f, fs * 0.85f, 0.95f, 1.0f, 0.95f, 1.0f, "ASC");
    sim_hud_gpu_rect(b, px + pw * 0.52f, py + ph * 0.58f, pw * 0.45f, ph * 0.15f, 0.48f, 0.14f, 0.16f, 0.95f);
    sim_hud_gpu_text(b, px + pw * 0.56f, py + ph * 0.62f, fs * 0.85f, 1.0f, 0.90f, 0.90f, 1.0f, "ABR");

    float bw4 = pw * 0.24f;
    static const char *vl[4] = { "V1", "V2", "V3", "V4" };
    for (int i = 0; i < 4; ++i) {
        bool sel = ((int)iva->view_preset == i);
        sim_hud_gpu_rect(b, px + 2.0f + (float)i * (pw * 0.245f), py + ph * 0.78f, bw4, ph * 0.18f,
                         sel ? 0.18f : 0.08f, sel ? 0.46f : 0.16f, sel ? 0.68f : 0.24f, 0.95f);
        sim_hud_gpu_text(b, px + 6.0f + (float)i * (pw * 0.245f), py + ph * 0.83f, fs * 0.85f,
                         0.96f, 0.98f, 1.0f, 1.0f, vl[i]);
    }
}

void sim_iva_append_hud(const SimIvaState *iva, const SimWorld *w, const SimGncState *gnc,
                        SimHudGpuBatch *batch, float win_w, float win_h) {
    if (!iva || !batch) return;
    batch->nav_rad_px = 0.0f;

    /* 1. Render all 3 Honeywell Vertical Glass Displays + Pilot Kneeboard */
    iva_draw_left_du_pfd(iva, w, gnc, batch, win_w, win_h);
    iva_draw_center_du_gnc(iva, w, gnc, batch, win_w, win_h);
    iva_draw_right_du_sys(iva, w, batch, win_w, win_h);
    iva_draw_kneeboard_hud(iva, batch, win_w, win_h);

    /* 2. Project 6 Glare-Shield Caution & Warning Annunciator Labels */
    for (uint32_t i = 0; i < SIM_IVA_ANNUN_COUNT; ++i) {
        const SimIvaAnnunciator *an = &iva->annunciators[i];
        float ax, ay;
        if (iva_project_3d(&iva->last_vp_cockpit, iva_add(an->pos, iva_v3(0.0f, 0.0f, 0.012f)),
                           win_w, win_h, &ax, &ay)) {
            float lum = an->lit ? 1.00f : 0.52f;
            sim_hud_gpu_text(batch, ax - 24.0f, ay - 4.5f, 8.8f, lum, lum, lum, 0.96f, an->label);
        }
    }

    /* 3. Project Key Functional Switch Labels & Guarded STAGE Placard */
    for (uint32_t i = 0; i < iva->switch_count; ++i) {
        const SimIvaSwitchControl *sw = &iva->switches[i];
        if (sw->id >= SIM_IVA_SW_FUNC_COUNT || sw->id == SIM_IVA_SW_STAGE_FIRE) continue;
        float sx, sy;
        Vec3f lp = iva_add(sw->pos, iva_v3(0.0f, (sw->id == SIM_IVA_SW_STAGE_GUARD) ? -0.040f : -0.017f, 0.014f));
        if (iva_project_3d(&iva->last_vp_cockpit, lp, win_w, win_h, &sx, &sy)) {
            if (sw->id == SIM_IVA_SW_STAGE_GUARD) {
                sim_hud_gpu_text(batch, sx - 18.0f, sy - 4.0f, 9.5f, 1.00f, 0.34f, 0.22f, 1.0f,
                                 iva->stage_cover_open ? "ARMED!" : "STAGE");
            } else {
                bool hov = (iva->hover_detail.switch_idx == (int32_t)i);
                sim_hud_gpu_text(batch, sx - 16.0f, sy - 3.5f, 7.6f,
                                 hov ? 1.00f : 0.78f, hov ? 0.90f : 0.88f, hov ? 0.28f : 0.96f, 0.95f,
                                 sw->label);
            }
        }
    }

    /* 4. Project Forward Docking Hatch Yellow-Black Hazard Placard Legends */
    static const char *h_lbl[2] = { "DOCK HATCH", "KEEP CLEAR" };
    for (int p = 0; p < 2; ++p) {
        float hx, hy;
        if (iva_project_3d(&iva->last_vp_cockpit, iva_add(iva->hatch.placard_pos[p], iva_v3(0.0f, 0.0f, 0.012f)),
                           win_w, win_h, &hx, &hy)) {
            sim_hud_gpu_text(batch, hx - 28.0f, hy - 4.0f, 8.2f, 1.00f, 0.82f, 0.18f, 0.92f, h_lbl[p]);
        }
    }

    /* 5. Hover Action Tooltip & Top Minimal Orion IVA Banner */
    if (iva->hover_tooltip[0]) {
        float tw = 276.0f;
        float tx = (win_w - tw) * 0.5f;
        float ty = win_h - 36.0f;
        sim_hud_gpu_panel(batch, tx, ty, tw, 24.0f, 0.32f, 0.90f, 1.00f);
        sim_hud_gpu_text(batch, tx + 12.0f, ty + 6.0f, 10.5f, 0.96f, 0.98f, 1.00f, 1.0f, iva->hover_tooltip);
    }
    sim_hud_gpu_text(batch, 14.0f, 10.0f, 10.0f, 0.62f, 0.88f, 0.98f, 0.86f,
                     "ORION ARTEMIS II IVA [1-4: VIEW | RMB/MMB: LOOK | WHEEL: ZOOM | LMB: CONTROLS | C: EXT]");
}
