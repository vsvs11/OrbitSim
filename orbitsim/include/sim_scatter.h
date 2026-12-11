#ifndef SIM_SCATTER_H
#define SIM_SCATTER_H

#include "sim_craft_gfx.h"
#include "sim_terrain.h"
#include "sim_world.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define SIM_SCATTER_MAX_VERTS      24576U
#define SIM_SCATTER_MAX_INDICES    65536U
#define SIM_SCATTER_CELL_M         16.0
#define SIM_SCATTER_RADIUS_M       176.0
#define SIM_SCATTER_MAX_ALT_M      1450.0
#define SIM_WHEEL_TRACK_CAP        160U

typedef struct {
    int32_t body_idx;
    Vec3d   left_body_m;
    Vec3d   right_body_m;
    Vec3d   up_loc;
    float   half_w_m;
    float   dist_acc_m;
    bool    break_strip;
} SimWheelTrackStamp;

typedef struct {
    bool    valid;
    int32_t body_idx;
    int32_t proj_face;
    int32_t cell_x;
    int32_t cell_z;
    Vec3d   patch_anchor_loc;
    uint32_t track_version;
    uint32_t object_count;

    SimWheelTrackStamp tracks[SIM_WHEEL_TRACK_CAP];
    uint32_t track_head;
    uint32_t track_count;
    int32_t  last_rover_id;
    int32_t  last_rover_body;
    Vec3d    last_stamp_body_m;
    float    track_dist_acc;
    bool     has_last_stamp;
} SimScatterState;

static inline void sim_scatter_reset(SimScatterState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->body_idx        = -1;
    st->proj_face       = -1;
    st->last_rover_id   = -1;
    st->last_rover_body = -1;
}

static inline uint32_t sim_sc_hash32(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    return x;
}

static inline float sim_sc_rand01(uint32_t h) {
    return (float)(h & 0xFFFFFFU) / 16777216.0f;
}

static inline void sim_sc_enu_basis(Vec3d up_loc, Vec3d *out_n, Vec3d *out_e) {
    Vec3d pole = (fabs(up_loc.y) < 0.94) ? vec3d_make(0.0, 1.0, 0.0) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d east = vec3d_norm(vec3d_cross(pole, up_loc));
    Vec3d north = vec3d_norm(vec3d_cross(up_loc, east));
    *out_n = north;
    *out_e = east;
}

static inline int32_t sim_sc_pick_face(Vec3d u) {
    double ax = fabs(u.x), ay = fabs(u.y), az = fabs(u.z);
    if (ax >= ay && ax >= az) return (u.x >= 0.0) ? 0 : 1;
    if (ay >= ax && ay >= az) return (u.y >= 0.0) ? 2 : 3;
    return (u.z >= 0.0) ? 4 : 5;
}

static inline void sim_sc_dir_to_face_m(int32_t face, Vec3d u, double radius_m, double *ox, double *oz) {
    double d = 1.0, px = 0.0, pz = 0.0;
    switch (face) {
    case 0: d = fmax( u.x, 1e-6); px =  u.z / d; pz =  u.y / d; break;
    case 1: d = fmax(-u.x, 1e-6); px = -u.z / d; pz =  u.y / d; break;
    case 2: d = fmax( u.y, 1e-6); px =  u.x / d; pz = -u.z / d; break;
    case 3: d = fmax(-u.y, 1e-6); px =  u.x / d; pz =  u.z / d; break;
    case 4: d = fmax( u.z, 1e-6); px = -u.x / d; pz =  u.y / d; break;
    default:d = fmax(-u.z, 1e-6); px =  u.x / d; pz =  u.y / d; break;
    }
    *ox = px * radius_m;
    *oz = pz * radius_m;
}

static inline Vec3d sim_sc_face_m_to_dir(int32_t face, double mx, double mz, double radius_m) {
    double px = mx / fmax(radius_m, 100.0);
    double pz = mz / fmax(radius_m, 100.0);
    switch (face) {
    case 0: return vec3d_norm(vec3d_make( 1.0,  pz,  px));
    case 1: return vec3d_norm(vec3d_make(-1.0,  pz, -px));
    case 2: return vec3d_norm(vec3d_make(  px, 1.0, -pz));
    case 3: return vec3d_norm(vec3d_make(  px,-1.0,  pz));
    case 4: return vec3d_norm(vec3d_make( -px,  pz, 1.0));
    default:return vec3d_norm(vec3d_make(  px,  pz,-1.0));
    }
}

static inline void sim_scatter_record_rover_tracks(SimScatterState *st, const SimWorld *world) {
    if (!st || !world) return;
    const SimWorldEntity *act = sim_world_active_const(world);
    if (!act || !act->active || !act->vessel.is_rover) return;

    const SimVessel *rv = &act->vessel;
    if (rv->soi_body < 0 || rv->soi_body >= SIM_BODY_COUNT) return;
    if (!rv->rover_grounded || fabs(rv->rover_speed_mps) < 0.35) {
        if (!rv->rover_grounded) st->has_last_stamp = false;
        return;
    }

    const SimCelestialBody *b = &world->solar.bodies[rv->soi_body];
    if (!sim_body_is_solid(b->surface_type)) return;

    Quatd inv_bq = sim_quatd_conj(b->rot_quat);
    Vec3d pos_body = quatd_rotate_vec3(inv_bq, rv->rel_pos_m);

    bool switched = ((int32_t)act->id != st->last_rover_id || rv->soi_body != st->last_rover_body);
    double step_d = st->has_last_stamp ? vec3d_len(vec3d_sub(pos_body, st->last_stamp_body_m)) : 999.0;
    if (!switched && st->has_last_stamp && step_d < 0.95) return;

    Vec3d r_left_w = quatd_rotate_vec3(rv->att, vec3d_make(1.0, 0.0, 0.0));
    Vec3d r_fwd_w  = quatd_rotate_vec3(rv->att, vec3d_make(0.0, 0.0, 1.0));
    double track_x = (rv->rover_variant == 3U) ? 0.92 : 1.08;
    float  half_w  = (rv->rover_variant == 3U) ? 0.14f : 0.18f;

    Vec3d rear_rel = vec3d_sub(rv->rel_pos_m, vec3d_scale(r_fwd_w, 1.05));
    Vec3d l_rel    = vec3d_add(rear_rel, vec3d_scale(r_left_w,  track_x));
    Vec3d r_rel    = vec3d_add(rear_rel, vec3d_scale(r_left_w, -track_x));

    Vec3d l_loc = vec3d_norm(quatd_rotate_vec3(inv_bq, l_rel));
    Vec3d r_loc = vec3d_norm(quatd_rotate_vec3(inv_bq, r_rel));
    double hl = sim_terrain_height_dir_m(rv->soi_body, b->surface_type, b->radius_m, l_loc);
    double hr = sim_terrain_height_dir_m(rv->soi_body, b->surface_type, b->radius_m, r_loc);

    if (switched || !st->has_last_stamp || step_d > 6.5) {
        st->track_dist_acc = 0.0f;
    } else {
        st->track_dist_acc += (float)step_d;
    }

    uint32_t slot = st->track_head % SIM_WHEEL_TRACK_CAP;
    SimWheelTrackStamp *ts = &st->tracks[slot];
    ts->body_idx     = rv->soi_body;
    ts->left_body_m  = vec3d_scale(l_loc, b->radius_m + hl + 0.042);
    ts->right_body_m = vec3d_scale(r_loc, b->radius_m + hr + 0.042);
    ts->up_loc       = vec3d_norm(vec3d_add(l_loc, r_loc));
    ts->half_w_m     = half_w;
    ts->dist_acc_m   = st->track_dist_acc;
    ts->break_strip  = (switched || !st->has_last_stamp || step_d > 6.5);

    st->track_head = (st->track_head + 1U) % SIM_WHEEL_TRACK_CAP;
    if (st->track_count < SIM_WHEEL_TRACK_CAP) st->track_count++;
    st->last_rover_id     = (int32_t)act->id;
    st->last_rover_body   = rv->soi_body;
    st->last_stamp_body_m = pos_body;
    st->has_last_stamp    = true;
    st->track_version++;
}

static inline void sim_sc_add_faceted_rock(SimCraftMesh *m,
                                           float cx, float cy, float cz,
                                           float rx, float ry, float rz,
                                           float yaw, uint32_t seed, int mat_tag,
                                           bool flat_top, bool jagged_spire) {
    const uint32_t stacks = 4U;
    const uint32_t slices = 7U;
    if (!sim_craft_mesh_reserve(m, (stacks + 1U) * (slices + 1U), stacks * slices * 6U)) return;

    uint32_t base = m->vertex_count;
    float tag_w = -4.5f - (float)mat_tag;
    float cyaw = cosf(yaw), syaw = sinf(yaw);
    float ph1 = (float)(seed & 63U) * 0.41f;
    float ph2 = (float)((seed >> 6) & 63U) * 0.57f;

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

            float n = 0.78f
                    + 0.16f * sinf(dx * 3.1f + dy * 2.4f + ph1) * cosf(dz * 2.8f - ph2)
                    + 0.11f * cosf(dx * 5.2f - dz * 4.5f + ph2);
            if (flat_top && dy > 0.35f) {
                dy = 0.35f + (dy - 0.35f) * 0.35f;
                n *= 1.06f;
            }
            if (jagged_spire) {
                float tip = (dy > 0.0f) ? (1.0f - 0.48f * dy) : 1.08f;
                dx *= tip; dz *= tip;
                n *= (0.85f + 0.25f * fabsf(sinf(phi * 3.0f + ph1)));
            }
            if (dy < -0.30f) n *= 0.78f;

            float px = dx * rx * n, py = dy * ry * n, pz = dz * rz * n;
            float rpx = px * cyaw - pz * syaw, rpz = px * syaw + pz * cyaw;
            float rnx = dx * cyaw - dz * syaw, rnz = dx * syaw + dz * cyaw;
            float nl = sqrtf(rnx * rnx + dy * dy + rnz * rnz + 1e-6f);

            SimCraftVertex *vt = &m->vertices[m->vertex_count++];
            vt->pos[0] = cx + rpx; vt->pos[1] = cy + py; vt->pos[2] = cz + rpz;
            vt->normal[0] = rnx / nl; vt->normal[1] = dy / nl; vt->normal[2] = rnz / nl;
            vt->tangent[0] = -sinf(phi + yaw); vt->tangent[1] = 0.0f; vt->tangent[2] = cosf(phi + yaw);
            vt->tangent[3] = tag_w;
            vt->uv[0] = u; vt->uv[1] = v;
        }
    }

    for (uint32_t iy = 0; iy < stacks; ++iy) {
        for (uint32_t ix = 0; ix < slices; ++ix) {
            uint32_t a = base + iy * (slices + 1U) + ix;
            uint32_t b = a + (slices + 1U);
            m->indices[m->index_count++] = a; m->indices[m->index_count++] = b + 1U; m->indices[m->index_count++] = a + 1U;
            m->indices[m->index_count++] = a; m->indices[m->index_count++] = b;      m->indices[m->index_count++] = b + 1U;
        }
    }
}

static inline void sim_sc_add_earth_tree(SimCraftMesh *m, float cx, float cy, float cz,
                                         float h_tree, float rad_tree, uint32_t seed) {
    const uint32_t segs = 6U;
    if (!sim_craft_mesh_reserve(m, 96U, 216U)) return;

    float yaw = sim_sc_rand01(seed) * 6.283f;
    float trunk_h = h_tree * 0.28f;
    float trunk_r = fmaxf(rad_tree * 0.14f, 0.12f);

    for (int part = 0; part < 4; ++part) {
        bool is_trunk = (part == 0);
        float y0 = is_trunk ? (cy - 0.25f) : (cy + trunk_h * 0.72f + (float)(part - 1) * h_tree * 0.24f);
        float y1 = is_trunk ? (cy + trunk_h + 0.15f) : (y0 + h_tree * (0.42f - (float)(part - 1) * 0.05f));
        float r0 = is_trunk ? (trunk_r * 1.25f) : (rad_tree * (1.05f - (float)(part - 1) * 0.24f));
        float r1 = is_trunk ? (trunk_r * 0.80f) : 0.06f;
        float tag_w = is_trunk ? (-4.5f - 9.0f) : (-4.5f - 8.0f);
        float ang_off = yaw + (float)part * 0.52f;

        uint32_t base = m->vertex_count;
        for (uint32_t i = 0; i <= segs; ++i) {
            float a = ang_off + (float)(2.0 * SIM_PI * (double)(i % segs) / (double)segs);
            float ca = cosf(a), sa = sinf(a);
            float ny = is_trunk ? 0.0f : 0.42f;
            float nl = sqrtf(ca * ca + ny * ny + sa * sa);

            SimCraftVertex *vb = &m->vertices[m->vertex_count++];
            vb->pos[0] = cx + ca * r0; vb->pos[1] = y0; vb->pos[2] = cz + sa * r0;
            vb->normal[0] = ca / nl; vb->normal[1] = ny / nl; vb->normal[2] = sa / nl;
            vb->tangent[0] = -sa; vb->tangent[1] = 0.0f; vb->tangent[2] = ca; vb->tangent[3] = tag_w;
            vb->uv[0] = (float)i / (float)segs; vb->uv[1] = 0.0f;

            SimCraftVertex *vt = &m->vertices[m->vertex_count++];
            vt->pos[0] = cx + ca * r1; vt->pos[1] = y1; vt->pos[2] = cz + sa * r1;
            vt->normal[0] = ca / nl; vt->normal[1] = ny / nl; vt->normal[2] = sa / nl;
            vt->tangent[0] = -sa; vt->tangent[1] = 0.0f; vt->tangent[2] = ca; vt->tangent[3] = tag_w;
            vt->uv[0] = (float)i / (float)segs; vt->uv[1] = 1.0f;
        }
        for (uint32_t i = 0; i < segs; ++i) {
            uint32_t b0 = base + i * 2U;
            m->indices[m->index_count++] = b0; m->indices[m->index_count++] = b0 + 3U; m->indices[m->index_count++] = b0 + 2U;
            m->indices[m->index_count++] = b0; m->indices[m->index_count++] = b0 + 1U; m->indices[m->index_count++] = b0 + 3U;
        }
    }
}

static inline void sim_sc_append_tracks(SimCraftMesh *out, const SimScatterState *st,
                                        int32_t body_idx, Vec3d anchor_loc_m,
                                        Vec3d n_loc, Vec3d up_loc, Vec3d e_loc) {
    if (!st || st->track_count < 2U) return;
    uint32_t total = st->track_count;
    uint32_t start = (st->track_head + SIM_WHEEL_TRACK_CAP - total) % SIM_WHEEL_TRACK_CAP;
    const float tag_w = -4.5f - 10.0f;

    for (uint32_t k = 1U; k < total; ++k) {
        const SimWheelTrackStamp *s0 = &st->tracks[(start + k - 1U) % SIM_WHEEL_TRACK_CAP];
        const SimWheelTrackStamp *s1 = &st->tracks[(start + k)      % SIM_WHEEL_TRACK_CAP];
        if (s1->break_strip || s0->body_idx != body_idx || s1->body_idx != body_idx) continue;

        for (int side = 0; side < 2; ++side) {
            Vec3d p0 = (side == 0) ? s0->left_body_m : s0->right_body_m;
            Vec3d p1 = (side == 0) ? s1->left_body_m : s1->right_body_m;
            Vec3d d0 = vec3d_sub(p0, anchor_loc_m);
            Vec3d d1 = vec3d_sub(p1, anchor_loc_m);
            Vec3f q0 = { (float)vec3d_dot(d0, n_loc), (float)vec3d_dot(d0, up_loc), (float)vec3d_dot(d0, e_loc) };
            Vec3f q1 = { (float)vec3d_dot(d1, n_loc), (float)vec3d_dot(d1, up_loc), (float)vec3d_dot(d1, e_loc) };
            if (q0.x * q0.x + q0.z * q0.z > 240.0f * 240.0f) continue;

            float fx = q1.x - q0.x, fz = q1.z - q0.z;
            float fl = sqrtf(fx * fx + fz * fz);
            if (fl < 0.05f) continue;
            float sx = (-fz / fl) * s1->half_w_m;
            float sz = ( fx / fl) * s1->half_w_m;

            if (!sim_craft_mesh_reserve(out, 4U, 6U)) return;
            uint32_t base = out->vertex_count;
            Vec3f pts[4] = {
                { q0.x - sx, q0.y, q0.z - sz },
                { q0.x + sx, q0.y, q0.z + sz },
                { q1.x - sx, q1.y, q1.z - sz },
                { q1.x + sx, q1.y, q1.z + sz }
            };
            float uvs[4][2] = {
                { 0.0f, s0->dist_acc_m }, { 1.0f, s0->dist_acc_m },
                { 0.0f, s1->dist_acc_m }, { 1.0f, s1->dist_acc_m }
            };
            for (int vi = 0; vi < 4; ++vi) {
                SimCraftVertex *vt = &out->vertices[out->vertex_count++];
                vt->pos[0] = pts[vi].x; vt->pos[1] = pts[vi].y; vt->pos[2] = pts[vi].z;
                vt->normal[0] = 0.0f; vt->normal[1] = 1.0f; vt->normal[2] = 0.0f;
                vt->tangent[0] = 1.0f; vt->tangent[1] = 0.0f; vt->tangent[2] = 0.0f; vt->tangent[3] = tag_w;
                vt->uv[0] = uvs[vi][0]; vt->uv[1] = uvs[vi][1];
            }
            out->indices[out->index_count++] = base + 0U; out->indices[out->index_count++] = base + 2U; out->indices[out->index_count++] = base + 1U;
            out->indices[out->index_count++] = base + 1U; out->indices[out->index_count++] = base + 2U; out->indices[out->index_count++] = base + 3U;
        }
    }
}

static inline bool sim_scatter_needs_rebuild(const SimScatterState *st,
                                             int32_t body_idx,
                                             Vec3d focus_dir_loc,
                                             Vec3d patch_anchor_loc,
                                             double radius_m,
                                             uint32_t built_track_ver) {
    if (!st || !st->valid || st->body_idx != body_idx) return true;
    if (st->track_version != built_track_ver) return true;
    if (vec3d_len(vec3d_sub(st->patch_anchor_loc, patch_anchor_loc)) > 1.0e-7) return true;
    int32_t face = sim_sc_pick_face(focus_dir_loc);
    if (face != st->proj_face) return true;
    double fx = 0.0, fz = 0.0;
    sim_sc_dir_to_face_m(face, focus_dir_loc, radius_m, &fx, &fz);
    int32_t cx = (int32_t)floor(fx / SIM_SCATTER_CELL_M);
    int32_t cz = (int32_t)floor(fz / SIM_SCATTER_CELL_M);
    return (cx != st->cell_x || cz != st->cell_z);
}

static inline bool sim_scatter_build_mesh(SimScatterState *st,
                                          int32_t body_idx,
                                          const SimCelestialBody *b,
                                          Vec3d focus_dir_loc,
                                          Vec3d patch_anchor_loc,
                                          SimCraftMesh *out) {
    if (!st || !b || !out || !sim_body_is_solid(b->surface_type)) return false;
    sim_craft_mesh_free(out);

    Vec3d up_anc = vec3d_norm(patch_anchor_loc);
    Vec3d n_loc, e_loc;
    sim_sc_enu_basis(up_anc, &n_loc, &e_loc);
    Vec3d anchor_loc_m = vec3d_scale(up_anc, b->radius_m);

    int32_t face = sim_sc_pick_face(focus_dir_loc);
    double fcx_m = 0.0, fcz_m = 0.0;
    sim_sc_dir_to_face_m(face, focus_dir_loc, b->radius_m, &fcx_m, &fcz_m);
    int32_t cx0 = (int32_t)floor(fcx_m / SIM_SCATTER_CELL_M);
    int32_t cz0 = (int32_t)floor(fcz_m / SIM_SCATTER_CELL_M);

    bool is_earth = (body_idx == SIM_BODY_EARTH);
    Vec3d pad_dir = vec3d_make(0.0, 1.0, 0.0);
    if (is_earth) {
        double cl = cos(SIM_EARTH_PAD_LAT_RAD);
        pad_dir = vec3d_make(cl * sin(SIM_EARTH_PAD_LON_RAD), sin(SIM_EARTH_PAD_LAT_RAD), cl * cos(SIM_EARTH_PAD_LON_RAD));
    }

    int surf_t = (int)b->surface_type;
    bool is_mars   = (b->surface_type == SIM_SURF_MARS_LIKE);
    bool is_europa = (b->surface_type == SIM_SURF_ICE_EUROPA);
    bool is_io     = (b->surface_type == SIM_SURF_VOLCANIC_IO);

    const int half_cells = 11;
    uint32_t obj_cnt = 0U;

    for (int dz = -half_cells; dz <= half_cells; ++dz) {
        for (int dx = -half_cells; dx <= half_cells; ++dx) {
            int32_t gx = cx0 + dx;
            int32_t gz = cz0 + dz;

            uint32_t h0 = sim_sc_hash32((uint32_t)(gx * 73856093) ^ (uint32_t)(gz * 19349663) ^
                                        (uint32_t)(face * 83492791) ^ (uint32_t)(body_idx * 2654435761U));
            float prob = sim_sc_rand01(h0);
            float density_thr = is_earth ? 0.34f : (is_europa ? 0.32f : 0.40f);
            if (prob > density_thr) continue;

            uint32_t h1 = sim_sc_hash32(h0 ^ 0x9e3779b9U);
            uint32_t h2 = sim_sc_hash32(h1 ^ 0x85ebca6bU);
            uint32_t h3 = sim_sc_hash32(h2 ^ 0xc2b2ae35U);

            double wx_m = ((double)gx + 0.14 + 0.72 * (double)sim_sc_rand01(h1)) * SIM_SCATTER_CELL_M;
            double wz_m = ((double)gz + 0.14 + 0.72 * (double)sim_sc_rand01(h2)) * SIM_SCATTER_CELL_M;
            double d_foc = hypot(wx_m - fcx_m, wz_m - fcz_m);
            if (d_foc > SIM_SCATTER_RADIUS_M) continue;

            float edge_scale = 1.0f - sim_smoothstepf(136.0f, (float)SIM_SCATTER_RADIUS_M, (float)d_foc);
            if (edge_scale < 0.08f) continue;

            Vec3d p_dir = sim_sc_face_m_to_dir(face, wx_m, wz_m, b->radius_m);
            if (is_earth) {
                double pad_d = vec3d_len(vec3d_sub(p_dir, pad_dir)) * b->radius_m;
                if (pad_d < 196.0) continue;
            }

            SimTerrainSample smp;
            sim_terrain_sample_dir(body_idx, b->surface_type, b->radius_m, p_dir, &smp);
            if (smp.is_water) continue;
            if (is_earth && smp.height_m < 2.5) continue;

            Vec3d p_body = vec3d_scale(p_dir, b->radius_m + smp.height_m);
            Vec3d dp     = vec3d_sub(p_body, anchor_loc_m);
            float lx = (float)vec3d_dot(dp, n_loc);
            float ly = (float)vec3d_dot(dp, up_anc);
            float lz = (float)vec3d_dot(dp, e_loc);

            if (out->vertex_count + 140U >= SIM_SCATTER_MAX_VERTS ||
                out->index_count  + 340U >= SIM_SCATTER_MAX_INDICES) {
                break;
            }

            float sz_r = sim_sc_rand01(h3);
            float yaw  = sim_sc_rand01(h0 >> 3) * (float)(2.0 * SIM_PI);

            if (is_earth && smp.biome_param < 0.56f && (h3 & 3U) != 0U) {
                float th = (3.4f + 5.8f * sz_r * sz_r) * edge_scale;
                float tr = (1.3f + 1.6f * sz_r) * edge_scale;
                sim_sc_add_earth_tree(out, lx, ly, lz, th, tr, h1);
                obj_cnt++;
                continue;
            }

            float base_r = (0.34f + 1.85f * sz_r * sz_r) * edge_scale;
            float rx = base_r * (0.85f + 0.55f * sim_sc_rand01(h1 >> 2));
            float rz = base_r * (0.85f + 0.55f * sim_sc_rand01(h2 >> 2));
            float ry = base_r * (is_europa ? (1.15f + 1.10f * sz_r)
                               : (is_mars  ? (0.48f + 0.45f * sim_sc_rand01(h3 >> 4))
                               : (is_io    ? (0.95f + 0.90f * sz_r)
                                           : (0.55f + 0.55f * sim_sc_rand01(h3 >> 4)))));

            bool flat_top = is_mars && ((h2 & 1U) == 0U);
            bool spire    = is_europa || (is_io && ((h1 & 1U) == 0U));
            sim_sc_add_faceted_rock(out, lx, ly + ry * 0.48f, lz, rx, ry, rz, yaw, h0, surf_t, flat_top, spire);
            obj_cnt++;

            if (base_r > 0.85f && (h2 & 3U) != 0U &&
                out->vertex_count + 50U < SIM_SCATTER_MAX_VERTS &&
                out->index_count  + 200U < SIM_SCATTER_MAX_INDICES) {
                float ca = yaw + 1.8f;
                float off_d = fmaxf(rx, rz) * 1.15f + 0.35f;
                float cr = base_r * 0.38f;
                sim_sc_add_faceted_rock(out, lx + cosf(ca) * off_d, ly + cr * 0.35f, lz + sinf(ca) * off_d,
                                        cr * 1.2f, cr * 0.65f, cr * 0.95f, yaw + 0.9f, h2, surf_t, flat_top, false);
                obj_cnt++;
            }
        }
    }

    sim_sc_append_tracks(out, st, body_idx, anchor_loc_m, n_loc, up_anc, e_loc);

    st->valid            = true;
    st->body_idx         = body_idx;
    st->proj_face        = face;
    st->cell_x           = cx0;
    st->cell_z           = cz0;
    st->patch_anchor_loc = patch_anchor_loc;
    st->object_count     = obj_cnt;
    return true;
}

#endif /* SIM_SCATTER_H */
