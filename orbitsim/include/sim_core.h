#ifndef SIM_CORE_H
#define SIM_CORE_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define SIM_PI 3.14159265358979323846
#define SIM_DEG2RAD (SIM_PI / 180.0)
#define SIM_EARTH_RADIUS_M 6371000.0
#define SIM_RENDER_SCALE_KM 1.0e-3

/* ============================================================================
 * Double-precision 3D math (1:1 orbital world coordinates in meters)
 * ============================================================================ */

typedef struct {
    double x;
    double y;
    double z;
} Vec3d;

typedef struct {
    double w;
    double x;
    double y;
    double z;
} Quatd;

typedef struct {
    float x;
    float y;
    float z;
} Vec3f;

/* Column-major 4x4 matrix for Vulkan / GLSL */
typedef struct {
    float m[16];
} Mat4f;

static inline Vec3d vec3d_make(double x, double y, double z) {
    Vec3d v = {x, y, z};
    return v;
}

static inline Vec3d vec3d_add(Vec3d a, Vec3d b) {
    return vec3d_make(a.x + b.x, a.y + b.y, a.z + b.z);
}

static inline Vec3d vec3d_sub(Vec3d a, Vec3d b) {
    return vec3d_make(a.x - b.x, a.y - b.y, a.z - b.z);
}

static inline Vec3d vec3d_scale(Vec3d v, double s) {
    return vec3d_make(v.x * s, v.y * s, v.z * s);
}

static inline double vec3d_dot(Vec3d a, Vec3d b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline Vec3d vec3d_cross(Vec3d a, Vec3d b) {
    return vec3d_make(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

static inline double vec3d_len(Vec3d v) {
    return sqrt(vec3d_dot(v, v));
}

static inline Vec3d vec3d_norm(Vec3d v) {
    double len = vec3d_len(v);
    if (len < 1.0e-15) {
        return vec3d_make(0.0, 0.0, 0.0);
    }
    return vec3d_scale(v, 1.0 / len);
}

static inline Quatd quatd_identity(void) {
    Quatd q = {1.0, 0.0, 0.0, 0.0};
    return q;
}

static inline Quatd quatd_norm(Quatd q) {
    double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n < 1.0e-15) {
        return quatd_identity();
    }
    double inv = 1.0 / n;
    Quatd r = {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
    return r;
}

static inline Quatd quatd_from_axis_angle(Vec3d axis, double angle_rad) {
    Vec3d a = vec3d_norm(axis);
    double half = angle_rad * 0.5;
    double s = sin(half);
    Quatd q = {cos(half), a.x * s, a.y * s, a.z * s};
    return quatd_norm(q);
}

static inline Quatd quatd_mul(Quatd a, Quatd b) {
    Quatd r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}

static inline Vec3d quatd_rotate_vec3(Quatd q, Vec3d v) {
    Vec3d u = vec3d_make(q.x, q.y, q.z);
    Vec3d t = vec3d_scale(vec3d_cross(u, v), 2.0);
    return vec3d_add(v, vec3d_add(vec3d_scale(t, q.w), vec3d_cross(u, t)));
}

/* ============================================================================
 * Single-precision GPU matrices (Vulkan NDC: X right, Y down, Z in [0, 1])
 * ============================================================================ */

static inline Mat4f mat4f_identity(void) {
    Mat4f r;
    memset(&r, 0, sizeof(r));
    r.m[0] = 1.0f;
    r.m[5] = 1.0f;
    r.m[10] = 1.0f;
    r.m[15] = 1.0f;
    return r;
}

static inline Mat4f mat4f_mul(Mat4f a, Mat4f b) {
    Mat4f r;
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            r.m[c * 4 + row] =
                a.m[0 * 4 + row] * b.m[c * 4 + 0] +
                a.m[1 * 4 + row] * b.m[c * 4 + 1] +
                a.m[2 * 4 + row] * b.m[c * 4 + 2] +
                a.m[3 * 4 + row] * b.m[c * 4 + 3];
        }
    }
    return r;
}

static inline Mat4f mat4f_translate(float tx, float ty, float tz) {
    Mat4f r = mat4f_identity();
    r.m[12] = tx;
    r.m[13] = ty;
    r.m[14] = tz;
    return r;
}

static inline Mat4f mat4f_scale(float sx, float sy, float sz) {
    Mat4f r = mat4f_identity();
    r.m[0] = sx;
    r.m[5] = sy;
    r.m[10] = sz;
    return r;
}

static inline Mat4f mat4f_perspective_vk(float fov_y_rad, float aspect, float znear, float zfar) {
    Mat4f r;
    memset(&r, 0, sizeof(r));
    float f = 1.0f / tanf(fov_y_rad * 0.5f);
    r.m[0] = f / aspect;
    r.m[5] = -f; /* Vulkan clip-space Y flip */
    r.m[10] = zfar / (znear - zfar);
    r.m[11] = -1.0f;
    r.m[14] = (znear * zfar) / (znear - zfar);
    return r;
}

/* Floating-origin view matrix: camera sits strictly at (0, 0, 0) in render space */
static inline Mat4f mat4f_look_dir_origin(Vec3d forward, Vec3d world_up) {
    Vec3d f = vec3d_norm(forward);
    Vec3d s = vec3d_norm(vec3d_cross(f, world_up));
    if (vec3d_len(s) < 1.0e-9) {
        s = vec3d_make(1.0, 0.0, 0.0);
    }
    Vec3d u = vec3d_cross(s, f);

    Mat4f r = mat4f_identity();
    r.m[0] = (float)s.x;
    r.m[4] = (float)s.y;
    r.m[8] = (float)s.z;

    r.m[1] = (float)u.x;
    r.m[5] = (float)u.y;
    r.m[9] = (float)u.z;

    r.m[2] = (float)(-f.x);
    r.m[6] = (float)(-f.y);
    r.m[10] = (float)(-f.z);
    return r;
}

/* ============================================================================
 * Floating-Origin Orbital Camera (double precision)
 * ============================================================================ */

typedef struct {
    Vec3d focus_pos_m;
    Vec3d pan_offset_m;  /* Free RMB / 2-finger screen-plane pan offset in MAP view */
    double yaw_rad;
    double pitch_rad;
    double distance_m;
    double min_dist_m;
    double max_dist_m;
    double fov_y_deg;
    double render_scale; /* meters -> render units (default 1e-3 = km) */
} SimCamera;

static inline void sim_camera_init(SimCamera *cam) {
    cam->focus_pos_m = vec3d_make(0.0, 0.0, 0.0);
    cam->pan_offset_m = vec3d_make(0.0, 0.0, 0.0);
    cam->yaw_rad = 0.65;
    cam->pitch_rad = 0.35;
    cam->distance_m = 18000000.0; /* 18,000 km from Earth center */
    cam->min_dist_m = SIM_EARTH_RADIUS_M + 120000.0; /* 120 km LEO min in Stage 1 */
    cam->max_dist_m = 2.5e8; /* 250,000 km */
    cam->fov_y_deg = 52.0;
    cam->render_scale = SIM_RENDER_SCALE_KM;
}

static inline void sim_camera_orbit(SimCamera *cam, double dyaw, double dpitch) {
    const double max_pitch = 88.5 * SIM_DEG2RAD;
    cam->yaw_rad += dyaw;
    cam->pitch_rad += dpitch;
    if (cam->pitch_rad > max_pitch) cam->pitch_rad = max_pitch;
    if (cam->pitch_rad < -max_pitch) cam->pitch_rad = -max_pitch;
}

static inline void sim_camera_zoom(SimCamera *cam, double factor) {
    cam->distance_m *= factor;
    if (cam->distance_m < cam->min_dist_m) cam->distance_m = cam->min_dist_m;
    if (cam->distance_m > cam->max_dist_m) cam->distance_m = cam->max_dist_m;
}

static inline Vec3d sim_camera_target_pos(const SimCamera *cam) {
    return vec3d_add(cam->focus_pos_m, cam->pan_offset_m);
}

static inline Vec3d sim_camera_world_pos(const SimCamera *cam) {
    double cp = cos(cam->pitch_rad);
    Vec3d offset = vec3d_make(
        cam->distance_m * cp * sin(cam->yaw_rad),
        cam->distance_m * sin(cam->pitch_rad),
        cam->distance_m * cp * cos(cam->yaw_rad)
    );
    return vec3d_add(sim_camera_target_pos(cam), offset);
}

static inline Mat4f sim_camera_view_mat(const SimCamera *cam) {
    Vec3d target  = sim_camera_target_pos(cam);
    Vec3d cam_pos = sim_camera_world_pos(cam);
    Vec3d forward = vec3d_sub(target, cam_pos);
    return mat4f_look_dir_origin(forward, vec3d_make(0.0, 1.0, 0.0));
}

static inline void sim_camera_reset_pan(SimCamera *cam) {
    if (!cam) return;
    cam->pan_offset_m = vec3d_make(0.0, 0.0, 0.0);
}

static inline Vec3d sim_camera_screen_up(const SimCamera *cam) {
    double cp = cos(cam->pitch_rad);
    Vec3d fwd = vec3d_make(-cp * sin(cam->yaw_rad), -sin(cam->pitch_rad), -cp * cos(cam->yaw_rad));
    Vec3d right = vec3d_norm(vec3d_cross(fwd, vec3d_make(0.0, 1.0, 0.0)));
    if (vec3d_len(right) < 1.0e-6) right = vec3d_make(1.0, 0.0, 0.0);
    return vec3d_norm(vec3d_cross(right, fwd));
}

/* Returns [0..1] scrollbar position for MAP vertical pan (0=top, 0.5=centered, 1=bottom) */
static inline float sim_camera_get_pan_y_01(const SimCamera *cam) {
    if (!cam || cam->distance_m < 1.0) return 0.5f;
    Vec3d up = sim_camera_screen_up(cam);
    double span = cam->distance_m * 0.95;
    double cur = vec3d_dot(cam->pan_offset_m, up);
    double t = 0.5 - 0.5 * (cur / span);
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    return (float)t;
}

/* Sets MAP vertical pan smoothly from browser-style scrollbar position [0..1] */
static inline void sim_camera_set_pan_y_01(SimCamera *cam, float pos_01) {
    if (!cam) return;
    if (pos_01 < 0.0f) pos_01 = 0.0f;
    if (pos_01 > 1.0f) pos_01 = 1.0f;
    Vec3d up = sim_camera_screen_up(cam);
    double span = cam->distance_m * 0.95;
    double want_up = (1.0 - 2.0 * (double)pos_01) * span;
    double cur_up  = vec3d_dot(cam->pan_offset_m, up);
    cam->pan_offset_m = vec3d_add(cam->pan_offset_m, vec3d_scale(up, want_up - cur_up));
}

/* Free screen-plane panning in MAP view (desktop RMB drag / mobile 2-finger drag) */
static inline void sim_camera_pan(SimCamera *cam, double dx_px, double dy_px) {
    if (!cam) return;
    Mat4f v = sim_camera_view_mat(cam);
    Vec3d right = vec3d_make((double)v.m[0], (double)v.m[4], (double)v.m[8]);
    Vec3d up    = vec3d_make((double)v.m[1], (double)v.m[5], (double)v.m[9]);
    double scale = cam->distance_m * 0.00145;
    Vec3d delta = vec3d_add(vec3d_scale(right, -dx_px * scale),
                            vec3d_scale(up,     dy_px * scale));
    cam->pan_offset_m = vec3d_add(cam->pan_offset_m, delta);
    double max_pan = 7.5e12 /* ~50 AU */;
    double plen = vec3d_len(cam->pan_offset_m);
    if (plen > max_pan) {
        cam->pan_offset_m = vec3d_scale(cam->pan_offset_m, max_pan / plen);
    }
}

static inline void sim_camera_clip_planes(const SimCamera *cam, double focus_radius_m, float *out_near, float *out_far) {
    double alt_m = cam->distance_m - focus_radius_m;
    if (alt_m < 10000.0) alt_m = 10000.0;
    double znear = (alt_m * 0.02) * cam->render_scale;
    if (znear < 1.0) znear = 1.0;
    double zfar = (cam->distance_m + focus_radius_m * 2.0) * 6.0 * cam->render_scale;
    if (zfar < znear + 10000.0) zfar = znear + 10000.0;
    *out_near = (float)znear;
    *out_far = (float)zfar;
}

static inline Mat4f sim_camera_proj_mat(const SimCamera *cam, float aspect, double focus_radius_m, float *out_far) {
    float znear = 1.0f;
    float zfar = 100000.0f;
    sim_camera_clip_planes(cam, focus_radius_m, &znear, &zfar);
    if (out_far) *out_far = zfar;
    return mat4f_perspective_vk((float)(cam->fov_y_deg * SIM_DEG2RAD), aspect, znear, zfar);
}

static inline Mat4f sim_camera_model_mat_world(const SimCamera *cam, Vec3d obj_world_pos_m) {
    Vec3d cam_pos = sim_camera_world_pos(cam);
    Vec3d rel = vec3d_scale(vec3d_sub(obj_world_pos_m, cam_pos), cam->render_scale);
    return mat4f_translate((float)rel.x, (float)rel.y, (float)rel.z);
}

static inline Vec3f sim_camera_local_offset_f32(const SimCamera *cam, Vec3d obj_world_pos_m) {
    Vec3d cam_pos = sim_camera_world_pos(cam);
    Vec3d off = vec3d_scale(vec3d_sub(cam_pos, obj_world_pos_m), cam->render_scale);
    Vec3f r = {(float)off.x, (float)off.y, (float)off.z};
    return r;
}

/* ============================================================================
 * GPU Vertex / Push Constants & Stage 1 Procedural Geometry
 * ============================================================================ */

typedef struct {
    float pos[3];
    float normal[3];
    float color[3];
} SimVertex;

typedef struct {
    float mvp[16];
    float light_dir[4];
    float cam_pos[4];
} SimPushConstants;

typedef struct {
    SimVertex *vertices;
    uint32_t vertex_count;
    uint32_t *indices;
    uint32_t index_count;
} SimMesh;

static inline void sim_mesh_free(SimMesh *mesh) {
    free(mesh->vertices);
    free(mesh->indices);
    mesh->vertices = NULL;
    mesh->indices = NULL;
    mesh->vertex_count = 0;
    mesh->index_count = 0;
}

static inline double sim_planet_height_noise(double nx, double ny, double nz) {
    double h = 0.0;
    h += 0.50 * sin(nx * 3.1 + nz * 2.4) * cos(ny * 2.7 - nx * 1.3);
    h += 0.28 * sin(nx * 6.7 - ny * 5.2 + nz * 4.1);
    h += 0.14 * cos(nx * 13.4 + ny * 11.1 - nz * 9.8);
    h += 0.07 * sin(nx * 25.0 - nz * 22.0 + ny * 19.0);
    return h;
}

static inline bool sim_mesh_build_planet_scene(SimMesh *out_mesh, float radius_render) {
    const uint32_t stacks = 48;
    const uint32_t slices = 96;
    const uint32_t ring_segs = 128;

    uint32_t sphere_verts = (stacks + 1) * (slices + 1);
    uint32_t sphere_idxs = stacks * slices * 6;

    /* Equatorial orbital reference ring (double-sided thin ribbon, unlit) */
    uint32_t ring_verts = (ring_segs + 1) * 2;
    uint32_t ring_idxs = ring_segs * 12;

    uint32_t total_verts = sphere_verts + ring_verts;
    uint32_t total_idxs = sphere_idxs + ring_idxs;

    out_mesh->vertices = (SimVertex *)calloc(total_verts, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(total_idxs, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }

    uint32_t v = 0;
    for (uint32_t iy = 0; iy <= stacks; ++iy) {
        double theta = SIM_PI * (double)iy / (double)stacks;
        double st = sin(theta);
        double ct = cos(theta);
        for (uint32_t ix = 0; ix <= slices; ++ix) {
            double phi = 2.0 * SIM_PI * (double)ix / (double)slices;
            double nx = st * sin(phi);
            double ny = ct;
            double nz = st * cos(phi);

            double h = sim_planet_height_noise(nx, ny, nz);
            double lat = fabs(ny);
            float r_col, g_col, b_col;

            if (lat > 0.86 + h * 0.08) {
                /* Polar ice caps */
                r_col = 0.88f; g_col = 0.92f; b_col = 0.96f;
            } else if (h < 0.04) {
                /* Ocean depth shading */
                float t = (float)((h + 0.8) / 0.84);
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                r_col = 0.03f + 0.05f * t;
                g_col = 0.12f + 0.24f * t;
                b_col = 0.36f + 0.34f * t;
            } else if (h < 0.34) {
                /* Continents: forests and arid belts */
                float arid = (float)(1.0 - fabs(lat - 0.32) * 3.2);
                if (arid < 0.0f) arid = 0.0f;
                r_col = 0.16f + 0.44f * arid;
                g_col = 0.42f + 0.14f * arid;
                b_col = 0.14f + 0.10f * arid;
            } else {
                /* Highlands / mountains */
                float m = (float)((h - 0.34) * 2.2);
                if (m > 1.0f) m = 1.0f;
                r_col = 0.42f + 0.42f * m;
                g_col = 0.38f + 0.44f * m;
                b_col = 0.34f + 0.48f * m;
            }

            double elev = (h > 0.04) ? (1.0 + (h - 0.04) * 0.008) : 1.0;
            SimVertex *vert = &out_mesh->vertices[v++];
            vert->pos[0] = (float)(nx * radius_render * elev);
            vert->pos[1] = (float)(ny * radius_render * elev);
            vert->pos[2] = (float)(nz * radius_render * elev);
            vert->normal[0] = (float)nx;
            vert->normal[1] = (float)ny;
            vert->normal[2] = (float)nz;
            vert->color[0] = r_col;
            vert->color[1] = g_col;
            vert->color[2] = b_col;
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

    /* Reference equatorial orbit ring (altitude ~2000 km) */
    uint32_t ring_base = v;
    float r_inner = radius_render * 1.310f;
    float r_outer = radius_render * 1.322f;
    for (uint32_t i = 0; i <= ring_segs; ++i) {
        double a = 2.0 * SIM_PI * (double)i / (double)ring_segs;
        float ca = (float)cos(a);
        float sa = (float)sin(a);

        SimVertex *vi = &out_mesh->vertices[v++];
        vi->pos[0] = r_inner * sa;
        vi->pos[1] = 0.0f;
        vi->pos[2] = r_inner * ca;
        vi->normal[0] = 0.0f; vi->normal[1] = 0.0f; vi->normal[2] = 0.0f;
        vi->color[0] = 0.18f; vi->color[1] = 0.68f; vi->color[2] = 0.95f;

        SimVertex *vo = &out_mesh->vertices[v++];
        vo->pos[0] = r_outer * sa;
        vo->pos[1] = 0.0f;
        vo->pos[2] = r_outer * ca;
        vo->normal[0] = 0.0f; vo->normal[1] = 0.0f; vo->normal[2] = 0.0f;
        vo->color[0] = 0.18f; vo->color[1] = 0.68f; vo->color[2] = 0.95f;
    }

    for (uint32_t i = 0; i < ring_segs; ++i) {
        uint32_t i0 = ring_base + i * 2;
        uint32_t i1 = i0 + 1;
        uint32_t i2 = i0 + 2;
        uint32_t i3 = i0 + 3;

        /* Top face */
        out_mesh->indices[idx++] = i0;
        out_mesh->indices[idx++] = i1;
        out_mesh->indices[idx++] = i3;
        out_mesh->indices[idx++] = i0;
        out_mesh->indices[idx++] = i3;
        out_mesh->indices[idx++] = i2;

        /* Bottom face */
        out_mesh->indices[idx++] = i0;
        out_mesh->indices[idx++] = i3;
        out_mesh->indices[idx++] = i1;
        out_mesh->indices[idx++] = i0;
        out_mesh->indices[idx++] = i2;
        out_mesh->indices[idx++] = i3;
    }

    out_mesh->vertex_count = v;
    out_mesh->index_count = idx;
    return true;
}

static inline uint32_t sim_rng_next(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static inline float sim_rng_unit(uint32_t *state) {
    return (float)(sim_rng_next(state) & 0x00FFFFFFU) / 16777216.0f;
}

/* Unit-sphere starfield (scaled dynamically to 0.65 * zfar in render pass) */
static inline bool sim_mesh_build_starfield(SimMesh *out_mesh, uint32_t star_count) {
    out_mesh->vertices = (SimVertex *)calloc(star_count * 3, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(star_count * 3, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }

    uint32_t seed = 0x5EED1109U;
    uint32_t v = 0;
    uint32_t idx = 0;

    for (uint32_t i = 0; i < star_count; ++i) {
        double z = (double)sim_rng_unit(&seed) * 2.0 - 1.0;
        double phi = (double)sim_rng_unit(&seed) * 2.0 * SIM_PI;
        double r_xy = sqrt(1.0 - z * z);
        Vec3d dir = vec3d_make(r_xy * cos(phi), z, r_xy * sin(phi));

        Vec3d up = (fabs(dir.y) < 0.9) ? vec3d_make(0.0, 1.0, 0.0) : vec3d_make(1.0, 0.0, 0.0);
        Vec3d right = vec3d_norm(vec3d_cross(up, dir));
        Vec3d bitan = vec3d_cross(dir, right);

        double sz = 0.0016 + 0.0024 * (double)sim_rng_unit(&seed);
        float bright = 0.35f + 0.65f * sim_rng_unit(&seed);
        float tint = sim_rng_unit(&seed);

        float cr = bright;
        float cg = bright;
        float cb = bright;
        if (tint < 0.25f) {
            cr *= 0.78f; cg *= 0.88f; cb *= 1.00f; /* Blue-white */
        } else if (tint > 0.75f) {
            cr *= 1.00f; cg *= 0.84f; cb *= 0.68f; /* Warm orange */
        }

        /* Triangle facing inward toward camera at origin */
        Vec3d p0 = vec3d_add(dir, vec3d_scale(bitan, sz));
        Vec3d p1 = vec3d_add(dir, vec3d_add(vec3d_scale(right, sz * 0.866), vec3d_scale(bitan, -sz * 0.5)));
        Vec3d p2 = vec3d_add(dir, vec3d_add(vec3d_scale(right, -sz * 0.866), vec3d_scale(bitan, -sz * 0.5)));

        Vec3d pts[3] = {p0, p1, p2};
        for (int k = 0; k < 3; ++k) {
            SimVertex *sv = &out_mesh->vertices[v];
            sv->pos[0] = (float)pts[k].x;
            sv->pos[1] = (float)pts[k].y;
            sv->pos[2] = (float)pts[k].z;
            sv->normal[0] = 0.0f;
            sv->normal[1] = 0.0f;
            sv->normal[2] = 0.0f;
            sv->color[0] = cr;
            sv->color[1] = cg;
            sv->color[2] = cb;
            out_mesh->indices[idx++] = v++;
        }
    }

    out_mesh->vertex_count = v;
    out_mesh->index_count = idx;
    return true;
}

#endif /* SIM_CORE_H */
