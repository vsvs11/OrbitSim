#ifndef SIM_SOLAR_H
#define SIM_SOLAR_H

#include "sim_core.h"

#include <stdio.h>

#define SIM_AU_M 149597870700.0
#define SIM_DAY_S 86400.0
#define SIM_YEAR_S 31557600.0

/* Push constants for Stage 2 Vulkan pipeline (112 bytes <= 128-byte guaranteed spec minimum) */
typedef struct {
    float mvp[16];
    float light_dir[4];   /* xyz = sun dir in body-local space, w = ambient */
    float cam_pos[4];     /* xyz = cam pos in body-local space, w = surface mode */
    float atmo_color[4];  /* rgb = atmosphere rim tint, w = rim intensity */
} SimPushConstants2;

typedef enum {
    SIM_BODY_SUN = 0,
    SIM_BODY_MERCURY,
    SIM_BODY_VENUS,
    SIM_BODY_EARTH,
    SIM_BODY_MOON,
    SIM_BODY_MARS,
    SIM_BODY_PHOBOS,
    SIM_BODY_JUPITER,
    SIM_BODY_IO,
    SIM_BODY_EUROPA,
    SIM_BODY_SATURN,
    SIM_BODY_URANUS,
    SIM_BODY_NEPTUNE,
    SIM_BODY_COUNT
} SimBodyId;

typedef enum {
    SIM_SURF_STAR = 0,
    SIM_SURF_ROCKY_CRATERED,
    SIM_SURF_VENUS_CLOUD,
    SIM_SURF_EARTH_LIKE,
    SIM_SURF_MARS_LIKE,
    SIM_SURF_GAS_JUPITER,
    SIM_SURF_VOLCANIC_IO,
    SIM_SURF_ICE_EUROPA,
    SIM_SURF_GAS_SATURN,
    SIM_SURF_ICE_URANUS,
    SIM_SURF_ICE_NEPTUNE
} SimSurfaceType;

typedef struct {
    const char *name;
    int32_t parent_idx;          /* -1 for Sun; parents always precede children */
    SimSurfaceType surface_type;

    /* Physical constants (SI: meters, m^3/s^2, seconds) */
    double radius_m;
    double mu_m3s2;
    double rot_period_s;         /* Negative = retrograde spin (Venus, Uranus) */
    double obliquity_rad;        /* Axial tilt relative to ecliptic */
    double atmo_height_m;        /* 0.0 for airless bodies */
    double soi_radius_m;         /* Laplace Sphere of Influence */
    bool has_rings;
    float ring_inner_r;          /* In body radii */
    float ring_outer_r;          /* In body radii */

    /* J2000 Keplerian orbital elements relative to parent (Y-up ecliptic) */
    double a_m;                  /* Semi-major axis (m) */
    double ecc;                  /* Eccentricity */
    double inc_rad;              /* Inclination (rad) */
    double lan_rad;              /* Longitude of ascending node Omega (rad) */
    double argp_rad;             /* Argument of periapsis omega (rad) */
    double m0_rad;               /* Mean anomaly at epoch t=0 (rad) */
    double mean_motion_rads;     /* n = sqrt(mu_parent / a^3) */
    double period_s;             /* Orbital period (s) */

    /* Visual properties */
    float orbit_color[3];
    float atmo_rgb[3];
    float atmo_strength;
    float surface_mode;          /* >0.5 emissive star, <-0.5 ocean spec, 0.0 matte */

    /* Live heliocentric state (double precision, meters & m/s) */
    Vec3d rel_pos_m;
    Vec3d rel_vel_mps;
    Vec3d pos_m;
    Vec3d vel_mps;
    Quatd rot_quat;
    double spin_angle_rad;
} SimCelestialBody;

typedef struct {
    double a_m;
    double ecc;
    double inc_rad;
    double pe_m;                 /* Periapsis radius from body center (m) */
    double ap_m;                 /* Apoapsis radius from body center (m), <0 if hyperbolic */
    double period_s;
    double speed_mps;
    double specific_energy;
    bool is_hyperbolic;
} SimOrbitInfo;

#define SIM_WARP_LEVEL_COUNT 10
#define SIM_WARP_IDX_2X      1
#define SIM_WARP_IDX_5X      2
#define SIM_WARP_IDX_10X     3
#define SIM_WARP_IDX_10KX    6

static const double SIM_WARP_TABLE[SIM_WARP_LEVEL_COUNT] = {
    1.0,
    2.0,
    5.0,
    10.0,
    100.0,
    1000.0,
    10000.0,
    100000.0,
    1000000.0,
    10000000.0
};

typedef struct {
    SimCelestialBody bodies[SIM_BODY_COUNT];
    double sim_time_s;           /* Seconds since J2000 / Mission start */
    int32_t warp_index;          /* 0 .. SIM_WARP_LEVEL_COUNT - 1 */
    bool paused;
} SimSolarSystem;

/* ============================================================================
 * Quaternion & Matrix helpers
 * ============================================================================ */

static inline Quatd sim_quatd_conj(Quatd q) {
    Quatd r = {q.w, -q.x, -q.y, -q.z};
    return r;
}

static inline Mat4f sim_mat4f_from_quatd(Quatd q) {
    double x = q.x, y = q.y, z = q.z, w = q.w;
    double xx = x * x, yy = y * y, zz = z * z;
    double xy = x * y, xz = x * z, yz = y * z;
    double wx = w * x, wy = w * y, wz = w * z;

    Mat4f r = mat4f_identity();
    /* Column 0 */
    r.m[0] = (float)(1.0 - 2.0 * (yy + zz));
    r.m[1] = (float)(2.0 * (xy + wz));
    r.m[2] = (float)(2.0 * (xz - wy));
    /* Column 1 */
    r.m[4] = (float)(2.0 * (xy - wz));
    r.m[5] = (float)(1.0 - 2.0 * (xx + zz));
    r.m[6] = (float)(2.0 * (yz + wx));
    /* Column 2 */
    r.m[8] = (float)(2.0 * (xz + wy));
    r.m[9] = (float)(2.0 * (yz - wx));
    r.m[10] = (float)(1.0 - 2.0 * (xx + yy));
    return r;
}

static inline double sim_wrap_2pi(double rad) {
    double r = fmod(rad, 2.0 * SIM_PI);
    if (r < 0.0) r += 2.0 * SIM_PI;
    return r;
}

/* ============================================================================
 * Double-precision Keplerian solver (M = E - e * sin(E))
 * ============================================================================ */

static inline double sim_solve_kepler_e(double M, double ecc) {
    M = sim_wrap_2pi(M);
    double E = (ecc < 0.8) ? M : SIM_PI;
    for (int iter = 0; iter < 12; ++iter) {
        double f = E - ecc * sin(E) - M;
        double fp = 1.0 - ecc * cos(E);
        double dE = f / fp;
        E -= dE;
        if (fabs(dE) < 1.0e-13) {
            break;
        }
    }
    return E;
}

/* Converts perifocal (xp, yp) to right-handed Y-up ecliptic:
 * X = x_ecl, Y = z_ecl (North), Z = -y_ecl (so prograde r x v points along +Y) */
static inline Vec3d sim_perifocal_to_yup(double xp, double yp,
                                         double lan, double argp, double inc) {
    double cO = cos(lan), sO = sin(lan);
    double cw = cos(argp), sw = sin(argp);
    double ci = cos(inc), si = sin(inc);

    double p11 = cO * cw - sO * sw * ci;
    double p12 = -cO * sw - sO * cw * ci;
    double p21 = sO * cw + cO * sw * ci;
    double p22 = -sO * sw + cO * cw * ci;
    double p31 = sw * si;
    double p32 = cw * si;

    double x_ecl = p11 * xp + p12 * yp;
    double y_ecl = p21 * xp + p22 * yp;
    double z_ecl = p31 * xp + p32 * yp;

    return vec3d_make(x_ecl, z_ecl, -y_ecl);
}

static inline void sim_kepler_to_state(double a_m, double ecc, double inc_rad,
                                       double lan_rad, double argp_rad,
                                       double M_rad, double mu_parent,
                                       Vec3d *out_pos, Vec3d *out_vel) {
    double E = sim_solve_kepler_e(M_rad, ecc);
    double cosE = cos(E);
    double sinE = sin(E);
    double one_minus_e2 = sqrt(1.0 - ecc * ecc);

    double xp = a_m * (cosE - ecc);
    double yp = a_m * one_minus_e2 * sinE;

    double r = a_m * (1.0 - ecc * cosE);
    double v_fac = sqrt(mu_parent * a_m) / r;
    double vxp = -v_fac * sinE;
    double vyp = v_fac * one_minus_e2 * cosE;

    *out_pos = sim_perifocal_to_yup(xp, yp, lan_rad, argp_rad, inc_rad);
    *out_vel = sim_perifocal_to_yup(vxp, vyp, lan_rad, argp_rad, inc_rad);
}

/* Inverse solver: orbital parameters (Ap/Pe/a/e/i/T) from state vector (r, v) */
static inline void sim_state_to_orbit(Vec3d r_vec, Vec3d v_vec, double mu, SimOrbitInfo *out) {
    memset(out, 0, sizeof(*out));
    double r = vec3d_len(r_vec);
    double v = vec3d_len(v_vec);
    out->speed_mps = v;
    if (r < 1.0 || mu <= 0.0) return;

    Vec3d h_vec = vec3d_cross(r_vec, v_vec);
    double h = vec3d_len(h_vec);
    if (h > 1.0e-9) {
        double cos_i = h_vec.y / h;
        if (cos_i > 1.0) cos_i = 1.0;
        if (cos_i < -1.0) cos_i = -1.0;
        out->inc_rad = acos(cos_i);
    }

    double energy = 0.5 * v * v - mu / r;
    out->specific_energy = energy;

    Vec3d v_cross_h = vec3d_cross(v_vec, h_vec);
    Vec3d e_vec = vec3d_sub(vec3d_scale(v_cross_h, 1.0 / mu), vec3d_scale(r_vec, 1.0 / r));
    double ecc = vec3d_len(e_vec);
    out->ecc = ecc;

    if (fabs(energy) > 1.0e-9) {
        out->a_m = -mu / (2.0 * energy);
    } else {
        out->a_m = 1.0e30;
    }

    out->is_hyperbolic = (ecc >= 1.0 || out->a_m < 0.0);
    if (!out->is_hyperbolic) {
        out->pe_m = out->a_m * (1.0 - ecc);
        out->ap_m = out->a_m * (1.0 + ecc);
        out->period_s = 2.0 * SIM_PI * sqrt((out->a_m * out->a_m * out->a_m) / mu);
    } else {
        double p = (h * h) / mu;
        out->pe_m = p / (1.0 + ecc);
        out->ap_m = -1.0;
        out->period_s = 0.0;
    }
}

/* ============================================================================
 * 1:1 Real Solar System Initialization & Time Warp Update
 * ============================================================================ */

static inline void sim_solar_setup_body(SimSolarSystem *sys, SimBodyId id,
                                        const char *name, int32_t parent_idx,
                                        SimSurfaceType surf,
                                        double radius_m, double mu_m3s2,
                                        double rot_period_s, double obliquity_deg,
                                        double atmo_height_m,
                                        double a_m, double ecc, double inc_deg,
                                        double lan_deg, double argp_deg, double m0_deg,
                                        float or_r, float or_g, float or_b,
                                        float at_r, float at_g, float at_b, float at_str,
                                        float surf_mode) {
    SimCelestialBody *b = &sys->bodies[id];
    memset(b, 0, sizeof(*b));
    b->name = name;
    b->parent_idx = parent_idx;
    b->surface_type = surf;
    b->radius_m = radius_m;
    b->mu_m3s2 = mu_m3s2;
    b->rot_period_s = rot_period_s;
    b->obliquity_rad = obliquity_deg * SIM_DEG2RAD;
    b->atmo_height_m = atmo_height_m;

    b->a_m = a_m;
    b->ecc = ecc;
    b->inc_rad = inc_deg * SIM_DEG2RAD;
    b->lan_rad = lan_deg * SIM_DEG2RAD;
    b->argp_rad = argp_deg * SIM_DEG2RAD;
    b->m0_rad = m0_deg * SIM_DEG2RAD;

    b->orbit_color[0] = or_r;
    b->orbit_color[1] = or_g;
    b->orbit_color[2] = or_b;
    b->atmo_rgb[0] = at_r;
    b->atmo_rgb[1] = at_g;
    b->atmo_rgb[2] = at_b;
    b->atmo_strength = at_str;
    b->surface_mode = surf_mode;
    b->rot_quat = quatd_identity();

    if (parent_idx >= 0) {
        double mu_p = sys->bodies[parent_idx].mu_m3s2;
        b->mean_motion_rads = sqrt(mu_p / (a_m * a_m * a_m));
        b->period_s = 2.0 * SIM_PI / b->mean_motion_rads;
        b->soi_radius_m = a_m * pow(mu_m3s2 / mu_p, 0.4);
        if (b->soi_radius_m < radius_m * 3.5) b->soi_radius_m = radius_m * 3.5;
    } else {
        b->soi_radius_m = 1.0e15;
    }
}

/* Evaluates exact heliocentric world position & velocity of any body at arbitrary time t_s */
static inline void sim_solar_body_state_at(const SimSolarSystem *sys, int32_t body_idx, double t_s,
                                           Vec3d *out_pos, Vec3d *out_vel) {
    const SimCelestialBody *b = &sys->bodies[body_idx];
    if (b->parent_idx < 0) {
        *out_pos = vec3d_make(0.0, 0.0, 0.0);
        *out_vel = vec3d_make(0.0, 0.0, 0.0);
        return;
    }
    Vec3d p_pos, p_vel;
    sim_solar_body_state_at(sys, b->parent_idx, t_s, &p_pos, &p_vel);
    const SimCelestialBody *p = &sys->bodies[b->parent_idx];
    double M = b->m0_rad + b->mean_motion_rads * t_s;
    Vec3d rel_p, rel_v;
    sim_kepler_to_state(b->a_m, b->ecc, b->inc_rad, b->lan_rad, b->argp_rad,
                        M, p->mu_m3s2, &rel_p, &rel_v);
    *out_pos = vec3d_add(p_pos, rel_p);
    *out_vel = vec3d_add(p_vel, rel_v);
}

static inline void sim_solar_update(SimSolarSystem *sys, double dt_real_s) {
    if (!sys->paused) {
        double warp = SIM_WARP_TABLE[sys->warp_index];
        sys->sim_time_s += dt_real_s * warp;
    }

    double t = sys->sim_time_s;
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        SimCelestialBody *b = &sys->bodies[i];
        if (b->parent_idx < 0) {
            b->rel_pos_m = vec3d_make(0.0, 0.0, 0.0);
            b->rel_vel_mps = vec3d_make(0.0, 0.0, 0.0);
            b->pos_m = b->rel_pos_m;
            b->vel_mps = b->rel_vel_mps;
        } else {
            const SimCelestialBody *p = &sys->bodies[b->parent_idx];
            double M = b->m0_rad + b->mean_motion_rads * t;
            sim_kepler_to_state(b->a_m, b->ecc, b->inc_rad, b->lan_rad, b->argp_rad,
                                M, p->mu_m3s2, &b->rel_pos_m, &b->rel_vel_mps);
            b->pos_m = vec3d_add(p->pos_m, b->rel_pos_m);
            b->vel_mps = vec3d_add(p->vel_mps, b->rel_vel_mps);
        }

        if (fabs(b->rot_period_s) > 1.0) {
            b->spin_angle_rad = sim_wrap_2pi((2.0 * SIM_PI / b->rot_period_s) * t);
        } else {
            b->spin_angle_rad = 0.0;
        }
        Quatd q_tilt = quatd_from_axis_angle(vec3d_make(0.0, 0.0, 1.0), b->obliquity_rad);
        Quatd q_spin = quatd_from_axis_angle(vec3d_make(0.0, 1.0, 0.0), b->spin_angle_rad);
        b->rot_quat = quatd_mul(q_tilt, q_spin);
    }
}

static inline void sim_solar_init(SimSolarSystem *sys) {
    memset(sys, 0, sizeof(*sys));
    sys->warp_index = 0;
    sys->paused = false;

    /* 0: Sun */
    sim_solar_setup_body(sys, SIM_BODY_SUN, "Sun", -1, SIM_SURF_STAR,
        6.9634e8, 1.32712440018e20, 25.05 * SIM_DAY_S, 7.25, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        1.00f, 0.85f, 0.25f,
        1.00f, 0.58f, 0.14f, 0.90f, 1.0f);

    /* 1: Mercury */
    sim_solar_setup_body(sys, SIM_BODY_MERCURY, "Mercury", SIM_BODY_SUN, SIM_SURF_ROCKY_CRATERED,
        2.4397e6, 2.2032e13, 58.646 * SIM_DAY_S, 0.03, 0.0,
        0.387098 * SIM_AU_M, 0.205630, 7.005, 48.331, 29.124, 174.796,
        0.65f, 0.62f, 0.58f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    /* 2: Venus */
    sim_solar_setup_body(sys, SIM_BODY_VENUS, "Venus", SIM_BODY_SUN, SIM_SURF_VENUS_CLOUD,
        6.0518e6, 3.24859e14, -243.025 * SIM_DAY_S, 2.64, 250000.0,
        0.723332 * SIM_AU_M, 0.006772, 3.39458, 76.680, 54.884, 50.115,
        0.94f, 0.78f, 0.42f,
        0.98f, 0.82f, 0.48f, 0.85f, 0.0f);

    /* 3: Earth */
    sim_solar_setup_body(sys, SIM_BODY_EARTH, "Earth", SIM_BODY_SUN, SIM_SURF_EARTH_LIKE,
        6.3710e6, 3.986004418e14, 86164.0905, 23.439, 100000.0,
        1.000001018 * SIM_AU_M, 0.0167086, 0.00005, 348.739, 114.208, 357.529,
        0.22f, 0.68f, 1.00f,
        0.26f, 0.56f, 1.00f, 0.82f, -1.0f);

    /* 4: Moon */
    sim_solar_setup_body(sys, SIM_BODY_MOON, "Moon", SIM_BODY_EARTH, SIM_SURF_ROCKY_CRATERED,
        1.7374e6, 4.9048695e12, 27.321661 * SIM_DAY_S, 6.68, 0.0,
        3.84400e8, 0.0549, 5.145, 125.08, 318.15, 135.27,
        0.75f, 0.78f, 0.84f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    /* 5: Mars */
    sim_solar_setup_body(sys, SIM_BODY_MARS, "Mars", SIM_BODY_SUN, SIM_SURF_MARS_LIKE,
        3.3895e6, 4.282837e13, 88642.663, 25.19, 80000.0,
        1.523679 * SIM_AU_M, 0.09340, 1.850, 49.558, 286.502, 19.373,
        0.92f, 0.42f, 0.25f,
        0.88f, 0.46f, 0.24f, 0.48f, 0.0f);

    /* 6: Phobos */
    sim_solar_setup_body(sys, SIM_BODY_PHOBOS, "Phobos", SIM_BODY_MARS, SIM_SURF_ROCKY_CRATERED,
        1.1267e4, 7.112e5, 27553.8, 0.0, 0.0,
        9.376e6, 0.0151, 1.093, 207.8, 150.1, 45.0,
        0.72f, 0.58f, 0.50f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    /* 7: Jupiter */
    sim_solar_setup_body(sys, SIM_BODY_JUPITER, "Jupiter", SIM_BODY_SUN, SIM_SURF_GAS_JUPITER,
        6.9911e7, 1.26686534e17, 35730.0, 3.13, 500000.0,
        5.2044 * SIM_AU_M, 0.0489, 1.303, 100.464, 273.867, 20.020,
        0.92f, 0.72f, 0.52f,
        0.88f, 0.72f, 0.55f, 0.42f, 0.0f);

    /* 8: Io */
    sim_solar_setup_body(sys, SIM_BODY_IO, "Io", SIM_BODY_JUPITER, SIM_SURF_VOLCANIC_IO,
        1.8216e6, 5.959916e12, 1.769138 * SIM_DAY_S, 0.05, 0.0,
        4.217e8, 0.0041, 0.05, 43.977, 84.129, 342.021,
        0.95f, 0.84f, 0.28f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    /* 9: Europa */
    sim_solar_setup_body(sys, SIM_BODY_EUROPA, "Europa", SIM_BODY_JUPITER, SIM_SURF_ICE_EUROPA,
        1.5608e6, 3.202739e12, 3.551181 * SIM_DAY_S, 0.1, 0.0,
        6.71034e8, 0.009, 0.47, 219.106, 88.970, 171.016,
        0.74f, 0.85f, 0.94f,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    /* 10: Saturn */
    sim_solar_setup_body(sys, SIM_BODY_SATURN, "Saturn", SIM_BODY_SUN, SIM_SURF_GAS_SATURN,
        5.8232e7, 3.7931187e16, 38361.0, 26.73, 600000.0,
        9.5826 * SIM_AU_M, 0.0565, 2.485, 113.665, 339.392, 317.020,
        0.92f, 0.84f, 0.60f,
        0.90f, 0.82f, 0.58f, 0.44f, 0.0f);
    sys->bodies[SIM_BODY_SATURN].has_rings = true;
    sys->bodies[SIM_BODY_SATURN].ring_inner_r = 1.24f;
    sys->bodies[SIM_BODY_SATURN].ring_outer_r = 2.34f;

    /* 11: Uranus */
    sim_solar_setup_body(sys, SIM_BODY_URANUS, "Uranus", SIM_BODY_SUN, SIM_SURF_ICE_URANUS,
        2.5362e7, 5.793939e15, -62064.0, 97.77, 350000.0,
        19.2184 * SIM_AU_M, 0.0463, 0.773, 74.006, 96.998, 142.238,
        0.52f, 0.88f, 0.92f,
        0.55f, 0.90f, 0.96f, 0.55f, 0.0f);

    /* 12: Neptune */
    sim_solar_setup_body(sys, SIM_BODY_NEPTUNE, "Neptune", SIM_BODY_SUN, SIM_SURF_ICE_NEPTUNE,
        2.4622e7, 6.836529e15, 57996.0, 28.32, 350000.0,
        30.1104 * SIM_AU_M, 0.00946, 1.770, 131.784, 273.187, 256.228,
        0.28f, 0.50f, 0.98f,
        0.30f, 0.54f, 1.00f, 0.62f, 0.0f);

    sim_solar_update(sys, 0.0);
}

static inline void sim_solar_step_warp(SimSolarSystem *sys, int delta) {
    int32_t next = sys->warp_index + delta;
    if (next < 0) next = 0;
    if (next >= SIM_WARP_LEVEL_COUNT) next = SIM_WARP_LEVEL_COUNT - 1;
    sys->warp_index = next;
}

static inline double sim_solar_current_warp(const SimSolarSystem *sys) {
    return sys->paused ? 0.0 : SIM_WARP_TABLE[sys->warp_index];
}

static inline void sim_solar_print_ephemeris(const SimSolarSystem *sys, int32_t focus_idx) {
    const SimCelestialBody *b = &sys->bodies[focus_idx];
    double days = sys->sim_time_s / SIM_DAY_S;
    fprintf(stdout, "\n=== OrbitSim Ephemeris | T+%.2f days | Warp: %.0fx %s ===\n",
            days, SIM_WARP_TABLE[sys->warp_index], sys->paused ? "(PAUSED)" : "");
    fprintf(stdout, "Focus: %s | R = %.1f km | mu = %.4e m^3/s^2 | SOI = %.0f km\n",
            b->name, b->radius_m * 1.0e-3, b->mu_m3s2, b->soi_radius_m * 1.0e-3);
    if (b->parent_idx >= 0) {
        const SimCelestialBody *p = &sys->bodies[b->parent_idx];
        SimOrbitInfo info;
        sim_state_to_orbit(b->rel_pos_m, b->rel_vel_mps, p->mu_m3s2, &info);
        double dist_km = vec3d_len(b->rel_pos_m) * 1.0e-3;
        fprintf(stdout, "Parent: %s | Dist: %.0f km (%.4f AU) | V: %.2f km/s\n",
                p->name, dist_km, dist_km / (SIM_AU_M * 1.0e-3), info.speed_mps * 1.0e-3);
        fprintf(stdout, "Pe: %.0f km | Ap: %.0f km | e: %.5f | inc: %.2f deg | T: %.2f d\n",
                (info.pe_m - p->radius_m) * 1.0e-3,
                (info.ap_m - p->radius_m) * 1.0e-3,
                info.ecc, info.inc_rad / SIM_DEG2RAD, info.period_s / SIM_DAY_S);
    }
    fflush(stdout);
}

/* ============================================================================
 * Procedural Unit-Sphere Meshes, Saturn Rings, Orbit Lines & Map Beacons
 * ============================================================================ */

static inline void sim_sample_surface_color(SimSurfaceType surf, double nx, double ny, double nz,
                                            float *r, float *g, float *b, double *out_elev) {
    double h = sim_planet_height_noise(nx, ny, nz);
    double h2 = sim_planet_height_noise(nx * 2.1 + 1.7, ny * 2.1 - 0.9, nz * 2.1 + 0.4);
    double lat = fabs(ny);
    *out_elev = 1.0;

    switch (surf) {
    case SIM_SURF_STAR: {
        float gran = (float)(0.5 + 0.5 * h2);
        *r = 1.00f;
        *g = 0.82f + 0.14f * gran;
        *b = 0.42f + 0.25f * gran;
        break;
    }
    case SIM_SURF_EARTH_LIKE: {
        if (lat > 0.86 + h * 0.08) {
            *r = 0.88f; *g = 0.92f; *b = 0.96f;
        } else if (h < 0.04) {
            float t = (float)((h + 0.8) / 0.84);
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            *r = 0.03f + 0.05f * t;
            *g = 0.12f + 0.24f * t;
            *b = 0.36f + 0.34f * t;
        } else if (h < 0.34) {
            float arid = (float)(1.0 - fabs(lat - 0.32) * 3.2);
            if (arid < 0.0f) arid = 0.0f;
            *r = 0.16f + 0.44f * arid;
            *g = 0.42f + 0.14f * arid;
            *b = 0.14f + 0.10f * arid;
            *out_elev = 1.0 + (h - 0.04) * 0.008;
        } else {
            float m = (float)((h - 0.34) * 2.2);
            if (m > 1.0f) m = 1.0f;
            *r = 0.42f + 0.42f * m;
            *g = 0.38f + 0.44f * m;
            *b = 0.34f + 0.48f * m;
            *out_elev = 1.0 + (h - 0.04) * 0.012;
        }
        break;
    }
    case SIM_SURF_MARS_LIKE: {
        if (lat > 0.90 + h * 0.04) {
            *r = 0.90f; *g = 0.88f; *b = 0.86f;
        } else {
            float t = (float)(0.5 + 0.5 * h);
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            *r = 0.46f + 0.34f * t;
            *g = 0.19f + 0.18f * t;
            *b = 0.10f + 0.09f * t;
            *out_elev = 1.0 + h * 0.007;
        }
        break;
    }
    case SIM_SURF_VENUS_CLOUD: {
        double band = sin(ny * 10.0 + h * 1.8) * 0.5 + 0.5;
        float t = (float)(0.65 * band + 0.35 * (0.5 + 0.5 * h2));
        *r = 0.78f + 0.18f * t;
        *g = 0.62f + 0.22f * t;
        *b = 0.32f + 0.18f * t;
        break;
    }
    case SIM_SURF_GAS_JUPITER: {
        double b1 = sin(ny * 24.0 + h * 1.4);
        double b2 = cos(ny * 11.0 - h2 * 0.8);
        float mixv = (float)(0.5 + 0.35 * b1 + 0.15 * b2);
        if (mixv < 0.0f) mixv = 0.0f;
        if (mixv > 1.0f) mixv = 1.0f;
        *r = 0.58f + 0.32f * mixv;
        *g = 0.42f + 0.36f * mixv;
        *b = 0.28f + 0.32f * mixv;
        /* Great Red Spot */
        double dlat = ny + 0.36;
        double dlon = atan2(nx, nz) - 0.6;
        if (dlat * dlat * 64.0 + dlon * dlon * 16.0 < 1.0) {
            *r = 0.82f; *g = 0.30f; *b = 0.18f;
        }
        break;
    }
    case SIM_SURF_GAS_SATURN: {
        double band = sin(ny * 20.0 + h * 0.6) * 0.5 + 0.5;
        float t = (float)band;
        *r = 0.74f + 0.18f * t;
        *g = 0.66f + 0.18f * t;
        *b = 0.44f + 0.18f * t;
        break;
    }
    case SIM_SURF_ICE_URANUS: {
        double band = sin(ny * 8.0 + h * 0.4) * 0.5 + 0.5;
        float t = (float)band;
        *r = 0.46f + 0.14f * t;
        *g = 0.78f + 0.12f * t;
        *b = 0.84f + 0.10f * t;
        break;
    }
    case SIM_SURF_ICE_NEPTUNE: {
        double band = sin(ny * 14.0 + h * 1.2) * 0.5 + 0.5;
        float t = (float)band;
        *r = 0.14f + 0.16f * t;
        *g = 0.30f + 0.24f * t;
        *b = 0.74f + 0.22f * t;
        break;
    }
    case SIM_SURF_VOLCANIC_IO: {
        float t = (float)(0.5 + 0.5 * h);
        *r = 0.78f + 0.20f * t;
        *g = 0.64f + 0.22f * t;
        *b = 0.16f + 0.14f * (float)(0.5 + 0.5 * h2);
        if (h2 < -0.35) {
            *r = 0.22f; *g = 0.16f; *b = 0.10f;
        }
        break;
    }
    case SIM_SURF_ICE_EUROPA: {
        float crack = (float)fabs(sin(nx * 14.0 + ny * 9.0 + h * 2.5));
        if (crack < 0.08f) {
            *r = 0.52f; *g = 0.38f; *b = 0.28f;
        } else {
            *r = 0.80f; *g = 0.84f; *b = 0.88f;
        }
        break;
    }
    case SIM_SURF_ROCKY_CRATERED:
    default: {
        float maria = (h < -0.10) ? 0.28f : 0.50f;
        float detail = (float)(0.12 * h2);
        float c = maria + detail;
        if (c < 0.16f) c = 0.16f;
        if (c > 0.78f) c = 0.78f;
        *r = c * 1.02f;
        *g = c * 1.00f;
        *b = c * 0.97f;
        *out_elev = 1.0 + h * 0.010;
        break;
    }
    }
}

/* Builds a unit-radius sphere (R = 1.0) with outward CCW normals for any celestial body */
static inline bool sim_mesh_build_body_unit(SimMesh *out_mesh, SimSurfaceType surf,
                                            uint32_t stacks, uint32_t slices) {
    uint32_t vert_count = (stacks + 1) * (slices + 1);
    uint32_t idx_count = stacks * slices * 6;
    out_mesh->vertices = (SimVertex *)calloc(vert_count, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(idx_count, sizeof(uint32_t));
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

            float cr, cg, cb;
            double elev = 1.0;
            sim_sample_surface_color(surf, nx, ny, nz, &cr, &cg, &cb, &elev);

            SimVertex *sv = &out_mesh->vertices[v++];
            sv->pos[0] = (float)(nx * elev);
            sv->pos[1] = (float)(ny * elev);
            sv->pos[2] = (float)(nz * elev);
            sv->normal[0] = (float)nx;
            sv->normal[1] = (float)ny;
            sv->normal[2] = (float)nz;
            sv->color[0] = cr;
            sv->color[1] = cg;
            sv->color[2] = cb;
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

/* Builds double-sided multi-band Saturn rings (in unit planet radii) with Cassini gap */
static inline bool sim_mesh_build_rings_unit(SimMesh *out_mesh, float r_inner, float r_outer) {
    const uint32_t segs = 128;
    const uint32_t bands = 6;
    /* Split into inner B/C ring and outer A ring separated by Cassini Division */
    const float band_r[7] = {
        r_inner,
        r_inner + (r_outer - r_inner) * 0.22f,
        r_inner + (r_outer - r_inner) * 0.56f,
        r_inner + (r_outer - r_inner) * 0.64f, /* Cassini gap */
        r_inner + (r_outer - r_inner) * 0.80f,
        r_inner + (r_outer - r_inner) * 0.94f,
        r_outer
    };
    const float band_shade[6] = { 0.42f, 0.78f, 0.0f, 0.70f, 0.62f, 0.48f };

    uint32_t active_bands = 5;
    uint32_t verts_per_band = (segs + 1) * 2;
    uint32_t idxs_per_band = segs * 12;

    out_mesh->vertices = (SimVertex *)calloc(active_bands * verts_per_band, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(active_bands * idxs_per_band, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }

    uint32_t v = 0;
    uint32_t idx = 0;
    for (uint32_t b = 0; b < bands; ++b) {
        if (band_shade[b] <= 0.01f) continue; /* Cassini gap */
        float ri = band_r[b];
        float ro = band_r[b + 1];
        float sh = band_shade[b];
        uint32_t base = v;

        for (uint32_t i = 0; i <= segs; ++i) {
            double a = 2.0 * SIM_PI * (double)i / (double)segs;
            float sa = (float)sin(a);
            float ca = (float)cos(a);

            SimVertex *vi = &out_mesh->vertices[v++];
            vi->pos[0] = ri * sa; vi->pos[1] = 0.0f; vi->pos[2] = ri * ca;
            vi->normal[0] = 0.0f; vi->normal[1] = 0.0f; vi->normal[2] = 0.0f;
            vi->color[0] = 0.86f * sh; vi->color[1] = 0.78f * sh; vi->color[2] = 0.60f * sh;

            SimVertex *vo = &out_mesh->vertices[v++];
            vo->pos[0] = ro * sa; vo->pos[1] = 0.0f; vo->pos[2] = ro * ca;
            vo->normal[0] = 0.0f; vo->normal[1] = 0.0f; vo->normal[2] = 0.0f;
            vo->color[0] = 0.86f * sh; vo->color[1] = 0.78f * sh; vo->color[2] = 0.60f * sh;
        }

        for (uint32_t i = 0; i < segs; ++i) {
            uint32_t i0 = base + i * 2;
            uint32_t i1 = i0 + 1;
            uint32_t i2 = i0 + 2;
            uint32_t i3 = i0 + 3;

            out_mesh->indices[idx++] = i0;
            out_mesh->indices[idx++] = i1;
            out_mesh->indices[idx++] = i3;
            out_mesh->indices[idx++] = i0;
            out_mesh->indices[idx++] = i3;
            out_mesh->indices[idx++] = i2;

            out_mesh->indices[idx++] = i0;
            out_mesh->indices[idx++] = i3;
            out_mesh->indices[idx++] = i1;
            out_mesh->indices[idx++] = i0;
            out_mesh->indices[idx++] = i2;
            out_mesh->indices[idx++] = i3;
        }
    }

    out_mesh->vertex_count = v;
    out_mesh->index_count = idx;
    return true;
}

/* Builds a normalized (divided by a_m) LINE_LIST orbital ellipse for a celestial body */
static inline bool sim_mesh_build_orbit_lines(SimMesh *out_mesh, const SimCelestialBody *b, uint32_t segs) {
    if (b->parent_idx < 0 || b->a_m <= 0.0) return false;
    out_mesh->vertices = (SimVertex *)calloc(segs, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(segs * 2, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }

    double one_minus_e2 = sqrt(1.0 - b->ecc * b->ecc);
    for (uint32_t i = 0; i < segs; ++i) {
        double E = 2.0 * SIM_PI * (double)i / (double)segs;
        double xp = cos(E) - b->ecc;
        double yp = one_minus_e2 * sin(E);
        Vec3d p = sim_perifocal_to_yup(xp, yp, b->lan_rad, b->argp_rad, b->inc_rad);

        SimVertex *sv = &out_mesh->vertices[i];
        sv->pos[0] = (float)p.x;
        sv->pos[1] = (float)p.y;
        sv->pos[2] = (float)p.z;
        sv->normal[0] = 0.0f;
        sv->normal[1] = 0.0f;
        sv->normal[2] = 0.0f;
        sv->color[0] = b->orbit_color[0] * 0.72f;
        sv->color[1] = b->orbit_color[1] * 0.72f;
        sv->color[2] = b->orbit_color[2] * 0.72f;

        out_mesh->indices[i * 2 + 0] = i;
        out_mesh->indices[i * 2 + 1] = (i + 1) % segs;
    }

    out_mesh->vertex_count = segs;
    out_mesh->index_count = segs * 2;
    return true;
}

/* Builds a 3D wireframe octahedron beacon (LINE_LIST) for distant body markers */
static inline bool sim_mesh_build_beacon_unit(SimMesh *out_mesh) {
    static const float pts[6][3] = {
        { 1.0f,  0.0f,  0.0f},
        {-1.0f,  0.0f,  0.0f},
        { 0.0f,  1.0f,  0.0f},
        { 0.0f, -1.0f,  0.0f},
        { 0.0f,  0.0f,  1.0f},
        { 0.0f,  0.0f, -1.0f}
    };
    static const uint32_t edges[24] = {
        2, 0, 2, 1, 2, 4, 2, 5,
        3, 0, 3, 1, 3, 4, 3, 5,
        0, 4, 4, 1, 1, 5, 5, 0
    };
    out_mesh->vertices = (SimVertex *)calloc(6, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(24, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }
    for (int i = 0; i < 6; ++i) {
        out_mesh->vertices[i].pos[0] = pts[i][0];
        out_mesh->vertices[i].pos[1] = pts[i][1];
        out_mesh->vertices[i].pos[2] = pts[i][2];
        out_mesh->vertices[i].color[0] = 0.85f;
        out_mesh->vertices[i].color[1] = 0.92f;
        out_mesh->vertices[i].color[2] = 1.00f;
    }
    memcpy(out_mesh->indices, edges, sizeof(edges));
    out_mesh->vertex_count = 6;
    out_mesh->index_count = 24;
    return true;
}


/* ============================================================================
 * Physical 3D Planetary Eclipse Evaluator (Exact Angular Umbra + Penumbra)
 *   - Handles Earth eclipsing Moon (copper-red atmospheric "Blood Moon" glow!),
 *     Moon eclipsing Earth, Jupiter eclipsing Io/Europa, Mars eclipsing Phobos.
 *   - Returns direct solar visibility [0..1] and fills out_rgb[3] (direct light tint).
 * ============================================================================ */
static inline float sim_solar_eval_eclipse(const SimSolarSystem *sys,
                                           int32_t self_body_idx,
                                           Vec3d world_pos_m,
                                           float out_rgb[3]) {
    if (out_rgb) {
        out_rgb[0] = 1.0f;
        out_rgb[1] = 1.0f;
        out_rgb[2] = 1.0f;
    }
    if (!sys || self_body_idx == SIM_BODY_SUN) return 1.0f;

    Vec3d to_sun = vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, world_pos_m);
    double d_sun = vec3d_len(to_sun);
    if (d_sun < 1.0e6) return 1.0f;
    Vec3d l_hat = vec3d_scale(to_sun, 1.0 / d_sun);
    double r_sun = sys->bodies[SIM_BODY_SUN].radius_m;
    double ang_sun = asin(fmin(r_sun / d_sun, 0.999));

    double min_vis = 1.0;
    bool earth_occluder = false;

    for (int i = 1; i < SIM_BODY_COUNT; ++i) {
        if (i == self_body_idx) continue;
        const SimCelestialBody *occ = &sys->bodies[i];
        Vec3d to_occ = vec3d_sub(occ->pos_m, world_pos_m);
        double proj = vec3d_dot(to_occ, l_hat);
        /* Occluder must lie strictly between world_pos_m and the Sun */
        if (proj <= occ->radius_m * 0.5 || proj >= d_sun) continue;

        Vec3d perp = vec3d_sub(to_occ, vec3d_scale(l_hat, proj));
        double d_perp = vec3d_len(perp);
        double d_occ  = vec3d_len(to_occ);
        double ang_occ = asin(fmin(occ->radius_m / fmax(d_occ, 1.0), 0.999));
        double ang_sep = atan2(d_perp, proj);

        if (ang_sep >= ang_occ + ang_sun) continue;

        double vis = 1.0;
        if (ang_sep + ang_sun <= ang_occ) {
            /* Total umbra eclipse */
            vis = 0.0;
        } else if (ang_sep + ang_occ <= ang_sun) {
            /* Annular eclipse (small occluder inside Sun disc) */
            double ratio = ang_occ / fmax(ang_sun, 1e-9);
            vis = fmax(0.0, 1.0 - ratio * ratio);
        } else {
            /* Smooth partial penumbra overlap */
            double t = (ang_sep - fabs(ang_occ - ang_sun)) / fmax(2.0 * fmin(ang_occ, ang_sun), 1e-9);
            if (t < 0.0) t = 0.0;
            if (t > 1.0) t = 1.0;
            double sm = t * t * (3.0 - 2.0 * t);
            double min_f = (ang_occ < ang_sun) ? fmax(0.0, 1.0 - (ang_occ * ang_occ) / fmax(ang_sun * ang_sun, 1e-12)) : 0.0;
            vis = min_f + (1.0 - min_f) * sm;
        }

        if (vis < min_vis) {
            min_vis = vis;
            earth_occluder = (i == SIM_BODY_EARTH);
        }
    }

    float v = (float)min_vis;
    if (out_rgb) {
        if (earth_occluder && v < 0.999f) {
            /* Realistic Rayleigh-refracted copper-red "Blood Moon" glow during Earth lunar eclipse! */
            float umb = 1.0f - v;
            out_rgb[0] = v + umb * 0.058f;
            out_rgb[1] = v + umb * 0.013f;
            out_rgb[2] = v + umb * 0.004f;
        } else {
            out_rgb[0] = v;
            out_rgb[1] = v;
            out_rgb[2] = v;
        }
    }
    return v;
}

#endif /* SIM_SOLAR_H */
