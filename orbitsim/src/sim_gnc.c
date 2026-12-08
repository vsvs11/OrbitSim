#include "sim_gnc.h"
#include "sim_i18n.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * Internal Geometry, Attitude PD Controller & Orbital Mechanics Helpers
 * ============================================================================ */

static void gnc_panel_rect(float win_h, float *ox, float *oy, float *ow, float *oh) {
    *ow = 342.0f;
    *oh = 278.0f;
    *ox = 14.0f;
    *oy = 100.0f;
    if (*oy + *oh > win_h - 196.0f) {
        *oy = fmaxf(68.0f, win_h - 196.0f - *oh);
    }
}

static double gnc_clampd(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static double gnc_time_to_apsis(const SimOrbitFull *orb, bool want_ap) {
    if (!orb || !orb->valid) return 60.0;
    if (orb->is_hyperbolic) {
        if (want_ap || orb->n_rads < 1.0e-12 || orb->nu_rad >= 0.0) return 60.0;
        double dt_pe = -orb->M_rad / orb->n_rads;
        return (dt_pe > 5.0) ? dt_pe : 5.0;
    }
    if (orb->period_s < 1.0) return 60.0;
    double M = fmod(orb->M_rad, 2.0 * SIM_PI);
    if (M < 0.0) M += 2.0 * SIM_PI;
    double target_M = want_ap ? SIM_PI : 0.0;
    double dM = target_M - M;
    if (dM <= 0.01) dM += 2.0 * SIM_PI;
    double dt = dM / fmax(orb->n_rads, 1.0e-9);
    if (dt < 5.0) dt = 5.0;
    return dt;
}

/* Closed-loop quaternion PD attitude controller matching sim_vessel_step axis signs */
static double gnc_steer_toward(const SimVessel *v, Vec3d target_dir_w,
                               bool control_roll, Vec3d desired_dorsal_w,
                               SimControlInput *io_ctrl) {
    Vec3d dir = vec3d_norm(target_dir_w);
    if (vec3d_len(dir) < 0.5) return 0.0;

    Quatd inv_q = sim_quatd_conj(v->att);
    Vec3d d = quatd_rotate_vec3(inv_q, dir); /* Desired nose (+Y) in body-local space */
    double dot_nose = gnc_clampd(d.y, -1.0, 1.0);
    double ang_err = acos(dot_nose);

    /* cross((0,1,0), d) = (d.z, 0, -d.x) => pitch_x = +d.z, yaw_z = -d.x */
    double ep = d.z;
    double ey = -d.x;
    if (d.y < 0.0) {
        double m = sqrt(ep * ep + ey * ey);
        if (m < 1.0e-4) {
            ep = 1.0; ey = 0.0;
        } else {
            ep /= m; ey /= m;
        }
    }

    const double kp = 3.2;
    const double kd = 2.6;
    io_ctrl->pitch = gnc_clampd(ep * kp - v->ang_vel_rad.x * kd, -1.0, 1.0);
    io_ctrl->yaw   = gnc_clampd(ey * kp - v->ang_vel_rad.z * kd, -1.0, 1.0);

    if (control_roll && vec3d_len(desired_dorsal_w) > 0.5) {
        Vec3d dz = quatd_rotate_vec3(inv_q, vec3d_norm(desired_dorsal_w));
        /* Project dorsal reference onto body XZ plane */
        double roll_err = atan2(dz.x, dz.z);
        io_ctrl->roll = gnc_clampd(roll_err * 1.8 - v->ang_vel_rad.y * 2.4, -1.0, 1.0);
    } else {
        io_ctrl->roll = gnc_clampd(-v->ang_vel_rad.y * 2.4, -1.0, 1.0);
    }
    return ang_err;
}

static Vec3d gnc_enu_dir_from_pitch_hdg(const SimVessel *v, const SimSolarSystem *sys,
                                        double pitch_deg, double hdg_deg) {
    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    double pr = pitch_deg * SIM_DEG2RAD;
    double hr = hdg_deg * SIM_DEG2RAD;
    double cp = cos(pr);
    return vec3d_norm(vec3d_add(
        vec3d_scale(up,    sin(pr)),
        vec3d_add(vec3d_scale(north, cp * cos(hr)),
                  vec3d_scale(east,  cp * sin(hr)))));
}

/* Computes world-space dV vector from (Prograde, Normal, Radial-Out) components at (r_rel, v_rel) */
static Vec3d gnc_pnr_to_world(Vec3d r_rel, Vec3d v_rel, double dv_pro, double dv_nrm, double dv_rad) {
    Vec3d pro = vec3d_norm(v_rel);
    Vec3d nrm = vec3d_norm(vec3d_cross(r_rel, v_rel));
    Vec3d rad = vec3d_norm(vec3d_cross(pro, nrm));
    if (vec3d_dot(rad, r_rel) < 0.0) rad = vec3d_scale(rad, -1.0);
    return vec3d_add(vec3d_scale(pro, dv_pro),
           vec3d_add(vec3d_scale(nrm, dv_nrm), vec3d_scale(rad, dv_rad)));
}

/* Exact orthonormal inverse of gnc_pnr_to_world(): decomposes 3D world dV into (Pro, Nrm, Rad) */
static void gnc_world_to_pnr(Vec3d r_rel, Vec3d v_rel, Vec3d dv_w,
                             double *out_pro, double *out_nrm, double *out_rad) {
    Vec3d pro = vec3d_norm(v_rel);
    Vec3d nrm = vec3d_norm(vec3d_cross(r_rel, v_rel));
    if (vec3d_len(nrm) < 0.5) nrm = vec3d_make(0.0, 1.0, 0.0);
    Vec3d rad = vec3d_norm(vec3d_cross(pro, nrm));
    if (vec3d_dot(rad, r_rel) < 0.0) rad = vec3d_scale(rad, -1.0);
    *out_pro = vec3d_dot(dv_w, pro);
    *out_nrm = vec3d_dot(dv_w, nrm);
    *out_rad = vec3d_dot(dv_w, rad);
}

/* Universal-Variable 3D Lambert Solver (prograde branch relative to 3D orbit normal h_ref) */
static double gnc_stumpff_c(double z) {
    if (z > 1.0e-6)  return (1.0 - cos(sqrt(z))) / z;
    if (z < -1.0e-6) return (cosh(sqrt(-z)) - 1.0) / (-z);
    return 0.5 - z / 24.0 + z * z / 720.0;
}

static double gnc_stumpff_s(double z) {
    if (z > 1.0e-6)  { double s = sqrt(z); return (s - sin(s)) / (s * s * s); }
    if (z < -1.0e-6) { double s = sqrt(-z); return (sinh(s) - s) / (s * s * s); }
    return 1.0 / 6.0 - z / 120.0 + z * z / 5040.0;
}

static bool gnc_lambert_solve_3d(Vec3d r1, Vec3d r2, double dt, double mu, Vec3d h_ref,
                                 Vec3d *v1_out, Vec3d *v2_out) {
    double r1m = vec3d_len(r1), r2m = vec3d_len(r2);
    if (r1m < 100.0 || r2m < 100.0 || dt <= 1.0 || mu <= 1.0) return false;
    Vec3d c12 = vec3d_cross(r1, r2);
    double cos_dnu = gnc_clampd(vec3d_dot(r1, r2) / (r1m * r2m), -1.0, 1.0);
    double dnu = acos(cos_dnu);
    if (vec3d_dot(c12, h_ref) < 0.0) dnu = 2.0 * SIM_PI - dnu;
    /* Avoid 0/180-deg out-of-plane singularity where 3D transfer plane becomes ill-conditioned */
    if (fabs(sin(dnu)) < 0.045 || (1.0 - cos_dnu) < 1.0e-9) return false;
    double A = sin(dnu) * sqrt(r1m * r2m / (1.0 - cos_dnu));
    if (fabs(A) < 1.0e-6) return false;

    double lo = -36.0;
    double hi = 4.0 * SIM_PI * SIM_PI - 1.0e-3;
    for (int k = 0; k < 48; ++k) {
        double C = gnc_stumpff_c(lo), S = gnc_stumpff_s(lo);
        double y = r1m + r2m + A * (lo * S - 1.0) / sqrt(fmax(C, 1.0e-12));
        if (y > 0.0) {
            double chi = sqrt(y / C);
            double t = (chi * chi * chi * S + A * sqrt(y)) / sqrt(mu);
            if (t < dt) break;
            lo *= 2.0;
            if (lo < -1.0e5) return false;
        } else {
            lo += 0.6;
            if (lo >= hi) return false;
        }
    }

    double y_f = 0.0;
    bool ok_conv = false;
    for (int k = 0; k < 64; ++k) {
        double mid = 0.5 * (lo + hi);
        double C = gnc_stumpff_c(mid), S = gnc_stumpff_s(mid);
        double y = r1m + r2m + A * (mid * S - 1.0) / sqrt(fmax(C, 1.0e-12));
        if (y <= 0.0) { lo = mid; continue; }
        double chi = sqrt(y / C);
        double t = (chi * chi * chi * S + A * sqrt(y)) / sqrt(mu);
        y_f = y;
        ok_conv = true;
        if (fabs(t - dt) < dt * 1.0e-7) break;
        if (t < dt) lo = mid; else hi = mid;
    }
    if (!ok_conv || y_f <= 0.0) return false;

    double g_val = A * sqrt(y_f / mu);
    if (fabs(g_val) < 1.0e-9) return false;
    double f_val = 1.0 - y_f / r1m;
    double gdot  = 1.0 - y_f / r2m;
    *v1_out = vec3d_scale(vec3d_sub(r2, vec3d_scale(r1, f_val)), 1.0 / g_val);
    if (v2_out) {
        *v2_out = vec3d_scale(vec3d_sub(vec3d_scale(r2, gdot), r1), 1.0 / g_val);
    }
    return isfinite(v1_out->x) && isfinite(v1_out->y) && isfinite(v1_out->z);
}

/* Evaluates a 3D child-body transfer candidate (dt_dep, tof) and returns |dV| (1e30 if invalid) */
static double gnc_eval_child_3d(const SimVessel *v, const SimSolarSystem *sys,
                                int32_t tb_idx, double dt_dep, double tof,
                                Vec3d *out_r1, Vec3d *out_v1_ship, Vec3d *out_dv_w) {
    const SimCelestialBody *b = &sys->bodies[v->soi_body];
    Vec3d r1 = v->rel_pos_m, v1_s = v->rel_vel_mps;
    if (dt_dep > 0.1 && sim_orbit_can_rails(&v->orbit)) {
        sim_orbit_propagate_on_rails(&v->orbit, b->mu_m3s2, dt_dep, &r1, &v1_s);
    }
    double t_arr = sys->sim_time_s + dt_dep + tof;
    Vec3d pb, vb, pt, vt;
    sim_solar_body_state_at(sys, v->soi_body, t_arr, &pb, &vb);
    sim_solar_body_state_at(sys, tb_idx,      t_arr, &pt, &vt);
    Vec3d r2 = vec3d_sub(pt, pb);

    Vec3d h_ref = v->orbit.valid ? v->orbit.h_hat : vec3d_make(0.0, 1.0, 0.0);
    Vec3d v1_lam, v2_lam;
    if (!gnc_lambert_solve_3d(r1, r2, tof, b->mu_m3s2, h_ref, &v1_lam, &v2_lam)) return 1.0e30;

    /* Reject transfers that dive through the central body or atmosphere */
    SimOrbitFull tr_orb;
    sim_orbit_compute_full(r1, v1_lam, b->mu_m3s2, &tr_orb);
    if (!tr_orb.valid || tr_orb.pe_m < b->radius_m + b->atmo_height_m * 0.55) return 1.0e30;

    Vec3d dv_w = vec3d_sub(v1_lam, v1_s);
    double dv_mag = vec3d_len(dv_w);
    if (!isfinite(dv_mag) || dv_mag > 45000.0) return 1.0e30;

    if (out_r1) *out_r1 = r1;
    if (out_v1_ship) *out_v1_ship = v1_s;
    if (out_dv_w) *out_dv_w = dv_w;
    return dv_mag;
}

/* Computes exact 3D Lambert transfer (Prograde + Normal + Radial + optimal departure T-node) */
static bool gnc_solve_3d_transfer(SimGncState *g, const SimWorld *w, bool high_precision) {
    const SimWorldEntity *act = sim_world_active_const(w);
    if (!act) return false;
    const SimVessel *v = &act->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
    int32_t tb_idx = g->transfer_target_body;
    if (tb_idx < 0 || tb_idx >= SIM_BODY_COUNT || tb_idx == v->soi_body) return false;
    const SimCelestialBody *tb = &w->solar.bodies[tb_idx];

    g->xfer_valid = false;
    g->xfer_dv_pro_mps = g->xfer_dv_nrm_mps = g->xfer_dv_rad_mps = 0.0;
    g->xfer_node_dt_s = 120.0;
    g->xfer_miss_km = 0.0;

    /* CASE 1: Direct 3D transfer to child body (Earth -> Moon, Mars -> Phobos, Sun -> any planet!) */
    if (tb->parent_idx == v->soi_body) {
        double r1_cur = fmax(vec3d_len(v->rel_pos_m), b->radius_m + 100000.0);
        double r2_cur = vec3d_len(vec3d_sub(tb->pos_m, b->pos_m));
        double r2_nom = (r2_cur > b->radius_m * 2.0) ? (0.5 * (tb->a_m + r2_cur)) : tb->a_m;
        double a_hoh  = 0.5 * (r1_cur + r2_nom);
        double t_hoh  = SIM_PI * sqrt((a_hoh * a_hoh * a_hoh) / b->mu_m3s2);
        double n_tgt  = sqrt(b->mu_m3s2 / (r2_nom * r2_nom * r2_nom));
        double req_rad = SIM_PI - n_tgt * t_hoh;
        while (req_rad < -SIM_PI) req_rad += 2.0 * SIM_PI;
        while (req_rad >  SIM_PI) req_rad -= 2.0 * SIM_PI;

        Vec3d r_ship = vec3d_norm(v->rel_pos_m);
        Vec3d r_tgt  = vec3d_norm(vec3d_sub(tb->pos_m, b->pos_m));
        Vec3d h_nrm  = v->orbit.valid ? v->orbit.h_hat : vec3d_make(0.0, 1.0, 0.0);
        double cur_rad = atan2(vec3d_dot(vec3d_cross(r_ship, r_tgt), h_nrm),
                               vec3d_dot(r_ship, r_tgt));
        g->xfer_phase_req_deg = req_rad / SIM_DEG2RAD;
        g->xfer_phase_cur_deg = cur_rad / SIM_DEG2RAD;

        bool in_parking = (v->state == SIM_FLIGHT_FLYING && v->orbit.valid &&
                           !v->orbit.is_hyperbolic && v->soi_body != SIM_BODY_SUN &&
                           v->orbit.ap_m < r2_nom * 0.45 &&
                           v->orbit.period_s > 60.0 && v->orbit.period_s < 4.0 * SIM_DAY_S);

        double best_dv = 1.0e30, best_dt = 90.0, best_tof = t_hoh;
        Vec3d best_r1 = v->rel_pos_m, best_v1s = v->rel_vel_mps, best_dvw = vec3d_make(0, 0, 0);

        if (in_parking) {
            int n_dt  = high_precision ? 40 : 20;
            int n_tof = high_precision ? 9  : 5;
            double dt_min = 90.0;
            double period = v->orbit.period_s;
            for (int id = 0; id < n_dt; ++id) {
                double dt_d = dt_min + period * ((double)id / (double)n_dt);
                for (int it = 0; it < n_tof; ++it) {
                    double frac = 0.56 + 0.52 * ((double)it / (double)(n_tof - 1));
                    double tof  = t_hoh * frac;
                    Vec3d r1, v1s, dvw;
                    double dv = gnc_eval_child_3d(v, &w->solar, tb_idx, dt_d, tof, &r1, &v1s, &dvw);
                    if (dv < best_dv) {
                        best_dv = dv; best_dt = dt_d; best_tof = tof;
                        best_r1 = r1; best_v1s = v1s; best_dvw = dvw;
                    }
                }
            }
            /* Local 2D coordinate refinement around best (dt_dep, tof) */
            double step_dt  = (period / (double)n_dt) * 0.6;
            double step_tof = t_hoh * 0.05;
            int polish_iters = high_precision ? 8 : 4;
            for (int p = 0; p < polish_iters; ++p) {
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    double td = fmax(45.0, best_dt + sgn * step_dt);
                    Vec3d r1, v1s, dvw;
                    double dv = gnc_eval_child_3d(v, &w->solar, tb_idx, td, best_tof, &r1, &v1s, &dvw);
                    if (dv < best_dv) {
                        best_dv = dv; best_dt = td; best_r1 = r1; best_v1s = v1s; best_dvw = dvw;
                    }
                }
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    double tt = fmax(t_hoh * 0.35, best_tof + sgn * step_tof);
                    Vec3d r1, v1s, dvw;
                    double dv = gnc_eval_child_3d(v, &w->solar, tb_idx, best_dt, tt, &r1, &v1s, &dvw);
                    if (dv < best_dv) {
                        best_dv = dv; best_tof = tt; best_r1 = r1; best_v1s = v1s; best_dvw = dvw;
                    }
                }
                step_dt  *= 0.52;
                step_tof *= 0.52;
            }
        } else if (v->state == SIM_FLIGHT_FLYING && v->orbit.valid) {
            /* Mid-course 3D correction or heliocentric Sun-SOI transfer! */
            double dt_d = 60.0;
            double dist_now = vec3d_len(vec3d_sub(tb->pos_m, v->pos_m));
            double v_rel_now = fmax(vec3d_len(vec3d_sub(v->vel_mps, tb->vel_mps)), 250.0);
            double t_est = gnc_clampd(dist_now / v_rel_now, 1800.0, t_hoh * 1.4);
            double t_lo = fmin(t_est * 0.25, t_hoh * 0.12);
            double t_hi = fmax(t_est * 1.85, t_hoh * 1.35);
            int n_tof = high_precision ? 36 : 18;
            for (int it = 0; it < n_tof; ++it) {
                double frac = (double)it / (double)(n_tof - 1);
                double tof = t_lo * pow(t_hi / fmax(t_lo, 60.0), frac);
                Vec3d r1, v1s, dvw;
                double dv = gnc_eval_child_3d(v, &w->solar, tb_idx, dt_d, tof, &r1, &v1s, &dvw);
                if (dv < best_dv) {
                    best_dv = dv; best_dt = dt_d; best_tof = tof;
                    best_r1 = r1; best_v1s = v1s; best_dvw = dvw;
                }
            }
            double step_tof = best_tof * 0.12;
            for (int p = 0; p < (high_precision ? 10 : 5); ++p) {
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    double tt = fmax(600.0, best_tof + sgn * step_tof);
                    Vec3d r1, v1s, dvw;
                    double dv = gnc_eval_child_3d(v, &w->solar, tb_idx, best_dt, tt, &r1, &v1s, &dvw);
                    if (dv < best_dv) {
                        best_dv = dv; best_tof = tt; best_r1 = r1; best_v1s = v1s; best_dvw = dvw;
                    }
                }
                step_tof *= 0.55;
            }
        }

        if (best_dv < 1.0e29) {
            gnc_world_to_pnr(best_r1, best_v1s, best_dvw,
                             &g->xfer_dv_pro_mps, &g->xfer_dv_nrm_mps, &g->xfer_dv_rad_mps);
            g->xfer_dv_mps    = best_dv;
            g->xfer_node_dt_s = best_dt;
            g->xfer_time_s    = best_tof;
            g->xfer_miss_km   = 0.0;
            g->xfer_valid     = true;
            return true;
        }
        /* Fallback when on launchpad before liftoff */
        if (r2_nom > r1_cur * 1.1) {
            double v_circ = sqrt(b->mu_m3s2 / r1_cur);
            double v_tr   = sqrt(b->mu_m3s2 * (2.0 / r1_cur - 1.0 / a_hoh));
            g->xfer_dv_pro_mps = v_tr - v_circ;
            g->xfer_dv_mps     = g->xfer_dv_pro_mps;
            g->xfer_time_s     = t_hoh;
            g->xfer_node_dt_s  = 120.0;
            g->xfer_valid      = true;
            return true;
        }
        return false;
    }

    /* CASE 2: 3D Interplanetary transfer from parking orbit (e.g., Earth LEO -> Mars/Venus/Jupiter) */
    if (tb->parent_idx == b->parent_idx && b->parent_idx >= 0) {
        const SimCelestialBody *par = &w->solar.bodies[b->parent_idx];
        double r1 = b->a_m, r2 = tb->a_m;
        double a_tr = 0.5 * (r1 + r2);
        double t_hoh = SIM_PI * sqrt((a_tr * a_tr * a_tr) / par->mu_m3s2);
        double n_tgt = sqrt(par->mu_m3s2 / (r2 * r2 * r2));
        double req_rad = SIM_PI - n_tgt * t_hoh;
        while (req_rad < -SIM_PI) req_rad += 2.0 * SIM_PI;
        while (req_rad >  SIM_PI) req_rad -= 2.0 * SIM_PI;

        Vec3d r_b1 = vec3d_norm(vec3d_sub(b->pos_m,  par->pos_m));
        Vec3d r_b2 = vec3d_norm(vec3d_sub(tb->pos_m, par->pos_m));
        double cur_rad = atan2(vec3d_dot(vec3d_cross(r_b1, r_b2), vec3d_make(0.0, 1.0, 0.0)),
                               vec3d_dot(r_b1, r_b2));
        g->xfer_phase_req_deg = req_rad / SIM_DEG2RAD;
        g->xfer_phase_cur_deg = cur_rad / SIM_DEG2RAD;

        /* Step 2A: Solve 3D heliocentric Lambert for exact 3D departure v_inf_3d */
        double t_dep_h = w->solar.sim_time_s + 1800.0;
        Vec3d p_par0, v_par0, p_b0, v_b0;
        sim_solar_body_state_at(&w->solar, b->parent_idx, t_dep_h, &p_par0, &v_par0);
        sim_solar_body_state_at(&w->solar, v->soi_body,   t_dep_h, &p_b0,   &v_b0);
        Vec3d r1_h = vec3d_sub(p_b0, p_par0);
        Vec3d vb_h = vec3d_sub(v_b0, v_par0);
        Vec3d h_ecl = vec3d_norm(vec3d_cross(r1_h, vb_h));

        double best_vinf = 1.0e30, best_tof = t_hoh;
        Vec3d best_vinf_vec = vec3d_make(0, 0, 0);
        int n_tof = high_precision ? 24 : 12;
        for (int it = 0; it < n_tof; ++it) {
            double frac = 0.55 + 0.85 * ((double)it / (double)(n_tof - 1));
            double tof = t_hoh * frac;
            Vec3d p_par1, v_par1, p_tb1, v_tb1, v1_h, v2_h;
            sim_solar_body_state_at(&w->solar, b->parent_idx, t_dep_h + tof, &p_par1, &v_par1);
            sim_solar_body_state_at(&w->solar, tb_idx,        t_dep_h + tof, &p_tb1,  &v_tb1);
            Vec3d r2_h = vec3d_sub(p_tb1, p_par1);
            if (gnc_lambert_solve_3d(r1_h, r2_h, tof, par->mu_m3s2, h_ecl, &v1_h, &v2_h)) {
                Vec3d vinf_v = vec3d_sub(v1_h, vb_h);
                double vm = vec3d_len(vinf_v);
                if (vm < best_vinf) {
                    best_vinf = vm; best_tof = tof; best_vinf_vec = vinf_v;
                }
            }
        }
        if (best_vinf >= 1.0e29) return false;

        /* Step 2B: Find exact 3D hyperbolic ejection point & 3-axis burn in parking orbit */
        double r_park = fmax(vec3d_len(v->rel_pos_m), b->radius_m + 150000.0);
        double v_park = sqrt(b->mu_m3s2 / r_park);
        double v_ej   = sqrt(best_vinf * best_vinf + 2.0 * b->mu_m3s2 / r_park);
        g->xfer_time_s = best_tof;

        if (v->state == SIM_FLIGHT_FLYING && v->orbit.valid && !v->orbit.is_hyperbolic &&
            v->orbit.period_s > 60.0) {
            Vec3d vinf_hat = vec3d_scale(best_vinf_vec, 1.0 / fmax(best_vinf, 1.0));
            Vec3d h_orb = v->orbit.h_hat;
            double v_oop = vec3d_dot(best_vinf_vec, h_orb);
            double best_align = -2.0;
            double best_dt = 90.0;
            Vec3d best_rp = v->rel_pos_m, best_vp = v->rel_vel_mps;
            int n_dt = high_precision ? 72 : 36;
            for (int id = 0; id < n_dt; ++id) {
                double dt_d = 90.0 + v->orbit.period_s * ((double)id / (double)n_dt);
                Vec3d rp, vp;
                sim_orbit_propagate_on_rails(&v->orbit, b->mu_m3s2, dt_d, &rp, &vp);
                double rm = vec3d_len(rp);
                double e_esc = 1.0 + rm * best_vinf * best_vinf / b->mu_m3s2;
                Vec3d rh = vec3d_scale(rp, 1.0 / rm);
                Vec3d vh = vec3d_norm(vp);
                Vec3d asym = vec3d_norm(vec3d_add(vec3d_scale(rh, -1.0 / e_esc),
                                                  vec3d_scale(vh, sqrt(fmax(e_esc * e_esc - 1.0, 0.0)) / e_esc)));
                double al = vec3d_dot(asym, vinf_hat);
                if (al > best_align) {
                    best_align = al; best_dt = dt_d; best_rp = rp; best_vp = vp;
                }
            }
            double rm = vec3d_len(best_rp);
            double v_esc_loc = sqrt(best_vinf * best_vinf + 2.0 * b->mu_m3s2 / rm);
            double v_inp = sqrt(fmax(v_esc_loc * v_esc_loc - v_oop * v_oop, 1.0));
            Vec3d v_tgt = vec3d_add(vec3d_scale(vec3d_norm(best_vp), v_inp),
                                    vec3d_scale(h_orb, v_oop));
            Vec3d dv_w = vec3d_sub(v_tgt, best_vp);
            gnc_world_to_pnr(best_rp, best_vp, dv_w,
                             &g->xfer_dv_pro_mps, &g->xfer_dv_nrm_mps, &g->xfer_dv_rad_mps);
            g->xfer_dv_mps    = vec3d_len(dv_w);
            g->xfer_node_dt_s = best_dt;
            g->xfer_valid     = true;
            return true;
        }

        /* Pad fallback */
        g->xfer_dv_pro_mps = v_ej - v_park;
        g->xfer_dv_mps     = g->xfer_dv_pro_mps;
        g->xfer_node_dt_s  = 120.0;
        g->xfer_valid      = true;
        return true;
    }

    return false;
}

bool sim_gnc_plan_3d_transfer(SimGncState *g, const SimWorld *w) {
    if (!g || !w) return false;
    if (!gnc_solve_3d_transfer(g, w, true)) return false;

    g->node_active     = true;
    g->node_burning    = false;
    g->node_dv_pro_mps = g->xfer_dv_pro_mps;
    g->node_dv_nrm_mps = g->xfer_dv_nrm_mps;
    g->node_dv_rad_mps = g->xfer_dv_rad_mps;
    g->node_ut_s       = w->solar.sim_time_s + fmax(g->xfer_node_dt_s, 30.0);
    g->active_tab      = SIM_GNC_TAB_MANEUVER;

    g->xfer_cache_ut_s   = w->solar.sim_time_s;
    g->xfer_cache_target = g->transfer_target_body;
    const SimWorldEntity *act = sim_world_active_const(w);
    g->xfer_cache_soi    = act ? act->vessel.soi_body : -1;
    g->xfer_cache_valid  = true;

    sim_gnc_recompute_solutions(g, w);
    return true;
}

/* ============================================================================
 * Field Accessors for Manual Keyboard Input & +/- Mouse Steppers
 * ============================================================================ */

static double *gnc_field_ptr(SimGncState *g, SimGncFieldId fid, const SimWorld *w,
                             double *out_step, double *out_min, double *out_max) {
    double st = 10.0, lo = -1.0e6, hi = 1.0e6;
    double *ptr = NULL;
    switch (fid) {
    case SIM_GNC_F_ASC_AP_KM:         ptr = &g->asc_target_ap_km;  st = 10.0;  lo = 70.0;    hi = 5000.0; break;
    case SIM_GNC_F_ASC_AZIMUTH:       ptr = &g->asc_azimuth_deg;   st = 5.0;   lo = 0.0;     hi = 360.0;  break;
    case SIM_GNC_F_ASC_TURN_START_KM: ptr = &g->asc_turn_start_km; st = 0.5;   lo = 0.2;     hi = 30.0;   break;
    case SIM_GNC_F_ASC_TURN_END_KM:   ptr = &g->asc_turn_end_km;   st = 5.0;   lo = 20.0;    hi = 150.0;  break;
    case SIM_GNC_F_ASC_MAX_Q_KPA:     ptr = &g->asc_max_q_kpa;     st = 5.0;   lo = 5.0;     hi = 120.0;  break;
    case SIM_GNC_F_MAN_PRO_MPS:       ptr = &g->node_dv_pro_mps;   st = 25.0;  lo = -15000.0;hi = 15000.0;break;
    case SIM_GNC_F_MAN_NRM_MPS:       ptr = &g->node_dv_nrm_mps;   st = 10.0;  lo = -8000.0; hi = 8000.0; break;
    case SIM_GNC_F_MAN_RAD_MPS:       ptr = &g->node_dv_rad_mps;   st = 10.0;  lo = -8000.0; hi = 8000.0; break;
    case SIM_GNC_F_MAN_DT_S:          ptr = &g->node_ut_s;         st = 30.0;  lo = w ? w->solar.sim_time_s : 0.0; hi = lo + 1.0e7; break;
    case SIM_GNC_F_ATT_PITCH_DEG:     ptr = &g->att_pitch_deg;     st = 5.0;   lo = -90.0;   hi = 90.0;   break;
    case SIM_GNC_F_ATT_HDG_DEG:       ptr = &g->att_hdg_deg;       st = 10.0;  lo = 0.0;     hi = 360.0;  break;
    case SIM_GNC_F_ATT_ROLL_DEG:      ptr = &g->att_roll_deg;      st = 15.0;  lo = -180.0;  hi = 180.0;  break;
    case SIM_GNC_F_LAND_SPEED_MPS:    ptr = &g->land_touchdown_mps;st = 0.5;   lo = 0.5;     hi = 15.0;   break;
    default: break;
    }
    if (out_step) *out_step = st;
    if (out_min)  *out_min  = lo;
    if (out_max)  *out_max  = hi;
    return ptr;
}

static void gnc_commit_edit(SimGncState *g, const SimWorld *w) {
    if (g->focused_field == SIM_GNC_FIELD_NONE) return;
    double step, lo, hi;
    double *ptr = gnc_field_ptr(g, g->focused_field, w, &step, &lo, &hi);
    if (ptr && g->edit_len > 0) {
        char *endp = NULL;
        double val = strtod(g->edit_buf, &endp);
        if (endp != g->edit_buf) {
            if (g->focused_field == SIM_GNC_F_MAN_DT_S && w) {
                /* User types relative T-to-Node seconds */
                val = w->solar.sim_time_s + fmax(val, 0.0);
                g->node_active = true;
            } else if (g->focused_field == SIM_GNC_F_MAN_PRO_MPS ||
                       g->focused_field == SIM_GNC_F_MAN_NRM_MPS ||
                       g->focused_field == SIM_GNC_F_MAN_RAD_MPS) {
                g->node_active = true;
            }
            *ptr = gnc_clampd(val, lo, hi);
        }
    }
    g->focused_field = SIM_GNC_FIELD_NONE;
    g->edit_len = 0;
    g->edit_buf[0] = '\0';
    if (w) sim_gnc_recompute_solutions(g, w);
}

static void gnc_begin_edit(SimGncState *g, SimGncFieldId fid, const SimWorld *w) {
    if (g->focused_field != SIM_GNC_FIELD_NONE) {
        gnc_commit_edit(g, w);
    }
    double *ptr = gnc_field_ptr(g, fid, w, NULL, NULL, NULL);
    if (!ptr) return;
    g->focused_field = fid;
    double disp = *ptr;
    if (fid == SIM_GNC_F_MAN_DT_S && w) {
        disp = fmax(*ptr - w->solar.sim_time_s, 0.0);
    }
    snprintf(g->edit_buf, sizeof(g->edit_buf), "%.1f", disp);
    g->edit_len = (uint32_t)strlen(g->edit_buf);
}

/* ============================================================================
 * Public Lifecycle, Tsiolkovsky Burn Calculator & Orbit Solutions
 * ============================================================================ */

void sim_gnc_init(SimGncState *g) {
    memset(g, 0, sizeof(*g));
    g->active_tab = SIM_GNC_TAB_ASCENT;
    g->mode = SIM_GNC_OFF;
    snprintf(g->status_line, sizeof(g->status_line), "STANDBY (MANUAL)");

    g->asc_target_ap_km  = 220.0;
    g->asc_azimuth_deg   = 90.0;
    g->asc_turn_start_km = 1.2;
    g->asc_turn_end_km   = 68.0;
    g->asc_max_q_kpa     = 28.0;
    g->asc_auto_stage    = true;
    g->asc_auto_circ     = true;

    g->transfer_target_body = SIM_BODY_MOON;
    g->rdv_standoff_m       = 50.0;
    g->dock_phase           = SIM_DOCK_IDLE;

    g->hold_mode          = SIM_HOLD_PROGRADE;
    g->att_pitch_deg      = 45.0;
    g->att_hdg_deg        = 90.0;
    g->att_roll_deg       = 0.0;
    g->land_touchdown_mps = 2.5;
    g->focused_field      = SIM_GNC_FIELD_NONE;
}

void sim_gnc_toggle(SimGncState *g) {
    if (!g) return;
    g->open = !g->open;
    if (!g->open) {
        g->focused_field = SIM_GNC_FIELD_NONE;
        g->edit_len = 0;
        g->edit_buf[0] = '\0';
    }
}

void sim_gnc_abort(SimGncState *g) {
    if (!g) return;
    g->mode = SIM_GNC_OFF;
    g->asc_phase = SIM_ASC_IDLE;
    g->dock_phase = SIM_DOCK_IDLE;
    g->dock_captured = false;
    g->node_burning = false;
    g->land_burning = false;
    snprintf(g->status_line, sizeof(g->status_line), "ABORTED -> MANUAL");
}

bool sim_gnc_is_typing(const SimGncState *g) {
    return (g && g->open && g->focused_field != SIM_GNC_FIELD_NONE);
}

double sim_gnc_calc_burn_time_s(const SimVessel *v, double dv_mps) {
    if (!v || dv_mps <= 1.0e-4) return 0.0;
    int32_t s0 = v->current_stage;
    if (s0 < 0 || s0 >= v->bp.stage_count) return 0.0;

    double dv_rem = dv_mps;
    double total_t = 0.0;

    /* Exact multi-stage Tsiolkovsky burn-time integration across remaining active stages */
    for (int32_t s = s0; s < v->bp.stage_count && dv_rem > 1.0e-4; ++s) {
        double p_f = (s == s0) ? gnc_clampd(v->atmo_pressure_atm, 0.0, 1.0) : 0.0;
        double thrust = v->bp.stage_thrust_vac_n[s] * (1.0 - p_f) + v->bp.stage_thrust_sl_n[s] * p_f;
        double isp    = v->bp.stage_isp_vac_s[s]    * (1.0 - p_f) + v->bp.stage_isp_sl_s[s]    * p_f;
        double fuel   = v->stage_fuel_kg[s];
        if (thrust < 10.0 || isp < 10.0 || fuel <= 1.0e-3) continue;

        double m_wet = 0.0;
        for (int32_t k = s; k < v->bp.stage_count; ++k) {
            m_wet += v->bp.stage_dry_mass_kg[k] + v->stage_fuel_kg[k];
        }
        double m_dry = m_wet - fuel;
        if (m_dry <= 1.0) continue;

        double ve = isp * SIM_G0_MPS2;
        double mdot = thrust / ve;
        double dv_stage = ve * log(m_wet / m_dry);

        if (dv_rem >= dv_stage) {
            total_t += fuel / mdot;
            dv_rem -= dv_stage;
        } else {
            double dm = m_wet * (1.0 - exp(-dv_rem / ve));
            total_t += dm / mdot;
            dv_rem = 0.0;
        }
    }
    return total_t;
}

void sim_gnc_set_node_from_click(SimGncState *g, const SimWorld *w, double dt_s) {
    if (!g || !w) return;
    g->open = true;
    g->active_tab = SIM_GNC_TAB_MANEUVER;
    g->node_active = true;
    g->node_burning = false;
    g->node_ut_s = w->solar.sim_time_s + fmax(dt_s, 10.0);
    if (fabs(g->node_dv_pro_mps) + fabs(g->node_dv_nrm_mps) + fabs(g->node_dv_rad_mps) < 1.0) {
        g->node_dv_pro_mps = 120.0;
    }
    sim_gnc_recompute_solutions(g, w);
}

void sim_gnc_dock_target(SimGncState *g, SimWorld *w) {
    if (!g || !w) return;
    const SimWorldEntity *act = sim_world_active_const(w);
    const SimWorldEntity *tgt = sim_world_target_const(w);
    g->open = true;
    g->active_tab = SIM_GNC_TAB_TRANSFER;
    g->rdv_standoff_m = 50.0;
    g->dock_captured = false;

    if (!act || !tgt) {
        g->mode = SIM_GNC_OFF;
        g->dock_phase = SIM_DOCK_IDLE;
        snprintf(g->status_line, sizeof(g->status_line), "DOCK: SELECT TARGET");
        return;
    }

    const SimVessel *v = &act->vessel;
    const SimVessel *tv = &tgt->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];

    double dist = vec3d_len(vec3d_sub(tv->pos_m, v->pos_m));
    double rel_spd = vec3d_len(vec3d_sub(tv->vel_mps, v->vel_mps));
    g->dock_rel_dist_m = dist;
    g->dock_rel_speed_mps = rel_spd;

    /* Compute inclination / plane alignment error & Hohmann co-elliptic transfer dV */
    double plane_deg = 0.0;
    if (v->orbit.valid && tv->orbit.valid) {
        double d = gnc_clampd(vec3d_dot(v->orbit.h_hat, tv->orbit.h_hat), -1.0, 1.0);
        plane_deg = acos(d) / SIM_DEG2RAD;
    }
    g->dock_plane_err_deg = plane_deg;

    double r1 = fmax(vec3d_len(v->rel_pos_m), b->radius_m + 50000.0);
    double r2 = fmax(vec3d_len(tv->rel_pos_m), b->radius_m + 50000.0);
    double a_tr = 0.5 * (r1 + r2);
    double v_c1 = sqrt(b->mu_m3s2 / r1);
    double v_t1 = sqrt(fmax(b->mu_m3s2 * (2.0 / r1 - 1.0 / a_tr), 0.0));
    double dv_plane = 2.0 * v_c1 * sin(0.5 * plane_deg * SIM_DEG2RAD);
    g->dock_xfer_dv_mps = fabs(v_t1 - v_c1) + dv_plane;

    /* Select initial guidance phase based on current distance & plane alignment */
    if (dist <= 58.0 && rel_spd < 0.8) {
        g->dock_phase = SIM_DOCK_PORT_ALIGN;
    } else if (dist <= 1800.0) {
        g->dock_phase = SIM_DOCK_BRAKE_STANDOFF;
    } else if (plane_deg > 1.5) {
        g->dock_phase = SIM_DOCK_PLANE_ALIGN;
    } else {
        g->dock_phase = SIM_DOCK_TRANSFER;
    }

    g->mode = SIM_GNC_RENDEZVOUS;
    w->solar.warp_index = 0;
    snprintf(g->status_line, sizeof(g->status_line), "DOCK INIT: %.0fM (DV %.0f)", dist, g->dock_xfer_dv_mps);
}

void sim_gnc_recompute_solutions(SimGncState *g, const SimWorld *w) {
    if (!g || !w) return;
    const SimWorldEntity *act = sim_world_active_const(w);
    if (!act) return;
    const SimVessel *v = &act->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];

    /* 1. Maneuver Node Tsiolkovsky burn time & post-burn predicted orbit */
    double dv_tot = sqrt(g->node_dv_pro_mps * g->node_dv_pro_mps +
                         g->node_dv_nrm_mps * g->node_dv_nrm_mps +
                         g->node_dv_rad_mps * g->node_dv_rad_mps);
    g->node_total_dv_mps = dv_tot;
    g->node_burn_time_s  = sim_gnc_calc_burn_time_s(v, dv_tot);
    g->preview_orbit.valid = false;
    g->preview_soi_body = v->soi_body;

    if (g->node_active && dv_tot > 0.1 && v->orbit.valid) {
        double dt = fmax(g->node_ut_s - w->solar.sim_time_s, 0.0);
        Vec3d r_node = v->rel_pos_m;
        Vec3d v_node = v->rel_vel_mps;
        if (dt > 0.1 && sim_orbit_can_rails(&v->orbit)) {
            sim_orbit_propagate_on_rails(&v->orbit, b->mu_m3s2, dt, &r_node, &v_node);
        }
        Vec3d dv_w = gnc_pnr_to_world(r_node, v_node,
                                      g->node_dv_pro_mps, g->node_dv_nrm_mps, g->node_dv_rad_mps);
        sim_orbit_compute_full(r_node, vec3d_add(v_node, dv_w), b->mu_m3s2, &g->preview_orbit);
    }

    /* 2. Full 3D Lambert Transfer Calculator (cached for 60 FPS on Pi 5 & Android) */
    int32_t tb_idx = g->transfer_target_body;
    bool need_xfer = (!g->xfer_cache_valid ||
                      g->xfer_cache_soi != v->soi_body ||
                      g->xfer_cache_target != tb_idx ||
                      fabs(w->solar.sim_time_s - g->xfer_cache_ut_s) > 1.0);
    if (need_xfer && (g->active_tab == SIM_GNC_TAB_TRANSFER || !g->xfer_cache_valid)) {
        gnc_solve_3d_transfer(g, w, false);
        g->xfer_cache_ut_s   = w->solar.sim_time_s;
        g->xfer_cache_soi    = v->soi_body;
        g->xfer_cache_target = tb_idx;
        g->xfer_cache_valid  = true;
    }
}

/* ============================================================================
 * Closed-Loop Guidance Execution (ASCENT / MANEUVER / RENDEZVOUS / ATT / LAND)
 * ============================================================================ */

static void gnc_step_ascent(SimGncState *g, SimWorld *w, SimWorldEntity *ent, SimControlInput *io_ctrl) {
    SimVessel *v = &ent->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
    double target_ap_m = g->asc_target_ap_km * 1000.0;
    double alt_m = v->altitude_m;
    double ap_alt_m = (v->orbit.valid && !v->orbit.is_hyperbolic) ? (v->orbit.ap_m - b->radius_m) : alt_m;
    double pe_alt_m = v->orbit.valid ? (v->orbit.pe_m - b->radius_m) : -b->radius_m;

    /* Auto-stage if active stage fuel exhausted */
    if (g->asc_auto_stage && v->stage_ignited && v->stage_fuel_kg[v->current_stage] < 1.0 &&
        v->current_stage + 1 < v->bp.stage_count) {
        sim_world_stage_active(w);
        v = &sim_world_active(w)->vessel;
    }

    if (!v->stage_ignited && g->asc_phase <= SIM_ASC_GRAV_TURN) {
        sim_world_stage_active(w);
        v = &sim_world_active(w)->vessel;
        g->asc_phase = SIM_ASC_VERTICAL;
    }

    if (g->asc_phase == SIM_ASC_IDLE) g->asc_phase = SIM_ASC_VERTICAL;

    /* Phase transitions */
    if (g->asc_phase == SIM_ASC_VERTICAL && alt_m >= g->asc_turn_start_km * 1000.0) {
        g->asc_phase = SIM_ASC_GRAV_TURN;
    }
    if ((g->asc_phase == SIM_ASC_VERTICAL || g->asc_phase == SIM_ASC_GRAV_TURN) &&
        ap_alt_m >= target_ap_m) {
        v->throttle = 0.0;
        if (g->asc_auto_circ) {
            g->asc_phase = SIM_ASC_COAST_AP;
        } else {
            g->asc_phase = SIM_ASC_COMPLETE;
            g->mode = SIM_GNC_OFF;
            snprintf(g->status_line, sizeof(g->status_line), "ASCENT AP REACHED");
            return;
        }
    }

    if (g->asc_phase == SIM_ASC_VERTICAL) {
        Vec3d tgt = gnc_enu_dir_from_pitch_hdg(v, &w->solar, 90.0, g->asc_azimuth_deg);
        gnc_steer_toward(v, tgt, false, vec3d_make(0, 0, 0), io_ctrl);
        v->throttle = 1.0;
        snprintf(g->status_line, sizeof(g->status_line), "ASC: VERTICAL CLIMB");
    } else if (g->asc_phase == SIM_ASC_GRAV_TURN) {
        double h0 = g->asc_turn_start_km * 1000.0;
        double h1 = fmax(g->asc_turn_end_km * 1000.0, h0 + 20000.0);
        double pitch_cmd;
        if (alt_m < h1) {
            /* Atmospheric gravity turn: 90 deg -> 26 deg smoothly */
            double frac = gnc_clampd((alt_m - h0) / (h1 - h0), 0.0, 1.0);
            pitch_cmd = 90.0 - 64.0 * pow(frac, 0.78);
        } else {
            /* Closed-loop upper-atmosphere PEG-style T_ap hold (prevents diving back into atmo!) */
            double t_ap = gnc_time_to_apsis(&v->orbit, true);
            if (v->vert_speed_mps < 0.0) {
                pitch_cmd = 22.0;
            } else if (t_ap < 35.0) {
                pitch_cmd = 16.0 + (35.0 - t_ap) * 0.45;
            } else if (t_ap > 75.0) {
                pitch_cmd = 4.0 - (t_ap - 75.0) * 0.12;
            } else {
                pitch_cmd = 16.0 - (t_ap - 35.0) * 0.30;
            }
            pitch_cmd = gnc_clampd(pitch_cmd, -5.0, 30.0);
        }

        Vec3d tgt = gnc_enu_dir_from_pitch_hdg(v, &w->solar, pitch_cmd, g->asc_azimuth_deg);
        gnc_steer_toward(v, tgt, false, vec3d_make(0, 0, 0), io_ctrl);

        /* Dynamic pressure (Max-Q) throttle limiter */
        double thr = 1.0;
        double q_kpa = v->dyn_pressure_pa * 1.0e-3;
        if (g->asc_max_q_kpa > 1.0 && q_kpa > g->asc_max_q_kpa * 0.90) {
            double excess = (q_kpa - g->asc_max_q_kpa * 0.90) / (g->asc_max_q_kpa * 0.30);
            thr = gnc_clampd(1.0 - excess * 0.45, 0.55, 1.0);
        }
        /* Fine throttle near target Ap ONLY when climbing cleanly */
        if (target_ap_m - ap_alt_m < 4000.0 && v->vert_speed_mps > 25.0) {
            thr = fmin(thr, gnc_clampd((target_ap_m - ap_alt_m) / 4000.0, 0.35, 1.0));
        }
        v->throttle = thr;
        snprintf(g->status_line, sizeof(g->status_line), "%s %.0f",
                 SIM_TR("ASC: TURN PIT", "ВЫВОД: ТАНГ"), pitch_cmd);
    } else if (g->asc_phase == SIM_ASC_COAST_AP) {
        v->throttle = 0.0;
        Vec3d horiz = gnc_enu_dir_from_pitch_hdg(v, &w->solar, 0.0, g->asc_azimuth_deg);
        gnc_steer_toward(v, horiz, false, vec3d_make(0, 0, 0), io_ctrl);

        double t_ap = gnc_time_to_apsis(&v->orbit, true);
        double r_ap = v->orbit.valid ? v->orbit.ap_m : (b->radius_m + target_ap_m);
        double v_circ = sqrt(b->mu_m3s2 / fmax(r_ap, b->radius_m + 1000.0));
        double v_at_ap = v->orbit.valid ? sqrt(fmax(b->mu_m3s2 * (2.0 / r_ap - 1.0 / v->orbit.a_m), 0.0)) : v->orb_speed_mps;
        double circ_dv = fmax(v_circ - v_at_ap, 0.0);
        double tb = sim_gnc_calc_burn_time_s(v, circ_dv);

        if (t_ap <= fmax(tb * 0.55 + 4.0, 10.0) || v->vert_speed_mps < -2.0) {
            g->asc_phase = SIM_ASC_CIRC_BURN;
        }
        snprintf(g->status_line, sizeof(g->status_line), "%s T-%.0fS",
                 SIM_TR("ASC: COAST AP", "ДРЕЙФ К АП"), t_ap);
    } else if (g->asc_phase == SIM_ASC_CIRC_BURN) {
        /* Horizontal burn with gentle vertical-speed pitch hold to stay safely out of atmosphere */
        double pitch_circ = (v->vert_speed_mps < -5.0) ? gnc_clampd(-v->vert_speed_mps * 0.25, 2.0, 14.0) : 0.0;
        Vec3d burn_dir = gnc_enu_dir_from_pitch_hdg(v, &w->solar, pitch_circ, g->asc_azimuth_deg);
        double err = gnc_steer_toward(v, burn_dir, false, vec3d_make(0, 0, 0), io_ctrl);

        double safe_pe = fmax(b->atmo_height_m + 45000.0, target_ap_m - 20000.0);
        double pe_err = target_ap_m - pe_alt_m;
        if ((pe_alt_m >= safe_pe && (pe_err <= 20000.0 || ap_alt_m >= target_ap_m + 20000.0)) ||
            (pe_alt_m >= target_ap_m - 3000.0)) {
            v->throttle = 0.0;
            g->asc_phase = SIM_ASC_COMPLETE;
            g->mode = SIM_GNC_OFF;
            snprintf(g->status_line, sizeof(g->status_line), "%s",
                     SIM_TR("ORBIT CIRCULARIZED!", "ОРБИТА ДОСТИГНУТА!"));
            return;
        }
        if (err < 0.28) {
            v->throttle = (pe_err < 28000.0) ? gnc_clampd(pe_err / 28000.0, 0.20, 1.0) : 1.0;
        } else {
            v->throttle = 0.0;
        }
        snprintf(g->status_line, sizeof(g->status_line), "%s %.0f %s",
                 SIM_TR("ASC: CIRC PE", "КРУГ ПЕ"), pe_alt_m * 1.0e-3, SIM_TR("KM", "КМ"));
    }
}

static void gnc_step_maneuver(SimGncState *g, SimWorld *w, SimWorldEntity *ent,
                              double dt_sim, SimControlInput *io_ctrl) {
    SimVessel *v = &ent->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];

    if (!g->node_active || g->node_total_dv_mps < 0.1) {
        g->mode = SIM_GNC_OFF;
        v->throttle = 0.0;
        snprintf(g->status_line, sizeof(g->status_line), "NO ACTIVE MANEUVER");
        return;
    }

    double t_rem = g->node_ut_s - w->solar.sim_time_s;
    double tb = sim_gnc_calc_burn_time_s(v, g->node_total_dv_mps);
    g->node_burn_time_s = tb;

    if (!g->node_burning) {
        /* Compute burn direction at the node and slew ahead of time */
        Vec3d r_n = v->rel_pos_m, v_n = v->rel_vel_mps;
        if (t_rem > 0.2 && sim_orbit_can_rails(&v->orbit)) {
            sim_orbit_propagate_on_rails(&v->orbit, b->mu_m3s2, t_rem, &r_n, &v_n);
        }
        Vec3d dv_w = gnc_pnr_to_world(r_n, v_n, g->node_dv_pro_mps, g->node_dv_nrm_mps, g->node_dv_rad_mps);
        double ang_err = gnc_steer_toward(v, dv_w, false, vec3d_make(0, 0, 0), io_ctrl);
        v->throttle = 0.0;
        g->node_rem_dv_mps = g->node_total_dv_mps;

        if (t_rem <= tb * 0.5 + 0.35) {
            if (ang_err < 0.25 || t_rem <= tb * 0.5 - 1.5) {
                g->node_burning = true;
                g->node_burn_dir_w = vec3d_norm(dv_w);
                g->node_rem_dv_mps = g->node_total_dv_mps;
                if (!v->stage_ignited) sim_world_stage_active(w);
                w->solar.warp_index = 0;
            }
        }
        snprintf(g->status_line, sizeof(g->status_line), "NODE T-%.0fS (TB %.1fS)", fmax(t_rem, 0.0), tb);
    } else {
        /* Track live orbital prograde/retrograde for long pure-tangent burns (minimizes TLI losses!) */
        if (fabs(g->node_dv_nrm_mps) < 1.0 && fabs(g->node_dv_rad_mps) < 1.0 &&
            fabs(g->node_dv_pro_mps) > 50.0 && vec3d_len(v->rel_vel_mps) > 10.0) {
            Vec3d live_pro = vec3d_norm(v->rel_vel_mps);
            g->node_burn_dir_w = (g->node_dv_pro_mps >= 0.0) ? live_pro : vec3d_scale(live_pro, -1.0);
        }
        /* Subtract true thrust acceleration applied on previous step (gravity-free dV metering!) */
        if (v->current_thrust_n > 1.0 && v->current_mass_kg > 10.0 && dt_sim > 0.0) {
            Vec3d nose_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
            double align = fmax(vec3d_dot(nose_w, g->node_burn_dir_w), 0.0);
            double dv_applied = (v->current_thrust_n / v->current_mass_kg) * dt_sim * align;
            g->node_rem_dv_mps -= dv_applied;
        }

        if (g->node_rem_dv_mps <= 0.15) {
            v->throttle = 0.0;
            g->node_rem_dv_mps = 0.0;
            g->node_burning = false;
            g->node_active = false;
            g->mode = SIM_GNC_OFF;
            snprintf(g->status_line, sizeof(g->status_line), "MANEUVER COMPLETE!");
            return;
        }

        double ang_err = gnc_steer_toward(v, g->node_burn_dir_w, false, vec3d_make(0, 0, 0), io_ctrl);
        if (v->stage_fuel_kg[v->current_stage] < 1.0 && v->current_stage + 1 < v->bp.stage_count) {
            sim_world_stage_active(w);
            v = &sim_world_active(w)->vessel;
        }
        if (ang_err < 0.25) {
            /* Predict exact throttle so final step doesn't overshoot target dV */
            int32_t s = v->current_stage;
            double max_a = (v->current_mass_kg > 10.0) ? (v->bp.stage_thrust_vac_n[s] / v->current_mass_kg) : 10.0;
            double max_step_dv = fmax(max_a * fmax(dt_sim, 0.01), 0.1);
            double thr_rem = gnc_clampd(g->node_rem_dv_mps / fmax(max_step_dv * 4.0, 12.0), 0.03, 1.0);
            v->throttle = thr_rem;
        } else {
            v->throttle = 0.0;
        }
        snprintf(g->status_line, sizeof(g->status_line), "BURN REM: %.1f M/S", g->node_rem_dv_mps);
    }
}

static void gnc_step_rendezvous(SimGncState *g, SimWorld *w, SimWorldEntity *ent, SimControlInput *io_ctrl) {
    SimVessel *v = &ent->vessel;
    const SimWorldEntity *tgt = sim_world_target_const(w);
    if (!tgt) {
        g->mode = SIM_GNC_OFF;
        g->dock_phase = SIM_DOCK_IDLE;
        v->throttle = 0.0;
        snprintf(g->status_line, sizeof(g->status_line), "NO TARGET VESSEL");
        return;
    }

    const SimVessel *tv = &tgt->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
    double standoff = (g->rdv_standoff_m >= 10.0) ? g->rdv_standoff_m : 50.0;

    Vec3d dr_w = vec3d_sub(tv->pos_m, v->pos_m);     /* vector from us to target */
    Vec3d dv_w = vec3d_sub(tv->vel_mps, v->vel_mps); /* target_vel - our_vel */
    double dist = vec3d_len(dr_w);
    double rel_spd = vec3d_len(dv_w);
    Vec3d los = (dist > 0.05) ? vec3d_scale(dr_w, 1.0 / dist) : vec3d_make(0.0, 1.0, 0.0);

    double plane_deg = 0.0;
    if (v->orbit.valid && tv->orbit.valid) {
        double d = gnc_clampd(vec3d_dot(v->orbit.h_hat, tv->orbit.h_hat), -1.0, 1.0);
        plane_deg = acos(d) / SIM_DEG2RAD;
    }
    g->dock_rel_dist_m = dist;
    g->dock_rel_speed_mps = rel_spd;
    g->dock_plane_err_deg = plane_deg;

    if (g->dock_phase == SIM_DOCK_IDLE) {
        g->dock_phase = (dist > 1800.0) ? SIM_DOCK_TRANSFER : SIM_DOCK_BRAKE_STANDOFF;
    }

    int32_t s = v->current_stage;
    double max_t = (s >= 0 && s < v->bp.stage_count && v->stage_fuel_kg[s] > 1.0)
                       ? v->bp.stage_thrust_vac_n[s] : 0.0;
    double mass = fmax(sim_vessel_total_mass(v), 50.0);
    double a_main = max_t / mass;

    /* 1. Orbital Plane / Inclination Alignment Burn */
    if (g->dock_phase == SIM_DOCK_PLANE_ALIGN) {
        if (plane_deg <= 0.35 || dist <= 1200.0 || !v->orbit.valid || !tv->orbit.valid) {
            v->throttle = 0.0;
            g->dock_phase = (dist > 1800.0) ? SIM_DOCK_TRANSFER : SIM_DOCK_BRAKE_STANDOFF;
        } else {
            Vec3d h_err = vec3d_sub(tv->orbit.h_hat, v->orbit.h_hat);
            Vec3d burn_dir = (vec3d_len(h_err) > 1.0e-5) ? vec3d_norm(h_err) : tv->orbit.h_hat;
            double ang_err = gnc_steer_toward(v, burn_dir, false, vec3d_make(0, 0, 0), io_ctrl);
            if (!v->stage_ignited && max_t > 10.0) sim_world_stage_active(w);
            if (ang_err < 0.18 && max_t > 10.0) {
                v->throttle = gnc_clampd(plane_deg / 6.0, 0.08, 1.0);
            } else {
                v->throttle = 0.0;
            }
            snprintf(g->status_line, sizeof(g->status_line), "DOCK: PLANE INC %.1f DEG", plane_deg);
            return;
        }
    }

    /* 2. Hohmann / Co-Elliptic Orbital Intercept toward 50m Standoff */
    if (g->dock_phase == SIM_DOCK_TRANSFER) {
        if (dist <= 1600.0) {
            v->throttle = 0.0;
            g->dock_phase = SIM_DOCK_BRAKE_STANDOFF;
        } else {
            /* Compute Hohmann transfer velocity correction + LOS intercept guidance */
            double r1 = fmax(vec3d_len(v->rel_pos_m), b->radius_m + 50000.0);
            double r2 = fmax(vec3d_len(tv->rel_pos_m), b->radius_m + 50000.0);
            double a_tr = 0.5 * (r1 + r2);
            double v_c1 = sqrt(b->mu_m3s2 / r1);
            double v_t1 = sqrt(fmax(b->mu_m3s2 * (2.0 / r1 - 1.0 / a_tr), 0.0));
            double dv_hoh = v_t1 - v_c1;

            /* Desired closing speed profile along line-of-sight */
            double a_safe = fmax(a_main * 0.45, 1.2);
            double v_close_des = gnc_clampd(sqrt(2.0 * a_safe * fmax(dist - standoff, 0.0)) * 0.45, 6.0, 85.0);
            Vec3d pro = (vec3d_len(v->rel_vel_mps) > 1.0) ? vec3d_norm(v->rel_vel_mps) : los;
            Vec3d v_us_rel_tgt = vec3d_scale(dv_w, -1.0);
            Vec3d v_des_rel = vec3d_add(vec3d_scale(los, v_close_des), vec3d_scale(pro, dv_hoh * 0.35));
            Vec3d dv_req = vec3d_sub(v_des_rel, v_us_rel_tgt);
            double dv_mag = vec3d_len(dv_req);

            if (dv_mag > 1.2 && max_t > 10.0) {
                Vec3d bdir = vec3d_scale(dv_req, 1.0 / dv_mag);
                double ang_err = gnc_steer_toward(v, bdir, false, vec3d_make(0, 0, 0), io_ctrl);
                if (!v->stage_ignited) sim_world_stage_active(w);
                v->throttle = (ang_err < 0.22) ? gnc_clampd(dv_mag / 28.0, 0.06, 1.0) : 0.0;
            } else {
                v->throttle = 0.0;
                gnc_steer_toward(v, los, false, vec3d_make(0, 0, 0), io_ctrl);
            }
            snprintf(g->status_line, sizeof(g->status_line), "DOCK XFER: %.1fKM V:%.0F", dist * 1e-3, rel_spd);
            return;
        }
    }

    /* 3. Relative Velocity Braking to 0.0 m/s at 50m Standoff Point */
    if (g->dock_phase == SIM_DOCK_BRAKE_STANDOFF) {
        /* Standoff point sits 50m along target's port axis (or radial/prograde approach corridor) */
        Vec3d tgt_nose = quatd_rotate_vec3(tv->att, vec3d_make(0.0, 1.0, 0.0));
        Vec3d approach_axis = (vec3d_dot(tgt_nose, dr_w) < 0.0) ? tgt_nose : vec3d_scale(los, -1.0);
        Vec3d standoff_pos_w = vec3d_add(tv->pos_m, vec3d_scale(approach_axis, standoff));
        Vec3d err_pos = vec3d_sub(standoff_pos_w, v->pos_m);
        double d_standoff = vec3d_len(err_pos);

        if (d_standoff <= 4.5 && rel_spd <= 0.28) {
            v->throttle = 0.0;
            g->dock_phase = SIM_DOCK_PORT_ALIGN;
        } else {
            double a_rcs = gnc_clampd((4.0 * ent->rcs.thruster_n) / mass, 0.04, 4.0);
            double v_app = gnc_clampd(sqrt(2.0 * (a_rcs * 0.55) * d_standoff), 0.0, 24.0);
            Vec3d dir_st = (d_standoff > 0.1) ? vec3d_scale(err_pos, 1.0 / d_standoff) : los;
            Vec3d v_us_rel = vec3d_scale(dv_w, -1.0);
            Vec3d dv_cor = vec3d_sub(vec3d_scale(dir_st, v_app), v_us_rel);
            double dv_m = vec3d_len(dv_cor);

            if (dv_m > 4.5 && max_t > 10.0) {
                /* Main engine retrograde braking burn */
                Vec3d bdir = vec3d_scale(dv_cor, 1.0 / dv_m);
                double ang_err = gnc_steer_toward(v, bdir, false, vec3d_make(0, 0, 0), io_ctrl);
                if (!v->stage_ignited) sim_world_stage_active(w);
                v->throttle = (ang_err < 0.22) ? gnc_clampd(dv_m / 25.0, 0.05, 0.85) : 0.0;
            } else {
                /* Precision 3-axis RCS station-keeping & nulling relative velocity to 0.0 m/s */
                v->throttle = 0.0;
                ent->rcs.enabled = true;
                gnc_steer_toward(v, los, false, vec3d_make(0, 0, 0), io_ctrl);
                double gain_rcs = gnc_clampd(1.6 / a_rcs, 0.8, 12.0);
                Vec3d v_err_loc = quatd_rotate_vec3(sim_quatd_conj(v->att), dv_cor);
                io_ctrl->trans_x = gnc_clampd(v_err_loc.x * gain_rcs, -1.0, 1.0);
                io_ctrl->trans_y = gnc_clampd(v_err_loc.y * gain_rcs, -1.0, 1.0);
                io_ctrl->trans_z = gnc_clampd(v_err_loc.z * gain_rcs, -1.0, 1.0);
            }
            snprintf(g->status_line, sizeof(g->status_line), "BRAKE->50M: D%.0fM V%.1FM/S", dist, rel_spd);
            return;
        }
    }

    /* 4. Docking Port Alignment at 50m Standoff */
    if (g->dock_phase == SIM_DOCK_PORT_ALIGN) {
        v->throttle = 0.0;
        ent->rcs.enabled = true;
        Vec3d tgt_nose = quatd_rotate_vec3(tv->att, vec3d_make(0.0, 1.0, 0.0));
        /* Align our nose (+Y) toward target port (or -tgt_nose if facing opposite) */
        Vec3d port_aim = (vec3d_dot(tgt_nose, los) < -0.2) ? vec3d_scale(tgt_nose, -1.0) : los;
        double ang_err = gnc_steer_toward(v, port_aim, false, vec3d_make(0, 0, 0), io_ctrl);

        /* Hold 50m standoff position while slewing attitude */
        Vec3d standoff_pos_w = vec3d_sub(tv->pos_m, vec3d_scale(port_aim, standoff));
        Vec3d err_pos = vec3d_sub(standoff_pos_w, v->pos_m);
        Vec3d v_us_rel = vec3d_scale(dv_w, -1.0);
        Vec3d dv_hold = vec3d_sub(vec3d_scale(err_pos, 0.12), v_us_rel);
        Vec3d v_err_loc = quatd_rotate_vec3(sim_quatd_conj(v->att), dv_hold);
        io_ctrl->trans_x = gnc_clampd(v_err_loc.x * 0.70, -1.0, 1.0);
        io_ctrl->trans_y = gnc_clampd(v_err_loc.y * 0.70, -1.0, 1.0);
        io_ctrl->trans_z = gnc_clampd(v_err_loc.z * 0.70, -1.0, 1.0);

        if (ang_err < 0.065 && rel_spd < 0.25) {
            g->dock_phase = SIM_DOCK_TERMINAL_RCS;
        }
        snprintf(g->status_line, sizeof(g->status_line), "PORT ALIGN: ERR %.1f DEG", ang_err / SIM_DEG2RAD);
        return;
    }

    /* 5. Terminal RCS Precision Closure (50m -> Port-to-Port Magnetic Capture) */
    if (g->dock_phase == SIM_DOCK_TERMINAL_RCS) {
        v->throttle = 0.0;
        ent->rcs.enabled = true;
        gnc_steer_toward(v, los, false, vec3d_make(0, 0, 0), io_ctrl);

        double h_us  = fmax(v->bp.stage_top_y_m[v->bp.stage_count - 1] - sim_vessel_active_bottom_y(v), 2.0);
        double h_tgt = fmax(tv->bp.stage_top_y_m[tv->bp.stage_count - 1] - sim_vessel_active_bottom_y(tv), 2.0);
        double capture_dist = 0.5 * (h_us + h_tgt) + 0.85;
        double port_gap = fmax(0.0, dist - (capture_dist - 0.85));

        if (dist <= capture_dist && rel_spd <= 0.65) {
            /* Soft magnetic docking capture at port-to-port contact! */
            v->rel_pos_m = vec3d_sub(tv->rel_pos_m, vec3d_scale(los, capture_dist - 0.25));
            v->rel_vel_mps = tv->rel_vel_mps;
            sim_vessel_refresh_telemetry(v, &w->solar);
            g->dock_phase = SIM_DOCK_CAPTURED;
            g->dock_captured = true;
            g->dock_rel_dist_m = capture_dist - 0.25;
            g->dock_rel_speed_mps = 0.0;
            ent->rcs.enabled = false;
            io_ctrl->trans_x = io_ctrl->trans_y = io_ctrl->trans_z = 0.0;
            snprintf(g->status_line, sizeof(g->status_line), "HARD DOCKED - CAPTURED!");
            fprintf(stdout, "[DOCKING] %s docked to %s (port contact at %.1fm)!\n",
                    ent->name, tgt->name, capture_dist - 0.25);
            return;
        }

        double a_rcs = gnc_clampd((4.0 * ent->rcs.thruster_n) / mass, 0.04, 4.0);
        double gain_rcs = gnc_clampd(1.8 / a_rcs, 1.0, 14.0);
        double close_spd = (port_gap > 14.0) ? 0.85 : ((port_gap > 4.0) ? 0.42 : 0.22);
        Vec3d v_us_rel = vec3d_scale(dv_w, -1.0);
        Vec3d v_des = vec3d_scale(los, close_spd);
        Vec3d dv_rcs = vec3d_sub(v_des, v_us_rel);
        Vec3d v_err_loc = quatd_rotate_vec3(sim_quatd_conj(v->att), dv_rcs);
        io_ctrl->trans_x = gnc_clampd(v_err_loc.x * gain_rcs, -1.0, 1.0);
        io_ctrl->trans_y = gnc_clampd(v_err_loc.y * gain_rcs, -1.0, 1.0);
        io_ctrl->trans_z = gnc_clampd(v_err_loc.z * gain_rcs, -1.0, 1.0);

        snprintf(g->status_line, sizeof(g->status_line), "RCS GAP: %.1fM (%.2fM/S)", port_gap, rel_spd);
        return;
    }

    /* 6. Hard Docked Station-Keeping */
    v->throttle = 0.0;
    ent->rcs.enabled = false;
    v->rel_vel_mps = tv->rel_vel_mps;
    gnc_steer_toward(v, los, false, vec3d_make(0, 0, 0), io_ctrl);
    io_ctrl->trans_x = io_ctrl->trans_y = io_ctrl->trans_z = 0.0;
    snprintf(g->status_line, sizeof(g->status_line), "HARD DOCKED - CAPTURED!");
}

static void gnc_step_attitude(SimGncState *g, const SimWorld *w, SimWorldEntity *ent, SimControlInput *io_ctrl) {
    const SimVessel *v = &ent->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];
    bool use_orb = (v->altitude_m > b->atmo_height_m * 0.75 || b->atmo_height_m < 1.0);
    Vec3d vel_ref = use_orb ? v->rel_vel_mps : v->surf_vel_mps;
    Vec3d target_dir = vec3d_make(0.0, 1.0, 0.0);
    bool ctrl_roll = false;
    Vec3d dorsal_ref = {0, 0, 0};

    switch (g->hold_mode) {
    case SIM_HOLD_MANUAL_PYR: {
        target_dir = gnc_enu_dir_from_pitch_hdg(v, &w->solar, g->att_pitch_deg, g->att_hdg_deg);
        Vec3d east, north, up;
        sim_vessel_enu_basis(v, &w->solar, &east, &north, &up);
        /* Build dorsal reference rotated by att_roll_deg around target_dir */
        Vec3d side = vec3d_norm(vec3d_cross(target_dir, up));
        if (vec3d_len(side) < 0.2) side = east;
        Vec3d base_d = vec3d_norm(vec3d_cross(side, target_dir));
        double rr = g->att_roll_deg * SIM_DEG2RAD;
        dorsal_ref = vec3d_add(vec3d_scale(base_d, cos(rr)), vec3d_scale(side, sin(rr)));
        ctrl_roll = true;
        snprintf(g->status_line, sizeof(g->status_line), "HOLD P:%.0f H:%.0f R:%.0f",
                 g->att_pitch_deg, g->att_hdg_deg, g->att_roll_deg);
        break;
    }
    case SIM_HOLD_PROGRADE:
        target_dir = (vec3d_len(vel_ref) > 0.5) ? vec3d_norm(vel_ref) : vec3d_norm(v->rel_pos_m);
        snprintf(g->status_line, sizeof(g->status_line), "HOLD: PROGRADE");
        break;
    case SIM_HOLD_RETROGRADE:
        target_dir = (vec3d_len(vel_ref) > 0.5) ? vec3d_scale(vec3d_norm(vel_ref), -1.0) : vec3d_norm(v->rel_pos_m);
        snprintf(g->status_line, sizeof(g->status_line), "HOLD: RETROGRADE");
        break;
    case SIM_HOLD_NORMAL:
        target_dir = v->orbit.valid ? v->orbit.h_hat : vec3d_make(0.0, 1.0, 0.0);
        snprintf(g->status_line, sizeof(g->status_line), "HOLD: NORMAL");
        break;
    case SIM_HOLD_ANTINORMAL:
        target_dir = v->orbit.valid ? vec3d_scale(v->orbit.h_hat, -1.0) : vec3d_make(0.0, -1.0, 0.0);
        snprintf(g->status_line, sizeof(g->status_line), "HOLD: ANTI-NORMAL");
        break;
    case SIM_HOLD_RADIAL_OUT:
        target_dir = vec3d_norm(v->rel_pos_m);
        snprintf(g->status_line, sizeof(g->status_line), "HOLD: RADIAL OUT");
        break;
    case SIM_HOLD_RADIAL_IN:
        target_dir = vec3d_scale(vec3d_norm(v->rel_pos_m), -1.0);
        snprintf(g->status_line, sizeof(g->status_line), "HOLD: RADIAL IN");
        break;
    case SIM_HOLD_TARGET:
    case SIM_HOLD_ANTITARGET: {
        const SimWorldEntity *tgt = sim_world_target_const(w);
        if (tgt) {
            target_dir = vec3d_norm(vec3d_sub(tgt->vessel.pos_m, v->pos_m));
            if (g->hold_mode == SIM_HOLD_ANTITARGET) target_dir = vec3d_scale(target_dir, -1.0);
            snprintf(g->status_line, sizeof(g->status_line),
                     g->hold_mode == SIM_HOLD_TARGET ? "HOLD: TARGET" : "HOLD: ANTI-TARGET");
        } else {
            target_dir = vec3d_norm(v->rel_pos_m);
            snprintf(g->status_line, sizeof(g->status_line), "HOLD: NO TARGET");
        }
        break;
    }
    }

    gnc_steer_toward(v, target_dir, ctrl_roll, dorsal_ref, io_ctrl);
}

static void gnc_step_landing(SimGncState *g, SimWorld *w, SimWorldEntity *ent, SimControlInput *io_ctrl) {
    SimVessel *v = &ent->vessel;
    const SimCelestialBody *b = &w->solar.bodies[v->soi_body];

    if (v->state == SIM_FLIGHT_LANDED || v->state == SIM_FLIGHT_CRASHED || v->in_water) {
        v->throttle = 0.0;
        g->land_burning = false;
        g->mode = SIM_GNC_OFF;
        snprintf(g->status_line, sizeof(g->status_line),
                 (v->state == SIM_FLIGHT_LANDED || v->in_water) ? "TOUCHDOWN CONFIRMED!" : "LANDING ABORTED");
        return;
    }
    if (sim_vessel_has_legs(v) && !v->gear_deployed && v->altitude_m < 140.0) {
        v->gear_deployed = true;
    }
    if (v->ground_contact_count > 0 && v->surf_speed_mps < 2.5) {
        v->throttle = 0.0;
        snprintf(g->status_line, sizeof(g->status_line), "SETTLING ON SURFACE...");
        return;
    }

    Vec3d up = vec3d_norm(v->rel_pos_m);
    double spd_srf = vec3d_len(v->surf_vel_mps);
    /* Above 12 m/s steer surface retrograde; near touchdown stand upright to avoid flipping */
    Vec3d steer_dir = (spd_srf > 4.0 && v->altitude_m > 12.0 && v->vert_speed_mps < -1.0)
                          ? vec3d_scale(v->surf_vel_mps, -1.0 / spd_srf)
                          : up;
    double ang_err = gnc_steer_toward(v, steer_dir, false, vec3d_make(0, 0, 0), io_ctrl);

    int32_t s = v->current_stage;
    double p_f = gnc_clampd(v->atmo_pressure_atm, 0.0, 1.0);
    double max_t = v->bp.stage_thrust_vac_n[s] * (1.0 - p_f) + v->bp.stage_thrust_sl_n[s] * p_f;
    double mass  = fmax(sim_vessel_total_mass(v), 50.0);
    double r_cur = fmax(vec3d_len(v->rel_pos_m), b->radius_m);
    double g_loc = b->mu_m3s2 / (r_cur * r_cur);
    double a_max = max_t / mass;
    double a_net = fmax(a_max - g_loc, 0.5);

    double v_down = fmax(-v->vert_speed_mps, 0.0);
    double v_td = fmax(g->land_touchdown_mps, 0.5);
    double stop_dist = (spd_srf * spd_srf) / (2.0 * a_net) * 1.18 + 8.0;
    g->land_stop_dist_m = stop_dist;

    if (!g->land_burning && v->vert_speed_mps < -1.0 && v->altitude_m <= stop_dist) {
        g->land_burning = true;
        if (!v->stage_ignited) sim_world_stage_active(w);
        w->solar.warp_index = 0;
    }

    if (g->land_burning) {
        if (ang_err > 0.65 && v->altitude_m > 40.0) {
            v->throttle = 0.0;
        } else if (v->altitude_m < 35.0) {
            /* Final constant-velocity terminal descent controller */
            double target_vd = gnc_clampd(v->altitude_m * 0.25, v_td, 14.0);
            double a_cmd = g_loc + (v_down - target_vd) * 1.6;
            v->throttle = gnc_clampd(a_cmd / fmax(a_max, 0.1), 0.0, 1.0);
        } else {
            double h_safe = fmax(v->altitude_m - 8.0, 1.0);
            double a_req = (spd_srf * spd_srf) / (2.0 * h_safe) + g_loc;
            v->throttle = gnc_clampd((a_req / fmax(a_max, 0.1)) * 1.05, 0.0, 1.0);
        }
        snprintf(g->status_line, sizeof(g->status_line), "LAND BURN ALT %.0fM", v->altitude_m);
    } else {
        v->throttle = 0.0;
        snprintf(g->status_line, sizeof(g->status_line), "SUICIDE H:%.0f / %.0fM", v->altitude_m, stop_dist);
    }
}

void sim_gnc_step(SimGncState *g, SimWorld *w, double dt_real_s, SimControlInput *io_ctrl) {
    if (!g || !w || !io_ctrl) return;

    sim_gnc_recompute_solutions(g, w);

    if (g->mode == SIM_GNC_OFF || w->solar.paused) return;
    SimWorldEntity *ent = sim_world_active(w);
    if (!ent) {
        sim_gnc_abort(g);
        return;
    }
    double dt_sim = dt_real_s * SIM_WARP_TABLE[w->solar.warp_index];

    switch (g->mode) {
    case SIM_GNC_ASCENT:     gnc_step_ascent(g, w, ent, io_ctrl);             break;
    case SIM_GNC_MANEUVER:   gnc_step_maneuver(g, w, ent, dt_sim, io_ctrl);   break;
    case SIM_GNC_RENDEZVOUS: gnc_step_rendezvous(g, w, ent, io_ctrl); break;
    case SIM_GNC_ATTITUDE:   gnc_step_attitude(g, w, ent, io_ctrl);   break;
    case SIM_GNC_LANDING:    gnc_step_landing(g, w, ent, io_ctrl);    break;
    default: break;
    }
}

/* ============================================================================
 * Keyboard Numeric Editing & Mouse Click Handling
 * ============================================================================ */

bool sim_gnc_handle_char(SimGncState *g, const SimWorld *w, char ch) {
    if (!sim_gnc_is_typing(g)) return false;

    if (ch == '\r' || ch == '\n') {
        gnc_commit_edit(g, w);
        return true;
    }
    if (ch == 27) { /* ESC cancels edit */
        g->focused_field = SIM_GNC_FIELD_NONE;
        g->edit_len = 0;
        g->edit_buf[0] = '\0';
        return true;
    }
    if (ch == '\b' || ch == 127) {
        if (g->edit_len > 0) {
            g->edit_len--;
            g->edit_buf[g->edit_len] = '\0';
        }
        return true;
    }
    if ((ch >= '0' && ch <= '9') || ch == '.' || ch == '-') {
        if (g->edit_len + 1 < SIM_GNC_EDIT_BUF_MAX) {
            if (ch == '-' && g->edit_len > 0) return true;
            if (ch == '.' && strchr(g->edit_buf, '.') != NULL) return true;
            g->edit_buf[g->edit_len++] = ch;
            g->edit_buf[g->edit_len] = '\0';
        }
        return true;
    }
    return false;
}

static bool gnc_hit_field_row(SimGncState *g, const SimWorld *w,
                              SimGncFieldId fid, float x, float y, float pw,
                              float mx, float my) {
    if (my < y || my > y + 20.0f) return false;
    float minus_x = x + pw - 134.0f;
    float box_x   = x + pw - 110.0f;
    float plus_x  = x + pw - 30.0f;

    double step, lo, hi;
    double *ptr = gnc_field_ptr(g, fid, w, &step, &lo, &hi);
    if (!ptr) return false;

    if (mx >= minus_x && mx < box_x - 2.0f) {
        gnc_commit_edit(g, w);
        *ptr = gnc_clampd(*ptr - step, lo, hi);
        if (fid >= SIM_GNC_F_MAN_PRO_MPS && fid <= SIM_GNC_F_MAN_DT_S) g->node_active = true;
        sim_gnc_recompute_solutions(g, w);
        return true;
    }
    if (mx >= plus_x && mx <= x + pw - 6.0f) {
        gnc_commit_edit(g, w);
        *ptr = gnc_clampd(*ptr + step, lo, hi);
        if (fid >= SIM_GNC_F_MAN_PRO_MPS && fid <= SIM_GNC_F_MAN_DT_S) g->node_active = true;
        sim_gnc_recompute_solutions(g, w);
        return true;
    }
    if (mx >= box_x && mx < plus_x) {
        gnc_begin_edit(g, fid, w);
        return true;
    }
    return false;
}

bool sim_gnc_handle_click(SimGncState *g, SimWorld *w, float mx, float my,
                          float win_w, float win_h) {
    (void)win_w;
    if (!g || !g->open) return false;

    float px, py, pw, ph;
    gnc_panel_rect(win_h, &px, &py, &pw, &ph);
    if (mx < px || mx > px + pw || my < py || my > py + ph) {
        if (g->focused_field != SIM_GNC_FIELD_NONE) gnc_commit_edit(g, w);
        return false;
    }

    /* Close [X] button in title bar */
    if (my >= py && my <= py + 24.0f && mx >= px + pw - 26.0f) {
        sim_gnc_toggle(g);
        return true;
    }

    /* Tab bar (4 equal tabs at py + 26 .. py + 48) */
    if (my >= py + 26.0f && my <= py + 48.0f) {
        gnc_commit_edit(g, w);
        int t = (int)((mx - (px + 6.0f)) / ((pw - 12.0f) * 0.25f));
        if (t >= 0 && t < 4) g->active_tab = (SimGncTab)t;
        return true;
    }

    float cy = py + 56.0f;
    const SimWorldEntity *act = sim_world_active_const(w);

    if (g->active_tab == SIM_GNC_TAB_ASCENT) {
        const SimGncFieldId fids[5] = {
            SIM_GNC_F_ASC_AP_KM, SIM_GNC_F_ASC_AZIMUTH, SIM_GNC_F_ASC_TURN_START_KM,
            SIM_GNC_F_ASC_TURN_END_KM, SIM_GNC_F_ASC_MAX_Q_KPA
        };
        for (int i = 0; i < 5; ++i) {
            if (gnc_hit_field_row(g, w, fids[i], px, cy + (float)i * 23.0f, pw, mx, my)) return true;
        }
        /* Checkboxes row */
        float cb_y = cy + 120.0f;
        if (my >= cb_y && my <= cb_y + 20.0f) {
            gnc_commit_edit(g, w);
            if (mx < px + pw * 0.5f) g->asc_auto_stage = !g->asc_auto_stage;
            else                     g->asc_auto_circ  = !g->asc_auto_circ;
            return true;
        }
        /* ENGAGE / ABORT buttons */
        float btn_y = py + ph - 52.0f;
        if (my >= btn_y && my <= btn_y + 24.0f) {
            gnc_commit_edit(g, w);
            if (mx < px + pw * 0.55f) {
                g->mode = SIM_GNC_ASCENT;
                g->asc_phase = SIM_ASC_VERTICAL;
            } else {
                sim_gnc_abort(g);
            }
            return true;
        }
    } else if (g->active_tab == SIM_GNC_TAB_MANEUVER) {
        const SimGncFieldId fids[4] = {
            SIM_GNC_F_MAN_PRO_MPS, SIM_GNC_F_MAN_NRM_MPS,
            SIM_GNC_F_MAN_RAD_MPS, SIM_GNC_F_MAN_DT_S
        };
        for (int i = 0; i < 4; ++i) {
            if (gnc_hit_field_row(g, w, fids[i], px, cy + (float)i * 23.0f, pw, mx, my)) return true;
        }
        /* Quick buttons: [ AT AP ] [ AT PE ] [ CLEAR ] */
        float qy = cy + 96.0f;
        if (my >= qy && my <= qy + 22.0f) {
            gnc_commit_edit(g, w);
            double third = (pw - 16.0f) / 3.0f;
            if (mx < px + 8.0f + third && act) {
                g->node_ut_s = w->solar.sim_time_s + gnc_time_to_apsis(&act->vessel.orbit, true);
                g->node_active = true;
            } else if (mx < px + 8.0f + third * 2.0f && act) {
                g->node_ut_s = w->solar.sim_time_s + gnc_time_to_apsis(&act->vessel.orbit, false);
                g->node_active = true;
            } else {
                g->node_dv_pro_mps = g->node_dv_nrm_mps = g->node_dv_rad_mps = 0.0;
                g->node_active = false;
                g->node_burning = false;
                if (g->mode == SIM_GNC_MANEUVER) g->mode = SIM_GNC_OFF;
            }
            sim_gnc_recompute_solutions(g, w);
            return true;
        }
        /* EXEC NODE / ABORT */
        float btn_y = py + ph - 52.0f;
        if (my >= btn_y && my <= btn_y + 24.0f) {
            gnc_commit_edit(g, w);
            if (mx < px + pw * 0.55f) {
                g->node_active = true;
                g->node_burning = false;
                g->mode = SIM_GNC_MANEUVER;
                sim_gnc_recompute_solutions(g, w);
            } else {
                sim_gnc_abort(g);
            }
            return true;
        }
    } else if (g->active_tab == SIM_GNC_TAB_TRANSFER) {
        /* Target body cycle [ < ] [ > ] */
        if (my >= cy && my <= cy + 22.0f) {
            if (mx >= px + pw - 96.0f && mx < px + pw - 52.0f) {
                g->transfer_target_body = (g->transfer_target_body + SIM_BODY_COUNT - 1) % SIM_BODY_COUNT;
                sim_gnc_recompute_solutions(g, w);
                return true;
            }
            if (mx >= px + pw - 50.0f) {
                g->transfer_target_body = (g->transfer_target_body + 1) % SIM_BODY_COUNT;
                sim_gnc_recompute_solutions(g, w);
                return true;
            }
        }
        /* [ PLAN 3D TRANSFER ] button: populates all 3 axes (Pro + Nrm + Rad) & exact T-node! */
        if (my >= cy + 80.0f && my <= cy + 106.0f && g->xfer_valid) {
            sim_gnc_plan_3d_transfer(g, w);
            return true;
        }
        /* [ ENGAGE DOCK/RDV ] / [ ABORT ] */
        float btn_y = py + ph - 52.0f;
        if (my >= btn_y && my <= btn_y + 24.0f) {
            if (mx < px + pw * 0.58f) {
                sim_gnc_dock_target(g, w);
            } else {
                sim_gnc_abort(g);
            }
            return true;
        }
    } else if (g->active_tab == SIM_GNC_TAB_ATTITUDE) {
        /* 2 rows of 4 vector hold buttons */
        for (int r = 0; r < 2; ++r) {
            float ry = cy + (float)r * 22.0f;
            if (my >= ry && my <= ry + 20.0f) {
                int col = (int)((mx - (px + 8.0f)) / ((pw - 16.0f) * 0.25f));
                if (col >= 0 && col < 4) {
                    static const SimGncHoldMode hm[8] = {
                        SIM_HOLD_MANUAL_PYR, SIM_HOLD_PROGRADE, SIM_HOLD_RETROGRADE, SIM_HOLD_NORMAL,
                        SIM_HOLD_ANTINORMAL, SIM_HOLD_RADIAL_OUT, SIM_HOLD_RADIAL_IN, SIM_HOLD_TARGET
                    };
                    g->hold_mode = hm[r * 4 + col];
                    g->mode = SIM_GNC_ATTITUDE;
                    return true;
                }
            }
        }
        const SimGncFieldId fids[4] = {
            SIM_GNC_F_ATT_PITCH_DEG, SIM_GNC_F_ATT_HDG_DEG,
            SIM_GNC_F_ATT_ROLL_DEG, SIM_GNC_F_LAND_SPEED_MPS
        };
        for (int i = 0; i < 4; ++i) {
            if (gnc_hit_field_row(g, w, fids[i], px, cy + 48.0f + (float)i * 23.0f, pw, mx, my)) return true;
        }
        /* [ HOLD ATT ] [ SUICIDE BURN ] [ ABORT ] */
        float btn_y = py + ph - 52.0f;
        if (my >= btn_y && my <= btn_y + 24.0f) {
            gnc_commit_edit(g, w);
            double third = (pw - 16.0f) / 3.0f;
            if (mx < px + 8.0f + third) {
                g->mode = SIM_GNC_ATTITUDE;
            } else if (mx < px + 8.0f + third * 2.0f) {
                g->mode = SIM_GNC_LANDING;
                g->land_burning = false;
            } else {
                sim_gnc_abort(g);
            }
            return true;
        }
    }

    return true; /* Consume any click inside GNC window */
}

/* ============================================================================
 * Predicted Post-Maneuver Orbit Preview Line (LINE_LIST for MAP Mode)
 * ============================================================================ */

uint32_t sim_gnc_fill_preview_lines(const SimGncState *g, const SimWorld *w,
                                    Vec3d cam_pos_m, double render_scale,
                                    SimVertex *out_verts, uint32_t max_verts) {
    if (!g || !w || !g->node_active || !g->preview_orbit.valid || max_verts < 4) return 0;
    const SimOrbitFull *o = &g->preview_orbit;
    const SimCelestialBody *b = &w->solar.bodies[g->preview_soi_body];
    double p_semi = o->is_hyperbolic
                        ? (fabs(o->a_m) * (o->ecc * o->ecc - 1.0))
                        : (o->a_m * (1.0 - o->ecc * o->ecc));
    if (p_semi < 100.0) return 0;

    int segs = 96;
    if ((uint32_t)(segs * 2) > max_verts) segs = (int)(max_verts / 2);
    double nu_min = o->is_hyperbolic ? (-acos(-1.0 / o->ecc) * 0.78) : 0.0;
    double nu_max = o->is_hyperbolic ? ( acos(-1.0 / o->ecc) * 0.78) : (2.0 * SIM_PI);

    uint32_t vc = 0;
    for (int i = 0; i < segs; ++i) {
        /* Dashed amber preview pattern (skip every 3rd segment) */
        if ((i % 3) == 2) continue;
        double n0 = nu_min + (nu_max - nu_min) * ((double)i / (double)segs);
        double n1 = nu_min + (nu_max - nu_min) * ((double)(i + 1) / (double)segs);
        double r0 = p_semi / fmax(1.0 + o->ecc * cos(n0), 0.05);
        double r1 = p_semi / fmax(1.0 + o->ecc * cos(n1), 0.05);

        Vec3d p0 = vec3d_add(b->pos_m,
                   vec3d_add(vec3d_scale(o->p_hat, r0 * cos(n0)),
                             vec3d_scale(o->q_hat, r0 * sin(n0))));
        Vec3d p1 = vec3d_add(b->pos_m,
                   vec3d_add(vec3d_scale(o->p_hat, r1 * cos(n1)),
                             vec3d_scale(o->q_hat, r1 * sin(n1))));
        Vec3d s0 = vec3d_scale(vec3d_sub(p0, cam_pos_m), render_scale);
        Vec3d s1 = vec3d_scale(vec3d_sub(p1, cam_pos_m), render_scale);

        SimVertex *va = &out_verts[vc++];
        va->pos[0] = (float)s0.x; va->pos[1] = (float)s0.y; va->pos[2] = (float)s0.z;
        va->normal[0] = 0.0f; va->normal[1] = 1.0f; va->normal[2] = 0.0f;
        va->color[0] = 1.00f; va->color[1] = 0.74f; va->color[2] = 0.16f;

        SimVertex *vb = &out_verts[vc++];
        vb->pos[0] = (float)s1.x; vb->pos[1] = (float)s1.y; vb->pos[2] = (float)s1.z;
        vb->normal[0] = 0.0f; vb->normal[1] = 1.0f; vb->normal[2] = 0.0f;
        vb->color[0] = 1.00f; vb->color[1] = 0.74f; vb->color[2] = 0.16f;
    }
    return vc;
}

/* ============================================================================
 * Interactive GNC Terminal Rendering into Single-Batch GPU HUD
 * ============================================================================ */

static void gnc_draw_field_row(const SimGncState *g, const SimWorld *w, SimHudGpuBatch *b,
                               SimGncFieldId fid, const char *label, double value,
                               float x, float y, float pw) {
    (void)w;
    bool focused = (g->focused_field == fid);
    float minus_x = x + pw - 134.0f;
    float box_x   = x + pw - 110.0f;
    float plus_x  = x + pw - 30.0f;

    sim_hud_gpu_text(b, x + 10.0f, y + 4.0f, 11.5f, 0.78f, 0.88f, 0.96f, 1.0f, label);

    /* [-] stepper */
    sim_hud_gpu_rect(b, minus_x, y + 1.0f, 22.0f, 18.0f, 0.10f, 0.17f, 0.26f, 0.95f);
    sim_hud_gpu_text(b, minus_x + 6.0f, y + 3.5f, 12.0f, 0.92f, 0.96f, 1.00f, 1.0f, "-");

    /* Editable numeric box */
    sim_hud_gpu_rect(b, box_x, y + 1.0f, 78.0f, 18.0f,
                     focused ? 0.28f : 0.07f, focused ? 0.22f : 0.11f, focused ? 0.08f : 0.16f, 0.96f);
    char vbuf[28];
    if (focused) {
        snprintf(vbuf, sizeof(vbuf), "%s_", g->edit_buf);
    } else {
        snprintf(vbuf, sizeof(vbuf), "%.1f", value);
    }
    sim_hud_gpu_text(b, box_x + 5.0f, y + 4.0f, 11.5f,
                     focused ? 1.00f : 0.92f, focused ? 0.88f : 0.96f, focused ? 0.35f : 1.00f, 1.0f, vbuf);

    /* [+] stepper */
    sim_hud_gpu_rect(b, plus_x, y + 1.0f, 22.0f, 18.0f, 0.10f, 0.17f, 0.26f, 0.95f);
    sim_hud_gpu_text(b, plus_x + 6.0f, y + 3.5f, 12.0f, 0.92f, 0.96f, 1.00f, 1.0f, "+");
}

void sim_gnc_append_hud(const SimGncState *g, const SimWorld *w,
                        SimHudGpuBatch *batch, float win_w, float win_h) {
    (void)win_w;
    if (!g || !w || !batch || !g->open) return;

    float px, py, pw, ph;
    gnc_panel_rect(win_h, &px, &py, &pw, &ph);

    bool active_ap = (g->mode != SIM_GNC_OFF);
    sim_hud_gpu_panel(batch, px, py, pw, ph,
                      active_ap ? 0.28f : 0.22f, active_ap ? 0.94f : 0.72f, active_ap ? 0.52f : 0.98f);

    /* Title bar + Close button */
    sim_hud_gpu_text(batch, px + 10.0f, py + 7.0f, 13.0f, 0.95f, 0.98f, 1.00f, 1.0f,
                     SIM_TR("GNC FLIGHT COMPUTER [K]", "БЦВМ АВТОПИЛОТ [K]"));
    sim_hud_gpu_rect(batch, px + pw - 24.0f, py + 4.0f, 18.0f, 18.0f, 0.45f, 0.12f, 0.14f, 0.92f);
    sim_hud_gpu_text(batch, px + pw - 20.0f, py + 6.5f, 12.0f, 1.00f, 0.88f, 0.88f, 1.0f, "X");

    /* 4 Tabs */
    const char *tabs_en[4] = { "ASCENT", "MANV", "XFER", "ATT/LND" };
    const char *tabs_ru[4] = { "ВЫВОД",  "МАНЕВР", "ПЕРЕЛЕТ", "ОРИЕНТ" };
    const char **tabs = sim_lang_is_ru() ? tabs_ru : tabs_en;
    float tw = (pw - 12.0f) * 0.25f;
    for (int i = 0; i < 4; ++i) {
        bool sel = ((int)g->active_tab == i);
        float tx = px + 6.0f + (float)i * tw;
        sim_hud_gpu_rect(batch, tx, py + 26.0f, tw - 2.0f, 20.0f,
                         sel ? 0.18f : 0.07f, sel ? 0.42f : 0.11f, sel ? 0.62f : 0.17f, 0.95f);
        sim_hud_gpu_text(batch, tx + 6.0f, py + 30.5f, 11.0f,
                         sel ? 1.00f : 0.72f, sel ? 1.00f : 0.82f, 1.00f, 1.0f, tabs[i]);
    }

    float cy = py + 56.0f;
    float btn_y = py + ph - 52.0f;
    char buf[72];

    if (g->active_tab == SIM_GNC_TAB_ASCENT) {
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ASC_AP_KM,         SIM_TR("TARGET AP (KM)", "АПОГЕЙ (КМ)"),  g->asc_target_ap_km,  px, cy + 0.0f,  pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ASC_AZIMUTH,       SIM_TR("AZIMUTH (DEG)",  "АЗИМУТ (ГРАД)"),g->asc_azimuth_deg,   px, cy + 23.0f, pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ASC_TURN_START_KM, SIM_TR("TURN ST (KM)",   "НАЧ ПОВ (КМ)"), g->asc_turn_start_km, px, cy + 46.0f, pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ASC_TURN_END_KM,   SIM_TR("TURN END (KM)",  "КОН ПОВ (КМ)"), g->asc_turn_end_km,   px, cy + 69.0f, pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ASC_MAX_Q_KPA,     SIM_TR("MAX-Q (KPA)",    "МАКС-Q (КПА)"), g->asc_max_q_kpa,     px, cy + 92.0f, pw);

        float cby = cy + 120.0f;
        sim_hud_gpu_text(batch, px + 10.0f, cby + 3.0f, 11.0f,
                         g->asc_auto_stage ? 0.36f : 0.70f, g->asc_auto_stage ? 0.96f : 0.74f, 0.56f, 1.0f,
                         g->asc_auto_stage ? SIM_TR("[X] AUTO-STAGE", "[X] АВТО-СТУП") : SIM_TR("[ ] AUTO-STAGE", "[ ] АВТО-СТУП"));
        sim_hud_gpu_text(batch, px + pw * 0.52f, cby + 3.0f, 11.0f,
                         g->asc_auto_circ ? 0.36f : 0.70f, g->asc_auto_circ ? 0.96f : 0.74f, 0.56f, 1.0f,
                         g->asc_auto_circ ? SIM_TR("[X] AUTO-CIRC", "[X] КРУГОВАЯ") : SIM_TR("[ ] AUTO-CIRC", "[ ] КРУГОВАЯ"));

        sim_hud_gpu_rect(batch, px + 8.0f, btn_y, pw * 0.52f, 24.0f, 0.12f, 0.46f, 0.28f, 0.95f);
        sim_hud_gpu_text(batch, px + 24.0f, btn_y + 6.0f, 12.0f, 0.92f, 1.00f, 0.94f, 1.0f,
                         SIM_TR("ENGAGE ASCENT", "ПУСК НА ОРБИТУ"));
        sim_hud_gpu_rect(batch, px + pw * 0.58f, btn_y, pw * 0.39f, 24.0f, 0.48f, 0.14f, 0.16f, 0.95f);
        sim_hud_gpu_text(batch, px + pw * 0.66f, btn_y + 6.0f, 12.0f, 1.00f, 0.90f, 0.90f, 1.0f,
                         SIM_TR("ABORT", "ОТМЕНА"));
    } else if (g->active_tab == SIM_GNC_TAB_MANEUVER) {
        double dt_node = fmax(g->node_ut_s - w->solar.sim_time_s, 0.0);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_MAN_PRO_MPS, SIM_TR("PROGRADE (M/S)", "ПО КУРСУ (М/С)"), g->node_dv_pro_mps, px, cy + 0.0f,  pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_MAN_NRM_MPS, SIM_TR("NORMAL (M/S)",   "НОРМАЛЬ (М/С)"),  g->node_dv_nrm_mps, px, cy + 23.0f, pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_MAN_RAD_MPS, SIM_TR("RADIAL (M/S)",   "РАДИАЛ (М/С)"),   g->node_dv_rad_mps, px, cy + 46.0f, pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_MAN_DT_S,    SIM_TR("T-NODE (SEC)",   "ДО УЗЛА (СЕК)"),  dt_node,            px, cy + 69.0f, pw);

        float qy = cy + 96.0f;
        float third = (pw - 16.0f) / 3.0f;
        const char *ql_en[3] = { "AT AP", "AT PE", "CLEAR" };
        const char *ql_ru[3] = { "В АП",  "В ПЕ",  "СБРОС" };
        const char **ql = sim_lang_is_ru() ? ql_ru : ql_en;
        for (int i = 0; i < 3; ++i) {
            float bx = px + 8.0f + (float)i * third;
            sim_hud_gpu_rect(batch, bx, qy, third - 4.0f, 20.0f, 0.12f, 0.22f, 0.34f, 0.95f);
            sim_hud_gpu_text(batch, bx + 18.0f, qy + 4.5f, 11.0f, 0.88f, 0.96f, 1.00f, 1.0f, ql[i]);
        }

        snprintf(buf, sizeof(buf), "ΔV:%.1f %s | %s:%.1f С", g->node_total_dv_mps,
                 SIM_TR("M/S", "М/С"), SIM_TR("BURN", "ИМП"), g->node_burn_time_s);
        sim_hud_gpu_text(batch, px + 10.0f, cy + 126.0f, 11.5f, 0.98f, 0.84f, 0.36f, 1.0f, buf);

        if (g->preview_orbit.valid) {
            double rad = w->solar.bodies[g->preview_soi_body].radius_m;
            if (!g->preview_orbit.is_hyperbolic) {
                snprintf(buf, sizeof(buf), "%s:%.0f %s  %s:%.0f %s",
                         SIM_TR("NEW AP", "НОВ АП"), (g->preview_orbit.ap_m - rad) * 1.0e-3, SIM_TR("KM", "КМ"),
                         SIM_TR("PE", "ПЕ"),         (g->preview_orbit.pe_m - rad) * 1.0e-3, SIM_TR("KM", "КМ"));
            } else {
                snprintf(buf, sizeof(buf), "%s  %s:%.0f %s (e=%.2f)",
                         SIM_TR("ESC", "ОТЛЕТ"),
                         SIM_TR("PE", "ПЕ"), (g->preview_orbit.pe_m - rad) * 1.0e-3, SIM_TR("KM", "КМ"),
                         g->preview_orbit.ecc);
            }
            sim_hud_gpu_text(batch, px + 10.0f, cy + 144.0f, 11.0f, 0.62f, 0.92f, 1.00f, 1.0f, buf);
        }

        sim_hud_gpu_rect(batch, px + 8.0f, btn_y, pw * 0.52f, 24.0f, 0.16f, 0.44f, 0.66f, 0.95f);
        sim_hud_gpu_text(batch, px + 26.0f, btn_y + 6.0f, 12.0f, 0.95f, 1.00f, 1.00f, 1.0f,
                         SIM_TR("EXEC NODE", "ВЫПОЛНИТЬ"));
        sim_hud_gpu_rect(batch, px + pw * 0.58f, btn_y, pw * 0.39f, 24.0f, 0.48f, 0.14f, 0.16f, 0.95f);
        sim_hud_gpu_text(batch, px + pw * 0.66f, btn_y + 6.0f, 12.0f, 1.00f, 0.90f, 0.90f, 1.0f,
                         SIM_TR("ABORT", "ОТМЕНА"));
    } else if (g->active_tab == SIM_GNC_TAB_TRANSFER) {
        const char *bname = (g->transfer_target_body >= 0 && g->transfer_target_body < SIM_BODY_COUNT)
                                ? w->solar.bodies[g->transfer_target_body].name
                                : "---";
        snprintf(buf, sizeof(buf), "%s: %s", SIM_TR("BODY", "ЦЕЛЬ"), bname);
        sim_hud_gpu_text(batch, px + 10.0f, cy + 4.0f, 12.5f, 0.92f, 0.97f, 1.00f, 1.0f, buf);
        sim_hud_gpu_rect(batch, px + pw - 96.0f, cy, 42.0f, 20.0f, 0.12f, 0.22f, 0.34f, 0.95f);
        sim_hud_gpu_text(batch, px + pw - 82.0f, cy + 4.0f, 12.0f, 0.94f, 0.98f, 1.00f, 1.0f, "<");
        sim_hud_gpu_rect(batch, px + pw - 50.0f, cy, 42.0f, 20.0f, 0.12f, 0.22f, 0.34f, 0.95f);
        sim_hud_gpu_text(batch, px + pw - 36.0f, cy + 4.0f, 12.0f, 0.94f, 0.98f, 1.00f, 1.0f, ">");

        if (g->xfer_valid) {
            snprintf(buf, sizeof(buf), "3D ΔV:%.0f %s | T+%.0f%s",
                     g->xfer_dv_mps, SIM_TR("M/S", "М/С"), g->xfer_node_dt_s, SIM_TR("S", "С"));
            sim_hud_gpu_text(batch, px + 10.0f, cy + 24.0f, 11.2f, 0.56f, 0.94f, 1.00f, 1.0f, buf);
            snprintf(buf, sizeof(buf), "%s:%+.0f %s:%+.0f %s:%+.0f",
                     SIM_TR("P", "П"), g->xfer_dv_pro_mps,
                     SIM_TR("N", "Н"), g->xfer_dv_nrm_mps,
                     SIM_TR("R", "Р"), g->xfer_dv_rad_mps);
            sim_hud_gpu_text(batch, px + 10.0f, cy + 42.0f, 10.8f, 0.98f, 0.86f, 0.42f, 1.0f, buf);
            snprintf(buf, sizeof(buf), "%s:%.1f %s  %s:%.0f/%.0f",
                     SIM_TR("TOF", "ПОЛЕТ"), g->xfer_time_s / 3600.0, SIM_TR("HR", "Ч"),
                     SIM_TR("PHASE", "ФАЗА"), g->xfer_phase_cur_deg, g->xfer_phase_req_deg);
            sim_hud_gpu_text(batch, px + 10.0f, cy + 60.0f, 10.8f, 0.84f, 0.92f, 0.98f, 1.0f, buf);
            sim_hud_gpu_rect(batch, px + 8.0f, cy + 82.0f, pw - 16.0f, 22.0f, 0.18f, 0.42f, 0.62f, 0.95f);
            sim_hud_gpu_text(batch, px + 54.0f, cy + 87.0f, 11.5f, 0.96f, 0.98f, 1.00f, 1.0f,
                             SIM_TR("PLAN 3D TRANSFER", "ПОСТРОИТЬ 3D УЗЕЛ"));
        } else {
            sim_hud_gpu_text(batch, px + 10.0f, cy + 32.0f, 11.5f, 0.72f, 0.76f, 0.84f, 1.0f,
                             SIM_TR("SELECT SIBLING OR MOON", "ВЫБЕРИТЕ ЛУНУ ИЛИ ПЛАНЕТУ"));
        }

        const SimWorldEntity *tgt = sim_world_target_const(w);
        const SimWorldEntity *act = sim_world_active_const(w);
        if (tgt && act) {
            double d = vec3d_len(vec3d_sub(tgt->vessel.pos_m, act->vessel.pos_m));
            snprintf(buf, sizeof(buf), "%s: %.14s (%.0f%s)", SIM_TR("TGT", "ЦЕЛЬ"), tgt->name, d, SIM_TR("M", "М"));
        } else {
            snprintf(buf, sizeof(buf), "%s", SIM_TR("TGT VESSEL: NONE", "ЦЕЛЕВОЙ КОРАБЛЬ: НЕТ"));
        }
        sim_hud_gpu_text(batch, px + 10.0f, cy + 124.0f, 11.5f, 1.00f, 0.70f, 0.86f, 1.0f, buf);

        sim_hud_gpu_rect(batch, px + 8.0f, btn_y, pw * 0.56f, 24.0f, 0.14f, 0.44f, 0.34f, 0.95f);
        sim_hud_gpu_text(batch, px + 22.0f, btn_y + 6.0f, 11.5f, 0.94f, 1.00f, 0.96f, 1.0f,
                         SIM_TR("ENGAGE DOCK/RDV", "СБЛИЖЕНИЕ/СТЫК"));
        sim_hud_gpu_rect(batch, px + pw * 0.62f, btn_y, pw * 0.35f, 24.0f, 0.48f, 0.14f, 0.16f, 0.95f);
        sim_hud_gpu_text(batch, px + pw * 0.68f, btn_y + 6.0f, 12.0f, 1.00f, 0.90f, 0.90f, 1.0f,
                         SIM_TR("ABORT", "ОТМЕНА"));
    } else {
        const char *hl_en[8] = { "PYR", "PRO", "RET", "NRM", "ANM", "RD+", "RD-", "TGT" };
        const char *hl_ru[8] = { "УГЛ", "ПРО", "РЕТ", "НРМ", "АНМ", "РД+", "РД-", "ЦЕЛ" };
        const char **hl = sim_lang_is_ru() ? hl_ru : hl_en;
        static const SimGncHoldMode hm[8] = {
            SIM_HOLD_MANUAL_PYR, SIM_HOLD_PROGRADE, SIM_HOLD_RETROGRADE, SIM_HOLD_NORMAL,
            SIM_HOLD_ANTINORMAL, SIM_HOLD_RADIAL_OUT, SIM_HOLD_RADIAL_IN, SIM_HOLD_TARGET
        };
        float qw = (pw - 16.0f) * 0.25f;
        for (int i = 0; i < 8; ++i) {
            float bx = px + 8.0f + (float)(i % 4) * qw;
            float by = cy + (float)(i / 4) * 22.0f;
            bool sel = (g->hold_mode == hm[i] && g->mode == SIM_GNC_ATTITUDE);
            sim_hud_gpu_rect(batch, bx, by, qw - 3.0f, 19.0f,
                             sel ? 0.22f : 0.09f, sel ? 0.52f : 0.14f, sel ? 0.38f : 0.22f, 0.95f);
            sim_hud_gpu_text(batch, bx + 16.0f, by + 4.0f, 11.0f, 0.92f, 0.98f, 1.00f, 1.0f, hl[i]);
        }

        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ATT_PITCH_DEG,  SIM_TR("PITCH (DEG)",   "ТАНГАЖ (ГРАД)"), g->att_pitch_deg,      px, cy + 48.0f,  pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ATT_HDG_DEG,    SIM_TR("HEADING (DEG)", "КУРС (ГРАД)"),   g->att_hdg_deg,        px, cy + 71.0f,  pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_ATT_ROLL_DEG,   SIM_TR("ROLL (DEG)",    "КРЕН (ГРАД)"),   g->att_roll_deg,       px, cy + 94.0f,  pw);
        gnc_draw_field_row(g, w, batch, SIM_GNC_F_LAND_SPEED_MPS, SIM_TR("TOUCHDOWN M/S", "ПОСАДКА М/С"),   g->land_touchdown_mps, px, cy + 117.0f, pw);

        float third = (pw - 16.0f) / 3.0f;
        sim_hud_gpu_rect(batch, px + 8.0f, btn_y, third - 3.0f, 24.0f, 0.14f, 0.42f, 0.58f, 0.95f);
        sim_hud_gpu_text(batch, px + 16.0f, btn_y + 6.0f, 11.0f, 0.94f, 0.98f, 1.00f, 1.0f,
                         SIM_TR("HOLD ATT", "ДЕРЖАТЬ"));

        sim_hud_gpu_rect(batch, px + 8.0f + third, btn_y, third - 3.0f, 24.0f, 0.58f, 0.34f, 0.10f, 0.95f);
        sim_hud_gpu_text(batch, px + 14.0f + third, btn_y + 6.0f, 11.0f, 1.00f, 0.94f, 0.80f, 1.0f,
                         SIM_TR("SUICIDE", "ПОСАДКА"));

        sim_hud_gpu_rect(batch, px + 8.0f + third * 2.0f, btn_y, third - 3.0f, 24.0f, 0.48f, 0.14f, 0.16f, 0.95f);
        sim_hud_gpu_text(batch, px + 22.0f + third * 2.0f, btn_y + 6.0f, 11.0f, 1.00f, 0.90f, 0.90f, 1.0f,
                         SIM_TR("ABORT", "ОТМЕНА"));
    }

    /* Live GNC status footer bar */
    sim_hud_gpu_rect(batch, px + 6.0f, py + ph - 24.0f, pw - 12.0f, 18.0f, 0.05f, 0.09f, 0.15f, 0.96f);
    sim_hud_gpu_text(batch, px + 12.0f, py + ph - 20.5f, 11.5f,
                     active_ap ? 0.36f : 0.72f, active_ap ? 0.98f : 0.82f, active_ap ? 0.56f : 0.92f,
                     1.0f, g->status_line);
}
