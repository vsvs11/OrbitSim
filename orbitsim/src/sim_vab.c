#include "sim_vab.h"
#include "sim_i18n.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * Internal Helpers & Geometry Stacking
 * ============================================================================ */

static void sv_copy(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static void sv_set_status(SimVabState *vab, const char *msg) {
    sv_copy(vab->status_msg, sizeof(vab->status_msg), msg);
    vab->status_timer_s = 3.5f;
}

static bool sv_pt_in(float x, float y, float rx, float ry, float rw, float rh) {
    return (x >= rx && x <= rx + rw && y >= ry && y <= ry + rh);
}

static const int32_t SV_SYM_TABLE[6] = { 1, 2, 3, 4, 6, 8 };

static bool sv_part_is_radial(const SimVabPart *p) {
    return (p->spec.radial_offset_m > 0.05f || p->spec.symmetry > 1 ||
            p->spec.type == SIM_PART_FIN || p->spec.type == SIM_PART_BOOSTER ||
            p->spec.type == SIM_PART_LANDING_LEG || p->spec.type == SIM_PART_SOLAR_PANEL ||
            p->spec.type == SIM_PART_RADIAL_DECOUPLER ||
            p->spec.type == SIM_PART_RTG || p->spec.type == SIM_PART_RCS_BLOCK);
}

/* Re-stacks inline core parts cleanly from y = 0 upward, keeping radial parts anchored to host tanks */
static void sv_push_undo(SimVabState *vab) {
    if (!vab) return;
    if (vab->undo_count >= (int32_t)SIM_VAB_UNDO_CAP) {
        memmove(&vab->undo_stack[0], &vab->undo_stack[1],
                (SIM_VAB_UNDO_CAP - 1U) * sizeof(vab->undo_stack[0]));
        vab->undo_count = (int32_t)SIM_VAB_UNDO_CAP - 1;
    }
    int32_t s = vab->undo_count++;
    memcpy(vab->undo_stack[s].parts, vab->parts, sizeof(vab->parts));
    vab->undo_stack[s].part_count    = vab->part_count;
    vab->undo_stack[s].selected_part = vab->selected_part;
    vab->redo_count = 0;
}

static void sv_restack_geometry(SimVabState *vab) {
    for (int32_t i = 0; i < vab->part_count; ++i) {
        if (vab->parts[i].fuel_fill_pct <= 0.0f && vab->parts[i].thrust_limit_pct <= 0.0f) {
            vab->parts[i].fuel_fill_pct    = 100.0f;
            vab->parts[i].thrust_limit_pct = 100.0f;
        }
        if (vab->parts[i].thrust_limit_pct < 10.0f) vab->parts[i].thrust_limit_pct = 100.0f;
        if (vab->parts[i].fuel_fill_pct < 0.0f)     vab->parts[i].fuel_fill_pct = 0.0f;
        if (vab->parts[i].fuel_fill_pct > 100.0f)   vab->parts[i].fuel_fill_pct = 100.0f;
    }
    float cur_y = 0.0f;
    float stg_host_r[SIM_MAX_STAGES];
    float stg_host_y[SIM_MAX_STAGES];
    bool  stg_has_host[SIM_MAX_STAGES];
    for (int s = 0; s < SIM_MAX_STAGES; ++s) {
        stg_host_r[s] = 1.25f;
        stg_host_y[s] = 2.0f;
        stg_has_host[s] = false;
    }

    /* Pass 1: stack all inline parts cleanly bottom-to-top and record lowest tank per stage */
    for (int32_t i = 0; i < vab->part_count; ++i) {
        SimVabPart *p = &vab->parts[i];
        if (!sv_part_is_radial(p)) {
            p->spec.y_bottom_m = cur_y;
            int32_t st = p->spec.stage_idx;
            if (st < 0) st = 0;
            if (st >= SIM_MAX_STAGES) st = SIM_MAX_STAGES - 1;
            if ((p->spec.type == SIM_PART_TANK || p->spec.type == SIM_PART_CAPSULE ||
                 p->spec.type == SIM_PART_SCIENCE_LAB || p->spec.type == SIM_PART_HAB_MODULE) && !stg_has_host[st]) {
                stg_host_r[st] = fmaxf(p->spec.radius_m, 0.5f);
                stg_host_y[st] = cur_y + p->spec.height_m * 0.14f;
                stg_has_host[st] = true;
            }
            cur_y += p->spec.height_m;
        }
    }

    /* Pass 2: anchor radial parts cleanly to their stage's host tank */
    for (int32_t i = 0; i < vab->part_count; ++i) {
        SimVabPart *p = &vab->parts[i];
        if (!sv_part_is_radial(p)) continue;
        int32_t st = p->spec.stage_idx;
        if (st < 0) st = 0;
        if (st >= SIM_MAX_STAGES) st = SIM_MAX_STAGES - 1;
        float hr = stg_has_host[st] ? stg_host_r[st] : (stg_has_host[0] ? stg_host_r[0] : 1.25f);
        float hy = stg_has_host[st] ? stg_host_y[st] : (stg_has_host[0] ? stg_host_y[0] : 2.0f);
        if (p->spec.radial_offset_m < 0.1f) {
            p->spec.radial_offset_m = hr + p->spec.radius_m * 0.85f;
        }
        if (p->spec.y_bottom_m < 0.0f) p->spec.y_bottom_m = hy;
        if (cur_y > 1.0f && p->spec.y_bottom_m > cur_y - 0.5f) {
            p->spec.y_bottom_m = fmaxf(0.5f, hy);
        }
    }
}

/* ============================================================================
 * Engineer Report: Mass, Per-Stage dV / TWR, CoM, CoL & CoT Computation
 * ============================================================================ */

void sim_vab_recompute(SimVabState *vab) {
    if (!vab) return;
    sv_restack_geometry(vab);

    SimVabReport *rep = &vab->report;
    memset(rep, 0, sizeof(*rep));
    rep->cot_dir = vec3d_make(0.0, 1.0, 0.0);

    if (vab->part_count <= 0) {
        sv_copy(rep->warning, sizeof(rep->warning),
                SIM_TR("EMPTY - CLICK [+ STAGE] OR PRESET", "ПУСТО - ЖМИ [+ СТУПЕНЬ] ИЛИ ПРЕСЕТ"));
        vab->mesh_dirty = true;
        return;
    }

    SimCraftBlueprint bp;
    char tmp_name[SIM_VAB_NAME_MAX];
    sim_vab_export_blueprint(vab, &bp, tmp_name, sizeof(tmp_name));

    double mass_sum = 0.0;
    Vec3d com_num = vec3d_make(0.0, 0.0, 0.0);
    double lift_sum = 0.0;
    Vec3d col_num = vec3d_make(0.0, 0.0, 0.0);
    double thr_sum = 0.0;
    Vec3d cot_num = vec3d_make(0.0, 0.0, 0.0);

    float max_y = 0.0f;
    float max_r = 0.5f;
    int32_t lowest_eng_stage = 99;

    for (int32_t i = 0; i < vab->part_count; ++i) {
        const SimVabPart *p = &vab->parts[i];
        int32_t sym = (p->spec.symmetry > 0) ? p->spec.symmetry : 1;
        double mult = (double)sym;
        double m_dry = p->spec.dry_mass_kg * mult;
        double f_frac = sim_clampf(p->fuel_fill_pct * 0.01f, 0.0f, 1.0f);
        double m_fuel = p->spec.fuel_cap_kg * f_frac * mult;
        double m_tot = m_dry + m_fuel;
        double y_mid = (double)p->spec.y_bottom_m + (double)p->spec.height_m * 0.5;

        rep->dry_mass_kg  += m_dry;
        rep->fuel_mass_kg += m_fuel;
        rep->monoprop_kg  += p->monoprop_kg * mult;
        rep->electric_ec  += p->electric_ec * mult;
        if (p->is_pod || p->spec.type == SIM_PART_CAPSULE || p->spec.type == SIM_PART_HAB_MODULE) rep->has_command_pod = true;

        /* Symmetric radial parts cancel out in X/Z unless symmetry == 1 */
        double rx = 0.0, rz = 0.0;
        if (sym == 1 && p->spec.radial_offset_m > 0.01f) {
            double ang = (double)p->angle_offset_deg * SIM_DEG2RAD;
            rx = (double)p->spec.radial_offset_m * cos(ang);
            rz = (double)p->spec.radial_offset_m * sin(ang);
        }

        mass_sum += m_tot;
        com_num.x += rx * m_tot;
        com_num.y += y_mid * m_tot;
        com_num.z += rz * m_tot;

        /* Aerodynamic lift / drag pressure center (exclude landing legs, RCS, solar & RTGs!) */
        double aero_w = p->lift_area_m2 * mult;
        bool is_aero_surface = (p->spec.type == SIM_PART_FIN &&
                                !p->is_landing_gear && !p->is_solar_panel && !p->is_docking_port &&
                                p->monoprop_kg < 0.1 && p->electric_ec < 0.1 &&
                                strncmp(p->catalog_id, "rcs_", 4) != 0 &&
                                strncmp(p->catalog_id, "power_", 6) != 0 &&
                                strstr(p->label, "Leg") == NULL &&
                                strstr(p->label, "Wheel") == NULL);
        if (is_aero_surface && aero_w < 0.1) aero_w = 2.2 * mult;
        if (p->spec.type == SIM_PART_CAPSULE || p->spec.type == SIM_PART_FAIRING) {
            aero_w += 0.45 * SIM_PI * (double)(p->spec.radius_m * p->spec.radius_m);
        }
        if (aero_w > 0.01) {
            lift_sum += aero_w;
            col_num.x += rx * aero_w;
            col_num.y += y_mid * aero_w;
            col_num.z += rz * aero_w;
        }

        if (p->spec.thrust_vac_n > 1.0 && p->spec.stage_idx < lowest_eng_stage) {
            lowest_eng_stage = p->spec.stage_idx;
        }

        float top_y = p->spec.y_bottom_m + p->spec.height_m;
        if (top_y > max_y) max_y = top_y;
        float eff_r = p->spec.radial_offset_m + p->spec.radius_m;
        if (eff_r > max_r) max_r = eff_r;
    }

    for (int32_t i = 0; i < vab->part_count; ++i) {
        const SimVabPart *p = &vab->parts[i];
        if (p->spec.thrust_vac_n <= 1.0 || p->spec.stage_idx != lowest_eng_stage) continue;
        int32_t sym = (p->spec.symmetry > 0) ? p->spec.symmetry : 1;
        double t_w = p->spec.thrust_vac_n * (double)sym;
        double rx = 0.0, rz = 0.0;
        if (sym == 1 && p->spec.radial_offset_m > 0.01f) {
            double ang = (double)p->angle_offset_deg * SIM_DEG2RAD;
            rx = (double)p->spec.radial_offset_m * cos(ang);
            rz = (double)p->spec.radial_offset_m * sin(ang);
        }
        thr_sum += t_w;
        cot_num.x += rx * t_w;
        cot_num.y += (double)p->spec.y_bottom_m * t_w;
        cot_num.z += rz * t_w;
    }

    rep->wet_mass_kg    = rep->dry_mass_kg + rep->fuel_mass_kg;
    rep->total_height_m = (double)max_y;
    rep->max_radius_m   = (double)max_r;
    rep->stage_count    = bp.stage_count;

    if (mass_sum > 1.0) {
        rep->com_m = vec3d_scale(com_num, 1.0 / mass_sum);
        rep->has_com = true;
    }
    if (lift_sum > 0.05) {
        rep->col_m = vec3d_scale(col_num, 1.0 / lift_sum);
        rep->has_col = true;
    }
    if (thr_sum > 1.0) {
        rep->cot_m = vec3d_scale(cot_num, 1.0 / thr_sum);
        rep->has_cot = true;
    }

    /* Reference planetary surface gravity (0=Earth, 1=Moon, 2=Mars, 3=Venus, 4=Europa) */
    static const double k_ref_g[5] = { 9.80665, 1.622, 3.721, 8.870, 1.315 };
    int32_t rbi = (vab->ref_body_idx >= 0 && vab->ref_body_idx < 5) ? vab->ref_body_idx : 0;
    double g_ref = k_ref_g[rbi];

    /* Per-stage Tsiolkovsky dV & Planetary Local TWR + Burn Time */
    for (int32_t s = 0; s < bp.stage_count; ++s) {
        double m_wet = 0.0;
        for (int32_t k = s; k < bp.stage_count; ++k) {
            m_wet += bp.stage_dry_mass_kg[k] + bp.stage_fuel_cap_kg[k];
        }
        double fuel = bp.stage_fuel_cap_kg[s];
        double m_dry = m_wet - fuel;
        double w_n = m_wet * g_ref;

        if (w_n > 1.0) {
            rep->stage_twr_sl[s]  = bp.stage_thrust_sl_n[s] / w_n;
            rep->stage_twr_vac[s] = bp.stage_thrust_vac_n[s] / w_n;
        }
        if (fuel > 1.0 && m_dry > 1.0) {
            if (bp.stage_isp_sl_s[s] > 1.0) {
                rep->stage_dv_sl[s] = bp.stage_isp_sl_s[s] * SIM_G0_MPS2 * log(m_wet / m_dry);
            }
            if (bp.stage_isp_vac_s[s] > 1.0) {
                rep->stage_dv_vac[s] = bp.stage_isp_vac_s[s] * SIM_G0_MPS2 * log(m_wet / m_dry);
            }
            double mdot = (bp.stage_isp_vac_s[s] > 1.0)
                              ? (bp.stage_thrust_vac_n[s] / (bp.stage_isp_vac_s[s] * SIM_G0_MPS2))
                              : 0.0;
            rep->stage_burn_s[s] = (mdot > 1.0e-6) ? (fuel / mdot) : 0.0;
        }
        rep->total_dv_sl  += rep->stage_dv_sl[s];
        rep->total_dv_vac += rep->stage_dv_vac[s];
    }

    rep->aero_stable = (!rep->has_col || !rep->has_com || rep->col_m.y <= rep->com_m.y + 0.35);
    rep->twr_ok      = (bp.stage_count > 0 && rep->stage_twr_sl[0] >= 1.02);

    if (!rep->has_command_pod) {
        sv_copy(rep->warning, sizeof(rep->warning), SIM_TR("WARN: NO POD (CLICK AUTO-FIX)", "НЕТ КАПСУЛЫ (ЖМИ АВТО-ФИКС)"));
    } else if (!rep->has_cot) {
        sv_copy(rep->warning, sizeof(rep->warning), SIM_TR("WARN: NO ENGINE (CLICK AUTO-FIX)", "НЕТ ДВИЖКА (ЖМИ АВТО-ФИКС)"));
    } else if (!rep->twr_ok) {
        sv_copy(rep->warning, sizeof(rep->warning), SIM_TR("WARN: TWR < 1.02 (CLICK AUTO-FIX)", "ТЯГА МАЛА TWR<1.02 (АВТО-ФИКС)"));
    } else if (!rep->aero_stable) {
        sv_copy(rep->warning, sizeof(rep->warning), SIM_TR("WARN: CoL > CoM (CLICK AUTO-FIX)", "ЦД ВЫШЕ ЦМ (ЖМИ АВТО-ФИКС)"));
    } else {
        sv_copy(rep->warning, sizeof(rep->warning), SIM_TR("NOMINAL - READY FOR LAUNCH!", "НОРМА - ГОТОВО К ПУСКУ!"));
    }

    vab->mesh_dirty = true;
}

/* ============================================================================
 * Blueprint Import / Export & Preset Builders (VAB Rockets + SPH Spaceplane)
 * ============================================================================ */

static void sv_import_blueprint(SimVabState *vab, const SimCraftBlueprint *bp,
                                const SimPartSkin *skins, bool sph_mode) {
    vab->part_count = 0;
    vab->selected_part = -1;
    vab->mode = sph_mode ? SIM_VAB_MODE_SPH : SIM_VAB_MODE_VAB;
    sv_copy(vab->craft_name, sizeof(vab->craft_name), (bp && bp->name && bp->name[0]) ? bp->name : "CustomCraft");

    if (bp) {
        for (int i = 0; i < bp->part_count && vab->part_count < SIM_MAX_PARTS; ++i) {
            SimVabPart *vp = &vab->parts[vab->part_count++];
            memset(vp, 0, sizeof(*vp));
            vp->spec = bp->parts[i];
            vp->skin = skins ? skins[i] : SIM_SKIN_WHITE;
            if (vp->spec.type == SIM_PART_CAPSULE) {
                sv_copy(vp->label, sizeof(vp->label), "Command Capsule");
                vp->is_pod = true; vp->torque_knm = 12.0; vp->electric_ec = 150.0; vp->monoprop_kg = 120.0;
            } else if (vp->spec.type == SIM_PART_TANK) {
                sv_copy(vp->label, sizeof(vp->label), "Fuel Tank");
            } else if (vp->spec.type == SIM_PART_ENGINE) {
                sv_copy(vp->label, sizeof(vp->label), "Rocket Engine");
            } else if (vp->spec.type == SIM_PART_BOOSTER) {
                sv_copy(vp->label, sizeof(vp->label), "SRB Booster");
            } else if (vp->spec.type == SIM_PART_DECOUPLER) {
                sv_copy(vp->label, sizeof(vp->label), "Decoupler");
                vp->eject_force_kn = 250.0;
            } else if (vp->spec.type == SIM_PART_FAIRING) {
                sv_copy(vp->label, sizeof(vp->label), "Payload Fairing");
            } else if (vp->spec.type == SIM_PART_FIN) {
                sv_copy(vp->label, sizeof(vp->label), "Aero Fin / Wing");
                vp->lift_area_m2 = 3.5;
            } else if (vp->spec.type == SIM_PART_LANDING_LEG) {
                sv_copy(vp->label, sizeof(vp->label), "Landing Leg");
                vp->is_landing_gear = true;
                vp->action_groups |= SIM_AG_GEAR;
            } else if (vp->spec.type == SIM_PART_SOLAR_PANEL) {
                sv_copy(vp->label, sizeof(vp->label), "Solar Array");
                vp->is_solar_panel = true;
                vp->action_groups |= SIM_AG_1;
            } else if (vp->spec.type == SIM_PART_HEAT_SHIELD) {
                sv_copy(vp->label, sizeof(vp->label), "Heat Shield");
            } else if (vp->spec.type == SIM_PART_RADIAL_DECOUPLER) {
                sv_copy(vp->label, sizeof(vp->label), "Radial Decoupler");
                vp->eject_force_kn = 160.0;
            } else if (vp->spec.type == SIM_PART_DOCKING_PORT) {
            sv_copy(vp->label, sizeof(vp->label), "IDSS Docking Port");
            vp->is_docking_port = true;
        } else if (vp->spec.type == SIM_PART_SCIENCE_LAB) {
            sv_copy(vp->label, sizeof(vp->label), "Science Lab");
        } else if (vp->spec.type == SIM_PART_HAB_MODULE) {
            sv_copy(vp->label, sizeof(vp->label), "Habitat Module");
        } else if (vp->spec.type == SIM_PART_RTG) {
            sv_copy(vp->label, sizeof(vp->label), "Nuclear MMRTG");
        } else if (vp->spec.type == SIM_PART_RCS_BLOCK) {
            sv_copy(vp->label, sizeof(vp->label), "RCS Quad Block");
        } else if (vp->spec.type == SIM_PART_PARACHUTE) {
                sv_copy(vp->label, sizeof(vp->label), "Recovery Chute");
            }
        }
    }

    sim_vab_recompute(vab);
    vab->cam_height_m = fmax(4.0, vab->report.total_height_m * 0.45);
    vab->cam_dist_m   = fmax(18.0, vab->report.total_height_m * 1.45);
}

static void sv_build_selena2_preset(SimVabState *vab, const SimModManager *mods) {
    vab->part_count = 0;
    vab->selected_part = -1;
    vab->parts_scroll = 0;
    vab->mode = SIM_VAB_MODE_VAB;
    sv_copy(vab->craft_name, sizeof(vab->craft_name), "Selena-2");

    static const struct { const char *id; int32_t sym; } recipe[20] = {
        { "eng_cluster9",   1 },
        { "tank_375_heavy", 1 },
        { "srb_clydesdale", 4 },
        { "aero_fin",       4 },
        { "tank_375_heavy", 1 },
        { "dec_375",        1 },
        { "eng_mainsail",   1 },
        { "tank_250_orange",1 },
        { "tank_250_std",   1 },
        { "dec_250",        1 },
        { "eng_poodle",     1 },
        { "tank_250_std",   1 },
        { "dec_125",        1 },
        { "eng_terrier",    1 },
        { "tank_125_long",  1 },
        { "shield_125",     1 },
        { "pod_mk1",        1 },
        { "chute_mk16",     1 },
        { "gear_leg",       4 },
        { "solar_ox4l",     2 }
    };
    for (int i = 0; i < 20; ++i) {
        vab->symmetry_mode = recipe[i].sym;
        const SimPartCatalogEntry *ent = sim_mods_find_part(mods, recipe[i].id);
        if (ent) sim_vab_add_catalog_part(vab, ent);
    }
    vab->symmetry_mode = 4;
    vab->cam_height_m = 42.0;
    vab->cam_dist_m = 110.0;
    sv_set_status(vab, SIM_TR("Loaded Lunar Rocket: Selena-2 (17.2 km/s dV)",
                              "Загружена лунная ракета: Selena-2 (17.2 км/с ΔV)"));
}

void sim_vab_load_preset(SimVabState *vab, const SimModManager *mods, int32_t preset_idx) {
    if (!vab) return;
    if (vab->part_count > 0) sv_push_undo(vab);
    vab->preset_idx = preset_idx;
    vab->parts_scroll = 0;

    if (preset_idx == 3 && mods) {
        sv_build_selena2_preset(vab, mods);
        return;
    }
    if (preset_idx == 4 && mods) {
        /* Preset 4: StarDart Mk2 SPH Spaceplane starter */
        vab->part_count = 0;
        vab->selected_part = -1;
        vab->mode = SIM_VAB_MODE_SPH;
        sv_copy(vab->craft_name, sizeof(vab->craft_name), "StarDart-SPH");
        vab->symmetry_mode = 2;

        const char *ids[6] = {
            "eng_swivel", "tank_250_std", "aero_wing", "gear_wheel", "cockpit_sph", "chute_mk16"
        };
        for (int i = 0; i < 6; ++i) {
            const SimPartCatalogEntry *ent = sim_mods_find_part(mods, ids[i]);
            if (ent) sim_vab_add_catalog_part(vab, ent);
        }
        sv_set_status(vab, SIM_TR("Loaded SPH Spaceplane: StarDart-SPH",
                                  "Загружен космоплан: StarDart-SPH"));
        vab->cam_height_m = 4.0;
        vab->cam_dist_m = 26.0;
        return;
    }

    SimCraftBlueprint bp;
    int32_t bp_id = (preset_idx == 5) ? 9
                  : ((preset_idx == 6) ? 10
                  : ((preset_idx == 7) ? 12
                  : ((preset_idx == 8) ? 13
                  : ((preset_idx >= 0 && preset_idx <= 3) ? preset_idx : 0))));
    sim_bp_build_preset(&bp, bp_id);
    sv_import_blueprint(vab, &bp, NULL, false);
    sim_vab_fit_camera(vab);
    char msg[80];
    snprintf(msg, sizeof(msg), "%s: %s", SIM_TR("Loaded Preset", "Пресет"), vab->craft_name);
    sv_set_status(vab, msg);
}

bool sim_vab_load_file(SimVabState *vab, const SimModManager *mods, const char *file_path) {
    (void)mods;
    if (!vab || !file_path) return false;
    SimCraftBlueprint bp;
    char cname[SIM_VAB_NAME_MAX];
    SimPartSkin skins[SIM_MAX_PARTS];
    memset(skins, 0, sizeof(skins));
    bool is_sph = false;
    if (!sim_mods_load_craft(file_path, &bp, cname, sizeof(cname), &is_sph, skins)) {
        sv_set_status(vab, "ERROR: Failed to load .craft file");
        return false;
    }
    sv_import_blueprint(vab, &bp, skins, is_sph);
    sv_copy(vab->craft_name, sizeof(vab->craft_name), cname);
    vab->show_load_drawer = false;
    char msg[80];
    snprintf(msg, sizeof(msg), "Loaded %s (%d parts)", vab->craft_name, vab->part_count);
    sv_set_status(vab, msg);
    return true;
}

bool sim_vab_save_current(SimVabState *vab, SimModManager *mods) {
    if (!vab || !mods || vab->part_count <= 0) return false;
    SimCraftBlueprint bp;
    char cname[SIM_VAB_NAME_MAX];
    if (!sim_vab_export_blueprint(vab, &bp, cname, sizeof(cname))) return false;

    SimPartSkin skins[SIM_MAX_PARTS];
    memset(skins, 0, sizeof(skins));
    for (int i = 0; i < vab->part_count; ++i) skins[i] = vab->parts[i].skin;

    char safe[SIM_VAB_NAME_MAX];
    size_t j = 0;
    for (size_t i = 0; cname[i] && j + 1 < sizeof(safe); ++i) {
        char c = cname[i];
        safe[j++] = (isalnum((unsigned char)c) || c == '_' || c == '-') ? c : '_';
    }
    if (j == 0) { sv_copy(safe, sizeof(safe), "CustomCraft"); }
    else safe[j] = '\0';

    char fpath[256];
    snprintf(fpath, sizeof(fpath), "%.120s/%.40s.craft", mods->crafts_root, safe);
    if (!sim_mods_save_craft(fpath, &bp, (vab->mode == SIM_VAB_MODE_SPH), skins)) {
        sv_set_status(vab, "ERROR: Could not save .craft");
        return false;
    }
    sim_mods_rescan(mods);
    char msg[96];
    snprintf(msg, sizeof(msg), "Saved %.64s", fpath);
    sv_set_status(vab, msg);
    return true;
}

void sim_vab_init(SimVabState *vab, const SimModManager *mods) {
    if (!vab) return;
    memset(vab, 0, sizeof(*vab));
    vab->selected_part = -1;
    vab->active_ag_tab = -1;
    vab->cam_yaw       = 0.55;
    vab->cam_pitch     = 0.16;
    vab->cam_dist_m    = 58.0;
    vab->cam_height_m  = 22.0;
    vab->symmetry_mode = 4;
    vab->angle_snap    = true;
    vab->snap_step_deg = 15.0f;
    vab->active_skin   = SIM_SKIN_WHITE;
    vab->show_com      = true;
    vab->show_col      = true;
    vab->show_cot      = true;
    sim_vab_load_preset(vab, mods, 0);
}

void sim_vab_open(SimVabState *vab, const SimModManager *mods,
                  const SimCraftBlueprint *initial_bp, bool sph_mode) {
    if (!vab) return;
    if (initial_bp && initial_bp->part_count > 0) {
        sv_import_blueprint(vab, initial_bp, NULL, sph_mode);
    } else if (vab->part_count <= 0) {
        sim_vab_load_preset(vab, mods, sph_mode ? 3 : 0);
    }
    vab->open = true;
    vab->show_load_drawer = false;
    vab->editing_name = false;
    vab->mesh_dirty = true;
}

void sim_vab_close(SimVabState *vab) {
    if (!vab) return;
    vab->open = false;
    vab->editing_name = false;
    vab->show_load_drawer = false;
}

/* ============================================================================
 * Part Manipulation: Add, Remove, Staging, Symmetry, Skins & Action Groups
 * ============================================================================ */

int32_t sim_vab_add_catalog_part(SimVabState *vab, const SimPartCatalogEntry *entry) {
    if (!vab || !entry || vab->part_count >= SIM_MAX_PARTS) {
        if (vab) sv_set_status(vab, SIM_TR("MAX PARTS (24) REACHED!", "ЛИМИТ ДЕТАЛЕЙ (24)!"));
        return -1;
    }
    sv_push_undo(vab);

    int32_t idx = vab->part_count++;
    SimVabPart *vp = &vab->parts[idx];
    memset(vp, 0, sizeof(*vp));
    sv_copy(vp->catalog_id, sizeof(vp->catalog_id), entry->id);
    sv_copy(vp->label, sizeof(vp->label), entry->title);
    vp->spec = entry->spec;
    vp->skin = (entry->category == SIM_CAT_FUEL) ? vab->active_skin : entry->default_skin;
    sim_part_skin_color(vp->skin, vp->spec.color);

    vp->eject_force_kn  = entry->eject_force_kn;
    vp->lift_area_m2    = entry->lift_area_m2;
    vp->monoprop_kg     = entry->monoprop_cap_kg;
    vp->electric_ec     = entry->electric_cap_ec;
    vp->torque_knm      = entry->torque_knm;
    vp->is_pod          = (entry->category == SIM_CAT_PODS);
    vp->is_docking_port = entry->is_docking_port;
    vp->is_landing_gear = entry->is_landing_gear;
    vp->is_solar_panel  = entry->is_solar_panel;

    if (vp->is_landing_gear) vp->action_groups |= SIM_AG_GEAR;
    if (entry->is_light)     vp->action_groups |= SIM_AG_LIGHTS;
    if (vp->is_solar_panel)  vp->action_groups |= SIM_AG_1;

    /* Determine smart stage index from existing decouplers */
    int32_t top_stage = 0;
    for (int32_t i = 0; i < idx; ++i) {
        if (vab->parts[i].spec.stage_idx > top_stage) top_stage = vab->parts[i].spec.stage_idx;
        if (vab->parts[i].spec.type == SIM_PART_DECOUPLER && !vab->parts[i].is_docking_port) {
            if (vab->parts[i].spec.stage_idx + 1 > top_stage) {
                top_stage = vab->parts[i].spec.stage_idx + 1;
            }
        }
    }
    if (top_stage >= SIM_MAX_STAGES) top_stage = SIM_MAX_STAGES - 1;

    /* Smart radial attach: respects attach_mode (0=STACK, 1=INSERT ABOVE SEL, 2=FORCE RADIAL) */
    bool force_radial = (vab->attach_mode == 2 && (entry->radial_attachable || entry->spec.type == SIM_PART_TANK || entry->spec.type == SIM_PART_BOOSTER));
    bool attach_radial = force_radial || (entry->radial_attachable && (!entry->stack_attachable || vab->symmetry_mode > 1));
    if (attach_radial) {
        bool prefer_upper = (vp->is_landing_gear || vp->is_solar_panel ||
                             vp->monoprop_kg > 0.1 || strncmp(vp->catalog_id, "rcs_", 4) == 0);
        int32_t host = -1;
        if (vab->selected_part >= 0 && vab->selected_part < idx &&
            (vab->parts[vab->selected_part].spec.type == SIM_PART_TANK ||
             vab->parts[vab->selected_part].spec.type == SIM_PART_CAPSULE)) {
            host = vab->selected_part;
        } else if (prefer_upper) {
            for (int32_t i = idx - 1; i >= 0; --i) {
                if (vab->parts[i].spec.type == SIM_PART_TANK || vab->parts[i].spec.type == SIM_PART_CAPSULE) {
                    host = i; break;
                }
            }
        } else {
            for (int32_t i = 0; i < idx; ++i) {
                if (vab->parts[i].spec.type == SIM_PART_TANK) {
                    host = i; break;
                }
            }
        }
        if (host < 0) host = 0;
        float host_r = (idx > 0) ? fmaxf(vab->parts[host].spec.radius_m, 0.55f) : 1.25f;
        float y_frac = vp->is_solar_panel ? 0.52f : (vp->is_landing_gear ? 0.08f : 0.15f);
        float host_y = (idx > 0) ? (vab->parts[host].spec.y_bottom_m + vab->parts[host].spec.height_m * y_frac) : 1.5f;
        int32_t default_sym = vp->is_landing_gear ? 4 : 2;
        vp->spec.symmetry = (vab->symmetry_mode > 1) ? vab->symmetry_mode : default_sym;
        float r_off_mul = (vp->spec.type == SIM_PART_LANDING_LEG || vp->spec.type == SIM_PART_SOLAR_PANEL) ? 0.25f : 0.88f;
        vp->spec.radial_offset_m = host_r + vp->spec.radius_m * r_off_mul;
        vp->spec.y_bottom_m = host_y;
        vp->spec.stage_idx = (idx > 0) ? vab->parts[host].spec.stage_idx : 0;
        vab->selected_part = idx;
    } else {
        vp->spec.symmetry = 1;
        vp->spec.radial_offset_m = 0.0f;
        vp->spec.stage_idx = top_stage;
        if (entry->spec.type == SIM_PART_DECOUPLER && !entry->is_docking_port && top_stage > 0) {
            vp->spec.stage_idx = (idx > 0) ? vab->parts[idx - 1].spec.stage_idx : 0;
        }
        if (vab->attach_mode == 1 && vab->selected_part >= 0 && vab->selected_part < idx) {
            int32_t ins_pos = vab->selected_part + 1;
            SimVabPart inserted = *vp;
            inserted.spec.stage_idx = vab->parts[vab->selected_part].spec.stage_idx;
            for (int32_t k = idx; k > ins_pos; --k) {
                vab->parts[k] = vab->parts[k - 1];
            }
            vab->parts[ins_pos] = inserted;
            idx = ins_pos;
            vp = &vab->parts[idx];
        }
        vab->selected_part = idx;
    }

    sim_vab_recompute(vab);

    char msg[80];
    snprintf(msg, sizeof(msg), "Added %s (x%d, STG %d)", vp->label, vp->spec.symmetry, vp->spec.stage_idx + 1);
    sv_set_status(vab, msg);
    return idx;
}

bool sim_vab_remove_part(SimVabState *vab, int32_t part_idx) {
    if (!vab || part_idx < 0 || part_idx >= vab->part_count) return false;
    sv_push_undo(vab);
    char removed[40];
    sv_copy(removed, sizeof(removed), vab->parts[part_idx].label);
    for (int32_t i = part_idx; i + 1 < vab->part_count; ++i) {
        vab->parts[i] = vab->parts[i + 1];
    }
    vab->part_count--;
    if (vab->selected_part >= vab->part_count) vab->selected_part = vab->part_count - 1;
    sim_vab_recompute(vab);
    char msg[72];
    snprintf(msg, sizeof(msg), "%s %s", SIM_TR("Removed", "Удалено:"), removed);
    sv_set_status(vab, msg);
    return true;
}

bool sim_vab_undo(SimVabState *vab) {
    if (!vab || vab->undo_count <= 0) {
        if (vab) sv_set_status(vab, SIM_TR("Nothing to undo", "Нечего отменять"));
        return false;
    }
    /* Push current state onto redo stack before restoring undo */
    if (vab->redo_count >= (int32_t)SIM_VAB_UNDO_CAP) {
        memmove(&vab->redo_stack[0], &vab->redo_stack[1],
                (SIM_VAB_UNDO_CAP - 1U) * sizeof(vab->redo_stack[0]));
        vab->redo_count = (int32_t)SIM_VAB_UNDO_CAP - 1;
    }
    int32_t r = vab->redo_count++;
    memcpy(vab->redo_stack[r].parts, vab->parts, sizeof(vab->parts));
    vab->redo_stack[r].part_count    = vab->part_count;
    vab->redo_stack[r].selected_part = vab->selected_part;

    int32_t s = --vab->undo_count;
    memcpy(vab->parts, vab->undo_stack[s].parts, sizeof(vab->parts));
    vab->part_count    = vab->undo_stack[s].part_count;
    vab->selected_part = vab->undo_stack[s].selected_part;
    sim_vab_recompute(vab);
    sv_set_status(vab, SIM_TR("Undid last edit", "Действие отменено"));
    return true;
}

bool sim_vab_redo(SimVabState *vab) {
    if (!vab || vab->redo_count <= 0) {
        if (vab) sv_set_status(vab, SIM_TR("Nothing to redo", "Нечего вернуть"));
        return false;
    }
    if (vab->undo_count >= (int32_t)SIM_VAB_UNDO_CAP) {
        memmove(&vab->undo_stack[0], &vab->undo_stack[1],
                (SIM_VAB_UNDO_CAP - 1U) * sizeof(vab->undo_stack[0]));
        vab->undo_count = (int32_t)SIM_VAB_UNDO_CAP - 1;
    }
    int32_t u = vab->undo_count++;
    memcpy(vab->undo_stack[u].parts, vab->parts, sizeof(vab->parts));
    vab->undo_stack[u].part_count    = vab->part_count;
    vab->undo_stack[u].selected_part = vab->selected_part;

    int32_t r = --vab->redo_count;
    memcpy(vab->parts, vab->redo_stack[r].parts, sizeof(vab->parts));
    vab->part_count    = vab->redo_stack[r].part_count;
    vab->selected_part = vab->redo_stack[r].selected_part;
    sim_vab_recompute(vab);
    sv_set_status(vab, SIM_TR("Redid edit", "Действие возвращено"));
    return true;
}

bool sim_vab_tweak_fuel(SimVabState *vab, float delta_pct) {
    if (!vab || vab->selected_part < 0 || vab->selected_part >= vab->part_count) return false;
    SimVabPart *p = &vab->parts[vab->selected_part];
    if (p->spec.fuel_cap_kg <= 1.0) {
        sv_set_status(vab, SIM_TR("Selected part has no fuel tank", "У выбранной детали нет бака"));
        return false;
    }
    sv_push_undo(vab);
    p->fuel_fill_pct = sim_clampf(p->fuel_fill_pct + delta_pct, 0.0f, 100.0f);
    sim_vab_recompute(vab);
    char msg[64];
    snprintf(msg, sizeof(msg), "%s: %.0f%% (%.1f%s)",
             SIM_TR("Fuel Fill", "Заправка"), p->fuel_fill_pct,
             p->spec.fuel_cap_kg * (double)p->fuel_fill_pct * 1e-5, SIM_TR("t", "т"));
    sv_set_status(vab, msg);
    return true;
}

bool sim_vab_tweak_thrust(SimVabState *vab, float delta_pct) {
    if (!vab || vab->selected_part < 0 || vab->selected_part >= vab->part_count) return false;
    SimVabPart *p = &vab->parts[vab->selected_part];
    if (p->spec.thrust_vac_n <= 1.0) {
        sv_set_status(vab, SIM_TR("Selected part has no engine", "У выбранной детали нет тяги"));
        return false;
    }
    sv_push_undo(vab);
    p->thrust_limit_pct = sim_clampf(p->thrust_limit_pct + delta_pct, 10.0f, 100.0f);
    sim_vab_recompute(vab);
    char msg[64];
    snprintf(msg, sizeof(msg), "%s: %.0f%% (%.0f%s)",
             SIM_TR("Thrust Limiter", "Лимит тяги"), p->thrust_limit_pct,
             p->spec.thrust_vac_n * (double)p->thrust_limit_pct * 1e-5, SIM_TR("kN", "кН"));
    sv_set_status(vab, msg);
    return true;
}

bool sim_vab_scale_selected_height(SimVabState *vab, int32_t dir) {
    if (!vab || vab->selected_part < 0 || vab->selected_part >= vab->part_count) return false;
    SimVabPart *p = &vab->parts[vab->selected_part];
    sv_push_undo(vab);
    float old_h = fmaxf(p->spec.height_m, 0.3f);
    float factor = (dir > 0) ? 1.20f : (1.0f / 1.20f);
    float new_h  = sim_clampf(old_h * factor, 0.35f, 45.0f);
    float ratio  = new_h / old_h;
    p->spec.height_m = new_h;
    if (p->spec.type == SIM_PART_TANK || p->spec.type == SIM_PART_BOOSTER) {
        p->spec.fuel_cap_kg *= (double)ratio;
        p->spec.dry_mass_kg *= (double)(0.45f + 0.55f * ratio);
    }
    sim_vab_recompute(vab);
    char msg[64];
    snprintf(msg, sizeof(msg), "%s: %.2f m", SIM_TR("Part Length", "Длина детали"), p->spec.height_m);
    sv_set_status(vab, msg);
    return true;
}

bool sim_vab_nudge_selected_radial(SimVabState *vab, float dr_m) {
    if (!vab || vab->selected_part < 0 || vab->selected_part >= vab->part_count) return false;
    SimVabPart *p = &vab->parts[vab->selected_part];
    if (!sv_part_is_radial(p)) {
        sv_set_status(vab, SIM_TR("Radial offset is for side parts only", "Вылет только для боковых деталей"));
        return false;
    }
    sv_push_undo(vab);
    p->spec.radial_offset_m = sim_clampf(p->spec.radial_offset_m + dr_m, 0.25f, 12.0f);
    sim_vab_recompute(vab);
    char msg[64];
    snprintf(msg, sizeof(msg), "%s: %.2f m", SIM_TR("Radial Offset", "Вылет от оси"), p->spec.radial_offset_m);
    sv_set_status(vab, msg);
    return true;
}

void sim_vab_cycle_ref_body(SimVabState *vab) {
    if (!vab) return;
    vab->ref_body_idx = (vab->ref_body_idx + 1) % 5;
    sim_vab_recompute(vab);
    static const char *bn_en[5] = { "EARTH (9.81)", "MOON (1.62)", "MARS (3.72)", "VENUS (8.87)", "EUROPA (1.32)" };
    static const char *bn_ru[5] = { "ЗЕМЛЯ (9.81)", "ЛУНА (1.62)", "МАРС (3.72)", "ВЕНЕРА (8.87)", "ЕВРОПА (1.32)" };
    char msg[64];
    snprintf(msg, sizeof(msg), "TWR Ref: %s m/s^2", sim_lang_is_ru() ? bn_ru[vab->ref_body_idx] : bn_en[vab->ref_body_idx]);
    sv_set_status(vab, msg);
}

bool sim_vab_move_part(SimVabState *vab, int32_t part_idx, int32_t delta) {
    if (!vab || part_idx < 0 || part_idx >= vab->part_count) return false;
    int32_t dst = part_idx + delta;
    if (dst < 0 || dst >= vab->part_count) return false;
    sv_push_undo(vab);
    SimVabPart tmp = vab->parts[part_idx];
    vab->parts[part_idx] = vab->parts[dst];
    vab->parts[dst] = tmp;
    vab->selected_part = dst;
    sim_vab_recompute(vab);
    return true;
}

static void sv_auto_assign_stages(SimVabState *vab) {
    int32_t cur_stage = 0;
    for (int32_t i = 0; i < vab->part_count; ++i) {
        SimVabPart *p = &vab->parts[i];
        if (!sv_part_is_radial(p)) {
            p->spec.stage_idx = cur_stage;
            if (p->spec.type == SIM_PART_DECOUPLER && !p->is_docking_port) {
                if (cur_stage + 1 < SIM_MAX_STAGES) cur_stage++;
            }
        }
    }
    /* Anchor each radial part to its nearest preceding inline stage */
    for (int32_t i = 0; i < vab->part_count; ++i) {
        SimVabPart *p = &vab->parts[i];
        if (!sv_part_is_radial(p)) continue;
        int32_t st = 0;
        for (int32_t k = i - 1; k >= 0; --k) {
            if (!sv_part_is_radial(&vab->parts[k])) { st = vab->parts[k].spec.stage_idx; break; }
        }
        if (p->is_landing_gear || p->is_solar_panel) st = cur_stage;
        p->spec.stage_idx = st;
    }
}


bool sim_vab_clone_part(SimVabState *vab, int32_t part_idx) {
    if (!vab || part_idx < 0 || part_idx >= vab->part_count || vab->part_count >= SIM_MAX_PARTS) {
        if (vab && vab->part_count >= SIM_MAX_PARTS) {
            sv_set_status(vab, SIM_TR("MAX PARTS (24) REACHED!", "ЛИМИТ ДЕТАЛЕЙ (24)!"));
        }
        return false;
    }
    sv_push_undo(vab);
    int32_t ins = part_idx + 1;
    for (int32_t i = vab->part_count; i > ins; --i) {
        vab->parts[i] = vab->parts[i - 1];
    }
    vab->parts[ins] = vab->parts[part_idx];
    if (sv_part_is_radial(&vab->parts[ins])) {
        vab->parts[ins].spec.y_bottom_m += fmaxf(vab->parts[ins].spec.height_m * 0.65f, 1.2f);
    }
    vab->part_count++;
    vab->selected_part = ins;
    sim_vab_recompute(vab);
    sv_set_status(vab, SIM_TR("Cloned selected part", "Деталь дублирована"));
    return true;
}

bool sim_vab_nudge_selected_y(SimVabState *vab, float dy_m) {
    if (!vab || vab->selected_part < 0 || vab->selected_part >= vab->part_count) return false;
    SimVabPart *p = &vab->parts[vab->selected_part];
    if (!sv_part_is_radial(p)) {
        return sim_vab_move_part(vab, vab->selected_part, (dy_m > 0.0f) ? 1 : -1);
    }
    sv_push_undo(vab);
    p->spec.y_bottom_m += dy_m;
    if (p->spec.y_bottom_m < 0.0f) p->spec.y_bottom_m = 0.0f;
    sim_vab_recompute(vab);
    char msg[64];
    snprintf(msg, sizeof(msg), "Y = %.2f m", p->spec.y_bottom_m);
    sv_set_status(vab, msg);
    return true;
}

bool sim_vab_scale_selected_radius(SimVabState *vab, int32_t dir) {
    if (!vab || vab->selected_part < 0 || vab->selected_part >= vab->part_count) return false;
    static const float STD_R[4] = { 0.3125f, 0.625f, 1.25f, 1.875f };
    SimVabPart *p = &vab->parts[vab->selected_part];
    sv_push_undo(vab);
    float cur = p->spec.radius_m;
    int best = 0;
    float best_d = fabsf(cur - STD_R[0]);
    for (int i = 1; i < 4; ++i) {
        float d = fabsf(cur - STD_R[i]);
        if (d < best_d) { best_d = d; best = i; }
    }
    int nxt = best + ((dir > 0) ? 1 : -1);
    if (nxt < 0) nxt = 0;
    if (nxt > 3) nxt = 3;
    float ratio = STD_R[nxt] / fmaxf(p->spec.radius_m, 0.1f);
    p->spec.radius_m = STD_R[nxt];
    p->spec.top_radius_m = sim_clampf(p->spec.top_radius_m * ratio, 0.12f, 2.4f);
    sim_vab_recompute(vab);
    char msg[64];
    snprintf(msg, sizeof(msg), "%s: %.2fm", SIM_TR("Diameter", "Диаметр"), p->spec.radius_m * 2.0f);
    sv_set_status(vab, msg);
    return true;
}

void sim_vab_focus_selected(SimVabState *vab) {
    if (!vab) return;
    if (vab->selected_part >= 0 && vab->selected_part < vab->part_count) {
        const SimVabPart *p = &vab->parts[vab->selected_part];
        vab->cam_height_m = (double)p->spec.y_bottom_m + (double)p->spec.height_m * 0.5;
    } else {
        vab->cam_height_m = vab->report.total_height_m * 0.5;
    }
    if (vab->cam_height_m < 0.0) vab->cam_height_m = 0.0;
}

bool sim_vab_add_quick_stage(SimVabState *vab, const SimModManager *mods) {
    if (!vab || !mods) return false;
    if (vab->part_count + 3 > SIM_MAX_PARTS) {
        sv_set_status(vab, SIM_TR("Not enough part slots!", "Недостаточно слотов (макс 24)!"));
        return false;
    }
    sv_push_undo(vab);
    int32_t prev_undo = vab->undo_count;

    int32_t cur_stgs = vab->report.stage_count;
    int32_t saved_sym = vab->symmetry_mode;
    vab->selected_part = -1;

    if (vab->part_count == 0) {
        /* Complete heavy 1st stage booster in 1 click */
        const SimPartCatalogEntry *e1 = sim_mods_find_part(mods, "eng_cluster9");
        const SimPartCatalogEntry *e2 = sim_mods_find_part(mods, "tank_375_heavy");
        const SimPartCatalogEntry *e3 = sim_mods_find_part(mods, "aero_fin");
        vab->symmetry_mode = 1;
        if (e1) sim_vab_add_catalog_part(vab, e1);
        if (e2) sim_vab_add_catalog_part(vab, e2);
        vab->symmetry_mode = 4;
        if (e3) sim_vab_add_catalog_part(vab, e3);
        sv_set_status(vab, SIM_TR("Added Stage 1 Heavy Booster!", "Добавлена 1-я тяжелая ступень!"));
    } else if (cur_stgs == 1) {
        /* Complete 2nd orbital stage in 1 click */
        const SimPartCatalogEntry *e1 = sim_mods_find_part(mods, "dec_375");
        const SimPartCatalogEntry *e2 = sim_mods_find_part(mods, "eng_mainsail");
        const SimPartCatalogEntry *e3 = sim_mods_find_part(mods, "tank_250_orange");
        vab->symmetry_mode = 1;
        if (e1) sim_vab_add_catalog_part(vab, e1);
        if (e2) sim_vab_add_catalog_part(vab, e2);
        if (e3) sim_vab_add_catalog_part(vab, e3);
        sv_set_status(vab, SIM_TR("Added Stage 2 Orbital Core!", "Добавлена 2-я орбитальная ступень!"));
    } else if (cur_stgs == 2) {
        /* Complete 3rd transfer / lunar stage in 1 click */
        const SimPartCatalogEntry *e1 = sim_mods_find_part(mods, "dec_250");
        const SimPartCatalogEntry *e2 = sim_mods_find_part(mods, "eng_poodle");
        const SimPartCatalogEntry *e3 = sim_mods_find_part(mods, "tank_250_std");
        vab->symmetry_mode = 1;
        if (e1) sim_vab_add_catalog_part(vab, e1);
        if (e2) sim_vab_add_catalog_part(vab, e2);
        if (e3) sim_vab_add_catalog_part(vab, e3);
        sv_set_status(vab, SIM_TR("Added Stage 3 Transfer Stage!", "Добавлена 3-я разгонная ступень!"));
    } else {
        /* Top payload: lander engine + tank + pod + parachute */
        const SimPartCatalogEntry *e1 = sim_mods_find_part(mods, "dec_125");
        const SimPartCatalogEntry *e2 = sim_mods_find_part(mods, "eng_terrier");
        const SimPartCatalogEntry *e3 = sim_mods_find_part(mods, "tank_125_long");
        const SimPartCatalogEntry *e4 = sim_mods_find_part(mods, "pod_mk1");
        const SimPartCatalogEntry *e5 = sim_mods_find_part(mods, "chute_mk16");
        vab->symmetry_mode = 1;
        if (e1 && vab->part_count < SIM_MAX_PARTS) sim_vab_add_catalog_part(vab, e1);
        if (e2 && vab->part_count < SIM_MAX_PARTS) sim_vab_add_catalog_part(vab, e2);
        if (e3 && vab->part_count < SIM_MAX_PARTS) sim_vab_add_catalog_part(vab, e3);
        if (!vab->report.has_command_pod && e4 && vab->part_count < SIM_MAX_PARTS) sim_vab_add_catalog_part(vab, e4);
        if (e5 && vab->part_count < SIM_MAX_PARTS) sim_vab_add_catalog_part(vab, e5);
        sv_set_status(vab, SIM_TR("Added Payload + Command Pod!", "Добавлен спускаемый модуль + капсула!"));
    }

    vab->symmetry_mode = saved_sym;
    vab->undo_count = prev_undo; /* Collapse multi-part add into 1 undo step */
    sv_auto_assign_stages(vab);
    sim_vab_recompute(vab);
    vab->cam_height_m = vab->report.total_height_m * 0.45;
    vab->cam_dist_m   = fmax(26.0, vab->report.total_height_m * 1.35);
    return true;
}

bool sim_vab_auto_fix(SimVabState *vab, const SimModManager *mods) {
    if (!vab || !mods) return false;
    sv_push_undo(vab);
    int32_t prev_undo = vab->undo_count;
    int32_t saved_sym = vab->symmetry_mode;
    bool fixed = false;

    if (vab->part_count == 0) {
        sim_vab_add_quick_stage(vab, mods);
        fixed = true;
    }

    sv_auto_assign_stages(vab);
    sim_vab_recompute(vab);

    /* 1. Ensure bottom engine exists */
    if (!vab->report.has_cot && vab->part_count < SIM_MAX_PARTS) {
        const SimPartCatalogEntry *eng = sim_mods_find_part(mods, "eng_mainsail");
        if (eng) {
            vab->symmetry_mode = 1;
            int32_t ni = sim_vab_add_catalog_part(vab, eng);
            if (ni > 0) {
                /* Move engine to very bottom (index 0) */
                SimVabPart ep = vab->parts[ni];
                memmove(&vab->parts[1], &vab->parts[0], (size_t)ni * sizeof(SimVabPart));
                vab->parts[0] = ep;
                vab->parts[0].spec.stage_idx = 0;
            }
            fixed = true;
        }
    }

    /* 2. Ensure Command Pod + Parachute exist at top */
    if (!vab->report.has_command_pod && vab->part_count < SIM_MAX_PARTS) {
        const SimPartCatalogEntry *pod = sim_mods_find_part(mods, "pod_mk1");
        const SimPartCatalogEntry *ch  = sim_mods_find_part(mods, "chute_mk16");
        vab->symmetry_mode = 1;
        if (pod) sim_vab_add_catalog_part(vab, pod);
        if (ch && vab->part_count < SIM_MAX_PARTS) sim_vab_add_catalog_part(vab, ch);
        fixed = true;
    }

    sv_auto_assign_stages(vab);
    sim_vab_recompute(vab);

    /* 3. Fix low Stage-1 TWR by adding 4x Clydesdale SRBs on bottom tank */
    if (!vab->report.twr_ok && vab->part_count < SIM_MAX_PARTS) {
        const SimPartCatalogEntry *srb = sim_mods_find_part(mods, "srb_clydesdale");
        if (srb) {
            vab->selected_part = -1;
            vab->symmetry_mode = 4;
            sim_vab_add_catalog_part(vab, srb);
            fixed = true;
        }
    }

    /* 4. Fix aerodynamic instability (CoL > CoM) by adding 4x AV-T1 fins on bottom tank */
    if (!vab->report.aero_stable && vab->part_count < SIM_MAX_PARTS) {
        const SimPartCatalogEntry *fin = sim_mods_find_part(mods, "aero_fin");
        if (fin) {
            vab->selected_part = -1;
            vab->symmetry_mode = 4;
            sim_vab_add_catalog_part(vab, fin);
            fixed = true;
        }
    }

    vab->symmetry_mode = saved_sym;
    vab->undo_count = prev_undo;
    sv_auto_assign_stages(vab);
    sim_vab_recompute(vab);

    sv_set_status(vab, fixed
        ? SIM_TR("Auto-Fix applied! Check Engineer Report.", "Авто-фикс выполнен! Проверь отчёт.")
        : SIM_TR("Rocket already nominal - ready to launch!", "Ракета в норме - можно запускать!"));
    return fixed;
}

bool sim_vab_shift_part_stage(SimVabState *vab, int32_t part_idx, int32_t delta) {
    if (!vab || part_idx < 0 || part_idx >= vab->part_count) return false;
    int32_t ns = vab->parts[part_idx].spec.stage_idx + delta;
    if (ns < 0) ns = 0;
    if (ns >= SIM_MAX_STAGES) ns = SIM_MAX_STAGES - 1;
    if (ns == vab->parts[part_idx].spec.stage_idx) return false;
    vab->parts[part_idx].spec.stage_idx = ns;
    sim_vab_recompute(vab);
    return true;
}

int32_t sim_vab_cycle_symmetry(SimVabState *vab) {
    if (!vab) return 1;
    int next_i = 0;
    for (int i = 0; i < 6; ++i) {
        if (SV_SYM_TABLE[i] == vab->symmetry_mode) { next_i = (i + 1) % 6; break; }
    }
    vab->symmetry_mode = SV_SYM_TABLE[next_i];
    if (vab->selected_part >= 0 && vab->selected_part < vab->part_count) {
        SimVabPart *p = &vab->parts[vab->selected_part];
        if (sv_part_is_radial(p)) {
            p->spec.symmetry = vab->symmetry_mode;
            sim_vab_recompute(vab);
        }
    }
    char msg[48];
    snprintf(msg, sizeof(msg), "Symmetry: %dx Radial", vab->symmetry_mode);
    sv_set_status(vab, msg);
    return vab->symmetry_mode;
}

SimPartSkin sim_vab_cycle_skin(SimVabState *vab) {
    if (!vab) return SIM_SKIN_WHITE;
    vab->active_skin = (SimPartSkin)(((int)vab->active_skin + 1) % (int)SIM_SKIN_COUNT);
    if (vab->selected_part >= 0 && vab->selected_part < vab->part_count) {
        SimVabPart *p = &vab->parts[vab->selected_part];
        p->skin = vab->active_skin;
        sim_part_skin_color(p->skin, p->spec.color);
        vab->mesh_dirty = true;
    }
    char msg[48];
    snprintf(msg, sizeof(msg), "Hull Skin: %s", sim_part_skin_name(vab->active_skin));
    sv_set_status(vab, msg);
    return vab->active_skin;
}

bool sim_vab_toggle_action_group(SimVabState *vab, uint16_t ag_mask) {
    if (!vab || vab->selected_part < 0 || vab->selected_part >= vab->part_count) return false;
    vab->parts[vab->selected_part].action_groups ^= ag_mask;
    return true;
}

bool sim_vab_export_blueprint(const SimVabState *vab, SimCraftBlueprint *out_bp,
                              char *out_name_buf, size_t name_cap) {
    if (!vab || !out_bp || vab->part_count <= 0) return false;
    memset(out_bp, 0, sizeof(*out_bp));
    if (out_name_buf && name_cap > 0) {
        sv_copy(out_name_buf, name_cap, vab->craft_name[0] ? vab->craft_name : "CustomCraft");
        out_bp->name = out_name_buf;
    } else {
        out_bp->name = "CustomCraft";
    }
    for (int32_t i = 0; i < vab->part_count && i < SIM_MAX_PARTS; ++i) {
        SimPartSpec sp = vab->parts[i].spec;
        double f_frac = (vab->parts[i].thrust_limit_pct > 1.0f)
                            ? (double)sim_clampf(vab->parts[i].fuel_fill_pct * 0.01f, 0.0f, 1.0f)
                            : 1.0;
        double t_frac = (vab->parts[i].thrust_limit_pct > 1.0f)
                            ? (double)sim_clampf(vab->parts[i].thrust_limit_pct * 0.01f, 0.1f, 1.0f)
                            : 1.0;
        sp.fuel_cap_kg  *= f_frac;
        sp.thrust_sl_n  *= t_frac;
        sp.thrust_vac_n *= t_frac;
        out_bp->parts[out_bp->part_count++] = sp;
    }
    sim_bp_finalize(out_bp);
    return true;
}

void sim_vab_build_preview_vessel(const SimVabState *vab, SimVessel *out_vessel,
                                  char *out_name_buf, size_t name_cap) {
    if (!vab || !out_vessel) return;
    memset(out_vessel, 0, sizeof(*out_vessel));
    sim_vab_export_blueprint(vab, &out_vessel->bp, out_name_buf, name_cap);
    out_vessel->preset_idx = (vab->preset_idx == 5) ? 9
                           : ((vab->preset_idx == 6) ? 10
                           : ((vab->preset_idx == 7) ? 12
                           : ((vab->preset_idx == 8) ? 13 : vab->preset_idx)));
    sim_vessel_reset_fuels(out_vessel);
    out_vessel->pos_m = vec3d_make(0.0, 0.0, 0.0);
    out_vessel->gear_deployed  = vab->preview_gear_deployed;
    out_vessel->gear_deploy    = vab->preview_gear_deploy;
    out_vessel->solar_deployed = vab->preview_solar_deployed;
    out_vessel->solar_deploy   = vab->preview_solar_deploy;
    if (vab->preview_chute_deploy > 0.01) {
        out_vessel->chute_state  = SIM_CHUTE_DEPLOYED;
        out_vessel->chute_deploy = vab->preview_chute_deploy;
        out_vessel->chute_dir_w  = (vab->mode == SIM_VAB_MODE_SPH) ? vec3d_make(0.0, 0.0, 1.0) : vec3d_make(0.0, 1.0, 0.0);
    }
    if (vab->mode == SIM_VAB_MODE_SPH) {
        out_vessel->att = quatd_from_axis_angle(vec3d_make(1.0, 0.0, 0.0), SIM_PI * 0.5);
    } else {
        out_vessel->att = quatd_identity();
    }
    out_vessel->mesh_dirty = true;
}

/* ============================================================================
 * Hangar 3D Camera & 3D Overlay Lines (Floor Grid + CoM / CoL / CoT Vectors)
 * ============================================================================ */

void sim_vab_compute_camera(const SimVabState *vab, Vec3d *out_cam_pos, Mat4f *out_view) {
    Vec3d target = (vab->mode == SIM_VAB_MODE_SPH)
                       ? vec3d_make(0.0, 2.5, vab->cam_height_m)
                       : vec3d_make(0.0, vab->cam_height_m, 0.0);
    double cp = cos(vab->cam_pitch);
    double sp = sin(vab->cam_pitch);
    Vec3d off = vec3d_make(vab->cam_dist_m * cp * sin(vab->cam_yaw),
                           vab->cam_dist_m * sp,
                           vab->cam_dist_m * cp * cos(vab->cam_yaw));
    Vec3d pos = vec3d_add(target, off);
    if (pos.y < 0.8) pos.y = 0.8;
    *out_cam_pos = pos;
    *out_view = mat4f_look_dir_origin(vec3d_sub(target, pos), vec3d_make(0.0, 1.0, 0.0));
}

void sim_vab_cam_orbit(SimVabState *vab, double dx_px, double dy_px) {
    if (!vab) return;
    vab->cam_yaw -= dx_px * 0.0065;
    vab->cam_pitch += dy_px * 0.0055;
    if (vab->cam_pitch > 1.38) vab->cam_pitch = 1.38;
    if (vab->cam_pitch < -0.45) vab->cam_pitch = -0.45;
}

void sim_vab_cam_zoom(SimVabState *vab, double wheel_y) {
    if (!vab) return;
    if (wheel_y > 0.0) vab->cam_dist_m *= 0.88;
    if (wheel_y < 0.0) vab->cam_dist_m *= 1.14;
    if (vab->cam_dist_m < 6.0)   vab->cam_dist_m = 6.0;
    if (vab->cam_dist_m > 220.0) vab->cam_dist_m = 220.0;
}

void sim_vab_cam_pan_y(SimVabState *vab, double dy_m) {
    if (!vab) return;
    double max_h = fmax(vab->report.total_height_m + 14.0, 45.0);
    if (max_h > 180.0) max_h = 180.0;
    vab->cam_height_m += dy_m;
    if (vab->cam_height_m < 0.0)   vab->cam_height_m = 0.0;
    if (vab->cam_height_m > max_h) vab->cam_height_m = max_h;
}

void sim_vab_fit_camera(SimVabState *vab) {
    if (!vab) return;
    double h = fmax(vab->report.total_height_m, 6.0);
    double r = fmax(vab->report.max_radius_m, 1.5);
    vab->cam_height_m = h * 0.48;
    vab->cam_dist_m   = sim_clampf((float)(fmax(h * 1.15, r * 6.5) + 8.0), 14.0f, 165.0f);
    vab->cam_pitch    = 0.22;
    vab->cam_yaw      = 0.58;
}

void sim_vab_set_cam_view(SimVabState *vab, int32_t view_id) {
    if (!vab) return;
    double h = fmax(vab->report.total_height_m, 6.0);
    double r = fmax(vab->report.max_radius_m, 1.5);
    if (view_id == 0) { /* FIT WHOLE CRAFT */
        sim_vab_fit_camera(vab);
        sv_set_status(vab, SIM_TR("Camera: Fit Whole Craft", "Камера: Вся ракета"));
    } else if (view_id == 1) { /* FRONT ISO */
        vab->cam_yaw = 0.0; vab->cam_pitch = 0.14;
        vab->cam_height_m = h * 0.48;
        vab->cam_dist_m = sim_clampf((float)(h * 1.10 + 7.0), 14.0f, 165.0f);
        sv_set_status(vab, SIM_TR("Camera: Front Elevation", "Камера: Вид спереди"));
    } else if (view_id == 2) { /* SIDE */
        vab->cam_yaw = SIM_PI * 0.5; vab->cam_pitch = 0.14;
        vab->cam_height_m = h * 0.48;
        vab->cam_dist_m = sim_clampf((float)(h * 1.10 + 7.0), 14.0f, 165.0f);
        sv_set_status(vab, SIM_TR("Camera: Side Profile", "Камера: Вид сбоку"));
    } else if (view_id == 3) { /* TOP-DOWN SYMMETRY CHECK */
        vab->cam_pitch = 1.32;
        vab->cam_height_m = h * 0.65;
        vab->cam_dist_m = sim_clampf((float)(fmax(r * 7.5, h * 0.55) + 12.0), 14.0f, 145.0f);
        sv_set_status(vab, SIM_TR("Camera: Top Symmetry View", "Камера: Вид сверху"));
    } else if (view_id == 4) { /* ENGINES CLOSE-UP */
        vab->cam_yaw = 0.68; vab->cam_pitch = -0.18;
        vab->cam_height_m = 2.6;
        vab->cam_dist_m = sim_clampf((float)(r * 4.4 + 6.0), 9.0f, 36.0f);
        sv_set_status(vab, SIM_TR("Camera: Engine Bay Close-Up", "Камера: Отсек двигателей"));
    }
}

void sim_vab_step(SimVabState *vab, double dt_s) {
    if (!vab) return;
    if (vab->status_timer_s > 0.0f) {
        vab->status_timer_s -= (float)dt_s;
        if (vab->status_timer_s < 0.0f) vab->status_timer_s = 0.0f;
    }
    double tgt_g = vab->preview_gear_deployed ? 1.0 : 0.0;
    if (fabs(vab->preview_gear_deploy - tgt_g) > 1e-4) {
        double step_g = 1.25 * dt_s;
        if (vab->preview_gear_deploy < tgt_g) vab->preview_gear_deploy = fmin(tgt_g, vab->preview_gear_deploy + step_g);
        else                                  vab->preview_gear_deploy = fmax(tgt_g, vab->preview_gear_deploy - step_g);
        vab->mesh_dirty = true;
    }
    double tgt_s = vab->preview_solar_deployed ? 1.0 : 0.0;
    if (fabs(vab->preview_solar_deploy - tgt_s) > 1e-4) {
        double step_s = 0.85 * dt_s;
        if (vab->preview_solar_deploy < tgt_s) vab->preview_solar_deploy = fmin(tgt_s, vab->preview_solar_deploy + step_s);
        else                                   vab->preview_solar_deploy = fmax(tgt_s, vab->preview_solar_deploy - step_s);
        vab->mesh_dirty = true;
    }
    double tgt_c = vab->preview_chute_deployed ? 1.0 : 0.0;
    if (fabs(vab->preview_chute_deploy - tgt_c) > 1e-4) {
        double step_c = 1.40 * dt_s;
        if (vab->preview_chute_deploy < tgt_c) vab->preview_chute_deploy = fmin(tgt_c, vab->preview_chute_deploy + step_c);
        else                                   vab->preview_chute_deploy = fmax(tgt_c, vab->preview_chute_deploy - step_c);
        vab->mesh_dirty = true;
    }
}

static void sv_push_line(SimVertex *v, uint32_t *cnt, uint32_t max_v,
                         Vec3d a, Vec3d b, float r, float g, float bl) {
    if (*cnt + 2U > max_v) return;
    SimVertex *v0 = &v[(*cnt)++];
    SimVertex *v1 = &v[(*cnt)++];
    memset(v0, 0, sizeof(*v0));
    memset(v1, 0, sizeof(*v1));
    v0->pos[0] = (float)a.x; v0->pos[1] = (float)a.y; v0->pos[2] = (float)a.z;
    v1->pos[0] = (float)b.x; v1->pos[1] = (float)b.y; v1->pos[2] = (float)b.z;
    v0->color[0] = r; v0->color[1] = g; v0->color[2] = bl;
    v1->color[0] = r; v1->color[1] = g; v1->color[2] = bl;
}

static void sv_push_marker_sphere(SimVertex *v, uint32_t *cnt, uint32_t max_v,
                                  Vec3d c, double rad, float r, float g, float bl) {
    const int segs = 16;
    for (int i = 0; i < segs; ++i) {
        double a0 = 2.0 * SIM_PI * (double)i / (double)segs;
        double a1 = 2.0 * SIM_PI * (double)(i + 1) / (double)segs;
        double c0 = cos(a0) * rad, s0 = sin(a0) * rad;
        double c1 = cos(a1) * rad, s1 = sin(a1) * rad;
        sv_push_line(v, cnt, max_v, vec3d_add(c, vec3d_make(c0, 0, s0)), vec3d_add(c, vec3d_make(c1, 0, s1)), r, g, bl);
        sv_push_line(v, cnt, max_v, vec3d_add(c, vec3d_make(c0, s0, 0)), vec3d_add(c, vec3d_make(c1, s1, 0)), r, g, bl);
        sv_push_line(v, cnt, max_v, vec3d_add(c, vec3d_make(0, c0, s0)), vec3d_add(c, vec3d_make(0, c1, s1)), r, g, bl);
    }
    sv_push_line(v, cnt, max_v, vec3d_add(c, vec3d_make(-rad * 1.8, 0, 0)), vec3d_add(c, vec3d_make(rad * 1.8, 0, 0)), r, g, bl);
    sv_push_line(v, cnt, max_v, vec3d_add(c, vec3d_make(0, -rad * 1.8, 0)), vec3d_add(c, vec3d_make(0, rad * 1.8, 0)), r, g, bl);
    sv_push_line(v, cnt, max_v, vec3d_add(c, vec3d_make(0, 0, -rad * 1.8)), vec3d_add(c, vec3d_make(0, 0, rad * 1.8)), r, g, bl);
}

static Vec3d sv_craft_to_hangar(const SimVabState *vab, Vec3d p) {
    if (vab->mode == SIM_VAB_MODE_SPH) {
        return vec3d_make(p.x, 2.5 - p.z, p.y);
    }
    return p;
}

uint32_t sim_vab_fill_overlay_lines(const SimVabState *vab, SimVertex *out_verts, uint32_t max_verts) {
    if (!vab || !out_verts || max_verts < 64) return 0;
    uint32_t cnt = 0;

    /* 1. Hangar Floor Engineering Grid (60m x 60m, 5m spacing) */
    for (int g = -6; g <= 6; ++g) {
        double p = (double)g * 5.0;
        float br = (g == 0) ? 0.34f : 0.16f;
        sv_push_line(out_verts, &cnt, max_verts, vec3d_make(p, 0.0, -30.0), vec3d_make(p, 0.0, 30.0), br, br * 1.3f, br * 1.7f);
        sv_push_line(out_verts, &cnt, max_verts, vec3d_make(-30.0, 0.0, p), vec3d_make(30.0, 0.0, p), br, br * 1.3f, br * 1.7f);
    }

    double mrad = fmax(0.85, vab->report.max_radius_m * 0.45);
    /* 2. Center of Mass (Yellow sphere + crosshair) */
    if (vab->show_com && vab->report.has_com) {
        Vec3d c = sv_craft_to_hangar(vab, vab->report.com_m);
        sv_push_marker_sphere(out_verts, &cnt, max_verts, c, mrad, 1.00f, 0.88f, 0.12f);
    }
    /* 3. Center of Lift / Aero Pressure (Cyan sphere + lift arrow) */
    if (vab->show_col && vab->report.has_col) {
        Vec3d c = sv_craft_to_hangar(vab, vab->report.col_m);
        sv_push_marker_sphere(out_verts, &cnt, max_verts, c, mrad * 0.90, 0.16f, 0.88f, 1.00f);
        Vec3d tip = (vab->mode == SIM_VAB_MODE_SPH)
                        ? vec3d_add(c, vec3d_make(0.0, mrad * 3.5, 0.0))
                        : vec3d_add(c, vec3d_make(mrad * 3.2, 0.0, 0.0));
        sv_push_line(out_verts, &cnt, max_verts, c, tip, 0.16f, 0.96f, 1.00f);
    }
    /* 4. Center of Thrust (Magenta sphere + thrust vector arrow) */
    if (vab->show_cot && vab->report.has_cot) {
        Vec3d c = sv_craft_to_hangar(vab, vab->report.cot_m);
        sv_push_marker_sphere(out_verts, &cnt, max_verts, c, mrad * 0.82, 1.00f, 0.24f, 0.84f);
        Vec3d tip = sv_craft_to_hangar(vab, vec3d_add(vab->report.cot_m, vec3d_make(0.0, mrad * 4.5, 0.0)));
        sv_push_line(out_verts, &cnt, max_verts, c, tip, 1.00f, 0.28f, 0.88f);
    }

    /* 5. 3D Vertical Height Scale Ruler (5m minor ticks, 10m major ticks + craft top-height laser!) */
    if (vab->show_ruler && vab->mode == SIM_VAB_MODE_VAB) {
        double rx_r = fmax(vab->report.max_radius_m + 3.5, 6.5);
        double max_rh = fmax(ceil(vab->report.total_height_m / 10.0) * 10.0 + 10.0, 30.0);
        if (max_rh > 130.0) max_rh = 130.0;
        sv_push_line(out_verts, &cnt, max_verts, vec3d_make(rx_r, 0.0, 0.0), vec3d_make(rx_r, max_rh, 0.0), 0.24f, 0.56f, 0.72f);
        for (int hm = 0; hm <= (int)max_rh; hm += 5) {
            bool maj = ((hm % 10) == 0);
            double tk = maj ? 1.35 : 0.65;
            sv_push_line(out_verts, &cnt, max_verts,
                         vec3d_make(rx_r - tk, (double)hm, 0.0), vec3d_make(rx_r + tk * 0.4, (double)hm, 0.0),
                         maj ? 0.36f : 0.20f, maj ? 0.82f : 0.48f, maj ? 0.96f : 0.64f);
        }
        if (vab->report.total_height_m > 0.5) {
            double th = vab->report.total_height_m;
            sv_push_line(out_verts, &cnt, max_verts,
                         vec3d_make(-rx_r * 0.5, th, 0.0), vec3d_make(rx_r + 1.5, th, 0.0),
                         0.28f, 0.96f, 0.56f);
        }
    }

    /* 6. Selected Part 3D Highlight Cage + KSP-Style 3D Axis Gizmo (Y-Shift Green, Radial Cyan) */
    if (vab->selected_part >= 0 && vab->selected_part < vab->part_count) {
        const SimVabPart *sp = &vab->parts[vab->selected_part];
        double r_hi = fmax((double)sp->spec.radial_offset_m + (double)fmaxf(sp->spec.radius_m, sp->spec.top_radius_m) + 0.38, 0.90);
        double y0 = (double)sp->spec.y_bottom_m;
        double y1 = y0 + fmax((double)sp->spec.height_m, 0.45);
        double ym = 0.5 * (y0 + y1);
        const int segs = 24;
        for (int i = 0; i < segs; ++i) {
            double a0 = 2.0 * SIM_PI * (double)i / (double)segs;
            double a1 = 2.0 * SIM_PI * (double)(i + 1) / (double)segs;
            Vec3d b0 = sv_craft_to_hangar(vab, vec3d_make(cos(a0) * r_hi, y0, sin(a0) * r_hi));
            Vec3d b1 = sv_craft_to_hangar(vab, vec3d_make(cos(a1) * r_hi, y0, sin(a1) * r_hi));
            Vec3d t0 = sv_craft_to_hangar(vab, vec3d_make(cos(a0) * r_hi, y1, sin(a0) * r_hi));
            Vec3d t1 = sv_craft_to_hangar(vab, vec3d_make(cos(a1) * r_hi, y1, sin(a1) * r_hi));
            sv_push_line(out_verts, &cnt, max_verts, b0, b1, 0.24f, 0.96f, 1.00f);
            sv_push_line(out_verts, &cnt, max_verts, t0, t1, 0.24f, 0.96f, 1.00f);
            if ((i % 6) == 0) {
                sv_push_line(out_verts, &cnt, max_verts, b0, t0, 0.16f, 0.76f, 0.98f);
            }
        }
        /* 3D Vertical Gizmo Arrows (+Y / -Y in bright emerald green) & Radial Resize Arrow (+X in warm gold) */
        double g_len = fmax(r_hi * 0.85, 1.8);
        Vec3d g_c  = sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.4, ym, 0.0));
        Vec3d g_up = sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.4, ym + g_len, 0.0));
        Vec3d g_dn = sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.4, ym - g_len, 0.0));
        Vec3d g_rt = sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.4 + g_len, ym, 0.0));
        sv_push_line(out_verts, &cnt, max_verts, g_dn, g_up, 0.22f, 0.98f, 0.44f);
        sv_push_line(out_verts, &cnt, max_verts, g_up, sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.05, ym + g_len - 0.55, 0.0)), 0.22f, 0.98f, 0.44f);
        sv_push_line(out_verts, &cnt, max_verts, g_up, sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.75, ym + g_len - 0.55, 0.0)), 0.22f, 0.98f, 0.44f);
        sv_push_line(out_verts, &cnt, max_verts, g_dn, sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.05, ym - g_len + 0.55, 0.0)), 0.22f, 0.98f, 0.44f);
        sv_push_line(out_verts, &cnt, max_verts, g_dn, sv_craft_to_hangar(vab, vec3d_make(r_hi + 0.75, ym - g_len + 0.55, 0.0)), 0.22f, 0.98f, 0.44f);

        sv_push_line(out_verts, &cnt, max_verts, g_c, g_rt, 1.00f, 0.76f, 0.16f);
        sv_push_line(out_verts, &cnt, max_verts, g_rt, sv_craft_to_hangar(vab, vec3d_make(r_hi + g_len - 0.15, ym + 0.35, 0.0)), 1.00f, 0.76f, 0.16f);
        sv_push_line(out_verts, &cnt, max_verts, g_rt, sv_craft_to_hangar(vab, vec3d_make(r_hi + g_len - 0.15, ym - 0.35, 0.0)), 1.00f, 0.76f, 0.16f);

        /* Symmetry Radial Spokes for multi-symmetry attachments (2X/4X/6X/8X) */
        if (sp->spec.symmetry > 1 && sp->spec.radial_offset_m > 0.1f) {
            for (int s = 0; s < sp->spec.symmetry; ++s) {
                double sa = 2.0 * SIM_PI * (double)s / (double)sp->spec.symmetry;
                Vec3d p0 = sv_craft_to_hangar(vab, vec3d_make(0.0, ym, 0.0));
                Vec3d p1 = sv_craft_to_hangar(vab, vec3d_make(cos(sa) * sp->spec.radial_offset_m, ym, sin(sa) * sp->spec.radial_offset_m));
                sv_push_line(out_verts, &cnt, max_verts, p0, p1, 0.98f, 0.62f, 0.18f);
            }
        }
    }

    return cnt;
}

/* ============================================================================
 * Interactive GPU HUD for 3D Hangar VAB / SPH
 * ============================================================================ */

static uint32_t sv_collect_cat_indices(const SimModManager *mods, SimPartCategory cat,
                                       uint32_t *out_idx, uint32_t max_out) {
    if (!mods) return 0;
    uint32_t n = 0;
    for (uint32_t i = 0; i < mods->catalog_count && n < max_out; ++i) {
        if (mods->catalog[i].category == cat) out_idx[n++] = i;
    }
    return n;
}

static const char *sv_cat_label(SimPartCategory cat) {
    if (!sim_lang_is_ru()) return sim_part_category_name(cat);
    switch (cat) {
    case SIM_CAT_PODS:       return "КАПС";
    case SIM_CAT_FUEL:       return "БАКИ";
    case SIM_CAT_ENGINES:    return "ДВИГ";
    case SIM_CAT_STRUCTURAL: return "СТРУК";
    case SIM_CAT_AERO_GROUND:     return "АЭРО";
    case SIM_CAT_CONTROL:         return "УПР";
    case SIM_CAT_UTILITY_SCIENCE: return "УТИЛ";
    default:                 return "ПРОЧ";
    }
}



float sim_vab_get_cam_y_01(const SimVabState *vab) {
    if (!vab) return 0.5f;
    double max_h = fmax(vab->report.total_height_m + 8.0, 24.0);
    if (max_h > 180.0) max_h = 180.0;
    double t = 1.0 - (vab->cam_height_m / max_h);
    return sim_clampf((float)t, 0.0f, 1.0f);
}

void sim_vab_set_cam_y_01(SimVabState *vab, float pos_01) {
    if (!vab) return;
    double max_h = fmax(vab->report.total_height_m + 8.0, 24.0);
    if (max_h > 180.0) max_h = 180.0;
    float p = sim_clampf(pos_01, 0.0f, 1.0f);
    vab->cam_height_m = (1.0 - (double)p) * max_h;
}

void sim_vab_get_list_scrollbars(float win_w, float win_h,
                                 float out_cat_rect[4], float out_parts_rect[4]) {
    float lx = 10.0f, ly = 58.0f, lw = 294.0f, lh = win_h - 68.0f;
    float list_y = ly + 92.0f, tools_h = 146.0f;
    float cat_h = fmaxf(lh - 92.0f - tools_h - 10.0f, 60.0f);
    if (out_cat_rect) {
        out_cat_rect[0] = lx + lw - 16.0f;
        out_cat_rect[1] = list_y;
        out_cat_rect[2] = 12.0f;
        out_cat_rect[3] = cat_h;
    }

    float rw = 294.0f, rx = win_w - rw - 10.0f, ry = 58.0f, rh = win_h - 68.0f;
    float eng_h = 204.0f;
    float prt_h = fmaxf(rh - 30.0f - eng_h - 4.0f, 60.0f);
    if (out_parts_rect) {
        out_parts_rect[0] = rx + rw - 16.0f;
        out_parts_rect[1] = ry + 28.0f;
        out_parts_rect[2] = 12.0f;
        out_parts_rect[3] = prt_h;
    }
}

void sim_vab_set_catalog_scroll_01(SimVabState *vab, const SimModManager *mods, float win_h, float pos_01) {
    if (!vab || !mods) return;
    uint32_t cat_idxs[SIM_MODS_MAX_PARTS];
    uint32_t cat_cnt = sv_collect_cat_indices(mods, vab->active_cat, cat_idxs, SIM_MODS_MAX_PARTS);
    float lh = win_h - 68.0f, tools_h = 146.0f;
    int max_rows = (int)((lh - 92.0f - tools_h - 8.0f) / 42.0f);
    if (max_rows < 3) max_rows = 3;
    int max_scroll = (int)cat_cnt - max_rows;
    if (max_scroll <= 0) { vab->catalog_scroll = 0; return; }
    float p = sim_clampf(pos_01, 0.0f, 1.0f);
    vab->catalog_scroll = (int)floorf(p * (float)max_scroll + 0.5f);
    if (vab->catalog_scroll < 0) vab->catalog_scroll = 0;
    if (vab->catalog_scroll > max_scroll) vab->catalog_scroll = max_scroll;
}

void sim_vab_set_parts_scroll_01(SimVabState *vab, float win_h, float pos_01) {
    if (!vab) return;
    float rh = win_h - 68.0f, eng_h = 204.0f;
    int max_p = (int)((rh - 30.0f - eng_h) / 26.0f);
    if (max_p < 4) max_p = 4;
    int max_scroll = vab->part_count - max_p;
    if (max_scroll <= 0) { vab->parts_scroll = 0; return; }
    float p = sim_clampf(pos_01, 0.0f, 1.0f);
    vab->parts_scroll = (int)floorf(p * (float)max_scroll + 0.5f);
    if (vab->parts_scroll < 0) vab->parts_scroll = 0;
    if (vab->parts_scroll > max_scroll) vab->parts_scroll = max_scroll;
}

/* Crisp procedural 2D technical preview icon for every part in the VAB/SPH catalog */
static void sv_draw_part_icon(SimHudGpuBatch *b, const SimPartCatalogEntry *pe,
                              float ix, float iy, float iw, float ih) {
    if (!b || !pe) return;
    /* Blueprint frame background */
    sim_hud_gpu_rect(b, ix, iy, iw, ih, 0.03f, 0.06f, 0.11f, 0.96f);
    sim_hud_gpu_rect(b, ix, iy, iw, 1.0f, 0.22f, 0.44f, 0.64f, 0.72f);
    sim_hud_gpu_rect(b, ix, iy + ih - 1.0f, iw, 1.0f, 0.22f, 0.44f, 0.64f, 0.55f);

    float cx = ix + iw * 0.5f;
    float cy = iy + ih * 0.5f;
    float cr = pe->spec.color[0], cg = pe->spec.color[1], cb = pe->spec.color[2];
    SimPartType pt = pe->spec.type;

    if (pt == SIM_PART_CAPSULE) {
        if (strcmp(pe->id, "probe_okto") == 0) {
            /* Golden octagonal probe core + tiny telemetry dish */
            sim_hud_gpu_rect(b, cx - 7.0f, cy - 5.0f, 14.0f, 12.0f, 0.88f, 0.72f, 0.20f, 1.0f);
            sim_hud_gpu_rect(b, cx - 5.0f, cy - 3.0f, 10.0f, 8.0f,  0.18f, 0.22f, 0.28f, 1.0f);
            sim_hud_gpu_line(b, cx, cy - 5.0f, cx, iy + 4.0f, 1.8f, 0.78f, 0.86f, 0.94f, 1.0f);
            sim_hud_gpu_ring(b, cx, iy + 5.5f, 3.0f, 1.4f, 10, 0.40f, 0.92f, 1.00f, 1.0f);
        } else if (strcmp(pe->id, "pod_lander") == 0) {
            /* Gold-MLI lunar lander cabin + rectangular visor */
            sim_hud_gpu_rect(b, cx - 9.0f, cy - 7.0f, 18.0f, 15.0f, 0.86f, 0.70f, 0.22f, 1.0f);
            sim_hud_gpu_rect(b, cx - 6.0f, cy - 4.0f, 12.0f, 5.0f,  0.10f, 0.22f, 0.34f, 1.0f);
            sim_hud_gpu_rect(b, cx - 5.0f, iy + 5.0f, 10.0f, 3.0f,  0.65f, 0.68f, 0.74f, 1.0f);
        } else if (strcmp(pe->id, "cockpit_sph") == 0) {
            /* Sleek pointed spaceplane nosecone + angled glass canopy */
            sim_hud_gpu_rect(b, cx - 8.0f, cy + 1.0f, 16.0f, 10.0f, 0.90f, 0.92f, 0.95f, 1.0f);
            sim_hud_gpu_rect(b, cx - 6.0f, cy - 5.0f, 12.0f, 6.0f,  0.86f, 0.89f, 0.93f, 1.0f);
            sim_hud_gpu_rect(b, cx - 3.5f, cy - 10.0f, 7.0f, 5.0f,  0.82f, 0.86f, 0.92f, 1.0f);
            sim_hud_gpu_rect(b, cx - 5.0f, cy - 3.0f, 10.0f, 4.5f,  0.10f, 0.28f, 0.46f, 1.0f);
        } else {
            /* Classic Apollo / Orion tapered command capsule + heatshield base + window */
            sim_hud_gpu_rect(b, cx - 10.0f, cy + 5.0f,  20.0f, 4.5f, 0.20f, 0.21f, 0.24f, 1.0f);
            sim_hud_gpu_rect(b, cx - 9.0f,  cy - 1.0f,  18.0f, 6.0f, cr, cg, cb, 1.0f);
            sim_hud_gpu_rect(b, cx - 6.5f,  cy - 6.5f,  13.0f, 5.5f, cr * 0.96f, cg * 0.96f, cb * 0.98f, 1.0f);
            sim_hud_gpu_rect(b, cx - 4.0f,  cy - 10.5f, 8.0f,  4.0f, 0.56f, 0.60f, 0.66f, 1.0f);
            sim_hud_gpu_rect(b, cx - 2.5f,  cy - 4.0f,  5.0f,  3.5f, 0.08f, 0.20f, 0.34f, 1.0f);
        }
    } else if (pt == SIM_PART_TANK) {
        if (pe->is_science) {
            /* Science Bay with glowing instrument LEDs */
            sim_hud_gpu_rect(b, cx - 8.5f, cy - 9.0f, 17.0f, 18.0f, 0.82f, 0.68f, 0.24f, 1.0f);
            sim_hud_gpu_rect(b, cx - 6.0f, cy - 6.0f, 12.0f, 12.0f, 0.12f, 0.16f, 0.22f, 1.0f);
            sim_hud_gpu_rect(b, cx - 4.0f, cy - 3.0f, 3.0f,  3.0f,  0.22f, 0.95f, 0.52f, 1.0f);
            sim_hud_gpu_rect(b, cx + 1.0f, cy - 3.0f, 3.0f,  3.0f,  0.24f, 0.82f, 1.00f, 1.0f);
            sim_hud_gpu_rect(b, cx - 4.0f, cy + 2.0f, 8.0f,  2.0f,  0.96f, 0.72f, 0.18f, 1.0f);
        } else if (pe->spec.radius_m > pe->spec.top_radius_m + 0.08f) {
            /* Tapered fuel adapter cone */
            sim_hud_gpu_rect(b, cx - 10.5f, cy + 3.0f, 21.0f, 7.0f, cr, cg, cb, 1.0f);
            sim_hud_gpu_rect(b, cx - 8.0f,  cy - 3.0f, 16.0f, 6.0f, cr * 0.94f, cg * 0.94f, cb * 0.96f, 1.0f);
            sim_hud_gpu_rect(b, cx - 5.5f,  cy - 9.0f, 11.0f, 6.0f, cr * 0.90f, cg * 0.90f, cb * 0.94f, 1.0f);
            sim_hud_gpu_rect(b, cx - 10.5f, cy + 8.5f, 21.0f, 2.0f, 0.42f, 0.46f, 0.52f, 1.0f);
        } else {
            /* Propellant tank scaled subtly by diameter */
            float tw = (pe->spec.radius_m >= 1.7f) ? 20.0f : ((pe->spec.radius_m >= 1.1f) ? 16.0f : ((pe->spec.radius_m >= 0.55f) ? 12.0f : 9.0f));
            float th = (pe->spec.height_m >= 10.0f) ? 24.0f : ((pe->spec.height_m >= 3.0f) ? 19.0f : 13.0f);
            float tx = cx - tw * 0.5f, ty = cy - th * 0.5f;
            sim_hud_gpu_rect(b, tx, ty, tw, th, cr, cg, cb, 1.0f);
            /* Specular metallic highlight bar & end flanges */
            sim_hud_gpu_rect(b, tx + tw * 0.20f, ty + 2.0f, fmaxf(2.0f, tw * 0.18f), th - 4.0f, 1.0f, 1.0f, 1.0f, 0.24f);
            sim_hud_gpu_rect(b, tx - 0.5f, ty, tw + 1.0f, 2.2f, 0.44f, 0.48f, 0.54f, 1.0f);
            sim_hud_gpu_rect(b, tx - 0.5f, ty + th - 2.2f, tw + 1.0f, 2.2f, 0.44f, 0.48f, 0.54f, 1.0f);
            if (pe->monoprop_cap_kg > 1.0) {
                sim_hud_gpu_rect(b, tx, cy - 2.0f, tw, 4.0f, 0.96f, 0.78f, 0.14f, 1.0f);
            } else if (pe->xenon_cap_kg > 1.0) {
                sim_hud_gpu_rect(b, tx, cy - 2.0f, tw, 4.0f, 0.18f, 0.84f, 1.00f, 1.0f);
            } else {
                sim_hud_gpu_rect(b, tx, cy - 1.0f, tw, 2.0f, 0.14f, 0.18f, 0.24f, 0.65f);
            }
        }
    } else if (pt == SIM_PART_ENGINE) {
        if (pe->is_ion_engine) {
            sim_hud_gpu_rect(b, cx - 7.0f, cy - 8.0f, 14.0f, 11.0f, 0.54f, 0.58f, 0.65f, 1.0f);
            sim_hud_gpu_ring(b, cx, cy + 5.0f, 6.0f, 2.4f, 12, 0.22f, 0.88f, 1.00f, 1.0f);
            sim_hud_gpu_rect(b, cx - 3.0f, cy + 3.0f, 6.0f, 4.0f, 0.75f, 0.96f, 1.00f, 1.0f);
        } else if (strcmp(pe->id, "eng_cluster9") == 0) {
            /* 3-bell heavy cluster silhouette */
            sim_hud_gpu_rect(b, cx - 11.0f, iy + 5.0f, 22.0f, 5.0f, 0.24f, 0.26f, 0.30f, 1.0f);
            for (int k = -1; k <= 1; ++k) {
                float bx = cx + (float)k * 7.0f;
                sim_hud_gpu_rect(b, bx - 2.0f, iy + 10.0f, 4.0f, 6.0f, 0.42f, 0.44f, 0.48f, 1.0f);
                sim_hud_gpu_rect(b, bx - 3.2f, iy + 16.0f, 6.4f, 9.0f, 0.56f, 0.54f, 0.56f, 1.0f);
                sim_hud_gpu_rect(b, bx - 2.4f, iy + 23.0f, 4.8f, 2.2f, 1.00f, 0.52f, 0.14f, 0.95f);
            }
        } else {
            /* Standard / vacuum / nuclear parabolic nozzle bell */
            sim_hud_gpu_rect(b, cx - 8.0f, iy + 4.0f, 16.0f, 5.0f, 0.26f, 0.28f, 0.33f, 1.0f);
            sim_hud_gpu_rect(b, cx - 4.0f, iy + 9.0f, 8.0f,  5.0f, 0.44f, 0.46f, 0.50f, 1.0f);
            sim_hud_gpu_rect(b, cx - 6.5f, iy + 14.0f, 13.0f, 6.0f, 0.54f, 0.54f, 0.58f, 1.0f);
            sim_hud_gpu_rect(b, cx - 8.5f, iy + 20.0f, 17.0f, 6.0f, 0.40f, 0.40f, 0.45f, 1.0f);
            if ((strcmp(pe->id, "eng_nerv") == 0 || strcmp(pe->id, "eng_draco_ntp") == 0)) {
                sim_hud_gpu_rect(b, cx - 6.0f, iy + 10.0f, 12.0f, 3.0f, 0.96f, 0.82f, 0.14f, 1.0f);
            } else {
                sim_hud_gpu_rect(b, cx - 6.5f, iy + 24.5f, 13.0f, 2.2f, 1.00f, 0.50f, 0.12f, 0.95f);
            }
        }
    } else if (pt == SIM_PART_BOOSTER) {
        /* Tall orange SRB + white nosecone + black-white roll band + bottom nozzle */
        sim_hud_gpu_rect(b, cx - 3.5f, iy + 3.0f,  7.0f,  5.0f, 0.94f, 0.95f, 0.98f, 1.0f);
        sim_hud_gpu_rect(b, cx - 5.5f, iy + 8.0f,  11.0f, 15.0f, 0.86f, 0.34f, 0.14f, 1.0f);
        sim_hud_gpu_rect(b, cx - 5.5f, iy + 10.5f, 11.0f, 2.5f, 0.94f, 0.94f, 0.96f, 1.0f);
        sim_hud_gpu_rect(b, cx - 5.5f, iy + 13.0f, 5.5f,  2.5f, 0.12f, 0.13f, 0.15f, 1.0f);
        sim_hud_gpu_rect(b, cx - 4.0f, iy + 23.0f, 8.0f,  5.0f, 0.36f, 0.38f, 0.42f, 1.0f);
        sim_hud_gpu_rect(b, cx - 3.0f, iy + 26.5f, 6.0f,  2.0f, 1.00f, 0.56f, 0.14f, 1.0f);
    } else if (pt == SIM_PART_DECOUPLER) {
        if (pe->is_docking_port) {
            sim_hud_gpu_ring(b, cx, cy, 9.5f, 2.8f, 16, 0.72f, 0.78f, 0.84f, 1.0f);
            sim_hud_gpu_ring(b, cx, cy, 4.5f, 1.8f, 12, 0.34f, 0.78f, 0.96f, 1.0f);
        } else if (pe->torque_knm > 1.0) {
            sim_hud_gpu_rect(b, cx - 10.0f, cy - 6.0f, 20.0f, 12.0f, 0.22f, 0.24f, 0.28f, 1.0f);
            sim_hud_gpu_ring(b, cx, cy, 4.5f, 1.8f, 12, 0.24f, 0.92f, 1.00f, 1.0f);
        } else {
            /* Stage separator ring with yellow hazard band & upward separation chevron */
            sim_hud_gpu_rect(b, cx - 10.5f, cy - 5.0f, 21.0f, 11.0f, 0.24f, 0.26f, 0.30f, 1.0f);
            sim_hud_gpu_rect(b, cx - 10.5f, cy - 1.5f, 21.0f, 3.0f,  0.94f, 0.76f, 0.16f, 1.0f);
            sim_hud_gpu_line(b, cx - 4.0f, cy - 7.0f, cx, cy - 11.0f, 1.8f, 0.96f, 0.84f, 0.26f, 1.0f);
            sim_hud_gpu_line(b, cx + 4.0f, cy - 7.0f, cx, cy - 11.0f, 1.8f, 0.96f, 0.84f, 0.26f, 1.0f);
        }
    } else if (pt == SIM_PART_RADIAL_DECOUPLER) {
        /* Side hydraulic pylon + red pyro band + horizontal clamp bars */
        sim_hud_gpu_rect(b, cx - 4.0f, iy + 5.0f, 8.0f, 22.0f, 0.62f, 0.66f, 0.72f, 1.0f);
        sim_hud_gpu_rect(b, cx - 5.0f, cy - 2.5f, 10.0f, 5.0f, 0.88f, 0.22f, 0.16f, 1.0f);
        sim_hud_gpu_line(b, cx - 10.0f, iy + 9.0f,  cx + 10.0f, iy + 9.0f,  2.2f, 0.78f, 0.82f, 0.88f, 1.0f);
        sim_hud_gpu_line(b, cx - 10.0f, iy + 23.0f, cx + 10.0f, iy + 23.0f, 2.2f, 0.78f, 0.82f, 0.88f, 1.0f);
    } else if (pt == SIM_PART_HEAT_SHIELD) {
        /* Convex bronze-charcoal ablative shield dome + silver upper flange */
        sim_hud_gpu_rect(b, cx - 11.0f, cy - 4.0f, 22.0f, 4.0f, 0.64f, 0.68f, 0.74f, 1.0f);
        sim_hud_gpu_rect(b, cx - 11.5f, cy,        23.0f, 4.0f, 0.44f, 0.28f, 0.16f, 1.0f);
        sim_hud_gpu_rect(b, cx - 8.5f,  cy + 4.0f, 17.0f, 3.5f, 0.36f, 0.22f, 0.13f, 1.0f);
        sim_hud_gpu_rect(b, cx - 4.5f,  cy + 7.5f, 9.0f,  2.0f, 0.95f, 0.46f, 0.14f, 0.85f);
    } else if (pt == SIM_PART_FAIRING) {
        /* Tall white clamshell nose fairing with vertical split line */
        sim_hud_gpu_rect(b, cx - 9.0f, cy + 2.0f, 18.0f, 10.0f, 0.92f, 0.94f, 0.97f, 1.0f);
        sim_hud_gpu_rect(b, cx - 7.0f, cy - 4.0f, 14.0f, 6.0f,  0.90f, 0.92f, 0.96f, 1.0f);
        sim_hud_gpu_rect(b, cx - 4.0f, cy - 10.0f, 8.0f, 6.0f,  0.88f, 0.91f, 0.95f, 1.0f);
        sim_hud_gpu_line(b, cx, cy - 10.0f, cx, cy + 12.0f, 1.4f, 0.24f, 0.34f, 0.46f, 0.9f);
    } else if (pt == SIM_PART_LANDING_LEG) {
        /* White mounting housing + angled telescoping leg + V-brace + footpad */
        sim_hud_gpu_rect(b, ix + 5.0f, iy + 5.0f, 6.0f, 12.0f, 0.88f, 0.90f, 0.94f, 1.0f);
        sim_hud_gpu_line(b, ix + 9.0f, iy + 7.0f,  ix + 18.0f, iy + 17.0f, 3.0f, 0.28f, 0.32f, 0.38f, 1.0f);
        sim_hud_gpu_line(b, ix + 18.0f, iy + 17.0f, ix + 24.0f, iy + 25.0f, 2.0f, 0.76f, 0.80f, 0.86f, 1.0f);
        sim_hud_gpu_line(b, ix + 8.0f, iy + 18.0f, ix + 18.0f, iy + 17.0f, 1.6f, 0.62f, 0.68f, 0.76f, 1.0f);
        sim_hud_gpu_rect(b, ix + 19.0f, iy + 25.0f, 10.0f, 3.0f, 0.32f, 0.36f, 0.42f, 1.0f);
    } else if (pt == SIM_PART_SOLAR_PANEL) {
        /* White canister + sapphire-blue PV array grid with silver busbars */
        sim_hud_gpu_rect(b, ix + 3.0f, cy - 6.0f, 4.5f, 12.0f, 0.88f, 0.90f, 0.94f, 1.0f);
        sim_hud_gpu_rect(b, ix + 8.5f, cy - 7.0f, 20.5f, 14.0f, 0.08f, 0.24f, 0.62f, 1.0f);
        sim_hud_gpu_line(b, ix + 8.5f,  cy, ix + 29.0f, cy, 1.2f, 0.66f, 0.78f, 0.92f, 0.9f);
        sim_hud_gpu_line(b, ix + 15.0f, cy - 7.0f, ix + 15.0f, cy + 7.0f, 1.2f, 0.66f, 0.78f, 0.92f, 0.9f);
        sim_hud_gpu_line(b, ix + 22.0f, cy - 7.0f, ix + 22.0f, cy + 7.0f, 1.2f, 0.66f, 0.78f, 0.92f, 0.9f);
    } else if (pt == SIM_PART_DOCKING_PORT) {
        sim_hud_gpu_ring(b, cx, cy, 10.0f, 2.8f, 16, 0.78f, 0.82f, 0.88f, 1.0f);
        sim_hud_gpu_ring(b, cx, cy, 4.8f, 1.8f, 12, 0.28f, 0.80f, 0.98f, 1.0f);
        sim_hud_gpu_rect(b, cx - 1.5f, cy - 11.0f, 3.0f, 3.5f, 0.94f, 0.72f, 0.20f, 1.0f);
    } else if (pt == SIM_PART_SCIENCE_LAB) {
        sim_hud_gpu_rect(b, cx - 9.0f, cy - 10.0f, 18.0f, 20.0f, 0.88f, 0.91f, 0.95f, 1.0f);
        sim_hud_gpu_rect(b, cx - 9.0f, cy - 10.0f, 18.0f, 3.0f,  0.86f, 0.68f, 0.20f, 1.0f);
        sim_hud_gpu_rect(b, cx - 9.0f, cy + 7.0f,  18.0f, 3.0f,  0.86f, 0.68f, 0.20f, 1.0f);
        sim_hud_gpu_ring(b, cx, cy, 4.5f, 1.8f, 10, 0.16f, 0.68f, 0.94f, 1.0f);
    } else if (pt == SIM_PART_HAB_MODULE) {
        sim_hud_gpu_rect(b, cx - 9.5f, cy - 9.5f, 19.0f, 19.0f, 0.88f, 0.70f, 0.22f, 1.0f);
        sim_hud_gpu_rect(b, cx - 6.0f, cy - 6.0f, 12.0f, 12.0f, 0.90f, 0.92f, 0.96f, 1.0f);
        sim_hud_gpu_rect(b, cx - 3.5f, cy - 3.0f, 7.0f,  6.0f,  0.10f, 0.24f, 0.38f, 1.0f);
    } else if (pt == SIM_PART_RTG) {
        sim_hud_gpu_rect(b, cx - 5.0f, iy + 5.0f, 10.0f, 22.0f, 0.34f, 0.38f, 0.44f, 1.0f);
        sim_hud_gpu_rect(b, cx - 9.5f, iy + 9.0f,  19.0f, 2.4f, 0.94f, 0.70f, 0.18f, 1.0f);
        sim_hud_gpu_rect(b, cx - 9.5f, iy + 15.0f, 19.0f, 2.4f, 0.94f, 0.70f, 0.18f, 1.0f);
        sim_hud_gpu_rect(b, cx - 9.5f, iy + 21.0f, 19.0f, 2.4f, 0.94f, 0.70f, 0.18f, 1.0f);
    } else if (pt == SIM_PART_RCS_BLOCK) {
        sim_hud_gpu_rect(b, cx - 4.5f, cy - 4.5f, 9.0f, 9.0f, 0.72f, 0.76f, 0.82f, 1.0f);
        sim_hud_gpu_line(b, cx - 11.0f, cy, cx + 11.0f, cy, 2.4f, 0.88f, 0.92f, 0.96f, 1.0f);
        sim_hud_gpu_line(b, cx, cy - 11.0f, cx, cy + 11.0f, 2.4f, 0.88f, 0.92f, 0.96f, 1.0f);
    } else if (pt == SIM_PART_PARACHUTE) {
        /* Orange & white dome canopy + shroud lines + canister cap */
        sim_hud_gpu_rect(b, cx - 10.0f, iy + 5.0f, 20.0f, 7.0f, 0.92f, 0.38f, 0.14f, 1.0f);
        sim_hud_gpu_rect(b, cx - 4.0f,  iy + 5.0f, 8.0f,  7.0f, 0.96f, 0.96f, 0.98f, 1.0f);
        sim_hud_gpu_line(b, cx - 9.0f, iy + 12.0f, cx - 2.0f, iy + 23.0f, 1.2f, 0.85f, 0.88f, 0.94f, 0.95f);
        sim_hud_gpu_line(b, cx + 9.0f, iy + 12.0f, cx + 2.0f, iy + 23.0f, 1.2f, 0.85f, 0.88f, 0.94f, 0.95f);
        sim_hud_gpu_rect(b, cx - 4.5f, iy + 23.0f, 9.0f, 4.5f, 0.76f, 0.28f, 0.12f, 1.0f);
    } else {
        /* SIM_PART_FIN variants: RCS block, RTG, GridFin, Delta Wing, Tail Fin */
        if (strncmp(pe->id, "rcs_", 4) == 0) {
            sim_hud_gpu_rect(b, cx - 4.5f, cy - 4.5f, 9.0f, 9.0f, 0.68f, 0.72f, 0.78f, 1.0f);
            sim_hud_gpu_line(b, cx - 11.0f, cy, cx + 11.0f, cy, 2.4f, 0.85f, 0.90f, 0.95f, 1.0f);
            sim_hud_gpu_line(b, cx, cy - 11.0f, cx, cy + 11.0f, 2.4f, 0.85f, 0.90f, 0.95f, 1.0f);
        } else if (strcmp(pe->id, "power_rtg") == 0) {
            sim_hud_gpu_rect(b, cx - 5.5f, iy + 5.0f, 11.0f, 22.0f, 0.36f, 0.40f, 0.46f, 1.0f);
            sim_hud_gpu_rect(b, cx - 9.0f, iy + 9.0f,  18.0f, 2.5f, 0.92f, 0.68f, 0.18f, 1.0f);
            sim_hud_gpu_rect(b, cx - 9.0f, iy + 15.0f, 18.0f, 2.5f, 0.92f, 0.68f, 0.18f, 1.0f);
            sim_hud_gpu_rect(b, cx - 9.0f, iy + 21.0f, 18.0f, 2.5f, 0.92f, 0.68f, 0.18f, 1.0f);
        } else if (strcmp(pe->id, "aero_gridfin") == 0) {
            sim_hud_gpu_rect(b, cx - 9.0f, cy - 9.0f, 18.0f, 18.0f, 0.22f, 0.25f, 0.30f, 1.0f);
            for (int k = -1; k <= 1; ++k) {
                sim_hud_gpu_line(b, cx - 9.0f, cy + (float)k * 5.0f, cx + 9.0f, cy + (float)k * 5.0f, 1.4f, 0.72f, 0.76f, 0.84f, 1.0f);
                sim_hud_gpu_line(b, cx + (float)k * 5.0f, cy - 9.0f, cx + (float)k * 5.0f, cy + 9.0f, 1.4f, 0.72f, 0.76f, 0.84f, 1.0f);
            }
        } else if (strcmp(pe->id, "aero_wing") == 0) {
            sim_hud_gpu_line(b, ix + 5.0f, iy + 6.0f,  ix + 26.0f, iy + 24.0f, 4.5f, 0.90f, 0.92f, 0.96f, 1.0f);
            sim_hud_gpu_line(b, ix + 5.0f, iy + 24.0f, ix + 26.0f, iy + 24.0f, 4.0f, 0.76f, 0.80f, 0.86f, 1.0f);
            sim_hud_gpu_rect(b, ix + 5.0f, iy + 11.0f, 11.0f, 13.0f, 0.86f, 0.89f, 0.94f, 1.0f);
        } else {
            /* Swept tail stabilizer fin */
            sim_hud_gpu_line(b, ix + 8.0f, iy + 6.0f,  ix + 23.0f, iy + 22.0f, 4.0f, 0.34f, 0.38f, 0.46f, 1.0f);
            sim_hud_gpu_rect(b, ix + 8.0f, iy + 12.0f, 9.0f, 14.0f, 0.24f, 0.28f, 0.34f, 1.0f);
            sim_hud_gpu_line(b, ix + 8.0f, iy + 25.0f, ix + 24.0f, iy + 23.0f, 2.5f, 0.62f, 0.68f, 0.76f, 1.0f);
        }
    }
}

void sim_vab_append_hud(const SimVabState *vab, const SimModManager *mods,
                        SimHudGpuBatch *batch, float win_w, float win_h) {
    if (!vab || !vab->open || !batch || win_w < 640.0f || win_h < 400.0f) return;

    float ar = mods ? mods->active_ui_theme.accent_rgb[0] : 0.22f;
    float ag = mods ? mods->active_ui_theme.accent_rgb[1] : 0.72f;
    float ab = mods ? mods->active_ui_theme.accent_rgb[2] : 0.98f;

    /* 1. Top Hangar Toolbar */
    sim_hud_gpu_panel(batch, 10.0f, 8.0f, win_w - 20.0f, 42.0f, ar, ag, ab);

    /* Mode toggle button [VAB / SPH] */
    bool is_sph = (vab->mode == SIM_VAB_MODE_SPH);
    sim_hud_gpu_rect(batch, 18.0f, 14.0f, 86.0f, 28.0f, is_sph ? 0.16f : 0.12f, is_sph ? 0.36f : 0.30f, is_sph ? 0.52f : 0.46f, 0.92f);
    sim_hud_gpu_text(batch, 24.0f, 21.0f, 12.5f, 0.96f, 0.98f, 1.00f, 1.0f,
                     is_sph ? SIM_TR("MODE:SPH", "РЕЖ:АВИА") : SIM_TR("MODE:VAB", "РЕЖ:РАК"));

    /* Clickable Craft Name Input Field (KSP Rename) */
    sim_hud_gpu_rect(batch, 110.0f, 14.0f, 226.0f, 28.0f,
                     vab->editing_name ? 0.14f : 0.06f,
                     vab->editing_name ? 0.32f : 0.10f,
                     vab->editing_name ? 0.46f : 0.16f, 0.92f);
    char title_buf[96];
    if (vab->editing_name) {
        snprintf(title_buf, sizeof(title_buf), "%s_", vab->craft_name);
    } else {
        snprintf(title_buf, sizeof(title_buf), "%.18s (%d)", vab->craft_name, vab->part_count);
    }
    sim_hud_gpu_text(batch, 118.0f, 21.0f, 13.0f,
                     vab->editing_name ? 0.45f : 0.94f,
                     vab->editing_name ? 1.00f : 0.98f,
                     1.00f, 1.0f, title_buf);

    /* Top-right Action Buttons: [NEW] [PRESET] [SELENA-2] [LOAD] [SAVE] [LAUNCH] [EXIT] */
    const char *btns_en[7] = { "NEW",   "PRESET", "MOON-RKT", "LOAD", "SAVE", "LAUNCH", "EXIT" };
    const char *btns_ru[7] = { "НОВ",   "ПРЕСЕТ", "СЕЛЕНА-2", "ЗАГР", "СОХР", "ПУСК",   "ВЫХОД" };
    const char **btns = sim_lang_is_ru() ? btns_ru : btns_en;
    float bw[7] = { 58.0f, 76.0f, 94.0f, 64.0f, 64.0f, 96.0f, 68.0f };
    float tot_bw = 0.0f;
    for (int i = 0; i < 7; ++i) tot_bw += bw[i] + 5.0f;
    float bx = win_w - tot_bw - 14.0f;

    for (int i = 0; i < 7; ++i) {
        float cr = (i == 5) ? 0.12f : ((i == 6) ? 0.46f : ((i == 2) ? 0.24f : 0.10f));
        float cg = (i == 5) ? 0.56f : ((i == 6) ? 0.14f : ((i == 2) ? 0.32f : 0.18f));
        float cb = (i == 5) ? 0.24f : ((i == 6) ? 0.14f : ((i == 2) ? 0.52f : 0.30f));
        sim_hud_gpu_rect(batch, bx, 14.0f, bw[i], 28.0f, cr, cg, cb, 0.94f);
        sim_hud_gpu_text(batch, bx + 8.0f, 21.0f, 12.5f, 0.96f, 0.98f, 1.00f, 1.0f, btns[i]);
        bx += bw[i] + 5.0f;
    }

    /* 2. Left Panel: Quick-Build Strip + 7 Categories + Scrollable Catalog + Tools */
    float lx = 10.0f, ly = 58.0f, lw = 294.0f, lh = win_h - 68.0f;
    sim_hud_gpu_panel(batch, lx, ly, lw, lh, ar, ag, ab);

    /* Easy Builder Quick-Action Bar: [+STG] [FIX] [UNDO] [REDO] */
    sim_hud_gpu_rect(batch, lx + 6.0f,   ly + 6.0f, 76.0f, 26.0f, 0.12f, 0.46f, 0.28f, 0.95f);
    sim_hud_gpu_text(batch, lx + 11.0f,  ly + 12.5f, 10.8f, 0.96f, 1.00f, 0.96f, 1.0f, SIM_TR("+STAGE", "+СТУП"));
    sim_hud_gpu_rect(batch, lx + 86.0f,  ly + 6.0f, 74.0f, 26.0f, 0.36f, 0.28f, 0.10f, 0.95f);
    sim_hud_gpu_text(batch, lx + 92.0f,  ly + 12.5f, 10.8f, 1.00f, 0.94f, 0.65f, 1.0f, SIM_TR("FIX", "ФИКС"));
    sim_hud_gpu_rect(batch, lx + 164.0f, ly + 6.0f, 60.0f, 26.0f, 0.14f, 0.18f, 0.28f, 0.95f);
    sim_hud_gpu_text(batch, lx + 170.0f, ly + 12.5f, 10.6f, 0.90f, 0.95f, 1.00f, 1.0f, SIM_TR("UNDO", "ОТМ"));
    sim_hud_gpu_rect(batch, lx + 228.0f, ly + 6.0f, 60.0f, 26.0f, 0.14f, 0.22f, 0.32f, 0.95f);
    sim_hud_gpu_text(batch, lx + 234.0f, ly + 12.5f, 10.6f, 0.90f, 0.95f, 1.00f, 1.0f, SIM_TR("REDO", "ПОВТ"));

    /* Category tabs (2 rows: 4 + 3) */
    for (int c = 0; c < (int)SIM_CAT_COUNT; ++c) {
        float tx = lx + 6.0f + (float)(c % 4) * 71.0f;
        float ty = ly + 38.0f + (float)(c / 4) * 25.0f;
        bool act = ((int)vab->active_cat == c);
        sim_hud_gpu_rect(batch, tx, ty, 68.0f, 22.0f,
                         act ? ar * 0.65f : 0.08f, act ? ag * 0.65f : 0.11f, act ? ab * 0.65f : 0.17f, 0.92f);
        sim_hud_gpu_text(batch, tx + 4.0f, ty + 5.0f, 10.5f, 0.95f, 0.98f, 1.00f, 1.0f,
                         sv_cat_label((SimPartCategory)c));
    }

    /* Catalog scroll buttons (< / >) in empty 8th slot of category grid */
    uint32_t cat_idxs[SIM_MODS_MAX_PARTS];
    uint32_t cat_cnt = sv_collect_cat_indices(mods, vab->active_cat, cat_idxs, SIM_MODS_MAX_PARTS);
    sim_hud_gpu_rect(batch, lx + 219.0f, ly + 63.0f, 32.0f, 22.0f, 0.12f, 0.20f, 0.30f, 0.94f);
    sim_hud_gpu_text(batch, lx + 230.0f, ly + 68.0f, 11.5f, 0.95f, 0.98f, 1.0f, 1.0f, "<");
    sim_hud_gpu_rect(batch, lx + 255.0f, ly + 63.0f, 32.0f, 22.0f, 0.12f, 0.20f, 0.30f, 0.94f);
    sim_hud_gpu_text(batch, lx + 266.0f, ly + 68.0f, 11.5f, 0.95f, 0.98f, 1.0f, 1.0f, ">");

    /* Part list inside active category */
    float list_y = ly + 92.0f;
    float tools_h = 146.0f;
    int max_rows = (int)((lh - 92.0f - tools_h - 8.0f) / 42.0f);
    if (max_rows < 3) max_rows = 3;

    for (int r = 0; r < max_rows; ++r) {
        int idx = vab->catalog_scroll + r;
        if (idx < 0 || (uint32_t)idx >= cat_cnt) break;
        const SimPartCatalogEntry *pe = &mods->catalog[cat_idxs[idx]];
        float ry = list_y + (float)r * 42.0f;
        sim_hud_gpu_rect(batch, lx + 8.0f, ry, lw - 28.0f, 38.0f, 0.07f, 0.11f, 0.17f, 0.88f);
        sv_draw_part_icon(batch, pe, lx + 11.0f, ry + 3.0f, 32.0f, 32.0f);
        char short_title[28];
        snprintf(short_title, sizeof(short_title), "%.19s", pe->title);
        sim_hud_gpu_text(batch, lx + 47.0f, ry + 5.0f, 11.3f, 0.94f, 0.98f, 1.00f, 1.0f, short_title);

        char sub[72];
        if (pe->spec.thrust_vac_n > 1.0) {
            snprintf(sub, sizeof(sub), "%.0f%s Isp:%.0f %.1f%s",
                     pe->spec.thrust_vac_n * 1e-3, SIM_TR("kN", "кН"), pe->spec.isp_vac_s,
                     (pe->spec.dry_mass_kg + pe->spec.fuel_cap_kg) * 1e-3, SIM_TR("t", "т"));
        } else if (pe->spec.fuel_cap_kg > 1.0) {
            snprintf(sub, sizeof(sub), "%s:%.1f%s %s:%.1f%s",
                     SIM_TR("Fuel", "Топл"), pe->spec.fuel_cap_kg * 1e-3, SIM_TR("t", "т"),
                     SIM_TR("Dry", "Сух"), pe->spec.dry_mass_kg * 1e-3, SIM_TR("t", "т"));
        } else {
            snprintf(sub, sizeof(sub), "%s:%.2f%s R:%.2f%s",
                     SIM_TR("Mass", "Масса"), pe->spec.dry_mass_kg * 1e-3, SIM_TR("t", "т"),
                     pe->spec.radius_m, SIM_TR("m", "м"));
        }
        sim_hud_gpu_text(batch, lx + 47.0f, ry + 21.0f, 9.6f, 0.62f, 0.80f, 0.92f, 0.95f, sub);
        sim_hud_gpu_rect(batch, lx + lw - 48.0f, ry + 7.0f, 24.0f, 24.0f, 0.12f, 0.44f, 0.24f, 0.92f);
        sim_hud_gpu_text(batch, lx + lw - 40.0f, ry + 12.0f, 13.0f, 1.0f, 1.0f, 1.0f, 1.0f, "+");
    }
    {
        float cat_sb[4], prt_sb[4];
        sim_vab_get_list_scrollbars(win_w, win_h, cat_sb, prt_sb);
        int max_sc = (int)cat_cnt - max_rows;
        float pos_c = (max_sc > 0) ? ((float)vab->catalog_scroll / (float)max_sc) : 0.0f;
        float tf_c  = (cat_cnt > 0) ? sim_clampf((float)max_rows / (float)cat_cnt, 0.18f, 0.90f) : 0.90f;
        sim_hud_gpu_scrollbar(batch, cat_sb[0], cat_sb[1], cat_sb[2], cat_sb[3],
                              pos_c, tf_c, false, false, false, NULL);
    }

    /* Bottom Engineering Tools Strip (Symmetry, Attach Mode, Skin, CoM/CoL/CoT, LEGS/SOLAR Anim) */
    float ty = ly + lh - tools_h;
    sim_hud_gpu_rect(batch, lx + 6.0f, ty, lw - 12.0f, 2.0f, ar, ag, ab, 0.65f);

    char sym_s[28], att_s[28], skin_s[32];
    snprintf(sym_s,  sizeof(sym_s),  "%s:%dX", SIM_TR("SYM", "СИМ"), vab->symmetry_mode);
    const char *am_lbl = (vab->attach_mode == 1) ? SIM_TR("INSERT", "ВСТАВ")
                       : ((vab->attach_mode == 2) ? SIM_TR("RADIAL", "СБОКУ") : SIM_TR("STACK", "СТЕК"));
    snprintf(att_s,  sizeof(att_s),  "%s", am_lbl);
    snprintf(skin_s, sizeof(skin_s), "%s", sim_part_skin_name(vab->active_skin));

    sim_hud_gpu_rect(batch, lx + 8.0f,   ty + 8.0f, 88.0f, 24.0f, 0.10f, 0.18f, 0.28f, 0.92f);
    sim_hud_gpu_text(batch, lx + 14.0f,  ty + 14.0f, 11.5f, 0.95f, 0.98f, 1.0f, 1.0f, sym_s);
    sim_hud_gpu_rect(batch, lx + 100.0f, ty + 8.0f, 88.0f, 24.0f,
                     (vab->attach_mode > 0) ? 0.16f : 0.10f, (vab->attach_mode > 0) ? 0.34f : 0.18f, 0.44f, 0.92f);
    sim_hud_gpu_text(batch, lx + 108.0f, ty + 14.0f, 11.0f, 0.95f, 0.98f, 1.0f, 1.0f, att_s);
    sim_hud_gpu_rect(batch, lx + 192.0f, ty + 8.0f, 94.0f, 24.0f, 0.10f, 0.18f, 0.28f, 0.92f);
    sim_hud_gpu_text(batch, lx + 198.0f, ty + 14.0f, 10.5f, 0.98f, 0.88f, 0.55f, 1.0f, skin_s);

    /* CoM / CoL / CoT Toggle Buttons */
    sim_hud_gpu_rect(batch, lx + 8.0f,   ty + 38.0f, 88.0f, 24.0f, vab->show_com ? 0.45f : 0.10f, vab->show_com ? 0.38f : 0.12f, 0.08f, 0.92f);
    sim_hud_gpu_text(batch, lx + 26.0f,  ty + 44.0f, 11.5f, 1.00f, 0.92f, 0.22f, 1.0f, SIM_TR("CoM", "ЦМ"));
    sim_hud_gpu_rect(batch, lx + 100.0f, ty + 38.0f, 88.0f, 24.0f, 0.08f, vab->show_col ? 0.36f : 0.12f, vab->show_col ? 0.46f : 0.16f, 0.92f);
    sim_hud_gpu_text(batch, lx + 118.0f, ty + 44.0f, 11.5f, 0.25f, 0.92f, 1.00f, 1.0f, SIM_TR("CoL", "ЦД"));
    sim_hud_gpu_rect(batch, lx + 192.0f, ty + 38.0f, 94.0f, 24.0f, vab->show_cot ? 0.44f : 0.12f, 0.10f, vab->show_cot ? 0.38f : 0.16f, 0.92f);
    sim_hud_gpu_text(batch, lx + 210.0f, ty + 44.0f, 11.5f, 1.00f, 0.36f, 0.88f, 1.0f, SIM_TR("CoT", "ЦТ"));

    /* Live Animation Test + Camera Focus Strip: [LEGS] [SOLAR] [FOCUS] */
    sim_hud_gpu_rect(batch, lx + 8.0f,   ty + 68.0f, 88.0f, 24.0f,
                     vab->preview_gear_deployed ? 0.14f : 0.09f,
                     vab->preview_gear_deployed ? 0.48f : 0.14f,
                     vab->preview_gear_deployed ? 0.26f : 0.22f, 0.94f);
    sim_hud_gpu_text(batch, lx + 14.0f,  ty + 74.0f, 11.0f, 0.95f, 0.98f, 1.0f, 1.0f,
                     SIM_TR("LEGS [G]", "ОПОРЫ"));
    sim_hud_gpu_rect(batch, lx + 100.0f, ty + 68.0f, 94.0f, 24.0f,
                     vab->preview_solar_deployed ? 0.12f : 0.09f,
                     vab->preview_solar_deployed ? 0.34f : 0.14f,
                     vab->preview_solar_deployed ? 0.62f : 0.22f, 0.94f);
    sim_hud_gpu_text(batch, lx + 106.0f, ty + 74.0f, 11.0f, 0.95f, 0.98f, 1.0f, 1.0f,
                     SIM_TR("SOLAR [U]", "ПАНЕЛИ"));
    sim_hud_gpu_rect(batch, lx + 198.0f, ty + 68.0f, 88.0f, 24.0f, 0.12f, 0.22f, 0.34f, 0.94f);
    sim_hud_gpu_text(batch, lx + 208.0f, ty + 74.0f, 11.0f, 0.92f, 0.97f, 1.0f, 1.0f,
                     SIM_TR("FOCUS", "ФОКУС"));

    /* Selected Part Precision Edit Strip: [DUP] [Y-] [Y+] [R-] [R+] */
    sim_hud_gpu_rect(batch, lx + 8.0f,   ty + 96.0f, 52.0f, 20.0f, 0.14f, 0.30f, 0.42f, 0.94f);
    sim_hud_gpu_text(batch, lx + 15.0f,  ty + 100.0f, 10.5f, 0.96f, 0.99f, 1.0f, 1.0f, SIM_TR("DUP", "КОП"));
    sim_hud_gpu_rect(batch, lx + 64.0f,  ty + 96.0f, 52.0f, 20.0f, 0.12f, 0.20f, 0.30f, 0.94f);
    sim_hud_gpu_text(batch, lx + 78.0f,  ty + 100.0f, 10.5f, 0.96f, 0.99f, 1.0f, 1.0f, "Y-");
    sim_hud_gpu_rect(batch, lx + 120.0f, ty + 96.0f, 52.0f, 20.0f, 0.12f, 0.20f, 0.30f, 0.94f);
    sim_hud_gpu_text(batch, lx + 134.0f, ty + 100.0f, 10.5f, 0.96f, 0.99f, 1.0f, 1.0f, "Y+");
    sim_hud_gpu_rect(batch, lx + 176.0f, ty + 96.0f, 52.0f, 20.0f, 0.18f, 0.22f, 0.34f, 0.94f);
    sim_hud_gpu_text(batch, lx + 190.0f, ty + 100.0f, 10.5f, 0.96f, 0.99f, 1.0f, 1.0f, "R-");
    sim_hud_gpu_rect(batch, lx + 232.0f, ty + 96.0f, 54.0f, 20.0f, 0.18f, 0.22f, 0.34f, 0.94f);
    sim_hud_gpu_text(batch, lx + 247.0f, ty + 100.0f, 10.5f, 0.96f, 0.99f, 1.0f, 1.0f, "R+");

    /* KSP Part Tweakables Row: [F-] [F+] Fuel Fill, [T-] [T+] Thrust Limiter, [H-] [H+] Length */
    {
        const SimVabPart *sp = (vab->selected_part >= 0 && vab->selected_part < vab->part_count)
                                   ? &vab->parts[vab->selected_part] : NULL;
        float tw_y = ty + 120.0f;
        const char *tl[6] = { "F-", "F+", "T-", "T+", "H-", "H+" };
        for (int k = 0; k < 6; ++k) {
            float tx_k = lx + 8.0f + (float)k * 47.0f;
            float cr = (k < 2) ? 0.12f : ((k < 4) ? 0.34f : 0.16f);
            float cg = (k < 2) ? 0.30f : ((k < 4) ? 0.18f : 0.22f);
            float cb = (k < 2) ? 0.20f : ((k < 4) ? 0.12f : 0.34f);
            sim_hud_gpu_rect(batch, tx_k, tw_y, 43.0f, 20.0f, cr, cg, cb, 0.94f);
            sim_hud_gpu_text(batch, tx_k + 12.0f, tw_y + 4.5f, 10.4f, 0.96f, 0.99f, 1.0f, 1.0f, tl[k]);
        }
        if (sp && (sp->spec.fuel_cap_kg > 1.0 || sp->spec.thrust_vac_n > 1.0)) {
            char tw_inf[48];
            snprintf(tw_inf, sizeof(tw_inf), "F:%.0f%% T:%.0f%% L:%.1fm",
                     sp->fuel_fill_pct, sp->thrust_limit_pct, sp->spec.height_m);
            sim_hud_gpu_text(batch, lx + 12.0f, ty - 14.0f, 9.8f, 0.84f, 0.96f, 0.72f, 0.96f, tw_inf);
        }
    }

    /* 3. Right Panel: STAGING & PARTS (scrollable + reorder) + Live ENGINEER REPORT */
    float rw = 294.0f, rx = win_w - rw - 10.0f, ry = 58.0f, rh = win_h - 68.0f;
    sim_hud_gpu_panel(batch, rx, ry, rw, rh, ar, ag, ab);
    /* Right Panel Tab Switcher: [STAGES] vs [ACTION GRP] */
    bool ag_mode = (vab->active_ag_tab >= 0);
    sim_hud_gpu_rect(batch, rx + 6.0f, ry + 4.0f, 108.0f, 20.0f,
                     !ag_mode ? ar * 0.55f : 0.08f, !ag_mode ? ag * 0.55f : 0.12f, !ag_mode ? ab * 0.55f : 0.18f, 0.94f);
    sim_hud_gpu_text(batch, rx + 12.0f, ry + 8.0f, 10.6f, 0.96f, 0.98f, 1.0f, 1.0f, SIM_TR("STAGES", "СТУПЕНИ"));
    sim_hud_gpu_rect(batch, rx + 118.0f, ry + 4.0f, 114.0f, 20.0f,
                     ag_mode ? ar * 0.55f : 0.08f, ag_mode ? ag * 0.55f : 0.12f, ag_mode ? ab * 0.55f : 0.18f, 0.94f);
    sim_hud_gpu_text(batch, rx + 124.0f, ry + 8.0f, 10.6f, 0.96f, 0.98f, 1.0f, 1.0f, SIM_TR("ACTION GRP", "ГРУППЫ"));

    /* Scroll parts list up/down buttons */
    sim_hud_gpu_rect(batch, rx + rw - 54.0f, ry + 4.0f, 22.0f, 20.0f, 0.12f, 0.20f, 0.30f, 0.94f);
    sim_hud_gpu_text(batch, rx + rw - 47.0f, ry + 8.0f, 11.0f, 0.95f, 0.98f, 1.0f, 1.0f, "^");
    sim_hud_gpu_rect(batch, rx + rw - 28.0f, ry + 4.0f, 22.0f, 20.0f, 0.12f, 0.20f, 0.30f, 0.94f);
    sim_hud_gpu_text(batch, rx + rw - 21.0f, ry + 8.0f, 11.0f, 0.95f, 0.98f, 1.0f, 1.0f, "v");

    float eng_h = 204.0f;
    int max_p = (int)((rh - 30.0f - eng_h) / 26.0f);
    if (max_p < 4) max_p = 4;
    if (ag_mode) {
        /* KSP Action Group Editor for Selected Part */
        const SimVabPart *sp = (vab->selected_part >= 0 && vab->selected_part < vab->part_count)
                                   ? &vab->parts[vab->selected_part] : NULL;
        char ag_hdr[56];
        snprintf(ag_hdr, sizeof(ag_hdr), "%s: %s",
                 SIM_TR("PART", "ДЕТАЛЬ"), sp ? sp->label : SIM_TR("(select part)", "(выберите деталь)"));
        sim_hud_gpu_text(batch, rx + 10.0f, ry + 32.0f, 10.8f, 0.85f, 0.95f, 1.0f, 1.0f, ag_hdr);
        static const char *ag_lbls[7] = {
            "AG1 (CUSTOM 1)", "AG2 (CUSTOM 2)", "AG3 (CUSTOM 3)",
            "AG4 (CUSTOM 4)", "AG5 (CUSTOM 5)", "GEAR [G]", "SOLAR/LIGHTS [U]"
        };
        static const uint16_t ag_masks[7] = {
            SIM_AG_1, SIM_AG_2, SIM_AG_3, SIM_AG_4, SIM_AG_5, SIM_AG_GEAR, SIM_AG_LIGHTS
        };
        for (int a = 0; a < 7; ++a) {
            float ay = ry + 54.0f + (float)a * 28.0f;
            if (ay + 24.0f > ry + rh - eng_h - 4.0f) break;
            bool on = (sp && ((sp->action_groups & ag_masks[a]) != 0U));
            sim_hud_gpu_rect(batch, rx + 8.0f, ay, rw - 16.0f, 24.0f,
                             on ? 0.14f : 0.07f, on ? 0.42f : 0.11f, on ? 0.24f : 0.16f, 0.92f);
            char abuf[48];
            snprintf(abuf, sizeof(abuf), "[%c] %s", on ? 'X' : ' ', ag_lbls[a]);
            sim_hud_gpu_text(batch, rx + 14.0f, ay + 6.0f, 11.0f,
                             on ? 0.72f : 0.86f, on ? 1.00f : 0.90f, on ? 0.76f : 0.96f, 1.0f, abuf);
        }
    } else for (int r = 0; r < max_p; ++r) {
        int32_t i = vab->parts_scroll + r;
        if (i < 0 || i >= vab->part_count) break;
        const SimVabPart *vp = &vab->parts[i];
        float py = ry + 28.0f + (float)r * 26.0f;
        bool sel = (i == vab->selected_part);
        sim_hud_gpu_rect(batch, rx + 6.0f, py, rw - 26.0f, 23.0f,
                         sel ? 0.16f : 0.07f, sel ? 0.30f : 0.10f, sel ? 0.44f : 0.15f, 0.90f);
        char pbuf[48];
        snprintf(pbuf, sizeof(pbuf), "S%d %.14s%s", vp->spec.stage_idx + 1, vp->label,
                 (vp->spec.symmetry > 1) ? "*" : "");
        sim_hud_gpu_text(batch, rx + 10.0f, py + 5.0f, 10.6f, 0.94f, 0.97f, 1.0f, 1.0f, pbuf);

        /* [^] [v] [-S] [+S] [X] compact buttons per part (left of scrollbar) */
        sim_hud_gpu_rect(batch, rx + rw - 132.0f, py + 2.0f, 18.0f, 19.0f, 0.10f, 0.18f, 0.28f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 127.0f, py + 5.0f, 10.5f, 0.85f, 0.95f, 1.0f, 1.0f, "^");
        sim_hud_gpu_rect(batch, rx + rw - 112.0f, py + 2.0f, 18.0f, 19.0f, 0.10f, 0.18f, 0.28f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 107.0f, py + 5.0f, 10.5f, 0.85f, 0.95f, 1.0f, 1.0f, "v");
        sim_hud_gpu_rect(batch, rx + rw - 90.0f,  py + 2.0f, 20.0f, 19.0f, 0.12f, 0.20f, 0.30f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 84.0f,  py + 5.0f, 11.0f, 0.95f, 0.95f, 1.0f, 1.0f, "-");
        sim_hud_gpu_rect(batch, rx + rw - 67.0f,  py + 2.0f, 20.0f, 19.0f, 0.12f, 0.20f, 0.30f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 61.0f,  py + 5.0f, 11.0f, 0.95f, 0.95f, 1.0f, 1.0f, "+");
        sim_hud_gpu_rect(batch, rx + rw - 44.0f,  py + 2.0f, 22.0f, 19.0f, 0.44f, 0.12f, 0.12f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 37.0f,  py + 5.0f, 11.0f, 1.0f, 0.90f, 0.90f, 1.0f, "X");
    }
    {
        float cat_sb[4], prt_sb[4];
        sim_vab_get_list_scrollbars(win_w, win_h, cat_sb, prt_sb);
        int max_sc = vab->part_count - max_p;
        float pos_p = (max_sc > 0) ? ((float)vab->parts_scroll / (float)max_sc) : 0.0f;
        float tf_p  = (vab->part_count > 0) ? sim_clampf((float)max_p / (float)vab->part_count, 0.20f, 0.90f) : 0.90f;
        sim_hud_gpu_scrollbar(batch, prt_sb[0], prt_sb[1], prt_sb[2], prt_sb[3],
                              pos_p, tf_p, false, false, false, NULL);
    }

    /* Live Engineer Report */
    float ey = ry + rh - eng_h;
    sim_hud_gpu_rect(batch, rx + 6.0f, ey, rw - 12.0f, 2.0f, ar, ag, ab, 0.70f);
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 8.0f, 11.5f, ar, ag, ab, 1.0f,
                     SIM_TR("ENGINEER", "ИНЖЕНЕР"));
    static const char *rb_en[5] = { "EARTH", "MOON", "MARS", "VENUS", "EUROPA" };
    static const char *rb_ru[5] = { "ЗЕМЛЯ", "ЛУНА", "МАРС", "ВЕНЕР", "ЕВРОП" };
    int rbi = (vab->ref_body_idx >= 0 && vab->ref_body_idx < 5) ? vab->ref_body_idx : 0;
    sim_hud_gpu_rect(batch, rx + 114.0f, ey + 4.0f, 94.0f, 20.0f, 0.12f, 0.24f, 0.38f, 0.94f);
    sim_hud_gpu_text(batch, rx + 120.0f, ey + 8.0f, 10.2f, 0.92f, 0.98f, 1.0f, 1.0f,
                     sim_lang_is_ru() ? rb_ru[rbi] : rb_en[rbi]);
    sim_hud_gpu_rect(batch, rx + 212.0f, ey + 4.0f, 74.0f, 20.0f,
                     vab->ref_vacuum_mode ? 0.26f : 0.14f, vab->ref_vacuum_mode ? 0.18f : 0.32f, 0.44f, 0.94f);
    sim_hud_gpu_text(batch, rx + 222.0f, ey + 8.0f, 10.2f, 0.96f, 0.98f, 1.0f, 1.0f,
                     vab->ref_vacuum_mode ? SIM_TR("VAC", "ВАК") : SIM_TR("SL", "АТМ"));

    const SimVabReport *rep = &vab->report;
    char line[80];
    snprintf(line, sizeof(line), "%s: %.1f%s (%s %.1f%s)",
             SIM_TR("MASS", "МАССА"), rep->wet_mass_kg * 1e-3, SIM_TR("T", "Т"),
             SIM_TR("DRY", "СУХ"),    rep->dry_mass_kg * 1e-3, SIM_TR("T", "Т"));
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 28.0f, 11.5f, 0.92f, 0.96f, 1.0f, 1.0f, line);
    snprintf(line, sizeof(line), "ΔV: %.0f %s / %.0f %s",
             rep->total_dv_vac, SIM_TR("VAC", "ВАК"), rep->total_dv_sl, SIM_TR("SL", "УМ"));
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 45.0f, 11.5f, 0.48f, 0.96f, 0.72f, 1.0f, line);
    snprintf(line, sizeof(line), "%s:%.1f  %s:%.1f  %s:%.1f",
             SIM_TR("H", "В"), rep->total_height_m, SIM_TR("CoM", "ЦМ"), rep->com_m.y, SIM_TR("CoL", "ЦД"), rep->col_m.y);
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 62.0f, 11.0f, 0.86f, 0.90f, 0.96f, 1.0f, line);

    for (int32_t s = 0; s < rep->stage_count && s < 4; ++s) {
        double twr_s = vab->ref_vacuum_mode ? rep->stage_twr_vac[s] : rep->stage_twr_sl[s];
        double dv_s  = vab->ref_vacuum_mode ? rep->stage_dv_vac[s]  : rep->stage_dv_sl[s];
        snprintf(line, sizeof(line), "S%d: TWR %.2f  ΔV %.0f  %.0fs",
                 s + 1, twr_s, dv_s, rep->stage_burn_s[s]);
        sim_hud_gpu_text(batch, rx + 10.0f, ey + 82.0f + (float)s * 18.0f, 10.6f, 0.80f, 0.90f, 0.98f, 1.0f, line);
    }

    bool ok_all = (rep->has_command_pod && rep->has_cot && rep->twr_ok && rep->aero_stable);
    sim_hud_gpu_rect(batch, rx + 8.0f, ey + eng_h - 32.0f, rw - 16.0f, 24.0f,
                     ok_all ? 0.10f : 0.46f, ok_all ? 0.36f : 0.18f, ok_all ? 0.18f : 0.08f, 0.92f);
    sim_hud_gpu_text(batch, rx + 12.0f, ey + eng_h - 26.0f, 10.5f,
                     ok_all ? 0.48f : 1.00f, ok_all ? 1.00f : 0.72f, ok_all ? 0.56f : 0.24f, 1.0f, rep->warning);

    /* 4. Optional Load Craft Drawer (center modal) */
    if (vab->show_load_drawer && mods) {
        float mw = 360.0f, mh = 320.0f;
        float mx0 = (win_w - mw) * 0.5f, my0 = (win_h - mh) * 0.5f;
        sim_hud_gpu_panel(batch, mx0, my0, mw, mh, ar, ag, ab);
        sim_hud_gpu_text(batch, mx0 + 14.0f, my0 + 10.0f, 13.5f, ar, ag, ab, 1.0f,
                         SIM_TR("LOAD SAVED / MOD CRAFT", "ЗАГРУЗИТЬ РАКЕТУ (.CRAFT)"));
        if (mods->craft_count == 0) {
            sim_hud_gpu_text(batch, mx0 + 14.0f, my0 + 46.0f, 12.0f, 0.78f, 0.84f, 0.90f, 1.0f,
                             SIM_TR("No .craft files in crafts/", "Файлы .craft пока не найдены"));
        }
        for (uint32_t i = 0; i < mods->craft_count && i < 8U; ++i) {
            float iy = my0 + 38.0f + (float)i * 30.0f;
            sim_hud_gpu_rect(batch, mx0 + 10.0f, iy, mw - 20.0f, 26.0f, 0.08f, 0.14f, 0.22f, 0.92f);
            char cbuf[64];
            snprintf(cbuf, sizeof(cbuf), "%s  [%s]", mods->crafts[i].name, mods->crafts[i].mod_source);
            sim_hud_gpu_text(batch, mx0 + 16.0f, iy + 6.0f, 12.0f, 0.95f, 0.98f, 1.0f, 1.0f, cbuf);
        }
    }

    /* 4a. KSP Stock Preset Blueprint Browser Modal (9 Craft including Apollo LM & CSM!) */
    if (vab->show_preset_drawer) {
        float mw = 408.0f, mh = 342.0f;
        float mx0 = (win_w - mw) * 0.5f, my0 = (win_h - mh) * 0.5f;
        sim_hud_gpu_panel(batch, mx0, my0, mw, mh, ar, ag, ab);
        sim_hud_gpu_text(batch, mx0 + 14.0f, my0 + 10.0f, 13.5f, ar, ag, ab, 1.0f,
                         SIM_TR("SELECT ROCKET / APOLLO PRESET", "ВЫБОР ГОТОВОЙ РАКЕТЫ / АПОЛЛОН"));
        static const char *pr_en[9] = {
            "1. Orbital-9 LEO      (2-Stg Falcon-9 Class)",
            "2. Saturn V / Lunar-V (3-Stg Apollo Moon Rocket)",
            "3. Aero-X1 Boost      (Heavy Tri-Core)",
            "4. Selena-2 Moon      (4-Stg Lunar Lander)",
            "5. StarDart SPH       (Delta-Wing Spaceplane)",
            "6. Starship-Heavy     (2-Stg Stainless Steel)",
            "7. Soyuz-MS R-7       (4-Stg Korolev Cross)",
            "8. Apollo LM Eagle    (2-Stg Lunar Module)",
            "9. Apollo CSM Odyssey (Service + Reentry Pod)"
        };
        static const char *pr_ru[9] = {
            "1. Орбитал-9 LEO      (2-ст. класс Falcon-9)",
            "2. Saturn V / Лунар-V (3-ст. ракета Аполлон)",
            "3. Аэро-X1            (3-двигательная)",
            "4. Селена-2 Луна      (4-ст. лунный модуль)",
            "5. СтарДарт SPH       (Космоплан)",
            "6. Starship-Heavy     (Нержавейка 2-ст.)",
            "7. Союз-МС R-7        (4-ст. Крест Королёва)",
            "8. Apollo LM Eagle    (2-ст. лунный модуль)",
            "9. Apollo CSM Odyssey (Корабль Аполлон)"
        };
        const char **prs = sim_lang_is_ru() ? pr_ru : pr_en;
        for (int i = 0; i < 9; ++i) {
            float iy = my0 + 36.0f + (float)i * 33.0f;
            bool cur = (vab->preset_idx == i);
            sim_hud_gpu_rect(batch, mx0 + 10.0f, iy, mw - 20.0f, 28.0f,
                             cur ? 0.16f : 0.08f, cur ? 0.34f : 0.14f, cur ? 0.52f : 0.22f, 0.94f);
            sim_hud_gpu_text(batch, mx0 + 16.0f, iy + 7.5f, 11.2f, 0.96f, 0.98f, 1.0f, 1.0f, prs[i]);
        }
    }

    /* 4b. Floating KSP Camera & Preview Quick-Bar (top-center inside 3D Hangar viewport) */
    if (!vab->show_load_drawer && win_w >= 860.0f) {
        const char *cb_en[6] = { "FIT",  "FRONT", "SIDE", "TOP",  "ENG",  "CHUTE" };
        const char *cb_ru[6] = { "ВСЯ",  "ПЕРЕД", "БОК",  "ВЕРХ", "ДВИГ", "КУПОЛ" };
        const char **cbs = sim_lang_is_ru() ? cb_ru : cb_en;
        float cw_b = 58.0f, gap_b = 4.0f;
        float bar_w = 6.0f * cw_b + 5.0f * gap_b + 12.0f;
        float bar_x = (win_w - bar_w) * 0.5f;
        float bar_y = 58.0f;
        sim_hud_gpu_panel(batch, bar_x, bar_y, bar_w, 30.0f, ar, ag, ab);
        for (int i = 0; i < 6; ++i) {
            float bx_c = bar_x + 6.0f + (float)i * (cw_b + gap_b);
            bool ch_on = (i == 5 && vab->preview_chute_deployed);
            sim_hud_gpu_rect(batch, bx_c, bar_y + 4.0f, cw_b, 22.0f,
                             ch_on ? 0.68f : ((i == 0) ? 0.14f : 0.09f),
                             ch_on ? 0.30f : ((i == 0) ? 0.36f : 0.15f),
                             ch_on ? 0.10f : ((i == 0) ? 0.48f : 0.24f), 0.94f);
            sim_hud_gpu_text(batch, bx_c + 7.0f, bar_y + 9.0f, 10.6f, 0.95f, 0.98f, 1.00f, 1.0f, cbs[i]);
        }
    }

        /* 5. Status Toast Banner OR Camera Controls Hint (bottom center) */
    if (vab->status_timer_s > 0.01f && vab->status_msg[0]) {
        float tw = 440.0f, tx = (win_w - tw) * 0.5f, ty_b = win_h - 42.0f;
        sim_hud_gpu_panel(batch, tx, ty_b, tw, 30.0f, ar, ag, ab);
        sim_hud_gpu_text(batch, tx + 14.0f, ty_b + 8.0f, 12.0f, 0.96f, 0.98f, 1.0f, 1.0f, vab->status_msg);
    } else {
        float tw = 510.0f, tx = (win_w - tw) * 0.5f, ty_b = win_h - 32.0f;
        sim_hud_gpu_rect(batch, tx, ty_b, tw, 22.0f, 0.03f, 0.06f, 0.11f, 0.72f);
        sim_hud_gpu_text(batch, tx + 12.0f, ty_b + 5.0f, 10.5f, 0.74f, 0.88f, 0.98f, 0.92f,
                         SIM_TR("LMB: Orbit | 0-4: Views | Click Part: Select | G:Legs U:Solar P:Chute",
                                "ЛКМ: Вращение | 0-4: Виды | Клик: Выбор | G:Опоры U:Панели P:Купол"));
    }
}

/* ============================================================================
 * Click & Keyboard Input Dispatch for VAB / SPH
 * ============================================================================ */

SimVabEventKind sim_vab_handle_click(SimVabState *vab, SimModManager *mods,
                                     float mx, float my, float win_w, float win_h) {
    if (!vab || !vab->open || !mods) return SIM_VAB_EVT_NONE;

    /* 0. Load Craft Modal Drawer takes priority when open */
    if (vab->show_load_drawer) {
        float mw = 360.0f, mh = 320.0f;
        float mx0 = (win_w - mw) * 0.5f, my0 = (win_h - mh) * 0.5f;
        if (!sv_pt_in(mx, my, mx0, my0, mw, mh)) {
            vab->show_load_drawer = false;
            return SIM_VAB_EVT_CONSUMED;
        }
        for (uint32_t i = 0; i < mods->craft_count && i < 8U; ++i) {
            float iy = my0 + 38.0f + (float)i * 30.0f;
            if (sv_pt_in(mx, my, mx0 + 10.0f, iy, mw - 20.0f, 26.0f)) {
                if (sim_vab_load_file(vab, mods, mods->crafts[i].file_path)) {
                    return SIM_VAB_EVT_LOADED;
                }
                return SIM_VAB_EVT_CONSUMED;
            }
        }
        return SIM_VAB_EVT_CONSUMED;
    }

    /* 0b. Preset Browser Modal Drawer */
    if (vab->show_preset_drawer) {
        float mw = 408.0f, mh = 342.0f;
        float mx0 = (win_w - mw) * 0.5f, my0 = (win_h - mh) * 0.5f;
        if (!sv_pt_in(mx, my, mx0, my0, mw, mh)) {
            vab->show_preset_drawer = false;
            return SIM_VAB_EVT_CONSUMED;
        }
        for (int i = 0; i < 9; ++i) {
            float iy = my0 + 36.0f + (float)i * 33.0f;
            if (sv_pt_in(mx, my, mx0 + 10.0f, iy, mw - 20.0f, 28.0f)) {
                vab->show_preset_drawer = false;
                sim_vab_load_preset(vab, mods, i);
                return SIM_VAB_EVT_LOADED;
            }
        }
        return SIM_VAB_EVT_CONSUMED;
    }

    /* Click anywhere outside name box commits rename */
    if (sv_pt_in(mx, my, 110.0f, 14.0f, 226.0f, 28.0f)) {
        vab->editing_name = !vab->editing_name;
        sv_set_status(vab, vab->editing_name
            ? SIM_TR("Type new craft name, press Enter", "Введите имя ракеты и нажмите Enter")
            : SIM_TR("Craft name saved", "Имя ракеты сохранено"));
        return SIM_VAB_EVT_CONSUMED;
    }
    vab->editing_name = false;

    /* 1. Top Toolbar Buttons */
    if (sv_pt_in(mx, my, 18.0f, 14.0f, 86.0f, 28.0f)) {
        vab->mode = (vab->mode == SIM_VAB_MODE_VAB) ? SIM_VAB_MODE_SPH : SIM_VAB_MODE_VAB;
        sv_set_status(vab, (vab->mode == SIM_VAB_MODE_SPH)
            ? SIM_TR("Switched to SPH (Spaceplane)", "Режим: Ангар космопланов (SPH)")
            : SIM_TR("Switched to VAB (Rocket)", "Режим: Сборка ракет (VAB)"));
        vab->mesh_dirty = true;
        return SIM_VAB_EVT_CONSUMED;
    }

    float bw[7] = { 58.0f, 76.0f, 94.0f, 64.0f, 64.0f, 96.0f, 68.0f };
    float tot_bw = 0.0f;
    for (int i = 0; i < 7; ++i) tot_bw += bw[i] + 5.0f;
    float bx = win_w - tot_bw - 14.0f;
    for (int i = 0; i < 7; ++i) {
        if (sv_pt_in(mx, my, bx, 14.0f, bw[i], 28.0f)) {
            if (i == 0) { /* NEW */
                if (vab->part_count > 0) sv_push_undo(vab);
                vab->part_count = 0;
                vab->selected_part = -1;
                vab->parts_scroll = 0;
                sv_copy(vab->craft_name, sizeof(vab->craft_name), "NewCraft");
                sim_vab_recompute(vab);
                sv_set_status(vab, SIM_TR("Cleared hangar - click [+ STAGE] to build!",
                                          "Ангар очищен - жми [+ СТУПЕНЬ] для быстрой сборки!"));
                return SIM_VAB_EVT_CONSUMED;
            } else if (i == 1) { /* Open KSP Preset Browser Modal */
                vab->show_load_drawer = false;
                vab->show_preset_drawer = !vab->show_preset_drawer;
                return SIM_VAB_EVT_CONSUMED;
            } else if (i == 2) { /* SELENA-2 1-click lunar rocket */
                sim_vab_load_preset(vab, mods, 3);
                return SIM_VAB_EVT_LOADED;
            } else if (i == 3) { /* LOAD drawer */
                sim_mods_rescan(mods);
                vab->show_load_drawer = true;
                return SIM_VAB_EVT_CONSUMED;
            } else if (i == 4) { /* SAVE */
                return sim_vab_save_current(vab, mods) ? SIM_VAB_EVT_SAVED : SIM_VAB_EVT_CONSUMED;
            } else if (i == 5) { /* LAUNCH */
                if (vab->part_count <= 0) {
                    sv_set_status(vab, SIM_TR("Cannot launch empty craft!", "Нельзя запустить пустую ракету!"));
                    return SIM_VAB_EVT_CONSUMED;
                }
                return SIM_VAB_EVT_LAUNCH;
            } else if (i == 6) { /* EXIT */
                return SIM_VAB_EVT_EXIT;
            }
        }
        bx += bw[i] + 5.0f;
    }

    /* 2. Left Panel (Quick-Build, Categories, Parts, Tools, Action Groups) */
    float lx = 10.0f, ly = 58.0f, lw = 294.0f, lh = win_h - 68.0f;
    if (sv_pt_in(mx, my, lx, ly, lw, lh)) {
        /* Easy Builder buttons: [+STG] [FIX] [UNDO] [REDO] */
        if (sv_pt_in(mx, my, lx + 6.0f,   ly + 6.0f, 76.0f, 26.0f)) { sim_vab_add_quick_stage(vab, mods); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 86.0f,  ly + 6.0f, 74.0f, 26.0f)) { sim_vab_auto_fix(vab, mods); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 164.0f, ly + 6.0f, 60.0f, 26.0f)) { sim_vab_undo(vab); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 228.0f, ly + 6.0f, 60.0f, 26.0f)) { sim_vab_redo(vab); return SIM_VAB_EVT_CONSUMED; }

        for (int c = 0; c < (int)SIM_CAT_COUNT; ++c) {
            float tx = lx + 6.0f + (float)(c % 4) * 71.0f;
            float ty = ly + 38.0f + (float)(c / 4) * 25.0f;
            if (sv_pt_in(mx, my, tx, ty, 68.0f, 22.0f)) {
                vab->active_cat = (SimPartCategory)c;
                vab->catalog_scroll = 0;
                return SIM_VAB_EVT_CONSUMED;
            }
        }

        uint32_t cat_idxs[SIM_MODS_MAX_PARTS];
        uint32_t cat_cnt = sv_collect_cat_indices(mods, vab->active_cat, cat_idxs, SIM_MODS_MAX_PARTS);
        float list_y = ly + 92.0f;
        float tools_h = 146.0f;
        int max_rows = (int)((lh - 92.0f - tools_h - 8.0f) / 42.0f);
        if (max_rows < 3) max_rows = 3;

        /* Catalog scroll (< / >) */
        if (sv_pt_in(mx, my, lx + 219.0f, ly + 63.0f, 32.0f, 22.0f)) {
            if (vab->catalog_scroll > 0) vab->catalog_scroll--;
            return SIM_VAB_EVT_CONSUMED;
        }
        if (sv_pt_in(mx, my, lx + 255.0f, ly + 63.0f, 32.0f, 22.0f)) {
            if (vab->catalog_scroll + max_rows < (int)cat_cnt) vab->catalog_scroll++;
            return SIM_VAB_EVT_CONSUMED;
        }

        for (int r = 0; r < max_rows; ++r) {
            int idx = vab->catalog_scroll + r;
            if (idx < 0 || (uint32_t)idx >= cat_cnt) break;
            float ry = list_y + (float)r * 42.0f;
            if (sv_pt_in(mx, my, lx + 8.0f, ry, lw - 28.0f, 38.0f)) {
                sim_vab_add_catalog_part(vab, &mods->catalog[cat_idxs[idx]]);
                return SIM_VAB_EVT_CONSUMED;
            }
        }

        float ty = ly + lh - tools_h;
        if (sv_pt_in(mx, my, lx + 8.0f,   ty + 8.0f, 88.0f, 24.0f)) { sim_vab_cycle_symmetry(vab); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 100.0f, ty + 8.0f, 88.0f, 24.0f)) {
            vab->attach_mode = (vab->attach_mode + 1) % 3;
            sv_set_status(vab, (vab->attach_mode == 1) ? SIM_TR("Attach: INSERT above selected", "Стыковка: ВСТАВКА над выбранной")
                             : ((vab->attach_mode == 2) ? SIM_TR("Attach: RADIAL on sides", "Стыковка: РАДИАЛЬНО сбоку")
                                                        : SIM_TR("Attach: STACK on top", "Стыковка: В СТЕК сверху")));
            return SIM_VAB_EVT_CONSUMED;
        }
        if (sv_pt_in(mx, my, lx + 192.0f, ty + 8.0f, 94.0f, 24.0f)) { sim_vab_cycle_skin(vab); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 8.0f,   ty + 38.0f, 88.0f, 24.0f)) { vab->show_com = !vab->show_com; return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 100.0f, ty + 38.0f, 88.0f, 24.0f)) { vab->show_col = !vab->show_col; return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 192.0f, ty + 38.0f, 94.0f, 24.0f)) { vab->show_cot = !vab->show_cot; return SIM_VAB_EVT_CONSUMED; }

        if (sv_pt_in(mx, my, lx + 8.0f,   ty + 68.0f, 88.0f, 24.0f)) {
            vab->preview_gear_deployed = !vab->preview_gear_deployed;
            vab->mesh_dirty = true;
            sv_set_status(vab, vab->preview_gear_deployed ? SIM_TR("Preview: Legs DEPLOYING", "Тест: Опоры ВЫДВИГАЮТСЯ")
                                                          : SIM_TR("Preview: Legs RETRACTING", "Тест: Опоры УБИРАЮТСЯ"));
            return SIM_VAB_EVT_CONSUMED;
        }
        if (sv_pt_in(mx, my, lx + 100.0f, ty + 68.0f, 94.0f, 24.0f)) {
            vab->preview_solar_deployed = !vab->preview_solar_deployed;
            vab->mesh_dirty = true;
            sv_set_status(vab, vab->preview_solar_deployed ? SIM_TR("Preview: Solar UNFOLDING", "Тест: Панели РАЗДВИГАЮТСЯ")
                                                           : SIM_TR("Preview: Solar FOLDING", "Тест: Панели СКЛАДЫВАЮТСЯ"));
            return SIM_VAB_EVT_CONSUMED;
        }
        if (sv_pt_in(mx, my, lx + 198.0f, ty + 68.0f, 88.0f, 24.0f)) {
            sim_vab_focus_selected(vab);
            return SIM_VAB_EVT_CONSUMED;
        }

        if (sv_pt_in(mx, my, lx + 8.0f,   ty + 96.0f, 52.0f, 20.0f)) { sim_vab_clone_part(vab, vab->selected_part); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 64.0f,  ty + 96.0f, 52.0f, 20.0f)) { sim_vab_nudge_selected_y(vab, -0.5f); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 120.0f, ty + 96.0f, 52.0f, 20.0f)) { sim_vab_nudge_selected_y(vab, +0.5f); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 176.0f, ty + 96.0f, 52.0f, 20.0f)) { sim_vab_scale_selected_radius(vab, -1); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 232.0f, ty + 96.0f, 54.0f, 20.0f)) { sim_vab_scale_selected_radius(vab, +1); return SIM_VAB_EVT_CONSUMED; }
        /* KSP Part Tweakables Row: [F-] [F+] [T-] [T+] [H-] [H+] */
        {
            float tw_y = ty + 120.0f;
            if (sv_pt_in(mx, my, lx + 8.0f + 0.0f * 47.0f, tw_y, 43.0f, 20.0f)) { sim_vab_tweak_fuel(vab, -10.0f); return SIM_VAB_EVT_CONSUMED; }
            if (sv_pt_in(mx, my, lx + 8.0f + 1.0f * 47.0f, tw_y, 43.0f, 20.0f)) { sim_vab_tweak_fuel(vab, +10.0f); return SIM_VAB_EVT_CONSUMED; }
            if (sv_pt_in(mx, my, lx + 8.0f + 2.0f * 47.0f, tw_y, 43.0f, 20.0f)) { sim_vab_tweak_thrust(vab, -10.0f); return SIM_VAB_EVT_CONSUMED; }
            if (sv_pt_in(mx, my, lx + 8.0f + 3.0f * 47.0f, tw_y, 43.0f, 20.0f)) { sim_vab_tweak_thrust(vab, +10.0f); return SIM_VAB_EVT_CONSUMED; }
            if (sv_pt_in(mx, my, lx + 8.0f + 4.0f * 47.0f, tw_y, 43.0f, 20.0f)) { sim_vab_scale_selected_height(vab, -1); return SIM_VAB_EVT_CONSUMED; }
            if (sv_pt_in(mx, my, lx + 8.0f + 5.0f * 47.0f, tw_y, 43.0f, 20.0f)) { sim_vab_scale_selected_height(vab, +1); return SIM_VAB_EVT_CONSUMED; }
        }
        return SIM_VAB_EVT_CONSUMED;
    }

    /* 3. Right Panel (Staging, Reorder, Scroll & Part Selection) */
    float rw = 294.0f, rx = win_w - rw - 10.0f, ry = 58.0f, rh = win_h - 68.0f;
    if (sv_pt_in(mx, my, rx, ry, rw, rh)) {
        float eng_h = 204.0f;
        int max_p = (int)((rh - 30.0f - eng_h) / 26.0f);
        if (max_p < 4) max_p = 4;

        /* Right Panel Tabs: [STAGES] vs [ACTION GRP] */
        if (sv_pt_in(mx, my, rx + 6.0f, ry + 4.0f, 108.0f, 20.0f)) {
            vab->active_ag_tab = -1;
            return SIM_VAB_EVT_CONSUMED;
        }
        if (sv_pt_in(mx, my, rx + 118.0f, ry + 4.0f, 114.0f, 20.0f)) {
            vab->active_ag_tab = 0;
            return SIM_VAB_EVT_CONSUMED;
        }

        /* Engineer Report Planetary TWR Reference Body & SL/VAC Buttons */
        float ey = ry + rh - eng_h;
        if (sv_pt_in(mx, my, rx + 114.0f, ey + 4.0f, 94.0f, 20.0f)) {
            sim_vab_cycle_ref_body(vab);
            return SIM_VAB_EVT_CONSUMED;
        }
        if (sv_pt_in(mx, my, rx + 212.0f, ey + 4.0f, 74.0f, 20.0f)) {
            vab->ref_vacuum_mode = !vab->ref_vacuum_mode;
            sv_set_status(vab, vab->ref_vacuum_mode
                ? SIM_TR("Engineer Report: Vacuum Mode", "Отчёт инженера: Вакуум")
                : SIM_TR("Engineer Report: Atmospheric SL Mode", "Отчёт инженера: Атмосфера"));
            return SIM_VAB_EVT_CONSUMED;
        }

        /* Scroll parts list up/down */
        if (sv_pt_in(mx, my, rx + rw - 54.0f, ry + 4.0f, 22.0f, 20.0f)) {
            if (vab->parts_scroll > 0) vab->parts_scroll--;
            return SIM_VAB_EVT_CONSUMED;
        }
        if (sv_pt_in(mx, my, rx + rw - 28.0f, ry + 4.0f, 22.0f, 20.0f)) {
            if (vab->parts_scroll + max_p < vab->part_count) vab->parts_scroll++;
            return SIM_VAB_EVT_CONSUMED;
        }

        if (vab->active_ag_tab >= 0) {
            static const uint16_t ag_masks[7] = {
                SIM_AG_1, SIM_AG_2, SIM_AG_3, SIM_AG_4, SIM_AG_5, SIM_AG_GEAR, SIM_AG_LIGHTS
            };
            for (int a = 0; a < 7; ++a) {
                float ay = ry + 54.0f + (float)a * 28.0f;
                if (ay + 24.0f > ey - 4.0f) break;
                if (sv_pt_in(mx, my, rx + 8.0f, ay, rw - 16.0f, 24.0f)) {
                    sim_vab_toggle_action_group(vab, ag_masks[a]);
                    return SIM_VAB_EVT_CONSUMED;
                }
            }
            return SIM_VAB_EVT_CONSUMED;
        }

        for (int r = 0; r < max_p; ++r) {
            int32_t i = vab->parts_scroll + r;
            if (i < 0 || i >= vab->part_count) break;
            float py = ry + 28.0f + (float)r * 26.0f;
            if (sv_pt_in(mx, my, rx + rw - 132.0f, py + 2.0f, 18.0f, 19.0f)) {
                sim_vab_move_part(vab, i, -1);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + rw - 112.0f, py + 2.0f, 18.0f, 19.0f)) {
                sim_vab_move_part(vab, i, +1);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + rw - 90.0f, py + 2.0f, 20.0f, 19.0f)) {
                sim_vab_shift_part_stage(vab, i, -1);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + rw - 67.0f, py + 2.0f, 20.0f, 19.0f)) {
                sim_vab_shift_part_stage(vab, i, +1);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + rw - 44.0f, py + 2.0f, 22.0f, 19.0f)) {
                sim_vab_remove_part(vab, i);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + 6.0f, py, rw - 26.0f, 23.0f)) {
                vab->selected_part = i;
                return SIM_VAB_EVT_CONSUMED;
            }
        }
        return SIM_VAB_EVT_CONSUMED;
    }

    /* 4. Floating Top-Center KSP Camera & Preview Quick-Bar */
    if (!vab->show_load_drawer && win_w >= 860.0f) {
        float cw_b = 58.0f, gap_b = 4.0f;
        float bar_w = 6.0f * cw_b + 5.0f * gap_b + 12.0f;
        float bar_x = (win_w - bar_w) * 0.5f;
        float bar_y = 58.0f;
        if (sv_pt_in(mx, my, bar_x, bar_y, bar_w, 30.0f)) {
            for (int i = 0; i < 6; ++i) {
                float bx_c = bar_x + 6.0f + (float)i * (cw_b + gap_b);
                if (sv_pt_in(mx, my, bx_c, bar_y + 4.0f, cw_b, 22.0f)) {
                    if (i < 5) {
                        sim_vab_set_cam_view(vab, i);
                    } else {
                        vab->preview_chute_deployed = !vab->preview_chute_deployed;
                        vab->mesh_dirty = true;
                        sv_set_status(vab, vab->preview_chute_deployed
                            ? SIM_TR("Preview: Parachute Canopy OPEN", "Предпросмотр: Парашют РАСКРЫТ")
                            : SIM_TR("Preview: Parachute Stowed", "Предпросмотр: Парашют сложен"));
                    }
                    return SIM_VAB_EVT_CONSUMED;
                }
            }
            return SIM_VAB_EVT_CONSUMED;
        }
    }

    return SIM_VAB_EVT_NONE;
}

SimVabEventKind sim_vab_handle_char(SimVabState *vab, SimModManager *mods, char ch) {
    if (!vab || !vab->open) return SIM_VAB_EVT_NONE;
    if (vab->editing_name) {
        if (ch == 27 || ch == '\n' || ch == '\r') {
            vab->editing_name = false;
            if (!vab->craft_name[0]) sv_copy(vab->craft_name, sizeof(vab->craft_name), "CustomCraft");
            sv_set_status(vab, SIM_TR("Craft renamed", "Ракета переименована"));
            return SIM_VAB_EVT_CONSUMED;
        }
        size_t len = strlen(vab->craft_name);
        if (ch == '\b') {
            if (len > 0) vab->craft_name[len - 1U] = '\0';
            return SIM_VAB_EVT_CONSUMED;
        }
        if ((isalnum((unsigned char)ch) || ch == '-' || ch == '_' || ch == ' ') && len + 1U < SIM_VAB_NAME_MAX) {
            vab->craft_name[len] = ch;
            vab->craft_name[len + 1U] = '\0';
            return SIM_VAB_EVT_CONSUMED;
        }
        return SIM_VAB_EVT_CONSUMED;
    }
    if (ch == 27) { /* ESC */
        if (vab->show_preset_drawer) { vab->show_preset_drawer = false; return SIM_VAB_EVT_CONSUMED; }
        if (vab->show_load_drawer)   { vab->show_load_drawer = false;   return SIM_VAB_EVT_CONSUMED; }
        return SIM_VAB_EVT_EXIT;
    }
    char lo = (char)tolower((unsigned char)ch);
    if (lo == 'y') { sim_vab_redo(vab); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'b') { sim_vab_cycle_ref_body(vab); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'x') { sim_vab_cycle_symmetry(vab); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'c') { vab->angle_snap = !vab->angle_snap; return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'k') { sim_vab_cycle_skin(vab); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'z') { sim_vab_undo(vab); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'd') { sim_vab_clone_part(vab, vab->selected_part); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'g') { vab->preview_gear_deployed = !vab->preview_gear_deployed; vab->mesh_dirty = true; return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'p') { vab->preview_chute_deployed = !vab->preview_chute_deployed; vab->mesh_dirty = true; return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'r') { vab->show_ruler = !vab->show_ruler; return SIM_VAB_EVT_CONSUMED; }
    if (ch >= '0' && ch <= '4') { sim_vab_set_cam_view(vab, (int32_t)(ch - '0')); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'u') { vab->preview_solar_deployed = !vab->preview_solar_deployed; vab->mesh_dirty = true; return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'f' && mods) { sim_vab_auto_fix(vab, mods); return SIM_VAB_EVT_CONSUMED; }
    if (lo == '\t') {
        vab->mode = (vab->mode == SIM_VAB_MODE_VAB) ? SIM_VAB_MODE_SPH : SIM_VAB_MODE_VAB;
        vab->mesh_dirty = true;
        return SIM_VAB_EVT_CONSUMED;
    }
    if (ch == '\b' && vab->selected_part >= 0) {
        sim_vab_remove_part(vab, vab->selected_part);
        return SIM_VAB_EVT_CONSUMED;
    }
    if (lo == 's' && mods) {
        return sim_vab_save_current(vab, mods) ? SIM_VAB_EVT_SAVED : SIM_VAB_EVT_CONSUMED;
    }
    return SIM_VAB_EVT_NONE;
}


/* Analytical ray-cylinder intersection (axis-aligned along craft +Y) for direct 3D part clicking */
static bool sv_ray_cylinder(Vec3d ro, Vec3d rd, double cx, double cz,
                            double y0, double y1, double rad, double *out_t) {
    double ox = ro.x - cx, oz = ro.z - cz;
    double best = 1.0e30;
    bool hit = false;

    double a = rd.x * rd.x + rd.z * rd.z;
    if (a > 1.0e-10) {
        double b = 2.0 * (ox * rd.x + oz * rd.z);
        double c = ox * ox + oz * oz - rad * rad;
        double disc = b * b - 4.0 * a * c;
        if (disc >= 0.0) {
            double sq = sqrt(disc);
            double ts[2] = { (-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a) };
            for (int k = 0; k < 2; ++k) {
                if (ts[k] > 0.05 && ts[k] < best) {
                    double yh = ro.y + rd.y * ts[k];
                    if (yh >= y0 && yh <= y1) { best = ts[k]; hit = true; }
                }
            }
        }
    }
    if (fabs(rd.y) > 1.0e-8) {
        double ys[2] = { y0, y1 };
        for (int k = 0; k < 2; ++k) {
            double t = (ys[k] - ro.y) / rd.y;
            if (t > 0.05 && t < best) {
                double dx = (ro.x + rd.x * t) - cx;
                double dz = (ro.z + rd.z * t) - cz;
                if (dx * dx + dz * dz <= rad * rad) { best = t; hit = true; }
            }
        }
    }
    if (hit && out_t) *out_t = best;
    return hit;
}

int32_t sim_vab_pick_part(SimVabState *vab, float mx, float my,
                          float win_w, float win_h, double fov_y_rad) {
    if (!vab || !vab->open || vab->part_count <= 0 || win_w < 10.0f || win_h < 10.0f) return -1;

    Vec3d cam_pos;
    Mat4f view_mat;
    sim_vab_compute_camera(vab, &cam_pos, &view_mat);

    double ndc_x = ((double)mx / (double)win_w) * 2.0 - 1.0;
    double ndc_y = ((double)my / (double)win_h) * 2.0 - 1.0;
    double aspect = (double)win_w / (double)win_h;
    double tan_half = tan(fov_y_rad * 0.5);

    Vec3d right = vec3d_make((double)view_mat.m[0],  (double)view_mat.m[4],  (double)view_mat.m[8]);
    Vec3d up    = vec3d_make((double)view_mat.m[1],  (double)view_mat.m[5],  (double)view_mat.m[9]);
    Vec3d fwd   = vec3d_make(-(double)view_mat.m[2], -(double)view_mat.m[6], -(double)view_mat.m[10]);
    Vec3d ray_w = vec3d_norm(vec3d_add(fwd, vec3d_add(vec3d_scale(right, ndc_x * aspect * tan_half),
                                                      vec3d_scale(up,   -ndc_y * tan_half))));

    /* Transform world ray into craft-local coordinates (accounts for SPH horizontal rotation!) */
    Vec3d ro = cam_pos;
    Vec3d rd = ray_w;
    if (vab->mode == SIM_VAB_MODE_SPH) {
        ro = vec3d_make(cam_pos.x, cam_pos.z, 2.5 - cam_pos.y);
        rd = vec3d_make(ray_w.x,   ray_w.z,  -ray_w.y);
    }

    int32_t best_idx = -1;
    double best_t = 1.0e30;

    for (int32_t i = 0; i < vab->part_count; ++i) {
        const SimVabPart *vp = &vab->parts[i];
        const SimPartSpec *p = &vp->spec;
        int32_t sym = (p->symmetry > 0) ? p->symmetry : 1;
        double rad = fmax((double)fmaxf(p->radius_m, p->top_radius_m), 0.35);
        /* Give thin radial attachments slightly generous click hitbox for mouse & mobile fingers */
        if (p->type == SIM_PART_LANDING_LEG || p->type == SIM_PART_SOLAR_PANEL ||
            p->type == SIM_PART_FIN || p->type == SIM_PART_RADIAL_DECOUPLER) {
            rad = fmax(rad * 1.9, 0.72);
            if (p->type == SIM_PART_SOLAR_PANEL && vab->preview_solar_deploy > 0.25) {
                rad = fmax(rad, (double)p->height_m * 0.95);
            }
        }
        double y0 = (double)p->y_bottom_m;
        double y1 = y0 + fmax((double)p->height_m, 0.45);
        if (p->type == SIM_PART_BOOSTER) { y0 -= 1.1; y1 += (double)p->radius_m * 2.2; }

        for (int32_t s = 0; s < sym; ++s) {
            double ang = 2.0 * SIM_PI * (double)s / (double)sym;
            double cx = (double)p->radial_offset_m * cos(ang);
            double cz = (double)p->radial_offset_m * sin(ang);
            double t = 0.0;
            if (sv_ray_cylinder(ro, rd, cx, cz, y0, y1, rad, &t) && t < best_t) {
                best_t = t;
                best_idx = i;
            }
        }
    }

    if (best_idx >= 0) {
        vab->selected_part = best_idx;
        /* Auto-scroll right parts panel so picked part is immediately visible */
        if (best_idx < vab->parts_scroll) vab->parts_scroll = best_idx;
        else if (best_idx >= vab->parts_scroll + 8) vab->parts_scroll = best_idx - 7;
        char msg[80];
        snprintf(msg, sizeof(msg), "%s: %s (S%d)",
                 SIM_TR("Selected", "Выбрано"),
                 vab->parts[best_idx].label, vab->parts[best_idx].spec.stage_idx + 1);
        sv_set_status(vab, msg);
    }
    return best_idx;
}
