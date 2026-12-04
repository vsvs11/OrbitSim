#include "sim_vab.h"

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
            p->spec.type == SIM_PART_FIN || p->spec.type == SIM_PART_BOOSTER);
}

/* Re-stacks inline core parts cleanly from y = 0 upward, keeping radial parts anchored to host tanks */
static void sv_restack_geometry(SimVabState *vab) {
    float cur_y = 0.0f;
    float host_r = 1.25f;
    float host_y = 2.0f;

    for (int32_t i = 0; i < vab->part_count; ++i) {
        SimVabPart *p = &vab->parts[i];
        if (!sv_part_is_radial(p)) {
            p->spec.y_bottom_m = cur_y;
            if (p->spec.type == SIM_PART_TANK || p->spec.type == SIM_PART_CAPSULE) {
                host_r = fmaxf(p->spec.radius_m, 0.5f);
                host_y = cur_y + p->spec.height_m * 0.12f;
            }
            cur_y += p->spec.height_m;
        } else {
            /* Keep radial part hugging host core tank radius if its radial offset wasn't set */
            if (p->spec.radial_offset_m < 0.1f) {
                p->spec.radial_offset_m = host_r + p->spec.radius_m * 0.85f;
            }
            if (p->spec.y_bottom_m < 0.0f) p->spec.y_bottom_m = host_y;
            if (cur_y > 1.0f && p->spec.y_bottom_m > cur_y - 0.5f) {
                p->spec.y_bottom_m = fmaxf(0.5f, host_y);
            }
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
        sv_copy(rep->warning, sizeof(rep->warning), "EMPTY HANGAR - ADD A POD");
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
        double m_fuel = p->spec.fuel_cap_kg * mult;
        double m_tot = m_dry + m_fuel;
        double y_mid = (double)p->spec.y_bottom_m + (double)p->spec.height_m * 0.5;

        rep->dry_mass_kg  += m_dry;
        rep->fuel_mass_kg += m_fuel;
        rep->monoprop_kg  += p->monoprop_kg * mult;
        rep->electric_ec  += p->electric_ec * mult;
        if (p->is_pod || p->spec.type == SIM_PART_CAPSULE) rep->has_command_pod = true;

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

        /* Aerodynamic lift / drag pressure center */
        double aero_w = p->lift_area_m2 * mult;
        if (p->spec.type == SIM_PART_FIN && aero_w < 0.1) aero_w = 2.2 * mult;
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

    /* Per-stage Tsiolkovsky dV & Sea-Level / Vacuum TWR */
    for (int32_t s = 0; s < bp.stage_count; ++s) {
        double m_wet = 0.0;
        for (int32_t k = s; k < bp.stage_count; ++k) {
            m_wet += bp.stage_dry_mass_kg[k] + bp.stage_fuel_cap_kg[k];
        }
        double fuel = bp.stage_fuel_cap_kg[s];
        double m_dry = m_wet - fuel;
        double w_n = m_wet * SIM_G0_MPS2;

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
        sv_copy(rep->warning, sizeof(rep->warning), "WARN: NO COMMAND POD / PROBE");
    } else if (!rep->has_cot) {
        sv_copy(rep->warning, sizeof(rep->warning), "WARN: NO ENGINES ATTACHED");
    } else if (!rep->twr_ok) {
        sv_copy(rep->warning, sizeof(rep->warning), "WARN: STAGE 1 TWR < 1.02");
    } else if (!rep->aero_stable) {
        sv_copy(rep->warning, sizeof(rep->warning), "WARN: CoL AHEAD OF CoM (ADD FINS)");
    } else {
        sv_copy(rep->warning, sizeof(rep->warning), "NOMINAL - READY FOR LAUNCH");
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
            } else if (vp->spec.type == SIM_PART_PARACHUTE) {
                sv_copy(vp->label, sizeof(vp->label), "Recovery Chute");
            }
        }
    }

    sim_vab_recompute(vab);
    vab->cam_height_m = fmax(4.0, vab->report.total_height_m * 0.45);
    vab->cam_dist_m   = fmax(18.0, vab->report.total_height_m * 1.45);
}

void sim_vab_load_preset(SimVabState *vab, const SimModManager *mods, int32_t preset_idx) {
    if (!vab) return;
    if (preset_idx == 3 && mods) {
        /* Preset 3: StarDart Mk2 SPH Spaceplane starter */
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
        sv_set_status(vab, "Loaded SPH Spaceplane: StarDart-SPH");
        vab->cam_height_m = 4.0;
        vab->cam_dist_m = 26.0;
        return;
    }

    SimCraftBlueprint bp;
    sim_bp_build_preset(&bp, (preset_idx >= 0 && preset_idx <= 2) ? preset_idx : 0);
    sv_import_blueprint(vab, &bp, NULL, false);
    char msg[64];
    snprintf(msg, sizeof(msg), "Loaded Preset: %s", vab->craft_name);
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
        if (vab) sv_set_status(vab, "MAX PARTS (24) REACHED!");
        return -1;
    }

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

    /* Radial parts attach around the selected (or bottom) tank with active symmetry */
    bool attach_radial = entry->radial_attachable && (!entry->stack_attachable || vab->symmetry_mode > 1);
    if (attach_radial) {
        int32_t host = (vab->selected_part >= 0 && vab->selected_part < idx) ? vab->selected_part : 0;
        for (int32_t i = 0; i < idx; ++i) {
            if (vab->parts[i].spec.type == SIM_PART_TANK) {
                if (vab->selected_part == i) { host = i; break; }
                host = i;
            }
        }
        float host_r = (idx > 0) ? fmaxf(vab->parts[host].spec.radius_m, 0.6f) : 1.25f;
        float host_y = (idx > 0) ? (vab->parts[host].spec.y_bottom_m + vab->parts[host].spec.height_m * 0.15f) : 1.5f;
        vp->spec.symmetry = (vab->symmetry_mode > 0) ? vab->symmetry_mode : 2;
        vp->spec.radial_offset_m = host_r + vp->spec.radius_m * 0.88f;
        vp->spec.y_bottom_m = host_y;
        vp->spec.stage_idx = (idx > 0) ? vab->parts[host].spec.stage_idx : 0;
    } else {
        vp->spec.symmetry = 1;
        vp->spec.radial_offset_m = 0.0f;
        vp->spec.stage_idx = top_stage;
        if (entry->spec.type == SIM_PART_DECOUPLER && !entry->is_docking_port && top_stage > 0) {
            /* Decoupler stays attached to the stage immediately below it */
            vp->spec.stage_idx = (idx > 0) ? vab->parts[idx - 1].spec.stage_idx : 0;
        }
    }

    vab->selected_part = idx;
    sim_vab_recompute(vab);

    char msg[80];
    snprintf(msg, sizeof(msg), "Added %s (x%d, STG %d)", vp->label, vp->spec.symmetry, vp->spec.stage_idx + 1);
    sv_set_status(vab, msg);
    return idx;
}

bool sim_vab_remove_part(SimVabState *vab, int32_t part_idx) {
    if (!vab || part_idx < 0 || part_idx >= vab->part_count) return false;
    char removed[40];
    sv_copy(removed, sizeof(removed), vab->parts[part_idx].label);
    for (int32_t i = part_idx; i + 1 < vab->part_count; ++i) {
        vab->parts[i] = vab->parts[i + 1];
    }
    vab->part_count--;
    if (vab->selected_part >= vab->part_count) vab->selected_part = vab->part_count - 1;
    sim_vab_recompute(vab);
    char msg[72];
    snprintf(msg, sizeof(msg), "Removed %s", removed);
    sv_set_status(vab, msg);
    return true;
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
        out_bp->parts[out_bp->part_count++] = vab->parts[i].spec;
    }
    sim_bp_finalize(out_bp);
    return true;
}

void sim_vab_build_preview_vessel(const SimVabState *vab, SimVessel *out_vessel,
                                  char *out_name_buf, size_t name_cap) {
    if (!vab || !out_vessel) return;
    memset(out_vessel, 0, sizeof(*out_vessel));
    sim_vab_export_blueprint(vab, &out_vessel->bp, out_name_buf, name_cap);
    sim_vessel_reset_fuels(out_vessel);
    out_vessel->pos_m = vec3d_make(0.0, 0.0, 0.0);
    /* VAB = upright +Y, SPH = horizontal fuselage pitched 90 deg along +Z runway axis */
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
    vab->cam_height_m += dy_m;
    if (vab->cam_height_m < 0.0)   vab->cam_height_m = 0.0;
    if (vab->cam_height_m > 120.0) vab->cam_height_m = 120.0;
}

void sim_vab_step(SimVabState *vab, double dt_s) {
    if (!vab) return;
    if (vab->status_timer_s > 0.0f) {
        vab->status_timer_s -= (float)dt_s;
        if (vab->status_timer_s < 0.0f) vab->status_timer_s = 0.0f;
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
    sim_hud_gpu_rect(batch, 18.0f, 14.0f, 82.0f, 28.0f, is_sph ? 0.16f : 0.12f, is_sph ? 0.36f : 0.30f, is_sph ? 0.52f : 0.46f, 0.92f);
    sim_hud_gpu_text(batch, 26.0f, 21.0f, 13.0f, 0.96f, 0.98f, 1.00f, 1.0f, is_sph ? "MODE:SPH" : "MODE:VAB");

    char title_buf[80];
    snprintf(title_buf, sizeof(title_buf), "CRAFT: %s  (%d PARTS)", vab->craft_name, vab->part_count);
    sim_hud_gpu_text(batch, 114.0f, 20.0f, 14.0f, 0.94f, 0.98f, 1.00f, 1.0f, title_buf);

    /* Top-right Action Buttons: [NEW] [PRESET] [LOAD] [SAVE] [LAUNCH] [EXIT] */
    float bx = win_w - 498.0f;
    const char *btns[6] = { "NEW", "PRESET", "LOAD", "SAVE", "LAUNCH", "EXIT" };
    float bw[6] = { 62.0f, 76.0f, 68.0f, 68.0f, 106.0f, 68.0f };
    for (int i = 0; i < 6; ++i) {
        float cr = (i == 4) ? 0.12f : ((i == 5) ? 0.46f : 0.10f);
        float cg = (i == 4) ? 0.56f : ((i == 5) ? 0.14f : 0.18f);
        float cb = (i == 4) ? 0.24f : ((i == 5) ? 0.14f : 0.30f);
        sim_hud_gpu_rect(batch, bx, 14.0f, bw[i], 28.0f, cr, cg, cb, 0.94f);
        sim_hud_gpu_text(batch, bx + 10.0f, 21.0f, 13.0f, 0.96f, 0.98f, 1.00f, 1.0f, btns[i]);
        bx += bw[i] + 6.0f;
    }

    /* 2. Left Panel: 7 Category Tabs + Part Catalog + Bottom Engineering Tools */
    float lx = 10.0f, ly = 58.0f, lw = 286.0f, lh = win_h - 68.0f;
    sim_hud_gpu_panel(batch, lx, ly, lw, lh, ar, ag, ab);

    /* Category tabs (2 rows: 4 + 3) */
    for (int c = 0; c < (int)SIM_CAT_COUNT; ++c) {
        float tx = lx + 6.0f + (float)(c % 4) * 69.0f;
        float ty = ly + 6.0f + (float)(c / 4) * 26.0f;
        bool act = ((int)vab->active_cat == c);
        sim_hud_gpu_rect(batch, tx, ty, 66.0f, 22.0f,
                         act ? ar * 0.65f : 0.08f, act ? ag * 0.65f : 0.11f, act ? ab * 0.65f : 0.17f, 0.92f);
        sim_hud_gpu_text(batch, tx + 4.0f, ty + 5.0f, 10.5f, 0.95f, 0.98f, 1.00f, 1.0f,
                         sim_part_category_name((SimPartCategory)c));
    }

    /* Part list inside active category */
    uint32_t cat_idxs[SIM_MODS_MAX_PARTS];
    uint32_t cat_cnt = sv_collect_cat_indices(mods, vab->active_cat, cat_idxs, SIM_MODS_MAX_PARTS);
    float list_y = ly + 64.0f;
    float tools_h = 124.0f;
    int max_rows = (int)((lh - 64.0f - tools_h - 10.0f) / 42.0f);
    if (max_rows < 3) max_rows = 3;

    for (int r = 0; r < max_rows; ++r) {
        int idx = vab->catalog_scroll + r;
        if (idx < 0 || (uint32_t)idx >= cat_cnt) break;
        const SimPartCatalogEntry *pe = &mods->catalog[cat_idxs[idx]];
        float ry = list_y + (float)r * 42.0f;
        sim_hud_gpu_rect(batch, lx + 8.0f, ry, lw - 16.0f, 38.0f, 0.07f, 0.11f, 0.17f, 0.88f);
        sim_hud_gpu_text(batch, lx + 14.0f, ry + 5.0f, 12.0f, 0.94f, 0.98f, 1.00f, 1.0f, pe->title);

        char sub[64];
        if (pe->spec.thrust_vac_n > 1.0) {
            snprintf(sub, sizeof(sub), "%.0fkN  Isp:%.0fs  %.1ft [%s]",
                     pe->spec.thrust_vac_n * 1e-3, pe->spec.isp_vac_s,
                     (pe->spec.dry_mass_kg + pe->spec.fuel_cap_kg) * 1e-3, pe->mod_source);
        } else if (pe->spec.fuel_cap_kg > 1.0) {
            snprintf(sub, sizeof(sub), "Fuel:%.1ft  Dry:%.1ft  R:%.2fm",
                     pe->spec.fuel_cap_kg * 1e-3, pe->spec.dry_mass_kg * 1e-3, pe->spec.radius_m);
        } else {
            snprintf(sub, sizeof(sub), "Mass:%.2ft  R:%.2fm  [%s]",
                     pe->spec.dry_mass_kg * 1e-3, pe->spec.radius_m, pe->mod_source);
        }
        sim_hud_gpu_text(batch, lx + 14.0f, ry + 21.0f, 10.2f, 0.62f, 0.80f, 0.92f, 0.95f, sub);
        sim_hud_gpu_rect(batch, lx + lw - 42.0f, ry + 7.0f, 28.0f, 24.0f, 0.12f, 0.44f, 0.24f, 0.92f);
        sim_hud_gpu_text(batch, lx + lw - 33.0f, ry + 12.0f, 13.0f, 1.0f, 1.0f, 1.0f, 1.0f, "+");
    }

    /* Bottom Engineering Tools Strip */
    float ty = ly + lh - tools_h;
    sim_hud_gpu_rect(batch, lx + 6.0f, ty, lw - 12.0f, 2.0f, ar, ag, ab, 0.65f);

    char sym_s[24], snap_s[24], skin_s[28];
    snprintf(sym_s, sizeof(sym_s), "SYM: %dX", vab->symmetry_mode);
    snprintf(snap_s, sizeof(snap_s), "SNAP:%s", vab->angle_snap ? "15D" : "OFF");
    snprintf(skin_s, sizeof(skin_s), "SKIN:%s", sim_part_skin_name(vab->active_skin));

    sim_hud_gpu_rect(batch, lx + 8.0f,   ty + 8.0f, 86.0f, 24.0f, 0.10f, 0.18f, 0.28f, 0.92f);
    sim_hud_gpu_text(batch, lx + 14.0f,  ty + 14.0f, 11.5f, 0.95f, 0.98f, 1.0f, 1.0f, sym_s);
    sim_hud_gpu_rect(batch, lx + 98.0f,  ty + 8.0f, 86.0f, 24.0f, 0.10f, 0.18f, 0.28f, 0.92f);
    sim_hud_gpu_text(batch, lx + 104.0f, ty + 14.0f, 11.5f, 0.95f, 0.98f, 1.0f, 1.0f, snap_s);
    sim_hud_gpu_rect(batch, lx + 188.0f, ty + 8.0f, 90.0f, 24.0f, 0.10f, 0.18f, 0.28f, 0.92f);
    sim_hud_gpu_text(batch, lx + 193.0f, ty + 14.0f, 10.5f, 0.98f, 0.88f, 0.55f, 1.0f, skin_s);

    /* CoM / CoL / CoT Toggle Buttons */
    sim_hud_gpu_rect(batch, lx + 8.0f,   ty + 38.0f, 86.0f, 24.0f, vab->show_com ? 0.45f : 0.10f, vab->show_com ? 0.38f : 0.12f, 0.08f, 0.92f);
    sim_hud_gpu_text(batch, lx + 24.0f,  ty + 44.0f, 11.5f, 1.00f, 0.92f, 0.22f, 1.0f, "CoM");
    sim_hud_gpu_rect(batch, lx + 98.0f,  ty + 38.0f, 86.0f, 24.0f, 0.08f, vab->show_col ? 0.36f : 0.12f, vab->show_col ? 0.46f : 0.16f, 0.92f);
    sim_hud_gpu_text(batch, lx + 114.0f, ty + 44.0f, 11.5f, 0.25f, 0.92f, 1.00f, 1.0f, "CoL");
    sim_hud_gpu_rect(batch, lx + 188.0f, ty + 38.0f, 90.0f, 24.0f, vab->show_cot ? 0.44f : 0.12f, 0.10f, vab->show_cot ? 0.38f : 0.16f, 0.92f);
    sim_hud_gpu_text(batch, lx + 206.0f, ty + 44.0f, 11.5f, 1.00f, 0.36f, 0.88f, 1.0f, "CoT");

    /* Action Groups Strip (1..0, G, U) for Selected Part */
    sim_hud_gpu_text(batch, lx + 10.0f, ty + 68.0f, 10.5f, 0.72f, 0.86f, 0.96f, 0.95f, "ACTION GROUPS (SELECTED PART):");
    uint16_t sel_ag = (vab->selected_part >= 0 && vab->selected_part < vab->part_count)
                          ? vab->parts[vab->selected_part].action_groups : 0U;
    static const char *ag_lbl[12] = { "1","2","3","4","5","6","7","8","9","0","G","U" };
    for (int g = 0; g < 12; ++g) {
        float gx = lx + 8.0f + (float)g * 22.5f;
        bool on = ((sel_ag & (1U << g)) != 0);
        sim_hud_gpu_rect(batch, gx, ty + 86.0f, 20.5f, 24.0f,
                         on ? 0.16f : 0.08f, on ? 0.48f : 0.11f, on ? 0.28f : 0.16f, 0.92f);
        sim_hud_gpu_text(batch, gx + 5.0f, ty + 92.0f, 11.5f, 0.96f, 0.98f, 1.0f, 1.0f, ag_lbl[g]);
    }

    /* 3. Right Panel: STAGING & PARTS + Live ENGINEER REPORT */
    float rw = 286.0f, rx = win_w - rw - 10.0f, ry = 58.0f, rh = win_h - 68.0f;
    sim_hud_gpu_panel(batch, rx, ry, rw, rh, ar, ag, ab);
    sim_hud_gpu_text(batch, rx + 10.0f, ry + 8.0f, 12.5f, ar, ag, ab, 1.0f, "STAGING & ASSEMBLY");

    float eng_h = 204.0f;
    int max_p = (int)((rh - 30.0f - eng_h) / 26.0f);
    if (max_p < 4) max_p = 4;
    for (int32_t i = 0; i < vab->part_count && i < max_p; ++i) {
        const SimVabPart *vp = &vab->parts[i];
        float py = ry + 28.0f + (float)i * 26.0f;
        bool sel = (i == vab->selected_part);
        sim_hud_gpu_rect(batch, rx + 6.0f, py, rw - 12.0f, 23.0f,
                         sel ? 0.16f : 0.07f, sel ? 0.30f : 0.10f, sel ? 0.44f : 0.15f, 0.90f);
        char pbuf[48];
        snprintf(pbuf, sizeof(pbuf), "S%d %s%s", vp->spec.stage_idx + 1, vp->label,
                 (vp->spec.symmetry > 1) ? "*" : "");
        sim_hud_gpu_text(batch, rx + 10.0f, py + 5.0f, 11.0f, 0.94f, 0.97f, 1.0f, 1.0f, pbuf);

        /* [-S] [+S] [X] compact buttons per part */
        sim_hud_gpu_rect(batch, rx + rw - 82.0f, py + 2.0f, 22.0f, 19.0f, 0.12f, 0.20f, 0.30f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 75.0f, py + 5.0f, 11.0f, 0.95f, 0.95f, 1.0f, 1.0f, "-");
        sim_hud_gpu_rect(batch, rx + rw - 57.0f, py + 2.0f, 22.0f, 19.0f, 0.12f, 0.20f, 0.30f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 50.0f, py + 5.0f, 11.0f, 0.95f, 0.95f, 1.0f, 1.0f, "+");
        sim_hud_gpu_rect(batch, rx + rw - 32.0f, py + 2.0f, 22.0f, 19.0f, 0.44f, 0.12f, 0.12f, 0.92f);
        sim_hud_gpu_text(batch, rx + rw - 25.0f, py + 5.0f, 11.0f, 1.0f, 0.90f, 0.90f, 1.0f, "X");
    }

    /* Live Engineer Report */
    float ey = ry + rh - eng_h;
    sim_hud_gpu_rect(batch, rx + 6.0f, ey, rw - 12.0f, 2.0f, ar, ag, ab, 0.70f);
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 8.0f, 12.5f, ar, ag, ab, 1.0f, "ENGINEER REPORT");

    const SimVabReport *rep = &vab->report;
    char line[72];
    snprintf(line, sizeof(line), "MASS: %.1fT (DRY %.1fT)", rep->wet_mass_kg * 1e-3, rep->dry_mass_kg * 1e-3);
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 28.0f, 11.5f, 0.92f, 0.96f, 1.0f, 1.0f, line);
    snprintf(line, sizeof(line), "TOT dV: %.0f VAC / %.0f SL", rep->total_dv_vac, rep->total_dv_sl);
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 45.0f, 11.5f, 0.48f, 0.96f, 0.72f, 1.0f, line);
    snprintf(line, sizeof(line), "H:%.1fM  CoM:%.1fM  CoL:%.1fM",
             rep->total_height_m, rep->com_m.y, rep->col_m.y);
    sim_hud_gpu_text(batch, rx + 10.0f, ey + 62.0f, 11.0f, 0.86f, 0.90f, 0.96f, 1.0f, line);

    for (int32_t s = 0; s < rep->stage_count && s < 4; ++s) {
        snprintf(line, sizeof(line), "S%d: TWR %.2f/%.2f  dV %.0f",
                 s + 1, rep->stage_twr_sl[s], rep->stage_twr_vac[s], rep->stage_dv_vac[s]);
        sim_hud_gpu_text(batch, rx + 10.0f, ey + 82.0f + (float)s * 18.0f, 11.0f, 0.80f, 0.90f, 0.98f, 1.0f, line);
    }

    bool ok_all = (rep->has_command_pod && rep->has_cot && rep->twr_ok && rep->aero_stable);
    sim_hud_gpu_rect(batch, rx + 8.0f, ey + eng_h - 32.0f, rw - 16.0f, 24.0f,
                     ok_all ? 0.10f : 0.46f, ok_all ? 0.36f : 0.18f, ok_all ? 0.18f : 0.08f, 0.92f);
    sim_hud_gpu_text(batch, rx + 14.0f, ey + eng_h - 26.0f, 11.0f,
                     ok_all ? 0.48f : 1.00f, ok_all ? 1.00f : 0.72f, ok_all ? 0.56f : 0.24f, 1.0f, rep->warning);

    /* 4. Optional Load Craft Drawer (center modal) */
    if (vab->show_load_drawer && mods) {
        float mw = 360.0f, mh = 320.0f;
        float mx0 = (win_w - mw) * 0.5f, my0 = (win_h - mh) * 0.5f;
        sim_hud_gpu_panel(batch, mx0, my0, mw, mh, ar, ag, ab);
        sim_hud_gpu_text(batch, mx0 + 14.0f, my0 + 10.0f, 13.5f, ar, ag, ab, 1.0f, "LOAD SAVED / MOD CRAFT");
        if (mods->craft_count == 0) {
            sim_hud_gpu_text(batch, mx0 + 14.0f, my0 + 46.0f, 12.0f, 0.78f, 0.84f, 0.90f, 1.0f, "No .craft files found in crafts/");
        }
        for (uint32_t i = 0; i < mods->craft_count && i < 8U; ++i) {
            float iy = my0 + 38.0f + (float)i * 30.0f;
            sim_hud_gpu_rect(batch, mx0 + 10.0f, iy, mw - 20.0f, 26.0f, 0.08f, 0.14f, 0.22f, 0.92f);
            char cbuf[64];
            snprintf(cbuf, sizeof(cbuf), "%s  [%s]", mods->crafts[i].name, mods->crafts[i].mod_source);
            sim_hud_gpu_text(batch, mx0 + 16.0f, iy + 6.0f, 12.0f, 0.95f, 0.98f, 1.0f, 1.0f, cbuf);
        }
    }

    /* 5. Status Toast Banner (bottom center) */
    if (vab->status_timer_s > 0.01f && vab->status_msg[0]) {
        float tw = 420.0f, tx = (win_w - tw) * 0.5f, ty_b = win_h - 42.0f;
        sim_hud_gpu_panel(batch, tx, ty_b, tw, 30.0f, ar, ag, ab);
        sim_hud_gpu_text(batch, tx + 14.0f, ty_b + 8.0f, 12.5f, 0.96f, 0.98f, 1.0f, 1.0f, vab->status_msg);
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

    /* 1. Top Toolbar Buttons */
    if (sv_pt_in(mx, my, 18.0f, 14.0f, 82.0f, 28.0f)) {
        vab->mode = (vab->mode == SIM_VAB_MODE_VAB) ? SIM_VAB_MODE_SPH : SIM_VAB_MODE_VAB;
        sv_set_status(vab, (vab->mode == SIM_VAB_MODE_SPH) ? "Switched to SPH (Horizontal Plane)" : "Switched to VAB (Vertical Rocket)");
        vab->mesh_dirty = true;
        return SIM_VAB_EVT_CONSUMED;
    }

    float bx = win_w - 498.0f;
    float bw[6] = { 62.0f, 76.0f, 68.0f, 68.0f, 106.0f, 68.0f };
    for (int i = 0; i < 6; ++i) {
        if (sv_pt_in(mx, my, bx, 14.0f, bw[i], 28.0f)) {
            if (i == 0) { /* NEW */
                vab->part_count = 0;
                vab->selected_part = -1;
                sv_copy(vab->craft_name, sizeof(vab->craft_name), "NewCraft");
                sim_vab_recompute(vab);
                sv_set_status(vab, "Cleared hangar - start building!");
                return SIM_VAB_EVT_CONSUMED;
            } else if (i == 1) { /* PRESET cycle (0..3) */
                static int32_t p_cyc = 0;
                p_cyc = (p_cyc + 1) % 4;
                sim_vab_load_preset(vab, mods, p_cyc);
                return SIM_VAB_EVT_LOADED;
            } else if (i == 2) { /* LOAD drawer */
                sim_mods_rescan(mods);
                vab->show_load_drawer = true;
                return SIM_VAB_EVT_CONSUMED;
            } else if (i == 3) { /* SAVE */
                return sim_vab_save_current(vab, mods) ? SIM_VAB_EVT_SAVED : SIM_VAB_EVT_CONSUMED;
            } else if (i == 4) { /* LAUNCH */
                if (vab->part_count <= 0) {
                    sv_set_status(vab, "Cannot launch empty craft!");
                    return SIM_VAB_EVT_CONSUMED;
                }
                return SIM_VAB_EVT_LAUNCH;
            } else if (i == 5) { /* EXIT */
                return SIM_VAB_EVT_EXIT;
            }
        }
        bx += bw[i] + 6.0f;
    }

    /* 2. Left Panel (Categories, Parts, Tools, Action Groups) */
    float lx = 10.0f, ly = 58.0f, lw = 286.0f, lh = win_h - 68.0f;
    if (sv_pt_in(mx, my, lx, ly, lw, lh)) {
        for (int c = 0; c < (int)SIM_CAT_COUNT; ++c) {
            float tx = lx + 6.0f + (float)(c % 4) * 69.0f;
            float ty = ly + 6.0f + (float)(c / 4) * 26.0f;
            if (sv_pt_in(mx, my, tx, ty, 66.0f, 22.0f)) {
                vab->active_cat = (SimPartCategory)c;
                vab->catalog_scroll = 0;
                return SIM_VAB_EVT_CONSUMED;
            }
        }

        uint32_t cat_idxs[SIM_MODS_MAX_PARTS];
        uint32_t cat_cnt = sv_collect_cat_indices(mods, vab->active_cat, cat_idxs, SIM_MODS_MAX_PARTS);
        float list_y = ly + 64.0f;
        float tools_h = 124.0f;
        int max_rows = (int)((lh - 64.0f - tools_h - 10.0f) / 42.0f);
        if (max_rows < 3) max_rows = 3;

        for (int r = 0; r < max_rows; ++r) {
            int idx = vab->catalog_scroll + r;
            if (idx < 0 || (uint32_t)idx >= cat_cnt) break;
            float ry = list_y + (float)r * 42.0f;
            if (sv_pt_in(mx, my, lx + 8.0f, ry, lw - 16.0f, 38.0f)) {
                sim_vab_add_catalog_part(vab, &mods->catalog[cat_idxs[idx]]);
                return SIM_VAB_EVT_CONSUMED;
            }
        }

        float ty = ly + lh - tools_h;
        if (sv_pt_in(mx, my, lx + 8.0f,   ty + 8.0f, 86.0f, 24.0f)) { sim_vab_cycle_symmetry(vab); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 98.0f,  ty + 8.0f, 86.0f, 24.0f)) { vab->angle_snap = !vab->angle_snap; return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 188.0f, ty + 8.0f, 90.0f, 24.0f)) { sim_vab_cycle_skin(vab); return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 8.0f,   ty + 38.0f, 86.0f, 24.0f)) { vab->show_com = !vab->show_com; return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 98.0f,  ty + 38.0f, 86.0f, 24.0f)) { vab->show_col = !vab->show_col; return SIM_VAB_EVT_CONSUMED; }
        if (sv_pt_in(mx, my, lx + 188.0f, ty + 38.0f, 90.0f, 24.0f)) { vab->show_cot = !vab->show_cot; return SIM_VAB_EVT_CONSUMED; }

        for (int g = 0; g < 12; ++g) {
            float gx = lx + 8.0f + (float)g * 22.5f;
            if (sv_pt_in(mx, my, gx, ty + 86.0f, 20.5f, 24.0f)) {
                sim_vab_toggle_action_group(vab, (uint16_t)(1U << g));
                return SIM_VAB_EVT_CONSUMED;
            }
        }
        return SIM_VAB_EVT_CONSUMED;
    }

    /* 3. Right Panel (Staging & Part Selection) */
    float rw = 286.0f, rx = win_w - rw - 10.0f, ry = 58.0f, rh = win_h - 68.0f;
    if (sv_pt_in(mx, my, rx, ry, rw, rh)) {
        float eng_h = 204.0f;
        int max_p = (int)((rh - 30.0f - eng_h) / 26.0f);
        if (max_p < 4) max_p = 4;
        for (int32_t i = 0; i < vab->part_count && i < max_p; ++i) {
            float py = ry + 28.0f + (float)i * 26.0f;
            if (sv_pt_in(mx, my, rx + rw - 82.0f, py + 2.0f, 22.0f, 19.0f)) {
                sim_vab_shift_part_stage(vab, i, -1);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + rw - 57.0f, py + 2.0f, 22.0f, 19.0f)) {
                sim_vab_shift_part_stage(vab, i, +1);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + rw - 32.0f, py + 2.0f, 22.0f, 19.0f)) {
                sim_vab_remove_part(vab, i);
                return SIM_VAB_EVT_CONSUMED;
            }
            if (sv_pt_in(mx, my, rx + 6.0f, py, rw - 12.0f, 23.0f)) {
                vab->selected_part = i;
                return SIM_VAB_EVT_CONSUMED;
            }
        }
        return SIM_VAB_EVT_CONSUMED;
    }

    return SIM_VAB_EVT_NONE;
}

SimVabEventKind sim_vab_handle_char(SimVabState *vab, SimModManager *mods, char ch) {
    if (!vab || !vab->open) return SIM_VAB_EVT_NONE;
    if (ch == 27) { /* ESC */
        if (vab->show_load_drawer) { vab->show_load_drawer = false; return SIM_VAB_EVT_CONSUMED; }
        return SIM_VAB_EVT_EXIT;
    }
    char lo = (char)tolower((unsigned char)ch);
    if (lo == 'x') { sim_vab_cycle_symmetry(vab); return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'c') { vab->angle_snap = !vab->angle_snap; return SIM_VAB_EVT_CONSUMED; }
    if (lo == 'k') { sim_vab_cycle_skin(vab); return SIM_VAB_EVT_CONSUMED; }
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
