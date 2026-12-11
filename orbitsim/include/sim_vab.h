#ifndef SIM_VAB_H
#define SIM_VAB_H

#include "sim_core.h"
#include "sim_vessel.h"
#include "sim_mods.h"
#include "sim_hud_gpu.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_VAB_NAME_MAX        40U
#define SIM_VAB_MAX_OVERLAY_V   4096U
#define SIM_VAB_UNDO_CAP        12U

/* Action Group bitmask constants (AG 1..10 + Gear G + Lights U) */
#define SIM_AG_1                (1U << 0)
#define SIM_AG_2                (1U << 1)
#define SIM_AG_3                (1U << 2)
#define SIM_AG_4                (1U << 3)
#define SIM_AG_5                (1U << 4)
#define SIM_AG_6                (1U << 5)
#define SIM_AG_7                (1U << 6)
#define SIM_AG_8                (1U << 7)
#define SIM_AG_9                (1U << 8)
#define SIM_AG_0                (1U << 9)
#define SIM_AG_GEAR             (1U << 10)
#define SIM_AG_LIGHTS           (1U << 11)

typedef enum {
    SIM_VAB_MODE_VAB = 0,       /* Vertical rocket assembly (Vehicle Assembly Building) */
    SIM_VAB_MODE_SPH            /* Horizontal spaceplane assembly (Spaceplane Hangar) */
} SimVabMode;

typedef enum {
    SIM_VAB_EVT_NONE = 0,
    SIM_VAB_EVT_CONSUMED,       /* UI click/key consumed inside VAB */
    SIM_VAB_EVT_LAUNCH,         /* Roll out current craft onto launchpad / runway */
    SIM_VAB_EVT_EXIT,           /* Return to flight / main menu without launching */
    SIM_VAB_EVT_SAVED,          /* Blueprint saved to crafts/<name>.craft */
    SIM_VAB_EVT_LOADED          /* Blueprint loaded from file or preset */
} SimVabEventKind;

typedef struct {
    char catalog_id[32];        /* Link back to SimPartCatalogEntry (empty if preset raw part) */
    char label[40];
    SimPartSpec spec;
    SimPartSkin skin;
    uint16_t action_groups;     /* Bitmask of SIM_AG_* */
    float angle_offset_deg;     /* Radial placement azimuth */
    float fuel_fill_pct;        /* KSP Tweakable: tank/booster propellant fill [0..100] */
    float thrust_limit_pct;     /* KSP Tweakable: engine/booster thrust limiter [10..100] */
    double eject_force_kn;
    double lift_area_m2;
    double monoprop_kg;
    double electric_ec;
    double torque_knm;
    bool is_pod;
    bool is_docking_port;
    bool is_landing_gear;
    bool is_solar_panel;
} SimVabPart;

typedef struct {
    double wet_mass_kg;
    double dry_mass_kg;
    double fuel_mass_kg;
    double monoprop_kg;
    double electric_ec;
    double total_height_m;
    double max_radius_m;

    int32_t stage_count;
    double stage_dv_sl[SIM_MAX_STAGES];
    double stage_dv_vac[SIM_MAX_STAGES];
    double stage_twr_sl[SIM_MAX_STAGES];
    double stage_twr_vac[SIM_MAX_STAGES];
    double stage_burn_s[SIM_MAX_STAGES];
    double total_dv_sl;
    double total_dv_vac;

    /* 3D Vehicle-local Engineering Vectors (meters, +Y = nose in VAB) */
    Vec3d com_m;                /* Center of Mass */
    Vec3d col_m;                /* Center of Lift / Aerodynamic Pressure */
    Vec3d cot_m;                /* Center of Thrust (lowest active booster stage) */
    Vec3d cot_dir;              /* Unit thrust direction (+Y) */
    bool has_com;
    bool has_col;
    bool has_cot;

    bool has_command_pod;
    bool aero_stable;           /* True if CoL is behind (below) CoM */
    bool twr_ok;                /* True if Stage 0 TWR_sl >= 1.05 */
    char warning[64];
} SimVabReport;

typedef struct {
    bool open;
    SimVabMode mode;
    char craft_name[SIM_VAB_NAME_MAX];
    bool editing_name;

    /* Hangar 3D Orbit Camera */
    double cam_yaw;
    double cam_pitch;
    double cam_dist_m;
    double cam_height_m;

    /* Assembly Part Stack */
    SimVabPart parts[SIM_MAX_PARTS];
    int32_t part_count;
    int32_t selected_part;      /* -1 if none */
    bool mesh_dirty;

    /* Undo History Ring */
    struct {
        SimVabPart parts[SIM_MAX_PARTS];
        int32_t part_count;
        int32_t selected_part;
    } undo_stack[SIM_VAB_UNDO_CAP];
    int32_t undo_count;
    struct {
        SimVabPart parts[SIM_MAX_PARTS];
        int32_t part_count;
        int32_t selected_part;
    } redo_stack[SIM_VAB_UNDO_CAP];
    int32_t redo_count;

    /* Builder Tools */
    SimPartCategory active_cat;
    int32_t catalog_scroll;
    int32_t parts_scroll;
    int32_t preset_idx;         /* 0=Orbital-9, 1=Lunar-V, 2=Aero-X1, 3=Selena-2, 4=StarDart */
    int32_t symmetry_mode;      /* 1, 2, 3, 4, 6, 8 */
    bool angle_snap;
    float snap_step_deg;        /* 15 deg default */
    SimPartSkin active_skin;
    bool show_com;
    bool show_col;
    bool show_cot;
    bool show_load_drawer;
    bool show_preset_drawer;    /* KSP Preset Blueprint Browser modal */
    int32_t load_scroll;
    int32_t active_ag_tab;      /* -1 = Staging view, >=0 = Action Group editor */
    int32_t ref_body_idx;       /* Reference planet for TWR (0=Earth, 1=Moon, 2=Mars, 3=Venus, 4=Europa) */
    bool ref_vacuum_mode;       /* False = Sea-Level/Atmo, True = Vacuum dV/TWR readout */

    /* Stage 7 Advanced Hangar Mechanics: Attach Mode + Live Leg/Solar Animation Preview */
    int32_t attach_mode;        /* 0 = AUTO/STACK TOP, 1 = INSERT ABOVE SEL, 2 = FORCE RADIAL */
    bool preview_gear_deployed;
    double preview_gear_deploy;
    bool preview_solar_deployed;
    double preview_solar_deploy;
    bool preview_chute_deployed;
    double preview_chute_deploy;
    bool show_ruler;            /* 3D vertical height meter ruler & gizmo axes */

    /* Live Engineer Report & Status Banner */
    SimVabReport report;
    char status_msg[96];
    float status_timer_s;
} SimVabState;

/* ============================================================================
 * Public API: VAB/SPH Assembly, Physics Report, 3D Preview & GPU HUD Controls
 * ============================================================================ */

void sim_vab_init(SimVabState *vab, const SimModManager *mods);

/* Opens VAB/SPH loaded with a copy of current blueprint (or default starter if NULL) */
void sim_vab_open(SimVabState *vab, const SimModManager *mods,
                  const SimCraftBlueprint *initial_bp, bool sph_mode);
void sim_vab_close(SimVabState *vab);

/* Loads a stock preset (0=Orbital-9, 1=Lunar-V, 2=Aero-X1, 3=Selena-2 Moon, 4=StarDart SPH) */
void sim_vab_load_preset(SimVabState *vab, const SimModManager *mods, int32_t preset_idx);

/* Easy & Advanced Builder helpers: stage builder, clone, nudge, resize, focus, anim preview */
bool sim_vab_undo(SimVabState *vab);
bool sim_vab_redo(SimVabState *vab);
bool sim_vab_tweak_fuel(SimVabState *vab, float delta_pct);
bool sim_vab_tweak_thrust(SimVabState *vab, float delta_pct);
bool sim_vab_scale_selected_height(SimVabState *vab, int32_t dir);
bool sim_vab_nudge_selected_radial(SimVabState *vab, float dr_m);
void sim_vab_cycle_ref_body(SimVabState *vab);
bool sim_vab_move_part(SimVabState *vab, int32_t part_idx, int32_t delta);
bool sim_vab_clone_part(SimVabState *vab, int32_t part_idx);
bool sim_vab_nudge_selected_y(SimVabState *vab, float dy_m);
bool sim_vab_scale_selected_radius(SimVabState *vab, int32_t dir);
void sim_vab_focus_selected(SimVabState *vab);
void sim_vab_fit_camera(SimVabState *vab);
void sim_vab_set_cam_view(SimVabState *vab, int32_t view_id); /* 0=FIT, 1=FRONT, 2=SIDE, 3=TOP, 4=ENGINES */
bool sim_vab_add_quick_stage(SimVabState *vab, const SimModManager *mods);
bool sim_vab_auto_fix(SimVabState *vab, const SimModManager *mods);

/* Loads a custom or modded craft file from disk */
bool sim_vab_load_file(SimVabState *vab, const SimModManager *mods, const char *file_path);

/* Saves current assembly to <crafts_dir>/<sanitized_name>.craft and rescans mods */
bool sim_vab_save_current(SimVabState *vab, SimModManager *mods);

/* Adds a part from SimModManager catalog into the assembly (stack or radial with symmetry) */
int32_t sim_vab_add_catalog_part(SimVabState *vab, const SimPartCatalogEntry *entry);

/* Removes part at index and smoothly restacks remaining parts */
bool sim_vab_remove_part(SimVabState *vab, int32_t part_idx);

/* Shifts part's stage index by delta (-1 or +1), keeping staging valid */
bool sim_vab_shift_part_stage(SimVabState *vab, int32_t part_idx, int32_t delta);

/* Cycles symmetry mode (1 -> 2 -> 3 -> 4 -> 6 -> 8 -> 1) and applies to selected radial part */
int32_t sim_vab_cycle_symmetry(SimVabState *vab);

/* Cycles hull skin (WHITE -> CRYO-ORANGE -> STAINLESS -> GOLD-MLI -> CARBON) on selected part */
SimPartSkin sim_vab_cycle_skin(SimVabState *vab);

/* Toggles an Action Group bit on the selected part */
bool sim_vab_toggle_action_group(SimVabState *vab, uint16_t ag_mask);

/* Recomputes stack geometry, Engineer Report (dV/TWR/mass) and 3D CoM/CoL/CoT vectors */
void sim_vab_recompute(SimVabState *vab);

/* Exports current VAB/SPH assembly into a flight-ready SimCraftBlueprint (caller supplies name storage) */
bool sim_vab_export_blueprint(const SimVabState *vab, SimCraftBlueprint *out_bp,
                              char *out_name_buf, size_t name_cap);

/* Builds a lightweight preview SimVessel positioned at hangar origin (0, 0, 0) for PBR rendering */
void sim_vab_build_preview_vessel(const SimVabState *vab, SimVessel *out_vessel,
                                  char *out_name_buf, size_t name_cap);

/* Computes hangar 3D camera world position & view matrix around craft */
void sim_vab_compute_camera(const SimVabState *vab, Vec3d *out_cam_pos, Mat4f *out_view);

/* Hangar camera orbit, zoom & vertical pan */
void sim_vab_cam_orbit(SimVabState *vab, double dx_px, double dy_px);
void sim_vab_cam_zoom(SimVabState *vab, double wheel_y);
void sim_vab_cam_pan_y(SimVabState *vab, double dy_m);

/* Browser-style vertical scrollbar helpers ([0..1] top->bottom) for VAB camera & lists */
float sim_vab_get_cam_y_01(const SimVabState *vab);
void  sim_vab_set_cam_y_01(SimVabState *vab, float pos_01);
void  sim_vab_set_catalog_scroll_01(SimVabState *vab, const SimModManager *mods, float win_h, float pos_01);
void  sim_vab_set_parts_scroll_01(SimVabState *vab, float win_h, float pos_01);
void  sim_vab_get_list_scrollbars(float win_w, float win_h, float out_cat_rect[4], float out_parts_rect[4]);

/* Updates timers (status toast) */
void sim_vab_step(SimVabState *vab, double dt_s);

/* Fills 3D hangar floor grid + CoM (yellow), CoL (cyan) & CoT (magenta) LINE_LIST vertices */
uint32_t sim_vab_fill_overlay_lines(const SimVabState *vab, SimVertex *out_verts, uint32_t max_verts);

/* Renders full VAB/SPH GPU HUD (top toolbar, 7-cat part browser, staging, Engineer Report) */
void sim_vab_append_hud(const SimVabState *vab, const SimModManager *mods,
                        SimHudGpuBatch *batch, float win_w, float win_h);

/* Handles LMB clicks in VAB/SPH UI; returns event kind (LAUNCH / EXIT / CONSUMED / NONE) */
SimVabEventKind sim_vab_handle_click(SimVabState *vab, SimModManager *mods,
                                     float mx, float my, float win_w, float win_h);

/* 3D raycast pick directly on the rocket/spaceplane mesh in VAB/SPH; returns picked part index or -1 */
int32_t sim_vab_pick_part(SimVabState *vab, float mx, float my,
                          float win_w, float win_h, double fov_y_rad);

/* Handles keyboard shortcuts inside VAB/SPH (X=symmetry, C=snap, S=skin, Del=delete, Tab=VAB/SPH) */
SimVabEventKind sim_vab_handle_char(SimVabState *vab, SimModManager *mods, char ch);

#endif /* SIM_VAB_H */
