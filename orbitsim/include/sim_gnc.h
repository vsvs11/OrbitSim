#ifndef SIM_GNC_H
#define SIM_GNC_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_vessel.h"
#include "sim_world.h"
#include "sim_hud_gpu.h"
#include "sim_interact.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_GNC_EDIT_BUF_MAX 20U

typedef enum {
    SIM_GNC_TAB_ASCENT = 0,
    SIM_GNC_TAB_MANEUVER,
    SIM_GNC_TAB_TRANSFER,
    SIM_GNC_TAB_ATTITUDE
} SimGncTab;

typedef enum {
    SIM_GNC_OFF = 0,
    SIM_GNC_ASCENT,
    SIM_GNC_MANEUVER,
    SIM_GNC_RENDEZVOUS,
    SIM_GNC_ATTITUDE,
    SIM_GNC_LANDING
} SimGncMode;

typedef enum {
    SIM_HOLD_MANUAL_PYR = 0,
    SIM_HOLD_PROGRADE,
    SIM_HOLD_RETROGRADE,
    SIM_HOLD_NORMAL,
    SIM_HOLD_ANTINORMAL,
    SIM_HOLD_RADIAL_OUT,
    SIM_HOLD_RADIAL_IN,
    SIM_HOLD_TARGET,
    SIM_HOLD_ANTITARGET
} SimGncHoldMode;

typedef enum {
    SIM_ASC_IDLE = 0,
    SIM_ASC_VERTICAL,
    SIM_ASC_GRAV_TURN,
    SIM_ASC_COAST_AP,
    SIM_ASC_CIRC_BURN,
    SIM_ASC_COMPLETE
} SimAscentPhase;

typedef enum {
    SIM_DOCK_IDLE = 0,
    SIM_DOCK_PLANE_ALIGN,     /* Match target orbital inclination plane */
    SIM_DOCK_TRANSFER,        /* Hohmann / co-elliptic intercept toward 50m standoff */
    SIM_DOCK_BRAKE_STANDOFF,  /* Null relative velocity to 0.0 m/s at 50m standoff */
    SIM_DOCK_PORT_ALIGN,      /* Align docking port axis nose-to-nose with target */
    SIM_DOCK_TERMINAL_RCS,    /* Precision RCS final closure (50m -> 1.2m capture) */
    SIM_DOCK_CAPTURED         /* Soft magnetic docking capture & station-keeping */
} SimDockPhase;

/* Numeric field identifiers for keyboard text editing & +/- mouse steppers */
typedef enum {
    SIM_GNC_FIELD_NONE = -1,
    /* ASCENT fields */
    SIM_GNC_F_ASC_AP_KM = 0,
    SIM_GNC_F_ASC_AZIMUTH,
    SIM_GNC_F_ASC_TURN_START_KM,
    SIM_GNC_F_ASC_TURN_END_KM,
    SIM_GNC_F_ASC_MAX_Q_KPA,
    /* MANEUVER fields */
    SIM_GNC_F_MAN_PRO_MPS,
    SIM_GNC_F_MAN_NRM_MPS,
    SIM_GNC_F_MAN_RAD_MPS,
    SIM_GNC_F_MAN_DT_S,
    /* ATTITUDE / LANDING fields */
    SIM_GNC_F_ATT_PITCH_DEG,
    SIM_GNC_F_ATT_HDG_DEG,
    SIM_GNC_F_ATT_ROLL_DEG,
    SIM_GNC_F_LAND_SPEED_MPS,
    SIM_GNC_FIELD_COUNT
} SimGncFieldId;

typedef struct {
    bool open;
    SimGncTab active_tab;
    SimGncMode mode;
    char status_line[64];

    /* 1. ASCENT configuration & state */
    double asc_target_ap_km;
    double asc_azimuth_deg;
    double asc_turn_start_km;
    double asc_turn_end_km;
    double asc_max_q_kpa;
    bool asc_auto_stage;
    bool asc_auto_circ;
    SimAscentPhase asc_phase;

    /* 2. MANEUVER node configuration, Tsiolkovsky solution & predicted orbit */
    bool node_active;
    double node_ut_s;
    double node_dv_pro_mps;
    double node_dv_nrm_mps;
    double node_dv_rad_mps;
    double node_total_dv_mps;
    double node_burn_time_s;
    double node_rem_dv_mps;
    bool node_burning;
    Vec3d node_burn_dir_w;       /* Unit inertial burn direction locked at ignition */
    SimOrbitFull preview_orbit;
    int32_t preview_soi_body;

    /* 3. TRANSFER & DOCKING state (Full 3D Lambert Solver) */
    int32_t transfer_target_body;
    double xfer_dv_mps;
    double xfer_dv_pro_mps;
    double xfer_dv_nrm_mps;
    double xfer_dv_rad_mps;
    double xfer_node_dt_s;
    double xfer_time_s;
    double xfer_phase_req_deg;
    double xfer_phase_cur_deg;
    double xfer_miss_km;
    double xfer_cache_ut_s;
    int32_t xfer_cache_soi;
    int32_t xfer_cache_target;
    bool xfer_cache_valid;
    bool xfer_valid;
    double rdv_standoff_m;
    SimDockPhase dock_phase;
    double dock_rel_dist_m;
    double dock_rel_speed_mps;
    double dock_plane_err_deg;
    double dock_xfer_dv_mps;
    bool dock_captured;

    /* 4. ATTITUDE & SUICIDE BURN LANDING state */
    SimGncHoldMode hold_mode;
    double att_pitch_deg;
    double att_hdg_deg;
    double att_roll_deg;
    double land_touchdown_mps;
    bool land_burning;
    double land_stop_dist_m;

    /* 5. Manual numeric text input state */
    SimGncFieldId focused_field;
    char edit_buf[SIM_GNC_EDIT_BUF_MAX];
    uint32_t edit_len;
} SimGncState;

/* Initializes GNC computer with sensible launch/orbital defaults */
void sim_gnc_init(SimGncState *g);

/* Toggles terminal window visibility (key K) */
void sim_gnc_toggle(SimGncState *g);

/* Cancels any active autopilot program and returns manual control */
void sim_gnc_abort(SimGncState *g);

/* Returns true if a numeric field is currently focused (caller should suppress flight hotkeys) */
bool sim_gnc_is_typing(const SimGncState *g);

/* Exact Tsiolkovsky burn duration (seconds) for current stage given required dV (m/s) */
double sim_gnc_calc_burn_time_s(const SimVessel *v, double dv_mps);

/* Populates Maneuver tab from a MAP orbit click (dt_s seconds from current UT) */
void sim_gnc_set_node_from_click(SimGncState *g, const SimWorld *w, double dt_s);

/* Computes Hohmann + inclination solution to w->target_idx and engages 50m standoff + docking autopilot */
void sim_gnc_dock_target(SimGncState *g, SimWorld *w);

/* Plans an exact 3D Lambert transfer node (Prograde + Normal + Radial + optimal T-node) */
bool sim_gnc_plan_3d_transfer(SimGncState *g, const SimWorld *w);

/* Updates predicted post-maneuver orbit & 3D transfer metrics */
void sim_gnc_recompute_solutions(SimGncState *g, const SimWorld *w);

/* Steps active autopilot program (ASCENT / MANEUVER / RENDEZVOUS / ATTITUDE / LANDING),
 * writing pitch/yaw/roll/RCS commands into io_ctrl and managing throttle/staging when engaged */
void sim_gnc_step(SimGncState *g, SimWorld *w, double dt_real_s, SimControlInput *io_ctrl);

/* Handles keyboard characters while typing in a numeric field ('0'-'9', '.', '-', '\b', '\r', 27) */
bool sim_gnc_handle_char(SimGncState *g, const SimWorld *w, char ch);

/* Handles left mouse click inside GNC terminal window (returns true if click was consumed) */
bool sim_gnc_handle_click(SimGncState *g, SimWorld *w, float mx, float my,
                          float win_w, float win_h);

/* Fills LINE_LIST vertices for the predicted post-maneuver orbit on MAP */
uint32_t sim_gnc_fill_preview_lines(const SimGncState *g, const SimWorld *w,
                                    Vec3d cam_pos_m, double render_scale,
                                    SimVertex *out_verts, uint32_t max_verts);

/* Renders interactive GNC terminal & live flight director status into the GPU HUD batch */
void sim_gnc_append_hud(const SimGncState *g, const SimWorld *w,
                        SimHudGpuBatch *batch, float win_w, float win_h);

#endif /* SIM_GNC_H */
