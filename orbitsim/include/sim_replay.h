#ifndef SIM_REPLAY_H
#define SIM_REPLAY_H

#include "sim_core.h"
#include "sim_world.h"
#include "sim_hud_gpu.h"
#include "sim_terrain.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_REPLAY_RING_CAP        24U   /* 24 periodic snapshots * 4s = 96s rewind window */
#define SIM_REPLAY_ANCHOR_CAP      6U    /* Auto-anchors (Launch, Pre-Maneuver, SOI, Atmo, F5) */
#define SIM_REPLAY_INTERVAL_S      4.0   /* Periodic snapshot cadence (seconds of sim time) */
#define SIM_REPLAY_LABEL_MAX       40U

typedef enum {
    SIM_ANCHOR_NONE = 0,
    SIM_ANCHOR_LAUNCH,           /* Recorded at liftoff (LANDED -> FLYING) */
    SIM_ANCHOR_PRE_MANEUVER,     /* Recorded automatically before GNC maneuver execution */
    SIM_ANCHOR_SOI_ENTRY,        /* Recorded upon entering a new planet/moon SOI */
    SIM_ANCHOR_ATMO_ENTRY,       /* Recorded upon entering planetary atmosphere from vacuum */
    SIM_ANCHOR_QUICKSAVE         /* Recorded on manual F5 quicksave */
} SimAnchorKind;

typedef enum {
    SIM_CRASH_ACT_NONE = 0,
    SIM_CRASH_ACT_SKIPPED_INTRO, /* User clicked or pressed Space during 0..3.8s shock intro */
    SIM_CRASH_ACT_REWIND_15S,    /* Rewind world state 15 seconds back from ring buffer */
    SIM_CRASH_ACT_LOAD_ANCHOR,   /* Restore latest auto-anchor (Pre-Maneuver / SOI / Atmo / Launch) */
    SIM_CRASH_ACT_REVERT_PAD,    /* Revert to Earth launchpad */
    SIM_CRASH_ACT_OPEN_VAB       /* Jump directly into 3D VAB/SPH hangar */
} SimCrashAction;

/* Compact POD snapshot of SimWorld (~236 KB, excludes transient particle ring for low RAM) */
typedef struct {
    bool valid;
    double sim_time_s;
    double real_time_s;
    SimAnchorKind anchor_kind;
    char label[SIM_REPLAY_LABEL_MAX];

    char world_name[SIM_WORLD_NAME_MAX];
    uint32_t next_entity_id;
    uint32_t rng_state;

    SimSolarSystem solar;
    SimWorldEntity entities[SIM_WORLD_MAX_VESSELS];
    int32_t active_idx;
    int32_t target_idx;

    SimSurfaceSite sites[SIM_WORLD_MAX_SITES];
    uint32_t site_count;
    uint32_t collision_count;
} SimWorldSnapshot;

/* Directed Crash Cinematic & Recovery Overlay State */
typedef struct {
    bool active;
    bool just_triggered;         /* True for 1 frame on impact -> fires explosion + tinnitus WAV */
    double elapsed_s;            /* Real seconds since impact (0.0 .. inf) */
    float blackout_alpha;        /* 0.0..1.8s: 1.0 | 1.8..3.8s: 1.0->0.42 | 3.8s+: 0.42 */
    float menu_alpha;            /* Smooth fade-in of recovery telemetry menu at 3.4..4.4s */

    /* Impact Telemetry */
    char craft_name[SIM_WORLD_NAME_MAX];
    char body_name[32];
    char cause_label[40];        /* "SURFACE IMPACT" or "THERMAL DISINTEGRATION" */
    int32_t body_idx;
    double impact_speed_mps;
    double peak_g_est;
    double met_s;
    double crater_lat_rad;
    double crater_lon_rad;
    bool has_crater_coords;

    /* Slow cinematic camera orbit parameters around the smoking crater */
    double cam_yaw_rad;
    double cam_pitch_rad;
    double cam_dist_m;
} SimCrashScene;

typedef struct {
    bool initialized;
    double record_interval_s;
    double last_record_sim_s;
    double real_clock_s;

    /* Ring buffer of periodic flight snapshots */
    SimWorldSnapshot ring[SIM_REPLAY_RING_CAP];
    uint32_t ring_head;          /* Next write slot */
    uint32_t ring_count;

    /* Ring stack of automatic mission anchors */
    SimWorldSnapshot anchors[SIM_REPLAY_ANCHOR_CAP];
    uint32_t anchor_head;
    uint32_t anchor_count;

    /* Active-vessel transition tracker for auto-anchors & crash detection */
    bool prev_had_active;
    uint32_t prev_entity_id;
    SimFlightState prev_flight_state;
    int32_t prev_soi_body;
    bool prev_in_atmo;
    char last_craft_name[SIM_WORLD_NAME_MAX];
    double last_surf_speed_mps;
    double last_met_s;
    double last_reentry_heat;
    double last_thermal_load;
    double last_pad_lat_rad;
    double last_pad_lon_rad;

    /* Directed crash scene state */
    SimCrashScene crash;

    /* Brief status toast after rewind/anchor restore */
    char toast_msg[64];
    float toast_timer_s;
} SimReplaySystem;

/* ============================================================================
 * Public API: POD Snapshots, Auto-Anchors, Rewind & Directed Crash Scene
 * ============================================================================ */

void sim_replay_init(SimReplaySystem *rp);
void sim_replay_reset(SimReplaySystem *rp);

/* Captures an explicit snapshot into a SimWorldSnapshot struct (zero heap alloc) */
void sim_replay_capture_snapshot(const SimWorld *w, double real_time_s,
                                 SimAnchorKind kind, const char *label,
                                 SimWorldSnapshot *out_snap);

/* Restores a SimWorldSnapshot into w, safely rebinding bp.name pointers & flagging mesh_dirty */
bool sim_replay_restore_snapshot(const SimWorldSnapshot *snap, SimWorld *w);

/* Manually drops a named mission anchor (e.g., before GNC maneuver burn or F5 quicksave) */
void sim_replay_record_anchor(SimReplaySystem *rp, const SimWorld *w,
                              SimAnchorKind kind, const char *label);

/* Explicitly triggers the directed crash scene (also auto-triggered in sim_replay_step) */
void sim_replay_trigger_crash(SimReplaySystem *rp, const SimWorld *w,
                              const char *craft_name, int32_t body_idx,
                              double impact_speed_mps, double met_s,
                              bool thermal_burnup);

/* Dismisses crash scene (e.g., on manual F1-F3/F6 respawn or vessel switch) */
void sim_replay_clear_crash(SimReplaySystem *rp);

/* Skips crash blackout intro (0..3.8s -> 3.9s) so recovery menu is immediately interactive */
bool sim_replay_skip_intro(SimReplaySystem *rp);

/* Per-frame update: records periodic 4s snapshots, detects SOI/Atmo/Liftoff auto-anchors,
 * detects catastrophic impact/burn-up and advances the directed crash timeline */
void sim_replay_step(SimReplaySystem *rp, const SimWorld *w,
                     double dt_real_s, bool in_flight);

/* Rewinds world by approximately target_back_s seconds (e.g., 15.0s) from ring buffer */
bool sim_replay_rewind_seconds(SimReplaySystem *rp, SimWorld *w, double target_back_s);

/* Restores the most recent mission anchor (returns label in out_label if non-NULL) */
bool sim_replay_restore_last_anchor(SimReplaySystem *rp, SimWorld *w,
                                    char *out_label, size_t label_cap);

/* Returns pointer to latest recorded anchor (or NULL if none yet) */
const SimWorldSnapshot *sim_replay_latest_anchor(const SimReplaySystem *rp);

/* Computes slow cinematic orbital camera around the impact crater during crash scene */
bool sim_replay_compute_crash_camera(const SimReplaySystem *rp, const SimWorld *w,
                                     Vec3d *out_cam_pos, Mat4f *out_view);

/* Renders full-screen shock blackout -> twilight dim + Crash Telemetry & Recovery Menu */
void sim_replay_append_hud(const SimReplaySystem *rp,
                           SimHudGpuBatch *batch,
                           float win_w, float win_h);

/* Handles LMB clicks during crash scene (skips intro during 0..3.8s or activates 4 recovery buttons) */
SimCrashAction sim_replay_handle_click(SimReplaySystem *rp,
                                       float mx, float my,
                                       float win_w, float win_h);

#endif /* SIM_REPLAY_H */
