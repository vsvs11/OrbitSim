#ifndef SIM_INTERACT_H
#define SIM_INTERACT_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_vessel.h"
#include "sim_world.h"
#include "sim_hud_gpu.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_CTX_MAX_ITEMS    5U
#define SIM_LIST_MAX_VISIBLE 10U

typedef enum {
    SIM_CAM_ORBIT = 0,
    SIM_CAM_FREE,
    SIM_CAM_CHASE,
    SIM_CAM_IVA
} SimFlightCamMode;

typedef enum {
    SIM_PICK_NONE = 0,
    SIM_PICK_ORBIT_POINT,
    SIM_PICK_VESSEL_PART,
    SIM_PICK_WORLD_ENTITY,
    SIM_PICK_BODY
} SimPickKind;

typedef enum {
    SIM_ACT_NONE = 0,
    SIM_ACT_CREATE_MANEUVER,
    SIM_ACT_WARP_TO_POINT,
    SIM_ACT_SET_TARGET_BODY,
    SIM_ACT_SET_TARGET_ENTITY,
    SIM_ACT_SWITCH_ENTITY,
    SIM_ACT_PART_STAGE,
    SIM_ACT_PART_TRANSFER_FUEL,
    SIM_ACT_PART_DECOUPLE,
    SIM_ACT_PART_CHUTE_DEPLOY,
    SIM_ACT_PART_CHUTE_CUT,
    SIM_ACT_PART_ENGINE_TOGGLE,
    SIM_ACT_PART_TVC_TOGGLE,
    SIM_ACT_PART_DUMP_FUEL,
    SIM_ACT_PART_TOGGLE_RCS,
    SIM_ACT_PART_TOGGLE_SAS,
    SIM_ACT_FOCUS_BODY,
    SIM_ACT_GNC_DOCK_ENTITY
} SimCtxAction;

typedef struct {
    SimCtxAction action;
    char label[32];
} SimCtxItem;

typedef struct {
    bool open;
    SimPickKind kind;
    float x_px;
    float y_px;
    float width_px;
    float row_h_px;
    char title[48];
    char subtitle[48];

    int32_t entity_idx;
    int32_t part_idx;
    int32_t body_idx;
    double orbit_dt_s;     /* Seconds from now to picked point along orbit */
    double orbit_nu_rad;   /* True anomaly at picked point */
    Vec3d orbit_rel_pos_m; /* SOI-relative position of picked orbit point */

    uint32_t item_count;
    SimCtxItem items[SIM_CTX_MAX_ITEMS];
    int32_t hovered_item;
} SimContextMenu;

/* Event emitted when a user clicks a context action needing external handling (GNC / Map focus) */
typedef struct {
    SimCtxAction action;
    int32_t entity_idx;
    int32_t part_idx;
    int32_t body_idx;
    double orbit_dt_s;
    double orbit_nu_rad;
    Vec3d orbit_rel_pos_m;
} SimInteractEvent;

typedef struct {
    SimFlightCamMode mode;
    /* ORBIT & CHASE spherical params */
    double orbit_dist_m;
    double orbit_yaw;
    double orbit_pitch;
    double orbit_pan_y_m; /* RMB / 2-finger vertical pan offset along rocket axis */
    /* FREE camera state (stored relative to active vessel pos in double precision -> zero jitter) */
    Vec3d free_offset_m;
    double free_yaw;
    double free_pitch;
    double free_speed_mps;
} SimCamController;

typedef struct {
    SimCamController cam;
    SimContextMenu menu;

    /* Collapsible World Vessels & Debris browser panel */
    bool show_vessel_list;
    bool list_show_debris;
    int32_t list_scroll;
    int32_t target_body_idx; /* -1 if targeting entity or none */

    /* Active warp-to-point state (triggered from MAP orbit click) */
    bool warp_to_active;
    double warp_target_ut_s;

    /* Click vs drag detection */
    bool lmb_down;
    float lmb_down_x;
    float lmb_down_y;
    float mouse_x;
    float mouse_y;

    /* Last pick marker on orbit (for HUD highlight) */
    bool has_orbit_marker;
    Vec3d orbit_marker_rel_m;
    int32_t orbit_marker_soi;
} SimInteractState;

/* Initializes camera controller & interaction state */
void sim_interact_init(SimInteractState *st);

/* Cycles flight camera mode: ORBIT -> FREE -> CHASE -> IVA -> ORBIT (key C) */
SimFlightCamMode sim_interact_cycle_camera(SimInteractState *st,
                                           const SimWorld *w,
                                           Vec3d current_cam_pos_m);

const char *sim_cam_mode_name(SimFlightCamMode mode);

/* Mouse orbit / free-look rotation and scroll zoom */
void sim_cam_ctrl_mouse_look(SimCamController *c, double dx_px, double dy_px);
void sim_cam_ctrl_zoom(SimCamController *c, double wheel_y);
void sim_cam_ctrl_pan_y(SimCamController *c, const SimWorld *w, double dy_px);
float sim_cam_ctrl_get_pan_y_01(const SimCamController *c, const SimWorld *w);
void  sim_cam_ctrl_set_pan_y_01(SimCamController *c, const SimWorld *w, float pos_01);

/* Moves FREE camera on WASD + Up/Down + Shift boost (call only when mode == SIM_CAM_FREE) */
void sim_cam_ctrl_step_free(SimCamController *c, const SimWorld *w, double dt_s,
                            double fwd_in, double right_in, double up_in, bool boost);

/* Computes exact world camera position & view matrix for ORBIT / FREE / CHASE */
void sim_cam_ctrl_compute_view(const SimCamController *c, const SimWorld *w,
                               Vec3d *out_cam_pos_m, Mat4f *out_view_mat);

/* Computes normalized world-space ray direction for screen pixel (mx, my) */
Vec3d sim_interact_screen_ray(float mx, float my, float win_w, float win_h,
                              const Mat4f *view_mat, double fov_y_rad);

/* Updates hover highlight & warp-to-point countdown each frame */
void sim_interact_update(SimInteractState *st, SimWorld *w, float mx, float my);

/* Handles left mouse click (mouse-up with small drag distance):
 * 1) Checks context menu buttons
 * 2) Checks vessel list panel buttons ([FLY] / [TGT] / [DOCK -> GNC])
 * 3) Raycasts MAP orbit / entities / bodies OR FLY 3D vessel parts / entities */
bool sim_interact_handle_click(SimInteractState *st,
                               SimWorld *w,
                               float mx, float my,
                               float win_w, float win_h,
                               bool map_mode,
                               Vec3d cam_pos_m,
                               const Mat4f *view_mat,
                               const Mat4f *vp_macro,
                               const Mat4f *vp_local,
                               double fov_y_rad,
                               double render_scale,
                               SimInteractEvent *out_event);

/* Closes any open context menu */
void sim_interact_close_menu(SimInteractState *st);

/* Appends context menu, world vessel list, camera badge & orbit pick indicator to GPU HUD batch */
void sim_interact_append_hud(const SimInteractState *st,
                             const SimWorld *w,
                             SimHudGpuBatch *batch,
                             float win_w, float win_h);

#endif /* SIM_INTERACT_H */
