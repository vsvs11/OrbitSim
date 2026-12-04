#ifndef SIM_IVA_H
#define SIM_IVA_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_vessel.h"
#include "sim_craft_gfx.h"
#include "sim_world.h"
#include "sim_gnc.h"
#include "sim_hud_gpu.h"

#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * NASA Orion (Artemis II) 3D IVA Cockpit — Hardware Constants & GPU Budgets
 * Engineered for 60 FPS on Raspberry Pi 5 (VideoCore VII / V3D, Vulkan 1.2):
 *   - Static batch (cone, ribs, hatch, 4 windows + 96 bolts, struts, seats,
 *     switch guards, cable harnesses, floodlights, DU housings) built ONCE
 *     with baked vertex ambient occlusion (zero runtime SSAO cost).
 *   - Dynamic batch (moving toggle bats, rotary knobs, hinged STAGE guard,
 *     THC/RHC side-arm controllers, pressed bezel buttons) updated per frame.
 * ============================================================================ */

#define SIM_IVA_STATIC_MAX_VERTS   49152U
#define SIM_IVA_STATIC_MAX_INDICES 98304U
#define SIM_IVA_DYN_MAX_VERTS      12288U
#define SIM_IVA_DYN_MAX_INDICES    24576U
#define SIM_IVA_MAX_EMISSIVE_VERTS 12288U
#define SIM_IVA_MAX_EMISSIVE_LINES 6144U

#define SIM_IVA_WINDOW_COUNT       4U     /* 2 upper-forward + 2 side Orion windows */
#define SIM_IVA_WINDOW_BOLTS       24U    /* 24 perimeter cast-frame bolts per window */
#define SIM_IVA_HATCH_LATCHES      12U    /* 12 radial docking hatch latches */
#define SIM_IVA_FLOODLIGHT_COUNT   4U     /* 4 overhead/wall LED cabin floodlights */
#define SIM_IVA_MAX_CABLES         16U    /* Harness cable runs along ribs/bulkhead */
#define SIM_IVA_SEAT_COUNT         2U     /* Commander (left) + Pilot (right) */

#define SIM_IVA_DU_COUNT           3U     /* Honeywell LEFT DU, CENTER DU, RIGHT DU */
#define SIM_IVA_DU_BEZEL_COUNT     20U    /* 6 left + 6 right + 4 top + 4 bottom */
#define SIM_IVA_MAX_SWITCHES       68U    /* 60+ physical cockpit toggles, rotaries & CBs */
#define SIM_IVA_ANNUN_COUNT        6U     /* Caution & Warning annunciator matrix */

/* ============================================================================
 * 1. Orion Cockpit Geometry & Hardware Descriptors
 * ============================================================================ */

/* Local 3D oriented display/placard plane (pilot eye near origin, -Z forward, +Y up, +X right) */
typedef struct {
    Vec3f origin; /* Top-left corner in cockpit-local meters */
    Vec3f right;  /* Unit +U vector (left -> right) */
    Vec3f down;   /* Unit +V vector (top -> bottom) */
    Vec3f normal; /* Outward unit normal facing pilot */
    float width;  /* Physical width (m) */
    float height; /* Physical height (m) */
} SimIvaPlane3D;

/* Truncated-cone Crew Module Pressure Vessel parameters */
typedef struct {
    float radius_aft_m;        /* Rear/floor bulkhead cone radius (~2.15 m) */
    float radius_fwd_m;        /* Forward docking-tunnel cone radius (~1.22 m) */
    float length_m;            /* Axial cabin span along Z (~1.95 m) */
    uint32_t ring_ribs;        /* Circumferential structural frames (шпангоуты) */
    uint32_t stringers;        /* Longitudinal stiffeners (стрингеры) */
    uint32_t radial_segs;      /* Cone tessellation segments */
    float seam_depth_m;        /* Acoustic/thermal liner panel seam recess */
    float vertex_ao_strength;  /* Baked corner/bolt vertex AO contrast [0..1] */
} SimIvaConeSpec;

/* Round Forward Docking Hatch centered below the Honeywell console */
typedef struct {
    Vec3f center;              /* Center of circular tunnel mouth */
    float radius_m;            /* Hatch opening radius (~0.40 m) */
    float tunnel_depth_m;      /* Recessed docking tunnel collar depth */
    float viewport_radius_m;   /* Central docking inspection peephole radius */
    uint32_t latch_count;      /* 12 radial locking dogs around rim */
    Vec3f eq_valve_pos;        /* Pressure equalization handle/mechanism */
    Vec3f placard_pos[2];      /* Two yellow-black "DOCKING HATCH / KEEP CLEAR" plates */
} SimIvaHatchSpec;

typedef enum {
    SIM_IVA_WIN_FWD_LEFT = 0,  /* Upper-left forward rendezvous/launch window */
    SIM_IVA_WIN_FWD_RIGHT,     /* Upper-right forward rendezvous/launch window */
    SIM_IVA_WIN_SIDE_LEFT,     /* Left side horizon/limb window */
    SIM_IVA_WIN_SIDE_RIGHT     /* Right side horizon/limb window */
} SimIvaWindowId;

typedef struct {
    SimIvaWindowId id;
    Vec3f center;
    float yaw_rad;
    float pitch_rad;
    float roll_rad;
    float width_m;
    float height_m;
    float frame_thick_m;
    float frame_depth_m;
    float corner_radius_m;
    uint32_t bolt_count;       /* 24 cast-frame bolts */
    float glass_tint[4];       /* Multi-pane blue-violet anti-glare coating RGBA */
} SimIvaWindowSpec;

typedef struct {
    Vec3f pos;
    Vec3f dir;
    Vec3f size;
    float intensity;
    float rgb[3];
    bool enabled;
} SimIvaFloodlightSpec;

typedef struct {
    Vec3f p0;
    Vec3f p1;
    float radius_m;
    uint32_t tie_count;
    bool blue_ties;
} SimIvaCableRun;

/* ============================================================================
 * 2. Suspended Honeywell Glass Cockpit (3 Vertical DUs + 60+ Switches/Guards)
 * ============================================================================ */

typedef enum {
    SIM_IVA_DU_LEFT = 0,       /* Primary Flight Display: 3D NavBall, ALT, VEL, V/S, G, AoA, P/Y/R */
    SIM_IVA_DU_CENTER,         /* Orbit & Trajectory / Interactive GNC Flight Computer */
    SIM_IVA_DU_RIGHT           /* Systems, Propulsion (LOX/RP-1/MMH/Mono), TPS Temp, ECLSS 101.3 kPa */
} SimIvaDuId;

typedef enum {
    SIM_IVA_MFD_ORBMAP = 0,    /* CENTER DU Tab 0: Live Orbital Map (Ap/Pe/Trajectory) */
    SIM_IVA_MFD_ASCENT,        /* CENTER DU Tab 1: GNC Ascent Guidance */
    SIM_IVA_MFD_MANV,          /* CENTER DU Tab 2: GNC Maneuver Node Planner/Executor */
    SIM_IVA_MFD_DOCK           /* CENTER DU Tab 3: GNC Rendezvous, Docking & Landing */
} SimIvaMfdTab;

typedef struct {
    Vec3f pos;                 /* 3D button center on milled DU bezel */
    float press_anim;          /* [0..1] tactile depression spring */
    uint8_t side;              /* 0=left (6), 1=right (6), 2=top (4), 3=bottom (4) */
    uint8_t slot;              /* Index along that edge */
    char label[8];             /* Short bezel key legend */
} SimIvaBezelButton;

typedef struct {
    SimIvaDuId id;
    SimIvaPlane3D screen;
    Vec3f housing_center;
    Vec3f housing_size;
    float tilt_rad;
    float yaw_rad;
    float brightness;          /* Controlled by DU BRIGHT rotary */
    SimIvaBezelButton buttons[SIM_IVA_DU_BEZEL_COUNT];
} SimIvaDuDisplay;

typedef enum {
    SIM_IVA_SWK_TOGGLE = 0,       /* 2-pos metallic bat toggle */
    SIM_IVA_SWK_GUARDED_TOGGLE,   /* Toggle flanked by U-shaped metallic Switch Guards */
    SIM_IVA_SWK_PUSHBUTTON,       /* Illuminated momentary square pushbutton */
    SIM_IVA_SWK_GUARDED_STAGE,    /* Hinged red flip-up cover + illuminated STAGE pyro button */
    SIM_IVA_SWK_ROTARY,           /* Knurled multi-position rotary selector */
    SIM_IVA_SWK_BREAKER           /* Auxiliary circuit breaker / panel toggle */
} SimIvaSwitchKind;

/* Functional cockpit switches (indices 0..SIM_IVA_SW_FUNC_COUNT-1 are interactive; rest are guarded panel bank) */
typedef enum {
    SIM_IVA_SW_MAIN_BUS_A = 0,
    SIM_IVA_SW_MAIN_BUS_B,
    SIM_IVA_SW_SAS_GNC,
    SIM_IVA_SW_RCS_ROT,
    SIM_IVA_SW_RCS_TRANS,
    SIM_IVA_SW_ENG_ARM,
    SIM_IVA_SW_DROGUE_CHUTE,
    SIM_IVA_SW_MAIN_CHUTE,
    SIM_IVA_SW_LANDING_GEAR,
    SIM_IVA_SW_CABIN_LIGHTS,
    SIM_IVA_SW_MASTER_ALARM_RST,
    SIM_IVA_SW_STAGE_GUARD,
    SIM_IVA_SW_STAGE_FIRE,
    SIM_IVA_SW_ROT_ATT_MODE,
    SIM_IVA_SW_ROT_DU_BRIGHT,
    SIM_IVA_SW_ROT_FLOOD_LVL,
    SIM_IVA_SW_ROT_RCS_AUTH,
    SIM_IVA_SW_FUNC_COUNT
} SimIvaSwitchId;

typedef struct {
    uint16_t id;               /* SimIvaSwitchId or >= SIM_IVA_SW_FUNC_COUNT for aux switch bank */
    SimIvaSwitchKind kind;
    Vec3f pos;                 /* 3D switch pivot in cockpit-local meters */
    float tilt_rad;
    float yaw_rad;
    float hit_radius_m;
    bool has_u_guard;          /* Physical metallic П-образная защитная дужка */
    bool state_on;
    int32_t rotary_pos;        /* For SIM_IVA_SWK_ROTARY (0 .. rotary_steps-1) */
    int32_t rotary_steps;
    float anim;                /* Smoothly interpolated animation [0..1] */
    char label[16];
    char tooltip[44];
} SimIvaSwitchControl;

typedef enum {
    SIM_IVA_ANNUN_MASTER_ALARM = 0,
    SIM_IVA_ANNUN_MAX_Q,
    SIM_IVA_ANNUN_TPS_HEAT,
    SIM_IVA_ANNUN_LOW_FUEL,
    SIM_IVA_ANNUN_CHUTE_ARM,
    SIM_IVA_ANNUN_DOCK_READY
} SimIvaAnnunciatorId;

typedef struct {
    SimIvaAnnunciatorId id;
    Vec3f pos;
    Vec3f size;
    bool lit;
    bool blink;
    float rgb_on[3];
    char label[14];
} SimIvaAnnunciator;

/* ============================================================================
 * 3. Crew Seats, Side-Arm Controllers (THC / RHC) & Pilot Kneeboard
 * ============================================================================ */

typedef struct {
    Vec3f origin;              /* Seat pan base center */
    float recline_rad;
    float width_m;
    float back_height_m;
    uint32_t hole_rows;        /* Perforated aluminum lightening-hole rows */
    uint32_t hole_cols;
    bool is_commander;         /* true = left seat, false = right seat */
} SimIvaSeatSpec;

typedef struct {
    Vec3f thc_base;            /* Left armrest T-handle Translational Hand Controller (IJKLHN) */
    Vec3f thc_deflect;         /* Live smoothed [-1..1] translation deflection */
    float throttle_anim;       /* [0..1] longitudinal throttle travel */

    Vec3f rhc_base;            /* Right armrest Rotational Hand Controller (WASDQE) */
    float rhc_pitch;           /* [-1..1] pitch deflection */
    float rhc_yaw;             /* [-1..1] yaw deflection */
    float rhc_roll;            /* [-1..1] roll twist */
} SimIvaControllers;

typedef struct {
    SimIvaPlane3D plane;       /* Mounted kneeboard / cue-card tablet on bracket */
    uint32_t active_phase;     /* 0=PAD, 1=ASCENT, 2=ORBIT, 3=REENTRY, 4=CHUTE/TD */
    bool hovered;
    float hover_u;
    float hover_v;
} SimIvaKneeboard;

/* ============================================================================
 * 4. Free Look Camera Presets & 3D Raycast Hit / Event Types
 * ============================================================================ */

typedef enum {
    SIM_IVA_VIEW_OVERVIEW = 0,     /* Key 1: Wide commander view (console + upper windows + controllers) */
    SIM_IVA_VIEW_CONSOLE,          /* Key 2: Close-up Honeywell 3x DU displays & switch panels */
    SIM_IVA_VIEW_WINDOWS,          /* Key 3: Looking up-forward through the 2 upper armored windows */
    SIM_IVA_VIEW_HATCH_LOWER,      /* Key 4: Forward Docking Hatch & lower switch console */
    SIM_IVA_VIEW_COUNT
} SimIvaViewPreset;

typedef enum {
    SIM_IVA_HIT_NONE = 0,
    SIM_IVA_HIT_SW_SAS,
    SIM_IVA_HIT_SW_RCS,
    SIM_IVA_HIT_SW_CHUTE,
    SIM_IVA_HIT_SW_GEAR,
    SIM_IVA_HIT_SW_LIGHTS,
    SIM_IVA_HIT_STAGE_COVER,
    SIM_IVA_HIT_STAGE_BTN,
    SIM_IVA_HIT_LAPTOP_SCREEN,     /* Alias for interactive CENTER DU / GNC display */
    SIM_IVA_HIT_SWITCH,            /* Any indexed switch/rotary in iva->switches[switch_idx] */
    SIM_IVA_HIT_DU_SCREEN,         /* Any of the 3 Honeywell DU screens (LEFT/CENTER/RIGHT) */
    SIM_IVA_HIT_DU_BEZEL_BTN,      /* Any of the 60 physical DU bezel buttons */
    SIM_IVA_HIT_KNEEBOARD          /* Pilot cue-card / kneeboard checklist tablet */
} SimIvaHitKind;

typedef struct {
    SimIvaHitKind kind;
    int32_t switch_idx;            /* Index into switches[] or -1 */
    SimIvaDuId du_id;              /* Hit DU screen or bezel owner */
    int32_t bezel_btn_idx;         /* [0..19] or -1 */
    float screen_u;                /* Normalized [0..1] hit U on DU or kneeboard */
    float screen_v;                /* Normalized [0..1] hit V on DU or kneeboard */
    float hit_dist_m;
} SimIvaHitResult;

typedef enum {
    SIM_IVA_EVT_NONE = 0,
    SIM_IVA_EVT_CLICK_SWITCH,
    SIM_IVA_EVT_TOGGLE_COVER,
    SIM_IVA_EVT_FIRE_STAGE,
    SIM_IVA_EVT_MFD_CLICK,
    SIM_IVA_EVT_BEZEL_CLICK,
    SIM_IVA_EVT_ROTARY_TURN,
    SIM_IVA_EVT_ALARM_ACK
} SimIvaEventKind;

/* ============================================================================
 * 5. Master NASA Orion (Artemis II) 3D IVA Cockpit State
 * ============================================================================ */

typedef struct {
    /* Pilot head look & smooth zoom camera inside Orion capsule */
    double look_yaw_rad;
    double look_pitch_rad;
    double target_yaw_rad;
    double target_pitch_rad;
    double fov_y_deg;
    double target_fov_deg;
    SimIvaViewPreset view_preset;
    Vec3f seat_eye_base;           /* Preset eye anchor (Commander left seat default) */
    Vec3f eye_local;               /* Live cockpit eye with G-load press-back & vibration */

    /* Hardware layout specifications (populated once in sim_iva_init) */
    SimIvaConeSpec cone;
    SimIvaHatchSpec hatch;
    SimIvaWindowSpec windows[SIM_IVA_WINDOW_COUNT];
    SimIvaFloodlightSpec floodlights[SIM_IVA_FLOODLIGHT_COUNT];
    SimIvaCableRun cables[SIM_IVA_MAX_CABLES];
    uint32_t cable_count;
    SimIvaSeatSpec seats[SIM_IVA_SEAT_COUNT];
    SimIvaDuDisplay dus[SIM_IVA_DU_COUNT];
    SimIvaControllers ctrl;
    SimIvaKneeboard kneeboard;

    /* Physical switches (60+ controls) & 6 Caution/Warning annunciators */
    SimIvaSwitchControl switches[SIM_IVA_MAX_SWITCHES];
    uint32_t switch_count;
    SimIvaAnnunciator annunciators[SIM_IVA_ANNUN_COUNT];

    /* Electrical, avionics & safety guard states */
    bool bus_a_on;
    bool bus_b_on;
    bool rcs_rot_on;
    bool rcs_trans_on;
    bool engine_armed;
    bool gear_deployed;
    bool cabin_lights;
    bool master_alarm_acked;
    bool stage_cover_open;
    float stage_cover_anim;        /* [0..1] hinged red STAGE guard opening */
    float stage_cover_timer;       /* Auto-close safety timeout (s) */
    float stage_btn_anim;          /* [0..1] momentary STAGE push depression */
    float cabin_pressure_kpa;      /* Nominal 101.3 kPa ECLSS readout */

    /* Smooth legacy-compatible mirrors (kept synced with ctrl/switches/annunciators) */
    float throttle_anim;
    float stick_pitch_anim;
    float stick_roll_anim;
    float stick_yaw_anim;
    float sw_anim[5];
    bool alarm_master;
    bool alarm_max_q;
    bool alarm_low_fuel;
    bool alarm_chute_warn;
    float blink_phase_s;

    /* CENTER DU interactive GNC state & hover telemetry */
    SimIvaMfdTab mfd_tab;
    bool mfd_hover;
    float mfd_hover_u;
    float mfd_hover_v;

    SimIvaHitKind hovered_hit;
    SimIvaHitResult hover_detail;
    char hover_tooltip[56];

    /* Cached cockpit view/projection matrices for exact 3D mouse picking & DU projection */
    Mat4f last_view_cockpit;
    Mat4f last_vp_cockpit;
    float last_aspect;

    /* Dual-batch PBR meshes for 60 FPS V3D:
     *   static_mesh  : built ONCE with baked vertex AO (capsule cone, ribs, hatch, windows, seats, struts, housings, guards)
     *   dynamic_mesh : lightweight per-frame moving parts (toggle bats, rotaries, STAGE cover, THC/RHC handles)
     *   pbr_mesh     : legacy combined mesh slot (used when single-VBO path is active) */
    SimCraftMesh static_mesh;
    bool static_mesh_built;
    uint32_t static_mesh_version;

    SimCraftMesh dynamic_mesh;
    SimCraftMesh pbr_mesh;

    /* Emissive 3D geometry (floodlights, backlit switch legends, annunciator lenses, DU bezels, window glare) */
    SimVertex *emissive_tri_verts;
    uint32_t emissive_tri_count;
    SimVertex *emissive_line_verts;
    uint32_t emissive_line_count;
} SimIvaState;

/* ============================================================================
 * Public API
 * ============================================================================ */

/* Initializes NASA Orion IVA cockpit layout, 60+ switches, 3 DUs, seats & scratch buffers */
bool sim_iva_init(SimIvaState *iva);

/* Frees all reusable CPU geometry buffers */
void sim_iva_shutdown(SimIvaState *iva);

/* Resets view to Preset 1 (Commander Overview) */
void sim_iva_reset_look(SimIvaState *iva);

/* Switches camera smoothly to one of the 4 cockpit presets (Keys 1..4) */
void sim_iva_set_view_preset(SimIvaState *iva, SimIvaViewPreset preset);

/* Rotates pilot head freely across all 4 windows, console, hatch & side-arm controllers */
void sim_iva_mouse_look(SimIvaState *iva, double dx_px, double dy_px);

/* Smoothly zooms pilot FOV via mouse wheel (28..76 deg to inspect DU screens & switches) */
void sim_iva_mouse_zoom(SimIvaState *iva, double wheel_y);

/* Steps RHC/THC deflection, 60+ switch animations, hinged STAGE guard, annunciators & G-load head bob */
void sim_iva_step(SimIvaState *iva, const SimWorld *w, const SimControlInput *ctl, double dt_real_s);

/* Computes exterior world-space camera (looking through Orion's 4 windows) and cockpit-local VP */
void sim_iva_compute_camera(SimIvaState *iva, const SimWorld *w, float aspect,
                            Vec3d *out_world_cam_pos_m, Mat4f *out_world_view,
                            Mat4f *out_cockpit_view, Mat4f *out_cockpit_vp);

/* Raycasts cursor across 3 DU screens, 60 DU bezel buttons, 60+ switches/rotaries, STAGE guard & kneeboard */
SimIvaHitKind sim_iva_update_hover(SimIvaState *iva, float mx, float my, float win_w, float win_h);

/* Executes 3D cockpit click actions (toggles, rotaries, guarded STAGE, DU screens/bezels, kneeboard) */
SimIvaEventKind sim_iva_handle_click(SimIvaState *iva, SimWorld *w, SimGncState *gnc,
                                     float mx, float my, float win_w, float win_h);

/* Builds the high-detail static Orion capsule mesh ONCE (baked vertex AO, zero per-frame cost) */
bool sim_iva_build_static_geometry(SimIvaState *iva);

/* Builds lightweight animated dynamic parts (RHC/THC, toggle bats, rotaries, STAGE cover) + emissive layer */
void sim_iva_build_dynamic_geometry(SimIvaState *iva, const SimWorld *w);

/* Convenience wrapper: ensures static geometry is built and updates dynamic + emissive geometry */
void sim_iva_build_geometry(SimIvaState *iva, const SimWorld *w);

/* Projects crisp SDF graphics onto LEFT DU (PFD + 3D NavBall), CENTER DU (Orbit Map & GNC),
 * RIGHT DU (Systems/Propulsion/ECLSS), Caution/Warning placards, switch labels & pilot kneeboard */
void sim_iva_append_hud(const SimIvaState *iva, const SimWorld *w, const SimGncState *gnc,
                        SimHudGpuBatch *batch, float win_w, float win_h);

#endif /* SIM_IVA_H */
