#ifndef SIM_VESSEL_H
#define SIM_VESSEL_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_terrain.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SIM_G0_MPS2 9.80665
#define SIM_MAX_STAGES 6
/* Geographic Earth Spaceport: lush East-Coast continent (MAP & FLY synced, daytime at t=0) */
#define SIM_EARTH_PAD_LAT_RAD 0.0400
#define SIM_EARTH_PAD_LON_RAD 1.0952
#define SIM_MAX_PARTS 24
#define SIM_HUD_MAX_VERTS 65536
#define SIM_TRAJ_MAX_VERTS 512

/* ============================================================================
 * GPU Structs for Stage 4: Vessel Push Constants (96B) & 2D HUD Vertex (24B)
 * ============================================================================ */

typedef struct {
    float cam_right[4];  /* xyz = right, w = aspect * tan(fov/2) */
    float cam_up[4];     /* xyz = up,    w = tan(fov/2) */
    float cam_fwd[4];    /* xyz = fwd,   w = starVisibility [0..1] */
    float sun_dir[4];    /* xyz = sun,   w = milkyWayStrength */
    float sky_params[4]; /* x = time_s, y = atmoTwinkle [0..1], z = nebulaStrength, w = starExposure */
} SimSkyPush;

/* 128 bytes exact (Vulkan 1.2 / ARM V3D guaranteed limit) */
typedef struct {
    float mvp[16];
    float light_dir[4];  /* xyz = sun dir (local), w = ambient scale */
    float cam_pos[4];    /* xyz = cam pos (local), w = mode (0=PBR rocket, 1=pad/terrain) */
    float up_dir[4];     /* xyz = planet up (local), w = engineHeat [0..1] */
    float fx_params[4];  /* x = time, y = atmoPressureAtm, z = activeNozzleY, w = unused */
} SimVesselPush;

/* 112 bytes exact (<= 128 B Vulkan min push constant guarantee on Pi 5 V3D & Android) */
typedef struct {
    float mvp[16];
    float cam_pos[4];      /* xyz = cam pos in local space, w = fuelType (0..5) or atmoChem (0..3) */
    float plume_params[4]; /* x = time, y = throttle/intensity, z = p_atm [0..1], w = vacFlare/machNorm */
    float extra[4];        /* x = mode (0=Plume, 1=ReentryShock, 2=VaporCone), y = expRate, z = mach, w = gain */
} SimPlumePush;

typedef struct {
    float x;
    float y;
    float r;
    float g;
    float b;
    float a;
} SimHudVertex;

typedef struct {
    SimHudVertex *verts;
    uint32_t count;
    uint32_t capacity;
} SimHudBatch;

/* ============================================================================
 * Modular Craft Architecture (Directly compatible with Stage 6 VAB/SPH Editor)
 * ============================================================================ */

typedef enum {
    SIM_PART_CAPSULE = 0,
    SIM_PART_TANK,
    SIM_PART_ENGINE,
    SIM_PART_BOOSTER,
    SIM_PART_DECOUPLER,
    SIM_PART_FAIRING,
    SIM_PART_FIN,
    SIM_PART_PARACHUTE,
    SIM_PART_LANDING_LEG,
    SIM_PART_SOLAR_PANEL,
    SIM_PART_HEAT_SHIELD,
    SIM_PART_RADIAL_DECOUPLER,
    SIM_PART_WRECK_CHUNK,
    SIM_PART_ROCK_BOULDER,
    SIM_PART_ROVER,
    SIM_PART_STATION,
    SIM_PART_DOCKING_PORT,
    SIM_PART_SCIENCE_LAB,
    SIM_PART_HAB_MODULE,
    SIM_PART_RTG,
    SIM_PART_RCS_BLOCK,
    SIM_PART_CHUTE_DEBRIS
} SimPartType;

typedef enum {
    SIM_CHUTE_STOWED = 0,
    SIM_CHUTE_ARMED,
    SIM_CHUTE_REEFED,     /* Semi-deployed drogue / reefed canopy at high speed */
    SIM_CHUTE_DEPLOYED,   /* Full open recovery canopy */
    SIM_CHUTE_COLLAPSING, /* Touched down: deflating & moving freely in ground wind */
    SIM_CHUTE_RIPPED,     /* Torn off by excess speed/Q, mass overload or heat */
    SIM_CHUTE_CUT         /* Cut or ripped off by excessive dynamic pressure */
} SimChuteState;

typedef struct {
    SimPartType type;
    int32_t stage_idx;      /* 0 = bottom launch stage .. stage_count-1 = top */
    float radius_m;
    float top_radius_m;     /* For cones / adapters / nozzles */
    float height_m;
    float y_bottom_m;       /* Stack offset along local +Y */
    float radial_offset_m;  /* >0 for radial boosters / fins */
    int32_t symmetry;       /* 1 = inline, 2/4 = radial symmetry */
    float color[3];
    double dry_mass_kg;
    double fuel_cap_kg;
    double thrust_sl_n;
    double thrust_vac_n;
    double isp_sl_s;
    double isp_vac_s;
} SimPartSpec;

typedef struct {
    const char *name;
    int32_t stage_count;
    int32_t part_count;
    SimPartSpec parts[SIM_MAX_PARTS];
    double stage_dry_mass_kg[SIM_MAX_STAGES];
    double stage_fuel_cap_kg[SIM_MAX_STAGES];
    double stage_thrust_sl_n[SIM_MAX_STAGES];
    double stage_thrust_vac_n[SIM_MAX_STAGES];
    double stage_isp_sl_s[SIM_MAX_STAGES];
    double stage_isp_vac_s[SIM_MAX_STAGES];
    double stage_bottom_y_m[SIM_MAX_STAGES];
    double stage_top_y_m[SIM_MAX_STAGES];
    double drag_area_m2;
    double drag_cd;
} SimCraftBlueprint;

typedef enum {
    SIM_FLIGHT_LANDED = 0,
    SIM_FLIGHT_FLYING,
    SIM_FLIGHT_CRASHED
} SimFlightState;

typedef struct {
    bool valid;
    bool is_hyperbolic;
    double a_m;
    double ecc;
    double inc_rad;
    double pe_m;
    double ap_m;
    double period_s;
    double nu_rad;          /* True anomaly (rad) */
    double M_rad;           /* Mean anomaly (rad) */
    double n_rads;          /* Mean motion (rad/s) */
    Vec3d p_hat;            /* Unit perifocal +X (toward periapsis) */
    Vec3d q_hat;            /* Unit perifocal +Y (90 deg prograde in orbit plane) */
    Vec3d h_hat;            /* Orbit normal */
} SimOrbitFull;

typedef struct {
    SimCraftBlueprint bp;
    int32_t preset_idx;
    int32_t current_stage;
    bool stage_ignited;
    double stage_fuel_kg[SIM_MAX_STAGES];

    int32_t soi_body;
    SimFlightState state;
    double met_s;
    double pad_lat_rad;
    double pad_lon_rad;

    /* State in double precision (meters & m/s) */
    Vec3d rel_pos_m;
    Vec3d rel_vel_mps;
    Vec3d pos_m;
    Vec3d vel_mps;

    /* Attitude: local +Y = nose/thrust, +X = right/starboard, +Z = dorsal */
    Quatd att;
    Vec3d ang_vel_rad;      /* Body-local: x=pitch, y=roll, z=yaw */

    double throttle;
    bool sas_damp;
    bool on_rails;
    bool mesh_dirty;

    /* Live telemetry */
    double altitude_m;        /* True AGL altitude above local terrain surface (m) */
    double ground_height_m;   /* Local terrain elevation above mean body radius (m) */
    double surf_speed_mps;
    double orb_speed_mps;
    double vert_speed_mps;
    double dyn_pressure_pa;
    double atmo_density;
    double atmo_pressure_atm;
    double current_mass_kg;
    double current_thrust_n;
    double current_twr;
    double g_force;
    double engine_heat;
    double reentry_heat;      /* Live atmospheric plasma heating [0..1] */
    double heat_scorch;       /* Cumulative hull charring / soot [0..1] */
    double thermal_load;      /* Critical overheat integrator [0..1] -> explodes at 1.0 */
    bool   thermal_exploded;  /* True if destroyed by atmospheric overheating */
    double cam_shake;         /* Buffeting / reentry / roar camera shake [0..1] */
    double last_impact_mps;   /* Recorded impact speed on ground contact */
    SimChuteState chute_state;
    double chute_deploy;          /* Smooth canopy inflation [0..1] */
    double chute_collapse;        /* Ground deflation & wind-drape progress [0..1] */
    double chute_flutter_phase;   /* Live animated cloth wind-ripple phase (rad) */
    double chute_area_m2;         /* Real physical total canopy area from installed chutes (m^2) */
    double chute_max_load_n;      /* Real structural breaking load of shroud lines (N) */
    double chute_load_n;          /* Live aerodynamic + opening-shock tension load (N) */
    double chute_stress;          /* Structural tension ratio [0..1+] (snaps on overload!) */
    double chute_damage;          /* Cumulative fabric/line overload fatigue [0..1] */
    uint8_t chute_rip_reason;     /* 0=none, 1=SPEED/Q, 2=MASS OVERLOAD, 3=HEAT, 4=CUT */
    Vec3d  chute_dir_w;           /* Live 3D canopy unit direction in world space (free pendulum!) */
    Vec3d  chute_dir_vel_w;       /* Canopy angular swing velocity in world space (rad/s) */
    Vec3d  chute_wind_w;          /* Sampled local planetary wind velocity vector (m/s) */
    bool   chute_detach_pending;  /* Requests SimWorld to spawn detached flying canopy entity */
    bool   chute_detach_torn;     /* True if snapped/shredded, false if cleanly cut */
    Vec3d  chute_detach_dir_w;    /* Canopy direction at detachment moment */
    double chute_detach_rad_m;    /* Canopy radius at detachment moment (m) */
    double chute_detach_riser_m;  /* Riser + shroud line length at detachment moment (m) */
    bool   is_chute_debris;       /* True for detached/torn flying parachute canopy entities */
    bool gear_deployed;       /* Landing legs target state */
    double gear_deploy;       /* Smooth landing leg extension animation [0..1] */
    bool solar_deployed;      /* Solar panels target state */
    double solar_deploy;      /* Smooth solar array unfold animation [0..1] */
    bool engine_shutdown;     /* Manual engine shutoff (Part Action Window) */
    bool tvc_disabled;        /* Manual TVC gimbal lock (Part Action Window) */
    double heat_mult;         /* Difficulty reentry thermal multiplier (0.6 / 1.0 / 1.45) */
    double crash_speed_limit_mps; /* Safe touchdown speed threshold (22 / 14 / 9.5 m/s) */
    double stage_dv_mps;
    double total_dv_mps;
    double heading_deg;
    double pitch_deg;
    Vec3d surf_vel_mps;
    SimOrbitFull orbit;

    /* 6-DOF Rigid-Body Terrain Contact, Sleep & Local Gravity Telemetry */
    bool   on_launchpad;         /* True ONLY while clamped on launch tower before first liftoff */
    bool   in_water;             /* True when floating/splashed down in Earth ocean */
    uint8_t ground_contact_count;/* Active hull/leg contact points touching terrain this step */
    double rest_timer_s;         /* Continuous near-zero-velocity time before rigid-body sleep */
    double surface_g_mps2;       /* Live local gravity acceleration g = mu / r^2 (m/s^2) */
    Vec3d  rest_pos_local;       /* Exact body-local resting position (preserves real slope/pose!) */
    Quatd  rest_att_local;       /* Exact body-local resting orientation (NEVER snaps upright!) */

    /* 6-Wheel Planetary Rover & Modular Space Station State */
    bool    is_rover;
    uint8_t rover_variant;       /* 0 = Lunokhod-X1, 1 = Perseverance-X, 2 = Europa Cryo, 3 = Apollo LRV Moon Buggy */
    bool    rover_grounded;
    bool    rover_brake;
    bool    rover_turbo;
    double  rover_speed_mps;     /* Signed forward speed along rover +Z (m/s) */
    double  rover_steer_rad;     /* Wheel steering angle (rad, +left / -right) */
    double  rover_wheel_phase;   /* Average cumulative wheel spin phase (rad) */
    double  rover_wheel_spin_l;  /* Left-side differential wheel spin phase (rad) */
    double  rover_wheel_spin_r;  /* Right-side differential wheel spin phase (rad) */
    float   rover_wheel_susp[6]; /* Live 6-wheel independent suspension travel [FL,ML,RL,FR,MR,RR] (m) */
    double  rover_slope_deg;     /* Terrain pitch slope (deg) */

    bool    is_station;
    uint8_t station_variant;     /* 0 = ISS (Earth LEO), 1 = Lunar Gateway (Moon orbit) */
} SimVessel;

/* ============================================================================
 * Modular Blueprint Construction & Presets (Ready for Stage 6 VAB/SPH)
 * ============================================================================ */

static inline void sim_bp_add_part(SimCraftBlueprint *bp, SimPartType type, int32_t stage,
                                   float r_bot, float r_top, float h, float y_bot,
                                   float rad_off, int32_t sym,
                                   float cr, float cg, float cb,
                                   double dry_kg, double fuel_kg,
                                   double thrust_sl, double thrust_vac,
                                   double isp_sl, double isp_vac) {
    if (bp->part_count >= SIM_MAX_PARTS) return;
    SimPartSpec *p = &bp->parts[bp->part_count++];
    memset(p, 0, sizeof(*p));
    p->type = type;
    p->stage_idx = stage;
    p->radius_m = r_bot;
    p->top_radius_m = r_top;
    p->height_m = h;
    p->y_bottom_m = y_bot;
    p->radial_offset_m = rad_off;
    p->symmetry = (sym > 0) ? sym : 1;
    p->color[0] = cr;
    p->color[1] = cg;
    p->color[2] = cb;
    p->dry_mass_kg = dry_kg;
    p->fuel_cap_kg = fuel_kg;
    p->thrust_sl_n = thrust_sl;
    p->thrust_vac_n = thrust_vac;
    p->isp_sl_s = isp_sl;
    p->isp_vac_s = isp_vac;
}

static inline void sim_bp_finalize(SimCraftBlueprint *bp) {
    int32_t max_stage = 0;
    for (int i = 0; i < SIM_MAX_STAGES; ++i) {
        bp->stage_dry_mass_kg[i] = 0.0;
        bp->stage_fuel_cap_kg[i] = 0.0;
        bp->stage_thrust_sl_n[i] = 0.0;
        bp->stage_thrust_vac_n[i] = 0.0;
        bp->stage_isp_sl_s[i] = 0.0;
        bp->stage_isp_vac_s[i] = 0.0;
        bp->stage_bottom_y_m[i] = 1.0e9;
        bp->stage_top_y_m[i] = -1.0e9;
    }

    double mdot_sl[SIM_MAX_STAGES] = {0};
    double mdot_vac[SIM_MAX_STAGES] = {0};
    double max_rad = 1.0;

    for (int i = 0; i < bp->part_count; ++i) {
        const SimPartSpec *p = &bp->parts[i];
        int32_t s = p->stage_idx;
        if (s < 0 || s >= SIM_MAX_STAGES) continue;
        if (s + 1 > max_stage) max_stage = s + 1;
        double mult = (double)p->symmetry;

        bp->stage_dry_mass_kg[s] += p->dry_mass_kg * mult;
        bp->stage_fuel_cap_kg[s] += p->fuel_cap_kg * mult;
        bp->stage_thrust_sl_n[s] += p->thrust_sl_n * mult;
        bp->stage_thrust_vac_n[s] += p->thrust_vac_n * mult;

        if (p->thrust_sl_n > 0.0 && p->isp_sl_s > 1.0) {
            mdot_sl[s] += (p->thrust_sl_n * mult) / (p->isp_sl_s * SIM_G0_MPS2);
        }
        if (p->thrust_vac_n > 0.0 && p->isp_vac_s > 1.0) {
            mdot_vac[s] += (p->thrust_vac_n * mult) / (p->isp_vac_s * SIM_G0_MPS2);
        }

        if ((double)p->y_bottom_m < bp->stage_bottom_y_m[s]) bp->stage_bottom_y_m[s] = (double)p->y_bottom_m;
        if ((double)(p->y_bottom_m + p->height_m) > bp->stage_top_y_m[s]) {
            bp->stage_top_y_m[s] = (double)(p->y_bottom_m + p->height_m);
        }
        double eff_r = (double)(p->radius_m + p->radial_offset_m);
        if (eff_r > max_rad) max_rad = eff_r;
    }

    bp->stage_count = max_stage;
    for (int s = 0; s < max_stage; ++s) {
        if (mdot_sl[s] > 1.0e-9) {
            bp->stage_isp_sl_s[s] = bp->stage_thrust_sl_n[s] / (mdot_sl[s] * SIM_G0_MPS2);
        }
        if (mdot_vac[s] > 1.0e-9) {
            bp->stage_isp_vac_s[s] = bp->stage_thrust_vac_n[s] / (mdot_vac[s] * SIM_G0_MPS2);
        }
        if (bp->stage_bottom_y_m[s] > 1.0e8) bp->stage_bottom_y_m[s] = 0.0;
        if (bp->stage_top_y_m[s] < -1.0e8) bp->stage_top_y_m[s] = 2.0;
    }

    bp->drag_area_m2 = SIM_PI * max_rad * max_rad * 0.55;
    bp->drag_cd = 0.28;
}

static inline void sim_bp_build_preset(SimCraftBlueprint *bp, int32_t preset_idx) {
    memset(bp, 0, sizeof(*bp));
    if (preset_idx == 4) {
        bp->name = "Lunokhod-X1";
        sim_bp_add_part(bp, SIM_PART_ROVER,       0, 1.35f, 1.35f, 2.35f, 0.0f, 0.0f, 1, 0.90f, 0.72f, 0.22f,  680.0, 0.0, 0, 0, 0, 0);
        sim_bp_add_part(bp, SIM_PART_SOLAR_PANEL, 0, 0.16f, 0.16f, 1.25f, 1.35f, 0.0f, 1, 0.14f, 0.24f, 0.56f,  70.0, 0.0, 0, 0, 0, 0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 5) {
        bp->name = "Perseverance-X";
        sim_bp_add_part(bp, SIM_PART_ROVER,       0, 1.45f, 1.45f, 2.65f, 0.0f, 0.0f, 1, 0.93f, 0.94f, 0.96f, 1025.0, 0.0, 0, 0, 0, 0);
        sim_bp_add_part(bp, SIM_PART_SOLAR_PANEL, 0, 0.16f, 0.16f, 1.20f, 1.40f, 0.0f, 1, 0.14f, 0.24f, 0.56f,   55.0, 0.0, 0, 0, 0, 0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 6) {
        bp->name = "ISS Station";
        sim_bp_add_part(bp, SIM_PART_STATION,     0, 14.0f, 14.0f, 22.0f, 0.0f, 0.0f, 1, 0.92f, 0.93f, 0.96f, 420000.0, 4800.0, 0.0, 42000.0, 260.0, 315.0);
        sim_bp_add_part(bp, SIM_PART_SOLAR_PANEL, 0,  0.40f,  0.40f,  8.0f, 10.0f, 0.0f, 1, 0.14f, 0.28f, 0.62f,   1200.0,    0.0, 0, 0, 0, 0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 7) {
        bp->name = "Lunar Gateway";
        sim_bp_add_part(bp, SIM_PART_STATION,     0,  8.5f,  8.5f, 16.0f, 0.0f, 0.0f, 1, 0.92f, 0.93f, 0.96f, 48000.0, 6200.0, 0.0, 28000.0, 260.0, 380.0);
        sim_bp_add_part(bp, SIM_PART_SOLAR_PANEL, 0,  0.35f,  0.35f,  6.0f,  8.0f, 0.0f, 1, 0.14f, 0.28f, 0.62f,   650.0,    0.0, 0, 0, 0, 0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 8) {
        bp->name = "Europa Cryo-Rover";
        sim_bp_add_part(bp, SIM_PART_ROVER,       0, 1.38f, 1.38f, 2.45f, 0.0f, 0.0f, 1, 0.56f, 0.72f, 0.88f,  840.0, 0.0, 0, 0, 0, 0);
        sim_bp_add_part(bp, SIM_PART_SOLAR_PANEL, 0, 0.16f, 0.16f, 1.20f, 1.35f, 0.0f, 1, 0.14f, 0.24f, 0.56f,   60.0, 0.0, 0, 0, 0, 0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 9) {
        /* Preset 9: Starship-Heavy (2-Stage Brushed Stainless-Steel Super Heavy + Starship, ~12.4 km/s vac dV) */
        bp->name = "Starship-Heavy";
        /* Stage 0: Super Heavy Booster (4.5m radius, 13-bell Raptor cluster, vented hot-stage ring) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 0, 3.80f, 4.50f, 3.6f, 0.0f, 0.0f, 1,
                        0.22f, 0.23f, 0.26f, 34000.0, 0.0, 68.0e6, 74.0e6, 330.0, 355.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   0, 4.50f, 4.50f, 58.0f, 3.6f, 0.0f, 1,
                        0.58f, 0.60f, 0.64f, 165000.0, 3150000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 0, 4.50f, 4.50f, 2.6f, 61.6f, 0.0f, 1,
                        0.18f, 0.19f, 0.22f, 8000.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: Starship Upper Stage (6-bell Raptor SL+Vac, stainless steel + ceramic TPS + 4 aero flaps + 6 legs) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 1, 3.40f, 4.50f, 3.4f, 64.2f, 0.0f, 1,
                        0.24f, 0.25f, 0.28f, 11500.0, 0.0, 11.2e6, 14.5e6, 335.0, 382.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   1, 4.50f, 4.50f, 30.0f, 67.6f, 0.0f, 1,
                        0.58f, 0.60f, 0.64f, 74000.0, 1150000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 1, 4.50f, 0.45f, 15.5f, 97.6f, 0.0f, 1,
                        0.58f, 0.60f, 0.64f, 24000.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_LANDING_LEG, 1, 0.36f, 0.22f, 4.30f, 65.5f, 4.35f, 6,
                        0.56f, 0.59f, 0.64f, 420.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 10) {
        /* Preset 10: Soyuz-MS (Authentic 4-Stage R-7 w/ Dedicated Korolev-Cross Booster Separation!) */
        bp->name = "Soyuz-MS";
        /* Stage 0: 4 Iconic Tapered Conical Boosters (Blok B/V/G/D "Морковки") + 4 Radial Decoupler Pylons! */
        sim_bp_add_part(bp, SIM_PART_BOOSTER, 0, 1.24f, 0.30f, 19.6f, 0.95f, 2.04f, 4,
                        0.84f, 0.42f, 0.16f, 3400.0, 41000.0, 1.18e6, 1.36e6, 266.0, 316.0);
        sim_bp_add_part(bp, SIM_PART_RADIAL_DECOUPLER, 0, 0.28f, 0.28f, 1.85f, 2.40f, 1.30f, 4,
                        0.66f, 0.68f, 0.72f, 95.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: Blok A Central Sustainer Core (RD-108 + Open Diagonal Hot-Stage Lattice Interstage) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 1, 1.05f, 1.18f, 2.0f, 0.0f, 0.0f, 1,
                        0.20f, 0.22f, 0.25f, 1450.0, 0.0, 1.48e6, 1.82e6, 272.0, 326.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   1, 1.18f, 1.48f, 24.5f, 2.0f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 6400.0, 91000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 1, 1.48f, 1.34f, 1.85f, 26.5f, 0.0f, 1,
                        0.18f, 0.19f, 0.22f, 420.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 2: Blok I Third Stage (RD-0110 4-nozzle vacuum engine visible INSIDE open hot-stage truss!) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 2, 1.08f, 1.34f, 1.65f, 28.35f, 0.0f, 1,
                        0.24f, 0.25f, 0.28f, 520.0, 0.0, 260.0e3, 395.0e3, 275.0, 336.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   2, 1.34f, 1.34f, 6.80f, 30.00f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 1950.0, 24800.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 2, 1.34f, 1.15f, 0.72f, 36.80f, 0.0f, 1,
                        0.18f, 0.19f, 0.22f, 180.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 3: Soyuz-MS Crew Spacecraft (PAO Service + Heat Shield + SA Descent + IDSS + Solar + Chute) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 3, 0.52f, 0.85f, 0.95f, 37.52f, 0.0f, 1,
                        0.22f, 0.24f, 0.27f, 260.0, 0.0, 32.0e3, 68.0e3, 250.0, 325.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   3, 1.12f, 1.12f, 2.35f, 38.47f, 0.0f, 1,
                        0.24f, 0.26f, 0.28f, 1650.0, 2200.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_HEAT_SHIELD, 3, 1.14f, 1.10f, 0.34f, 40.82f, 0.0f, 1,
                        0.32f, 0.22f, 0.14f, 240.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 3, 1.10f, 0.56f, 2.15f, 41.16f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 2400.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DOCKING_PORT, 3, 0.58f, 0.52f, 0.44f, 43.31f, 0.0f, 1,
                        0.66f, 0.68f, 0.72f, 160.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_PARACHUTE, 3, 0.42f, 0.26f, 0.52f, 43.75f, 0.0f, 1,
                        0.84f, 0.42f, 0.16f, 140.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_SOLAR_PANEL, 3, 0.20f, 0.20f, 2.15f, 38.95f, 1.14f, 2,
                        0.12f, 0.24f, 0.56f, 110.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_finalize(bp);
        return;
    }


    if (preset_idx == 11) {
        /* Preset 11: Apollo LRV ("Moon Buggy" 4x4 Lunar Roving Vehicle w/ 2 Astronauts, ~460 kg loaded) */
        bp->name = "Apollo LRV";
        sim_bp_add_part(bp, SIM_PART_ROVER, 0, 1.15f, 1.15f, 2.30f, 0.0f, 0.0f, 1,
                        0.86f, 0.72f, 0.24f, 460.0, 0.0, 0, 0, 0, 0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 12) {
        /* Preset 12: Apollo LM "Eagle" (Authentic 2-Stage Lunar Module: Gold Descent Stage + Faceted Ascent Stage!) */
        bp->name = "Apollo LM Eagle";
        /* Stage 0: Octagonal Gold Kapton Descent Stage (DPS 45 kN, Isp 311s, 4 Spider Legs, ~2.45 km/s lunar dV) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 0, 0.82f, 1.15f, 1.05f, 0.0f, 0.0f, 1,
                        0.24f, 0.25f, 0.28f, 340.0, 0.0, 38.0e3, 45.0e3, 280.0, 311.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   0, 2.05f, 2.05f, 1.85f, 1.05f, 0.0f, 1,
                        0.88f, 0.62f, 0.16f, 1820.0, 8200.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_LANDING_LEG, 0, 0.24f, 0.16f, 2.65f, 1.35f, 2.05f, 4,
                        0.86f, 0.64f, 0.22f, 95.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 0, 1.85f, 1.65f, 0.24f, 2.90f, 0.0f, 1,
                        0.18f, 0.19f, 0.22f, 90.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: Faceted Grumman Ascent Stage (APS 16 kN, Isp 311s, Cabin + Docking Port, ~2.22 km/s lunar ascent dV!) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 1, 0.46f, 0.85f, 0.65f, 3.14f, 0.0f, 1,
                        0.24f, 0.25f, 0.28f, 160.0, 0.0, 13.5e3, 16.5e3, 280.0, 311.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   1, 1.48f, 1.48f, 0.95f, 3.79f, 0.0f, 1,
                        0.58f, 0.60f, 0.64f, 420.0, 2380.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 1, 1.56f, 1.05f, 1.85f, 4.74f, 0.0f, 1,
                        0.56f, 0.58f, 0.62f, 1550.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DOCKING_PORT, 1, 0.52f, 0.46f, 0.36f, 6.59f, 0.0f, 1,
                        0.66f, 0.68f, 0.72f, 80.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 13) {
        /* Preset 13: Apollo CSM "Odyssey" (Authentic 2-Stage Service Module + Reentry Command Module w/ Real Chute!) */
        bp->name = "Apollo CSM";
        /* Stage 0: Silver Aluminum Service Module (SPS 91 kN vacuum engine, ~2.8 km/s dV) */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 0, 1.25f, 1.65f, 2.25f, 0.0f, 0.0f, 1,
                        0.22f, 0.24f, 0.27f, 650.0, 0.0, 62.0e3, 92.0e3, 250.0, 314.0);
        sim_bp_add_part(bp, SIM_PART_TANK,   0, 1.95f, 1.95f, 4.45f, 2.25f, 0.0f, 1,
                        0.62f, 0.64f, 0.68f, 5200.0, 17800.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 0, 1.95f, 1.95f, 0.32f, 6.70f, 0.0f, 1,
                        0.18f, 0.19f, 0.22f, 180.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: Conical Apollo Command Module (Heat Shield + 5.2t Capsule + Docking Probe + 3-Chute Equivalent Pack) */
        sim_bp_add_part(bp, SIM_PART_HEAT_SHIELD, 1, 1.98f, 1.95f, 0.42f, 7.02f, 0.0f, 1,
                        0.34f, 0.22f, 0.14f, 620.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 1, 1.95f, 0.54f, 3.15f, 7.44f, 0.0f, 1,
                        0.58f, 0.60f, 0.64f, 4450.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DOCKING_PORT, 1, 0.56f, 0.48f, 0.42f, 10.59f, 0.0f, 1,
                        0.66f, 0.68f, 0.72f, 140.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_PARACHUTE, 1, 0.48f, 0.32f, 0.48f, 11.01f, 0.0f, 1,
                        0.86f, 0.40f, 0.14f, 180.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_finalize(bp);
        return;
    }
    if (preset_idx == 1) {
        /* Preset 1: Lunar-V (3-Stage Heavy Moon Launcher, ~13.4 km/s vac dv) */
        bp->name = "Lunar-V Heavy";
        /* Stage 0: S-IC Booster + 4 Fins */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 0, 2.8f, 3.6f, 3.5f, 0.0f, 0.0f, 1,
                        0.22f, 0.23f, 0.26f, 22000.0, 0.0, 29.5e6, 33.5e6, 275.0, 310.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 0, 4.6f, 4.6f, 32.0f, 3.5f, 0.0f, 1,
                        0.90f, 0.91f, 0.93f, 92000.0, 1820000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_FIN, 0, 0.35f, 0.05f, 4.5f, 2.0f, 5.2f, 4,
                        0.18f, 0.19f, 0.22f, 1200.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 0, 4.6f, 4.2f, 3.5f, 35.5f, 0.0f, 1,
                        0.15f, 0.16f, 0.18f, 4000.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: S-II Hydrolox Core */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 1, 2.2f, 3.0f, 2.8f, 39.0f, 0.0f, 1,
                        0.26f, 0.27f, 0.30f, 9000.0, 0.0, 4.8e6, 6.2e6, 360.0, 435.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 1, 4.2f, 4.2f, 22.0f, 41.8f, 0.0f, 1,
                        0.82f, 0.44f, 0.20f, 28000.0, 390000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 1, 4.2f, 3.0f, 2.5f, 63.8f, 0.0f, 1,
                        0.15f, 0.16f, 0.18f, 2000.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 2: S-IVB TLI Stage + Crew Capsule */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 2, 1.4f, 2.2f, 2.2f, 66.3f, 0.0f, 1,
                        0.28f, 0.29f, 0.33f, 2200.0, 0.0, 0.9e6, 1.35e6, 340.0, 445.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 2, 3.0f, 3.0f, 12.0f, 68.5f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 6800.0, 96000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_HEAT_SHIELD, 2, 2.86f, 2.80f, 0.58f, 80.5f, 0.0f, 1,
                        0.32f, 0.22f, 0.14f, 750.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 2, 2.80f, 0.56f, 5.6f, 81.08f, 0.0f, 1,
                        0.86f, 0.88f, 0.92f, 6100.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_PARACHUTE, 2, 0.52f, 0.30f, 0.72f, 86.68f, 0.0f, 1,
                        0.92f, 0.36f, 0.14f, 260.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    } else if (preset_idx == 2) {
        /* Preset 2: Aero-X1 (Light High-TWR 2-Stage + Radial Boosters, ~10.4 km/s dv) */
        bp->name = "Aero-X1 Boost";
        /* Stage 0: Core + 2 Radial Boosters */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 0, 1.1f, 1.5f, 2.2f, 0.0f, 0.0f, 1,
                        0.22f, 0.23f, 0.27f, 1800.0, 0.0, 3.6e6, 4.1e6, 295.0, 330.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 0, 1.8f, 1.8f, 22.0f, 2.2f, 0.0f, 1,
                        0.88f, 0.90f, 0.94f, 9200.0, 152000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_BOOSTER, 0, 0.85f, 0.85f, 15.0f, 1.2f, 2.75f, 2,
                        0.88f, 0.34f, 0.16f, 2200.0, 26000.0, 1.15e6, 1.30e6, 265.0, 290.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 0, 1.8f, 1.8f, 1.6f, 24.2f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 600.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: Vacuum Orbital Stage + Fairing/Capsule */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 1, 0.9f, 1.4f, 1.8f, 25.8f, 0.0f, 1,
                        0.26f, 0.28f, 0.32f, 700.0, 0.0, 0.55e6, 0.82e6, 310.0, 375.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 1, 1.8f, 1.8f, 10.5f, 27.6f, 0.0f, 1,
                        0.92f, 0.93f, 0.96f, 2400.0, 38000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 1, 1.8f, 0.30f, 4.8f, 38.1f, 0.0f, 1,
                        0.20f, 0.52f, 0.86f, 1800.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_PARACHUTE, 1, 0.36f, 0.22f, 0.55f, 42.9f, 0.0f, 1,
                        0.92f, 0.36f, 0.14f, 120.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    } else if (preset_idx == 3) {
        /* Preset 3: Selena-2 Moon (4-Stage Lunar Mission + Powered Lander, ~17.2 km/s vac dV) */
        bp->name = "Selena-2 Moon";
        /* Stage 0: Heavy Core Booster + 4x Clydesdale SRB + 4x Stabilizer Fins */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 0, 1.70f, 1.875f, 2.8f, 0.0f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 5200.0, 0.0, 7.60e6, 8.45e6, 292.0, 328.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 0, 1.875f, 1.875f, 22.0f, 2.8f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 14500.0, 280000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_BOOSTER, 0, 0.95f, 0.95f, 17.5f, 6.1f, 2.71f, 4,
                        0.84f, 0.42f, 0.16f, 3800.0, 48000.0, 2.25e6, 2.55e6, 265.0, 292.0);
        sim_bp_add_part(bp, SIM_PART_FIN, 0, 0.24f, 0.06f, 2.4f, 6.1f, 2.09f, 4,
                        0.16f, 0.17f, 0.20f, 140.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 0, 1.875f, 1.875f, 22.0f, 24.8f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 14500.0, 280000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 0, 1.875f, 1.875f, 2.6f, 46.8f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 1100.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: LEO Orbital Insertion Core */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 1, 1.15f, 1.25f, 2.4f, 49.4f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 3400.0, 0.0, 2.85e6, 3.25e6, 290.0, 328.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 1, 1.25f, 1.25f, 16.0f, 51.8f, 0.0f, 1,
                        0.84f, 0.42f, 0.16f, 5400.0, 96000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 1, 1.25f, 1.25f, 10.5f, 67.8f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 3200.0, 48000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 1, 1.25f, 1.25f, 1.8f, 78.3f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 480.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 2: Trans-Lunar Injection (TLI) & Lunar Orbit Insertion */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 2, 1.05f, 1.25f, 1.85f, 80.1f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 1250.0, 0.0, 380.0e3, 860.0e3, 240.0, 375.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 2, 1.25f, 1.25f, 10.5f, 81.95f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 3200.0, 48000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 2, 1.25f, 1.05f, 0.90f, 92.45f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 160.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 3: Modernized Wide-Body Apollo/Artemis Lunar Lander
         * - 4 Long Telescopic Legs extend 0.46 m BELOW engine bell (wide 7.8 m lunar stance!)
         * - Compact low-CoM propellant bay + TPS Heat Shield + Crew Return Capsule + Chute + 2 Solar Wings */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 3, 0.56f, 0.76f, 1.15f, 93.35f, 0.0f, 1,
                        0.16f, 0.17f, 0.20f, 420.0, 0.0, 95.0e3, 210.0e3, 220.0, 355.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 3, 1.05f, 1.05f, 4.65f, 94.50f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 1100.0, 12000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_HEAT_SHIELD, 3, 1.08f, 1.05f, 0.34f, 99.15f, 0.0f, 1,
                        0.32f, 0.22f, 0.14f, 160.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 3, 1.05f, 0.42f, 2.15f, 99.49f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 840.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_PARACHUTE, 3, 0.46f, 0.28f, 0.62f, 101.64f, 0.0f, 1,
                        0.84f, 0.42f, 0.16f, 160.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_LANDING_LEG, 3, 0.24f, 0.14f, 2.85f, 94.25f, 1.06f, 4,
                        0.56f, 0.59f, 0.64f, 150.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_SOLAR_PANEL, 3, 0.22f, 0.22f, 1.95f, 97.10f, 1.08f, 2,
                        0.12f, 0.24f, 0.56f, 95.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    } else {
        /* Preset 0 (Default): Orbital-9 (2-Stage Falcon-class LEO Launcher, ~10.1 km/s dv) */
        bp->name = "Orbital-9 LEO";
        /* Stage 0: First Stage Booster */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 0, 1.4f, 1.85f, 2.6f, 0.0f, 0.0f, 1,
                        0.20f, 0.21f, 0.24f, 4500.0, 0.0, 7.6e6, 8.4e6, 290.0, 325.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 0, 1.85f, 1.85f, 36.0f, 2.6f, 0.0f, 1,
                        0.93f, 0.94f, 0.96f, 19500.0, 385000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_FIN, 0, 0.22f, 0.06f, 3.2f, 1.8f, 2.35f, 4,
                        0.16f, 0.17f, 0.19f, 350.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_DECOUPLER, 0, 1.85f, 1.85f, 2.8f, 38.6f, 0.0f, 1,
                        0.14f, 0.15f, 0.17f, 1200.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        /* Stage 1: Vacuum Second Stage + Dragon-class Capsule */
        sim_bp_add_part(bp, SIM_PART_ENGINE, 1, 1.05f, 1.55f, 2.2f, 41.4f, 0.0f, 1,
                        0.26f, 0.27f, 0.30f, 1100.0, 0.0, 0.72e6, 1.05e6, 305.0, 365.0);
        sim_bp_add_part(bp, SIM_PART_TANK, 1, 1.85f, 1.85f, 12.5f, 43.6f, 0.0f, 1,
                        0.92f, 0.93f, 0.95f, 3900.0, 96000.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_CAPSULE, 1, 1.85f, 0.40f, 5.8f, 56.1f, 0.0f, 1,
                        0.86f, 0.88f, 0.92f, 5200.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        sim_bp_add_part(bp, SIM_PART_PARACHUTE, 1, 0.44f, 0.28f, 0.65f, 61.9f, 0.0f, 1,
                        0.92f, 0.36f, 0.14f, 180.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }

    sim_bp_finalize(bp);
}

/* ============================================================================
 * Atmospheric Model & Full Orbital Elements (for On-Rails Warp & 3D Orbit Line)
 * ============================================================================ */

static inline void sim_sample_atmosphere(int32_t body_idx, double alt_m,
                                         double *out_rho, double *out_p_atm) {
    double rho0 = 0.0;
    double scale_h = 8500.0;
    double top_m = 0.0;

    switch (body_idx) {
    case SIM_BODY_EARTH:   rho0 = 1.225; scale_h = 8500.0;  top_m = 100000.0; break;
    case SIM_BODY_MARS:    rho0 = 0.020; scale_h = 11100.0; top_m = 80000.0;  break;
    case SIM_BODY_VENUS:   rho0 = 65.0;  scale_h = 15900.0; top_m = 250000.0; break;
    case SIM_BODY_JUPITER: rho0 = 0.16;  scale_h = 27000.0; top_m = 500000.0; break;
    case SIM_BODY_SATURN:  rho0 = 0.19;  scale_h = 59500.0; top_m = 600000.0; break;
    default:
        *out_rho = 0.0;
        *out_p_atm = 0.0;
        return;
    }

    if (alt_m >= top_m) {
        *out_rho = 0.0;
        *out_p_atm = 0.0;
        return;
    }
    double h = (alt_m < 0.0) ? 0.0 : alt_m;
    double f = exp(-h / scale_h);
    double fade = 1.0;
    if (h > top_m * 0.85) {
        fade = (top_m - h) / (top_m * 0.15);
        if (fade < 0.0) fade = 0.0;
    }
    *out_rho = rho0 * f * fade;
    double p0_atm = (body_idx == SIM_BODY_EARTH) ? 1.0 : ((body_idx == SIM_BODY_VENUS) ? 92.0 : 0.006);
    *out_p_atm = p0_atm * f * fade;
}

/* Real 3D Planetary Atmospheric Wind Field:
 * - Logarithmic surface boundary layer (calm right at 0..15m, full breeze above 80m)
 * - Altitude-sheared directional Jet Stream (9..14 km on Earth, ~28-36 m/s)
 * - Multi-scale synoptic fronts, turbulent gusts & subtle vertical thermal updrafts */
static inline Vec3d sim_sample_wind_world(const SimSolarSystem *sys,
                                          int32_t body_idx,
                                          Vec3d rel_pos_m,
                                          double alt_m,
                                          double sim_time_s) {
    if (!sys || body_idx < 0 || body_idx >= SIM_BODY_COUNT) return vec3d_make(0.0, 0.0, 0.0);
    const SimCelestialBody *b = &sys->bodies[body_idx];
    if (b->atmo_height_m < 100.0 || alt_m > b->atmo_height_m * 0.72) return vec3d_make(0.0, 0.0, 0.0);

    double r = vec3d_len(rel_pos_m);
    if (r < 100.0) return vec3d_make(0.0, 0.0, 0.0);
    Vec3d up = vec3d_scale(rel_pos_m, 1.0 / r);
    Vec3d pole = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
    Vec3d east = vec3d_cross(pole, up);
    double el = vec3d_len(east);
    east = (el > 1.0e-5) ? vec3d_scale(east, 1.0 / el) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d north = vec3d_norm(vec3d_cross(up, east));

    double alt_c = fmax(alt_m, 0.0);
    /* Logarithmic surface boundary-layer shear factor [0.58 at ground -> 1.00 above 120 m] */
    double bl_k = 0.58 + 0.42 * (double)sim_smoothstepf(0.0f, 120.0f, (float)alt_c);

    /* Synoptic weather shift (slow ~2 min cycle) + medium gusts + fast turbulent eddies */
    double t = sim_time_s;
    double syn_ang = 0.38 * sin(t * 0.045 + rel_pos_m.x * 0.00004) + 0.22 * cos(t * 0.029 - rel_pos_m.z * 0.00003);
    double g1 = sin(t * 0.27 + rel_pos_m.x * 0.0008 + rel_pos_m.z * 0.0006);
    double g2 = cos(t * 0.63 - rel_pos_m.z * 0.0012 + alt_c * 0.0019);
    double g3 = sin(t * 1.35 + alt_c * 0.0048 + rel_pos_m.x * 0.0015);
    double g_vert = sin(t * 0.41 + rel_pos_m.x * 0.0014 - rel_pos_m.z * 0.0011);

    double base_e = 0.0, base_n = 0.0, gust_amp = 0.0, vert_amp = 0.0;
    if (body_idx == SIM_BODY_EARTH) {
        double jet = exp(-pow((alt_c - 11200.0) / 4200.0, 2.0));
        double hi_fade = 1.0 - (double)sim_smoothstepf(26000.0f, 54000.0f, (float)alt_c);
        double srf_spd = 7.4 * bl_k;
        base_e   = (srf_spd * cos(0.35 + syn_ang) + 27.0 * jet) * hi_fade;
        base_n   = (srf_spd * sin(0.35 + syn_ang) -  7.5 * jet) * hi_fade;
        gust_amp = (3.4 * bl_k + 6.5 * jet) * hi_fade;
        vert_amp = (0.85 * (1.0 - (double)sim_smoothstepf(150.0f, 3500.0f, (float)alt_c)) + 1.4 * jet) * hi_fade;
    } else if (body_idx == SIM_BODY_MARS) {
        double hi_fade = 1.0 - (double)sim_smoothstepf(20000.0f, 46000.0f, (float)alt_c);
        double dust_jet = exp(-pow((alt_c - 6500.0) / 4500.0, 2.0));
        base_e   = (12.8 * bl_k + 14.0 * dust_jet) * cos(syn_ang) * hi_fade;
        base_n   = (-4.6 * bl_k +  5.0 * dust_jet) * hi_fade;
        gust_amp = (6.8 * bl_k + 5.5 * dust_jet) * hi_fade;
        vert_amp = 1.6 * (1.0 - (double)sim_smoothstepf(200.0f, 5000.0f, (float)alt_c)) * hi_fade;
    } else if (body_idx == SIM_BODY_VENUS) {
        double hi_fade = 1.0 - (double)sim_smoothstepf(85000.0f, 155000.0f, (float)alt_c);
        double super_rot = 48.0 * (double)sim_smoothstepf(12000.0f, 58000.0f, (float)alt_c);
        base_e   = (4.5 * bl_k + super_rot) * hi_fade;
        base_n   = 3.0 * sin(syn_ang) * hi_fade;
        gust_amp = (2.2 + 6.0 * (super_rot / 48.0)) * hi_fade;
        vert_amp = 1.2 * hi_fade;
    } else {
        /* Gas/Ice Giants: fierce zonal trade bands */
        base_e   = 42.0 * cos(syn_ang);
        base_n   = 8.0 * sin(syn_ang);
        gust_amp = 14.0;
        vert_amp = 3.5;
    }

    double we = base_e + gust_amp * (0.58 * g1 + 0.28 * g2 + 0.14 * g3);
    double wn = base_n + gust_amp * (0.50 * g2 - 0.36 * g1 + 0.14 * g3);
    double wu = vert_amp * g_vert * (double)sim_smoothstepf(2.0f, 35.0f, (float)alt_c);
    return vec3d_add(vec3d_add(vec3d_scale(east, we), vec3d_scale(north, wn)), vec3d_scale(up, wu));
}

static inline void sim_orbit_compute_full(Vec3d r_vec, Vec3d v_vec, double mu, SimOrbitFull *out) {
    memset(out, 0, sizeof(*out));
    double r = vec3d_len(r_vec);
    double v = vec3d_len(v_vec);
    if (r < 1.0 || mu <= 0.0) return;

    Vec3d h_vec = vec3d_cross(r_vec, v_vec);
    double h = vec3d_len(h_vec);
    if (h < 1.0e-3) {
        /* Pure radial trajectory */
        out->valid = false;
        out->pe_m = 0.0;
        double energy = 0.5 * v * v - mu / r;
        out->ap_m = (energy < -1.0e-6) ? (-mu / energy) : -1.0;
        return;
    }

    out->h_hat = vec3d_scale(h_vec, 1.0 / h);
    double cos_i = out->h_hat.y;
    if (cos_i > 1.0) cos_i = 1.0;
    if (cos_i < -1.0) cos_i = -1.0;
    out->inc_rad = acos(cos_i);

    Vec3d e_vec = vec3d_sub(vec3d_scale(vec3d_cross(v_vec, h_vec), 1.0 / mu),
                            vec3d_scale(r_vec, 1.0 / r));
    double ecc = vec3d_len(e_vec);
    out->ecc = ecc;

    if (ecc > 1.0e-6) {
        out->p_hat = vec3d_scale(e_vec, 1.0 / ecc);
    } else {
        out->p_hat = vec3d_scale(r_vec, 1.0 / r);
    }
    out->q_hat = vec3d_norm(vec3d_cross(out->h_hat, out->p_hat));

    double energy = 0.5 * v * v - mu / r;
    out->is_hyperbolic = (ecc >= 0.9999 || energy >= -1.0e-9);

    double cos_nu = vec3d_dot(r_vec, out->p_hat) / r;
    double sin_nu = vec3d_dot(r_vec, out->q_hat) / r;
    out->nu_rad = atan2(sin_nu, cos_nu);

    if (!out->is_hyperbolic) {
        out->a_m = -mu / (2.0 * energy);
        out->pe_m = out->a_m * (1.0 - ecc);
        out->ap_m = out->a_m * (1.0 + ecc);
        out->n_rads = sqrt(mu / (out->a_m * out->a_m * out->a_m));
        out->period_s = 2.0 * SIM_PI / out->n_rads;

        double tan_half_E = sqrt((1.0 - ecc) / (1.0 + ecc)) * tan(out->nu_rad * 0.5);
        double E = 2.0 * atan(tan_half_E);
        out->M_rad = sim_wrap_2pi(E - ecc * sin(E));
    } else {
        double p = (h * h) / mu;
        out->a_m = (fabs(energy) > 1.0e-9) ? (-mu / (2.0 * energy)) : -1.0e30;
        out->pe_m = p / (1.0 + ecc);
        out->ap_m = -1.0;
        out->period_s = 0.0;
        double abs_a = fabs(out->a_m);
        out->n_rads = (abs_a > 1.0 && abs_a < 1.0e20) ? sqrt(mu / (abs_a * abs_a * abs_a)) : 0.0;
        if (ecc > 1.0001) {
            double th = sqrt((ecc - 1.0) / (ecc + 1.0)) * tan(out->nu_rad * 0.5);
            if (th >  0.999999999999) th =  0.999999999999;
            if (th < -0.999999999999) th = -0.999999999999;
            double H = 2.0 * atanh(th);
            out->M_rad = ecc * sinh(H) - H;
        }
    }
    out->valid = true;
}

/* Newton-Raphson hyperbolic Kepler solver: e*sinh(H) - H = Mh */
static inline double sim_solve_kepler_h(double Mh, double ecc) {
    if (fabs(Mh) < 1.0e-14) return 0.0;
    double sgn = (Mh < 0.0) ? -1.0 : 1.0;
    double M = fabs(Mh);
    double H = (M < 0.5 && ecc < 1.25) ? cbrt(6.0 * M / ecc) : asinh(M / ecc);
    for (int i = 0; i < 24; ++i) {
        double sH = sinh(H);
        double cH = cosh(H);
        double f  = ecc * sH - H - M;
        double fp = ecc * cH - 1.0;
        if (fabs(fp) < 1.0e-12) break;
        double dH = f / fp;
        if (dH >  2.0) dH =  2.0;
        if (dH < -2.0) dH = -2.0;
        H -= dH;
        if (fabs(dH) < 1.0e-13 * (1.0 + fabs(H))) break;
    }
    return sgn * H;
}

static inline bool sim_orbit_can_rails(const SimOrbitFull *orb) {
    if (!orb || !orb->valid || orb->n_rads < 1.0e-14) return false;
    if (orb->is_hyperbolic) return (orb->ecc > 1.0002 && fabs(orb->a_m) < 1.0e19);
    return (orb->ecc < 0.9998 && orb->a_m > 1.0);
}

static inline void sim_orbit_propagate_on_rails(const SimOrbitFull *orb, double mu, double dt_s,
                                                Vec3d *out_r, Vec3d *out_v) {
    if (orb->is_hyperbolic) {
        double abs_a = fabs(orb->a_m);
        double Mh = orb->M_rad + orb->n_rads * dt_s;
        double H = sim_solve_kepler_h(Mh, orb->ecc);
        double coshH = cosh(H);
        double sinhH = sinh(H);
        double sq = sqrt(fmax(orb->ecc * orb->ecc - 1.0, 1.0e-12));

        double xp = abs_a * (orb->ecc - coshH);
        double yp = abs_a * sq * sinhH;
        double r  = abs_a * (orb->ecc * coshH - 1.0);
        if (r < 1.0) r = 1.0;
        double vfac = sqrt(mu * abs_a) / r;
        double vxp = -vfac * sinhH;
        double vyp =  vfac * sq * coshH;

        *out_r = vec3d_add(vec3d_scale(orb->p_hat, xp), vec3d_scale(orb->q_hat, yp));
        *out_v = vec3d_add(vec3d_scale(orb->p_hat, vxp), vec3d_scale(orb->q_hat, vyp));
        return;
    }

    double M = sim_wrap_2pi(orb->M_rad + orb->n_rads * dt_s);
    double E = sim_solve_kepler_e(M, orb->ecc);
    double cosE = cos(E);
    double sinE = sin(E);
    double sq = sqrt(1.0 - orb->ecc * orb->ecc);

    double xp = orb->a_m * (cosE - orb->ecc);
    double yp = orb->a_m * sq * sinE;
    double r = orb->a_m * (1.0 - orb->ecc * cosE);
    double vfac = sqrt(mu * orb->a_m) / r;
    double vxp = -vfac * sinE;
    double vyp = vfac * sq * cosE;

    *out_r = vec3d_add(vec3d_scale(orb->p_hat, xp), vec3d_scale(orb->q_hat, yp));
    *out_v = vec3d_add(vec3d_scale(orb->p_hat, vxp), vec3d_scale(orb->q_hat, vyp));
}

/* ============================================================================
 * Vessel Mass, Tsiolkovsky Delta-V, Orientation Frames & Telemetry
 * ============================================================================ */

static inline double sim_vessel_total_mass(const SimVessel *v) {
    double m = 0.0;
    for (int s = v->current_stage; s < v->bp.stage_count; ++s) {
        m += v->bp.stage_dry_mass_kg[s] + v->stage_fuel_kg[s];
    }
    return (m > 10.0) ? m : 10.0;
}

static inline double sim_vessel_stage_dv(const SimVessel *v, int32_t stage_idx, double p_atm) {
    if (stage_idx < v->current_stage || stage_idx >= v->bp.stage_count) return 0.0;
    double m_wet = 0.0;
    for (int s = stage_idx; s < v->bp.stage_count; ++s) {
        m_wet += v->bp.stage_dry_mass_kg[s] + v->stage_fuel_kg[s];
    }
    double fuel = v->stage_fuel_kg[stage_idx];
    double m_dry = m_wet - fuel;
    if (fuel <= 1.0e-3 || m_dry <= 1.0) return 0.0;

    double f = (p_atm > 1.0) ? 1.0 : ((p_atm < 0.0) ? 0.0 : p_atm);
    double isp = v->bp.stage_isp_vac_s[stage_idx] * (1.0 - f) + v->bp.stage_isp_sl_s[stage_idx] * f;
    if (isp <= 1.0) return 0.0;
    return isp * SIM_G0_MPS2 * log(m_wet / m_dry);
}

static inline double sim_vessel_active_bottom_y(const SimVessel *v) {
    if (!v || v->current_stage < 0 || v->current_stage >= v->bp.stage_count) return 0.0;
    float y_min = v->bp.stage_bottom_y_m[v->current_stage];
    /* Handle parallel booster staging (e.g. Soyuz Blok B/V/G/D on Stage 0 beside Blok A on Stage 1!) */
    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx >= v->current_stage && p->type != SIM_PART_LANDING_LEG && p->y_bottom_m < y_min) {
            y_min = p->y_bottom_m;
        }
    }
    return (double)y_min;
}

static inline Vec3d sim_vessel_body_omega(const SimCelestialBody *b) {
    if (fabs(b->rot_period_s) < 1.0) return vec3d_make(0.0, 0.0, 0.0);
    double w_mag = (2.0 * SIM_PI) / b->rot_period_s;
    Vec3d spin_axis = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
    return vec3d_scale(spin_axis, w_mag);
}

/* Computes local East-North-Up (ENU) basis at vessel position on SOI body */
static inline void sim_vessel_enu_basis(const SimVessel *v, const SimSolarSystem *sys,
                                        Vec3d *out_east, Vec3d *out_north, Vec3d *out_up) {
    const SimCelestialBody *b = &sys->bodies[v->soi_body];
    Vec3d up = vec3d_norm(v->rel_pos_m);
    if (vec3d_len(up) < 0.5) up = vec3d_make(0.0, 1.0, 0.0);
    Vec3d pole = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
    Vec3d east = vec3d_cross(pole, up);
    if (vec3d_len(east) < 1.0e-5) {
        east = vec3d_make(1.0, 0.0, 0.0);
    } else {
        east = vec3d_norm(east);
    }
    Vec3d north = vec3d_norm(vec3d_cross(up, east));
    *out_east = east;
    *out_north = north;
    *out_up = up;
}

/* Builds orientation quaternion from right (+X), up/nose (+Y), dorsal (+Z) orthonormal axes */
static inline Quatd sim_quatd_from_basis(Vec3d x_ax, Vec3d y_ax, Vec3d z_ax) {
    double m00 = x_ax.x, m01 = y_ax.x, m02 = z_ax.x;
    double m10 = x_ax.y, m11 = y_ax.y, m12 = z_ax.y;
    double m20 = x_ax.z, m21 = y_ax.z, m22 = z_ax.z;

    Quatd q;
    double tr = m00 + m11 + m22;
    if (tr > 0.0) {
        double s = sqrt(tr + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        double s = sqrt(1.0 + m00 - m11 - m22) * 2.0;
        q.w = (m21 - m12) / s;
        q.x = 0.25 * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        double s = sqrt(1.0 + m11 - m00 - m22) * 2.0;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25 * s;
        q.z = (m12 + m21) / s;
    } else {
        double s = sqrt(1.0 + m22 - m00 - m11) * 2.0;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25 * s;
    }
    return quatd_norm(q);
}

/* Shared 1:1 Telescopic Landing Leg Kinematics (guarantees visual footpads == 6-DOF physics contacts!) */
static inline void sim_landing_leg_kinematics(float cx, float y0, float cz,
                                              float dx, float dz, float leg_r, float leg_h,
                                              float deploy,
                                              float out_pivot[3], float out_knee[3], float out_foot[3],
                                              float *out_pad_bottom_y) {
    float df = sim_clampf(deploy, 0.0f, 1.0f);
    float s_df = df * df * (3.0f - 2.0f * df);
    float px = cx + dx * (leg_r * 0.28f);
    float py = y0 + leg_h * 0.86f;
    float pz = cz + dz * (leg_r * 0.28f);

    /* Wide 36.7 deg deployed stance + 1.62x telescopic extension -> clears vacuum engine bell by ~0.46 m! */
    float swing     = sim_lerpf(0.08f, 0.64f, s_df);
    float total_len = leg_h * sim_lerpf(0.76f, 1.62f, s_df);
    float upper_len = total_len * 0.54f;
    float sin_a = sinf(swing), cos_a = cosf(swing);

    if (out_pivot) { out_pivot[0] = px; out_pivot[1] = py; out_pivot[2] = pz; }
    if (out_knee) {
        out_knee[0] = px + dx * sin_a * upper_len;
        out_knee[1] = py - cos_a * upper_len;
        out_knee[2] = pz + dz * sin_a * upper_len;
    }
    float fx = px + dx * sin_a * total_len;
    float fy = py - cos_a * total_len;
    float fz = pz + dz * sin_a * total_len;
    if (out_foot) { out_foot[0] = fx; out_foot[1] = fy; out_foot[2] = fz; }
    if (out_pad_bottom_y) *out_pad_bottom_y = fy - 0.12f;
}

static inline void sim_vessel_refresh_telemetry(SimVessel *v, const SimSolarSystem *sys) {
    const SimCelestialBody *b = &sys->bodies[v->soi_body];
    double r = vec3d_len(v->rel_pos_m);
    double alt_msl = r - b->radius_m;
    double gh = 0.0;
    if (alt_msl < 120000.0) {
        gh = sim_terrain_height_body_rel(b, v->soi_body, v->rel_pos_m);
    }
    v->ground_height_m = gh;
    double leg_drop_m = 0.0;
    if (!v->is_rover && !v->is_station && v->gear_deploy > 0.15) {
        double y_sh = sim_vessel_active_bottom_y(v);
        for (int i = 0; i < v->bp.part_count; ++i) {
            const SimPartSpec *p = &v->bp.parts[i];
            if (p->stage_idx < v->current_stage || p->type != SIM_PART_LANDING_LEG) continue;
            float py_bot = 0.0f;
            sim_landing_leg_kinematics(p->radial_offset_m, p->y_bottom_m - (float)y_sh, 0.0f,
                                       1.0f, 0.0f, p->radius_m, p->height_m, (float)v->gear_deploy,
                                       NULL, NULL, NULL, &py_bot);
            if ((double)(-py_bot) > leg_drop_m) leg_drop_m = (double)(-py_bot);
        }
    }
    v->altitude_m = r - (b->radius_m + gh) - leg_drop_m;
    if (v->altitude_m < 0.0) v->altitude_m = 0.0;

    sim_sample_atmosphere(v->soi_body, (alt_msl > 0.0) ? alt_msl : 0.0, &v->atmo_density, &v->atmo_pressure_atm);

    Vec3d omega = sim_vessel_body_omega(b);
    Vec3d v_rot = vec3d_cross(omega, v->rel_pos_m);
    v->surf_vel_mps = vec3d_sub(v->rel_vel_mps, v_rot);
    v->surf_speed_mps = vec3d_len(v->surf_vel_mps);
    v->orb_speed_mps = vec3d_len(v->rel_vel_mps);

    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    v->vert_speed_mps = vec3d_dot(v->surf_vel_mps, up);
    v->dyn_pressure_pa = 0.5 * v->atmo_density * v->surf_speed_mps * v->surf_speed_mps;

    v->current_mass_kg = sim_vessel_total_mass(v);
    int32_t s = v->current_stage;
    double p_f = (v->atmo_pressure_atm > 1.0) ? 1.0 : v->atmo_pressure_atm;
    double max_t = 0.0;
    if (s >= 0 && s < v->bp.stage_count && v->stage_fuel_kg[s] > 1.0e-3) {
        max_t = v->bp.stage_thrust_vac_n[s] * (1.0 - p_f) + v->bp.stage_thrust_sl_n[s] * p_f;
    }
    double active_t = (v->stage_ignited && !v->engine_shutdown && v->state != SIM_FLIGHT_CRASHED)
                          ? (max_t * v->throttle) : 0.0;
    v->current_thrust_n = active_t;

    double g_loc = b->mu_m3s2 / (r * r);
    v->surface_g_mps2 = g_loc;
    v->current_twr = (v->current_mass_kg * g_loc > 1.0) ? (max_t / (v->current_mass_kg * g_loc)) : 0.0;
    v->g_force = (active_t / v->current_mass_kg) / SIM_G0_MPS2;

    v->stage_dv_mps = sim_vessel_stage_dv(v, s, v->atmo_pressure_atm);
    double tot_dv = 0.0;
    for (int k = s; k < v->bp.stage_count; ++k) {
        tot_dv += sim_vessel_stage_dv(v, k, (k == s) ? v->atmo_pressure_atm : 0.0);
    }
    v->total_dv_mps = tot_dv;

    /* Pitch & Heading relative to local ENU (Rovers drive along +Z, rockets/stations align along +Y) */
    Vec3d nose = quatd_rotate_vec3(v->att, v->is_rover ? vec3d_make(0.0, 0.0, 1.0) : vec3d_make(0.0, 1.0, 0.0));
    double sin_p = vec3d_dot(nose, up);
    if (sin_p > 1.0) sin_p = 1.0;
    if (sin_p < -1.0) sin_p = -1.0;
    v->pitch_deg = asin(sin_p) / SIM_DEG2RAD;

    double n_comp = vec3d_dot(nose, north);
    double e_comp = vec3d_dot(nose, east);
    double hdg = atan2(e_comp, n_comp) / SIM_DEG2RAD;
    if (hdg < 0.0) hdg += 360.0;
    v->heading_deg = hdg;

    v->pos_m = vec3d_add(b->pos_m, v->rel_pos_m);
    v->vel_mps = vec3d_add(b->vel_mps, v->rel_vel_mps);

    sim_orbit_compute_full(v->rel_pos_m, v->rel_vel_mps, b->mu_m3s2, &v->orbit);
}

static inline bool sim_vessel_has_chute(const SimVessel *v) {
    if (!v) return false;
    for (int i = 0; i < v->bp.part_count; ++i) {
        if (v->bp.parts[i].type == SIM_PART_PARACHUTE &&
            v->bp.parts[i].stage_idx >= v->current_stage) {
            return true;
        }
    }
    return false;
}

static inline bool sim_vessel_has_legs(const SimVessel *v) {
    if (!v) return false;
    for (int i = 0; i < v->bp.part_count; ++i) {
        if (v->bp.parts[i].type == SIM_PART_LANDING_LEG &&
            v->bp.parts[i].stage_idx >= v->current_stage) {
            return true;
        }
    }
    return false;
}

static inline bool sim_vessel_has_solar(const SimVessel *v) {
    if (!v) return false;
    for (int i = 0; i < v->bp.part_count; ++i) {
        if (v->bp.parts[i].type == SIM_PART_SOLAR_PANEL &&
            v->bp.parts[i].stage_idx >= v->current_stage) {
            return true;
        }
    }
    return false;
}

static inline bool sim_vessel_has_heat_shield(const SimVessel *v) {
    if (!v) return false;
    for (int i = 0; i < v->bp.part_count; ++i) {
        if (v->bp.parts[i].type == SIM_PART_HEAT_SHIELD &&
            v->bp.parts[i].stage_idx >= v->current_stage) {
            return true;
        }
    }
    return false;
}

static inline bool sim_vessel_toggle_legs(SimVessel *v) {
    if (!v || !sim_vessel_has_legs(v)) return false;
    v->gear_deployed = !v->gear_deployed;
    v->mesh_dirty = true;
    fprintf(stdout, "[GEAR] Landing legs %s on %s\n",
            v->gear_deployed ? "DEPLOYING" : "RETRACTING", v->bp.name ? v->bp.name : "Vessel");
    return true;
}

static inline bool sim_vessel_toggle_solar(SimVessel *v) {
    if (!v || !sim_vessel_has_solar(v)) return false;
    v->solar_deployed = !v->solar_deployed;
    v->mesh_dirty = true;
    fprintf(stdout, "[SOLAR] Solar arrays %s on %s\n",
            v->solar_deployed ? "EXTENDING" : "RETRACTING", v->bp.name ? v->bp.name : "Vessel");
    return true;
}

/* Computes REAL physical parachute canopy area (m^2), structural breaking load (N),
 * representative canopy radius (m) & attachment height from installed SIM_PART_PARACHUTE parts.
 * ZERO mass-cheating: heavy vessels fall faster & snap lines when overloaded! */
static inline void sim_vessel_chute_specs(const SimVessel *v,
                                          double *out_area_m2,
                                          double *out_max_load_n,
                                          double *out_canopy_r_m,
                                          double *out_attach_y_m) {
    double area = 0.0;
    double max_load = 0.0;
    double top_y = 0.0;
    int    chute_cnt = 0;
    double y_sh = sim_vessel_active_bottom_y(v);

    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage || p->type != SIM_PART_PARACHUTE) continue;
        int sym = (p->symmetry > 0) ? p->symmetry : 1;
        /* Mk25 Drogue (r<=0.38m) vs Mk16 Full Main (r>=0.40m -> ~24.3 m diameter, 465 m^2, 148 kN) */
        bool is_drogue = (p->radius_m <= 0.38f);
        double scale_r = sim_clampf(p->radius_m / (is_drogue ? 0.36f : 0.44f), 0.72f, 1.85f);
        double each_area = (is_drogue ? 68.0 : 860.0) * scale_r * scale_r;
        double each_load = (is_drogue ? 135000.0 : 265000.0) * scale_r * scale_r;
        area     += each_area * (double)sym;
        max_load += each_load * (double)sym;
        chute_cnt += sym;
        double ay = ((double)p->y_bottom_m - y_sh) + (double)p->height_m * 0.96;
        if (ay > top_y) top_y = ay;
    }

    double eq_r = (chute_cnt > 0) ? sqrt((area / (double)chute_cnt) / SIM_PI) : 0.0;
    if (out_area_m2)    *out_area_m2    = area;
    if (out_max_load_n) *out_max_load_n = max_load;
    if (out_canopy_r_m) *out_canopy_r_m = eq_r;
    if (out_attach_y_m) *out_attach_y_m = top_y;
}

static inline bool sim_vessel_deploy_chute(SimVessel *v) {
    if (!v || v->state != SIM_FLIGHT_FLYING || !sim_vessel_has_chute(v)) return false;
    if (v->chute_state == SIM_CHUTE_CUT || v->chute_state == SIM_CHUTE_RIPPED ||
        v->chute_state == SIM_CHUTE_DEPLOYED || v->chute_state == SIM_CHUTE_COLLAPSING) return false;
    if (v->chute_state == SIM_CHUTE_STOWED) {
        v->chute_collapse   = 0.0;
        v->chute_damage     = 0.0;
        v->chute_rip_reason = 0U;
        if (v->atmo_pressure_atm > 0.008 && v->altitude_m < 22000.0) {
            v->chute_state = (v->altitude_m < 2400.0 && v->surf_speed_mps < 210.0)
                                 ? SIM_CHUTE_DEPLOYED : SIM_CHUTE_REEFED;
        } else {
            v->chute_state = SIM_CHUTE_ARMED;
        }
        Vec3d v_air = vec3d_sub(v->surf_vel_mps, v->chute_wind_w);
        double vs = vec3d_len(v_air);
        v->chute_dir_w = (vs > 2.0) ? vec3d_scale(v_air, -1.0 / vs)
                                    : quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
        v->chute_dir_vel_w = vec3d_make(0.0, 0.0, 0.0);
        v->mesh_dirty = true;
        fprintf(stdout, "[CHUTE] Parachute %s (alt=%.0f m, v=%.0f m/s, mass=%.1f t)\n",
                v->chute_state == SIM_CHUTE_ARMED ? "ARMED"
                : (v->chute_state == SIM_CHUTE_REEFED ? "REEFED (DROGUE)" : "DEPLOYED"),
                v->altitude_m, v->surf_speed_mps, v->current_mass_kg * 1e-3);
        return true;
    }
    if (v->chute_state == SIM_CHUTE_REEFED && v->altitude_m < 5500.0) {
        v->chute_state = SIM_CHUTE_DEPLOYED;
        v->mesh_dirty = true;
        fprintf(stdout, "[CHUTE] Main canopy FULL DEPLOY (v=%.0f m/s, Q=%.1f kPa)!\n",
                v->surf_speed_mps, v->dyn_pressure_pa * 1e-3);
        return true;
    }
    return false;
}

static inline bool sim_vessel_cut_chute(SimVessel *v) {
    if (!v) return false;
    if (v->chute_state == SIM_CHUTE_STOWED || v->chute_state == SIM_CHUTE_CUT ||
        v->chute_state == SIM_CHUTE_RIPPED) return false;
    bool had_canopy = (v->chute_state == SIM_CHUTE_REEFED ||
                       v->chute_state == SIM_CHUTE_DEPLOYED ||
                       v->chute_state == SIM_CHUTE_COLLAPSING) && (v->chute_deploy > 0.05);
    if (had_canopy) {
        double eq_r = 12.1;
        sim_vessel_chute_specs(v, NULL, NULL, &eq_r, NULL);
        bool was_reef = (v->chute_state == SIM_CHUTE_REEFED);
        v->chute_detach_pending = true;
        v->chute_detach_torn    = false;
        v->chute_detach_dir_w   = (vec3d_len(v->chute_dir_w) > 0.5)
                                      ? vec3d_norm(v->chute_dir_w)
                                      : quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
        v->chute_detach_rad_m   = (was_reef ? (eq_r * 0.34) : eq_r) * fmax(v->chute_deploy, 0.25);
        v->chute_detach_riser_m = (was_reef ? 14.5 : 24.5) * sqrt(fmax(v->chute_deploy, 0.2));
    }
    v->chute_state = SIM_CHUTE_CUT;
    v->chute_deploy = 0.0;
    v->chute_collapse = 0.0;
    v->chute_load_n = 0.0;
    v->chute_stress = 0.0;
    v->chute_rip_reason = 4U;
    v->mesh_dirty = true;
    fprintf(stdout, "[CHUTE] Parachute cut/released into wind.\n");
    return true;
}

static inline void sim_vessel_reset_fuels(SimVessel *v) {
    v->current_stage = 0;
    v->stage_ignited = false;
    v->throttle = 0.0;
    v->ang_vel_rad = vec3d_make(0.0, 0.0, 0.0);
    v->sas_damp = true;
    v->on_rails = false;
    v->met_s = 0.0;
    v->reentry_heat = 0.0;
    v->heat_scorch = 0.0;
    v->thermal_load = 0.0;
    v->thermal_exploded = false;
    v->cam_shake = 0.0;
    v->last_impact_mps = 0.0;
    v->on_launchpad = false;
    v->in_water = false;
    v->ground_contact_count = 0;
    v->rest_timer_s = 0.0;
    v->chute_state = SIM_CHUTE_STOWED;
    v->chute_deploy = 0.0;
    v->chute_collapse = 0.0;
    v->chute_flutter_phase = 0.0;
    v->chute_load_n = 0.0;
    v->chute_stress = 0.0;
    v->chute_damage = 0.0;
    v->chute_rip_reason = 0U;
    v->chute_dir_w = vec3d_make(0.0, 1.0, 0.0);
    v->chute_dir_vel_w = vec3d_make(0.0, 0.0, 0.0);
    v->chute_detach_pending = false;
    v->chute_detach_torn = false;
    v->engine_shutdown = false;
    v->tvc_disabled = false;
    if (v->heat_mult < 0.1) v->heat_mult = 1.0;
    if (v->crash_speed_limit_mps < 2.0) v->crash_speed_limit_mps = 14.0;
    v->mesh_dirty = true;
    for (int s = 0; s < SIM_MAX_STAGES; ++s) {
        v->stage_fuel_kg[s] = (s < v->bp.stage_count) ? v->bp.stage_fuel_cap_kg[s] : 0.0;
    }
}

/* Applies world difficulty profile (0=EASY, 1=NORMAL, 2=HARD) to vessel thermal/impact limits */
static inline void sim_vessel_apply_difficulty(SimVessel *v, int32_t difficulty) {
    if (!v) return;
    if (difficulty <= 0) {
        v->heat_mult = 0.60;
        v->crash_speed_limit_mps = 22.0;
    } else if (difficulty >= 2) {
        v->heat_mult = 1.45;
        v->crash_speed_limit_mps = 9.5;
    } else {
        v->heat_mult = 1.00;
        v->crash_speed_limit_mps = 14.0;
    }
}

/* Spawns any custom VAB/SPH blueprint upright on launchpad of target body */
static inline void sim_vessel_spawn_custom_on_pad(SimVessel *v, const SimSolarSystem *sys,
                                                  int32_t body_idx, const SimCraftBlueprint *custom_bp) {
    memset(v, 0, sizeof(*v));
    v->preset_idx = -1;
    if (custom_bp && custom_bp->part_count > 0) {
        v->bp = *custom_bp;
        sim_bp_finalize(&v->bp);
    } else {
        sim_bp_build_preset(&v->bp, 0);
    }
    sim_vessel_reset_fuels(v);

    v->soi_body = body_idx;
    v->state = SIM_FLIGHT_LANDED;
    v->on_launchpad = true;

    const SimCelestialBody *b = &sys->bodies[body_idx];
    Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, b->pos_m));
    Vec3d sun_local = quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), sun_dir_w);

    if (body_idx == SIM_BODY_EARTH) {
        v->pad_lat_rad = SIM_EARTH_PAD_LAT_RAD;
        v->pad_lon_rad = SIM_EARTH_PAD_LON_RAD;
    } else {
        v->pad_lat_rad = 0.08;
        v->pad_lon_rad = atan2(sun_local.x, sun_local.z) - 0.42;
    }

    double cl = cos(v->pad_lat_rad);
    Vec3d n_local = vec3d_make(cl * sin(v->pad_lon_rad), sin(v->pad_lat_rad), cl * cos(v->pad_lon_rad));
    double terr_h = sim_terrain_height_dir_m(body_idx, b->surface_type, b->radius_m, n_local);
    v->ground_height_m = terr_h;
    Vec3d up_w = quatd_rotate_vec3(b->rot_quat, n_local);
    v->rel_pos_m = vec3d_scale(up_w, b->radius_m + terr_h + 0.5);

    Vec3d omega = sim_vessel_body_omega(b);
    v->rel_vel_mps = vec3d_cross(omega, v->rel_pos_m);

    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    v->att = sim_quatd_from_basis(north, up, east);

    sim_vessel_refresh_telemetry(v, sys);
    double vac_dv_sum = 0.0;
    for (int k = v->current_stage; k < v->bp.stage_count; ++k) vac_dv_sum += sim_vessel_stage_dv(v, k, 0.0);
    fprintf(stdout, "[OrbitSim] Rolled out %s on %s launchpad (TWR=%.2f, Pad dV=%.0f / Vac dV=%.0f m/s)\n",
            (v->bp.name && v->bp.name[0]) ? v->bp.name : "CustomCraft", b->name, v->current_twr, v->total_dv_mps, vac_dv_sum);
}

/* Spawns rocket upright on sunlit equatorial launchpad of target body */
static inline void sim_vessel_spawn_on_pad(SimVessel *v, const SimSolarSystem *sys,
                                           int32_t body_idx, int32_t preset_idx) {
    memset(v, 0, sizeof(*v));
    v->preset_idx = preset_idx;
    sim_bp_build_preset(&v->bp, preset_idx);
    sim_vessel_reset_fuels(v);

    v->soi_body = body_idx;
    v->state = SIM_FLIGHT_LANDED;
    v->on_launchpad = true;

    const SimCelestialBody *b = &sys->bodies[body_idx];
    Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, b->pos_m));
    Vec3d sun_local = quatd_rotate_vec3(sim_quatd_conj(b->rot_quat), sun_dir_w);

    if (body_idx == SIM_BODY_EARTH) {
        /* Fixed East-Coast continental spaceport synced with sim_gfx_proc.h Earth landmass */
        v->pad_lat_rad = SIM_EARTH_PAD_LAT_RAD;
        v->pad_lon_rad = SIM_EARTH_PAD_LON_RAD;
    } else {
        /* Place pad ~25 deg off subsolar longitude for crisp morning shadows on other worlds */
        v->pad_lat_rad = 0.08;
        v->pad_lon_rad = atan2(sun_local.x, sun_local.z) - 0.42;
    }

    double cl = cos(v->pad_lat_rad);
    Vec3d n_local = vec3d_make(cl * sin(v->pad_lon_rad), sin(v->pad_lat_rad), cl * cos(v->pad_lon_rad));
    double terr_h = sim_terrain_height_dir_m(body_idx, b->surface_type, b->radius_m, n_local);
    v->ground_height_m = terr_h;
    Vec3d up_w = quatd_rotate_vec3(b->rot_quat, n_local);
    v->rel_pos_m = vec3d_scale(up_w, b->radius_m + terr_h + 0.5);

    Vec3d omega = sim_vessel_body_omega(b);
    v->rel_vel_mps = vec3d_cross(omega, v->rel_pos_m);

    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    /* Nose (+Y) = Up, Starboard (+X) = North, Dorsal (+Z) = East (so W pitches downrange East!) */
    v->att = sim_quatd_from_basis(north, up, east);

    sim_vessel_refresh_telemetry(v, sys);
    fprintf(stdout, "[OrbitSim] Spawned %s on %s launchpad (TWR=%.2f, Vac dV=%.0f m/s)\n",
            v->bp.name, b->name, v->current_twr, v->total_dv_mps);
}

/* Spawns a 6-wheel planetary rover upright on sunlit terrain (0=Lunokhod, 1=Perseverance, 2=Europa Cryo) */
static inline void sim_vessel_spawn_rover(SimVessel *v, const SimSolarSystem *sys,
                                          int32_t body_idx, uint8_t rover_variant,
                                          double lat_rad, double lon_rad, double heading_rad) {
    memset(v, 0, sizeof(*v));
    int32_t preset = (rover_variant == 1U) ? 5 : ((rover_variant == 2U) ? 8 : ((rover_variant == 3U) ? 11 : 4));
    v->preset_idx = preset;
    sim_bp_build_preset(&v->bp, preset);
    sim_vessel_reset_fuels(v);
    v->is_rover       = true;
    v->rover_variant  = rover_variant;
    v->rover_grounded = true;
    v->solar_deployed = true;
    v->solar_deploy   = 1.0;
    v->soi_body       = body_idx;
    v->state          = SIM_FLIGHT_FLYING;
    v->pad_lat_rad    = lat_rad;
    v->pad_lon_rad    = lon_rad;

    const SimCelestialBody *b = &sys->bodies[body_idx];
    double cl = cos(lat_rad);
    Vec3d n_local = vec3d_make(cl * sin(lon_rad), sin(lat_rad), cl * cos(lon_rad));
    double terr_h = sim_terrain_height_dir_m(body_idx, b->surface_type, b->radius_m, n_local);
    v->ground_height_m = terr_h;

    Vec3d up_w = quatd_rotate_vec3(b->rot_quat, n_local);
    v->rel_pos_m = vec3d_scale(up_w, b->radius_m + terr_h + 0.02);
    Vec3d omega = sim_vessel_body_omega(b);
    v->rel_vel_mps = vec3d_cross(omega, v->rel_pos_m);

    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    Vec3d fwd  = vec3d_norm(vec3d_add(vec3d_scale(north, cos(heading_rad)),
                                      vec3d_scale(east,  sin(heading_rad))));
    Vec3d left = vec3d_norm(vec3d_cross(up, fwd));
    fwd = vec3d_norm(vec3d_cross(left, up));
    v->att = sim_quatd_from_basis(left, up, fwd);
    sim_vessel_refresh_telemetry(v, sys);
    fprintf(stdout, "[OrbitSim] Spawned Rover '%s' on %s (lat=%.2f, lon=%.2f, elev=%.0fm)\n",
            v->bp.name, b->name, lat_rad / SIM_DEG2RAD, lon_rad / SIM_DEG2RAD, terr_h);
}

/* Spawns a modular orbital space station (0=ISS, 1=Lunar Gateway) in sunlit circular orbit */
static inline void sim_vessel_spawn_station(SimVessel *v, const SimSolarSystem *sys,
                                            int32_t body_idx, double alt_m,
                                            uint8_t station_variant, double angle_offset_rad) {
    memset(v, 0, sizeof(*v));
    int32_t preset = (station_variant == 1U) ? 7 : 6;
    v->preset_idx = preset;
    sim_bp_build_preset(&v->bp, preset);
    sim_vessel_reset_fuels(v);
    v->is_station      = true;
    v->station_variant = station_variant;
    v->stage_ignited   = true;
    v->solar_deployed  = true;
    v->solar_deploy    = 1.0;
    v->soi_body        = body_idx;
    v->state           = SIM_FLIGHT_FLYING;

    const SimCelestialBody *b = &sys->bodies[body_idx];
    double r = b->radius_m + alt_m;
    double v_circ = sqrt(b->mu_m3s2 / r);

    Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, b->pos_m));
    Vec3d pole      = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
    Vec3d sub_sun   = vec3d_norm(vec3d_sub(sun_dir_w, vec3d_scale(pole, vec3d_dot(sun_dir_w, pole))));
    if (vec3d_len(sub_sun) < 0.5) sub_sun = vec3d_make(1.0, 0.0, 0.0);
    Vec3d side_sun  = vec3d_norm(vec3d_cross(pole, sub_sun));
    double lon_off  = 0.88 + angle_offset_rad;
    Vec3d rad_dir   = vec3d_norm(vec3d_add(vec3d_scale(sub_sun, cos(lon_off)),
                                           vec3d_scale(side_sun, sin(lon_off))));
    Vec3d prograde  = vec3d_norm(vec3d_cross(pole, rad_dir));

    v->rel_pos_m   = vec3d_scale(rad_dir, r);
    v->rel_vel_mps = vec3d_scale(prograde, v_circ);

    Vec3d right = vec3d_norm(vec3d_cross(prograde, rad_dir));
    v->att = sim_quatd_from_basis(right, prograde, rad_dir);
    sim_vessel_refresh_telemetry(v, sys);
    fprintf(stdout, "[OrbitSim] Spawned Station '%s' at %.0f km around %s (V=%.0f m/s)\n",
            v->bp.name, alt_m * 1e-3, b->name, v_circ);
}

/* Quick-spawns upper stage in circular equatorial orbit for immediate orbital flight testing */
static inline void sim_vessel_spawn_in_orbit(SimVessel *v, const SimSolarSystem *sys,
                                             int32_t body_idx, double alt_m, int32_t preset_idx) {
    memset(v, 0, sizeof(*v));
    v->preset_idx = preset_idx;
    sim_bp_build_preset(&v->bp, preset_idx);
    sim_vessel_reset_fuels(v);

    /* Start in upper orbital stage ready for maneuvers */
    if (v->bp.stage_count > 1) {
        v->current_stage = v->bp.stage_count - 1;
        v->stage_ignited = true;
    }

    v->soi_body = body_idx;
    v->state = SIM_FLIGHT_FLYING;

    const SimCelestialBody *b = &sys->bodies[body_idx];
    double r = b->radius_m + alt_m;
    double v_circ = sqrt(b->mu_m3s2 / r);

    Vec3d sun_dir_w = vec3d_norm(vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, b->pos_m));
    Vec3d pole = quatd_rotate_vec3(b->rot_quat, vec3d_make(0.0, 1.0, 0.0));
    Vec3d sub_sun = vec3d_norm(vec3d_sub(sun_dir_w, vec3d_scale(pole, vec3d_dot(sun_dir_w, pole))));
    if (vec3d_len(sub_sun) < 0.5) sub_sun = vec3d_make(1.0, 0.0, 0.0);
    /* Spawn ~72 deg off subsolar longitude (~18 deg Apollo 11/15 low oblique Sun -> crisp 3D relief!) */
    Vec3d side_sun = vec3d_norm(vec3d_cross(pole, sub_sun));
    Vec3d rad_dir = vec3d_norm(vec3d_add(vec3d_scale(sub_sun, cos(1.26)),
                                         vec3d_scale(side_sun, sin(1.26))));
    Vec3d prograde = vec3d_norm(vec3d_cross(pole, rad_dir));

    v->rel_pos_m = vec3d_scale(rad_dir, r);
    v->rel_vel_mps = vec3d_scale(prograde, v_circ);

    /* Nose (+Y) = Prograde, Dorsal (+Z) = Radial Out, Starboard (+X) = Normal */
    Vec3d right = vec3d_norm(vec3d_cross(prograde, rad_dir));
    v->att = sim_quatd_from_basis(right, prograde, rad_dir);

    sim_vessel_refresh_telemetry(v, sys);
    fprintf(stdout, "[OrbitSim] Spawned %s in %.0f km orbit around %s (V=%.0f m/s, dV=%.0f m/s)\n",
            v->bp.name, alt_m * 1.0e-3, b->name, v_circ, v->total_dv_mps);
}

static inline void sim_vessel_stage_action(SimVessel *v) {
    if (v->state == SIM_FLIGHT_CRASHED) return;
    if (!v->stage_ignited) {
        v->stage_ignited = true;
        if (v->throttle < 0.05) v->throttle = 1.0;
        fprintf(stdout, "[STAGE] Engine ignition! Stage %d/%d active.\n",
                v->current_stage + 1, v->bp.stage_count);
        return;
    }
    if (v->current_stage + 1 < v->bp.stage_count) {
        v->current_stage++;
        v->mesh_dirty = true;
        fprintf(stdout, "[STAGE] Separation! Stage %d/%d active (fuel %.0f kg).\n",
                v->current_stage + 1, v->bp.stage_count, v->stage_fuel_kg[v->current_stage]);
    } else {
        fprintf(stdout, "[STAGE] Final stage already active.\n");
    }
}

/* ============================================================================
 * 1:1 Double-Precision RK4 Flight Physics + On-Rails Warp + SOI Transitions
 * ============================================================================ */

static inline Vec3d sim_vessel_eval_accel(const SimVessel *v, const SimCelestialBody *b,
                                          Vec3d r_rel, Vec3d v_rel, Vec3d thrust_accel) {
    double r2 = vec3d_dot(r_rel, r_rel);
    double r = sqrt(r2);
    if (r < 1.0) return vec3d_make(0.0, 0.0, 0.0);

    /* Dominant SOI central gravity */
    Vec3d a_grav = vec3d_scale(r_rel, -b->mu_m3s2 / (r2 * r));

    /* Exponential aerodynamic drag */
    double alt = r - b->radius_m;
    double rho = 0.0, p_atm = 0.0;
    sim_sample_atmosphere(v->soi_body, alt, &rho, &p_atm);
    Vec3d a_drag = vec3d_make(0.0, 0.0, 0.0);
    if (rho > 1.0e-9) {
        Vec3d omega = sim_vessel_body_omega(b);
        Vec3d v_surf = vec3d_sub(v_rel, vec3d_cross(omega, r_rel));
        Vec3d v_air  = vec3d_sub(v_surf, v->chute_wind_w);
        double spd   = vec3d_len(v_air);
        if (spd > 1.0e-4) {
            double cd_area = v->bp.drag_cd * v->bp.drag_area_m2;
            if (v->is_chute_debris) {
                double r_ch = fmax((double)v->bp.parts[0].radius_m, 1.8);
                cd_area = (SIM_PI * r_ch * r_ch) * (v->chute_detach_torn ? 0.55 : 1.05);
            } else if ((v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED ||
                        v->chute_state == SIM_CHUTE_COLLAPSING) && v->chute_deploy > 0.01) {
                /* REAL physical canopy area (NO mass cheating!): heavy vessels sink faster & overload lines! */
                double raw_area  = (v->chute_area_m2 > 1.0) ? v->chute_area_m2 : 860.0;
                double cd_canopy = 1.40 * (1.0 - 0.45 * v->chute_damage);
                double full_cd_a = raw_area * cd_canopy;
                double reef_cd_a = full_cd_a * 0.10;
                double eff_d = v->chute_deploy * (1.0 - 0.82 * v->chute_collapse);
                double eff_a = eff_d * eff_d; /* Physical area pi*R^2 grows quadratically! */
                double c_drag = (v->chute_state == SIM_CHUTE_DEPLOYED || v->chute_state == SIM_CHUTE_COLLAPSING)
                                    ? (reef_cd_a + (full_cd_a - reef_cd_a) * eff_a)
                                    : (reef_cd_a * fmin(eff_d / 0.32, 1.0));
                cd_area += c_drag;
            }
            double fd = 0.5 * rho * spd * spd * cd_area;
            double a_mag = fd / fmax(v->current_mass_kg, 25.0);
            if (a_mag > 140.0) a_mag = 140.0;
            a_drag = vec3d_scale(v_air, -a_mag / spd);
        }
    }

    return vec3d_add(vec3d_add(a_grav, a_drag), thrust_accel);
}

static inline void sim_vessel_check_soi(SimVessel *v, const SimSolarSystem *sys) {
    if (v->state != SIM_FLIGHT_FLYING) return;
    const SimCelestialBody *cur = &sys->bodies[v->soi_body];
    double dist_cur = vec3d_len(v->rel_pos_m);

    /* 1. Check capture into child moon/planet SOI */
    for (int i = 0; i < SIM_BODY_COUNT; ++i) {
        if (sys->bodies[i].parent_idx != v->soi_body) continue;
        Vec3d d = vec3d_sub(v->pos_m, sys->bodies[i].pos_m);
        if (vec3d_len(d) < sys->bodies[i].soi_radius_m * 0.99) {
            v->soi_body = i;
            v->rel_pos_m = d;
            v->rel_vel_mps = vec3d_sub(v->vel_mps, sys->bodies[i].vel_mps);
            sim_vessel_refresh_telemetry(v, sys);
            fprintf(stdout, "[SOI] Entered %s Sphere of Influence! (Pe=%.1f km, e=%.3f)\n",
                    sys->bodies[i].name, (v->orbit.pe_m - sys->bodies[i].radius_m) * 1e-3, v->orbit.ecc);
            return;
        }
    }

    /* 2. Check escape to parent SOI */
    if (cur->parent_idx >= 0 && dist_cur > cur->soi_radius_m * 1.01) {
        int32_t parent = cur->parent_idx;
        v->soi_body = parent;
        v->rel_pos_m = vec3d_sub(v->pos_m, sys->bodies[parent].pos_m);
        v->rel_vel_mps = vec3d_sub(v->vel_mps, sys->bodies[parent].vel_mps);
        sim_vessel_refresh_telemetry(v, sys);
        fprintf(stdout, "[SOI] Escaped to %s Sphere of Influence!\n", sys->bodies[parent].name);
    }
}


/* ============================================================================
 * Real 6-DOF Multi-Point Rigid-Body Terrain & Crater Contact Physics Engine
 *   - Generates exact 3D hull + landing-leg footpad contact points from active parts
 *   - Computes real CoM & principal moments of inertia (Ix, Iy, Iz)
 *   - Samples exact 3D terrain elevation + true local slope normal (craters, cliffs, hills)
 *   - Erin Catto PGS Sequential Impulse solver (accumulated normal + Coulomb friction)
 *   - Works across ALL bodies with real g = mu/r^2 (Earth + oceans, Moon, Mars, Phobos,
 *     Mercury, Venus, Io, Europa cryo-ice, Gas Giants crush, Sun vaporization!)
 * ============================================================================ */

#define SIM_RB_MAX_CONTACTS 28U

typedef struct {
    Vec3d local_pt;       /* Local position relative to vessel active bottom (y = 0) */
    bool  is_leg;         /* Landing leg shock-absorber footpad */
    float impact_mult;    /* Structural impact tolerance multiplier */
} SimRbPoint;

typedef struct {
    SimRbPoint pts[SIM_RB_MAX_CONTACTS];
    uint32_t count;
    double mass_kg;
    double com_y;         /* Center of mass height above local y = 0 (m) */
    double inv_ix;        /* Inverse pitch/yaw inertia (1 / (kg*m^2)) */
    double inv_iy;        /* Inverse roll inertia (1 / (kg*m^2)) */
    double inv_iz;        /* Inverse pitch/yaw inertia (1 / (kg*m^2)) */
    double active_h;      /* Total active vessel height (m) */
    double max_rad;       /* Bounding radius from CoM (m) */
} SimRbHull;

typedef struct {
    Vec3d r_arm;          /* World vector from CoM to contact point (m) */
    Vec3d n_w;            /* Outward 3D terrain slope normal (unit vector, world) */
    double pen;           /* Penetration depth along n_w (m, > 0 inside ground) */
    double mu_f;          /* Coulomb friction coefficient */
    double bounce_v;      /* Pre-computed target bounce speed (m/s) for PGS */
    double jn_acc;        /* Accumulated normal impulse (N*s) */
    Vec3d  jt_acc;        /* Accumulated tangential friction impulse (N*s) */
    bool   is_leg;
} SimRbContact;

static inline void sim_rb_add_pt(SimRbHull *h, double x, double y, double z,
                                 bool is_leg, float impact_mult) {
    if (h->count >= SIM_RB_MAX_CONTACTS) return;
    h->pts[h->count].local_pt    = vec3d_make(x, y, z);
    h->pts[h->count].is_leg      = is_leg;
    h->pts[h->count].impact_mult = impact_mult;
    h->count++;
}

static inline void sim_rb_build_hull(const SimVessel *v, SimRbHull *h) {
    memset(h, 0, sizeof(*h));
    /* Fast compact 6-point octahedral rigid-body collider for tumbling wreckage & rock boulders */
    if (v->bp.part_count == 1 &&
        (v->bp.parts[0].type == SIM_PART_WRECK_CHUNK || v->bp.parts[0].type == SIM_PART_ROCK_BOULDER || v->is_chute_debris)) {
        const SimPartSpec *p = &v->bp.parts[0];
        double r = v->is_chute_debris ? 1.8 : fmax((double)p->radius_m, 0.35);
        double ht = v->is_chute_debris ? 0.85 : fmax((double)p->height_m, r * 1.4);
        h->mass_kg  = fmax(p->dry_mass_kg, 40.0);
        h->active_h = ht;
        h->com_y    = ht * 0.5;
        double inertia = h->mass_kg * (0.45 * r * r + 0.10 * ht * ht);
        if (inertia < h->mass_kg * 0.25) inertia = h->mass_kg * 0.25;
        h->inv_ix = 1.0 / inertia;
        h->inv_iy = 1.0 / inertia;
        h->inv_iz = 1.0 / inertia;
        sim_rb_add_pt(h, 0.0, 0.0, 0.0, false, 3.0f);
        sim_rb_add_pt(h, 0.0, ht,  0.0, false, 3.0f);
        sim_rb_add_pt(h,  r, ht * 0.5,  0.0, false, 3.0f);
        sim_rb_add_pt(h, -r, ht * 0.5,  0.0, false, 3.0f);
        sim_rb_add_pt(h, 0.0, ht * 0.5,  r, false, 3.0f);
        sim_rb_add_pt(h, 0.0, ht * 0.5, -r, false, 3.0f);
        h->max_rad = fmax(r, ht * 0.5);
        return;
    }
    double y_shift = sim_vessel_active_bottom_y(v);
    double m_sum = 0.0, my_sum = 0.0;
    double top_y = 1.5;
    double r_bot = 0.65, r_mid = 0.85, r_top = 0.55;
    bool has_legs = false;

    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage) continue;
        int sym = (p->symmetry > 0) ? p->symmetry : 1;
        double part_m = p->dry_mass_kg * (double)sym;
        if (p->fuel_cap_kg > 1.0 && p->stage_idx >= 0 && p->stage_idx < SIM_MAX_STAGES &&
            v->bp.stage_fuel_cap_kg[p->stage_idx] > 1.0) {
            double ffrac = v->stage_fuel_kg[p->stage_idx] / v->bp.stage_fuel_cap_kg[p->stage_idx];
            part_m += p->fuel_cap_kg * (double)sym * sim_clampf((float)ffrac, 0.0f, 1.0f);
        }
        double y0 = (double)p->y_bottom_m - y_shift;
        double y1 = y0 + (double)p->height_m;
        double ym = 0.5 * (y0 + y1);
        m_sum  += part_m;
        my_sum += part_m * ym;
        if (y1 > top_y) top_y = y1;
        double er = (double)fmaxf(p->radius_m, p->top_radius_m);
        if (y0 < 1.2 && p->radial_offset_m < 0.1f && er > r_bot) r_bot = er;
        if (p->radial_offset_m < 0.1f && er > r_mid) r_mid = er;
        if (y1 >= top_y - 0.5 && er > r_top) r_top = er;
        if (p->type == SIM_PART_LANDING_LEG) has_legs = true;
    }

    h->mass_kg  = fmax(m_sum, 50.0);
    h->active_h = fmax(top_y, 1.5);
    h->com_y    = (m_sum > 1.0) ? (my_sum / m_sum) : (h->active_h * 0.42);
    if (h->com_y < 0.35) h->com_y = 0.35;
    if (h->com_y > h->active_h - 0.35) h->com_y = h->active_h * 0.5;

    double ix = 0.0, iy = 0.0;
    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage) continue;
        int sym = (p->symmetry > 0) ? p->symmetry : 1;
        double part_m = p->dry_mass_kg * (double)sym;
        if (p->fuel_cap_kg > 1.0 && p->stage_idx >= 0 && p->stage_idx < SIM_MAX_STAGES &&
            v->bp.stage_fuel_cap_kg[p->stage_idx] > 1.0) {
            double ffrac = v->stage_fuel_kg[p->stage_idx] / v->bp.stage_fuel_cap_kg[p->stage_idx];
            part_m += p->fuel_cap_kg * (double)sym * sim_clampf((float)ffrac, 0.0f, 1.0f);
        }
        double y0 = (double)p->y_bottom_m - y_shift;
        double ph = fmax((double)p->height_m, 0.4);
        double pr = fmax((double)fmaxf(p->radius_m, p->top_radius_m), 0.3);
        double ro = (double)p->radial_offset_m;
        double dy = (y0 + 0.5 * ph) - h->com_y;
        iy += part_m * (0.5 * pr * pr + ro * ro);
        ix += part_m * ((ph * ph) / 12.0 + 0.25 * pr * pr + dy * dy + 0.5 * ro * ro);
    }
    double min_ix = h->mass_kg * 0.65;
    double min_iy = h->mass_kg * 0.35;
    if (ix < min_ix) ix = min_ix;
    if (iy < min_iy) iy = min_iy;
    h->inv_ix = 1.0 / ix;
    h->inv_iy = 1.0 / iy;
    h->inv_iz = 1.0 / ix;

    /* 1. Deployed Landing Leg Footpads (EXACT 1:1 shared kinematics with sim_craft_add_landing_leg!) */
    if (has_legs && v->gear_deploy > 0.10) {
        for (int i = 0; i < v->bp.part_count; ++i) {
            const SimPartSpec *p = &v->bp.parts[i];
            if (p->stage_idx < v->current_stage || p->type != SIM_PART_LANDING_LEG) continue;
            int sym = (p->symmetry > 0) ? p->symmetry : 1;
            float y0 = p->y_bottom_m - (float)y_shift;
            for (int s = 0; s < sym && h->count < 10U; ++s) {
                double ang = 2.0 * SIM_PI * (double)s / (double)sym;
                float dx = (float)cos(ang), dz = (float)sin(ang);
                float cx = p->radial_offset_m * dx;
                float cz = p->radial_offset_m * dz;
                float foot[3], pad_y = 0.0f;
                sim_landing_leg_kinematics(cx, y0, cz, dx, dz, p->radius_m, p->height_m,
                                           (float)v->gear_deploy, NULL, NULL, foot, &pad_y);
                sim_rb_add_pt(h, (double)foot[0], (double)pad_y, (double)foot[2], true, 1.65f);
            }
        }
    }

    /* 2. Bottom Base Ring (4 points around engine/heatshield perimeter) */
    double rb = fmax(r_bot, 0.65);
    sim_rb_add_pt(h,  rb, 0.0,  0.0, false, 1.10f);
    sim_rb_add_pt(h, -rb, 0.0,  0.0, false, 1.10f);
    sim_rb_add_pt(h, 0.0, 0.0,   rb, false, 1.10f);
    sim_rb_add_pt(h, 0.0, 0.0,  -rb, false, 1.10f);

    /* 3. Radial Boosters (base & nose of side boosters) */
    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage || p->type != SIM_PART_BOOSTER || p->radial_offset_m < 0.2f) continue;
        int sym = (p->symmetry > 0) ? p->symmetry : 1;
        double y0 = (double)p->y_bottom_m - y_shift;
        double y1 = y0 + (double)p->height_m;
        double rr = (double)(p->radial_offset_m + p->radius_m * 0.85f);
        for (int s = 0; s < sym && h->count + 2U <= SIM_RB_MAX_CONTACTS - 9U; ++s) {
            double ang = 2.0 * SIM_PI * (double)s / (double)sym;
            double bx = rr * cos(ang), bz = rr * sin(ang);
            sim_rb_add_pt(h, bx, y0, bz, false, 1.00f);
            sim_rb_add_pt(h, bx, y1, bz, false, 0.92f);
        }
    }

    /* 4. Mid-Fuselage Ring (4 points), Upper Shoulder Ring (4 points) & Nose Apex */
    double y_mid = h->active_h * 0.50;
    double y_shl = h->active_h * 0.86;
    double rm = fmax(r_mid, 0.65);
    double rt = fmax(r_top, 0.45);
    sim_rb_add_pt(h,  rm, y_mid,  0.0, false, 0.95f);
    sim_rb_add_pt(h, -rm, y_mid,  0.0, false, 0.95f);
    sim_rb_add_pt(h, 0.0, y_mid,   rm, false, 0.95f);
    sim_rb_add_pt(h, 0.0, y_mid,  -rm, false, 0.95f);

    if (h->active_h > 3.0) {
        sim_rb_add_pt(h,  rt, y_shl,  0.0, false, 0.92f);
        sim_rb_add_pt(h, -rt, y_shl,  0.0, false, 0.92f);
        sim_rb_add_pt(h, 0.0, y_shl,   rt, false, 0.92f);
        sim_rb_add_pt(h, 0.0, y_shl,  -rt, false, 0.92f);
    }
    sim_rb_add_pt(h, 0.0, h->active_h, 0.0, false, 0.90f);

    double mr = 1.0;
    for (uint32_t k = 0; k < h->count; ++k) {
        Vec3d d = vec3d_sub(h->pts[k].local_pt, vec3d_make(0.0, h->com_y, 0.0));
        double dl = vec3d_len(d);
        if (dl > mr) mr = dl;
    }
    h->max_rad = mr;
}

static inline Vec3d sim_rb_apply_inv_inertia_world(Quatd att, const SimRbHull *h, Vec3d v_world) {
    Vec3d v_loc = quatd_rotate_vec3(sim_quatd_conj(att), v_world);
    Vec3d r_loc = vec3d_make(v_loc.x * h->inv_ix, v_loc.y * h->inv_iy, v_loc.z * h->inv_iz);
    return quatd_rotate_vec3(att, r_loc);
}

static inline Vec3d sim_rb_terrain_normal_world(int32_t body_id, const SimCelestialBody *b,
                                                Vec3d u_loc, double h_center) {
    if (body_id == SIM_BODY_EARTH) {
        double cl = cos(SIM_EARTH_PAD_LAT_RAD);
        Vec3d pad_dir = vec3d_make(cl * sin(SIM_EARTH_PAD_LON_RAD),
                                   sin(SIM_EARTH_PAD_LAT_RAD),
                                   cl * cos(SIM_EARTH_PAD_LON_RAD));
        if (vec3d_len(vec3d_sub(u_loc, pad_dir)) * b->radius_m < 140.0) {
            return quatd_rotate_vec3(b->rot_quat, u_loc);
        }
    }

    Vec3d pole = vec3d_make(0.0, 1.0, 0.0);
    Vec3d t1 = vec3d_cross(pole, u_loc);
    t1 = (vec3d_len(t1) > 1.0e-4) ? vec3d_norm(t1) : vec3d_make(1.0, 0.0, 0.0);
    Vec3d t2 = vec3d_norm(vec3d_cross(u_loc, t1));

    const double eps_m = 1.8;
    double eps_rad = eps_m / fmax(b->radius_m, 100.0);
    Vec3d u1 = vec3d_norm(vec3d_add(u_loc, vec3d_scale(t1, eps_rad)));
    Vec3d u2 = vec3d_norm(vec3d_add(u_loc, vec3d_scale(t2, eps_rad)));
    double h1 = sim_terrain_height_dir_m(body_id, b->surface_type, b->radius_m, u1);
    double h2 = sim_terrain_height_dir_m(body_id, b->surface_type, b->radius_m, u2);
    double dh1 = (h1 - h_center) / eps_m;
    double dh2 = (h2 - h_center) / eps_m;
    if (dh1 >  2.5) dh1 =  2.5;
    if (dh1 < -2.5) dh1 = -2.5;
    if (dh2 >  2.5) dh2 =  2.5;
    if (dh2 < -2.5) dh2 = -2.5;

    Vec3d n_loc = vec3d_norm(vec3d_sub(u_loc, vec3d_add(vec3d_scale(t1, dh1), vec3d_scale(t2, dh2))));
    return quatd_rotate_vec3(b->rot_quat, n_loc);
}

static inline double sim_rb_surface_friction(SimSurfaceType surf, bool is_leg) {
    double base = 0.68;
    switch (surf) {
    case SIM_SURF_ICE_EUROPA:     base = 0.22; break;
    case SIM_SURF_ROCKY_CRATERED: base = 0.72; break;
    case SIM_SURF_EARTH_LIKE:     base = 0.76; break;
    case SIM_SURF_MARS_LIKE:      base = 0.68; break;
    case SIM_SURF_VOLCANIC_IO:    base = 0.64; break;
    default:                      base = 0.65; break;
    }
    return is_leg ? fmin(base * 1.25, 0.96) : base;
}

static inline bool sim_body_is_solid(SimSurfaceType surf) {
    return (surf != SIM_SURF_STAR &&
            surf != SIM_SURF_GAS_JUPITER &&
            surf != SIM_SURF_GAS_SATURN &&
            surf != SIM_SURF_ICE_URANUS &&
            surf != SIM_SURF_ICE_NEPTUNE);
}

static inline void sim_vessel_step(SimVessel *v, SimSolarSystem *sys, double dt_real_s,
                                   double pitch_in, double yaw_in, double roll_in) {
    const SimCelestialBody *b = &sys->bodies[v->soi_body];

    /* Enforce safe physics warp: 10000x on pad, 10x in atmo, up to 5x (2x/5x) WITH engines burning! */
    bool in_atmo = (v->state == SIM_FLIGHT_FLYING && v->altitude_m < b->atmo_height_m);
    bool thrusting = (v->stage_ignited && !v->engine_shutdown && v->throttle > 1.0e-3 &&
                      v->stage_fuel_kg[v->current_stage] > 1.0e-3);
    if (v->state == SIM_FLIGHT_LANDED && !thrusting && sys->warp_index > SIM_WARP_IDX_10KX) {
        sys->warp_index = SIM_WARP_IDX_10KX; /* Up to 10000x on launchpad for launch windows */
    }
    if (in_atmo && sys->warp_index > SIM_WARP_IDX_10X) {
        sys->warp_index = SIM_WARP_IDX_10X; /* Max 10x while gliding inside atmosphere */
    }
    if (thrusting && sys->warp_index > SIM_WARP_IDX_5X) {
        sys->warp_index = SIM_WARP_IDX_5X; /* Allow 1x / 2x / 5x physics warp during active burn! */
    }

    if (sys->paused) {
        sim_vessel_refresh_telemetry(v, sys);
        return;
    }

    double warp = SIM_WARP_TABLE[sys->warp_index];
    double dt_sim = dt_real_s * warp;

    /* Smoothly animate landing legs & foldable solar arrays (both on pad & in flight) */
    {
        double tgt_g = v->gear_deployed ? 1.0 : 0.0;
        if (fabs(v->gear_deploy - tgt_g) > 1e-4) {
            double step_g = 1.15 * dt_real_s;
            if (v->gear_deploy < tgt_g) v->gear_deploy = fmin(tgt_g, v->gear_deploy + step_g);
            else                        v->gear_deploy = fmax(tgt_g, v->gear_deploy - step_g);
            v->mesh_dirty = true;
        }
        double tgt_s = v->solar_deployed ? 1.0 : 0.0;
        if (fabs(v->solar_deploy - tgt_s) > 1e-4) {
            double step_s = 0.72 * dt_real_s;
            if (v->solar_deploy < tgt_s) v->solar_deploy = fmin(tgt_s, v->solar_deploy + step_s);
            else                         v->solar_deploy = fmax(tgt_s, v->solar_deploy - step_s);
            v->mesh_dirty = true;
        }
    }

    /* 0. 6-Wheel Planetary Rover Driving, Slope-Conforming Suspension & Low-G Crater Jumps */
    if (v->is_rover) {
        if (v->state == SIM_FLIGHT_CRASHED) {
            sim_vessel_refresh_telemetry(v, sys);
            return;
        }
        v->met_s += dt_sim;
        v->on_rails = false;
        v->reentry_heat = 0.0;
        v->thermal_load = 0.0;

        double dt_r = fmin(dt_sim, 0.05);
        int sub = (dt_r > 0.02) ? 2 : 1;
        double h_dt = dt_r / (double)sub;

        double drive_in = (pitch_in > 1.0) ? 1.0 : ((pitch_in < -1.0) ? -1.0 : pitch_in);
        double steer_in = (yaw_in   > 1.0) ? 1.0 : ((yaw_in   < -1.0) ? -1.0 : yaw_in);
        bool   brake_on = v->rover_brake;
        bool   turbo_on = v->rover_turbo;

        double target_steer = steer_in * 0.48;
        v->rover_steer_rad += (target_steer - v->rover_steer_rad) * fmin(1.0, dt_real_s * 7.5);

        Vec3d omega = sim_vessel_body_omega(b);
        Quatd inv_bq = sim_quatd_conj(b->rot_quat);
        double inv_R = 1.0 / b->radius_m;

        for (int s_i = 0; s_i < sub; ++s_i) {
            double r_len = vec3d_len(v->rel_pos_m);
            if (r_len < 100.0) break;
            Vec3d up_w = vec3d_scale(v->rel_pos_m, 1.0 / r_len);
            Vec3d u_loc = quatd_rotate_vec3(inv_bq, up_w);

            Vec3d r_fwd_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, 0.0, 1.0));
            Vec3d fwd_h = vec3d_sub(r_fwd_w, vec3d_scale(up_w, vec3d_dot(r_fwd_w, up_w)));
            if (vec3d_len(fwd_h) < 1.0e-4) {
                Vec3d east_t, north_t, up_t;
                sim_vessel_enu_basis(v, sys, &east_t, &north_t, &up_t);
                fwd_h = north_t;
            } else {
                fwd_h = vec3d_norm(fwd_h);
            }
            Vec3d left_h   = vec3d_norm(vec3d_cross(up_w, fwd_h));
            Vec3d fwd_loc  = quatd_rotate_vec3(inv_bq, fwd_h);
            Vec3d left_loc = quatd_rotate_vec3(inv_bq, left_h);

            const double foot_m = 1.6;
            double h_c = sim_terrain_height_dir_m(v->soi_body, b->surface_type, b->radius_m, u_loc);
            double h_f = sim_terrain_height_dir_m(v->soi_body, b->surface_type, b->radius_m,
                                                  vec3d_norm(vec3d_add(u_loc, vec3d_scale(fwd_loc,  foot_m * inv_R))));
            double h_l = sim_terrain_height_dir_m(v->soi_body, b->surface_type, b->radius_m,
                                                  vec3d_norm(vec3d_add(u_loc, vec3d_scale(left_loc, foot_m * inv_R))));

            double dh_f = (h_f - h_c) / foot_m;
            double dh_l = (h_l - h_c) / foot_m;
            if (dh_f >  1.4) dh_f =  1.4;
            if (dh_f < -1.4) dh_f = -1.4;
            if (dh_l >  1.4) dh_l =  1.4;
            if (dh_l < -1.4) dh_l = -1.4;

            Vec3d surf_n     = vec3d_norm(vec3d_sub(up_w, vec3d_add(vec3d_scale(fwd_h, dh_f), vec3d_scale(left_h, dh_l))));
            Vec3d slope_fwd  = vec3d_norm(vec3d_sub(fwd_h, vec3d_scale(surf_n, vec3d_dot(fwd_h, surf_n))));
            Vec3d slope_left = vec3d_norm(vec3d_cross(surf_n, slope_fwd));

            double r_surf = b->radius_m + h_c;
            double agl    = r_len - r_surf;

            Vec3d v_rot  = vec3d_cross(omega, v->rel_pos_m);
            Vec3d v_surf = vec3d_sub(v->rel_vel_mps, v_rot);
            double v_up  = vec3d_dot(v_surf, up_w);
            double g_loc = b->mu_m3s2 / (r_len * r_len);
            double grip_k = (b->surface_type == SIM_SURF_ICE_EUROPA) ? 0.35 : 1.0;

            bool was_grounded = v->rover_grounded;
            bool on_ground = (agl <= 0.28 && v_up <= 2.4);
            if (!was_grounded && agl <= 0.14 && v_up <= 0.6) on_ground = true;

            if (on_ground) {
                v->rover_grounded = true;
                v->ground_contact_count = 6;
                v->state = SIM_FLIGHT_FLYING;

                if (!was_grounded && -v_up > 1.8) {
                    v->cam_shake = fmin(0.45, (-v_up - 1.5) * 0.08);
                }

                double v_fwd = vec3d_dot(v_surf, slope_fwd);
                double v_lat = vec3d_dot(v_surf, slope_left);

                double max_fwd = (v->rover_variant == 3U) ? (turbo_on ? 22.0 : 13.5) : (turbo_on ? 26.0 : 16.0);
                double max_rev = -8.0;
                double accel   = (turbo_on ? 10.5 : 6.2) * (0.55 + 0.45 * grip_k);

                double motor_a = 0.0;
                if (brake_on) {
                    double dec = (13.0 * (0.45 + 0.55 * grip_k)) * h_dt;
                    if (fabs(v_fwd) <= dec) v_fwd = 0.0;
                    else v_fwd -= (v_fwd > 0.0 ? dec : -dec);
                } else if (drive_in > 0.02) {
                    if (v_fwd < 0.0) motor_a = 11.5 * (0.5 + 0.5 * grip_k);
                    else if (v_fwd < max_fwd) motor_a = accel * drive_in * (1.0 - 0.50 * (v_fwd / max_fwd));
                } else if (drive_in < -0.02) {
                    if (v_fwd > 0.0) motor_a = -11.5 * (0.5 + 0.5 * grip_k);
                    else if (v_fwd > max_rev) motor_a = accel * 0.85 * drive_in;
                }

                double g_slope   = -g_loc * vec3d_dot(up_w, slope_fwd);
                double roll_drag = (fabs(drive_in) < 0.02) ? (v_fwd * (0.55 * grip_k + 0.08)) : (v_fwd * 0.07);
                v_fwd += (motor_a + g_slope - roll_drag) * h_dt;

                double lat_damp = (brake_on ? 4.2 : 7.5) * grip_k;
                v_lat *= exp(-lat_damp * h_dt);

                double yaw_rate = 0.0;
                if (fabs(v_fwd) > 0.35) {
                    double eff_v = (v_fwd > 0.0) ? fmin(v_fwd, 14.5) : fmax(v_fwd, -8.0);
                    yaw_rate = (eff_v / ((v->rover_variant == 3U) ? 2.15 : 3.2)) * tan(v->rover_steer_rad);
                } else if (fabs(steer_in) > 0.05 && !brake_on) {
                    yaw_rate = steer_in * 0.90;
                }

                if (fabs(yaw_rate) > 1.0e-5) {
                    Quatd q_turn = quatd_from_axis_angle(surf_n, yaw_rate * h_dt);
                    slope_fwd  = vec3d_norm(quatd_rotate_vec3(q_turn, slope_fwd));
                    slope_left = vec3d_norm(vec3d_cross(surf_n, slope_fwd));
                }

                Vec3d new_v_surf = vec3d_add(vec3d_scale(slope_fwd, v_fwd),
                                             vec3d_scale(slope_left, v_lat));
                Vec3d cand_next = vec3d_add(v->rel_pos_m, vec3d_scale(new_v_surf, h_dt));
                double next_r = vec3d_len(cand_next);
                double next_h = sim_terrain_height_dir_m(v->soi_body, b->surface_type, b->radius_m,
                                                         quatd_rotate_vec3(inv_bq, vec3d_norm(cand_next)));
                double crest_drop = (next_r - (b->radius_m + next_h)) - agl;
                if (fabs(v_fwd) > 8.5 && crest_drop > (0.5 * g_loc * h_dt * h_dt + 0.08)) {
                    v->rover_grounded = false;
                    v->ground_contact_count = 0;
                    v->rel_vel_mps = vec3d_add(v_rot, new_v_surf);
                    v->rel_pos_m   = vec3d_add(v->rel_pos_m, vec3d_scale(v->rel_vel_mps, h_dt));
                } else {
                    v->rel_vel_mps = vec3d_add(v_rot, new_v_surf);
                    Vec3d p_next   = vec3d_add(v->rel_pos_m, vec3d_scale(v->rel_vel_mps, h_dt));
                    Vec3d p_up     = vec3d_norm(p_next);
                    double p_h     = sim_terrain_height_dir_m(v->soi_body, b->surface_type, b->radius_m,
                                                              quatd_rotate_vec3(inv_bq, p_up));
                    v->rel_pos_m   = vec3d_scale(p_up, b->radius_m + p_h + 0.01);
                }

                Quatd target_att = sim_quatd_from_basis(slope_left, surf_n, slope_fwd);
                double dot_q = v->att.w*target_att.w + v->att.x*target_att.x +
                               v->att.y*target_att.y + v->att.z*target_att.z;
                if (dot_q < 0.0) {
                    target_att.w = -target_att.w; target_att.x = -target_att.x;
                    target_att.y = -target_att.y; target_att.z = -target_att.z;
                }
                double a_slew = fmin(1.0, h_dt * 11.0);
                v->att = quatd_norm((Quatd){
                    v->att.w + (target_att.w - v->att.w) * a_slew,
                    v->att.x + (target_att.x - v->att.x) * a_slew,
                    v->att.y + (target_att.y - v->att.y) * a_slew,
                    v->att.z + (target_att.z - v->att.z) * a_slew
                });

                double w_rad_eff = (v->rover_variant == 3U) ? 0.41 : ((v->rover_variant == 1U) ? 0.46 : ((v->rover_variant == 2U) ? 0.45 : 0.44));
                double v_left  = v_fwd - yaw_rate * 1.08;
                double v_right = v_fwd + yaw_rate * 1.08;
                v->rover_speed_mps     = v_fwd;
                v->rover_slope_deg     = asin(sim_clampf((float)vec3d_dot(slope_fwd, up_w), -1.0f, 1.0f)) / SIM_DEG2RAD;
                v->rover_wheel_spin_l += (v_left  / w_rad_eff) * h_dt;
                v->rover_wheel_spin_r += (v_right / w_rad_eff) * h_dt;
                v->rover_wheel_phase   = 0.5 * (v->rover_wheel_spin_l + v->rover_wheel_spin_r);

                /* Independent 6-Wheel Rocker-Bogie Terrain Articulation:
                 * Samples true 3D crater/hill elevation directly beneath all 6 wheel footprints! */
                static const double wx_tab[2] = {  1.08, -1.08 }; /* 0=Left (+X), 1=Right (-X) */
                static const double wz_tab[3] = {  1.15,  0.00, -1.15 }; /* Front, Mid, Rear */
                double susp_slew = fmin(1.0, h_dt * 16.0);
                double max_ds = 0.0;
                for (int si = 0; si < 2; ++si) {
                    for (int ai = 0; ai < 3; ++ai) {
                        int wi = si * 3 + ai;
                        Vec3d w_loc = vec3d_make(wx_tab[si], 0.0, wz_tab[ai]);
                        Vec3d w_rel = vec3d_add(v->rel_pos_m, quatd_rotate_vec3(v->att, w_loc));
                        double wr = vec3d_len(w_rel);
                        if (wr > 100.0) {
                            Vec3d wu_loc = quatd_rotate_vec3(inv_bq, vec3d_scale(w_rel, 1.0 / wr));
                            double wh = sim_terrain_height_dir_m(v->soi_body, b->surface_type, b->radius_m, wu_loc);
                            float tgt = sim_clampf((float)((b->radius_m + wh) - wr), -0.22f, 0.24f);
                            float prev = v->rover_wheel_susp[wi];
                            v->rover_wheel_susp[wi] = prev + (tgt - prev) * (float)susp_slew;
                            double ds = fabs((double)(v->rover_wheel_susp[wi] - prev));
                            if (ds > max_ds) max_ds = ds;
                        }
                    }
                }
                if (fabs(v_fwd) > 0.02 || fabs(yaw_rate) > 0.01 || fabs(steer_in) > 0.02 || max_ds > 0.002) {
                    v->mesh_dirty = true;
                }
                v->cam_shake *= exp(-8.0 * h_dt);
                if (fabs(v_fwd) > 4.5) v->cam_shake = fmax(v->cam_shake, fmin(0.08, (fabs(v_fwd) - 4.5) * 0.004));
            } else {
                v->rover_grounded = false;
                v->ground_contact_count = 0;
                Vec3d g_vec = vec3d_scale(up_w, -g_loc);
                v->rel_vel_mps = vec3d_add(v->rel_vel_mps, vec3d_scale(g_vec, h_dt));
                v->rel_pos_m   = vec3d_add(v->rel_pos_m, vec3d_scale(v->rel_vel_mps, h_dt));

                Vec3d cur_f = vec3d_sub(r_fwd_w, vec3d_scale(up_w, vec3d_dot(r_fwd_w, up_w)));
                cur_f = (vec3d_len(cur_f) > 1e-4) ? vec3d_norm(cur_f) : fwd_h;
                Vec3d cur_l = vec3d_norm(vec3d_cross(up_w, cur_f));
                Quatd lvl_q = sim_quatd_from_basis(cur_l, up_w, cur_f);
                double dot_q = v->att.w*lvl_q.w + v->att.x*lvl_q.x + v->att.y*lvl_q.y + v->att.z*lvl_q.z;
                if (dot_q < 0.0) { lvl_q.w=-lvl_q.w; lvl_q.x=-lvl_q.x; lvl_q.y=-lvl_q.y; lvl_q.z=-lvl_q.z; }
                double air_slew = fmin(1.0, h_dt * 2.5);
                v->att = quatd_norm((Quatd){
                    v->att.w + (lvl_q.w - v->att.w) * air_slew,
                    v->att.x + (lvl_q.x - v->att.x) * air_slew,
                    v->att.y + (lvl_q.y - v->att.y) * air_slew,
                    v->att.z + (lvl_q.z - v->att.z) * air_slew
                });
                double w_rad_eff = (v->rover_variant == 3U) ? 0.41 : ((v->rover_variant == 1U) ? 0.46 : ((v->rover_variant == 2U) ? 0.45 : 0.44));
                v->rover_speed_mps     = vec3d_dot(v_surf, fwd_h);
                v->rover_wheel_spin_l += (v->rover_speed_mps / w_rad_eff) * h_dt * 0.45;
                v->rover_wheel_spin_r += (v->rover_speed_mps / w_rad_eff) * h_dt * 0.45;
                v->rover_wheel_phase   = 0.5 * (v->rover_wheel_spin_l + v->rover_wheel_spin_r);
                /* Full off-road suspension droop (-0.20 m) while airborne over crater lip! */
                float droop_slew = (float)fmin(1.0, h_dt * 7.5);
                for (int wi = 0; wi < 6; ++wi) {
                    v->rover_wheel_susp[wi] += (-0.20f - v->rover_wheel_susp[wi]) * droop_slew;
                }
                v->mesh_dirty = true;
            }
        }

        Vec3d fn_loc = vec3d_norm(quatd_rotate_vec3(inv_bq, v->rel_pos_m));
        v->pad_lat_rad = asin(sim_clampf((float)fn_loc.y, -1.0f, 1.0f));
        v->pad_lon_rad = atan2(fn_loc.x, fn_loc.z);
        sim_vessel_refresh_telemetry(v, sys);
        return;
    }

    /* 1. Launchpad Hold-Down Clamps OR Naturally Sleeping Rigid Body on Any Planet/Crater */
    if (v->state == SIM_FLIGHT_LANDED) {
        v->reentry_heat = 0.0;
        v->thermal_load = 0.0;
        v->cam_shake = (thrusting && v->altitude_m < 250.0) ? (0.16 * v->throttle) : 0.0;
        Vec3d omega = sim_vessel_body_omega(b);

        if (v->on_launchpad) {
            /* Held upright by launchpad clamps ONLY until first liftoff */
            double cl = cos(v->pad_lat_rad);
            Vec3d n_local = vec3d_make(cl * sin(v->pad_lon_rad), sin(v->pad_lat_rad), cl * cos(v->pad_lon_rad));
            double terr_h = sim_terrain_height_dir_m(v->soi_body, b->surface_type, b->radius_m, n_local);
            v->ground_height_m = terr_h;
            double r_surf = b->radius_m + terr_h;
            Vec3d up_w = quatd_rotate_vec3(b->rot_quat, n_local);
            v->rel_pos_m = vec3d_scale(up_w, r_surf + 0.04);
            v->rel_vel_mps = vec3d_cross(omega, v->rel_pos_m);
            Vec3d east, north, up;
            sim_vessel_enu_basis(v, sys, &east, &north, &up);
            v->att = sim_quatd_from_basis(north, up, east);
            v->ang_vel_rad = vec3d_make(0.0, 0.0, 0.0);
            v->chute_wind_w = sim_sample_wind_world(sys, v->soi_body, v->rel_pos_m, 0.0, sys->sim_time_s);
            sim_vessel_refresh_telemetry(v, sys);

            if (thrusting) {
                v->engine_heat = fmin(1.0, v->engine_heat + 0.95 * v->throttle * dt_real_s);
            } else {
                v->engine_heat = fmax(0.0, v->engine_heat - 0.25 * dt_real_s);
            }

            double weight = v->current_mass_kg * (b->mu_m3s2 / (r_surf * r_surf));
            if (v->current_thrust_n > weight * 1.01) {
                v->state = SIM_FLIGHT_FLYING;
                v->on_launchpad = false;
                v->rest_timer_s = 0.0;
                v->rel_pos_m = vec3d_add(v->rel_pos_m, vec3d_scale(up_w, 0.35));
                fprintf(stdout, "[FLIGHT] LIFTOFF! %s clearing launch clamps!\n", v->bp.name);
            }
            return;
        }

        /* Natural Physics Sleep: preserves EXACT real resting tilt/pose on crater or slope (NO upright snap!) */
        bool legs_moving = (fabs(v->gear_deploy - (v->gear_deployed ? 1.0 : 0.0)) > 1e-3);
        bool ctrl_wake   = (fabs(pitch_in) > 0.04 || fabs(yaw_in) > 0.04 || fabs(roll_in) > 0.04);
        if (thrusting || ctrl_wake || legs_moving) {
            v->state = SIM_FLIGHT_FLYING;
            v->rest_timer_s = 0.0;
            v->ground_contact_count = 1;
        } else {
            if (vec3d_len(v->rest_pos_local) > 100.0) {
                v->rel_pos_m = quatd_rotate_vec3(b->rot_quat, v->rest_pos_local);
                v->att       = quatd_norm(quatd_mul(b->rot_quat, v->rest_att_local));
            }
            v->rel_vel_mps = vec3d_cross(omega, v->rel_pos_m);
            v->ang_vel_rad = vec3d_make(0.0, 0.0, 0.0);
            v->engine_heat = fmax(0.0, v->engine_heat - 0.25 * dt_real_s);
            v->chute_wind_w = sim_sample_wind_world(sys, v->soi_body, v->rel_pos_m, 0.0, sys->sim_time_s);
            if (v->is_chute_debris && v->chute_state == SIM_CHUTE_COLLAPSING && v->chute_collapse < 1.0) {
                double prev_c = v->chute_collapse;
                v->chute_collapse = fmin(1.0, v->chute_collapse + 0.28 * dt_real_s);
                if ((int)(v->chute_collapse * 6.0) != (int)(prev_c * 6.0) || v->chute_collapse >= 1.0) {
                    v->mesh_dirty = true;
                }
            }
            if (!v->is_chute_debris && v->chute_state == SIM_CHUTE_COLLAPSING && v->chute_deploy > 0.01) {
                /* Smooth gravity-driven rag fall onto ground, then calmly settles to complete rest! */
                if (v->chute_collapse < 1.0) {
                    double w_spd = vec3d_len(v->chute_wind_w);
                    Vec3d up_w = vec3d_norm(v->rel_pos_m);
                    Vec3d w_horiz = vec3d_sub(v->chute_wind_w, vec3d_scale(up_w, vec3d_dot(v->chute_wind_w, up_w)));
                    double wh_l = vec3d_len(w_horiz);
                    Vec3d w_dir = (wh_l > 0.25) ? vec3d_scale(w_horiz, 1.0 / wh_l)
                                                : vec3d_norm(vec3d_cross(vec3d_make(0.0, 1.0, 0.0), up_w));
                    v->chute_collapse = fmin(1.0, v->chute_collapse + 0.19 * dt_real_s);
                    double alive = 1.0 - v->chute_collapse;
                    Vec3d tgt_dir = vec3d_norm(vec3d_add(vec3d_scale(w_dir, 0.92), vec3d_scale(up_w, 0.45 * alive)));
                    if (vec3d_len(v->chute_dir_w) < 0.5) v->chute_dir_w = up_w;
                    double slew = fmin(1.0, 1.45 * dt_real_s);
                    v->chute_dir_w = vec3d_norm(vec3d_add(vec3d_scale(v->chute_dir_w, 1.0 - slew), vec3d_scale(tgt_dir, slew)));
                    v->chute_flutter_phase += (1.2 + 0.25 * w_spd) * alive * dt_real_s;
                    v->chute_load_n = 0.0;
                    v->chute_stress = 0.0;
                    v->mesh_dirty = true;
                }
            }
            sim_vessel_refresh_telemetry(v, sys);
            return;
        }
    }

    if (v->state == SIM_FLIGHT_CRASHED) {
        v->reentry_heat = 0.0;
        v->heat_scorch = 0.0;
        v->thermal_load = 0.0;
        v->cam_shake = 0.0;
        sim_vessel_refresh_telemetry(v, sys);
        return;
    }

    v->met_s += dt_sim;

    /* Smooth thermal inertia for incandescent glowing engine nozzle bell */
    if (thrusting) {
        v->engine_heat += (0.85 * v->throttle) * dt_real_s;
        if (v->engine_heat > 1.0) v->engine_heat = 1.0;
    } else {
        v->engine_heat -= 0.22 * dt_real_s;
        if (v->engine_heat < 0.0) v->engine_heat = 0.0;
    }

    /* Stage 5.0.3: Realistic Atmospheric Reentry Heating (zero plasma on normal ascent!) */
    {
        double rho_h = v->atmo_density;
        double spd   = v->surf_speed_mps;
        bool in_plasma_zone = (rho_h > 1.0e-7 && v->altitude_m < 65000.0);
        bool reentry_entry  = (v->vert_speed_mps < -150.0 && spd > 1350.0);
        bool hypersonic_low = (spd > 3200.0);
        double target_rh = 0.0;

        double hm = (v->heat_mult > 0.1) ? v->heat_mult : 1.0;
        if (in_plasma_zone && (reentry_entry || hypersonic_low)) {
            double v_kms = spd * 1.0e-3;
            double flux = sqrt(rho_h) * v_kms * v_kms * v_kms * hm;
            /* Calibrated so LEO reentry (5-7 km/s at 35-55 km) glows vividly without triggering on climb */
            target_rh = (flux > 0.28) ? ((flux - 0.28) / 3.20) : 0.0;
            if (target_rh > 1.0) target_rh = 1.0;
        }

        double rate = (target_rh > v->reentry_heat) ? 2.4 : 3.2;
        v->reentry_heat += (target_rh - v->reentry_heat) * fmin(1.0, rate * dt_real_s);
        if (v->reentry_heat < 0.005 || spd < 5.0) {
            v->reentry_heat = 0.0;
        }

        if (v->reentry_heat > 0.08) {
            v->heat_scorch += v->reentry_heat * 0.045 * dt_real_s;
            if (v->heat_scorch > 1.0) v->heat_scorch = 1.0;
        }

        /* Thermal stress buildup -> catastrophic atmospheric burn-up (heat shields protect capsule!) */
        bool has_shield = sim_vessel_has_heat_shield(v);
        bool has_tps_capsule = (v->current_stage + 1 >= v->bp.stage_count);
        double heat_thresh = has_shield ? 0.98 : (has_tps_capsule ? 0.94 : 0.82);
        if (v->reentry_heat > heat_thresh && v->altitude_m < 38000.0 && spd > 2800.0) {
            double excess = (v->reentry_heat - heat_thresh) / fmax(1.0 - heat_thresh, 0.05);
            double burn_rate = (has_shield ? 0.035 : (has_tps_capsule ? 0.14 : 0.42)) * (0.5 + excess);
            v->thermal_load += burn_rate * dt_sim;
        } else {
            v->thermal_load -= 0.12 * dt_real_s;
            if (v->thermal_load < 0.0) v->thermal_load = 0.0;
        }

        if (v->thermal_load >= 1.0) {
            v->state = SIM_FLIGHT_CRASHED;
            v->thermal_exploded = true;
            v->last_impact_mps = 140.0;
            v->throttle = 0.0;
            v->reentry_heat = 0.0;
            v->heat_scorch = 0.0;
            fprintf(stdout, "[OVERHEAT] %s disintegrated from atmospheric thermal overload!\n",
                    (v->bp.name && v->bp.name[0]) ? v->bp.name : "Debris");
            sim_vessel_refresh_telemetry(v, sys);
            return;
        }

        double q_shake = (v->dyn_pressure_pa > 22000.0)
                             ? fmin((v->dyn_pressure_pa - 22000.0) / 55000.0, 0.48)
                             : 0.0;
        double eng_shake = (thrusting && v->altitude_m < 250.0) ? (0.16 * v->throttle) : 0.0;
        v->cam_shake = fmin(1.0, fmax(v->reentry_heat * 0.85, q_shake + eng_shake));
    }

    /* Sample live planetary wind for drag, pendulum swing & cloth simulation */
    v->chute_wind_w = sim_sample_wind_world(sys, v->soi_body, v->rel_pos_m, v->altitude_m, sys->sim_time_s);
    if (v->is_chute_debris) {
        double w_spd = vec3d_len(v->chute_wind_w);
        if (v->chute_state == SIM_CHUTE_COLLAPSING) {
            if (v->chute_collapse < 1.0) {
                double prev_c = v->chute_collapse;
                v->chute_collapse = fmin(1.0, v->chute_collapse + 0.28 * dt_real_s);
                /* Trigger rebuild only at discrete ~16% steps so non-active debris never stalls GPU! */
                if ((int)(v->chute_collapse * 6.0) != (int)(prev_c * 6.0) || v->chute_collapse >= 1.0) {
                    v->mesh_dirty = true;
                }
            }
        } else {
            v->chute_flutter_phase += (4.2 + 0.45 * w_spd) * fmin(dt_real_s, 0.05);
        }
    }

    /* Real-Physics Parachute System: Wind Drift, Pendulum Swing, Mass/Speed Load Tearing & Ground Collapse! */
    if (!v->is_chute_debris && sim_vessel_has_chute(v)) {
        double area_m2 = 0.0, max_load_n = 0.0, eq_r_m = 12.1;
        sim_vessel_chute_specs(v, &area_m2, &max_load_n, &eq_r_m, NULL);
        v->chute_area_m2    = area_m2;
        v->chute_max_load_n = fmax(max_load_n, 45000.0);

        if (v->chute_state == SIM_CHUTE_ARMED && v->atmo_pressure_atm > 0.008 &&
            v->altitude_m < 20000.0 && v->vert_speed_mps < 8.0) {
            v->chute_state = SIM_CHUTE_REEFED;
            v->chute_collapse = 0.0;
            Vec3d v_air = vec3d_sub(v->surf_vel_mps, v->chute_wind_w);
            double va = vec3d_len(v_air);
            v->chute_dir_w = (va > 1.0) ? vec3d_scale(v_air, -1.0 / va) : vec3d_norm(v->rel_pos_m);
            v->chute_dir_vel_w = vec3d_make(0.0, 0.0, 0.0);
            v->mesh_dirty = true;
            fprintf(stdout, "[CHUTE] Drogue reefed deployment at %.0f m (area=%.0f m^2, max=%.0f kN)!\n",
                    v->altitude_m, area_m2, v->chute_max_load_n * 1e-3);
        }
        if (v->chute_state == SIM_CHUTE_REEFED && v->altitude_m < 2400.0 && v->surf_speed_mps < 210.0) {
            v->chute_state = SIM_CHUTE_DEPLOYED;
            v->mesh_dirty = true;
            fprintf(stdout, "[CHUTE] Main canopy full inflation at %.0f m!\n", v->altitude_m);
        }

        if (v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED) {
            bool is_full = (v->chute_state == SIM_CHUTE_DEPLOYED);
            double tgt_d = is_full ? 1.0 : 0.32;
            double infl_rate = (v->chute_deploy < tgt_d) ? (is_full ? 0.95 : 2.20) : 2.0;
            double prev_d = v->chute_deploy;
            v->chute_deploy += (tgt_d - v->chute_deploy) * fmin(1.0, infl_rate * dt_real_s);

            Vec3d v_air = vec3d_sub(v->surf_vel_mps, v->chute_wind_w);
            double v_air_spd = vec3d_len(v_air);
            double q_air = 0.5 * v->atmo_density * v_air_spd * v_air_spd;

            double d2 = v->chute_deploy * v->chute_deploy;
            double eff_cd_a = area_m2 * 1.40 * (is_full ? (0.10 + 0.90 * d2) : (0.10 * fmin(v->chute_deploy / 0.32, 1.0)));
            double opening_shock = 1.0 + 0.45 * fmax(0.0, (tgt_d - prev_d));
            double aero_load_n = q_air * eff_cd_a * opening_shock;
            /* Static suspended weight loads the risers (snaps if heavy rocket > chute rated mass!) */
            double weight_n = v->current_mass_kg * fmax(v->surface_g_mps2, 0.1) * fmin(1.0, v->chute_deploy * 1.4);
            double total_load_n = fmax(aero_load_n, weight_n);
            v->chute_load_n = total_load_n;

            double rated_n = is_full ? v->chute_max_load_n : (v->chute_max_load_n * 0.72);
            double stress_load = total_load_n / fmax(rated_n, 20000.0);
            double rip_q_pa    = is_full ? 22000.0 : 52000.0;
            double stress_q    = q_air / rip_q_pa;
            v->chute_stress = fmax(stress_load, stress_q);

            uint8_t rip_reason = 0U;
            if (v->reentry_heat > 0.34) {
                rip_reason = 3U; /* Thermal burn */
            } else if (stress_q > 1.12 || stress_load > 1.45) {
                /* High dynamic pressure -> SPEED/Q rip; low Q + huge weight -> MASS OVERLOAD rip! */
                rip_reason = (stress_q > 1.05) ? 1U : 2U;
            } else if (v->chute_stress > 0.92) {
                /* Progressive shredding/fatigue when overloaded by heavy mass or borderline speed! */
                v->chute_damage += (v->chute_stress - 0.86) * 0.85 * dt_real_s;
                v->cam_shake = fmax(v->cam_shake, fmin(0.65, (v->chute_stress - 0.80) * 1.4));
                if (v->chute_damage >= 1.0) {
                    rip_reason = (weight_n > rated_n * 0.85) ? 2U : 1U;
                }
            } else {
                v->chute_damage = fmax(0.0, v->chute_damage - 0.03 * dt_real_s);
            }

            if (rip_reason != 0U) {
                v->chute_detach_pending = true;
                v->chute_detach_torn    = true;
                v->chute_detach_dir_w   = (vec3d_len(v->chute_dir_w) > 0.5)
                                              ? vec3d_norm(v->chute_dir_w)
                                              : quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
                v->chute_detach_rad_m   = (is_full ? eq_r_m : (eq_r_m * 0.34)) * fmax(v->chute_deploy, 0.30);
                v->chute_detach_riser_m = (is_full ? 24.5 : 14.5) * sqrt(fmax(v->chute_deploy, 0.25));
                v->chute_state          = SIM_CHUTE_RIPPED;
                v->chute_rip_reason     = rip_reason;
                v->chute_deploy         = 0.0;
                v->chute_load_n         = 0.0;
                v->cam_shake            = fmax(v->cam_shake, 0.55);
                v->mesh_dirty           = true;
                fprintf(stdout, "[CHUTE] RIPPED OFF (%s)! Q=%.1f kPa, Load=%.0f/%.0f kN, Mass=%.1f t\n",
                        rip_reason == 3U ? "THERMAL BURN" : (rip_reason == 2U ? "MASS OVERLOAD" : "EXCESS SPEED/Q"),
                        q_air * 1e-3, total_load_n * 1e-3, rated_n * 1e-3, v->current_mass_kg * 1e-3);
            } else {
                /* Live 2-DOF Dynamic Canopy Pendulum & Wind Trail! */
                Vec3d up_w = vec3d_norm(v->rel_pos_m);
                Vec3d tgt_dir = (v_air_spd > 0.8) ? vec3d_scale(v_air, -1.0 / v_air_spd) : up_w;
                if (vec3d_len(v->chute_dir_w) < 0.5) v->chute_dir_w = tgt_dir;

                Vec3d err = vec3d_sub(tgt_dir, v->chute_dir_w);
                double k_sp = 6.5 + 4.5 * fmin(v_air_spd / 25.0, 2.5);
                double k_dp = 3.2;
                double dt_c = fmin(dt_real_s, 0.05);
                Vec3d sw_ax = vec3d_norm(vec3d_cross(up_w, vec3d_make(0.37, 0.91, 0.18)));
                double sway_amp = (0.14 + 0.22 * v->chute_damage) * sin(v->chute_flutter_phase * 0.42);
                Vec3d acc_c = vec3d_add(vec3d_scale(err, k_sp),
                              vec3d_sub(vec3d_scale(sw_ax, sway_amp), vec3d_scale(v->chute_dir_vel_w, k_dp)));
                v->chute_dir_vel_w = vec3d_add(v->chute_dir_vel_w, vec3d_scale(acc_c, dt_c));
                v->chute_dir_vel_w = vec3d_sub(v->chute_dir_vel_w,
                                               vec3d_scale(v->chute_dir_w, vec3d_dot(v->chute_dir_vel_w, v->chute_dir_w)));
                v->chute_dir_w = vec3d_norm(vec3d_add(v->chute_dir_w, vec3d_scale(v->chute_dir_vel_w, dt_c)));

                v->chute_flutter_phase += (3.2 + 0.42 * fmin(v_air_spd, 60.0) + 6.0 * v->chute_stress) * dt_c;
                v->mesh_dirty = true;
            }
        } else if (v->chute_state == SIM_CHUTE_COLLAPSING) {
            if (v->chute_collapse < 1.0) {
                double w_spd = vec3d_len(v->chute_wind_w);
                Vec3d up_w = vec3d_norm(v->rel_pos_m);
                Vec3d w_horiz = vec3d_sub(v->chute_wind_w, vec3d_scale(up_w, vec3d_dot(v->chute_wind_w, up_w)));
                double wh_l = vec3d_len(w_horiz);
                Vec3d w_dir = (wh_l > 0.25) ? vec3d_scale(w_horiz, 1.0 / wh_l)
                                            : vec3d_norm(vec3d_cross(vec3d_make(0.0, 1.0, 0.0), up_w));
                v->chute_collapse = fmin(1.0, v->chute_collapse + 0.19 * dt_real_s);
                double alive = 1.0 - v->chute_collapse;
                Vec3d tgt_dir = vec3d_norm(vec3d_add(vec3d_scale(w_dir, 0.92), vec3d_scale(up_w, 0.45 * alive)));
                if (vec3d_len(v->chute_dir_w) < 0.5) v->chute_dir_w = up_w;
                double slew = fmin(1.0, 1.65 * dt_real_s);
                v->chute_dir_w = vec3d_norm(vec3d_add(vec3d_scale(v->chute_dir_w, 1.0 - slew), vec3d_scale(tgt_dir, slew)));
                v->chute_flutter_phase += (1.2 + 0.25 * w_spd) * alive * dt_real_s;
                v->chute_load_n = 0.0;
                v->chute_stress = 0.0;
                v->mesh_dirty = true;
            }
        }
    }

    /* 2. Attitude dynamics (Gimbal + Reaction Wheel torque + SAS Rate Damping) */
    double ctrl_rate = (v->current_thrust_n > 1.0) ? 0.95 : 0.55;
    Vec3d ang_acc = vec3d_make(pitch_in * ctrl_rate, roll_in * 1.25, yaw_in * ctrl_rate);
    if ((v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED) &&
        v->chute_deploy > 0.05 && vec3d_len(v->chute_dir_w) > 0.5) {
        Vec3d d_loc = quatd_rotate_vec3(sim_quatd_conj(v->att), v->chute_dir_w);
        double load_k = sim_clampf((float)(v->chute_load_n / fmax(v->current_mass_kg * 9.81, 1000.0)), 0.35f, 2.5f);
        ang_acc.x +=  d_loc.z * 2.6 * v->chute_deploy * load_k - v->ang_vel_rad.x * 1.6;
        ang_acc.z += -d_loc.x * 2.6 * v->chute_deploy * load_k - v->ang_vel_rad.z * 1.6;
    }
    /* Real Aerodynamic Crosswind Weathercocking & Jetstream Wind-Shear Buffeting in Atmosphere! */
    if (!v->is_chute_debris && v->atmo_density > 0.002 && v->state == SIM_FLIGHT_FLYING) {
        Vec3d v_air = vec3d_sub(v->surf_vel_mps, v->chute_wind_w);
        double va_spd = vec3d_len(v_air);
        double w_spd  = vec3d_len(v->chute_wind_w);
        if (va_spd > 4.0 && w_spd > 1.0) {
            Vec3d air_loc = quatd_rotate_vec3(sim_quatd_conj(v->att), vec3d_scale(v_air, 1.0 / va_spd));
            /* Crosswind angle-of-attack creates weathercocking pitch/yaw torque scaled by Q_wind / mass */
            double q_cross = 0.5 * v->atmo_density * va_spd * fmin(w_spd, 45.0);
            double aero_k  = sim_clampf((float)(q_cross * v->bp.drag_area_m2 / fmax(v->current_mass_kg * 12.0, 2000.0)), 0.0f, 0.65f);
            ang_acc.x += -air_loc.z * aero_k;
            ang_acc.z +=  air_loc.x * aero_k;
            if (w_spd > 14.0 && v->dyn_pressure_pa > 6000.0) {
                double wind_shake = fmin(0.24, ((w_spd - 14.0) / 30.0) * fmin(v->dyn_pressure_pa / 28000.0, 1.0) * 0.24);
                v->cam_shake = fmax(v->cam_shake, wind_shake);
            }
        }
    }
    if (v->sas_damp) {
        if (fabs(pitch_in) < 0.05) ang_acc.x -= v->ang_vel_rad.x * 3.8;
        if (fabs(roll_in)  < 0.05) ang_acc.y -= v->ang_vel_rad.y * 4.2;
        if (fabs(yaw_in)   < 0.05) ang_acc.z -= v->ang_vel_rad.z * 3.8;
    } else {
        /* Gentle passive aerodynamic / inertia damping */
        ang_acc = vec3d_sub(ang_acc, vec3d_scale(v->ang_vel_rad, 0.15));
    }

    double r_pre = vec3d_len(v->rel_pos_m);
    bool near_surface_rb = (r_pre < b->radius_m + 6200.0 && warp <= 5.5);

    /* Keep steering & SAS smooth at 1x, 2x & 5x physics warp (substepped so SAS never oscillates!) */
    if (!near_surface_rb) {
        double att_dt = (warp > 5.5) ? 0.0 : fmin(dt_real_s * fmin(warp, 5.0), 0.12);
        v->ang_vel_rad = vec3d_add(v->ang_vel_rad, vec3d_scale(ang_acc, att_dt));
        double max_w = 2.2;
        if (v->ang_vel_rad.x >  max_w) v->ang_vel_rad.x =  max_w;
        if (v->ang_vel_rad.x < -max_w) v->ang_vel_rad.x = -max_w;
        if (v->ang_vel_rad.y >  max_w) v->ang_vel_rad.y =  max_w;
        if (v->ang_vel_rad.y < -max_w) v->ang_vel_rad.y = -max_w;
        if (v->ang_vel_rad.z >  max_w) v->ang_vel_rad.z =  max_w;
        if (v->ang_vel_rad.z < -max_w) v->ang_vel_rad.z = -max_w;

        if (att_dt > 0.0) {
            Quatd q_pitch = quatd_from_axis_angle(vec3d_make(1.0, 0.0, 0.0), v->ang_vel_rad.x * att_dt);
            Quatd q_roll  = quatd_from_axis_angle(vec3d_make(0.0, 1.0, 0.0), v->ang_vel_rad.y * att_dt);
            Quatd q_yaw   = quatd_from_axis_angle(vec3d_make(0.0, 0.0, 1.0), v->ang_vel_rad.z * att_dt);
            v->att = quatd_norm(quatd_mul(v->att, quatd_mul(q_yaw, quatd_mul(q_pitch, q_roll))));
        }
    }

    /* 3. Analytical On-Rails Keplerian Propagation (Elliptic & Hyperbolic!) with Substepped SOI Bisection */
    double dt_rk4 = dt_sim;
    double t_end = sys->sim_time_s;
    double t_seg = t_end - dt_sim;

    if (!in_atmo && !thrusting && warp >= 10.0 && sim_orbit_can_rails(&v->orbit)) {
        v->on_rails = true;
        bool fell_back_to_rk4 = false;

        for (int soi_pass = 0; soi_pass < 4 && (t_end - t_seg) > 1.0e-6; ++soi_pass) {
            const SimCelestialBody *cb = &sys->bodies[v->soi_body];
            double dt_rem = t_end - t_seg;
            if (!sim_orbit_can_rails(&v->orbit)) {
                dt_rk4 = dt_rem;
                fell_back_to_rk4 = true;
                break;
            }

            /* Substep resolution catches even fast Moon/planet SOI encounters at 10,000,000x warp */
            int n_sub = (dt_rem <= 60.0) ? 1 : (int)ceil(dt_rem / 3600.0);
            if (n_sub < 8 && dt_rem > 60.0) n_sub = 8;
            if (n_sub > 64) n_sub = 64;

            double r_safe_low = cb->radius_m + cb->atmo_height_m + 5000.0;
            bool switched_soi = false;
            Vec3d last_r = v->rel_pos_m;
            Vec3d last_v = v->rel_vel_mps;

            for (int k = 1; k <= n_sub; ++k) {
                double t_prev = t_seg + dt_rem * ((double)(k - 1) / (double)n_sub);
                double t_k    = t_seg + dt_rem * ((double)k / (double)n_sub);
                Vec3d r_k, v_k;
                sim_orbit_propagate_on_rails(&v->orbit, cb->mu_m3s2, t_k - t_seg, &r_k, &v_k);

                /* Drop smoothly to RK4 before hitting atmosphere or surface */
                if (vec3d_len(r_k) < r_safe_low) {
                    if (k > 1) {
                        v->rel_pos_m = last_r;
                        v->rel_vel_mps = last_v;
                        t_seg = t_prev;
                    }
                    dt_rk4 = t_end - t_seg;
                    fell_back_to_rk4 = true;
                    break;
                }

                /* Check child SOI capture and parent SOI escape at synchronized time t_k */
                int32_t cross_soi = -1;
                bool cross_is_child = false;
                Vec3d cb_pos_k, cb_vel_k;
                sim_solar_body_state_at(sys, v->soi_body, t_k, &cb_pos_k, &cb_vel_k);
                Vec3d wpos_k = vec3d_add(cb_pos_k, r_k);

                for (int i = 0; i < SIM_BODY_COUNT; ++i) {
                    if (sys->bodies[i].parent_idx != v->soi_body) continue;
                    Vec3d cp, cv;
                    sim_solar_body_state_at(sys, i, t_k, &cp, &cv);
                    if (vec3d_len(vec3d_sub(wpos_k, cp)) < sys->bodies[i].soi_radius_m * 0.99) {
                        cross_soi = i;
                        cross_is_child = true;
                        break;
                    }
                }
                if (cross_soi < 0 && cb->parent_idx >= 0 && vec3d_len(r_k) > cb->soi_radius_m * 1.01) {
                    cross_soi = cb->parent_idx;
                    cross_is_child = false;
                }

                if (cross_soi >= 0) {
                    /* 12-iteration bisection on [t_prev, t_k] for exact SOI boundary crossing */
                    double lo = t_prev, hi = t_k;
                    for (int bi = 0; bi < 12; ++bi) {
                        double mid = 0.5 * (lo + hi);
                        Vec3d rm, vm;
                        sim_orbit_propagate_on_rails(&v->orbit, cb->mu_m3s2, mid - t_seg, &rm, &vm);
                        bool crossed = false;
                        if (cross_is_child) {
                            Vec3d p_cur, v_cur, p_ch, v_ch;
                            sim_solar_body_state_at(sys, v->soi_body, mid, &p_cur, &v_cur);
                            sim_solar_body_state_at(sys, cross_soi, mid, &p_ch, &v_ch);
                            crossed = (vec3d_len(vec3d_sub(vec3d_add(p_cur, rm), p_ch)) <
                                       sys->bodies[cross_soi].soi_radius_m * 0.99);
                        } else {
                            crossed = (vec3d_len(rm) > cb->soi_radius_m * 1.01);
                        }
                        if (crossed) hi = mid; else lo = mid;
                    }

                    double t_cross = hi;
                    Vec3d r_c, v_c;
                    sim_orbit_propagate_on_rails(&v->orbit, cb->mu_m3s2, t_cross - t_seg, &r_c, &v_c);
                    Vec3d p_old, v_old, p_new, v_new;
                    sim_solar_body_state_at(sys, v->soi_body, t_cross, &p_old, &v_old);
                    sim_solar_body_state_at(sys, cross_soi,   t_cross, &p_new, &v_new);

                    v->soi_body    = cross_soi;
                    v->rel_pos_m   = vec3d_sub(vec3d_add(p_old, r_c), p_new);
                    v->rel_vel_mps = vec3d_sub(vec3d_add(v_old, v_c), v_new);
                    sim_orbit_compute_full(v->rel_pos_m, v->rel_vel_mps,
                                           sys->bodies[cross_soi].mu_m3s2, &v->orbit);
                    fprintf(stdout, "[SOI] %s %s Sphere of Influence! (Pe=%.1f km, e=%.3f)\n",
                            cross_is_child ? "Entered" : "Escaped to",
                            sys->bodies[cross_soi].name,
                            (v->orbit.pe_m - sys->bodies[cross_soi].radius_m) * 1e-3, v->orbit.ecc);

                    t_seg = t_cross;
                    switched_soi = true;
                    break;
                }

                last_r = r_k;
                last_v = v_k;
            }

            if (fell_back_to_rk4) break;
            if (!switched_soi) {
                v->rel_pos_m   = last_r;
                v->rel_vel_mps = last_v;
                t_seg = t_end;
                break;
            }
        }

        if (!fell_back_to_rk4) {
            sim_vessel_refresh_telemetry(v, sys);
            return;
        }
        /* Refresh body pointer in case SOI changed before falling back to RK4 */
        b = &sys->bodies[v->soi_body];
    }

    /* 4. 4th-Order Runge-Kutta (RK4) + Coupled 6-DOF Multi-Point Rigid-Body Terrain Physics */
    v->on_rails = false;
    double max_h = (near_surface_rb && (v->altitude_m < 350.0 || v->ground_contact_count > 0)) ? 0.016 : 0.04;
    int substeps = (int)ceil(dt_rk4 / max_h);
    if (substeps < 1) substeps = 1;
    if (substeps > 128) substeps = 128;
    double h = dt_rk4 / (double)substeps;

    SimRbHull rb_hull;
    bool rb_hull_ready = false;
    v->ground_contact_count = 0;
    v->in_water = false;

    for (int step = 0; step < substeps; ++step) {
        int32_t s = v->current_stage;
        double r_cur = vec3d_len(v->rel_pos_m);
        double rho = 0.0, p_atm = 0.0;
        sim_sample_atmosphere(v->soi_body, r_cur - b->radius_m, &rho, &p_atm);
        double p_f = (p_atm > 1.0) ? 1.0 : p_atm;

        double mass = sim_vessel_total_mass(v);
        v->current_mass_kg = mass;

        Vec3d thrust_accel = vec3d_make(0.0, 0.0, 0.0);
        if (v->stage_ignited && !v->engine_shutdown && v->throttle > 1.0e-4 &&
            s >= 0 && s < v->bp.stage_count && v->stage_fuel_kg[s] > 1.0e-3) {
            double max_t = v->bp.stage_thrust_vac_n[s] * (1.0 - p_f) + v->bp.stage_thrust_sl_n[s] * p_f;
            double isp = v->bp.stage_isp_vac_s[s] * (1.0 - p_f) + v->bp.stage_isp_sl_s[s] * p_f;
            double thrust = max_t * v->throttle;
            double mdot = (isp > 1.0) ? (thrust / (isp * SIM_G0_MPS2)) : 0.0;
            double dm = mdot * h;
            if (dm > v->stage_fuel_kg[s]) {
                double frac = v->stage_fuel_kg[s] / dm;
                thrust *= frac;
                v->stage_fuel_kg[s] = 0.0;
            } else {
                v->stage_fuel_kg[s] -= dm;
            }
            Vec3d nose = quatd_rotate_vec3(v->att, vec3d_make(0.0, 1.0, 0.0));
            thrust_accel = vec3d_scale(nose, thrust / mass);
        }

        Vec3d r0 = v->rel_pos_m;
        Vec3d v0 = v->rel_vel_mps;

        Vec3d k1_r = v0;
        Vec3d k1_v = sim_vessel_eval_accel(v, b, r0, v0, thrust_accel);

        Vec3d r1 = vec3d_add(r0, vec3d_scale(k1_r, 0.5 * h));
        Vec3d v1 = vec3d_add(v0, vec3d_scale(k1_v, 0.5 * h));
        Vec3d k2_r = v1;
        Vec3d k2_v = sim_vessel_eval_accel(v, b, r1, v1, thrust_accel);

        Vec3d r2 = vec3d_add(r0, vec3d_scale(k2_r, 0.5 * h));
        Vec3d v2 = vec3d_add(v0, vec3d_scale(k2_v, 0.5 * h));
        Vec3d k3_r = v2;
        Vec3d k3_v = sim_vessel_eval_accel(v, b, r2, v2, thrust_accel);

        Vec3d r3 = vec3d_add(r0, vec3d_scale(k3_r, h));
        Vec3d v3 = vec3d_add(v0, vec3d_scale(k3_v, h));
        Vec3d k4_r = v3;
        Vec3d k4_v = sim_vessel_eval_accel(v, b, r3, v3, thrust_accel);

        Vec3d dr = vec3d_scale(
            vec3d_add(k1_r, vec3d_add(vec3d_scale(k2_r, 2.0), vec3d_add(vec3d_scale(k3_r, 2.0), k4_r))),
            h / 6.0);
        Vec3d dv = vec3d_scale(
            vec3d_add(k1_v, vec3d_add(vec3d_scale(k2_v, 2.0), vec3d_add(vec3d_scale(k3_v, 2.0), k4_v))),
            h / 6.0);

        v->rel_pos_m = vec3d_add(r0, dr);
        v->rel_vel_mps = vec3d_add(v0, dv);

        /* Check SOI boundary inside RK4 substeps when integrating larger spans (e.g. near-parabolic warp) */
        if (dt_rk4 > 1.0) {
            double t_sub = t_seg + h * (double)(step + 1);
            Vec3d b_pos_s, b_vel_s;
            sim_solar_body_state_at(sys, v->soi_body, t_sub, &b_pos_s, &b_vel_s);
            Vec3d wpos_s = vec3d_add(b_pos_s, v->rel_pos_m);
            int32_t next_soi = -1;
            bool is_ch = false;
            for (int ci = 0; ci < SIM_BODY_COUNT; ++ci) {
                if (sys->bodies[ci].parent_idx != v->soi_body) continue;
                Vec3d cp, cv;
                sim_solar_body_state_at(sys, ci, t_sub, &cp, &cv);
                if (vec3d_len(vec3d_sub(wpos_s, cp)) < sys->bodies[ci].soi_radius_m * 0.99) {
                    next_soi = ci; is_ch = true; break;
                }
            }
            if (next_soi < 0 && b->parent_idx >= 0 && vec3d_len(v->rel_pos_m) > b->soi_radius_m * 1.01) {
                next_soi = b->parent_idx; is_ch = false;
            }
            if (next_soi >= 0) {
                Vec3d np, nv;
                sim_solar_body_state_at(sys, next_soi, t_sub, &np, &nv);
                v->soi_body    = next_soi;
                v->rel_pos_m   = vec3d_sub(wpos_s, np);
                v->rel_vel_mps = vec3d_sub(vec3d_add(b_vel_s, v->rel_vel_mps), nv);
                b = &sys->bodies[next_soi];
                fprintf(stdout, "[SOI] %s %s Sphere of Influence!\n",
                        is_ch ? "Entered" : "Escaped to", b->name);
            }
        }

        /* Coupled 6-DOF Rigid-Body Attitude & Multi-Point Terrain / Crater / Ocean / Gas-Giant Physics */
        double r_new = vec3d_len(v->rel_pos_m);
        if (near_surface_rb && !rb_hull_ready) {
            sim_rb_build_hull(v, &rb_hull);
            rb_hull_ready = true;
        }

        if (near_surface_rb) {
            Vec3d com_off_prev = quatd_rotate_vec3(v->att, vec3d_make(0.0, rb_hull.com_y, 0.0));
            Vec3d r_com = vec3d_add(v->rel_pos_m, com_off_prev);

            v->ang_vel_rad = vec3d_add(v->ang_vel_rad, vec3d_scale(ang_acc, h));
            double max_w = 4.5;
            if (v->ang_vel_rad.x >  max_w) v->ang_vel_rad.x =  max_w;
            if (v->ang_vel_rad.x < -max_w) v->ang_vel_rad.x = -max_w;
            if (v->ang_vel_rad.y >  max_w) v->ang_vel_rad.y =  max_w;
            if (v->ang_vel_rad.y < -max_w) v->ang_vel_rad.y = -max_w;
            if (v->ang_vel_rad.z >  max_w) v->ang_vel_rad.z =  max_w;
            if (v->ang_vel_rad.z < -max_w) v->ang_vel_rad.z = -max_w;

            double w_mag = vec3d_len(v->ang_vel_rad);
            if (w_mag > 1.0e-7) {
                Quatd dq = quatd_from_axis_angle(vec3d_scale(v->ang_vel_rad, 1.0 / w_mag), w_mag * h);
                v->att = quatd_norm(quatd_mul(v->att, dq));
            }
            Vec3d com_off_now = quatd_rotate_vec3(v->att, vec3d_make(0.0, rb_hull.com_y, 0.0));
            v->rel_pos_m = vec3d_sub(r_com, com_off_now);
            r_new = vec3d_len(v->rel_pos_m);
        }

        /* Non-solid bodies: Sun thermal vaporization & Gas/Ice Giant crushing pressure */
        if (!sim_body_is_solid(b->surface_type)) {
            if (b->surface_type == SIM_SURF_STAR && r_new < b->radius_m * 1.005) {
                v->state = SIM_FLIGHT_CRASHED;
                v->thermal_exploded = true;
                v->last_impact_mps = 250.0;
                v->throttle = 0.0;
                fprintf(stdout, "[STAR] %s vaporized in %s photosphere!\n", v->bp.name, b->name);
                break;
            }
            if (b->surface_type != SIM_SURF_STAR && r_new < b->radius_m - 12000.0) {
                v->state = SIM_FLIGHT_CRASHED;
                v->thermal_exploded = true;
                v->last_impact_mps = 180.0;
                v->throttle = 0.0;
                fprintf(stdout, "[CRUSH] %s crushed by %s deep atmospheric pressure!\n", v->bp.name, b->name);
                break;
            }
        } else if (r_new < b->radius_m + 5200.0 + (rb_hull_ready ? rb_hull.max_rad : 30.0)) {
            if (!rb_hull_ready) {
                sim_rb_build_hull(v, &rb_hull);
                rb_hull_ready = true;
            }
            Quatd inv_bq = sim_quatd_conj(b->rot_quat);
            Vec3d omega_b = sim_vessel_body_omega(b);
            Vec3d com_off_w = quatd_rotate_vec3(v->att, vec3d_make(0.0, rb_hull.com_y, 0.0));
            Vec3d r_com = vec3d_add(v->rel_pos_m, com_off_w);
            Vec3d v_com = v->rel_vel_mps;
            Vec3d w_world = quatd_rotate_vec3(v->att, v->ang_vel_rad);
            double g_loc = b->mu_m3s2 / fmax(r_new * r_new, 1000.0);

            SimRbContact contacts[SIM_RB_MAX_CONTACTS];
            uint32_t c_cnt = 0;
            bool touched_water = false;
            double max_impact_eff = 0.0;
            bool fatal_impact = false;
            double safe_lim = (v->crash_speed_limit_mps > 2.0) ? v->crash_speed_limit_mps : 14.0;

            for (uint32_t pi = 0; pi < rb_hull.count; ++pi) {
                const SimRbPoint *rp = &rb_hull.pts[pi];
                Vec3d r_arm = quatd_rotate_vec3(v->att, vec3d_sub(rp->local_pt, vec3d_make(0.0, rb_hull.com_y, 0.0)));
                Vec3d p_w = vec3d_add(r_com, r_arm);
                double r_pt = vec3d_len(p_w);
                if (r_pt > b->radius_m + 4900.0 || r_pt < 10.0) continue;

                Vec3d u_w = vec3d_scale(p_w, 1.0 / r_pt);
                Vec3d u_loc = quatd_rotate_vec3(inv_bq, u_w);
                SimTerrainSample smp;
                sim_terrain_sample_dir(v->soi_body, b->surface_type, b->radius_m, u_loc, &smp);

                /* 1) Earth Ocean Splashdown: Real Archimedes Buoyancy + Hydrodynamic Drag! */
                if (smp.is_water) {
                    double sub_d = b->radius_m - r_pt;
                    if (sub_d > 0.0) {
                        touched_water = true;
                        Vec3d v_pt = vec3d_sub(vec3d_add(v_com, vec3d_cross(w_world, r_arm)),
                                               vec3d_cross(omega_b, p_w));
                        double vn = vec3d_dot(v_pt, u_w);
                        if (-vn > safe_lim * 1.45) {
                            fatal_impact = true;
                            if (-vn > max_impact_eff) max_impact_eff = -vn;
                        }
                        double inv_n = 1.0 / fmax((double)rb_hull.count, 1.0);
                        double buoy_a = fmin(sub_d * 0.85, 2.2) * g_loc * 2.1 * inv_n;
                        Vec3d f_buoy = vec3d_scale(u_w, buoy_a * rb_hull.mass_kg);
                        double v_mag = vec3d_len(v_pt);
                        Vec3d f_drag = vec3d_scale(v_pt, -rb_hull.mass_kg * (1.85 + 0.35 * v_mag) * inv_n);
                        Vec3d f_tot  = vec3d_add(f_buoy, f_drag);
                        v_com = vec3d_add(v_com, vec3d_scale(f_tot, h / rb_hull.mass_kg));
                        Vec3d tau = vec3d_cross(r_arm, f_tot);
                        w_world = vec3d_add(w_world, vec3d_scale(sim_rb_apply_inv_inertia_world(v->att, &rb_hull, tau), h));
                    }
                    continue;
                }

                /* 2) Solid Terrain / Crater / Mountain Slope Contact */
                double r_ground = b->radius_m + smp.height_m;
                double pen = r_ground - r_pt;
                if (pen > -0.02) {
                    Vec3d n_w = sim_rb_terrain_normal_world(v->soi_body, b, u_loc, smp.height_m);
                    Vec3d v_pt = vec3d_sub(vec3d_add(v_com, vec3d_cross(w_world, r_arm)),
                                           vec3d_cross(omega_b, p_w));
                    double vn = vec3d_dot(v_pt, n_w);
                    Vec3d v_t_vec = vec3d_sub(v_pt, vec3d_scale(n_w, vn));
                    double vt = vec3d_len(v_t_vec);

                    /* Structural impact check: hard normal slam OR extreme-speed rock scrape (>14 m/s) */
                    double eff_imp = fmax(-vn, 0.0) + 0.22 * fmax(vt - 12.0, 0.0);
                    double pt_lim = safe_lim * (double)rp->impact_mult;
                    if (rp->is_leg) pt_lim = safe_lim + 9.5;
                    if (pen > 0.0 && eff_imp > pt_lim) {
                        fatal_impact = true;
                        if (eff_imp > max_impact_eff) max_impact_eff = eff_imp;
                    }
                    if (pen > 0.0 && -vn > max_impact_eff) {
                        max_impact_eff = -vn;
                    }

                    if (c_cnt < SIM_RB_MAX_CONTACTS) {
                        SimRbContact *ct = &contacts[c_cnt++];
                        ct->r_arm  = r_arm;
                        ct->n_w    = n_w;
                        ct->pen    = (pen > 0.0) ? pen : 0.0;
                        ct->is_leg = rp->is_leg;
                        ct->mu_f   = sim_rb_surface_friction(b->surface_type, rp->is_leg);
                        double b_thr = fmax(0.08, 0.95 * sqrt(g_loc / SIM_G0_MPS2));
                        double rest_e = (-vn > b_thr) ? (rp->is_leg ? 0.08 : 0.26) : 0.0;
                        ct->bounce_v = (vn < 0.0) ? (rest_e * (-vn)) : 0.0;
                        ct->jn_acc = 0.0;
                        ct->jt_acc = vec3d_make(0.0, 0.0, 0.0);
                    }
                }
            }

            if (touched_water) {
                v->in_water = true;
                w_world = vec3d_scale(w_world, exp(-1.8 * h));
                if (v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED ||
                    (v->is_chute_debris && v->chute_state != SIM_CHUTE_COLLAPSING)) {
                    v->chute_state = SIM_CHUTE_COLLAPSING;
                    v->chute_collapse = 0.10;
                    v->mesh_dirty = true;
                    if (!v->is_chute_debris) {
                        fprintf(stdout, "[CHUTE] Touchdown! Canopy deflating cleanly onto 3D ground.\n");
                    }
                }
            }

            if (fatal_impact) {
                v->last_impact_mps = max_impact_eff;
                v->state = SIM_FLIGHT_CRASHED;
                v->heat_scorch = 0.0;
                v->throttle = 0.0;
                v->reentry_heat = 0.0;
                v->thermal_load = 0.0;
                v->rel_vel_mps = v_com;
                v->ang_vel_rad = quatd_rotate_vec3(sim_quatd_conj(v->att), w_world);
                fprintf(stdout, "[IMPACT] %s struck %s at %.1f m/s (normal)!\n", v->bp.name, b->name, max_impact_eff);
                break;
            }

            if (c_cnt > 0) {
                v->ground_contact_count = (uint8_t)c_cnt;
                v->reentry_heat = 0.0;
                v->thermal_load = 0.0;
                if (max_impact_eff > 1.5) {
                    v->last_impact_mps = max_impact_eff;
                    v->cam_shake = fmax(v->cam_shake, fmin(0.65, max_impact_eff * 0.045));
                }
                if (v->chute_state == SIM_CHUTE_REEFED || v->chute_state == SIM_CHUTE_DEPLOYED ||
                    (v->is_chute_debris && v->chute_state != SIM_CHUTE_COLLAPSING)) {
                    v->chute_state = SIM_CHUTE_COLLAPSING;
                    v->chute_collapse = 0.10;
                    v->mesh_dirty = true;
                    if (!v->is_chute_debris) {
                        fprintf(stdout, "[CHUTE] Touchdown! Canopy deflating cleanly onto 3D ground.\n");
                    }
                }

                /* 4-Pass Split-Impulse PGS Solver (pure restitution + Coulomb friction -> zero micro-g catapult!) */
                double inv_m = 1.0 / rb_hull.mass_kg;
                for (int iter = 0; iter < 4; ++iter) {
                    for (uint32_t ci = 0; ci < c_cnt; ++ci) {
                        SimRbContact *ct = &contacts[ci];
                        Vec3d v_surf_pt = vec3d_sub(vec3d_add(v_com, vec3d_cross(w_world, ct->r_arm)),
                                                    vec3d_cross(omega_b, vec3d_add(r_com, ct->r_arm)));
                        double vn = vec3d_dot(v_surf_pt, ct->n_w);
                        Vec3d rxn = vec3d_cross(ct->r_arm, ct->n_w);
                        Vec3d inv_i_rxn = sim_rb_apply_inv_inertia_world(v->att, &rb_hull, rxn);
                        double k_n = inv_m + vec3d_dot(vec3d_cross(inv_i_rxn, ct->r_arm), ct->n_w);
                        if (k_n <= 1.0e-12) continue;

                        double djn = (ct->bounce_v - vn) / k_n;
                        double old_jn = ct->jn_acc;
                        ct->jn_acc = fmax(0.0, old_jn + djn);
                        djn = ct->jn_acc - old_jn;

                        if (fabs(djn) > 1.0e-9) {
                            Vec3d imp_n = vec3d_scale(ct->n_w, djn);
                            v_com = vec3d_add(v_com, vec3d_scale(imp_n, inv_m));
                            w_world = vec3d_add(w_world, sim_rb_apply_inv_inertia_world(v->att, &rb_hull,
                                                                                        vec3d_cross(ct->r_arm, imp_n)));
                        }

                        if (ct->jn_acc > 1.0e-6) {
                            Vec3d v_post = vec3d_sub(vec3d_add(v_com, vec3d_cross(w_world, ct->r_arm)),
                                                     vec3d_cross(omega_b, vec3d_add(r_com, ct->r_arm)));
                            Vec3d vt_vec = vec3d_sub(v_post, vec3d_scale(ct->n_w, vec3d_dot(v_post, ct->n_w)));
                            double vt_len = vec3d_len(vt_vec);
                            if (vt_len > 1.0e-5) {
                                Vec3d t_hat = vec3d_scale(vt_vec, 1.0 / vt_len);
                                Vec3d rxt = vec3d_cross(ct->r_arm, t_hat);
                                Vec3d inv_i_rxt = sim_rb_apply_inv_inertia_world(v->att, &rb_hull, rxt);
                                double k_t = inv_m + vec3d_dot(vec3d_cross(inv_i_rxt, ct->r_arm), t_hat);
                                if (k_t > 1.0e-12) {
                                    Vec3d djt_vec = vec3d_scale(t_hat, -vt_len / k_t);
                                    Vec3d new_jt = vec3d_add(ct->jt_acc, djt_vec);
                                    double max_jt = ct->mu_f * ct->jn_acc;
                                    double nj_len = vec3d_len(new_jt);
                                    if (nj_len > max_jt && nj_len > 1.0e-9) {
                                        new_jt = vec3d_scale(new_jt, max_jt / nj_len);
                                    }
                                    Vec3d apply_jt = vec3d_sub(new_jt, ct->jt_acc);
                                    ct->jt_acc = new_jt;
                                    v_com = vec3d_add(v_com, vec3d_scale(apply_jt, inv_m));
                                    w_world = vec3d_add(w_world, sim_rb_apply_inv_inertia_world(v->att, &rb_hull,
                                                                                                vec3d_cross(ct->r_arm, apply_jt)));
                                }
                            }
                        }
                    }
                }

                /* Rock-solid anti-tunneling floor projection: NEVER let any hull or debris sink underground! */
                double max_pen = 0.0;
                Vec3d best_n = vec3d_norm(r_com);
                for (uint32_t ci = 0; ci < c_cnt; ++ci) {
                    if (contacts[ci].pen > max_pen) {
                        max_pen = contacts[ci].pen;
                        best_n  = contacts[ci].n_w;
                    }
                }
                if (max_pen > 0.002) {
                    Vec3d up_rad = vec3d_norm(r_com);
                    /* Always push outward along radial-biased normal so steep crater walls cannot trap parts underground */
                    Vec3d push_dir = vec3d_norm(vec3d_add(vec3d_scale(best_n, 0.65), vec3d_scale(up_rad, 0.35)));
                    double push_d = (max_pen > 0.35) ? max_pen : ((max_pen - 0.002) * 0.85);
                    r_com = vec3d_add(r_com, vec3d_scale(push_dir, push_d));
                    /* Kill any residual downward radial velocity if deeply buried */
                    if (max_pen > 0.25) {
                        Vec3d v_srf_c = vec3d_sub(v_com, vec3d_cross(omega_b, r_com));
                        double vr_c = vec3d_dot(v_srf_c, up_rad);
                        if (vr_c < 0.0) {
                            v_com = vec3d_sub(v_com, vec3d_scale(up_rad, vr_c));
                        }
                    }
                }
                /* Extra rotational rolling damping for small tumbling wreckage/rocks so they settle cleanly */
                if (v->bp.part_count == 1 &&
                    (v->bp.parts[0].type == SIM_PART_WRECK_CHUNK || v->bp.parts[0].type == SIM_PART_ROCK_BOULDER || v->is_chute_debris)) {
                    w_world = vec3d_scale(w_world, exp(-3.5 * h));
                }

                Vec3d v_com_surf = vec3d_sub(v_com, vec3d_cross(omega_b, r_com));
                double v_s_spd = vec3d_len(v_com_surf);
                double w_spd   = vec3d_len(w_world);
                bool no_ctrl   = (!thrusting && fabs(pitch_in) < 0.04 && fabs(yaw_in) < 0.04 && fabs(roll_in) < 0.04);
                bool legs_idle = (fabs(v->gear_deploy - (v->gear_deployed ? 1.0 : 0.0)) < 1e-3);
                bool is_small_debris = (v->bp.part_count == 1 &&
                    (v->bp.parts[0].type == SIM_PART_WRECK_CHUNK || v->bp.parts[0].type == SIM_PART_ROCK_BOULDER || v->is_chute_debris));
                uint32_t min_pts = (g_loc < 0.1 || is_small_debris) ? 1U : 2U;

                Vec3d up_c = vec3d_norm(r_com);
                double cos_sl = sim_clampf((float)vec3d_dot(best_n, up_c), 0.0f, 1.0f);
                double tan_sl = sqrt(fmax(0.0, 1.0 - cos_sl * cos_sl)) / fmax(cos_sl, 0.1);
                bool slope_holds = is_small_debris ? (tan_sl < contacts[0].mu_f * 1.15) : (tan_sl < contacts[0].mu_f * 0.90);

                double v_thr = is_small_debris ? 0.35 : 0.10;
                double w_thr = is_small_debris ? 0.25 : 0.035;
                double t_req = is_small_debris ? 0.35 : 0.65;

                if (c_cnt >= min_pts && no_ctrl && legs_idle && slope_holds && v_s_spd < v_thr && w_spd < w_thr) {
                    v->rest_timer_s += h;
                    if (v->rest_timer_s >= t_req) {
                        v->rel_pos_m = vec3d_sub(r_com, com_off_w);
                        v->rel_vel_mps = vec3d_cross(omega_b, v->rel_pos_m);
                        v->ang_vel_rad = vec3d_make(0.0, 0.0, 0.0);
                        v->state = SIM_FLIGHT_LANDED;
                        v->on_launchpad = false;
                        v->rest_pos_local = quatd_rotate_vec3(inv_bq, v->rel_pos_m);
                        v->rest_att_local = quatd_norm(quatd_mul(inv_bq, v->att));
                        Vec3d u_fin = vec3d_norm(v->rest_pos_local);
                        v->pad_lat_rad = asin(sim_clampf((float)u_fin.y, -1.0f, 1.0f));
                        v->pad_lon_rad = atan2(u_fin.x, u_fin.z);
                        fprintf(stdout, "[FLIGHT] %s settled at rest on %s (g=%.2f m/s^2, pitch=%.1f deg, %u contacts)\n",
                                v->bp.name, b->name, g_loc, v->pitch_deg, c_cnt);
                        break;
                    }
                } else {
                    v->rest_timer_s = 0.0;
                }
            } else if (!touched_water) {
                v->rest_timer_s = 0.0;
            }

            /* Final hard floor clamp: guarantees ZERO subterranean fall-through under ANY condition */
            if (!touched_water) {
                double rc_len = vec3d_len(r_com);
                if (rc_len > 10.0) {
                    Vec3d uc_w = vec3d_scale(r_com, 1.0 / rc_len);
                    Vec3d uc_l = quatd_rotate_vec3(inv_bq, uc_w);
                    SimTerrainSample cs;
                    sim_terrain_sample_dir(v->soi_body, b->surface_type, b->radius_m, uc_l, &cs);
                    if (!cs.is_water) {
                        double min_com_r = b->radius_m + cs.height_m + fmin(rb_hull.com_y * 0.35, 0.65);
                        if (rc_len < min_com_r) {
                            r_com = vec3d_scale(uc_w, min_com_r);
                            Vec3d vs = vec3d_sub(v_com, vec3d_cross(omega_b, r_com));
                            double vr = vec3d_dot(vs, uc_w);
                            if (vr < 0.0) v_com = vec3d_sub(v_com, vec3d_scale(uc_w, vr));
                        }
                    }
                }
            }

            v->rel_pos_m   = vec3d_sub(r_com, com_off_w);
            v->rel_vel_mps = v_com;
            v->ang_vel_rad = quatd_rotate_vec3(sim_quatd_conj(v->att), w_world);
        }
    }

    sim_vessel_refresh_telemetry(v, sys);
    sim_vessel_check_soi(v, sys);
}

/* ============================================================================
 * 3D Procedural Meshes: Multi-Stage Rocket, Volumetric Plume & Launchpad
 * ============================================================================ */

static inline void sim_mesh_append_frustum(SimVertex *verts, uint32_t *v_cnt,
                                           uint32_t *idxs, uint32_t *i_cnt,
                                           float cx, float y0, float cz,
                                           float r_bot, float r_top, float h,
                                           uint32_t segs, float cr, float cg, float cb,
                                           bool unlit) {
    uint32_t base = *v_cnt;
    float dy = h;
    float dr = r_bot - r_top;
    float nlen = sqrtf(dy * dy + dr * dr);
    float ny_s = (nlen > 1e-5f) ? (dr / nlen) : 0.0f;
    float nr_s = (nlen > 1e-5f) ? (dy / nlen) : 1.0f;

    /* Side wall */
    for (uint32_t i = 0; i <= segs; ++i) {
        double a = 2.0 * SIM_PI * (double)i / (double)segs;
        float sa = (float)sin(a);
        float ca = (float)cos(a);

        SimVertex *vb = &verts[(*v_cnt)++];
        vb->pos[0] = cx + r_bot * sa; vb->pos[1] = y0;     vb->pos[2] = cz + r_bot * ca;
        vb->normal[0] = unlit ? 0.0f : (nr_s * sa);
        vb->normal[1] = unlit ? 0.0f : ny_s;
        vb->normal[2] = unlit ? 0.0f : (nr_s * ca);
        vb->color[0] = cr; vb->color[1] = cg; vb->color[2] = cb;

        SimVertex *vt = &verts[(*v_cnt)++];
        vt->pos[0] = cx + r_top * sa; vt->pos[1] = y0 + h; vt->pos[2] = cz + r_top * ca;
        vt->normal[0] = unlit ? 0.0f : (nr_s * sa);
        vt->normal[1] = unlit ? 0.0f : ny_s;
        vt->normal[2] = unlit ? 0.0f : (nr_s * ca);
        vt->color[0] = cr; vt->color[1] = cg; vt->color[2] = cb;
    }

    for (uint32_t i = 0; i < segs; ++i) {
        uint32_t b0 = base + i * 2;
        uint32_t t0 = b0 + 1;
        uint32_t b1 = b0 + 2;
        uint32_t t1 = b0 + 3;
        /* Outward CCW winding: b0 -> b1 -> t1, b0 -> t1 -> t0 */
        idxs[(*i_cnt)++] = b0; idxs[(*i_cnt)++] = b1; idxs[(*i_cnt)++] = t1;
        idxs[(*i_cnt)++] = b0; idxs[(*i_cnt)++] = t1; idxs[(*i_cnt)++] = t0;
    }

    /* Top & Bottom caps for closed solid geometry */
    if (!unlit && r_top > 0.02f) {
        uint32_t c_idx = *v_cnt;
        SimVertex *vc = &verts[(*v_cnt)++];
        vc->pos[0] = cx; vc->pos[1] = y0 + h; vc->pos[2] = cz;
        vc->normal[0] = 0.0f; vc->normal[1] = 1.0f; vc->normal[2] = 0.0f;
        vc->color[0] = cr * 0.9f; vc->color[1] = cg * 0.9f; vc->color[2] = cb * 0.9f;

        uint32_t rim_base = *v_cnt;
        for (uint32_t i = 0; i <= segs; ++i) {
            double a = 2.0 * SIM_PI * (double)i / (double)segs;
            SimVertex *vr = &verts[(*v_cnt)++];
            vr->pos[0] = cx + r_top * (float)sin(a);
            vr->pos[1] = y0 + h;
            vr->pos[2] = cz + r_top * (float)cos(a);
            vr->normal[0] = 0.0f; vr->normal[1] = 1.0f; vr->normal[2] = 0.0f;
            vr->color[0] = cr * 0.9f; vr->color[1] = cg * 0.9f; vr->color[2] = cb * 0.9f;
        }
        for (uint32_t i = 0; i < segs; ++i) {
            idxs[(*i_cnt)++] = c_idx;
            idxs[(*i_cnt)++] = rim_base + i;
            idxs[(*i_cnt)++] = rim_base + i + 1;
        }
    }

    if (!unlit && r_bot > 0.02f) {
        uint32_t c_idx = *v_cnt;
        SimVertex *vc = &verts[(*v_cnt)++];
        vc->pos[0] = cx; vc->pos[1] = y0; vc->pos[2] = cz;
        vc->normal[0] = 0.0f; vc->normal[1] = -1.0f; vc->normal[2] = 0.0f;
        vc->color[0] = cr * 0.65f; vc->color[1] = cg * 0.65f; vc->color[2] = cb * 0.65f;

        uint32_t rim_base = *v_cnt;
        for (uint32_t i = 0; i <= segs; ++i) {
            double a = 2.0 * SIM_PI * (double)i / (double)segs;
            SimVertex *vr = &verts[(*v_cnt)++];
            vr->pos[0] = cx + r_bot * (float)sin(a);
            vr->pos[1] = y0;
            vr->pos[2] = cz + r_bot * (float)cos(a);
            vr->normal[0] = 0.0f; vr->normal[1] = -1.0f; vr->normal[2] = 0.0f;
            vr->color[0] = cr * 0.65f; vr->color[1] = cg * 0.65f; vr->color[2] = cb * 0.65f;
        }
        for (uint32_t i = 0; i < segs; ++i) {
            idxs[(*i_cnt)++] = c_idx;
            idxs[(*i_cnt)++] = rim_base + i + 1;
            idxs[(*i_cnt)++] = rim_base + i;
        }
    }
}

static inline void sim_mesh_append_box(SimVertex *verts, uint32_t *v_cnt,
                                       uint32_t *idxs, uint32_t *i_cnt,
                                       float cx, float cy, float cz,
                                       float sx, float sy, float sz,
                                       float cr, float cg, float cb) {
    static const float face_n[6][3] = {
        { 1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}
    };
    static const float face_v[6][4][3] = {
        {{ 0.5f,-0.5f, 0.5f},{ 0.5f,-0.5f,-0.5f},{ 0.5f, 0.5f,-0.5f},{ 0.5f, 0.5f, 0.5f}},
        {{-0.5f,-0.5f,-0.5f},{-0.5f,-0.5f, 0.5f},{-0.5f, 0.5f, 0.5f},{-0.5f, 0.5f,-0.5f}},
        {{-0.5f, 0.5f, 0.5f},{ 0.5f, 0.5f, 0.5f},{ 0.5f, 0.5f,-0.5f},{-0.5f, 0.5f,-0.5f}},
        {{-0.5f,-0.5f,-0.5f},{ 0.5f,-0.5f,-0.5f},{ 0.5f,-0.5f, 0.5f},{-0.5f,-0.5f, 0.5f}},
        {{-0.5f,-0.5f, 0.5f},{ 0.5f,-0.5f, 0.5f},{ 0.5f, 0.5f, 0.5f},{-0.5f, 0.5f, 0.5f}},
        {{ 0.5f,-0.5f,-0.5f},{-0.5f,-0.5f,-0.5f},{-0.5f, 0.5f,-0.5f},{ 0.5f, 0.5f,-0.5f}}
    };
    for (int f = 0; f < 6; ++f) {
        uint32_t base = *v_cnt;
        for (int k = 0; k < 4; ++k) {
            SimVertex *v = &verts[(*v_cnt)++];
            v->pos[0] = cx + face_v[f][k][0] * sx;
            v->pos[1] = cy + face_v[f][k][1] * sy;
            v->pos[2] = cz + face_v[f][k][2] * sz;
            v->normal[0] = face_n[f][0];
            v->normal[1] = face_n[f][1];
            v->normal[2] = face_n[f][2];
            v->color[0] = cr; v->color[1] = cg; v->color[2] = cb;
        }
        idxs[(*i_cnt)++] = base + 0; idxs[(*i_cnt)++] = base + 1; idxs[(*i_cnt)++] = base + 2;
        idxs[(*i_cnt)++] = base + 0; idxs[(*i_cnt)++] = base + 2; idxs[(*i_cnt)++] = base + 3;
    }
}

/* Builds multi-part 3D rocket mesh (bottom of active stage sits cleanly at y = 0) */
static inline bool sim_vessel_build_mesh(const SimVessel *v, SimMesh *out_mesh) {
    const uint32_t segs = 24;
    uint32_t max_verts = 16000;
    uint32_t max_idxs = 48000;
    out_mesh->vertices = (SimVertex *)calloc(max_verts, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(max_idxs, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }

    uint32_t vc = 0, ic = 0;
    float y_shift = (float)sim_vessel_active_bottom_y(v);

    for (int i = 0; i < v->bp.part_count; ++i) {
        const SimPartSpec *p = &v->bp.parts[i];
        if (p->stage_idx < v->current_stage) continue; /* Jettisoned stages disappear! */

        float y0 = p->y_bottom_m - y_shift;
        for (int s = 0; s < p->symmetry; ++s) {
            double ang = 2.0 * SIM_PI * (double)s / (double)p->symmetry;
            float cx = p->radial_offset_m * (float)cos(ang);
            float cz = p->radial_offset_m * (float)sin(ang);

            if (p->type == SIM_PART_FIN) {
                float sx = (fabsf(cosf((float)ang)) > 0.5f) ? 1.8f : 0.22f;
                float sz = (fabsf(sinf((float)ang)) > 0.5f) ? 1.8f : 0.22f;
                sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                                    cx, y0 + p->height_m * 0.5f, cz,
                                    sx, p->height_m, sz,
                                    p->color[0], p->color[1], p->color[2]);
            } else {
                sim_mesh_append_frustum(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                                        cx, y0, cz, p->radius_m, p->top_radius_m, p->height_m,
                                        segs, p->color[0], p->color[1], p->color[2], false);
                /* Add nosecone tip on radial boosters */
                if (p->type == SIM_PART_BOOSTER) {
                    sim_mesh_append_frustum(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                                            cx, y0 + p->height_m, cz, p->radius_m, 0.05f, p->radius_m * 2.2f,
                                            segs, 0.92f, 0.93f, 0.95f, false);
                }
            }
        }
    }

    out_mesh->vertex_count = vc;
    out_mesh->index_count = ic;
    return true;
}

/* 3D Curved Multi-Layer Volumetric Exhaust Plume with Smooth Outward Normals (KSP 2 / SFS 2 style) */
static inline void sim_plume_append_layer(SimVertex *verts, uint32_t *v_cnt,
                                          uint32_t *idxs, uint32_t *i_cnt,
                                          float r_nozzle, float r_belly, float r_tip,
                                          float length_m, float layer_id,
                                          uint32_t rings, uint32_t segs) {
    uint32_t base = *v_cnt;
    for (uint32_t ry = 0; ry <= rings; ++ry) {
        float t = (float)ry / (float)rings; /* 0 = nozzle exit, 1 = tail tip */
        float y = -t * length_m;
        /* Smooth under-expanded bell profile: widens gently then tapers cleanly */
        float belly = sinf(t * (float)SIM_PI);
        float rad = (1.0f - t) * r_nozzle + t * r_tip + belly * (r_belly - 0.5f * (r_nozzle + r_tip));
        if (rad < 0.04f) rad = 0.04f;

        /* Analytical slope dr/dy for smooth outward normal */
        float t_next = (t < 0.99f) ? (t + 0.01f) : t;
        float t_prev = (t > 0.01f) ? (t - 0.01f) : t;
        float r_n = (1.0f - t_next) * r_nozzle + t_next * r_tip +
                    sinf(t_next * (float)SIM_PI) * (r_belly - 0.5f * (r_nozzle + r_tip));
        float r_p = (1.0f - t_prev) * r_nozzle + t_prev * r_tip +
                    sinf(t_prev * (float)SIM_PI) * (r_belly - 0.5f * (r_nozzle + r_tip));
        float dr_dy = (r_n - r_p) / (- (t_next - t_prev) * length_m);
        float nlen = sqrtf(1.0f + dr_dy * dr_dy);
        float nr = 1.0f / nlen;
        float ny = -dr_dy / nlen;

        for (uint32_t ix = 0; ix <= segs; ++ix) {
            double a = 2.0 * SIM_PI * (double)ix / (double)segs;
            float sa = (float)sin(a);
            float ca = (float)cos(a);
            SimVertex *v = &verts[(*v_cnt)++];
            v->pos[0] = rad * sa;
            v->pos[1] = y;
            v->pos[2] = rad * ca;
            v->normal[0] = nr * sa;
            v->normal[1] = ny;
            v->normal[2] = nr * ca;
            /* Pack shader attributes: x = axial [0..1], y = layerId, z = 0 */
            v->color[0] = t;
            v->color[1] = layer_id;
            v->color[2] = 0.0f;
        }
    }

    for (uint32_t ry = 0; ry < rings; ++ry) {
        for (uint32_t ix = 0; ix < segs; ++ix) {
            uint32_t v00 = base + ry * (segs + 1) + ix;
            uint32_t v10 = base + (ry + 1) * (segs + 1) + ix;
            uint32_t v01 = v00 + 1;
            uint32_t v11 = v10 + 1;
            idxs[(*i_cnt)++] = v00; idxs[(*i_cnt)++] = v10; idxs[(*i_cnt)++] = v11;
            idxs[(*i_cnt)++] = v00; idxs[(*i_cnt)++] = v11; idxs[(*i_cnt)++] = v01;
        }
    }
}

static inline bool sim_vessel_build_plume_mesh(SimMesh *out_mesh) {
    const uint32_t rings = 16;
    const uint32_t segs = 28;
    uint32_t max_v = 4U * (rings + 1U) * (segs + 1U);
    uint32_t max_i = 4U * rings * segs * 6U;
    out_mesh->vertices = (SimVertex *)calloc(max_v, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(max_i, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }

    uint32_t vc = 0, ic = 0;
    /* 4 Concentric Waterfall-Class Volumetric Shells (throat pinned flush at r_nozzle <= 1.02) */
    sim_plume_append_layer(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                           0.62f, 0.68f, 0.10f,  9.5f, 0.00f, rings, segs);
    sim_plume_append_layer(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                           0.86f, 1.08f, 0.24f, 14.5f, 0.33f, rings, segs);
    sim_plume_append_layer(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                           0.98f, 1.48f, 0.46f, 20.0f, 0.67f, rings, segs);
    sim_plume_append_layer(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                           1.04f, 1.92f, 0.82f, 26.5f, 1.00f, rings, segs);

    out_mesh->vertex_count = vc;
    out_mesh->index_count = ic;
    return true;
}

/* 3-Layer Parabolic 3D Bow-Shock & Trailing Plasma Wake Shell (local +Y = forward velocity,
 * stagnation bow shock at y = +0.18..0.0, sweeping back to y = -1.0 * len_scale):
 * Also drives the Mach 1.0 Prandtl-Glauert Transonic Vapor Cone with zero extra pipelines! */
static inline void sim_reentry_append_shell(SimVertex *verts, uint32_t *v_cnt,
                                            uint32_t *idxs, uint32_t *i_cnt,
                                            float r_scale, float len_back, float nose_lead,
                                            float layer_id, uint32_t rings, uint32_t segs) {
    uint32_t base = *v_cnt;
    for (uint32_t ry = 0; ry <= rings; ++ry) {
        float t = (float)ry / (float)rings;
        /* Smooth parabolic stagnation nose (t=0..0.22) flaring into hypersonic wake skirt (t=0.22..1.0) */
        float y = nose_lead - t * (nose_lead + len_back);
        float rad = r_scale * (powf(t, 0.48f) * (1.0f + 0.55f * t));
        if (ry == 0U) rad = 0.002f;

        float t_p = (t > 0.01f) ? (t - 0.01f) : 0.0f;
        float t_n = (t < 0.99f) ? (t + 0.01f) : 1.0f;
        float r_p = r_scale * (powf(t_p, 0.48f) * (1.0f + 0.55f * t_p));
        float r_n = r_scale * (powf(t_n, 0.48f) * (1.0f + 0.55f * t_n));
        float dy  = -(t_n - t_p) * (nose_lead + len_back);
        float dr  = r_n - r_p;
        float nl  = sqrtf(dy * dy + dr * dr + 1e-8f);
        float nr  = (-dy) / nl;
        float ny  = dr / nl;

        for (uint32_t ix = 0; ix <= segs; ++ix) {
            double a = 2.0 * SIM_PI * (double)ix / (double)segs;
            float sa = (float)sin(a), ca = (float)cos(a);
            SimVertex *v = &verts[(*v_cnt)++];
            v->pos[0] = rad * sa;
            v->pos[1] = y;
            v->pos[2] = rad * ca;
            v->normal[0] = nr * sa;
            v->normal[1] = ny;
            v->normal[2] = nr * ca;
            v->color[0] = t;
            v->color[1] = layer_id;
            v->color[2] = 1.0f;
        }
    }
    for (uint32_t ry = 0; ry < rings; ++ry) {
        for (uint32_t ix = 0; ix < segs; ++ix) {
            uint32_t v00 = base + ry * (segs + 1U) + ix;
            uint32_t v10 = base + (ry + 1U) * (segs + 1U) + ix;
            uint32_t v01 = v00 + 1U;
            uint32_t v11 = v10 + 1U;
            idxs[(*i_cnt)++] = v00; idxs[(*i_cnt)++] = v10; idxs[(*i_cnt)++] = v11;
            idxs[(*i_cnt)++] = v00; idxs[(*i_cnt)++] = v11; idxs[(*i_cnt)++] = v01;
        }
    }
}

static inline bool sim_vessel_build_reentry_mesh(SimMesh *out_mesh) {
    const uint32_t rings = 16;
    const uint32_t segs = 28;
    uint32_t max_v = 3U * (rings + 1U) * (segs + 1U);
    uint32_t max_i = 3U * rings * segs * 6U;
    out_mesh->vertices = (SimVertex *)calloc(max_v, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(max_i, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }
    uint32_t vc = 0, ic = 0;
    /* Layer 0 (0.0): Tight white-hot bow-shock standoff plasma layer */
    sim_reentry_append_shell(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                             1.06f, 4.2f, 0.22f, 0.0f, rings, segs);
    /* Layer 1 (0.5): Turbulent fiery orange-gold shock cocoon */
    sim_reentry_append_shell(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                             1.28f, 7.6f, 0.36f, 0.5f, rings, segs);
    /* Layer 2 (1.0): Long ionized magenta/cyan atmospheric plasma wake tail */
    sim_reentry_append_shell(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                             1.58f, 12.5f, 0.48f, 1.0f, rings, segs);
    out_mesh->vertex_count = vc;
    out_mesh->index_count = ic;
    return true;
}

/* Local 1:1 Coastal Spaceport Terrain Patch + Launchpad + Flame Trench + Runway (meters) */
static inline bool sim_vessel_build_launchpad_mesh(SimMesh *out_mesh) {
    out_mesh->vertices = (SimVertex *)calloc(12000, sizeof(SimVertex));
    out_mesh->indices = (uint32_t *)calloc(36000, sizeof(uint32_t));
    if (!out_mesh->vertices || !out_mesh->indices) {
        sim_mesh_free(out_mesh);
        return false;
    }

    uint32_t vc = 0, ic = 0;

    /* 1. Radial Coastal Terrain Mesh (24 km radius, rolling hills inland + beach + ocean to +Z East) */
    const uint32_t rad_rings = 20;
    const uint32_t ang_segs = 48;
    const float r_steps[21] = {
        0.0f, 55.0f, 95.0f, 160.0f, 260.0f, 420.0f, 650.0f, 950.0f, 1400.0f,
        2100.0f, 3200.0f, 4600.0f, 6400.0f, 8600.0f, 11200.0f, 14200.0f,
        17200.0f, 20000.0f, 22200.0f, 24000.0f, 26000.0f
    };

    uint32_t t_base = vc;
    for (uint32_t ir = 0; ir <= rad_rings; ++ir) {
        float rad = r_steps[ir];
        /* Curve outer terrain smoothly downward to match Earth's 6371 km curvature! */
        float curv_drop = -(rad * rad) / (2.0f * (float)SIM_EARTH_RADIUS_M);

        for (uint32_t ia = 0; ia <= ang_segs; ++ia) {
            double a = 2.0 * SIM_PI * (double)ia / (double)ang_segs;
            float x = rad * (float)cos(a); /* +X = North */
            float z = rad * (float)sin(a); /* +Z = East (downrange toward ocean) */

            /* Shoreline runs roughly along z = 720 m + gentle sinusoidal bay curve */
            float shore_z = 720.0f + 280.0f * sinf(x * 0.00055f) + 120.0f * cosf(x * 0.0014f);
            float flat_pad = 1.0f - sim_smoothstepf(140.0f, 420.0f, rad);

            float h = -1.25f;
            float cr = 0.22f, cg = 0.38f, cb = 0.16f;

            if (z > shore_z && rad > 260.0f) {
                /* Coastal ocean water (+Z East downrange) */
                float depth = sim_smoothstepf(0.0f, 1200.0f, z - shore_z);
                h = -1.8f;
                cr = sim_lerpf(0.07f, 0.03f, depth);
                cg = sim_lerpf(0.28f, 0.11f, depth);
                cb = sim_lerpf(0.46f, 0.30f, depth);
            } else if (z > shore_z - 160.0f && rad > 220.0f) {
                /* Sandy beach shoreline */
                h = -1.1f;
                cr = 0.66f; cg = 0.59f; cb = 0.42f;
            } else {
                /* Rolling green coastal plains & distant inland hills */
                float hill = (sinf(x * 0.00045f + 0.6f) * cosf(z * 0.00042f - 0.3f) +
                              0.45f * sinf(x * 0.0012f - z * 0.0009f)) * 42.0f;
                if (hill < 0.0f) hill *= 0.25f;
                h = -1.25f + hill * (1.0f - flat_pad);
                float elev_t = sim_clampf(hill / 45.0f, 0.0f, 1.0f);
                cr = sim_lerpf(0.18f, 0.30f, elev_t);
                cg = sim_lerpf(0.36f, 0.40f, elev_t);
                cb = sim_lerpf(0.14f, 0.18f, elev_t);
            }

            SimVertex *v = &out_mesh->vertices[vc++];
            v->pos[0] = x;
            v->pos[1] = h + curv_drop;
            v->pos[2] = z;
            v->normal[0] = 0.0f;
            v->normal[1] = 1.0f;
            v->normal[2] = 0.0f;
            v->color[0] = cr;
            v->color[1] = cg;
            v->color[2] = cb;
        }
    }

    for (uint32_t ir = 0; ir < rad_rings; ++ir) {
        for (uint32_t ia = 0; ia < ang_segs; ++ia) {
            uint32_t v00 = t_base + ir * (ang_segs + 1) + ia;
            uint32_t v10 = t_base + (ir + 1) * (ang_segs + 1) + ia;
            uint32_t v01 = v00 + 1;
            uint32_t v11 = v10 + 1;
            /* Outward +Y CCW winding */
            out_mesh->indices[ic++] = v00; out_mesh->indices[ic++] = v01; out_mesh->indices[ic++] = v11;
            out_mesh->indices[ic++] = v00; out_mesh->indices[ic++] = v11; out_mesh->indices[ic++] = v10;
        }
    }

    /* 2. Octagonal Concrete Pad Apron & Blast Perimeter */
    sim_mesh_append_frustum(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                            0.0f, -1.20f, 0.0f, 78.0f, 74.0f, 0.95f,
                            24, 0.44f, 0.45f, 0.46f, false);

    /* 3. Elevated Launch Mount + Flame Trench + Steel Blast Deflector */
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        -6.5f, -0.15f, 0.0f, 5.5f, 1.3f, 18.0f, 0.34f, 0.35f, 0.37f);
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                         6.5f, -0.15f, 0.0f, 5.5f, 1.3f, 18.0f, 0.34f, 0.35f, 0.37f);
    /* Dark scorched flame deflector ramp beneath nozzle */
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        0.0f, -0.55f, 0.0f, 7.6f, 0.55f, 18.5f, 0.16f, 0.17f, 0.18f);
    /* 4 Hold-Down Clamp Pedestals */
    for (int k = 0; k < 4; ++k) {
        double a = 0.25 * SIM_PI + 0.5 * SIM_PI * (double)k;
        float px = 4.9f * (float)cos(a);
        float pz = 4.9f * (float)sin(a);
        sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                            px, 1.2f, pz, 1.4f, 2.4f, 1.4f, 0.24f, 0.25f, 0.28f);
    }

    /* 4. Crawlerway Access Road & Spaceplane Runway Strip (2 km long, ready for Stage 6 SPH!) */
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        0.0f, -0.92f, -240.0f, 28.0f, 0.35f, 380.0f, 0.36f, 0.37f, 0.39f);
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        -380.0f, -0.95f, -350.0f, 1800.0f, 0.30f, 48.0f, 0.26f, 0.27f, 0.29f);
    /* VAB Assembly Building silhouette in the background (-Z West) */
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        -30.0f, 38.0f, -440.0f, 76.0f, 76.0f, 68.0f, 0.78f, 0.80f, 0.82f);
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        -30.0f, 36.0f, -405.5f, 24.0f, 68.0f, 2.0f, 0.20f, 0.22f, 0.26f);

    /* 5. Cryogenic LOX / Fuel Storage Tanks & Red-White Umbilical Service Tower */
    sim_mesh_append_frustum(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                            46.0f, -0.25f, -28.0f, 7.5f, 7.5f, 14.0f, 16, 0.88f, 0.90f, 0.92f, false);
    sim_mesh_append_frustum(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                            46.0f, -0.25f,  28.0f, 7.5f, 7.5f, 14.0f, 16, 0.88f, 0.90f, 0.92f, false);

    for (int f = 0; f < 7; ++f) {
        float cr = (f % 2 == 0) ? 0.78f : 0.88f;
        float cg = (f % 2 == 0) ? 0.18f : 0.88f;
        float cb = (f % 2 == 0) ? 0.14f : 0.90f;
        sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                            -16.0f, 4.8f + (float)f * 9.6f, 0.0f,
                            5.2f, 9.4f, 5.2f, cr, cg, cb);
    }
    /* Lightning mast atop service tower */
    sim_mesh_append_frustum(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                            -16.0f, 67.0f, 0.0f, 0.6f, 0.08f, 18.0f, 8, 0.72f, 0.74f, 0.78f, false);
    /* Crew access & umbilical swing arms */
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        -8.5f, 44.0f, 0.0f, 10.5f, 1.4f, 1.8f, 0.82f, 0.84f, 0.86f);
    sim_mesh_append_box(out_mesh->vertices, &vc, out_mesh->indices, &ic,
                        -9.0f, 24.0f, 0.0f, 9.5f, 1.1f, 1.4f, 0.68f, 0.70f, 0.74f);

    out_mesh->vertex_count = vc;
    out_mesh->index_count = ic;
    return true;
}

/* Builds live 3D predicted orbital trajectory LINE_LIST in camera-relative macro render units */
static inline uint32_t sim_vessel_fill_orbit_lines(const SimVessel *v, const SimSolarSystem *sys,
                                                   Vec3d cam_pos_m, double render_scale,
                                                   SimVertex *out_verts, uint32_t max_verts) {
    if (!v->orbit.valid || v->state != SIM_FLIGHT_FLYING) return 0;
    const SimCelestialBody *b = &sys->bodies[v->soi_body];
    uint32_t segs = 160;
    if (segs * 2 > max_verts) segs = max_verts / 2;

    bool suborbital = (v->orbit.pe_m < b->radius_m);
    float cr = v->orbit.is_hyperbolic ? 1.00f : (suborbital ? 0.98f : 0.18f);
    float cg = v->orbit.is_hyperbolic ? 0.55f : (suborbital ? 0.72f : 0.92f);
    float cb = v->orbit.is_hyperbolic ? 0.15f : (suborbital ? 0.22f : 1.00f);

    uint32_t cnt = 0;
    double ecc = v->orbit.ecc;
    double p_param = v->orbit.is_hyperbolic
                         ? (v->orbit.pe_m * (1.0 + ecc))
                         : (v->orbit.a_m * (1.0 - ecc * ecc));

    double nu_min = -SIM_PI;
    double nu_max = SIM_PI;
    if (v->orbit.is_hyperbolic) {
        double lim = acos(-1.0 / ecc) * 0.84;
        nu_min = -lim;
        nu_max = lim;
    }

    Vec3d prev_r = vec3d_make(0.0, 0.0, 0.0);
    bool has_prev = false;

    for (uint32_t i = 0; i <= segs; ++i) {
        double nu = nu_min + (nu_max - nu_min) * ((double)i / (double)segs);
        double denom = 1.0 + ecc * cos(nu);
        if (denom <= 0.02) { has_prev = false; continue; }
        double r = p_param / denom;
        if (r > b->soi_radius_m * 1.1) { has_prev = false; continue; }

        Vec3d rel_body = vec3d_add(vec3d_scale(v->orbit.p_hat, r * cos(nu)),
                                   vec3d_scale(v->orbit.q_hat, r * sin(nu)));
        Vec3d world_m = vec3d_add(b->pos_m, rel_body);
        Vec3d pos_r = vec3d_scale(vec3d_sub(world_m, cam_pos_m), render_scale);

        if (has_prev && cnt + 2 <= max_verts) {
            SimVertex *v0 = &out_verts[cnt++];
            SimVertex *v1 = &out_verts[cnt++];
            memset(v0, 0, sizeof(*v0));
            memset(v1, 0, sizeof(*v1));
            v0->pos[0] = (float)prev_r.x; v0->pos[1] = (float)prev_r.y; v0->pos[2] = (float)prev_r.z;
            v1->pos[0] = (float)pos_r.x;  v1->pos[1] = (float)pos_r.y;  v1->pos[2] = (float)pos_r.z;
            v0->color[0] = cr; v0->color[1] = cg; v0->color[2] = cb;
            v1->color[0] = cr; v1->color[1] = cg; v1->color[2] = cb;
        }
        prev_r = pos_r;
        has_prev = true;
    }
    return cnt;
}

/* ============================================================================
 * 2D HUD, 5x7 Bitmap Vector Font & KSP-Style NavBall Renderer
 * ============================================================================ */

static inline void sim_hud_tri(SimHudBatch *b,
                               float x0, float y0, float x1, float y1, float x2, float y2,
                               float r, float g, float bl, float a) {
    if (b->count + 3 > b->capacity) return;
    SimHudVertex *v = &b->verts[b->count];
    v[0].x = x0; v[0].y = y0; v[0].r = r; v[0].g = g; v[0].b = bl; v[0].a = a;
    v[1].x = x1; v[1].y = y1; v[1].r = r; v[1].g = g; v[1].b = bl; v[1].a = a;
    v[2].x = x2; v[2].y = y2; v[2].r = r; v[2].g = g; v[2].b = bl; v[2].a = a;
    b->count += 3;
}

static inline void sim_hud_rect_px(SimHudBatch *b, float win_w, float win_h,
                                   float x, float y, float w, float h,
                                   float r, float g, float bl, float a) {
    float x0 = (x / win_w) * 2.0f - 1.0f;
    float y0 = (y / win_h) * 2.0f - 1.0f;
    float x1 = ((x + w) / win_w) * 2.0f - 1.0f;
    float y1 = ((y + h) / win_h) * 2.0f - 1.0f;
    sim_hud_tri(b, x0, y0, x1, y0, x1, y1, r, g, bl, a);
    sim_hud_tri(b, x0, y0, x1, y1, x0, y1, r, g, bl, a);
}

static inline void sim_hud_line_px(SimHudBatch *b, float win_w, float win_h,
                                   float x0, float y0, float x1, float y1, float thick,
                                   float r, float g, float bl, float a) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 0.25f) return;
    float nx = (-dy / len) * (thick * 0.5f);
    float ny = ( dx / len) * (thick * 0.5f);

    float ax = ((x0 + nx) / win_w) * 2.0f - 1.0f, ay = ((y0 + ny) / win_h) * 2.0f - 1.0f;
    float bx = ((x1 + nx) / win_w) * 2.0f - 1.0f, by = ((y1 + ny) / win_h) * 2.0f - 1.0f;
    float cx = ((x1 - nx) / win_w) * 2.0f - 1.0f, cy = ((y1 - ny) / win_h) * 2.0f - 1.0f;
    float ex = ((x0 - nx) / win_w) * 2.0f - 1.0f, ey = ((y0 - ny) / win_h) * 2.0f - 1.0f;
    sim_hud_tri(b, ax, ay, bx, by, cx, cy, r, g, bl, a);
    sim_hud_tri(b, ax, ay, cx, cy, ex, ey, r, g, bl, a);
}

static inline void sim_hud_circle_px(SimHudBatch *b, float win_w, float win_h,
                                     float cx, float cy, float rad, int segs,
                                     float r, float g, float bl, float a) {
    float ncx = (cx / win_w) * 2.0f - 1.0f;
    float ncy = (cy / win_h) * 2.0f - 1.0f;
    for (int i = 0; i < segs; ++i) {
        double a0 = 2.0 * SIM_PI * (double)i / (double)segs;
        double a1 = 2.0 * SIM_PI * (double)(i + 1) / (double)segs;
        float x0 = ((cx + rad * (float)cos(a0)) / win_w) * 2.0f - 1.0f;
        float y0 = ((cy + rad * (float)sin(a0)) / win_h) * 2.0f - 1.0f;
        float x1 = ((cx + rad * (float)cos(a1)) / win_w) * 2.0f - 1.0f;
        float y1 = ((cy + rad * (float)sin(a1)) / win_h) * 2.0f - 1.0f;
        sim_hud_tri(b, ncx, ncy, x0, y0, x1, y1, r, g, bl, a);
    }
}

static inline void sim_hud_ring_px(SimHudBatch *b, float win_w, float win_h,
                                   float cx, float cy, float rad, float thick, int segs,
                                   float r, float g, float bl, float a) {
    for (int i = 0; i < segs; ++i) {
        double a0 = 2.0 * SIM_PI * (double)i / (double)segs;
        double a1 = 2.0 * SIM_PI * (double)(i + 1) / (double)segs;
        sim_hud_line_px(b, win_w, win_h,
                        cx + rad * (float)cos(a0), cy + rad * (float)sin(a0),
                        cx + rad * (float)cos(a1), cy + rad * (float)sin(a1),
                        thick, r, g, bl, a);
    }
}

/* Compact 5x7 uppercase/digit/symbol pixel font (each uint8 row uses low 5 bits, MSB=left) */
static inline void sim_hud_glyph_rows(char ch, uint8_t rows[7]) {
    static const uint8_t digits[10][7] = {
        {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, /* 0 */
        {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}, /* 1 */
        {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, /* 2 */
        {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E}, /* 3 */
        {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, /* 4 */
        {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}, /* 5 */
        {0x0E,0x10,0x1E,0x11,0x11,0x11,0x0E}, /* 6 */
        {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}, /* 7 */
        {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, /* 8 */
        {0x0E,0x11,0x11,0x0F,0x01,0x02,0x1C}  /* 9 */
    };
    static const uint8_t letters[26][7] = {
        {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}, /* A */
        {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}, /* B */
        {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}, /* C */
        {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}, /* D */
        {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}, /* E */
        {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}, /* F */
        {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}, /* G */
        {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}, /* H */
        {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}, /* I */
        {0x07,0x02,0x02,0x02,0x02,0x12,0x0C}, /* J */
        {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, /* K */
        {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}, /* L */
        {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}, /* M */
        {0x11,0x19,0x15,0x13,0x11,0x11,0x11}, /* N */
        {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, /* O */
        {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, /* P */
        {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}, /* Q */
        {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}, /* R */
        {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}, /* S */
        {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}, /* T */
        {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}, /* U */
        {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}, /* V */
        {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}, /* W */
        {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}, /* X */
        {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}, /* Y */
        {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}  /* Z */
    };
    memset(rows, 0, 7);
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
    if (ch >= '0' && ch <= '9') {
        memcpy(rows, digits[ch - '0'], 7);
    } else if (ch >= 'A' && ch <= 'Z') {
        memcpy(rows, letters[ch - 'A'], 7);
    } else if (ch == '.') {
        rows[5] = 0x06; rows[6] = 0x06;
    } else if (ch == ':') {
        rows[2] = 0x04; rows[5] = 0x04;
    } else if (ch == '-') {
        rows[3] = 0x0E;
    } else if (ch == '+') {
        rows[1] = 0x04; rows[2] = 0x04; rows[3] = 0x1F; rows[4] = 0x04; rows[5] = 0x04;
    } else if (ch == '/') {
        rows[0] = 0x01; rows[1] = 0x02; rows[2] = 0x02; rows[3] = 0x04; rows[4] = 0x08; rows[5] = 0x08; rows[6] = 0x10;
    } else if (ch == '%') {
        rows[0] = 0x19; rows[1] = 0x1A; rows[2] = 0x02; rows[3] = 0x04; rows[4] = 0x08; rows[5] = 0x0B; rows[6] = 0x13;
    } else if (ch == '|') {
        for (int i = 0; i < 7; ++i) rows[i] = 0x04;
    } else if (ch == '[') {
        rows[0] = 0x0E; rows[6] = 0x0E;
        for (int i = 1; i < 6; ++i) rows[i] = 0x08;
    } else if (ch == ']') {
        rows[0] = 0x0E; rows[6] = 0x0E;
        for (int i = 1; i < 6; ++i) rows[i] = 0x02;
    }
}

static inline void sim_hud_text_px(SimHudBatch *b, float win_w, float win_h,
                                   float x, float y, float scale,
                                   float r, float g, float bl, float a,
                                   const char *text) {
    float cx = x;
    while (*text) {
        uint8_t rows[7];
        sim_hud_glyph_rows(*text, rows);
        for (int ry = 0; ry < 7; ++ry) {
            uint8_t bits = rows[ry];
            for (int rx = 0; rx < 5; ++rx) {
                if (bits & (1U << (4 - rx))) {
                    sim_hud_rect_px(b, win_w, win_h,
                                    cx + (float)rx * scale, y + (float)ry * scale,
                                    scale, scale, r, g, bl, a);
                }
            }
        }
        cx += 6.0f * scale;
        text++;
    }
}

/* Projects a world direction onto the 2D NavBall face (returns false if on back hemisphere) */
static inline bool sim_navball_project(const SimVessel *v, Vec3d dir_world,
                                       float cx, float cy, float rad,
                                       float *out_x, float *out_y) {
    Vec3d d = vec3d_norm(dir_world);
    if (vec3d_len(d) < 0.5) return false;
    Vec3d loc = quatd_rotate_vec3(sim_quatd_conj(v->att), d);
    /* Vessel +Y is forward (out of NavBall toward viewer), +X is right, +Z is down on ball */
    if (loc.y < -0.05) return false;
    double px = loc.x;
    double py = loc.z;
    double len = sqrt(px * px + py * py);
    if (len > 0.96) {
        px *= 0.96 / len;
        py *= 0.96 / len;
    }
    *out_x = cx + (float)px * rad;
    *out_y = cy + (float)py * rad;
    return true;
}

static inline void sim_hud_build(SimHudBatch *b, const SimVessel *v, const SimSolarSystem *sys,
                                 float win_w, float win_h, double fps,
                                 bool map_mode, bool show_help) {
    b->count = 0;
    if (win_w < 320.0f || win_h < 200.0f) return;

    const SimCelestialBody *body = &sys->bodies[v->soi_body];
    float sc = (win_h >= 900.0f) ? 2.2f : 1.8f;

    /* 1. Top Telemetry Bar */
    sim_hud_rect_px(b, win_w, win_h, 12.0f, 10.0f, win_w - 24.0f, 44.0f, 0.04f, 0.06f, 0.11f, 0.78f);
    sim_hud_rect_px(b, win_w, win_h, 12.0f, 52.0f, win_w - 24.0f, 2.0f,  0.18f, 0.62f, 0.92f, 0.85f);

    char alt_s[32], ap_s[32], pe_s[32];
    if (v->altitude_m >= 1.0e5) {
        snprintf(alt_s, sizeof(alt_s), "%.1f KM", v->altitude_m * 1.0e-3);
    } else {
        snprintf(alt_s, sizeof(alt_s), "%.0f M", v->altitude_m);
    }

    double ap_alt = (v->orbit.valid && !v->orbit.is_hyperbolic) ? (v->orbit.ap_m - body->radius_m) : -1.0;
    double pe_alt = v->orbit.valid ? (v->orbit.pe_m - body->radius_m) : -1.0;
    if (v->orbit.is_hyperbolic) {
        snprintf(ap_s, sizeof(ap_s), "ESC");
    } else if (ap_alt > 0.0) {
        snprintf(ap_s, sizeof(ap_s), "%.1f KM", ap_alt * 1.0e-3);
    } else {
        snprintf(ap_s, sizeof(ap_s), "---");
    }
    if (v->orbit.valid && pe_alt > -body->radius_m * 0.5) {
        snprintf(pe_s, sizeof(pe_s), "%.1f KM", pe_alt * 1.0e-3);
    } else {
        snprintf(pe_s, sizeof(pe_s), "---");
    }

    bool use_orb_vel = (v->altitude_m > body->atmo_height_m * 0.75 || body->atmo_height_m < 1.0);
    double disp_v = use_orb_vel ? v->orb_speed_mps : v->surf_speed_mps;

    int met_h = (int)(v->met_s / 3600.0);
    int met_m = ((int)(v->met_s / 60.0)) % 60;
    int met_s = ((int)v->met_s) % 60;

    char line1[160];
    snprintf(line1, sizeof(line1), "SOI:%s | ALT:%s | %s:%.0f M/S | AP:%s | PE:%s",
             body->name, alt_s, use_orb_vel ? "ORB" : "SRF", disp_v, ap_s, pe_s);
    sim_hud_text_px(b, win_w, win_h, 24.0f, 18.0f, sc, 0.88f, 0.96f, 1.00f, 1.0f, line1);

    char line2[160];
    const char *st_str = (v->state == SIM_FLIGHT_LANDED) ? "PAD"
                       : ((v->state == SIM_FLIGHT_CRASHED) ? "CRASH"
                       : (v->on_rails ? "RAILS" : "FLY"));
    snprintf(line2, sizeof(line2), "%s | MET T+%02d:%02d:%02d | WARP:%.0fX%s | Q:%.1f KPA | %s | %.0f FPS",
             v->bp.name, met_h, met_m, met_s,
             sim_solar_current_warp(sys), sys->paused ? " PAUSE" : "",
             v->dyn_pressure_pa * 1.0e-3,
             map_mode ? "MAP" : st_str,
             fps);
    sim_hud_text_px(b, win_w, win_h, 24.0f, 36.0f, sc * 0.82f, 0.60f, 0.84f, 0.96f, 0.95f, line2);

    /* 2. Bottom-Left Panel: Throttle Bar & Stage / Fuel / Delta-V Telemetry */
    float px = 14.0f;
    float py = win_h - 178.0f;
    sim_hud_rect_px(b, win_w, win_h, px, py, 268.0f, 164.0f, 0.04f, 0.06f, 0.11f, 0.80f);
    sim_hud_rect_px(b, win_w, win_h, px, py, 268.0f, 2.0f,   0.18f, 0.62f, 0.92f, 0.85f);

    /* Vertical Throttle Gauge */
    float tx = px + 14.0f, ty = py + 24.0f, tw = 20.0f, th = 114.0f;
    sim_hud_rect_px(b, win_w, win_h, tx, ty, tw, th, 0.12f, 0.15f, 0.22f, 0.95f);
    float fill_h = th * (float)v->throttle;
    if (fill_h > 0.5f) {
        float tr = (v->throttle > 0.85) ? 1.00f : 0.96f;
        float tg = (v->throttle > 0.85) ? 0.42f : 0.72f;
        sim_hud_rect_px(b, win_w, win_h, tx + 2.0f, ty + th - fill_h, tw - 4.0f, fill_h, tr, tg, 0.14f, 0.98f);
    }
    sim_hud_text_px(b, win_w, win_h, tx - 2.0f, py + 10.0f, 1.35f, 0.95f, 0.82f, 0.40f, 1.0f, "THR");
    char thr_pct[16];
    snprintf(thr_pct, sizeof(thr_pct), "%3.0f%%", v->throttle * 100.0);
    sim_hud_text_px(b, win_w, win_h, tx - 4.0f, ty + th + 6.0f, 1.35f, 0.95f, 0.85f, 0.50f, 1.0f, thr_pct);

    /* Stage Info & Fuel Bars */
    float sx = px + 50.0f;
    char stg_hdr[64];
    snprintf(stg_hdr, sizeof(stg_hdr), "STG %d/%d  %s",
             v->current_stage + 1, v->bp.stage_count,
             v->stage_ignited ? "ENG ON" : "SAFE");
    sim_hud_text_px(b, win_w, win_h, sx, py + 12.0f, 1.6f,
                    v->stage_ignited ? 0.35f : 0.95f,
                    v->stage_ignited ? 0.96f : 0.75f,
                    0.45f, 1.0f, stg_hdr);

    int32_t cs = v->current_stage;
    double fuel_frac = (v->bp.stage_fuel_cap_kg[cs] > 1.0)
                           ? (v->stage_fuel_kg[cs] / v->bp.stage_fuel_cap_kg[cs])
                           : 0.0;
    sim_hud_rect_px(b, win_w, win_h, sx, py + 34.0f, 200.0f, 16.0f, 0.12f, 0.15f, 0.22f, 0.95f);
    if (fuel_frac > 0.001) {
        float fc_r = (fuel_frac < 0.15) ? 0.96f : 0.22f;
        float fc_g = (fuel_frac < 0.15) ? 0.30f : 0.86f;
        float fc_b = (fuel_frac < 0.15) ? 0.18f : 0.42f;
        sim_hud_rect_px(b, win_w, win_h, sx + 2.0f, py + 36.0f, 196.0f * (float)fuel_frac, 12.0f, fc_r, fc_g, fc_b, 0.98f);
    }

    char stat_buf[64];
    snprintf(stat_buf, sizeof(stat_buf), "FUEL: %3.0f%%  TWR: %.2f", fuel_frac * 100.0, v->current_twr);
    sim_hud_text_px(b, win_w, win_h, sx, py + 58.0f, 1.45f, 0.86f, 0.92f, 0.98f, 1.0f, stat_buf);

    snprintf(stat_buf, sizeof(stat_buf), "STG DV: %5.0f M/S", v->stage_dv_mps);
    sim_hud_text_px(b, win_w, win_h, sx, py + 78.0f, 1.45f, 0.55f, 0.92f, 0.98f, 1.0f, stat_buf);

    snprintf(stat_buf, sizeof(stat_buf), "TOT DV: %5.0f M/S", v->total_dv_mps);
    sim_hud_text_px(b, win_w, win_h, sx, py + 98.0f, 1.45f, 0.45f, 0.86f, 0.96f, 1.0f, stat_buf);

    snprintf(stat_buf, sizeof(stat_buf), "MASS: %.1f T  G: %.1f", v->current_mass_kg * 1.0e-3, v->g_force);
    sim_hud_text_px(b, win_w, win_h, sx, py + 118.0f, 1.45f, 0.78f, 0.84f, 0.92f, 1.0f, stat_buf);

    snprintf(stat_buf, sizeof(stat_buf), "SAS:%s  V/S:%+.0f",
             v->sas_damp ? "ON " : "OFF", v->vert_speed_mps);
    sim_hud_text_px(b, win_w, win_h, sx, py + 138.0f, 1.45f,
                    v->sas_damp ? 0.32f : 0.92f,
                    v->sas_damp ? 0.95f : 0.46f,
                    0.42f, 1.0f, stat_buf);

    /* 3. Bottom-Center KSP-Style 3D Projected NavBall */
    float nb_r = sim_clampf(win_h * 0.115f, 64.0f, 96.0f);
    float nb_cx = win_w * 0.5f;
    float nb_cy = win_h - nb_r - 22.0f;

    /* Outer bezel */
    sim_hud_circle_px(b, win_w, win_h, nb_cx, nb_cy, nb_r + 6.0f, 36, 0.08f, 0.10f, 0.15f, 0.92f);
    sim_hud_circle_px(b, win_w, win_h, nb_cx, nb_cy, nb_r, 36, 0.10f, 0.24f, 0.42f, 0.98f);

    /* Rasterize NavBall sky/ground hemispheres in body-local frame (clean 3D orientation!) */
    Vec3d east, north, up;
    sim_vessel_enu_basis(v, sys, &east, &north, &up);
    Quatd inv_att = sim_quatd_conj(v->att);
    Vec3d up_loc = quatd_rotate_vec3(inv_att, up);

    const int grid = 16;
    float cell = (nb_r * 2.0f) / (float)grid;
    for (int gy = 0; gy < grid; ++gy) {
        for (int gx = 0; gx < grid; ++gx) {
            float u = (((float)gx + 0.5f) / (float)grid) * 2.0f - 1.0f;
            float w = (((float)gy + 0.5f) / (float)grid) * 2.0f - 1.0f;
            float d2 = u * u + w * w;
            if (d2 > 0.94f) continue;

            float y_fwd = sqrtf(1.0f - d2);
            /* Body-local point on unit sphere: (u, y_fwd, w) */
            double elev = (double)u * up_loc.x + (double)y_fwd * up_loc.y + (double)w * up_loc.z;
            float shade = 0.65f + 0.35f * y_fwd;
            float cr, cg, cb;
            if (elev >= 0.0) {
                /* Sky hemisphere (KSP blue) */
                cr = 0.14f * shade;
                cg = 0.48f * shade;
                cb = 0.84f * shade;
            } else {
                /* Ground hemisphere (KSP ochre-brown) */
                cr = 0.62f * shade;
                cg = 0.36f * shade;
                cb = 0.14f * shade;
            }
            /* Horizon highlight band */
            if (fabs(elev) < 0.06) {
                cr = 0.92f; cg = 0.94f; cb = 0.96f;
            }

            float rx = nb_cx + u * nb_r - cell * 0.52f;
            float ry = nb_cy + w * nb_r - cell * 0.52f;
            sim_hud_rect_px(b, win_w, win_h, rx, ry, cell * 1.04f, cell * 1.04f, cr, cg, cb, 0.96f);
        }
    }

    /* NavBall compass & horizon ring */
    sim_hud_ring_px(b, win_w, win_h, nb_cx, nb_cy, nb_r, 2.5f, 36, 0.58f, 0.66f, 0.78f, 0.95f);

    /* Cardinal North/East/South/West ticks on NavBall */
    Vec3d card_dirs[4] = { north, east, vec3d_scale(north, -1.0), vec3d_scale(east, -1.0) };
    const char *card_lbl[4] = { "N", "E", "S", "W" };
    for (int i = 0; i < 4; ++i) {
        float mx, my;
        if (sim_navball_project(v, card_dirs[i], nb_cx, nb_cy, nb_r * 0.90f, &mx, &my)) {
            float cr = (i == 0) ? 1.00f : 0.95f;
            float cg = (i == 0) ? 0.30f : 0.95f;
            float cb = (i == 0) ? 0.25f : 0.95f;
            sim_hud_text_px(b, win_w, win_h, mx - 4.0f, my - 5.0f, 1.3f, cr, cg, cb, 1.0f, card_lbl[i]);
        }
    }

    /* Prograde (green circle + fins) & Retrograde (green circle + X) markers */
    Vec3d vel_ref = use_orb_vel ? v->rel_vel_mps : v->surf_vel_mps;
    if (vec3d_len(vel_ref) > 1.0) {
        float mx, my;
        if (sim_navball_project(v, vel_ref, nb_cx, nb_cy, nb_r * 0.88f, &mx, &my)) {
            sim_hud_ring_px(b, win_w, win_h, mx, my, 7.0f, 2.0f, 12, 0.52f, 1.00f, 0.16f, 1.0f);
            sim_hud_line_px(b, win_w, win_h, mx - 12.0f, my, mx - 7.0f, my, 2.0f, 0.52f, 1.00f, 0.16f, 1.0f);
            sim_hud_line_px(b, win_w, win_h, mx + 7.0f, my, mx + 12.0f, my, 2.0f, 0.52f, 1.00f, 0.16f, 1.0f);
            sim_hud_line_px(b, win_w, win_h, mx, my - 12.0f, mx, my - 7.0f, 2.0f, 0.52f, 1.00f, 0.16f, 1.0f);
        }
        if (sim_navball_project(v, vec3d_scale(vel_ref, -1.0), nb_cx, nb_cy, nb_r * 0.88f, &mx, &my)) {
            sim_hud_ring_px(b, win_w, win_h, mx, my, 7.0f, 2.0f, 12, 0.52f, 1.00f, 0.16f, 1.0f);
            sim_hud_line_px(b, win_w, win_h, mx - 6.0f, my - 6.0f, mx + 6.0f, my + 6.0f, 2.0f, 0.52f, 1.00f, 0.16f, 1.0f);
            sim_hud_line_px(b, win_w, win_h, mx - 6.0f, my + 6.0f, mx + 6.0f, my - 6.0f, 2.0f, 0.52f, 1.00f, 0.16f, 1.0f);
        }
    }

    /* Normal / Anti-Normal markers (magenta) */
    if (v->orbit.valid) {
        float mx, my;
        if (sim_navball_project(v, v->orbit.h_hat, nb_cx, nb_cy, nb_r * 0.88f, &mx, &my)) {
            sim_hud_ring_px(b, win_w, win_h, mx, my, 5.5f, 2.0f, 3, 0.92f, 0.28f, 0.96f, 1.0f);
        }
        if (sim_navball_project(v, vec3d_scale(v->orbit.h_hat, -1.0), nb_cx, nb_cy, nb_r * 0.88f, &mx, &my)) {
            sim_hud_ring_px(b, win_w, win_h, mx, my, 5.5f, 2.0f, 3, 0.68f, 0.18f, 0.72f, 1.0f);
        }
    }

    /* Center fixed orange spacecraft nose reticle (- v -) */
    sim_hud_line_px(b, win_w, win_h, nb_cx - 18.0f, nb_cy, nb_cx - 6.0f, nb_cy, 2.8f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_line_px(b, win_w, win_h, nb_cx - 6.0f,  nb_cy, nb_cx,        nb_cy + 7.0f, 2.8f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_line_px(b, win_w, win_h, nb_cx,         nb_cy + 7.0f, nb_cx + 6.0f, nb_cy, 2.8f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_line_px(b, win_w, win_h, nb_cx + 6.0f,  nb_cy, nb_cx + 18.0f, nb_cy, 2.8f, 1.00f, 0.58f, 0.08f, 1.0f);
    sim_hud_rect_px(b, win_w, win_h, nb_cx - 2.0f, nb_cy - 2.0f, 4.0f, 4.0f, 1.00f, 0.85f, 0.25f, 1.0f);

    /* Digital Heading & Pitch box under NavBall */
    char hdg_buf[48];
    snprintf(hdg_buf, sizeof(hdg_buf), "HDG %03.0f  PIT %+03.0f", v->heading_deg, v->pitch_deg);
    sim_hud_rect_px(b, win_w, win_h, nb_cx - 88.0f, win_h - 20.0f, 176.0f, 17.0f, 0.04f, 0.06f, 0.11f, 0.88f);
    sim_hud_text_px(b, win_w, win_h, nb_cx - 78.0f, win_h - 17.0f, 1.45f, 0.96f, 0.84f, 0.35f, 1.0f, hdg_buf);

    /* 4. Compact Controls Panel (Top-Right, toggle with H) */
    if (show_help) {
        float hx = win_w - 252.0f;
        float hy = 66.0f;
        sim_hud_rect_px(b, win_w, win_h, hx, hy, 238.0f, 166.0f, 0.04f, 0.06f, 0.11f, 0.72f);
        sim_hud_rect_px(b, win_w, win_h, hx, hy, 238.0f, 2.0f,   0.18f, 0.62f, 0.92f, 0.75f);
        const char *help_lines[9] = {
            "SPACE : STAGE / IGNITE",
            "Z / X : FULL / CUT THR",
            "SHFT/CTL : THROTTLE",
            "WASDQE : PITCH YAW ROLL",
            "T : SAS DAMP  M : MAP",
            "F1-F3 : ROCKET PRESET",
            "F6:PAD F7:LEO F8:MOON",
            ", / . : WARP  P : PAUSE",
            "H : HIDE HUD  G : ATMO"
        };
        for (int i = 0; i < 9; ++i) {
            sim_hud_text_px(b, win_w, win_h, hx + 10.0f, hy + 10.0f + (float)i * 17.0f,
                            1.35f, 0.78f, 0.88f, 0.96f, 0.95f, help_lines[i]);
        }
    }
}

#endif /* SIM_VESSEL_H */
