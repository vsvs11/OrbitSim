#ifndef SIM_WORLD_H
#define SIM_WORLD_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_vessel.h"
#include "sim_craft_gfx.h"
#include "sim_jobs.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_WORLD_NAME_MAX     48U
#define SIM_WORLD_MAX_VESSELS  64U
#define SIM_WORLD_MAX_SITES    64U
#define SIM_WORLD_MAX_PARTICLES 1024U
#define SIM_RCS_NOZZLE_COUNT   16U
#define SIM_WORLD_SAVE_MAGIC   0x444C574FU /* "OWLD" */
#define SIM_WORLD_SAVE_VERSION 8U

typedef enum {
    SIM_MISSION_MOON_ROVER = 0,   /* Lunokhod-X1 + parked Selena-2 Lander on Moon */
    SIM_MISSION_MARS_ROVER,       /* Perseverance-X + Mars Lander on Red Planet */
    SIM_MISSION_ISS_LEO,          /* International Space Station (408 km) + Crew Ship */
    SIM_MISSION_LUNAR_GATEWAY,    /* Lunar Gateway Station (120 km) + Selena-2 Lander */
    SIM_MISSION_APOLLO_DESCENT,   /* Selena-2 Lander at 15 km over Moon craters */
    SIM_MISSION_MARS_FLYBY,       /* Low 25 km orbital pass over Martian canyons */
    SIM_MISSION_EUROPA_ROVER,     /* Cryo-Rover on Jupiter's icy moon Europa */
    SIM_MISSION_EARTH_PAD,        /* Heavy Selena-2 launchpad rollout on Earth */
    SIM_MISSION_STARSHIP_PAD,     /* Stainless-steel Starship-Heavy on Earth pad */
    SIM_MISSION_SOYUZ_ISS,        /* Soyuz-MS on Earth pad + ISS overhead at 408 km */
    SIM_MISSION_APOLLO15_LRV,     /* Apollo 15: 4x4 LRV Moon Buggy + Landed LM Falcon + CSM Orbit */
    SIM_MISSION_APOLLO11_SATURN,  /* Apollo 11: Saturn V (Lunar-V) Heavy Rollout on Earth Pad */
    SIM_MISSION_APOLLO13_RETURN,  /* Apollo 13: CSM Odyssey Atmospheric Reentry & Parachute Recovery */
    SIM_MISSION_APOLLO17_VALLEY,  /* Apollo 17: LRV-3 + LM Challenger at Taurus-Littrow Crater Valley */
    SIM_MISSION_COUNT
} SimMissionId;

typedef enum {
    SIM_ENTITY_VESSEL = 0,
    SIM_ENTITY_STAGE_DEBRIS,
    SIM_ENTITY_BOOSTER_DEBRIS,
    SIM_ENTITY_FAIRING_DEBRIS,
    SIM_ENTITY_WRECK_DEBRIS,
    SIM_ENTITY_ROCK_DEBRIS,
    SIM_ENTITY_CHUTE_DEBRIS
} SimEntityKind;

typedef enum {
    SIM_PARTICLE_PYRO_SMOKE = 0,
    SIM_PARTICLE_PYRO_SPARK,
    SIM_PARTICLE_RCS_GAS,
    SIM_PARTICLE_LAUNCH_SMOKE,
    SIM_PARTICLE_IMPACT_DEBRIS,
    SIM_PARTICLE_REENTRY_PLASMA
} SimParticleKind;

/* Honest RCS state: 4 upper + 4 lower 2-axis thrusters + MonoPropellant tank */
typedef struct {
    bool enabled;
    double monoprop_kg;
    double monoprop_cap_kg;
    double thruster_n;     /* Force per individual thruster (N) */
    double isp_s;          /* Specific impulse (s), default ~240 s */
    /* Live firing intensity [0..1] for 16 logical jets (for rendering & particles):
     * 0..3:  +X/-X/+Z/-Z upper quad | 4..7: +X/-X/+Z/-Z lower quad
     * 8..11: +Y/-Y fore/aft quads   | 12..15: roll CW/CCW pairs */
    float jet_fire[SIM_RCS_NOZZLE_COUNT];
} SimRcsState;

/* Pilot / GNC control input for the currently focused vessel */
typedef struct {
    double pitch;          /* W/S [-1..1] */
    double yaw;            /* A/D [-1..1] */
    double roll;           /* Q/E [-1..1] */
    double trans_x;        /* RCS lateral L/J [-1..1] */
    double trans_y;        /* RCS fore/aft H/N [-1..1] */
    double trans_z;        /* RCS dorsal/ventral I/K [-1..1] */
} SimControlInput;

typedef struct {
    bool active;
    uint32_t id;
    char name[SIM_WORLD_NAME_MAX];
    char bp_name_storage[SIM_WORLD_NAME_MAX]; /* Persistent backing for vessel.bp.name */
    SimEntityKind kind;
    SimVessel vessel;
    SimTvcState tvc;
    SimRcsState rcs;
    double age_s;
} SimWorldEntity;

typedef struct {
    bool active;
    int32_t body_idx;
    double lat_rad;
    double lon_rad;
    float radius_m;
    float depth_m;
    float rim_h_m;
    double ut_s;
    bool is_crater;
    char label[32];
} SimSurfaceSite;

/* Double-precision SOI-relative particle (zero jitter at orbital velocities) */
typedef struct {
    bool active;
    SimParticleKind kind;
    int32_t soi_body;
    Vec3d rel_pos_m;
    Vec3d rel_vel_mps;
    float size_m;
    float grow_rate;
    float age_s;
    float max_age_s;
    float color[4];
} SimParticle;

typedef struct {
    char name[SIM_WORLD_NAME_MAX];
    uint32_t next_entity_id;
    uint32_t rng_state;

    SimSolarSystem solar;

    SimWorldEntity entities[SIM_WORLD_MAX_VESSELS];
    int32_t active_idx;
    int32_t target_idx;

    SimSurfaceSite sites[SIM_WORLD_MAX_SITES];
    uint32_t site_count;

    SimParticle particles[SIM_WORLD_MAX_PARTICLES];
    uint32_t particle_cursor;
    uint32_t active_particle_count;

    double cam_shake_amp;
    uint32_t collision_count;

    /* Stage 6 difficulty & WAV sound event counters */
    int32_t difficulty;              /* 0 = EASY, 1 = NORMAL, 2 = HARD */
    uint32_t stage_event_count;      /* Incremented on pyrobolt stage/decoupler separation */
    uint32_t chute_event_count;      /* Incremented on parachute arm/reef/deploy */
    uint32_t explosion_event_count;  /* Incremented on impact/thermal explosion */
} SimWorld;

/* Initializes a fresh independent world with a vessel spawned on Earth launchpad */
void sim_world_init(SimWorld *w, const char *world_name, int32_t initial_preset_idx);
void sim_world_load_mission(SimWorld *w, SimMissionId mission);
int32_t sim_world_spawn_rover(SimWorld *w, int32_t body_idx, uint8_t rover_variant,
                              double lat_rad, double lon_rad, double heading_rad,
                              const char *custom_name, bool make_active);
int32_t sim_world_spawn_station(SimWorld *w, int32_t body_idx, double alt_m,
                                uint8_t station_variant, double angle_offset_rad,
                                const char *custom_name, bool make_active);

/* Returns pointer to currently controlled entity (or NULL if none active) */
SimWorldEntity *sim_world_active(SimWorld *w);
const SimWorldEntity *sim_world_active_const(const SimWorld *w);

/* Returns pointer to selected target entity (or NULL if target_idx < 0) */
const SimWorldEntity *sim_world_target_const(const SimWorld *w);

/* Updates world difficulty (0=EASY, 1=NORMAL, 2=HARD) and applies to all active entities */
void sim_world_set_difficulty(SimWorld *w, int32_t difficulty);

/* Spawns a new vessel (preset or custom VAB/SPH blueprint) on pad or in orbit, returns slot or -1 */
int32_t sim_world_spawn_on_pad(SimWorld *w, int32_t body_idx, int32_t preset_idx,
                               const char *custom_name, bool make_active);
int32_t sim_world_spawn_blueprint(SimWorld *w, int32_t body_idx, const SimCraftBlueprint *bp,
                                  const char *custom_name, bool make_active);
int32_t sim_world_spawn_in_orbit(SimWorld *w, int32_t body_idx, double alt_m, int32_t preset_idx,
                                 const char *custom_name, bool make_active);

/* Focus switching & target selection across all world entities */
bool sim_world_switch_active(SimWorld *w, int32_t entity_idx);
int32_t sim_world_cycle_active(SimWorld *w, int32_t delta, bool include_debris);
bool sim_world_set_target(SimWorld *w, int32_t entity_idx);
uint32_t sim_world_count_active(const SimWorld *w);

/* Real physical staging: ignites engine OR physically separates spent core/boosters as independent
 * debris entities with pyrobolt impulse, momentum conservation, and smoke/spark particle burst */
int32_t sim_world_stage_active(SimWorld *w);

/* Fires a specific decoupler part on the active vessel (even out of staging order!),
 * separating everything below that stage as real physical debris with pyro smoke & sparks */
int32_t sim_world_decouple_part(SimWorld *w, int32_t part_idx);

/* Parachute, engine, TVC & fuel-dump Part Action Window commands on active vessel */
bool sim_world_deploy_chute_active(SimWorld *w);
bool sim_world_cut_chute_active(SimWorld *w);
void sim_world_toggle_engine_active(SimWorld *w);
void sim_world_toggle_tvc_active(SimWorld *w);
bool sim_world_dump_fuel_part(SimWorld *w, int32_t part_idx);

/* Records a crater or landing site on a celestial body */
int32_t sim_world_record_site(SimWorld *w, int32_t body_idx, double lat_rad, double lon_rad,
                              float radius_m, bool is_crater, const char *label);
int32_t sim_world_record_crater(SimWorld *w, int32_t body_idx, double lat_rad, double lon_rad,
                                float radius_m, float depth_m, float rim_h_m, const char *label);
void sim_world_sync_terrain_craters(const SimWorld *w);

/* Emits a particle into the fixed ring pool (zero dynamic allocation) */
void sim_world_emit_particle(SimWorld *w, SimParticleKind kind, int32_t soi_body,
                             Vec3d rel_pos_m, Vec3d rel_vel_mps,
                             float size_m, float grow_rate, float max_age_s,
                             float r, float g, float b, float a);

/* Steps solar system + parallel physics/TVC/RCS for all entities via SimJobSystem + particles */
void sim_world_step(SimWorld *w, SimJobSystem *jobs, double dt_real_s,
                    const SimControlInput *input);

/* Saves/loads independent world to <base_dir>/<sanitized_name>/world.dat */
bool sim_world_save(const SimWorld *w, const char *base_dir);
bool sim_world_load(SimWorld *w, const char *base_dir, const char *world_name);

/* Lists saved world directory names under <base_dir> (returns count found) */
uint32_t sim_world_list_saved(const char *base_dir,
                              char out_names[][SIM_WORLD_NAME_MAX],
                              uint32_t max_out);

#endif /* SIM_WORLD_H */
