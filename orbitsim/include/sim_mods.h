#ifndef SIM_MODS_H
#define SIM_MODS_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_gfx_proc.h"
#include "sim_vessel.h"
#include "sim_craft_gfx.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_MODS_MAX_MODS       32U
#define SIM_MODS_MAX_PACKS      16U
#define SIM_MODS_MAX_PARTS      128U
#define SIM_MODS_MAX_BODIES     16U
#define SIM_MODS_MAX_CRAFTS     48U
#define SIM_MODS_MAX_SOUNDS     32U
#define SIM_MODS_PATH_MAX       256U

/* ============================================================================
 * Stage 6 Modular Part Categories, Hull Skins & Extended Catalog Entries
 * Shared 1:1 between Stock Catalog, Mods (mods/<name>/parts/<id>.cfg) & VAB/SPH
 * ============================================================================ */

typedef enum {
    SIM_CAT_PODS = 0,         /* Capsules, probe cores, spaceplane cockpits */
    SIM_CAT_FUEL,             /* Propellant tanks (0.625..3.75m), MonoProp, Xenon, adapters */
    SIM_CAT_ENGINES,          /* Atmospheric/Cluster/Vacuum LFO, SRB, Ion, Turbojet */
    SIM_CAT_CONTROL,          /* Reaction wheels, RCS blocks, Docking ports */
    SIM_CAT_STRUCTURAL,       /* Decouplers, separators, trusses, fairings */
    SIM_CAT_AERO_GROUND,      /* Wings, elevons, fins, grid fins, airbrakes, legs, wheels */
    SIM_CAT_UTILITY_SCIENCE,  /* Parachutes, solar panels, RTG, batteries, antennas, lights, science */
    SIM_CAT_COUNT
} SimPartCategory;

typedef enum {
    SIM_SKIN_WHITE = 0,       /* Aerospace white thermal paint */
    SIM_SKIN_ORANGE,          /* Cryogenic spray-on foam (SLS / S-II) */
    SIM_SKIN_STEEL,           /* Brushed stainless steel */
    SIM_SKIN_GOLD_MLI,        /* Gold multi-layer insulation foil */
    SIM_SKIN_CARBON,          /* Dark carbon-composite */
    SIM_SKIN_COUNT
} SimPartSkin;

typedef struct {
    char id[32];
    char title[48];
    char desc[96];
    char mod_source[32];      /* "Stock" or mod directory name */
    SimPartCategory category;
    SimPartSkin default_skin;

    SimPartSpec spec;         /* Direct physics/geometry spec compatible with SimVessel */

    bool stack_attachable;
    bool radial_attachable;
    double monoprop_cap_kg;
    double xenon_cap_kg;
    double electric_cap_ec;
    double power_gen_w;       /* Solar panel / RTG output */
    double torque_knm;        /* Reaction wheel / pod attitude authority */
    double eject_force_kn;    /* Decoupler / separator ejection impulse */
    double lift_area_m2;      /* Wing / elevon / aero surface lift area */
    double chute_area_m2;     /* Parachute drag canopy area */

    bool is_jet_engine;
    bool is_ion_engine;
    bool is_docking_port;
    bool is_landing_gear;
    bool is_solar_panel;
    bool is_science;
    bool is_light;
    bool is_fairing;

    char custom_tex_path[SIM_MODS_PATH_MAX];
} SimPartCatalogEntry;

typedef struct {
    bool active;
    char id[32];
    char name[48];
    char mod_source[32];
    int32_t target_body_idx;  /* >=0 overrides existing SimBodyId; -1 = new modded body */
    int32_t parent_idx;
    SimSurfaceType surface_type;

    double radius_m;
    double mu_m3s2;
    double rot_period_s;
    double obliquity_deg;
    double atmo_height_m;

    double a_m;
    double ecc;
    double inc_deg;
    double lan_deg;
    double argp_deg;
    double m0_deg;

    float orbit_color[3];
    float atmo_rgb[3];
    float atmo_strength;

    char albedo_path[SIM_MODS_PATH_MAX];
    char normal_path[SIM_MODS_PATH_MAX];
    char clouds_path[SIM_MODS_PATH_MAX];
    char night_path[SIM_MODS_PATH_MAX];
} SimModBodyDef;

typedef struct {
    bool active;
    char name[48];
    char mod_source[32];      /* "User" or mod name */
    char file_path[SIM_MODS_PATH_MAX];
    bool is_sph;              /* false = VAB rocket, true = SPH spaceplane */
} SimModCraftEntry;

typedef struct {
    bool active;
    char event_key[32];       /* e.g. "engine_roar", "explosion", "chute_open", "ambient" */
    char mod_source[32];
    char file_path[SIM_MODS_PATH_MAX];
} SimModSoundEntry;

typedef struct {
    bool present;
    bool enabled;
    char name[48];
    char version[24];
    char author[48];
    char description[96];
    char dir_path[SIM_MODS_PATH_MAX];

    uint32_t parts_loaded;
    uint32_t bodies_loaded;
    uint32_t crafts_loaded;
    uint32_t sounds_loaded;
} SimModInfo;

typedef struct {
    float accent_rgb[3];
    float bg_rgba[4];
    float text_rgb[3];
} SimUiTheme;

typedef struct {
    bool present;
    char name[48];
    char author[48];
    char description[96];
    char dir_path[SIM_MODS_PATH_MAX];

    SimUiTheme ui_theme;
    uint32_t planet_tex_count;
    bool has_skybox;
    bool has_craft_atlas;
} SimTexturePackInfo;

typedef struct {
    char mods_root[128];
    char packs_root[128];
    char crafts_root[128];

    SimModInfo mods[SIM_MODS_MAX_MODS];
    uint32_t mod_count;

    SimTexturePackInfo packs[SIM_MODS_MAX_PACKS];
    uint32_t pack_count;
    int32_t active_pack_idx;  /* -1 = Stock Procedural HD */

    SimPartCatalogEntry catalog[SIM_MODS_MAX_PARTS];
    uint32_t catalog_count;
    uint32_t stock_part_count;

    SimModBodyDef mod_bodies[SIM_MODS_MAX_BODIES];
    uint32_t mod_body_count;

    SimModCraftEntry crafts[SIM_MODS_MAX_CRAFTS];
    uint32_t craft_count;

    SimModSoundEntry sounds[SIM_MODS_MAX_SOUNDS];
    uint32_t sound_count;

    SimUiTheme active_ui_theme;
    bool tex_reload_pending;  /* Set true on texturepack change for hot GPU reload */
} SimModManager;

/* ============================================================================
 * Public API: Discovery, Catalog, Texturepacks, Image Loader & .craft I/O
 * ============================================================================ */

const char *sim_part_category_name(SimPartCategory cat);
const char *sim_part_skin_name(SimPartSkin skin);
void sim_part_skin_color(SimPartSkin skin, float out_rgb[3]);

/* Initializes manager, creates default stock catalog, scans mods/, texturepacks/, crafts/ */
void sim_mods_init(SimModManager *mgr,
                   const char *mods_dir,
                   const char *packs_dir,
                   const char *crafts_dir);

/* Re-scans directories and rebuilds merged Stock + enabled Mods catalog */
void sim_mods_rescan(SimModManager *mgr);

/* Rebuilds catalog, body overrides, craft list & sound overrides from enabled mods */
void sim_mods_rebuild_catalog(SimModManager *mgr);

/* Enables/disables a mod by index and immediately rebuilds catalog (flags tex_reload if needed) */
bool sim_mods_toggle_mod(SimModManager *mgr, uint32_t mod_idx);

/* Selects active texturepack (-1 = Stock Procedural HD) and flags tex_reload_pending */
bool sim_mods_select_pack(SimModManager *mgr, int32_t pack_idx);

/* Finds a part catalog entry by string ID (returns NULL if not found) */
const SimPartCatalogEntry *sim_mods_find_part(const SimModManager *mgr, const char *part_id);

/* Finds a modded sound override WAV path for an audio event key (returns NULL if stock) */
const char *sim_mods_find_sound_path(const SimModManager *mgr, const char *event_key);

/* Applies enabled mod planetary parameter overrides to SimSolarSystem */
void sim_mods_apply_solar_overrides(const SimModManager *mgr, SimSolarSystem *sys);

/* Zero-dependency pure-C image loader supporting PNG (RFC1950/1951), BMP, TGA, PPM & RAW.
 * Allocates RGBA8 buffer via malloc(); caller must free(*out_rgba).
 * For headerless .raw files, hint_w / hint_h specify expected dimensions (0 = auto-infer). */
bool sim_mods_load_image_rgba(const char *path,
                              uint32_t hint_w, uint32_t hint_h,
                              uint8_t **out_rgba,
                              uint32_t *out_w, uint32_t *out_h);

/* Applies active texturepack & mod texture overrides onto generated SimPlanetTextures (resamples to w x h) */
bool sim_mods_apply_planet_textures(const SimModManager *mgr,
                                    SimBodyId body_id,
                                    const char *body_name,
                                    SimPlanetTextures *inout_tex);

/* Applies active texturepack overrides onto 1024x1024 PBR Craft Atlas (craft_albedo/normal/orm) */
bool sim_mods_apply_craft_atlas(const SimModManager *mgr, SimCraftAtlas *inout_atlas);

/* Resolves skybox image path in active texturepack (returns true if found) */
bool sim_mods_find_skybox_path(const SimModManager *mgr, char *out_path, size_t cap);

/* Saves / loads custom rocket/spaceplane blueprints in human-readable crafts/<name>.craft format */
bool sim_mods_save_craft(const char *file_path,
                         const SimCraftBlueprint *bp,
                         bool is_sph,
                         const SimPartSkin *part_skins);

bool sim_mods_load_craft(const char *file_path,
                         SimCraftBlueprint *out_bp,
                         char *out_name_buf, size_t name_cap,
                         bool *out_is_sph,
                         SimPartSkin *out_part_skins);

#endif /* SIM_MODS_H */
