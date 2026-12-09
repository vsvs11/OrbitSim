#ifndef SIM_MENU_H
#define SIM_MENU_H

#include "sim_core.h"
#include "sim_solar.h"
#include "sim_world.h"
#include "sim_mods.h"
#include "sim_audio.h"
#include "sim_hud_gpu.h"
#include "sim_i18n.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_MENU_MAX_WORLDS     24U
#define SIM_MENU_SETTINGS_PATH  "settings.cfg"

typedef enum {
    SIM_MENU_HIDDEN = 0,
    SIM_MENU_MAIN,              /* Title + CONTINUE / MISSIONS / WORLDS / VAB / MODS / SETTINGS / QUIT */
    SIM_MENU_MISSIONS,          /* Rovers (Moon/Mars/Europa), Stations (ISS/Gateway) & Orbital Scenarios */
    SIM_MENU_WORLDS,            /* Saved worlds manager + New World creator */
    SIM_MENU_MODS,              /* Installed mods [ON/OFF] + Texturepacks selector */
    SIM_MENU_SETTINGS           /* Video, Shadows, Bloom, Terrain, Pack & Audio volumes */
} SimMenuScreen;

typedef enum {
    SIM_DIFF_EASY = 0,          /* Forgiving reentry heat & softer impact threshold */
    SIM_DIFF_NORMAL,            /* Balanced KSP-like orbital flight */
    SIM_DIFF_HARD               /* Strict thermal stress & realistic failure margins */
} SimDifficulty;

typedef enum {
    SIM_MENU_ACT_NONE = 0,
    SIM_MENU_ACT_CONSUMED,
    SIM_MENU_ACT_CONTINUE,      /* Resume current world in flight */
    SIM_MENU_ACT_OPEN_VAB,      /* Jump straight into 3D VAB/SPH hangar */
    SIM_MENU_ACT_LOAD_WORLD,    /* Load menu->action_world_name */
    SIM_MENU_ACT_CREATE_WORLD,  /* Create & launch menu->action_world_name w/ new_difficulty */
    SIM_MENU_ACT_LAUNCH_MISSION,/* Launch curated scenario menu->action_mission (Rovers, ISS, Stations) */
    SIM_MENU_ACT_SETTINGS_CHANGED,
    SIM_MENU_ACT_RELOAD_ASSETS, /* Mod or texturepack changed -> hot-reload textures/audio */
    SIM_MENU_ACT_QUIT
} SimMenuAction;

typedef struct {
    int32_t window_w;
    int32_t window_h;
    bool fullscreen;
    bool vsync;
    int32_t fps_limit;          /* 0 = unlimited/VSync, 60, 120 */
    int32_t shadow_quality;     /* 0 = OFF, 1 = 1024, 2 = 2048 */
    bool bloom_enabled;
    int32_t terrain_detail;     /* 0 = LOW, 1 = MED, 2 = HIGH */

    float master_vol;           /* [0..1] */
    float sfx_vol;              /* [0..1] */
    float music_vol;            /* [0..1] */

    int32_t language;           /* 0 = RU (Русский), 1 = EN (English) */
    bool autosave_enabled;
    double autosave_interval_s;

    char active_pack_name[48];  /* "Stock" or texturepack directory/name */
    char last_world_name[SIM_WORLD_NAME_MAX];
} SimGameSettings;

typedef struct {
    bool valid;
    char name[SIM_WORLD_NAME_MAX];
    uint32_t entity_count;
    uint32_t site_count;
    double sim_time_s;
    SimDifficulty difficulty;
} SimWorldSummary;

typedef struct {
    SimMenuScreen screen;
    bool has_active_session;    /* True once a world has been started/loaded */
    char worlds_root[128];
    char settings_path[128];

    SimGameSettings settings;

    /* Saved worlds cache */
    SimWorldSummary worlds[SIM_MENU_MAX_WORLDS];
    uint32_t world_count;
    int32_t selected_world;

    /* New world creator fields */
    char new_world_name[SIM_WORLD_NAME_MAX];
    uint32_t new_world_len;
    bool typing_world_name;
    SimDifficulty new_difficulty;

    /* Output payload for LOAD_WORLD / CREATE_WORLD / LAUNCH_MISSION actions */
    char action_world_name[SIM_WORLD_NAME_MAX];
    SimMissionId action_mission;

    /* Live 3D orbital background camera phase & autosave timer */
    double bg_orbit_angle_rad;
    double autosave_accum_s;

    /* Status banner toast */
    char status_msg[80];
    float status_timer_s;
} SimMenuState;

/* ============================================================================
 * Public API: Settings I/O, World Manager, Live 3D BG Camera & Menu GPU HUD
 * ============================================================================ */

const char *sim_difficulty_name(SimDifficulty d);

void sim_settings_defaults(SimGameSettings *s);
bool sim_settings_load(SimGameSettings *s, const char *path);
bool sim_settings_save(const SimGameSettings *s, const char *path);

void sim_menu_init(SimMenuState *m, const char *worlds_dir, const char *settings_path,
                   SimModManager *mods, SimAudioSystem *audio);

void sim_menu_open(SimMenuState *m, SimMenuScreen screen, const SimModManager *mods);
void sim_menu_close(SimMenuState *m);
bool sim_menu_is_open(const SimMenuState *m);
bool sim_menu_is_typing(const SimMenuState *m);

/* Scans worlds/<name>/world.dat and populates entity counts, UT time & difficulty */
uint32_t sim_menu_refresh_worlds(SimMenuState *m);

/* Saves world difficulty metadata sidecar into worlds/<name>/meta.cfg */
bool sim_menu_write_world_meta(const char *worlds_dir, const char *world_name, SimDifficulty diff);

/* Permanently deletes worlds/<name> (world.dat, meta.cfg and directory) */
bool sim_menu_delete_world(SimMenuState *m, const char *world_name);

/* Advances background orbital camera, status toasts & periodic flight autosave */
bool sim_menu_step(SimMenuState *m, SimWorld *world, double dt_real_s, bool in_flight);

/* Computes cinematic sunlit orbital camera sweeping around Earth for the Main Menu 3D backdrop */
void sim_menu_compute_bg_camera(const SimMenuState *m, const SimSolarSystem *sys,
                                Vec3d *out_cam_pos, Mat4f *out_view);

/* Renders Main Menu, World Manager, Mods/Texturepacks or Settings screens into GPU HUD batch */
void sim_menu_append_hud(const SimMenuState *m, const SimModManager *mods,
                         const SimWorld *active_world,
                         SimHudGpuBatch *batch, float win_w, float win_h);

/* Handles LMB clicks across all menu screens */
SimMenuAction sim_menu_handle_click(SimMenuState *m, SimModManager *mods, SimAudioSystem *audio,
                                    float mx, float my, float win_w, float win_h);

/* Handles keyboard input (typing new world name, ESC back-navigation) */
SimMenuAction sim_menu_handle_char(SimMenuState *m, char ch);

#endif /* SIM_MENU_H */
