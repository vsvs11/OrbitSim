#define _POSIX_C_SOURCE 200809L

#include "sim_menu.h"

#include <ctype.h>
#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

/* Matches exact binary header layout written by sim_world_save() */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t payload_checksum;
    uint32_t next_entity_id;
    uint32_t rng_state;
    int32_t active_idx;
    int32_t target_idx;
    uint32_t entity_count;
    uint32_t site_count;
    char world_name[SIM_WORLD_NAME_MAX];
} SmWorldFileHdr;

static const int32_t SM_RES_W[4] = { 1280, 1600, 1920, 2560 };
static const int32_t SM_RES_H[4] = {  720,  900, 1080, 1440 };

/* ============================================================================
 * Internal String & Geometry Helpers
 * ============================================================================ */

static void smn_copy(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static char *smn_trim(char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = '\0';
    return s;
}

static bool smn_pt_in(float x, float y, float rx, float ry, float rw, float rh) {
    return (x >= rx && x <= rx + rw && y >= ry && y <= ry + rh);
}

static void smn_set_status(SimMenuState *m, const char *msg) {
    smn_copy(m->status_msg, sizeof(m->status_msg), msg);
    m->status_timer_s = 3.2f;
}

static void smn_sanitize(const char *src, char *dst, size_t cap) {
    size_t j = 0;
    if (src) {
        for (size_t i = 0; src[i] != '\0' && j + 1 < cap; ++i) {
            unsigned char c = (unsigned char)src[i];
            if (isalnum(c) || c == '_' || c == '-') dst[j++] = (char)c;
            else if (c == ' ') dst[j++] = '_';
        }
    }
    if (j == 0) { smn_copy(dst, cap, "World_1"); }
    else dst[j] = '\0';
}

const char *sim_difficulty_name(SimDifficulty d) {
    switch (d) {
    case SIM_DIFF_EASY:   return SIM_TR("EASY", "ЛЕГКО");
    case SIM_DIFF_HARD:   return SIM_TR("HARD", "ХАРДКОР");
    case SIM_DIFF_NORMAL:
    default:              return SIM_TR("NORMAL", "НОРМА");
    }
}

static const char *smn_shadow_name(int32_t q) {
    if (q <= 0) return "OFF";
    if (q == 1) return "1024 (MED)";
    return "2048 (HIGH)";
}

static const char *smn_terrain_name(int32_t d) {
    if (d <= 0) return "LOW (90KM)";
    if (d == 1) return "MED (140KM)";
    return "HIGH (180KM)";
}

/* ============================================================================
 * Settings Persistence (settings.cfg)
 * ============================================================================ */

void sim_settings_defaults(SimGameSettings *s) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->window_w            = 1280;
    s->window_h            = 720;
    s->fullscreen          = false;
    s->vsync               = true;
    s->fps_limit           = 60;
    s->shadow_quality      = 1; /* 1024 optimal for Raspberry Pi 5 V3D */
    s->bloom_enabled       = true;
    s->terrain_detail      = 2; /* HIGH */
    s->master_vol          = 0.85f;
    s->sfx_vol             = 0.85f;
    s->music_vol           = 0.65f;
    s->language            = (int32_t)SIM_LANG_RU;
    s->autosave_enabled    = true;
    s->autosave_interval_s = 120.0;
    smn_copy(s->active_pack_name, sizeof(s->active_pack_name), "Stock");
    smn_copy(s->last_world_name,  sizeof(s->last_world_name),  "Mission_1");
}

bool sim_settings_load(SimGameSettings *s, const char *path) {
    if (!s) return false;
    sim_settings_defaults(s);
    if (!path || !path[0]) return false;

    FILE *f = fopen(path, "r");
    if (!f) return false;

    char line[256];
    while (fgets(line, sizeof(line), f)) {
        char *hash = strchr(line, '#');
        if (hash) *hash = '\0';
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        char *k = smn_trim(line);
        char *v = smn_trim(eq + 1);
        if (!k[0] || !v[0]) continue;

        if (strcmp(k, "window_w") == 0)            s->window_w = atoi(v);
        else if (strcmp(k, "window_h") == 0)       s->window_h = atoi(v);
        else if (strcmp(k, "fullscreen") == 0)     s->fullscreen = (atoi(v) != 0);
        else if (strcmp(k, "vsync") == 0)          s->vsync = (atoi(v) != 0);
        else if (strcmp(k, "fps_limit") == 0)      s->fps_limit = atoi(v);
        else if (strcmp(k, "shadow_quality") == 0) s->shadow_quality = atoi(v);
        else if (strcmp(k, "bloom") == 0)          s->bloom_enabled = (atoi(v) != 0);
        else if (strcmp(k, "terrain_detail") == 0) s->terrain_detail = atoi(v);
        else if (strcmp(k, "master_vol") == 0)     s->master_vol = sim_clampf((float)atof(v), 0.0f, 1.0f);
        else if (strcmp(k, "sfx_vol") == 0)        s->sfx_vol    = sim_clampf((float)atof(v), 0.0f, 1.0f);
        else if (strcmp(k, "music_vol") == 0)      s->music_vol  = sim_clampf((float)atof(v), 0.0f, 1.0f);
        else if (strcmp(k, "language") == 0)       s->language = (strcmp(v, "en") == 0 || strcmp(v, "EN") == 0 || atoi(v) == 1) ? 1 : 0;
        else if (strcmp(k, "autosave") == 0)       s->autosave_enabled = (atoi(v) != 0);
        else if (strcmp(k, "texturepack") == 0)    smn_copy(s->active_pack_name, sizeof(s->active_pack_name), v);
        else if (strcmp(k, "last_world") == 0)     smn_copy(s->last_world_name,  sizeof(s->last_world_name),  v);
    }
    fclose(f);

    if (s->window_w < 640 || s->window_w > 7680) s->window_w = 1280;
    if (s->window_h < 400 || s->window_h > 4320) s->window_h = 720;
    if (s->shadow_quality < 0 || s->shadow_quality > 2) s->shadow_quality = 1;
    if (s->terrain_detail < 0 || s->terrain_detail > 2) s->terrain_detail = 2;
    return true;
}

bool sim_settings_save(const SimGameSettings *s, const char *path) {
    if (!s || !path || !path[0]) return false;
    FILE *f = fopen(path, "w");
    if (!f) return false;
    fprintf(f, "# OrbitSim Stage 6 Configuration\n");
    fprintf(f, "window_w = %d\n", s->window_w);
    fprintf(f, "window_h = %d\n", s->window_h);
    fprintf(f, "fullscreen = %d\n", s->fullscreen ? 1 : 0);
    fprintf(f, "vsync = %d\n", s->vsync ? 1 : 0);
    fprintf(f, "fps_limit = %d\n", s->fps_limit);
    fprintf(f, "shadow_quality = %d\n", s->shadow_quality);
    fprintf(f, "bloom = %d\n", s->bloom_enabled ? 1 : 0);
    fprintf(f, "terrain_detail = %d\n", s->terrain_detail);
    fprintf(f, "master_vol = %.2f\n", s->master_vol);
    fprintf(f, "sfx_vol = %.2f\n", s->sfx_vol);
    fprintf(f, "music_vol = %.2f\n", s->music_vol);
    fprintf(f, "language = %s\n", (s->language == 1) ? "en" : "ru");
    fprintf(f, "autosave = %d\n", s->autosave_enabled ? 1 : 0);
    fprintf(f, "texturepack = %s\n", s->active_pack_name[0] ? s->active_pack_name : "Stock");
    fprintf(f, "last_world = %s\n", s->last_world_name[0] ? s->last_world_name : "Mission_1");
    fclose(f);
    return true;
}

/* ============================================================================
 * World Save Scanner, Metadata & Deletion (worlds/<name>/)
 * ============================================================================ */

bool sim_menu_write_world_meta(const char *worlds_dir, const char *world_name, SimDifficulty diff) {
    const char *root = (worlds_dir && worlds_dir[0]) ? worlds_dir : "worlds";
    char safe[SIM_WORLD_NAME_MAX];
    smn_sanitize(world_name, safe, sizeof(safe));
    mkdir(root, 0755);
    char dpath[256], mpath[320];
    snprintf(dpath, sizeof(dpath), "%.120s/%.48s", root, safe);
    mkdir(dpath, 0755);
    snprintf(mpath, sizeof(mpath), "%s/meta.cfg", dpath);
    FILE *f = fopen(mpath, "w");
    if (!f) return false;
    fprintf(f, "difficulty = %d\n", (int)diff);
    fclose(f);
    return true;
}

static SimDifficulty smn_read_world_diff(const char *worlds_dir, const char *world_name) {
    char mpath[320];
    snprintf(mpath, sizeof(mpath), "%.120s/%.48s/meta.cfg", worlds_dir, world_name);
    FILE *f = fopen(mpath, "r");
    if (!f) return SIM_DIFF_NORMAL;
    int d = (int)SIM_DIFF_NORMAL;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        if (sscanf(line, "difficulty = %d", &d) == 1) break;
    }
    fclose(f);
    if (d < 0 || d > 2) d = (int)SIM_DIFF_NORMAL;
    return (SimDifficulty)d;
}

uint32_t sim_menu_refresh_worlds(SimMenuState *m) {
    if (!m) return 0;
    m->world_count = 0;

    char names[SIM_MENU_MAX_WORLDS][SIM_WORLD_NAME_MAX];
    uint32_t cnt = sim_world_list_saved(m->worlds_root, names, SIM_MENU_MAX_WORLDS);
    for (uint32_t i = 0; i < cnt && m->world_count < SIM_MENU_MAX_WORLDS; ++i) {
        char fpath[320];
        snprintf(fpath, sizeof(fpath), "%.120s/%.48s/world.dat", m->worlds_root, names[i]);
        FILE *f = fopen(fpath, "rb");
        if (!f) continue;

        SmWorldFileHdr hdr;
        SimSolarSystem sol;
        bool ok = (fread(&hdr, sizeof(hdr), 1, f) == 1) &&
                  (hdr.magic == SIM_WORLD_SAVE_MAGIC) &&
                  (hdr.version == SIM_WORLD_SAVE_VERSION) &&
                  (fread(&sol, sizeof(sol), 1, f) == 1);
        fclose(f);
        if (!ok) continue;

        SimWorldSummary *ws = &m->worlds[m->world_count++];
        memset(ws, 0, sizeof(*ws));
        ws->valid        = true;
        smn_copy(ws->name, sizeof(ws->name), names[i]);
        ws->entity_count = hdr.entity_count;
        ws->site_count   = hdr.site_count;
        ws->sim_time_s   = sol.sim_time_s;
        ws->difficulty   = smn_read_world_diff(m->worlds_root, names[i]);
    }

    if (m->world_count == 0) {
        m->selected_world = -1;
    } else if (m->selected_world < 0 || (uint32_t)m->selected_world >= m->world_count) {
        m->selected_world = 0;
    }
    return m->world_count;
}

bool sim_menu_delete_world(SimMenuState *m, const char *world_name) {
    if (!m || !world_name || !world_name[0]) return false;
    char safe[SIM_WORLD_NAME_MAX];
    smn_sanitize(world_name, safe, sizeof(safe));

    char dpath[256], f_dat[320], f_meta[320];
    snprintf(dpath,  sizeof(dpath),  "%.120s/%.48s", m->worlds_root, safe);
    snprintf(f_dat,  sizeof(f_dat),  "%s/world.dat", dpath);
    snprintf(f_meta, sizeof(f_meta), "%s/meta.cfg",  dpath);

    unlink(f_dat);
    unlink(f_meta);
    bool removed = (rmdir(dpath) == 0) || (access(f_dat, F_OK) != 0);
    sim_menu_refresh_worlds(m);
    if (removed) {
        char msg[80];
        snprintf(msg, sizeof(msg), "Deleted world: %.40s", safe);
        smn_set_status(m, msg);
    }
    return removed;
}

/* ============================================================================
 * Lifecycle, Background 3D Orbit Camera & Periodic Flight Autosave
 * ============================================================================ */

void sim_menu_init(SimMenuState *m, const char *worlds_dir, const char *settings_path,
                   SimModManager *mods, SimAudioSystem *audio) {
    if (!m) return;
    memset(m, 0, sizeof(*m));
    smn_copy(m->worlds_root,   sizeof(m->worlds_root),   (worlds_dir && worlds_dir[0]) ? worlds_dir : "worlds");
    smn_copy(m->settings_path, sizeof(m->settings_path), (settings_path && settings_path[0]) ? settings_path : SIM_MENU_SETTINGS_PATH);
    m->screen = SIM_MENU_MAIN;
    m->selected_world = -1;
    m->new_difficulty = SIM_DIFF_NORMAL;
    smn_copy(m->new_world_name, sizeof(m->new_world_name), "Expedition_1");
    m->new_world_len = (uint32_t)strlen(m->new_world_name);
    m->bg_orbit_angle_rad = 0.72;

    sim_settings_load(&m->settings, m->settings_path);
    sim_lang_set((m->settings.language == 1) ? SIM_LANG_EN : SIM_LANG_RU);
    sim_menu_refresh_worlds(m);

    /* Sync loaded texturepack choice into SimModManager */
    if (mods && strcmp(m->settings.active_pack_name, "Stock") != 0) {
        for (uint32_t i = 0; i < mods->pack_count; ++i) {
            if (strcmp(mods->packs[i].name, m->settings.active_pack_name) == 0) {
                sim_mods_select_pack(mods, (int32_t)i);
                mods->tex_reload_pending = false; /* Applied during initial asset upload */
                break;
            }
        }
    }
    if (audio) {
        sim_audio_set_volumes(audio, m->settings.master_vol, m->settings.sfx_vol, m->settings.music_vol);
    }
}

void sim_menu_open(SimMenuState *m, SimMenuScreen screen, const SimModManager *mods) {
    (void)mods;
    if (!m) return;
    m->screen = screen;
    m->typing_world_name = false;
    if (screen == SIM_MENU_WORLDS) sim_menu_refresh_worlds(m);
}

void sim_menu_close(SimMenuState *m) {
    if (!m) return;
    m->screen = SIM_MENU_HIDDEN;
    m->typing_world_name = false;
}

bool sim_menu_is_open(const SimMenuState *m) {
    return (m && m->screen != SIM_MENU_HIDDEN);
}

bool sim_menu_is_typing(const SimMenuState *m) {
    return (m && m->screen == SIM_MENU_WORLDS && m->typing_world_name);
}

bool sim_menu_step(SimMenuState *m, SimWorld *world, double dt_real_s, bool in_flight) {
    if (!m) return false;
    m->bg_orbit_angle_rad += 0.032 * dt_real_s;
    if (m->status_timer_s > 0.0f) {
        m->status_timer_s -= (float)dt_real_s;
        if (m->status_timer_s < 0.0f) m->status_timer_s = 0.0f;
    }

    if (in_flight && world && m->settings.autosave_enabled && !world->solar.paused &&
        sim_world_active_const(world) != NULL) {
        m->autosave_accum_s += dt_real_s;
        if (m->autosave_accum_s >= fmax(m->settings.autosave_interval_s, 15.0)) {
            m->autosave_accum_s = 0.0;
            if (sim_world_save(world, m->worlds_root)) {
                smn_copy(m->settings.last_world_name, sizeof(m->settings.last_world_name), world->name);
                smn_set_status(m, "AUTOSAVED WORLD");
                return true;
            }
        }
    }
    return false;
}

void sim_menu_compute_bg_camera(const SimMenuState *m, const SimSolarSystem *sys,
                                Vec3d *out_cam_pos, Mat4f *out_view) {
    if (!m || !sys || !out_cam_pos || !out_view) return;
    const SimCelestialBody *earth = &sys->bodies[SIM_BODY_EARTH];
    Vec3d sun_dir = vec3d_norm(vec3d_sub(sys->bodies[SIM_BODY_SUN].pos_m, earth->pos_m));
    Vec3d pole = vec3d_make(0.0, 1.0, 0.0);
    Vec3d side = vec3d_norm(vec3d_cross(pole, sun_dir));
    if (vec3d_len(side) < 0.2) side = vec3d_make(1.0, 0.0, 0.0);

    /* Scenic twilight/daylight orbital vantage ~1.55x Earth radius sweeping across the sunlit limb */
    double a = m->bg_orbit_angle_rad;
    double r = earth->radius_m * 1.62;
    Vec3d dir = vec3d_norm(vec3d_add(
        vec3d_scale(sun_dir, cos(a) * 0.72 + 0.35),
        vec3d_add(vec3d_scale(side, sin(a) * 0.85),
                  vec3d_scale(pole, 0.28 + 0.14 * sin(a * 0.6)))));

    *out_cam_pos = vec3d_add(earth->pos_m, vec3d_scale(dir, r));
    /* Offset aim slightly toward sunlit horizon so Earth fills right two-thirds behind left menu */
    Vec3d aim = vec3d_add(earth->pos_m, vec3d_scale(side, -earth->radius_m * 0.28));
    *out_view = mat4f_look_dir_origin(vec3d_sub(aim, *out_cam_pos), pole);
}

/* ============================================================================
 * Responsive Desktop & Mobile Layout Helpers (Shared 1:1 by Render & Hit-Test!)
 * ============================================================================ */

static void smn_format_ut(double ut_s, char *out, size_t cap) {
    if (ut_s < 3600.0) {
        snprintf(out, cap, "T+%.0fM", ut_s / 60.0);
    } else if (ut_s < 86400.0) {
        snprintf(out, cap, "T+%.1fH", ut_s / 3600.0);
    } else {
        snprintf(out, cap, "D%.1f", ut_s / 86400.0);
    }
}

static float smn_ui_scale(float win_w, float win_h) {
    float sx = win_w / 920.0f;
    float sy = win_h / 540.0f;
    float sc = fminf(sx, sy);
    return sim_clampf(sc, 0.62f, 1.80f);
}

typedef struct {
    float sc;
    float px, py, pw, ph;
} SmnBox;

static SmnBox smn_main_box(float win_w, float win_h) {
    SmnBox b;
    b.sc = smn_ui_scale(win_w, win_h);
    b.pw = fminf(360.0f * b.sc, win_w - 28.0f);
    b.ph = fminf(478.0f * b.sc, win_h - 24.0f);
    bool narrow = (win_w < 780.0f * b.sc);
    b.px = narrow ? ((win_w - b.pw) * 0.5f) : fmaxf(28.0f * b.sc, 20.0f);
    b.py = (win_h - b.ph) * 0.5f;
    return b;
}

static SmnBox smn_center_box(float win_w, float win_h, float base_w, float base_h) {
    SmnBox b;
    b.sc = smn_ui_scale(win_w, win_h);
    b.pw = fminf(base_w * b.sc, win_w - 24.0f);
    b.ph = fminf(base_h * b.sc, win_h - 24.0f);
    b.px = (win_w - b.pw) * 0.5f;
    b.py = (win_h - b.ph) * 0.5f;
    return b;
}

void sim_menu_append_hud(const SimMenuState *m, const SimModManager *mods,
                         const SimWorld *active_world,
                         SimHudGpuBatch *batch, float win_w, float win_h) {
    if (!m || !batch || win_w < 320.0f || win_h < 220.0f) return;

    float ar = mods ? mods->active_ui_theme.accent_rgb[0] : 0.22f;
    float ag = mods ? mods->active_ui_theme.accent_rgb[1] : 0.72f;
    float ab = mods ? mods->active_ui_theme.accent_rgb[2] : 0.98f;

    if (m->screen == SIM_MENU_HIDDEN) {
        if (m->status_timer_s > 0.01f && m->status_msg[0]) {
            float sc = smn_ui_scale(win_w, win_h);
            float tw = 220.0f * sc, th = 28.0f * sc;
            sim_hud_gpu_panel(batch, win_w - tw - 14.0f, 64.0f, tw, th, ar, ag, ab);
            sim_hud_gpu_text(batch, win_w - tw - 2.0f, 64.0f + 7.0f * sc, 12.0f * sc,
                             0.72f, 1.00f, 0.82f, 1.0f, m->status_msg);
        }
        return;
    }

    if (m->screen == SIM_MENU_MAIN) {
        SmnBox B = smn_main_box(win_w, win_h);
        float s = B.sc;
        sim_hud_gpu_panel(batch, B.px, B.py, B.pw, B.ph, ar, ag, ab);

        sim_hud_gpu_text(batch, B.px + 20.0f * s, B.py + 18.0f * s, 23.0f * s, 0.96f, 0.99f, 1.00f, 1.0f, "ORBITSIM");
        float lpw = 58.0f * s, lph = 26.0f * s;
        sim_hud_gpu_rect(batch, B.px + B.pw - lpw - 18.0f * s, B.py + 16.0f * s, lpw, lph, 0.12f, 0.24f, 0.38f, 0.94f);
        sim_hud_gpu_text(batch, B.px + B.pw - lpw - 6.0f * s, B.py + 22.0f * s, 12.0f * s, 0.96f, 0.96f, 0.65f, 1.0f,
                         sim_lang_is_ru() ? "РУС" : "ENG");

        sim_hud_gpu_text(batch, B.px + 20.0f * s, B.py + 46.0f * s, 10.8f * s, ar, ag, ab, 1.0f,
                         SIM_TR("VULKAN SPACE SIM  |  ROVERS & STATIONS", "КОСМОСИМУЛЯТОР VULKAN | РОУВЕРЫ И МКС"));

        char sub[80];
        if (active_world) {
            snprintf(sub, sizeof(sub), "%s: %.16s (%u)",
                     SIM_TR("WORLD", "МИР"), active_world->name, sim_world_count_active(active_world));
        } else {
            snprintf(sub, sizeof(sub), "%s: %s | %s: %u",
                     SIM_TR("PACK", "ПАК"), m->settings.active_pack_name,
                     SIM_TR("MODS", "МОДЫ"), mods ? mods->mod_count : 0U);
        }
        sim_hud_gpu_text(batch, B.px + 20.0f * s, B.py + 64.0f * s, 11.2f * s, 0.72f, 0.84f, 0.94f, 0.95f, sub);

        const char *labels[7] = {
            m->has_active_session ? SIM_TR("CONTINUE FLIGHT",   "ПРОДОЛЖИТЬ ПОЛЕТ")
                                  : SIM_TR("LAUNCH MISSION",    "НАЧАТЬ ПОЛЕТ"),
            SIM_TR("MISSIONS: ROVERS & ISS", "МИССИИ: МКС И РОУВЕРЫ"),
            SIM_TR("WORLDS MANAGER",         "СОХРАНЕННЫЕ МИРЫ"),
            SIM_TR("VAB / SPH HANGAR",       "АНГАР РАКЕТ (VAB)"),
            SIM_TR("MODS & TEXTUREPACKS",    "МОДЫ И ТЕКСТУРПАКИ"),
            SIM_TR("GAME SETTINGS",          "НАСТРОЙКИ И ЯЗЫК"),
            SIM_TR("QUIT TO DESKTOP",        "ВЫХОД")
        };
        float by = B.py + 94.0f * s;
        float step = (B.ph - 108.0f * s) / 7.0f;
        float bh = fmaxf(step - 9.0f * s, 26.0f * s);
        for (int i = 0; i < 7; ++i) {
            float y = by + (float)i * step;
            float cr = (i == 0) ? 0.12f : ((i == 1) ? 0.14f : ((i == 6) ? 0.42f : 0.08f));
            float cg = (i == 0) ? 0.44f : ((i == 1) ? 0.30f : ((i == 6) ? 0.13f : 0.14f));
            float cb = (i == 0) ? 0.28f : ((i == 1) ? 0.50f : ((i == 6) ? 0.14f : 0.24f));
            float ac_r = (i == 1) ? 1.00f : ((i == 6) ? 0.94f : ar);
            float ac_g = (i == 1) ? 0.76f : ((i == 6) ? 0.26f : ag);
            float ac_b = (i == 1) ? 0.22f : ((i == 6) ? 0.20f : ab);
            sim_hud_gpu_rect(batch, B.px + 18.0f * s, y, B.pw - 36.0f * s, bh, cr, cg, cb, 0.93f);
            sim_hud_gpu_rect(batch, B.px + 18.0f * s, y, 4.5f * s, bh, ac_r, ac_g, ac_b, 0.96f);
            sim_hud_gpu_text(batch, B.px + 34.0f * s, y + (bh - 13.5f * s) * 0.5f, 13.5f * s,
                             0.96f, 0.98f, 1.00f, 1.0f, labels[i]);
        }
    } else if (m->screen == SIM_MENU_MISSIONS) {
        SmnBox B = smn_center_box(win_w, win_h, 864.0f, 556.0f);
        float s = B.sc;
        sim_hud_gpu_panel(batch, B.px, B.py, B.pw, B.ph, ar, ag, ab);
        sim_hud_gpu_text(batch, B.px + 18.0f * s, B.py + 12.0f * s, 15.8f * s, 0.96f, 0.99f, 1.00f, 1.0f,
                         SIM_TR("MISSIONS: APOLLO, ROVERS, STATIONS & ORBITS (14)", "МИССИИ: АПОЛЛОН, РОУВЕРЫ, МКС И СТАРТЫ (14)"));

        float back_w = 88.0f * s, back_h = 28.0f * s;
        sim_hud_gpu_rect(batch, B.px + B.pw - back_w - 14.0f * s, B.py + 8.0f * s, back_w, back_h, 0.16f, 0.20f, 0.30f, 0.94f);
        sim_hud_gpu_text(batch, B.px + B.pw - back_w + 2.0f * s, B.py + 15.0f * s, 11.8f * s, 0.95f, 0.98f, 1.0f, 1.0f,
                         SIM_TR("BACK", "НАЗАД"));

        static const char *m_title_en[14] = {
            "LUNOKHOD-X1 (MOON)",
            "PERSEVERANCE (MARS)",
            "ISS STATION (EARTH)",
            "LUNAR GATEWAY (MOON)",
            "APOLLO 11: EAGLE LANDING",
            "MARS CANYON FLYBY",
            "EUROPA CRYO-ROVER",
            "SELENA-2 LUNAR PAD",
            "STARSHIP-HEAVY (PAD)",
            "SOYUZ-MS -> ISS (PAD)",
            "APOLLO 15: MOON BUGGY",
            "APOLLO 11: SATURN V PAD",
            "APOLLO 13: EARTH REENTRY",
            "APOLLO 17: CRATER VALLEY"
        };
        static const char *m_title_ru[14] = {
            "ЛУНОХОД-Х1 (ЛУНА)",
            "МАРСОХОД PERSEVERANCE",
            "СТАНЦИЯ МКС (ЗЕМЛЯ)",
            "СТАНЦИЯ GATEWAY (ЛУНА)",
            "АПОЛЛОН-11: ПОСАДКА EAGLE",
            "ПРОЛЕТ МАРСА (25 КМ)",
            "КРИО-РОУВЕР (ЕВРОПА)",
            "СТАРТ SELENA-2 (ЛУНА)",
            "STARSHIP-HEAVY (СТАРТ)",
            "СОЮЗ-МС -> МКС (СТАРТ)",
            "АПОЛЛОН-15: ЛУННАЯ МАШИНА",
            "АПОЛЛОН-11: SATURN V",
            "АПОЛЛОН-13: ВОЗВРАТ ЗЕМЛЯ",
            "АПОЛЛОН-17: ТАУРУС-ЛИТТРОВ"
        };
        static const char *m_desc_en[14] = {
            "6x6 Rover + Selena-2 Base (1.6 m/s2)",
            "Nuclear 6x6 Rover + Mars Lander (3.7)",
            "38m ISS (408km) + Canadarm2 + Soyuz",
            "Moon Station (120km) + Berthed Orion",
            "2-Stg Apollo LM Eagle + CSM Columbia",
            "Low 25km orbit above Mars canyons",
            "6x6 Ice Rover under giant Jupiter",
            "Heavy 4-stage Selena-2 on Earth pad",
            "Steel Super Heavy (13x) + Starship",
            "R-7 Conical Boosters + ISS Target",
            "4x4 Apollo LRV Buggy + LM Falcon",
            "Full 3-Stg Saturn V on Earth Pad",
            "CSM Odyssey Plasma Entry + Real Chute",
            "LRV-3 + LM Challenger Low-Sun Valley"
        };
        static const char *m_desc_ru[14] = {
            "Роувер 6x6 + База Selena-2 (1.6 м/с2)",
            "Ядерный марсоход + база (3.7 м/с2)",
            "38м МКС (408км) + Canadarm2 + Союз",
            "Станция (120км) + Orion + Canadarm3",
            "Модуль LM Eagle (2-ст.) + CSM Columbia",
            "Низкий пролет 25км над каньонами",
            "Роувер на льду под гигантом Юпитером",
            "Тяжелая Selena-2 на стартовом столе",
            "Нержавеющий Super Heavy + Starship",
            "Союз-МС с морковками + МКС на орбите",
            "Луномобиль LRV 4x4 + Модуль Falcon",
            "Тяжелая Saturn V на стартовом столе",
            "Вход в атмосферу + сброс СО + парашют",
            "Луномобиль LRV-3 + длинные тени кратеров"
        };
        static const char *m_tag_en[14] = {
            "ROVER", "ROVER", "ISS", "GATEWAY", "APOLLO 11", "ORBIT", "ICE 6x6",
            "MOON", "HEAVY", "SOYUZ", "LRV 4x4", "SATURN V", "APOLLO 13", "LRV 4x4"
        };
        static const char *m_tag_ru[14] = {
            "ЛУНОХОД", "МАРСОХОД", "МКС", "СТАНЦИЯ", "АПОЛЛОН", "ОРБИТА", "РОУВЕР",
            "ЛУНА", "СТАРШИП", "СОЮЗ", "МАШИНА", "SATURN V", "ВХОД", "АПОЛЛОН"
        };
        static const float m_col[14][3] = {
            { 0.92f, 0.78f, 0.28f },
            { 0.94f, 0.44f, 0.18f },
            { 0.24f, 0.76f, 1.00f },
            { 0.56f, 0.78f, 0.96f },
            { 0.96f, 0.76f, 0.24f },
            { 0.88f, 0.36f, 0.16f },
            { 0.42f, 0.88f, 1.00f },
            { 0.28f, 0.86f, 0.48f },
            { 0.82f, 0.88f, 0.96f },
            { 0.98f, 0.54f, 0.16f },
            { 0.98f, 0.80f, 0.22f },
            { 0.92f, 0.94f, 0.98f },
            { 1.00f, 0.38f, 0.16f },
            { 0.96f, 0.68f, 0.28f }
        };

        const char **titles = sim_lang_is_ru() ? m_title_ru : m_title_en;
        const char **descs  = sim_lang_is_ru() ? m_desc_ru  : m_desc_en;
        const char **tags   = sim_lang_is_ru() ? m_tag_ru   : m_tag_en;

        float pad = 12.0f * s;
        float top_y = B.py + 44.0f * s;
        float grid_h = B.ph - 68.0f * s;
        float col_gap = 10.0f * s;
        float row_gap = 5.0f * s;
        float cw = (B.pw - pad * 2.0f - col_gap) * 0.5f;
        float ch = (grid_h - row_gap * 6.0f) / 7.0f;

        for (int i = 0; i < (int)SIM_MISSION_COUNT; ++i) {
            int col_i = i & 1;
            int row_i = i >> 1;
            float cx = B.px + pad + (float)col_i * (cw + col_gap);
            float cy = top_y + (float)row_i * (ch + row_gap);
            float r = m_col[i][0], g = m_col[i][1], bl = m_col[i][2];

            sim_hud_gpu_rect(batch, cx, cy, cw, ch, 0.06f, 0.10f, 0.16f, 0.94f);
            sim_hud_gpu_rect(batch, cx, cy, 4.5f * s, ch, r, g, bl, 0.98f);
            sim_hud_gpu_rect(batch, cx, cy, cw, 1.5f, r * 0.65f, g * 0.65f, bl * 0.65f, 0.72f);

            float bw = 78.0f * s, bh = 18.0f * s;
            sim_hud_gpu_rect(batch, cx + cw - bw - 6.0f * s, cy + 5.0f * s, bw, bh, r * 0.30f, g * 0.30f, bl * 0.30f, 0.95f);
            sim_hud_gpu_text(batch, cx + cw - bw - 1.0f * s, cy + 8.5f * s, 9.2f * s, r, g, bl, 1.0f, tags[i]);

            sim_hud_gpu_text(batch, cx + 12.0f * s, cy + 5.5f * s, 11.4f * s, 0.97f, 0.99f, 1.00f, 1.0f, titles[i]);
            sim_hud_gpu_text(batch, cx + 12.0f * s, cy + 23.0f * s, 9.4f * s, 0.74f, 0.85f, 0.95f, 0.96f, descs[i]);

            bool is_drv = (i == 0 || i == 1 || i == 6 || i == 10 || i == 13);
            sim_hud_gpu_text(batch, cx + 12.0f * s, cy + ch - 13.5f * s, 8.8f * s, r, g, bl, 0.92f,
                             is_drv
                                 ? SIM_TR("DRIVE: WASD + SHIFT TURBO | ] SWAP TO LM", "ЕЗДА: WASD + SHIFT ТУРБО | ] В МОДУЛЬ")
                                 : SIM_TR("LAUNCH SCENARIO", "ЗАПУСК МИССИИ"));
        }

        sim_hud_gpu_text(batch, B.px + pad, B.py + B.ph - 19.0f * s, 10.0f * s, 0.68f, 0.82f, 0.94f, 0.92f,
                         SIM_TR("TIP: Press ] (or SWAP) to hop between Apollo LRV / LM / CSM, or Space to fire LM Ascent Stage!",
                                "СОВЕТ: Клавиша ] переключает Машину LRV / Модуль LM / CSM, а Пробел запускает взлетную ступень LM!"));
    } else if (m->screen == SIM_MENU_WORLDS) {
        SmnBox B = smn_center_box(win_w, win_h, 680.0f, 476.0f);
        float s = B.sc;
        sim_hud_gpu_panel(batch, B.px, B.py, B.pw, B.ph, ar, ag, ab);
        sim_hud_gpu_text(batch, B.px + 18.0f * s, B.py + 14.0f * s, 16.5f * s, 0.96f, 0.99f, 1.00f, 1.0f,
                         SIM_TR("SAVED WORLDS MANAGER", "СОХРАНЕННЫЕ МИРЫ"));

        float back_w = 84.0f * s, back_h = 28.0f * s;
        sim_hud_gpu_rect(batch, B.px + B.pw - back_w - 14.0f * s, B.py + 10.0f * s, back_w, back_h, 0.16f, 0.20f, 0.30f, 0.94f);
        sim_hud_gpu_text(batch, B.px + B.pw - back_w + 2.0f * s, B.py + 17.0f * s, 12.0f * s, 0.95f, 0.98f, 1.0f, 1.0f,
                         SIM_TR("BACK", "НАЗАД"));

        if (m->world_count == 0) {
            sim_hud_gpu_text(batch, B.px + 20.0f * s, B.py + 62.0f * s, 13.0f * s, 0.72f, 0.80f, 0.88f, 1.0f,
                             SIM_TR("No saved worlds yet. Create one below!", "Сохраненных миров пока нет. Создай ниже!"));
        }
        float row_h = 34.0f * s, row_step = 38.0f * s;
        for (uint32_t i = 0; i < m->world_count && i < 7U; ++i) {
            const SimWorldSummary *ws = &m->worlds[i];
            float y = B.py + 50.0f * s + (float)i * row_step;
            if (y + row_h > B.py + B.ph - 144.0f * s) break;
            bool sel = ((int32_t)i == m->selected_world);
            sim_hud_gpu_rect(batch, B.px + 16.0f * s, y, B.pw - 32.0f * s, row_h,
                             sel ? 0.14f : 0.07f, sel ? 0.26f : 0.10f, sel ? 0.38f : 0.16f, 0.92f);
            char ut_s[24], row[96];
            smn_format_ut(ws->sim_time_s, ut_s, sizeof(ut_s));
            snprintf(row, sizeof(row), "%.18s  |  %u CRAFT  |  %s  |  %s",
                     ws->name, ws->entity_count, ut_s, sim_difficulty_name(ws->difficulty));
            sim_hud_gpu_text(batch, B.px + 24.0f * s, y + 9.0f * s, 12.0f * s, 0.95f, 0.98f, 1.00f, 1.0f, row);

            sim_hud_gpu_rect(batch, B.px + B.pw - 168.0f * s, y + 4.0f * s, 70.0f * s, row_h - 8.0f * s, 0.12f, 0.44f, 0.26f, 0.94f);
            sim_hud_gpu_text(batch, B.px + B.pw - 154.0f * s, y + 10.0f * s, 11.5f * s, 0.96f, 1.00f, 0.96f, 1.0f, SIM_TR("LOAD", "ВХОД"));

            sim_hud_gpu_rect(batch, B.px + B.pw - 92.0f * s, y + 4.0f * s, 68.0f * s, row_h - 8.0f * s, 0.46f, 0.14f, 0.14f, 0.94f);
            sim_hud_gpu_text(batch, B.px + B.pw - 78.0f * s, y + 10.0f * s, 11.5f * s, 1.00f, 0.90f, 0.90f, 1.0f, SIM_TR("DEL", "УДАЛ"));
        }

        float ny = B.py + B.ph - 138.0f * s;
        sim_hud_gpu_rect(batch, B.px + 16.0f * s, ny, B.pw - 32.0f * s, 2.0f, ar, ag, ab, 0.70f);
        sim_hud_gpu_text(batch, B.px + 18.0f * s, ny + 12.0f * s, 13.0f * s, ar, ag, ab, 1.0f, SIM_TR("CREATE NEW WORLD", "СОЗДАТЬ НОВЫЙ МИР"));

        sim_hud_gpu_text(batch, B.px + 18.0f * s, ny + 42.0f * s, 12.0f * s, 0.82f, 0.90f, 0.98f, 1.0f, SIM_TR("NAME:", "ИМЯ:"));
        sim_hud_gpu_rect(batch, B.px + 80.0f * s, ny + 34.0f * s, B.pw * 0.42f, 30.0f * s,
                         m->typing_world_name ? 0.24f : 0.08f,
                         m->typing_world_name ? 0.20f : 0.12f,
                         m->typing_world_name ? 0.08f : 0.19f, 0.95f);
        char nbuf[64];
        snprintf(nbuf, sizeof(nbuf), "%s%s", m->new_world_name, m->typing_world_name ? "_" : "");
        sim_hud_gpu_text(batch, B.px + 90.0f * s, ny + 42.0f * s, 12.5f * s, 0.98f, 0.98f, 1.00f, 1.0f, nbuf);

        char dbuf[36];
        snprintf(dbuf, sizeof(dbuf), "%s: %s", SIM_TR("DIFF", "СЛОЖН"), sim_difficulty_name(m->new_difficulty));
        float dx = B.px + 92.0f * s + B.pw * 0.42f;
        float dw = B.px + B.pw - 18.0f * s - dx;
        sim_hud_gpu_rect(batch, dx, ny + 34.0f * s, dw, 30.0f * s, 0.12f, 0.20f, 0.32f, 0.95f);
        sim_hud_gpu_text(batch, dx + 10.0f * s, ny + 42.0f * s, 12.0f * s, 0.96f, 0.92f, 0.65f, 1.0f, dbuf);

        sim_hud_gpu_rect(batch, B.px + 18.0f * s, ny + 76.0f * s, B.pw - 36.0f * s, 40.0f * s, 0.12f, 0.48f, 0.28f, 0.95f);
        sim_hud_gpu_text(batch, B.px + B.pw * 0.5f - 94.0f * s, ny + 89.0f * s, 13.5f * s, 0.96f, 1.00f, 0.96f, 1.0f,
                         SIM_TR("CREATE & LAUNCH", "СОЗДАТЬ И ЗАПУСТИТЬ"));
    } else if (m->screen == SIM_MENU_MODS) {
        SmnBox B = smn_center_box(win_w, win_h, 760.0f, 472.0f);
        float s = B.sc;
        sim_hud_gpu_panel(batch, B.px, B.py, B.pw, B.ph, ar, ag, ab);
        sim_hud_gpu_text(batch, B.px + 18.0f * s, B.py + 14.0f * s, 16.5f * s, 0.96f, 0.99f, 1.00f, 1.0f,
                         SIM_TR("MODS & TEXTUREPACKS", "МОДЫ И ТЕКСТУРПАКИ"));

        sim_hud_gpu_rect(batch, B.px + B.pw - 194.0f * s, B.py + 10.0f * s, 88.0f * s, 28.0f * s, 0.12f, 0.26f, 0.42f, 0.94f);
        sim_hud_gpu_text(batch, B.px + B.pw - 184.0f * s, B.py + 17.0f * s, 11.5f * s, 0.95f, 0.98f, 1.0f, 1.0f, SIM_TR("RESCAN", "ОБНОВ"));
        sim_hud_gpu_rect(batch, B.px + B.pw - 98.0f * s,  B.py + 10.0f * s, 84.0f * s, 28.0f * s, 0.16f, 0.20f, 0.30f, 0.94f);
        sim_hud_gpu_text(batch, B.px + B.pw - 82.0f * s,  B.py + 17.0f * s, 12.0f * s, 0.95f, 0.98f, 1.0f, 1.0f, SIM_TR("BACK", "НАЗАД"));

        float half = (B.pw - 44.0f * s) * 0.5f;
        float lx = B.px + 16.0f * s, rx = B.px + 28.0f * s + half;

        sim_hud_gpu_text(batch, lx, B.py + 50.0f * s, 12.5f * s, ar, ag, ab, 1.0f, "MODS (mods/)");
        if (!mods || mods->mod_count == 0) {
            sim_hud_gpu_text(batch, lx, B.py + 76.0f * s, 11.5f * s, 0.72f, 0.80f, 0.88f, 1.0f, "No mods installed in mods/");
        } else {
            for (uint32_t i = 0; i < mods->mod_count && i < 8U; ++i) {
                const SimModInfo *mi = &mods->mods[i];
                float y = B.py + 74.0f * s + (float)i * 42.0f * s;
                sim_hud_gpu_rect(batch, lx, y, half, 38.0f * s, 0.07f, 0.11f, 0.17f, 0.90f);
                sim_hud_gpu_text(batch, lx + 10.0f * s, y + 5.0f * s, 12.0f * s, 0.95f, 0.98f, 1.0f, 1.0f, mi->name);
                char info[64];
                snprintf(info, sizeof(info), "P:%u  B:%u  S:%u  v%s",
                         mi->parts_loaded, mi->bodies_loaded, mi->sounds_loaded, mi->version);
                sim_hud_gpu_text(batch, lx + 10.0f * s, y + 21.0f * s, 10.2f * s, 0.65f, 0.82f, 0.94f, 1.0f, info);
                sim_hud_gpu_rect(batch, lx + half - 62.0f * s, y + 7.0f * s, 54.0f * s, 24.0f * s,
                                 mi->enabled ? 0.12f : 0.36f, mi->enabled ? 0.46f : 0.14f, mi->enabled ? 0.24f : 0.16f, 0.94f);
                sim_hud_gpu_text(batch, lx + half - 46.0f * s, y + 12.5f * s, 11.5f * s, 0.98f, 1.0f, 0.98f, 1.0f,
                                 mi->enabled ? "ON" : "OFF");
            }
        }

        sim_hud_gpu_text(batch, rx, B.py + 50.0f * s, 12.5f * s, ar, ag, ab, 1.0f, "TEXTUREPACKS (texturepacks/)");
        bool stock_on = (!mods || mods->active_pack_idx < 0);
        sim_hud_gpu_rect(batch, rx, B.py + 74.0f * s, half, 38.0f * s,
                         stock_on ? 0.14f : 0.07f, stock_on ? 0.34f : 0.11f, stock_on ? 0.46f : 0.17f, 0.92f);
        sim_hud_gpu_text(batch, rx + 10.0f * s, B.py + 79.0f * s, 12.0f * s, 0.96f, 0.98f, 1.0f, 1.0f, "Stock Procedural HD");
        sim_hud_gpu_text(batch, rx + 10.0f * s, B.py + 95.0f * s, 10.2f * s, 0.68f, 0.86f, 0.96f, 1.0f,
                         stock_on ? "ACTIVE (BUILT-IN PBR + PLANETS)" : "Built-in procedural HD textures");

        if (mods) {
            for (uint32_t i = 0; i < mods->pack_count && i < 7U; ++i) {
                const SimTexturePackInfo *pk = &mods->packs[i];
                float y = B.py + 116.0f * s + (float)i * 42.0f * s;
                bool act = (mods->active_pack_idx == (int32_t)i);
                sim_hud_gpu_rect(batch, rx, y, half, 38.0f * s,
                                 act ? 0.14f : 0.07f, act ? 0.34f : 0.11f, act ? 0.46f : 0.17f, 0.92f);
                sim_hud_gpu_text(batch, rx + 10.0f * s, y + 5.0f * s, 12.0f * s, 0.96f, 0.98f, 1.0f, 1.0f, pk->name);
                char pinfo[64];
                snprintf(pinfo, sizeof(pinfo), "Planets:%u  Sky:%s  Craft:%s%s",
                         pk->planet_tex_count, pk->has_skybox ? "Y" : "N",
                         pk->has_craft_atlas ? "Y" : "N", act ? "  [ACTIVE]" : "");
                sim_hud_gpu_text(batch, rx + 10.0f * s, y + 21.0f * s, 10.2f * s, 0.68f, 0.86f, 0.96f, 1.0f, pinfo);
            }
        }
    } else if (m->screen == SIM_MENU_SETTINGS) {
        SmnBox B = smn_center_box(win_w, win_h, 600.0f, 480.0f);
        float s = B.sc;
        sim_hud_gpu_panel(batch, B.px, B.py, B.pw, B.ph, ar, ag, ab);
        sim_hud_gpu_text(batch, B.px + 18.0f * s, B.py + 14.0f * s, 16.0f * s, 0.96f, 0.99f, 1.00f, 1.0f,
                         SIM_TR("GAME SETTINGS (settings.cfg)", "НАСТРОЙКИ ИГРЫ"));

        sim_hud_gpu_rect(batch, B.px + B.pw - 98.0f * s, B.py + 10.0f * s, 84.0f * s, 28.0f * s, 0.16f, 0.20f, 0.30f, 0.94f);
        sim_hud_gpu_text(batch, B.px + B.pw - 82.0f * s, B.py + 17.0f * s, 12.0f * s, 0.95f, 0.98f, 1.0f, 1.0f, SIM_TR("BACK", "НАЗАД"));

        const SimGameSettings *gs = &m->settings;
        char vals[11][48];
        snprintf(vals[0],  sizeof(vals[0]),  "%s", sim_lang_display_name(sim_lang_get()));
        snprintf(vals[1],  sizeof(vals[1]),  "%dx%d", gs->window_w, gs->window_h);
        snprintf(vals[2],  sizeof(vals[2]),  "%s", gs->fullscreen ? SIM_TR("FULLSCREEN", "ПОЛНЫЙ ЭКРАН") : SIM_TR("WINDOWED", "ОКНО"));
        snprintf(vals[3],  sizeof(vals[3]),  "%s / %d", gs->vsync ? "VSYNC" : "NO-VS", gs->fps_limit);
        snprintf(vals[4],  sizeof(vals[4]),  "%s", smn_shadow_name(gs->shadow_quality));
        snprintf(vals[5],  sizeof(vals[5]),  "%s", gs->bloom_enabled ? SIM_TR("ON", "ВКЛ") : SIM_TR("OFF", "ВЫКЛ"));
        snprintf(vals[6],  sizeof(vals[6]),  "%s", smn_terrain_name(gs->terrain_detail));
        snprintf(vals[7],  sizeof(vals[7]),  "%.20s", gs->active_pack_name);
        snprintf(vals[8],  sizeof(vals[8]),  "%.0f%%", gs->master_vol * 100.0f);
        snprintf(vals[9],  sizeof(vals[9]),  "%.0f%%", gs->sfx_vol * 100.0f);
        snprintf(vals[10], sizeof(vals[10]), "%.0f%%", gs->music_vol * 100.0f);

        const char *lbls_en[11] = {
            "LANGUAGE", "RESOLUTION", "DISPLAY MODE", "VSYNC / FPS", "SHADOW QUALITY", "OPTICAL BLOOM",
            "TERRAIN DETAIL", "TEXTUREPACK", "MASTER VOLUME", "SFX VOLUME", "MUSIC VOLUME"
        };
        const char *lbls_ru[11] = {
            "ЯЗЫК ИНТЕРФЕЙСА", "РАЗРЕШЕНИЕ", "РЕЖИМ ЭКРАНА", "VSYNC / FPS", "КАЧЕСТВО ТЕНЕЙ", "СВЕЧЕНИЕ BLOOM",
            "ДЕТАЛЬ РЕЛЬЕФА", "ТЕКСТУРПАК", "ОБЩАЯ ГРОМКОСТЬ", "ЗВУКИ (SFX)", "МУЗЫКА"
        };
        const char **lbls = sim_lang_is_ru() ? lbls_ru : lbls_en;

        float row_step = (B.ph - 108.0f * s) / 11.0f;
        float row_h = fmaxf(row_step - 4.0f * s, 20.0f * s);
        for (int i = 0; i < 11; ++i) {
            float y = B.py + 48.0f * s + (float)i * row_step;
            sim_hud_gpu_rect(batch, B.px + 16.0f * s, y, B.pw - 32.0f * s, row_h, 0.07f, 0.10f, 0.16f, 0.90f);
            sim_hud_gpu_text(batch, B.px + 26.0f * s, y + (row_h - 11.5f * s) * 0.5f, 11.5f * s, 0.84f, 0.92f, 0.98f, 1.0f, lbls[i]);
            float vw = 192.0f * s;
            sim_hud_gpu_rect(batch, B.px + B.pw - vw - 22.0f * s, y + 2.5f * s, vw, row_h - 5.0f * s,
                             (i == 0) ? 0.16f : 0.12f, (i == 0) ? 0.34f : 0.22f, (i == 0) ? 0.46f : 0.34f, 0.94f);
            sim_hud_gpu_text(batch, B.px + B.pw - vw - 10.0f * s, y + (row_h - 11.5f * s) * 0.5f, 11.5f * s, 0.98f, 0.96f, 0.72f, 1.0f, vals[i]);
        }

        sim_hud_gpu_rect(batch, B.px + 18.0f * s, B.py + B.ph - 50.0f * s, B.pw - 36.0f * s, 36.0f * s, 0.12f, 0.48f, 0.28f, 0.95f);
        sim_hud_gpu_text(batch, B.px + B.pw * 0.5f - 94.0f * s, B.py + B.ph - 39.0f * s, 13.0f * s, 0.96f, 1.00f, 0.96f, 1.0f,
                         SIM_TR("SAVE & APPLY", "СОХРАНИТЬ И ПРИМЕНИТЬ"));
    }

    if (m->status_timer_s > 0.01f && m->status_msg[0]) {
        float sc = smn_ui_scale(win_w, win_h);
        float tw = fminf(400.0f * sc, win_w - 28.0f), tx = (win_w - tw) * 0.5f, ty = win_h - 44.0f * sc;
        sim_hud_gpu_panel(batch, tx, ty, tw, 30.0f * sc, ar, ag, ab);
        sim_hud_gpu_text(batch, tx + 16.0f * sc, ty + 8.0f * sc, 12.0f * sc, 0.96f, 0.98f, 1.00f, 1.0f, m->status_msg);
    }
}

SimMenuAction sim_menu_handle_click(SimMenuState *m, SimModManager *mods, SimAudioSystem *audio,
                                    float mx, float my, float win_w, float win_h) {
    if (!m || m->screen == SIM_MENU_HIDDEN) return SIM_MENU_ACT_NONE;

    if (m->screen == SIM_MENU_MAIN) {
        SmnBox B = smn_main_box(win_w, win_h);
        float s = B.sc;
        float lpw = 58.0f * s, lph = 26.0f * s;
        if (smn_pt_in(mx, my, B.px + B.pw - lpw - 18.0f * s, B.py + 16.0f * s, lpw, lph)) {
            if (audio) sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.7f, 1.0f);
            sim_lang_toggle();
            m->settings.language = (int32_t)sim_lang_get();
            sim_settings_save(&m->settings, m->settings_path);
            smn_set_status(m, sim_lang_is_ru() ? "Язык: Русский" : "Language: English");
            return SIM_MENU_ACT_SETTINGS_CHANGED;
        }
        float by = B.py + 94.0f * s;
        float step = (B.ph - 108.0f * s) / 7.0f;
        float bh = fmaxf(step - 9.0f * s, 26.0f * s);
        for (int i = 0; i < 7; ++i) {
            float y = by + (float)i * step;
            if (smn_pt_in(mx, my, B.px + 18.0f * s, y, B.pw - 36.0f * s, bh)) {
                if (audio) sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.7f, 1.0f);
                if (i == 0) { m->screen = SIM_MENU_HIDDEN; m->has_active_session = true; return SIM_MENU_ACT_CONTINUE; }
                if (i == 1) { sim_menu_open(m, SIM_MENU_MISSIONS, mods); return SIM_MENU_ACT_CONSUMED; }
                if (i == 2) { sim_menu_open(m, SIM_MENU_WORLDS, mods);   return SIM_MENU_ACT_CONSUMED; }
                if (i == 3) { m->screen = SIM_MENU_HIDDEN;               return SIM_MENU_ACT_OPEN_VAB; }
                if (i == 4) { sim_menu_open(m, SIM_MENU_MODS, mods);     return SIM_MENU_ACT_CONSUMED; }
                if (i == 5) { sim_menu_open(m, SIM_MENU_SETTINGS, mods); return SIM_MENU_ACT_CONSUMED; }
                if (i == 6) { return SIM_MENU_ACT_QUIT; }
            }
        }
        return SIM_MENU_ACT_CONSUMED;
    }

    if (m->screen == SIM_MENU_MISSIONS) {
        SmnBox B = smn_center_box(win_w, win_h, 864.0f, 556.0f);
        float s = B.sc;
        float back_w = 88.0f * s, back_h = 28.0f * s;
        if (smn_pt_in(mx, my, B.px + B.pw - back_w - 14.0f * s, B.py + 8.0f * s, back_w, back_h)) {
            if (audio) sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.7f, 1.0f);
            m->screen = SIM_MENU_MAIN;
            return SIM_MENU_ACT_CONSUMED;
        }

        float pad = 12.0f * s;
        float top_y = B.py + 44.0f * s;
        float grid_h = B.ph - 68.0f * s;
        float col_gap = 10.0f * s;
        float row_gap = 5.0f * s;
        float cw = (B.pw - pad * 2.0f - col_gap) * 0.5f;
        float ch = (grid_h - row_gap * 6.0f) / 7.0f;

        for (int i = 0; i < (int)SIM_MISSION_COUNT; ++i) {
            int col_i = i & 1;
            int row_i = i >> 1;
            float cx = B.px + pad + (float)col_i * (cw + col_gap);
            float cy = top_y + (float)row_i * (ch + row_gap);
            if (smn_pt_in(mx, my, cx, cy, cw, ch)) {
                if (audio) sim_audio_play_oneshot(audio, SIM_SND_UI_CLICK, 0.85f, 1.08f);
                m->action_mission = (SimMissionId)i;
                m->screen = SIM_MENU_HIDDEN;
                m->has_active_session = true;
                return SIM_MENU_ACT_LAUNCH_MISSION;
            }
        }
        return SIM_MENU_ACT_CONSUMED;
    }

    if (m->screen == SIM_MENU_WORLDS) {
        SmnBox B = smn_center_box(win_w, win_h, 680.0f, 476.0f);
        float s = B.sc;
        float back_w = 84.0f * s, back_h = 28.0f * s;
        if (smn_pt_in(mx, my, B.px + B.pw - back_w - 14.0f * s, B.py + 10.0f * s, back_w, back_h)) {
            m->typing_world_name = false;
            m->screen = SIM_MENU_MAIN;
            return SIM_MENU_ACT_CONSUMED;
        }
        float row_h = 34.0f * s, row_step = 38.0f * s;
        for (uint32_t i = 0; i < m->world_count && i < 7U; ++i) {
            float y = B.py + 50.0f * s + (float)i * row_step;
            if (y + row_h > B.py + B.ph - 144.0f * s) break;
            if (smn_pt_in(mx, my, B.px + B.pw - 168.0f * s, y + 4.0f * s, 70.0f * s, row_h - 8.0f * s)) {
                smn_copy(m->action_world_name, sizeof(m->action_world_name), m->worlds[i].name);
                smn_copy(m->settings.last_world_name, sizeof(m->settings.last_world_name), m->worlds[i].name);
                m->screen = SIM_MENU_HIDDEN;
                m->has_active_session = true;
                return SIM_MENU_ACT_LOAD_WORLD;
            }
            if (smn_pt_in(mx, my, B.px + B.pw - 92.0f * s, y + 4.0f * s, 68.0f * s, row_h - 8.0f * s)) {
                sim_menu_delete_world(m, m->worlds[i].name);
                return SIM_MENU_ACT_CONSUMED;
            }
            if (smn_pt_in(mx, my, B.px + 16.0f * s, y, B.pw - 32.0f * s, row_h)) {
                m->selected_world = (int32_t)i;
                m->typing_world_name = false;
                return SIM_MENU_ACT_CONSUMED;
            }
        }

        float ny = B.py + B.ph - 138.0f * s;
        if (smn_pt_in(mx, my, B.px + 80.0f * s, ny + 34.0f * s, B.pw * 0.42f, 30.0f * s)) {
            m->typing_world_name = true;
            return SIM_MENU_ACT_CONSUMED;
        }
        m->typing_world_name = false;
        float dx = B.px + 92.0f * s + B.pw * 0.42f;
        float dw = B.px + B.pw - 18.0f * s - dx;
        if (smn_pt_in(mx, my, dx, ny + 34.0f * s, dw, 30.0f * s)) {
            m->new_difficulty = (SimDifficulty)(((int)m->new_difficulty + 1) % 3);
            return SIM_MENU_ACT_CONSUMED;
        }
        if (smn_pt_in(mx, my, B.px + 18.0f * s, ny + 76.0f * s, B.pw - 36.0f * s, 40.0f * s)) {
            smn_sanitize(m->new_world_name, m->action_world_name, sizeof(m->action_world_name));
            sim_menu_write_world_meta(m->worlds_root, m->action_world_name, m->new_difficulty);
            smn_copy(m->settings.last_world_name, sizeof(m->settings.last_world_name), m->action_world_name);
            m->screen = SIM_MENU_HIDDEN;
            m->has_active_session = true;
            return SIM_MENU_ACT_CREATE_WORLD;
        }
        return SIM_MENU_ACT_CONSUMED;
    }

    if (m->screen == SIM_MENU_MODS) {
        SmnBox B = smn_center_box(win_w, win_h, 760.0f, 472.0f);
        float s = B.sc;
        if (smn_pt_in(mx, my, B.px + B.pw - 98.0f * s, B.py + 10.0f * s, 84.0f * s, 28.0f * s)) {
            m->screen = SIM_MENU_MAIN;
            return SIM_MENU_ACT_CONSUMED;
        }
        if (mods && smn_pt_in(mx, my, B.px + B.pw - 194.0f * s, B.py + 10.0f * s, 88.0f * s, 28.0f * s)) {
            sim_mods_rescan(mods);
            smn_set_status(m, "Rescanned mods/ & texturepacks/");
            return SIM_MENU_ACT_RELOAD_ASSETS;
        }

        float half = (B.pw - 44.0f * s) * 0.5f;
        float lx = B.px + 16.0f * s, rx = B.px + 28.0f * s + half;
        if (mods) {
            for (uint32_t i = 0; i < mods->mod_count && i < 8U; ++i) {
                float y = B.py + 74.0f * s + (float)i * 42.0f * s;
                if (smn_pt_in(mx, my, lx, y, half, 38.0f * s)) {
                    sim_mods_toggle_mod(mods, i);
                    smn_set_status(m, mods->mods[i].enabled ? "Mod enabled" : "Mod disabled");
                    return SIM_MENU_ACT_RELOAD_ASSETS;
                }
            }
            if (smn_pt_in(mx, my, rx, B.py + 74.0f * s, half, 38.0f * s)) {
                sim_mods_select_pack(mods, -1);
                smn_copy(m->settings.active_pack_name, sizeof(m->settings.active_pack_name), "Stock");
                sim_settings_save(&m->settings, m->settings_path);
                smn_set_status(m, "Selected Stock Procedural HD");
                return SIM_MENU_ACT_RELOAD_ASSETS;
            }
            for (uint32_t i = 0; i < mods->pack_count && i < 7U; ++i) {
                float y = B.py + 116.0f * s + (float)i * 42.0f * s;
                if (smn_pt_in(mx, my, rx, y, half, 38.0f * s)) {
                    sim_mods_select_pack(mods, (int32_t)i);
                    smn_copy(m->settings.active_pack_name, sizeof(m->settings.active_pack_name), mods->packs[i].name);
                    sim_settings_save(&m->settings, m->settings_path);
                    smn_set_status(m, "Texturepack queued for hot-reload");
                    return SIM_MENU_ACT_RELOAD_ASSETS;
                }
            }
        }
        return SIM_MENU_ACT_CONSUMED;
    }

    if (m->screen == SIM_MENU_SETTINGS) {
        SmnBox B = smn_center_box(win_w, win_h, 600.0f, 480.0f);
        float s = B.sc;
        if (smn_pt_in(mx, my, B.px + B.pw - 98.0f * s, B.py + 10.0f * s, 84.0f * s, 28.0f * s)) {
            m->screen = SIM_MENU_MAIN;
            return SIM_MENU_ACT_CONSUMED;
        }
        SimGameSettings *gs = &m->settings;
        float row_step = (B.ph - 108.0f * s) / 11.0f;
        float row_h = fmaxf(row_step - 4.0f * s, 20.0f * s);
        for (int i = 0; i < 11; ++i) {
            float y = B.py + 48.0f * s + (float)i * row_step;
            if (smn_pt_in(mx, my, B.px + 16.0f * s, y, B.pw - 32.0f * s, row_h)) {
                if (i == 0) {
                    sim_lang_toggle();
                    gs->language = (int32_t)sim_lang_get();
                } else if (i == 1) {
                    int next = 0;
                    for (int r = 0; r < 4; ++r) {
                        if (gs->window_w == SM_RES_W[r]) { next = (r + 1) % 4; break; }
                    }
                    gs->window_w = SM_RES_W[next];
                    gs->window_h = SM_RES_H[next];
                } else if (i == 2) {
                    gs->fullscreen = !gs->fullscreen;
                } else if (i == 3) {
                    if (gs->vsync) { gs->vsync = false; gs->fps_limit = 60; }
                    else if (gs->fps_limit == 60) { gs->fps_limit = 120; }
                    else if (gs->fps_limit == 120) { gs->fps_limit = 0; }
                    else { gs->vsync = true; gs->fps_limit = 60; }
                } else if (i == 4) {
                    gs->shadow_quality = (gs->shadow_quality + 1) % 3;
                } else if (i == 5) {
                    gs->bloom_enabled = !gs->bloom_enabled;
                } else if (i == 6) {
                    gs->terrain_detail = (gs->terrain_detail + 1) % 3;
                } else if (i == 7 && mods) {
                    int32_t np = mods->active_pack_idx + 1;
                    if (np >= (int32_t)mods->pack_count) np = -1;
                    sim_mods_select_pack(mods, np);
                    smn_copy(gs->active_pack_name, sizeof(gs->active_pack_name),
                             (np >= 0) ? mods->packs[np].name : "Stock");
                } else if (i == 8) {
                    gs->master_vol = (gs->master_vol >= 0.99f) ? 0.0f : sim_clampf(gs->master_vol + 0.15f, 0.0f, 1.0f);
                } else if (i == 9) {
                    gs->sfx_vol    = (gs->sfx_vol    >= 0.99f) ? 0.0f : sim_clampf(gs->sfx_vol    + 0.15f, 0.0f, 1.0f);
                } else if (i == 10) {
                    gs->music_vol  = (gs->music_vol  >= 0.99f) ? 0.0f : sim_clampf(gs->music_vol  + 0.15f, 0.0f, 1.0f);
                }
                if (audio) sim_audio_set_volumes(audio, gs->master_vol, gs->sfx_vol, gs->music_vol);
                return SIM_MENU_ACT_SETTINGS_CHANGED;
            }
        }
        if (smn_pt_in(mx, my, B.px + 18.0f * s, B.py + B.ph - 50.0f * s, B.pw - 36.0f * s, 36.0f * s)) {
            sim_settings_save(gs, m->settings_path);
            smn_set_status(m, SIM_TR("Saved settings.cfg", "Настройки сохранены"));
            return SIM_MENU_ACT_SETTINGS_CHANGED;
        }
        return SIM_MENU_ACT_CONSUMED;
    }

    return SIM_MENU_ACT_CONSUMED;
}

SimMenuAction sim_menu_handle_char(SimMenuState *m, char ch) {
    if (!m || m->screen == SIM_MENU_HIDDEN) return SIM_MENU_ACT_NONE;

    if (ch == 27) {
        if (m->typing_world_name) { m->typing_world_name = false; return SIM_MENU_ACT_CONSUMED; }
        if (m->screen != SIM_MENU_MAIN) { m->screen = SIM_MENU_MAIN; return SIM_MENU_ACT_CONSUMED; }
        if (m->has_active_session) { m->screen = SIM_MENU_HIDDEN; return SIM_MENU_ACT_CONTINUE; }
        return SIM_MENU_ACT_CONSUMED;
    }

    if (m->screen == SIM_MENU_WORLDS && m->typing_world_name) {
        if (ch == '\r' || ch == '\n') {
            m->typing_world_name = false;
            return SIM_MENU_ACT_CONSUMED;
        }
        if (ch == '\b' || ch == 127) {
            if (m->new_world_len > 0) {
                m->new_world_name[--m->new_world_len] = '\0';
            }
            return SIM_MENU_ACT_CONSUMED;
        }
        if ((isalnum((unsigned char)ch) || ch == '_' || ch == '-' || ch == ' ') &&
            m->new_world_len + 1 < SIM_WORLD_NAME_MAX) {
            m->new_world_name[m->new_world_len++] = ch;
            m->new_world_name[m->new_world_len]   = '\0';
        }
        return SIM_MENU_ACT_CONSUMED;
    }
    return SIM_MENU_ACT_NONE;
}
