#include "sim_audio.h"

#include <SDL2/SDL.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *SA_SOUND_KEYS[SIM_SND_COUNT] = {
    "engine_roar",
    "wind_maxq",
    "rcs_hiss",
    "pyro_stage",
    "chute_open",
    "explosion",
    "tinnitus",
    "crash_music",
    "ambient_space",
    "ui_click"
};

static const bool SA_IS_MUSIC[SIM_SND_COUNT] = {
    false, /* engine_roar */
    false, /* wind_maxq */
    false, /* rcs_hiss */
    false, /* pyro_stage */
    false, /* chute_open */
    false, /* explosion */
    false, /* tinnitus */
    true,  /* crash_music */
    true,  /* ambient_space */
    false  /* ui_click */
};

static void sa_str_copy(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static uint16_t sa_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t sa_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static float sa_clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

const char *sim_audio_sound_key(SimSoundId id) {
    if ((int)id < 0 || id >= SIM_SND_COUNT) return "";
    return SA_SOUND_KEYS[id];
}

/* ============================================================================
 * Pure-C RIFF/WAVE Loader (PCM 8/16/24-bit & IEEE Float32 -> 44100 Stereo F32)
 * Zero runtime procedural synthesis: strictly decodes disk/mod .wav files!
 * ============================================================================ */

void sim_audio_clip_free(SimWavClip *clip) {
    if (!clip) return;
    free(clip->samples);
    memset(clip, 0, sizeof(*clip));
}

bool sim_audio_load_wav_file(const char *path, SimWavClip *out_clip) {
    if (!path || !out_clip) return false;
    memset(out_clip, 0, sizeof(*out_clip));

    FILE *f = fopen(path, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long lsz = ftell(f);
    if (lsz < 44 || lsz > 64L * 1024L * 1024L) { fclose(f); return false; }
    rewind(f);

    size_t sz = (size_t)lsz;
    uint8_t *buf = (uint8_t *)malloc(sz);
    if (!buf) { fclose(f); return false; }
    if (fread(buf, 1, sz, f) != sz) { free(buf); fclose(f); return false; }
    fclose(f);

    if (memcmp(buf, "RIFF", 4) != 0 || memcmp(buf + 8, "WAVE", 4) != 0) {
        free(buf);
        return false;
    }

    uint16_t audio_fmt = 0;
    uint16_t num_ch = 0;
    uint32_t sample_rate = 0;
    uint16_t bits_per_sample = 0;
    const uint8_t *pcm_data = NULL;
    uint32_t pcm_bytes = 0;

    size_t pos = 12;
    while (pos + 8 <= sz) {
        const uint8_t *cid = buf + pos;
        uint32_t clen = sa_le32(buf + pos + 4);
        const uint8_t *cdata = buf + pos + 8;
        if (pos + 8 + clen > sz) clen = (uint32_t)(sz - (pos + 8));

        if (memcmp(cid, "fmt ", 4) == 0 && clen >= 16) {
            audio_fmt       = sa_le16(cdata + 0);
            num_ch          = sa_le16(cdata + 2);
            sample_rate     = sa_le32(cdata + 4);
            bits_per_sample = sa_le16(cdata + 14);
        } else if (memcmp(cid, "data", 4) == 0 && clen > 0) {
            pcm_data  = cdata;
            pcm_bytes = clen;
        }
        /* RIFF chunks are word-aligned (even size) */
        pos += 8 + (size_t)((clen + 1U) & ~1U);
    }

    bool fmt_ok = ((audio_fmt == 1 && (bits_per_sample == 8 || bits_per_sample == 16 || bits_per_sample == 24)) ||
                   (audio_fmt == 3 && bits_per_sample == 32));
    if (!fmt_ok || (num_ch != 1 && num_ch != 2) || sample_rate < 4000 || sample_rate > 192000 || !pcm_data) {
        free(buf);
        return false;
    }

    uint32_t bytes_per_sample = bits_per_sample / 8U;
    uint32_t src_frame_bytes  = bytes_per_sample * num_ch;
    uint32_t src_frames       = pcm_bytes / src_frame_bytes;
    if (src_frames == 0) {
        free(buf);
        return false;
    }

    /* Decode source into intermediate stereo float32 */
    float *src_st = (float *)malloc((size_t)src_frames * 2U * sizeof(float));
    if (!src_st) {
        free(buf);
        return false;
    }

    for (uint32_t i = 0; i < src_frames; ++i) {
        const uint8_t *fp = pcm_data + (size_t)i * src_frame_bytes;
        float lr[2] = { 0.0f, 0.0f };
        for (uint16_t ch = 0; ch < num_ch; ++ch) {
            const uint8_t *sp = fp + (size_t)ch * bytes_per_sample;
            float s = 0.0f;
            if (audio_fmt == 1 && bits_per_sample == 8) {
                s = ((float)sp[0] - 128.0f) / 128.0f;
            } else if (audio_fmt == 1 && bits_per_sample == 16) {
                int16_t v = (int16_t)sa_le16(sp);
                s = (float)v / 32768.0f;
            } else if (audio_fmt == 1 && bits_per_sample == 24) {
                int32_t v = (int32_t)((uint32_t)sp[0] | ((uint32_t)sp[1] << 8) | ((uint32_t)sp[2] << 16));
                if (v & 0x800000) v |= ~0xFFFFFF;
                s = (float)v / 8388608.0f;
            } else if (audio_fmt == 3 && bits_per_sample == 32) {
                uint32_t u = sa_le32(sp);
                memcpy(&s, &u, sizeof(float));
            }
            lr[ch] = sa_clampf(s, -1.0f, 1.0f);
        }
        if (num_ch == 1) lr[1] = lr[0];
        src_st[i * 2U + 0] = lr[0];
        src_st[i * 2U + 1] = lr[1];
    }
    free(buf);

    /* Linearly resample to SIM_AUDIO_SAMPLE_RATE if needed */
    if (sample_rate == SIM_AUDIO_SAMPLE_RATE) {
        out_clip->samples     = src_st;
        out_clip->frame_count = src_frames;
    } else {
        double ratio = (double)SIM_AUDIO_SAMPLE_RATE / (double)sample_rate;
        uint32_t dst_frames = (uint32_t)ceil((double)src_frames * ratio);
        if (dst_frames == 0) dst_frames = 1;
        float *dst_st = (float *)malloc((size_t)dst_frames * 2U * sizeof(float));
        if (!dst_st) {
            free(src_st);
            return false;
        }
        for (uint32_t i = 0; i < dst_frames; ++i) {
            double sf = (double)i / ratio;
            uint32_t i0 = (uint32_t)sf;
            float frac = (float)(sf - (double)i0);
            if (i0 >= src_frames - 1U) {
                i0 = src_frames - 1U;
                dst_st[i * 2U + 0] = src_st[i0 * 2U + 0];
                dst_st[i * 2U + 1] = src_st[i0 * 2U + 1];
            } else {
                uint32_t i1 = i0 + 1U;
                dst_st[i * 2U + 0] = src_st[i0 * 2U + 0] * (1.0f - frac) + src_st[i1 * 2U + 0] * frac;
                dst_st[i * 2U + 1] = src_st[i0 * 2U + 1] * (1.0f - frac) + src_st[i1 * 2U + 1] * frac;
            }
        }
        free(src_st);
        out_clip->samples     = dst_st;
        out_clip->frame_count = dst_frames;
    }

    out_clip->loaded = true;
    sa_str_copy(out_clip->source_path, sizeof(out_clip->source_path), path);
    return true;
}

/* ============================================================================
 * Real-Time Stereo Float32 WAV Mixer (SDL2 Audio Callback)
 * ============================================================================ */

static void sa_sample_interp(const SimWavClip *clip, double pos, bool wrap,
                             float *out_l, float *out_r) {
    uint32_t n = clip->frame_count;
    uint32_t i0 = (uint32_t)pos;
    float frac = (float)(pos - (double)i0);
    if (i0 >= n) i0 = wrap ? (i0 % n) : (n - 1U);
    uint32_t i1 = i0 + 1U;
    if (i1 >= n) i1 = wrap ? 0U : (n - 1U);

    *out_l = clip->samples[i0 * 2U + 0] * (1.0f - frac) + clip->samples[i1 * 2U + 0] * frac;
    *out_r = clip->samples[i0 * 2U + 1] * (1.0f - frac) + clip->samples[i1 * 2U + 1] * frac;
}

void sim_audio_mix_frames(SimAudioSystem *aud, float *out_interleaved, uint32_t num_frames) {
    if (!out_interleaved || num_frames == 0) return;
    memset(out_interleaved, 0, (size_t)num_frames * SIM_AUDIO_CHANNELS * sizeof(float));
    if (!aud || !aud->initialized || aud->muted || aud->master_vol <= 0.001f) return;

    const float ramp_alpha = 1.0f / (float)(SIM_AUDIO_SAMPLE_RATE / 18U); /* ~55 ms smooth ramp */

    /* 1. Mix active looping channels (engine, wind, RCS, tinnitus, crash music, space ambient) */
    for (int id = 0; id < (int)SIM_SND_COUNT; ++id) {
        SimLoopChannel *ch = &aud->loops[id];
        const SimWavClip *clip = &aud->clips[id];
        if (!clip->loaded || clip->frame_count < 2U) continue;
        if (!ch->active && ch->gain_cur <= 0.0005f && ch->gain_target <= 0.0005f) continue;

        float bus_vol = aud->master_vol * (SA_IS_MUSIC[id] ? aud->music_vol : aud->sfx_vol);
        double fn = (double)clip->frame_count;

        for (uint32_t i = 0; i < num_frames; ++i) {
            ch->gain_cur     += (ch->gain_target     - ch->gain_cur)     * ramp_alpha;
            ch->pitch_cur    += (ch->pitch_target    - ch->pitch_cur)    * ramp_alpha;
            ch->lp_alpha_cur += (ch->lp_alpha_target - ch->lp_alpha_cur) * ramp_alpha;
            if (ch->gain_cur > 0.0004f) {
                float sl, sr;
                sa_sample_interp(clip, ch->play_pos, true, &sl, &sr);
                /* KSP-style vacuum / hull conduction low-pass muffling */
                float lpa = sa_clampf(ch->lp_alpha_cur, 0.04f, 1.0f);
                if (lpa < 0.995f) {
                    ch->lp_state_l += lpa * (sl - ch->lp_state_l);
                    ch->lp_state_r += lpa * (sr - ch->lp_state_r);
                    sl = ch->lp_state_l;
                    sr = ch->lp_state_r;
                } else {
                    ch->lp_state_l = sl;
                    ch->lp_state_r = sr;
                }
                float g = ch->gain_cur * bus_vol;
                out_interleaved[i * 2U + 0] += sl * g;
                out_interleaved[i * 2U + 1] += sr * g;
            }
            ch->play_pos += (double)sa_clampf(ch->pitch_cur, 0.25f, 3.0f);
            if (ch->play_pos >= fn) ch->play_pos = fmod(ch->play_pos, fn);
        }
        ch->active = (ch->gain_cur > 0.0005f || ch->gain_target > 0.0005f);
    }

    /* 2. Mix polyphonic one-shot WAV voices (explosion, pyro, chute, UI click) */
    for (uint32_t v = 0; v < SIM_AUDIO_MAX_VOICES; ++v) {
        SimOneShotVoice *vo = &aud->voices[v];
        if (!vo->active) continue;
        if ((int)vo->sound_id < 0 || vo->sound_id >= SIM_SND_COUNT) {
            vo->active = false;
            continue;
        }
        const SimWavClip *clip = &aud->clips[vo->sound_id];
        if (!clip->loaded || clip->frame_count == 0) {
            vo->active = false;
            continue;
        }
        float bus_vol = aud->master_vol * (vo->is_music ? aud->music_vol : aud->sfx_vol);
        float g = vo->gain * bus_vol;
        double step = (double)sa_clampf(vo->pitch, 0.25f, 3.0f);
        double fn = (double)clip->frame_count;

        for (uint32_t i = 0; i < num_frames; ++i) {
            if (vo->play_pos >= fn) {
                vo->active = false;
                break;
            }
            float sl, sr;
            sa_sample_interp(clip, vo->play_pos, false, &sl, &sr);
            out_interleaved[i * 2U + 0] += sl * g;
            out_interleaved[i * 2U + 1] += sr * g;
            vo->play_pos += step;
        }
    }

    /* 3. Soft saturating limiter (prevents harsh digital clipping on loud explosions + engines) */
    uint32_t total_samples = num_frames * SIM_AUDIO_CHANNELS;
    for (uint32_t i = 0; i < total_samples; ++i) {
        float x = out_interleaved[i];
        if (x > 0.92f || x < -0.92f) {
            out_interleaved[i] = tanhf(x);
        }
    }
}

static void sa_sdl_callback(void *userdata, Uint8 *stream, int len) {
    SimAudioSystem *aud = (SimAudioSystem *)userdata;
    uint32_t frames = (uint32_t)len / (SIM_AUDIO_CHANNELS * (uint32_t)sizeof(float));
    sim_audio_mix_frames(aud, (float *)stream, frames);
}

/* ============================================================================
 * Public Lifecycle, Mod-Aware WAV Asset Loading & Telemetry-Driven Mixing
 * ============================================================================ */

static void sa_lock(const SimAudioSystem *aud) {
    if (aud && aud->device_open && aud->sdl_dev_id != 0) {
        SDL_LockAudioDevice((SDL_AudioDeviceID)aud->sdl_dev_id);
    }
}

static void sa_unlock(const SimAudioSystem *aud) {
    if (aud && aud->device_open && aud->sdl_dev_id != 0) {
        SDL_UnlockAudioDevice((SDL_AudioDeviceID)aud->sdl_dev_id);
    }
}

uint32_t sim_audio_reload_assets(SimAudioSystem *aud, const SimModManager *mods) {
    if (!aud) return 0;

    SimWavClip new_clips[SIM_SND_COUNT];
    memset(new_clips, 0, sizeof(new_clips));
    uint32_t loaded_cnt = 0;

    for (int id = 0; id < (int)SIM_SND_COUNT; ++id) {
        const char *key = SA_SOUND_KEYS[id];
        bool ok = false;

        /* 1. Check enabled mod override first: mods/<mod>/sounds/<key>.wav */
        if (mods) {
            const char *mod_wav = sim_mods_find_sound_path(mods, key);
            if (mod_wav && sim_audio_load_wav_file(mod_wav, &new_clips[id])) {
                ok = true;
            }
        }
        /* 2. Fall back to base game WAV directory: <sounds_root>/<key>.wav */
        if (!ok) {
            char path[320];
            snprintf(path, sizeof(path), "%.120s/%s.wav", aud->sounds_root, key);
            ok = sim_audio_load_wav_file(path, &new_clips[id]);
        }
        if (ok) loaded_cnt++;
    }

    sa_lock(aud);
    for (int id = 0; id < (int)SIM_SND_COUNT; ++id) {
        sim_audio_clip_free(&aud->clips[id]);
        aud->clips[id] = new_clips[id];
        aud->loops[id].play_pos = 0.0;
    }
    memset(aud->voices, 0, sizeof(aud->voices));
    sa_unlock(aud);

    fprintf(stdout, "[SimAudio] Loaded %u/%u WAV clips from %s (+ mod overrides)\n",
            loaded_cnt, (uint32_t)SIM_SND_COUNT, aud->sounds_root);
    return loaded_cnt;
}

bool sim_audio_init(SimAudioSystem *aud, const char *sounds_dir, const SimModManager *mods) {
    if (!aud) return false;
    memset(aud, 0, sizeof(*aud));
    sa_str_copy(aud->sounds_root, sizeof(aud->sounds_root),
                (sounds_dir && sounds_dir[0]) ? sounds_dir : "assets/sounds");
    aud->master_vol = 0.85f;
    aud->sfx_vol    = 0.85f;
    aud->music_vol  = 0.65f;
    aud->initialized = true;

    aud->rng_state = 0x65A1F923U;
    for (int i = 0; i < (int)SIM_SND_COUNT; ++i) {
        aud->loops[i].pitch_cur = 1.0f;
        aud->loops[i].pitch_target = 1.0f;
        aud->loops[i].lp_alpha_cur = 1.0f;
        aud->loops[i].lp_alpha_target = 1.0f;
    }

    /* Try opening SDL2 audio device; never fail startup if running headless/without speaker */
    if ((SDL_WasInit(SDL_INIT_AUDIO) & SDL_INIT_AUDIO) == 0) {
        SDL_InitSubSystem(SDL_INIT_AUDIO);
    }

    SDL_AudioSpec want, have;
    memset(&want, 0, sizeof(want));
    memset(&have, 0, sizeof(have));
    want.freq     = (int)SIM_AUDIO_SAMPLE_RATE;
    want.format   = AUDIO_F32SYS;
    want.channels = (Uint8)SIM_AUDIO_CHANNELS;
    want.samples  = 1024;
    want.callback = sa_sdl_callback;
    want.userdata = aud;

    SDL_AudioDeviceID dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
    if (dev != 0) {
        aud->sdl_dev_id = (uint32_t)dev;
        aud->device_open = true;
        SDL_PauseAudioDevice(dev, 0);
        fprintf(stdout, "[SimAudio] SDL2 Audio ready (%d Hz, %u ch, float32)\n",
                have.freq, (unsigned)have.channels);
    } else {
        fprintf(stdout, "[SimAudio] Headless/silent mode (SDL_OpenAudioDevice: %s)\n", SDL_GetError());
    }

    sim_audio_reload_assets(aud, mods);
    return true;
}

void sim_audio_play_oneshot(SimAudioSystem *aud, SimSoundId id, float gain, float pitch) {
    if (!aud || !aud->initialized || (int)id < 0 || id >= SIM_SND_COUNT) return;
    if (!aud->clips[id].loaded) return;

    sa_lock(aud);
    int slot = -1;
    for (uint32_t i = 0; i < SIM_AUDIO_MAX_VOICES; ++i) {
        if (!aud->voices[i].active) { slot = (int)i; break; }
    }
    if (slot < 0) slot = 0; /* Steal oldest voice if saturated */
    aud->voices[slot].active   = true;
    aud->voices[slot].sound_id = id;
    aud->voices[slot].is_music = SA_IS_MUSIC[id];
    aud->voices[slot].play_pos = 0.0;
    /* Subtle natural pitch variation (+/- 3.5%) on repeated clicks/explosions/pyro */
    uint32_t x = aud->rng_state ? aud->rng_state : 0x12345678U;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    aud->rng_state = x;
    float jitter = 1.0f;
    if (id == SIM_SND_UI_CLICK || id == SIM_SND_EXPLOSION || id == SIM_SND_PYRO_STAGE) {
        float u = ((float)(x & 0xFFFFU) / 65535.0f) * 2.0f - 1.0f;
        jitter = 1.0f + u * 0.035f;
    }
    aud->voices[slot].gain     = sa_clampf(gain, 0.0f, 1.5f);
    aud->voices[slot].pitch    = sa_clampf(pitch * jitter, 0.25f, 3.0f);
    sa_unlock(aud);
}

void sim_audio_set_loop(SimAudioSystem *aud, SimSoundId id, float target_gain, float target_pitch) {
    if (!aud || !aud->initialized || (int)id < 0 || id >= SIM_SND_COUNT) return;
    sa_lock(aud);
    aud->loops[id].gain_target  = sa_clampf(target_gain, 0.0f, 1.2f);
    aud->loops[id].pitch_target = sa_clampf(target_pitch, 0.35f, 2.5f);
    if (aud->loops[id].gain_target > 0.001f) aud->loops[id].active = true;
    sa_unlock(aud);
}

void sim_audio_update_state(SimAudioSystem *aud,
                            const SimVessel *vessel,
                            const SimRcsState *rcs,
                            bool in_menu_or_vab,
                            bool map_mode,
                            bool paused,
                            bool crash_scene_active,
                            double crash_elapsed_s) {
    if (!aud || !aud->initialized) return;

    float g_eng = 0.0f, p_eng = 1.0f, lp_eng = 1.0f;
    float g_wnd = 0.0f, p_wnd = 1.0f;
    float g_rcs = 0.0f;
    float g_tin = 0.0f;
    float g_crm = 0.0f;
    float g_amb = 0.0f;

    if (crash_scene_active) {
        /* Directed Crash Sequence Audio Timeline:
         * 0.0..1.8s: sudden cutoff of all flight noise + sharp tinnitus ringing (~2.8 kHz WAV)
         * 1.8..3.8s: tinnitus fades smoothly out while somber minor crash music fades in */
        if (crash_elapsed_s < 3.6) {
            float fade_out = 1.0f - sim_smoothstepf(1.4f, 3.6f, (float)crash_elapsed_s);
            g_tin = 0.72f * fade_out;
        }
        if (crash_elapsed_s > 1.5) {
            float fade_in = sim_smoothstepf(1.5f, 3.8f, (float)crash_elapsed_s);
            g_crm = 0.62f * fade_in;
        }
    } else if (in_menu_or_vab) {
        g_amb = 0.42f;
    } else if (vessel && !paused) {
        /* 1. Rocket Engine Roar (KSP-style: crisp crackle at sea level -> muffled hull rumble in vacuum!) */
        if (!map_mode && vessel->current_thrust_n > 10.0) {
            float thr = sa_clampf((float)vessel->throttle, 0.0f, 1.0f);
            float atm = sa_clampf((float)vessel->atmo_pressure_atm, 0.0f, 1.0f);
            float atm_curve = sqrtf(atm);
            g_eng  = (0.24f + 0.68f * thr) * (0.44f + 0.56f * atm_curve);
            p_eng  = 0.82f + 0.30f * thr + 0.06f * (1.0f - atm_curve);
            /* Smoothly roll off high crackle in space (0.09 -> ~650 Hz warm hull rumble, 1.0 -> open sea-level) */
            lp_eng = 0.09f + 0.91f * atm_curve;
        }
        /* 2. Aerodynamic Wind / Max-Q Rush */
        if (!map_mode && vessel->dyn_pressure_pa > 80.0) {
            float q_norm = sa_clampf((float)(vessel->dyn_pressure_pa / 32000.0), 0.0f, 1.0f);
            g_wnd = sqrtf(q_norm) * 0.65f;
            p_wnd = 0.75f + 0.65f * q_norm;
        }
        /* 3. Cold-Gas RCS Hiss */
        if (!map_mode && rcs && rcs->enabled) {
            float sum = 0.0f;
            for (uint32_t i = 0; i < SIM_RCS_NOZZLE_COUNT; ++i) sum += rcs->jet_fire[i];
            if (sum > 0.02f) g_rcs = sa_clampf(sum * 0.22f, 0.0f, 0.48f);
        }
        /* 4. Space / Orbital Ambient (fades in gently in high atmosphere / vacuum / map view) */
        float vac = 1.0f - sa_clampf((float)vessel->atmo_pressure_atm * 3.0f, 0.0f, 1.0f);
        float quiet = 1.0f - sa_clampf(g_eng * 0.85f, 0.0f, 0.75f);
        g_amb = (map_mode ? 0.48f : (0.12f + 0.36f * vac)) * quiet;
    }

    sa_lock(aud);
    aud->loops[SIM_SND_ENGINE_ROAR].gain_target     = g_eng;
    aud->loops[SIM_SND_ENGINE_ROAR].pitch_target    = p_eng;
    aud->loops[SIM_SND_ENGINE_ROAR].lp_alpha_target = lp_eng;
    aud->loops[SIM_SND_WIND_MAXQ].gain_target      = g_wnd;
    aud->loops[SIM_SND_WIND_MAXQ].pitch_target     = p_wnd;
    aud->loops[SIM_SND_RCS_HISS].gain_target       = g_rcs;
    aud->loops[SIM_SND_RCS_HISS].pitch_target      = 1.0f;
    aud->loops[SIM_SND_TINNITUS].gain_target       = g_tin;
    aud->loops[SIM_SND_TINNITUS].pitch_target      = 1.0f;
    aud->loops[SIM_SND_CRASH_MUSIC].gain_target    = g_crm;
    aud->loops[SIM_SND_CRASH_MUSIC].pitch_target   = 1.0f;
    aud->loops[SIM_SND_AMBIENT_SPACE].gain_target  = g_amb;
    aud->loops[SIM_SND_AMBIENT_SPACE].pitch_target = 1.0f;
    for (int i = 0; i < (int)SIM_SND_COUNT; ++i) {
        if (aud->loops[i].gain_target > 0.001f) aud->loops[i].active = true;
    }
    sa_unlock(aud);
}

void sim_audio_set_volumes(SimAudioSystem *aud, float master, float sfx, float music) {
    if (!aud) return;
    sa_lock(aud);
    aud->master_vol = sa_clampf(master, 0.0f, 1.0f);
    aud->sfx_vol    = sa_clampf(sfx,    0.0f, 1.0f);
    aud->music_vol  = sa_clampf(music,  0.0f, 1.0f);
    sa_unlock(aud);
}

void sim_audio_shutdown(SimAudioSystem *aud) {
    if (!aud) return;
    if (aud->device_open && aud->sdl_dev_id != 0) {
        SDL_CloseAudioDevice((SDL_AudioDeviceID)aud->sdl_dev_id);
        aud->sdl_dev_id = 0;
        aud->device_open = false;
    }
    for (int i = 0; i < (int)SIM_SND_COUNT; ++i) {
        sim_audio_clip_free(&aud->clips[i]);
    }
    memset(aud, 0, sizeof(*aud));
}
