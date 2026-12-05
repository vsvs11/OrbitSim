#ifndef SIM_AUDIO_H
#define SIM_AUDIO_H

#include "sim_core.h"
#include "sim_vessel.h"
#include "sim_world.h"
#include "sim_mods.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_AUDIO_SAMPLE_RATE    44100U
#define SIM_AUDIO_CHANNELS       2U
#define SIM_AUDIO_MAX_VOICES     16U

typedef enum {
    SIM_SND_ENGINE_ROAR = 0,  /* assets/sounds/engine_roar.wav   (loop) */
    SIM_SND_WIND_MAXQ,        /* assets/sounds/wind_maxq.wav     (loop) */
    SIM_SND_RCS_HISS,         /* assets/sounds/rcs_hiss.wav      (loop) */
    SIM_SND_PYRO_STAGE,       /* assets/sounds/pyro_stage.wav    (one-shot) */
    SIM_SND_CHUTE_OPEN,       /* assets/sounds/chute_open.wav    (one-shot) */
    SIM_SND_EXPLOSION,        /* assets/sounds/explosion.wav     (one-shot) */
    SIM_SND_TINNITUS,         /* assets/sounds/tinnitus.wav      (loop, crash shock) */
    SIM_SND_CRASH_MUSIC,      /* assets/sounds/crash_music.wav   (loop, dramatic minor) */
    SIM_SND_AMBIENT_SPACE,    /* assets/sounds/ambient_space.wav (loop, Lydian space ambient) */
    SIM_SND_UI_CLICK,         /* assets/sounds/ui_click.wav      (one-shot) */
    SIM_SND_COUNT
} SimSoundId;

typedef struct {
    bool loaded;
    float *samples;           /* Interleaved stereo float32 at SIM_AUDIO_SAMPLE_RATE */
    uint32_t frame_count;     /* Number of stereo frames */
    char source_path[SIM_MODS_PATH_MAX];
} SimWavClip;

typedef struct {
    bool active;
    SimSoundId sound_id;
    bool is_music;
    double play_pos;          /* Fractional stereo frame index */
    float gain;
    float pitch;
} SimOneShotVoice;

typedef struct {
    bool active;
    double play_pos;
    float gain_cur;
    float gain_target;
    float pitch_cur;
    float pitch_target;
    float lp_alpha_cur;       /* 1.0 = bright sea-level, ~0.07 = muffled vacuum/hull */
    float lp_alpha_target;
    float lp_state_l;
    float lp_state_r;
} SimLoopChannel;

typedef struct {
    bool initialized;
    bool device_open;
    uint32_t sdl_dev_id;      /* SDL_AudioDeviceID (0 if headless/no audio hw) */
    char sounds_root[128];

    float master_vol;         /* [0..1] */
    float sfx_vol;            /* [0..1] */
    float music_vol;          /* [0..1] */
    bool muted;

    SimWavClip clips[SIM_SND_COUNT];

    /* Continuous loop channels (zero dynamic alloc in audio callback) */
    SimLoopChannel loops[SIM_SND_COUNT];

    /* Polyphonic one-shot SFX pool */
    SimOneShotVoice voices[SIM_AUDIO_MAX_VOICES];
    uint32_t rng_state;       /* Fast xorshift32 for subtle natural pitch micro-variation */
} SimAudioSystem;

/* Returns canonical event key name for sound ID (matches <key>.wav and mod overrides) */
const char *sim_audio_sound_key(SimSoundId id);

/* Pure-C RIFF/WAVE loader (PCM 8/16/24-bit & IEEE float32, mono/stereo -> 44100 Hz stereo f32) */
bool sim_audio_load_wav_file(const char *path, SimWavClip *out_clip);
void sim_audio_clip_free(SimWavClip *clip);

/* Initializes SDL2 Audio output (gracefully degrades if no device) and loads all WAV assets */
bool sim_audio_init(SimAudioSystem *aud, const char *sounds_dir, const SimModManager *mods);

/* Reloads all WAV clips from sounds_dir with enabled mod overrides (safe hot-reload) */
uint32_t sim_audio_reload_assets(SimAudioSystem *aud, const SimModManager *mods);

/* Triggers a one-shot WAV sound (explosion, pyro bolts, parachute, UI click) */
void sim_audio_play_oneshot(SimAudioSystem *aud, SimSoundId id, float gain, float pitch);

/* Sets target gain & pitch for a looping channel (smoothly ramped per frame in mixer) */
void sim_audio_set_loop(SimAudioSystem *aud, SimSoundId id, float target_gain, float target_pitch);

/* Updates all flight/hangar/menu/crash-scene loop channels based on live telemetry */
void sim_audio_update_state(SimAudioSystem *aud,
                            const SimVessel *vessel,
                            const SimRcsState *rcs,
                            bool in_menu_or_vab,
                            bool map_mode,
                            bool paused,
                            bool crash_scene_active,
                            double crash_elapsed_s);

/* Updates master / SFX / music volume settings [0..1] */
void sim_audio_set_volumes(SimAudioSystem *aud, float master, float sfx, float music);

/* Renders stereo float32 frames into out_interleaved (called by SDL callback or offline tests) */
void sim_audio_mix_frames(SimAudioSystem *aud, float *out_interleaved, uint32_t num_frames);

/* Stops audio device and frees all loaded WAV buffers */
void sim_audio_shutdown(SimAudioSystem *aud);

#endif /* SIM_AUDIO_H */
