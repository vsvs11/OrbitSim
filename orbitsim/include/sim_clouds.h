#ifndef SIM_CLOUDS_H
#define SIM_CLOUDS_H

#include "sim_core.h"
#include "sim_solar.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define SIM_MAX_CLOUD_LAYERS 2

typedef enum {
    SIM_CLOUD_KIND_CUMULUS = 0,  /* Thick volumetric cumulus + cyclone fronts */
    SIM_CLOUD_KIND_CIRRUS  = 1,  /* High-altitude wispy ice-crystal jetstream streaks */
    SIM_CLOUD_KIND_BANDED  = 2   /* Venus / Mars / Gas Giant super-rotating cloud decks */
} SimCloudKind;

typedef struct {
    bool  enabled;
    float alt_ratio;          /* Shell radius in planet radii (e.g. 1.00108 = ~6.9 km on Earth) */
    float opacity;            /* Base optical opacity [0..1] */
    float speed_mul;          /* Multiplier relative to body base cloud_speed */
    float parallax_thick;     /* Optical volume thickness in planet radii for 3-slice parallax */
    float kind;               /* 0.0 = Cumulus, 1.0 = Cirrus, 2.0 = Banded */
} SimCloudLayer;

typedef struct {
    int32_t layer_count;
    SimCloudLayer layers[SIM_MAX_CLOUD_LAYERS];
} SimCloudConfig;

/* Builds multi-layer 3D cloud deck setup per solar system body */
static inline SimCloudConfig sim_clouds_config_for_body(SimBodyId id) {
    SimCloudConfig cfg;
    memset(&cfg, 0, sizeof(cfg));

    switch (id) {
    case SIM_BODY_EARTH:
        cfg.layer_count = 2;
        /* Layer 0: Lower Volumetric Cumulus & Cyclone Deck (~6.9 km altitude -> visible right above launchpad!) */
        cfg.layers[0].enabled        = true;
        cfg.layers[0].alt_ratio      = 1.00108f;
        cfg.layers[0].opacity        = 0.94f;
        cfg.layers[0].speed_mul      = 1.00f;
        cfg.layers[0].parallax_thick = 0.00054f;
        cfg.layers[0].kind           = (float)SIM_CLOUD_KIND_CUMULUS;
        /* Layer 1: Upper Jetstream Ice Cirrus Deck (~13.7 km altitude -> catches fiery sunset light!) */
        cfg.layers[1].enabled        = true;
        cfg.layers[1].alt_ratio      = 1.00215f;
        cfg.layers[1].opacity        = 0.44f;
        cfg.layers[1].speed_mul      = 1.62f;
        cfg.layers[1].parallax_thick = 0.00018f;
        cfg.layers[1].kind           = (float)SIM_CLOUD_KIND_CIRRUS;
        break;

    case SIM_BODY_VENUS:
        cfg.layer_count = 2;
        cfg.layers[0].enabled        = true;
        cfg.layers[0].alt_ratio      = 1.0042f;
        cfg.layers[0].opacity        = 0.72f;
        cfg.layers[0].speed_mul      = 1.00f;
        cfg.layers[0].parallax_thick = 0.00090f;
        cfg.layers[0].kind           = (float)SIM_CLOUD_KIND_BANDED;
        cfg.layers[1].enabled        = true;
        cfg.layers[1].alt_ratio      = 1.0085f;
        cfg.layers[1].opacity        = 0.46f;
        cfg.layers[1].speed_mul      = 1.48f;
        cfg.layers[1].parallax_thick = 0.00045f;
        cfg.layers[1].kind           = (float)SIM_CLOUD_KIND_CIRRUS;
        break;

    case SIM_BODY_MARS:
        cfg.layer_count = 1;
        cfg.layers[0].enabled        = true;
        cfg.layers[0].alt_ratio      = 1.0040f;
        cfg.layers[0].opacity        = 0.24f;
        cfg.layers[0].speed_mul      = 1.00f;
        cfg.layers[0].parallax_thick = 0.00038f;
        cfg.layers[0].kind           = (float)SIM_CLOUD_KIND_CIRRUS;
        break;

    case SIM_BODY_JUPITER:
    case SIM_BODY_SATURN:
    case SIM_BODY_NEPTUNE:
        cfg.layer_count = 1;
        cfg.layers[0].enabled        = true;
        cfg.layers[0].alt_ratio      = 1.0024f;
        cfg.layers[0].opacity        = (id == SIM_BODY_NEPTUNE) ? 0.28f : 0.22f;
        cfg.layers[0].speed_mul      = 1.00f;
        cfg.layers[0].parallax_thick = 0.00042f;
        cfg.layers[0].kind           = (float)SIM_CLOUD_KIND_BANDED;
        break;

    default:
        cfg.layer_count = 0;
        break;
    }
    return cfg;
}

/* Deterministic global cloud UV longitude drift [0..1) shared by clouds.frag & planet.frag shadows */
static inline float sim_clouds_eval_drift_u(double sim_days, double real_time_s,
                                            float base_speed, float speed_mul) {
    double v = fmod(sim_days * (double)base_speed * (double)speed_mul +
                    real_time_s * 0.00014 * (double)speed_mul, 1.0);
    if (v < 0.0) v += 1.0;
    return (float)v;
}

static inline float sim_clouds_sstep(float e0, float e1, float x) {
    float t = (x - e0) / (e1 - e0);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return t * t * (3.0f - 2.0f * t);
}

/* Procedural 3D Earth Weather Generator:
 * Combines 5 realistic Coriolis-swirling cyclones/hurricanes, equatorial ITCZ band,
 * mid-latitude baroclinic storm fronts & cellular trade-wind cumulus breaks! */
static inline float sim_clouds_eval_earth_macro(float nx, float ny, float nz,
                                                float fbm_a, float fbm_b, float fbm_detail) {
    /* 1. Five global Coriolis cyclones (3 Northern CCW, 2 Southern CW) */
    static const float cyc[5][5] = {
        /*  cx,      cy,      cz,     radius, spin_sign */
        {  0.72f,  0.42f,  0.55f,  0.27f,  1.0f }, /* North Atlantic Hurricane */
        { -0.68f,  0.34f,  0.65f,  0.30f,  1.0f }, /* Western Pacific Typhoon */
        {  0.22f,  0.74f, -0.63f,  0.34f,  1.0f }, /* North European Extratropical Low */
        {  0.60f, -0.50f, -0.62f,  0.32f, -1.0f }, /* Indian Ocean Cyclone */
        { -0.46f, -0.64f,  0.61f,  0.35f, -1.0f }  /* Southern Ocean Storm Vortex */
    };

    float wx = nx, wy = ny, wz = nz;
    float cyc_boost = 0.0f;

    for (int i = 0; i < 5; ++i) {
        float cx = cyc[i][0], cy = cyc[i][1], cz = cyc[i][2];
        float cl = sqrtf(cx * cx + cy * cy + cz * cz);
        cx /= cl; cy /= cl; cz /= cl;
        float rad = cyc[i][3];
        float sgn = cyc[i][4];

        float dx = nx - cx, dy = ny - cy, dz = nz - cz;
        float d  = sqrtf(dx * dx + dy * dy + dz * dz);
        if (d < rad * 1.45f) {
            float u = d / rad;
            float fall = expf(-u * u * 1.85f);
            /* Swirling tangent rotation around cyclone axis */
            float swirl_ang = sgn * fall * 3.15f;
            float ca = cosf(swirl_ang), sa = sinf(swirl_ang);
            /* Tangent cross product (C x P) */
            float tx = cy * nz - cz * ny;
            float ty = cz * nx - cx * nz;
            float tz = cx * ny - cy * nx;
            wx += tx * sa * 0.28f + dx * (ca - 1.0f) * 0.14f;
            wy += ty * sa * 0.28f + dy * (ca - 1.0f) * 0.14f;
            wz += tz * sa * 0.28f + dz * (ca - 1.0f) * 0.14f;

            /* Tight spiral rainband arms + clear central hurricane eye */
            float eye = sim_clouds_sstep(0.06f, 0.22f, u);
            float arm_ph = atan2f(dy * cx - dx * cy, dz) * 2.0f + u * 8.5f * sgn;
            float arms = 0.55f + 0.45f * sinf(arm_ph + fbm_a * 2.8f);
            cyc_boost = fmaxf(cyc_boost, fall * eye * arms * 0.58f);
        }
    }

    (void)wx; (void)wy; (void)wz;
    float lat = fabsf(ny);
    /* Equatorial ITCZ + mid-latitude westerlies storm tracks + dry subtropical horse-latitude clear belts */
    float itcz   = 0.14f * expf(-(lat * lat) / 0.018f);
    float midlat = 0.16f * expf(-((lat - 0.58f) * (lat - 0.58f)) / 0.036f);
    float subtrop_clear = -0.11f * expf(-((lat - 0.30f) * (lat - 0.30f)) / 0.016f);

    float raw = fbm_detail * 0.92f + fbm_b * 0.18f + itcz + midlat + subtrop_clear + cyc_boost;
    return sim_clouds_sstep(0.06f, 0.54f, raw);
}

#endif /* SIM_CLOUDS_H */
