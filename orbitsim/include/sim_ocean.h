#ifndef SIM_OCEAN_H
#define SIM_OCEAN_H

#include "sim_core.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

static inline float sim_ocean_clamp01(float x) {
    return (x < 0.0f) ? 0.0f : ((x > 1.0f) ? 1.0f : x);
}

static inline float sim_ocean_sstep(float e0, float e1, float x) {
    float t = sim_ocean_clamp01((x - e0) / (e1 - e0));
    return t * t * (3.0f - 2.0f * t);
}

static inline float sim_ocean_lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

/* Physical Beer-Lambert Bathymetry Palette for Earth's 1:1 Real-Scale Oceans:
 * depth_norm in [0 = beach shoreline .. 1 = deep abyssal trench] */
static inline void sim_ocean_eval_bathymetry_rgb(float depth_norm, float lat_abs, float micro,
                                                 float *out_r, float *out_g, float *out_b) {
    float d = sim_ocean_clamp01(depth_norm);
    /* Tropical reefs & shallow shelves glow vivid turquoise; high latitudes shift cooler slate-teal */
    float trop = 1.0f - sim_ocean_sstep(0.25f, 0.72f, lat_abs);
    float shelf_w = 1.0f - sim_ocean_sstep(0.0f, 0.14f, d);
    float mid_w   = sim_ocean_sstep(0.05f, 0.48f, d);
    float abyss_w = sim_ocean_sstep(0.45f, 0.95f, d);

    /* Shallow reef / coastal shelf */
    float r = sim_ocean_lerp(0.055f, 0.075f, trop);
    float g = sim_ocean_lerp(0.245f, 0.445f, trop);
    float b = sim_ocean_lerp(0.320f, 0.485f, trop);

    /* Continental slope -> open pelagic azure -> deep indigo abyss */
    r = sim_ocean_lerp(r, 0.022f, mid_w);
    g = sim_ocean_lerp(g, 0.132f, mid_w);
    b = sim_ocean_lerp(b, 0.315f, mid_w);

    r = sim_ocean_lerp(r, 0.009f, abyss_w);
    g = sim_ocean_lerp(g, 0.048f, abyss_w);
    b = sim_ocean_lerp(b, 0.165f, abyss_w);

    /* Crisp shallow turquoise coastal glow right near beaches & islands */
    float vary = 0.94f + 0.12f * micro;
    r = sim_ocean_clamp01((r + shelf_w * 0.032f * trop) * vary);
    g = sim_ocean_clamp01((g + shelf_w * 0.145f * (0.45f + 0.55f * trop)) * vary);
    b = sim_ocean_clamp01((b + shelf_w * 0.125f * (0.55f + 0.45f * trop)) * vary);

    if (out_r) *out_r = r;
    if (out_g) *out_g = g;
    if (out_b) *out_b = b;
}

/* Enhanced Jupiter Zonal Belts, Festoons, White Anticyclonic Ovals & Great Red Spot */
static inline void sim_planet_eval_jupiter_rgb(float nx, float ny, float nz,
                                               float turb, float eddy,
                                               float *out_r, float *out_g, float *out_b,
                                               float *out_h) {
    float y_w = ny + turb * 0.068f + (eddy - 0.5f) * 0.018f;
    float b1  = sinf(y_w * 28.0f);
    float b2  = cosf(y_w * 12.0f + 0.65f);
    float b3  = sinf(y_w * 54.0f + turb * 4.5f) * 0.18f;
    float t   = sim_ocean_clamp01(0.50f + 0.27f * b1 + 0.14f * b2 + 0.14f * eddy + b3);

    /* Creamy white ammonia zones vs rich rust-ochre equatorial belts + blue-grey polar haze */
    float r = sim_ocean_lerp(0.50f, 0.94f, t);
    float g = sim_ocean_lerp(0.31f, 0.85f, t);
    float b = sim_ocean_lerp(0.19f, 0.70f, t);

    /* Subtle slate-blue equatorial festoons & polar belts */
    float pole = sim_ocean_sstep(0.74f, 0.96f, fabsf(ny));
    r = sim_ocean_lerp(r, 0.38f, pole * 0.48f);
    g = sim_ocean_lerp(g, 0.42f, pole * 0.42f);
    b = sim_ocean_lerp(b, 0.50f, pole * 0.35f);

    /* Great Red Spot (southern tropical anticyclone with swirled crimson eye & cream collar) */
    float lon = atan2f(nx, nz);
    float dlat = (ny + 0.36f) * 7.6f;
    float dlon = lon - 0.55f;
    if (dlon >  (float)SIM_PI) dlon -= 2.0f * (float)SIM_PI;
    if (dlon < -(float)SIM_PI) dlon += 2.0f * (float)SIM_PI;
    float r_spot = sqrtf(dlat * dlat + (dlon * 3.65f) * (dlon * 3.65f));
    if (r_spot < 1.35f) {
        float collar = sim_ocean_sstep(0.85f, 1.15f, r_spot) * (1.0f - sim_ocean_sstep(1.15f, 1.35f, r_spot));
        r = sim_ocean_lerp(r, 0.95f, collar * 0.55f);
        g = sim_ocean_lerp(g, 0.90f, collar * 0.55f);
        b = sim_ocean_lerp(b, 0.80f, collar * 0.55f);

        float sp = 1.0f - sim_ocean_sstep(0.28f, 1.08f, r_spot);
        float sw_ang = atan2f(dlat, dlon * 3.65f) + (1.0f - sim_ocean_clamp01(r_spot)) * 4.5f;
        float ring = 0.84f + 0.16f * sinf(r_spot * 11.0f + sw_ang * 2.0f + eddy * 3.0f);
        r = sim_ocean_lerp(r, 0.84f * ring, sp);
        g = sim_ocean_lerp(g, 0.25f * ring, sp);
        b = sim_ocean_lerp(b, 0.14f * ring, sp);
    }

    /* Two iconic White Oval BA storms in southern temperate belt */
    for (int k = 0; k < 2; ++k) {
        float olon = (k == 0) ? -1.10f : 1.95f;
        float olat = (k == 0) ? -0.54f : -0.51f;
        float dl = lon - olon;
        if (dl >  (float)SIM_PI) dl -= 2.0f * (float)SIM_PI;
        if (dl < -(float)SIM_PI) dl += 2.0f * (float)SIM_PI;
        float ov_r = sqrtf(((ny - olat) * 14.0f) * ((ny - olat) * 14.0f) + (dl * 7.5f) * (dl * 7.5f));
        if (ov_r < 1.0f) {
            float ow = 1.0f - sim_ocean_sstep(0.25f, 1.0f, ov_r);
            r = sim_ocean_lerp(r, 0.96f, ow * 0.85f);
            g = sim_ocean_lerp(g, 0.92f, ow * 0.85f);
            b = sim_ocean_lerp(b, 0.84f, ow * 0.85f);
        }
    }

    if (out_r) *out_r = r;
    if (out_g) *out_g = g;
    if (out_b) *out_b = b;
    if (out_h) *out_h = t;
}

/* Enhanced Saturn Golden-Ochre Ammonia Bands + Iconic North Polar Hexagon Jetstream! */
static inline void sim_planet_eval_saturn_rgb(float nx, float ny, float nz,
                                              float turb,
                                              float *out_r, float *out_g, float *out_b,
                                              float *out_h) {
    float y_w  = ny + turb * 0.026f;
    float band = 0.50f + 0.30f * sinf(y_w * 26.0f) + 0.14f * cosf(y_w * 10.5f) + 0.06f * sinf(y_w * 52.0f);
    band = sim_ocean_clamp01(band);
    float r = sim_ocean_lerp(0.68f, 0.94f, band);
    float g = sim_ocean_lerp(0.59f, 0.86f, band);
    float b = sim_ocean_lerp(0.36f, 0.63f, band);

    /* North Polar Hexagon vortex (Cassini discovery at ~78 deg N) */
    float lat_abs = fabsf(ny);
    float polar = sim_ocean_sstep(0.84f, 0.97f, lat_abs);
    if (ny > 0.82f) {
        float az = atan2f(nx, nz);
        float hex_r = sqrtf(nx * nx + nz * nz) * (1.0f + 0.075f * cosf(az * 6.0f));
        float hex_w = 1.0f - sim_ocean_sstep(0.18f, 0.34f, hex_r);
        r = sim_ocean_lerp(r, 0.28f, hex_w * 0.65f);
        g = sim_ocean_lerp(g, 0.44f, hex_w * 0.55f);
        b = sim_ocean_lerp(b, 0.54f, hex_w * 0.48f);
    } else {
        r = sim_ocean_lerp(r, 0.46f, polar * 0.45f);
        g = sim_ocean_lerp(g, 0.52f, polar * 0.45f);
        b = sim_ocean_lerp(b, 0.56f, polar * 0.45f);
    }

    if (out_r) *out_r = r;
    if (out_g) *out_g = g;
    if (out_b) *out_b = b;
    if (out_h) *out_h = band;
}

#endif /* SIM_OCEAN_H */
