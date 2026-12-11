cmake_minimum_required(VERSION 3.16)
project(OrbitSim VERSION 8.0.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

option(ORBITSIM_SKIP_SHADER_BUILD "Skip host SPIR-V compilation (used when shaders are precompiled into Android APK assets)" OFF)
option(ORBITSIM_ALWAYS_REBUILD "Force full rebuild of all C objects and SPIR-V shaders on every build" ON)

if(ANDROID)
    # Android NDK builds libmain.so loaded by org.libsdl.app.SDLActivity
    set(ORBITSIM_SDL2_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../android/third_party/SDL2" CACHE PATH "Path to SDL2 source tree for Android")
    if(NOT EXISTS "${ORBITSIM_SDL2_DIR}/CMakeLists.txt")
        message(FATAL_ERROR "ORBITSIM_SDL2_DIR not found at '${ORBITSIM_SDL2_DIR}'. Download SDL2 source tree first.")
    endif()
    set(SDL_SHARED ON CACHE BOOL "" FORCE)
    set(SDL_STATIC OFF CACHE BOOL "" FORCE)
    set(SDL_TEST OFF CACHE BOOL "" FORCE)
    set(SDL_VULKAN ON CACHE BOOL "" FORCE)
    add_subdirectory("${ORBITSIM_SDL2_DIR}" "${CMAKE_BINARY_DIR}/SDL2_build" EXCLUDE_FROM_ALL)
else()
    find_package(Vulkan REQUIRED)
    find_package(Threads REQUIRED)

    find_package(SDL2 QUIET)
    if(NOT SDL2_FOUND)
        find_package(PkgConfig REQUIRED)
        pkg_check_modules(SDL2 REQUIRED sdl2)
    endif()
endif()

if(NOT ORBITSIM_SKIP_SHADER_BUILD)
    find_program(GLSLC_EXECUTABLE glslc
        HINTS "${ANDROID_NDK}/shader-tools/linux-x86_64" "${ANDROID_NDK}/shader-tools/darwin-x86_64"
        NO_CMAKE_FIND_ROOT_PATH)
    find_program(GLSLANG_EXECUTABLE glslangValidator
        HINTS "${ANDROID_NDK}/shader-tools/linux-x86_64"
        NO_CMAKE_FIND_ROOT_PATH)
    if(NOT GLSLC_EXECUTABLE AND NOT GLSLANG_EXECUTABLE)
        message(FATAL_ERROR
            "SPIR-V compiler not found. Install shaderc (glslc) or glslang (glslangValidator):\n"
            "  Arch Linux ARM: sudo pacman -S shaderc\n"
            "  Debian/Ubuntu:  sudo apt install glslang-tools")
    endif()
endif()

set(SHADER_SRC_DIR "${CMAKE_BINARY_DIR}/shaders_src")
set(SHADER_BIN_DIR "${CMAKE_BINARY_DIR}/shaders")
file(MAKE_DIRECTORY "${SHADER_SRC_DIR}")
file(MAKE_DIRECTORY "${SHADER_BIN_DIR}")

# ============================================================================
# Stage 4.5D Shaders (Vulkan 1.2 / ARM VideoCore VII 60 FPS Target)
# - shadow.vert        : Orthographic depth-only shadow pass (SimCraftVertex)
# - vessel.vert/.frag  : Cook-Torrance PBR + textureGrad world-space terrain &
#                        concrete tiling + Earthshine ambient + 2x2 PCF shadows
# - plume.vert/.frag   : Waterfall-style multi-layer gas-dynamic plume (Mach
#                        diamonds ASL -> wide ionized plasma bell in vacuum)
# - atmo.vert/.frag    : Adaptive 2/3-step Chapman Rayleigh+Mie (60 FPS on pad)
# - hud_gpu.vert/.frag : GPU single-batch SDF text/icons + modern glass HUD
# - navball.vert/.frag : True 3D GPU NavBall sphere with 512x256 texture
# - bloom.vert/.frag   : Toggleable lightweight additive optical Bloom/Flare
# ============================================================================

file(WRITE "${SHADER_SRC_DIR}/shadow.vert" [=[
#version 450

layout(push_constant) uniform ShadowPC {
    mat4 lightMVP;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;

void main() {
    gl_Position = pc.lightMVP * vec4(inPos, 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/sky.vert" [=[
#version 450

layout(push_constant) uniform SkyPC {
    vec4 camRight;
    vec4 camUp;
    vec4 camFwd;
    vec4 sunDir;
} pc;

layout(location = 0) out vec2 outNDC;

void main() {
    vec2 pos[3] = vec2[3](
        vec2(-1.0, -1.0),
        vec2( 3.0, -1.0),
        vec2(-1.0,  3.0)
    );
    outNDC = pos[gl_VertexIndex];
    gl_Position = vec4(outNDC, 0.9999, 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/sky.frag" [=[
#version 450

layout(push_constant) uniform SkyPC {
    vec4 camRight;  /* xyz = right, w = aspect * tan(fov/2) */
    vec4 camUp;     /* xyz = up,    w = tan(fov/2) */
    vec4 camFwd;    /* xyz = fwd,   w = starVis [0..1] */
    vec4 sunDir;    /* xyz = sun,   w = milkyWayStrength */
    vec4 skyParams; /* x = time_s, y = atmoTwinkle [0..1], z = nebulaStrength, w = starExposure */
} pc;

layout(location = 0) in vec2 inNDC;
layout(location = 0) out vec4 outColor;

vec3 hash33(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
}

float vnoise3(vec3 p) {
    vec3 i = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float n000 = hash33(i + vec3(0.0, 0.0, 0.0)).x;
    float n100 = hash33(i + vec3(1.0, 0.0, 0.0)).x;
    float n010 = hash33(i + vec3(0.0, 1.0, 0.0)).x;
    float n110 = hash33(i + vec3(1.0, 1.0, 0.0)).x;
    float n001 = hash33(i + vec3(0.0, 0.0, 1.0)).x;
    float n101 = hash33(i + vec3(1.0, 0.0, 1.0)).x;
    float n011 = hash33(i + vec3(0.0, 1.0, 1.0)).x;
    float n111 = hash33(i + vec3(1.0, 1.0, 1.0)).x;
    return mix(mix(mix(n000, n100, f.x), mix(n010, n110, f.x), f.y),
               mix(mix(n001, n101, f.x), mix(n011, n111, f.x), f.y), f.z);
}

float fbm3(vec3 p) {
    float v = 0.0;
    float a = 0.54;
    for (int i = 0; i < 3; ++i) {
        v += a * vnoise3(p);
        p = p * 2.07 + vec3(1.31, -0.77, 0.53);
        a *= 0.48;
    }
    return v;
}

/* Realistic Astronomical Planckian Blackbody Star Spectral Tint (O/B -> A/F -> G -> K -> M) */
vec3 spectralStarTint(float temp) {
    /* Weighted toward A/F/G white-gold with vivid rare O/B blue supergiants & K/M orange-red giants */
    vec3 cOB = vec3(0.56, 0.76, 1.00);
    vec3 cAF = vec3(0.95, 0.97, 1.00);
    vec3 cG  = vec3(1.00, 0.94, 0.80);
    vec3 cKM = vec3(1.00, 0.64, 0.34);
    vec3 t0 = mix(cOB, cAF, smoothstep(0.00, 0.24, temp));
    vec3 t1 = mix(t0,  cG,  smoothstep(0.24, 0.68, temp));
    return    mix(t1,  cKM, smoothstep(0.68, 1.00, temp));
}

/* Procedural Star Layer with Optional 4-Point Optical Diffraction Cross & Atmospheric Scintillation */
vec3 starLayer(vec2 uv, float faceId, float gridScale, float thresh, float magPow,
               float baseRad, float gain, bool addSpikes, float timeS, float twinkleAmt) {
    vec2 g = uv * gridScale;
    vec2 cell = floor(g);
    vec2 fracUV = fract(g);

    vec3 rnd = hash33(vec3(cell, faceId * 23.7 + gridScale * 0.41));
    if (rnd.z < thresh) {
        return vec3(0.0);
    }

    vec2 center = vec2(0.18 + 0.64 * rnd.x, 0.18 + 0.64 * rnd.y);
    vec2 dp = fracUV - center;
    float d = length(dp);

    float normM = (rnd.z - thresh) / (1.0 - thresh);
    float mag = pow(normM, magPow);
    float rad = baseRad * (0.62 + 0.78 * mag);
    float maxR = addSpikes ? (rad * 4.8) : (rad * 2.5);
    if (d > maxR) {
        return vec3(0.0);
    }

    /* Crisp optical Airy disc core + soft atmospheric/lens halo */
    float core = exp(-(d * d) / max(rad * rad * 0.19, 1e-6));
    float halo = exp(-d / max(rad * 0.85, 1e-4)) * (0.14 + 0.18 * mag);

    /* Subtle 4-point telescope diffraction cross on Mag 0-1 supergiants */
    float spikes = 0.0;
    if (addSpikes && mag > 0.32) {
        float ax = exp(-abs(dp.y) / max(rad * 0.18, 1e-4)) * exp(-abs(dp.x) / max(rad * 1.95, 1e-4));
        float ay = exp(-abs(dp.x) / max(rad * 0.18, 1e-4)) * exp(-abs(dp.y) / max(rad * 1.95, 1e-4));
        spikes = (ax + ay) * 0.24 * smoothstep(0.32, 0.95, mag);
    }

    /* Gentle scintillation ONLY inside a planetary atmosphere (rock-steady in vacuum!) */
    float scin = 1.0;
    if (twinkleAmt > 0.01) {
        float ph = rnd.x * 41.0 + rnd.y * 27.0;
        float tw = 0.72 + 0.28 * sin(timeS * (4.2 + 5.5 * rnd.x) + ph) * cos(timeS * (2.7 + 3.1 * rnd.y) - ph);
        scin = mix(1.0, tw, twinkleAmt);
    }

    float temp = fract(rnd.x * 19.1 + rnd.y * 13.7 + rnd.z * 7.3);
    vec3 tint = spectralStarTint(temp);
    float bright = (core + halo + spikes) * (0.18 + 0.82 * mag) * gain * scin;
    return tint * bright;
}

void main() {
    float starVis = pc.camFwd.w;
    if (starVis <= 0.002) {
        outColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }

    vec3 rd = normalize(pc.camFwd.xyz +
                        pc.camRight.xyz * (inNDC.x * pc.camRight.w) -
                        pc.camUp.xyz * (inNDC.y * pc.camUp.w));

    /* Per-pixel solar glare extinction: stars & Milky Way fade naturally right around the blinding Sun! */
    vec3 sunD = normalize(pc.sunDir.xyz);
    float sunCos = dot(rd, sunD);
    float sunGlareMask = 1.0 - smoothstep(0.935, 0.997, sunCos);

    /* Cube-sphere projection (zero pole stretching for crisp pinpoint stars everywhere) */
    vec3 a = abs(rd);
    vec2 faceUV;
    float faceId;
    if (a.x >= a.y && a.x >= a.z) {
        faceUV = rd.yz / a.x;
        faceId = (rd.x > 0.0) ? 0.0 : 1.0;
    } else if (a.y >= a.x && a.y >= a.z) {
        faceUV = rd.xz / a.y;
        faceId = (rd.y > 0.0) ? 2.0 : 3.0;
    } else {
        faceUV = rd.xy / a.z;
        faceId = (rd.z > 0.0) ? 4.0 : 5.0;
    }

    float timeS      = pc.skyParams.x;
    float twinkleAmt = pc.skyParams.y;
    float nebStr     = pc.skyParams.z;
    float starExp    = max(pc.skyParams.w, 0.1);

    /* 1. Multi-Layer Spectral Starfield (Supergiants + Constellations + Dense Deep-Space Field) */
    vec3 stars = vec3(0.0);
    stars += starLayer(faceUV, faceId,  28.0, 0.986, 1.35, 0.048, 3.85, true,  timeS, twinkleAmt);
    stars += starLayer(faceUV, faceId,  54.0, 0.964, 1.65, 0.056, 1.95, false, timeS, twinkleAmt);
    stars += starLayer(faceUV, faceId, 114.0, 0.960, 2.20, 0.068, 0.68, false, timeS, twinkleAmt * 0.5);

    /* 2. Inclined Volumetric Milky Way Galactic Plane + Sagittarius Core + Great Rift Dust Lanes */
    vec3 galDir = normalize(vec3(rd.x * 0.80 - rd.y * 0.54 + rd.z * 0.26,
                                 rd.x * 0.52 + rd.y * 0.84 + rd.z * 0.14,
                                -rd.x * 0.29 + rd.y * 0.02 + rd.z * 0.95));
    float galLat  = galDir.y;
    float band    = exp(-pow(galLat * 5.2, 2.0));
    float wideHaze = exp(-pow(galLat * 2.4, 2.0));
    vec3 mwCol = vec3(0.0);

    if (wideHaze > 0.02 && pc.sunDir.w > 0.01) {
        float mwStr = pc.sunDir.w;
        float cloud1 = fbm3(galDir * 4.4);
        float cloud2 = fbm3(galDir * 10.5 + vec3(2.1, -1.3, 0.8));

        /* Sagittarius Galactic Core bulge glow along +X/+Z quadrant */
        float coreAlign = clamp(dot(galDir, normalize(vec3(0.84, 0.02, 0.54))), 0.0, 1.0);
        float coreBulge = pow(coreAlign, 4.5) * exp(-pow(galLat * 3.4, 2.0));

        /* High-contrast Dark Great Rift dust lane bisecting the Milky Way plane */
        float riftWarp = (cloud1 - 0.5) * 0.17 + (cloud2 - 0.5) * 0.06;
        float riftProfile = exp(-pow((galLat + riftWarp) * 18.5, 2.0));
        float riftClump = smoothstep(0.28, 0.78, cloud2);
        float dustExtinction = 1.0 - clamp(riftProfile * (0.68 + 0.28 * riftClump), 0.0, 0.92);

        /* Warm golden-cream galactic core blending into cool deep sapphire-violet spiral arms */
        vec3 armCol  = mix(vec3(0.008, 0.013, 0.028), vec3(0.024, 0.028, 0.044), cloud2);
        vec3 coreCol = vec3(0.068, 0.052, 0.036);
        vec3 baseMW  = mix(armCol, coreCol, clamp(coreBulge * 1.4 + smoothstep(0.15, 0.75, galDir.x) * 0.35, 0.0, 1.0));

        float density = (band * (0.36 + 0.74 * cloud1) * (0.48 + 0.52 * cloud2) + coreBulge * 0.65) * dustExtinction;
        mwCol = baseMW * density * mwStr;

        /* 3. Subtle Deep-Space H-II Emission & Reflection Nebulae tucked inside Galactic Arms */
        if (nebStr > 0.01 && band > 0.08) {
            /* Region A: Orion / Carina-style H-alpha crimson-rose ionized gas */
            float rA = clamp(dot(galDir, normalize(vec3(0.52, -0.08, -0.85))), 0.0, 1.0);
            float nebA = pow(rA, 14.0) * smoothstep(0.38, 0.80, cloud2) * (0.45 + 0.55 * dustExtinction);
            /* Region B: Veil / Pleiades-style cyan-sapphire reflection nebula */
            float rB = clamp(dot(galDir, normalize(vec3(-0.74, 0.06, 0.67))), 0.0, 1.0);
            float nebB = pow(rB, 16.0) * smoothstep(0.40, 0.82, cloud1) * (0.45 + 0.55 * dustExtinction);
            /* Region C: Lagoon warm amber-magenta knot near Galactic Core */
            float rC = clamp(dot(galDir, normalize(vec3(0.92, -0.05, 0.38))), 0.0, 1.0);
            float nebC = pow(rC, 22.0) * smoothstep(0.42, 0.80, cloud2) * dustExtinction;

            vec3 nebCol = vec3(0.055, 0.012, 0.024) * nebA
                        + vec3(0.010, 0.036, 0.062) * nebB
                        + vec3(0.058, 0.024, 0.034) * nebC;
            mwCol += nebCol * nebStr * mwStr;
        }

        /* Layer 3: Thousands of fine galactic dust-band microstars modulated by dark dust lanes! */
        if (band > 0.24) {
            stars += starLayer(faceUV, faceId, 205.0, 0.968, 2.35, 0.082,
                               (0.32 * band + 0.42 * coreBulge) * dustExtinction, false, timeS, 0.0);
        }
    }

    /* 4. Subtle Zodiacal Ecliptic Dust Glow around the Sun plane (realistic deep-space atmosphere!) */
    float ecliptic = exp(-pow(rd.y * 4.5, 2.0));
    float zodCone  = pow(max(sunCos, 0.0), 6.0) * ecliptic;
    vec3 zodCol    = vec3(0.014, 0.013, 0.011) * zodCone * pc.sunDir.w;

    vec3 spaceFloor = vec3(0.0003, 0.0005, 0.0011);
    vec3 finalCol   = (spaceFloor + zodCol + (mwCol + stars * starExp) * sunGlareMask) * starVis;
    outColor = vec4(clamp(finalCol, 0.0, 16.0), 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/planet.vert" [=[
#version 450

layout(push_constant) uniform PlanetPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 camPos;
    vec4 atmoTint;
    vec4 auxParams;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUV;

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec3 fragLocalPos;
layout(location = 2) out vec2 fragUV;

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragNormal = inNormal;
    fragLocalPos = inPos;
    fragUV = inUV;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/planet.frag" [=[
#version 450

layout(push_constant) uniform PlanetPC {
    mat4 mvp;
    vec4 lightDir;   /* xyz = sun dir (body-local), w = ambient */
    vec4 camPos;     /* xyz = cam pos (unit radii), w = mode (>0.5 star, <-0.5 earth, -0.25 gas, 0.25 Io) */
    vec4 atmoTint;   /* rgb = Rayleigh tint, w = atmo intensity */
    vec4 auxParams;  /* x = detail_scale / time, y = detail_enable, z = bump_strength, w = night_strength */
} pc;

layout(set = 0, binding = 0) uniform sampler2D uAlbedoSpec;
layout(set = 0, binding = 1) uniform sampler2D uNormalAux;
layout(set = 0, binding = 2) uniform sampler2D uDetailRock;
layout(set = 0, binding = 3) uniform sampler2D uDetailEarth;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec3 fragLocalPos;
layout(location = 2) in vec2 fragUV;

layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

float fastHash21(vec2 p) {
    p = fract(p * vec2(127.1, 311.7));
    p += dot(p, p + 34.53);
    return fract(p.x * p.y);
}

void main() {
    vec3 N = normalize(fragNormal);
    vec3 toCam = pc.camPos.xyz - fragLocalPos;
    float camDistR = max(length(toCam), 1e-4);
    vec3 V = toCam / camDistR;
    float ndv = max(dot(N, V), 0.0);

    if (pc.camPos.w > 0.5) {
        vec3 g1 = texture(uAlbedoSpec, fragUV + vec2(pc.auxParams.x * 0.12, 0.0)).rgb;
        vec3 g2 = texture(uAlbedoSpec, fragUV * 2.0 - vec2(pc.auxParams.x * 0.22, 0.0)).rgb;
        vec3 photo = (g1 * g1) * 1.15 + (g2 * g2) * 0.75;
        float limb = sqrt(clamp(ndv, 0.02, 1.0));
        vec3 core = mix(vec3(1.4, 0.28, 0.02), photo * 1.85, limb);
        float invNdv = 1.0 - ndv;
        vec3 rim = pc.atmoTint.rgb * (invNdv * invNdv) * 1.15;
        outColor = vec4(clamp((core + rim) * 1.45, 0.0, 22.0), 1.0);
        return;
    }

    vec4 albSpec = texture(uAlbedoSpec, fragUV);
    vec4 normAux = texture(uNormalAux, fragUV);
    vec3 L = normalize(pc.lightDir.xyz);
    float rawNdl = dot(N, L);

    vec3 albedo = albSpec.rgb * albSpec.rgb;
    float specMask = albSpec.a;
    vec3 Nb = N;

    bool isEarth  = (pc.camPos.w < -0.5);
    bool isGas    = (pc.camPos.w < -0.1 && pc.camPos.w > -0.45);
    bool isSaturn = (pc.camPos.w < -0.30 && pc.camPos.w > -0.45);
    bool isIo     = (pc.camPos.w > 0.15 && pc.camPos.w < 0.40);
    bool isOcean = (isEarth && specMask > 0.65);
    bool isAirlessRock = (!isEarth && !isGas && !isIo && pc.atmoTint.w < 0.01);
    float camAltR = max(length(pc.camPos.xyz) - 1.0, 0.0);

    if (rawNdl > -0.10) {
        vec3 T = vec3(N.z, 0.0, -N.x);
        float tLen = length(T);
        T = (tLen > 1e-4) ? (T / tLen) : vec3(1.0, 0.0, 0.0);
        vec3 B = cross(T, N);

        if (pc.auxParams.z > 0.005) {
            vec2 bakedN = normAux.rg * 2.0 - 1.0;
            float nStr = pc.auxParams.z * (isOcean ? 0.12 : 1.10);
            Nb = normalize(N - (T * bakedN.x + B * bakedN.y) * nStr);
        }

        /* Isotropic cube-sphere close-approach detail (ZERO latitude/polar stretching!) */
        if (!isGas && pc.auxParams.y > 0.0 && camDistR < 0.75) {
            vec3 ap = abs(fragLocalPos);
            vec2 baseUV;
            if (ap.y >= ap.x && ap.y >= ap.z) {
                baseUV = atan(fragLocalPos.xz, vec2(ap.y)) * 0.31831;
            } else if (ap.x >= ap.z) {
                baseUV = atan(fragLocalPos.zy, vec2(ap.x)) * 0.31831;
            } else {
                baseUV = atan(fragLocalPos.xy, vec2(ap.z)) * 0.31831;
            }
            float w1 = smoothstep(0.75, 0.08, camDistR);
            float w2 = smoothstep(0.22, 0.02, camDistR);

            if (isEarth) {
                float f1 = isOcean ? 80.0 : 48.0;
                vec4 d1 = texture(uDetailEarth, baseUV * f1);
                vec2 dn = (d1.rg * 2.0 - 1.0) * w1;
                float albM = mix(1.0, isOcean ? (0.94 + 0.12 * d1.a) : (0.82 + 0.36 * d1.b), w1 * 0.58);
                if (w2 > 0.01 && !isOcean) {
                    vec4 d2 = texture(uDetailEarth, baseUV * 240.0 + vec2(0.37, 0.19));
                    dn += (d2.rg * 2.0 - 1.0) * (w2 * 0.70);
                    albM *= mix(1.0, 0.84 + 0.32 * d2.b, w2 * 0.45);
                }
                Nb = normalize(Nb - (T * dn.x + B * dn.y) * (isOcean ? 0.16 : 0.34));
                albedo *= albM;
            } else {
                /* Anti-tiled rotated & gently domain-warped orbital rock detail */
                vec2 warpP = (normAux.rg - 0.5) * 0.014;
                vec2 uvA = (baseUV + warpP) * 34.0;
                mat2 r37 = mat2(0.7986355, -0.6018150, 0.6018150, 0.7986355);
                vec4 d1 = texture(uDetailRock, uvA);
                vec2 dn = (d1.rg * 2.0 - 1.0) * (w1 * 0.36);
                float albM = mix(1.0, 0.82 + 0.36 * d1.b, w1 * 0.52);
                if (w2 > 0.01) {
                    vec2 uvB = (r37 * (baseUV - warpP * 0.7)) * 145.0 + vec2(0.41, 0.23);
                    vec4 d2 = texture(uDetailRock, uvB);
                    vec2 g2 = transpose(r37) * (d2.rg * 2.0 - 1.0);
                    dn += g2 * (w2 * 0.32);
                    albM *= mix(1.0, 0.84 + 0.32 * d2.b, w2 * 0.42);
                }
                Nb = normalize(Nb - (T * dn.x + B * dn.y));
                albedo *= albM;
            }
        }
    }

    float bumpNdl = dot(Nb, L);
    float macroShadow = smoothstep(-0.05, 0.07, rawNdl);
    float litNdl = max(bumpNdl, 0.0) * macroShadow;
    float diffuse = litNdl;
    if (isAirlessRock) {
        float ls = (litNdl / max(litNdl + max(dot(Nb, V), 0.02) * 0.68, 0.08)) * smoothstep(0.0, 0.08, litNdl);
        diffuse = mix(litNdl, ls, 0.60);
    }
    float ambient = isAirlessRock ? 0.0025 : pc.lightDir.w;

    /* Unpack live cloudDriftU from auxParams.w (1.0 + fract(driftU) on Earth when clouds ON!) */
    float nightStr = (pc.auxParams.w > 0.99) ? 1.0 : pc.auxParams.w;
    float cloudDriftU = (pc.auxParams.w > 0.99) ? fract(pc.auxParams.w) : 0.0;

    /* Real 3D Sun-Ray Projected Moving Cloud Shadows on Earth's Oceans & Continents! */
    float cloudShadow = 1.0;
    if (isEarth && pc.auxParams.w > 0.01 && rawNdl > -0.02) {
        vec3 Ts = vec3(-N.z, 0.0, N.x);
        float tsL = length(Ts);
        Ts = (tsL > 1e-4) ? (Ts / tsL) : vec3(1.0, 0.0, 0.0);
        vec3 Bs = cross(N, Ts);
        float cosLatS = max(sqrt(max(1.0 - N.y * N.y, 0.0)), 0.20);
        float projLen = 0.00118 / max(rawNdl, 0.22);
        vec2 shOff = vec2(dot(L, Ts) / (6.2831853 * cosLatS), dot(L, Bs) / 3.1415926) * projLen;
        shOff = clamp(shOff, vec2(-0.008), vec2(0.008));
        vec2 shUV = vec2(fragUV.x + cloudDriftU, fragUV.y) + shOff;
        float cCov = texture(uNormalAux, shUV).b;
        float cWisp = texture(uDetailEarth, vec2(shUV.x * 16.0, shUV.y * 8.0)).a;
        float cDens = smoothstep(0.14, 0.72, cCov * 0.92 + cWisp * 0.26 - 0.14);
        /* Soft realistic cloud shadow: darkens direct sun up to 54% while ambient sky fills shadows blue! */
        cloudShadow = 1.0 - cDens * 0.54 * smoothstep(-0.01, 0.12, rawNdl);
    }
    /* Real Cassini-Probe Banded Ring Shadow Cast Directly onto Saturn's Cloud Globe! */
    if (isSaturn && rawNdl > -0.02 && abs(L.y) > 0.004) {
        float tRing = -fragLocalPos.y / L.y;
        if (tRing > 0.0) {
            vec3 hitR = fragLocalPos + L * tRing;
            float rHit = length(hitR.xz);
            if (rHit > 1.24 && rHit < 2.34) {
                float uRing = (rHit - 1.24) / (2.34 - 1.24);
                float cRing  = smoothstep(0.00, 0.04, uRing) * (1.0 - smoothstep(0.20, 0.23, uRing)) * 0.38;
                float bRing  = smoothstep(0.21, 0.25, uRing) * (1.0 - smoothstep(0.55, 0.57, uRing)) * 0.84;
                float aRing  = smoothstep(0.63, 0.66, uRing) * (1.0 - smoothstep(0.96, 1.00, uRing)) * 0.64;
                float encke  = 1.0 - exp(-pow((uRing - 0.875) * 95.0, 2.0));
                float ringlets = 0.82 + 0.18 * sin(uRing * 140.0) * cos(uRing * 53.0);
                float ringOp = clamp((cRing + bRing + aRing * encke) * ringlets, 0.0, 0.88);
                cloudShadow *= (1.0 - ringOp);
            }
        }
    }

    /* Realistic razor-thin sunset terminator (matches ISS Earth photos, ZERO neon-orange wash!) */
    float tBand = (rawNdl - 0.015) * 13.5;
    float termBand = exp(-(tBand * tBand)) * clamp(pc.atmoTint.w, 0.0, 1.2);
    float rockLum = isAirlessRock ? 0.64 : 1.00;

    /* Real 3D Planetary Eclipse (negative auxParams.x = Earth-refracted copper-red Blood Moon!) */
    float rawEc = pc.auxParams.x;
    vec3 ecMul = vec3(1.0);
    if (rawEc < -0.001) {
        float umb = clamp(-rawEc, 0.0, 1.0);
        float vis = 1.0 - umb;
        ecMul = vec3(vis + umb * 0.058, vis + umb * 0.013, vis + umb * 0.004);
    } else {
        ecMul = vec3(clamp(rawEc, 0.0, 1.0));
    }

    vec3 sunLight = ((vec3(1.48, 1.43, 1.35) * rockLum) + vec3(0.22, 0.07, 0.012) * termBand) * ecMul;

    vec3 specCol = vec3(0.0);
    if (specMask > 0.01 && rawNdl > 0.0) {
        vec3 H = normalize(L + V);
        float nh = max(dot(Nb, H), 0.0);
        float nh2 = nh * nh;
        float nh4 = nh2 * nh2;
        float nh8 = nh4 * nh4;
        float nh16 = nh8 * nh8;
        float nh32 = nh16 * nh16;
        float f1 = 1.0 - max(dot(Nb, V), 0.0);
        float f2 = f1 * f1;
        float fresnel = clamp(0.02 + 0.98 * (f2 * f2 * f1), 0.02, 1.0);
        if (isOcean) {
            /* Dual-lobe Orbital Ocean Sun-Glint (sparkling HDR core + broad golden-sunset reflection!) */
            float tightGlint = (nh32 * nh32) * nh16;
            float broadGlint = nh16 * nh8;
            vec3 glintTint = mix(vec3(1.12, 1.06, 0.96), vec3(1.65, 0.72, 0.28), clamp(termBand * 1.15, 0.0, 1.0)) * ecMul;
            specCol = glintTint * ((tightGlint * 3.15 + broadGlint * 0.42) * (0.28 + 0.72 * fresnel) * rawNdl * cloudShadow);
        } else {
            float specLobe = nh16 * nh8;
            specCol = vec3(1.0, 0.96, 0.90) * ecMul * (specLobe * specMask * 0.34 * (0.35 + 0.65 * f2 * f2) * rawNdl * cloudShadow);
        }
    }

    vec3 surfCol = albedo * (ambient + diffuse * sunLight * cloudShadow) + specCol;
    /* Orbital Ocean Grazing Fresnel Sky Reflection (deep sapphire glint toward Earth's sunlit limb) */
    if (isOcean && rawNdl > -0.08) {
        float oF = 1.0 - ndv;
        float oFres = (oF * oF) * (oF * oF) * oF;
        vec3 oSkyRefl = mix(vec3(0.14, 0.38, 0.88), vec3(0.95, 0.38, 0.14), clamp(termBand * 0.75, 0.0, 1.0)) * ecMul;
        surfCol += oSkyRefl * (oFres * 0.42 * smoothstep(-0.08, 0.25, rawNdl) * (0.35 + 0.65 * cloudShadow));
    }

    /* Earth Metropolitan Night City Lights + Highway Webs + Incandescent Io Volcanic Magma Calderas */
    float nightVal = normAux.a;
    if (nightStr > 0.005 && nightVal > 0.01 && (rawNdl < 0.07 || isIo)) {
        float nightFactor = smoothstep(0.06, -0.16, rawNdl);
        if (isIo) {
            /* Pulsing HDR Molten Silicate Magma Fissures (blooms warmly in Stage 1 HDR!) */
            float lavaPulse = 0.85 + 0.15 * sin(fragUV.x * 80.0 + fragUV.y * 65.0);
            float hotCore = smoothstep(0.55, 0.98, nightVal);
            vec3 magmaCol = mix(vec3(2.40, 0.28, 0.02), vec3(4.20, 1.45, 0.24), hotCore);
            float glowMask = mix(nightFactor, 1.0, 0.55);
            surfCol += magmaCol * nightVal * lavaPulse * glowMask * nightStr;
        } else if (nightFactor > 0.01) {
            /* Multi-scale ISS-Style City Cores + Subtle Highway Arteries (dimmed realistically under night clouds!) */
            vec2 cUV = vec2(fragUV.x * 2.0, fragUV.y);
            vec2 gBig = cUV * 720.0;
            vec2 cellBig = floor(gBig);
            vec2 fBig = fract(gBig) - 0.5;
            float h1 = fastHash21(cellBig);
            float h2 = fastHash21(cellBig + vec2(17.3, 9.7));
            vec2 offBig = (vec2(h1, h2) - 0.5) * 0.54;
            float cityCore = smoothstep(0.28, 0.03, length(fBig - offBig)) * step(0.42, h1);

            /* Fine suburban / highway filament network */
            float roadNet = texture(uDetailEarth, cUV * 52.0).b;
            float web = smoothstep(0.58, 0.84, roadNet) * smoothstep(0.08, 0.55, nightVal);

            float density = smoothstep(0.04, 0.76, nightVal);
            float sparkle = cityCore * 1.95 + web * 0.48 + nightVal * 0.36;
            vec3 cityTint = mix(vec3(1.55, 0.72, 0.16), vec3(2.10, 1.62, 1.05), smoothstep(0.75, 1.80, sparkle) * h2);

            float nightCloudDim = 1.0 - smoothstep(0.24, 0.78, texture(uNormalAux, vec2(fragUV.x + cloudDriftU, fragUV.y)).b) * 0.65;
            surfCol += cityTint * (sparkle * density + nightVal * 0.08) * nightFactor * nightStr * nightCloudDim;
        }
    }

    /* Shimmering Polar Aurora Borealis & Australis Ovals on Earth's Night Side (iconic ISS orbital view!) */
    if (isEarth && nightStr > 0.01 && rawNdl < 0.08) {
        float absLat = abs(N.y);
        float ovalDist = abs(absLat - 0.915); /* ~66 deg magnetic latitude */
        if (ovalDist < 0.075) {
            float nightAur = smoothstep(0.08, -0.18, rawNdl);
            float ovalMask = exp(-pow(ovalDist / 0.026, 2.0));
            float az = atan(N.x, N.z);
            float curtains = sin(az * 9.0 + cloudDriftU * 26.0) * 0.5 + 0.5;
            float ribbons  = sin(az * 23.0 - cloudDriftU * 42.0 + absLat * 40.0) * 0.5 + 0.5;
            float aurStr   = ovalMask * pow(curtains * 0.65 + ribbons * 0.35, 2.2) * nightAur;
            vec3 aurCol    = mix(vec3(0.06, 1.35, 0.48), vec3(0.45, 0.14, 0.95), smoothstep(0.015, 0.055, ovalDist));
            surfCol += aurCol * aurStr * 0.68;
        }
    }

    if (pc.atmoTint.w > 0.01) {
        float h1 = 1.0 - ndv;
        float h2 = h1 * h1;
        float rimPow = h2 * h1;
        float broadScatter = h2 * 0.55;
        float dayAtmo = smoothstep(-0.16, 0.30, rawNdl);
        float atmoStr = clamp(pc.atmoTint.w, 0.0, 1.45);
        float isBlue = step(pc.atmoTint.r * 1.8, pc.atmoTint.b);

        /* Scatterer-class orbital limb: deep ozone sapphire + fiery amber sunset terminator + Beer-Lambert dimming */
        vec3 baseAtmo = mix(pc.atmoTint.rgb * 0.95, mix(vec3(0.16, 0.48, 1.05), vec3(0.28, 0.64, 1.15), rimPow), isBlue);
        vec3 limbCol  = mix(baseAtmo, vec3(1.15, 0.40, 0.12), clamp(termBand * 0.62, 0.0, 0.68)) * ecMul;

        float veilAmt = clamp((0.04 + broadScatter * 0.36 + rimPow * 0.62) * dayAtmo * min(atmoStr, 1.0), 0.0, 0.80);
        vec3 surfTrans = mix(vec3(1.0), mix(vec3(0.72, 0.82, 0.94), vec3(1.0, 0.66, 0.42), termBand * 0.6), veilAmt * 0.65);
        surfCol = surfCol * surfTrans + limbCol * (veilAmt * 0.44);
        surfCol += limbCol * (rimPow * (0.58 + 0.42 * isBlue) * dayAtmo * atmoStr);
        surfCol += vec3(0.42, 0.13, 0.024) * (termBand * (0.05 + 0.46 * h2) * atmoStr * isBlue) * ecMul;

        if (camAltR < 0.015) {
            float lowW = 1.0 - smoothstep(0.002, 0.015, camAltR);
            float patchMist = clamp(1.0 - exp(-camDistR * 16.0), 0.0, 0.78) * lowW * dayAtmo;
            vec3 skyMist = mix(vec3(0.02, 0.03, 0.06), mix(vec3(0.58, 0.30, 0.15), vec3(0.36, 0.56, 0.80), isBlue), dayAtmo);
            surfCol = mix(surfCol, skyMist, patchMist * min(atmoStr, 1.0));
        }
    }

    outColor = vec4(clamp(surfCol, 0.0, 18.0), 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/clouds.vert" [=[
#version 450

layout(push_constant) uniform PlanetPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 camPos;
    vec4 atmoTint;
    vec4 auxParams;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUV;

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec3 fragLocalPos;
layout(location = 2) out vec2 fragUV;

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragNormal = inNormal;
    fragLocalPos = inPos;
    fragUV = inUV;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/clouds.frag" [=[
#version 450

layout(push_constant) uniform PlanetPC {
    mat4 mvp;
    vec4 lightDir;   /* xyz = sun dir (body-local), w = ambient */
    vec4 camPos;     /* xyz = cam pos (unit planet radii), w = cloud_shell_ratio */
    vec4 atmoTint;   /* rgb = planet Rayleigh tint, w = eclipseVis [0..1] */
    vec4 auxParams;  /* x = cloudDriftU, y = layerOpacity, z = layerKind (0=Cumulus,1=Cirrus,2=Banded), w = parallaxThick */
} pc;

layout(set = 0, binding = 0) uniform sampler2D uAlbedoSpec;
layout(set = 0, binding = 1) uniform sampler2D uNormalAux;
layout(set = 0, binding = 2) uniform sampler2D uDetailRock;
layout(set = 0, binding = 3) uniform sampler2D uDetailEarth;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec3 fragLocalPos;
layout(location = 2) in vec2 fragUV;

layout(location = 0) out vec4 outColor;

float sampleCloudDensity(vec2 uv, float kind, float hSlice) {
    float macro = texture(uNormalAux, uv).b;
    if (kind > 0.5 && kind < 1.5) {
        /* Layer 1: High-Altitude Ice Cirrus (stretched jetstream filaments + delicate wisps) */
        vec2 cirUV = vec2(uv.x * 9.5 + uv.y * 1.4, uv.y * 18.0);
        float w1 = texture(uDetailEarth, cirUV).a;
        float w2 = texture(uDetailEarth, cirUV * 2.3 + vec2(0.37, 0.19)).a;
        float wisps = smoothstep(0.32, 0.84, w1 * 0.65 + w2 * 0.45);
        float macroGate = smoothstep(0.08, 0.62, macro * 0.80 + 0.20 * w1);
        return wisps * macroGate;
    }

    /* Layer 0 / Banded: Multi-scale billowing cumulus puffs + anvil top narrowing with hSlice [0..1] */
    vec2 detUV = vec2(uv.x * 16.0, uv.y * 8.0);
    float d1 = texture(uDetailEarth, detUV + vec2(hSlice * 0.08, hSlice * 0.04)).a;
    float d2 = texture(uDetailEarth, detUV * 2.8 - vec2(0.21, 0.43)).a;
    float billow = d1 * 0.68 + d2 * 0.32;

    /* Cumulus profile: flat wide base (hSlice=0), puffed cauliflower turrets narrowing cleanly near top (hSlice=1) */
    float shapeBias = mix(-0.10, 0.14, hSlice);
    float raw = macro * 0.96 + billow * 0.34 - 0.18 - shapeBias;
    return smoothstep(0.08, 0.72, raw);
}

void main() {
    float layerOp = pc.auxParams.y;
    if (layerOp <= 0.005) {
        outColor = vec4(0.0);
        return;
    }

    vec3 N = normalize(fragNormal);
    float shellR = pc.camPos.w;
    vec3 surfP = N * shellR;
    vec3 toCam = pc.camPos.xyz - surfP;
    float camDistR = max(length(toCam), 1e-5);
    vec3 V = toCam / camDistR;
    vec3 L = normalize(pc.lightDir.xyz);

    float camR = length(pc.camPos.xyz);
    bool belowClouds = (camR < shellR);
    float camAltDiff = abs(camR - shellR);

    /* Smooth fade ONLY when physically penetrating the cloud deck (never hidden on launchpad!) */
    float penFade = smoothstep(0.00004, 0.00034, camAltDiff);
    if (penFade < 0.01) {
        outColor = vec4(0.0);
        return;
    }

    /* Local sphere tangent basis (T = East/U, B = South/V) for 3D parallax thickness & sun marching */
    vec3 T = vec3(-N.z, 0.0, N.x);
    float tLen = length(T);
    T = (tLen > 1e-4) ? (T / tLen) : vec3(1.0, 0.0, 0.0);
    vec3 B = cross(N, T);

    float cosLat = max(sqrt(max(1.0 - N.y * N.y, 0.0)), 0.18);
    vec2 uvScale = vec2(1.0 / (6.2831853 * cosLat), 1.0 / 3.1415926);

    float driftU = pc.auxParams.x;
    float kind   = pc.auxParams.z;
    float thickR = max(pc.auxParams.w, 0.00012);
    vec2 baseUV  = vec2(fragUV.x + driftU, fragUV.y);

    /* Fast early-out on completely clear sky cells */
    float quickMacro = texture(uNormalAux, baseUV).b;
    if (kind < 0.5 && quickMacro < 0.045) {
        outColor = vec4(0.0);
        return;
    }

    /* View-ray UV parallax step across volumetric cloud shell thickness (clamped cleanly at horizon!) */
    float ndvAbs = max(abs(dot(N, V)), 0.16);
    float viewSign = belowClouds ? -1.0 : 1.0;
    vec2 viewStepUV = vec2(dot(-V, T), dot(-V, B)) * uvScale * (thickR / ndvAbs) * viewSign;
    viewStepUV = clamp(viewStepUV, vec2(-0.0075), vec2(0.0075));

    /* 1. Multi-Slice Volumetric Parallax Density Integration (3 slices for Cumulus, 1 for Cirrus) */
    float dens = 0.0;
    float heightLit = 0.65;
    if (kind < 0.5) {
        float dTop = sampleCloudDensity(baseUV - viewStepUV * 0.45, kind, 0.90);
        float dMid = sampleCloudDensity(baseUV,                     kind, 0.50);
        float dBot = sampleCloudDensity(baseUV + viewStepUV * 0.45, kind, 0.10);
        dens = clamp(dMid * 0.48 + dTop * 0.30 + dBot * 0.28, 0.0, 1.0);
        /* Track whether visible surface is mainly upper crown or shadowed base */
        heightLit = clamp((dTop * 0.95 + dMid * 0.55 + dBot * 0.15) / max(dTop + dMid + dBot, 0.05), 0.15, 0.98);
    } else {
        dens = sampleCloudDensity(baseUV, kind, 0.50);
        heightLit = 0.85;
    }

    float alpha = dens * layerOp * penFade;
    /* Gentle distance horizon dissolve when viewed from below on the ground */
    if (belowClouds) {
        float horizSoft = smoothstep(0.03, 0.22, abs(dot(N, V)));
        alpha *= mix(0.32, 1.0, horizSoft);
    }
    if (alpha < 0.012) {
        outColor = vec4(0.0);
        return;
    }

    /* 2. Volumetric Sun-March Self-Shadowing (Beer-Lambert + Powder Effect -> Silver Lining!) */
    float rawNdl = dot(N, L);
    float sunVis = smoothstep(-0.14, 0.10, rawNdl);
    float sunEl  = max(rawNdl, 0.14);
    vec2 sunStepUV = vec2(dot(L, T), dot(L, B)) * uvScale * (thickR * 1.15 / sunEl);
    sunStepUV = clamp(sunStepUV, vec2(-0.0085), vec2(0.0085));

    float occ1 = sampleCloudDensity(baseUV + sunStepUV * 0.55, kind, 0.72);
    float occ2 = (kind < 0.5) ? sampleCloudDensity(baseUV + sunStepUV * 1.35, kind, 0.95) : (occ1 * 0.5);
    float tauSun = (occ1 * 0.65 + occ2 * 0.45) * ((kind < 0.5) ? 2.65 : 1.10);

    float beer   = exp(-tauSun);
    float powder = 1.0 - exp(-tauSun * 2.1);
    float multiScat = mix(0.28, 1.0, beer) * (0.68 + 0.45 * powder);

    /* Dual-lobe Henyey-Greenstein Silver Lining forward scattering right around the Sun! */
    float cosTheta = dot(-V, L);
    float g1 = 0.76, g1_2 = g1 * g1;
    float hgFwd = 0.25 * (1.0 - g1_2) / pow(max(1.0 + g1_2 - 2.0 * g1 * cosTheta, 0.04), 1.5);
    float silverEdge = smoothstep(0.05, 0.55, dens) * (1.0 - smoothstep(0.55, 0.98, dens) * 0.55);
    float silverLining = hgFwd * silverEdge * sunVis * ((kind < 0.5) ? 0.58 : 0.72);

    /* 3. Physical Sunset / Sunrise & Atmospheric Sky Illumination */
    float termPeak = (kind > 0.5 && kind < 1.5) ? -0.025 : 0.015; /* High cirrus stays lit longer into twilight! */
    float tb = (rawNdl - termPeak) * 11.5;
    float termBand = exp(-(tb * tb));
    float lowSun = 1.0 - smoothstep(0.00, 0.30, rawNdl);
    float ecVis = clamp(pc.atmoTint.w, 0.02, 1.0);

    vec3 sunCol = mix(vec3(1.52, 1.48, 1.44), vec3(1.85, 0.66, 0.22), lowSun * 0.82) * ecVis;
    /* Cool blue sky bounce on shaded cumulus undersides & dusk violet fill */
    vec3 ambCol = mix(vec3(0.012, 0.018, 0.032),
                      mix(vec3(0.24, 0.42, 0.74), vec3(0.46, 0.24, 0.38), termBand * 0.75) * ecVis,
                      smoothstep(-0.18, 0.24, rawNdl));

    /* Volumetric shading: bright sunlit crowns, naturally shaded cool undersides when viewed from launchpad */
    float baseShade = belowClouds ? mix(0.48, 0.92, 1.0 - dens * 0.65) : mix(0.76, 1.05, heightLit);
    vec3 directLit = sunCol * (multiScat * smoothstep(-0.12, 0.58, rawNdl) * baseShade + silverLining);
    /* Fiery coral-pink underside glow on sunset clouds */
    vec3 sunsetGlow = vec3(0.95, 0.30, 0.14) * termBand * (0.28 + 0.42 * (1.0 - dens * 0.5)) * ecVis;
    vec3 cloudCol = directLit + ambCol * (0.45 + 0.55 * (1.0 - dens * 0.45)) + sunsetGlow;

    /* Blend subtle aerial horizon perspective into distant clouds viewed from ground */
    if (belowClouds && pc.atmoTint.b > pc.atmoTint.r * 1.6) {
        float distHaze = smoothstep(0.35, 0.04, abs(dot(N, V)));
        vec3 skyHaze = mix(vec3(0.015, 0.022, 0.042),
                           mix(vec3(0.30, 0.56, 0.92), vec3(0.76, 0.34, 0.20), termBand) * ecVis,
                           smoothstep(-0.14, 0.22, rawNdl));
        cloudCol = mix(cloudCol, skyHaze, distHaze * 0.58);
    }

    outColor = vec4(clamp(cloudCol, 0.0, 14.0), clamp(alpha, 0.0, 0.96));
}
]=])

file(WRITE "${SHADER_SRC_DIR}/atmo.vert" [=[
#version 450

layout(push_constant) uniform AtmoPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 camPos;
    vec4 rayleigh;
    vec4 mieParams;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUV;

layout(location = 0) out vec3 fragLocalPos;

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragLocalPos = inPos * pc.camPos.w;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/atmo.frag" [=[
#version 450

layout(push_constant) uniform AtmoPC {
    mat4 mvp;
    vec4 lightDir;  /* xyz = sun dir (body-local), w = mie_g */
    vec4 camPos;    /* xyz = cam pos (unit planet radii), w = outer_radius_ratio */
    vec4 rayleigh;  /* rgb = beta_R tint, w = scale_height_norm */
    vec4 mieParams; /* rgb = mie tint, w = intensity * eclipseVis */
} pc;

layout(location = 0) in vec3 fragLocalPos;
layout(location = 0) out vec4 outColor;

vec2 raySphere(vec3 ro, vec3 rd, float r) {
    float b = dot(ro, rd);
    float c = dot(ro, ro) - r * r;
    float d = b * b - c;
    if (d < 0.0) {
        return vec2(1.0, -1.0);
    }
    float s = sqrt(d);
    return vec2(-b - s, -b + s);
}

/* Smooth Chapman-like optical airmass approximation (accurate down to grazing twilight!) */
float opticalAirmass(float muSun) {
    float mPos = max(muSun, 0.0);
    float om = 1.0 - mPos;
    float am = 1.0 / (mPos + 0.085 * om * om * om + 0.032);
    if (muSun < 0.0) {
        am = min(am + (-muSun) * 32.0, 48.0);
    }
    return am;
}

void main() {
    vec3 ro = pc.camPos.xyz;
    vec3 rd = normalize(fragLocalPos - ro);
    float rOuter = pc.camPos.w;
    float camDist = length(ro);

    vec2 hitA = raySphere(ro, rd, rOuter);
    if (hitA.y <= 0.0 || hitA.x > hitA.y) {
        outColor = vec4(0.0);
        return;
    }

    float t0 = max(hitA.x, 0.0);
    float t1 = hitA.y;
    float bRay = dot(ro, rd);

    /* Solar corona shell (rOuter > 1.10) */
    if (rOuter > 1.10) {
        float closest = (bRay < 0.0) ? length(ro - rd * bRay) : camDist;
        float radial = clamp((closest - 1.0) / max(rOuter - 1.0, 0.01), 0.0, 1.0);
        float glow = exp(-radial * 4.5) * (1.0 - radial);
        vec3 corona = mix(pc.mieParams.rgb, pc.rayleigh.rgb, radial) * glow * pc.mieParams.w * 1.15;
        vec3 mapped = clamp(corona * 1.35, 0.0, 20.0);
        float a = clamp(max(mapped.r, max(mapped.g, mapped.b)), 0.0, 1.0);
        outColor = vec4(mapped, a);
        return;
    }

    float segLen = t1 - t0;
    if (segLen <= 1e-6) {
        outColor = vec4(0.0);
        return;
    }

    /* Scatterer-Class 6-Step Multi-Scattering Rayleigh + Mie + Ozone Chappuis Integration */
    const int STEPS = 6;
    float atmoThick = max(rOuter - 1.0, 0.005);
    float invH  = 1.0 / max(pc.rayleigh.w * atmoThick, 0.0005);
    float invHM = invH * 2.95;
    float stepLen = segLen / float(STEPS);
    float dsNorm  = stepLen / atmoThick;

    bool isBlueAtmo = (pc.rayleigh.b > pc.rayleigh.r * 1.8);
    bool isMarsAtmo = (pc.rayleigh.r > pc.rayleigh.b * 2.2 && pc.rayleigh.g < pc.rayleigh.r * 0.65);

    /* Physical spectral extinction coefficients (Rayleigh lambda^-4 + Ozone Chappuis yellow-orange absorption) */
    vec3 betaR = isBlueAtmo ? vec3(0.195, 0.465, 1.080) : (pc.rayleigh.rgb * 1.12);
    vec3 betaO3 = isBlueAtmo ? vec3(0.068, 0.195, 0.010) : vec3(0.0);
    float kM = isMarsAtmo ? 0.22 : 0.115;

    vec3 L = normalize(pc.lightDir.xyz);
    float cosTheta = dot(rd, L);
    float phaseR = 0.75 * (1.0 + cosTheta * cosTheta);

    /* Dual-lobe Mie phase: crisp solar aureole + soft wide atmospheric forward scatter */
    float g1 = clamp(pc.lightDir.w, 0.55, 0.88);
    float g1_2 = g1 * g1;
    float dM1 = max(1.0 + g1_2 - 2.0 * g1 * cosTheta, 0.032);
    float phaseM1 = 0.25 * (1.0 - g1_2) / (dM1 * sqrt(dM1));
    float g2 = 0.36;
    float dM2 = max(1.0 + g2 * g2 - 2.0 * g2 * cosTheta, 0.08);
    float phaseM2 = 0.25 * (1.0 - g2 * g2) / (dM2 * sqrt(dM2));
    float phaseM = phaseM1 * 0.72 + phaseM2 * 0.28;

    vec3 sumR  = vec3(0.0);
    vec3 sumM  = vec3(0.0);
    vec3 sumMS = vec3(0.0);
    float optR = 0.0;
    float optM = 0.0;
    float optO3 = 0.0;
    float dayAccum = 0.0;
    float sunsetAccum = 0.0;
    float antiSunAccum = 0.0;

    for (int i = 0; i < STEPS; ++i) {
        float frac = (float(i) + 0.5) * (1.0 / float(STEPS));
        float t = t0 + frac * segLen;
        vec3 p = ro + rd * t;
        float r = length(p);
        float h = max(r - 1.0, 0.0);
        float hNorm = clamp(h / atmoThick, 0.0, 1.0);

        float densR  = exp(-h * invH);
        float densM  = exp(-h * invHM);
        /* Stratospheric Ozone Layer peaking cleanly around 22-35 km (hNorm ~ 0.28) */
        float densO3 = isBlueAtmo ? max(0.0, 1.0 - abs(hNorm - 0.28) / 0.26) : 0.0;

        float dR  = densR  * dsNorm;
        float dM  = densM  * dsNorm;
        float dO3 = densO3 * dsNorm;
        optR  += dR;
        optM  += dM;
        optO3 += dO3;

        /* Planet shadow umbra/penumbra cylinder test */
        float sunProj = dot(p, L);
        float muSun   = sunProj / max(r, 1e-4);
        float perp2   = max(dot(p, p) - sunProj * sunProj, 0.0);
        float sunVis  = (sunProj >= 0.0) ? 1.0 : smoothstep(0.980, 1.014, perp2);

        float am = opticalAirmass(muSun);
        float sunOptR  = densR * pc.rayleigh.w * am * 2.15;
        float sunOptM  = densM * (pc.rayleigh.w * 0.36) * am * 1.45;
        float sunOptO3 = (0.35 + 0.65 * densO3) * pc.rayleigh.w * am * 1.95;

        float dayW = smoothstep(-0.02, 0.30, muSun);
        float sw = (muSun - 0.012) * 11.5;
        float sunsetW = exp(-(sw * sw)) * sunVis;
        dayAccum     += dR * dayW * sunVis;
        sunsetAccum  += dR * sunsetW;
        /* Anti-solar twilight weight for Earth's Belt of Venus (opposite the setting Sun!) */
        antiSunAccum += dR * sunsetW * smoothstep(0.15, -0.75, cosTheta);

        /* View + Sun Beer-Lambert transmittance (Rayleigh + Mie + Ozone) */
        float viewOptEff = isBlueAtmo ? min(optR, 1.95) : optR;
        vec3 tauView = betaR * (viewOptEff * 0.62) + vec3(kM * optM * 0.58) + betaO3 * (optO3 * 0.85);
        vec3 tauSun  = betaR * (sunOptR    * 1.12) + vec3(kM * sunOptM)    + betaO3 * (sunOptO3 * 1.10);
        vec3 attn    = exp(-(tauView + tauSun)) * sunVis;

        sumR += dR * attn;
        sumM += dM * attn;

        /* Analytical 2nd-Order Isotropic Multi-Scattering (fills deep zenith, twilight sky & horizon glow!) */
        vec3 msTint = isBlueAtmo ? mix(vec3(0.24, 0.44, 0.92), vec3(0.76, 0.36, 0.28), sunsetW * 0.72)
                    : (isMarsAtmo ? vec3(0.78, 0.42, 0.22) : pc.rayleigh.rgb);
        float msSun = smoothstep(-0.14, 0.28, muSun) * (0.28 + 0.72 * sunVis);
        sumMS += (dR + dM * 0.35) * msTint * exp(-tauView * 0.55) * msSun;
    }

    float avgSunset  = clamp(sunsetAccum  / max(optR, 1e-4), 0.0, 1.0);
    float avgDay     = clamp(dayAccum     / max(optR, 1e-4), 0.0, 1.0);
    float avgAntiSun = clamp(antiSunAccum / max(optR, 1e-4), 0.0, 1.0);

    vec3 effBetaR = isBlueAtmo ? vec3(0.15, 0.44, 1.05) : pc.rayleigh.rgb;
    vec3 effMie;
    if (isBlueAtmo) {
        effMie = mix(vec3(0.84, 0.92, 1.00), vec3(1.00, 0.42, 0.11), clamp(avgSunset * 1.45, 0.0, 1.0));
    } else if (isMarsAtmo) {
        /* Authentic Martian Physics: dusty butterscotch sky, turning cool BLUE-WHITE around the setting Sun! */
        float sunCone = pow(max(cosTheta, 0.0), 5.0);
        effMie = mix(pc.mieParams.rgb, vec3(0.56, 0.76, 1.00), clamp(avgSunset * 1.4 * sunCone, 0.0, 0.85));
    } else {
        effMie = pc.mieParams.rgb;
    }

    /* Smooth orbital limb boost + gentle outer-edge feather (zero hard sphere rim from 200 km LEO!) */
    float orbitBoost = 1.0 + smoothstep(1.03, 1.45, camDist) * 1.25;
    float closestR   = (bRay < 0.0) ? length(ro - rd * bRay) : camDist;
    float outerFade  = smoothstep(rOuter, rOuter - atmoThick * 0.22, closestR);
    float edgeMask   = mix(1.0, outerFade, smoothstep(1.002, 1.04, camDist));

    float mieScale = isBlueAtmo ? mix(0.82, 0.58, avgSunset) : (isMarsAtmo ? 1.15 : 0.88);
    vec3 scatter = (sumR  * effBetaR * phaseR * 2.25 +
                    sumM  * effMie   * kM * phaseM * mieScale +
                    sumMS * 0.34) * pc.mieParams.w * orbitBoost;

    if (isBlueAtmo) {
        /* Daytime lower-horizon multi-scattered sky brightness */
        float hazeFactor = smoothstep(1.1, 5.2, optR) * avgDay * (1.0 - avgSunset * 0.85);
        scatter += vec3(0.32, 0.62, 0.98) * hazeFactor * 0.40 * pc.mieParams.w;

        /* Fiery Golden-Amber Sunset / Sunrise Band along the solar azimuth */
        float sunFwd = smoothstep(-0.15, 0.88, cosTheta);
        float termMix = avgSunset * smoothstep(0.38, 2.6, optR);
        scatter = scatter * mix(vec3(1.0), vec3(1.16, 0.68, 0.34), termMix * 0.42 * (0.4 + 0.6 * sunFwd))
                + vec3(0.42, 0.13, 0.025) * termMix * (0.28 + 0.55 * sunFwd) * pc.mieParams.w;

        /* Belt of Venus: delicate rose-violet twilight arch opposite the setting Sun above Earth's shadow! */
        float beltW = avgAntiSun * smoothstep(0.30, 2.2, optR) * (1.0 - smoothstep(2.8, 6.5, optR));
        scatter += vec3(0.24, 0.11, 0.22) * beltW * 0.52 * pc.mieParams.w;
    }

    scatter *= edgeMask;
    float lum = dot(scatter, vec3(0.2126, 0.7152, 0.0722));
    float alpha = clamp(1.0 - exp(-lum * 2.85), 0.0, 0.985) * edgeMask;
    outColor = vec4(clamp(scatter, 0.0, 16.0), alpha);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/vessel.vert" [=[
#version 450

layout(set = 0, binding = 0) uniform ShadowUBO {
    mat4 lightMVP[3];
    vec4 plumeLightPad;
    vec4 plumeLightTer;
    vec4 plumeLightVes;
    vec4 plumeColor;
    vec4 eclipseLight;
} uShadow;

layout(push_constant) uniform CraftPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 camPos;
    vec4 upDir;
    vec4 fxParams;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent; /* w: -2=pad slab, -1=terrain, 1=hull/cold nozzle, >=2=active nozzle */
layout(location = 3) in vec2 inUV;

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec4 fragTangent;
layout(location = 2) out vec3 fragLocalPos;
layout(location = 3) out vec2 fragUV;
layout(location = 4) out vec4 fragShadowCoord;

void main() {
    vec3 pos = inPos;
    vec3 nrm = inNormal;

    /* Stage 6: Thermal hull flutter & structural heat buckling during critical atmospheric reentry
     * Strictly gated to craft mode (camPos.w <= 0.0); zero displacement at launch or in orbit! */
    if (pc.camPos.w <= 0.0) {
        float reentryHeat = smoothstep(0.22, 1.0, clamp(-pc.camPos.w, 0.0, 1.0));
        float rawScorch = (pc.fxParams.y >= 0.5)
                              ? clamp(pc.fxParams.y - 1.0, 0.0, 1.0)
                              : clamp(-pc.fxParams.y, 0.0, 1.0);
        if (reentryHeat > 0.005 || rawScorch > 0.18) {
            float t = pc.fxParams.x;
            float w1 = sin(pos.y * 3.1 + t * 38.0) * cos(pos.x * 4.7 - pos.z * 4.3 + t * 27.0);
            float w2 = sin(pos.y * 7.4 - t * 54.0 + pos.x * 6.2);
            /* High-frequency plasma buffeting vibration (up to ~3.2 cm at peak heat) */
            float wobbleAmp = reentryHeat * reentryHeat * 0.032;
            /* Permanent subtle thermal skin buckling on heavily charred hull panels (up to ~1.4 cm) */
            float buckleMask = smoothstep(0.18, 0.95, rawScorch);
            float buckleWave = sin(pos.y * 5.2 + pos.x * 3.8) * cos(pos.z * 4.1 - pos.y * 2.4);
            float buckleAmp = buckleMask * 0.014;
            pos += nrm * (w1 * wobbleAmp + w2 * wobbleAmp * 0.35 + buckleWave * buckleAmp);
            nrm = normalize(nrm + vec3(w2, 0.0, w1) * (reentryHeat * 0.06 + buckleMask * 0.04));
        }
    }

    gl_Position = pc.mvp * vec4(pos, 1.0);
    fragNormal = nrm;
    fragTangent = inTangent;
    fragLocalPos = pos;
    fragUV = inUV;

    int objIdx = (pc.camPos.w > 1.5) ? 2 : ((pc.camPos.w > 0.5) ? 1 : 0);
    vec4 sc = uShadow.lightMVP[objIdx] * vec4(pos, 1.0);
    fragShadowCoord = vec4(sc.xy * 0.5 + 0.5, sc.z, sc.w);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/vessel.frag" [=[
#version 450

layout(set = 0, binding = 0) uniform ShadowUBO {
    mat4 lightMVP[3];
    vec4 plumeLightPad;
    vec4 plumeLightTer;
    vec4 plumeLightVes;
    vec4 plumeColor;
    vec4 eclipseLight;
} uShadow;

layout(set = 0, binding = 1) uniform sampler2D uAtlasAlbedo;
layout(set = 0, binding = 2) uniform sampler2D uAtlasNormal;
layout(set = 0, binding = 3) uniform sampler2D uAtlasORM;
layout(set = 0, binding = 4) uniform sampler2DShadow uShadowMap;

layout(push_constant) uniform CraftPC {
    mat4 mvp;
    vec4 lightDir;  /* xyz = sun dir (local), w = engineHeat [0..1] */
    vec4 camPos;    /* xyz = cam pos (local), w = mode (<=0=craft -reentryHeat, >0.5=pad/crater) */
    vec4 upDir;     /* xyz = planet up (local), w = atmoPressureAtm [0..1] */
    vec4 fxParams;  /* x = time, y = shadowEnable+scorch, z = shadowTexelSize, w = shadowBias */
} pc;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec4 fragTangent;
layout(location = 2) in vec3 fragLocalPos;
layout(location = 3) in vec2 fragUV;
layout(location = 4) in vec4 fragShadowCoord;

layout(location = 0) out vec4 outColor;

const float PI = 3.14159265359;
const float TILE_PAD  = 8.0 / 1024.0;
const float TILE_SPAN = 0.25 - 2.0 * TILE_PAD;
const float MAX_ATLAS_GRAD = 1.0 / 192.0;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float vnoise2(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float distGGX(float ndh, float rough) {
    float a = rough * rough;
    float a2 = a * a;
    float denom = (ndh * ndh) * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denom * denom, 1e-5);
}

float geomSchlick(float ndx, float k) {
    return ndx / max(ndx * (1.0 - k) + k, 1e-5);
}

vec3 fresnelSchlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 fresnelSchlickRoughness(float cosTheta, vec3 F0, float roughness) {
    return F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec2 clampAtlasGrad(vec2 g) {
    float m = max(abs(g.x), abs(g.y));
    return (m > MAX_ATLAS_GRAD) ? (g * (MAX_ATLAS_GRAD / m)) : g;
}

void sampleTileGrad(vec2 tileOrigin, vec2 wUV, vec2 ddx, vec2 ddy,
                    out vec3 alb, out vec3 nrm, out vec4 orm) {
    vec2 uv = tileOrigin + TILE_PAD + fract(wUV) * TILE_SPAN;
    vec2 gx = clampAtlasGrad(ddx * TILE_SPAN);
    vec2 gy = clampAtlasGrad(ddy * TILE_SPAN);
    alb = pow(clamp(textureGrad(uAtlasAlbedo, uv, gx, gy).rgb, 0.0, 1.0), vec3(2.2));
    nrm = textureGrad(uAtlasNormal, uv, gx, gy).xyz * 2.0 - 1.0;
    orm = textureGrad(uAtlasORM, uv, gx, gy);
}

/* v8.0-S8: 2048x2048 PCSS-Style Penumbra-Adaptive Rotated 8-Tap Poisson Disk Soft Shadows! */
float evalShadowAdaptive(vec4 sc, float ndl, float camDist) {
    if (pc.fxParams.y < 0.5) {
        return 1.0;
    }
    if (pc.camPos.w > 0.5 && dot(fragLocalPos.xz, fragLocalPos.xz) > 36000.0) {
        return 1.0;
    }
    vec3 proj = sc.xyz / max(sc.w, 1e-5);
    if (proj.x <= 0.001 || proj.x >= 0.999 || proj.y <= 0.001 || proj.y >= 0.999 || proj.z <= 0.0 || proj.z >= 1.0) {
        return 1.0;
    }

    float edgeDist = min(min(proj.x, 1.0 - proj.x), min(proj.y, 1.0 - proj.y));
    float borderFade = smoothstep(0.0, 0.075, edgeDist);
    float slopeBias = sqrt(max(1.0 - ndl * ndl, 0.0)) / max(ndl, 0.16);
    float bias = clamp(pc.fxParams.w * (0.28 + 0.52 * slopeBias), pc.fxParams.w * 0.22, pc.fxParams.w * 2.10);
    float d = proj.z - bias;

    if (camDist > 135.0) {
        return mix(1.0, texture(uShadowMap, vec3(proj.xy, d)), borderFade);
    }

    /* Interleaved Gradient Noise per-pixel rotation removes all banding at 60 FPS V3D! */
    float ang = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) * 6.2831853;
    float ca = cos(ang), sa = sin(ang);
    mat2 rot = mat2(ca, -sa, sa, ca);

    /* Silky penumbra in atmosphere / VAB studio; razor-crisp lunar vacuum shadows! */
    float atmoSoft = clamp(pc.upDir.w, 0.0, 1.0);
    float penumbraBase = mix(0.85, 2.35, atmoSoft) * (1.0 + 0.35 * smoothstep(25.0, 110.0, camDist));
    float texel = pc.fxParams.z;

    const vec2 POISSON_8[8] = vec2[8](
        vec2(-0.613,  0.617), vec2( 0.170, -0.040),
        vec2(-0.299, -0.792), vec2( 0.646,  0.533),
        vec2(-0.922,  0.085), vec2( 0.892, -0.342),
        vec2(-0.184,  0.946), vec2( 0.382, -0.844)
    );

    /* Stage 1 (4 inner taps): fast penumbra edge detector */
    float rInner = texel * penumbraBase * 0.65;
    float sumIn = 0.0;
    sumIn += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[0]) * rInner, d));
    sumIn += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[1]) * rInner, d));
    sumIn += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[2]) * rInner, d));
    sumIn += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[3]) * rInner, d));

    /* Early-out when completely inside umbra or full sunlight (huge V3D speedup!) */
    if (sumIn <= 0.001 || sumIn >= 3.999) {
        return mix(1.0, sumIn * 0.25, borderFade);
    }

    /* Stage 2 (4 outer penumbra taps): smooth PCSS soft edge transition */
    float rOuter = texel * penumbraBase * 1.45;
    float sumOut = 0.0;
    sumOut += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[4]) * rOuter, d));
    sumOut += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[5]) * rOuter, d));
    sumOut += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[6]) * rOuter, d));
    sumOut += texture(uShadowMap, vec3(proj.xy + (rot * POISSON_8[7]) * rOuter, d));

    float lit = (sumIn * 0.60 + sumOut * 0.40) * 0.25;
    return mix(1.0, lit, borderFade);
}

void main() {
    vec3 Ng = normalize(fragNormal);
    vec3 T = normalize(fragTangent.xyz - Ng * dot(fragTangent.xyz, Ng));
    float bitanSign = (fragTangent.w < -0.5 || fragTangent.w > 1.5) ? 1.0 : fragTangent.w;
    vec3 B = cross(Ng, T) * bitanSign;

    vec3 toCam = pc.camPos.xyz - fragLocalPos;
    float camDist = max(length(toCam), 1e-3);
    vec3 V = toCam / camDist;

    vec3 baseCol;
    vec3 nMap = vec3(0.0, 0.0, 1.0);
    vec4 ormSample = vec4(1.0, 0.90, 0.0, 0.0);
    float outAlpha = 1.0;
    bool isMatteGround = false;
    vec3 emissive = vec3(0.0);

    if (fragTangent.w < -3.8) {
        isMatteGround = true;
        int vtag  = int(floor(-fragTangent.w - 4.5 + 0.5));
        int hostT = (pc.camPos.w > 1.5) ? int(floor(pc.camPos.w - 1.5)) : vtag;
        int stype = (vtag >= 8) ? vtag : hostT;
        float n1 = vnoise2(fragLocalPos.xz * 2.8 + fragLocalPos.xy * 2.1);
        float n2 = vnoise2(fragLocalPos.yz * 9.5 + fragLocalPos.xz * 6.3 + vec2(1.7, 3.3));
        float n3 = vnoise2(fragLocalPos.xy * 24.0 - fragLocalPos.xz * 19.0);
        float topDust = smoothstep(0.42, 0.92, Ng.y);
        float rockRough = 0.92;
        if (stype == 10) {
            float edge = smoothstep(0.0, 0.22, fragUV.x) * smoothstep(1.0, 0.78, fragUV.x);
            float chev = sin(fragUV.y * 18.0 + abs(fragUV.x - 0.5) * 7.5) * 0.5 + 0.5;
            vec3 trCol = (hostT == 4) ? vec3(0.11, 0.044, 0.020)
                       : ((hostT == 7) ? vec3(0.20, 0.34, 0.48)
                       : ((hostT == 3) ? vec3(0.06, 0.055, 0.045) : vec3(0.048, 0.047, 0.046)));
            baseCol = trCol * (0.72 + 0.42 * chev) * (0.85 + 0.30 * n2);
            nMap = normalize(vec3((fragUV.x - 0.5) * 0.45, (chev - 0.5) * 0.75, 1.0));
            ormSample = vec4(mix(0.55, 0.95, chev), 0.95, 0.0, 0.0);
            outAlpha = edge * 0.86;
            if (outAlpha < 0.02) discard;
        } else if (stype == 8) {
            baseCol = mix(vec3(0.018, 0.058, 0.020), vec3(0.055, 0.135, 0.036), n1 * 0.65 + n2 * 0.35)
                    * (0.74 + 0.46 * topDust + 0.18 * n3);
            nMap = normalize(vec3((n2 - 0.5) * 0.85, (n3 - 0.5) * 0.85, 1.0));
            ormSample = vec4(0.58 + 0.42 * topDust, 0.92, 0.0, 0.0);
        } else if (stype == 9) {
            baseCol = mix(vec3(0.055, 0.038, 0.024), vec3(0.125, 0.092, 0.060), n2) * (0.80 + 0.36 * n3);
            nMap = normalize(vec3((n2 - 0.5) * 0.75, (n3 - 0.5) * 0.35, 1.0));
            ormSample = vec4(0.75 + 0.25 * n1, 0.94, 0.0, 0.0);
        } else if (stype == 4) {
            float strata = sin(fragLocalPos.y * 8.5 + n1 * 3.0) * 0.5 + 0.5;
            vec3 darkRock = mix(vec3(0.095, 0.038, 0.019), vec3(0.36, 0.15, 0.062), n1 * 0.6 + strata * 0.4);
            baseCol = mix(darkRock, vec3(0.46, 0.22, 0.095), topDust * 0.52) * (0.74 + 0.48 * n2 + 0.12 * n3);
            nMap = normalize(vec3((n2 - 0.5) * 0.78, (strata - 0.5) * 0.68, 1.0));
            ormSample = vec4(0.72 + 0.28 * n1, rockRough, 0.0, 0.0);
        } else if (stype == 7) {
            baseCol = mix(vec3(0.18, 0.40, 0.58), vec3(0.78, 0.88, 0.96), n1 * 0.65 + topDust * 0.35);
            emissive += vec3(0.012, 0.055, 0.085) * (1.0 - topDust) * n2;
            rockRough = 0.24;
            nMap = normalize(vec3((n1 - 0.5) * 0.65, (n2 - 0.5) * 0.65, 1.0));
            ormSample = vec4(0.82 + 0.18 * n1, rockRough, 0.0, 0.0);
        } else if (stype == 6) {
            baseCol = mix(vec3(0.045, 0.038, 0.030), vec3(0.66, 0.50, 0.09), smoothstep(0.32, 0.80, n1));
            float crack = smoothstep(0.72, 0.94, n2);
            emissive += vec3(2.8, 0.45, 0.04) * crack * (0.45 + 0.55 * pc.lightDir.w);
            nMap = normalize(vec3((n1 - 0.5) * 0.75, (n2 - 0.5) * 0.75, 1.0));
            ormSample = vec4(0.75 + 0.25 * n1, rockRough, 0.0, 0.0);
        } else if (stype == 3) {
            vec3 grn = mix(vec3(0.085, 0.082, 0.078), vec3(0.24, 0.23, 0.21), n1) * (0.76 + 0.44 * n2);
            baseCol = mix(grn, vec3(0.07, 0.11, 0.04), topDust * smoothstep(0.45, 0.85, n1) * 0.45);
            nMap = normalize(vec3((n2 - 0.5) * 0.72, (n3 - 0.5) * 0.62, 1.0));
            ormSample = vec4(0.76 + 0.24 * n1, rockRough, 0.0, 0.0);
        } else if (stype == 2) {
            baseCol = mix(vec3(0.12, 0.07, 0.03), vec3(0.34, 0.20, 0.09), n1) * (0.78 + 0.44 * n2);
            nMap = normalize(vec3((n1 - 0.5) * 0.65, (n2 - 0.5) * 0.65, 1.0));
            ormSample = vec4(0.78 + 0.22 * n1, rockRough, 0.0, 0.0);
        } else {
            vec3 bas = mix(vec3(0.055, 0.054, 0.052), vec3(0.24, 0.236, 0.230), n1) * (0.72 + 0.52 * n2 + 0.14 * n3);
            baseCol = mix(bas, vec3(0.27, 0.266, 0.258), topDust * 0.48);
            nMap = normalize(vec3((n2 - 0.5) * 0.82, (n3 - 0.5) * 0.72, 1.0));
            ormSample = vec4(0.72 + 0.28 * n1, rockRough, 0.0, 0.0);
        }
    } else if (pc.camPos.w > 0.5 && fragTangent.w < -2.5) {
        /* Planetary-Geology Recessed 3D Impact Crater (rNorm in [0..1.68]: <1 pit, ~1 rim, >1 ejecta rays) */
        isMatteGround = true;
        int stype = (pc.camPos.w > 1.5) ? int(floor(pc.camPos.w - 1.5)) : 3;
        float rNorm = clamp(fragUV.x, 0.0, 1.68);
        float ang   = fragUV.y * 6.2831853;
        float n1    = vnoise2(fragLocalPos.xz * 5.2 + vec2(ang * 1.1));
        float n2    = vnoise2(fragLocalPos.xz * 17.5);
        float rays  = 0.5 + 0.5 * sin(ang * 9.0 + n1 * 4.0) * cos(ang * 13.0 - n2 * 3.0);

        vec3 pitCol, wallCol, ejectaCol;
        float crRough = 0.94;
        if (stype == 1) {
            pitCol    = vec3(0.026, 0.026, 0.025);
            wallCol   = vec3(0.240, 0.236, 0.230);
            ejectaCol = vec3(0.320, 0.315, 0.308);
        } else if (stype == 4) {
            pitCol    = vec3(0.036, 0.020, 0.014);
            wallCol   = vec3(0.340, 0.140, 0.055);
            ejectaCol = vec3(0.520, 0.255, 0.115);
        } else if (stype == 7) {
            pitCol    = vec3(0.060, 0.220, 0.360);
            wallCol   = vec3(0.380, 0.620, 0.780);
            ejectaCol = vec3(0.760, 0.860, 0.940);
            crRough   = 0.28;
        } else if (stype == 6) {
            pitCol    = vec3(0.035, 0.025, 0.020);
            wallCol   = vec3(0.420, 0.240, 0.050);
            ejectaCol = vec3(0.780, 0.600, 0.120);
        } else if (stype == 2) {
            pitCol    = vec3(0.030, 0.020, 0.015);
            wallCol   = vec3(0.260, 0.145, 0.060);
            ejectaCol = vec3(0.460, 0.290, 0.120);
        } else {
            pitCol    = vec3(0.014, 0.012, 0.011);
            wallCol   = vec3(0.088, 0.068, 0.048);
            ejectaCol = vec3(0.125, 0.105, 0.078);
        }

        vec3 c0 = mix(pitCol, wallCol, smoothstep(0.20, 0.88, rNorm));
        baseCol = mix(c0, ejectaCol, smoothstep(0.84, 1.24, rNorm) * (0.55 + 0.45 * rays))
                  * (0.74 + 0.52 * mix(n1, n2, 0.45));
        nMap = normalize(vec3((n1 - 0.5) * 0.52, (n2 - 0.5) * 0.52, 1.0));
        ormSample = vec4(mix(0.32, 1.0, smoothstep(0.0, 1.05, rNorm)), crRough, 0.0, 0.0);

        if (pc.lightDir.w > 0.02) {
            float pitMask = exp(-rNorm * rNorm * ((stype == 6) ? 3.8 : 7.5));
            float crackM  = (stype == 6) ? smoothstep(0.22, 0.72, n2) : smoothstep(0.44, 0.84, n2);
            vec3 glowC    = (stype == 7) ? vec3(0.4, 0.85, 1.2) : vec3(3.1, 0.58, 0.06);
            emissive += glowC * pitMask * crackM * pc.lightDir.w;
        }
        float rayExt = 1.18 + 0.42 * rays;
        outAlpha = 1.0 - smoothstep(rayExt - 0.34, rayExt + 0.08, rNorm + (n1 - 0.5) * 0.16);
        if (outAlpha < 0.01) discard;
    } else if (pc.camPos.w > 0.5 && fragTangent.w < -1.5) {
        /* World-space tiled reinforced concrete launchpad apron & crawlerway stub (6.5 m slabs) */
        vec2 tileIdx = floor(fragUV * 4.0);
        vec2 tileOrigin = tileIdx * 0.25;
        vec2 wUV = fragLocalPos.xz / 6.5;
        vec2 ddx = dFdx(wUV);
        vec2 ddy = dFdy(wUV);
        sampleTileGrad(tileOrigin, wUV, ddx, ddy, baseCol, nMap, ormSample);
        float slabVar = 0.90 + 0.16 * sin(fragLocalPos.x * 0.045 + 0.7) * cos(fragLocalPos.z * 0.052 - 0.4);
        baseCol *= slabVar;
    } else if (pc.camPos.w > 0.5 && fragTangent.w < -0.5) {
        /* Compact 182 m graded concrete-gravel embankment ramp blending seamlessly into Earth sphere */
        isMatteGround = true;
        vec2 pXZ = fragLocalPos.xz;
        float rPad = length(pXZ);
        float nMed  = vnoise2(pXZ * 0.075 + vec2(2.3, 5.1));
        float nFine = vnoise2(pXZ * 0.42);

        vec3 concRamp  = vec3(0.165, 0.162, 0.156);
        vec3 gravelCol = vec3(0.118, 0.108, 0.092);
        vec3 coastSoil = vec3(0.064, 0.082, 0.042);

        float tGravel = smoothstep(82.0, 122.0, rPad);
        float tCoast  = smoothstep(126.0, 174.0, rPad);
        baseCol = mix(concRamp, gravelCol, tGravel);
        baseCol = mix(baseCol, coastSoil, tCoast);
        baseCol *= (0.82 + 0.36 * mix(nMed, nFine, 0.55));

        nMap = normalize(vec3((nFine - 0.5) * 0.26, (nMed - 0.5) * 0.26, 1.0));
        ormSample = vec4(1.0, 0.92, 0.0, 0.0);

        /* Soft alpha feather on outer ramp ring (148..180 m) so pad merges seamlessly into Earth */
        outAlpha = 1.0 - smoothstep(148.0, 180.0, rPad);
        if (outAlpha < 0.01) discard;
    } else {
        /* Standard UV-mapped rocket parts, interstage skirt, tower truss, cryo tanks, parachute */
        vec4 albSample = texture(uAtlasAlbedo, fragUV);
        baseCol = pow(clamp(albSample.rgb, 0.0, 1.0), vec3(2.2));
        nMap = texture(uAtlasNormal, fragUV).xyz * 2.0 - 1.0;
        ormSample = texture(uAtlasORM, fragUV);
    }

    vec3 N = normalize(T * nMap.x + B * nMap.y + Ng * nMap.z);

    float ao = ormSample.r;
    float roughness = clamp(ormSample.g, 0.06, 0.96);
    float metallic = ormSample.b;
    float heatMask = ormSample.a;

    vec3 L = normalize(pc.lightDir.xyz);
    vec3 U = normalize(pc.upDir.xyz);

    float geomNdl = max(dot(Ng, L), 0.0);
    float ndl = max(dot(N, L), 0.0);
    float ndv = max(dot(N, V), 0.001);

    if (pc.camPos.w > 0.5 && pc.camPos.w < 1.5) {
        if (fragTangent.w > -2.5 && abs(fragLocalPos.y) < 3.0) {
            float r2 = dot(fragLocalPos.xz, fragLocalPos.xz);
            float scorch = exp(-r2 / 140.0) * 0.74;
            baseCol = mix(baseCol, vec3(0.016, 0.014, 0.012), scorch);
        }
        /* Stage 8 Architectural Contact AO: darkens hangar/pad floor-wall corners & turntable grooves! */
        float wallCorner = smoothstep(54.0, 65.5, max(abs(fragLocalPos.x), abs(fragLocalPos.z))) *
                           (1.0 - smoothstep(0.0, 5.5, abs(fragLocalPos.y)));
        float padCrevice = (1.0 - smoothstep(0.0, 1.6, abs(fragLocalPos.y))) * (1.0 - abs(Ng.y));
        ao *= (1.0 - 0.34 * wallCorner - 0.26 * padCrevice);
    } else if (pc.camPos.w <= 0.5) {
        /* Stage 8 Ground & Structural Contact AO: deepens engine bay, skirt & undercarriage grounding! */
        float groundContactAo = mix(0.56, 1.0, smoothstep(-0.35, 2.6, fragLocalPos.y));
        float underFaceAo     = mix(0.76, 1.0, smoothstep(-0.85, 0.15, dot(Ng, U)));
        ao *= groundContactAo * underFaceAo;

        /* Permanent reentry hull charring / soot (strictly gated > 0.015; zero at launch/reset) */
        float rawScorch = (pc.fxParams.y >= 0.5)
                              ? clamp(pc.fxParams.y - 1.0, 0.0, 1.0)
                              : clamp(-pc.fxParams.y, 0.0, 1.0);
        if (rawScorch > 0.015) {
            float ang = atan(fragLocalPos.x, fragLocalPos.z);
            float streak = vnoise2(vec2(ang * 3.6, fragLocalPos.y * 0.28 + 1.7));
            float blister = vnoise2(vec2(ang * 14.0, fragLocalPos.y * 2.2));
            float windward = 0.65 + 0.35 * smoothstep(8.0, 0.0, fragLocalPos.y);
            float charMask = clamp(rawScorch * windward * (0.52 + 0.68 * streak + 0.18 * blister), 0.0, 0.92);
            vec3 sootCol = mix(vec3(0.018, 0.016, 0.015), vec3(0.062, 0.044, 0.028), blister * 0.45);
            baseCol = mix(baseCol, sootCol, charMask);
            roughness = mix(roughness, 0.92, charMask * 0.80);
            metallic *= (1.0 - charMask * 0.72);
        }

        /* Strictly gate nozzle thermal glow to ACTIVE stage nozzles (fragTangent.w >= 2.0) */
        float activeNozzle = step(1.5, fragTangent.w);
        float heat = pc.lightDir.w * activeNozzle;
        if (heat > 0.01 && heatMask > 0.01) {
            float hVal = heat * heatMask;
            vec3 glowCol = mix(vec3(1.15, 0.14, 0.01), vec3(3.10, 0.92, 0.20), hVal);
            emissive += glowCol * hVal * 1.85;
        }

        /* Incandescent atmospheric reentry plasma sheath (only when reentryHeat > 0.03) */
        float reentryHeat = smoothstep(0.03, 1.0, clamp(-pc.camPos.w, 0.0, 1.0));
        if (reentryHeat > 0.005) {
            float ang = atan(fragLocalPos.x, fragLocalPos.z);
            float pNoise = vnoise2(vec2(ang * 2.6, fragLocalPos.y * 0.42 - pc.fxParams.x * 12.0));
            float rimSheath = pow(1.0 - ndv, 2.0) * (0.65 + 0.55 * pNoise);
            float baseHeat = smoothstep(4.2, 0.0, fragLocalPos.y) * 0.85;
            float noseHeat = smoothstep(0.15, 0.85, abs(Ng.y)) * 0.70;
            float plasmaMask = clamp(rimSheath + (baseHeat + noseHeat) * (0.55 + 0.45 * pNoise), 0.0, 1.45);
            vec3 plasmaCol = mix(vec3(2.40, 0.34, 0.03), vec3(4.40, 1.70, 0.48), clamp(reentryHeat * plasmaMask, 0.0, 1.0));
            emissive += plasmaCol * reentryHeat * plasmaMask * 1.55;
        }
    }

    float shadow = (geomNdl > 0.005) ? evalShadowAdaptive(fragShadowCoord, geomNdl, camDist) : 0.0;

    float upDot = dot(N, U) * 0.5 + 0.5;
    float atmoF = clamp(pc.upDir.w, 0.0, 1.0);
    float daySun = smoothstep(-0.18, 0.28, dot(U, L)) * uShadow.eclipseLight.w;

    int cStype = (pc.camPos.w > 1.5) ? int(floor(pc.camPos.w - 1.5))
                                     : ((fragTangent.w < -3.8) ? int(floor(-fragTangent.w - 4.5 + 0.5)) : 3);
    float sunElV  = dot(U, L);
    float sunsetV = exp(-pow((sunElV - 0.04) * 7.5, 2.0)) * atmoF;
    float lowSunV = (1.0 - smoothstep(0.02, 0.34, sunElV)) * atmoF;

    vec3 skyDay = (cStype == 4) ? mix(vec3(0.24, 0.115, 0.055), vec3(0.18, 0.15, 0.20), sunsetV * 0.45)
                : ((cStype == 2) ? vec3(0.32, 0.21, 0.08)
                                 : mix(vec3(0.18, 0.36, 0.68), vec3(0.36, 0.24, 0.46), sunsetV * 0.62));
    vec3 gndDay = (cStype == 4) ? vec3(0.11, 0.048, 0.024)
                                : mix(vec3(0.12, 0.14, 0.09), vec3(0.18, 0.11, 0.07), sunsetV * 0.55);
    vec3 vacSky = isMatteGround ? vec3(0.004, 0.004, 0.005) : vec3(0.008, 0.011, 0.018);
    vec3 vacGnd = isMatteGround ? vec3(0.002, 0.002, 0.003) : (vec3(0.095, 0.175, 0.320) * daySun);
    vec3 skyAmb = mix(vacSky, skyDay * daySun, atmoF);
    vec3 gndAmb = mix(vacGnd, gndDay * daySun, atmoF);
    vec3 hemiAmb = mix(gndAmb, skyAmb, upDot);
    vec3 sunBase = (cStype == 4)
        ? mix(vec3(3.15, 2.95, 2.72), vec3(2.85, 1.70, 1.18), lowSunV * 0.68)
        : mix(vec3(3.22, 3.08, 2.88), vec3(3.15, 1.58, 0.66), lowSunV * 0.72);
    vec3 sunRadiance = sunBase * uShadow.eclipseLight.rgb;

    vec3 col;
    if (isMatteGround) {
        vec3 direct = (baseCol / PI) * sunRadiance * ndl * shadow;
        vec3 ambient = baseCol * hemiAmb * ao;
        col = direct + ambient + emissive;
    } else {
        /* v8.0-S7/S8 Ultra-PBR + Anisotropic Steel + Solar Iridescence + Planetary Shine + Contact AO! */
        float microG = vnoise2(fragLocalPos.xy * 11.5 + fragLocalPos.xz * 7.3);
        float effRough = clamp(roughness + (microG - 0.5) * 0.09, 0.07, 0.96);
        float microAo  = ao * (0.93 + 0.09 * microG);

        bool isSolarCell = (baseCol.b > baseCol.r * 2.8 && baseCol.b > 0.025 && metallic > 0.35 && effRough < 0.25);

        vec3 H = normalize(L + V);
        float ndh = max(dot(N, H), 0.0);
        float hdv = max(dot(H, V), 0.0);

        vec3 F0 = mix(vec3(0.032), baseCol, metallic);
        if (isSolarCell) {
            float irid = pow(1.0 - ndv, 2.5);
            F0 = mix(vec3(0.08, 0.16, 0.36), vec3(0.24, 0.52, 0.88), irid);
        }

        float D;
        if (metallic > 0.72 && effRough > 0.18 && effRough < 0.58) {
            float tdh = dot(T, H);
            float bdh = dot(B, H);
            float aT = max(effRough * effRough * 1.48, 0.02);
            float aB = max(effRough * effRough * 0.62, 0.012);
            float anisoDen = (tdh * tdh) / (aT * aT) + (bdh * bdh) / (aB * aB) + ndh * ndh;
            D = 1.0 / max(PI * aT * aB * anisoDen * anisoDen, 1e-5);
        } else {
            D = distGGX(ndh, effRough);
        }

        float k = ((effRough + 1.0) * (effRough + 1.0)) * 0.125;
        float G = geomSchlick(ndv, k) * geomSchlick(ndl, k);
        vec3 F = fresnelSchlick(hdv, F0);

        float specEnergy = mix(0.68, 1.08, metallic) * (1.0 - 0.34 * effRough * effRough);
        vec3 specBRDF = ((D * G * F) / max(4.0 * ndv * ndl, 0.001)) * specEnergy;
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        vec3 direct = (kD * baseCol / PI + specBRDF) * sunRadiance * ndl * shadow;

        float downFace = clamp(-dot(N, U) * 0.65 + 0.35, 0.0, 1.0);
        vec3 planetShineCol = (cStype == 4) ? vec3(0.28, 0.12, 0.055)
                            : ((cStype == 1) ? vec3(0.14, 0.14, 0.14)
                            : ((cStype == 7) ? vec3(0.22, 0.32, 0.42) : vec3(0.14, 0.28, 0.56)));
        vec3 planetBounce = planetShineCol * (downFace * daySun * mix(0.75, 0.35, atmoF));

        vec3 R = reflect(-V, N);
        float rUp = dot(R, U) * 0.5 + 0.5;
        float rHorizon = smoothstep(0.26, 0.74, rUp);
        vec3 envRefl = mix(gndAmb * 1.15 + planetShineCol * daySun * 0.85, skyAmb * 1.55, rHorizon);
        float horBand = exp(-pow((rUp - 0.46) * 7.5, 2.0)) * metallic * daySun;
        envRefl += mix(vec3(0.45, 0.70, 1.05), vec3(1.05, 0.82, 0.45), sunsetV) * (horBand * 0.48);

        /* Subtle specular shadow occlusion in deep umbra so shadowed metallic rims stay physically grounded */
        float specOccl = mix(0.45, 1.0, shadow);
        vec3 Fenv = fresnelSchlickRoughness(ndv, F0, effRough);
        float envSpecAtten = (1.0 - effRough) * (1.0 - effRough);
        vec3 kD_env = (vec3(1.0) - Fenv) * (1.0 - metallic);
        vec3 ambient = (kD_env * baseCol * (hemiAmb * 1.12 + planetBounce) + Fenv * envRefl * envSpecAtten * specOccl) * microAo;
        col = direct + ambient + emissive;
    }

    /* Dynamic Engine Fire Point-Light illuminating launchpad concrete/tower & lower rocket hull! */
    float plInt = uShadow.plumeLightPad.w;
    if (plInt > 0.02 && pc.camPos.w < 1.5) {
        vec3 plPos = (pc.camPos.w > 0.5) ? uShadow.plumeLightPad.xyz : uShadow.plumeLightVes.xyz;
        float plRad = max(uShadow.plumeLightTer.w, 20.0);
        vec3 toPl = plPos - fragLocalPos;
        float d2 = dot(toPl, toPl);
        if (d2 < plRad * plRad * 2.2) {
            float d = sqrt(max(d2, 0.25));
            vec3 Lp = toPl / d;
            float att = clamp(1.0 - d / (plRad * 1.45), 0.0, 1.0);
            att = (att * att) / (1.0 + d2 * 0.0085);
            /* Soft wrap diffuse so nozzles, legs & flame trench glow realistically */
            float wrapN = clamp((dot(N, Lp) + 0.35) / 1.35, 0.0, 1.0);
            float hullMul = (pc.camPos.w <= 0.5) ? 0.65 : 1.15;
            col += baseCol * uShadow.plumeColor.rgb * (plInt * att * wrapN * hullMul);
        }
    }

    if (pc.camPos.w > 0.5 && atmoF > 0.01) {
        float viewSunV = max(dot(-V, L), 0.0);
        float mieFwdV  = pow(viewSunV, 5.0);
        float fog = 1.0 - exp(-camDist * 0.000020 * atmoF);
        vec3 dayHazeV = (cStype == 4) ? vec3(0.64, 0.32, 0.16)
                      : ((cStype == 2) ? vec3(0.72, 0.48, 0.18)
                                       : mix(vec3(0.32, 0.56, 0.92), vec3(0.52, 0.30, 0.42), sunsetV * 0.65));
        vec3 mieColV  = (cStype == 4) ? vec3(0.95, 0.58, 0.30)
                                      : mix(vec3(0.92, 0.94, 1.00), vec3(1.45, 0.52, 0.14), sunsetV);
        vec3 fogCol = mix(vec3(0.010, 0.018, 0.036), (dayHazeV + mieColV * (mieFwdV * (0.45 + 0.70 * sunsetV))) * uShadow.eclipseLight.rgb, daySun);
        col = mix(col, fogCol, clamp(fog, 0.0, 0.76));
    }

    outColor = vec4(clamp(col, 0.0, 24.0), outAlpha);
}
]=])


file(WRITE "${SHADER_SRC_DIR}/terrain.vert" [=[
#version 450

layout(set = 0, binding = 0) uniform ShadowUBO {
    mat4 lightMVP[3];
    vec4 plumeLightPad;
    vec4 plumeLightTer;
    vec4 plumeLightVes;
    vec4 plumeColor;
    vec4 eclipseLight;
} uShadow;

layout(push_constant) uniform CraftPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 camPos;
    vec4 upDir;
    vec4 fxParams;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent; /* xy = planet-fixed meters, z = 3D horizon sunVis, w = -4 - biome */
layout(location = 3) in vec2 inUV;

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec4 fragTangent;
layout(location = 2) out vec3 fragLocalPos;
layout(location = 3) out vec2 fragUV;
layout(location = 4) out vec4 fragShadowCoord;

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragNormal = inNormal;
    fragTangent = inTangent;
    fragLocalPos = inPos;
    fragUV = inUV;

    vec4 sc = uShadow.lightMVP[2] * vec4(inPos, 1.0);
    fragShadowCoord = vec4(sc.xy * 0.5 + 0.5, sc.z, sc.w);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/terrain.frag" [=[
#version 450

layout(set = 0, binding = 0) uniform ShadowUBO {
    mat4 lightMVP[3];
    vec4 plumeLightPad;
    vec4 plumeLightTer;
    vec4 plumeLightVes;
    vec4 plumeColor;
    vec4 eclipseLight;
} uShadow;

layout(set = 0, binding = 4) uniform sampler2DShadow uShadowMap;
layout(set = 0, binding = 5) uniform sampler2D uTerrainDetail; /* 512x512 REPEAT micro regolith/boulders */
layout(set = 0, binding = 6) uniform sampler2D uTerrainMacro;  /* 512x512 REPEAT macro Apollo craters/ridges */

layout(push_constant) uniform CraftPC {
    mat4 mvp;
    vec4 lightDir;  /* xyz = sun dir (patch-local ENU), w = bodyId */
    vec4 camPos;    /* xyz = cam pos (patch-local ENU), w = 2.0 + float(surfType) */
    vec4 upDir;     /* xyz = up (patch-local ENU), w = visual atmo haze density [0..1] */
    vec4 fxParams;  /* x = time, y = altFade [0..1], z = camAltM, w = bias */
} pc;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec4 fragTangent; /* xy = planet-fixed wrapped (u,v) m, z = 3D horizon sunVis, w = -4 - biome */
layout(location = 2) in vec3 fragLocalPos;
layout(location = 3) in vec2 fragUV;      /* x = signed elev_m, y = radial_norm [0..1] */
layout(location = 4) in vec4 fragShadowCoord;

layout(location = 0) out vec4 outColor;

const float INV_PI = 0.318309886;
const mat2 ROT_37  = mat2( 0.7986355, -0.6018150,  0.6018150,  0.7986355);
const mat2 ROT_M23 = mat2( 0.9205049,  0.3907311, -0.3907311,  0.9205049);
const mat2 ROT_61  = mat2( 0.4848096, -0.8746197,  0.8746197,  0.4848096);

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

/* v8.0-S8: 2048x2048 PCSS Rotated 8-Tap Poisson Shadow for Rockets, Rovers, Boulders & Trees on Terrain! */
float evalTerrainShadow(vec4 sc, float ndl, float atmoSoft) {
    if (uShadow.plumeLightVes.w < 0.5 || ndl <= 0.01) return 1.0;
    vec3 proj = sc.xyz / max(sc.w, 1e-5);
    if (proj.x <= 0.002 || proj.x >= 0.998 || proj.y <= 0.002 || proj.y >= 0.998 || proj.z <= 0.0 || proj.z >= 1.0) {
        return 1.0;
    }
    float edge = min(min(proj.x, 1.0 - proj.x), min(proj.y, 1.0 - proj.y));
    float fade = smoothstep(0.0, 0.07, edge);
    float slopeB = sqrt(max(1.0 - ndl * ndl, 0.0)) / max(ndl, 0.16);
    float bias = clamp(0.00055 + 0.00105 * slopeB, 0.00055, 0.0038);
    float d = proj.z - bias;

    float ang = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) * 6.2831853;
    float ca = cos(ang), sa = sin(ang);
    mat2 rot = mat2(ca, -sa, sa, ca);
    float texel = uShadow.plumeColor.w;
    float pRad  = mix(0.85, 2.25, atmoSoft);

    const vec2 P8[8] = vec2[8](
        vec2(-0.613,  0.617), vec2( 0.170, -0.040),
        vec2(-0.299, -0.792), vec2( 0.646,  0.533),
        vec2(-0.922,  0.085), vec2( 0.892, -0.342),
        vec2(-0.184,  0.946), vec2( 0.382, -0.844)
    );
    float rIn = texel * pRad * 0.65;
    float sIn = 0.0;
    sIn += texture(uShadowMap, vec3(proj.xy + (rot * P8[0]) * rIn, d));
    sIn += texture(uShadowMap, vec3(proj.xy + (rot * P8[1]) * rIn, d));
    sIn += texture(uShadowMap, vec3(proj.xy + (rot * P8[2]) * rIn, d));
    sIn += texture(uShadowMap, vec3(proj.xy + (rot * P8[3]) * rIn, d));
    if (sIn <= 0.001 || sIn >= 3.999) {
        return mix(1.0, sIn * 0.25, fade);
    }
    float rOut = texel * pRad * 1.45;
    float sOut = 0.0;
    sOut += texture(uShadowMap, vec3(proj.xy + (rot * P8[4]) * rOut, d));
    sOut += texture(uShadowMap, vec3(proj.xy + (rot * P8[5]) * rOut, d));
    sOut += texture(uShadowMap, vec3(proj.xy + (rot * P8[6]) * rOut, d));
    sOut += texture(uShadowMap, vec3(proj.xy + (rot * P8[7]) * rOut, d));
    return mix(1.0, (sIn * 0.60 + sOut * 0.40) * 0.25, fade);
}

void main() {
    float radN = clamp(fragUV.y, 0.0, 1.0);
    float altFade = clamp(pc.fxParams.y, 0.0, 1.0);
    float camAltM = max(pc.fxParams.z, 0.0);
    /* Keep ground-level 65.5 km horizon rock-solid opaque all the way to the rim (96..99.8%) */
    float rimFadeStart = mix(0.955, 0.890, smoothstep(1500.0, 18000.0, camAltM));
    float outAlpha = (1.0 - smoothstep(rimFadeStart, 0.998, radN)) * altFade;
    if (outAlpha < 0.008) {
        outColor = vec4(0.0);
        return;
    }

    vec3 Ng = normalize(fragNormal);
    vec3 toCam = pc.camPos.xyz - fragLocalPos;
    float camDist = max(length(toCam), 1e-3);
    vec3 V = toCam / camDist;

    int surfType = int(floor(pc.camPos.w - 1.5));
    int bodyId   = int(floor(pc.lightDir.w + 0.5));
    float sunVis = clamp(fragTangent.z, 0.0, 1.0);
    float biome  = clamp(-4.0 - fragTangent.w, 0.0, 1.0);
    float elevM  = fragUV.x;

    vec2 pPlan = fragTangent.xy;
    vec3 dLdx  = dFdx(fragLocalPos);
    vec3 dLdy  = dFdy(fragLocalPos);
    vec2 dPdx  = dFdx(pPlan);
    vec2 dPdy  = dFdy(pPlan);

    vec3 L = normalize(pc.lightDir.xyz);
    vec3 U = normalize(pc.upDir.xyz);
    float rawNdl = dot(Ng, L);
    float slope  = clamp(1.0 - max(dot(Ng, U), 0.0), 0.0, 1.0);

    vec3 dp2perp = cross(dLdy, Ng);
    vec3 dp1perp = cross(Ng, dLdx);
    float det    = dot(dp2perp, dLdx);
    float invDet = (abs(det) > 1e-9) ? (1.0 / det) : 0.0;
    vec3 gradU   = (dp2perp * dPdx.x + dp1perp * dPdy.x) * invDet;
    vec3 gradV   = (dp2perp * dPdx.y + dp1perp * dPdy.y) * invDet;
    float guL = length(gradU);
    float gvL = length(gradV);
    if (guL > 1.15) gradU *= (1.15 / guL);
    if (gvL > 1.15) gradV *= (1.15 / gvL);

    /* ========================================================================
     * Aperiodic Anti-Tiling 5-Scale Distance-Gated Cascade (ZERO grid rows at 10-50 km!)
     * - Smooth non-periodic macro domain warp breaks all straight tile lines
     * - Every octave fades out cleanly BEFORE it can tile more than ~3-4x across screen!
     * ======================================================================== */
    vec2 aWarp = vec2(
        sin(pPlan.y * 0.000171 + pPlan.x * 0.000083) + 0.5 * cos(pPlan.x * 0.000247 - pPlan.y * 0.000119),
        cos(pPlan.x * 0.000163 - pPlan.y * 0.000097) + 0.5 * sin(pPlan.y * 0.000229 + pPlan.x * 0.000131)
    );
    /* Regional aperiodic modulation [0.55..1.18] hides large-scale repetition from 15-45 km! */
    float macroVar = 0.86 + 0.24 * sin(pPlan.x * 0.000143 + pPlan.y * 0.000197) *
                                   cos(pPlan.x * 0.000113 - pPlan.y * 0.000167);

    /* Distance weights: each octave smoothly hands off to the next larger octave! */
    float wA = smoothstep(1400.0, 9500.0, camDist);                     /* 26.2 km giant macro (orbital 8..54 km) */
    float wB = smoothstep(38000.0, 10500.0, camDist);                   /*  6.55 km macro (0..32 km, fades out in orbit!) */
    float wC = smoothstep(12500.0, 2400.0,  camDist);                   /*  1.31 km regolith/craters (0..11 km) */
    float wD = smoothstep(2600.0,  320.0,   camDist);                   /*  192 m hills/boulders (0..2.4 km) */
    float wE = smoothstep(520.0,   45.0,    camDist);                   /*   22 m fine rocks/dust (0..480 m) */
    float wF = smoothstep(58.0,    6.0,     camDist);                   /*  3.2 m ultra-close gravel/pebbles! */

    vec2 pPlanFine = pPlan;
    if (wF > 0.02 && !(surfType == 3 && elevM < -9999.0) && invDet != 0.0) {
        vec3 Vtan = V - Ng * max(dot(V, Ng), 0.0);
        vec2 viewUV = vec2(dot(Vtan, gradU), dot(Vtan, gradV));
        float vl = length(viewUV);
        if (vl > 1e-4) {
            vec2 pStep = (viewUV / max(max(dot(V, Ng), 0.28), 1e-3)) * (0.22 * wF);
            pStep = clamp(pStep, vec2(-0.55), vec2(0.55));
            float h0 = texture(uTerrainDetail, pPlanFine * (1.0 / 22.0)).b;
            pPlanFine -= pStep * (0.5 - h0) * 0.55;
            float h1 = texture(uTerrainDetail, pPlanFine * (1.0 / 3.4)).b;
            pPlanFine -= pStep * (0.5 - h1) * 0.45;
        }
    }

    vec2 uvA = (pPlan + aWarp * 1450.0) * (1.0 / 26214.4);
    vec2 uvB = (ROT_37  * (pPlan - aWarp * 360.0)) * (1.0 / 6553.6);
    vec2 uvC = (ROT_M23 * (pPlan + aWarp * 85.0))  * (1.0 / 1310.72);

    vec4 dA = (wA > 0.01) ? texture(uTerrainMacro,  uvA) : vec4(0.5);
    vec4 dB = (wB > 0.01) ? texture(uTerrainMacro,  uvB) : vec4(0.5);
    vec4 dC = (wC > 0.01) ? texture(uTerrainDetail, uvC) : vec4(0.5);
    vec4 dD = (wD > 0.01) ? texture(uTerrainDetail, (ROT_61 * pPlan) * (1.0 / 192.0)) : vec4(0.5);
    vec4 dE = (wE > 0.01) ? texture(uTerrainDetail, pPlanFine * (1.0 / 22.0))         : vec4(0.5);
    vec4 dF = (wF > 0.01) ? texture(uTerrainDetail, (ROT_37 * pPlanFine) * (1.0 / 3.2)) : vec4(0.5);

    /* Triplanar Steep-Wall Projection (uses vertical elevM so cliffs & crater walls NEVER stretch!) */
    float cliffBlend = smoothstep(0.11, 0.36, slope);
    if (cliffBlend > 0.01) {
        if (wC > 0.01) {
            vec2 wallUV1 = vec2((pPlan.x + pPlan.y) * 0.7071, elevM * 1.15) * (1.0 / 256.0);
            dC = mix(dC, texture(uTerrainDetail, wallUV1), cliffBlend * 0.65);
        }
        if (wD > 0.01) {
            vec2 wallUV2 = vec2((pPlan.x - pPlan.y) * 0.7071, elevM * 1.15) * (1.0 / 48.0);
            dD = mix(dD, texture(uTerrainDetail, wallUV2), cliffBlend * 0.80);
        }
    }

    /* Distance-gated 1-tap heightfield crater self-shadowing (ZERO repeating black dots from 25 km!) */
    float microShadow = 1.0;
    if ((surfType == 1 || surfType == 4) && rawNdl > 0.01 && rawNdl < 0.85 && invDet != 0.0) {
        vec3 Ltan = L - Ng * rawNdl;
        vec2 sunUV = vec2(dot(Ltan, gradU), dot(Ltan, gradV));
        float sl = length(sunUV);
        if (sl > 0.05) {
            vec2 sDir = sunUV / sl;
            float tanEl = rawNdl / max(length(Ltan), 0.08);
            float occ = 0.0;
            if (wB > 0.05) {
                float hSunB = texture(uTerrainMacro, uvB + (ROT_37 * sDir) * 0.024).b;
                occ = max(occ, clamp((hSunB - dB.b - tanEl * 0.085) * 7.5, 0.0, 1.0) * wB * 0.88);
            }
            if (wC > 0.05) {
                float hSunC = texture(uTerrainDetail, uvC + (ROT_M23 * sDir) * 0.026).b;
                occ = max(occ, clamp((hSunC - dC.b - tanEl * 0.068) * 8.2, 0.0, 1.0) * wC * 0.92);
            } else if (wA > 0.15) {
                float hSunA = texture(uTerrainMacro, uvA + sDir * 0.020).b;
                occ = max(occ, clamp((hSunA - dA.b - tanEl * 0.095) * 6.4, 0.0, 1.0) * wA * 0.78);
            }
            if (wD > 0.05) {
                vec2 uvD = (ROT_61 * pPlan) * (1.0 / 192.0);
                float hSunD = texture(uTerrainDetail, uvD + (ROT_61 * sDir) * 0.028).b;
                occ = max(occ, clamp((hSunD - dD.b - tanEl * 0.062) * 8.5, 0.0, 1.0) * wD * 0.92);
            }
            if (wE > 0.05) {
                vec2 uvE = pPlan * (1.0 / 22.0);
                float hSunE = texture(uTerrainDetail, uvE + sDir * 0.030).b;
                occ = max(occ, clamp((hSunE - dE.b - tanEl * 0.058) * 8.5, 0.0, 1.0) * wE * 0.88);
            }
            microShadow = 1.0 - occ;
        }
    }

    vec2 gA = (dA.rg * 2.0 - 1.0) * wA;
    vec2 gB = (transpose(ROT_37)  * (dB.rg * 2.0 - 1.0)) * wB;
    vec2 gC = (transpose(ROT_M23) * (dC.rg * 2.0 - 1.0)) * wC;
    vec2 gD = (transpose(ROT_61)  * (dD.rg * 2.0 - 1.0)) * wD;
    vec2 gF = (transpose(ROT_37) * (dF.rg * 2.0 - 1.0)) * (wF * 0.88);
    vec2 gE = (dE.rg * 2.0 - 1.0) * wE + gF;

    float wSum = max(wA * 0.45 + wB * 0.55 + wC * 0.50 + wD * 0.40 + wE * 0.30 + wF * 0.28, 0.01);
    float hAvg = (dA.b * wA * 0.45 + dB.b * wB * 0.55 + dC.b * wC * 0.50 + dD.b * wD * 0.40 + dE.b * wE * 0.30 + dF.b * wF * 0.28) / wSum;
    float aAvg = (dA.a * wA * 0.45 + dB.a * wB * 0.55 + dC.a * wC * 0.50 + dD.a * wD * 0.40 + dE.a * wE * 0.30 + dF.a * wF * 0.28) / wSum;

    vec2 gradUV = vec2(0.0);
    float microAO = mix(0.76, 1.12, hAvg);
    vec3 baseCol;
    vec3 emissive = vec3(0.0);
    float specAmt = 0.0;
    float specSharp = 0.0;
    bool isVacuumDust = false;
    bool isOceanWater = false;
    float waterFoam = 0.0;
    float waterCrest = 0.0;

    if (surfType == 3) {
        if (elevM < -9999.0) {
            /* v8.0-S5 Scatterer-Class Photorealistic 4-Octave Animated Ocean (1:1 Real-Scale Earth!) */
            isOceanWater = true;
            float wDepth = max(-elevM - 10000.0, 0.0);
            float tW = pc.fxParams.x;

            /* 4 crossing animated ocean wave layers (2 long swells + wind chop + capillary ripples) */
            float distFade1 = 1.0 - smoothstep(18000.0, 68000.0, camDist);
            float distFade2 = 1.0 - smoothstep(1800.0,   9500.0, camDist);
            float distFade3 = 1.0 - smoothstep(180.0,    1200.0, camDist);

            vec4 w1 = texture(uTerrainDetail, pPlan * (1.0 / 135.0) + vec2( tW * 0.024, -tW * 0.015));
            vec4 w2 = texture(uTerrainDetail, (ROT_37  * pPlan) * (1.0 / 74.0)  + vec2(-tW * 0.032, -tW * 0.026));
            vec4 w3 = texture(uTerrainDetail, (ROT_M23 * pPlan) * (1.0 / 26.0)  + vec2( tW * 0.058,  tW * 0.044));
            vec4 w4 = texture(uTerrainDetail, (ROT_61  * pPlan) * (1.0 / 7.5)   + vec2(-tW * 0.095,  tW * 0.078));

            vec2 n1 = (w1.rg * 2.0 - 1.0) * (0.20 * distFade1);
            vec2 n2 = (transpose(ROT_37)  * (w2.rg * 2.0 - 1.0)) * (0.16 * distFade1);
            vec2 n3 = (transpose(ROT_M23) * (w3.rg * 2.0 - 1.0)) * (0.13 * distFade2);
            vec2 n4 = (transpose(ROT_61)  * (w4.rg * 2.0 - 1.0)) * (0.09 * distFade3);
            gradUV = n1 + n2 + n3 + n4;

            float waveH = w1.a * 0.42 + w2.a * 0.32 + w3.a * 0.18 + w4.a * 0.08;
            waterCrest = smoothstep(0.56, 0.88, waveH);

            /* True Beer-Lambert optical water depth absorption: emerald shallows -> azure -> deep indigo */
            float shallowT = exp(-wDepth * 0.045);
            float midT     = exp(-wDepth * 0.0042);
            vec3 abyssCol  = vec3(0.004, 0.022, 0.072);
            vec3 pelagicCol= vec3(0.010, 0.082, 0.175);
            vec3 reefCol   = vec3(0.026, 0.255, 0.285);
            baseCol = mix(abyssCol, pelagicCol, midT);
            baseCol = mix(baseCol, reefCol, shallowT);
            baseCol *= (0.90 + 0.20 * waveH);

            /* Rhythmic rolling shore-break surf foam + open-ocean wind whitecaps */
            float surfWave = 0.5 + 0.5 * sin(wDepth * 0.85 - tW * 2.2 + w2.a * 4.5);
            float shoreFoam = smoothstep(22.0, 0.4, wDepth) * smoothstep(0.42, 0.82, surfWave * 0.65 + w3.a * 0.55);
            float shoreRim  = smoothstep(2.8, 0.0, wDepth) * (0.65 + 0.35 * w3.a);
            float openCap   = smoothstep(0.76, 0.93, w2.a * 0.52 + w3.a * 0.48) * 0.24 * distFade2;
            waterFoam = clamp(shoreFoam * 0.78 + shoreRim * 0.72 + openCap, 0.0, 0.92);
            baseCol = mix(baseCol, vec3(0.72, 0.78, 0.84), waterFoam);

            microAO = 1.0;
            specAmt = mix(1.05, 0.14, waterFoam);
            specSharp = 2.0;
        } else {
            vec3 col = mix(vec3(0.040, 0.118, 0.024), vec3(0.112, 0.120, 0.042), smoothstep(0.24, 0.76, aAvg));
            col = mix(col, vec3(0.360, 0.275, 0.132), smoothstep(0.22, 0.52, biome));
            col = mix(col, vec3(0.420, 0.360, 0.210),
                      smoothstep(0.54, 0.65, biome) * (1.0 - smoothstep(0.66, 0.75, biome)));
            float rockW = clamp(smoothstep(0.66, 0.84, biome) + smoothstep(0.08, 0.30, slope) * 0.82, 0.0, 1.0);
            col = mix(col, vec3(0.145, 0.136, 0.125) * (0.74 + 0.52 * aAvg), rockW);
            float snowW = smoothstep(0.86, 0.96, biome);
            col = mix(col, vec3(0.760, 0.800, 0.860), snowW);

            float rk = mix(0.28, 0.65, rockW);
            gradUV = (gA * 0.20 + gB * 0.24 + gC * 0.28 + gD * 0.36 + gE * 0.42) * rk;
            baseCol = col * (0.78 + 0.44 * aAvg);
            if (snowW > 0.5) {
                specAmt = 0.12 * snowW;
                specSharp = 1.0;
            }
        }
    } else if (surfType == 4) {
        vec3 col = mix(vec3(0.095, 0.040, 0.020), vec3(0.380, 0.158, 0.064), smoothstep(0.10, 0.56, biome));
        col = mix(col, vec3(0.560, 0.300, 0.145), smoothstep(0.60, 0.86, biome));

        float cliffW = smoothstep(0.07, 0.28, slope);
        if (cliffW > 0.01) {
            float strata = sin(elevM * 0.16 + hAvg * 5.2) * 0.5 + 0.5;
            vec3 strataCol = mix(vec3(0.11, 0.045, 0.022), vec3(0.50, 0.25, 0.11), strata);
            col = mix(col, strataCol, cliffW * 0.78);
        }
        col = mix(col, vec3(0.760, 0.740, 0.720), smoothstep(0.88, 0.96, biome));

        gradUV = (gA * 0.45 + gB * 0.55 + gC * 0.58 + gD * 0.62 + gE * 0.64) * macroVar;
        baseCol = col * (0.68 + 0.64 * aAvg);
    } else if (surfType == 1) {
        isVacuumDust = true;
        /* Matched 1:1 with planet.frag maria/highlands albedo for seamless 0..54 km transition! */
        vec3 mareCol = vec3(0.048, 0.048, 0.047);
        vec3 highCol = vec3(0.225, 0.222, 0.218);
        vec3 rayCol  = vec3(0.435, 0.430, 0.422);
        if (bodyId == 6) {
            mareCol = vec3(0.062, 0.052, 0.044);
            highCol = vec3(0.185, 0.162, 0.140);
        } else if (bodyId == 1) {
            highCol = vec3(0.195, 0.186, 0.175);
        }

        vec3 col = mix(mareCol, highCol, smoothstep(0.10, 0.58, biome));
        col = mix(col, rayCol, smoothstep(0.68, 0.94, biome));

        float talus = smoothstep(0.09, 0.34, slope);
        col = mix(col, col * (0.76 + 0.64 * aAvg), talus * 0.85);

        gradUV = (gA * 0.52 + gB * 0.64 + gC * 0.68 + gD * 0.74 + gE * 0.80) * macroVar;
        baseCol = col * (0.68 + 0.64 * aAvg);
    } else if (surfType == 6) {
        isVacuumDust = true;
        vec3 col = mix(vec3(0.34, 0.22, 0.04), vec3(0.76, 0.58, 0.10), smoothstep(0.15, 0.68, biome));
        float lavaW = smoothstep(0.82, 0.96, biome);
        col = mix(col, vec3(0.04, 0.035, 0.03), lavaW);
        gradUV = gA * 0.38 + gB * 0.44 + gC * 0.48 + gD * 0.48;
        baseCol = col * (0.74 + 0.52 * aAvg);
        if (lavaW > 0.05) {
            emissive = vec3(2.60, 0.36, 0.03) * lavaW * (0.65 + 0.35 * aAvg);
        }
    } else if (surfType == 7) {
        isVacuumDust = true;
        float crW = smoothstep(0.45, 0.85, biome);
        float fissure = smoothstep(0.32, 0.08, hAvg) * (1.0 - crW * 0.5);
        baseCol = mix(vec3(0.56, 0.66, 0.76), vec3(0.24, 0.13, 0.08), crW) * (0.78 + 0.44 * aAvg);
        baseCol = mix(baseCol, vec3(0.10, 0.36, 0.54), fissure * 0.62);
        gradUV = gA * 0.30 + gB * 0.36 + gC * 0.42 + gD * 0.48 + gE * 0.55;
        emissive = vec3(0.015, 0.065, 0.105) * fissure * smoothstep(-0.05, 0.30, rawNdl);
        specAmt = mix(0.32, 0.04, crW);
        specSharp = 1.5;
    } else {
        vec3 c0 = (surfType == 2) ? vec3(0.28, 0.16, 0.06) : vec3(0.28, 0.34, 0.42);
        vec3 c1 = (surfType == 2) ? vec3(0.62, 0.42, 0.18) : vec3(0.55, 0.62, 0.72);
        gradUV = gA * 0.34 + gB * 0.38 + gC * 0.40;
        baseCol = mix(c0, c1, biome) * (0.78 + 0.44 * aAvg);
    }

    vec3 N = Ng;
    if (invDet != 0.0 && dot(gradUV, gradUV) > 1e-6) {
        vec3 surfGrad = gradU * gradUV.x + gradV * gradUV.y;
        float sgLen = length(surfGrad);
        if (sgLen > 1.40) surfGrad *= (1.40 / sgLen);
        N = normalize(Ng - surfGrad);
    }

    float ndl    = max(dot(N, L), 0.0);
    float ndv    = max(dot(N, V), 0.02);
    float atmoF  = clamp(pc.upDir.w, 0.0, 1.0);
    float daySun = smoothstep(-0.14, 0.24, dot(U, L)) * uShadow.eclipseLight.w;
    float craftShadow = evalTerrainShadow(fragShadowCoord, max(rawNdl, 0.0), atmoF);

    vec3 col;
    if (isVacuumDust) {
        float totalShadow = smoothstep(-0.025, 0.040, rawNdl) * sunVis * microShadow * craftShadow;
        float litNdl = ndl * totalShadow;
        float ls = (litNdl / max(litNdl + ndv * 0.68, 0.08)) * smoothstep(0.0, 0.07, litNdl);
        float diff = (surfType == 1) ? mix(litNdl, ls, 0.58) : litNdl;

        float opp = (surfType == 1) ? (pow(max(dot(V, L), 0.0), 7.0) * 0.22 * totalShadow * litNdl) : 0.0;
        float vacAmb = mix(0.0008, 0.0065, daySun) * (0.35 + 0.65 * max(dot(N, U), 0.0));
        vec3 sunCol = vec3(3.50, 3.42, 3.28) * uShadow.eclipseLight.rgb;

        col = baseCol * (sunCol * ((diff + opp) * INV_PI) * microAO + vec3(vacAmb) * microAO) + emissive;
    } else {
        /* Physical Solar Elevation Atmospheric Extinction (Golden-Hour Warmth on Mountains & Craters!) */
        float sunElTer = dot(U, L);
        float sunsetT  = exp(-pow((sunElTer - 0.04) * 7.5, 2.0)) * atmoF;
        float lowSunT  = (1.0 - smoothstep(0.02, 0.34, sunElTer)) * atmoF;
        vec3 sunExtCol = (surfType == 4)
            ? mix(vec3(3.05, 2.75, 2.38), vec3(2.80, 1.65, 1.15), lowSunT * 0.72)
            : mix(vec3(3.25, 3.10, 2.88), vec3(3.15, 1.55, 0.62), lowSunT * 0.78);

        vec3 skyAmb, gndAmb;
        if (surfType == 4) {
            skyAmb = mix(vec3(0.24, 0.115, 0.055), vec3(0.18, 0.15, 0.20), sunsetT * 0.45) * daySun;
            gndAmb = vec3(0.11, 0.048, 0.024) * daySun;
        } else if (surfType == 2) {
            skyAmb = vec3(0.32, 0.21, 0.08) * daySun;
            gndAmb = vec3(0.14, 0.09, 0.04) * daySun;
        } else {
            vec3 skyDayT = mix(vec3(0.18, 0.36, 0.68), vec3(0.36, 0.24, 0.46), sunsetT * 0.62);
            vec3 gndDayT = mix(vec3(0.11, 0.13, 0.09), vec3(0.18, 0.11, 0.07), sunsetT * 0.55);
            skyAmb = mix(vec3(0.005, 0.008, 0.014), skyDayT * daySun, atmoF);
            gndAmb = mix(vec3(0.010, 0.012, 0.015), gndDayT * daySun, atmoF);
        }
        vec3 hemiAmb = mix(gndAmb, skyAmb, dot(N, U) * 0.5 + 0.5);
        /* Live Drifting Procedural Cumulus Cloud Shadows across Earth Mountains, Plains & Ocean! */
        float cloudTerShadow = 1.0;
        if (surfType == 3 && atmoF > 0.08 && sunElTer > 0.02) {
            /* Project surface point along sun ray to 6.8 km cloud deck + steady easterly wind drift */
            vec2 sunProjXZ = L.xz * (6800.0 / max(sunElTer, 0.22));
            vec2 clWorldM  = fragTangent.xy + sunProjXZ - vec2(pc.fxParams.x * 18.0, pc.fxParams.x * 6.5);
            vec2 clUV1 = clWorldM * 0.000042;
            vec2 clUV2 = (ROT_37 * clWorldM) * 0.000115 + vec2(0.31, 0.17);
            float cm1 = texture(uTerrainMacro, clUV1).r;
            float cm2 = texture(uTerrainMacro, clUV2).r;
            float cPatch = smoothstep(0.46, 0.74, cm1 * 0.66 + cm2 * 0.34);
            cloudTerShadow = 1.0 - cPatch * 0.46 * atmoF * smoothstep(0.02, 0.18, sunElTer);
        }
        float totalShadow = smoothstep(-0.04, 0.06, rawNdl) * mix(0.22, 1.0, sunVis * microShadow) * craftShadow * cloudTerShadow;
        col = baseCol * ((sunExtCol * uShadow.eclipseLight.rgb) * (ndl * totalShadow * INV_PI) * microAO + hemiAmb * microAO) + emissive;
    }

    if (isOceanWater) {
        /* Physical Water Fresnel (F0 = 0.02) + Scatterer Sky/Sunset Reflection + Teal Wave SSS + HDR Sun Glitter! */
        float ndvW = max(dot(N, V), 0.015);
        float f1w  = 1.0 - ndvW;
        float f5w  = (f1w * f1w) * (f1w * f1w) * f1w;
        float waterFres = clamp(0.02 + 0.98 * f5w, 0.02, 0.96) * (1.0 - waterFoam * 0.85);

        float sunElW  = dot(U, L);
        float sunsetW = exp(-pow((sunElW - 0.03) * 8.0, 2.0));
        vec3 reflDir  = reflect(-V, N);
        float rUpW    = clamp(dot(reflDir, U), 0.0, 1.0);
        float rSunW   = max(dot(reflDir, L), 0.0);

        vec3 skyZen = mix(vec3(0.06, 0.22, 0.58), vec3(0.18, 0.14, 0.34), sunsetW * 0.72);
        vec3 skyHor = mix(vec3(0.32, 0.58, 0.94), vec3(1.18, 0.42, 0.14), sunsetW * 0.85);
        vec3 skyReflDay = mix(skyHor, skyZen, pow(rUpW, 0.55)) + vec3(1.20, 0.52, 0.18) * (pow(rSunW, 6.0) * (0.18 + 0.65 * sunsetW));
        vec3 skyRefl = mix(vec3(0.006, 0.012, 0.026), skyReflDay * uShadow.eclipseLight.rgb, daySun);

        /* Subsurface cyan-emerald scattering glowing through sunlit wave crests */
        float sssW = pow(max(dot(-V, L), 0.0), 4.0) * waterCrest * (1.0 - waterFoam) * daySun * sunVis;
        col += vec3(0.025, 0.32, 0.34) * sssW * 0.85;

        /* Blend physical sky reflection over refracted water body */
        col = mix(col, skyRefl, waterFres * 0.88);

        /* Dual-lobe sparkling HDR Sun-Glint path across ocean waves (catches Stage 1 HDR Dual-Kawase Bloom!) */
        if (ndl > 0.0 && rawNdl > -0.02) {
            vec3 H = normalize(L + V);
            float nh = max(dot(N, H), 0.0);
            float nh2 = nh * nh;
            float nh4 = nh2 * nh2;
            float nh8 = nh4 * nh4;
            float nh16 = nh8 * nh8;
            float nh64 = (nh16 * nh16) * (nh16 * nh16);
            float tightSparkle = nh64 * nh64 * nh16; /* ~nh^144 razor-sharp sun sparkles! */
            float broadPath    = nh16 * nh8;         /* Broad warm sun glitter lane */
            vec3 glintCol = mix(vec3(1.15, 1.08, 0.98), vec3(1.65, 0.78, 0.32), sunsetW * 0.85) * uShadow.eclipseLight.rgb;
            float glintVis = sunVis * craftShadow * smoothstep(-0.02, 0.08, rawNdl) * (1.0 - waterFoam * 0.85);
            col += glintCol * (tightSparkle * 4.20 + broadPath * 0.42) * (0.18 + 0.82 * waterFres) * glintVis;
        }
    } else if (specAmt > 0.01 && ndl > 0.0) {
        vec3 H = normalize(L + V);
        float nh = max(dot(N, H), 0.0);
        float nh2 = nh * nh;
        float nh4 = nh2 * nh2;
        float nh8 = nh4 * nh4;
        float nh16 = nh8 * nh8;
        float sp = (specSharp > 1.5) ? (nh16 * nh16) : nh16;
        float f1 = 1.0 - max(dot(N, V), 0.0);
        float f2 = f1 * f1;
        col += vec3(1.0, 0.96, 0.90) * (sp * specAmt * (0.35 + 0.65 * f2 * f2) * ndl * sunVis * craftShadow);
    }

    /* Dynamic Engine Fire Point-Light directly illuminating craters, lunar dust & Mars rocks underneath! */
    float plInt = uShadow.plumeLightPad.w;
    if (plInt > 0.02) {
        vec3 toPl = uShadow.plumeLightTer.xyz - fragLocalPos;
        float plRad = max(uShadow.plumeLightTer.w, 22.0);
        float d2 = dot(toPl, toPl);
        if (d2 < plRad * plRad * 2.5) {
            float d = sqrt(max(d2, 0.4));
            vec3 Lp = toPl / d;
            float att = clamp(1.0 - d / (plRad * 1.55), 0.0, 1.0);
            att = (att * att) / (1.0 + d2 * 0.0055);
            float ndp = clamp((dot(N, Lp) + 0.25) / 1.25, 0.0, 1.0);
            col += baseCol * uShadow.plumeColor.rgb * (plInt * att * ndp * 1.45) * microAO;
        }
    }

    /* Scatterer-Class Physical Directional Aerial Perspective (Rayleigh + Mie + Sunset Horizon Haze!) */
    if (atmoF > 0.01) {
        float sunElF = dot(U, L);
        float sunsetF = exp(-pow((sunElF - 0.03) * 8.0, 2.0));
        float viewSun = max(dot(-V, L), 0.0);
        float mieFwd  = pow(viewSun, 5.0);
        float fogK = (surfType == 4) ? 0.000016 : ((surfType == 2) ? 0.000055 : 0.000019);
        /* Higher mountain peaks experience thinner air -> realistic crisp Alpine distance clarity! */
        float altThin = exp(-max(elevM, 0.0) * 0.00018);
        float optDepth = camDist * fogK * atmoF * altThin;

        vec3 extBeta = (surfType == 4) ? vec3(0.55, 0.95, 1.35)
                     : ((surfType == 2) ? vec3(0.65, 0.90, 1.45) : vec3(0.45, 0.78, 1.25));
        vec3 transmittance = exp(-extBeta * optDepth);
        float inScatAmt = clamp(1.0 - exp(-optDepth * 1.12), 0.0, (surfType == 4) ? 0.68 : 0.88);

        vec3 dayHaze, mieCol;
        if (surfType == 4) {
            dayHaze = vec3(0.64, 0.32, 0.16);
            mieCol  = mix(vec3(0.95, 0.58, 0.30), vec3(0.48, 0.68, 0.96), sunsetF * 0.75);
        } else if (surfType == 2) {
            dayHaze = vec3(0.72, 0.48, 0.18);
            mieCol  = vec3(1.00, 0.78, 0.36);
        } else {
            dayHaze = mix(vec3(0.32, 0.56, 0.92), vec3(0.52, 0.30, 0.42), sunsetF * 0.65);
            mieCol  = mix(vec3(0.92, 0.94, 1.00), vec3(1.45, 0.52, 0.14), sunsetF);
        }
        vec3 fogNight = (surfType == 4) ? vec3(0.012, 0.007, 0.006) : vec3(0.010, 0.018, 0.036);
        vec3 inScat = mix(fogNight, (dayHaze + mieCol * (mieFwd * (0.48 + 0.75 * sunsetF))) * uShadow.eclipseLight.rgb, daySun);
        col = col * mix(vec3(1.0), transmittance, 0.65) + inScat * inScatAmt;
    }

    outColor = vec4(clamp(col, 0.0, 24.0), outAlpha);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/plume.vert" [=[
#version 450

layout(push_constant) uniform PlumePC {
    mat4 mvp;
    vec4 camPos;      /* xyz = cam pos (local), w = fuelType (0..5) or atmoChem (0..3) */
    vec4 plumeParams; /* x = time, y = throttle/intensity, z = pAtm [0..1], w = vacFlare/machNorm */
    vec4 extra;       /* x = mode (0=Plume, 1=ReentryShock, 2=VaporCone), y = expRate, z = mach, w = gain */
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec3 inColor;

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec3 fragLocalPos;
layout(location = 2) out vec3 fragData;

void main() {
    float axial = clamp(inColor.x, 0.0, 1.0);
    float layer = inColor.y;
    float mode  = pc.extra.x;
    float t     = pc.plumeParams.x;
    vec3 pos    = inPos;
    vec3 nrm    = inNormal;

    if (mode < 0.5) {
        /* MODE 0: Waterfall-Class Dynamic Rocket Plume Deformation
         * Throat (axial = 0) stays 100% locked to nozzle rim; downstream flares into wide vacuum bell! */
        float pAtm = clamp(pc.plumeParams.z, 0.0, 1.0);
        float vac  = 1.0 - pAtm;
        float fuel = pc.camPos.w;
        bool isIon = (fuel > 3.5 && fuel < 4.5);

        /* Prandtl-Meyer vacuum radial expansion (zero expansion at throat, dramatic bloom downstream!) */
        float expAmt = isIon ? (0.14 * axial)
                             : (pow(vac, 1.55) * pow(axial, 0.72) * pc.extra.y * (0.42 + 1.28 * layer));

        /* Standing supersonic Mach cell radial pinch-bulge near sea level */
        float mFreq = mix(18.0, 42.0, pAtm);
        float machWave = isIon ? 0.0
                               : (sin(axial * mFreq - 0.5) * 0.095 * pAtm * (1.0 - axial * 0.72) * (1.0 - layer * 0.55));

        /* High-frequency supersonic shear-layer flutter along outer skirt */
        float ang = atan(inPos.x, inPos.z);
        float shear = sin(ang * 3.0 + axial * 11.0 - t * 34.0) * 0.032 * axial * (0.35 + 0.65 * layer);

        float radMul = max(1.0 + expAmt + machWave + shear, 0.35);
        pos.x *= radMul;
        pos.z *= radMul;
        /* Slightly stretch vacuum plume axial length for majestic upper-stage jellyfish plumes */
        pos.y *= (1.0 + vac * 0.28 * (isIon ? 0.2 : 1.0));
    } else if (mode < 1.5) {
        /* MODE 1: Hypersonic 3D Reentry Plasma Bow-Shock & Mach-Cone Tightening */
        float machN = clamp(pc.plumeParams.w, 0.0, 1.0);
        float ang   = atan(inPos.x, inPos.z);
        /* Higher Mach tightens wake cone angle around the craft while keeping stagnation cap broad */
        float coneTight = mix(1.12, 0.74, machN * smoothstep(0.12, 0.95, axial));
        float buff = (sin(ang * 4.0 + axial * 9.0 - t * 28.0) * 0.045 +
                      cos(ang * 7.0 - axial * 15.0 + t * 42.0) * 0.025) * smoothstep(0.05, 0.85, axial);
        pos.x *= (coneTight + buff);
        pos.z *= (coneTight + buff);
    } else {
        /* MODE 2: Transonic Mach 1.0 Prandtl-Glauert Vapor Condensation Cone */
        float flare = 1.0 + 1.35 * smoothstep(0.08, 0.92, axial);
        float ang   = atan(inPos.x, inPos.z);
        float puff  = 0.05 * sin(ang * 6.0 - t * 22.0 + axial * 12.0);
        pos.x *= (flare + puff);
        pos.z *= (flare + puff);
    }

    gl_Position  = pc.mvp * vec4(pos, 1.0);
    fragNormal   = nrm;
    fragLocalPos = pos;
    fragData     = inColor;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/plume.frag" [=[
#version 450

layout(push_constant) uniform PlumePC {
    mat4 mvp;
    vec4 camPos;      /* xyz = cam pos (local), w = fuelType (0..5) or atmoChem (0..3) */
    vec4 plumeParams; /* x = time, y = throttle/intensity, z = pAtm [0..1], w = vacFlare/machNorm */
    vec4 extra;       /* x = mode (0=Plume, 1=ReentryShock, 2=VaporCone), y = expRate, z = mach, w = gain */
} pc;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec3 fragLocalPos;
layout(location = 2) in vec3 fragData;

layout(location = 0) out vec4 outColor;

float hash21(vec2 p) {
    p = fract(p * vec2(127.1, 311.7));
    p += dot(p, p + 34.53);
    return fract(p.x * p.y);
}

float noise2(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

void main() {
    float axial = clamp(fragData.x, 0.0, 1.0);
    float layer = fragData.y;
    float mode  = pc.extra.x;
    float t     = pc.plumeParams.x;

    vec3 N = normalize(fragNormal);
    vec3 V = normalize(pc.camPos.xyz - fragLocalPos);
    float ndv = abs(dot(N, V));
    float ang = atan(fragLocalPos.x, fragLocalPos.z);

    /* ========================================================================
     * MODE 2: TRANSONIC MACH 1.0 PRANDTL-GLAUERT VAPOR CONDENSATION CONE
     * ======================================================================== */
    if (mode > 1.5) {
        float vaporAmt = clamp(pc.plumeParams.y, 0.0, 1.0);
        if (vaporAmt <= 0.005) discard;
        float n1 = noise2(vec2(ang * 3.5, axial * 7.5 - t * 18.0));
        float n2 = noise2(vec2(ang * 7.0 + 2.1, axial * 15.0 - t * 30.0));
        float cloud = 0.55 * n1 + 0.45 * n2;
        /* Crisp leading condensation shock lip at axial ~ 0.14..0.58 */
        float ring = smoothstep(0.04, 0.16, axial) * pow(1.0 - smoothstep(0.24, 0.88, axial), 1.45);
        float edge = pow(ndv, mix(0.65, 1.45, layer));
        float alpha = ring * edge * (0.48 + 0.82 * cloud) * vaporAmt * mix(0.75, 0.35, layer);
        vec3 vCol = mix(vec3(0.86, 0.93, 1.00), vec3(1.15, 1.18, 1.22), smoothstep(0.35, 0.85, cloud));
        outColor = vec4(vCol * alpha * pc.extra.w, 1.0);
        return;
    }

    /* ========================================================================
     * MODE 1: 3D VOLUMETRIC HYPERSONIC REENTRY PLASMA BOW-SHOCK & WAKE COCOON
     * ======================================================================== */
    if (mode > 0.5) {
        float heat = clamp(pc.plumeParams.y, 0.0, 1.0);
        if (heat <= 0.005) discard;

        /* Hypersonic streaming plasma filaments racing aft at Mach 10-25 */
        float s1 = noise2(vec2(ang * 3.2,       axial * 4.8  - t * 24.0));
        float s2 = noise2(vec2(ang * 7.5 + 1.9, axial * 11.5 - t * 44.0));
        float s3 = noise2(vec2(ang * 14.0 - 0.7, axial * 22.0 - t * 62.0));
        float plasmaF = s1 * 0.50 + s2 * 0.34 + s3 * 0.16;

        /* Blinding stagnation bow-shock cap at nose/heatshield (axial 0..0.24) + ionized trailing wake */
        float stagCap = exp(-axial * 5.8) * (1.0 - layer * 0.35);
        float bowRim  = exp(-pow((axial - 0.14) * 7.5, 2.0)) * (0.75 + 0.50 * s2);
        float wakeLen = smoothstep(0.0, 0.10, axial) * pow(1.0 - axial, mix(1.05, 1.85, layer));
        float streaks = pow(clamp(s1 * 0.65 + s2 * 0.55, 0.0, 1.0), 1.65) * smoothstep(0.08, 0.35, axial);

        /* Soft volumetric Fresnel silhouette: bright glowing bow shock limb + soft transparent core */
        float limbWrap = mix(pow(ndv, 0.85), 0.35 + 0.65 * pow(1.0 - ndv, 1.45), smoothstep(0.05, 0.30, axial) * (1.0 - layer * 0.4));
        float shape = (stagCap * 1.45 + bowRim * 0.95 + wakeLen * (0.35 + 0.95 * streaks)) * limbWrap * (0.68 + 0.55 * plasmaF);

        /* Planet-accurate atmospheric reentry ionization chemistry! */
        int chem = int(floor(pc.camPos.w + 0.5));
        vec3 cStag, cMid, cIon;
        if (chem == 1) {
            /* Mars CO2: white-amber bow shock -> crimson-orange -> electric cyan-turquoise CO2 plasma! */
            cStag = vec3(4.20, 3.30, 2.40);
            cMid  = vec3(3.10, 0.95, 0.24);
            cIon  = vec3(0.45, 1.85, 2.65);
        } else if (chem == 2) {
            /* Venus dense CO2/SO2: blazing gold-amber -> deep volcanic scarlet cocoon */
            cStag = vec3(4.50, 3.10, 1.65);
            cMid  = vec3(3.40, 0.88, 0.14);
            cIon  = vec3(2.20, 0.22, 0.32);
        } else if (chem == 3) {
            /* Jupiter/Saturn H2/He: blinding blue-white hydrogen shock -> electric sapphire-violet wake! */
            cStag = vec3(3.80, 4.10, 4.80);
            cMid  = vec3(1.10, 1.85, 3.80);
            cIon  = vec3(1.65, 0.42, 3.20);
        } else {
            /* Earth N2/O2 (Apollo 13 / Starship): blinding white-gold -> solar orange -> electric magenta-violet ionized air! */
            cStag = vec3(4.60, 3.85, 2.65);
            cMid  = vec3(3.50, 1.05, 0.18);
            cIon  = vec3(2.35, 0.34, 1.75);
        }

        vec3 col = mix(cStag, cMid, smoothstep(0.06, 0.34, axial + layer * 0.22));
        col = mix(col, cIon, smoothstep(0.32, 0.88, axial + layer * 0.18) * (0.65 + 0.35 * s3));

        float inten = shape * (heat * heat * 0.95 + heat * 0.45) * mix(1.05, 0.42, layer) * pc.extra.w;
        outColor = vec4(clamp(col * inten, 0.0, 22.0), 1.0);
        return;
    }

    /* ========================================================================
     * MODE 0: WATERFALL-CLASS VOLUMETRIC ROCKET EXHAUST PLUME (6 PROPELLANTS)
     * ======================================================================== */
    float thr  = pc.plumeParams.y;
    float pAtm = clamp(pc.plumeParams.z, 0.0, 1.0);
    int fuel   = int(floor(pc.camPos.w + 0.5));
    bool isMethalox = (fuel == 1);
    bool isHydrolox = (fuel == 2);
    bool isSRB      = (fuel == 3);
    bool isIon      = (fuel == 4);
    bool isNerva    = (fuel == 5);

    /* Soft Waterfall Fresnel silhouette: silky transparent edges, intense dense axis */
    float edge = pow(ndv, mix(0.88, 2.25, layer));

    /* Multi-octave supersonic shear-layer turbulence racing out of the nozzle */
    float spd1 = isIon ? 14.0 : 28.0;
    float spd2 = isIon ? 24.0 : 48.0;
    float n1 = noise2(vec2(ang * 2.5,       axial * 5.8  - t * spd1));
    float n2 = noise2(vec2(ang * 5.5 + 1.7, axial * 13.5 - t * spd2));
    float turb = n1 * 0.62 + n2 * 0.38;

    /* Razor-crisp Two-Stage Standing Mach Shock Diamonds (Oblique Shock Cones + Blinding Mach Disc Nodes!) */
    float mFreq = mix(18.0, 42.0, pAtm);
    float phaseA = axial * mFreq - 0.5;
    float machDisc  = pow(max(sin(phaseA), 0.0), 10.0);
    float shockCone = pow(max(sin(phaseA + 0.55), 0.0), 3.5) * 0.35;
    float machVis   = isIon ? 0.0 : (pAtm * smoothstep(0.88, 0.05, axial) * (1.0 - layer * 0.78));
    float diamonds  = (machDisc + shockCone) * machVis;

    /* Incandescent throat glow right at the nozzle lip + vacuum luminous boundary ring */
    float throatGlow = exp(-axial * 11.0) * (1.0 - layer * 0.45);
    float vacRimGlow = (1.0 - pAtm) * pow(1.0 - ndv, 2.2) * smoothstep(0.05, 0.38, axial) * pow(1.0 - axial, 1.2) * layer * 0.55;

    float headFade = 0.68 + 0.32 * smoothstep(0.0, 0.012, axial);
    float tailFade = pow(1.0 - axial, mix(1.08, 2.35, layer));
    float shape    = headFade * tailFade * edge * (isIon ? (0.85 + 0.25 * turb) : (0.64 + 0.58 * turb));

    /* Authentic HDR Propellant Emission Spectra (Feeds Stage 1 HDR Bloom + AgX Filmic!) */
    vec3 slCore, slMid, slOuter, slDiam;
    vec3 vacCore, vacMid, vacOuter;

    if (isIon) {
        /* Xenon Hall Thruster: razor-collimated electric cyan-azure plasma beam */
        slCore = vacCore  = vec3(1.65, 3.10, 4.80);
        slMid  = vacMid   = vec3(0.28, 1.45, 3.90);
        slOuter = vacOuter = vec3(0.12, 0.52, 2.15);
        slDiam = vec3(0.0);
    } else if (isNerva) {
        /* NERVA Nuclear Thermal LH2: searing Cherenkov-tinted white-cyan hydrogen jet */
        slCore   = vec3(3.80, 4.10, 4.60);
        slMid    = vec3(1.15, 2.35, 3.85);
        slOuter  = vec3(0.45, 0.95, 2.30);
        slDiam   = vec3(2.80, 3.60, 4.80);
        vacCore  = vec3(2.40, 3.10, 4.40);
        vacMid   = vec3(0.62, 1.40, 3.40);
        vacOuter = vec3(0.32, 0.45, 1.85);
    } else if (isMethalox) {
        /* SpaceX Starship Raptor CH4/LOX: electric violet-cyan shock core + lavender-white Mach diamonds! */
        slCore   = vec3(3.40, 3.30, 4.40);
        slMid    = vec3(2.15, 1.25, 2.95);
        slOuter  = vec3(1.95, 0.58, 0.28);
        slDiam   = vec3(2.85, 2.55, 4.90);
        vacCore  = vec3(2.15, 2.45, 3.95);
        vacMid   = vec3(0.85, 0.72, 3.10);
        vacOuter = vec3(0.58, 0.22, 1.75);
    } else if (isHydrolox) {
        /* Hydrolox LH2/LOX (J-2 / RS-25): crystal translucent blue-white core + sapphire Mach diamonds */
        slCore   = vec3(2.80, 3.25, 4.20);
        slMid    = vec3(1.15, 1.75, 3.30);
        slOuter  = vec3(1.55, 0.68, 0.32);
        slDiam   = vec3(2.40, 2.95, 4.60);
        vacCore  = vec3(1.75, 2.25, 3.55);
        vacMid   = vec3(0.48, 0.92, 2.65);
        vacOuter = vec3(0.35, 0.24, 1.45);
    } else if (isSRB) {
        /* Solid Rocket Booster: blinding aluminum-oxide incandescent white-yellow + roaring amber column */
        slCore   = vec3(4.20, 3.65, 2.75);
        slMid    = vec3(3.40, 1.72, 0.40);
        slOuter  = vec3(2.15, 0.58, 0.08);
        slDiam   = vec3(3.50, 2.65, 1.35);
        vacCore  = vec3(3.60, 3.10, 2.25);
        vacMid   = vec3(2.60, 1.28, 0.30);
        vacOuter = vec3(1.45, 0.36, 0.06);
    } else {
        /* RP-1 / LOX (Saturn V F-1, Falcon 9 Merlin, Soyuz RD-107): golden-white core + vivid Mach diamonds! */
        slCore   = vec3(3.65, 3.05, 2.25);
        slMid    = vec3(2.95, 1.12, 0.20);
        slOuter  = vec3(1.85, 0.32, 0.04);
        slDiam   = vec3(3.60, 2.55, 1.45);
        vacCore  = vec3(1.95, 2.25, 3.30);
        vacMid   = vec3(0.62, 0.85, 2.55);
        vacOuter = vec3(0.48, 0.22, 1.40);
    }

    float specMix = isSRB ? max(pAtm, 0.82) : (isIon ? 0.0 : pAtm);
    vec3 cCore  = mix(vacCore,  slCore,  specMix);
    vec3 cMid   = mix(vacMid,   slMid,   specMix);
    vec3 cOuter = mix(vacOuter, slOuter, specMix);

    float coreT = smoothstep(0.0, 0.45, layer + axial * 0.40);
    float outT  = smoothstep(0.36, 0.94, layer + axial * 0.44);
    vec3 col = mix(cCore, cMid, coreT);
    col = mix(col, cOuter, outT);

    float dBoost = isSRB ? 0.70 : (isMethalox ? 2.85 : (isHydrolox ? 2.40 : 2.55));
    col += slDiam * (diamonds * dBoost) + cCore * (throatGlow * 1.10) + vacMid * vacRimGlow;

    float layerW = mix(1.18, 0.30, layer);
    float envGain = isIon ? 0.92 : mix(0.66, 1.15, specMix);
    float intensity = shape * (0.36 + 0.98 * thr) * layerW * envGain * pc.extra.w;
    outColor = vec4(clamp(col * intensity, 0.0, 24.0), 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/unlit.vert" [=[
#version 450

layout(push_constant) uniform UnlitPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 tint;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec3 inColor;

layout(location = 0) out vec3 fragColor;
layout(location = 1) out vec3 fragLocalPos;
layout(location = 2) out vec3 fragNormal;

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragColor = inColor;
    fragLocalPos = inPos;
    fragNormal = inNormal;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/unlit.frag" [=[
#version 450

layout(push_constant) uniform UnlitPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 tint;
} pc;

layout(location = 0) in vec3 fragColor;
layout(location = 1) in vec3 fragLocalPos;
layout(location = 2) in vec3 fragNormal;

layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    /* Mode A: Volumetric 3D-lit billowing smoke / steam / lunar & Martian dust (tint.a ~ -1.0) */
    if (pc.tint.a < -0.5 && pc.tint.a > -1.5) {
        vec2 uv = fragNormal.xy;
        float r2 = dot(uv, uv);
        if (r2 >= 1.0) discard;

        /* Organic billowing cloud silhouette (ZERO polygon edges, ZERO loops -> 60 FPS V3D!) */
        float ang = atan(uv.y, uv.x);
        float w1 = sin(ang * 3.0 + uv.x * 2.4) * cos(ang * 2.0 - uv.y * 2.8);
        float w2 = sin(uv.x * 5.2 - uv.y * 4.7) * 0.5 + 0.5;
        float rEff = sqrt(r2) - w1 * 0.12 - (w2 - 0.5) * 0.08;
        float puff = smoothstep(0.96, 0.22, rEff);
        float alpha = puff * clamp(fragNormal.z, 0.0, 1.0);
        if (alpha < 0.01) discard;

        /* True 3D spherical hemisphere cloud lighting facing the Sun */
        float nz = sqrt(max(1.0 - r2, 0.06));
        vec3 Np = normalize(vec3(uv.x + w1 * 0.22, uv.y - w1 * 0.18, nz));
        vec3 Lv = normalize(pc.lightDir.xyz + vec3(0.0, 0.0, 0.001));
        float wrapLit = clamp(dot(Np, Lv) * 0.52 + 0.62, 0.22, 1.18);
        /* Soft self-shadowed cloud core + bright sunlit billowing edge */
        float densityShade = mix(0.84, 1.08, w2);

        vec3 baseLin = pow(clamp(fragColor, 0.0, 1.0), vec3(2.2));
        vec3 litCol = clamp(baseLin * wrapLit * densityShade * 1.15, 0.0, 16.0);
        outColor = vec4(litCol, alpha);
        return;
    }

    /* Mode B: Incandescent fireball, spark, reentry plasma & cold-gas RCS glow (tint.a < -1.5) */
    if (pc.tint.a <= -1.5) {
        vec2 uv = fragNormal.xy;
        float r2 = dot(uv, uv);
        if (r2 >= 1.0) discard;
        float core = exp(-r2 * 3.6) * (1.0 - r2);
        vec3 col = pow(clamp(fragColor, 0.0, 1.0), vec3(2.2)) * (core * 1.55);
        outColor = vec4(col, 1.0);
        return;
    }

    /* Standard Unlit Solid / Lines / Cassini-Probe Saturn Rings / Orion IVA Emissives */
    vec3 col = pow(clamp(fragColor, 0.0, 1.0), vec3(2.2)) * pc.tint.rgb;
    if (pc.lightDir.w > 0.5) {
        /* Procedural High-Frequency Concentric Saturn Ring Structure (C-Ring, B-Ring, Cassini, A-Ring, Encke Gap!) */
        float rRing = length(fragLocalPos.xz);
        float uR = clamp((rRing - 1.24) / (2.34 - 1.24), 0.0, 1.0);
        /* Razor-sharp Encke Gap inside outer A-ring */
        if (abs(uR - 0.875) < 0.008) discard;

        float r1 = sin(uR * 175.0) * 0.5 + 0.5;
        float r2 = cos(uR * 430.0 + 1.1) * 0.5 + 0.5;
        float r3 = sin(uR * 64.0  - 0.7) * 0.5 + 0.5;
        float ringletMod = 0.68 + 0.24 * r1 + 0.14 * r2 + 0.12 * r3;

        /* Authentic C-ring dusty slate-taupe -> bright icy cream B-ring -> cool pale ivory A-ring */
        vec3 cTint = vec3(0.76, 0.72, 0.68);
        vec3 bTint = vec3(1.14, 1.04, 0.86);
        vec3 aTint = vec3(0.96, 0.94, 0.90);
        vec3 bandTint = (uR < 0.22) ? cTint : ((uR < 0.60) ? bTint : aTint);
        col *= bandTint * ringletMod;

        vec3 L = normalize(pc.lightDir.xyz);
        float proj = dot(fragLocalPos, L);
        float shadow = 1.0;
        if (proj < 0.0) {
            float perp = length(fragLocalPos - L * proj);
            shadow = smoothstep(0.988, 1.016, perp);
        }
        col *= (0.03 + 1.32 * shadow);
        col = clamp(col, 0.0, 18.0);
    }
    outColor = vec4(col, 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/hud.vert" [=[
#version 450

layout(location = 0) in vec2 inPos;
layout(location = 1) in vec4 inColor;

layout(location = 0) out vec4 fragColor;

void main() {
    gl_Position = vec4(inPos, 0.0, 1.0);
    fragColor = inColor;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/hud.frag" [=[
#version 450

layout(location = 0) in vec4 fragColor;
layout(location = 0) out vec4 outColor;

void main() {
    outColor = vec4(pow(clamp(fragColor.rgb, 0.0, 1.0), vec3(2.2)), fragColor.a);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/hud_gpu.vert" [=[
#version 450

layout(push_constant) uniform HudGpuPC {
    vec2 screenSize;
    float sdfSoftness;
    float shadowAlpha;
    vec4 pad;
} pc;

layout(location = 0) in vec2 inPos;
layout(location = 1) in vec2 inUV;
layout(location = 2) in vec4 inColor;

layout(location = 0) out vec2 fragUV;
layout(location = 1) out vec4 fragColor;

void main() {
    vec2 ndc = (inPos / max(pc.screenSize, vec2(1.0))) * 2.0 - 1.0;
    gl_Position = vec4(ndc, 0.0, 1.0);
    fragUV = inUV;
    fragColor = inColor;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/hud_gpu.frag" [=[
#version 450

layout(push_constant) uniform HudGpuPC {
    vec2 screenSize;
    float sdfSoftness;
    float shadowAlpha;
    vec4 pad;
} pc;

layout(set = 0, binding = 0) uniform sampler2D uFontAtlas;

layout(location = 0) in vec2 fragUV;
layout(location = 1) in vec4 fragColor;

layout(location = 0) out vec4 outColor;

void main() {
    vec3 linCol = pow(clamp(fragColor.rgb, 0.0, 1.0), vec3(2.2));
    if (fragUV.x < 0.0) {
        outColor = vec4(linCol, fragColor.a);
        return;
    }

    float dist = texture(uFontAtlas, fragUV).r;
    float w = max(fwidth(dist) * 0.85, pc.sdfSoftness);
    float glyphA = smoothstep(0.50 - w, 0.50 + w, dist);
    float haloA  = smoothstep(0.28 - w, 0.48 + w, dist) * pc.shadowAlpha;

    float finalA = max(glyphA, haloA) * fragColor.a;
    if (finalA < 0.01) {
        discard;
    }
    vec3 rgb = mix(vec3(0.008, 0.012, 0.020), linCol, glyphA / max(max(glyphA, haloA), 1e-4));
    outColor = vec4(rgb, finalA);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/navball.vert" [=[
#version 450

layout(push_constant) uniform NavBallPC {
    mat4 rotMat;
    vec4 ndcRect;      /* xy = center NDC, zw = radius NDC (rx, ry) */
    vec4 shadeParams;  /* xyz = key light dir, w = rim highlight */
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUV;

layout(location = 0) out vec3 fragViewPos;
layout(location = 1) out vec3 fragViewNormal;
layout(location = 2) out vec2 fragUV;

void main() {
    vec3 rp = (pc.rotMat * vec4(inPos, 0.0)).xyz;
    vec3 rn = normalize((pc.rotMat * vec4(inNormal, 0.0)).xyz);
    /* Map front hemisphere rp.z in [0..1] to shallow Vulkan depth [0.05..0.5] */
    float zDepth = 0.50 - rp.z * 0.45;
    gl_Position = vec4(pc.ndcRect.xy + rp.xy * pc.ndcRect.zw, zDepth, 1.0);
    fragViewPos = rp;
    fragViewNormal = rn;
    fragUV = inUV;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/navball.frag" [=[
#version 450

layout(push_constant) uniform NavBallPC {
    mat4 rotMat;
    vec4 ndcRect;
    vec4 shadeParams;
} pc;

layout(set = 0, binding = 0) uniform sampler2D uNavBallTex;

layout(location = 0) in vec3 fragViewPos;
layout(location = 1) in vec3 fragViewNormal;
layout(location = 2) in vec2 fragUV;

layout(location = 0) out vec4 outColor;

void main() {
    /* Clip back hemisphere analytically for crisp 3D silhouette regardless of rotation */
    if (fragViewPos.z < 0.0) {
        discard;
    }

    vec3 N = normalize(fragViewNormal);
    vec3 V = vec3(0.0, 0.0, 1.0);
    vec3 L = normalize(pc.shadeParams.xyz);

    vec3 texCol = pow(clamp(texture(uNavBallTex, fragUV).rgb, 0.0, 1.0), vec3(2.2));
    float ndl = max(dot(N, L), 0.0);
    float ndv = max(N.z, 0.0);

    vec3 H = normalize(L + V);
    float spec = pow(max(dot(N, H), 0.0), 42.0) * 0.22 * pc.shadeParams.w;
    float edgeVig = smoothstep(0.0, 0.28, ndv);
    float rimGlow = pow(1.0 - ndv, 3.0) * 0.14 * pc.shadeParams.w;

    vec3 lit = texCol * (0.42 + 0.72 * ndl) * (0.55 + 0.45 * edgeVig) +
               vec3(0.82, 0.90, 1.00) * (spec + rimGlow);
    float alpha = smoothstep(0.0, 0.08, ndv);
    outColor = vec4(lit, alpha);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/bloom.vert" [=[
#version 450

layout(push_constant) uniform BloomPC {
    vec4 rect;           /* xy = center NDC, zw = half-size NDC */
    vec4 colorIntensity; /* rgb = linear glow color, w = intensity */
    vec4 params;         /* x = coreSharp, y = streak, z = ring/hexRing, w = time */
    vec4 extra;          /* x = mode (0=plume, 1=sunRays, 2=lensGhost), y = atmoHaze, z = edgeDiff, w = rotRad */
} pc;

layout(location = 0) out vec2 fragLocal;

void main() {
    vec2 corners[6] = vec2[6](
        vec2(-1.0, -1.0), vec2( 1.0, -1.0), vec2( 1.0,  1.0),
        vec2(-1.0, -1.0), vec2( 1.0,  1.0), vec2(-1.0,  1.0)
    );
    vec2 c = corners[gl_VertexIndex];
    fragLocal = c;
    gl_Position = vec4(pc.rect.xy + c * pc.rect.zw, 0.0, 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/bloom.frag" [=[
#version 450

layout(push_constant) uniform BloomPC {
    vec4 rect;
    vec4 colorIntensity;
    vec4 params;
    vec4 extra;
} pc;

layout(location = 0) in vec2 fragLocal;
layout(location = 0) out vec4 outColor;

void main() {
    float mode = pc.extra.x;

    /* MODE 2: Chromatic Hexagonal Optical Camera Lens Flare Ghosts */
    if (mode > 1.5) {
        float ca = cos(pc.extra.w), sa = sin(pc.extra.w);
        vec2 p = vec2(fragLocal.x * ca - fragLocal.y * sa,
                      fragLocal.x * sa + fragLocal.y * ca);
        vec2 ap = abs(p);
        float hexR = max(ap.x * 0.8660254 + ap.y * 0.5, ap.y);
        if (hexR >= 1.0) discard;

        float ringMix = clamp(pc.params.z, 0.0, 1.0);
        float fill = smoothstep(0.96, 0.35, hexR) * (1.0 - ringMix * 0.72);
        float rimR = exp(-pow((hexR - 0.84) * 16.0, 2.0));
        float rimG = exp(-pow((hexR - 0.80) * 16.0, 2.0));
        float rimB = exp(-pow((hexR - 0.76) * 16.0, 2.0));
        vec3 chromaRim = vec3(rimR, rimG, rimB) * (0.35 + 0.95 * ringMix);
        float edgeFade = smoothstep(1.0, 0.84, hexR);
        vec3 col = (pc.colorIntensity.rgb * fill + pc.colorIntensity.rgb * chromaRim) * edgeFade * pc.colorIntensity.w;
        outColor = vec4(col, 1.0);
        return;
    }

    /* MODE 1: Blinding Solar Corona + 6/12-Point Diffraction Spikes +
     *         Earth/Mars Atmospheric God-Rays + Anamorphic Cinema Streak */
    if (mode > 0.5) {
        vec2 uv = vec2(fragLocal.x * 1.42, fragLocal.y);
        float r = length(uv);
        float rBox = max(abs(fragLocal.x), abs(fragLocal.y));
        if (rBox >= 1.0) discard;

        float atmoHaze = clamp(pc.extra.y, 0.0, 1.0);
        float edgeDiff = clamp(pc.extra.z, 0.0, 1.0);
        float t        = pc.params.w;

        float edgeFade = smoothstep(1.0, 0.08, rBox) * smoothstep(1.42, 0.12, r);
        float core      = exp(-r * r * pc.params.x) * 2.15;
        float innerGlow = exp(-r * mix(7.2, 3.8, atmoHaze)) * mix(0.42, 0.68, atmoHaze);
        float outerVeil = exp(-r * mix(3.8, 1.95, atmoHaze)) * mix(0.11, 0.34, atmoHaze);

        float ang = atan(uv.y, uv.x) + pc.extra.w;
        float s6  = pow(abs(cos(ang * 3.0)), 44.0);
        float s12 = pow(abs(cos(ang * 6.0 + 0.5236)), 30.0);
        float spikeReach = exp(-r * mix(3.0, 2.1, edgeDiff));
        float spikes = (s6 * 0.95 + s12 * 0.42) * spikeReach * (0.55 + 1.05 * edgeDiff + 0.25 * atmoHaze);

        float shafts = pow(0.5 + 0.5 * sin(ang * 9.0 + t * 0.15) * cos(ang * 15.0 - t * 0.10), 3.0);
        float rayEnv = exp(-r * mix(3.4, 1.8, atmoHaze)) * smoothstep(0.03, 0.22, r);
        float godRays = shafts * rayEnv * (0.14 + 0.58 * atmoHaze + 0.35 * edgeDiff);

        float streak = exp(-abs(fragLocal.y) * 34.0) * exp(-abs(fragLocal.x) * 1.85) * pc.params.y * (0.85 + 0.65 * edgeDiff);
        vec3 streakCol = mix(vec3(0.62, 0.84, 1.00), vec3(1.00, 0.86, 0.58), atmoHaze);

        float cR = exp(-pow((r - 0.455) * 18.0, 2.0));
        float cG = exp(-pow((r - 0.430) * 18.0, 2.0));
        float cB = exp(-pow((r - 0.405) * 18.0, 2.0));
        vec3 rainbow = vec3(cR, cG, cB) * pc.params.z * (0.45 + 0.55 * atmoHaze);

        vec3 baseSun = pc.colorIntensity.rgb;
        vec3 whiteCore = vec3(1.0, 0.99, 0.96) * (core + spikes * 0.65);
        vec3 col = whiteCore
                 + baseSun * (innerGlow + outerVeil + spikes * 0.55 + godRays)
                 + streakCol * streak
                 + rainbow;
        outColor = vec4(col * edgeFade * pc.colorIntensity.w, 1.0);
        return;
    }

    /* MODE 0: Rocket Engine Plume & Explosion Fireball Optical Bloom */
    float r = length(fragLocal);
    if (r >= 1.0) discard;

    float edgeFade = smoothstep(1.0, 0.05, r);
    float core = exp(-r * r * pc.params.x);
    float halo = exp(-r * 3.4) * 0.42;
    float streak = exp(-abs(fragLocal.y) * 26.0) * exp(-abs(fragLocal.x) * 2.8) * pc.params.y;
    float ring = exp(-pow((r - 0.56) * 14.0, 2.0)) * pc.params.z;

    float glow = (core + halo + streak + ring) * edgeFade * pc.colorIntensity.w;
    outColor = vec4(pc.colorIntensity.rgb * glow, 1.0);
}
]=])


file(WRITE "${SHADER_SRC_DIR}/post.vert" [=[
#version 450

layout(location = 0) out vec2 fragUV;

void main() {
    vec2 pos = vec2((gl_VertexIndex == 1) ? 3.0 : -1.0,
                    (gl_VertexIndex == 2) ? 3.0 : -1.0);
    gl_Position = vec4(pos, 0.0, 1.0);
    fragUV = pos * 0.5 + 0.5;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/post_bloom.frag" [=[
#version 450

layout(set = 0, binding = 0) uniform sampler2D uSrc;

layout(push_constant) uniform PostBloomPC {
    vec4 params; /* xy = src texelSize, z = mode (0=Karis Extract, 1=Kawase Down, 2=Kawase Up), w = threshold/radius */
} pc;

layout(location = 0) in vec2 fragUV;
layout(location = 0) out vec4 outColor;

float luma(vec3 c) {
    return dot(c, vec3(0.2126, 0.7152, 0.0722));
}

vec3 softThreshold(vec3 c, float thresh, float knee) {
    float br = max(max(c.r, c.g), c.b);
    float rq = clamp(br - thresh + knee, 0.0, 2.0 * knee);
    rq = (rq * rq) / max(4.0 * knee, 1e-5);
    float w = max(rq, br - thresh) / max(br, 1e-4);
    return c * max(w, 0.0);
}

void main() {
    vec2 ts = pc.params.xy;
    float mode = pc.params.z;

    /* MODE 0: Karis-Weighted Bright Extract + 4-tap Box Downsample (anti-firefly!) */
    if (mode < 0.5) {
        vec2 o = ts * 1.5;
        vec3 s0 = clamp(texture(uSrc, fragUV + vec2(-o.x, -o.y)).rgb, 0.0, 24.0);
        vec3 s1 = clamp(texture(uSrc, fragUV + vec2( o.x, -o.y)).rgb, 0.0, 24.0);
        vec3 s2 = clamp(texture(uSrc, fragUV + vec2(-o.x,  o.y)).rgb, 0.0, 24.0);
        vec3 s3 = clamp(texture(uSrc, fragUV + vec2( o.x,  o.y)).rgb, 0.0, 24.0);
        vec3 sc = clamp(texture(uSrc, fragUV).rgb, 0.0, 24.0);

        float thresh = pc.params.w;
        float knee   = 0.55;
        s0 = softThreshold(s0, thresh, knee);
        s1 = softThreshold(s1, thresh, knee);
        s2 = softThreshold(s2, thresh, knee);
        s3 = softThreshold(s3, thresh, knee);
        sc = softThreshold(sc, thresh, knee);

        /* Karis average suppresses single-pixel star/specular flicker while keeping smooth flames bright */
        float w0 = 1.0 / (1.0 + luma(s0));
        float w1 = 1.0 / (1.0 + luma(s1));
        float w2 = 1.0 / (1.0 + luma(s2));
        float w3 = 1.0 / (1.0 + luma(s3));
        float wc = 2.0 / (1.0 + luma(sc));
        vec3 res = (s0 * w0 + s1 * w1 + s2 * w2 + s3 * w3 + sc * wc) / max(w0 + w1 + w2 + w3 + wc, 1e-4);
        outColor = vec4(res, 1.0);
        return;
    }

    /* MODE 1: Dual-Kawase 5-Tap Downsample (1/4 -> 1/8 res) */
    if (mode < 1.5) {
        vec2 o = ts * (1.25 * pc.params.w);
        vec3 sum = texture(uSrc, fragUV).rgb * 4.0;
        sum += texture(uSrc, fragUV + vec2(-o.x, -o.y)).rgb;
        sum += texture(uSrc, fragUV + vec2( o.x, -o.y)).rgb;
        sum += texture(uSrc, fragUV + vec2(-o.x,  o.y)).rgb;
        sum += texture(uSrc, fragUV + vec2( o.x,  o.y)).rgb;
        outColor = vec4(sum * 0.125, 1.0);
        return;
    }

    /* MODE 2: Dual-Kawase 8-Tap Smooth Tent Upsample (1/8 -> 1/4 res) */
    vec2 o = ts * (1.45 * pc.params.w);
    vec3 sum = vec3(0.0);
    sum += texture(uSrc, fragUV + vec2(-o.x * 2.0,  0.0)).rgb;
    sum += texture(uSrc, fragUV + vec2( o.x * 2.0,  0.0)).rgb;
    sum += texture(uSrc, fragUV + vec2( 0.0, -o.y * 2.0)).rgb;
    sum += texture(uSrc, fragUV + vec2( 0.0,  o.y * 2.0)).rgb;
    sum += texture(uSrc, fragUV + vec2(-o.x, -o.y)).rgb * 2.0;
    sum += texture(uSrc, fragUV + vec2( o.x, -o.y)).rgb * 2.0;
    sum += texture(uSrc, fragUV + vec2(-o.x,  o.y)).rgb * 2.0;
    sum += texture(uSrc, fragUV + vec2( o.x,  o.y)).rgb * 2.0;
    outColor = vec4(sum / 12.0, 1.0);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/post_composite.frag" [=[
#version 450

layout(set = 0, binding = 0) uniform sampler2D uSceneHDR;
layout(set = 0, binding = 1) uniform sampler2D uBloom;

layout(push_constant) uniform PostCompPC {
    vec4 params; /* x = exposure, y = bloomStrength, z = vignetteAmt, w = isSrgbSwapchain (>0.5=HW sRGB) */
    vec4 extra;  /* x = time, y = saturation, z = contrast, w = chromaAmt [0..1] */
} pc;

layout(location = 0) in vec2 fragUV;
layout(location = 0) out vec4 outColor;

/* Troy Sobotka / Blender 4 AgX Filmic Tonemapping:
 * Desaturates extreme fire/sun peaks gracefully toward warm white while preserving deep cosmic blues! */
vec3 agxDefaultContrastApprox(vec3 x) {
    vec3 x2 = x * x;
    vec3 x4 = x2 * x2;
    return + 15.5     * x4 * x2
           - 40.14    * x4 * x
           + 31.96    * x4
           - 6.868    * x2 * x
           + 0.4298   * x2
           + 0.1191   * x
           - 0.00232;
}

vec3 agxToneMap(vec3 val) {
    const mat3 agxMat = mat3(
        0.842479062253094,  0.0423282422610123, 0.0423756549057051,
        0.0784335999999992, 0.878468636469772,  0.0784336,
        0.0792237451477643, 0.0791661274605434, 0.879142973793104
    );
    const mat3 agxMatInv = mat3(
         1.19687900512017,   -0.0528968517574562, -0.0529716355144438,
        -0.0980208811401368,  1.15190312990417,   -0.0980434501171241,
        -0.0990297440797205, -0.0989611768448433,  1.15107367264116
    );
    const float minEv = -12.47393;
    const float maxEv =   4.026069;

    val = max(val, vec3(1e-6));
    val = agxMat * val;
    val = clamp(log2(max(val, vec3(1e-6))), minEv, maxEv);
    val = (val - minEv) / (maxEv - minEv);
    val = agxDefaultContrastApprox(val);
    val = agxMatInv * val;
    return clamp(val, 0.0, 1.0);
}

/* Interleaved Gradient Noise for band-free 8-bit sky & atmosphere gradients */
float ignDither(vec2 pix) {
    vec3 magic = vec3(0.06711056, 0.00583715, 52.9829189);
    float n = fract(magic.z * fract(dot(pix, magic.xy)));
    return (n - 0.5) / 255.0;
}

void main() {
    vec2 dc = fragUV * 2.0 - 1.0;
    float r2 = dot(dc, dc);

    /* Subtle radial optical camera lens dispersion (active only near edges in flight/reentry, zero in VAB/Menu) */
    vec3 hdr;
    float ca = pc.extra.w;
    if (ca > 0.001 && r2 > 0.08) {
        vec2 shift = dc * (r2 * ca * 0.0022);
        float hr = texture(uSceneHDR, clamp(fragUV + shift, vec2(0.001), vec2(0.999))).r;
        float hg = texture(uSceneHDR, fragUV).g;
        float hb = texture(uSceneHDR, clamp(fragUV - shift, vec2(0.001), vec2(0.999))).b;
        hdr = max(vec3(hr, hg, hb), vec3(0.0));
    } else {
        hdr = max(texture(uSceneHDR, fragUV).rgb, vec3(0.0));
    }

    vec3 bloom = (pc.params.y > 0.001) ? max(texture(uBloom, fragUV).rgb, vec3(0.0)) : vec3(0.0);

    /* Combine linear HDR scene + soft multi-pass physical HDR bloom */
    vec3 col = hdr + bloom * pc.params.y;
    col *= pc.params.x;

    /* Subtle cinema optical vignette (gentle edge darkening in space/flight, minimal in VAB/menu) */
    float vig = 1.0 - r2 * pc.params.z;
    col *= clamp(vig, 0.62, 1.0);

    /* AgX Filmic Tonemapping (output is display-referred sRGB-like curve; convert back to linear for HW SRGB!) */
    vec3 srgbCol = agxToneMap(col);

    /* Subtle punchy filmic look (gentle saturation + micro-contrast without crushing dark space) */
    float lum = dot(srgbCol, vec3(0.2126, 0.7152, 0.0722));
    srgbCol = mix(vec3(lum), srgbCol, pc.extra.y);
    srgbCol = clamp((srgbCol - 0.5) * pc.extra.z + 0.5, 0.0, 1.0);

    /* Anti-banding dithering in final display 8-bit space */
    srgbCol = clamp(srgbCol + vec3(ignDither(gl_FragCoord.xy)), 0.0, 1.0);

    /* If swapchain is hardware SRGB, convert sRGB curve -> linear so HW encoder produces exact AgX sRGB! */
    vec3 finalOut = (pc.params.w > 0.5) ? pow(srgbCol, vec3(2.2)) : srgbCol;
    outColor = vec4(finalOut, 1.0);
}
]=])

function(compile_spirv SRC_FILE OUT_FILE)
    if(GLSLC_EXECUTABLE)
        add_custom_command(
            OUTPUT "${OUT_FILE}"
            COMMAND "${GLSLC_EXECUTABLE}" --target-env=vulkan1.2 "${SRC_FILE}" -o "${OUT_FILE}"
            DEPENDS "${SRC_FILE}"
            COMMENT "Compiling SPIR-V (glslc): ${SRC_FILE}"
            VERBATIM
        )
    else()
        add_custom_command(
            OUTPUT "${OUT_FILE}"
            COMMAND "${GLSLANG_EXECUTABLE}" -V --target-env vulkan1.2 "${SRC_FILE}" -o "${OUT_FILE}"
            DEPENDS "${SRC_FILE}"
            COMMENT "Compiling SPIR-V (glslangValidator): ${SRC_FILE}"
            VERBATIM
        )
    endif()
endfunction()

if(NOT ORBITSIM_SKIP_SHADER_BUILD)
    set(ALL_SPV_FILES "")
    foreach(SH
        shadow.vert
        sky.vert sky.frag
        planet.vert planet.frag
        clouds.vert clouds.frag
        atmo.vert atmo.frag
        vessel.vert vessel.frag
        terrain.vert terrain.frag
        plume.vert plume.frag
        unlit.vert unlit.frag
        hud.vert hud.frag
        hud_gpu.vert hud_gpu.frag
        navball.vert navball.frag
        bloom.vert bloom.frag
        post.vert post_bloom.frag post_composite.frag)
        set(SPV_OUT "${SHADER_BIN_DIR}/${SH}.spv")
        compile_spirv("${SHADER_SRC_DIR}/${SH}" "${SPV_OUT}")
        list(APPEND ALL_SPV_FILES "${SPV_OUT}")
    endforeach()

    add_custom_target(orbitsim_shaders ALL DEPENDS ${ALL_SPV_FILES})
endif()

if(NOT ANDROID AND ORBITSIM_ALWAYS_REBUILD AND CMAKE_GENERATOR STREQUAL "Unix Makefiles")
    add_custom_target(orbitsim_force_clean
        COMMAND /bin/sh -c "rm -f '${CMAKE_BINARY_DIR}/orbitsim' '${SHADER_BIN_DIR}'/*.spv; if [ -d '${CMAKE_BINARY_DIR}/CMakeFiles/orbitsim.dir' ]; then find '${CMAKE_BINARY_DIR}/CMakeFiles/orbitsim.dir' -name '*.o' -delete; fi"
        COMMENT "Forcing clean rebuild from scratch (wiping old .o, .spv and binary)"
        VERBATIM
    )
    if(NOT ORBITSIM_SKIP_SHADER_BUILD)
        add_dependencies(orbitsim_shaders orbitsim_force_clean)
    endif()
endif()

file(GLOB SIM_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.c")

if(ANDROID)
    # Build libmain.so for SDL2 Android SDLActivity
    add_library(main SHARED ${SIM_SOURCES})

    if(NOT ORBITSIM_SKIP_SHADER_BUILD)
        add_dependencies(main orbitsim_shaders)
    endif()

    # Header shim so #include <SDL2/SDL.h> and <SDL2/SDL_vulkan.h> work identically on Android NDK
    set(SDL2_SHIM_DIR "${CMAKE_BINARY_DIR}/sdl2_shim")
    file(MAKE_DIRECTORY "${SDL2_SHIM_DIR}/SDL2")
    file(WRITE "${SDL2_SHIM_DIR}/SDL2/SDL.h" "#include <SDL.h>\n")
    file(WRITE "${SDL2_SHIM_DIR}/SDL2/SDL_vulkan.h" "#include <SDL_vulkan.h>\n")

    target_include_directories(main PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${SDL2_SHIM_DIR}"
    )

    target_compile_definitions(main PRIVATE
        SIM_SHADER_DIR="./shaders"
    )

    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(main PRIVATE -Wall -Wextra)
    endif()

    target_link_libraries(main PRIVATE
        SDL2::SDL2
        vulkan
        android
        log
        m
    )
    if(TARGET SDL2::SDL2main)
        target_link_libraries(main PRIVATE SDL2::SDL2main)
    endif()
else()
    add_executable(orbitsim ${SIM_SOURCES})

    if(ORBITSIM_ALWAYS_REBUILD AND CMAKE_GENERATOR STREQUAL "Unix Makefiles")
        add_dependencies(orbitsim orbitsim_force_clean)
    endif()
    if(NOT ORBITSIM_SKIP_SHADER_BUILD)
        add_dependencies(orbitsim orbitsim_shaders)
    endif()

    target_include_directories(orbitsim PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
    )

    target_compile_definitions(orbitsim PRIVATE
        SIM_SHADER_DIR="${SHADER_BIN_DIR}"
    )

    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(orbitsim PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    if(TARGET SDL2::SDL2)
        target_link_libraries(orbitsim PRIVATE SDL2::SDL2)
    else()
        target_include_directories(orbitsim PRIVATE ${SDL2_INCLUDE_DIRS})
        target_link_libraries(orbitsim PRIVATE ${SDL2_LIBRARIES})
    endif()

    target_link_libraries(orbitsim PRIVATE
        Vulkan::Vulkan
        Threads::Threads
        m
    )
endif()
