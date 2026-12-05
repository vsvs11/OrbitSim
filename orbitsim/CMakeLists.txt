cmake_minimum_required(VERSION 3.16)
project(OrbitSim VERSION 0.6.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

option(ORBITSIM_SKIP_SHADER_BUILD "Skip host SPIR-V compilation (used when shaders are precompiled into Android APK assets)" OFF)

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
    vec4 camRight;
    vec4 camUp;
    vec4 camFwd;
    vec4 sunDir;
} pc;

layout(location = 0) in vec2 inNDC;
layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

vec3 hash33(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
}

float vnoise3(vec3 p) {
    vec3 i = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float n000 = hash33(i + vec3(0,0,0)).x;
    float n100 = hash33(i + vec3(1,0,0)).x;
    float n010 = hash33(i + vec3(0,1,0)).x;
    float n110 = hash33(i + vec3(1,1,0)).x;
    float n001 = hash33(i + vec3(0,0,1)).x;
    float n101 = hash33(i + vec3(1,0,1)).x;
    float n011 = hash33(i + vec3(0,1,1)).x;
    float n111 = hash33(i + vec3(1,1,1)).x;
    return mix(mix(mix(n000, n100, f.x), mix(n010, n110, f.x), f.y),
               mix(mix(n001, n101, f.x), mix(n011, n111, f.x), f.y), f.z);
}

vec3 starLayer(vec2 uv, float faceId, float gridScale, float thresh, float magPow, float baseRad, float gain) {
    vec2 g = uv * gridScale;
    vec2 cell = floor(g);
    vec2 fracUV = fract(g);

    vec3 rnd = hash33(vec3(cell, faceId * 19.7 + gridScale * 0.37));
    if (rnd.z < thresh) {
        return vec3(0.0);
    }

    vec2 center = vec2(0.18 + 0.64 * rnd.x, 0.18 + 0.64 * rnd.y);
    float d = length(fracUV - center);

    float normM = (rnd.z - thresh) / (1.0 - thresh);
    float mag = pow(normM, magPow);
    float rad = baseRad * (0.65 + 0.75 * mag);
    if (d > rad * 2.6) {
        return vec3(0.0);
    }

    float core = exp(-(d * d) / max(rad * rad * 0.22, 1e-6));
    float halo = smoothstep(rad * 2.4, 0.0, d) * 0.16 * mag;
    float bright = (core + halo) * (0.20 + 0.80 * mag) * gain;

    float temp = fract(rnd.x * 17.3 + rnd.y * 11.9);
    vec3 tint = mix(vec3(0.66, 0.82, 1.00), vec3(0.98, 0.96, 0.94), smoothstep(0.0, 0.50, temp));
    tint = mix(tint, vec3(1.00, 0.72, 0.42), smoothstep(0.50, 1.0, temp));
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

    vec3 stars = vec3(0.0);
    stars += starLayer(faceUV, faceId, 44.0, 0.967, 1.4, 0.068, 2.35);
    stars += starLayer(faceUV, faceId, 96.0, 0.964, 2.1, 0.072, 0.85);

    vec3 galDir = normalize(vec3(rd.x * 0.82 - rd.y * 0.57,
                                 rd.x * 0.57 + rd.y * 0.82,
                                 rd.z));
    float band = exp(-pow(galDir.y * 6.0, 2.0));
    vec3 mwCol = vec3(0.0);
    if (band > 0.03 && pc.sunDir.w > 0.01) {
        float n1 = vnoise3(galDir * 5.5);
        float n2 = vnoise3(galDir * 13.0 + vec3(1.7, -0.9, 0.5));
        float rift = 1.0 - 0.78 * exp(-pow((galDir.y + (n1 - 0.5) * 0.13) * 20.0, 2.0));
        float mw = band * (0.40 + 0.60 * n1) * (0.50 + 0.50 * n2) * rift * pc.sunDir.w;
        mwCol = mix(vec3(0.008, 0.012, 0.022), vec3(0.026, 0.022, 0.018), smoothstep(-0.2, 0.6, galDir.x)) * mw;
        if (band > 0.28) {
            stars += starLayer(faceUV, faceId, 165.0, 0.972, 2.4, 0.085, 0.30 * band * rift);
        }
    }

    vec3 spaceCol = vec3(0.0002, 0.0004, 0.0010);
    vec3 finalCol = (spaceCol + mwCol + stars) * starVis;
    outColor = vec4(acesToneMap(finalCol), 1.0);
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
    vec4 lightDir;
    vec4 camPos;
    vec4 atmoTint;
    vec4 auxParams;
} pc;

layout(set = 0, binding = 0) uniform sampler2D uAlbedoSpec;
layout(set = 0, binding = 1) uniform sampler2D uDetailAux;
layout(set = 0, binding = 2) uniform sampler2D uDetailRock;
layout(set = 0, binding = 3) uniform sampler2D uDetailEarth;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec3 fragLocalPos;
layout(location = 2) in vec2 fragUV;

layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

/* Fast sin-free 2D hash for crisp night city light clusters on mobile GPUs */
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
        vec3 rim = pc.atmoTint.rgb * (invNdv * invNdv) * 1.1;
        outColor = vec4(acesToneMap(core + rim), 1.0);
        return;
    }

    vec4 albSpec = texture(uAlbedoSpec, fragUV);
    vec4 det = texture(uDetailAux, fragUV);
    vec3 L = normalize(pc.lightDir.xyz);
    float rawNdl = dot(N, L);

    vec3 albedo = albSpec.rgb * albSpec.rgb;
    float specMask = albSpec.a;
    vec3 Nb = N;

    bool isEarth = (pc.camPos.w < -0.5);
    bool isGas   = (pc.camPos.w < -0.1 && pc.camPos.w > -0.45);
    bool isOcean = (isEarth && specMask > 0.65);
    float camAltR = max(length(pc.camPos.xyz) - 1.0, 0.0);

    /* Skip bump & multi-octave detail fetches completely on dark night hemisphere */
    if (rawNdl > -0.09) {
        vec3 T = vec3(N.z, 0.0, -N.x);
        float tLen = length(T);
        float poleFade = clamp(tLen * 3.0, 0.0, 1.0);
        T = (tLen > 1e-4) ? (T / tLen) : vec3(1.0, 0.0, 0.0);
        vec3 B = cross(T, N);

        if (pc.auxParams.z > 0.005 && camDistR < 3.5) {
            vec2 texel = 1.0 / vec2(textureSize(uDetailAux, 0));
            float hC = det.r;
            float hU = texture(uDetailAux, fragUV + vec2(texel.x, 0.0)).r;
            float hV = texture(uDetailAux, fragUV + vec2(0.0, texel.y)).r;
            float bumpScale = pc.auxParams.z * 8.0 * poleFade * smoothstep(3.5, 0.4, camDistR);
            Nb = normalize(N - (T * (hU - hC) + B * (hV - hC)) * bumpScale);
        }

        vec2 eqUV = vec2(fragUV.x * 2.0, fragUV.y);

        if (!isGas && pc.auxParams.y >= 0.0) {
            float detailWeight = smoothstep(2.4, 0.08, camDistR);
            if (detailWeight > 0.01) {
                float scale0 = pc.auxParams.x;
                float octBlend = pc.auxParams.y;
                bool useSecondOct = (camDistR < 0.25 && octBlend > 0.08);
                float poleMask = smoothstep(0.77, 0.91, abs(N.y));
                vec2 polarUV = fragLocalPos.xz * 0.42;

                if (isEarth) {
                    if (isOcean) {
                        vec4 d0 = texture(uDetailEarth, eqUV * (scale0 * 1.4));
                        vec2 wN = (d0.rg * 2.0 - 1.0);
                        float wA = d0.a;
                        if (useSecondOct) {
                            vec4 d1 = texture(uDetailEarth, eqUV * (scale0 * 3.6) + vec2(0.37, -0.23));
                            wN = wN * (1.0 - 0.45 * octBlend) + (d1.rg * 2.0 - 1.0) * (0.35 + 0.55 * octBlend);
                            wA = mix(wA, d1.a, octBlend);
                        }
                        Nb = normalize(Nb - (T * wN.x + B * wN.y) * (detailWeight * 0.22));
                        albedo *= (0.90 + 0.20 * wA);
                    } else {
                        vec4 d0 = texture(uDetailEarth, eqUV * scale0);
                        if (poleMask > 0.05) {
                            vec4 dp = texture(uDetailEarth, polarUV * scale0);
                            d0 = mix(d0, dp, poleMask);
                        }
                        vec2 dN = d0.rg * 2.0 - 1.0;
                        float dAlb = d0.b;
                        if (useSecondOct) {
                            vec4 d1 = texture(uDetailEarth, eqUV * (scale0 * 4.0));
                            float w1 = 0.35 + 0.55 * octBlend;
                            float w0 = 1.0 - 0.40 * octBlend;
                            dN = dN * w0 + (d1.rg * 2.0 - 1.0) * w1;
                            dAlb = mix(dAlb, d1.b, 0.35 + 0.40 * octBlend);
                        }
                        albedo *= mix(1.0, 0.58 + 0.86 * dAlb, detailWeight * 0.85);
                        float nAmp = detailWeight * max(pc.auxParams.z, 0.35) * 0.70;
                        Nb = normalize(Nb - (T * dN.x + B * dN.y) * nAmp);
                    }
                } else {
                    vec4 d0 = texture(uDetailRock, eqUV * scale0);
                    if (poleMask > 0.05) {
                        vec4 dp = texture(uDetailRock, polarUV * scale0);
                        d0 = mix(d0, dp, poleMask);
                    }
                    vec2 dN = d0.rg * 2.0 - 1.0;
                    float dAlb = d0.b;
                    if (useSecondOct) {
                        vec4 d1 = texture(uDetailRock, eqUV * (scale0 * 4.0));
                        float w1 = 0.38 + 0.52 * octBlend;
                        float w0 = 1.0 - 0.38 * octBlend;
                        dN = dN * w0 + (d1.rg * 2.0 - 1.0) * w1;
                        dAlb = mix(dAlb, d1.b, 0.38 + 0.42 * octBlend);
                    }
                    albedo *= mix(1.0, 0.54 + 0.94 * dAlb, detailWeight * 0.90);
                    float nAmp = detailWeight * max(pc.auxParams.z, 0.45) * 0.90;
                    Nb = normalize(Nb - (T * dN.x + B * dN.y) * nAmp);
                }
            }
        }

        /* Lightweight single-tap close-range Earth micro-detail (replaces 2x texture + 8-hash ALU noise) */
        if (isEarth && camDistR < 0.050 && camAltR > 0.0025) {
            float closeW = smoothstep(0.050, 0.003, camDistR);
            vec4 mLo = texture(uDetailEarth, eqUV * 3600.0);
            vec2 mN = (mLo.rg * 2.0 - 1.0) * (closeW * (isOcean ? 0.24 : 0.36));
            Nb = normalize(Nb - (T * mN.x + B * mN.y));
            if (!isOcean) {
                float vegMask = smoothstep(0.04, 0.20, albedo.g - albedo.b * 0.65);
                vec3 microBio = mix(vec3(0.045, 0.112, 0.024), vec3(0.115, 0.106, 0.044), mLo.b);
                albedo = mix(albedo, microBio * (0.80 + 0.40 * mLo.a), closeW * vegMask * 0.62);
            } else {
                albedo *= (0.92 + 0.16 * mLo.a * closeW);
            }
        }
    }

    float bumpNdl = dot(Nb, L);
    float macroShadow = smoothstep(-0.07, 0.09, rawNdl);
    float diffuse = max(bumpNdl, 0.0) * macroShadow;
    float ambient = pc.lightDir.w;

    /* Cloud shadow cast onto lit Earth surface */
    float cloudShadow = 1.0;
    if (isEarth && pc.auxParams.w > 0.01 && rawNdl > -0.05) {
        float cCov = texture(uDetailAux, fragUV + vec2(0.0025, 0.0012)).g;
        cloudShadow = 1.0 - smoothstep(0.28, 0.78, cCov) * 0.36;
    }

    float tBand = (rawNdl - 0.03) * 5.8;
    float termBand = exp(-(tBand * tBand)) * clamp(pc.atmoTint.w, 0.0, 1.3);
    vec3 sunLight = vec3(1.42, 1.37, 1.28) + vec3(0.85, 0.24, 0.04) * termBand;

    float spec = 0.0;
    if (specMask > 0.01 && rawNdl > 0.0) {
        vec3 H = normalize(L + V);
        float specPow = isOcean ? 96.0 : 38.0;
        float specAmt = isOcean ? 1.25 : 0.42;
        float f1 = 1.0 - max(dot(Nb, V), 0.0);
        float f2 = f1 * f1;
        float fresnel = f2 * f2;
        spec = pow(max(dot(Nb, H), 0.0), specPow) * specMask * specAmt * (0.35 + 0.65 * fresnel) * rawNdl * cloudShadow;
    }

    vec3 surfCol = albedo * (ambient + diffuse * sunLight * cloudShadow) + vec3(1.0, 0.96, 0.90) * spec;

    /* Night city lights / Io volcanic fissures (sin-free single-grid hash, skipped in full daylight) */
    if (pc.auxParams.w > 0.005 && det.b > 0.01 && (rawNdl < 0.07 || det.a > 0.5)) {
        float nightFactor = smoothstep(0.06, -0.18, rawNdl);
        float glowMask = mix(nightFactor, mix(nightFactor, 1.0, 0.45), det.a);
        if (det.a > 0.5) {
            surfCol += vec3(1.65, 0.24, 0.03) * det.b * glowMask * pc.auxParams.w;
        } else if (glowMask > 0.01) {
            vec2 cUV = vec2(fragUV.x * 2.0, fragUV.y);
            vec2 gBig = cUV * 540.0;
            vec2 cellBig = floor(gBig);
            vec2 fBig = fract(gBig) - 0.5;
            float hBig = fastHash21(cellBig);
            float hBig2 = fastHash21(cellBig + vec2(17.3, 9.7));
            vec2 offBig = (vec2(hBig, hBig2) - 0.5) * 0.58;
            float cityCore = smoothstep(0.32, 0.05, length(fBig - offBig)) * step(0.42, hBig);

            float density = smoothstep(0.03, 0.80, det.b);
            float sparkle = cityCore * 1.55 + det.b * 0.45;
            vec3 cityTint = mix(vec3(1.40, 0.76, 0.24), vec3(1.55, 1.24, 0.82), smoothstep(0.65, 1.45, sparkle) * hBig2);
            surfCol += cityTint * (sparkle * density + det.b * 0.10) * glowMask * pc.auxParams.w;
        }
    }

    if (pc.atmoTint.w > 0.01) {
        float h1 = 1.0 - ndv;
        float horizon = h1 * h1 * sqrt(h1);
        float dayAtmo = smoothstep(-0.18, 0.35, rawNdl);
        float distHaze = clamp(camDistR * 2.2, 0.0, 1.0);
        vec3 hazeCol = mix(pc.atmoTint.rgb * 0.75, vec3(0.95, 0.42, 0.16), termBand * 0.65);
        float hazeAmt = clamp(horizon * (0.28 + 0.42 * distHaze) * dayAtmo * min(pc.atmoTint.w, 1.0), 0.0, 0.72);
        surfCol = mix(surfCol, hazeCol, hazeAmt);

        if (camAltR < 0.012) {
            float lowW = 1.0 - smoothstep(0.002, 0.012, camAltR);
            float patchMist = clamp(1.0 - exp(-camDistR * 18.0), 0.0, 0.78) * lowW * dayAtmo;
            vec3 skyMist = mix(vec3(0.02, 0.03, 0.06), vec3(0.36, 0.56, 0.80), dayAtmo);
            surfCol = mix(surfCol, skyMist, patchMist * min(pc.atmoTint.w, 1.0));
        }
    }

    outColor = vec4(acesToneMap(surfCol), 1.0);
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
    vec4 lightDir;
    vec4 camPos;
    vec4 atmoTint;
    vec4 auxParams;
} pc;

layout(set = 0, binding = 0) uniform sampler2D uAlbedoSpec;
layout(set = 0, binding = 1) uniform sampler2D uDetailAux;
layout(set = 0, binding = 2) uniform sampler2D uDetailRock;
layout(set = 0, binding = 3) uniform sampler2D uDetailEarth;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec3 fragLocalPos;
layout(location = 2) in vec2 fragUV;

layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    vec2 cUV = vec2(fragUV.x + pc.auxParams.x, fragUV.y);
    float macroCloud = texture(uDetailAux, cUV).g;
    if (macroCloud < 0.07) {
        outColor = vec4(0.0);
        return;
    }

    float wisp = texture(uDetailEarth, vec2(cUV.x * 16.0, cUV.y * 8.0)).a;
    float alpha = smoothstep(0.16, 0.78, macroCloud * 0.88 + wisp * 0.36 - 0.14) * pc.auxParams.y;

    float camR = length(pc.camPos.xyz);
    float camAltDiff = abs(camR - pc.camPos.w);
    alpha *= smoothstep(0.00004, 0.00055, camAltDiff);
    if (alpha < 0.015) {
        outColor = vec4(0.0);
        return;
    }

    vec3 N = normalize(fragNormal);
    vec3 V = normalize(pc.camPos.xyz - N * pc.camPos.w);
    vec3 L = normalize(pc.lightDir.xyz);

    float rawNdl = dot(N, L);
    float diff = smoothstep(-0.14, 0.78, rawNdl);
    float tb = (rawNdl - 0.02) * 5.2;
    float termBand = exp(-(tb * tb));
    float fs = max(dot(-V, L), 0.0);
    float fs2 = fs * fs;
    float forwardScatter = (fs2 * fs2) * 0.42 * smoothstep(-0.1, 0.3, rawNdl);

    vec3 dayTint = vec3(1.18, 1.18, 1.20) + vec3(0.85, 0.28, 0.06) * termBand;
    vec3 cloudCol = dayTint * (pc.lightDir.w * 0.6 + diff * 0.92 + forwardScatter);
    if (camR < pc.camPos.w) {
        cloudCol *= mix(0.68, 0.95, 1.0 - alpha * 0.5);
    }

    outColor = vec4(acesToneMap(cloudCol), clamp(alpha * 0.92, 0.0, 0.94));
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
    vec4 lightDir;
    vec4 camPos;
    vec4 rayleigh;
    vec4 mieParams;
} pc;

layout(location = 0) in vec3 fragLocalPos;
layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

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

    /* Continuous planet limb mask (eliminates black horizon line/gap at Alt 3..25 km!) */
    vec2 hitP = raySphere(ro, rd, 0.9998);
    bool hitsPlanet = (hitP.x > 0.0 && hitP.x < t1);
    float bRay = dot(ro, rd);
    float closestR = (bRay < 0.0) ? length(ro - rd * bRay) : camDist;
    float planetMask = 1.0 - smoothstep(0.9986, 1.0006, closestR);

    if (hitsPlanet) {
        float upDot = dot(rd, ro / max(camDist, 1e-4));
        if (camDist < 1.00055 && upDot < -0.055) {
            outColor = vec4(0.0);
            return;
        }
        t1 = hitP.x;
    }

    float segLen = t1 - t0;
    if (segLen <= 1e-6) {
        outColor = vec4(0.0);
        return;
    }

    if (rOuter > 1.10) {
        if (hitsPlanet) {
            outColor = vec4(0.0);
            return;
        }
        float closest = length(ro - rd * bRay);
        float radial = clamp((closest - 1.0) / max(rOuter - 1.0, 0.01), 0.0, 1.0);
        float glow = exp(-radial * 4.5) * (1.0 - radial);
        vec3 corona = mix(pc.mieParams.rgb, pc.rayleigh.rgb, radial) * glow * pc.mieParams.w * 1.15;
        vec3 mapped = acesToneMap(corona);
        float a = clamp(max(mapped.r, max(mapped.g, mapped.b)), 0.0, 1.0);
        outColor = vec4(mapped, a);
        return;
    }

    /* Fast 1-step over planet disc (2-3x faster on planet pixels), full 2-3 step on sky/limb halo */
    int steps = hitsPlanet ? 1 : ((camDist < 1.008) ? 2 : 3);
    float atmoThick = max(rOuter - 1.0, 0.005);
    float invH = 1.0 / max(pc.rayleigh.w * atmoThick, 0.0005);
    float invHM = invH * 2.85;
    float stepLen = segLen / float(steps);
    float dsNorm = stepLen / atmoThick;

    const float kR = 1.05;
    const float kM = 0.10;

    vec3 L = normalize(pc.lightDir.xyz);
    float cosTheta = dot(rd, L);
    float phaseR = 0.75 * (1.0 + cosTheta * cosTheta);
    float g = pc.lightDir.w;
    float g2 = g * g;
    float denomM = max(1.0 + g2 - 2.0 * g * cosTheta, 0.055);
    float phaseM = 0.25 * (1.0 - g2) / (denomM * sqrt(denomM));

    bool isBlueAtmo = (pc.rayleigh.b > pc.rayleigh.r * 1.8);
    vec3 sumR = vec3(0.0);
    vec3 sumM = vec3(0.0);
    float optR = 0.0;
    float optM = 0.0;
    float dayAccum = 0.0;
    float sunsetAccum = 0.0;

    for (int i = 0; i < steps; ++i) {
        float frac = (steps == 1) ? 0.45 : ((steps == 2) ? (0.28 + 0.48 * float(i)) : ((float(i) + 0.5) * (1.0 / 3.0)));
        float t = t0 + frac * segLen;
        vec3 p = ro + rd * t;
        float r = length(p);
        float h = max(r - 1.0, 0.0);

        float densR = exp(-h * invH);
        float densM = exp(-h * invHM);
        float dR = densR * dsNorm;
        float dM = densM * dsNorm;
        optR += dR;
        optM += dM;

        float sunProj = dot(p, L);
        float muSun = sunProj / max(r, 1e-4);
        float perp2 = max(dot(p, p) - sunProj * sunProj, 0.0);
        float sunVis = (sunProj >= 0.0) ? 1.0 : smoothstep(0.970, 1.012, perp2);

        float mPos = max(muSun, 0.0);
        float om = 1.0 - mPos;
        float airmass = 1.0 / (mPos + 0.10 * om * om * om + 0.04);
        if (muSun < 0.0) {
            airmass = min(airmass + (-muSun) * 26.0, 42.0);
        }

        float sunOptR = densR * pc.rayleigh.w * airmass * 2.2;
        float sunOptM = densM * (pc.rayleigh.w * 0.35) * airmass * 1.5;

        float dayW = smoothstep(0.02, 0.28, muSun);
        float sw = (muSun - 0.02) * 5.2;
        float sunsetW = exp(-(sw * sw)) * sunVis;
        dayAccum += dR * dayW * sunVis;
        sunsetAccum += dR * sunsetW;

        float viewOptEff = isBlueAtmo ? min(optR, 1.55) : optR;
        vec3 extBeta = isBlueAtmo ? mix(pc.rayleigh.rgb, pc.rayleigh.rgb * 0.48 + vec3(0.28), dayW * 0.85)
                                  : pc.rayleigh.rgb;
        vec3 tau = extBeta * (kR * (viewOptEff * 0.65 + sunOptR * 1.15)) +
                   vec3(kM * (optM * 0.60 + sunOptM));
        vec3 attn = exp(-tau) * sunVis;

        sumR += dR * attn;
        sumM += dM * attn;
    }

    float avgSunset = clamp(sunsetAccum / max(optR, 1e-4), 0.0, 1.0);
    float avgDay = clamp(dayAccum / max(optR, 1e-4), 0.0, 1.0);
    vec3 effBetaR = isBlueAtmo ? vec3(0.14, 0.45, 1.00) : pc.rayleigh.rgb;
    vec3 effMie = isBlueAtmo
        ? mix(vec3(0.78, 0.90, 1.00), vec3(1.00, 0.42, 0.10), clamp(avgSunset * 1.50, 0.0, 1.0))
        : pc.mieParams.rgb;

    float orbitBoost = 1.0 + smoothstep(1.04, 1.50, camDist) * 1.15;
    float mieScale = isBlueAtmo ? mix(0.75, 0.45, avgSunset) : 0.85;
    vec3 scatter = (sumR * effBetaR * kR * phaseR * 2.30 +
                    sumM * effMie * kM * phaseM * mieScale) * pc.mieParams.w * orbitBoost;

    if (isBlueAtmo) {
        float hazeFactor = smoothstep(1.2, 5.5, optR) * avgDay * (1.0 - avgSunset * 0.90);
        scatter += vec3(0.38, 0.68, 0.98) * hazeFactor * 0.48 * pc.mieParams.w;
        float termMix = avgSunset * smoothstep(0.15, 1.8, optR);
        scatter = scatter * mix(vec3(1.0), vec3(1.42, 0.54, 0.16), termMix * 0.82) +
                  vec3(1.28, 0.36, 0.06) * termMix * 0.55 * pc.mieParams.w;
    }

    scatter *= mix(1.0, 0.34, planetMask);
    float lum = dot(scatter, vec3(0.2126, 0.7152, 0.0722));
    float aSky = clamp(1.0 - exp(-lum * 3.00), 0.0, 0.98);
    float aPl  = clamp(1.0 - exp(-lum * 1.05), 0.0, 0.52);
    float alpha = mix(aSky, aPl, planetMask);
    outColor = vec4(acesToneMap(scatter), alpha);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/vessel.vert" [=[
#version 450

layout(set = 0, binding = 0) uniform ShadowUBO {
    mat4 lightMVP[2];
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

    int objIdx = (pc.camPos.w > 0.5) ? 1 : 0;
    vec4 sc = uShadow.lightMVP[objIdx] * vec4(pos, 1.0);
    fragShadowCoord = vec4(sc.xy * 0.5 + 0.5, sc.z, sc.w);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/vessel.frag" [=[
#version 450

layout(set = 0, binding = 0) uniform ShadowUBO {
    mat4 lightMVP[2];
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

float evalShadowAdaptive(vec4 sc, float ndl, float camDist) {
    if (pc.fxParams.y < 0.5) {
        return 1.0;
    }
    if (pc.camPos.w > 0.5 && dot(fragLocalPos.xz, fragLocalPos.xz) > 10000.0) {
        return 1.0;
    }
    vec3 proj = sc.xyz / max(sc.w, 1e-5);
    if (proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0 || proj.z < 0.0 || proj.z > 1.0) {
        return 1.0;
    }

    float edgeDist = min(min(proj.x, 1.0 - proj.x), min(proj.y, 1.0 - proj.y));
    float borderFade = smoothstep(0.0, 0.08, edgeDist);
    float bias = max(pc.fxParams.w * (1.0 - ndl), pc.fxParams.w * 0.25);
    float d = proj.z - bias;

    float lit;
    if (camDist > 90.0) {
        lit = texture(uShadowMap, vec3(proj.xy, d));
    } else {
        vec2 h = vec2(pc.fxParams.z * 0.55);
        float s0 = texture(uShadowMap, vec3(proj.xy + vec2(-h.x, -h.y), d));
        float s1 = texture(uShadowMap, vec3(proj.xy + vec2( h.x, -h.y), d));
        float s2 = texture(uShadowMap, vec3(proj.xy + vec2(-h.x,  h.y), d));
        float s3 = texture(uShadowMap, vec3(proj.xy + vec2( h.x,  h.y), d));
        lit = (s0 + s1 + s2 + s3) * 0.25;
    }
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

    if (pc.camPos.w > 0.5 && fragTangent.w < -2.5) {
        /* Charred explosion impact crater on planet surface (unit-radius mesh, soft outer blend) */
        isMatteGround = true;
        float rNorm = clamp(fragUV.x, 0.0, 1.0);
        float n1 = vnoise2(fragLocalPos.xz * 7.5 + vec2(fragUV.y * 5.0));
        float n2 = vnoise2(fragLocalPos.xz * 22.0);
        vec3 ashCore  = vec3(0.015, 0.013, 0.012);
        vec3 scorchRim = vec3(0.068, 0.056, 0.044);
        baseCol = mix(ashCore, scorchRim, smoothstep(0.32, 0.85, rNorm)) * (0.78 + 0.44 * n1);
        nMap = normalize(vec3((n1 - 0.5) * 0.35, (n2 - 0.5) * 0.35, 1.0));
        ormSample = vec4(mix(0.45, 1.0, rNorm), 0.94, 0.0, 0.0);
        /* Subtle glowing hot embers in crater pit right after explosion (pc.lightDir.w = emberHeat) */
        if (pc.lightDir.w > 0.02) {
            float ember = exp(-rNorm * rNorm * 7.0) * smoothstep(0.42, 0.82, n2) * pc.lightDir.w;
            emissive += vec3(2.8, 0.55, 0.06) * ember;
        }
        outAlpha = 1.0 - smoothstep(0.76, 0.99, rNorm + (n1 - 0.5) * 0.14);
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
    } else if (pc.camPos.w <= 0.5) {
        ao *= mix(0.66, 1.0, smoothstep(0.0, 2.0, fragLocalPos.y));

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
            emissive += glowCol * hVal * 1.40;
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
            emissive += plasmaCol * reentryHeat * plasmaMask * 1.15;
        }
    }

    float shadow = (geomNdl > 0.005) ? evalShadowAdaptive(fragShadowCoord, geomNdl, camDist) : 0.0;

    float upDot = dot(N, U) * 0.5 + 0.5;
    float atmoF = clamp(pc.upDir.w, 0.0, 1.0);
    float daySun = smoothstep(-0.18, 0.28, dot(U, L));

    vec3 skyAmb = mix(vec3(0.008, 0.011, 0.018), vec3(0.18, 0.34, 0.62) * daySun, atmoF);
    vec3 earthshine = vec3(0.095, 0.175, 0.320) * daySun;
    vec3 gndAmb = mix(earthshine, vec3(0.12, 0.14, 0.09) * daySun, atmoF);
    vec3 hemiAmb = mix(gndAmb, skyAmb, upDot);
    vec3 sunRadiance = vec3(3.15, 3.02, 2.82);

    vec3 col;
    if (isMatteGround) {
        vec3 direct = (baseCol / PI) * sunRadiance * ndl * shadow;
        vec3 ambient = baseCol * hemiAmb * ao;
        col = direct + ambient + emissive;
    } else {
        vec3 H = normalize(L + V);
        float ndh = max(dot(N, H), 0.0);
        float hdv = max(dot(H, V), 0.0);

        vec3 F0 = mix(vec3(0.04), baseCol, metallic);
        float D = distGGX(ndh, roughness);
        float k = ((roughness + 1.0) * (roughness + 1.0)) * 0.125;
        float G = geomSchlick(ndv, k) * geomSchlick(ndl, k);
        vec3 F = fresnelSchlick(hdv, F0);

        vec3 specBRDF = (D * G * F) / max(4.0 * ndv * ndl, 0.001);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        vec3 direct = (kD * baseCol / PI + specBRDF) * sunRadiance * ndl * shadow;

        vec3 R = reflect(-V, N);
        float rUp = dot(R, U) * 0.5 + 0.5;
        vec3 envRefl = mix(gndAmb * 1.45, skyAmb * 2.25, smoothstep(0.35, 0.70, rUp));
        vec3 Fenv = fresnelSchlick(ndv, F0);
        vec3 ambient = (kD * baseCol * hemiAmb + Fenv * envRefl * (1.0 - roughness * 0.72)) * ao;
        col = direct + ambient + emissive;
    }

    if (pc.camPos.w > 0.5 && atmoF > 0.01) {
        float fog = 1.0 - exp(-camDist * 0.000085 * atmoF);
        vec3 fogCol = mix(vec3(0.02, 0.03, 0.06), vec3(0.36, 0.56, 0.80), daySun);
        col = mix(col, fogCol, clamp(fog, 0.0, 0.82));
    }

    outColor = vec4(acesToneMap(col), outAlpha);
}
]=])


file(WRITE "${SHADER_SRC_DIR}/terrain.vert" [=[
#version 450

layout(push_constant) uniform CraftPC {
    mat4 mvp;
    vec4 lightDir;
    vec4 camPos;
    vec4 upDir;
    vec4 fxParams;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec4 fragTangent;
layout(location = 2) out vec3 fragLocalPos;
layout(location = 3) out vec2 fragUV;

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragNormal = inNormal;
    fragTangent = inTangent;
    fragLocalPos = inPos;
    fragUV = inUV;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/terrain.frag" [=[
#version 450

layout(set = 0, binding = 1) uniform sampler2D uAtlasAlbedo;
layout(set = 0, binding = 2) uniform sampler2D uAtlasNormal;

layout(push_constant) uniform CraftPC {
    mat4 mvp;
    vec4 lightDir;  /* xyz = sun dir (local) */
    vec4 camPos;    /* xyz = cam pos (local), w = 2.0 + float(surfType) */
    vec4 upDir;     /* xyz = up (local), w = atmoPressureAtm [0..1] */
    vec4 fxParams;  /* x = time */
} pc;

layout(location = 0) in vec3 fragNormal;
layout(location = 1) in vec4 fragTangent;
layout(location = 2) in vec3 fragLocalPos;
layout(location = 3) in vec2 fragUV;

layout(location = 0) out vec4 outColor;

const float INV_PI = 0.318309886;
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

vec2 clampAtlasGrad(vec2 g) {
    float m = max(abs(g.x), abs(g.y));
    return (m > MAX_ATLAS_GRAD) ? (g * (MAX_ATLAS_GRAD / m)) : g;
}

void sampleTerrainMicro(vec2 tileOrigin, vec2 wUV, vec2 ddx, vec2 ddy,
                        out vec3 alb, out vec3 nrm) {
    vec2 uv = tileOrigin + TILE_PAD + fract(wUV) * TILE_SPAN;
    vec2 gx = clampAtlasGrad(ddx * TILE_SPAN);
    vec2 gy = clampAtlasGrad(ddy * TILE_SPAN);
    vec3 a = clamp(textureGrad(uAtlasAlbedo, uv, gx, gy).rgb, 0.0, 1.0);
    alb = a * a;
    nrm = textureGrad(uAtlasNormal, uv, gx, gy).xyz * 2.0 - 1.0;
}

void main() {
    float radN = clamp(fragUV.y, 0.0, 1.0);
    float outAlpha = 1.0 - smoothstep(0.84, 0.995, radN);
    if (outAlpha < 0.008) {
        outColor = vec4(0.0);
        return;
    }

    vec3 Ng = normalize(fragNormal);
    vec3 toCam = pc.camPos.xyz - fragLocalPos;
    float camDist = max(length(toCam), 1e-3);
    vec3 V = toCam / camDist;

    int surfType = int(floor(pc.camPos.w - 1.5));
    float biome  = clamp(-4.0 - fragTangent.w, 0.0, 1.0);
    float elevM  = fragUV.x;

    vec2 pXZ = fragLocalPos.xz;
    float nMed  = vnoise2(pXZ * 0.0065 + vec2(3.7, -2.1));
    float nFine = (camDist < 1800.0) ? vnoise2(pXZ * 0.085 + vec2(nMed * 1.6)) : 0.5;
    float nearW = smoothstep(950.0, 35.0, camDist);
    bool sampleMicro = (nearW > 0.02);

    vec3 baseCol;
    vec3 nMap = vec3(0.0, 0.0, 1.0);
    vec3 emissive = vec3(0.0);
    float specAmt = 0.0;
    float specSharp = 0.0; /* 0 = off, 1 = medium (ice/snow), 2 = tight (ocean) */

    if (surfType == 3) {
        /* Earth-like: ocean, beaches, grass/meadow, desert, granite mountains & snow */
        if (elevM < -0.1) {
            float depthN = clamp(-elevM / 900.0, 0.0, 1.0);
            float w1 = vnoise2(pXZ * 0.018 + vec2(pc.fxParams.x * 0.30, -pc.fxParams.x * 0.18));
            baseCol = mix(vec3(0.016, 0.115, 0.215), vec3(0.005, 0.028, 0.095), smoothstep(0.02, 0.65, depthN))
                      * (0.86 + 0.28 * w1);
            float foam = smoothstep(14.0, 0.5, -elevM) * smoothstep(0.56, 0.86, w1);
            baseCol = mix(baseCol, vec3(0.68, 0.76, 0.82), foam * 0.52);
            nMap = normalize(vec3((w1 - 0.5) * 0.26, (nFine - 0.5) * 0.22 * nearW, 1.0));
            specAmt = 0.68;
            specSharp = 2.0;
        } else {
            float nMac = vnoise2(pXZ * 0.00055 + vec2(1.9, 4.3));
            float slope = clamp(1.0 - max(dot(Ng, pc.upDir.xyz), 0.0), 0.0, 1.0);
            vec3 col = mix(vec3(0.044, 0.122, 0.024), vec3(0.112, 0.118, 0.042),
                           smoothstep(0.25, 0.78, nMac * 0.6 + nMed * 0.4));
            col = mix(col, vec3(0.360, 0.275, 0.132), smoothstep(0.22, 0.52, biome));
            col = mix(col, vec3(0.420, 0.360, 0.210),
                      smoothstep(0.54, 0.65, biome) * (1.0 - smoothstep(0.66, 0.75, biome)));
            float rockW = clamp(smoothstep(0.68, 0.84, biome) + smoothstep(0.08, 0.32, slope) * 0.75, 0.0, 1.0);
            col = mix(col, vec3(0.145, 0.136, 0.125) * (0.80 + 0.40 * nMed), rockW);
            float snowW = smoothstep(0.86, 0.96, biome);
            col = mix(col, vec3(0.760, 0.800, 0.860), snowW);

            if (sampleMicro) {
                vec2 mTile = (biome > 0.50 && biome < 0.70) ? vec2(0.0, 0.75)
                           : ((rockW > 0.55)                ? vec2(0.25, 0.50)
                                                            : vec2(0.75, 0.50));
                vec2 wUV = pXZ / 14.0;
                vec3 tAlb, tNrm;
                sampleTerrainMicro(mTile, wUV, dFdx(wUV), dFdy(wUV), tAlb, tNrm);
                float tLum = dot(tAlb, vec3(0.333));
                col *= mix(1.0, clamp(0.65 + tLum * 1.45, 0.55, 1.45), nearW * 0.70);
                nMap = normalize(mix(vec3(0.0, 0.0, 1.0), tNrm, nearW * 0.58));
            }
            baseCol = col * (0.82 + 0.36 * mix(nMed, nFine, 0.5));
            if (snowW > 0.5) {
                specAmt = 0.24 * snowW;
                specSharp = 1.0;
            }
        }
    } else if (surfType == 4) {
        /* Mars-like */
        vec3 col = mix(vec3(0.145, 0.056, 0.028), vec3(0.410, 0.165, 0.068), smoothstep(0.12, 0.56, biome));
        col = mix(col, vec3(0.540, 0.285, 0.140), smoothstep(0.62, 0.85, biome));
        col = mix(col, vec3(0.760, 0.740, 0.720), smoothstep(0.88, 0.96, biome));
        if (sampleMicro) {
            vec2 wUV = pXZ / 16.0;
            vec3 tAlb, tNrm;
            sampleTerrainMicro(vec2(0.0, 0.75), wUV, dFdx(wUV), dFdy(wUV), tAlb, tNrm);
            col *= mix(1.0, 0.72 + 0.62 * dot(tAlb, vec3(0.333)), nearW * 0.72);
            nMap = normalize(mix(vec3(0.0, 0.0, 1.0), tNrm, nearW * 0.64));
        }
        baseCol = col * (0.78 + 0.44 * mix(nMed, nFine, 0.55));
    } else if (surfType == 1) {
        /* Rocky cratered (Moon, Mercury, Phobos) */
        vec3 col = mix(vec3(0.068, 0.069, 0.072), vec3(0.235, 0.232, 0.228), smoothstep(0.12, 0.58, biome));
        col = mix(col, vec3(0.420, 0.415, 0.408), smoothstep(0.66, 0.94, biome));
        if (sampleMicro) {
            vec2 wUV = pXZ / 12.0;
            vec3 tAlb, tNrm;
            sampleTerrainMicro(vec2(0.25, 0.50), wUV, dFdx(wUV), dFdy(wUV), tAlb, tNrm);
            col *= mix(1.0, 0.64 + 0.95 * dot(tAlb, vec3(0.333)), nearW * 0.75);
            nMap = normalize(mix(vec3(0.0, 0.0, 1.0), tNrm, nearW * 0.70));
        }
        baseCol = col * (0.76 + 0.48 * mix(nMed, nFine, 0.55));
    } else if (surfType == 6) {
        /* Volcanic Io */
        vec3 col = mix(vec3(0.34, 0.22, 0.04), vec3(0.76, 0.58, 0.10), smoothstep(0.15, 0.68, biome));
        float lavaW = smoothstep(0.82, 0.96, biome);
        col = mix(col, vec3(0.06, 0.05, 0.04), lavaW);
        baseCol = col * (0.80 + 0.40 * nMed);
        if (lavaW > 0.05) {
            emissive = vec3(2.40, 0.35, 0.03) * lavaW * (0.65 + 0.35 * nFine);
        }
    } else if (surfType == 7) {
        /* Ice Europa */
        float crW = smoothstep(0.45, 0.85, biome);
        baseCol = mix(vec3(0.56, 0.64, 0.72), vec3(0.24, 0.13, 0.08), crW) * (0.85 + 0.30 * mix(nMed, nFine, 0.5));
        specAmt = mix(0.42, 0.06, crW);
        specSharp = 1.0;
    } else {
        vec3 c0 = (surfType == 2) ? vec3(0.36, 0.22, 0.08) : vec3(0.28, 0.34, 0.42);
        vec3 c1 = (surfType == 2) ? vec3(0.68, 0.48, 0.22) : vec3(0.55, 0.62, 0.72);
        baseCol = mix(c0, c1, biome) * (0.85 + 0.30 * nMed);
    }

    vec3 N = Ng;
    if (sampleMicro || specAmt > 0.5) {
        vec3 T = normalize(fragTangent.xyz - Ng * dot(fragTangent.xyz, Ng));
        vec3 B = cross(Ng, T);
        N = normalize(T * nMap.x + B * nMap.y + Ng * nMap.z);
    }

    vec3 L = normalize(pc.lightDir.xyz);
    vec3 U = pc.upDir.xyz;
    float ndl = max(dot(N, L), 0.0);
    float atmoF = clamp(pc.upDir.w, 0.0, 1.0);
    float daySun = smoothstep(-0.18, 0.28, dot(U, L));

    vec3 skyAmb = mix(vec3(0.008, 0.011, 0.018), vec3(0.18, 0.34, 0.62) * daySun, atmoF);
    vec3 gndAmb = mix(vec3(0.095, 0.175, 0.320) * daySun, vec3(0.12, 0.14, 0.09) * daySun, atmoF);
    vec3 hemiAmb = mix(gndAmb, skyAmb, dot(N, U) * 0.5 + 0.5);

    vec3 col = baseCol * (vec3(3.15, 3.02, 2.82) * (ndl * INV_PI) + hemiAmb) + emissive;

    if (specAmt > 0.01 && ndl > 0.0) {
        vec3 H = normalize(L + V);
        float nh = max(dot(N, H), 0.0);
        float nh2 = nh * nh;
        float nh4 = nh2 * nh2;
        float nh8 = nh4 * nh4;
        float nh16 = nh8 * nh8;
        float sp = (specSharp > 1.5) ? (nh16 * nh16) : nh16;
        float f1 = 1.0 - max(dot(N, V), 0.0);
        float f2 = f1 * f1;
        col += vec3(1.0, 0.96, 0.90) * (sp * specAmt * (0.35 + 0.65 * f2 * f2) * ndl);
    }

    if (atmoF > 0.01) {
        float fog = 1.0 - exp(-camDist * 0.000018 * atmoF);
        vec3 fogCol = mix(vec3(0.02, 0.03, 0.06), vec3(0.36, 0.56, 0.80), daySun);
        col = mix(col, fogCol, clamp(fog, 0.0, 0.82));
    }

    outColor = vec4(acesToneMap(col), outAlpha);
}
]=])

file(WRITE "${SHADER_SRC_DIR}/plume.vert" [=[
#version 450

layout(push_constant) uniform PlumePC {
    mat4 mvp;
    vec4 camPos;
    vec4 plumeParams;
} pc;

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec3 inColor;

layout(location = 0) out vec3 fragNormal;
layout(location = 1) out vec3 fragLocalPos;
layout(location = 2) out vec3 fragData;

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragNormal = inNormal;
    fragLocalPos = inPos;
    fragData = inColor;
}
]=])

file(WRITE "${SHADER_SRC_DIR}/plume.frag" [=[
#version 450

layout(push_constant) uniform PlumePC {
    mat4 mvp;
    vec4 camPos;
    vec4 plumeParams; /* x = time, y = throttle, z = pAtm [0..1], w = vacFlare */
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
    float t = pc.plumeParams.x;
    float thr = pc.plumeParams.y;
    float pAtm = clamp(pc.plumeParams.z, 0.0, 1.0);

    vec3 N = normalize(fragNormal);
    vec3 V = normalize(pc.camPos.xyz - fragLocalPos);

    /* Waterfall-style soft Fresnel edge falloff */
    float edge = pow(abs(dot(N, V)), mix(0.95, 2.15, layer));

    /* Multi-frequency supersonic shear-layer turbulence */
    float ang = atan(fragLocalPos.x, fragLocalPos.z);
    float n1 = noise2(vec2(ang * 2.4, axial * 5.2 - t * 22.0));
    float n2 = noise2(vec2(ang * 5.0 + 1.7, axial * 12.0 - t * 38.0));
    float turb = n1 * 0.62 + n2 * 0.38;

    /* Crisp standing Mach shock diamonds near sea level; smooth fade with altitude */
    float freq = mix(14.0, 34.0, pAtm);
    float diamondNode = pow(max(sin(axial * freq - 0.65), 0.0), 8.0);
    float diamonds = diamondNode * pAtm * smoothstep(0.90, 0.06, axial) * (1.0 - layer * 0.72);

    /* Throat glow right under nozzle exit */
    float throatGlow = exp(-axial * 9.5) * (1.0 - layer * 0.5);

    float headFade = smoothstep(0.0, 0.04, axial);
    float tailFade = pow(1.0 - axial, mix(1.15, 2.35, layer));
    float shape = headFade * tailFade * edge * (0.64 + 0.56 * turb);

    /* Sea-level RP-1/LOX incandescent golden-white vs vacuum ionized cyan-violet expansion */
    vec3 slCore   = vec3(2.85, 2.55, 2.15);
    vec3 slMid    = vec3(2.45, 0.96, 0.20);
    vec3 slOuter  = vec3(1.50, 0.30, 0.04);

    vec3 vacCore  = vec3(1.45, 1.95, 3.00);
    vec3 vacMid   = vec3(0.42, 0.68, 2.30);
    vec3 vacOuter = vec3(0.36, 0.16, 1.20);

    vec3 cCore  = mix(vacCore,  slCore,  pAtm);
    vec3 cMid   = mix(vacMid,   slMid,   pAtm);
    vec3 cOuter = mix(vacOuter, slOuter, pAtm);

    vec3 col = mix(cCore, cMid, smoothstep(0.0, 0.52, layer + axial * 0.44));
    col = mix(col, cOuter, smoothstep(0.42, 1.0, layer + axial * 0.48));
    col += mix(vec3(1.1, 1.5, 2.6), vec3(2.9, 2.1, 1.2), pAtm) * (diamonds * 1.85 + throatGlow * 0.95);

    float intensity = shape * (0.35 + 0.90 * thr) * mix(1.08, 0.40, layer) * mix(0.58, 1.05, pAtm);
    outColor = vec4(col * intensity, 1.0);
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

void main() {
    gl_Position = pc.mvp * vec4(inPos, 1.0);
    fragColor = inColor;
    fragLocalPos = inPos;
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

layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    vec3 col = pow(clamp(fragColor, 0.0, 1.0), vec3(2.2)) * pc.tint.rgb;
    if (pc.lightDir.w > 0.5) {
        vec3 L = normalize(pc.lightDir.xyz);
        float proj = dot(fragLocalPos, L);
        float shadow = 1.0;
        if (proj < 0.0) {
            float perp = length(fragLocalPos - L * proj);
            shadow = smoothstep(0.985, 1.020, perp);
        }
        col *= (0.04 + 1.25 * shadow);
        col = acesToneMap(col);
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
    vec4 params;         /* x = coreSharp, y = streak, z = ring, w = time */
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
} pc;

layout(location = 0) in vec2 fragLocal;
layout(location = 0) out vec4 outColor;

void main() {
    float r = length(fragLocal);
    if (r >= 1.0) {
        discard;
    }

    float edgeFade = smoothstep(1.0, 0.05, r);
    float core = exp(-r * r * pc.params.x);
    float halo = exp(-r * 3.4) * 0.42;

    /* Subtle horizontal anamorphic lens flare streak for Sun & intense rocket plume */
    float streak = exp(-abs(fragLocal.y) * 26.0) * exp(-abs(fragLocal.x) * 2.8) * pc.params.y;
    float ring = exp(-pow((r - 0.56) * 14.0, 2.0)) * pc.params.z;

    float glow = (core + halo + streak + ring) * edgeFade * pc.colorIntensity.w;
    outColor = vec4(pc.colorIntensity.rgb * glow, 1.0);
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
        bloom.vert bloom.frag)
        set(SPV_OUT "${SHADER_BIN_DIR}/${SH}.spv")
        compile_spirv("${SHADER_SRC_DIR}/${SH}" "${SPV_OUT}")
        list(APPEND ALL_SPV_FILES "${SPV_OUT}")
    endforeach()

    add_custom_target(orbitsim_shaders ALL DEPENDS ${ALL_SPV_FILES})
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
