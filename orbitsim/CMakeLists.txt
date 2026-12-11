cmake_minimum_required(VERSION 3.16)
project(OrbitSim VERSION 0.6.0 LANGUAGES C)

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
        outColor = vec4(acesToneMap(core + rim), 1.0);
        return;
    }

    vec4 albSpec = texture(uAlbedoSpec, fragUV);
    vec4 normAux = texture(uNormalAux, fragUV);
    vec3 L = normalize(pc.lightDir.xyz);
    float rawNdl = dot(N, L);

    vec3 albedo = albSpec.rgb * albSpec.rgb;
    float specMask = albSpec.a;
    vec3 Nb = N;

    bool isEarth = (pc.camPos.w < -0.5);
    bool isGas   = (pc.camPos.w < -0.1 && pc.camPos.w > -0.45);
    bool isIo    = (pc.camPos.w > 0.15 && pc.camPos.w < 0.40);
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

    float cloudShadow = 1.0;
    if (isEarth && pc.auxParams.w > 0.01 && rawNdl > -0.05) {
        float cCov = texture(uNormalAux, fragUV + vec2(0.0018, 0.0009)).b;
        cloudShadow = 1.0 - smoothstep(0.24, 0.76, cCov) * 0.34;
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

    float spec = 0.0;
    if (specMask > 0.01 && rawNdl > 0.0) {
        vec3 H = normalize(L + V);
        float nh = max(dot(Nb, H), 0.0);
        float nh2 = nh * nh;
        float nh4 = nh2 * nh2;
        float nh8 = nh4 * nh4;
        float nh16 = nh8 * nh8;
        float nh32 = nh16 * nh16;
        float specLobe = isOcean ? (nh32 * nh32) : (nh16 * nh8);
        float specAmt  = isOcean ? 1.35 : 0.38;
        float f1 = 1.0 - max(dot(Nb, V), 0.0);
        float f2 = f1 * f1;
        float fresnel = f2 * f2;
        spec = specLobe * specMask * specAmt * (0.35 + 0.65 * fresnel) * rawNdl * cloudShadow;
    }

    vec3 surfCol = albedo * (ambient + diffuse * sunLight * cloudShadow) + vec3(1.0, 0.96, 0.90) * spec;

    float nightVal = normAux.a;
    if (pc.auxParams.w > 0.005 && nightVal > 0.01 && (rawNdl < 0.07 || isIo)) {
        float nightFactor = smoothstep(0.06, -0.16, rawNdl);
        if (isIo) {
            float glowMask = mix(nightFactor, 1.0, 0.45);
            surfCol += vec3(1.75, 0.26, 0.03) * nightVal * glowMask * pc.auxParams.w;
        } else if (nightFactor > 0.01) {
            vec2 cUV = vec2(fragUV.x * 2.0, fragUV.y);
            vec2 gBig = cUV * 640.0;
            vec2 cellBig = floor(gBig);
            vec2 fBig = fract(gBig) - 0.5;
            float h1 = fastHash21(cellBig);
            float h2 = fastHash21(cellBig + vec2(17.3, 9.7));
            vec2 offBig = (vec2(h1, h2) - 0.5) * 0.56;
            float cityDot = smoothstep(0.30, 0.04, length(fBig - offBig)) * step(0.40, h1);
            float density = smoothstep(0.03, 0.78, nightVal);
            float sparkle = cityDot * 1.45 + nightVal * 0.52;
            vec3 cityTint = mix(vec3(1.42, 0.76, 0.22), vec3(1.58, 1.28, 0.86), smoothstep(0.65, 1.45, sparkle) * h2);
            surfCol += cityTint * (sparkle * density + nightVal * 0.12) * nightFactor * pc.auxParams.w;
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

        vec3 baseAtmo = mix(pc.atmoTint.rgb * 0.92, vec3(0.20, 0.52, 1.00), isBlue);
        vec3 limbCol  = mix(baseAtmo, vec3(0.76, 0.34, 0.14), clamp(termBand * 0.40, 0.0, 0.45)) * ecMul;

        float veilAmt = clamp((0.05 + broadScatter * 0.38 + rimPow * 0.56) * dayAtmo * min(atmoStr, 1.0), 0.0, 0.75);
        surfCol = mix(surfCol, limbCol * 0.82, veilAmt * 0.56);
        surfCol += limbCol * (rimPow * (0.48 + 0.34 * isBlue) * dayAtmo * atmoStr);
        surfCol += vec3(0.22, 0.075, 0.015) * (termBand * (0.04 + 0.32 * h2) * atmoStr * isBlue) * ecMul;

        if (camAltR < 0.015) {
            float lowW = 1.0 - smoothstep(0.002, 0.015, camAltR);
            float patchMist = clamp(1.0 - exp(-camDistR * 16.0), 0.0, 0.78) * lowW * dayAtmo;
            vec3 skyMist = mix(vec3(0.02, 0.03, 0.06), mix(vec3(0.58, 0.30, 0.15), vec3(0.36, 0.56, 0.80), isBlue), dayAtmo);
            surfCol = mix(surfCol, skyMist, patchMist * min(atmoStr, 1.0));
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

void main() {
    vec2 cUV = vec2(fragUV.x + pc.auxParams.x, fragUV.y);
    float macroCloud = texture(uNormalAux, cUV).b;
    if (macroCloud < 0.06) {
        outColor = vec4(0.0);
        return;
    }

    float wisp = texture(uDetailEarth, vec2(cUV.x * 14.0, cUV.y * 7.0)).a;
    float alpha = smoothstep(0.14, 0.76, macroCloud * 0.90 + wisp * 0.30 - 0.12) * pc.auxParams.y;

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
    float diff = smoothstep(-0.14, 0.74, rawNdl);
    float tb = (rawNdl - 0.015) * 12.5;
    float termBand = exp(-(tb * tb));
    float fs = max(dot(-V, L), 0.0);
    float fs2 = fs * fs;
    float forwardScatter = (fs2 * fs2) * 0.32 * smoothstep(-0.1, 0.3, rawNdl);

    vec3 dayTint = vec3(1.18, 1.19, 1.22) + vec3(0.26, 0.095, 0.020) * termBand;
    vec3 cloudCol = dayTint * (pc.lightDir.w * 0.55 + diff * 0.94 + forwardScatter);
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
    float bRay = dot(ro, rd);

    /* Solar corona */
    if (rOuter > 1.10) {
        float closest = (bRay < 0.0) ? length(ro - rd * bRay) : camDist;
        float radial = clamp((closest - 1.0) / max(rOuter - 1.0, 0.01), 0.0, 1.0);
        float glow = exp(-radial * 4.5) * (1.0 - radial);
        vec3 corona = mix(pc.mieParams.rgb, pc.rayleigh.rgb, radial) * glow * pc.mieParams.w * 1.15;
        vec3 mapped = acesToneMap(corona);
        float a = clamp(max(mapped.r, max(mapped.g, mapped.b)), 0.0, 1.0);
        outColor = vec4(mapped, a);
        return;
    }

    float segLen = t1 - t0;
    if (segLen <= 1e-6) {
        outColor = vec4(0.0);
        return;
    }

    /* Hardware Early-Z already rejected the planet disc; run clean 3-step scatter on sky & orbital limb halo */
    const int STEPS = 3;
    float atmoThick = max(rOuter - 1.0, 0.005);
    float invH = 1.0 / max(pc.rayleigh.w * atmoThick, 0.0005);
    float invHM = invH * 2.85;
    float stepLen = segLen / float(STEPS);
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

    for (int i = 0; i < STEPS; ++i) {
        float frac = (float(i) + 0.5) * (1.0 / float(STEPS));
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
        float sw = (muSun - 0.008) * 12.5;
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
        float termMix = avgSunset * smoothstep(0.45, 2.8, optR);
        scatter = scatter * mix(vec3(1.0), vec3(1.14, 0.68, 0.36), termMix * 0.42) +
                  vec3(0.26, 0.085, 0.018) * termMix * 0.30 * pc.mieParams.w;
    }

    float lum = dot(scatter, vec3(0.2126, 0.7152, 0.0722));
    float alpha = clamp(1.0 - exp(-lum * 3.00), 0.0, 0.98);
    outColor = vec4(acesToneMap(scatter), alpha);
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

    int objIdx = (pc.camPos.w > 0.5 && pc.camPos.w < 1.5) ? 1 : 0;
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

float evalShadowAdaptive(vec4 sc, float ndl, float camDist) {
    if (pc.fxParams.y < 0.5) {
        return 1.0;
    }
    if (pc.camPos.w > 0.5 && dot(fragLocalPos.xz, fragLocalPos.xz) > 36000.0) {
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

    if (fragTangent.w < -3.8) {
        /* Planetary Bedrock / Regolith / Cryo-Ice / Volcanic Boulder (rim blocks & flying 6-DOF rocks!) */
        isMatteGround = true;
        int stype = (pc.camPos.w > 1.5) ? int(floor(pc.camPos.w - 1.5))
                                        : int(floor(-fragTangent.w - 4.5 + 0.5));
        float n1 = vnoise2(fragLocalPos.xz * 4.5 + fragLocalPos.xy * 3.1);
        float n2 = vnoise2(fragLocalPos.yz * 11.0 + vec2(1.7, 3.3));
        float rockRough = 0.92;
        if (stype == 4) {
            baseCol = mix(vec3(0.11, 0.046, 0.024), vec3(0.42, 0.18, 0.075), n1) * (0.75 + 0.50 * n2);
        } else if (stype == 7) {
            baseCol = mix(vec3(0.24, 0.44, 0.58), vec3(0.76, 0.86, 0.94), n1 * 0.7 + n2 * 0.3);
            rockRough = 0.24;
        } else if (stype == 6) {
            baseCol = mix(vec3(0.05, 0.04, 0.03), vec3(0.68, 0.52, 0.10), smoothstep(0.35, 0.82, n1));
            float crack = smoothstep(0.72, 0.94, n2);
            emissive += vec3(2.6, 0.42, 0.04) * crack * (0.45 + 0.55 * pc.lightDir.w);
        } else if (stype == 3) {
            baseCol = mix(vec3(0.08, 0.075, 0.068), vec3(0.22, 0.21, 0.19), n1) * (0.76 + 0.48 * n2);
        } else if (stype == 2) {
            baseCol = mix(vec3(0.12, 0.07, 0.03), vec3(0.34, 0.20, 0.09), n1) * (0.78 + 0.44 * n2);
        } else {
            baseCol = mix(vec3(0.065, 0.064, 0.062), vec3(0.26, 0.255, 0.248), n1) * (0.72 + 0.56 * n2);
        }
        nMap = normalize(vec3((n1 - 0.5) * 0.65, (n2 - 0.5) * 0.65, 1.0));
        ormSample = vec4(0.78 + 0.22 * n1, rockRough, 0.0, 0.0);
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
    float daySun = smoothstep(-0.18, 0.28, dot(U, L)) * uShadow.eclipseLight.w;

    int cStype = (pc.camPos.w > 1.5) ? int(floor(pc.camPos.w - 1.5))
                                     : ((fragTangent.w < -3.8) ? int(floor(-fragTangent.w - 4.5 + 0.5)) : 3);
    vec3 skyDay = (cStype == 4) ? vec3(0.22, 0.105, 0.050)
                : ((cStype == 2) ? vec3(0.32, 0.21, 0.08) : vec3(0.18, 0.34, 0.62));
    vec3 gndDay = (cStype == 4) ? vec3(0.10, 0.045, 0.022) : vec3(0.12, 0.14, 0.09);
    vec3 vacSky = isMatteGround ? vec3(0.004, 0.004, 0.005) : vec3(0.008, 0.011, 0.018);
    vec3 vacGnd = isMatteGround ? vec3(0.002, 0.002, 0.003) : (vec3(0.095, 0.175, 0.320) * daySun);
    vec3 skyAmb = mix(vacSky, skyDay * daySun, atmoF);
    vec3 gndAmb = mix(vacGnd, gndDay * daySun, atmoF);
    vec3 hemiAmb = mix(gndAmb, skyAmb, upDot);
    vec3 sunRadiance = vec3(3.15, 3.02, 2.82) * uShadow.eclipseLight.rgb;

    vec3 col;
    if (isMatteGround) {
        vec3 direct = (baseCol / PI) * sunRadiance * ndl * shadow;
        vec3 ambient = baseCol * hemiAmb * ao;
        col = direct + ambient + emissive;
    } else {
        /* Tactile KSP-Restock micro-grain weathering & roughness modulation (eliminates plastic look!) */
        float microG = vnoise2(fragLocalPos.xy * 11.5 + fragLocalPos.xz * 7.3);
        float effRough = clamp(roughness + (microG - 0.5) * 0.09, 0.08, 0.96);
        float microAo  = ao * (0.93 + 0.09 * microG);

        vec3 H = normalize(L + V);
        float ndh = max(dot(N, H), 0.0);
        float hdv = max(dot(H, V), 0.0);

        vec3 F0 = mix(vec3(0.032), baseCol, metallic);
        float D = distGGX(ndh, effRough);
        float k = ((effRough + 1.0) * (effRough + 1.0)) * 0.125;
        float G = geomSchlick(ndv, k) * geomSchlick(ndl, k);
        vec3 F = fresnelSchlick(hdv, F0);

        /* Softly dampen direct specular on matte painted surfaces so broad highlights stay natural */
        float specEnergy = mix(0.68, 1.0, metallic) * (1.0 - 0.35 * effRough * effRough);
        vec3 specBRDF = ((D * G * F) / max(4.0 * ndv * ndl, 0.001)) * specEnergy;
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        vec3 direct = (kD * baseCol / PI + specBRDF) * sunRadiance * ndl * shadow;

        /* Roughness-aware Fresnel & quadratic IBL attenuation -> ZERO fake plastic rim on matte parts! */
        vec3 R = reflect(-V, N);
        float rUp = dot(R, U) * 0.5 + 0.5;
        float rHorizon = smoothstep(0.28, 0.74, rUp);
        vec3 envRefl = mix(gndAmb * 1.10, skyAmb * 1.45, rHorizon);
        vec3 Fenv = fresnelSchlickRoughness(ndv, F0, effRough);
        float envSpecAtten = (1.0 - effRough) * (1.0 - effRough);
        vec3 kD_env = (vec3(1.0) - Fenv) * (1.0 - metallic);
        vec3 ambient = (kD_env * baseCol * (hemiAmb * 1.12) + Fenv * envRefl * envSpecAtten) * microAo;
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
        float fog = 1.0 - exp(-camDist * 0.000022 * atmoF);
        vec3 fogDay = (cStype == 4) ? vec3(0.60, 0.31, 0.16)
                    : ((cStype == 2) ? vec3(0.68, 0.46, 0.18) : vec3(0.36, 0.56, 0.80));
        vec3 fogCol = mix(vec3(0.018, 0.020, 0.032), fogDay, daySun);
        col = mix(col, fogCol, clamp(fog, 0.0, 0.72));
    }

    outColor = vec4(acesToneMap(col), outAlpha);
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

/* Crisp 4-tap PCF rocket/debris shadow directly on Moon, Mars & Earth 3D craters! */
float evalTerrainShadow(vec4 sc, float ndl) {
    if (uShadow.plumeLightVes.w < 0.5 || ndl <= 0.01) return 1.0;
    vec3 proj = sc.xyz / max(sc.w, 1e-5);
    if (proj.x <= 0.002 || proj.x >= 0.998 || proj.y <= 0.002 || proj.y >= 0.998 || proj.z <= 0.0 || proj.z >= 1.0) {
        return 1.0;
    }
    float edge = min(min(proj.x, 1.0 - proj.x), min(proj.y, 1.0 - proj.y));
    float fade = smoothstep(0.0, 0.07, edge);
    float bias = max(0.0026 * (1.0 - ndl), 0.00075);
    float d = proj.z - bias;
    vec2 h = vec2(uShadow.plumeColor.w * 0.70);
    float s0 = texture(uShadowMap, vec3(proj.xy + vec2(-h.x, -h.y), d));
    float s1 = texture(uShadowMap, vec3(proj.xy + vec2( h.x, -h.y), d));
    float s2 = texture(uShadowMap, vec3(proj.xy + vec2(-h.x,  h.y), d));
    float s3 = texture(uShadowMap, vec3(proj.xy + vec2( h.x,  h.y), d));
    return mix(1.0, (s0 + s1 + s2 + s3) * 0.25, fade);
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

    vec2 uvA = (pPlan + aWarp * 1450.0) * (1.0 / 26214.4);
    vec2 uvB = (ROT_37  * (pPlan - aWarp * 360.0)) * (1.0 / 6553.6);
    vec2 uvC = (ROT_M23 * (pPlan + aWarp * 85.0))  * (1.0 / 1310.72);

    vec4 dA = (wA > 0.01) ? texture(uTerrainMacro,  uvA) : vec4(0.5);
    vec4 dB = (wB > 0.01) ? texture(uTerrainMacro,  uvB) : vec4(0.5);
    vec4 dC = (wC > 0.01) ? texture(uTerrainDetail, uvC) : vec4(0.5);
    vec4 dD = (wD > 0.01) ? texture(uTerrainDetail, (ROT_61 * pPlan) * (1.0 / 192.0)) : vec4(0.5);
    vec4 dE = (wE > 0.01) ? texture(uTerrainDetail, pPlan * (1.0 / 22.0))             : vec4(0.5);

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
    vec2 gE = (dE.rg * 2.0 - 1.0) * wE;

    /* Normalized blend of height & albedo across currently active octaves */
    float wSum = max(wA * 0.45 + wB * 0.55 + wC * 0.50 + wD * 0.40 + wE * 0.30, 0.01);
    float hAvg = (dA.b * wA * 0.45 + dB.b * wB * 0.55 + dC.b * wC * 0.50 + dD.b * wD * 0.40 + dE.b * wE * 0.30) / wSum;
    float aAvg = (dA.a * wA * 0.45 + dB.a * wB * 0.55 + dC.a * wC * 0.50 + dD.a * wD * 0.40 + dE.a * wE * 0.30) / wSum;

    vec2 gradUV = vec2(0.0);
    float microAO = mix(0.76, 1.12, hAvg);
    vec3 baseCol;
    vec3 emissive = vec3(0.0);
    float specAmt = 0.0;
    float specSharp = 0.0;
    bool isVacuumDust = false;

    if (surfType == 3) {
        if (elevM < -9999.0) {
            float wDepth = max(-elevM - 10000.0, 0.0);
            float depthN = clamp(wDepth / 900.0, 0.0, 1.0);
            vec2 tShift = vec2(pc.fxParams.x * 0.025, -pc.fxParams.x * 0.016);
            vec4 wv = texture(uTerrainDetail, pPlan * (1.0 / 96.0) + tShift);
            baseCol = mix(vec3(0.016, 0.115, 0.215), vec3(0.005, 0.028, 0.095), smoothstep(0.02, 0.65, depthN))
                      * (0.88 + 0.24 * wv.a);
            float foam = smoothstep(14.0, 0.5, wDepth) * smoothstep(0.56, 0.84, wv.a);
            baseCol = mix(baseCol, vec3(0.68, 0.76, 0.82), foam * 0.50);
            gradUV = (wv.rg * 2.0 - 1.0) * 0.22;
            specAmt = 0.72;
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
        baseCol = mix(vec3(0.56, 0.64, 0.72), vec3(0.24, 0.13, 0.08), crW) * (0.78 + 0.44 * aAvg);
        gradUV = gA * 0.30 + gB * 0.36 + gC * 0.40 + gD * 0.42;
        specAmt = mix(0.28, 0.04, crW);
        specSharp = 1.0;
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
    float craftShadow = evalTerrainShadow(fragShadowCoord, max(rawNdl, 0.0));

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
        vec3 skyAmb, gndAmb;
        if (surfType == 4) {
            skyAmb = vec3(0.22, 0.105, 0.050) * daySun;
            gndAmb = vec3(0.10, 0.045, 0.022) * daySun;
        } else if (surfType == 2) {
            skyAmb = vec3(0.32, 0.21, 0.08) * daySun;
            gndAmb = vec3(0.14, 0.09, 0.04) * daySun;
        } else {
            skyAmb = mix(vec3(0.006, 0.009, 0.014), vec3(0.18, 0.34, 0.62) * daySun, atmoF);
            gndAmb = mix(vec3(0.012, 0.014, 0.016), vec3(0.11, 0.13, 0.09) * daySun, atmoF);
        }
        vec3 hemiAmb = mix(gndAmb, skyAmb, dot(N, U) * 0.5 + 0.5);
        float totalShadow = smoothstep(-0.04, 0.06, rawNdl) * mix(0.24, 1.0, sunVis * microShadow) * craftShadow;
        col = baseCol * ((vec3(3.20, 3.06, 2.86) * uShadow.eclipseLight.rgb) * (ndl * totalShadow * INV_PI) * microAO + hemiAmb * microAO) + emissive;
    }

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
        col += vec3(1.0, 0.96, 0.90) * (sp * specAmt * (0.35 + 0.65 * f2 * f2) * ndl * sunVis);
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

    if (atmoF > 0.01) {
        float fogK = (surfType == 4) ? 0.000014 : ((surfType == 2) ? 0.000055 : 0.000018);
        float fog = 1.0 - exp(-camDist * fogK * atmoF);
        vec3 fogDay = (surfType == 4) ? vec3(0.60, 0.31, 0.16)
                    : ((surfType == 2) ? vec3(0.68, 0.46, 0.18)
                                       : vec3(0.36, 0.56, 0.80));
        vec3 fogNight = (surfType == 4) ? vec3(0.018, 0.010, 0.008) : vec3(0.018, 0.028, 0.055);
        vec3 fogCol = mix(fogNight, fogDay, daySun);
        col = mix(col, fogCol, clamp(fog, 0.0, (surfType == 4) ? 0.62 : 0.82));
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

    float headFade = 0.62 + 0.38 * smoothstep(0.0, 0.010, axial);
    float tailFade = pow(1.0 - axial, mix(1.15, 2.35, layer));
    float shape = headFade * tailFade * edge * (0.64 + 0.56 * turb);

    bool isSRB = (pc.camPos.w < 0.0);

    /* Authentic rocket exhaust spectra:
     *   - SRB: blinding white-yellow aluminum-oxide core + fiery amber skirt
     *   - Sea-level RP-1/LOX: incandescent white-gold throat + vivid Mach diamonds + orange-red outer shear
     *   - Vacuum hydrolox/hypergolic: translucent wide blue-violet/white ionized bell */
    vec3 slCore   = isSRB ? vec3(3.60, 3.20, 2.55) : vec3(3.10, 2.65, 2.05);
    vec3 slMid    = isSRB ? vec3(2.90, 1.55, 0.38) : vec3(2.55, 0.96, 0.18);
    vec3 slOuter  = isSRB ? vec3(1.90, 0.55, 0.08) : vec3(1.60, 0.28, 0.03);

    vec3 vacCore  = vec3(1.75, 2.15, 3.10);
    vec3 vacMid   = vec3(0.52, 0.78, 2.40);
    vec3 vacOuter = vec3(0.42, 0.18, 1.30);

    float specMix = isSRB ? max(pAtm, 0.85) : pAtm;
    vec3 cCore  = mix(vacCore,  slCore,  specMix);
    vec3 cMid   = mix(vacMid,   slMid,   specMix);
    vec3 cOuter = mix(vacOuter, slOuter, specMix);

    /* Smooth radial silhouette + high-frequency supersonic shear flicker */
    float coreT = smoothstep(0.0, 0.48, layer + axial * 0.42);
    float outT  = smoothstep(0.38, 0.96, layer + axial * 0.46);
    vec3 col = mix(cCore, cMid, coreT);
    col = mix(col, cOuter, outT);
    float dBoost = isSRB ? 0.65 : 2.15;
    col += mix(vec3(1.2, 1.6, 2.7), vec3(3.2, 2.3, 1.25), specMix) * (diamonds * dBoost + throatGlow * 1.15);

    float intensity = shape * (0.38 + 0.95 * thr) * mix(1.12, 0.36, layer) * mix(0.60, 1.12, specMix);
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
        vec3 litCol = acesToneMap(baseLin * wrapLit * densityShade * 1.15);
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

    /* Standard Unlit Solid / Lines / Saturn Rings / Orion IVA Emissives */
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
        float core      = exp(-r * r * pc.params.x) * 1.45;
        float innerGlow = exp(-r * mix(6.5, 3.2, atmoHaze)) * mix(0.55, 0.92, atmoHaze);
        float outerVeil = exp(-r * mix(3.2, 1.65, atmoHaze)) * mix(0.18, 0.52, atmoHaze);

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
