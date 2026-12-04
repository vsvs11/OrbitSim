#!/usr/bin/env python3
"""
OrbitSim Stage 6 — Offline SFX WAV Asset Generator (Zero External Dependencies)
Generates 8 high-quality 44.1 kHz 16-bit stereo RIFF/WAVE files in assets/sounds/:
  engine_roar.wav   (4.0s seamless loop)
  wind_maxq.wav     (4.0s seamless loop)
  rcs_hiss.wav      (2.0s seamless loop)
  pyro_stage.wav    (1.1s one-shot)
  chute_open.wav    (1.4s one-shot)
  explosion.wav     (3.2s one-shot)
  tinnitus.wav      (3.0s seamless loop, ~2.82 kHz crash shock ringing)
  ui_click.wav      (0.09s one-shot)

Usage:
  python3 tools/gen_sfx_wav.py [--out assets/sounds]
"""

import argparse
import array
import math
import os
import random
import struct
import wave

SR = 44100
TWO_PI = 2.0 * math.pi


def write_wav_stereo_i16(path, left, right, sr=SR):
    n = min(len(left), len(right))
    peak = 0.0
    for i in range(n):
        a = abs(left[i])
        b = abs(right[i])
        if a > peak:
            peak = a
        if b > peak:
            peak = b
    scale = (0.92 / peak) if peak > 0.92 else 1.0

    pcm = array.array("h")
    for i in range(n):
        sl = max(-1.0, min(1.0, left[i] * scale))
        sr_v = max(-1.0, min(1.0, right[i] * scale))
        pcm.append(int(sl * 32767.0))
        pcm.append(int(sr_v * 32767.0))

    with wave.open(path, "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm.tobytes())
    return os.path.getsize(path)


def make_seamless_loop(left, right, xfade_s=0.35):
    """Crossfades the tail back into the head for click-free infinite looping."""
    n = len(left)
    xf = min(int(SR * xfade_s), n // 4)
    out_n = n - xf
    ol = array.array("f", [0.0]) * out_n
    or_ = array.array("f", [0.0]) * out_n
    for i in range(out_n):
        ol[i] = left[i]
        or_[i] = right[i]
    for i in range(xf):
        t = i / float(xf)
        # Equal-power crossfade
        w_in = math.sin(t * 0.5 * math.pi)
        w_out = math.cos(t * 0.5 * math.pi)
        ol[i] = left[i] * w_in + left[out_n + i] * w_out
        or_[i] = right[i] * w_in + right[out_n + i] * w_out
    return ol, or_


def gen_engine_roar():
    """Deep LFO/SRB rocket roar: sub-rumble + turbulent supersonic crackle (4.0s loop)."""
    rng = random.Random(60101)
    dur = 4.4
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    lp1_l = lp2_l = lp1_r = lp2_r = 0.0
    bp_l = bp_r = 0.0
    a_sub = 0.022
    a_mid = 0.14
    a_crk = 0.36
    crk_l = crk_r = 0.0

    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)

        # Correlated low rumble + decorrelated wide supersonic shear turbulence
        nl = 0.65 * wc + 0.35 * wl
        nr = 0.65 * wc + 0.35 * wr

        lp1_l += a_sub * (nl - lp1_l)
        lp2_l += a_sub * (lp1_l - lp2_l)
        lp1_r += a_sub * (nr - lp1_r)
        lp2_r += a_sub * (lp1_r - lp2_r)

        bp_l += a_mid * (nl - bp_l)
        bp_r += a_mid * (nr - bp_r)

        # Characteristic rocket exhaust acoustic crackle (asymmetric shocklets)
        shock = 1.0 if abs(wc) > 0.91 else 0.25
        crk_l += a_crk * (wl * shock - crk_l)
        crk_r += a_crk * (wr * shock - crk_r)

        # Combustion chamber low harmonics (52 Hz & 87 Hz subtle growl)
        chug = 0.11 * math.sin(TWO_PI * 52.0 * t) + 0.07 * math.sin(TWO_PI * 87.5 * t)
        mod = 0.88 + 0.12 * math.sin(TWO_PI * 3.5 * t)

        sl = math.tanh((lp2_l * 6.8 + (bp_l - lp1_l) * 1.6 + crk_l * 0.42 + chug) * mod) * 0.82
        sr_v = math.tanh((lp2_r * 6.8 + (bp_r - lp1_r) * 1.6 + crk_r * 0.42 + chug) * mod) * 0.82
        left[i] = sl
        right[i] = sr_v

    return make_seamless_loop(left, right, 0.40)


def gen_wind_maxq():
    """Aerodynamic slipstream rushing wind & Max-Q hull vibration (4.0s loop)."""
    rng = random.Random(60102)
    dur = 4.4
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    lp_l = hp_l = lp_r = hp_r = 0.0
    sub_l = sub_r = 0.0
    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)

        gust = 0.78 + 0.22 * math.sin(TWO_PI * 0.5 * t) + 0.10 * math.sin(TWO_PI * 1.25 * t)
        a_hi = 0.08 + 0.05 * gust
        a_lo = 0.015

        lp_l += a_hi * (wl - lp_l)
        hp_l += a_lo * (lp_l - hp_l)
        lp_r += a_hi * (wr - lp_r)
        hp_r += a_lo * (lp_r - hp_r)

        sub_l += 0.012 * (wl - sub_l)
        sub_r += 0.012 * (wr - sub_r)

        left[i] = ((lp_l - hp_l) * 1.85 + sub_l * 2.4) * gust * 0.55
        right[i] = ((lp_r - hp_r) * 1.85 + sub_r * 2.4) * gust * 0.55

    return make_seamless_loop(left, right, 0.40)


def gen_rcs_hiss():
    """Crisp high-pressure cold-gas nitrogen RCS thruster hiss (2.0s loop)."""
    rng = random.Random(60103)
    dur = 2.25
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    lp_l = lp_r = 0.0
    prev_l = prev_r = 0.0
    for i in range(n):
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        # High-pass + gentle air-jet smoothing (3 kHz .. 12 kHz hiss)
        hp_l = wl - prev_l * 0.82
        hp_r = wr - prev_r * 0.82
        prev_l, prev_r = wl, wr
        lp_l += 0.55 * (hp_l - lp_l)
        lp_r += 0.55 * (hp_r - lp_r)
        left[i] = lp_l * 0.48
        right[i] = lp_r * 0.48

    return make_seamless_loop(left, right, 0.25)


def gen_pyro_stage():
    """Pyrotechnic separation bolt crack + metallic clamp clang + gas puff (1.1s)."""
    rng = random.Random(60104)
    n = int(SR * 1.1)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    lp_l = lp_r = 0.0
    for i in range(n):
        t = i / float(SR)
        # Sharp pyro impulse + punchy low thump
        imp = math.exp(-t * 48.0) * math.sin(TWO_PI * (145.0 * math.exp(-t * 6.0)) * t)
        # Metallic latch ring (inharmonic steel modes)
        clang = math.exp(-t * 11.0) * (
            0.35 * math.sin(TWO_PI * 740.0 * t)
            + 0.22 * math.sin(TWO_PI * 1195.0 * t)
            + 0.14 * math.sin(TWO_PI * 1890.0 * t)
        )
        # Expanding nitrogen puff
        puff_env = math.exp(-t * 4.5) * min(1.0, t / 0.008)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        lp_l += 0.24 * (wl - lp_l)
        lp_r += 0.24 * (wr - lp_r)

        left[i] = math.tanh(imp * 1.1 + clang * 0.55 + lp_l * puff_env * 1.15) * 0.85
        right[i] = math.tanh(imp * 1.1 + clang * 0.55 + lp_r * puff_env * 1.15) * 0.85

    return left, right


def gen_chute_open():
    """Parachute mortar pop + billowing nylon canopy inflation snap (1.4s)."""
    rng = random.Random(60105)
    n = int(SR * 1.4)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    lp_l = lp_r = 0.0
    for i in range(n):
        t = i / float(SR)
        # 1. Mortar ejection thump at t=0.0s
        mortar = math.exp(-t * 28.0) * math.sin(TWO_PI * 95.0 * t) * 0.75
        # 2. Nylon canopy billow & shock snap peaking around t=0.22s
        dt_snap = t - 0.22
        snap_env = math.exp(-((dt_snap / 0.14) ** 2)) if dt_snap < 0.0 else math.exp(-dt_snap * 3.8)
        flutter = 0.75 + 0.25 * math.sin(TWO_PI * 14.0 * t)

        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        lp_l += 0.16 * (wl - lp_l)
        lp_r += 0.16 * (wr - lp_r)

        whip = math.exp(-((t - 0.24) / 0.025) ** 2) * math.sin(TWO_PI * 62.0 * t) * 0.65
        left[i] = math.tanh(mortar + whip + lp_l * snap_env * flutter * 2.0) * 0.82
        right[i] = math.tanh(mortar + whip + lp_r * snap_env * flutter * 2.0) * 0.82

    return left, right


def gen_explosion():
    """Catastrophic rocket impact explosion: shockwave crack + deep sub-boom + debris tail (3.2s)."""
    rng = random.Random(60106)
    n = int(SR * 3.2)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    lp1_l = lp2_l = lp1_r = lp2_r = 0.0
    crk_l = crk_r = 0.0
    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)

        # Initial blinding white-noise shockwave transient (0..60 ms)
        shock_env = math.exp(-t * 24.0)
        # Massive falling sub-bass pressure wave (78 Hz -> 24 Hz)
        sub_f = 24.0 + 54.0 * math.exp(-t * 3.8)
        sub = math.sin(TWO_PI * sub_f * t) * math.exp(-t * 1.45)

        # Deep rumbling fireball & falling burning debris crackle
        fire_env = math.exp(-t * 0.95) * min(1.0, t / 0.015)
        nl = 0.55 * wc + 0.45 * wl
        nr = 0.55 * wc + 0.45 * wr
        lp1_l += 0.028 * (nl - lp1_l)
        lp2_l += 0.028 * (lp1_l - lp2_l)
        lp1_r += 0.028 * (nr - lp1_r)
        lp2_r += 0.028 * (lp1_r - lp2_r)

        spark = 1.0 if abs(wl) > 0.965 else 0.0
        crk_l += 0.35 * (wl * spark * 2.5 - crk_l)
        crk_r += 0.35 * (wr * spark * 2.5 - crk_r)

        sl = math.tanh(wc * shock_env * 1.4 + sub * 1.15 + lp2_l * fire_env * 9.0 + crk_l * fire_env) * 0.92
        sr_v = math.tanh(wc * shock_env * 1.4 + sub * 1.15 + lp2_r * fire_env * 9.0 + crk_r * fire_env) * 0.92
        left[i] = sl
        right[i] = sr_v

    return left, right


def gen_tinnitus():
    """Post-crash shock ear-ringing (~2.82 kHz pure tone + subtle stereo beat + muffled air, 3.0s loop)."""
    rng = random.Random(60107)
    dur = 3.0
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    # Exact integer cycles in 3.0s for mathematically seamless zero-click loop
    f_l = 2820.0
    f_r = 2821.0
    f_hi = 5640.0
    lp_l = lp_r = 0.0

    for i in range(n):
        t = i / float(SR)
        # Slow subtle pressure shimmer (1 cycle / 3.0 s)
        shimmer = 0.88 + 0.12 * math.sin(TWO_PI * (1.0 / dur) * t)
        tone_l = math.sin(TWO_PI * f_l * t) * 0.42 + math.sin(TWO_PI * f_hi * t) * 0.045
        tone_r = math.sin(TWO_PI * f_r * t) * 0.42 + math.sin(TWO_PI * f_hi * t) * 0.045

        # Very faint muffled concussive head pressure noise
        lp_l += 0.008 * (rng.uniform(-1.0, 1.0) - lp_l)
        lp_r += 0.008 * (rng.uniform(-1.0, 1.0) - lp_r)

        left[i] = tone_l * shimmer + lp_l * 0.35
        right[i] = tone_r * shimmer + lp_r * 0.35

    return left, right


def gen_ui_click():
    """Crisp cockpit tactile switch click (0.09s one-shot)."""
    n = int(SR * 0.09)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n
    for i in range(n):
        t = i / float(SR)
        env = math.exp(-t * 95.0)
        s = (math.sin(TWO_PI * 1650.0 * t) * 0.65 + math.sin(TWO_PI * 3320.0 * t) * 0.35) * env * 0.60
        left[i] = s
        right[i] = s
    return left, right


def main():
    ap = argparse.ArgumentParser(description="Generate OrbitSim SFX WAV assets")
    ap.add_argument("--out", default="assets/sounds", help="Output directory for WAV files")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    jobs = [
        ("engine_roar.wav", gen_engine_roar),
        ("wind_maxq.wav",   gen_wind_maxq),
        ("rcs_hiss.wav",    gen_rcs_hiss),
        ("pyro_stage.wav",  gen_pyro_stage),
        ("chute_open.wav",  gen_chute_open),
        ("explosion.wav",   gen_explosion),
        ("tinnitus.wav",    gen_tinnitus),
        ("ui_click.wav",    gen_ui_click),
    ]
    print(f"[gen_sfx_wav] Generating {len(jobs)} stereo 44.1kHz PCM16 WAV files into {args.out}/ ...")
    for fname, fn in jobs:
        l_ch, r_ch = fn()
        out_p = os.path.join(args.out, fname)
        sz = write_wav_stereo_i16(out_p, l_ch, r_ch)
        print(f"  OK  {fname:18s} -> {len(l_ch)/SR:4.2f}s  ({sz/1024.0:6.1f} KB)")
    print("[gen_sfx_wav] Done!")


if __name__ == "__main__":
    main()
