#!/usr/bin/env python3
"""
OrbitSim Stage 6.5 — KSP / SFS Grade Offline SFX WAV Generator
Generates 8 detailed 44.1 kHz 16-bit stereo RIFF/WAVE files in assets/sounds/:
  engine_roar.wav   (5.0s seamless loop: deep rocket sub-rumble + nozzle formant + Mach crackle)
  wind_maxq.wav     (4.5s seamless loop: transonic slipstream gusts + fairing whistle + buffet)
  rcs_hiss.wav      (2.4s seamless loop: pressurized cold-gas N2 jet + nozzle cavity shimmer)
  pyro_stage.wav    (1.35s one-shot: KSP-style decoupler bolt crack + latch clunk + pneumatic push)
  chute_open.wav    (1.80s one-shot: mortar pop -> line stretch -> canopy snap boom -> cloth flutter)
  explosion.wav     (3.60s one-shot: supersonic crack + sub-bass shockwave + RUD fireball + debris)
  tinnitus.wav      (3.20s seamless loop: muffled concussion throb + smooth binaural ear-ringing)
  ui_click.wav      (0.075s one-shot: crisp mechanical avionics micro-switch click)

Zero external dependencies (pure Python stdlib, runs fast on ARM / x86 / CI).
Usage:
  python3 orbitsim/tools/gen_sfx_wav.py [--out assets/sounds]
"""

import argparse
import array
import math
import os
import random
import wave

SR = 44100
TWO_PI = 2.0 * math.pi


def write_wav_stereo_i16(path, left, right, sr=SR, target_peak=0.92):
    n = min(len(left), len(right))
    peak = 0.0
    for i in range(n):
        a = abs(left[i])
        b = abs(right[i])
        if a > peak:
            peak = a
        if b > peak:
            peak = b
    scale = (target_peak / peak) if peak > 1e-6 else 1.0

    pcm = array.array("h")
    for i in range(n):
        sl = left[i] * scale
        sr_v = right[i] * scale
        if sl > 1.0:
            sl = 1.0
        elif sl < -1.0:
            sl = -1.0
        if sr_v > 1.0:
            sr_v = 1.0
        elif sr_v < -1.0:
            sr_v = -1.0
        pcm.append(int(sl * 32767.0))
        pcm.append(int(sr_v * 32767.0))

    with wave.open(path, "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm.tobytes())
    return os.path.getsize(path)


def make_seamless_loop(left, right, xfade_s=0.45):
    """Equal-power tail-to-head crossfade + DC offset removal for click-free infinite loops."""
    n = len(left)
    xf = min(int(SR * xfade_s), n // 4)
    out_n = n - xf
    ol = array.array("f", [0.0]) * out_n
    or_ = array.array("f", [0.0]) * out_n

    mean_l = 0.0
    mean_r = 0.0
    for i in range(out_n):
        ol[i] = left[i]
        or_[i] = right[i]

    half_pi = 0.5 * math.pi
    inv_xf = 1.0 / float(xf)
    for i in range(xf):
        t = i * inv_xf
        w_in = math.sin(t * half_pi)
        w_out = math.cos(t * half_pi)
        ol[i] = left[i] * w_in + left[out_n + i] * w_out
        or_[i] = right[i] * w_in + right[out_n + i] * w_out

    for i in range(out_n):
        mean_l += ol[i]
        mean_r += or_[i]
    mean_l /= float(out_n)
    mean_r /= float(out_n)
    for i in range(out_n):
        ol[i] -= mean_l
        or_[i] -= mean_r
    return ol, or_


def svf_f(freq_hz):
    """Chamberlin State-Variable Filter frequency coefficient (stable up to ~11 kHz at 44.1k)."""
    return 2.0 * math.sin(math.pi * min(freq_hz, 10500.0) / float(SR))


def gen_engine_roar():
    """
    KSP Mainsail / SFS Heavy Liquid Rocket Roar (5.0s seamless loop):
      1. Deep chest-shaking sub-bass rumble (28..95 Hz) with organic combustion breathing
      2. Dual-formant nozzle bell roar (165 Hz + 390 Hz resonant body)
      3. Authentic supersonic rocket acoustic crackle (positive-skewed N-wave micro-shocks!)
      4. Wide stereo turbulent exhaust shear air (1.8..6.5 kHz)
    """
    rng = random.Random(65001)
    dur = 5.55
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    # Dual SVF states for nozzle formants + sub LP + crackle shaping
    f_sub = svf_f(82.0)
    q_sub = 0.85
    sub_lp_l = sub_bp_l = sub_lp_r = sub_bp_r = 0.0

    f_f1 = svf_f(175.0)
    q_f1 = 0.52
    f1_lp_l = f1_bp_l = f1_lp_r = f1_bp_r = 0.0

    f_f2 = svf_f(410.0)
    q_f2 = 0.58
    f2_lp_l = f2_bp_l = f2_lp_r = f2_bp_r = 0.0

    f_hi = svf_f(2850.0)
    q_hi = 0.72
    hi_lp_l = hi_bp_l = hi_lp_r = hi_bp_r = 0.0

    # Pink-ish running noise state + stochastic N-wave crackle state
    pk_l = pk_r = pk_c = 0.0
    crk_env_l = crk_env_r = 0.0
    crk_pol_l = crk_pol_r = 1.0
    crk_lp_l = crk_lp_r = 0.0

    # Slow organic combustion turbulence LFO (random walk LP)
    lfo1 = lfo2 = 0.0

    for i in range(n):
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)

        # Warm pink-tilted turbulent core
        pk_c = pk_c * 0.86 + wc * 0.28
        pk_l = pk_l * 0.82 + wl * 0.30
        pk_r = pk_r * 0.82 + wr * 0.30
        nl = pk_c * 0.68 + pk_l * 0.32
        nr = pk_c * 0.68 + pk_r * 0.32

        # Organic combustion chamber breathing (no robotic sine wave!)
        lfo1 += 0.00045 * (wc - lfo1)
        lfo2 += 0.00140 * (wl - lfo2)
        breath = 0.86 + 0.38 * lfo1 + 0.22 * lfo2

        # 1. Sub-bass chest rumble (SVF LP @ 82 Hz)
        sub_hp_l = nl - sub_lp_l - q_sub * sub_bp_l
        sub_bp_l += f_sub * sub_hp_l
        sub_lp_l += f_sub * sub_bp_l

        sub_hp_r = nr - sub_lp_r - q_sub * sub_bp_r
        sub_bp_r += f_sub * sub_hp_r
        sub_lp_r += f_sub * sub_bp_r

        # 2. Nozzle bell primary formant (SVF BP @ 175 Hz)
        f1_hp_l = nl - f1_lp_l - q_f1 * f1_bp_l
        f1_bp_l += f_f1 * f1_hp_l
        f1_lp_l += f_f1 * f1_bp_l

        f1_hp_r = nr - f1_lp_r - q_f1 * f1_bp_r
        f1_bp_r += f_f1 * f1_hp_r
        f1_lp_r += f_f1 * f1_bp_r

        # 3. Exhaust plume mid-body roar (SVF BP @ 410 Hz)
        f2_hp_l = (wc * 0.55 + wl * 0.45) - f2_lp_l - q_f2 * f2_bp_l
        f2_bp_l += f_f2 * f2_hp_l
        f2_lp_l += f_f2 * f2_bp_l

        f2_hp_r = (wc * 0.55 + wr * 0.45) - f2_lp_r - q_f2 * f2_bp_r
        f2_bp_r += f_f2 * f2_hp_r
        f2_lp_r += f_f2 * f2_bp_r

        # 4. Supersonic Mach-wave crackle: sparse asymmetric N-wave pressure snaps!
        # Real liquid engines pop aggressively with positive-skewed impulses (~45-90/sec)
        if wl > 0.9962:
            crk_env_l = 0.70 + 0.55 * rng.random()
            crk_pol_l = 1.0 if rng.random() < 0.72 else -0.65
        if wr > 0.9962:
            crk_env_r = 0.70 + 0.55 * rng.random()
            crk_pol_r = 1.0 if rng.random() < 0.72 else -0.65
        if wc > 0.9978:
            # Shared center heavy crackle pop
            amp_c = 0.85 + 0.55 * rng.random()
            crk_env_l = max(crk_env_l, amp_c)
            crk_env_r = max(crk_env_r, amp_c)
            crk_pol_l = crk_pol_r = 1.0

        # Asymmetric N-wave snap: fast sharp front + slight negative under-pressure recovery
        raw_cl = crk_pol_l * (crk_env_l * 1.45 - 0.35 * (crk_env_l * crk_env_l)) * (0.65 + 0.35 * wl)
        raw_cr = crk_pol_r * (crk_env_r * 1.45 - 0.35 * (crk_env_r * crk_env_r)) * (0.65 + 0.35 * wr)
        crk_env_l *= 0.968
        crk_env_r *= 0.968
        crk_lp_l += 0.42 * (raw_cl - crk_lp_l)
        crk_lp_r += 0.42 * (raw_cr - crk_lp_r)

        # 5. Supersonic exhaust air-shear hiss (SVF BP @ 2.85 kHz)
        hi_hp_l = wl - hi_lp_l - q_hi * hi_bp_l
        hi_bp_l += f_hi * hi_hp_l
        hi_lp_l += f_hi * hi_bp_l

        hi_hp_r = wr - hi_lp_r - q_hi * hi_bp_r
        hi_bp_r += f_hi * hi_hp_r
        hi_lp_r += f_hi * hi_bp_r

        # Tape-warm analog blend
        sl = (sub_lp_l * 3.8 + f1_bp_l * 2.25 + f2_bp_l * 1.45 + crk_lp_l * 0.88 + hi_bp_l * 0.24) * breath
        sr_v = (sub_lp_r * 3.8 + f1_bp_r * 2.25 + f2_bp_r * 1.45 + crk_lp_r * 0.88 + hi_bp_r * 0.24) * breath

        left[i] = math.tanh(sl * 1.15) * 0.88
        right[i] = math.tanh(sr_v * 1.15) * 0.88

    return make_seamless_loop(left, right, 0.55)


def gen_wind_maxq():
    """
    KSP Max-Q / Transonic Aerodynamic Buffeting (4.5s seamless loop):
      1. Deep fuselage structural pressure buffet (50..130 Hz)
      2. Sweeping wide-stereo slipstream wind rush (380..1150 Hz)
      3. Subtle transonic nose-fairing aero whistle (640..920 Hz narrow resonant peak)
    """
    rng = random.Random(65002)
    dur = 5.0
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    sub_lp_l = sub_bp_l = sub_lp_r = sub_bp_r = 0.0
    mid_lp_l = mid_bp_l = mid_lp_r = mid_bp_r = 0.0
    wh_lp_l = wh_bp_l = wh_lp_r = wh_bp_r = 0.0
    f_sub = svf_f(92.0)

    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)

        gust_l = 0.74 + 0.20 * math.sin(TWO_PI * 0.44 * t) + 0.10 * math.sin(TWO_PI * 1.11 * t + 0.6)
        gust_r = 0.74 + 0.20 * math.sin(TWO_PI * 0.44 * t + 1.1) + 0.10 * math.sin(TWO_PI * 1.11 * t + 2.0)

        # Structural fuselage low-end buffet
        nl = wc * 0.65 + wl * 0.35
        nr = wc * 0.65 + wr * 0.35
        sub_hp_l = nl - sub_lp_l - 0.80 * sub_bp_l
        sub_bp_l += f_sub * sub_hp_l
        sub_lp_l += f_sub * sub_bp_l

        sub_hp_r = nr - sub_lp_r - 0.80 * sub_bp_r
        sub_bp_r += f_sub * sub_hp_r
        sub_lp_r += f_sub * sub_bp_r

        # Sweeping slipstream rush
        f_mid_l = svf_f(520.0 + 360.0 * gust_l)
        f_mid_r = svf_f(520.0 + 360.0 * gust_r)
        mid_hp_l = wl - mid_lp_l - 0.72 * mid_bp_l
        mid_bp_l += f_mid_l * mid_hp_l
        mid_lp_l += f_mid_l * mid_bp_l

        mid_hp_r = wr - mid_lp_r - 0.72 * mid_bp_r
        mid_bp_r += f_mid_r * mid_hp_r
        mid_lp_r += f_mid_r * mid_bp_r

        # Subtle fairing transonic aerodynamic howl
        f_wh = svf_f(720.0 + 160.0 * math.sin(TWO_PI * 0.22 * t))
        wh_hp_l = wl - wh_lp_l - 0.18 * wh_bp_l
        wh_bp_l += f_wh * wh_hp_l
        wh_lp_l += f_wh * wh_bp_l

        wh_hp_r = wr - wh_lp_r - 0.18 * wh_bp_r
        wh_bp_r += f_wh * wh_hp_r
        wh_lp_r += f_wh * wh_bp_r

        sl = (sub_lp_l * 2.1 + mid_bp_l * 1.15 + wh_bp_l * 0.14) * gust_l
        sr_v = (sub_lp_r * 2.1 + mid_bp_r * 1.15 + wh_bp_r * 0.14) * gust_r
        left[i] = math.tanh(sl) * 0.78
        right[i] = math.tanh(sr_v) * 0.78

    return make_seamless_loop(left, right, 0.50)


def gen_rcs_hiss():
    """
    KSP / Apollo Cold-Gas Nitrogen RCS Thruster (2.4s seamless loop):
      - Crisp pressurized nozzle jet with dual cavity resonances (3.1 kHz & 6.2 kHz)
      - Subtle pressurized manifold body (580 Hz) so it sounds mechanical, not thin static
    """
    rng = random.Random(65003)
    dur = 2.75
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    f_body = svf_f(950.0)
    f_jet1 = svf_f(2350.0)
    f_jet2 = svf_f(5200.0)

    b_lp_l = b_bp_l = b_lp_r = b_bp_r = 0.0
    j1_lp_l = j1_bp_l = j1_lp_r = j1_bp_r = 0.0
    j2_lp_l = j2_bp_l = j2_lp_r = j2_bp_r = 0.0

    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)
        nl = 0.52 * wc + 0.48 * wl
        nr = 0.52 * wc + 0.48 * wr

        # Subtle micro-flutter from valve flow (~24 Hz)
        flut = 0.94 + 0.06 * math.sin(TWO_PI * 24.0 * t)

        # Pressurized manifold body
        b_hp_l = nl - b_lp_l - 0.85 * b_bp_l
        b_bp_l += f_body * b_hp_l
        b_lp_l += f_body * b_bp_l

        b_hp_r = nr - b_lp_r - 0.85 * b_bp_r
        b_bp_r += f_body * b_hp_r
        b_lp_r += f_body * b_bp_r

        # Nozzle throat resonance 1 (~3.15 kHz)
        j1_hp_l = nl - j1_lp_l - 0.52 * j1_bp_l
        j1_bp_l += f_jet1 * j1_hp_l
        j1_lp_l += f_jet1 * j1_bp_l

        j1_hp_r = nr - j1_lp_r - 0.52 * j1_bp_r
        j1_bp_r += f_jet1 * j1_hp_r
        j1_lp_r += f_jet1 * j1_bp_r

        # High-velocity supersonic air hiss (~6.4 kHz)
        j2_hp_l = wl - j2_lp_l - 0.62 * j2_bp_l
        j2_bp_l += f_jet2 * j2_hp_l
        j2_lp_l += f_jet2 * j2_bp_l

        j2_hp_r = wr - j2_lp_r - 0.62 * j2_bp_r
        j2_bp_r += f_jet2 * j2_hp_r
        j2_lp_r += f_jet2 * j2_bp_r

        sl = (b_bp_l * 0.42 + j1_bp_l * 0.68 + j2_bp_l * 0.36) * flut
        sr_v = (b_bp_r * 0.42 + j1_bp_r * 0.68 + j2_bp_r * 0.36) * flut
        left[i] = math.tanh(sl * 1.1) * 0.68
        right[i] = math.tanh(sr_v * 1.1) * 0.68

    return make_seamless_loop(left, right, 0.35)


def gen_pyro_stage():
    """
    Signature KSP Decoupler Staging Sound ("PSSH-THUNK-KLANG!", 1.35s one-shot):
      1. 0..18 ms: Explosive bolt crack + crisp pneumatic impulse thump (230 Hz -> 46 Hz)
      2. 10..220 ms: Heavy aluminum/steel decoupler ring clunk & damped structural modes
      3. 15..1100 ms: Pressurized pneumatic pusher gas release ("PSSSSHH!") with stereo bloom
    """
    rng = random.Random(65004)
    n = int(SR * 1.35)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    f_gas = svf_f(2250.0)
    g_lp_l = g_bp_l = g_lp_r = g_bp_r = 0.0
    f_low = svf_f(320.0)
    l_lp = l_bp = 0.0

    ph_thump = 0.0
    # Inharmonic machined aluminum clamp modes (freq_hz, amp, decay_rate, pan)
    modes = [
        (295.0,  0.42, 16.0, -0.15),
        (542.0,  0.34, 20.0,  0.18),
        (885.0,  0.24, 24.0, -0.22),
        (1460.0, 0.16, 30.0,  0.25),
        (2310.0, 0.10, 38.0, -0.10),
    ]

    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)

        # 1. Explosive pyro bolt crack + deep mechanical separation kick
        f_inst = 46.0 + 195.0 * math.exp(-t * 42.0)
        ph_thump += TWO_PI * f_inst / float(SR)
        thump = math.sin(ph_thump) * math.exp(-t * 19.0) * 1.25
        att0 = min(1.0, t / 0.0012)
        crack = wc * math.exp(-t * 125.0) * 1.35 * att0

        # 2. Heavy decoupler ring latch clunk (peaks ~8ms after pyro bolt)
        cl_l = 0.0
        cl_r = 0.0
        if t >= 0.005:
            tm = t - 0.005
            att_m = min(1.0, tm / 0.003)
            for mf, ma, md, mpan in modes:
                val = math.sin(TWO_PI * mf * tm) * math.exp(-tm * md) * ma * att_m
                cl_l += val * (1.0 - 0.35 * mpan)
                cl_r += val * (1.0 + 0.35 * mpan)

        # 3. Pneumatic pusher / ullage gas burst ("PSSSSHHHH!")
        puff_env = math.exp(-max(0.0, t - 0.012) * 3.8) * min(1.0, t / 0.012)
        g_hp_l = (0.45 * wc + 0.55 * wl) - g_lp_l - 0.58 * g_bp_l
        g_bp_l += f_gas * g_hp_l
        g_lp_l += f_gas * g_bp_l

        g_hp_r = (0.45 * wc + 0.55 * wr) - g_lp_r - 0.58 * g_bp_r
        g_bp_r += f_gas * g_hp_r
        g_lp_r += f_gas * g_bp_r

        # Low-mid pneumatic woosh body
        l_hp = wc - l_lp - 0.70 * l_bp
        l_bp += f_low * l_hp
        l_lp += f_low * l_bp

        sl = thump + crack + cl_l * 0.72 + (g_bp_l * 0.95 + l_bp * 0.55) * puff_env
        sr_v = thump + crack + cl_r * 0.72 + (g_bp_r * 0.95 + l_bp * 0.55) * puff_env
        left[i] = math.tanh(sl * 0.92) * 0.90 * att0
        right[i] = math.tanh(sr_v * 0.92) * 0.90 * att0

    return left, right


def gen_chute_open():
    """
    KSP Parachute Deployment (1.80s one-shot):
      1. 0.00..0.12s: Mortar ejection pop + canister rip
      2. 0.06..0.32s: Riser cord unspooling & rising wind rush
      3. 0.28..0.52s: Full canopy inflation BOOM-THWACK! (deep air pocket + nylon snap)
      4. 0.45..1.80s: Decelerating canopy billow & rhythmic 11 Hz ripstop fabric flutter
    """
    rng = random.Random(65005)
    n = int(SR * 1.80)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    f_billow = svf_f(480.0)
    f_nylon = svf_f(2400.0)
    b_lp_l = b_bp_l = b_lp_r = b_bp_r = 0.0
    ny_lp_l = ny_bp_l = ny_lp_r = ny_bp_r = 0.0

    ph_m = 0.0
    ph_snap = 0.0

    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)

        # 1. Mortar pop at t = 0
        fm = 48.0 + 105.0 * math.exp(-t * 32.0)
        ph_m += TWO_PI * fm / float(SR)
        att0 = min(1.0, t / 0.0015)
        mortar = (math.sin(ph_m) * math.exp(-t * 24.0) * 0.85 + wc * math.exp(-t * 85.0) * 0.55) * att0

        # 2. Full canopy opening shockwave ("FWOOOMP-THWACK!") peaking at t = 0.30s
        dt_s = t - 0.30
        snap_boom = 0.0
        if dt_s > -0.05:
            ts = max(0.0, dt_s + 0.05)
            fs = 34.0 + 48.0 * math.exp(-ts * 14.0)
            ph_snap += TWO_PI * fs / float(SR)
            env_b = math.exp(-((dt_s / 0.045) ** 2)) if dt_s < 0.0 else math.exp(-dt_s * 6.5)
            snap_boom = math.sin(ph_snap) * env_b * 1.10

        # 3. Billowing air & nylon fabric crack/flutter
        rush_env = (
            math.exp(-((t - 0.28) / 0.16) ** 2) * 0.90
            + (math.exp(-max(0.0, t - 0.32) * 2.4) * 0.85 if t > 0.24 else 0.0)
        )
        nylon_snap_env = math.exp(-((t - 0.30) / 0.022) ** 2) * 1.15
        flutter = 0.72 + 0.28 * math.sin(TWO_PI * (11.5 - 2.2 * t) * t)

        b_hp_l = (0.55 * wc + 0.45 * wl) - b_lp_l - 0.68 * b_bp_l
        b_bp_l += f_billow * b_hp_l
        b_lp_l += f_billow * b_bp_l

        b_hp_r = (0.55 * wc + 0.45 * wr) - b_lp_r - 0.68 * b_bp_r
        b_bp_r += f_billow * b_hp_r
        b_lp_r += f_billow * b_bp_r

        ny_hp_l = wl - ny_lp_l - 0.60 * ny_bp_l
        ny_bp_l += f_nylon * ny_hp_l
        ny_lp_l += f_nylon * ny_bp_l

        ny_hp_r = wr - ny_lp_r - 0.60 * ny_bp_r
        ny_bp_r += f_nylon * ny_hp_r
        ny_lp_r += f_nylon * ny_bp_r

        sl = mortar + snap_boom + (b_bp_l * 1.75 * rush_env + ny_bp_l * (0.45 * rush_env + nylon_snap_env)) * flutter
        sr_v = mortar + snap_boom + (b_bp_r * 1.75 * rush_env + ny_bp_r * (0.45 * rush_env + nylon_snap_env)) * flutter

        # Smooth fade out at end
        end_fade = 1.0 if t < 1.55 else max(0.0, (1.80 - t) / 0.25)
        left[i] = math.tanh(sl * 0.90) * 0.88 * end_fade
        right[i] = math.tanh(sr_v * 0.90) * 0.88 * end_fade

    return left, right


def gen_explosion():
    """
    Cinematic KSP Fuel-Tank RUD Explosion (3.6s one-shot):
      1. 0..45ms: Supersonic overpressure crack + instant snap
      2. 10..1200ms: Seismic sub-bass shockwave pitch drop (110 Hz -> 23 Hz)
      3. 240ms: Secondary propellant tank rupture boom
      4. 60..3400ms: Churning low-mid fireball + stereo burning debris crackle + metallic pings
    """
    rng = random.Random(65006)
    n = int(SR * 3.6)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    f_sub = svf_f(105.0)
    f_fire = svf_f(340.0)
    s_lp_l = s_bp_l = s_lp_r = s_bp_r = 0.0
    fi_lp_l = fi_bp_l = fi_lp_r = fi_bp_r = 0.0

    ph_sub = 0.0
    ph_sec = 0.0
    crk_l = crk_r = 0.0

    # Distant metallic shrapnel pings triggered across 0.28..1.6s
    pings = [
        (0.26, 910.0, 14.0, -0.55),
        (0.41, 1340.0, 18.0, 0.48),
        (0.67, 780.0, 12.0, -0.35),
        (0.95, 1680.0, 20.0, 0.62),
    ]

    for i in range(n):
        t = i / float(SR)
        wl = rng.uniform(-1.0, 1.0)
        wr = rng.uniform(-1.0, 1.0)
        wc = rng.uniform(-1.0, 1.0)

        # 1. Blinding overpressure crack transient
        att0 = min(1.0, t / 0.0012)
        shock = wc * math.exp(-t * 36.0) * 1.85 * att0

        # 2. Seismic primary sub-bass shockwave (phase-integrated pitch drop 110 -> 23 Hz)
        f_s = 23.0 + 88.0 * math.exp(-t * 5.2)
        ph_sub += TWO_PI * f_s / float(SR)
        sub1 = math.sin(ph_sub) * math.exp(-t * 1.55) * 1.35

        # 3. Secondary tank rupture thump at t = 0.24s
        sub2 = 0.0
        if t >= 0.24:
            t2 = t - 0.24
            f_s2 = 28.0 + 55.0 * math.exp(-t2 * 7.5)
            ph_sec += TWO_PI * f_s2 / float(SR)
            sub2 = math.sin(ph_sec) * math.exp(-t2 * 3.4) * min(1.0, t2 / 0.012) * 0.62

        # 4. Roaring stereo fireball (sub + mid-low rolling rumble)
        fire_env = math.exp(-t * 0.88) * min(1.0, t / 0.018)
        nl = 0.58 * wc + 0.42 * wl
        nr = 0.58 * wc + 0.42 * wr

        s_hp_l = nl - s_lp_l - 0.82 * s_bp_l
        s_bp_l += f_sub * s_hp_l
        s_lp_l += f_sub * s_bp_l

        s_hp_r = nr - s_lp_r - 0.82 * s_bp_r
        s_bp_r += f_sub * s_hp_r
        s_lp_r += f_sub * s_bp_r

        fi_hp_l = nl - fi_lp_l - 0.65 * fi_bp_l
        fi_bp_l += f_fire * fi_hp_l
        fi_lp_l += f_fire * fi_bp_l

        fi_hp_r = nr - fi_lp_r - 0.65 * fi_bp_r
        fi_bp_r += f_fire * fi_hp_r
        fi_lp_r += f_fire * fi_bp_r

        # 5. Burning debris crackle & shrapnel pings
        sp_l = (wl * 2.4) if abs(wl) > 0.972 else 0.0
        sp_r = (wr * 2.4) if abs(wr) > 0.972 else 0.0
        crk_l += 0.38 * (sp_l - crk_l)
        crk_r += 0.38 * (sp_r - crk_r)

        sh_l = sh_r = 0.0
        for pt, pf, pd, ppan in pings:
            if pt <= t < pt + 0.45:
                dtp = t - pt
                pv = math.sin(TWO_PI * pf * dtp) * math.exp(-dtp * pd) * 0.10
                sh_l += pv * (1.0 - 0.5 * ppan)
                sh_r += pv * (1.0 + 0.5 * ppan)

        end_fade = 1.0 if t < 3.15 else max(0.0, (3.6 - t) / 0.45)
        sl = (shock + sub1 * 1.05 + sub2 + (s_lp_l * 3.6 + fi_bp_l * 2.55 + crk_l * 1.15) * fire_env + sh_l) * end_fade * att0
        sr_v = (shock + sub1 * 1.05 + sub2 + (s_lp_r * 3.6 + fi_bp_r * 2.55 + crk_r * 1.15) * fire_env + sh_r) * end_fade * att0
        left[i] = math.tanh(sl * 0.95) * 0.92
        right[i] = math.tanh(sr_v * 0.95) * 0.92

    return left, right


def gen_tinnitus():
    """Post-crash concussion ringing (3.2s seamless loop): smooth binaural tone + muffled heartbeat."""
    rng = random.Random(65007)
    dur = 3.2
    n = int(SR * dur)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    # Exact integer cycle counts in 3.2s -> 100% phase-locked loop wrap!
    f_l = 2680.0       # 8576 cycles in 3.2s
    f_r = 2681.25      # 8580 cycles in 3.2s
    f_ov = 5360.0      # subtle overtone
    lp_l = lp_r = 0.0

    for i in range(n):
        t = i / float(SR)
        shimmer = 0.88 + 0.12 * math.sin(TWO_PI * (1.0 / dur) * t)
        tone_l = math.sin(TWO_PI * f_l * t) * 0.34 + math.sin(TWO_PI * f_ov * t) * 0.025
        tone_r = math.sin(TWO_PI * f_r * t) * 0.34 + math.sin(TWO_PI * f_ov * t) * 0.025

        # Slow muffled heartbeat pressure pulse (3 beats in 3.2s = ~56 BPM)
        hb_phase = (t * 3.0 / dur) % 1.0
        hb = (
            math.exp(-((hb_phase - 0.10) / 0.045) ** 2) * 0.22
            + math.exp(-((hb_phase - 0.26) / 0.055) ** 2) * 0.14
        ) * math.sin(TWO_PI * 45.0 * t)

        lp_l += 0.006 * (rng.uniform(-1.0, 1.0) - lp_l)
        lp_r += 0.006 * (rng.uniform(-1.0, 1.0) - lp_r)

        # Smooth fade on noise component at loop edges for zero-click wrap
        edge_w = min(1.0, t / 0.15, (dur - t) / 0.15)
        left[i] = tone_l * shimmer + hb + lp_l * 0.28 * edge_w
        right[i] = tone_r * shimmer + hb + lp_r * 0.28 * edge_w

    return left, right


def gen_ui_click():
    """Crisp KSP / Orion avionics tactile micro-switch click (0.075s one-shot, zero harsh beep)."""
    rng = random.Random(65008)
    n = int(SR * 0.075)
    left = array.array("f", [0.0]) * n
    right = array.array("f", [0.0]) * n

    f_bp = svf_f(2800.0)
    lp = bp = 0.0
    for i in range(n):
        t = i / float(SR)
        w = rng.uniform(-1.0, 1.0)
        hp = w - lp - 0.55 * bp
        bp += f_bp * hp
        lp += f_bp * bp

        # Primary mechanical switch snap (0..8 ms)
        att0 = min(1.0, t / 0.0006)
        snap = bp * math.exp(-t * 360.0) * 1.15 * att0
        body = math.sin(TWO_PI * 980.0 * t) * math.exp(-t * 165.0) * 0.42
        # Subtle micro-latch settle tick at t = 13 ms
        tick = 0.0
        if t >= 0.013:
            dt2 = t - 0.013
            tick = (bp * 0.55 + math.sin(TWO_PI * 2150.0 * dt2) * 0.28) * math.exp(-dt2 * 420.0) * 0.45

        s = math.tanh((snap + body + tick) * 1.2) * 0.62
        left[i] = s
        right[i] = s
    return left, right


def main():
    ap = argparse.ArgumentParser(description="Generate KSP/SFS-grade OrbitSim SFX WAV assets")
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
    print(f"[gen_sfx_wav] Generating {len(jobs)} KSP/SFS-grade stereo 44.1kHz PCM16 WAV files into {args.out}/ ...")
    for fname, fn in jobs:
        l_ch, r_ch = fn()
        out_p = os.path.join(args.out, fname)
        sz = write_wav_stereo_i16(out_p, l_ch, r_ch)
        print(f"  OK  {fname:18s} -> {len(l_ch)/SR:4.2f}s  ({sz/1024.0:6.1f} KB)")
    print("[gen_sfx_wav] Done!")


if __name__ == "__main__":
    main()
