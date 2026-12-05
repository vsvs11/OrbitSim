#!/usr/bin/env python3
"""
OrbitSim Stage 6.5 — KSP / SFS Inspired Orbital Space Ambient & Crash Music Generator
Generates 2 lush, seamless 16-bit stereo RIFF/WAVE music loops in assets/sounds/:
  ambient_space.wav  (36.0s seamless loop: warm analog cosmic poly-pad + felt-piano
                      arpeggio + crystalline celesta harmonics + deep hall reverb,
                      inspired by KSP orbital flight & Spaceflight Simulator)
  crash_music.wav    (24.0s seamless loop: somber minor cinematic strings/pad +
                      lonely felt-piano motif for the directed crash/crater scene)

Automatically accelerates with numpy if installed (~0.3s at 44.1 kHz); otherwise uses
a fast zero-dependency pure-Python stdlib engine (22.05 kHz, resampled by sim_audio.c).

Usage:
  python3 orbitsim/tools/gen_music_wav.py [--out assets/sounds] [--sr 44100] [--no-numpy]
"""

import argparse
import array
import math
import os
import wave

TWO_PI = 2.0 * math.pi


def write_wav_stereo_i16_lists(path, left, right, sr):
    n = min(len(left), len(right))
    peak = max(max((abs(x) for x in left), default=0.0),
               max((abs(x) for x in right), default=0.0))
    scale = (0.86 / peak) if peak > 1e-6 else 1.0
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


def _spec_ambient():
    """
    36.0s KSP/SFS Orbital Space Ambient (F Lydian / C Major cosmic drift):
      6 lush overlapping 9.5s analog-pad chords (spaced every 6.0s)
      + warm felt-piano orbital arpeggio
      + soft high celesta star-glint harmonics
    """
    # (start_s, dur_s, freqs_hz, amp, pan)
    chords = [
        (0.0,  10.0, [130.81, 261.63, 329.63, 392.00, 493.88, 587.33], 0.44, -0.14),  # Cmaj9
        (6.0,  10.0, [110.00, 220.00, 261.63, 329.63, 392.00, 493.88], 0.42,  0.16),  # Am9
        (12.0, 10.0, [174.61, 261.63, 329.63, 440.00, 493.88, 659.25], 0.44, -0.18),  # Fmaj7#11 (Lydian glow)
        (18.0, 10.0, [196.00, 293.66, 329.63, 392.00, 440.00, 587.33], 0.41,  0.15),  # G6add9
        (24.0, 10.0, [164.81, 246.94, 293.66, 392.00, 493.88, 659.25], 0.42, -0.12),  # Em7add9
        (30.0, 10.0, [174.61, 220.00, 261.63, 329.63, 392.00, 523.25], 0.43,  0.12),  # Fmaj9 -> Cmaj9
    ]
    # Warm felt-piano floating orbital arpeggio (start_s, freq_hz, dur_s, vel, pan, kind: 0=piano, 1=celesta)
    notes = [
        # Bar 1 (Cmaj9)
        (0.8,   523.25, 3.8, 0.90, -0.26, 0),
        (2.0,   659.25, 3.6, 0.78,  0.22, 0),
        (3.2,   783.99, 4.0, 0.85, -0.15, 0),
        (4.6,   987.77, 4.2, 0.65,  0.30, 1),
        # Bar 2 (Am9)
        (6.9,   659.25, 3.8, 0.86,  0.25, 0),
        (8.4,   587.33, 3.5, 0.76, -0.20, 0),
        (9.8,   493.88, 4.2, 0.88,  0.18, 0),
        (11.1, 1318.51, 3.6, 0.42, -0.38, 1),
        # Bar 3 (Fmaj7#11 - iconic KSP orbital wonder)
        (12.8,  659.25, 3.8, 0.92, -0.28, 0),
        (14.1,  783.99, 3.6, 0.82,  0.24, 0),
        (15.4,  987.77, 4.2, 0.86, -0.16, 0),
        (16.9, 1046.50, 4.4, 0.72,  0.28, 1),
        # Bar 4 (G6add9)
        (18.9,  880.00, 3.8, 0.84,  0.22, 0),
        (20.4,  783.99, 3.6, 0.78, -0.24, 0),
        (21.9,  659.25, 4.0, 0.84,  0.14, 0),
        (23.1, 1174.66, 3.8, 0.44, -0.34, 1),
        # Bar 5 (Em7add9)
        (24.8,  587.33, 3.8, 0.86, -0.22, 0),
        (26.2,  659.25, 3.8, 0.82,  0.26, 0),
        (27.8,  987.77, 4.2, 0.78, -0.18, 0),
        (29.0, 1318.51, 4.0, 0.46,  0.34, 1),
        # Bar 6 (Fmaj9 resolving home)
        (30.9,  783.99, 3.8, 0.88,  0.20, 0),
        (32.3,  659.25, 3.8, 0.84, -0.24, 0),
        (33.7,  587.33, 3.8, 0.78,  0.16, 0),
        (34.9,  523.25, 4.2, 0.82, -0.10, 0),
    ]
    return 36.0, chords, notes, 0.14, 0.135, 0.62, 0.56


def _spec_crash():
    """
    24.0s Emotional Cinematic Crash / Crater Reflection (D minor):
      Deep cello/string swells + sparse melancholic felt-piano motif + vast hall reverb.
    """
    chords = [
        (0.0,  8.5, [73.42, 146.83, 220.00, 261.63, 329.63, 349.23], 0.48, -0.12),  # Dm9
        (6.0,  8.5, [58.27, 116.54, 174.61, 220.00, 293.66, 349.23], 0.46,  0.14),  # Bbmaj7
        (12.0, 8.5, [98.00, 196.00, 233.08, 293.66, 349.23, 440.00], 0.45, -0.15),  # Gm9
        (18.0, 8.5, [55.00, 110.00, 164.81, 220.00, 293.66, 329.63], 0.47,  0.12),  # Asus4
    ]
    notes = [
        (1.2,  587.33, 4.0, 0.90, -0.18, 0),  # D5
        (3.8,  523.25, 3.6, 0.82,  0.14, 0),  # C5
        (6.8,  440.00, 4.4, 0.92, -0.12, 0),  # A4
        (9.6,  349.23, 3.8, 0.76,  0.20, 0),  # F4
        (12.9, 466.16, 4.0, 0.88, -0.16, 0),  # Bb4
        (15.4, 440.00, 3.8, 0.80,  0.16, 0),  # A4
        (18.8, 392.00, 3.8, 0.82, -0.12, 0),  # G4
        (21.2, 329.63, 4.4, 0.86,  0.10, 0),  # E4
    ]
    return 24.0, chords, notes, 0.08, 0.155, 0.60, 0.54


def render_numpy(np, spec, sr, out_path):
    dur, chords, notes, shimmer, note_amp, wet, fb = spec
    n = int(sr * dur)
    left = np.zeros(n, dtype=np.float32)
    right = np.zeros(n, dtype=np.float32)

    # 1. Warm chorused analog poly-pad (detuned stereo pair + subtle filter swell)
    for t0, d, frqs, amp, pan in chords:
        length = int(d * sr)
        i0 = int(t0 * sr)
        idx = (i0 + np.arange(length)) % n
        u = np.linspace(0.0, 1.0, length, endpoint=False, dtype=np.float32)
        env = np.power(0.5 - 0.5 * np.cos(TWO_PI * u), 0.82)
        # Slow harmonic filter opening during middle of chord swell
        bright = np.float32(0.45) + np.float32(0.55) * np.sin(np.float32(math.pi) * u)
        t = u * np.float32(d)
        gl = np.float32(math.cos((pan + 1.0) * 0.25 * math.pi))
        gr = np.float32(math.sin((pan + 1.0) * 0.25 * math.pi))
        n_amp = np.float32(amp / max(len(frqs), 1))

        sl = np.zeros(length, dtype=np.float32)
        sr_v = np.zeros(length, dtype=np.float32)
        for fi, f in enumerate(frqs):
            sign = (fi % 2) * 2 - 1
            # Slight stereo detune (analog Juno chorus warmth)
            ph_l = np.float32(TWO_PI * f * (1.0 - 0.0022 * sign)) * t
            ph_r = np.float32(TWO_PI * f * (1.0 + 0.0022 * sign)) * t + np.float32(0.47 * fi)
            # Keep bass voices smooth and pure, upper voices rich
            h2 = np.float32(0.28 if f > 180.0 else 0.14) * bright
            h3 = np.float32(shimmer if f > 220.0 else 0.04) * bright
            sl += np.sin(ph_l) + h2 * np.sin(2.0 * ph_l) + h3 * np.sin(3.0 * ph_l)
            sr_v += np.sin(ph_r) + h2 * np.sin(2.0 * ph_r) + h3 * np.sin(3.0 * ph_r)
        left[idx] += sl * env * (n_amp * gl)
        right[idx] += sr_v * env * (n_amp * gr)

    # 2. Felt-piano & crystalline celesta voices
    for t0, freq, d, vel, pan, kind in notes:
        length = int(d * sr)
        i0 = int(t0 * sr)
        idx = (i0 + np.arange(length)) % n
        t = np.arange(length, dtype=np.float32) / np.float32(sr)
        if kind == 0:
            # Soft felt piano: warm fast hammer attack + decaying upper partials
            att = np.minimum(1.0, t / np.float32(0.018))
            dec1 = np.exp(-t * np.float32(1.45 / max(d * 0.35, 0.4)))
            dec2 = np.exp(-t * np.float32(3.6))
            dec3 = np.exp(-t * np.float32(7.5))
            ph = np.float32(TWO_PI * freq) * t
            s = (np.sin(ph) * dec1 +
                 np.float32(0.32) * np.sin(2.0 * ph) * dec2 +
                 np.float32(0.11) * np.sin(3.0 * ph) * dec3) * att
        else:
            # Cosmic glass celesta bell shimmer
            att = np.minimum(1.0, t / np.float32(0.009))
            dec1 = np.exp(-t * np.float32(1.1))
            dec2 = np.exp(-t * np.float32(2.8))
            ph = np.float32(TWO_PI * freq) * t
            s = (np.sin(ph) * dec1 + np.float32(0.22) * np.sin(2.002 * ph) * dec2) * att

        amp_v = np.float32(note_amp * vel)
        left[idx] += s * amp_v * np.float32(math.cos((pan + 1.0) * 0.25 * math.pi))
        right[idx] += s * amp_v * np.float32(math.sin((pan + 1.0) * 0.25 * math.pi))

    # 3. Lush 3-pass damped circular stereo hall reverb (100% click-free loop wrap!)
    taps_l = [(int(sr * 0.071), 0.34), (int(sr * 0.137), 0.27),
              (int(sr * 0.233), 0.21), (int(sr * 0.379), 0.16), (int(sr * 0.547), 0.11)]
    taps_r = [(int(sr * 0.083), 0.34), (int(sr * 0.163), 0.27),
              (int(sr * 0.269), 0.21), (int(sr * 0.419), 0.16), (int(sr * 0.593), 0.11)]
    wl = left.copy()
    wr = right.copy()
    for _ in range(3):
        nl = np.zeros(n, dtype=np.float32)
        nr = np.zeros(n, dtype=np.float32)
        for d_tap, g in taps_l:
            nl += np.roll(wl, d_tap) * np.float32(g * fb)
        for d_tap, g in taps_r:
            nr += np.roll(wr, d_tap) * np.float32(g * fb)
        ml = nl * np.float32(0.80) + nr * np.float32(0.20)
        mr = nr * np.float32(0.80) + nl * np.float32(0.20)
        # Warm hall high-frequency air absorption
        wl = (ml + np.roll(ml, 1) + np.roll(ml, 2) + np.roll(ml, 3)) * np.float32(0.25)
        wr = (mr + np.roll(mr, 1) + np.roll(mr, 2) + np.roll(mr, 3)) * np.float32(0.25)

    dry = np.float32(1.0 - wet * 0.35)
    ol = left * dry + wl * np.float32(wet)
    or_ = right * dry + wr * np.float32(wet)

    # Gentle analog warmth + peak normalization
    ol = np.tanh(ol * np.float32(1.15))
    or_ = np.tanh(or_ * np.float32(1.15))
    peak = float(max(np.max(np.abs(ol)), np.max(np.abs(or_))))
    scale = np.float32(0.86 / peak) if peak > 1e-6 else np.float32(1.0)
    inter = np.empty(n * 2, dtype=np.int16)
    inter[0::2] = np.clip(ol * scale, -1.0, 1.0) * 32767.0
    inter[1::2] = np.clip(or_ * scale, -1.0, 1.0) * 32767.0

    with wave.open(out_path, "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(inter.tobytes())
    return os.path.getsize(out_path), n


def render_stdlib(spec, sr, out_path):
    """Fast pure-Python LUT fallback (zero pip dependencies)."""
    dur, chords, notes, shimmer, note_amp, wet, fb = spec
    n = int(sr * dur)
    left = [0.0] * n
    right = [0.0] * n

    lut_n = 4096
    lut_mask = lut_n - 1
    sin_lut = [math.sin(TWO_PI * i / lut_n) for i in range(lut_n)]
    inv_2pi_lut = lut_n / TWO_PI

    for t0, d, frqs, amp, pan in chords:
        length = int(d * sr)
        i0 = int(t0 * sr)
        gl = math.cos((pan + 1.0) * 0.25 * math.pi)
        gr = math.sin((pan + 1.0) * 0.25 * math.pi)
        n_amp = amp / max(len(frqs), 1)
        env = [(0.5 - 0.5 * sin_lut[(int((k / float(length)) * lut_n) + (lut_n >> 2)) & lut_mask]) ** 0.82
               for k in range(length)]

        for fi, f in enumerate(frqs):
            sign = (fi % 2) * 2 - 1
            step_l = (TWO_PI * f * (1.0 - 0.0022 * sign) / sr) * inv_2pi_lut
            step_r = (TWO_PI * f * (1.0 + 0.0022 * sign) / sr) * inv_2pi_lut
            pl = 0.0
            pr = (0.47 * fi) * inv_2pi_lut
            al = n_amp * gl
            ar = n_amp * gr
            h2 = 0.24 if f > 180.0 else 0.12
            h3 = shimmer if f > 220.0 else 0.04
            for k in range(length):
                il = int(pl) & lut_mask
                ir = int(pr) & lut_mask
                e = env[k]
                idx = (i0 + k) % n
                left[idx] += (sin_lut[il] + h2 * sin_lut[(il << 1) & lut_mask] + h3 * sin_lut[(il * 3) & lut_mask]) * e * al
                right[idx] += (sin_lut[ir] + h2 * sin_lut[(ir << 1) & lut_mask] + h3 * sin_lut[(ir * 3) & lut_mask]) * e * ar
                pl += step_l
                pr += step_r

    for t0, freq, d, vel, pan, kind in notes:
        length = int(d * sr)
        i0 = int(t0 * sr)
        al = note_amp * vel * math.cos((pan + 1.0) * 0.25 * math.pi)
        ar = note_amp * vel * math.sin((pan + 1.0) * 0.25 * math.pi)
        step = (TWO_PI * freq / sr) * inv_2pi_lut
        p = 0.0
        dk = (1.45 / max(d * 0.35, 0.4)) if kind == 0 else 1.1
        att_s = 0.018 if kind == 0 else 0.009
        for k in range(length):
            t = k / float(sr)
            att = 1.0 if t >= att_s else (t / att_s)
            ip = int(p) & lut_mask
            s = (sin_lut[ip] + 0.26 * sin_lut[(ip << 1) & lut_mask] * math.exp(-t * 3.5)) * att * math.exp(-t * dk)
            idx = (i0 + k) % n
            left[idx] += s * al
            right[idx] += s * ar
            p += step

    # Circular 4-tap stereo hall reverb
    taps = [(int(sr * 0.079), 0.34 * fb), (int(sr * 0.163), 0.26 * fb),
            (int(sr * 0.283), 0.20 * fb), (int(sr * 0.439), 0.14 * fb)]
    dry = 1.0 - wet * 0.35
    ol = [left[i] * dry for i in range(n)]
    or_ = [right[i] * dry for i in range(n)]
    for d_tap, g in taps:
        gw = g * wet
        d2 = d_tap + int(sr * 0.019)
        for i in range(n):
            ol[i] += left[(i - d_tap) % n] * gw
            or_[i] += right[(i - d2) % n] * gw

    sz = write_wav_stereo_i16_lists(out_path, ol, or_, sr)
    return sz, n


def main():
    ap = argparse.ArgumentParser(description="Generate KSP/SFS-inspired OrbitSim Music WAV assets")
    ap.add_argument("--out", default="assets/sounds", help="Output directory for WAV files")
    ap.add_argument("--sr", type=int, default=0, help="Sample rate (0 = auto: 44100 w/ numpy, 22050 stdlib)")
    ap.add_argument("--no-numpy", action="store_true", help="Force pure Python stdlib backend")
    args = ap.parse_args()

    np = None
    if not args.no_numpy:
        try:
            import numpy as _np
            np = _np
        except ImportError:
            np = None

    sr = args.sr if args.sr > 0 else (44100 if np is not None else 22050)
    os.makedirs(args.out, exist_ok=True)
    jobs = [
        ("ambient_space.wav", _spec_ambient()),
        ("crash_music.wav",   _spec_crash()),
    ]
    backend = "numpy" if np is not None else "pure-stdlib"
    print(f"[gen_music_wav] Generating {len(jobs)} stereo {sr}Hz PCM16 music WAVs ({backend}) into {args.out}/ ...")
    for fname, spec in jobs:
        out_p = os.path.join(args.out, fname)
        if np is not None:
            sz, n = render_numpy(np, spec, sr, out_p)
        else:
            sz, n = render_stdlib(spec, sr, out_p)
        print(f"  OK  {fname:18s} -> {n/float(sr):4.1f}s  ({sz/1024.0:6.1f} KB)")
    print("[gen_music_wav] Done!")


if __name__ == "__main__":
    main()
