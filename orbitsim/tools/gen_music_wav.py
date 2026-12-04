#!/usr/bin/env python3
"""
OrbitSim Stage 6 — Offline Music WAV Asset Generator (Zero Required Dependencies)
Generates 2 atmospheric 16-bit stereo RIFF/WAVE music loops in assets/sounds/:
  ambient_space.wav  (24.0s seamless loop: beatless, bassless minimalist F-Lydian
                      sus2/maj7 orbital space ambient with breathy pads & vast hall reverb)
  crash_music.wav    (18.0s seamless loop: somber minor dramatic progression for
                      the directed crash/crater scene)

Automatically uses numpy if installed (~0.2s at 44.1 kHz); otherwise uses a fast
zero-dependency pure-Python stdlib engine (22.05 kHz, resampled cleanly by sim_audio.c).

Usage:
  python3 tools/gen_music_wav.py [--out assets/sounds] [--sr 44100] [--no-numpy]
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


def _chords_ambient():
    # F Lydian lush sus2 / maj7 voicings (strictly beatless & bassless, all voices >= 220 Hz)
    chords = [
        (0.0,  9.5, [349.23, 392.00, 523.25, 659.25], 0.44, -0.18),
        (6.0,  9.5, [293.66, 392.00, 493.88, 659.25], 0.40,  0.20),
        (12.0, 9.5, [220.00, 329.63, 493.88, 523.25], 0.42, -0.14),
        (18.0, 9.5, [261.63, 293.66, 392.00, 493.88], 0.40,  0.16),
    ]
    arp = [
        (1.5,  659.25, 2.8, -0.35), (2.25, 783.99, 2.6,  0.25),
        (3.0,  987.77, 2.8, -0.20), (4.5, 1046.50, 3.0,  0.30),
        (8.0,  783.99, 2.8,  0.35), (9.25, 659.25, 2.8, -0.25),
        (10.5, 587.33, 2.8,  0.20), (13.5, 659.25, 2.8, -0.30),
        (14.75, 987.77, 2.8, 0.30), (16.5, 880.00, 3.0, -0.15),
        (19.5, 783.99, 2.8,  0.28), (21.0, 659.25, 2.8, -0.28),
        (22.5, 523.25, 2.8,  0.15),
    ]
    return 24.0, chords, arp, 0.11, 0.085, 0.58, 0.52


def _chords_crash():
    # Somber minor dramatic progression: Dm9 -> Bbmaj7 -> Gm9 -> Asus4
    chords = [
        (0.0,  6.8, [146.83, 220.00, 261.63, 329.63, 349.23], 0.48, -0.12),
        (4.5,  6.8, [116.54, 174.61, 220.00, 293.66, 349.23], 0.45,  0.14),
        (9.0,  6.8, [196.00, 233.08, 293.66, 349.23, 440.00], 0.44, -0.16),
        (13.5, 6.8, [110.00, 164.81, 220.00, 293.66, 329.63], 0.46,  0.12),
    ]
    motif = [
        (1.0,  587.33, 3.2, -0.18),  # D5
        (3.2,  523.25, 2.8,  0.12),  # C5
        (5.5,  440.00, 3.6, -0.10),  # A4
        (9.8,  466.16, 3.0,  0.18),  # Bb4
        (12.0, 440.00, 2.8, -0.14),  # A4
        (14.5, 349.23, 3.8,  0.08),  # F4
    ]
    return 18.0, chords, motif, 0.06, 0.14, 0.56, 0.50


def render_numpy(np, spec, sr, out_path):
    dur, chords, notes, shimmer, note_amp, wet, fb = spec
    n = int(sr * dur)
    left = np.zeros(n, dtype=np.float32)
    right = np.zeros(n, dtype=np.float32)

    for t0, d, frqs, amp, pan in chords:
        length = int(d * sr)
        i0 = int(t0 * sr)
        idx = (i0 + np.arange(length)) % n
        u = np.linspace(0.0, 1.0, length, endpoint=False, dtype=np.float32)
        env = np.power(0.5 - 0.5 * np.cos(TWO_PI * u), 0.75)
        t = u * np.float32(d)
        gl = np.float32(math.cos((pan + 1.0) * 0.25 * math.pi))
        gr = np.float32(math.sin((pan + 1.0) * 0.25 * math.pi))
        n_amp = np.float32(amp / max(len(frqs), 1))

        sl = np.zeros(length, dtype=np.float32)
        sr_v = np.zeros(length, dtype=np.float32)
        for fi, f in enumerate(frqs):
            sign = (fi % 2) * 2 - 1
            ph_l = np.float32(TWO_PI * f * (1.0 - 0.0018 * sign)) * t
            ph_r = np.float32(TWO_PI * f * (1.0 + 0.0018 * sign)) * t + np.float32(0.37 * fi)
            sl += (np.sin(ph_l) + 0.24 * np.sin(2.0 * ph_l) + shimmer * np.sin(3.0 * ph_l))
            sr_v += (np.sin(ph_r) + 0.24 * np.sin(2.0 * ph_r) + shimmer * np.sin(3.0 * ph_r))
        left[idx] += sl * env * (n_amp * gl)
        right[idx] += sr_v * env * (n_amp * gr)

    for t0, freq, d, pan in notes:
        length = int(d * sr)
        i0 = int(t0 * sr)
        idx = (i0 + np.arange(length)) % n
        t = np.arange(length, dtype=np.float32) / np.float32(sr)
        att = np.minimum(1.0, t / np.float32(0.045))
        dec = np.exp(-t * np.float32(2.6 / max(d, 0.5)))
        ph = np.float32(TWO_PI * freq) * t
        s = (np.sin(ph) + 0.18 * np.sin(2.0 * ph) * np.exp(-t * np.float32(4.0))) * att * dec * np.float32(note_amp)
        left[idx] += s * np.float32(math.cos((pan + 1.0) * 0.25 * math.pi))
        right[idx] += s * np.float32(math.sin((pan + 1.0) * 0.25 * math.pi))

    # Circular multi-tap hall reverb (100% click-free loop wrap)
    taps_l = [(int(sr * 0.083), 0.36), (int(sr * 0.149), 0.28),
              (int(sr * 0.241), 0.22), (int(sr * 0.389), 0.16)]
    taps_r = [(int(sr * 0.097), 0.36), (int(sr * 0.173), 0.28),
              (int(sr * 0.277), 0.22), (int(sr * 0.431), 0.16)]
    wl = left.copy()
    wr = right.copy()
    for _ in range(2):
        nl = np.zeros(n, dtype=np.float32)
        nr = np.zeros(n, dtype=np.float32)
        for d, g in taps_l:
            nl += np.roll(wl, d) * np.float32(g * fb)
        for d, g in taps_r:
            nr += np.roll(wr, d) * np.float32(g * fb)
        # Warm hall stereo diffusion + gentle 3-tap smoothing
        ml = nl * np.float32(0.85) + nr * np.float32(0.15)
        mr = nr * np.float32(0.85) + nl * np.float32(0.15)
        wl = (ml + np.roll(ml, 1) + np.roll(ml, 2) + np.roll(ml, 3)) * np.float32(0.25)
        wr = (mr + np.roll(mr, 1) + np.roll(mr, 2) + np.roll(mr, 3)) * np.float32(0.25)

    dry = np.float32(1.0 - wet * 0.35)
    ol = left * dry + wl * np.float32(wet)
    or_ = right * dry + wr * np.float32(wet)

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
    """Fast pure-Python fallback using precomputed sine lookup table (zero pip deps)."""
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
        env = [(0.5 - 0.5 * sin_lut[(int((k / float(length)) * lut_n) + (lut_n >> 2)) & lut_mask]) ** 0.75
               for k in range(length)]

        for fi, f in enumerate(frqs):
            sign = (fi % 2) * 2 - 1
            step_l = (TWO_PI * f * (1.0 - 0.0018 * sign) / sr) * inv_2pi_lut
            step_r = (TWO_PI * f * (1.0 + 0.0018 * sign) / sr) * inv_2pi_lut
            pl = 0.0
            pr = (0.37 * fi) * inv_2pi_lut
            al = n_amp * gl
            ar = n_amp * gr
            for k in range(length):
                il = int(pl) & lut_mask
                ir = int(pr) & lut_mask
                e = env[k]
                idx = (i0 + k) % n
                left[idx] += (sin_lut[il] + 0.24 * sin_lut[(il << 1) & lut_mask] + shimmer * sin_lut[(il * 3) & lut_mask]) * e * al
                right[idx] += (sin_lut[ir] + 0.24 * sin_lut[(ir << 1) & lut_mask] + shimmer * sin_lut[(ir * 3) & lut_mask]) * e * ar
                pl += step_l
                pr += step_r

    for t0, freq, d, pan in notes:
        length = int(d * sr)
        i0 = int(t0 * sr)
        al = note_amp * math.cos((pan + 1.0) * 0.25 * math.pi)
        ar = note_amp * math.sin((pan + 1.0) * 0.25 * math.pi)
        step = (TWO_PI * freq / sr) * inv_2pi_lut
        p = 0.0
        dk = 2.6 / max(d, 0.5)
        for k in range(length):
            t = k / float(sr)
            att = 1.0 if t >= 0.045 else (t / 0.045)
            s = sin_lut[int(p) & lut_mask] * att * math.exp(-t * dk)
            idx = (i0 + k) % n
            left[idx] += s * al
            right[idx] += s * ar
            p += step

    # Lightweight 1-pass circular 3-tap stereo hall reverb
    taps = [(int(sr * 0.089), 0.34 * fb), (int(sr * 0.181), 0.26 * fb), (int(sr * 0.317), 0.18 * fb)]
    dry = 1.0 - wet * 0.35
    ol = [left[i] * dry for i in range(n)]
    or_ = [right[i] * dry for i in range(n)]
    for d, g in taps:
        gw = g * wet
        d2 = d + int(sr * 0.017)
        for i in range(n):
            ol[i] += left[(i - d) % n] * gw
            or_[i] += right[(i - d2) % n] * gw

    sz = write_wav_stereo_i16_lists(out_path, ol, or_, sr)
    return sz, n


def main():
    ap = argparse.ArgumentParser(description="Generate OrbitSim Music WAV assets")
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
        ("ambient_space.wav", _chords_ambient()),
        ("crash_music.wav",   _chords_crash()),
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
