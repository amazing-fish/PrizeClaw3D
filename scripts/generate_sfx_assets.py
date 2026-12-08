#!/usr/bin/env python3
"""
Deterministic procedural audio asset generator for PrizeClaw3D v1.1 (Issue #36).
Generates 10 lightweight 22050Hz 16-bit mono PCM WAV clips under app/src/main/res/raw/
with mathematically seamless loop boundaries and warm cozy arcade acoustics.
"""

import math
import os
import random
import struct
import wave

SAMPLE_RATE = 22050
OUT_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "app",
    "src",
    "main",
    "res",
    "raw",
)


def write_wav(filename: str, samples: list[float]) -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, filename)
    peak = max((abs(s) for s in samples), default=1.0)
    scale = 0.88 / peak if peak > 0.88 else 1.0
    pcm = bytearray()
    for s in samples:
        v = max(-1.0, min(1.0, s * scale))
        pcm += struct.pack("<h", int(round(v * 32767.0)))
    with wave.open(path, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(bytes(pcm))


def lowpass_1pole(samples: list[float], cutoff_hz: float) -> list[float]:
    rc = 1.0 / (2.0 * math.pi * cutoff_hz)
    dt = 1.0 / SAMPLE_RATE
    alpha = dt / (rc + dt)
    out = [0.0] * len(samples)
    y = 0.0
    for i, x in enumerate(samples):
        y += alpha * (x - y)
        out[i] = y
    return out


def gen_gantry_motor() -> list[float]:
    # Exact 0.50s periodic loop (integer cycles for all components => zero seam click)
    dur = 0.50
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(101)
    # Periodic filtered noise via circular averaging
    raw_noise = [rng.uniform(-1.0, 1.0) for _ in range(n)]
    smooth_noise = [0.0] * n
    win = 14
    for i in range(n):
        acc = 0.0
        for k in range(-win, win + 1):
            acc += raw_noise[(i + k) % n]
        smooth_noise[i] = acc / (2 * win + 1)

    out = []
    for i in range(n):
        t = i / SAMPLE_RATE
        # All frequencies are exact multiples of 1/dur = 2 Hz
        belt_mod = 0.88 + 0.12 * math.sin(2.0 * math.pi * 24.0 * t)
        hum = (
            0.34 * math.sin(2.0 * math.pi * 110.0 * t)
            + 0.24 * math.sin(2.0 * math.pi * 220.0 * t + 0.4)
            + 0.14 * math.sin(2.0 * math.pi * 330.0 * t + 1.1)
            + 0.08 * math.sin(2.0 * math.pi * 440.0 * t + 2.0)
        ) * belt_mod
        out.append(0.55 * hum + 0.16 * smooth_noise[i])
    return out


def gen_winch_cable() -> list[float]:
    # Exact 0.40s periodic loop (multiples of 2.5 Hz => integer cycles in 0.40s)
    dur = 0.40
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(202)
    raw_noise = [rng.uniform(-1.0, 1.0) for _ in range(n)]
    smooth_noise = [0.0] * n
    win = 8
    for i in range(n):
        acc = 0.0
        for k in range(-win, win + 1):
            acc += raw_noise[(i + k) % n]
        smooth_noise[i] = acc / (2 * win + 1)

    out = []
    for i in range(n):
        t = i / SAMPLE_RATE
        gear_mod = 0.84 + 0.16 * math.sin(2.0 * math.pi * 35.0 * t)
        whir = (
            0.30 * math.sin(2.0 * math.pi * 280.0 * t)
            + 0.22 * math.sin(2.0 * math.pi * 560.0 * t + 0.7)
            + 0.12 * math.sin(2.0 * math.pi * 840.0 * t + 1.5)
            + 0.06 * math.sin(2.0 * math.pi * 1120.0 * t + 0.3)
        ) * gear_mod
        out.append(0.50 * whir + 0.14 * smooth_noise[i])
    return out


def gen_claw_close() -> list[float]:
    dur = 0.13
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(303)
    out = []
    phase = 0.0
    for i in range(n):
        t = i / SAMPLE_RATE
        freq = 95.0 + 115.0 * math.exp(-t * 42.0)
        phase += 2.0 * math.pi * freq / SAMPLE_RATE
        thump = math.sin(phase) * math.exp(-t * 28.0)
        latch = (
            0.45 * math.sin(2.0 * math.pi * 1480.0 * t)
            + 0.30 * math.sin(2.0 * math.pi * 2340.0 * t)
        ) * math.exp(-t * 68.0)
        burst = rng.uniform(-1.0, 1.0) * math.exp(-t * 95.0) * 0.28
        env = min(1.0, t / 0.002)
        out.append(env * (0.58 * thump + 0.42 * latch + burst))
    return out


def gen_claw_release() -> list[float]:
    dur = 0.11
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(404)
    out = []
    for i in range(n):
        t = i / SAMPLE_RATE
        click = (
            0.50 * math.sin(2.0 * math.pi * 1180.0 * t)
            + 0.35 * math.sin(2.0 * math.pi * 1890.0 * t)
        ) * math.exp(-t * 62.0)
        body = 0.28 * math.sin(2.0 * math.pi * 240.0 * t) * math.exp(-t * 36.0)
        burst = rng.uniform(-1.0, 1.0) * math.exp(-t * 110.0) * 0.18
        env = min(1.0, t / 0.002)
        out.append(env * (click + body + burst))
    return out


def gen_stop_brake() -> list[float]:
    dur = 0.15
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(505)
    out = []
    for i in range(n):
        t = i / SAMPLE_RATE
        # First crisp solenoid brake arrest at t = 0
        s1 = (
            0.55 * math.sin(2.0 * math.pi * 420.0 * t) * math.exp(-t * 48.0)
            + 0.45 * math.sin(2.0 * math.pi * 1680.0 * t) * math.exp(-t * 85.0)
            + 0.24 * rng.uniform(-1.0, 1.0) * math.exp(-t * 120.0)
        ) * min(1.0, t / 0.0015)
        # Second mechanical pawl lock click at t = 0.024s
        t2 = t - 0.024
        s2 = 0.0
        if t2 >= 0.0:
            s2 = (
                0.42 * math.sin(2.0 * math.pi * 680.0 * t2) * math.exp(-t2 * 55.0)
                + 0.38 * math.sin(2.0 * math.pi * 2120.0 * t2) * math.exp(-t2 * 92.0)
            ) * min(1.0, t2 / 0.0015)
        out.append(0.75 * (s1 + s2))
    return out


def gen_touch_plush() -> list[float]:
    dur = 0.11
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(606)
    noise = [rng.uniform(-1.0, 1.0) * math.exp(-(i / SAMPLE_RATE) * 44.0) for i in range(n)]
    soft_noise = lowpass_1pole(noise, 460.0)
    out = []
    phase = 0.0
    for i in range(n):
        t = i / SAMPLE_RATE
        freq = 82.0 + 62.0 * math.exp(-t * 32.0)
        phase += 2.0 * math.pi * freq / SAMPLE_RATE
        puff = math.sin(phase) * math.exp(-t * 34.0)
        env = min(1.0, t / 0.006)
        out.append(env * (0.58 * puff + 0.65 * soft_noise[i]))
    return out


def gen_touch_floor() -> list[float]:
    dur = 0.13
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(707)
    noise = [rng.uniform(-1.0, 1.0) * math.exp(-(i / SAMPLE_RATE) * 58.0) for i in range(n)]
    damped_noise = lowpass_1pole(noise, 720.0)
    out = []
    phase = 0.0
    for i in range(n):
        t = i / SAMPLE_RATE
        freq = 76.0 + 92.0 * math.exp(-t * 38.0)
        phase += 2.0 * math.pi * freq / SAMPLE_RATE
        deck = (
            0.65 * math.sin(phase) * math.exp(-t * 28.0)
            + 0.28 * math.sin(2.0 * math.pi * 315.0 * t) * math.exp(-t * 46.0)
        )
        env = min(1.0, t / 0.003)
        out.append(env * (deck + 0.45 * damped_noise[i]))
    return out


def gen_touch_acrylic() -> list[float]:
    dur = 0.12
    n = int(SAMPLE_RATE * dur)
    rng = random.Random(808)
    out = []
    for i in range(n):
        t = i / SAMPLE_RATE
        knock = (
            0.46 * math.sin(2.0 * math.pi * 980.0 * t) * math.exp(-t * 42.0)
            + 0.36 * math.sin(2.0 * math.pi * 1760.0 * t) * math.exp(-t * 54.0)
            + 0.22 * math.sin(2.0 * math.pi * 2840.0 * t) * math.exp(-t * 72.0)
            + 0.16 * rng.uniform(-1.0, 1.0) * math.exp(-t * 140.0)
        )
        env = min(1.0, t / 0.0012)
        out.append(env * knock)
    return out


def gen_coin_insert() -> list[float]:
    dur = 0.26
    n = int(SAMPLE_RATE * dur)
    out = []
    for i in range(n):
        t = i / SAMPLE_RATE
        # Initial slot metallic clink
        clink = (
            0.30 * math.sin(2.0 * math.pi * 2450.0 * t)
            + 0.22 * math.sin(2.0 * math.pi * 3820.0 * t)
        ) * math.exp(-t * 75.0) * min(1.0, t / 0.0015)

        # Warm B5 chime at 40ms
        t1 = t - 0.040
        n1 = 0.0
        if t1 >= 0.0:
            n1 = (
                0.45 * math.sin(2.0 * math.pi * 987.77 * t1)
                + 0.16 * math.sin(2.0 * math.pi * 1975.53 * t1)
            ) * math.exp(-t1 * 22.0) * min(1.0, t1 / 0.002)

        # Bright E6 chime at 100ms
        t2 = t - 0.100
        n2 = 0.0
        if t2 >= 0.0:
            n2 = (
                0.55 * math.sin(2.0 * math.pi * 1318.51 * t2)
                + 0.20 * math.sin(2.0 * math.pi * 2637.02 * t2)
            ) * math.exp(-t2 * 14.0) * min(1.0, t2 / 0.002)

        out.append(clink + n1 + n2)
    return out


def gen_prize_win() -> list[float]:
    dur = 0.90
    n = int(SAMPLE_RATE * dur)
    # Cozy warm celesta Cmaj9 arpeggio: C5, E5, G5, B5, C6
    notes = [
        (0.00, 523.25, 0.42),
        (0.09, 659.25, 0.44),
        (0.18, 783.99, 0.48),
        (0.27, 987.77, 0.50),
        (0.36, 1046.50, 0.62),
    ]
    out = [0.0] * n
    for start, freq, amp in notes:
        for i in range(int(start * SAMPLE_RATE), n):
            t = (i / SAMPLE_RATE) - start
            env = min(1.0, t / 0.005) * math.exp(-t * 5.2)
            tone = (
                1.00 * math.sin(2.0 * math.pi * freq * t)
                + 0.26 * math.sin(2.0 * math.pi * freq * 2.0 * t) * math.exp(-t * 4.0)
                + 0.08 * math.sin(2.0 * math.pi * freq * 3.0 * t) * math.exp(-t * 8.0)
            )
            out[i] += amp * env * tone
    # Smooth tail fade-out on final 30ms
    fade = int(0.03 * SAMPLE_RATE)
    for k in range(fade):
        out[n - 1 - k] *= k / fade
    return out


def main() -> None:
    clips = {
        "sfx_gantry_motor.wav": gen_gantry_motor(),
        "sfx_winch_cable.wav": gen_winch_cable(),
        "sfx_claw_close.wav": gen_claw_close(),
        "sfx_claw_release.wav": gen_claw_release(),
        "sfx_stop_brake.wav": gen_stop_brake(),
        "sfx_touch_plush.wav": gen_touch_plush(),
        "sfx_touch_floor.wav": gen_touch_floor(),
        "sfx_touch_acrylic.wav": gen_touch_acrylic(),
        "sfx_coin_insert.wav": gen_coin_insert(),
        "sfx_prize_win.wav": gen_prize_win(),
    }
    total_bytes = 0
    for name, samples in clips.items():
        write_wav(name, samples)
        path = os.path.join(OUT_DIR, name)
        sz = os.path.getsize(path)
        total_bytes += sz
        print(f"Generated {name:24s} ({len(samples):5d} samples, {sz:6d} bytes)")
    print(f"Total audio assets size: {total_bytes / 1024.0:.1f} KB")


if __name__ == "__main__":
    main()
