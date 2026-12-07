#!/usr/bin/env python3
"""Generate a cozy warm studio softbox equirectangular Radiance .hdr for Filament cmgen."""
import math
import struct
import sys


def float_to_rgbe(r: float, g: float, b: float) -> bytes:
    v = max(r, g, b)
    if v < 1e-32:
        return b"\x00\x00\x00\x00"
    m, e = math.frexp(v)
    scale = m * 256.0 / v
    return bytes((
        min(255, max(0, int(r * scale))),
        min(255, max(0, int(g * scale))),
        min(255, max(0, int(b * scale))),
        min(255, max(0, e + 128)),
    ))


def generate_hdr(out_path: str, width: int = 256, height: int = 128) -> None:
    with open(out_path, "wb") as f:
        f.write(b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n")
        f.write(f"-Y {height} +X {width}\n".encode("ascii"))
        for y in range(height):
            theta = (y + 0.5) / height * math.pi  # 0 = zenith (+Y), pi = nadir (-Y)
            sin_t = math.sin(theta)
            cos_t = math.cos(theta)
            row = bytearray()
            for x in range(width):
                phi = (x + 0.5) / width * 2.0 * math.pi
                dx = sin_t * math.cos(phi)
                dy = cos_t
                dz = sin_t * math.sin(phi)

                # Base warm cream studio dome (linear RGB)
                up = max(0.0, dy)
                down = max(0.0, -dy)
                r = 0.42 + 0.48 * up + 0.14 * down
                g = 0.37 + 0.43 * up + 0.11 * down
                b = 0.32 + 0.35 * up + 0.09 * down

                # Overhead warm key softbox (+Y, slight +Z front)
                key_dot = max(0.0, 0.15 * dx + 0.90 * dy + 0.41 * dz)
                key_glow = (key_dot ** 8) * 3.8
                r += key_glow * 1.05
                g += key_glow * 0.96
                b += key_glow * 0.82

                # Soft cool-lavender side fill (-X) for gentle form separation
                fill_dot = max(0.0, -0.85 * dx + 0.35 * dy + 0.39 * dz)
                fill_glow = (fill_dot ** 5) * 0.85
                r += fill_glow * 0.82
                g += fill_glow * 0.88
                b += fill_glow * 1.02

                # Warm peach rim accent (+X, -Z)
                rim_dot = max(0.0, 0.80 * dx + 0.25 * dy - 0.54 * dz)
                rim_glow = (rim_dot ** 6) * 0.70
                r += rim_glow * 1.05
                g += rim_glow * 0.85
                b += rim_glow * 0.72

                row.extend(float_to_rgbe(r, g, b))
            f.write(row)


if __name__ == "__main__":
    generate_hdr(sys.argv[1])
