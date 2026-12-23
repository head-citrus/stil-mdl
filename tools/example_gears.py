"""Regenerate the two included involute test STLs. Python standard library only."""

import math
import struct
from pathlib import Path


def involute(angle):
    return math.tan(angle) - angle


def ring(teeth, module=4.0):
    pitch = module * teeth / 2
    pressure = math.radians(20)
    base = pitch * math.cos(pressure)
    root = pitch - 1.25 * module
    tip = pitch + module
    half_tooth = (math.pi / 2 - 0.065) / teeth
    start = max(root, base)
    profile = []
    for i in range(6):
        radius = start + (tip - start) * i / 5
        angle = half_tooth + involute(pressure) - involute(math.acos(base / radius))
        profile.append((-angle, radius))
    foot = profile[0][0]
    side = [(foot - 0.085 / teeth, root), (foot - 0.02 / teeth, root + 0.16)]
    if start <= root + 0.16:
        side = []
    flank = side + profile
    polar = flank + [(0, tip)] + [(-a, r) for a, r in reversed(flank)]
    polar += [(math.pi / teeth, root)]
    out = []
    for k in range(teeth):
        for a, r in polar:
            theta = math.tau * k / teeth + a
            out.append((r * math.cos(theta), r * math.sin(theta)))
    return out


def gear(teeth):
    outer = ring(teeth)
    n = len(outer)
    bore = [
        (8 * math.cos(a), 8 * math.sin(a)) for a in (math.atan2(y, x) for x, y in outer)
    ]
    faces = []
    for i in range(n):
        j = (i + 1) % n
        a, b = outer[i], outer[j]
        c, d = bore[i], bore[j]
        # The bore samples follow the tooth sector. Its high angular
        # resolution also exercises the automatic chord simplifier.
        for u, v in [(a, b), (d, c)]:
            faces += [[(*u, -5), (*v, -5), (*v, 5)], [(*u, -5), (*v, 5), (*u, 5)]]
        for tri in [(a, b, c), (b, d, c)]:
            faces += [[(*p, 5) for p in tri], [(*p, -5) for p in reversed(tri)]]
    data = bytearray(
        struct.pack("<80sI", b"STL to MDL | involute spur gear", len(faces))
    )
    for a, b, c in faces:
        u = [x - y for x, y in zip(b, a)]
        v = [x - y for x, y in zip(c, a)]
        normal = [u[i - 2] * v[i - 1] - u[i - 1] * v[i - 2] for i in range(3)]
        length = math.hypot(*normal)
        data += struct.pack("<12fH", *(x / length for x in normal), *a, *b, *c, 0)
    return data


if __name__ == "__main__":
    for count in (16, 24):
        (
            Path(__file__).resolve().parents[1] / "examples" / f"gear_{count}.stl"
        ).write_bytes(gear(count))
