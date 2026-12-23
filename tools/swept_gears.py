"""Generate twisted gears with known phase and a stationary cylindrical bore."""
from math import atan2, cos, sin, radians, pi, tau
from pathlib import Path
from struct import pack

from example_gears import ring


def cap(rim, bore):
    # Bring each flank down radially first. Joining the tilted flank straight
    # to a stationary bore can produce inverted triangles at the tooth roots.
    angle = lambda p: atan2(p[1], p[0]) % tau
    r = min((x*x + y*y)**0.5 for x, y, _ in rim) * 0.9
    inner = [(r*cos(angle(p)), r*sin(angle(p)), p[2]) for p in rim]
    for i in range(len(rim)):
        j = (i+1) % len(rim)
        yield rim[i], rim[j], inner[i]
        yield rim[j], inner[j], inner[i]
    inner.sort(key=angle)
    i = j = -1
    while i+1 < len(inner) or j+1 < len(bore):
        if j+1 == len(bore) or (i+1 < len(inner) and angle(inner[i+1]) < angle(bore[j+1])):
            yield inner[i], inner[i+1], bore[j]
            i += 1
        else:
            yield inner[i], bore[j+1], bore[j]
            j += 1


def swept(count, phase, steps=16, taper=0):
    outer = ring(count)

    def loops(t):
        theta = phase(t)
        z = (t - 0.5) * 18
        s, c = sin(theta)*(1-t*taper), cos(theta)*(1-t*taper)
        rim = [(x*c-y*s, y*c+x*s, z) for x, y in outer]
        bore = [(8*cos(i*tau/96), 8*sin(i*tau/96), z) for i in range(96)]
        return rim, bore

    faces = []
    a, b = loops(0)
    faces.extend(f[::-1] for f in cap(a, b))
    for k in range(1, steps+1):
        c, d = a, b
        a, b = loops(k / steps)
        for lo, hi in [(c, a), (b, d)]:
            for i in range(len(lo)):
                j = (i+1) % len(lo)
                faces.extend([(lo[i], lo[j], hi[j]), (hi[j], hi[i], lo[i])])
    faces.extend(cap(a, b))
    return pack('<80sI', b'STL-MDL | swept profile', len(faces)) + b''.join(
        pack('<12x9f2x', *a, *b, *c) for a, b, c in faces)


if __name__ == '__main__':
    out = Path(__file__).resolve().parents[1] / 'examples'
    (out / 'helix.stl').write_bytes(swept(20, lambda t: radians(-10) * t))
    (out / 'arc.stl').write_bytes(swept(16, lambda t: radians(13) * sin(t * pi)))
