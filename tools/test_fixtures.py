"""Rebuild regression fixtures with manifold3d 4.0, trimesh 5.2 and numpy."""

from manifold3d import Manifold as M
import trimesh
import numpy as np
from pathlib import Path

out = Path(__file__).resolve().parents[1] / "tests" / "fixtures"
out.mkdir(exist_ok=True)


def box(x=100, y=60, z=28):
    return M.cube((x, y, z), True)


def bore(r=6, sides=48, angle=0, u=0, v=0, z=0, h=240):
    return (
        M.cylinder(h, r, quality=sides, center=True)
        .rotate([0, angle, 0])
        .translate((u, v, z))
    )


def save(name, m):
    a = m.to_mesh()
    t = trimesh.Trimesh(
        np.asarray(a.vert_properties)[:, :3], a.tri_verts, process=False
    )
    assert t.is_watertight and t.volume > 0
    t.export(out / (name + ".stl"))
    print(name, len(t.faces), t.volume)


save("tilt", box() - bore(7.5, 48, 32))
save("small", box() - bore(0.65, 60, -28, -18, 8))
save("wide", box() - bore(20, 96, 23))
save(
    "three",
    box(100, 70) - bore(9, 40, 25, -25) - bore(4, 32, -14, 2) - bore(8, 36, 21, 26),
)
save("plate", box() - bore(12, 80, 0, -22) - bore(1, 64, 0, 20) - bore(4, 80, 0, 0))
save("cavity", box() - box(54, 24, 16))
save("closed", box() - bore(7.5, 32, 28, 0, 0, 0, 18))
save("chamber", box() - box(54, 24, 16).rotate((15, 0, 25)))
save("blind", box() - bore(8, 32, 30, -12, 0, 30, 60))
save("blindz", box() - bore(8, 36, 0, -12, 0, 30, 60))
save("sphere", M.sphere(40, 64))
save("spherical", box() - M.sphere(10, 16))
save("elbow", box() - bore(6, 32, 90) - bore(6, 32, 0))
save("step", bore(35, 128, h=10) + bore(18, 96, h=23) - bore(9, 80))
save("tube", bore(35, 144, h=46) - bore(32, 144))
save("boss", box() + box(16, 30, 24).translate((22, 7, 17)) - bore(4, 32, 0, 22, 7))

# A square socket blending into circular lobes, with a round through bore.
cube = box(60, 60, 60)
socket = box(24, 24, 32) + bore(15, 128, h=32)
save("socket", cube - socket.translate((0, 0, 16)) - bore(8, 96))
save("sealed_socket", cube - socket)
save("dense_void", cube - M.sphere(17, 64))
