"""Generate left & right asymmetric half-cone nipper guide tip STLs for RG2 cutter fingers.

Geometry (in tip local frame, mounted at finger front tip):
  - Z in [0, length]      : +Z points forward (approach direction)
  - Inner face (x = 0)    : flat, vertical, parallel to gripper center plane -> zero left/right
                            tip collision at full blade closure (q = 1.18 rad) & clean funneling
  - Outer surface (+X on left, -X on right):
                            smooth half-cone tapering from elliptical base (rx, ry) to a gently
                            rounded nose (r_tip) at z = length -> parts tangled stems outward!
"""

import math
import os
import struct
import numpy as np


def generate_half_cone_mesh(
    rx: float = 0.011,      # outward half-width at base (m)
    ry: float = 0.0085,     # half-height in Y at base (m)
    length: float = 0.022,  # forward protrusion length (m)
    r_tip: float = 0.0015,  # gentle nose radius at tip to prevent tunneling/bruising (m)
    n_arc: int = 16,        # angular resolution of outer semicircle
    flip_x: bool = False,   # False: left finger (+X outward), True: right finger (-X outward)
):
    sx = -1.0 if flip_x else 1.0
    # Angles from -pi/2 to +pi/2: cos(a) >= 0 (outward X), sin(a) in [-1, 1] (Y)
    angles = np.linspace(-math.pi * 0.5, math.pi * 0.5, n_arc + 1)

    verts = []
    # Ring 0: base (z = 0), n_arc + 1 points along semicircle
    for a in angles:
        verts.append([sx * rx * math.cos(a), ry * math.sin(a), 0.0])
    # Ring 1: tip nose (z = length), tiny rounded semicircle (r_tip) so watertight & non-degenerate
    tip_rx = r_tip
    tip_ry = r_tip
    for a in angles:
        verts.append([sx * tip_rx * math.cos(a), tip_ry * math.sin(a), length])

    # Center vertices for base cap and tip cap on the flat inner line (x = 0, y = 0)
    base_center_idx = len(verts)
    verts.append([0.0, 0.0, 0.0])
    tip_center_idx = len(verts)
    verts.append([0.0, 0.0, length])

    verts = np.array(verts, dtype=np.float32)
    n_ring = n_arc + 1
    faces = []

    # Outer conical surface (quads split into 2 tris)
    for i in range(n_arc):
        b0 = i
        b1 = i + 1
        t0 = n_ring + i
        t1 = n_ring + i + 1
        faces.append((b0, b1, t1))
        faces.append((b0, t1, t0))

    # Flat inner face (x = 0): connects angle[n_arc] (+Y) down to angle[0] (-Y)
    # Corners: b_top = n_arc, b_bot = 0, t_top = n_ring + n_arc, t_bot = n_ring + 0
    faces.append((n_arc, 0, n_ring + 0))
    faces.append((n_arc, n_ring + 0, n_ring + n_arc))

    # Base cap (z = 0, normal -Z)
    for i in range(n_arc):
        faces.append((base_center_idx, i + 1, i))

    # Tip cap (z = length, normal +Z)
    for i in range(n_arc):
        faces.append((tip_center_idx, n_ring + i, n_ring + i + 1))

    if flip_x:
        # Mirroring X flips winding order -> invert triangles so all normals point outward
        faces = [(a, c, b) for (a, b, c) in faces]

    return verts, faces


def save_stl(filename: str, verts: np.ndarray, faces):
    os.makedirs(os.path.dirname(filename), exist_ok=True)
    with open(filename, "wb") as f:
        f.write(b"\0" * 80)
        f.write(struct.pack("<I", len(faces)))
        for a, b, c in faces:
            p1, p2, p3 = verts[a], verts[b], verts[c]
            n = np.cross(p2 - p1, p3 - p1)
            norm = np.linalg.norm(n)
            if norm > 1e-12:
                n = n / norm
            f.write(struct.pack("<3f", *n))
            f.write(struct.pack("<3f", *p1))
            f.write(struct.pack("<3f", *p2))
            f.write(struct.pack("<3f", *p3))
            f.write(struct.pack("<H", 0))


if __name__ == "__main__":
    base_dir = "/home/ubuntu/cobot3_ws/isaacpjt/M0609/robot/rg2/meshes/visual"
    lv, lf = generate_half_cone_mesh(flip_x=False)
    rv, rf = generate_half_cone_mesh(flip_x=True)
    l_path = os.path.join(base_dir, "left_nipper_tip.stl")
    r_path = os.path.join(base_dir, "right_nipper_tip.stl")
    save_stl(l_path, lv, lf)
    save_stl(r_path, rv, rf)
    print(f"Saved {l_path} ({len(lv)} verts, {len(lf)} tris)")
    print(f"Saved {r_path} ({len(rv)} verts, {len(rf)} tris)")
