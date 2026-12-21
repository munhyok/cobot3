"""Generate left & right rounded-tip nipper jaw STLs for RG2 cutter fingers (Option A - Short Rounded).

Geometry (in jaw local frame, mounted at finger front tip: xyz = (±0.0175, 0.0050, 0.052)):
  - Z in [0, length_work]          : 24 mm tapered working section (finger Z = 52..76 mm)
                                     hosts slim Prismatic sponge pad on inner face (Z = 56..76 mm)
                                     and upper right-triangle blade right above top shoulder
  - Z in [length_work, length_tot] : 4 mm smooth rounded dome cap (finger Z = 76..80 mm)
                                     eliminates the 14 mm pointy overhang while gently parting stems
  - Inner face (x = 0)             : flat, vertical, parallel to gripper center plane -> zero left/right
                                     jaw collision at full closure (q = 1.18 rad)
  - Outer surface (+X left, -X right): strictly convex multi-ring rounded-D dome so PhysX
                                       convexHull collider matches the rendered mesh cleanly
"""

import math
import os
from pathlib import Path
import struct
import numpy as np


def generate_nipper_jaw_mesh(
    rx_base: float = 0.0095,    # outward half-width at finger mount (z = 0, finger Z = 52mm)
    ry_base: float = 0.0055,    # half-height in Y at base (Y = 5.0 ± 5.5 -> [-0.5, +10.5] mm)
    rx_mid: float = 0.0074,     # outward half-width at sponge front (z = 24mm, finger Z = 76mm)
    ry_mid: float = 0.0050,     # half-height in Y at sponge front (Y = 5.0 ± 5.0 -> [0.0, +10.0] mm)
    length_work: float = 0.024, # rear working section length (m) matching sponge end Z = 76mm
    length_nose: float = 0.004, # short rounded dome cap length (m) -> total length = 28 mm (Z = 80mm)
    r_tip: float = 0.0008,      # tiny smooth pole radius at dome apex (m) to avoid degenerate triangles
    p_body: float = 0.45,       # superellipse fullness on working section -> encloses compressed sponge with 0 poke-through
    n_arc: int = 20,            # angular resolution of outer profile
    n_dome: int = 4,            # longitudinal rings for smooth rounded front dome
    flip_x: bool = False,       # False: left finger (+X outward), True: right finger (-X outward)
):
    sx = -1.0 if flip_x else 1.0
    length_tot = length_work + length_nose
    angles = np.linspace(-math.pi * 0.5, math.pi * 0.5, n_arc + 1)
    n_ring = n_arc + 1

    # Choose initial dome angle theta_0 so slope at z = length_work is strictly steeper than working-section taper
    slope_x = (rx_base - rx_mid) / length_work
    slope_y = (ry_base - ry_mid) / length_work
    req_tan = max(slope_x * length_nose / rx_mid, slope_y * length_nose / ry_mid)
    theta_0 = math.atan(req_tan) + 0.08
    s0, c0 = math.sin(theta_0), math.cos(theta_0)

    # Multi-ring strictly convex profile: working section (ring 0->1) + smooth rounded dome (ring 1..1+n_dome)
    rings = [
        (0.0, rx_base, ry_base, p_body),
        (length_work, rx_mid, ry_mid, p_body),
    ]
    for k in range(1, n_dome + 1):
        frac = k / float(n_dome)
        th = theta_0 + frac * (math.pi * 0.5 - theta_0)
        z_k = length_work + length_nose * (math.sin(th) - s0) / (1.0 - s0)
        scale_k = max(0.0, math.cos(th) / c0)
        rx_k = max(r_tip, rx_mid * scale_k)
        ry_k = max(r_tip, ry_mid * scale_k)
        p_k = p_body + (1.0 - p_body) * frac
        rings.append((z_k, rx_k, ry_k, p_k))

    verts = []
    for z, rx, ry, p in rings:
        for a in angles:
            ca = max(0.0, math.cos(a))
            sa = math.sin(a)
            x_val = sx * rx * (ca ** p)
            y_val = ry * math.copysign(abs(sa) ** p, sa)
            verts.append([x_val, y_val, z])

    # Center vertices for base cap and tip cap on the flat inner line (x = 0, y = 0)
    base_center_idx = len(verts)
    verts.append([0.0, 0.0, 0.0])
    tip_center_idx = len(verts)
    verts.append([0.0, 0.0, length_tot])

    verts = np.array(verts, dtype=np.float32)
    faces = []

    # Outer lofted surface across consecutive rings (ring 0->1 working section, ring 1->2 nose)
    for r in range(len(rings) - 1):
        off0 = r * n_ring
        off1 = (r + 1) * n_ring
        for i in range(n_arc):
            b0 = off0 + i
            b1 = off0 + i + 1
            t0 = off1 + i
            t1 = off1 + i + 1
            faces.append((b0, b1, t1))
            faces.append((b0, t1, t0))

        # Flat inner face (x = 0) for this segment: connects top (+Y, index n_arc) down to bottom (-Y, index 0)
        faces.append((off0 + n_arc, off0 + 0, off1 + 0))
        faces.append((off0 + n_arc, off1 + 0, off1 + n_arc))

    # Base cap (z = 0, normal -Z)
    for i in range(n_arc):
        faces.append((base_center_idx, i + 1, i))

    # Tip cap (z = length_tot, normal +Z)
    top_off = (len(rings) - 1) * n_ring
    for i in range(n_arc):
        faces.append((tip_center_idx, top_off + i, top_off + i + 1))

    if flip_x:
        # Mirroring X flips winding order -> invert triangles so all normals point outward
        faces = [(a, c, b) for (a, b, c) in faces]

    return verts, faces


# Backward-compatible alias
generate_half_cone_mesh = generate_nipper_jaw_mesh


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
    base_dir = str(Path(__file__).resolve().parent / "rg2" / "meshes" / "visual")
    lv, lf = generate_nipper_jaw_mesh(flip_x=False)
    rv, rf = generate_nipper_jaw_mesh(flip_x=True)
    l_path = os.path.join(base_dir, "left_nipper_tip.stl")
    r_path = os.path.join(base_dir, "right_nipper_tip.stl")
    save_stl(l_path, lv, lf)
    save_stl(r_path, rv, rf)
    print(f"Saved {l_path} ({len(lv)} verts, {len(lf)} tris, bbox={lv.min(0).round(5)}..{lv.max(0).round(5)})")
    print(f"Saved {r_path} ({len(rv)} verts, {len(rf)} tris, bbox={rv.min(0).round(5)}..{rv.max(0).round(5)})")
