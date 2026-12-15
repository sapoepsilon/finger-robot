#!/usr/bin/env python3
"""Build a unified, redistributable Three.js Y-up GLB scene and JS metadata bundle
for the MBP14 Finger Robot V4.1b rig.

Uses only Python stdlib, numpy, and trimesh. Excludes third-party vendor CAD,
desk photos, and machine-specific local paths.

Default paths (relative to this script):
  --src       ./v4.1b        (expects stls/*.stl and reference/board_assembled.glb,
                              or a raw v4.1 layout with presser/, camera/, board_1to1/)
  --out-glb   ./v4.1b/models/rig_scene.glb
  --copy-glb  ../docs/assets/rig_scene.glb
  --out-js    ../docs/assets/scene-data.js
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import shutil
import struct
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import trimesh
from trimesh.visual import TextureVisuals
from trimesh.visual.material import PBRMaterial

# ---------------------------------------------------------------------------
# Authoritative Mechanical & Board Constants (mm, physical Z-up frame)
# Physical Z-up: +X = user's right, +Y = away from user (rear), +Z = up.
# Export Y-up (Three.js / glTF meters): X = +X_phys * 0.001, Y = +Z_phys * 0.001, Z = -Y_phys * 0.001.
# ---------------------------------------------------------------------------

# MacBook Pro 14" (MacBookPro18,4)
MBP_W = 312.6
MBP_D = 221.2
MBP_CORNER_R = 9.0
MBP_FOOT_DIA = 20.5
MBP_FOOT_H = 1.8
MBP_FOOT_INSET = 26.8
MBP_DECK_Z = 13.0
MBP_LID_THK = 4.3
MBP_LID_OPEN_DEG = 105.0
MBP_HINGE_Y_AUTH = 8.0
MBP_SCREEN_W = 302.4
MBP_SCREEN_H = 196.4
MBP_SCREEN_CENTER_UP = 119.5

HDMI_Y_AUTH = (17.5, 37.5)
TB4_Y_AUTH = (41.7, 50.1)
SDXC_Y_AUTH = (57.0, 86.0)

TOUCHID_CX = 284.4
TOUCHID_CY_AUTH = 22.5
TOUCHID_SIZE = 16.0
TOUCHID_Z = (12.8, 13.2)

# Presser V4.1b bench trial alignment: X = 0, Y = +3 ticks (+3.6 mm toward user = -3.6 mm in Y_phys)
PRESSER_TRIAL_DY_PHYS = -3.6

# SG90 Micro Servo in carriage cavity (after Y+3 trial shift)
SG90_HORN_X = 284.4
SG90_SHAFT_Y_AUTH = 39.8 - PRESSER_TRIAL_DY_PHYS  # 43.4 mm
SG90_SHAFT_Y_PHYS = -SG90_SHAFT_Y_AUTH            # -43.4 mm
SG90_SHAFT_Z = 32.5
SG90_BODY_X = (291.4, 314.1)                      # 22.7 mm
SG90_BODY_Y_PHYS = (SG90_SHAFT_Y_PHYS - 5.9, SG90_SHAFT_Y_PHYS + 16.5)  # (-49.3, -26.9) = 22.4 mm
SG90_BODY_Z = (SG90_SHAFT_Z - 5.9, SG90_SHAFT_Z + 5.9)                  # (26.6, 38.4) = 11.8 mm
SG90_FLANGE_X = (295.7, 298.2)                    # 2.5 mm thick
SG90_FLANGE_Y_PHYS = (SG90_SHAFT_Y_PHYS - 10.65, SG90_SHAFT_Y_PHYS + 21.25)  # 31.9 mm
SG90_HOLE_Y_PHYS = (SG90_SHAFT_Y_PHYS - 8.5, SG90_SHAFT_Y_PHYS + 19.1)       # -51.9, -24.3 (27.6 c-c)

# Freenove FNK0085 cradle-to-world transform (authoring frame, 5 deg tilt)
CAM_TILT_NOM_DEG = 5.0
PCB_Y_CRADLE = 13.0
PCB_Z_CRADLE = 3.6

# Exact print-STL -> physical Z-up assembled-frame rigid matrices (verified <= 1.3e-5 mm vs CAD exports)
PRINT_TO_PHYS_MM: Dict[str, List[List[float]]] = {
    "stand": [
        [1.0, 0.0, 0.0, 307.75],
        [0.0, 1.0, 0.0, -21.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "slider": [
        [1.0, 0.0, 0.0, 331.600006104],
        [0.0, 1.0, 0.0, -2.0 + PRESSER_TRIAL_DY_PHYS],
        [0.0, 0.0, 1.0, 16.5],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "carriage": [
        [1.0, 0.0, 0.0, 306.75],
        [0.0, -1.0, 0.0, -31.25 + PRESSER_TRIAL_DY_PHYS],
        [0.0, 0.0, -1.0, 43.599998474],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "horn_cam": [
        [0.0, 0.0, 1.0, 280.600000048],
        [1.0, 0.0, 0.0, -36.899999905 + PRESSER_TRIAL_DY_PHYS],
        [0.0, 1.0, 0.0, 41.800000191],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "leaf_shoe": [
        [0.0, 0.0, 1.0, 277.5],
        [0.0, 1.0, 0.0, -44.995466709 + PRESSER_TRIAL_DY_PHYS],
        [-1.0, 0.0, 0.0, 28.610984802],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "cam_base": [
        [0.0, -1.0, 0.0, 156.3],
        [1.0, 0.0, 0.0, -347.5],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "freenove_holder_v4b": [
        [-1.0, 0.0, 0.0, 158.8],
        [0.0, 0.087155743, -0.996194698, -345.068098765],
        [0.0, -0.996194698, -0.087155743, 84.625826525],
        [0.0, 0.0, 0.0, 1.0],
    ],
    "usb_keeper_v4b": [
        [-1.0, 0.0, 0.0, 156.3],
        [0.0, -0.087155743, 0.996194698, -350.932585147],
        [0.0, 0.996194698, 0.087155743, 55.278025712],
        [0.0, 0.0, 0.0, 1.0],
    ],
}


# ---------------------------------------------------------------------------
# Transform & Mesh Helpers (pure numpy + trimesh)
# ---------------------------------------------------------------------------

def mat_translate(dx: float, dy: float, dz: float) -> np.ndarray:
    m = np.eye(4, dtype=np.float64)
    m[:3, 3] = [dx, dy, dz]
    return m


def mat_rot_x(deg: float) -> np.ndarray:
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    m = np.eye(4, dtype=np.float64)
    m[1, 1], m[1, 2] = c, -s
    m[2, 1], m[2, 2] = s, c
    return m


def mat_rot_y(deg: float) -> np.ndarray:
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 2] = c, s
    m[2, 0], m[2, 2] = -s, c
    return m


def mat_rot_z(deg: float) -> np.ndarray:
    th = math.radians(deg)
    c, s = math.cos(th), math.sin(th)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 1] = c, -s
    m[1, 0], m[1, 1] = s, c
    return m


T_YUP_FROM_PHYS_MM = mat_rot_x(-90.0)


def phys_mm_to_yup_m(pt_phys_mm: Sequence[float]) -> List[float]:
    return [
        round(float(pt_phys_mm[0]) * 0.001, 6),
        round(float(pt_phys_mm[2]) * 0.001, 6),
        round(-float(pt_phys_mm[1]) * 0.001, 6),
    ]


def freenove_board_to_phys_matrix() -> np.ndarray:
    """4x4 transform mapping Freenove board-local (x, y, z mm relative to PCB origin)
    into physical Z-up world coordinates (mm)."""
    pfa = np.diag([1.0, -1.0, 1.0, 1.0])
    # Cradle -> cam_base (5 deg tilt)
    r0 = np.array([
        [0.0, 0.0, -1.0, 0.0],
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=np.float64)
    cb = mat_translate(0.0, 0.0, 50.0) @ mat_rot_y(-CAM_TILT_NOM_DEG) @ r0 @ mat_translate(0.0, -4.0, -2.8)
    t_cb = cb @ mat_translate(0.0, 0.0, -0.15)
    t_bw = mat_translate(MBP_W / 2.0, 345.0, 0.0) @ mat_rot_z(-90.0)
    t_pcb = mat_translate(0.0, PCB_Y_CRADLE, PCB_Z_CRADLE)
    return pfa @ t_bw @ t_cb @ t_pcb @ pfa


def map_board_local_to_phys(x_b: float, y_b: float, z_b: float) -> np.ndarray:
    """Map Freenove local authoring coordinates (as in generate_board.py) to physical Z-up mm."""
    # Because generate_board.py applies reflect_y_with_winding after T_auth,
    # a local authoring point (x_b, y_b, z_b) maps via PFA @ T_auth @ [x_b, y_b + 13, z_b + 3.6, 1].
    pfa = np.diag([1.0, -1.0, 1.0, 1.0])
    t_phys = freenove_board_to_phys_matrix()
    p_local_phys = np.array([x_b, -y_b, z_b, 1.0], dtype=np.float64)
    _ = pfa
    return (t_phys @ p_local_phys)[:3]


def make_pbr_material(
    name: str,
    hex_color: str,
    metallic: float = 0.05,
    roughness: float = 0.5,
    alpha: float = 1.0,
    double_sided: bool = False,
) -> PBRMaterial:
    h = hex_color.lstrip("#")
    r, g, b = int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)
    a = int(round(alpha * 255))
    kwargs = dict(
        name=name,
        baseColorFactor=[r, g, b, a],
        metallicFactor=float(metallic),
        roughnessFactor=float(roughness),
        doubleSided=bool(double_sided),
    )
    if alpha < 0.999:
        kwargs["alphaMode"] = "BLEND"
    return PBRMaterial(**kwargs)


def apply_creased_normals(mesh: trimesh.Trimesh, crease_deg: float = 36.0) -> trimesh.Trimesh:
    """Split vertices only across sharp edges > crease_deg and compute smooth normals per crease patch.

    Keeps curved cylinders/tubes smooth while keeping sharp CAD corners crisp.
    """
    m = mesh.copy()
    m.metadata.clear()
    if len(m.faces) == 0:
        return m
    verts = np.asarray(m.vertices, dtype=np.float64)
    faces = np.asarray(m.faces, dtype=np.int64)
    fnorm = np.asarray(m.face_normals, dtype=np.float64)
    cos_thr = math.cos(math.radians(crease_deg))

    # Build vertex -> incident face list
    n_verts = len(verts)
    v_faces: List[List[int]] = [[] for _ in range(n_verts)]
    for fi, (a, b, c) in enumerate(faces):
        v_faces[a].append(fi)
        v_faces[b].append(fi)
        v_faces[c].append(fi)

    new_verts: List[np.ndarray] = []
    new_norms: List[np.ndarray] = []
    new_faces = np.empty_like(faces)

    # For each original vertex, partition incident faces into connected smooth clusters
    for vi in range(n_verts):
        inc = v_faces[vi]
        if not inc:
            continue
        if len(inc) == 1:
            idx = len(new_verts)
            new_verts.append(verts[vi])
            new_norms.append(fnorm[inc[0]])
            fi = inc[0]
            for corner in range(3):
                if faces[fi, corner] == vi:
                    new_faces[fi, corner] = idx
            continue

        # Check fast path: all incident faces within crease threshold
        ns = fnorm[inc]
        if float(np.min(ns @ ns.T)) >= cos_thr:
            avg = ns.sum(axis=0)
            norm_len = float(np.linalg.norm(avg))
            n_vec = avg / norm_len if norm_len > 1e-12 else ns[0]
            idx = len(new_verts)
            new_verts.append(verts[vi])
            new_norms.append(n_vec)
            for fi in inc:
                for corner in range(3):
                    if faces[fi, corner] == vi:
                        new_faces[fi, corner] = idx
            continue

        # Greedy clustering by normal alignment around this vertex
        unassigned = list(inc)
        while unassigned:
            seed = unassigned.pop(0)
            cluster = [seed]
            seed_n = fnorm[seed]
            still = []
            for fj in unassigned:
                if float(np.dot(seed_n, fnorm[fj])) >= cos_thr:
                    cluster.append(fj)
                else:
                    still.append(fj)
            unassigned = still
            avg = fnorm[cluster].sum(axis=0)
            norm_len = float(np.linalg.norm(avg))
            n_vec = avg / norm_len if norm_len > 1e-12 else fnorm[seed]
            idx = len(new_verts)
            new_verts.append(verts[vi])
            new_norms.append(n_vec)
            for fi in cluster:
                for corner in range(3):
                    if faces[fi, corner] == vi:
                        new_faces[fi, corner] = idx

    out = trimesh.Trimesh(
        vertices=np.asarray(new_verts, dtype=np.float32),
        faces=new_faces,
        vertex_normals=np.asarray(new_norms, dtype=np.float32),
        process=False,
    )
    return out


def finalize_part(
    mesh: trimesh.Trimesh,
    material: PBRMaterial,
    transform_phys_mm: Optional[np.ndarray] = None,
    to_yup_meters: bool = True,
    crease_deg: float = 36.0,
) -> trimesh.Trimesh:
    m = mesh.copy()
    m.metadata.clear()
    if transform_phys_mm is not None:
        m.apply_transform(transform_phys_mm)
    if to_yup_meters:
        m.apply_transform(T_YUP_FROM_PHYS_MM)
        m.apply_scale(0.001)
    m = apply_creased_normals(m, crease_deg=crease_deg)
    m.visual = TextureVisuals(material=material)
    return m


def box_phys_mm(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> trimesh.Trimesh:
    ext = [abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)]
    ctr = [0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)]
    return trimesh.creation.box(extents=ext, transform=mat_translate(*ctr))


def cyl_axis_mm(axis: str, c0: float, c1: float, a: float, b: float, r: float, sections: int = 24) -> trimesh.Trimesh:
    h = abs(c1 - c0)
    mid = 0.5 * (c0 + c1)
    m = trimesh.creation.cylinder(radius=r, height=h, sections=sections)
    if axis == "z":
        m.apply_transform(mat_translate(a, b, mid))
    elif axis == "x":
        m.apply_transform(mat_translate(mid, a, b) @ mat_rot_y(90.0))
    elif axis == "y":
        m.apply_transform(mat_translate(a, mid, b) @ mat_rot_x(-90.0))
    else:
        raise ValueError(axis)
    return m


def rounded_rect_pts_2d(x0: float, x1: float, y0: float, y1: float, r: float, n_arc: int = 8) -> np.ndarray:
    corners = [
        (x1 - r, y1 - r, 0.0, 90.0),
        (x0 + r, y1 - r, 90.0, 180.0),
        (x0 + r, y0 + r, 180.0, 270.0),
        (x1 - r, y0 + r, 270.0, 360.0),
    ]
    pts: List[Tuple[float, float]] = []
    for cx, cy, a0, a1 in corners:
        for th in np.linspace(math.radians(a0), math.radians(a1), n_arc, endpoint=True):
            pts.append((cx + r * math.cos(th), cy + r * math.sin(th)))
    return np.asarray(pts, dtype=np.float64)


def extrude_convex_2d_z(pts_2d: np.ndarray, z0: float, z1: float) -> trimesh.Trimesh:
    """Watertight extrusion of a CCW convex 2D polygon along Z without external triangulation deps."""
    n = len(pts_2d)
    ctr = pts_2d.mean(axis=0)
    verts = np.vstack([
        np.column_stack([pts_2d, np.full(n, z0)]),
        np.column_stack([pts_2d, np.full(n, z1)]),
        [[ctr[0], ctr[1], z0], [ctr[0], ctr[1], z1]],
    ])
    bot_c = 2 * n
    top_c = 2 * n + 1
    faces: List[List[int]] = []
    for i in range(n):
        j = (i + 1) % n
        # bottom cap (outward normal -Z)
        faces.append([bot_c, j, i])
        # top cap (outward normal +Z)
        faces.append([top_c, n + i, n + j])
        # side quad
        faces.append([i, j, n + j])
        faces.append([i, n + j, n + i])
    m = trimesh.Trimesh(vertices=verts, faces=np.asarray(faces, dtype=np.int64), process=False)
    assert m.volume > 0, "extrude_convex_2d_z winding must be outward"
    return m


def catmull_rom_spline(ctrl_pts: Sequence[Sequence[float]], samples_per_seg: int = 10) -> np.ndarray:
    """Smooth centripetal-style Catmull-Rom polyline through control points."""
    pts = np.asarray(ctrl_pts, dtype=np.float64)
    if len(pts) < 2:
        return pts
    padded = np.vstack([pts[0] - (pts[1] - pts[0]), pts, pts[-1] + (pts[-1] - pts[-2])])
    out = []
    for i in range(1, len(padded) - 2):
        p0, p1, p2, p3 = padded[i - 1], padded[i], padded[i + 1], padded[i + 2]
        ts = np.linspace(0.0, 1.0, samples_per_seg, endpoint=(i == len(padded) - 3))
        for t in ts:
            t2, t3 = t * t, t * t * t
            pt = 0.5 * (
                (2.0 * p1)
                + (-p0 + p2) * t
                + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
                + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3
            )
            out.append(pt)
    return np.asarray(out, dtype=np.float64)


def sweep_tube(path_pts: np.ndarray, radius: float, sections: int = 10, cap_ends: bool = True) -> trimesh.Trimesh:
    """Sweep a circular cross-section along path_pts using parallel-transport frames."""
    pts = np.asarray(path_pts, dtype=np.float64)
    n_pts = len(pts)
    tangents = np.zeros_like(pts)
    tangents[0] = pts[1] - pts[0]
    tangents[-1] = pts[-1] - pts[-2]
    if n_pts > 2:
        tangents[1:-1] = pts[2:] - pts[:-2]
    norms = np.linalg.norm(tangents, axis=1, keepdims=True)
    tangents = tangents / np.maximum(norms, 1e-9)

    # Initial normal perpendicular to tangents[0]
    ref = np.array([0.0, 0.0, 1.0]) if abs(tangents[0, 2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    n0 = np.cross(tangents[0], ref)
    n0 /= np.linalg.norm(n0)
    b0 = np.cross(tangents[0], n0)

    angles = np.linspace(0.0, 2.0 * math.pi, sections, endpoint=False)
    cos_a, sin_a = np.cos(angles), np.sin(angles)

    rings = []
    cur_n, cur_b = n0, b0
    for i in range(n_pts):
        if i > 0:
            t_prev, t_cur = tangents[i - 1], tangents[i]
            axis = np.cross(t_prev, t_cur)
            sin_th = float(np.linalg.norm(axis))
            if sin_th > 1e-8:
                axis /= sin_th
                cos_th = float(np.clip(np.dot(t_prev, t_cur), -1.0, 1.0))
                # Rodrigues rotation of cur_n
                cur_n = (
                    cur_n * cos_th
                    + np.cross(axis, cur_n) * sin_th
                    + axis * float(np.dot(axis, cur_n)) * (1.0 - cos_th)
                )
            cur_n -= tangents[i] * float(np.dot(cur_n, tangents[i]))
            cur_n /= max(float(np.linalg.norm(cur_n)), 1e-9)
            cur_b = np.cross(tangents[i], cur_n)
        ring = pts[i] + radius * (np.outer(cos_a, cur_n) + np.outer(sin_a, cur_b))
        rings.append(ring)

    verts = np.vstack(rings)
    faces: List[List[int]] = []
    for i in range(n_pts - 1):
        r0 = i * sections
        r1 = (i + 1) * sections
        for j in range(sections):
            jn = (j + 1) % sections
            faces.append([r0 + j, r0 + jn, r1 + jn])
            faces.append([r0 + j, r1 + jn, r1 + j])

    if cap_ends:
        c_start_idx = len(verts)
        c_end_idx = len(verts) + 1
        verts = np.vstack([verts, pts[0], pts[-1]])
        for j in range(sections):
            jn = (j + 1) % sections
            faces.append([c_start_idx, jn, j])
            r_last = (n_pts - 1) * sections
            faces.append([c_end_idx, r_last + j, r_last + jn])

    m = trimesh.Trimesh(vertices=verts, faces=np.asarray(faces, dtype=np.int64), process=False)
    assert m.volume > 0, "sweep_tube winding must be outward"
    return m


# ---------------------------------------------------------------------------
# Sub-Assembly Builders (all constructed in physical Z-up mm, then Y-up m)
# ---------------------------------------------------------------------------

def build_mbp_meshes() -> Tuple[Dict[str, trimesh.Trimesh], Dict[str, np.ndarray]]:
    """Build crisp MacBook Pro 14" reference meshes in Y-up meters."""
    mat_alu = make_pbr_material("mbp_space_gray", "#7e8692", metallic=0.82, roughness=0.28)
    mat_lid = make_pbr_material("mbp_lid_gray", "#858d99", metallic=0.82, roughness=0.26)
    mat_feet = make_pbr_material("mbp_rubber", "#181b22", metallic=0.04, roughness=0.88)
    mat_bezel = make_pbr_material("mbp_bezel_black", "#0e1118", metallic=0.08, roughness=0.22)
    mat_screen = make_pbr_material("mbp_screen_glass", "#0a1324", metallic=0.14, roughness=0.10)
    mat_key = make_pbr_material("mbp_key_black", "#161a22", metallic=0.06, roughness=0.52)
    mat_sensor = make_pbr_material("mbp_touchid_ring", "#8f98a6", metallic=0.72, roughness=0.25)
    mat_kb_well = make_pbr_material("mbp_keyboard_well", "#232833", metallic=0.30, roughness=0.50)
    mat_port = make_pbr_material("mbp_port_dark", "#1a1f28", metallic=0.55, roughness=0.35)

    # 1. Base chassis slab (Z=1.8..13.0, R9 corners) + Touch ID keywell trim
    pts_outer = rounded_rect_pts_2d(0.0, MBP_W, -MBP_D, 0.0, MBP_CORNER_R, n_arc=8)
    kx0, kx1 = TOUCHID_CX - 8.3, TOUCHID_CX + 8.3
    ky0, ky1 = -TOUCHID_CY_AUTH - 8.3, -TOUCHID_CY_AUTH + 8.3
    base_slab = extrude_convex_2d_z(pts_outer, MBP_FOOT_H, MBP_DECK_Z)
    # Subtle dark anodized keyboard recess plate, key rows, and trackpad outline
    kb_well = box_phys_mm(18.0, 273.0, -116.0, -14.0, 12.95, 13.14)
    # 6 sleek keyboard rows (X=21..270, far clear of Touch ID X=276.4..292.4 and stand)
    key_rows = [
        box_phys_mm(21.0, 270.0, y0, y0 + 13.5, 13.10, 13.38)
        for y0 in (-30.0, -46.5, -63.0, -79.5, -96.0, -112.5)
    ]
    trackpad = box_phys_mm(91.0, 221.6, -211.0, -126.0, 12.95, 13.12)
    tid_ring_well = box_phys_mm(kx0, kx1, ky0, ky1, 12.95, 13.10)

    meshes: Dict[str, trimesh.Trimesh] = {}
    meshes["mbp_base"] = finalize_part(base_slab, mat_alu)
    meshes["mbp_keyboard_deck"] = finalize_part(
        trimesh.util.concatenate([kb_well, *key_rows, trackpad, tid_ring_well]), mat_kb_well
    )

    # 2. Four rubber feet sitting flat on Y_three = 0 (Z_phys = 0..1.8)
    feet = trimesh.util.concatenate([
        cyl_axis_mm("z", 0.0, MBP_FOOT_H, MBP_FOOT_INSET, -MBP_FOOT_INSET, MBP_FOOT_DIA / 2.0, 24),
        cyl_axis_mm("z", 0.0, MBP_FOOT_H, MBP_W - MBP_FOOT_INSET, -MBP_FOOT_INSET, MBP_FOOT_DIA / 2.0, 24),
        cyl_axis_mm("z", 0.0, MBP_FOOT_H, MBP_FOOT_INSET, -(MBP_D - MBP_FOOT_INSET), MBP_FOOT_DIA / 2.0, 24),
        cyl_axis_mm("z", 0.0, MBP_FOOT_H, MBP_W - MBP_FOOT_INSET, -(MBP_D - MBP_FOOT_INSET), MBP_FOOT_DIA / 2.0, 24),
    ])
    meshes["mbp_feet"] = finalize_part(feet, mat_feet)

    # 3. Open 105-deg lid: authoring T_lid = T(0, 8, 13) @ Rx(105) -> physical = PFA @ T_lid @ PFA
    pfa = np.diag([1.0, -1.0, 1.0, 1.0])
    t_lid_phys = pfa @ (mat_translate(0.0, MBP_HINGE_Y_AUTH, MBP_DECK_Z) @ mat_rot_x(MBP_LID_OPEN_DEG)) @ pfa
    # In authoring lid local: x=0..MBP_W, y=-8..213.2, z=0..4.3 -> physical lid local: y=-213.2..+8
    pts_lid = rounded_rect_pts_2d(0.0, MBP_W, -(MBP_D - MBP_HINGE_Y_AUTH), MBP_HINGE_Y_AUTH, MBP_CORNER_R, n_arc=8)
    lid_local = extrude_convex_2d_z(pts_lid, 0.0, MBP_LID_THK)
    meshes["mbp_lid_105"] = finalize_part(lid_local, mat_lid, transform_phys_mm=t_lid_phys)

    # 4. Bezel and active screen plane on user-facing front of lid (authoring z_loc <= 0)
    # In authoring lid local: screen center is y = 119.5 - 8 = 111.5, spans 302.4 x 196.4
    # In physical lid local (y negated): y_center = -111.5
    scr_cy_phys = -(MBP_SCREEN_CENTER_UP - MBP_HINGE_Y_AUTH)
    bezel_local = box_phys_mm(
        1.5, MBP_W - 1.5,
        -(MBP_D - MBP_HINGE_Y_AUTH) + 1.5, MBP_HINGE_Y_AUTH - 2.0,
        -0.35, 0.05,
    )
    notch_local = box_phys_mm(
        MBP_W / 2.0 - 14.0, MBP_W / 2.0 + 14.0,
        scr_cy_phys - MBP_SCREEN_H / 2.0 - 0.5, scr_cy_phys - MBP_SCREEN_H / 2.0 + 6.5,
        -0.70, -0.30,
    )
    meshes["mbp_bezel"] = finalize_part(
        trimesh.util.concatenate([bezel_local, notch_local]), mat_bezel, transform_phys_mm=t_lid_phys
    )
    scr_local = box_phys_mm(
        MBP_W / 2.0 - MBP_SCREEN_W / 2.0, MBP_W / 2.0 + MBP_SCREEN_W / 2.0,
        scr_cy_phys - MBP_SCREEN_H / 2.0, scr_cy_phys + MBP_SCREEN_H / 2.0,
        -0.55, -0.25,
    )
    meshes["mbp_screen"] = finalize_part(scr_local, mat_screen, transform_phys_mm=t_lid_phys)

    # 5. Touch ID keycap + crisp sensor ring
    tid_half = TOUCHID_SIZE / 2.0
    tid_cap = box_phys_mm(
        TOUCHID_CX - tid_half, TOUCHID_CX + tid_half,
        -TOUCHID_CY_AUTH - tid_half, -TOUCHID_CY_AUTH + tid_half,
        TOUCHID_Z[0], TOUCHID_Z[1],
    )
    meshes["mbp_touch_id"] = finalize_part(tid_cap, mat_key)
    tid_ring = trimesh.creation.annulus(r_min=4.8, r_max=5.6, height=0.08, sections=28)
    tid_ring.apply_transform(mat_translate(TOUCHID_CX, -TOUCHID_CY_AUTH, TOUCHID_Z[1] + 0.04))
    meshes["mbp_touch_id_ring"] = finalize_part(tid_ring, mat_sensor)

    # 6. Right-side port reliefs flush on X = 312.6 (HDMI, TB4, SDXC)
    meshes["mbp_port_hdmi"] = finalize_part(
        box_phys_mm(311.8, 312.75, -34.5, -20.9, 7.3, 10.9), mat_port
    )
    meshes["mbp_port_tb4"] = finalize_part(
        box_phys_mm(311.8, 312.75, -50.1, -41.7, 7.9, 10.7), mat_port
    )
    meshes["mbp_port_sdxc"] = finalize_part(
        box_phys_mm(311.8, 312.75, -84.0, -59.0, 8.0, 10.4), mat_port
    )

    # Compute screen world info for camera FOV checks & RIG_META
    scr_center_phys = (t_lid_phys @ np.array([MBP_W / 2.0, scr_cy_phys, -0.15, 1.0]))[:3]
    scr_normal_phys = (t_lid_phys[:3, :3] @ np.array([0.0, 0.0, -1.0]))
    meta = {
        "screen_center_phys": scr_center_phys,
        "screen_normal_phys": scr_normal_phys,
    }
    return meshes, meta


def build_sg90_meshes(dy_phys: float = PRESSER_TRIAL_DY_PHYS) -> Tuple[Dict[str, trimesh.Trimesh], np.ndarray]:
    """Build detailed SG90 micro servo + pivot-local horn meshes in Y-up meters."""
    mat_blue = make_pbr_material("sg90_translucent_blue", "#2563eb", metallic=0.05, roughness=0.22, alpha=0.84)
    mat_horn = make_pbr_material("sg90_white_nylon", "#f3f5f8", metallic=0.03, roughness=0.40)
    mat_spline = make_pbr_material("sg90_spline_nylon", "#e8ecf2", metallic=0.08, roughness=0.35)
    mat_steel = make_pbr_material("sg90_steel_screws", "#cbd5e1", metallic=0.88, roughness=0.24)
    mat_dark = make_pbr_material("sg90_phillips_dark", "#1e293b", metallic=0.40, roughness=0.45)

    sy = -39.8 + dy_phys  # -43.4 mm
    sz = SG90_SHAFT_Z     # 32.5 mm

    # Main body (22.7 x 22.4 x 11.8 mm) kept strictly inside carriage cavity (X 291.4..314.1)
    # Build lower case (295.7..314.1), upper gearbox housing (291.4..295.7), and mounting flange with U-slots
    body_parts = [
        # Lower motor case (298.2..313.8) + bottom cap rim
        box_phys_mm(298.2, 313.7, sy - 5.9, sy + 16.5, sz - 5.85, sz + 5.85),
        box_phys_mm(313.5, 314.1, sy - 5.6, sy + 16.2, sz - 5.55, sz + 5.55),
        # Upper gearbox housing (291.45..295.7)
        box_phys_mm(291.45, 295.75, sy - 5.8, sy + 16.4, sz - 5.8, sz + 5.8),
        # Mounting flange center bridge + front/rear outer rails leaving open U-slots at holes (sy-8.5, sy+19.1)
        box_phys_mm(295.7, 298.2, sy - 5.9, sy + 16.5, sz - 5.85, sz + 5.85),
        # Front ear (-Y side of flange: sy-10.65..sy-5.9) with hole gap around sy-8.5
        box_phys_mm(295.7, 298.2, sy - 10.65, sy - 9.6, sz - 5.85, sz + 5.85),
        box_phys_mm(295.7, 298.2, sy - 7.4, sy - 5.9, sz - 5.85, sz + 5.85),
        box_phys_mm(295.7, 298.2, sy - 9.6, sy - 7.4, sz - 5.85, sz - 1.15),
        box_phys_mm(295.7, 298.2, sy - 9.6, sy - 7.4, sz + 1.15, sz + 5.85),
        # Rear ear (+Y side of flange: sy+16.5..sy+21.25) with hole gap around sy+19.1
        box_phys_mm(295.7, 298.2, sy + 16.5, sy + 18.0, sz - 5.85, sz + 5.85),
        box_phys_mm(295.7, 298.2, sy + 20.2, sy + 21.25, sz - 5.85, sz + 5.85),
        box_phys_mm(295.7, 298.2, sy + 18.0, sy + 20.2, sz - 5.85, sz - 1.15),
        box_phys_mm(295.7, 298.2, sy + 18.0, sy + 20.2, sz + 1.15, sz + 5.85),
        # Stepped circular bosses on gearbox top (X = 287.45..291.5): main Ø11.8 + secondary Ø5.6 at +5.9 mm in Y_phys (-Y_auth)
        cyl_axis_mm("x", 287.45, 291.5, sy, sz, 5.85, sections=32),
        cyl_axis_mm("x", 287.45, 291.5, sy + 5.9, sz, 2.8, sections=24),
        # Wire-exit strain relief boot at Y_phys = sy-5.9 (Y=-49.3)
        box_phys_mm(308.4, 310.8, sy - 7.4, sy - 5.8, sz - 2.6, sz + 2.6),
    ]
    sg90_body = finalize_part(trimesh.util.concatenate(body_parts), mat_blue)

    # White nylon output spline (Ø4.8 mm, X = 283.55..287.5)
    spline_core = cyl_axis_mm("x", 283.6, 287.5, sy, sz, 2.38, sections=24)
    sg90_spline = finalize_part(spline_core, mat_spline)

    # 2x M2.2 x 8 mm Phillips ear screws (head on +X flange face at X=298.2, driving -X into carriage ears)
    screw_parts: List[trimesh.Trimesh] = []
    for yh in (sy - 8.5, sy + 19.1):
        # Shaft + pan head
        screw_parts.append(cyl_axis_mm("x", 290.2, 298.2, yh, sz, 0.95, sections=16))
        screw_parts.append(cyl_axis_mm("x", 298.2, 299.5, yh, sz, 1.70, sections=20))
    sg90_screws = finalize_part(trimesh.util.concatenate(screw_parts), mat_steel)

    # Pivot-local white single-arm horn + M2 center spline screw (positioned around pivot (284.4, sy, sz))
    pivot_phys_mm = np.array([SG90_HORN_X, sy, sz], dtype=np.float64)
    # In pivot-local physical Z-up (before translating to pivot):
    # - hub: cyl along X [-1.7, +1.7], r=3.55
    # - single blade extending +Z_phys (UP): z=0..20.0, y_phys tapering ±3.4 -> ±2.0, x=[-0.82, +0.82]
    horn_hub = cyl_axis_mm("x", -1.7, 1.7, 0.0, 0.0, 3.55, sections=24)
    # Tapered blade prism (8 vertices, 12 outward-wound faces, zero scipy dependency)
    blade_pts = np.array([
        [-0.80, -3.40, 0.0],   # 0: bot -x -y
        [0.80, -3.40, 0.0],    # 1: bot +x -y
        [0.80, 3.40, 0.0],     # 2: bot +x +y
        [-0.80, 3.40, 0.0],    # 3: bot -x +y
        [-0.80, -2.05, 19.6],  # 4: top -x -y
        [0.80, -2.05, 19.6],   # 5: top +x -y
        [0.80, 2.05, 19.6],    # 6: top +x +y
        [-0.80, 2.05, 19.6],   # 7: top -x +y
    ], dtype=np.float64)
    blade_faces = np.array([
        [0, 2, 1], [0, 3, 2],  # bottom (-z)
        [4, 5, 6], [4, 6, 7],  # top (+z)
        [0, 1, 5], [0, 5, 4],  # -y side
        [2, 3, 7], [2, 7, 6],  # +y side
        [3, 0, 4], [3, 4, 7],  # -x side
        [1, 2, 6], [1, 6, 5],  # +x side
    ], dtype=np.int64)
    horn_blade = trimesh.Trimesh(vertices=blade_pts, faces=blade_faces, process=False)
    assert horn_blade.volume > 0
    horn_tip_cap = cyl_axis_mm("x", -0.80, 0.80, 0.0, 19.6, 2.05, sections=16)
    # Small horn detail holes (boss rings on outer tip? keep solid watertight mesh)
    horn_local = trimesh.util.concatenate([horn_hub, horn_blade, horn_tip_cap])
    # Convert from pivot-local physical mm -> pivot-local Y-up m
    sg90_horn = finalize_part(horn_local, mat_horn, to_yup_meters=True)

    # Center spline M2 screw (head inside horn_cam Ø5.0 access hole at x_loc=-2.8..-1.7, shaft into spline)
    spline_screw_local = trimesh.util.concatenate([
        cyl_axis_mm("x", -2.85, -1.75, 0.0, 0.0, 1.55, sections=18),
        cyl_axis_mm("x", -1.75, 2.50, 0.0, 0.0, 0.90, sections=14),
    ])
    sg90_spline_screw = finalize_part(spline_screw_local, mat_steel, to_yup_meters=True)

    # Tiny Phillips cross recess visual on spline screw head
    cross_local = trimesh.util.concatenate([
        box_phys_mm(-2.90, -2.75, -1.0, 1.0, -0.22, 0.22),
        box_phys_mm(-2.90, -2.75, -0.22, 0.22, -1.0, 1.0),
    ])
    sg90_spline_screw_slot = finalize_part(cross_local, mat_dark, to_yup_meters=True)

    return {
        "sg90_body": sg90_body,
        "sg90_spline": sg90_spline,
        "sg90_screws": sg90_screws,
        "sg90_horn": sg90_horn,
        "sg90_spline_screw": sg90_spline_screw,
        "sg90_spline_screw_slot": sg90_spline_screw_slot,
    }, pivot_phys_mm


def build_wiring_and_cables(dy_phys: float = PRESSER_TRIAL_DY_PHYS) -> Tuple[Dict[str, trimesh.Trimesh], Dict[str, List[float]]]:
    """Build 3 SG90 jumper wires + Dupont plugs + USB-UART & USB-OTG cables in Y-up meters."""
    mat_gnd = make_pbr_material("wire_brown_gnd", "#6b3f24", metallic=0.04, roughness=0.55)
    mat_5v = make_pbr_material("wire_red_5v", "#dc2626", metallic=0.04, roughness=0.55)
    mat_sig = make_pbr_material("wire_orange_gpio14", "#f97316", metallic=0.04, roughness=0.55)
    mat_dupont = make_pbr_material("wire_dupont_black", "#181c24", metallic=0.05, roughness=0.48)

    mat_uart_boot = make_pbr_material("usb_uart_teal", "#0891b2", metallic=0.08, roughness=0.38)
    mat_uart_cable = make_pbr_material("usb_uart_cable", "#0e7490", metallic=0.06, roughness=0.52)
    mat_otg_boot = make_pbr_material("usb_otg_amber", "#d97706", metallic=0.08, roughness=0.38)
    mat_otg_cable = make_pbr_material("usb_otg_cable", "#b45309", metallic=0.06, roughness=0.52)
    mat_usb_metal = make_pbr_material("usb_plug_metal", "#cbd5e1", metallic=0.85, roughness=0.25)

    # Exact physical coordinates of Freenove FNK0085 pins (verified against official FNK0085 pinout):
    # Viewing header (rear) side from user's seat, USB-C at bottom:
    #   RIGHT column (x_loc = -12.7 -> X_phys = 169.0): bottom i=0 is 5V, i=1 is GPIO14
    #   LEFT column  (x_loc = +12.7 -> X_phys = 143.6): bottom i=0 is GND
    pin_5v_tip = map_board_local_to_phys(-12.7, 1.27 + 0 * 2.54, 9.72)
    pin_gpio14_tip = map_board_local_to_phys(-12.7, 1.27 + 1 * 2.54, 9.72)
    pin_gnd_tip = map_board_local_to_phys(12.7, 1.27 + 0 * 2.54, 9.72)

    pin_5v_back = map_board_local_to_phys(-12.7, 1.27 + 0 * 2.54, 15.8)
    pin_gpio14_back = map_board_local_to_phys(-12.7, 1.27 + 1 * 2.54, 15.8)
    pin_gnd_back = map_board_local_to_phys(12.7, 1.27 + 0 * 2.54, 15.8)

    # Dupont housings (black 2.54 mm pitch, z_board = 4.3..16.1 around the pins)
    # Transform from board-local physical coords into world physical coords
    t_board_phys = freenove_board_to_phys_matrix()
    # Note: in board-local physical coords (after PFA), x = x_b, y = -y_b, z = z_b.
    dupont_2pin_local = box_phys_mm(
        -12.7 - 1.24, -12.7 + 1.24,
        -(1.27 + 2.54 + 1.24), -(1.27 - 1.24),
        4.3, 16.1,
    )
    dupont_1pin_local = box_phys_mm(
        12.7 - 1.24, 12.7 + 1.24,
        -(1.27 + 1.24), -(1.27 - 1.24),
        4.3, 16.1,
    )
    dupont_plugs = trimesh.util.concatenate([dupont_2pin_local, dupont_1pin_local])
    dupont_plugs.apply_transform(t_board_phys)

    # SG90 wire exit point (after Y+3 shift)
    sy = -39.8 + dy_phys  # -43.4 mm
    # Route wires cleanly: SG90 wire exit -> under carriage tie tab (X=313, Y=-66..-71, Z=37.2) ->
    # outboard right of stand (X=352, Z=2.2) -> around front-right corner -> behind cam_base ->
    # through right-side holder strap (X=179.5, Y=-347.2, Z=74.9) -> split into exact Dupont sockets
    def servo_wire_mesh(dz_exit: float, dx_deck: float, end_back: np.ndarray, mode: str) -> trimesh.Trimesh:
        p_start = [309.6, sy - 6.6, 32.5 + dz_exit]
        pts: List[List[float]] = [
            p_start,
            [310.2, sy - 11.5, 32.6 + dz_exit],
            [313.0 + dx_deck * 0.4, sy - 20.5, 36.9 + dz_exit * 0.3],
            [313.0 + dx_deck * 0.4, sy - 29.0, 36.9 + dz_exit * 0.3],
            [324.0 + dx_deck, sy - 35.0, 32.5],
            [348.0 + dx_deck, sy - 18.0, 14.0],
            [352.0 + dx_deck, -45.0, 2.2],
            [352.0 + dx_deck, -145.0, 2.2],
            [340.0 + dx_deck, -255.0, 2.2],
            [260.0 + dx_deck, -328.0, 4.0],
            [194.0 + dx_deck, -347.2, 24.0],
            [185.2, -349.5, 74.9 + dz_exit * 0.8],
        ]
        if mode == "5v":
            pts += [
                [179.5, -361.5, 65.5],
                (pin_5v_back + np.array([0.0, -5.0, -0.5])).tolist(),
                pin_5v_back.tolist(),
            ]
        elif mode == "sig":
            pts += [
                [179.5, -361.5, 68.5],
                (pin_gpio14_back + np.array([0.0, -5.0, 0.2])).tolist(),
                pin_gpio14_back.tolist(),
            ]
        else:  # gnd crosses behind holder well clear of pins & keeper to left column (X=143.6)
            pts += [
                [181.0, -365.5, 60.0],
                [164.0, -368.0, 52.5],
                [143.6, -366.0, 54.0],
                (pin_gnd_back + np.array([0.0, -4.5, -0.4])).tolist(),
                pin_gnd_back.tolist(),
            ]
        smooth = catmull_rom_spline(pts, samples_per_seg=3)
        return sweep_tube(smooth, radius=0.52, sections=8)

    wire_gnd = servo_wire_mesh(-1.25, -1.25, pin_gnd_back, "gnd")
    wire_5v = servo_wire_mesh(0.0, 0.0, pin_5v_back, "5v")
    wire_sig = servo_wire_mesh(1.25, 1.25, pin_gpio14_back, "sig")

    # USB-C plugs and cables:
    #   usb_R (x_b = +5.4 -> X_phys = 150.9) = USB-UART (teal/cyan) -> left keyhole (147.3, -290, 10) -> host left
    #   usb_L (x_b = -5.2 -> X_phys = 161.5) = USB-OTG  (amber/orange) -> right keyhole (165.3, -290, 10) -> MBP right TB4
    def make_usbc_plug_local(x_b: float, boot_mat: PBRMaterial) -> trimesh.Trimesh:
        # In board-local phys coords: y_phys = -y_b (so y_b=-0.45 is y_phys=+0.45, sticking out to y_phys=+15)
        # Wait: let's place metal sleeve inside receptacle (y_b=-0.45..+2.5) and boot outside (y_b=-14.5..-0.45)
        metal = box_phys_mm(x_b - 4.05, x_b + 4.05, -2.5, 0.45, -2.75, -0.45)
        boot = box_phys_mm(x_b - 5.6, x_b + 5.6, 0.45, 13.5, -4.45, 1.25)
        relief = cyl_axis_mm("y", 13.5, 18.5, x_b, -1.6, 2.2, sections=16)
        metal.apply_transform(t_board_phys)
        boot_all = trimesh.util.concatenate([boot, relief])
        boot_all.apply_transform(t_board_phys)
        return finalize_part(metal, mat_usb_metal), finalize_part(boot_all, boot_mat)

    uart_metal, uart_boot = make_usbc_plug_local(5.4, mat_uart_boot)
    otg_metal, otg_boot = make_usbc_plug_local(-5.2, mat_otg_boot)

    uart_boot_tip = map_board_local_to_phys(5.4, -18.5, -1.6)
    otg_boot_tip = map_board_local_to_phys(-5.2, -18.5, -1.6)

    uart_pts = [
        uart_boot_tip.tolist(),
        [150.2, -339.0, 29.0],
        [148.5, -320.0, 14.2],
        [147.3, -301.0, 12.1],
        [147.3, -290.0, 12.0],
        [145.5, -270.0, 3.5],
        [112.0, -264.0, 2.0],
        [52.0, -284.0, 2.0],
        [-25.0, -315.0, 2.0],
    ]
    uart_cable_mesh = sweep_tube(catmull_rom_spline(uart_pts, samples_per_seg=4), radius=1.48, sections=8)

    # Distal TB4 USB-C plug into MacBook right-side TB4 port (X=312.6, Y_phys=-45.9, Z_phys=9.3)
    # Slim 9.6 x 5.0 mm Apple-style USB-C overmold (Y_phys=-50.7..-41.1) clears stand front_post (Y_phys=-51.0)
    tb4_metal = box_phys_mm(311.8, 315.0, -45.9 - 4.05, -45.9 + 4.05, 9.3 - 1.2, 9.3 + 1.2)
    tb4_boot = trimesh.util.concatenate([
        box_phys_mm(312.8, 326.5, -45.9 - 4.8, -45.9 + 4.8, 9.3 - 2.5, 9.3 + 2.5),
        cyl_axis_mm("x", 326.5, 331.5, -45.9, 9.3, 2.1, sections=14),
    ])
    otg_pts = [
        otg_boot_tip.tolist(),
        [162.4, -339.0, 29.0],
        [164.0, -320.0, 14.2],
        [165.3, -301.0, 12.1],
        [165.3, -290.0, 12.0],
        [168.5, -270.0, 3.5],
        [235.0, -252.0, 2.0],
        [324.0, -230.0, 2.0],
        [336.5, -135.0, 2.0],
        [336.5, -72.0, 3.2],
        [335.5, -52.0, 7.2],
        [331.5, -45.9, 9.3],
    ]
    otg_cable_mesh = sweep_tube(catmull_rom_spline(otg_pts, samples_per_seg=4), radius=1.48, sections=8)

    meshes = {
        "wire_servo_gnd": finalize_part(wire_gnd, mat_gnd),
        "wire_servo_5v": finalize_part(wire_5v, mat_5v),
        "wire_servo_sig": finalize_part(wire_sig, mat_sig),
        "wire_dupont_plug": finalize_part(dupont_plugs, mat_dupont),
        "cable_usb_uart": finalize_part(uart_cable_mesh, mat_uart_cable),
        "cable_usb_uart_plug_boot": uart_boot,
        "cable_usb_uart_plug_metal": uart_metal,
        "cable_usb_otg": finalize_part(otg_cable_mesh, mat_otg_cable),
        "cable_usb_otg_plug_boot": otg_boot,
        "cable_usb_otg_plug_metal": otg_metal,
        "cable_usb_otg_host_boot": finalize_part(tb4_boot, mat_otg_boot),
        "cable_usb_otg_host_metal": finalize_part(tb4_metal, mat_usb_metal),
    }

    pin_info = {
        "pin_5v_tip_phys": pin_5v_tip.tolist(),
        "pin_gnd_tip_phys": pin_gnd_tip.tolist(),
        "pin_gpio14_tip_phys": pin_gpio14_tip.tolist(),
        "usb_uart_port_phys": map_board_local_to_phys(5.4, -0.45, -1.6).tolist(),
        "usb_otg_port_phys": map_board_local_to_phys(-5.2, -0.45, -1.6).tolist(),
        "camera_lens_phys": map_board_local_to_phys(0.0, 36.6, -8.3).tolist(),
        "camera_base_phys": map_board_local_to_phys(0.0, 36.6, -3.5).tolist(),
    }
    return meshes, pin_info


# ---------------------------------------------------------------------------
# Freenove 29-Group Loader + Printed STLs Loader
# ---------------------------------------------------------------------------

FREENOVE_MAT_OVERRIDES: Dict[str, Tuple[float, float]] = {
    "pcb": (0.08, 0.55),
    "headers": (0.04, 0.50),
    "pins": (0.85, 0.25),
    "solder": (0.82, 0.28),
    "module": (0.08, 0.45),
    "shield": (0.86, 0.26),
    "antenna": (0.75, 0.35),
    "castellations": (0.82, 0.28),
    "usb_L": (0.88, 0.24),
    "usb_R": (0.88, 0.24),
    "usb_feet": (0.84, 0.28),
    "usb_contacts": (0.86, 0.26),
    "usb_tongues": (0.04, 0.48),
    "button_frames": (0.85, 0.28),
    "buttons": (0.05, 0.45),
    "led_bodies": (0.04, 0.42),
    "led_windows": (0.10, 0.20),
    "csi": (0.05, 0.45),
    "latch": (0.05, 0.40),
    "csi_contacts": (0.84, 0.26),
    "camera": (0.06, 0.42),
    "lens": (0.18, 0.30),
    "glass": (0.20, 0.08),
    "ribbon": (0.25, 0.42),
    "flex_traces": (0.75, 0.30),
    "sd": (0.86, 0.26),
    "sd_contacts": (0.86, 0.26),
    "rear_ics": (0.08, 0.35),
    "passives": (0.40, 0.42),
}


def resolve_sources(src_dir: Path) -> Tuple[Dict[str, Path], Path]:
    """Locate the 8 clean print-pose STLs and clean 1:1 Freenove GLB under --src."""
    stls: Dict[str, Path] = {}
    # Layout 1: repo-local hardware/v4.1b/{stls,reference/board_assembled.glb}
    if (src_dir / "stls").is_dir():
        for name in PRINT_TO_PHYS_MM:
            p = src_dir / "stls" / f"{name}.stl"
            if not p.is_file():
                raise FileNotFoundError(f"Missing STL: {p}")
            stls[name] = p
        for cand in [
            src_dir / "reference" / "board_assembled.glb",
            src_dir / "board_assembled.glb",
            src_dir / "models" / "board_assembled.glb",
        ]:
            if cand.is_file():
                return stls, cand
        raise FileNotFoundError(f"Missing clean board_assembled.glb under {src_dir}")

    # Layout 2: upstream v4.1/{presser/print,camera,board_1to1/relief,board_1to1/board_assembled.glb}
    for name in ("stand", "slider", "carriage", "horn_cam", "leaf_shoe"):
        stls[name] = src_dir / "presser" / "print" / f"{name}.stl"
    stls["cam_base"] = src_dir / "camera" / "cam_base_print.stl"
    stls["freenove_holder_v4b"] = src_dir / "board_1to1" / "relief" / "freenove_holder_v4b_print.stl"
    stls["usb_keeper_v4b"] = src_dir / "board_1to1" / "relief" / "usb_keeper_v4b_print.stl"
    board_glb = src_dir / "board_1to1" / "board_assembled.glb"
    for p in list(stls.values()) + [board_glb]:
        if not p.is_file():
            raise FileNotFoundError(f"Missing source asset: {p}")
    return stls, board_glb


def load_freenove_meshes(board_glb_path: Path) -> Dict[str, trimesh.Trimesh]:
    """Load the 29-group 1:1 photo-reconstructed Freenove GLB and orient to Y-up meters."""
    raw_scene = trimesh.load(board_glb_path, process=False)
    out: Dict[str, trimesh.Trimesh] = {}
    for node_name in raw_scene.graph.nodes_geometry:
        tf, geom_name = raw_scene.graph[node_name]
        geom = raw_scene.geometry[geom_name].copy()
        geom.apply_transform(tf)
        geom.apply_transform(T_YUP_FROM_PHYS_MM)
        # Extract uniform group RGB from COLOR_0 / face_colors before stripping vertex colors
        hex_col = "#808080"
        if hasattr(geom.visual, "vertex_colors") and len(geom.visual.vertex_colors) > 0:
            rgba = np.asarray(geom.visual.vertex_colors[0], dtype=np.uint8)
            hex_col = f"#{int(rgba[0]):02x}{int(rgba[1]):02x}{int(rgba[2]):02x}"
        elif hasattr(geom.visual, "face_colors") and len(geom.visual.face_colors) > 0:
            rgba = np.asarray(geom.visual.face_colors[0], dtype=np.uint8)
            hex_col = f"#{int(rgba[0]):02x}{int(rgba[1]):02x}{int(rgba[2]):02x}"
        metallic, roughness = FREENOVE_MAT_OVERRIDES.get(geom_name, (0.1, 0.5))
        mat = make_pbr_material(f"freenove_{geom_name}", hex_col, metallic=metallic, roughness=roughness)
        geom.merge_vertices(digits_vertex=5)
        if geom_name in ("solder", "pins", "usb_contacts", "castellations", "csi_contacts"):
            crease = 179.0
        elif geom_name in ("lens", "glass"):
            crease = 60.0
        else:
            crease = 36.0
        out[f"freenove_{geom_name}"] = finalize_part(geom, mat, to_yup_meters=False, crease_deg=crease)
    return out


def compact_glb_indices(glb_bytes: bytes) -> bytes:
    """Losslessly convert uint32 index accessors (componentType 5125) to uint16 (5123)
    when all vertex indices fit < 65535, shrinking GLB binary payload cleanly."""
    magic, version, total_len = struct.unpack_from("<3I", glb_bytes, 0)
    assert magic == 0x46546C67 and version == 2
    jlen, jtype = struct.unpack_from("<2I", glb_bytes, 12)
    assert jtype == 0x4E4F534A
    gltf = json.loads(glb_bytes[20 : 20 + jlen])
    blen, btype = struct.unpack_from("<2I", glb_bytes, 20 + jlen)
    assert btype == 0x004E4942
    bin_data = glb_bytes[28 + jlen : 28 + jlen + blen]

    idx_acc_ids = {
        prim["indices"]
        for mesh in gltf.get("meshes", [])
        for prim in mesh.get("primitives", [])
        if "indices" in prim
    }
    views = gltf.get("bufferViews", [])
    accs = gltf.get("accessors", [])

    # Rebuild binary buffer tightly with 4-byte alignment per bufferView
    new_bin = bytearray()
    bv_chunks: Dict[int, bytes] = {}
    for bvi, bv in enumerate(views):
        off = bv.get("byteOffset", 0)
        length = bv["byteLength"]
        bv_chunks[bvi] = bin_data[off : off + length]

    for ai in idx_acc_ids:
        acc = accs[ai]
        if acc.get("componentType") != 5125:
            continue
        bvi = acc["bufferView"]
        arr = np.frombuffer(bv_chunks[bvi], dtype="<u4")
        if len(arr) > 0 and int(arr.max()) < 65535 and acc.get("byteOffset", 0) == 0:
            bv_chunks[bvi] = arr.astype("<u2").tobytes()
            acc["componentType"] = 5123
            views[bvi]["byteLength"] = len(bv_chunks[bvi])

    for bvi, bv in enumerate(views):
        while len(new_bin) % 4 != 0:
            new_bin.append(0)
        bv["byteOffset"] = len(new_bin)
        new_bin.extend(bv_chunks[bvi])
    while len(new_bin) % 4 != 0:
        new_bin.append(0)

    gltf["buffers"][0]["byteLength"] = len(new_bin)
    new_json = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(new_json) % 4 != 0:
        new_json += b" "

    new_total = 12 + 8 + len(new_json) + 8 + len(new_bin)
    return (
        struct.pack("<3I", magic, version, new_total)
        + struct.pack("<2I", len(new_json), 0x4E4F534A)
        + new_json
        + struct.pack("<2I", len(new_bin), 0x004E4942)
        + bytes(new_bin)
    )


# ---------------------------------------------------------------------------
# Scene Assembly, Numerical Verification & Export
# ---------------------------------------------------------------------------

def world_bounds_mm(scene: trimesh.Scene, prefix: Optional[str] = None, exact_names: Optional[Sequence[str]] = None) -> np.ndarray:
    mins, maxs = [], []
    for node in scene.graph.nodes_geometry:
        if prefix and not node.startswith(prefix):
            continue
        if exact_names and node not in exact_names:
            continue
        tf, gname = scene.graph[node]
        v = trimesh.transform_points(scene.geometry[gname].vertices, tf) * 1000.0
        mins.append(v.min(axis=0))
        maxs.append(v.max(axis=0))
    return np.array([np.min(mins, axis=0), np.max(maxs, axis=0)])


def verify_scene(scene: trimesh.Scene, mbp_meta: Dict[str, np.ndarray], pin_info: Dict[str, List[float]], pivot_phys_mm: np.ndarray) -> Dict[str, List[List[float]]]:
    """Run strict numerical geometry & coordinate alignment assertions."""
    groups_mm = {
        "mbp": world_bounds_mm(scene, prefix="mbp_"),
        "presser": world_bounds_mm(scene, prefix="printed_presser_"),
        "camera_mount": world_bounds_mm(scene, prefix="printed_camera_"),
        "freenove_board": world_bounds_mm(scene, prefix="freenove_"),
        "sg90_servo": world_bounds_mm(scene, prefix="sg90_"),
        "wires": world_bounds_mm(scene, prefix="wire_"),
        "usb_cables": world_bounds_mm(scene, prefix="cable_usb_"),
    }

    print("\n=== Verified World Bounding Boxes (mm, Three.js Y-up: +X right, +Y up, +Z toward user) ===")
    for k, b in groups_mm.items():
        print(f"  {k:16s} min={np.round(b[0], 3).tolist()}  max={np.round(b[1], 3).tolist()}")

    # 1. MBP sits flat on Y=0
    mbp_b = groups_mm["mbp"]
    assert abs(mbp_b[0, 1]) < 1e-4, f"MBP feet bottom Y={mbp_b[0,1]} != 0"

    # 2. Freenove board sits INSIDE freenove_holder_v4b
    holder_b = world_bounds_mm(scene, exact_names=["printed_camera_freenove_holder_v4b"])
    pcb_b = world_bounds_mm(scene, exact_names=["freenove_pcb"])
    assert pcb_b[0, 0] > holder_b[0, 0] and pcb_b[1, 0] < holder_b[1, 0], "PCB outside holder X span"
    assert pcb_b[0, 1] > holder_b[0, 1] and pcb_b[1, 1] < holder_b[1, 1], "PCB outside holder Y (height) span"
    assert pcb_b[0, 2] >= holder_b[0, 2] - 0.5 and pcb_b[1, 2] <= holder_b[1, 2] + 0.5, "PCB outside holder Z span"

    # 3. Camera lens faces MacBook screen (-Z direction)
    lens_yup = np.array(phys_mm_to_yup_m(pin_info["camera_lens_phys"])) * 1000.0
    base_yup = np.array(phys_mm_to_yup_m(pin_info["camera_base_phys"])) * 1000.0
    lens_dir = lens_yup - base_yup
    lens_dir /= np.linalg.norm(lens_dir)
    scr_yup = np.array(phys_mm_to_yup_m(mbp_meta["screen_center_phys"])) * 1000.0
    to_scr = scr_yup - lens_yup
    to_scr /= np.linalg.norm(to_scr)
    aim_cos = float(np.dot(lens_dir, to_scr))
    print(f"  Camera lens dir={np.round(lens_dir, 4).tolist()}, to_screen={np.round(to_scr, 4).tolist()}, cos={aim_cos:.4f}")
    assert lens_dir[2] < -0.9 and aim_cos > 0.90, f"Camera lens not facing screen: cos={aim_cos}"

    # 4. SG90 body sits INSIDE carriage cavity
    car_b = world_bounds_mm(scene, exact_names=["printed_presser_carriage"])
    sg_b = world_bounds_mm(scene, exact_names=["sg90_body"])
    assert sg_b[0, 0] >= car_b[0, 0] and sg_b[1, 0] <= car_b[1, 0], f"SG90 outside carriage X: {sg_b[:,0]} vs {car_b[:,0]}"
    assert sg_b[0, 1] >= car_b[0, 1] and sg_b[1, 1] <= car_b[1, 1], f"SG90 outside carriage Y: {sg_b[:,1]} vs {car_b[:,1]}"
    assert sg_b[0, 2] >= car_b[0, 2] and sg_b[1, 2] <= car_b[1, 2], f"SG90 outside carriage Z: {sg_b[:,2]} vs {car_b[:,2]}"

    # 5. Horn aligns with horn_cam above Touch ID
    hc_b = world_bounds_mm(scene, exact_names=["printed_presser_horn_cam"])
    sh_b = world_bounds_mm(scene, exact_names=["sg90_horn"])
    tid_b = world_bounds_mm(scene, exact_names=["mbp_touch_id"])
    leaf_b = world_bounds_mm(scene, exact_names=["printed_presser_leaf_shoe"])
    assert sh_b[0, 0] >= hc_b[0, 0] - 0.1 and sh_b[1, 0] <= hc_b[1, 0] + 0.1, "SG90 horn outside horn_cam X"
    assert abs(0.5 * (hc_b[0, 0] + hc_b[1, 0]) - 0.5 * (tid_b[0, 0] + tid_b[1, 0])) < 1.5, "horn_cam not centered over Touch ID X"
    assert leaf_b[0, 1] > tid_b[1, 1] + 5.0, "leaf_shoe should rest clear above Touch ID"

    # 6. Servo wires terminate directly inside Dupont plugs at FNK0085 5V, GND, GPIO14 pins
    for wire_name, pin_key in [
        ("wire_servo_5v", "pin_5v_tip_phys"),
        ("wire_servo_gnd", "pin_gnd_tip_phys"),
        ("wire_servo_sig", "pin_gpio14_tip_phys"),
    ]:
        wb = world_bounds_mm(scene, exact_names=[wire_name])
        pin_yup = np.array(phys_mm_to_yup_m(pin_info[pin_key])) * 1000.0
        assert wb[0, 0] - 8.0 <= pin_yup[0] <= wb[1, 0] + 8.0, f"{wire_name} X far from pin"
        assert wb[0, 2] - 12.0 <= pin_yup[2] <= wb[1, 2] + 12.0, f"{wire_name} Z far from pin"

    # Check exact Dupont plug overlap with pins (within 1 mm of each pin tip)
    dp_b = world_bounds_mm(scene, exact_names=["wire_dupont_plug"])
    for pin_key in ("pin_5v_tip_phys", "pin_gnd_tip_phys", "pin_gpio14_tip_phys"):
        pin_yup = np.array(phys_mm_to_yup_m(pin_info[pin_key])) * 1000.0
        for ax in range(3):
            assert dp_b[0, ax] - 0.5 <= pin_yup[ax] <= dp_b[1, ax] + 0.5, f"Dupont plug misses {pin_key} axis {ax}"

    # Verify pivot alignment
    piv_yup = np.array(phys_mm_to_yup_m(pivot_phys_mm)) * 1000.0
    assert abs(piv_yup[0] - 284.4) < 1e-4 and abs(piv_yup[1] - 32.5) < 1e-4 and abs(piv_yup[2] - 43.4) < 1e-4

    return {k: np.round(v, 3).tolist() for k, v in groups_mm.items()}


def build_scene(src_dir: Path) -> Tuple[trimesh.Scene, Dict[str, object]]:
    stls, board_glb_path = resolve_sources(src_dir)

    scene = trimesh.Scene()

    # 1. MacBook Pro 14" reference meshes
    mbp_meshes, mbp_meta = build_mbp_meshes()
    for name, mesh in mbp_meshes.items():
        scene.add_geometry(mesh, geom_name=name, node_name=name)

    # 2. Printed Presser + Camera Mount parts
    mat_pla_dark = make_pbr_material("pla_matte_charcoal", "#2b303a", metallic=0.04, roughness=0.60)
    mat_pla_mid = make_pbr_material("pla_matte_slate", "#353c48", metallic=0.04, roughness=0.58)
    mat_pla_accent = make_pbr_material("pla_matte_graphite", "#3d4654", metallic=0.04, roughness=0.56)
    mat_petg_leaf = make_pbr_material("petg_spring_teal", "#1e6b66", metallic=0.05, roughness=0.36)

    presser_mats = {
        "stand": mat_pla_dark,
        "slider": mat_pla_mid,
        "carriage": mat_pla_dark,
        "horn_cam": mat_pla_accent,
        "leaf_shoe": mat_petg_leaf,
    }
    camera_mats = {
        "cam_base": mat_pla_dark,
        "freenove_holder_v4b": mat_pla_mid,
        "usb_keeper_v4b": mat_pla_accent,
    }

    sg90_meshes, pivot_phys_mm = build_sg90_meshes()
    pivot_yup_m = phys_mm_to_yup_m(pivot_phys_mm)

    # Create explicit pivot node sg90_horn_pivot at exact spline center
    scene.graph.update(
        frame_to="sg90_horn_pivot",
        frame_from=scene.graph.base_frame,
        matrix=mat_translate(*pivot_yup_m),
    )

    for name, mat in presser_mats.items():
        raw = trimesh.load_mesh(stls[name], process=True)
        t_p2p = np.asarray(PRINT_TO_PHYS_MM[name], dtype=np.float64)
        node_name = f"printed_presser_{name}"
        if name == "horn_cam":
            # Place horn_cam in sg90_horn_pivot local frame
            m = finalize_part(raw, mat, transform_phys_mm=t_p2p, to_yup_meters=True, crease_deg=35.0)
            m.apply_translation([-v for v in pivot_yup_m])
            scene.add_geometry(m, geom_name=node_name, node_name=node_name, parent_node_name="sg90_horn_pivot")
        else:
            m = finalize_part(raw, mat, transform_phys_mm=t_p2p, to_yup_meters=True, crease_deg=35.0)
            scene.add_geometry(m, geom_name=node_name, node_name=node_name)

    for name, mat in camera_mats.items():
        raw = trimesh.load_mesh(stls[name], process=True)
        t_p2p = np.asarray(PRINT_TO_PHYS_MM[name], dtype=np.float64)
        node_name = f"printed_camera_{name}"
        m = finalize_part(raw, mat, transform_phys_mm=t_p2p, to_yup_meters=True, crease_deg=35.0)
        scene.add_geometry(m, geom_name=node_name, node_name=node_name)

    # 3. Freenove 29-component 1:1 photo-reconstructed board
    for name, mesh in load_freenove_meshes(board_glb_path).items():
        scene.add_geometry(mesh, geom_name=name, node_name=name)

    # 4. SG90 micro servo (body/spline/screws in world, horn + spline screw under sg90_horn_pivot)
    for name, mesh in sg90_meshes.items():
        if name in ("sg90_horn", "sg90_spline_screw", "sg90_spline_screw_slot"):
            scene.add_geometry(mesh, geom_name=name, node_name=name, parent_node_name="sg90_horn_pivot")
        else:
            scene.add_geometry(mesh, geom_name=name, node_name=name)

    # 5. Wires, Dupont plug, and USB-C cables
    wire_meshes, pin_info = build_wiring_and_cables()
    for name, mesh in wire_meshes.items():
        scene.add_geometry(mesh, geom_name=name, node_name=name)

    # 6. Verify alignments and collect metadata
    bounds_mm = verify_scene(scene, mbp_meta, pin_info, pivot_phys_mm)

    leaf_b = world_bounds_mm(scene, exact_names=["printed_presser_leaf_shoe"])
    leaf_pad_yup = [
        round(0.28414, 6),
        round(float(leaf_b[0, 1]) * 0.001, 6),
        round(0.02338, 6),
    ]
    sg90_ctr_yup = phys_mm_to_yup_m([302.75, -39.8 + PRESSER_TRIAL_DY_PHYS, 32.5])

    rig_meta: Dict[str, object] = {
        "version": "v4.1b",
        "units": "meters",
        "upAxis": "Y",
        "presserTrialOffsetMm": {
            "x": 0.0,
            "yTicks": 3,
            "dyTowardUserMm": abs(PRESSER_TRIAL_DY_PHYS),
        },
        "boundsMm": bounds_mm,
        "pinout": {
            "board": "Freenove ESP32-S3-WROOM CAM (FNK0085)",
            "orientation": "Header/pin side facing user, USB-C ports at bottom (mirrored from front pinout drawing)",
            "5V": {
                "column": "Right header column (pins toward user)",
                "pinIndexFromBottom": 0,
                "wireColor": "Red",
                "posM": phys_mm_to_yup_m(pin_info["pin_5v_tip_phys"]),
            },
            "GPIO14": {
                "column": "Right header column (pins toward user)",
                "pinIndexFromBottom": 1,
                "wireColor": "Orange",
                "posM": phys_mm_to_yup_m(pin_info["pin_gpio14_tip_phys"]),
            },
            "GND": {
                "column": "Left header column (pins toward user)",
                "pinIndexFromBottom": 0,
                "wireColor": "Brown",
                "posM": phys_mm_to_yup_m(pin_info["pin_gnd_tip_phys"]),
            },
            "USB_UART": {
                "mesh": "freenove_usb_R",
                "sideFromUser": "Left USB-C port",
                "role": "Controller Host / 5V Power",
                "color": "Teal / Cyan",
                "posM": phys_mm_to_yup_m(pin_info["usb_uart_port_phys"]),
            },
            "USB_OTG": {
                "mesh": "freenove_usb_L",
                "sideFromUser": "Right USB-C port",
                "role": "Target Laptop USB HID Keyboard + Mouse -> MacBook TB4",
                "color": "Amber / Orange",
                "posM": phys_mm_to_yup_m(pin_info["usb_otg_port_phys"]),
            },
        },
        "hotspots": {
            "freenove_5v": {
                "pos": phys_mm_to_yup_m(pin_info["pin_5v_tip_phys"]),
                "label": "5V Pin (Red Servo Power)",
                "detail": "Bottom pin, right header row (pins toward user)",
            },
            "freenove_gnd": {
                "pos": phys_mm_to_yup_m(pin_info["pin_gnd_tip_phys"]),
                "label": "GND Pin (Brown Ground)",
                "detail": "Bottom pin, left header row (pins toward user)",
            },
            "freenove_gpio14": {
                "pos": phys_mm_to_yup_m(pin_info["pin_gpio14_tip_phys"]),
                "label": "GPIO 14 (Orange PWM Signal)",
                "detail": "2nd pin from bottom, right header row (above 5V)",
            },
            "freenove_usb_uart": {
                "pos": phys_mm_to_yup_m(pin_info["usb_uart_port_phys"]),
                "label": "USB-UART Port (Teal)",
                "detail": "Left USB-C port — Controller Host / 5V Power",
            },
            "freenove_usb_otg": {
                "pos": phys_mm_to_yup_m(pin_info["usb_otg_port_phys"]),
                "label": "USB-OTG Port (Amber)",
                "detail": "Right USB-C port — Target Mac USB HID Keyboard + Mouse",
            },
            "freenove_camera": {
                "pos": phys_mm_to_yup_m(pin_info["camera_lens_phys"]),
                "target": phys_mm_to_yup_m(mbp_meta["screen_center_phys"]),
                "fovDeg": [53.0, 41.0],
                "label": "OV2640 / GC0308 Camera Lens",
                "detail": "5° upward tilt framing full 14\" display & Startup Options",
            },
            "sg90_servo": {
                "pos": sg90_ctr_yup,
                "label": "SG90 9g Micro Servo",
                "detail": "Mounted inside carriage cavity with M2.2 flange screws",
            },
            "sg90_horn_pivot": {
                "pos": pivot_yup_m,
                "axis": [1.0, 0.0, 0.0],
                "restDeg": 90.0,
                "pressDeg": 8.0,
                "stopDeg": 5.0,
                "rotationExpr": "rotation.x = THREE.MathUtils.degToRad(angleDeg - 90)",
                "label": "SG90 Spline Pivot",
                "detail": "Animates white horn + cam wheel around X axis",
            },
            "touch_id": {
                "pos": phys_mm_to_yup_m([TOUCHID_CX, -TOUCHID_CY_AUTH, TOUCHID_Z[1]]),
                "label": "Touch ID / Power Key",
                "detail": "16×16 mm target keycap (10-12 s single press for 1TR)",
            },
            "leaf_shoe": {
                "pos": leaf_pad_yup,
                "label": "PETG Spring Arm Pad",
                "detail": "Compliant rocker arm with ~3 N force cap and 4.1 mm hard stop",
            },
        },
        "cameraPresets": {
            "overview": {"pos": [0.46, 0.34, 0.56], "target": [0.16, 0.07, 0.14]},
            "presser": {"pos": [0.39, 0.12, 0.15], "target": [0.295, 0.028, 0.025]},
            "camera_board": {"pos": [0.24, 0.14, 0.45], "target": [0.156, 0.084, 0.348]},
            "wiring": {"pos": [0.22, 0.09, 0.44], "target": [0.156, 0.062, 0.355]},
            "usb_ports": {"pos": [0.18, 0.08, 0.43], "target": [0.156, 0.056, 0.342]},
            "touch_id": {"pos": [0.33, 0.09, 0.09], "target": [0.284, 0.018, 0.023]},
        },
        "nodes": sorted(scene.graph.nodes_geometry),
    }

    return scene, rig_meta


def main() -> int:
    here = Path(__file__).resolve().parent
    def opt_path(val: str) -> Optional[Path]:
        return Path(val) if val and val.lower() != "none" else None

    parser = argparse.ArgumentParser(description="Build redistributable V4.1b 3D scene GLB and JS metadata.")
    parser.add_argument("--src", type=Path, default=here / "v4.1b", help="Source directory (v4.1b or v4.1)")
    parser.add_argument("--out-glb", type=Path, default=here / "v4.1b" / "models" / "rig_scene.glb")
    parser.add_argument("--copy-glb", type=opt_path, default=here.parent / "docs" / "assets" / "rig_scene.glb")
    parser.add_argument("--out-js", type=opt_path, default=here.parent / "docs" / "assets" / "scene-data.js")
    args = parser.parse_args()

    scene, rig_meta = build_scene(args.src.resolve())

    args.out_glb.parent.mkdir(parents=True, exist_ok=True)
    glb_bytes = compact_glb_indices(scene.export(file_type="glb", include_normals=True))
    args.out_glb.write_bytes(glb_bytes)

    if args.copy_glb:
        args.copy_glb.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(args.out_glb, args.copy_glb)

    if args.out_js:
        args.out_js.parent.mkdir(parents=True, exist_ok=True)
        b64 = base64.b64encode(glb_bytes).decode("ascii")
        meta_json = json.dumps(rig_meta, separators=(",", ":"))
        js = (
            "// Auto-generated by hardware/build_scene_glb.py — do not edit by hand.\n"
            f'window.RIG_SCENE_GLB_B64 = "{b64}";\n'
            f"window.RIG_META = {meta_json};\n"
        )
        args.out_js.write_text(js, encoding="utf-8")

    print(
        f"\nExported GLB: {len(glb_bytes):,} bytes ({len(glb_bytes)/1024:.1f} KB), "
        f"{len(rig_meta['nodes'])} mesh nodes"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
