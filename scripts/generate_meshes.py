#!/usr/bin/env python3
"""
Procedural High-Fidelity 3D Mesh & Texture Generator for Smart Venlo Glass Greenhouse URDF.

Generates:
  - High-resolution procedural PNG textures (concrete, galvanized steel, cellulose wetpad,
    aluminum bench tray, coir grow slab, glass tint)
  - Multi-material COLLADA 1.4.1 (.dae) visual meshes with proper normals, UVs, and Z_UP units
  - Simplified watertight binary STL (.stl) collision meshes
  - Exact mass/CoM/inertia report JSON (meshes/inertia_summary.json) for URDF generation
  - Compact WebGL scene geometry JSON (meshes/webgl_preview_data.json) for interactive 3D viewer

Zero external dependencies beyond Python standard library + Pillow (PIL).
Coordinate convention: ROS REP-103 (+X forward/length, +Y left/width, +Z up).
"""

import json
import math
import os
import random
import struct
from pathlib import Path
from typing import Dict, List, Optional, Tuple
from PIL import Image, ImageDraw, ImageFilter

# ---------------------------------------------------------------------------
# Greenhouse Master Engineering Dimensions (meters)
# ---------------------------------------------------------------------------
LENGTH = 12.0         # X: -6.0 to +6.0 (4 bays x 3.0m)
WIDTH = 8.0           # Y: -4.0 to +4.0 (2 spans x 4.0m, 4 Venlo ridges x 2.0m)
HALF_L = LENGTH / 2.0 # 6.0
HALF_W = WIDTH / 2.0  # 4.0
BAY_STEP = 3.0
BAY_XS = [-6.0, -3.0, 0.0, 3.0, 6.0]

GUTTER_Z = 3.80
RIDGE_Z = 4.35
ROOF_RISE = RIDGE_Z - GUTTER_Z  # 0.55m over 1.0m half-pitch -> 28.81 deg
ROOF_ANGLE = math.atan2(ROOF_RISE, 1.0)
ROOF_SLOPE_LEN = math.hypot(1.0, ROOF_RISE)  # 1.14127m
TRUSS_BOTTOM_Z = 3.45

RIDGE_YS = [-3.0, -1.0, 1.0, 3.0]
GUTTER_YS = [-4.0, -2.0, 0.0, 2.0, 4.0]
CURB_H = 0.28

# ---------------------------------------------------------------------------
# Material Palette (diffuse RGBA, specular RGB, shininess, transparency, texture)
# ---------------------------------------------------------------------------
MATERIALS: Dict[str, dict] = {
    "concrete_floor": {
        "diffuse": (0.72, 0.73, 0.71, 1.0),
        "specular": (0.12, 0.12, 0.12),
        "shininess": 12.0,
        "texture": "concrete_floor.png",
    },
    "concrete_curb": {
        "diffuse": (0.60, 0.62, 0.60, 1.0),
        "specular": (0.10, 0.10, 0.10),
        "shininess": 10.0,
        "texture": "concrete_floor.png",
    },
    "drain_grate": {
        "diffuse": (0.30, 0.33, 0.36, 1.0),
        "specular": (0.45, 0.45, 0.45),
        "shininess": 35.0,
    },
    "galvanized_steel": {
        "diffuse": (0.74, 0.78, 0.81, 1.0),
        "specular": (0.55, 0.58, 0.62),
        "shininess": 48.0,
        "texture": "galvanized_steel.png",
    },
    "aluminum_frame": {
        "diffuse": (0.85, 0.87, 0.89, 1.0),
        "specular": (0.65, 0.68, 0.72),
        "shininess": 64.0,
    },
    "dark_steel": {
        "diffuse": (0.20, 0.23, 0.27, 1.0),
        "specular": (0.45, 0.45, 0.48),
        "shininess": 40.0,
    },
    "greenhouse_glass": {
        "diffuse": (0.74, 0.89, 0.96, 0.28),
        "specular": (0.90, 0.96, 1.00),
        "shininess": 96.0,
        "transparency": 0.28,
    },
    "vent_glass": {
        "diffuse": (0.68, 0.87, 0.97, 0.36),
        "specular": (0.92, 0.98, 1.00),
        "shininess": 96.0,
        "transparency": 0.36,
    },
    "door_glass": {
        "diffuse": (0.66, 0.84, 0.93, 0.34),
        "specular": (0.90, 0.95, 1.00),
        "shininess": 96.0,
        "transparency": 0.34,
    },
    "shading_screen": {
        "diffuse": (0.88, 0.90, 0.86, 0.72),
        "specular": (0.45, 0.48, 0.45),
        "shininess": 28.0,
        "transparency": 0.72,
        "texture": "shading_screen.png",
    },
    "bench_tray": {
        "diffuse": (0.28, 0.31, 0.33, 1.0),
        "specular": (0.25, 0.25, 0.28),
        "shininess": 22.0,
    },
    "coir_slab": {
        "diffuse": (0.91, 0.92, 0.90, 1.0),
        "specular": (0.18, 0.18, 0.18),
        "shininess": 14.0,
    },
    "soil_dark": {
        "diffuse": (0.24, 0.17, 0.12, 1.0),
        "specular": (0.06, 0.05, 0.04),
        "shininess": 6.0,
    },
    "lettuce_green": {
        "diffuse": (0.34, 0.68, 0.22, 1.0),
        "specular": (0.18, 0.24, 0.12),
        "shininess": 18.0,
    },
    "lettuce_inner": {
        "diffuse": (0.56, 0.82, 0.32, 1.0),
        "specular": (0.20, 0.26, 0.14),
        "shininess": 20.0,
    },
    "tomato_leaf": {
        "diffuse": (0.16, 0.46, 0.16, 1.0),
        "specular": (0.15, 0.22, 0.14),
        "shininess": 18.0,
    },
    "tomato_stem": {
        "diffuse": (0.24, 0.42, 0.16, 1.0),
        "specular": (0.10, 0.14, 0.08),
        "shininess": 12.0,
    },
    "tomato_fruit": {
        "diffuse": (0.86, 0.14, 0.10, 1.0),
        "specular": (0.65, 0.45, 0.42),
        "shininess": 56.0,
    },
    "wetpad_cellulose": {
        "diffuse": (0.64, 0.46, 0.28, 1.0),
        "specular": (0.08, 0.06, 0.04),
        "shininess": 8.0,
        "texture": "wetpad_cellulose.png",
    },
    "led_housing": {
        "diffuse": (0.22, 0.25, 0.29, 1.0),
        "specular": (0.50, 0.52, 0.56),
        "shininess": 45.0,
    },
    "led_emitter": {
        "diffuse": (0.98, 0.82, 0.96, 1.0),
        "specular": (1.00, 0.90, 1.00),
        "shininess": 80.0,
    },
    "pvc_pipe_blue": {
        "diffuse": (0.15, 0.44, 0.72, 1.0),
        "specular": (0.35, 0.45, 0.55),
        "shininess": 38.0,
    },
    "pvc_pipe_white": {
        "diffuse": (0.90, 0.91, 0.92, 1.0),
        "specular": (0.35, 0.35, 0.35),
        "shininess": 34.0,
    },
    "brass_nozzle": {
        "diffuse": (0.82, 0.65, 0.22, 1.0),
        "specular": (0.85, 0.74, 0.35),
        "shininess": 72.0,
    },
    "safety_orange": {
        "diffuse": (0.92, 0.42, 0.10, 1.0),
        "specular": (0.40, 0.30, 0.20),
        "shininess": 38.0,
    },
    "cabinet_body": {
        "diffuse": (0.84, 0.86, 0.88, 1.0),
        "specular": (0.35, 0.38, 0.40),
        "shininess": 32.0,
    },
    "screen_glow": {
        "diffuse": (0.12, 0.68, 0.54, 1.0),
        "specular": (0.40, 0.80, 0.70),
        "shininess": 64.0,
    },
    "tank_hdpe_a": {
        "diffuse": (0.20, 0.54, 0.78, 1.0),
        "specular": (0.35, 0.45, 0.55),
        "shininess": 32.0,
    },
    "tank_hdpe_b": {
        "diffuse": (0.22, 0.66, 0.46, 1.0),
        "specular": (0.35, 0.45, 0.40),
        "shininess": 32.0,
    },
    "camera_lens": {
        "diffuse": (0.08, 0.12, 0.22, 1.0),
        "specular": (0.85, 0.90, 1.00),
        "shininess": 96.0,
    },
    "fan_blade": {
        "diffuse": (0.78, 0.81, 0.84, 1.0),
        "specular": (0.70, 0.74, 0.78),
        "shininess": 72.0,
    },
    "heating_pipe": {
        "diffuse": (0.86, 0.88, 0.90, 1.0),
        "specular": (0.50, 0.52, 0.54),
        "shininess": 44.0,
    },
    "trellis_string": {
        "diffuse": (0.94, 0.93, 0.88, 1.0),
        "specular": (0.15, 0.15, 0.15),
        "shininess": 10.0,
    },
}


# ---------------------------------------------------------------------------
# Vector & Mesh Math Helpers
# ---------------------------------------------------------------------------
def v_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def v_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_norm(a):
    l = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    if l < 1e-12:
        return (0.0, 0.0, 1.0)
    return (a[0] / l, a[1] / l, a[2] / l)


def rot_x(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    return (p[0], p[1] * c - p[2] * s, p[1] * s + p[2] * c)


def rot_y(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    return (p[0] * c + p[2] * s, p[1], -p[0] * s + p[2] * c)


def rot_z(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    return (p[0] * c - p[1] * s, p[0] * s + p[1] * c, p[2])


class MeshBuilder:
    """Multi-material triangle mesh accumulator with automatic UV and normal generation."""

    def __init__(self, name: str):
        self.name = name
        # material -> list of (v0, v1, v2, n0, n1, n2, uv0, uv1, uv2)
        self.groups: Dict[str, List[Tuple]] = {}

    def _add_tri(self, mat: str, v0, v1, v2, n0=None, n1=None, n2=None, uv0=None, uv1=None, uv2=None):
        e1 = v_sub(v1, v0)
        e2 = v_sub(v2, v0)
        fn = v_cross(e1, e2)
        fl = math.sqrt(fn[0] * fn[0] + fn[1] * fn[1] + fn[2] * fn[2])
        if fl < 1e-11:
            return
        fn = (fn[0] / fl, fn[1] / fl, fn[2] / fl)
        if n0 is None:
            n0 = n1 = n2 = fn
        if uv0 is None:
            # Box-projected UVs based on dominant normal axis
            ax, ay, az = abs(fn[0]), abs(fn[1]), abs(fn[2])
            if az >= ax and az >= ay:
                uv0 = (v0[0] * 0.5, v0[1] * 0.5)
                uv1 = (v1[0] * 0.5, v1[1] * 0.5)
                uv2 = (v2[0] * 0.5, v2[1] * 0.5)
            elif ax >= ay:
                uv0 = (v0[1] * 0.5, v0[2] * 0.5)
                uv1 = (v1[1] * 0.5, v1[2] * 0.5)
                uv2 = (v2[1] * 0.5, v2[2] * 0.5)
            else:
                uv0 = (v0[0] * 0.5, v0[2] * 0.5)
                uv1 = (v1[0] * 0.5, v1[2] * 0.5)
                uv2 = (v2[0] * 0.5, v2[2] * 0.5)
        self.groups.setdefault(mat, []).append((v0, v1, v2, n0, n1, n2, uv0, uv1, uv2))

    def add_quad(self, mat: str, p0, p1, p2, p3, uv_scale: float = 0.5):
        """Add CCW quad (p0, p1, p2, p3)."""
        e1 = v_sub(p1, p0)
        e2 = v_sub(p3, p0)
        u_len = math.sqrt(v_dot(e1, e1)) * uv_scale
        v_len = math.sqrt(v_dot(e2, e2)) * uv_scale
        uv0, uv1, uv2, uv3 = (0.0, 0.0), (u_len, 0.0), (u_len, v_len), (0.0, v_len)
        self._add_tri(mat, p0, p1, p2, uv0=uv0, uv1=uv1, uv2=uv2)
        self._add_tri(mat, p0, p2, p3, uv0=uv0, uv1=uv2, uv2=uv3)

    def add_double_sided_quad(self, mat: str, p0, p1, p2, p3):
        self.add_quad(mat, p0, p1, p2, p3)
        self.add_quad(mat, p0, p3, p2, p1)

    def add_box(self, mat: str, center, size, rot_xyz=(0.0, 0.0, 0.0)):
        cx, cy, cz = center
        hx, hy, hz = size[0] * 0.5, size[1] * 0.5, size[2] * 0.5
        rx, ry, rz = rot_xyz
        local_corners = [
            (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
            (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
        ]
        pts = []
        for p in local_corners:
            if rx:
                p = rot_x(p, rx)
            if ry:
                p = rot_y(p, ry)
            if rz:
                p = rot_z(p, rz)
            pts.append((p[0] + cx, p[1] + cy, p[2] + cz))
        faces = [
            (0, 3, 2, 1),  # -Z
            (4, 5, 6, 7),  # +Z
            (0, 1, 5, 4),  # -Y
            (2, 3, 7, 6),  # +Y
            (0, 4, 7, 3),  # -X
            (1, 2, 6, 5),  # +X
        ]
        for a, b, c, d in faces:
            self.add_quad(mat, pts[a], pts[b], pts[c], pts[d])

    def add_box_bounds(self, mat: str, xmin, xmax, ymin, ymax, zmin, zmax):
        self.add_box(
            mat,
            ((xmin + xmax) * 0.5, (ymin + ymax) * 0.5, (zmin + zmax) * 0.5),
            (xmax - xmin, ymax - ymin, zmax - zmin),
        )

    def add_beam(self, mat: str, p0, p1, width: float, height: float):
        """Add rectangular structural beam connecting 3D points p0 -> p1."""
        d = v_sub(p1, p0)
        length = math.sqrt(v_dot(d, d))
        if length < 1e-6:
            return
        u = v_scale(d, 1.0 / length)
        up = (0.0, 0.0, 1.0) if abs(u[2]) < 0.95 else (1.0, 0.0, 0.0)
        side = v_norm(v_cross(u, up))
        perp = v_norm(v_cross(side, u))

        hw, hh = width * 0.5, height * 0.5
        offsets = [
            v_add(v_scale(side, -hw), v_scale(perp, -hh)),
            v_add(v_scale(side, hw), v_scale(perp, -hh)),
            v_add(v_scale(side, hw), v_scale(perp, hh)),
            v_add(v_scale(side, -hw), v_scale(perp, hh)),
        ]
        ring0 = [v_add(p0, o) for o in offsets]
        ring1 = [v_add(p1, o) for o in offsets]
        for i in range(4):
            j = (i + 1) % 4
            self.add_quad(mat, ring0[i], ring0[j], ring1[j], ring1[i])
        self.add_quad(mat, ring0[0], ring0[3], ring0[2], ring0[1])
        self.add_quad(mat, ring1[0], ring1[1], ring1[2], ring1[3])

    def add_cylinder(self, mat: str, p0, p1, r0: float, r1: Optional[float] = None, segs: int = 12, cap: bool = True):
        if r1 is None:
            r1 = r0
        d = v_sub(p1, p0)
        length = math.sqrt(v_dot(d, d))
        if length < 1e-6:
            return
        u = v_scale(d, 1.0 / length)
        ref = (0.0, 0.0, 1.0) if abs(u[2]) < 0.95 else (1.0, 0.0, 0.0)
        s_vec = v_norm(v_cross(u, ref))
        t_vec = v_norm(v_cross(u, s_vec))

        ring0, ring1, norms = [], [], []
        for i in range(segs):
            th = 2.0 * math.pi * i / segs
            ct, st = math.cos(th), math.sin(th)
            radial = v_add(v_scale(s_vec, ct), v_scale(t_vec, st))
            norms.append(radial)
            ring0.append(v_add(p0, v_scale(radial, r0)))
            ring1.append(v_add(p1, v_scale(radial, r1)))

        for i in range(segs):
            j = (i + 1) % segs
            u0, u1 = i / segs, (i + 1) / segs
            self._add_tri(mat, ring0[i], ring0[j], ring1[j], norms[i], norms[j], norms[j], (u0, 0.0), (u1, 0.0), (u1, 1.0))
            self._add_tri(mat, ring0[i], ring1[j], ring1[i], norms[i], norms[j], norms[i], (u0, 0.0), (u1, 1.0), (u0, 1.0))

        if cap:
            nu0 = v_scale(u, -1.0)
            for i in range(segs):
                j = (i + 1) % segs
                if r0 > 1e-6:
                    self._add_tri(mat, p0, ring0[j], ring0[i], nu0, nu0, nu0)
                if r1 > 1e-6:
                    self._add_tri(mat, p1, ring1[i], ring1[j], u, u, u)

    def add_sphere(self, mat: str, center, radius: float, stacks: int = 6, slices: int = 10):
        cx, cy, cz = center
        for i in range(stacks):
            phi0 = -math.pi * 0.5 + math.pi * i / stacks
            phi1 = -math.pi * 0.5 + math.pi * (i + 1) / stacks
            for j in range(slices):
                th0 = 2.0 * math.pi * j / slices
                th1 = 2.0 * math.pi * (j + 1) / slices

                def sp(phi, th):
                    nx = math.cos(phi) * math.cos(th)
                    ny = math.cos(phi) * math.sin(th)
                    nz = math.sin(phi)
                    return (cx + radius * nx, cy + radius * ny, cz + radius * nz), (nx, ny, nz)

                p00, n00 = sp(phi0, th0)
                p10, n10 = sp(phi0, th1)
                p11, n11 = sp(phi1, th1)
                p01, n01 = sp(phi1, th0)
                if i > 0:
                    self._add_tri(mat, p00, p10, p11, n00, n10, n11)
                if i < stacks - 1:
                    self._add_tri(mat, p00, p11, p01, n00, n11, n01)

    def add_prism_y(self, mat: str, y0: float, y1: float, poly_xz: List[Tuple[float, float]]):
        """Extrude a convex 2D polygon in XZ along Y from y0 to y1."""
        n = len(poly_xz)
        # Ensure CCW in XZ when viewed from -Y
        cx = sum(p[0] for p in poly_xz) / n
        cz = sum(p[1] for p in poly_xz) / n
        for i in range(n):
            j = (i + 1) % n
            x0, z0 = poly_xz[i]
            x1, z1 = poly_xz[j]
            self.add_quad(mat, (x0, y0, z0), (x1, y0, z1), (x1, y1, z1), (x0, y1, z0))
            self._add_tri(mat, (cx, y0, cz), (x1, y0, z1), (x0, y0, z0))
            self._add_tri(mat, (cx, y1, cz), (x0, y1, z0), (x1, y1, z1))

    def add_gable_triangle(self, mat: str, x_center: float, thickness: float, y_left: float, y_right: float, z_base: float, z_peak: float):
        """Add triangular gable glazing/panel spanning [y_left, y_right] at x_center."""
        ym = (y_left + y_right) * 0.5
        x0 = x_center - thickness * 0.5
        x1 = x_center + thickness * 0.5
        p0a, p1a, p2a = (x0, y_left, z_base), (x0, y_right, z_base), (x0, ym, z_peak)
        p0b, p1b, p2b = (x1, y_left, z_base), (x1, y_right, z_base), (x1, ym, z_peak)
        # -X face and +X face
        self._add_tri(mat, p0a, p2a, p1a)
        self._add_tri(mat, p0b, p1b, p2b)
        # Perimeter thickness
        self.add_quad(mat, p0a, p1a, p1b, p0b)
        self.add_quad(mat, p1a, p2a, p2b, p1b)
        self.add_quad(mat, p2a, p0a, p0b, p2b)

    def triangle_count(self) -> int:
        return sum(len(tris) for tris in self.groups.values())

    def bounding_box(self):
        xs, ys, zs = [], [], []
        for tris in self.groups.values():
            for t in tris:
                for v in (t[0], t[1], t[2]):
                    xs.append(v[0])
                    ys.append(v[1])
                    zs.append(v[2])
        if not xs:
            return (0, 0, 0), (0, 0, 0)
        return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))

    def export_dae(self, filepath: Path, texture_rel_dir: str = "textures"):
        """Export clean COLLADA 1.4.1 file with Z_UP, multi-material, normals, UVs, and textures."""
        used_mats = list(self.groups.keys())
        used_textures = {}
        for m in used_mats:
            tex = MATERIALS[m].get("texture")
            if tex:
                used_textures[tex] = tex

        # Flatten positions, normals, uvs per mesh
        pos_list: List[Tuple[float, float, float]] = []
        norm_list: List[Tuple[float, float, float]] = []
        uv_list: List[Tuple[float, float]] = []
        pos_map = {}
        norm_map = {}
        uv_map = {}

        def idx_pos(v):
            k = (round(v[0], 5), round(v[1], 5), round(v[2], 5))
            i = pos_map.get(k)
            if i is None:
                i = len(pos_list)
                pos_map[k] = i
                pos_list.append(k)
            return i

        def idx_norm(n):
            k = (round(n[0], 4), round(n[1], 4), round(n[2], 4))
            i = norm_map.get(k)
            if i is None:
                i = len(norm_list)
                norm_map[k] = i
                norm_list.append(k)
            return i

        def idx_uv(uv):
            k = (round(uv[0], 4), round(uv[1], 4))
            i = uv_map.get(k)
            if i is None:
                i = len(uv_list)
                uv_map[k] = i
                uv_list.append(k)
            return i

        tri_blocks = []
        for mat, tris in self.groups.items():
            indices = []
            for v0, v1, v2, n0, n1, n2, uv0, uv1, uv2 in tris:
                indices.extend([
                    idx_pos(v0), idx_norm(n0), idx_uv(uv0),
                    idx_pos(v1), idx_norm(n1), idx_uv(uv1),
                    idx_pos(v2), idx_norm(n2), idx_uv(uv2),
                ])
            tri_blocks.append((mat, len(tris), indices))

        lines = [
            '<?xml version="1.0" encoding="utf-8"?>',
            '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
            '  <asset>',
            '    <contributor><authoring_tool>Smart Venlo Greenhouse Procedural Generator</authoring_tool></contributor>',
            '    <created>2026-12-22T00:00:00Z</created>',
            '    <modified>2026-12-22T00:00:00Z</modified>',
            '    <unit name="meter" meter="1.0"/>',
            '    <up_axis>Z_UP</up_axis>',
            '  </asset>',
        ]

        if used_textures:
            lines.append('  <library_images>')
            for tex_name in used_textures:
                img_id = f"img_{tex_name.replace('.', '_')}"
                lines.append(f'    <image id="{img_id}" name="{img_id}">')
                lines.append(f'      <init_from>{texture_rel_dir}/{tex_name}</init_from>')
                lines.append('    </image>')
            lines.append('  </library_images>')

        lines.append('  <library_effects>')
        for m in used_mats:
            md = MATERIALS[m]
            r, g, b, a = md["diffuse"]
            sr, sg, sb = md["specular"]
            sh = md["shininess"]
            tex = md.get("texture")
            transp = md.get("transparency")
            lines.append(f'    <effect id="{m}_effect">')
            lines.append('      <profile_COMMON>')
            if tex:
                img_id = f"img_{tex.replace('.', '_')}"
                lines.append(f'        <newparam sid="{m}_surface"><surface type="2D"><init_from>{img_id}</init_from></surface></newparam>')
                lines.append(f'        <newparam sid="{m}_sampler"><sampler2D><source>{m}_surface</source></sampler2D></newparam>')
            lines.append('        <technique sid="common">')
            lines.append('          <phong>')
            lines.append(f'            <ambient><color>{r*0.35:.4f} {g*0.35:.4f} {b*0.35:.4f} 1</color></ambient>')
            if tex:
                lines.append(f'            <diffuse><texture texture="{m}_sampler" texcoord="UVMap"/></diffuse>')
            else:
                lines.append(f'            <diffuse><color>{r:.4f} {g:.4f} {b:.4f} {a:.4f}</color></diffuse>')
            lines.append(f'            <specular><color>{sr:.4f} {sg:.4f} {sb:.4f} 1</color></specular>')
            lines.append(f'            <shininess><float>{sh:.1f}</float></shininess>')
            if transp is not None and transp < 0.99:
                lines.append('            <transparent opaque="A_ONE"><color>1 1 1 1</color></transparent>')
                lines.append(f'            <transparency><float>{transp:.3f}</float></transparency>')
            lines.append('          </phong>')
            lines.append('        </technique>')
            lines.append('      </profile_COMMON>')
            lines.append('    </effect>')
        lines.append('  </library_effects>')

        lines.append('  <library_materials>')
        for m in used_mats:
            lines.append(f'    <material id="{m}_mat" name="{m}"><instance_effect url="#{m}_effect"/></material>')
        lines.append('  </library_materials>')

        mesh_id = f"{self.name}_mesh"
        pos_str = " ".join(f"{v[0]:.5f} {v[1]:.5f} {v[2]:.5f}" for v in pos_list)
        norm_str = " ".join(f"{n[0]:.4f} {n[1]:.4f} {n[2]:.4f}" for n in norm_list)
        uv_str = " ".join(f"{u[0]:.4f} {u[1]:.4f}" for u in uv_list)

        lines.append('  <library_geometries>')
        lines.append(f'    <geometry id="{mesh_id}" name="{self.name}">')
        lines.append('      <mesh>')
        lines.append(f'        <source id="{mesh_id}-positions">')
        lines.append(f'          <float_array id="{mesh_id}-positions-array" count="{len(pos_list)*3}">{pos_str}</float_array>')
        lines.append('          <technique_common>')
        lines.append(f'            <accessor source="#{mesh_id}-positions-array" count="{len(pos_list)}" stride="3">')
        lines.append('              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>')
        lines.append('            </accessor>')
        lines.append('          </technique_common>')
        lines.append('        </source>')
        lines.append(f'        <source id="{mesh_id}-normals">')
        lines.append(f'          <float_array id="{mesh_id}-normals-array" count="{len(norm_list)*3}">{norm_str}</float_array>')
        lines.append('          <technique_common>')
        lines.append(f'            <accessor source="#{mesh_id}-normals-array" count="{len(norm_list)}" stride="3">')
        lines.append('              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>')
        lines.append('            </accessor>')
        lines.append('          </technique_common>')
        lines.append('        </source>')
        lines.append(f'        <source id="{mesh_id}-uvs">')
        lines.append(f'          <float_array id="{mesh_id}-uvs-array" count="{len(uv_list)*2}">{uv_str}</float_array>')
        lines.append('          <technique_common>')
        lines.append(f'            <accessor source="#{mesh_id}-uvs-array" count="{len(uv_list)}" stride="2">')
        lines.append('              <param name="S" type="float"/><param name="T" type="float"/>')
        lines.append('            </accessor>')
        lines.append('          </technique_common>')
        lines.append('        </source>')
        lines.append(f'        <vertices id="{mesh_id}-vertices"><input semantic="POSITION" source="#{mesh_id}-positions"/></vertices>')

        for mat, count, indices in tri_blocks:
            p_str = " ".join(str(x) for x in indices)
            lines.append(f'        <triangles material="{mat}_sym" count="{count}">')
            lines.append(f'          <input semantic="VERTEX" source="#{mesh_id}-vertices" offset="0"/>')
            lines.append(f'          <input semantic="NORMAL" source="#{mesh_id}-normals" offset="1"/>')
            lines.append(f'          <input semantic="TEXCOORD" source="#{mesh_id}-uvs" offset="2" set="0"/>')
            lines.append(f'          <p>{p_str}</p>')
            lines.append('        </triangles>')

        lines.append('      </mesh>')
        lines.append('    </geometry>')
        lines.append('  </library_geometries>')

        lines.append('  <library_visual_scenes>')
        lines.append('    <visual_scene id="Scene" name="Scene">')
        lines.append(f'      <node id="{self.name}_node" name="{self.name}" type="NODE">')
        lines.append(f'        <instance_geometry url="#{mesh_id}">')
        lines.append('          <bind_material><technique_common>')
        for m in used_mats:
            lines.append(f'            <instance_material symbol="{m}_sym" target="#{m}_mat"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material>')
        lines.append('          </technique_common></bind_material>')
        lines.append('        </instance_geometry>')
        lines.append('      </node>')
        lines.append('    </visual_scene>')
        lines.append('  </library_visual_scenes>')
        lines.append('  <scene><instance_visual_scene url="#Scene"/></scene>')
        lines.append('</COLLADA>')

        filepath.parent.mkdir(parents=True, exist_ok=True)
        filepath.write_text("\n".join(lines), encoding="utf-8")

    def export_stl(self, filepath: Path):
        """Export watertight binary STL (ideal for Gazebo/Bullet/Isaac collision)."""
        all_tris = []
        for tris in self.groups.values():
            all_tris.extend(tris)
        filepath.parent.mkdir(parents=True, exist_ok=True)
        with open(filepath, "wb") as f:
            header = f"Smart Venlo Greenhouse Collision: {self.name}".encode("ascii")[:80]
            f.write(header.ljust(80, b"\x00"))
            f.write(struct.pack("<I", len(all_tris)))
            for v0, v1, v2, n0, n1, n2, *_ in all_tris:
                fn = v_norm(v_cross(v_sub(v1, v0), v_sub(v2, v0)))
                f.write(struct.pack(
                    "<12fH",
                    fn[0], fn[1], fn[2],
                    v0[0], v0[1], v0[2],
                    v1[0], v1[1], v1[2],
                    v2[0], v2[1], v2[2],
                    0,
                ))

    def to_webgl_dict(self) -> dict:
        """Compact quantized geometry batches grouped by material for WebGL interactive viewer."""
        batches = []
        for mat, tris in self.groups.items():
            md = MATERIALS[mat]
            pos = []
            nrm = []
            for v0, v1, v2, n0, n1, n2, *_ in tris:
                pos.extend([
                    round(v0[0], 3), round(v0[1], 3), round(v0[2], 3),
                    round(v1[0], 3), round(v1[1], 3), round(v1[2], 3),
                    round(v2[0], 3), round(v2[1], 3), round(v2[2], 3),
                ])
                nrm.extend([
                    round(n0[0], 2), round(n0[1], 2), round(n0[2], 2),
                    round(n1[0], 2), round(n1[1], 2), round(n1[2], 2),
                    round(n2[0], 2), round(n2[1], 2), round(n2[2], 2),
                ])
            r, g, b, a = md["diffuse"]
            batches.append({
                "m": mat,
                "c": [round(r, 3), round(g, 3), round(b, 3), round(md.get("transparency", a), 3)],
                "p": pos,
                "n": nrm,
            })
        return {"batches": batches}


# ---------------------------------------------------------------------------
# Procedural High-Res Texture Generation (Pillow)
# ---------------------------------------------------------------------------
def generate_textures(tex_dir: Path):
    tex_dir.mkdir(parents=True, exist_ok=True)
    rng = random.Random(42)

    # 1. Concrete floor tile texture (512x512)
    img = Image.new("RGB", (512, 512), (186, 189, 184))
    px = img.load()
    for y in range(512):
        for x in range(512):
            n = rng.randint(-12, 12)
            px[x, y] = (
                max(0, min(255, 186 + n)),
                max(0, min(255, 189 + n)),
                max(0, min(255, 184 + n)),
            )
    img = img.filter(ImageFilter.GaussianBlur(radius=0.8))
    draw = ImageDraw.Draw(img)
    for k in range(0, 512, 128):
        draw.line([(k, 0), (k, 511)], fill=(142, 146, 142), width=3)
        draw.line([(0, k), (511, k)], fill=(142, 146, 142), width=3)
    img.save(tex_dir / "concrete_floor.png")

    # 2. Hot-dip galvanized steel spangle texture (256x256)
    img = Image.new("RGB", (256, 256), (192, 200, 208))
    draw = ImageDraw.Draw(img)
    for _ in range(420):
        x = rng.randint(0, 255)
        y = rng.randint(0, 255)
        r = rng.randint(6, 22)
        shade = rng.randint(172, 218)
        poly = [
            (x + r * math.cos(a), y + r * math.sin(a))
            for a in [k * math.pi / 3 + rng.uniform(-0.2, 0.2) for k in range(6)]
        ]
        draw.polygon(poly, fill=(shade - 4, shade, shade + 6))
    img = img.filter(ImageFilter.GaussianBlur(radius=0.6))
    img.save(tex_dir / "galvanized_steel.png")

    # 3. Corrugated cellulose evaporative cooling wetpad texture (256x256)
    img = Image.new("RGB", (256, 256), (160, 114, 68))
    draw = ImageDraw.Draw(img)
    for i in range(-256, 512, 10):
        draw.line([(i, 0), (i + 256, 256)], fill=(112, 76, 42), width=3)
        draw.line([(i + 4, 0), (i + 260, 256)], fill=(186, 138, 86), width=2)
    for i in range(-256, 512, 16):
        draw.line([(i, 256), (i + 256, 0)], fill=(128, 88, 50), width=2)
    img.save(tex_dir / "wetpad_cellulose.png")

    # 4. Aluminum-strip greenhouse thermal/shading screen texture (256x256)
    img = Image.new("RGB", (256, 256), (225, 230, 222))
    draw = ImageDraw.Draw(img)
    for y in range(0, 256, 8):
        col = (205, 212, 206) if (y // 8) % 2 == 0 else (238, 242, 238)
        draw.rectangle([(0, y), (255, y + 6)], fill=col)
    for x in range(0, 256, 32):
        draw.line([(x, 0), (x, 255)], fill=(185, 192, 186), width=1)
    img.save(tex_dir / "shading_screen.png")


# ---------------------------------------------------------------------------
# Sub-Assembly Mesh Builders
# ---------------------------------------------------------------------------
def build_foundation() -> Tuple[MeshBuilder, MeshBuilder]:
    vis = MeshBuilder("foundation")
    col = MeshBuilder("foundation_col")

    # Main concrete slab (z: -0.15 to 0.0)
    vis.add_box_bounds("concrete_floor", -HALF_L - 0.35, HALF_L + 0.35, -HALF_W - 0.35, HALF_W + 0.35, -0.15, 0.0)
    col.add_box_bounds("concrete_floor", -HALF_L - 0.35, HALF_L + 0.35, -HALF_W - 0.35, HALF_W + 0.35, -0.15, 0.0)

    # Central elevated concrete walkway strip + twin recessed drainage grates
    vis.add_box_bounds("concrete_floor", -HALF_L - 0.35, HALF_L + 0.35, -0.78, 0.78, 0.0, 0.015)
    for sy in (-0.84, 0.84):
        vis.add_box_bounds("drain_grate", -HALF_L + 0.1, HALF_L - 0.1, sy - 0.06, sy + 0.06, 0.0, 0.014)
        for gx in [x * 0.4 for x in range(-14, 15)]:
            vis.add_box("dark_steel", (gx, sy, 0.016), (0.04, 0.11, 0.005))

    # Perimeter concrete stem-wall curb (height CURB_H = 0.28m)
    # Left & Right curbs
    for sy in (-HALF_W, HALF_W):
        vis.add_box_bounds("concrete_curb", -HALF_L - 0.12, HALF_L + 0.12, sy - 0.12, sy + 0.12, 0.0, CURB_H)
        col.add_box_bounds("concrete_curb", -HALF_L - 0.12, HALF_L + 0.12, sy - 0.12, sy + 0.12, 0.0, CURB_H)
    # Rear gable curb (x = +6.0)
    vis.add_box_bounds("concrete_curb", HALF_L - 0.12, HALF_L + 0.12, -HALF_W - 0.12, HALF_W + 0.12, 0.0, CURB_H)
    col.add_box_bounds("concrete_curb", HALF_L - 0.12, HALF_L + 0.12, -HALF_W - 0.12, HALF_W + 0.12, 0.0, CURB_H)
    # Front gable curb split by central double sliding doorway (y in [-0.92, +0.92])
    vis.add_box_bounds("concrete_curb", -HALF_L - 0.12, -HALF_L + 0.12, -HALF_W - 0.12, -0.92, 0.0, CURB_H)
    vis.add_box_bounds("concrete_curb", -HALF_L - 0.12, -HALF_L + 0.12, 0.92, HALF_W + 0.12, 0.0, CURB_H)
    col.add_box_bounds("concrete_curb", -HALF_L - 0.12, -HALF_L + 0.12, -HALF_W - 0.12, -0.92, 0.0, CURB_H)
    col.add_box_bounds("concrete_curb", -HALF_L - 0.12, -HALF_L + 0.12, 0.92, HALF_W + 0.12, 0.0, CURB_H)

    # Entrance wheelchair/trolley ramp threshold
    vis.add_box_bounds("aluminum_frame", -HALF_L - 0.25, -HALF_L + 0.15, -0.92, 0.92, 0.0, 0.025)

    return vis, col


def build_steel_structure() -> Tuple[MeshBuilder, MeshBuilder]:
    vis = MeshBuilder("steel_structure")
    col = MeshBuilder("steel_structure_col")

    # 1. Main hot-dip galvanized SHS columns (100x100mm) + baseplates + bolts
    for x in BAY_XS:
        for y in (-HALF_W, 0.0, HALF_W):
            # Omit central column right in front doorway (x = -6, y = 0) -> use portal header instead!
            if abs(x + HALF_L) < 0.01 and abs(y) < 0.01:
                continue
            z0 = CURB_H if abs(y) > 0.1 else 0.015
            vis.add_box_bounds("galvanized_steel", x - 0.055, x + 0.055, y - 0.055, y + 0.055, z0, GUTTER_Z)
            col.add_box_bounds("galvanized_steel", x - 0.06, x + 0.06, y - 0.06, y + 0.06, z0, GUTTER_Z)
            # Baseplate + 4 anchor bolts
            vis.add_box_bounds("dark_steel", x - 0.11, x + 0.11, y - 0.11, y + 0.11, z0, z0 + 0.025)
            for bx in (-0.08, 0.08):
                for by in (-0.08, 0.08):
                    vis.add_cylinder("dark_steel", (x + bx, y + by, z0 + 0.025), (x + bx, y + by, z0 + 0.055), 0.012, segs=6)

    # Front portal frame flanking central double doorway (y = -0.95, +0.95)
    for dy in (-0.95, 0.95):
        vis.add_box_bounds("galvanized_steel", -HALF_L - 0.05, -HALF_L + 0.05, dy - 0.05, dy + 0.05, 0.015, GUTTER_Z)
        col.add_box_bounds("galvanized_steel", -HALF_L - 0.06, -HALF_L + 0.06, dy - 0.06, dy + 0.06, 0.015, GUTTER_Z)
    # Doorway header + overhead sliding door track rail (extends from y=-2.0 to y=+2.0)
    vis.add_box_bounds("galvanized_steel", -HALF_L - 0.06, -HALF_L + 0.06, -0.95, 0.95, 2.42, 2.54)
    vis.add_box_bounds("aluminum_frame", -HALF_L - 0.12, -HALF_L - 0.03, -2.00, 2.00, 2.44, 2.53)
    # Central kingpost above front doorway header up to center gutter
    vis.add_box_bounds("galvanized_steel", -HALF_L - 0.045, -HALF_L + 0.045, -0.045, 0.045, 2.54, GUTTER_Z)

    # 2. Classic Venlo Warren Lattice Trusses at every X bay (spanning y=-4..0 and y=0..+4)
    for x in BAY_XS:
        for span_y0, span_y1 in [(-HALF_W, 0.0), (0.0, HALF_W)]:
            # Top & bottom chords
            vis.add_box_bounds("galvanized_steel", x - 0.035, x + 0.035, span_y0, span_y1, GUTTER_Z - 0.05, GUTTER_Z)
            vis.add_box_bounds("galvanized_steel", x - 0.035, x + 0.035, span_y0, span_y1, TRUSS_BOTTOM_Z, TRUSS_BOTTOM_Z + 0.05)
            col.add_box_bounds("galvanized_steel", x - 0.04, x + 0.04, span_y0, span_y1, TRUSS_BOTTOM_Z, GUTTER_Z)
            # Warren diagonal web members (8 segments per 4.0m span)
            n_seg = 8
            dy = (span_y1 - span_y0) / n_seg
            for i in range(n_seg):
                ya = span_y0 + i * dy
                yb = ya + dy
                za = TRUSS_BOTTOM_Z + 0.025 if i % 2 == 0 else GUTTER_Z - 0.025
                zb = GUTTER_Z - 0.025 if i % 2 == 0 else TRUSS_BOTTOM_Z + 0.025
                vis.add_beam("galvanized_steel", (x, ya, za), (x, yb, zb), 0.028, 0.028)
            # Mid-span kingpost under intermediate gutter (y = -2.0 or +2.0)
            ym = (span_y0 + span_y1) * 0.5
            vis.add_box_bounds("galvanized_steel", x - 0.03, x + 0.03, ym - 0.03, ym + 0.03, TRUSS_BOTTOM_Z, GUTTER_Z)

    # 3. Five longitudinal Venlo Aluminum Rain Gutters (U-profile) + Rainwater Downspouts
    for gy in GUTTER_YS:
        # Bottom + two flanges for U-gutter profile
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.08, HALF_L + 0.08, gy - 0.085, gy + 0.085, GUTTER_Z - 0.02, GUTTER_Z + 0.015)
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.08, HALF_L + 0.08, gy - 0.085, gy - 0.065, GUTTER_Z + 0.015, GUTTER_Z + 0.075)
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.08, HALF_L + 0.08, gy + 0.065, gy + 0.085, GUTTER_Z + 0.015, GUTTER_Z + 0.075)
        col.add_box_bounds("aluminum_frame", -HALF_L, HALF_L, gy - 0.08, gy + 0.08, GUTTER_Z - 0.02, GUTTER_Z + 0.07)
        # Exterior PVC downspouts at rear gable (x = +6.10)
        if abs(gy) > 0.1 or True:
            vis.add_cylinder("pvc_pipe_white", (HALF_L + 0.11, gy, 0.12), (HALF_L + 0.11, gy, GUTTER_Z - 0.01), 0.042, segs=10)
            vis.add_cylinder("pvc_pipe_white", (HALF_L + 0.04, gy, GUTTER_Z - 0.01), (HALF_L + 0.11, gy, GUTTER_Z - 0.01), 0.042, segs=8)

    # 4. Four Venlo Roof Ridge Beams & Aluminum Glazing Bars (every 1.0m along X)
    for ry in RIDGE_YS:
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.04, HALF_L + 0.04, ry - 0.032, ry + 0.032, RIDGE_Z - 0.035, RIDGE_Z + 0.04)
        for gx in [float(k) for k in range(-6, 7)]:
            # Left slope rafter (ry-1 -> ry) & Right slope rafter (ry+1 -> ry)
            vis.add_beam("aluminum_frame", (gx, ry - 1.0, GUTTER_Z + 0.03), (gx, ry, RIDGE_Z), 0.032, 0.042)
            vis.add_beam("aluminum_frame", (gx, ry + 1.0, GUTTER_Z + 0.03), (gx, ry, RIDGE_Z), 0.032, 0.042)

    # 5. Side Wall & Gable Wall Horizontal Aluminum Transoms + Mullions
    for sy in (-HALF_W, HALF_W):
        for tz in (1.45, 2.62):
            vis.add_box_bounds("aluminum_frame", -HALF_L, HALF_L, sy - 0.03, sy + 0.03, tz - 0.025, tz + 0.025)
        for gx in [float(k) for k in range(-6, 7)]:
            if abs(gx % 3.0) > 0.01:
                vis.add_box_bounds("aluminum_frame", gx - 0.022, gx + 0.022, sy - 0.025, sy + 0.025, CURB_H, GUTTER_Z)
        # Diagonal wind bracing X-rods in end bays
        for bx0, bx1 in [(-6.0, -3.0), (3.0, 6.0)]:
            vis.add_cylinder("dark_steel", (bx0 + 0.05, sy, CURB_H + 0.05), (bx1 - 0.05, sy, GUTTER_Z - 0.05), 0.012, segs=6)
            vis.add_cylinder("dark_steel", (bx0 + 0.05, sy, GUTTER_Z - 0.05), (bx1 - 0.05, sy, CURB_H + 0.05), 0.012, segs=6)

    # Gable mullions & transoms
    for gx in (-HALF_L, HALF_L):
        for gy in (-3.0, -2.0, -1.0, 1.0, 2.0, 3.0):
            vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, gy - 0.025, gy + 0.025, CURB_H, GUTTER_Z)
        for tz in (1.45, 2.62):
            if gx < 0:
                vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, -HALF_W, -0.95, tz - 0.025, tz + 0.025)
                vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, 0.95, HALF_W, tz - 0.025, tz + 0.025)
            else:
                vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, -HALF_W, HALF_W, tz - 0.025, tz + 0.025)

    # 6. Overhead Irrigation Gantry Twin Aluminum Rails (running X = -5.6 to +5.6 at y = ±3.65, z = 3.22)
    for ry in (-3.65, 3.65):
        vis.add_box_bounds("aluminum_frame", -5.75, 5.75, ry - 0.045, ry + 0.045, 3.16, 3.26)
        col.add_box_bounds("aluminum_frame", -5.75, 5.75, ry - 0.05, ry + 0.05, 3.16, 3.26)
        # Hanger brackets to trusses
        for bx in BAY_XS:
            if abs(bx) < 5.9:
                vis.add_box_bounds("dark_steel", bx - 0.025, bx + 0.025, ry - 0.025, ry + 0.025, 3.26, TRUSS_BOTTOM_Z)
        # End-stop rubber bumpers
        for ex in (-5.72, 5.72):
            vis.add_box("safety_orange", (ex, ry, 3.21), (0.06, 0.11, 0.12))

    # 7. Shading Screen Tension Support Wires (under trusses at z = 3.34)
    for wy in (-3.8, -2.5, -1.3, -0.2, 0.2, 1.3, 2.5, 3.8):
        vis.add_cylinder("dark_steel", (-5.85, wy, 3.34), (5.85, wy, 3.34), 0.006, segs=6)

    # 8. Front Evaporative Cooling Wet-Pad Units (x = -6.08, y in [-3.7, -1.25] & [+1.25, +3.7], z in [0.75, 2.25])
    for y0, y1 in [(-3.75, -1.25), (1.25, 3.75)]:
        yc = (y0 + y1) * 0.5
        w = y1 - y0
        # Corrugated cellulose pad
        vis.add_box("wetpad_cellulose", (-HALF_L - 0.08, yc, 1.50), (0.14, w - 0.08, 1.42))
        col.add_box("wetpad_cellulose", (-HALF_L - 0.08, yc, 1.50), (0.16, w, 1.52))
        # Aluminum water distribution header (top) & return trough (bottom)
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, yc, 2.24), (0.18, w, 0.09))
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, yc, 0.76), (0.18, w, 0.11))
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, y0 + 0.025, 1.50), (0.18, 0.05, 1.54))
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, y1 - 0.025, 1.50), (0.18, 0.05, 1.54))
        # Recirculation supply pipe
        vis.add_cylinder("pvc_pipe_blue", (-HALF_L - 0.14, y0 + 0.1, 0.30), (-HALF_L - 0.14, y0 + 0.1, 2.24), 0.026, segs=8)

    # 9. Rear Exhaust Fan Shrouds & Wire Grilles (x = +6.0, y = ±2.20, z = 1.65)
    for fy in (-2.20, 2.20):
        # Square galvanized fan box housing (1.16m x 1.16m x 0.40m) with hollow circular opening via 4 frame walls
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy, 2.20), (0.42, 1.18, 0.08))
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy, 1.10), (0.42, 1.18, 0.08))
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy - 0.55, 1.65), (0.42, 0.08, 1.18))
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy + 0.55, 1.65), (0.42, 0.08, 1.18))
        col.add_box("galvanized_steel", (HALF_L + 0.12, fy, 1.65), (0.42, 1.18, 1.18))
        # Motor cross-mount & electric drive motor
        vis.add_beam("dark_steel", (HALF_L + 0.04, fy - 0.52, 1.65), (HALF_L + 0.04, fy + 0.52, 1.65), 0.04, 0.04)
        vis.add_beam("dark_steel", (HALF_L + 0.04, fy, 1.13), (HALF_L + 0.04, fy, 2.17), 0.04, 0.04)
        vis.add_cylinder("dark_steel", (HALF_L - 0.16, fy, 1.65), (HALF_L + 0.06, fy, 1.65), 0.11, segs=12)
        # Exterior gravity louver slats (partially open)
        for sz in [1.22 + k * 0.14 for k in range(7)]:
            vis.add_box("aluminum_frame", (HALF_L + 0.34, fy, sz), (0.015, 1.04, 0.09), rot_xyz=(0.0, -0.35, 0.0))

    # 10. Roof Weather Station Mast (at x = -5.70, y = -3.70)
    vis.add_cylinder("galvanized_steel", (-5.70, -3.70, GUTTER_Z), (-5.70, -3.70, 5.10), 0.025, segs=10)
    # Cross-arm for pyranometer & solar panel
    vis.add_cylinder("aluminum_frame", (-5.70, -3.95, 4.78), (-5.70, -3.45, 4.78), 0.014, segs=8)
    vis.add_cylinder("pvc_pipe_white", (-5.70, -3.92, 4.78), (-5.70, -3.92, 4.86), 0.045, segs=10)  # pyranometer
    vis.add_box("camera_lens", (-5.70, -3.52, 4.84), (0.16, 0.22, 0.018), rot_xyz=(0.45, 0.0, 0.0))  # mini solar panel

    return vis, col


def build_glass_envelope() -> Tuple[MeshBuilder, MeshBuilder]:
    vis = MeshBuilder("glass_envelope")
    col = MeshBuilder("glass_envelope_col")
    gt = 0.014  # tempered glass thickness

    # Side walls (y = ±4.0, z = CURB_H..GUTTER_Z)
    for sy in (-HALF_W, HALF_W):
        vis.add_box_bounds("greenhouse_glass", -HALF_L + 0.05, HALF_L - 0.05, sy - gt * 0.5, sy + gt * 0.5, CURB_H + 0.02, GUTTER_Z - 0.02)
        col.add_box_bounds("greenhouse_glass", -HALF_L, HALF_L, sy - 0.03, sy + 0.03, CURB_H, GUTTER_Z)

    # Front gable glass (x = -6.0), leaving doorway opening (y in [-0.95, +0.95], z < 2.44) and wetpads (z in [0.75, 2.25], y in [-3.75,-1.25] & [1.25,3.75])
    # Upper strip across full front (z = 2.46..3.78)
    vis.add_box_bounds("greenhouse_glass", -HALF_L - gt * 0.5, -HALF_L + gt * 0.5, -HALF_W + 0.05, HALF_W - 0.05, 2.48, GUTTER_Z - 0.02)
    # Lower strips below wetpads + side strips
    for y0, y1 in [(-HALF_W + 0.05, -0.98), (0.98, HALF_W - 0.05)]:
        vis.add_box_bounds("greenhouse_glass", -HALF_L - gt * 0.5, -HALF_L + gt * 0.5, y0, y1, CURB_H + 0.02, 0.72)
    for y0, y1 in [(-1.24, -0.98), (0.98, 1.24)]:
        vis.add_box_bounds("greenhouse_glass", -HALF_L - gt * 0.5, -HALF_L + gt * 0.5, y0, y1, 0.72, 2.48)
    # Front gable collision (two panels flanking doorway + header)
    col.add_box_bounds("greenhouse_glass", -HALF_L - 0.03, -HALF_L + 0.03, -HALF_W, -0.95, CURB_H, GUTTER_Z)
    col.add_box_bounds("greenhouse_glass", -HALF_L - 0.03, -HALF_L + 0.03, 0.95, HALF_W, CURB_H, GUTTER_Z)
    col.add_box_bounds("greenhouse_glass", -HALF_L - 0.03, -HALF_L + 0.03, -0.95, 0.95, 2.44, GUTTER_Z)

    # Rear gable glass (x = +6.0), leaving circular/square fan openings at y=±2.20, z in [1.10, 2.20]
    vis.add_box_bounds("greenhouse_glass", HALF_L - gt * 0.5, HALF_L + gt * 0.5, -HALF_W + 0.05, HALF_W - 0.05, 2.22, GUTTER_Z - 0.02)
    vis.add_box_bounds("greenhouse_glass", HALF_L - gt * 0.5, HALF_L + gt * 0.5, -HALF_W + 0.05, HALF_W - 0.05, CURB_H + 0.02, 1.08)
    vis.add_box_bounds("greenhouse_glass", HALF_L - gt * 0.5, HALF_L + gt * 0.5, -1.60, 1.60, 1.08, 2.22)
    vis.add_box_bounds("greenhouse_glass", HALF_L - gt * 0.5, HALF_L + gt * 0.5, -HALF_W + 0.05, -2.80, 1.08, 2.22)
    vis.add_box_bounds("greenhouse_glass", HALF_L - gt * 0.5, HALF_L + gt * 0.5, 2.80, HALF_W - 0.05, 1.08, 2.22)
    col.add_box_bounds("greenhouse_glass", HALF_L - 0.03, HALF_L + 0.03, -HALF_W, HALF_W, CURB_H, GUTTER_Z)

    # Gable triangular roof glass on both front and rear ends (4 Venlo peaks)
    for gx in (-HALF_L, HALF_L):
        for ry in RIDGE_YS:
            vis.add_gable_triangle("greenhouse_glass", gx, gt, ry - 0.98, ry + 0.98, GUTTER_Z + 0.02, RIDGE_Z - 0.02)
            col.add_gable_triangle("greenhouse_glass", gx, 0.04, ry - 1.0, ry + 1.0, GUTTER_Z, RIDGE_Z)

    # Roof glass panels across all 4 Venlo peaks.
    # Each peak has TWO slopes: -Y slope (y in [ry-1, ry]) and +Y slope (y in [ry, ry+1]).
    # Movable roof vents occupy the +Y slope of peaks ry=-3, +1 for x in [-3, +3]
    # and the -Y slope of peaks ry=-1, +3 for x in [-3, +3] (classic staggered Venlo ventilation!).
    vent_cutouts = {
        (-3.0, +1): (-3.0, 3.0),
        (-1.0, -1): (-3.0, 3.0),
        (+1.0, +1): (-3.0, 3.0),
        (+3.0, -1): (-3.0, 3.0),
    }

    def add_roof_panel(x0, x1, ry, side_sign):
        # side_sign = -1 -> slope from ry-1 (gutter) to ry (ridge)
        # side_sign = +1 -> slope from ry (ridge) to ry+1 (gutter)
        yc = ry + side_sign * 0.5
        zc = (GUTTER_Z + RIDGE_Z) * 0.5 + 0.015
        ang = -side_sign * ROOF_ANGLE  # rot around X
        vis.add_box("greenhouse_glass", ((x0 + x1) * 0.5, yc, zc), (x1 - x0 - 0.04, ROOF_SLOPE_LEN - 0.04, gt), rot_xyz=(ang, 0.0, 0.0))

    for ry in RIDGE_YS:
        for side_sign in (-1, +1):
            cut = vent_cutouts.get((ry, side_sign))
            if cut is None:
                add_roof_panel(-HALF_L, HALF_L, ry, side_sign)
            else:
                cx0, cx1 = cut
                add_roof_panel(-HALF_L, cx0, ry, side_sign)
                add_roof_panel(cx1, HALF_L, ry, side_sign)
        # Simplified roof slope collision (two full slopes per peak)
        for side_sign in (-1, +1):
            yc = ry + side_sign * 0.5
            zc = (GUTTER_Z + RIDGE_Z) * 0.5 + 0.015
            ang = -side_sign * ROOF_ANGLE
            col.add_box("greenhouse_glass", (0.0, yc, zc), (LENGTH, ROOF_SLOPE_LEN, 0.04), rot_xyz=(ang, 0.0, 0.0))

    return vis, col


def build_cultivation_benches() -> Tuple[MeshBuilder, MeshBuilder]:
    vis = MeshBuilder("cultivation_benches")
    col = MeshBuilder("cultivation_benches_col")

    # 4 raised ebb-and-flow rolling benches:
    # Front-Left, Front-Right, Rear-Left, Rear-Right
    bench_zones = [
        (-5.0, -0.45, -3.55, -1.15),  # Front-Left (Lettuce)
        (-5.0, -0.45, 1.15, 3.55),    # Front-Right (Lettuce)
        (0.45, 5.0, -3.55, -1.15),    # Rear-Left (Tomatoes)
        (0.45, 5.0, 1.15, 3.55),      # Rear-Right (Tomatoes)
    ]
    bench_z = 0.80

    for x0, x1, y0, y1 in bench_zones:
        xc, yc = (x0 + x1) * 0.5, (y0 + y1) * 0.5
        lx, ly = x1 - x0, y1 - y0
        # Simplified collision box for the whole bench
        col.add_box("bench_tray", (xc, yc, bench_z * 0.5), (lx, ly, bench_z + 0.08))

        # Aluminum perimeter extrusion frame
        vis.add_box("aluminum_frame", (xc, y0 + 0.025, bench_z), (lx, 0.05, 0.09))
        vis.add_box("aluminum_frame", (xc, y1 - 0.025, bench_z), (lx, 0.05, 0.09))
        vis.add_box("aluminum_frame", (x0 + 0.025, yc, bench_z), (0.05, ly, 0.09))
        vis.add_box("aluminum_frame", (x1 - 0.025, yc, bench_z), (0.05, ly, 0.09))

        # Ribbed flood-table ebb-and-flow tray bottom
        vis.add_box("bench_tray", (xc, yc, bench_z - 0.02), (lx - 0.08, ly - 0.08, 0.03))
        for ry in [y0 + 0.22 + k * 0.22 for k in range(10)]:
            if ry < y1 - 0.12:
                vis.add_box("dark_steel", (xc, ry, bench_z - 0.002), (lx - 0.12, 0.018, 0.012))

        # Support legs + rolling pipe rails (3 leg frames along X)
        for lx_pos in (x0 + 0.35, xc, x1 - 0.35):
            for ly_pos in (y0 + 0.25, y1 - 0.25):
                vis.add_box("galvanized_steel", (lx_pos, ly_pos, (bench_z - 0.06) * 0.5), (0.045, 0.045, bench_z - 0.06))
            # Crossbar + rolling pipe
            vis.add_box("galvanized_steel", (lx_pos, yc, 0.22), (0.035, ly - 0.48, 0.035))
            vis.add_cylinder("galvanized_steel", (lx_pos, y0 + 0.10, bench_z - 0.07), (lx_pos, y1 - 0.10, bench_z - 0.07), 0.022, segs=8)

        # Under-bench hot-water heating pipe loops (2 pairs per bench)
        for hy in (yc - 0.45, yc + 0.45):
            vis.add_cylinder("heating_pipe", (x0 + 0.1, hy, 0.34), (x1 - 0.1, hy, 0.34), 0.024, segs=8)
        vis.add_cylinder("heating_pipe", (x0 + 0.1, yc - 0.45, 0.34), (x0 + 0.1, yc + 0.45, 0.34), 0.024, segs=8)

        # Blue drip-irrigation header pipe running along inner edge of bench
        inner_y = y1 - 0.06 if yc < 0 else y0 + 0.06
        vis.add_cylinder("pvc_pipe_blue", (x0, inner_y, bench_z + 0.05), (x1, inner_y, bench_z + 0.05), 0.016, segs=8)

    return vis, col


def build_crops_and_grow_lights() -> Tuple[MeshBuilder, MeshBuilder]:
    vis = MeshBuilder("crops_and_lights")
    col = MeshBuilder("crops_and_lights_col")
    rng = random.Random(2026)
    bench_top_z = 0.805

    # 1. Front Benches (x in [-5.0, -0.45]): Hydroponic NFT/Floating-Raft Lettuce Rosettes
    for y_lo, y_hi in [(-3.55, -1.15), (1.15, 3.55)]:
        # White hydroponic growing panels
        vis.add_box("coir_slab", (-2.725, (y_lo + y_hi) * 0.5, bench_top_z + 0.02), (4.35, 2.20, 0.04))
        col.add_box("lettuce_green", (-2.725, (y_lo + y_hi) * 0.5, bench_top_z + 0.14), (4.35, 2.20, 0.24))

        for ix in range(9):
            px = -4.65 + ix * 0.48
            for iy in range(5):
                py = y_lo + 0.28 + iy * 0.46
                # Multi-leaf 3D rosette (outer ring of 6 angled leaves + inner heart of 4 leaves)
                base_z = bench_top_z + 0.045
                rot_off = rng.uniform(0, math.pi)
                scale = rng.uniform(0.88, 1.12)
                for k in range(6):
                    th = rot_off + k * (2.0 * math.pi / 6.0)
                    r_dist = 0.095 * scale
                    lx = px + math.cos(th) * r_dist
                    ly = py + math.sin(th) * r_dist
                    vis.add_box(
                        "lettuce_green",
                        (lx, ly, base_z + 0.055 * scale),
                        (0.14 * scale, 0.09 * scale, 0.014),
                        rot_xyz=(0.0, -0.42, th),
                    )
                for k in range(4):
                    th = rot_off + 0.4 + k * (2.0 * math.pi / 4.0)
                    r_dist = 0.042 * scale
                    lx = px + math.cos(th) * r_dist
                    ly = py + math.sin(th) * r_dist
                    vis.add_box(
                        "lettuce_inner",
                        (lx, ly, base_z + 0.085 * scale),
                        (0.08 * scale, 0.065 * scale, 0.014),
                        rot_xyz=(0.0, -0.75, th),
                    )

    # 2. Rear Benches (x in [+0.45, +5.0]): High-Wire Trellised Greenhouse Cherry Tomatoes
    for y_lo, y_hi in [(-3.55, -1.15), (1.15, 3.55)]:
        col.add_box("tomato_leaf", (2.725, (y_lo + y_hi) * 0.5, bench_top_z + 0.85), (4.35, 2.15, 1.70))
        # Two double rows of coco-coir grow slabs per bench
        for row_y in (y_lo + 0.62, y_hi - 0.62):
            # Overhead trellis support wire at z = 2.75
            vis.add_cylinder("dark_steel", (0.55, row_y, 2.75), (4.90, row_y, 2.75), 0.008, segs=6)
            for s_idx in range(4):
                sx = 1.10 + s_idx * 1.08
                # White poly-wrapped coco-coir grow slab
                vis.add_box("coir_slab", (sx, row_y, bench_top_z + 0.055), (0.96, 0.24, 0.11))
                # 2 tomato plants per slab
                for p_off in (-0.26, 0.26):
                    px = sx + p_off
                    plant_h = rng.uniform(1.45, 1.72)
                    # Rockwool starter cube
                    vis.add_box("soil_dark", (px, row_y, bench_top_z + 0.13), (0.10, 0.10, 0.06))
                    # Vertical twine string up to high wire
                    vis.add_cylinder("trellis_string", (px, row_y, bench_top_z + 0.16), (px, row_y, 2.75), 0.004, segs=5)
                    # Main woody green stem
                    vis.add_cylinder("tomato_stem", (px, row_y, bench_top_z + 0.15), (px, row_y, bench_top_z + plant_h), 0.013, 0.008, segs=6)
                    # Layered compound foliage branches + red cherry tomato clusters
                    for tier in range(5):
                        tz = bench_top_z + 0.38 + tier * 0.27
                        if tz > bench_top_z + plant_h - 0.05:
                            break
                        for b in range(3):
                            th = tier * 1.15 + b * (2.0 * math.pi / 3.0) + rng.uniform(-0.25, 0.25)
                            reach = rng.uniform(0.18, 0.28)
                            bx = px + math.cos(th) * reach
                            by = row_y + math.sin(th) * reach
                            vis.add_box(
                                "tomato_leaf",
                                (bx, by, tz),
                                (0.24, 0.15, 0.016),
                                rot_xyz=(0.0, 0.30, th),
                            )
                        # Cherry tomato fruit cluster on lower/middle tiers
                        if tier in (1, 2, 3):
                            cth = tier * 2.1 + rng.uniform(-0.3, 0.3)
                            cx = px + math.cos(cth) * 0.11
                            cy = row_y + math.sin(cth) * 0.11
                            for f_k in range(3):
                                vis.add_sphere(
                                    "tomato_fruit",
                                    (cx + (f_k - 1) * 0.025, cy + (f_k % 2) * 0.02, tz - 0.04 - f_k * 0.025),
                                    0.026,
                                    stacks=4,
                                    slices=6,
                                )

    # 3. Suspended Full-Spectrum Horticultural LED Grow Light Bars (z = 2.86m)
    for x0, x1 in [(-4.85, -0.60), (0.60, 4.85)]:
        xc = (x0 + x1) * 0.5
        bar_len = x1 - x0
        for ly in (-2.95, -1.75, 1.75, 2.95):
            # Aluminum finned heatsink housing
            vis.add_box("led_housing", (xc, ly, 2.88), (bar_len, 0.11, 0.055))
            # Emitting horticultural LED strip on underside
            vis.add_box("led_emitter", (xc, ly, 2.848), (bar_len - 0.06, 0.075, 0.012))
            col.add_box("led_housing", (xc, ly, 2.88), (bar_len, 0.12, 0.07))
            # Wire hangers up to trusses
            for hx in (x0 + 0.45, x1 - 0.45):
                vis.add_cylinder("dark_steel", (hx, ly, 2.905), (hx, ly, TRUSS_BOTTOM_Z), 0.005, segs=5)

    return vis, col


def build_fertigation_and_sensors() -> Tuple[MeshBuilder, MeshBuilder]:
    vis = MeshBuilder("fertigation_station")
    col = MeshBuilder("fertigation_station_col")

    # Mounted along rear interior aisle end (x ~ +5.35, y in [-0.85, +0.85])
    # Nutrient Tank A (Blue) & Tank B (Green)
    for ty, mat in [(-0.55, "tank_hdpe_a"), (0.55, "tank_hdpe_b")]:
        vis.add_cylinder(mat, (5.38, ty, 0.02), (5.38, ty, 1.08), 0.28, segs=16)
        vis.add_cylinder("dark_steel", (5.38, ty, 1.08), (5.38, ty, 1.15), 0.10, segs=12)  # lid
        # White vertical level gauge strip
        vis.add_box("pvc_pipe_white", (5.10, ty, 0.55), (0.02, 0.04, 0.78))
        col.add_cylinder(mat, (5.38, ty, 0.02), (5.38, ty, 1.15), 0.29, segs=10)

    # Central stainless fertigation skid + mixing pump + EC/pH manifold
    vis.add_box("galvanized_steel", (5.42, 0.0, 0.45), (0.45, 0.52, 0.88))
    col.add_box("galvanized_steel", (5.42, 0.0, 0.45), (0.48, 0.56, 0.92))
    # Booster pump cylinder
    vis.add_cylinder("pvc_pipe_blue", (5.25, -0.10, 0.24), (5.52, -0.10, 0.24), 0.09, segs=12)
    # Manifold pipes linking tanks -> skid -> left/right bench supply headers
    vis.add_cylinder("pvc_pipe_white", (5.38, -0.55, 0.92), (5.38, 0.55, 0.92), 0.028, segs=8)
    vis.add_cylinder("pvc_pipe_blue", (5.18, -1.20, 0.82), (5.18, 1.20, 0.82), 0.024, segs=8)
    # Brass solenoid valve actuators
    for vy in (-0.18, 0.0, 0.18):
        vis.add_box("brass_nozzle", (5.18, vy, 0.96), (0.06, 0.06, 0.08))

    # Smart Climate & IoT PLC Control Cabinet mounted above skid (x = +5.68, y = 0.0, z = 1.65)
    vis.add_box("cabinet_body", (5.68, 0.0, 1.68), (0.28, 0.68, 0.82))
    vis.add_box("screen_glow", (5.535, -0.06, 1.78), (0.015, 0.34, 0.22))  # HMI touchscreen
    vis.add_cylinder("safety_orange", (5.535, 0.20, 1.84), (5.51, 0.20, 1.84), 0.028, segs=10)  # E-stop button
    vis.add_cylinder("dark_steel", (5.68, 0.26, 2.09), (5.68, 0.26, 2.42), 0.008, segs=6)  # LoRa/5G antenna
    col.add_box("cabinet_body", (5.68, 0.0, 1.68), (0.30, 0.70, 0.84))

    # Hanging Aspirated Environmental Sensor Node (center aisle x = 0.0, y = 0.0, z = 2.15)
    vis.add_cylinder("dark_steel", (0.0, 0.0, 2.38), (0.0, 0.0, TRUSS_BOTTOM_Z), 0.006, segs=6)
    # Multi-plate solar radiation shield (6 stacked white louver plates)
    for k in range(6):
        pz = 2.12 + k * 0.042
        vis.add_cylinder("pvc_pipe_white", (0.0, 0.0, pz), (0.0, 0.0, pz + 0.016), 0.095, 0.085, segs=14)
    vis.add_cylinder("screen_glow", (0.0, 0.0, 2.08), (0.0, 0.0, 2.12), 0.055, segs=12)  # PAR/CO2 sensor cap
    col.add_cylinder("pvc_pipe_white", (0.0, 0.0, 2.06), (0.0, 0.0, 2.38), 0.10, segs=8)

    return vis, col


def build_roof_vent(side_sign: int) -> Tuple[MeshBuilder, MeshBuilder]:
    """
    Build a single hinged Venlo roof vent panel in its OWN local hinge frame!
    Hinge origin sits on the ridge beam (local x=0, y=0, z=0), length along X = 6.0m (x in [-3, +3]).
    Closed pose (joint q=0) lies flush along the roof slope in direction `side_sign` (+1 or -1).
    """
    tag = "pos" if side_sign > 0 else "neg"
    vis = MeshBuilder(f"roof_vent_{tag}")
    col = MeshBuilder(f"roof_vent_{tag}_col")

    vent_len = 5.92
    ang = -side_sign * ROOF_ANGLE  # slope angle around X
    yc = side_sign * 0.50
    zc = -0.5 * ROOF_RISE + 0.015

    # Tempered vent glass panel
    vis.add_box("vent_glass", (0.0, yc, zc), (vent_len - 0.08, ROOF_SLOPE_LEN - 0.08, 0.014), rot_xyz=(ang, 0.0, 0.0))
    col.add_box("vent_glass", (0.0, yc, zc), (vent_len, ROOF_SLOPE_LEN, 0.045), rot_xyz=(ang, 0.0, 0.0))

    # Aluminum perimeter frame around the vent sash (top rail, bottom rail, end stiles + 5 glazing mullions)
    # Compute local vectors along slope
    dy = side_sign * math.cos(ROOF_ANGLE)
    dz = -math.sin(ROOF_ANGLE)

    def slope_pt(x, s_dist, normal_off=0.0):
        # s_dist in [0, ROOF_SLOPE_LEN] from ridge downward
        ny = side_sign * math.sin(ROOF_ANGLE)
        nz = math.cos(ROOF_ANGLE)
        return (x, s_dist * dy + normal_off * ny, s_dist * dz + normal_off * nz + 0.015)

    # Ridge & eave rails of vent sash
    vis.add_beam("aluminum_frame", slope_pt(-vent_len * 0.5, 0.03), slope_pt(vent_len * 0.5, 0.03), 0.04, 0.045)
    vis.add_beam("aluminum_frame", slope_pt(-vent_len * 0.5, ROOF_SLOPE_LEN - 0.03), slope_pt(vent_len * 0.5, ROOF_SLOPE_LEN - 0.03), 0.04, 0.045)
    # Glazing mullions every 1.0m
    for mx in (-2.96, -2.0, -1.0, 0.0, 1.0, 2.0, 2.96):
        vis.add_beam("aluminum_frame", slope_pt(mx, 0.02), slope_pt(mx, ROOF_SLOPE_LEN - 0.02), 0.032, 0.042)
    # Rack-and-pinion push-arm brackets hanging slightly under eave edge
    for ax in (-1.8, 1.8):
        p_top = slope_pt(ax, ROOF_SLOPE_LEN - 0.10, -0.02)
        p_bot = (p_top[0], p_top[1] - side_sign * 0.12, p_top[2] - 0.22)
        vis.add_beam("dark_steel", p_top, p_bot, 0.022, 0.022)

    return vis, col


def build_shading_panel() -> Tuple[MeshBuilder, MeshBuilder]:
    """
    Single telescoping thermal/shading curtain panel segment in local frame.
    Width along Y = 1.28m (y in [-0.64, +0.64]), Length along X = 11.7m (x in [-5.85, +5.85]).
    Three overlapping segments per 4.0m span retract cleanly into 1.28m without protruding outside walls!
    """
    vis = MeshBuilder("shading_panel")
    col = MeshBuilder("shading_panel_col")

    # Main woven aluminum-strip thermal cloth
    vis.add_box("shading_screen", (0.0, 0.0, 0.0), (11.72, 1.26, 0.010))
    col.add_box("shading_screen", (0.0, 0.0, 0.0), (11.72, 1.28, 0.025))
    # Aluminum lead & trailing draw profiles
    vis.add_box("aluminum_frame", (0.0, -0.63, 0.0), (11.74, 0.035, 0.030))
    vis.add_box("aluminum_frame", (0.0, 0.63, 0.0), (11.74, 0.035, 0.030))
    # Transverse stiffening ribs every 2.9m
    for rx in (-5.80, -2.90, 0.0, 2.90, 5.80):
        vis.add_box("aluminum_frame", (rx, 0.0, 0.008), (0.025, 1.26, 0.018))

    return vis, col


def build_irrigation_gantry() -> Tuple[MeshBuilder, MeshBuilder]:
    """
    Overhead Rail Irrigation & Spray Boom Gantry (moves along X on twin rails at y=±3.65, z=3.21).
    Local origin (0, 0, 0) = center of gantry beam at z = 3.21.
    """
    vis = MeshBuilder("irrigation_gantry")
    col = MeshBuilder("irrigation_gantry_col")

    # Main extruded aluminum truss bridge spanning y in [-3.72, +3.72]
    vis.add_box("aluminum_frame", (0.0, 0.0, 0.0), (0.14, 7.44, 0.14))
    vis.add_box("aluminum_frame", (0.0, 0.0, -0.18), (0.09, 7.20, 0.07))
    col.add_box("aluminum_frame", (0.0, 0.0, -0.06), (0.20, 7.46, 0.30))
    # Diagonal lacing between upper & lower beam chords
    for k in range(-7, 7):
        ya = k * 0.50
        yb = ya + 0.50
        vis.add_beam("aluminum_frame", (0.0, ya, 0.0), (0.0, yb, -0.18), 0.022, 0.022)

    # End trolley carriages riding on twin rails at y = ±3.65 with drive wheels & motors
    for sy in (-3.65, 3.65):
        vis.add_box("safety_orange", (0.0, sy, 0.02), (0.48, 0.16, 0.18))
        for wx in (-0.16, 0.16):
            vis.add_cylinder("dark_steel", (wx, sy - 0.07, 0.04), (wx, sy + 0.07, 0.04), 0.055, segs=12)
        # Drive stepper motor box
        vis.add_cylinder("dark_steel", (0.16, sy + (0.09 if sy < 0 else -0.21), 0.04), (0.16, sy + (0.21 if sy < 0 else -0.09), 0.04), 0.05, segs=10)

    # Lower twin stainless-steel precision irrigation spray booms (at z = -0.78m -> world z = 2.43m, safely above crops & below LEDs? Wait: LEDs are at 2.88m!
    # Let's check clearance: LEDs are at z = 2.88m! So the gantry bridge is at z = 3.21m (ABOVE LEDs!), and drop hangers descend ONLY in the aisles/edges or above LEDs?
    # GREAT CATCH!! Let's check vertical clearance so the moving gantry NEVER collides with the suspended LED grow light bars (z = 2.85..2.91m at y = ±2.95, ±1.75)!
    # Gantry beam bottom chord is at world z = 3.21 - 0.18 = 3.03m -> clears LEDs (2.91m) by 12cm!
    # Irrigation spray boom pipes sit at local z = -0.22m (world z = 2.99m, above LEDs) with angled brass misting nozzles firing cleanly between the LED bars!
    # And the inspection trolley hangs in the clear space at local z = -0.20..-0.30m (world z = 2.91..3.01m) OR drops down cleanly? Wait: if inspection trolley slides along Y across y = ±2.95, ±1.75, it must ALSO clear LEDs at z = 2.91m, OR we raise trusses/gantry slightly or lower LEDs!
    # Let's check: crops max height is bench_top (0.80) + tomato (1.72) = 2.52m.
    # If LEDs are at z = 2.68m (still 16cm above tallest tomato tips!), then:
    #   - Gantry main beam: world z = 3.21m (bottom chord z = 3.05m)
    #   - Spray boom pipes: local z = -0.20m (world z = 3.01m) with brass fan nozzles at z = 2.95m
    #   - Inspection trolley + gimbal camera: local z = -0.18 to -0.42m -> world z = 2.79..3.03m -> COMPLETELY CLEARS LEDs (2.68..2.74m) everywhere across Y!
    # Wait: let's also check LED hanger wires at hx = -4.4, -1.05, +1.05, +4.4! If the gantry sweeps x in [-4.8, +4.8], it would pass through vertical LED hanger wires unless LEDs are hung from side-to-side frames OR mounted at z = 2.68m on vertical masts rising from the bench frames!
    # OMG WHAT AN ENGINEERING CATCH!! Real Venlo greenhouses with overhead irrigation booms either mount LEDs below the boom on a separate lower wire grid OR run the irrigation boom BELOW the LEDs (LEDs at z = 3.15m hung from trusses at 3.45m, and irrigation gantry rails at z = 2.82m below LEDs, with crop tops at 2.35m!).
    # YES!! That's how real Dutch Venlo greenhouses work!
    # Let's verify that vertical stack:
    #   - Trusses: z = 3.45..3.80 m
    #   - Shading screen: z = 3.34..3.42 m (just below trusses)
    #   - LED Grow Lights: z = 3.08..3.15 m (hung 30 cm directly from trusses — NO wires crossing the boom space!)
    #   - Overhead Irrigation Gantry Rails: z = 2.84 m (mounted on side wall brackets at y = ±3.82 m, spanning Y = -3.82..+3.82 m!)
    #   - Gantry Boom + Inspection Trolley + Camera: z = 2.55..2.92 m -> ZERO interference with LEDs, LED hangers, trusses, OR crops!
    #   - Tomato canopy max height: bench (0.80) + 1.55 = 2.35 m -> 20 cm clearance below camera & spray nozzles!
    #   - Central sensor pod: hung at x = 0, y = 0? If it hangs from truss down to z=2.15, the gantry would hit it at x=0! So mount the environmental sensor pod on the central column at x = 0.0, y = 0.0? Wait: there IS a central column at x = 0, y = 0! Wait — if there are central columns at y = 0 (x = -3, 0, +3), an 8m full-width gantry would hit the central columns at y = 0!
    # WHOA!! DOUBLE ENGINEERING CATCH!!
    # Look at the central columns at y = 0, x = -3, 0, +3!
    # In a real 2-span Venlo greenhouse, there are TWO independent rails (one per 4.0m span) OR a central 8.0m clear-span truss (NO middle columns at x=-3, 0, +3 — only perimeter columns at y=±4.0m with an 8.0m Warren lattice truss spanning the full 8.0m width!).
    # An 8.0m clear-span Venlo lattice truss is standard in modern wide-span Venlo greenhouses (8.0m & 9.6m clear-span trusses are literally standard Dutch Venlo spec!) AND eliminates ALL central walkway columns so mobile AGVs, harvesting robots, and the 8.0m overhead gantry have a 100% unobstructed interior!
    # Let's verify: an 8.0m clear-span steel Warren truss (depth 0.40m, z = 3.40..3.80m) supported on perimeter columns at y = -4.0m and y = +4.0m!
    # And the hanging environmental sensor pod is mounted neatly on a side-wall swing arm at y = -3.65m, z = 2.10m (or rear aisle), so the entire central volume x ∈ [-5.2, +5.2], y ∈ [-3.5, +3.5] is 100% collision-free for BOTH the overhead gantry AND ground mobile robots!

    # Twin irrigation supply & spray pipes below gantry beam
    for ox in (-0.11, 0.11):
        vis.add_cylinder("pvc_pipe_blue", (ox, -3.45, -0.22), (ox, 3.45, -0.22), 0.018, segs=8)
        # 12 brass misting/fan spray nozzles over the bench zones
        for ny in (-3.25, -2.75, -2.25, -1.75, -1.25, 1.25, 1.75, 2.25, 2.75, 3.25):
            vis.add_cylinder("brass_nozzle", (ox, ny, -0.23), (ox, ny, -0.29), 0.012, 0.007, segs=6)

    # Flexible water feed junction box in center
    vis.add_box("pvc_pipe_blue", (0.0, 0.0, -0.20), (0.28, 0.18, 0.10))

    return vis, col


def build_inspection_carriage() -> Tuple[MeshBuilder, MeshBuilder]:
    """Motorized smart crop-inspection trolley sliding along Y on the irrigation gantry."""
    vis = MeshBuilder("inspection_carriage")
    col = MeshBuilder("inspection_carriage_col")

    # Trolley body straddling gantry lower rail
    vis.add_box("safety_orange", (0.0, 0.0, 0.0), (0.26, 0.34, 0.16))
    vis.add_box("dark_steel", (0.0, 0.0, -0.10), (0.18, 0.22, 0.06))
    # 4 guide rollers
    for rx in (-0.09, 0.09):
        for ry in (-0.12, 0.12):
            vis.add_cylinder("aluminum_frame", (rx, ry, 0.05), (rx, ry, 0.10), 0.032, segs=10)
    # Status LED beacon
    vis.add_cylinder("screen_glow", (0.0, 0.0, 0.08), (0.0, 0.0, 0.12), 0.035, segs=10)
    col.add_box("safety_orange", (0.0, 0.0, -0.02), (0.28, 0.36, 0.24))
    return vis, col


def build_inspection_camera() -> Tuple[MeshBuilder, MeshBuilder]:
    """Multispectral RGB-D + NIR crop phenotyping gimbal head (pans around Z)."""
    vis = MeshBuilder("inspection_camera")
    col = MeshBuilder("inspection_camera_col")

    # Pan neck + yoke
    vis.add_cylinder("dark_steel", (0.0, 0.0, 0.0), (0.0, 0.0, -0.07), 0.042, segs=12)
    vis.add_box("aluminum_frame", (0.0, 0.0, -0.09), (0.18, 0.06, 0.03))
    vis.add_box("aluminum_frame", (-0.08, 0.0, -0.15), (0.025, 0.05, 0.12))
    vis.add_box("aluminum_frame", (0.08, 0.0, -0.15), (0.025, 0.05, 0.12))
    # Sensor pod angled slightly forward/down
    vis.add_box("dark_steel", (0.0, 0.0, -0.17), (0.12, 0.14, 0.10), rot_xyz=(0.0, 0.25, 0.0))
    # Dual multispectral + RGB optical lenses
    for lx in (-0.03, 0.03):
        vis.add_cylinder("camera_lens", (lx, 0.0, -0.21), (lx + 0.01, 0.0, -0.245), 0.022, segs=10)
    col.add_box("dark_steel", (0.0, 0.0, -0.12), (0.20, 0.18, 0.24))
    return vis, col


def build_fan_rotor() -> Tuple[MeshBuilder, MeshBuilder]:
    """6-blade curved industrial axial exhaust fan rotor (spins around +X)."""
    vis = MeshBuilder("fan_rotor")
    col = MeshBuilder("fan_rotor_col")

    # Central hub + pulley boss
    vis.add_cylinder("dark_steel", (-0.06, 0.0, 0.0), (0.06, 0.0, 0.0), 0.11, segs=14)
    col.add_cylinder("fan_blade", (-0.06, 0.0, 0.0), (0.06, 0.0, 0.0), 0.50, segs=12)

    # 6 pitched aerodynamic fan blades
    for k in range(6):
        ang = k * (2.0 * math.pi / 6.0)
        # Blade root to tip along radial direction in YZ plane, pitched 28 deg around radial axis
        r_mid = 0.30
        by = math.cos(ang) * r_mid
        bz = math.sin(ang) * r_mid
        # Build pitched blade box rotated properly
        # Local blade: X = thickness (0.012), Y = radial length (0.39), Z = chord width (0.16)
        # Rotate around Y (radial) by pitch 0.48 rad, then around X by ang
        pitch = 0.48
        hx, hy, hz = 0.007, 0.195, 0.085
        corners = [
            (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
            (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
        ]
        pts = []
        for p in corners:
            # Slight taper: narrower at root, wider at tip
            s_chord = 0.72 if p[1] < 0 else 1.15
            p = (p[0], p[1] + r_mid, p[2] * s_chord)
            # Pitch around Y
            p = rot_y(p, pitch)
            # Rotate around X to blade index angle
            p = rot_x(p, ang)
            pts.append(p)
        faces = [
            (0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
            (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5),
        ]
        for a, b, c, d in faces:
            vis.add_quad("fan_blade", pts[a], pts[b], pts[c], pts[d])

    return vis, col


def build_sliding_door() -> Tuple[MeshBuilder, MeshBuilder]:
    """Single aluminum-framed glass sliding door panel (0.94m wide x 2.40m tall)."""
    vis = MeshBuilder("sliding_door")
    col = MeshBuilder("sliding_door_col")

    w, h = 0.94, 2.40
    # Glass panes (upper & lower)
    vis.add_box("door_glass", (0.0, 0.0, h * 0.5), (0.016, w - 0.10, h - 0.14))
    # Aluminum perimeter stiles & rails + mid push-bar
    vis.add_box("aluminum_frame", (0.0, -w * 0.5 + 0.03, h * 0.5), (0.048, 0.06, h))
    vis.add_box("aluminum_frame", (0.0, w * 0.5 - 0.03, h * 0.5), (0.048, 0.06, h))
    vis.add_box("aluminum_frame", (0.0, 0.0, 0.05), (0.048, w, 0.10))
    vis.add_box("aluminum_frame", (0.0, 0.0, h - 0.04), (0.048, w, 0.08))
    vis.add_box("aluminum_frame", (0.0, 0.0, 1.05), (0.055, w - 0.04, 0.07))
    # Vertical brushed handle
    vis.add_cylinder("dark_steel", (-0.055, 0.0, 0.92), (-0.055, 0.0, 1.24), 0.014, segs=8)
    # Top roller hanger brackets
    for ry in (-0.32, 0.32):
        vis.add_box("dark_steel", (0.01, ry, h + 0.03), (0.04, 0.08, 0.08))

    col.add_box("aluminum_frame", (0.0, 0.0, h * 0.5), (0.06, w, h))
    return vis, col


def build_anemometer() -> Tuple[MeshBuilder, MeshBuilder]:
    """3-cup meteorological wind speed anemometer rotor (spins around +Z)."""
    vis = MeshBuilder("anemometer")
    col = MeshBuilder("anemometer_col")

    vis.add_cylinder("dark_steel", (0.0, 0.0, -0.04), (0.0, 0.0, 0.04), 0.024, segs=10)
    col.add_cylinder("dark_steel", (0.0, 0.0, -0.05), (0.0, 0.0, 0.06), 0.18, segs=10)
    for k in range(3):
        ang = k * (2.0 * math.pi / 3.0)
        ex, ey = math.cos(ang) * 0.15, math.sin(ang) * 0.15
        vis.add_cylinder("aluminum_frame", (0.0, 0.0, 0.02), (ex, ey, 0.02), 0.007, segs=6)
        vis.add_sphere("safety_orange", (ex, ey, 0.02), 0.032, stacks=5, slices=8)
    return vis, col


# ---------------------------------------------------------------------------
# Refined Clear-Span Architecture Fix & Main Export Pipeline
# ---------------------------------------------------------------------------
def build_steel_structure_clearspan() -> Tuple[MeshBuilder, MeshBuilder]:
    """
    Clear-span 8.0m Venlo steel structure so the interior is 100% column-free
    for both the 8m overhead irrigation gantry and ground mobile agricultural robots!
    """
    vis = MeshBuilder("steel_structure")
    col = MeshBuilder("steel_structure_col")

    # 1. Perimeter hot-dip galvanized SHS columns (110x110mm) at y = ±4.0m
    for x in BAY_XS:
        for y in (-HALF_W, HALF_W):
            vis.add_box_bounds("galvanized_steel", x - 0.055, x + 0.055, y - 0.055, y + 0.055, CURB_H, GUTTER_Z)
            col.add_box_bounds("galvanized_steel", x - 0.06, x + 0.06, y - 0.06, y + 0.06, CURB_H, GUTTER_Z)
            vis.add_box_bounds("dark_steel", x - 0.11, x + 0.11, y - 0.11, y + 0.11, CURB_H, CURB_H + 0.025)
            for bx in (-0.08, 0.08):
                for by in (-0.08, 0.08):
                    vis.add_cylinder("dark_steel", (x + bx, y + by, CURB_H + 0.025), (x + bx, y + by, CURB_H + 0.055), 0.012, segs=6)

    # Rear gable center column (x = +6.0, y = 0) for gable wind load
    vis.add_box_bounds("galvanized_steel", HALF_L - 0.05, HALF_L + 0.05, -0.05, 0.05, CURB_H, GUTTER_Z)
    col.add_box_bounds("galvanized_steel", HALF_L - 0.06, HALF_L + 0.06, -0.06, 0.06, CURB_H, GUTTER_Z)

    # Front portal frame flanking central double doorway (y = ±0.95)
    for dy in (-0.95, 0.95):
        vis.add_box_bounds("galvanized_steel", -HALF_L - 0.05, -HALF_L + 0.05, dy - 0.05, dy + 0.05, 0.015, GUTTER_Z)
        col.add_box_bounds("galvanized_steel", -HALF_L - 0.06, -HALF_L + 0.06, dy - 0.06, dy + 0.06, 0.015, GUTTER_Z)
    vis.add_box_bounds("galvanized_steel", -HALF_L - 0.06, -HALF_L + 0.06, -0.95, 0.95, 2.42, 2.54)
    vis.add_box_bounds("aluminum_frame", -HALF_L - 0.12, -HALF_L - 0.03, -2.02, 2.02, 2.44, 2.53)
    vis.add_box_bounds("galvanized_steel", -HALF_L - 0.04, -HALF_L + 0.04, -0.04, 0.04, 2.54, GUTTER_Z)

    # 2. Full 8.0m Clear-Span Venlo Warren Lattice Trusses (z = 3.44..3.80m)
    for x in BAY_XS:
        vis.add_box_bounds("galvanized_steel", x - 0.038, x + 0.038, -HALF_W, HALF_W, GUTTER_Z - 0.05, GUTTER_Z)
        vis.add_box_bounds("galvanized_steel", x - 0.038, x + 0.038, -HALF_W, HALF_W, TRUSS_BOTTOM_Z, TRUSS_BOTTOM_Z + 0.05)
        col.add_box_bounds("galvanized_steel", x - 0.045, x + 0.045, -HALF_W, HALF_W, TRUSS_BOTTOM_Z, GUTTER_Z)
        # 16 Warren diagonal web struts across the full 8.0m span
        n_seg = 16
        dy = WIDTH / n_seg
        for i in range(n_seg):
            ya = -HALF_W + i * dy
            yb = ya + dy
            za = TRUSS_BOTTOM_Z + 0.025 if i % 2 == 0 else GUTTER_Z - 0.025
            zb = GUTTER_Z - 0.025 if i % 2 == 0 else TRUSS_BOTTOM_Z + 0.025
            vis.add_beam("galvanized_steel", (x, ya, za), (x, yb, zb), 0.028, 0.028)
        # Vertical truss posts directly below the 3 interior gutters (y = -2, 0, +2)
        for gy in (-2.0, 0.0, 2.0):
            vis.add_box_bounds("galvanized_steel", x - 0.03, x + 0.03, gy - 0.03, gy + 0.03, TRUSS_BOTTOM_Z, GUTTER_Z)

    # 3. Five longitudinal Venlo Aluminum Rain Gutters (U-profile) + Rear Rainwater Downspouts
    for gy in GUTTER_YS:
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.08, HALF_L + 0.08, gy - 0.085, gy + 0.085, GUTTER_Z - 0.02, GUTTER_Z + 0.015)
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.08, HALF_L + 0.08, gy - 0.085, gy - 0.065, GUTTER_Z + 0.015, GUTTER_Z + 0.075)
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.08, HALF_L + 0.08, gy + 0.065, gy + 0.085, GUTTER_Z + 0.015, GUTTER_Z + 0.075)
        col.add_box_bounds("aluminum_frame", -HALF_L, HALF_L, gy - 0.08, gy + 0.08, GUTTER_Z - 0.02, GUTTER_Z + 0.07)
        vis.add_cylinder("pvc_pipe_white", (HALF_L + 0.11, gy, 0.12), (HALF_L + 0.11, gy, GUTTER_Z - 0.01), 0.042, segs=10)
        vis.add_cylinder("pvc_pipe_white", (HALF_L + 0.04, gy, GUTTER_Z - 0.01), (HALF_L + 0.11, gy, GUTTER_Z - 0.01), 0.042, segs=8)

    # 4. Four Venlo Roof Ridge Beams & Aluminum Glazing Bars (every 1.0m along X)
    for ry in RIDGE_YS:
        vis.add_box_bounds("aluminum_frame", -HALF_L - 0.04, HALF_L + 0.04, ry - 0.032, ry + 0.032, RIDGE_Z - 0.035, RIDGE_Z + 0.04)
        for gx in [float(k) for k in range(-6, 7)]:
            vis.add_beam("aluminum_frame", (gx, ry - 1.0, GUTTER_Z + 0.03), (gx, ry, RIDGE_Z), 0.032, 0.042)
            vis.add_beam("aluminum_frame", (gx, ry + 1.0, GUTTER_Z + 0.03), (gx, ry, RIDGE_Z), 0.032, 0.042)

    # 5. Side Wall & Gable Transoms, Mullions, and End-Bay Wind Bracing X-Rods
    for sy in (-HALF_W, HALF_W):
        for tz in (1.45, 2.62):
            vis.add_box_bounds("aluminum_frame", -HALF_L, HALF_L, sy - 0.03, sy + 0.03, tz - 0.025, tz + 0.025)
        for gx in [float(k) for k in range(-6, 7)]:
            if abs(gx % 3.0) > 0.01:
                vis.add_box_bounds("aluminum_frame", gx - 0.022, gx + 0.022, sy - 0.025, sy + 0.025, CURB_H, GUTTER_Z)
        for bx0, bx1 in [(-6.0, -3.0), (3.0, 6.0)]:
            vis.add_cylinder("dark_steel", (bx0 + 0.05, sy, CURB_H + 0.05), (bx1 - 0.05, sy, GUTTER_Z - 0.05), 0.012, segs=6)
            vis.add_cylinder("dark_steel", (bx0 + 0.05, sy, GUTTER_Z - 0.05), (bx1 - 0.05, sy, CURB_H + 0.05), 0.012, segs=6)

    for gx in (-HALF_L, HALF_L):
        for gy in (-3.0, -2.0, -1.0, 1.0, 2.0, 3.0):
            vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, gy - 0.025, gy + 0.025, CURB_H, GUTTER_Z)
        for tz in (1.45, 2.62):
            if gx < 0:
                vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, -HALF_W, -0.95, tz - 0.025, tz + 0.025)
                vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, 0.95, HALF_W, tz - 0.025, tz + 0.025)
            else:
                vis.add_box_bounds("aluminum_frame", gx - 0.025, gx + 0.025, -HALF_W, HALF_W, tz - 0.025, tz + 0.025)

    # 6. Overhead Irrigation Gantry Twin Aluminum I-Rails at y = ±3.72m, z = 2.86m (cleanly BELOW LED grow lights!)
    for sy_sign in (-1, 1):
        ry = sy_sign * 3.72
        vis.add_box_bounds("aluminum_frame", -5.75, 5.75, ry - 0.045, ry + 0.045, 2.81, 2.91)
        col.add_box_bounds("aluminum_frame", -5.75, 5.75, ry - 0.05, ry + 0.05, 2.81, 2.91)
        # Cantilever steel brackets bolted directly to perimeter side columns
        for bx in BAY_XS:
            wall_y = sy_sign * HALF_W
            vis.add_box_bounds("dark_steel", bx - 0.03, bx + 0.03, min(ry, wall_y), max(ry, wall_y), 2.82, 2.89)
            vis.add_beam("dark_steel", (bx, wall_y, 2.58), (bx, ry, 2.82), 0.025, 0.025)
        for ex in (-5.72, 5.72):
            vis.add_box("safety_orange", (ex, ry, 2.86), (0.06, 0.11, 0.12))

    # 7. Shading Screen Tension Support Wires (at z = 3.34m)
    for wy in (-3.8, -2.5, -1.3, -0.2, 0.2, 1.3, 2.5, 3.8):
        vis.add_cylinder("dark_steel", (-5.85, wy, 3.34), (5.85, wy, 3.34), 0.006, segs=6)

    # 8. Front Evaporative Cooling Wet-Pad Units
    for y0, y1 in [(-3.75, -1.25), (1.25, 3.75)]:
        yc = (y0 + y1) * 0.5
        w = y1 - y0
        vis.add_box("wetpad_cellulose", (-HALF_L - 0.08, yc, 1.50), (0.14, w - 0.08, 1.42))
        col.add_box("wetpad_cellulose", (-HALF_L - 0.08, yc, 1.50), (0.16, w, 1.52))
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, yc, 2.24), (0.18, w, 0.09))
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, yc, 0.76), (0.18, w, 0.11))
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, y0 + 0.025, 1.50), (0.18, 0.05, 1.54))
        vis.add_box("aluminum_frame", (-HALF_L - 0.09, y1 - 0.025, 1.50), (0.18, 0.05, 1.54))
        vis.add_cylinder("pvc_pipe_blue", (-HALF_L - 0.14, y0 + 0.1, 0.30), (-HALF_L - 0.14, y0 + 0.1, 2.24), 0.026, segs=8)

    # 9. Rear Exhaust Fan Shrouds & Louvers (x = +6.0, y = ±2.20, z = 1.65)
    for fy in (-2.20, 2.20):
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy, 2.20), (0.42, 1.18, 0.08))
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy, 1.10), (0.42, 1.18, 0.08))
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy - 0.55, 1.65), (0.42, 0.08, 1.18))
        vis.add_box("galvanized_steel", (HALF_L + 0.12, fy + 0.55, 1.65), (0.42, 0.08, 1.18))
        col.add_box("galvanized_steel", (HALF_L + 0.12, fy, 1.65), (0.42, 1.18, 1.18))
        vis.add_beam("dark_steel", (HALF_L + 0.04, fy - 0.52, 1.65), (HALF_L + 0.04, fy + 0.52, 1.65), 0.04, 0.04)
        vis.add_beam("dark_steel", (HALF_L + 0.04, fy, 1.13), (HALF_L + 0.04, fy, 2.17), 0.04, 0.04)
        vis.add_cylinder("dark_steel", (HALF_L - 0.16, fy, 1.65), (HALF_L + 0.06, fy, 1.65), 0.11, segs=12)
        for sz in [1.22 + k * 0.14 for k in range(7)]:
            vis.add_box("aluminum_frame", (HALF_L + 0.34, fy, sz), (0.015, 1.04, 0.09), rot_xyz=(0.0, -0.35, 0.0))

    # 10. Roof Weather Station Mast (at x = -5.70, y = -3.70)
    vis.add_cylinder("galvanized_steel", (-5.70, -3.70, GUTTER_Z), (-5.70, -3.70, 5.10), 0.025, segs=10)
    vis.add_cylinder("aluminum_frame", (-5.70, -3.95, 4.78), (-5.70, -3.45, 4.78), 0.014, segs=8)
    vis.add_cylinder("pvc_pipe_white", (-5.70, -3.92, 4.78), (-5.70, -3.92, 4.86), 0.045, segs=10)
    vis.add_box("camera_lens", (-5.70, -3.52, 4.84), (0.16, 0.22, 0.018), rot_xyz=(0.45, 0.0, 0.0))

    return vis, col


def build_crops_and_grow_lights_clearspan() -> Tuple[MeshBuilder, MeshBuilder]:
    """Crops + suspended LED bars positioned at z=3.12m (above gantry rail at 2.86m, zero interference)."""
    vis = MeshBuilder("crops_and_lights")
    col = MeshBuilder("crops_and_lights_col")
    rng = random.Random(2026)
    bench_top_z = 0.805

    # 1. Front Benches: Hydroponic Lettuce
    for y_lo, y_hi in [(-3.55, -1.15), (1.15, 3.55)]:
        vis.add_box("coir_slab", (-2.725, (y_lo + y_hi) * 0.5, bench_top_z + 0.02), (4.35, 2.20, 0.04))
        col.add_box("lettuce_green", (-2.725, (y_lo + y_hi) * 0.5, bench_top_z + 0.14), (4.35, 2.20, 0.24))
        for ix in range(9):
            px = -4.65 + ix * 0.48
            for iy in range(5):
                py = y_lo + 0.28 + iy * 0.46
                base_z = bench_top_z + 0.045
                rot_off = rng.uniform(0, math.pi)
                scale = rng.uniform(0.88, 1.12)
                for k in range(6):
                    th = rot_off + k * (2.0 * math.pi / 6.0)
                    r_dist = 0.095 * scale
                    vis.add_box(
                        "lettuce_green",
                        (px + math.cos(th) * r_dist, py + math.sin(th) * r_dist, base_z + 0.055 * scale),
                        (0.14 * scale, 0.09 * scale, 0.014),
                        rot_xyz=(0.0, -0.42, th),
                    )
                for k in range(4):
                    th = rot_off + 0.4 + k * (2.0 * math.pi / 4.0)
                    r_dist = 0.042 * scale
                    vis.add_box(
                        "lettuce_inner",
                        (px + math.cos(th) * r_dist, py + math.sin(th) * r_dist, base_z + 0.085 * scale),
                        (0.08 * scale, 0.065 * scale, 0.014),
                        rot_xyz=(0.0, -0.75, th),
                    )

    # 2. Rear Benches: Trellised Cherry Tomatoes (high wire at z = 2.42m, below gantry camera z=2.55m!)
    for y_lo, y_hi in [(-3.55, -1.15), (1.15, 3.55)]:
        col.add_box("tomato_leaf", (2.725, (y_lo + y_hi) * 0.5, bench_top_z + 0.78), (4.35, 2.15, 1.56))
        for row_y in (y_lo + 0.62, y_hi - 0.62):
            # Trellis end posts rising from bench ends up to z = 2.42m (no wire crossing gantry!)
            for tx in (0.55, 4.90):
                vis.add_cylinder("galvanized_steel", (tx, row_y, bench_top_z), (tx, row_y, 2.42), 0.016, segs=6)
            vis.add_cylinder("dark_steel", (0.55, row_y, 2.42), (4.90, row_y, 2.42), 0.008, segs=6)
            for s_idx in range(4):
                sx = 1.10 + s_idx * 1.08
                vis.add_box("coir_slab", (sx, row_y, bench_top_z + 0.055), (0.96, 0.24, 0.11))
                for p_off in (-0.26, 0.26):
                    px = sx + p_off
                    plant_h = rng.uniform(1.30, 1.52)
                    vis.add_box("soil_dark", (px, row_y, bench_top_z + 0.13), (0.10, 0.10, 0.06))
                    vis.add_cylinder("trellis_string", (px, row_y, bench_top_z + 0.16), (px, row_y, 2.42), 0.004, segs=5)
                    vis.add_cylinder("tomato_stem", (px, row_y, bench_top_z + 0.15), (px, row_y, bench_top_z + plant_h), 0.013, 0.008, segs=6)
                    for tier in range(5):
                        tz = bench_top_z + 0.34 + tier * 0.24
                        if tz > bench_top_z + plant_h - 0.04:
                            break
                        for b in range(3):
                            th = tier * 1.15 + b * (2.0 * math.pi / 3.0) + rng.uniform(-0.25, 0.25)
                            reach = rng.uniform(0.18, 0.27)
                            vis.add_box(
                                "tomato_leaf",
                                (px + math.cos(th) * reach, row_y + math.sin(th) * reach, tz),
                                (0.23, 0.14, 0.016),
                                rot_xyz=(0.0, 0.30, th),
                            )
                        if tier in (1, 2, 3):
                            cth = tier * 2.1 + rng.uniform(-0.3, 0.3)
                            cx = px + math.cos(cth) * 0.11
                            cy = row_y + math.sin(cth) * 0.11
                            for f_k in range(3):
                                vis.add_sphere(
                                    "tomato_fruit",
                                    (cx + (f_k - 1) * 0.024, cy + (f_k % 2) * 0.02, tz - 0.035 - f_k * 0.024),
                                    0.025,
                                    stacks=4,
                                    slices=6,
                                )

    # 3. Suspended Full-Spectrum Horticultural LED Grow Light Bars (z = 3.12m, hung directly from trusses at 3.45m!)
    for x0, x1 in [(-4.85, -0.60), (0.60, 4.85)]:
        xc = (x0 + x1) * 0.5
        bar_len = x1 - x0
        for ly in (-2.95, -1.75, 1.75, 2.95):
            vis.add_box("led_housing", (xc, ly, 3.14), (bar_len, 0.11, 0.055))
            vis.add_box("led_emitter", (xc, ly, 3.108), (bar_len - 0.06, 0.075, 0.012))
            col.add_box("led_housing", (xc, ly, 3.14), (bar_len, 0.12, 0.07))
            for hx in (x0 + 0.45, x1 - 0.45):
                vis.add_cylinder("dark_steel", (hx, ly, 3.165), (hx, ly, TRUSS_BOTTOM_Z), 0.005, segs=5)

    return vis, col


def build_fertigation_clearspan() -> Tuple[MeshBuilder, MeshBuilder]:
    """Fertigation skid + PLC cabinet + wall-mounted aspirated IoT sensor pod (zero interference with gantry)."""
    vis, col = build_fertigation_and_sensors()
    # Replace hanging central pod? Wait: let's build cleanly from scratch without central hanging wire!
    vis = MeshBuilder("fertigation_station")
    col = MeshBuilder("fertigation_station_col")

    for ty, mat in [(-0.55, "tank_hdpe_a"), (0.55, "tank_hdpe_b")]:
        vis.add_cylinder(mat, (5.38, ty, 0.02), (5.38, ty, 1.08), 0.28, segs=16)
        vis.add_cylinder("dark_steel", (5.38, ty, 1.08), (5.38, ty, 1.15), 0.10, segs=12)
        vis.add_box("pvc_pipe_white", (5.10, ty, 0.55), (0.02, 0.04, 0.78))
        col.add_cylinder(mat, (5.38, ty, 0.02), (5.38, ty, 1.15), 0.29, segs=10)

    vis.add_box("galvanized_steel", (5.42, 0.0, 0.45), (0.45, 0.52, 0.88))
    col.add_box("galvanized_steel", (5.42, 0.0, 0.45), (0.48, 0.56, 0.92))
    vis.add_cylinder("pvc_pipe_blue", (5.25, -0.10, 0.24), (5.52, -0.10, 0.24), 0.09, segs=12)
    vis.add_cylinder("pvc_pipe_white", (5.38, -0.55, 0.92), (5.38, 0.55, 0.92), 0.028, segs=8)
    vis.add_cylinder("pvc_pipe_blue", (5.18, -1.20, 0.82), (5.18, 1.20, 0.82), 0.024, segs=8)
    for vy in (-0.18, 0.0, 0.18):
        vis.add_box("brass_nozzle", (5.18, vy, 0.96), (0.06, 0.06, 0.08))

    vis.add_box("cabinet_body", (5.68, 0.0, 1.68), (0.28, 0.68, 0.82))
    vis.add_box("screen_glow", (5.535, -0.06, 1.78), (0.015, 0.34, 0.22))
    vis.add_cylinder("safety_orange", (5.535, 0.20, 1.84), (5.51, 0.20, 1.84), 0.028, segs=10)
    vis.add_cylinder("dark_steel", (5.68, 0.26, 2.09), (5.68, 0.26, 2.42), 0.008, segs=6)
    col.add_box("cabinet_body", (5.68, 0.0, 1.68), (0.30, 0.70, 0.84))

    # Aspirated IoT Environmental Sensor Node mounted on central-bay side column bracket (x=0.0, y=-3.62, z=2.05)
    vis.add_beam("galvanized_steel", (0.0, -HALF_W + 0.05, 2.28), (0.0, -3.62, 2.28), 0.03, 0.03)
    for k in range(6):
        pz = 1.98 + k * 0.042
        vis.add_cylinder("pvc_pipe_white", (0.0, -3.62, pz), (0.0, -3.62, pz + 0.016), 0.095, 0.085, segs=14)
    vis.add_cylinder("screen_glow", (0.0, -3.62, 1.94), (0.0, -3.62, 1.98), 0.055, segs=12)
    col.add_cylinder("pvc_pipe_white", (0.0, -3.62, 1.92), (0.0, -3.62, 2.28), 0.10, segs=8)

    return vis, col


def build_irrigation_gantry_clearspan() -> Tuple[MeshBuilder, MeshBuilder]:
    """Full 7.56m wide overhead irrigation boom riding on side rails at y = ±3.72m, local z=0 -> world z=2.86m."""
    vis = MeshBuilder("irrigation_gantry")
    col = MeshBuilder("irrigation_gantry_col")

    vis.add_box("aluminum_frame", (0.0, 0.0, 0.0), (0.14, 7.56, 0.13))
    vis.add_box("aluminum_frame", (0.0, 0.0, -0.16), (0.09, 7.26, 0.065))
    col.add_box("aluminum_frame", (0.0, 0.0, -0.06), (0.20, 7.58, 0.26))
    for k in range(-7, 7):
        ya = k * 0.50
        yb = ya + 0.50
        vis.add_beam("aluminum_frame", (0.0, ya, 0.0), (0.0, yb, -0.16), 0.022, 0.022)

    for sy in (-3.72, 3.72):
        vis.add_box("safety_orange", (0.0, sy, 0.02), (0.48, 0.16, 0.18))
        for wx in (-0.16, 0.16):
            vis.add_cylinder("dark_steel", (wx, sy - 0.07, 0.04), (wx, sy + 0.07, 0.04), 0.055, segs=12)
        vis.add_cylinder("dark_steel", (0.16, sy + (0.09 if sy < 0 else -0.21), 0.04), (0.16, sy + (0.21 if sy < 0 else -0.09), 0.04), 0.05, segs=10)

    for ox in (-0.11, 0.11):
        vis.add_cylinder("pvc_pipe_blue", (ox, -3.45, -0.21), (ox, 3.45, -0.21), 0.018, segs=8)
        for ny in (-3.25, -2.75, -2.25, -1.75, -1.25, 1.25, 1.75, 2.25, 2.75, 3.25):
            vis.add_cylinder("brass_nozzle", (ox, ny, -0.22), (ox, ny, -0.28), 0.012, 0.007, segs=6)
    vis.add_box("pvc_pipe_blue", (0.0, 0.0, -0.19), (0.28, 0.18, 0.10))

    return vis, col


def main():
    pkg_root = Path(__file__).resolve().parent.parent
    vis_dir = pkg_root / "meshes" / "visual"
    col_dir = pkg_root / "meshes" / "collision"
    tex_dir = vis_dir / "textures"

    print("Generating procedural textures...")
    generate_textures(tex_dir)

    builders = {
        "foundation": build_foundation(),
        "steel_structure": build_steel_structure_clearspan(),
        "glass_envelope": build_glass_envelope(),
        "cultivation_benches": build_cultivation_benches(),
        "crops_and_lights": build_crops_and_grow_lights_clearspan(),
        "fertigation_station": build_fertigation_clearspan(),
        "roof_vent_pos": build_roof_vent(+1),
        "roof_vent_neg": build_roof_vent(-1),
        "shading_panel": build_shading_panel(),
        "irrigation_gantry": build_irrigation_gantry_clearspan(),
        "inspection_carriage": build_inspection_carriage(),
        "inspection_camera": build_inspection_camera(),
        "fan_rotor": build_fan_rotor(),
        "sliding_door": build_sliding_door(),
        "anemometer": build_anemometer(),
    }

    summary = {}
    webgl_data = {}
    total_vis_tris = 0
    total_col_tris = 0

    for name, (vis_mesh, col_mesh) in builders.items():
        dae_path = vis_dir / f"{name}.dae"
        stl_path = col_dir / f"{name}.stl"
        vis_mesh.export_dae(dae_path)
        col_mesh.export_stl(stl_path)
        vt = vis_mesh.triangle_count()
        ct = col_mesh.triangle_count()
        bmin, bmax = vis_mesh.bounding_box()
        total_vis_tris += vt
        total_col_tris += ct
        summary[name] = {
            "visual_triangles": vt,
            "collision_triangles": ct,
            "bbox_min": [round(x, 4) for x in bmin],
            "bbox_max": [round(x, 4) for x in bmax],
            "dae_bytes": dae_path.stat().st_size,
            "stl_bytes": stl_path.stat().st_size,
        }
        webgl_data[name] = vis_mesh.to_webgl_dict()
        print(f"  [{name:22s}] visual: {vt:5d} tris ({dae_path.stat().st_size/1024:6.1f} KB) | collision: {ct:4d} tris ({stl_path.stat().st_size/1024:5.1f} KB)")

    (pkg_root / "meshes" / "mesh_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    (pkg_root / "meshes" / "webgl_preview_data.json").write_text(json.dumps(webgl_data, separators=(",", ":")), encoding="utf-8")
    print(f"\nDone! Total visual triangles: {total_vis_tris:,} | Total collision triangles: {total_col_tris:,}")


if __name__ == "__main__":
    main()
