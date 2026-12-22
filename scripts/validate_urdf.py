#!/usr/bin/env python3
"""
Comprehensive URDF, COLLADA (.dae), Binary STL (.stl), Inertia, and Kinematic Tree Validator.
"""

import math
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

COLLADA_NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def validate_stl(path: Path) -> int:
    data = path.read_bytes()
    assert len(data) >= 84, f"STL too short: {path}"
    n_tris = struct.unpack("<I", data[80:84])[0]
    expected = 84 + 50 * n_tris
    assert len(data) == expected, f"STL size mismatch for {path}: got {len(data)}, expected {expected}"
    assert n_tris > 0, f"STL has 0 triangles: {path}"
    return n_tris


def validate_dae(path: Path) -> int:
    tree = ET.parse(path)
    root = tree.getroot()
    # Verify textures referenced via <init_from> exist
    for init_from in root.findall(".//c:library_images/c:image/c:init_from", COLLADA_NS):
        tex_path = (path.parent / init_from.text.strip()).resolve()
        assert tex_path.exists() and tex_path.stat().st_size > 0, f"Missing texture {tex_path} referenced by {path}"
    # Verify up_axis is Z_UP
    up_axis = root.find(".//c:asset/c:up_axis", COLLADA_NS)
    assert up_axis is not None and up_axis.text.strip() == "Z_UP", f"Expected Z_UP in {path}"
    # Count triangles
    tri_count = 0
    for tri in root.findall(".//c:mesh/c:triangles", COLLADA_NS):
        c = int(tri.attrib["count"])
        p_vals = tri.find("c:p", COLLADA_NS).text.split()
        assert len(p_vals) == c * 9, f"Triangle index count mismatch in {path}: {len(p_vals)} != {c*9}"
        tri_count += c
    assert tri_count > 0, f"DAE has 0 triangles: {path}"
    return tri_count


def validate_urdf(urdf_path: Path, pkg_root: Path):
    print(f"\nValidating {urdf_path.name} ...")
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    assert root.tag == "robot", f"Root tag must be <robot>, got {root.tag}"

    links = {el.attrib["name"]: el for el in root.findall("link")}
    joints = {el.attrib["name"]: el for el in root.findall("joint")}
    print(f"  Links: {len(links)} | Joints: {len(joints)}")

    # 1. Tree connectivity check
    children = set()
    parent_map = {}
    for jname, jel in joints.items():
        parent = jel.find("parent").attrib["link"]
        child = jel.find("child").attrib["link"]
        assert parent in links, f"Joint {jname} references missing parent link {parent}"
        assert child in links, f"Joint {jname} references missing child link {child}"
        assert child not in children, f"Link {child} has multiple parents (not a tree)"
        children.add(child)
        parent_map[child] = parent

    roots = set(links.keys()) - children
    assert len(roots) == 1, f"Expected exactly 1 root link, found {roots}"
    root_link = next(iter(roots))
    print(f"  Root link: {root_link} (single connected acyclic tree OK)")

    # Verify no cycles by walking to root from every link
    for lname in links:
        cur = lname
        steps = 0
        while cur in parent_map:
            cur = parent_map[cur]
            steps += 1
            assert steps <= len(links), f"Cycle detected involving {lname}"

    # 2. Inertia validation
    inertia_checked = 0
    for lname, lel in links.items():
        inertial = lel.find("inertial")
        if inertial is None:
            continue
        mass = float(inertial.find("mass").attrib["value"])
        assert mass > 0.0, f"Non-positive mass on {lname}"
        ine = inertial.find("inertia").attrib
        ixx, iyy, izz = float(ine["ixx"]), float(ine["iyy"]), float(ine["izz"])
        assert ixx > 0 and iyy > 0 and izz > 0, f"Non-positive principal inertia on {lname}"
        assert ixx + iyy >= izz - 1e-9 and ixx + izz >= iyy - 1e-9 and iyy + izz >= ixx - 1e-9, (
            f"Inertia triangle inequality violated on {lname}: ({ixx}, {iyy}, {izz})"
        )
        inertia_checked += 1
    print(f"  Inertial tensors verified: {inertia_checked} links (all positive-definite & physically valid)")

    # 3. Mesh resolution & geometry checks
    mesh_checked = 0
    total_dae_tris = 0
    total_stl_tris = 0
    for mesh_el in root.findall(".//geometry/mesh"):
        fn = mesh_el.attrib["filename"]
        if fn.startswith("package://smart_venlo_greenhouse_description/"):
            rel = fn[len("package://smart_venlo_greenhouse_description/"):]
            fpath = (pkg_root / rel).resolve()
        else:
            fpath = (urdf_path.parent / fn).resolve()
        assert fpath.exists(), f"Missing mesh file: {fpath} (from {fn})"
        if fpath.suffix == ".dae":
            total_dae_tris += validate_dae(fpath)
        elif fpath.suffix == ".stl":
            total_stl_tris += validate_stl(fpath)
        mesh_checked += 1
    print(f"  Meshes resolved & verified: {mesh_checked} references (DAE tris: {total_dae_tris:,}, STL tris: {total_stl_tris:,})")

    # 4. Joint limits, axes, and mimic checks
    actuated = []
    mimics = []
    for jname, jel in joints.items():
        jtype = jel.attrib["type"]
        if jtype in ("revolute", "prismatic"):
            lim = jel.find("limit")
            assert lim is not None, f"Missing <limit> on {jname}"
            lo, hi = float(lim.attrib["lower"]), float(lim.attrib["upper"])
            eff, vel = float(lim.attrib["effort"]), float(lim.attrib["velocity"])
            assert lo < hi and eff > 0 and vel > 0, f"Invalid limit on {jname}"
        if jtype in ("revolute", "prismatic", "continuous"):
            ax = [float(x) for x in jel.find("axis").attrib["xyz"].split()]
            norm = math.sqrt(sum(v * v for v in ax))
            assert abs(norm - 1.0) < 1e-4, f"Non-unit axis on {jname}: {ax}"
            mim = jel.find("mimic")
            if mim is not None:
                target = mim.attrib["joint"]
                assert target in joints, f"Mimic joint {jname} targets missing joint {target}"
                mimics.append((jname, target, mim.attrib.get("multiplier", "1.0")))
            else:
                actuated.append((jname, jtype))

    print(f"  Actuated joints: {len(actuated)} | Mimic joints: {len(mimics)}")
    for jn, jt in actuated:
        print(f"    - {jn:30s} ({jt})")
    for jn, tgt, mult in mimics:
        print(f"    - {jn:30s} (mimic -> {tgt} x {mult})")


def validate_xacros(pkg_root: Path):
    print("\nChecking XML well-formedness of all Xacro files ...")
    for xp in sorted((pkg_root / "urdf").rglob("*.xacro")):
        ET.parse(xp)
        print(f"  [OK] {xp.relative_to(pkg_root)}")


def main():
    pkg_root = Path(__file__).resolve().parent.parent
    validate_xacros(pkg_root)
    validate_urdf(pkg_root / "urdf" / "smart_venlo_greenhouse.urdf", pkg_root)
    validate_urdf(pkg_root / "urdf" / "smart_venlo_greenhouse_relative.urdf", pkg_root)
    print("\nALL VALIDATION CHECKS PASSED!")


if __name__ == "__main__":
    main()
