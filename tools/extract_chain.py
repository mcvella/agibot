#!/usr/bin/env python3
"""Extract a serial kinematic chain from a URDF into a minimal URDF Viam can load.

Usage: extract_chain.py SRC.urdf ROOT_LINK TIP_LINK NAME OUT.urdf [FIXED_JOINT ...] [--geometry SPEC.json]

Joints named after OUT.urdf are emitted as fixed joints, for hardware that lacks
a joint its description has. Only joints, their origins, axes and limits are kept, and links are
emitted without inertia.

With --geometry, links get one collision box each, so Viam's visualizer can draw the chain. Viam
reads only one collision per link, and descriptions without meshes rarely have a single box that
fits, so the boxes are built from the chain itself: a link's box runs from its origin to the origin
of the next joint in the chain, with the "x" and "y" sizes SPEC.json gives for that link (or its
"default"). A link can instead give an explicit "box" ({"size": [x, y, z], "xyz": [...], "rpy":
[...]}, meters and radians, in the link frame) or "skip": true. The root link gets only an explicit
box. Segments shorter than "min_length" get no box. A link's "chains" limits its entry to chains whose
NAME ends with one of them (elsewhere the link is drawn as if it had no entry), for a link that more
than one chain carries, so that only one of them draws it. SPEC.json's "joint_limits" maps a joint
name to [lower, upper] to use instead of the source's, for robots whose controller is stricter than
the description.
"""

import json
import math
import sys
import xml.etree.ElementTree as ET
from typing import Optional


def _vec(s: Optional[str]) -> list:
    return [float(v) for v in (s or "0 0 0").split()]


def _fmt(v) -> str:
    return " ".join(f"{x:.6g}" for x in v)


def _segment_box(p: list, sx: float, sy: float) -> Optional[dict]:
    """A box from the link origin to point p (link frame), its z along the segment."""
    length = math.sqrt(sum(c * c for c in p))
    if length == 0:
        return None
    z = [c / length for c in p]
    # Keep the box's x close to the link's x, so x and y sizes mean the same thing on every link.
    ref = [1.0, 0.0, 0.0] if abs(z[0]) < 0.9 else [0.0, 1.0, 0.0]
    d = sum(a * b for a, b in zip(ref, z))
    x = [a - d * b for a, b in zip(ref, z)]
    n = math.sqrt(sum(c * c for c in x))
    x = [c / n for c in x]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    # The rotation's columns are x, y, z; URDF rpy is R = Rz(yaw) Ry(pitch) Rx(roll).
    pitch = math.asin(max(-1.0, min(1.0, -x[2])))
    if abs(math.cos(pitch)) > 1e-9:
        roll, yaw = math.atan2(y[2], z[2]), math.atan2(x[1], x[0])
    else:  # gimbal lock: fold yaw into roll
        roll, yaw = math.atan2(-z[1] if pitch > 0 else z[1], y[1]), 0.0
    return {"size": [sx, sy, length], "xyz": [c / 2 for c in p], "rpy": [roll, pitch, yaw]}


def extract(src: str, root: str, tip: str, name: str, fixed: tuple = (), geometry: Optional[dict] = None) -> str:
    robot = ET.parse(src).getroot()
    by_child = {j.find("child").get("link"): j for j in robot.findall("joint")}
    chain = []
    link = tip
    while link != root:
        joint = by_child.get(link)
        if joint is None:
            raise SystemExit(f"no joint has child link {link}; {tip} is not below {root}")
        chain.append(joint)
        link = joint.find("parent").get("link")
    chain.reverse()

    out = ET.Element("robot", name=name)
    links = [root] + [j.find("child").get("link") for j in chain]
    for i, lname in enumerate(links):
        el = ET.SubElement(out, "link", name=lname)
        if geometry is None:
            continue
        entry = geometry.get("links", {}).get(lname, {})
        if "chains" in entry and not any(name.endswith(c) for c in entry["chains"]):
            entry = {}
        spec = {**geometry.get("default", {}), **entry}
        if spec.get("skip"):
            continue
        box = spec.get("box")
        if box is None and 0 < i < len(links) - 1:
            o = chain[i].find("origin")
            p = _vec(o.get("xyz") if o is not None else None)
            if math.sqrt(sum(c * c for c in p)) >= geometry.get("min_length", 0.0):
                box = _segment_box(p, spec.get("x", 0.08), spec.get("y", spec.get("x", 0.08)))
        if box is None:
            continue
        c = ET.SubElement(el, "collision")
        ET.SubElement(c, "origin", xyz=_fmt(box.get("xyz", [0, 0, 0])), rpy=_fmt(box.get("rpy", [0, 0, 0])))
        ET.SubElement(ET.SubElement(c, "geometry"), "box", size=_fmt(box["size"]))
    for joint in chain:
        jtype = "fixed" if joint.get("name") in fixed else joint.get("type")
        j = ET.SubElement(out, "joint", name=joint.get("name"), type=jtype)
        ET.SubElement(j, "parent", link=joint.find("parent").get("link"))
        ET.SubElement(j, "child", link=joint.find("child").get("link"))
        origin = joint.find("origin")
        if origin is not None:
            ET.SubElement(j, "origin", xyz=origin.get("xyz", "0 0 0"), rpy=origin.get("rpy", "0 0 0"))
        if jtype != "fixed":
            axis = joint.find("axis")
            ET.SubElement(j, "axis", xyz=axis.get("xyz") if axis is not None else "1 0 0")
            limit = joint.find("limit")
            if limit is not None:
                attrs = {k: limit.get(k) for k in ("lower", "upper", "effort", "velocity") if limit.get(k) is not None}
                override = (geometry or {}).get("joint_limits", {}).get(joint.get("name"))
                if override is not None:
                    attrs["lower"], attrs["upper"] = (f"{v:.6g}" for v in override)
                ET.SubElement(j, "limit", attrs)
    ET.indent(out)
    note = f"; fixed: {', '.join(fixed)}" if fixed else ""
    note += "; boxes from the chain's links" if geometry is not None else ""
    header = f"<!-- Generated by tools/extract_chain.py from {src.split('/')[-1]} ({root} -> {tip}{note}). Do not edit. -->\n"
    return '<?xml version="1.0"?>\n' + header + ET.tostring(out, encoding="unicode") + "\n"


if __name__ == "__main__":
    args = sys.argv[1:]
    geometry = None
    if "--geometry" in args:
        i = args.index("--geometry")
        with open(args[i + 1]) as f:
            geometry = json.load(f)
        del args[i : i + 2]
    if len(args) < 5:
        raise SystemExit(__doc__)
    src, root, tip, name, dst = args[:5]
    with open(dst, "w") as f:
        f.write(extract(src, root, tip, name, tuple(args[5:]), geometry))
