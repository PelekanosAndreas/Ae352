"""Derive display assets from X2_lowpoly.obj without changing the source mesh.

Run this script only when rebuilding the model assets. The four thin, circular
propeller-disc components are removed; all other faces and UVs are preserved.
The generated MJCF adds visual-only mocap bodies, leaving the free joint,
inertias, collision shapes, and actuators of x2.xml unchanged.
The displayed airframe is aligned with AE352's +X forward body axis.
"""

from collections import defaultdict
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


ROOT = Path(__file__).resolve().parent


def build_assets():
    source = ROOT / "assets" / "X2_lowpoly.obj"
    lines = source.read_text().splitlines()
    vertices = np.array([
        [float(x) for x in line.split()[1:4]]
        for line in lines if line.startswith("v ")
    ])
    faces = [line for line in lines if line.startswith("f ")]
    face_vertices = [
        [int(item.split("/")[0]) - 1 for item in face.split()[1:]]
        for face in faces
    ]
    # UV seams duplicate vertices. Weld positions to find connected surfaces.
    welded, indices = np.unique(vertices.round(4), axis=0, return_inverse=True)
    parents = list(range(len(welded)))

    def find(i):
        while parents[i] != i:
            parents[i] = parents[parents[i]]
            i = parents[i]
        return i

    for face in face_vertices:
        for vertex in face[1:]:
            parents[find(indices[vertex])] = find(indices[face[0]])

    components = defaultdict(list)
    for i, face in enumerate(face_vertices):
        components[find(indices[face[0]])].append(i)

    removed = set()
    discs = []
    # The original X2 placement points its nose along -X. Rotate its visual
    # frame 180 degrees about body Z so +X is forward, as in the AE352 state.
    # This is quaternion (1, 1, 0, 0); use it for both mesh and rotor hubs.
    mesh_to_body = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    for face_ids in components.values():
        ids = np.unique([v for i in face_ids for v in face_vertices[i]])
        points = vertices[ids] * 0.01 @ mesh_to_body.T
        extent = np.ptp(points, axis=0)
        if extent[2] < 0.002 and np.all(extent[:2] > 0.24):
            center = (points.min(axis=0) + points.max(axis=0)) / 2
            discs.append((center, float(max(extent[:2]) / 2)))
            removed.update(face_ids)
    if len(discs) != 4:
        raise ValueError(f"Expected four propeller discs; found {len(discs)}")

    # Keep source normals/UVs; remove unused positions and remap face indices.
    kept = [face for i, face in enumerate(face_vertices) if i not in removed]
    used = sorted({v for face in kept for v in face})
    remap = {old: new + 1 for new, old in enumerate(used)}
    output = ["# X2 airframe; propeller discs replaced by animated blades."]
    output += ["v " + " ".join(f"{x:.8f}" for x in vertices[v]) for v in used]
    output += [line for line in lines if line.startswith(("vt ", "vn "))]
    for i, face in enumerate(faces):
        if i in removed:
            continue
        refs = []
        for item in face.split()[1:]:
            parts = item.split("/")
            parts[0] = str(remap[int(parts[0]) - 1])
            refs.append("/".join(parts))
        output.append("f " + " ".join(refs))
    (ROOT / "assets" / "X2_airframe.obj").write_text("\n".join(output) + "\n")

    tree = ET.parse(ROOT / "x2.xml")
    model = tree.getroot()
    model.insert(0, ET.Comment(
        " Modified from MuJoCo Menagerie Skydio X2: animated propellers and +X visual nose alignment. "
    ))
    model.find("asset/mesh").set("file", "X2_airframe.obj")
    model.find("asset/mesh").set("name", "X2_lowpoly")
    model.find("worldbody/body/geom[@mesh='X2_lowpoly']").set("quat", "1 1 0 0")
    world = model.find("worldbody")
    # Order matches the AE352 state: (+,+), (-,+), (-,-), (+,-).
    signs = [(1, 1), (-1, 1), (-1, -1), (1, -1)]
    for i, (sx, sy) in enumerate(signs, start=1):
        center, radius = next(
            (c, r) for c, r in discs if np.sign(c[0]) == sx and np.sign(c[1]) == sy
        )
        body = ET.SubElement(world, "body", name=f"propeller{i}", mocap="true",
                             pos=" ".join(f"{v:.8f}" for v in center))
        common = dict(group="2", mass="0", contype="0", conaffinity="0")
        # Thin swept-volume hint behind the moving blades, not a solid disc.
        ET.SubElement(body, "geom", name=f"propeller_blur{i}", type="cylinder",
                      size=f"{radius:.8f} 0.00015", pos="0 0 -0.0015",
                      rgba="0.75 0.8 0.85 0.06", **common)
        for sign in (-1, 1):
            ET.SubElement(body, "geom", type="ellipsoid",
                          pos=f"{sign * radius * 0.51:.8f} {sign * 0.002:.8f} 0",
                          size=f"{radius * 0.49:.8f} 0.009 0.0018",
                          rgba="0.65 0.69 0.74 1", **common)
            ET.SubElement(body, "geom", type="box",
                          pos=f"{sign * radius * 0.85:.8f} {sign * 0.002:.8f} 0.0018",
                          size="0.003 0.005 0.0004", rgba="0.12 0.15 0.19 1", **common)
        ET.SubElement(body, "geom", type="cylinder", size="0.011 0.003",
                      pos="0 0 0.001", rgba="0.10 0.12 0.15 1", **common)
    ET.indent(tree, space="  ")
    tree.write(ROOT / "x2_animated.xml", encoding="unicode")
    print(f"Generated animated X2: removed {len(removed)} disc faces; kept {len(kept)} airframe faces.")


if __name__ == "__main__":
    build_assets()
