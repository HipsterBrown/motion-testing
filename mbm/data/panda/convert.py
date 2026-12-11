#!/usr/bin/env python3
"""One-time conversion of VAMP's Panda URDF for rdk. Not run in CI.

rdk reads only binary STL/PLY meshes, so collision .obj meshes become binary STL (units stay
meters; rdk scales to mm). <visual> elements are dropped because their .obj meshes would fail to
load and rdk does not use them for planning. rdk also needs exactly one leaf link, but the Panda's
hand has three fixed children (two fingers and the grasp target), so they are re-chained
hand -> leftfinger -> rightfinger -> grasptarget with offsets that keep every world pose the same.

Usage: python3 mbm/data/panda/convert.py <vamp>/resources/panda
Writes panda.urdf and collision/*.stl next to this script.
"""
import pathlib
import re
import struct
import sys


def obj_triangles(path):
    verts, tris = [], []
    for line in path.read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "v":
            verts.append(tuple(float(x) for x in parts[1:4]))
        elif parts[0] == "f":
            idx = [int(p.split("/")[0]) for p in parts[1:]]
            idx = [i - 1 if i > 0 else len(verts) + i for i in idx]
            for k in range(1, len(idx) - 1):  # fan-triangulate polygons
                tris.append((verts[idx[0]], verts[idx[k]], verts[idx[k + 1]]))
    return tris


def write_binary_stl(path, tris):
    with path.open("wb") as f:
        f.write(b"converted from VAMP panda collision mesh".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for tri in tris:
            f.write(struct.pack("<3f", 0.0, 0.0, 0.0))  # normal, unused by rdk
            for v in tri:
                f.write(struct.pack("<3f", *v))
            f.write(b"\0\0")


def rechain(urdf, joint, old_parent, new_parent, xyz):
    """Re-parent a fixed joint and set its origin xyz (rpy stays 0 0 0)."""
    pattern = re.compile(r'(<joint name="%s".*?</joint>)' % joint, re.S)
    m = pattern.search(urdf)
    assert m, f"joint {joint} not found"
    block = m.group(1)
    assert 'type="fixed"' in block and f'link="{old_parent}"' in block, block
    new = block.replace(f'<parent link="{old_parent}"', f'<parent link="{new_parent}"')
    new, n = re.subn(r'xyz="[^"]*"', f'xyz="{xyz}"', new, count=1)
    assert n == 1 and 'rpy="0 0 0"' in new, block
    return urdf.replace(block, new)


def main():
    src = pathlib.Path(sys.argv[1])
    out = pathlib.Path(__file__).resolve().parent
    (out / "collision").mkdir(exist_ok=True)
    for obj in sorted((src / "meshes" / "collision").glob("*.obj")):
        tris = obj_triangles(obj)
        assert tris, f"no triangles in {obj}"
        write_binary_stl(out / "collision" / (obj.stem + ".stl"), tris)
        print(f"{obj.name}: {len(tris)} triangles")
    urdf = (src / "panda.urdf").read_text()
    urdf = re.sub(r"<visual\b.*?</visual>", "", urdf, flags=re.S)
    urdf = re.sub(r"package://meshes/collision/(\w+)\.obj", r"collision/\1.stl", urdf)
    assert ".obj" not in urdf, "an .obj reference survived the rewrite"
    # Original: both fingers and the grasp target hang off panda_hand, with
    # leftfinger at (0, 0.065, 0.0584), rightfinger at (0, -0.065, 0.0584), grasptarget at (0, 0, 0.105).
    urdf = rechain(urdf, "panda_finger_joint2", "panda_hand", "panda_leftfinger", "0 -0.13 0")
    urdf = rechain(urdf, "panda_grasptarget_hand", "panda_hand", "panda_rightfinger", "0 0.065 0.0466")
    (out / "panda.urdf").write_text(urdf)


if __name__ == "__main__":
    main()
