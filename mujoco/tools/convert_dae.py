"""Convert the COLLADA meshes of youbot_description to OBJ files for MuJoCo.

MuJoCo reads STL/OBJ but not COLLADA (.dae).  The node transforms and the unit
scale of each .dae file are applied, and the URDF <visual> origin offset of the
link is added, so the OBJ vertices are given directly in the URDF link frame.

usage:  uv run python tools/convert_dae.py <path to youbot_description>
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

# mesh file -> (output name, URDF <visual> origin xyz of the link)
MESHES = {
    "youbot_arm/arm0.dae": ("arm0", (0, 0, 0)),
    "youbot_arm/arm1.dae": ("arm1", (0, 0, 0)),
    "youbot_arm/arm2.dae": ("arm2", (0, -0.032, 0.078)),
    "youbot_arm/arm3.dae": ("arm3", (0, 0.028, 0.079)),
    "youbot_arm/arm4.dae": ("arm4", (0, -0.010, 0.029)),
    "youbot_arm/arm5.dae": ("arm5", (0.003, 0, -0.034)),
    "youbot_gripper/palm.dae": ("palm", (0, 0, 0)),
    "youbot_gripper/finger.dae": ("finger", (0, 0, 0)),
}


def load_dae(path):
    root = ET.parse(path).getroot()
    ns = {"c": root.tag.split("}")[0].strip("{")}
    unit = root.find("c:asset/c:unit", ns)
    scale = float(unit.get("meter")) if unit is not None else 1.0
    geoms = {}
    for g in root.iterfind(".//c:library_geometries/c:geometry", ns):
        mesh = g.find("c:mesh", ns)
        srcs = {s.get("id"): s for s in mesh.iterfind("c:source", ns)}
        pos_id = mesh.find("c:vertices/c:input[@semantic='POSITION']", ns).get("source")[1:]
        V = np.array(srcs[pos_id].find("c:float_array", ns).text.split(), float).reshape(-1, 3)
        tris = []
        for prim in list(mesh.iterfind("c:triangles", ns)) + list(mesh.iterfind("c:polylist", ns)):
            inputs = prim.findall("c:input", ns)
            stride = max(int(i.get("offset")) for i in inputs) + 1
            voff = int([i for i in inputs if i.get("semantic") == "VERTEX"][0].get("offset"))
            idx = np.array(prim.find("c:p", ns).text.split(), int).reshape(-1, stride)[:, voff]
            if prim.tag.endswith("polylist"):
                k = 0
                for n in np.array(prim.find("c:vcount", ns).text.split(), int):
                    poly = idx[k:k + n]
                    tris += [[poly[0], poly[j], poly[j + 1]] for j in range(1, n - 1)]
                    k += n
            else:
                tris += idx.reshape(-1, 3).tolist()
        geoms[g.get("id")] = (V, np.array(tris, int))

    inst = []

    def walk(node, M):
        for ch in node:
            tag = ch.tag.split("}")[1]
            if tag == "matrix":
                M = M @ np.array(ch.text.split(), float).reshape(4, 4)
            elif tag == "translate":
                T = np.eye(4); T[:3, 3] = np.array(ch.text.split(), float); M = M @ T
            elif tag == "scale":
                S = np.eye(4); S[[0, 1, 2], [0, 1, 2]] = np.array(ch.text.split(), float); M = M @ S
            elif tag == "rotate":
                v = np.array(ch.text.split(), float); ax = v[:3] / np.linalg.norm(v[:3]); a = np.deg2rad(v[3])
                K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                R = np.eye(4); R[:3, :3] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K; M = M @ R
        for ch in node:
            tag = ch.tag.split("}")[1]
            if tag == "instance_geometry":
                inst.append((ch.get("url")[1:], M.copy()))
            elif tag == "node":
                walk(ch, M)

    for vs in root.iterfind(".//c:library_visual_scenes/c:visual_scene", ns):
        walk(vs, np.eye(4))
    if not inst:
        inst = [(k, np.eye(4)) for k in geoms]
    Vs, Fs, off = [], [], 0
    for gid, M in inst:
        V, F = geoms[gid]
        Vs.append(((M[:3, :3] @ V.T).T + M[:3, 3]) * scale)
        Fs.append(F + off)
        off += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def main():
    src = Path(sys.argv[1]) / "meshes"
    out = Path(__file__).resolve().parents[1] / "models" / "youbot-arm" / "meshes"
    out.mkdir(parents=True, exist_ok=True)
    for rel, (name, origin) in MESHES.items():
        V, F = load_dae(src / rel)
        V = V + np.asarray(origin, float)
        with open(out / f"{name}.obj", "w") as f:
            f.write(f"# converted from youbot_description/meshes/{rel} (GPLv3), units m, URDF link frame\n")
            f.writelines(f"v {x:.6f} {y:.6f} {z:.6f}\n" for x, y, z in V)
            f.writelines(f"f {a + 1} {b + 1} {c + 1}\n" for a, b, c in F)
        print(f"{name}.obj: {len(V)} vertices, {len(F)} faces, "
              f"bbox {np.round(V.min(0) * 1000)}..{np.round(V.max(0) * 1000)} mm")


if __name__ == "__main__":
    main()
