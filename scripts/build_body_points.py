#!/usr/bin/env python3
"""URDF の visual のメッシュから、リンクごとの表面の点（リンク座標、間隔 約 1 cm）を作り、
assets/g1/body_points.npz に保存する（自己干渉の確認に使う。controller/self_collision.py）。

メッシュは 61 MB あるのでリポジトリに入れない。box_picking_R1 の G1 のメッシュの置き場所を渡す:
  python scripts/build_body_points.py /home/fykey/dev/box_picking_R1/R1_EDU_Left_Suction/NIDEC_V2/G1_EDU_29DOF/meshes
"""
import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from controller.clearance import _origin  # noqa: E402
from controller.g1_kinematics import URDF  # noqa: E402

OUT = ROOT / "assets/g1/body_points.npz"


def triangles(path):
    data = path.read_bytes()
    if data[:5].lower() == b"solid" and b"facet" in data[:400]:
        v = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines()
             if l.strip().startswith("vertex")]
        return np.asarray(v, float).reshape(-1, 3, 3)
    n = int(np.frombuffer(data, "<u4", 1, 80)[0])
    tri = np.frombuffer(data, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n, 84)
    return tri["v"].astype(float)


def surface(tri, step, rng):
    """三角形の表面に一様に点を撒き、step の格子で間引く。"""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    area = .5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = int(np.clip(area.sum() / (step * step) * 8, 100, 400000))
    i = rng.choice(len(tri), n, p=area / area.sum())
    u, v = rng.random(n), rng.random(n)
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    pts = a[i] + u[:, None] * (b[i] - a[i]) + v[:, None] * (c[i] - a[i])
    pts = np.vstack([pts, tri.reshape(-1, 3)])  # 角と縁も残す
    _, keep = np.unique(np.floor(pts / step).astype(np.int64), axis=0, return_index=True)
    return pts[keep]


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("meshes", type=Path)
    p.add_argument("--step", type=float, default=.01)
    a = p.parse_args(argv)
    rng = np.random.default_rng(0)
    out = {}
    for link in ET.parse(URDF).getroot().findall("link"):
        pts = []
        for vis in link.findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            path = a.meshes / Path(mesh.attrib["filename"]).name
            if not path.exists():
                raise SystemExit("メッシュがない: %s" % path)
            scale = np.fromstring(mesh.attrib.get("scale", "1 1 1"), sep=" ")
            T = _origin(vis)
            local = surface(triangles(path) * scale, a.step, rng)
            pts.append(local @ T[:3, :3].T + T[:3, 3])
        if pts:
            out[link.attrib["name"]] = np.vstack(pts).astype(np.float32)
    np.savez_compressed(OUT, **out)
    print("%s: %d リンク、%d 点、%.0f kB" % (OUT, len(out), sum(len(v) for v in out.values()), OUT.stat().st_size / 1e3))


if __name__ == "__main__":
    main()
