"""合成した RGB と depth で、山の検出・高さ・寸法・向きを確かめる。"""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from perception.label_stacks import find_quads, measure, to_torso, StackTracker, name_stacks  # noqa: E402

K = np.array([[615., 0, 320], [0, 615., 240], [0, 0, 1]])
CFG = dict(size_m=[.06, .09], size_tol_m=.008, max_stack_m=.03, stable_frames=3, stable_tol_m=.005,
           stack_order=["A", "B", "C"])


def render(stacks, desk_z=.5, tilt_deg=0.):
    """カメラから desk_z の距離の机（x 軸まわりに tilt_deg 傾ける）に、(cx, cy, 高さ, yaw) の山を置く。"""
    h, w = 480, 640
    v, u = np.mgrid[0:h, 0:w]
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((h, w))], -1)
    a = np.radians(tilt_deg)
    n = np.array([0., np.sin(a), -np.cos(a)])  # カメラ側を向く法線
    d = n @ [0, 0, desk_z]
    depth = d / (rays @ n)
    rgb = np.full((h, w, 3), 60, np.uint8)
    for cx, cy, sh, yaw in stacks:
        t = (d + sh) / (rays @ n)  # 山の上面は机よりカメラ側（n·p が sh だけ大きい）
        P = rays * t[..., None]
        c = np.array([cx, cy, 0.])
        c = c + np.array([0, 0, desk_z]) - n * 0 
        # 机の面内の座標（x と、法線に垂直な y）
        ex = np.array([1., 0, 0]); ey = np.cross(n, ex)
        rel = P - (np.array([cx, 0, 0]) + ey * cy + np.array([0, 0, desk_z]) + n * sh)
        cy_, sy_ = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
        lx = rel @ (cy_ * ex + sy_ * ey); ly = rel @ (-sy_ * ex + cy_ * ey)
        inside = (np.abs(lx) <= .030) & (np.abs(ly) <= .045)
        depth = np.where(inside, t, depth)
        rgb[inside] = 230
    return rgb, (depth * 1000).astype(np.uint16)


@pytest.mark.parametrize("tilt", [0., 30.])
def test_measure_three_stacks(tilt):
    rgb, depth = render([(-.12, 0, .010, 0), (0, 0, .020, 20), (.12, 0, .005, -10)], tilt_deg=tilt)
    quads = find_quads(rgb, [0, 0, 640, 480])
    assert len(quads) == 3
    views = sorted([measure(q, depth, K, CFG)[0] for q in quads], key=lambda s: s.center[0])
    assert all(v is not None for v in views)
    for v, h in zip(views, (.010, .020, .005)):
        assert v.height_m == pytest.approx(h, abs=.002)
        assert v.size_m[0] == pytest.approx(.06, abs=.004) and v.size_m[1] == pytest.approx(.09, abs=.004)


def test_wrong_size_is_rejected():
    rgb, depth = render([(0, 0, .01, 0)])
    rgb[:, :] = 60
    rgb[200:280, 250:390] = 230  # 机の上の大きすぎる紙（depth は机のまま）
    quads = find_quads(rgb, [0, 0, 640, 480])
    view, why = measure(quads[0], depth, K, CFG)
    assert view is None and "寸法" in why


def test_long_axis_follows_preferred_yaw_and_order():
    rgb, depth = render([(0, 0, .01, 0)])
    view = measure(find_quads(rgb, [0, 0, 640, 480])[0], depth, K, CFG)[0]
    T = np.eye(4)
    T[:3, :3] = [[0, -1, 0], [-1, 0, 0], [0, 0, -1]]  # 真下を向いたカメラ（optical の z が torso の −z）
    up = np.array([0., 0., 1.])
    s0 = to_torso(view, T, up, 0.)
    s180 = to_torso(view, T, up, 180.)
    assert s0.long @ s180.long == pytest.approx(-1.)
    tracker = StackTracker(CFG)
    a, b, c = (s0._replace(center=s0.center + [0, y, 0]) if hasattr(s0, "_replace") else
               type(s0)(s0.center + [0, y, 0], up, s0.long, s0.height_m, s0.corners) for y in (-.1, .1, 0))
    for _ in range(2):
        assert tracker.update([a, b, c])[0] is None
    stacks, _ = tracker.update([a, b, c])
    named = name_stacks(stacks, ["A", "B", "C"])
    assert named["A"] is b and named["B"] is c and named["C"] is a
