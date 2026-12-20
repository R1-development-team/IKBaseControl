"""右腕の、開始姿勢から待機位置への干渉しない経路。IKBaseControl 623ac07 controller/pick.py の via_path_to と同じ考え方。

1. 最短の関節空間の直線。2. 直線を初期値に、障害物を避けるように最適化（controller/path_opt.py）。
3. 手をまっすぐ上げる経路を初期値に最適化（腕を下ろした開始姿勢から、手が前に振り出されて机の下を通らないように）。

path_opt.py は「形状」（batch(Q) が点と半径を返す）と「障害物」（margins(点, 半径) が余裕の配列の組を返す）を
受け取るので、右腕の形状（controller/label.py の arm_batch）と Scene をその形に合わせる。
"""
import numpy as np
from scipy.optimize import least_squares

from .clearance import joint_path, path_clearance
from .label import arm_batch
from .path_opt import optimize

RAISE_OFFSETS = (0., .05, -.05)  # 手を上げる高さの候補（待機位置の高さからの差）


class RightShape:
    """右腕の形（controller/label.py の arm_batch）。coarse なら点を間引く（最適化用）。"""

    def __init__(self, ik, thickness_m, label=False, coarse=False):
        self.ik, self.thickness, self.label, self.coarse = ik, thickness_m, label, coarse
        _, _, self.env, self.body = arm_batch(ik, [np.zeros(7)], label, coarse)

    def batch(self, Q):
        P, r, _, _ = arm_batch(self.ik, Q, self.label, self.coarse)
        return P, r


class SceneObstacles:
    """Scene を path_opt / clearance の障害物の形（margins が (余裕, 余裕) を返す）にする。

    点は姿勢ごとに shape の点の並び。机・箱・山は env の点、自分の体は body の点で比べ、比べない点の余裕は無限大。
    """

    def __init__(self, scene, shape):
        self.scene, self.env, self.body = scene, shape.env, shape.body

    def margins(self, pts, radii):
        n = len(pts) // len(self.env)
        env, body = np.tile(self.env, n), np.tile(self.body, n)
        m = np.full(len(pts), np.inf)
        from .self_collision import BodyObstacle
        for (name, obb), (_, d) in zip(self.scene.boxes, self.scene.point_margins(pts, radii, env, body)):
            k = body if isinstance(obb, BodyObstacle) else env
            m[k] = np.minimum(m[k], d)
        return m, m


def raise_line(ik, q0, a, b, step=.01):
    """H の位置だけを a → b の直線で動かす経路（向きは決めず、関節の変化が最小になるように解く）。"""
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)))
    path, q = [], np.asarray(q0, float)
    lo, hi = ik.bounds
    for u in np.linspace(0, 1, n + 1)[1:]:
        goal, prev = a + u * (b - a), q

        def residual(x):
            return np.r_[ik.H(x)[:3, 3] - goal, .005 * (x - prev)]
        q = least_squares(residual, np.clip(prev, lo + 1e-6, hi - 1e-6), bounds=(lo, hi), max_nfev=200).x
        if np.linalg.norm(ik.H(q)[:3, 3] - goal) > ik.limits.max_residual_m:
            raise ValueError("手を上げる経路の IK が解けない")
        path.append(q)
    return path


def raise_seed(ik, q_start, q_wait, up, wait_point):
    """最適化の別の初期値: 手をいまの位置から up の向きにまっすぐ上げ、そこから待機位置へ関節空間の直線。"""
    start = ik.H(q_start)[:3, 3]
    for dh in RAISE_OFFSETS:
        raised = start + up * ((wait_point - start) @ up + dh)
        try:
            rise = raise_line(ik, q_start, start, raised)
        except ValueError:
            continue
        return rise + joint_path(rise[-1], q_wait, .1)[:-1]
    return None


def path_to(ik, scene, q_start, q_wait, up, wait_point, thickness_m, label=False):
    """開始姿勢 → 待機位置の干渉しない経路（q_wait を含む）と、使った方法。なければ (None, 理由)。"""
    fine = RightShape(ik, thickness_m, label)
    coarse = RightShape(ik, thickness_m, label, coarse=True)
    obstacles, rough = SceneObstacles(scene, fine), SceneObstacles(scene, coarse)
    straight = joint_path(q_start, q_wait)
    if path_clearance(fine, obstacles, straight) >= 0:
        return straight, "直線"
    path = optimize(coarse, fine, (rough, obstacles), q_start, q_wait, ik.bounds)
    if path is not None:
        return path, "直線から最適化"
    seed = raise_seed(ik, q_start, q_wait, np.asarray(up, float), np.asarray(wait_point, float))
    if seed is not None:
        path = optimize(coarse, fine, (rough, obstacles), q_start, q_wait, ik.bounds, init=seed)
        if path is not None:
            return path, "手を上げる経路から最適化"
    return None, "待機位置への経路がすべて干渉する"
