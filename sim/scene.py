"""シミュレーションの物体と、吸着のルール。座標は pelvis（固定基部）。

荷札: 60 × 90 mm、厚さ sim.label_thickness_m の厚紙。裏（印刷面の反対）の中央に直径 sim.velcro_diameter_m、
厚さ sim.velcro_thickness_m の面ファスナー。山では印刷面が上、面ファスナーが下で、1枚の高さは厚紙 + 面ファスナー。

吸着のルール（物理の代わり）:
- 取る: 手が空で、押し板のゲル面（H）が山の最上段の印刷面より sim.pick_press_m 以上下に入り、
  H の傾きが sim.max_tilt_deg 以内、H の中心と荷札の中心の水平のずれが sim.max_offset_m 以内なら、
  最上段の1枚がそのときの相対姿勢のままゲル面に付く。
- 貼る: 荷札を持っていて、荷札の面ファスナーの下面が箱の面ファスナーの上面より sim.release_press_m 以上下に入り、
  傾きが sim.max_tilt_deg 以内、荷札の面ファスナーと箱の面ファスナーの中心の水平のずれが sim.max_offset_m 以内なら、
  荷札は箱に移る（面ファスナーがトリモチに勝つ）。そうでなければ手に付いたまま。
- 押し込み: ゲル面（持っているときは荷札の面ファスナー）が相手の面より下に入った量を、相手ごとに最大値で記録する
  （位置制御のまま押し込むので、実機ではこの量だけ山や面ファスナーを押しつぶす）。
"""
from dataclasses import dataclass, field
import threading
import time

import numpy as np

WHITE, DARK, DESK, PLATFORM, BOX, HAND = (235, 235, 230), (35, 35, 35), (95, 95, 100), (55, 60, 70), (150, 110, 70), (70, 70, 75)


def box_pose(center, yaw=0.):
    T = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = center
    return T


@dataclass
class Solid:
    """描画と押し込みの判定に使う直方体（T の原点が中心）。"""
    name: str
    T: np.ndarray
    size: np.ndarray
    color: tuple


@dataclass
class Label:
    """荷札1枚。T は厚紙の印刷面の中央（+z が印刷面側、+y が長辺）。"""
    T: np.ndarray
    where: str  # 山の名前、"hand"、"box"


@dataclass
class SimScene:
    cfg: dict  # labeling.yaml の dict
    stacks: dict = field(default_factory=dict)  # 名前 → Label の列（下から）
    platforms: dict = field(default_factory=dict)
    held: object = None
    T_H_label: np.ndarray = None  # 持っている荷札の、H からの姿勢
    on_box: list = field(default_factory=list)
    events: list = field(default_factory=list)
    squeeze: dict = field(default_factory=dict)  # 相手 → 押し込みの最大 [m]
    lock: object = field(default_factory=threading.Lock)

    @classmethod
    def from_cfg(cls, raw):
        s, L, A = raw["sim"], raw["labels"], raw["attach"]
        scene = cls(raw)
        z = L["desk_z_pelvis_m"]
        scene.desk = Solid("机", box_pose([L["desk_edge_x_m"] + .30, 0., z - .02]), np.array([.60, 1.20, .04]), DESK)
        pitch = s["label_thickness_m"] + s["velcro_thickness_m"]
        yaw = np.radians(L["preferred_yaw_deg"])
        top = z + L["offline_platform_m"]  # 3つの山を1つの台に載せる（台は山の外形を labels.platform_margin_m 広げた板）
        xy = np.asarray(L["workspace"], float)
        lo, hi = xy.min(0) - [.045, .045], xy.max(0) + [.045, .045]  # 荷札の外形（長辺 90 mm を x 向きとして）
        m = L["platform_margin_m"]
        lo, hi = lo - m, hi + m
        scene.platforms["台"] = Solid("台", box_pose(list((lo + hi) / 2) + [top - L["offline_platform_m"] / 2]),
                                     np.array(list(hi - lo) + [L["offline_platform_m"]]), PLATFORM)
        for name, (x, y) in zip(L["stack_order"], L["workspace"]):
            # 長辺（荷札の +y）を pelvis の x から preferred_yaw にそろえる
            scene.stacks[name] = [Label(box_pose([x, y, top + (i + 1) * pitch], yaw - np.pi / 2), name)
                                  for i in range(int(s["labels_per_stack"]))]
        size = np.asarray(raw["perception"]["box_size_m"], float)
        bx, by = A["box_region"]
        scene.box = Solid("箱", box_pose([bx, by, z + size[2] / 2], np.radians(A["box_yaw_deg"])), size, BOX)
        scene.box_velcro_top = z + size[2] + s["box_velcro_thickness_m"]
        return scene

    # -- 形 --

    def _label_solids(self, lab, tag):
        s = self.cfg["sim"]
        t, v, d = s["label_thickness_m"], s["velcro_thickness_m"], s["velcro_diameter_m"]
        card = lab.T @ box_pose([0, 0, -t / 2])
        velcro = lab.T @ box_pose([0, 0, -t - v / 2])
        return [Solid("荷札%s" % tag, card, np.array([.06, .09, t]), WHITE),
                Solid("面ファスナー%s" % tag, velcro, np.array([d, d, v]), DARK)]

    def solids(self, T_pel_H=None):
        s = self.cfg["sim"]
        out = [self.desk, self.box] + list(self.platforms.values())
        bv = self.box.T @ box_pose([0, 0, self.box.size[2] / 2 + s["box_velcro_thickness_m"] / 2])
        d = s["velcro_diameter_m"]
        out.append(Solid("箱の面ファスナー", bv, np.array([d, d, s["box_velcro_thickness_m"]]), DARK))
        with self.lock:
            labels = [l for st in self.stacks.values() for l in st] + list(self.on_box)
            held = None if self.held is None or T_pel_H is None else T_pel_H @ self.T_H_label
        for i, lab in enumerate(labels):
            out += self._label_solids(lab, str(i))
        if held is not None:
            out += self._label_solids(Label(held, "hand"), "（手）")
        if T_pel_H is not None:  # 押し板とカバー（H の上）
            out.append(Solid("右手", T_pel_H @ box_pose([0, 0, .016]), np.array([.07, .06, .03]), HAND))
        return out

    # -- 吸着のルール --

    def _record(self, kind, **detail):
        self.events.append(dict(t=time.monotonic(), kind=kind, **detail))
        print("[sim] %s %s" % (kind, ", ".join("%s=%s" % kv for kv in detail.items())))

    def step(self, T_pel_H):
        s = self.cfg["sim"]
        up = T_pel_H[:3, 2]
        tilt = float(np.degrees(np.arccos(np.clip(up[2], -1, 1))))
        level = tilt <= s["max_tilt_deg"]
        with self.lock:
            if self.held is None:
                gel = T_pel_H[:3, 3]
                for name, st in self.stacks.items():
                    if not st:
                        continue
                    top = st[-1].T
                    off = float(np.linalg.norm(gel[:2] - top[:2, 3]))
                    depth = top[2, 3] - gel[2]
                    if off < .045:  # 荷札の上にいる
                        self.squeeze[name] = max(self.squeeze.get(name, 0.), depth)
                    if depth >= s["pick_press_m"] and off <= s["max_offset_m"] and level:
                        lab = st.pop()
                        lab.where = "hand"
                        self.held, self.T_H_label = lab, np.linalg.inv(T_pel_H) @ lab.T
                        self._record("取った", stack=name, offset_mm=round(1000 * off, 1),
                                     tilt_deg=round(tilt, 2), press_mm=round(1000 * depth, 1))
                        return
            else:
                T_lab = T_pel_H @ self.T_H_label
                t, v = s["label_thickness_m"], s["velcro_thickness_m"]
                bottom = (T_lab @ [0, 0, -t - v, 1.])[:3]
                for name, st in self.stacks.items():  # 取ったあとも下ろし続けると、持った荷札で次の段を押す
                    if st and float(np.linalg.norm(bottom[:2] - st[-1].T[:2, 3])) < .045:
                        self.squeeze[name] = max(self.squeeze.get(name, 0.), st[-1].T[2, 3] - bottom[2])
                center = self.box.T[:3, 3]
                off = float(np.linalg.norm(bottom[:2] - center[:2]))
                depth = self.box_velcro_top - bottom[2]
                if off < .0625:  # 箱の上面の上にいる
                    self.squeeze["箱"] = max(self.squeeze.get("箱", 0.), depth)
                if depth >= s["release_press_m"] and off <= s["max_offset_m"] and level:
                    lab = self.held
                    lab.T, lab.where = T_lab.copy(), "box"
                    lab.T[2, 3] += depth  # 面ファスナーどうしが重なった高さに置く
                    self.on_box.append(lab)
                    self.held = self.T_H_label = None
                    self._record("貼った", offset_mm=round(1000 * off, 1), tilt_deg=round(tilt, 2),
                                 press_mm=round(1000 * depth, 1), yaw_deg=round(self.label_yaw_on_box(lab), 1))

    def label_yaw_on_box(self, lab):
        """貼った荷札の長辺と、箱の上面の辺（x か y の近い方）の角度。"""
        a = np.degrees(np.arctan2(lab.T[1, 1], lab.T[0, 1]) - np.arctan2(self.box.T[1, 0], self.box.T[0, 0]))
        return float((a + 45.) % 90. - 45.)

    def summary(self):
        with self.lock:
            return dict(events=[{k: v for k, v in e.items() if k != "t"} for e in self.events],
                        holding=self.held is not None, on_box=len(self.on_box),
                        left={n: len(st) for n, st in self.stacks.items()},
                        squeeze_mm={k: round(1000 * v, 1) for k, v in self.squeeze.items()})
