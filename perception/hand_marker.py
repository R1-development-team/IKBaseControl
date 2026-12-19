"""右手のカバーの ArUco マーカーの姿勢（design §5）。

solvePnP（IPPE_SQUARE）で optical ← marker を求める。cv2.aruco の新旧の API の両方に対応する。
"""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def _detector(dictionary):
    aruco = cv2.aruco
    d = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(d, aruco.DetectorParameters())
        return lambda gray: detector.detectMarkers(gray)
    params = aruco.DetectorParameters_create()
    return lambda gray: aruco.detectMarkers(gray, d, parameters=params)


class MarkerPose:
    def __init__(self, dictionary, marker_ids, size_m):
        if not hasattr(cv2, "aruco"):
            raise RuntimeError("cv2.aruco がない（opencv-contrib-python が必要）")
        self.detect = _detector(dictionary)
        self.ids = {int(i) for i in marker_ids}
        h = size_m / 2
        # IPPE_SQUARE の角の順（左上、右上、右下、左下）。marker の +z は表面から手前
        self.object = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)

    def estimate(self, rgb, K, dist=None):
        """見えたマーカーごとの optical ← marker（4x4）の dict {id: T}。見えなければ空。"""
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        corners, ids, _ = self.detect(gray)
        found = {}
        if ids is None:
            return found
        for c, i in zip(corners, ids.ravel()):
            if int(i) not in self.ids or int(i) in found:
                continue
            ok, rvec, tvec = cv2.solvePnP(self.object, c.reshape(4, 2).astype(np.float32), np.asarray(K, float),
                                          np.zeros(5) if dist is None else dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.ravel()
                found[int(i)] = T
        return found


def median_pose(Ts):
    """並進は成分ごと、回転は回転ベクトルの成分ごとの中央値。"""
    rv = np.median([Rotation.from_matrix(T[:3, :3]).as_rotvec() for T in Ts], axis=0)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = Rotation.from_rotvec(rv).as_matrix(), np.median([T[:3, 3] for T in Ts], axis=0)
    return T
