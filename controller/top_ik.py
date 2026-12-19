"""[box_picking_R1 7584484 controller/top_ik.py からコピー] Top suction with the NIDEC V2 assembly on a stationary pelvis."""
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .kinematics import ArmKinematics


def default_tables(robot: str):
    """Taught surface centres in metres in the pelvis frame."""
    if robot == "g1":
        return (.300, .040, -.160), (.300, .250, -.160)
    if robot == "r1":
        # R1 has no wrist pitch or yaw. Its downward branch clears the left rear of the pelvis.
        return (-.1888, .083, -.228), (-.1302, .282, -.228)
    raise ValueError("Unknown table-transfer robot")


DOWN = np.array([0., 0., -1.])
# At spindle zero these azimuths keep the cup centre lines about 15 degrees
# from the nearest square edge normal, maximizing clearance on the 125 mm top.
G1_AZIMUTH = np.deg2rad(-80.43)
R1_AZIMUTH = np.deg2rad(69.57)


class TopIK(ArmKinematics):
    """The arm ends at the mounted TCP. The spindle rotates independently about TCP +X."""
    def __init__(self, urdf: Path):
        super().__init__(urdf, 0., tip_link="left_suction_tcp")
        self.names = tuple(self.names)
        joints = {name for _, _, _, name, _ in self.chain}
        if len(self.names) not in (5, 7) or not {"left_suction_wrist_mount",
                                                 "left_suction_spindle_joint"} <= joints:
            raise ValueError("Expected an assembled R1 or G1 suction arm")
        self.velocity_limits = np.array([float(limits["velocity"])
                                         for _, _, axis, _, limits in self.chain if axis is not None])

    def home(self, point_xyz_m):
        # Select the elbow branch before the first physics sample.
        seed = ([-1.42, .49, -1.54, .2, -.25, .75, -1.18] if len(self.names) == 7
                else [1.99, .14, -.33, -.34, .59])
        return self.solve(point_xyz_m, seed)

    def solve(self, point_xyz_m, initial_q):
        goal = np.asarray(point_xyz_m, dtype=float)
        initial = np.asarray(initial_q, dtype=float)
        if goal.shape != (3,) or not np.isfinite(goal).all() or initial.shape != (len(self.names),):
            raise ValueError("Invalid top approach goal or arm state")

        g1 = len(self.names) == 7
        azimuth = G1_AZIMUTH if g1 else R1_AZIMUTH
        side = np.array([np.cos(azimuth), np.sin(azimuth), 0.])

        def residual(q, down):
            p, r = self.transform(q)
            # R1 prioritizes the straight TCP path and cup azimuth, with a small
            # bounded tilt between tables. Regularization keeps the elbow branch.
            if g1:
                orientation = np.r_[down * (r[:, 0] - DOWN), .09 * (r[:, 1] - side)]
            else:
                yaw = np.arctan2(r[1, 1], r[0, 1])
                orientation = np.r_[.016 * (r[:, 0] - DOWN), .03 * (yaw - azimuth)]
            return np.r_[p - goal, orientation, .001 * (q - initial)]

        # G1: keep the cup vertical where reachable. Near the edge of reach,
        # trade tilt for position, one weaker vertical weight at a time.
        error = None
        for down in ((.18, .05, .02, .014, .01, .007, .005) if g1 else (None,)):
            fit = least_squares(residual, initial, bounds=self.bounds, gtol=1e-10, max_nfev=80,
                                args=(down,))
            if not fit.success:
                error = ValueError("Top suction IK did not converge")
                continue
            try:
                self._check(fit.x, goal)
                return fit.x
            except ValueError as exc:
                error = exc
        raise error

    def _check(self, q, goal):
        point, axis = self.pose(q)
        distance = np.linalg.norm(point - goal)
        tilt = np.arccos(np.clip(axis @ DOWN, -1., 1.))
        max_tilt_deg = 30. if len(self.names) == 7 else 3.
        if not (distance <= (.005 if len(self.names) == 7 else .00025) and tilt <= np.deg2rad(max_tilt_deg)):
            raise ValueError(f"Unreachable top suction pose: {1000 * distance:.3f} mm, "
                             f"{np.rad2deg(tilt):.3f} deg residual")

    def path(self, q, point_xyz_m, steps):
        """Solve Cartesian knots, time-scale to rest at both ends and validate every 120 Hz command."""
        q = np.asarray(q, dtype=float)
        goal = np.asarray(point_xyz_m, dtype=float)
        if (type(steps) is not int or steps <= 0 or goal.shape != (3,) or not np.isfinite(goal).all()
                or q.shape != (len(self.names),) or not np.isfinite(q).all()):
            raise ValueError("Invalid top transfer path")
        start, _ = self.pose(q)
        delta = goal - start
        intervals = max(4, int(np.ceil(np.linalg.norm(delta) / .012)))
        knots = np.linspace(0., 1., intervals + 1)
        poses = [q]
        for u in knots[1:]:
            poses.append(self.solve(start + u * delta, poses[-1]))
        t = np.arange(1, steps + 1) / steps
        progress = t**3 * (10 - 15*t + 6*t**2)
        commands = CubicSpline(knots, poses)(progress)
        speed = np.abs(np.diff(np.vstack((q, commands)), axis=0)) * 120
        if (np.any(speed > self.velocity_limits) or np.any(commands < self.bounds[0])
                or np.any(commands > self.bounds[1])):
            raise ValueError("Top path exceeds URDF motion limits")
        for command, u in zip(commands, progress):
            self._check(command, start + u * delta)
        return commands


class G1InspectionIK(TopIK):
    """Present the held carton to the fixed G1 head camera, with the spindle at zero."""

    def __init__(self, urdf: Path):
        super().__init__(urdf)
        camera = ArmKinematics(urdf, 0., tip_link="d435_link")
        if len(self.names) != 7 or not camera.chain or camera.names:
            raise ValueError("Expected a G1 seven-axis arm and fixed d435_link")
        self.eye, self.camera = camera.transform(())

    def present(self, q, steps=360, above_a=None):
        """From the lift endpoint above A, move the -X side 200 mm in front of the lens."""
        q = np.asarray(q, dtype=float)
        if type(steps) is not int or steps <= 0 or q.shape != (7,) or not np.isfinite(q).all():
            raise ValueError("Invalid G1 presentation start")
        if above_a is None:
            above_a = np.asarray(default_tables("g1")[0]) + [0., 0., .180]
        # Rotate around optical +X to keep the tool out of the viewing cone.
        # The box centre is half a side behind the face, with a 3 mm cup gap.
        box = self.camera @ Rotation.from_euler("x", -88., degrees=True).as_matrix()
        goal = self.eye + .2625 * box[:, 0] + .0655 * box[:, 2]
        target = box @ self.transform(q)[1]
        seed = np.array([-.63188, 1.48390, -.50693, .01754, -1.61485, .56758, -1.37498])

        def residual(x):
            p, r = self.transform(x)
            return np.r_[p - goal, .12 * (r - target).ravel(), .001 * (x - seed)]

        fit = least_squares(residual, seed, bounds=self.bounds, gtol=1e-10, max_nfev=60)
        p, r = self.transform(fit.x)
        angle = Rotation.from_matrix(r @ target.T).magnitude()
        if not fit.success or np.linalg.norm(p - goal) > .00025 or angle > np.deg2rad(.1):
            raise ValueError("Unreachable G1 head inspection pose")

        # Raise the carton away from the neighbouring boxes and the parked right tool
        # before tilting. The offset vanishes at both ends of the quintic motion.
        bend = np.array([-.15, .26, 0., .10, 0., -.10, 0.])
        t = np.arange(1, steps + 1)[:, None] / steps
        s = t**3 * (10 - 15*t + 6*t**2)
        commands = q + s * (fit.x - q) + 4 * s * (1 - s) * bend
        speed = abs(np.diff(np.vstack((q, commands)), axis=0)) * 120
        if (np.any(speed > np.minimum(self.velocity_limits, 2.5))
                or np.any(commands < self.bounds[0]) or np.any(commands > self.bounds[1])):
            raise ValueError("G1 presentation exceeds motion limits")
        return commands
