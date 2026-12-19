"""[box_picking_R1 7584484 r1_perception/cuboid_tracker.py からコピー] Metric cuboid fitting and temporal tracking adapted from 05_leapmotion/02_test_box_tracking.

Coordinates are millimetres in the rectified camera frame. No camera SDK or
stereo network is required for the estimator.
"""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

try:
    from ._fit import depth_system
except ImportError:
    depth_system = None


def signed_distance(q, half):
    """Distance only, without computing gradients for gating and final RMS."""
    a = np.abs(q) - half
    outside = np.maximum(a, 0)
    norm = np.sqrt(np.einsum("ij,ij->i", outside, outside))
    return np.where(norm < 1e-9, np.maximum.reduce(a, axis=1), norm)


# Axis permutations for the six signed quarter turns, exact after rounding.
QUARTER_TURNS = Rotation.from_rotvec(
    np.vstack((np.eye(3), -np.eye(3))) * (np.pi / 2)).as_matrix().round()

EDGE_ABS_MM = 10.0        # depth jump between neighbouring samples that splits regions:
EDGE_REL = 0.06           #   max(EDGE_ABS_MM, EDGE_REL * Z)
PERP_COS = 0.30           # |n1.n2| below this counts as perpendicular (~72.5 deg)
ADJACENT_MM = 12.0        # faces must come this close to each other

# ---- tracking ---------------------------------------------------------------
SIZE_GROW = 0.3           # per-frame blend towards a LARGER observed face extent
SIZE_SHRINK = 0.02        # ... towards a smaller one (slow: hands occlude faces temporarily)
MIN_SIZE_SAMPLES = 40     # surface samples needed to measure an axis

# ---- "separated from the background" check ----------------------------------
SEP_MM = 15.0             # surroundings must be this much farther than the box's far corner
SEP_RING = (2, 5)         # ring just outside the projected box outline (grid dilations)

# ---- 2D cues: weighting in the joint fit (residual / sigma, Cauchy-robustified) ----
SDF_SIGMA_MM = 2.0        # depth point-to-surface noise
EDGE_SAMPLE_PX = 6        # spacing of edge samples along a projected box edge
EDGE_SEARCH_PX = 8        # search range along the edge normal
EDGE_MIN_GRAD = 6.0       # min |dI/dn| (grey levels per px) to accept a match
EDGE_SIGMA_PX = 1.5
EDGE_CAUCHY_PX = 2.5
EDGE_WEIGHT = 2.0
OUTER_ITERS = 2           # edge re-search rounds per frame
KLT_MAX = 80              # features kept on the box
KLT_MIN = 30              # top up below this
KLT_FB_PX = 1.0           # forward-backward consistency
KLT_DEPTH_TOL_MM = 8.0    # seed only where measured depth matches the box surface
KLT_SIGMA_PX = 1.0
KLT_CAUCHY_PX = 2.0
KLT_PRUNE_PX = 3.0        # drop features this far from the fitted pose
KLT_WEIGHT = 0.3
KLT_MIN_PNP = 10          # features needed for the 3D-3D pose prediction
KLT_3D_INLIER_MM = 6.0
KLT_MIN_EIG = 1e-3        # absolute corner strength (cornerMinEigenVal); rejects sensor-noise "corners" on plain faces
EDGE_SIZE_PRIOR = 0.2     # with edges on, half-sizes are fitted from edges; this keeps unobserved ones in place

def grid_normals(xyz, valid, k=2):
    """Unit normals from central differences on the organised grid, oriented
    towards the camera. Invalid where neighbours are missing or across depth jumps."""
    dx = np.zeros_like(xyz)
    dy = np.zeros_like(xyz)
    dx[:, k:-k] = xyz[:, 2 * k:] - xyz[:, :-2 * k]
    dy[k:-k, :] = xyz[2 * k:, :] - xyz[:-2 * k, :]
    n = np.cross(dy, dx)  # x right, y down, z forward -> points towards the camera
    norm = np.linalg.norm(n, axis=2)
    ok = valid.copy()
    ok[:, k:-k] &= valid[:, 2 * k:] & valid[:, :-2 * k]
    ok[k:-k, :] &= valid[2 * k:, :] & valid[:-2 * k, :]
    ok[:, :k] = ok[:, -k:] = ok[:k, :] = ok[-k:, :] = False
    z = xyz[..., 2]
    jump = np.maximum(np.abs(dx[..., 2]), np.abs(dy[..., 2]))
    ok &= (norm > 1e-6) & (jump < 0.25 * np.maximum(z, 1.0))
    n = n / np.maximum(norm, 1e-9)[..., None]
    flip = np.sum(n * xyz, axis=2) > 0  # make n . (camera - p) > 0
    n[flip] *= -1
    return n, ok


def depth_regions(cfg, xyz, valid):
    """Connected regions of the depth grid, split at depth discontinuities."""
    z = xyz[..., 2]
    thr = np.maximum(EDGE_ABS_MM, EDGE_REL * z)
    edge = np.zeros_like(valid)
    jx = np.abs(np.diff(z, axis=1)) > thr[:, :-1]
    jy = np.abs(np.diff(z, axis=0)) > thr[:-1, :]
    edge[:, :-1] |= jx
    edge[:, 1:] |= jx
    edge[:-1, :] |= jy
    edge[1:, :] |= jy
    mask = (valid & ~edge).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=4)
    regions = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] >= cfg.min_region_samples:
            sel = labels == i
            regions.append((float(np.median(z[sel])), sel))
    regions.sort(key=lambda r: r[0])  # nearest first
    return regions


def patch_area_weights(pts, nrm, P, step):
    """Surface area (mm^2) each grid sample represents, so faces compete by
    metric area rather than pixel count."""
    z = pts[:, 2]
    ray = pts / np.maximum(np.linalg.norm(pts, axis=1, keepdims=True), 1e-6)
    cos = np.clip(np.abs(np.sum(ray * nrm, axis=1)), 0.2, 1.0)
    return (step * z / P[0, 0]) * (step * z / P[1, 1]) / cos


def extract_planes(cfg, pts, nrm, area, grid_rc, grid_shape, rng, scorer=None):
    """Normal-aware sequential RANSAC. Each plane keeps only its largest
    image-connected inlier blob. Returns list of dicts (n, d, idx, area, rms)."""
    cos_t = np.cos(np.deg2rad(cfg.plane_angle_deg))
    remaining = np.arange(len(pts))
    planes = []
    for _ in range(cfg.max_planes):
        if remaining.size < 60:
            break
        sub = remaining if remaining.size <= 2500 else rng.choice(remaining, 2500, replace=False)
        cand = rng.choice(remaining, min(150, remaining.size), replace=False)
        N = nrm[cand]                                      # (C,3) hypothesis normals
        D = -np.sum(N * pts[cand], axis=1)                 # (C,)
        if scorer is not None:
            samples = np.column_stack((pts[sub], nrm[sub], area[sub]))
            score = scorer.score(samples, np.column_stack((N, D)), cfg.plane_dist_mm, cos_t)
        else:
            dist = np.abs(pts[sub] @ N.T + D)                  # (S,C)
            agree = (nrm[sub] @ N.T) > cos_t
            score = ((dist < cfg.plane_dist_mm) & agree).T @ area[sub]
        b = int(np.argmax(score))
        n, d = N[b], D[b]
        for _ in range(2):  # refine on all remaining points
            inl = remaining[(np.abs(pts[remaining] @ n + d) < cfg.plane_dist_mm) & ((nrm[remaining] @ n) > cos_t)]
            if inl.size < 30:
                break
            c = pts[inl].mean(axis=0)
            _, _, vt = np.linalg.svd(pts[inl] - c, full_matrices=False)
            n = vt[2] if vt[2] @ (-c) > 0 else -vt[2]
            d = -n @ c
        if inl.size < 30:
            remaining = np.setdiff1d(remaining, cand[b:b + 1])
            continue
        # largest connected blob in the image grid
        m = np.zeros(grid_shape, np.uint8)
        m[grid_rc[0][inl], grid_rc[1][inl]] = 1
        nl, lab = cv2.connectedComponents(m, connectivity=8)
        if nl > 2:
            labs = lab[grid_rc[0][inl], grid_rc[1][inl]]
            keep = labs == np.bincount(labs)[1:].argmax() + 1
            blob = inl[keep]
        else:
            blob = inl
        rms = float(np.sqrt(np.mean((pts[blob] @ n + d) ** 2)))
        planes.append(dict(n=n, d=d, idx=blob, area=float(area[blob].sum()), rms=rms))
        remaining = np.setdiff1d(remaining, inl)
    return planes


def in_plane_extent(points, a, b):
    pa, pb = points @ a, points @ b
    return (np.percentile(pa, 98) - np.percentile(pa, 2), np.percentile(pb, 98) - np.percentile(pb, 2))


def plane_basis(n):
    a = np.cross(n, [0.0, 1.0, 0.0])
    if np.linalg.norm(a) < 0.3:
        a = np.cross(n, [1.0, 0.0, 0.0])
    a /= np.linalg.norm(a)
    return a, np.cross(n, a)


def faces_adjacent(pa, pb):
    """Min distance between two (subsampled) point sets < ADJACENT_MM."""
    sa = pa[:: max(1, len(pa) // 300)]
    sb = pb[:: max(1, len(pb) // 300)]
    d2 = ((sa[:, None, :] - sb[None, :, :]) ** 2).sum(axis=2)
    return float(np.sqrt(d2.min())) < ADJACENT_MM


def box_from_faces(pts, faces):
    """Pose + half-sizes from 2-3 faces; faces[0] is the front (most visible)."""
    front = faces[0]
    z = front["n"]  # outward normal (towards camera)
    fp = pts[front["idx"]]
    a = faces[1]["n"] - (faces[1]["n"] @ z) * z
    a /= np.linalg.norm(a)
    b = np.cross(z, a)
    ea, eb = in_plane_extent(fp, a, b)
    x = a if ea >= eb else b
    if x[0] < 0:  # cosmetic: x points to image-right at initialisation
        x = -x
    y = np.cross(z, x)
    R = np.stack((x, y, z), axis=1)

    allp = pts[np.concatenate([f["idx"] for f in faces])]
    q = allp @ R
    lo = np.percentile(q, 1, axis=0)
    hi = np.percentile(q, 99, axis=0)
    z_front = float(np.median(fp @ z))
    size = hi - lo
    sp = pts[np.concatenate([f["idx"] for f in faces[1:]])] @ z
    depth = z_front - float(np.percentile(sp, 2))
    centre_local = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, z_front - depth / 2])
    t = R @ centre_local
    half = np.array([size[0] / 2, size[1] / 2, depth / 2])
    return R, t, half


def box_sdf(q, half):
    """Signed distance of box-frame points q (N,3) to the box surface, and its
    gradient w.r.t. q (outward unit normal of the closest surface feature)."""
    a = np.abs(q) - half
    out = np.maximum(a, 0.0)
    out_n = np.linalg.norm(out, axis=1)
    inside = out_n < 1e-9
    k = np.argmax(a, axis=1)
    sdf = np.where(inside, a[np.arange(len(q)), k], out_n)
    sgn = np.where(q >= 0, 1.0, -1.0)
    g_out = sgn * out / np.maximum(out_n, 1e-9)[:, None]
    g_in = np.zeros_like(q)
    g_in[np.arange(len(q)), k] = sgn[np.arange(len(q)), k]
    g = np.where(inside[:, None], g_in, g_out)
    return sdf, g


def pinhole(P, X):
    """Projection uv (N,2) and its Jacobian d(uv)/dX (N,2,3)."""
    f, fy, cx, cy = P[0, 0], P[1, 1], P[0, 2], P[1, 2]
    z = np.maximum(X[:, 2], 1e-3)
    uv = np.stack((f * X[:, 0] / z + cx, fy * X[:, 1] / z + cy), axis=1)
    J = np.zeros((len(X), 2, 3))
    J[:, 0, 0] = f / z
    J[:, 0, 2] = -f * X[:, 0] / z ** 2
    J[:, 1, 1] = fy / z
    J[:, 1, 2] = -fy * X[:, 1] / z ** 2
    return uv, J


def fit_box(cfg, pts, R, t, half, iters, P=None, edges=None, klt=None, fit_size=False):
    """Robust Gauss-Newton for the box pose. Perturbation in the box frame:
    R <- R exp([w]x), t <- t + R dt; X = t + R q moves by R(dt + w x q).

    Terms (each residual / sigma, Cauchy-weighted):
      depth : SDF of each 3D point                     J = [-(q x g), -g]
      edges : n2 . (proj(X) - m), model edge point q     J = [q x a, a], a = R^T J_pi^T n2
      klt   : proj(X) - m (2 rows), anchored point q     J = [q x a_k, a_k], a_k = row k of J_pi R

    fit_size (needs edges): also solve the half-sizes h. Edge samples are
    q = c * h, so image edges pin each visible extent (dq/dh = c). Depth is
    deliberately left out of the size Jacobian (its boundary blur shrinks
    faces and thickens the box). A prior (EDGE_SIZE_PRIOR) holds axes that no
    edge observes. Without edges, size must not be fitted (it would grow into
    unobserved space); use update_size() instead.
    """
    return_size = fit_size  # callers asking for size always get 5 values back
    fit_size = fit_size and edges is not None and len(edges["c"]) > 0  # no edge matches -> size unchanged
    n = 9 if fit_size else 6
    half0 = half.copy()
    for _ in range(iters):
        q = (pts - t) @ R
        if depth_system is not None and getattr(cfg, "native_fit", True):
            H, b = depth_system(q, half, cfg.cauchy_mm, SDF_SIGMA_MM, n)
        else:
            r, g = box_sdf(q, half)
            w = 1.0 / (1.0 + (r / cfg.cauchy_mm) ** 2) / SDF_SIGMA_MM ** 2
            # depth does not inform size here: boundary-blurred depth biases extents
            J = np.hstack((-np.cross(q, g), -g, np.zeros_like(g)))[:, :n]
            H = J.T @ (w[:, None] * J)
            b = J.T @ (w * r)
        if edges is not None and len(edges["c"]):
            qe = edges["c"] * half
            uv, Jp = pinhole(P, qe @ R.T + t)
            re = np.sum(edges["n2"] * (uv - edges["m"]), axis=1)
            a = np.einsum("ni,nij->nj", edges["n2"], Jp) @ R
            Je = np.hstack((np.cross(qe, a), a, a * edges["c"]))[:, :n]
            we = EDGE_WEIGHT / (1.0 + (re / EDGE_CAUCHY_PX) ** 2) / EDGE_SIGMA_PX ** 2
            we *= edges.get("weight", 1.0)
            H += Je.T @ (we[:, None] * Je)
            b += Je.T @ (we * re)
        if klt is not None and len(klt["q"]):
            uv, Jp = pinhole(P, klt["q"] @ R.T + t)
            rk = uv - klt["m"]                                   # (M,2)
            A = Jp @ R                                           # (M,2,3)
            wk = KLT_WEIGHT / (1.0 + (np.linalg.norm(rk, axis=1) / KLT_CAUCHY_PX) ** 2) / KLT_SIGMA_PX ** 2
            for row in range(2):
                Jk = np.hstack((np.cross(klt["q"], A[:, row]), A[:, row], np.zeros((len(rk), 3))))[:, :n]
                H += Jk.T @ (wk[:, None] * Jk)
                b += Jk.T @ (wk * rk[:, row])
        H[np.arange(n), np.arange(n)] += 1e-3 * (np.trace(H) / n + 1e-6)
        if fit_size:
            lam = EDGE_SIZE_PRIOR * np.trace(H[:6, :6]) / 6 * 1e-2
            H[6:, 6:] += lam * np.eye(3)
            b[6:] += lam * (half - half0)
        try:
            delta = -np.linalg.solve(H, b)
        except np.linalg.LinAlgError:
            break
        R = R @ Rotation.from_rotvec(delta[:3]).as_matrix()
        t = t + R @ delta[3:6]
        if fit_size:
            half = np.clip(half + delta[6:], 3.0, cfg.max_edge_mm / 2)
        if np.linalg.norm(delta[:3]) < 1e-4 and np.linalg.norm(delta[3:]) < 0.02:
            break
    q = (pts - t) @ R
    r = signed_distance(q, half)
    inl = np.abs(r) < cfg.cauchy_mm
    rms = float(np.sqrt(np.mean(r[inl] ** 2))) if inl.any() else np.inf
    U, _, Vt = np.linalg.svd(R)  # re-orthonormalise
    if return_size:
        return U @ Vt, t, int(inl.sum()), rms, half
    return U @ Vt, t, int(inl.sum()), rms


def update_size(cfg, pts, R, t, half, grow=SIZE_GROW, shrink=SIZE_SHRINK):
    """Measure each box axis k from points on the (unbounded-in-k) planes of the
    faces parallel to it, then blend: fast towards a larger extent, slowly
    towards a smaller one. Points are matched to face PLANES, not the current
    box surface, so a too-small box can still see its faces extend beyond it
    (the caller's gate limits how far). The centre moves only as needed to keep
    covering the measured extent."""
    q = (pts - t) @ R
    half, shift = half.copy(), np.zeros(3)
    for k in range(3):
        vals = []
        for j in range(3):
            if j == k:
                continue
            m = 3 - j - k  # the remaining axis
            in_m = np.abs(q[:, m]) < half[m] + cfg.cauchy_mm
            for s in (-1.0, 1.0):
                on = in_m & (np.abs(q[:, j] - s * half[j]) < cfg.cauchy_mm)
                if on.sum() >= MIN_SIZE_SAMPLES // 2:
                    vals.append(q[on, k])
        if not vals or sum(len(v) for v in vals) < MIN_SIZE_SAMPLES:
            continue
        lo, hi = np.percentile(np.concatenate(vals), [1, 99])
        target = 0.5 * (hi - lo)
        a = grow if target > half[k] else shrink
        new = min(max(3.0, half[k] + a * (target - half[k])), cfg.max_edge_mm / 2)
        mid = 0.5 * (lo + hi)
        # place the box so it still covers [lo, hi] with its (possibly larger) new size,
        # moving the centre as little as possible
        shift[k] = np.clip(0.0, hi - new, lo + new) if new >= target else mid
        half[k] = new
    return half, t + R @ shift


def box_corners(R, t, half):
    s = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
    return (s * half) @ R.T + t, s


def separation_ratio(xyz, seen, grid_valid, P, R, t, half, step):
    """Fraction of a thin ring just outside the box's projected outline whose
    depth is clearly behind the box (or has no depth at all). A box held in
    front of the scene scores high (the hand covers only part of the ring); a
    box-like patch of a larger surface (desk, wall, shelf) scores low."""
    C, _ = box_corners(R, t, half)
    if C[:, 2].min() < 1.0:
        return 0.0
    uv = np.round(project(P, C) / step).astype(np.int32)
    g = np.zeros(xyz.shape[:2], np.uint8)
    cv2.fillConvexPoly(g, cv2.convexHull(uv), 1)
    k = np.ones((3, 3), np.uint8)
    ring = (cv2.dilate(g, k, iterations=SEP_RING[1]) > 0) & (cv2.dilate(g, k, iterations=SEP_RING[0]) == 0)
    ring &= grid_valid
    n = int(ring.sum())
    if n < 10:
        return 0.0
    behind = ~seen | (xyz[..., 2] > C[:, 2].max() + SEP_MM)
    return float((ring & behind).sum()) / n


# =========================================================================== #
# 2D cues
# =========================================================================== #
def image_gradients(img):
    g = cv2.GaussianBlur(img, (3, 3), 0).astype(np.float32)
    return cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3) / 8.0, cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3) / 8.0


def visible_faces(R, t, half):
    """{(axis, sign): True} for faces whose outward normal points at the camera."""
    vis = {}
    for m in range(3):
        for s in (-1.0, 1.0):
            c = t + s * half[m] * R[:, m]
            vis[(m, s)] = float((s * R[:, m]) @ (-c)) > 0.05 * np.linalg.norm(c)
    return vis


def box_edge_samples(P, R, t, half):
    """Coefficients c (q = c * half, box frame) of samples along the visible box
    edges and the 2D unit normal of each projected edge."""
    vis = visible_faces(R, t, half)
    Q, N2 = [], []
    for k in range(3):
        a, b = [i for i in range(3) if i != k]
        for sa in (-1.0, 1.0):
            for sb in (-1.0, 1.0):
                if not (vis[(a, sa)] or vis[(b, sb)]):
                    continue
                q0 = np.zeros(3)
                q0[a], q0[b], q0[k] = sa * half[a], sb * half[b], -half[k]
                q1 = q0.copy()
                q1[k] = half[k]
                uv = project(P, np.stack((q0, q1)) @ R.T + t)
                d = uv[1] - uv[0]
                L = float(np.linalg.norm(d))
                if L < 2 * EDGE_SAMPLE_PX:
                    continue
                n = max(2, int(L / EDGE_SAMPLE_PX))
                tau = np.linspace(0.12, 0.88, n)  # skip corners
                c = np.zeros((n, 3))
                c[:, a], c[:, b], c[:, k] = sa, sb, 2 * tau - 1  # q = c * half
                Q.append(c)
                N2.append(np.repeat([[-d[1] / L, d[0] / L]], n, axis=0))
    if not Q:
        return np.zeros((0, 3)), np.zeros((0, 2))
    return np.concatenate(Q), np.concatenate(N2)


def edge_observations(grad, valid_mask, P, R, t, half, depth=None):
    """Match each edge sample to the strongest gradient along its 2D normal."""
    gx, gy = grad
    C, N2 = box_edge_samples(P, R, t, half)
    if not len(C):
        return {"c": C, "n2": N2, "m": np.zeros((0, 2))}
    Q = C * half
    uv = project(P, Q @ R.T + t)
    offs = np.arange(-EDGE_SEARCH_PX, EDGE_SEARCH_PX + 1, dtype=np.float64)
    S = uv[:, None, :] + offs[None, :, None] * N2[:, None, :]
    h, w = valid_mask.shape
    ui, vi = np.round(S[..., 0]).astype(int), np.round(S[..., 1]).astype(int)
    inb = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
    ui, vi = np.clip(ui, 0, w - 1), np.clip(vi, 0, h - 1)
    inb &= valid_mask[vi, ui]
    gp = np.abs(gx[vi, ui] * N2[:, 0:1] + gy[vi, ui] * N2[:, 1:2]) * inb
    prior = np.exp(-0.5 * (offs / EDGE_SEARCH_PX) ** 2)  # mild preference for the predicted spot
    k = np.argmax(gp * prior, axis=1)
    rows = np.arange(len(Q))
    best = gp[rows, k]
    ok = (best > EDGE_MIN_GRAD) & (k > 0) & (k < len(offs) - 1) & inb.all(axis=1)
    km, kp = np.clip(k - 1, 0, len(offs) - 1), np.clip(k + 1, 0, len(offs) - 1)
    g0, gm, gpl = best, gp[rows, km], gp[rows, kp]
    den = gm - 2 * g0 + gpl
    sub = np.where(np.abs(den) > 1e-6, 0.5 * (gm - gpl) / np.where(np.abs(den) > 1e-6, den, 1.0), 0.0)
    o = offs[k] + np.clip(sub, -0.5, 0.5)
    m = uv + o[:, None] * N2
    matches = {"c": C[ok], "n2": N2[ok], "m": m[ok]}
    if depth is not None:
        # Boost only gradients parallel to the projected edge, with support
        # from a neighboring sample on that same edge. Ignore isolated texture.
        pixels = vi[rows, k], ui[rows, k]
        aligned = best >= 0.9 * np.hypot(gx[pixels], gy[pixels])
        reliable = ok & aligned
        # Samples on one edge share two fixed signed box coordinates.
        same_edge = np.sum(C[1:] == C[:-1], axis=1) == 2
        paired = same_edge & reliable[:-1] & reliable[1:] & (np.abs(np.diff(o)) < EDGE_CAUCHY_PX)
        coherent = np.r_[paired, False] | np.r_[False, paired]
        missing = np.any(depth[vi, ui] == 0, axis=1)
        matches["weight"] = np.where(coherent, np.where(missing, 8., 2.), 1.)[ok]
    return matches


def ray_box(P, R, t, half, uv):
    """Cast camera rays through pixels uv onto the box. Returns box-frame hit
    points q (N,3), camera depth Z (N,), hit mask."""
    d = np.stack(((uv[:, 0] - P[0, 2]) / P[0, 0], (uv[:, 1] - P[1, 2]) / P[1, 1], np.ones(len(uv))), axis=1)
    o = -R.T @ t
    db = d @ R
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-half - o) / db
        t2 = (half - o) / db
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 0)
    q = o + tmin[:, None] * db
    return q, tmin, hit


class FeatureTracker:
    """KLT features anchored to box-frame 3D points."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.uv = np.zeros((0, 2), np.float32)
        self.q = np.zeros((0, 3))

    def __len__(self):
        return len(self.uv)

    def track(self, prev, img):
        if not len(self.uv):
            return
        lk = dict(winSize=(21, 21), maxLevel=3,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
        p0 = self.uv.reshape(-1, 1, 2)
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(prev, img, p0, None, **lk)
        p0r, st2, _ = cv2.calcOpticalFlowPyrLK(img, prev, p1, None, **lk)
        fb = np.linalg.norm((p0 - p0r).reshape(-1, 2), axis=1)
        good = (st1.ravel() == 1) & (st2.ravel() == 1) & (fb < KLT_FB_PX)
        self.uv, self.q = p1.reshape(-1, 2)[good], self.q[good]

    def keep(self, mask):
        self.uv, self.q = self.uv[mask], self.q[mask]

    def prune(self, P, R, t):
        if len(self.uv):
            err = np.linalg.norm(project(P, self.q @ R.T + t) - self.uv, axis=1)
            self.keep(err < KLT_PRUNE_PX)

    def seed(self, img, P, R, t, half, xyz, valid, valid_mask):
        """Add corners on visible faces whose measured depth agrees with the box."""
        need = KLT_MAX - len(self.uv)
        if need <= 0:
            return
        mask = np.zeros(img.shape, np.uint8)
        for (m, s), vis in visible_faces(R, t, half).items():
            if not vis:
                continue
            a, b = [i for i in range(3) if i != m]
            corners = []
            for sa, sb in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                q = np.zeros(3)
                q[m], q[a], q[b] = s * half[m], sa * half[a], sb * half[b]
                corners.append(q)
            uv = project(P, np.array(corners) @ R.T + t)
            cv2.fillConvexPoly(mask, np.round(uv).astype(np.int32), 255)
        mask = cv2.erode(mask, np.ones((3, 3), np.uint8), iterations=6)
        mask[~valid_mask] = 0
        for u, v in self.uv:
            cv2.circle(mask, (int(u), int(v)), 7, 0, -1)
        # Keep a halo for the gradient, 7x7 structure tensor and local maxima.
        x, y, w, h = cv2.boundingRect(mask)
        if not w:
            return
        left, top = max(x - 6, 0), max(y - 6, 0)
        roi = np.s_[top:y+h+6, left:x+w+6]
        pts = cv2.goodFeaturesToTrack(img[roi], maxCorners=need, qualityLevel=0.02,
                                      minDistance=7, mask=mask[roi], blockSize=7)
        if pts is None:
            return
        uv = pts.reshape(-1, 2)
        eig = cv2.cornerMinEigenVal(img[roi], 7, 3)
        uv = uv[eig[uv[:, 1].astype(int), uv[:, 0].astype(int)] > KLT_MIN_EIG]
        uv += (left, top)
        if not len(uv):
            return
        q, z_hit, hit = ray_box(P, R, t, half, uv.astype(np.float64))
        gi = np.clip((uv[:, 1] / self.cfg.step).astype(int), 0, valid.shape[0] - 1)
        gj = np.clip((uv[:, 0] / self.cfg.step).astype(int), 0, valid.shape[1] - 1)
        ok = hit & valid[gi, gj] & (np.abs(xyz[gi, gj, 2] - z_hit) < KLT_DEPTH_TOL_MM)
        self.uv = np.concatenate((self.uv, uv[ok].astype(np.float32)))
        self.q = np.concatenate((self.q, q[ok]))

    def predict(self, xyz, valid, R, t, rng):
        """Pose prediction from 3D-3D correspondences: each tracked feature's
        box-frame anchor q <-> its measured 3D point in this frame's depth.
        RANSAC over triples + Kabsch. (Image-only PnP is ill-conditioned here:
        the features usually lie on one face.) Returns (R, t) or None."""
        if len(self.uv) < KLT_MIN_PNP:
            return None
        gi = np.clip(np.round(self.uv[:, 1] / self.cfg.step).astype(int), 0, valid.shape[0] - 1)
        gj = np.clip(np.round(self.uv[:, 0] / self.cfg.step).astype(int), 0, valid.shape[1] - 1)
        ok = valid[gi, gj]
        if ok.sum() < KLT_MIN_PNP:
            return None
        Q, X = self.q[ok], xyz[gi[ok], gj[ok]].astype(np.float64)
        # Preserve the RNG sequence and first-winner tie rule while batching
        # the small SVDs and scoring all motion hypotheses in one pass.
        idx = np.array([rng.choice(len(Q), 3, replace=False) for _ in range(60)])
        a, b, c = Q[idx].transpose(1, 0, 2)
        idx = idx[np.linalg.norm(np.cross(b - a, c - a), axis=1) >= 50.0]
        if not len(idx):
            return None
        src, dst = Q[idx], X[idx]
        ca, cb = src.mean(axis=1, keepdims=True), dst.mean(axis=1, keepdims=True)
        u, _, vt = np.linalg.svd((src - ca).transpose(0, 2, 1) @ (dst - cb))
        u[:, :, 2] *= np.sign(np.linalg.det(u @ vt))[:, None]
        rt = u @ vt
        residual = Q @ rt + (cb - ca @ rt) - X
        inliers = np.linalg.norm(residual, axis=2) < KLT_3D_INLIER_MM
        best_inl = inliers[np.argmax(inliers.sum(axis=1))]
        if best_inl.sum() < KLT_MIN_PNP:
            return None
        R2, t2 = kabsch(Q[best_inl], X[best_inl])
        ang = np.degrees(np.linalg.norm(Rotation.from_matrix(R.T @ R2).as_rotvec()))
        if np.linalg.norm(t2 - t) > 80.0 or ang > 60.0:  # implausible jump
            return None
        return R2, t2


def kabsch(A, B):
    """Rigid (R, t) minimising |R a + t - b|^2 over paired rows of A, B."""
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


# =========================================================================== #
# Detector / tracker
# =========================================================================== #
class BoxTracker:
    def __init__(self, P, cfg, valid_mask):
        self.P, self.cfg, self.valid_mask = P, cfg, valid_mask
        self.grid_valid = valid_mask[::self.cfg.step, ::self.cfg.step]
        h, w = valid_mask.shape
        self.ray_x = (np.arange(0, w, cfg.step, dtype=np.float32) - P[0, 2]) / P[0, 0]
        self.ray_y = (np.arange(0, h, cfg.step, dtype=np.float32) - P[1, 2]) / P[1, 1]
        self.rng = np.random.default_rng(0)
        # Extra candidates must not change RANSAC samples on subsequent primary searches.
        self.fallback_rng = np.random.default_rng(0)
        self.scorer = None
        if getattr(cfg, "cuda_planes", False):
            if getattr(cfg, "jetson_worker", False):
                from .jetson_planes import Scorer
            else:
                from ._planes import Scorer
            self.scorer = Scorer()
        self.features = FeatureTracker(cfg)
        self.img = self.grad = None
        self.use_edges, self.use_klt = self.cfg.use_edges, self.cfg.use_klt
        self.reset()
        self.refine_size = cfg.refine_size

    def reset(self):
        self.prev_img = None
        self.tracking = False
        self.R = self.t = self.half = None
        self.delta_R = np.eye(3)
        self.v = np.zeros(3)
        self.inliers, self.rms = 0, np.inf
        self.sep, self.low_sep = 0.0, 0
        self.features.reset()
        self.has_region = False
        self.rejected_size = None

    def update(self, depth_mm, img=None, region=None, accept_size=None):
        step = self.cfg.step
        z = depth_mm[::step, ::step].astype(np.float32)
        xyz = np.dstack((self.ray_x * z, self.ray_y[:, None] * z, z))
        seen = self.grid_valid & (z > 0)
        low, high = self.cfg.z_range_mm
        if region is not None:
            # The supporting shelf is background for the separation ring.
            seen &= region(xyz)
        valid = seen & (z >= low) & (z <= high)
        self.img = img
        self.grad = image_gradients(img) if img is not None and self.use_edges else None
        tracked = self.tracking and self.track(xyz, valid, seen, depth_mm)
        if not tracked:
            self.reset()
            self.detect(xyz, valid, seen, accept_size)
        self.prev_img = img
        return self.tracking, tracked

    # -- detection -----------------------------------------------------------
    def detect(self, xyz, valid, seen, accept_size=None):
        nrm_grid, nvalid = grid_normals(xyz, valid)
        regions = depth_regions(self.cfg, xyz, valid & nvalid)
        self.has_region = bool(regions)
        # Preserve nearest-first acquisition. Small foreground objects can hide a
        # large target beyond this budget, so also try the best sampled regions.
        candidates = regions[:3]
        if accept_size is not None:
            largest = sorted(regions, key=lambda r: -np.count_nonzero(r[1]))[:3]
            candidates.extend(r for r in largest if all(r is not c for c in candidates))
        rng = self.rng
        for index, (_, sel) in enumerate(candidates):
            if index >= 3:
                rng = self.fallback_rng
            rc = np.nonzero(sel)
            pts, nrm = xyz[rc], nrm_grid[rc]
            area = patch_area_weights(pts, nrm, self.P, self.cfg.step)
            planes = extract_planes(self.cfg, pts, nrm, area, rc, sel.shape, rng, self.scorer)
            faces = []
            for pl in planes:
                fp = pts[pl["idx"]]
                ea, eb = in_plane_extent(fp, *plane_basis(pl["n"]))
                lo, hi = self.cfg.face_edge_range_mm
                if pl["area"] >= self.cfg.min_face_area_mm2 and lo <= min(ea, eb) and max(ea, eb) <= hi and pl["rms"] < 3.0:
                    faces.append(pl)
            if not faces:
                continue
            faces.sort(key=lambda f: -f["area"])
            front = faces[0]
            chosen = [front]
            for f in faces[1:]:
                if len(chosen) == 3:
                    break
                if all(abs(f["n"] @ c["n"]) < PERP_COS for c in chosen) and any(
                        faces_adjacent(pts[f["idx"]], pts[c["idx"]]) for c in chosen):
                    chosen.append(f)
            if len(chosen) < 2:  # a single plane cannot establish thickness
                continue
            R, t, half = box_from_faces(pts, chosen)
            if half[2] * 2 < self.cfg.min_edge_mm:
                continue
            box_pts = pts[np.concatenate([f["idx"] for f in chosen])]
            R, t, inl, rms = fit_box(self.cfg, box_pts, R, t, half, self.cfg.gn_iters)
            # Face fits miss the face borders (normals are invalid near edges):
            # re-measure the size from ALL nearby samples (incl. edge pixels).
            near = xyz[valid]
            near = near[np.abs(signed_distance((near - t) @ R, half)) < self.cfg.detect_gate_mm]
            for _ in range(3):
                half, t = update_size(self.cfg, near, R, t, half, grow=1.0, shrink=0.5)
                R, t, inl, rms = fit_box(self.cfg, near, R, t, half, self.cfg.gn_iters)
            if inl < self.cfg.min_inliers or rms > self.cfg.max_rms_mm:
                continue
            sep = separation_ratio(xyz, seen, self.grid_valid, self.P, R, t, half, self.cfg.step)
            if sep < self.cfg.sep_min_detect:  # part of a bigger surface, not a free-standing box
                continue
            if self.img is not None and self.use_edges:  # snap pose AND size to image edges
                for _ in range(OUTER_ITERS + 1):
                    edges = edge_observations(self.grad, self.valid_mask, self.P, R, t, half)
                    R, t, inl, rms, half = fit_box(self.cfg, near, R, t, half, self.cfg.gn_iters // OUTER_ITERS, self.P, edges,
                                                   fit_size=True)
            if accept_size is not None and not accept_size(2 * half):
                if self.rejected_size is None:
                    self.rejected_size = 2 * half
                rng = self.fallback_rng
                continue
            self.R, self.t, self.half = R, t, half
            self.sep, self.low_sep = sep, 0
            self.v[:] = 0
            self.features.reset()
            if self.img is not None and self.use_klt:
                self.features.seed(self.img, self.P, R, t, half, xyz, valid, self.valid_mask)
            self.tracking = True
            self.inliers, self.rms = inl, rms
            return True
        return False

    # -- tracking --------------------------------------------------------------
    def motion_seed(self, xyz, valid, R, t):
        """Compare candidate poses against visible depth before local point association."""
        if getattr(self.cfg, "stationary_table", False):
            return R, t
        # Sample camera rays around each projected centre at a common metric scale.
        grid = np.linspace(-1, 1, 15) * np.linalg.norm(self.half)
        x, y = np.meshgrid(grid, grid)
        offsets = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))

        def score(rot, pos, scale):
            rays = pos[:, None, :] + offsets
            rays /= np.maximum(rays[:, :, 2:], 1e-3)
            u = np.rint((rays[:, :, 0] * self.P[0, 0] + self.P[0, 2]) / self.cfg.step).astype(int)
            v = np.rint((rays[:, :, 1] * self.P[1, 1] + self.P[1, 2]) / self.cfg.step).astype(int)
            h, w = valid.shape
            inside = (u >= 0) & (v >= 0) & (u < w) & (v < h)
            np.clip(u, 0, w - 1, out=u)
            np.clip(v, 0, h - 1, out=v)
            center = pos[:, None, :] @ rot
            with np.errstate(divide='ignore', invalid='ignore'):
                direction = rays @ rot
                a = (center - self.half) / direction
                b = (center + self.half) / direction
            front = np.minimum(a, b).max(axis=2)
            hit = (front > 0) & (front <= np.maximum(a, b).min(axis=2))
            residual = (xyz[v, u, 2] - front) / scale
            match = np.where(hit & inside & valid[v, u], 1 / (1 + residual**2), 0)
            return match.sum(axis=1) / np.maximum(hit.sum(axis=1), 1)

        # Test the feature/damped prediction, a stop, and continued rigid motion.
        # Only extrapolate a full step when current depth supports it.
        rotations = np.stack([R, self.R, self.R @ self.delta_R])
        centers = np.stack([t, self.t, self.t + self.v])
        support = score(rotations, centers, self.cfg.cauchy_mm * 2)
        if support[0] > 0.6:
            return R, t
        if support[2] > 0.6 and support[2] > support[1]:
            return rotations[2], centers[2]
        best = support[:2].argmax()
        R, t = rotations[best], centers[best]
        # Alternate translation and local-axis rotation, halving the search
        # radius each round. Keep the fine fit's point gate unchanged.
        shifts = np.indices((3, 3, 3)).reshape(3, -1).T - 1
        axes = np.vstack([np.zeros(3), np.eye(3), -np.eye(3)])
        shifts[[0, 13]] = shifts[[13, 0]]  # Prefer no movement on ties.
        for step in (2., 1., .5, .25):
            scale = max(6., 10 * step)
            positions = t + shifts * self.cfg.gate_mm * step
            positions = positions[positions[:, 2] > np.linalg.norm(self.half)]
            if len(positions):
                t = positions[score(R, positions, scale).argmax()]
            rotations = R @ Rotation.from_rotvec(axes * np.deg2rad(15 * step)).as_matrix()
            R = rotations[score(rotations, t[None], scale).argmax()]
        return R, t

    def consistent_axes(self, R, t, half, klt):
        """Resolve a quarter-turn ambiguity only for a known cube."""
        if not self.cfg.sizes_mm or not all(max(s) == min(s) for s in self.cfg.sizes_mm):
            return R, half
        # Predict in the previous box frame. Damping prevents a sudden stop
        # from carrying the axes through another quarter turn.
        expected = 0.55 * Rotation.from_matrix(self.delta_R).as_rotvec()
        relative = self.R.T @ R
        # Leave small updates alone, including genuine stops and reversals.
        if np.trace(relative) > 1 + 2 * np.cos(np.deg2rad(25)):
            return R, half
        predicted = Rotation.from_rotvec(expected).as_matrix()
        cost = Rotation.from_matrix(predicted.T @ relative @ QUARTER_TURNS).magnitude()
        best = cost.argmin()
        if cost[best] + np.deg2rad(6) >= Rotation.from_matrix(predicted.T @ relative).magnitude():
            return R, half
        change = QUARTER_TURNS[best]
        candidate = R @ change
        if klt is not None:
            def votes(rotation):
                uv = project(self.P, klt["q"] @ rotation.T + t)
                return np.count_nonzero(np.linalg.norm(uv - klt["m"], axis=1) < KLT_PRUNE_PX)
            if votes(R) >= votes(candidate) + 3:
                return R, half
        # Permuting dimensions with the axes leaves every 3D corner unchanged.
        return candidate, np.abs(change.T) @ half

    def tracking_roi(self, R, t):
        # The expanded cuboid contains every possible SDF inlier. Keep the
        # full grid for motion prediction, separation tests and reacquisition.
        corners, _ = box_corners(R, t, self.half + self.cfg.gate_mm)
        if corners[:, 2].min() <= 0:
            return np.s_[:, :]
        uv = project(self.P, corners) / self.cfg.step
        x, y = np.maximum(0, np.floor(uv.min(axis=0)).astype(int) - 1)
        right, bottom = np.maximum(0, np.ceil(uv.max(axis=0)).astype(int) + 2)
        return np.s_[y:bottom, x:right]

    def track(self, xyz, valid, seen, depth_mm=None):
        R_pred, t_pred = self.R, self.t + 0.5 * self.v
        # Track anchored features and estimate rigid motion from matching depths.
        klt = None
        use_klt = self.use_klt and self.img is not None and self.prev_img is not None
        if not use_klt:
            self.features.reset()
        else:
            self.features.track(self.prev_img, self.img)
            pred = self.features.predict(xyz, valid, R_pred, t_pred, self.rng)
            if pred is not None:
                R_pred, t_pred = pred
            if len(self.features):
                klt = {"q": self.features.q, "m": self.features.uv.astype(np.float64)}
        R_pred, t_pred = self.motion_seed(xyz, valid, R_pred, t_pred)
        roi = self.tracking_roi(R_pred, t_pred)
        pts = xyz[roi][valid[roi]]
        q = (pts - t_pred) @ R_pred
        r = signed_distance(q, self.half)
        near = pts[np.abs(r) < self.cfg.gate_mm]
        if len(near) < self.cfg.min_inliers:
            self.tracking = False
            return False
        if len(near) > self.cfg.max_track_points:
            near = near[self.rng.choice(len(near), self.cfg.max_track_points, replace=False)]
        R, t, half = R_pred, t_pred, self.half
        edge_size = self.use_edges and self.img is not None
        if edge_size:
            # converge on depth (+KLT) first so the edge search starts close to the
            # true outline (searching from a poor prediction can latch onto the wrong edge)
            R, t, _, _ = fit_box(self.cfg, near, R, t, half, self.cfg.gn_iters // 2, self.P, None, klt)
            edge_depth = depth_mm if getattr(self.cfg, "edge_fusion", False) else None
            for _ in range(OUTER_ITERS):
                edges = edge_observations(self.grad, self.valid_mask, self.P, R, t, half, edge_depth)
                R, t, inl, rms, h = fit_box(self.cfg, near, R, t, half, self.cfg.gn_iters // OUTER_ITERS, self.P, edges, klt,
                                            fit_size=True)
                if self.refine_size:
                    half = h
        else:
            R, t, inl, rms = fit_box(self.cfg, near, R, t, half, self.cfg.gn_iters, self.P, None, klt)
        self.inliers, self.rms = inl, rms
        if inl < self.cfg.min_inliers or rms > self.cfg.max_rms_mm:
            self.tracking = False
            return False
        if self.refine_size and not edge_size:  # depth-only: measure extents from face planes
            half, t = update_size(self.cfg, near, R, t, half)
        self.sep = separation_ratio(xyz, seen, self.grid_valid, self.P, R, t, half, self.cfg.step)
        self.low_sep = self.low_sep + 1 if self.sep < self.cfg.sep_min_track else 0
        if self.low_sep > self.cfg.sep_lost_frames:  # merged into the background
            self.tracking = False
            return False
        R, half = self.consistent_axes(R, t, half, klt)
        self.delta_R = self.R.T @ R
        self.v = t - self.t
        self.R, self.t, self.half = R, t, half
        if self.use_klt and self.img is not None:
            self.features.prune(self.P, R, t)
            if len(self.features) < KLT_MIN:
                self.features.seed(self.img, self.P, R, t, half, xyz, valid, self.valid_mask)
        return True


def project(P, X):
    X = np.atleast_2d(X)
    z = np.maximum(X[:, 2], 1e-3)
    return np.stack((P[0, 0] * X[:, 0] / z + P[0, 2], P[1, 1] * X[:, 1] / z + P[1, 2]), axis=1)
