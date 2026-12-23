"""Point-cloud processing: cleanup, change detection, entity clustering, tracking.

Everything here is plain numpy + scipy so it runs on a Raspberry Pi 3B+.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


# ---------------------------------------------------------------- cleanup ---

def preprocess(raw: np.ndarray, cfg: dict) -> np.ndarray:
    """raw: (N,4) float32 x,y,z,intensity -> cleaned, voxel-averaged (M,4)."""
    if raw.size == 0:
        return np.zeros((0, 4), np.float32)
    xyz = raw[:, :3]
    r = np.linalg.norm(xyz, axis=1)
    keep = (r >= cfg["range_min"]) & (r <= cfg["range_max"])
    roi = cfg.get("roi")
    if roi:
        for i, ax in enumerate("xyz"):
            lo, hi = roi.get(ax + "_min"), roi.get(ax + "_max")
            if lo is not None:
                keep &= xyz[:, i] >= lo
            if hi is not None:
                keep &= xyz[:, i] <= hi
    pts = raw[keep]
    return voxel_average(pts, cfg["voxel_size"], cfg["voxel_min_points"])


def voxel_average(pts: np.ndarray, size: float, min_pts: int = 1) -> np.ndarray:
    """Average all points falling in the same voxel; drop sparse voxels (noise)."""
    if len(pts) == 0:
        return np.zeros((0, 4), np.float32)
    keys = np.floor(pts[:, :3] / size).astype(np.int32)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    sums = np.zeros((len(counts), 4), np.float64)
    np.add.at(sums, inv, pts)
    out = (sums / counts[:, None]).astype(np.float32)
    return out[counts >= min_pts]


# ------------------------------------------------------------ comparison ---

def compare(cur: np.ndarray, ref: np.ndarray | None, cfg: dict) -> dict:
    """Compare current cloud against a reference cloud.

    Returns per-point 'changed' flags for `cur`, shift statistics, counts of
    appeared / disappeared surface, and clustered entities made of changed points.
    """
    thr = cfg["change_threshold"]
    n = len(cur)
    if ref is None or len(ref) == 0 or n == 0:
        return {
            "changed": np.zeros(n, bool), "shifted": np.zeros(n, bool), "mean_shift": None,
            "p95_shift": None, "max_shift": None, "changed_pct": None, "appeared": None, "disappeared": None,
            "entities": [],
        }

    ref_tree = cKDTree(ref[:, :3])
    d_cur, _ = ref_tree.query(cur[:, :3], k=1, distance_upper_bound=thr * 4)
    changed = d_cur > thr                       # inf (no ref point near) counts too

    cur_tree = cKDTree(cur[:, :3])
    d_ref, _ = cur_tree.query(ref[:, :3], k=1, distance_upper_bound=thr * 4)
    vanished = d_ref > thr

    # Surface movement: ignore points touching an entity (e.g. feet on the
    # ground) so people/objects don't read as the wall or floor moving.
    use = ~changed
    if changed.any():
        dc, _ = cKDTree(cur[changed, :3]).query(cur[:, :3], k=1,
                                                distance_upper_bound=cfg["cluster_distance"] * 2)
        use &= ~np.isfinite(dc)
    shift = surface_shift(cur, ref, ref_tree, use, cfg)

    entities = cluster(cur[changed], cfg)
    gone = cluster(ref[vanished], cfg)
    for e in gone:
        e["kind"] = "removed"

    return {
        "changed": changed,
        "shifted": shift["shifted"],
        "mean_shift": shift["mean"],
        "p95_shift": shift["p95"],
        "max_shift": shift["max"],
        "changed_pct": 100.0 * float(changed.mean()),
        "appeared": int(changed.sum()),
        "disappeared": int(vanished.sum()),
        "entities": entities + gone,
    }


def surface_shift(cur, ref, ref_tree, use, cfg) -> dict:
    """Surface displacement, robust to sensor noise.

    Raw nearest-point distance mostly measures noise + grid sampling (a static
    wall reads ~3 cm). Instead: signed point-to-plane distance along the
    plane fitted to each reference patch (default 20 cm). Averaging ~40 points
    per patch cuts noise several-fold. Sign: + = moved toward the sensor.
    """
    n = len(cur)
    empty = {"shifted": np.zeros(n, bool), "mean": None, "p95": None, "max": None}
    if len(ref) < 20 or use.sum() < 10:
        return empty
    ps = cfg.get("patch_size", 0.2)
    min_pts = cfg.get("patch_min_points", 10)

    # 1. Split the reference surface into patches and fit a plane to each.
    rk = np.floor(ref[:, :3] / ps).astype(np.int32)
    _, rinv, rcnt = np.unique(rk, axis=0, return_inverse=True, return_counts=True)
    rinv = rinv.ravel()
    m = len(rcnt)
    c = np.zeros((m, 3))
    np.add.at(c, rinv, ref[:, :3])
    c /= rcnt[:, None]
    q = ref[:, :3] - c[rinv]
    cov = np.zeros((m, 3, 3))
    np.add.at(cov, rinv, q[:, :, None] * q[:, None, :])
    vals, vecs = np.linalg.eigh(cov)
    normal = vecs[:, :, 0]                                      # smallest eigenvalue
    flat_rms = np.sqrt(np.maximum(vals[:, 0], 0) / rcnt)        # how far points sit off the plane
    normal[np.einsum("ij,ij->i", normal, -c) < 0] *= -1         # face the sensor

    # 2. Each current point belongs to the patch of its nearest reference point
    #    (avoids bias from points straddling a grid boundary).
    idx_use = np.flatnonzero(use)
    _, j = ref_tree.query(cur[idx_use, :3], k=1)
    pid = rinv[j]
    d = np.einsum("ij,ij->i", cur[idx_use, :3] - c[pid], normal[pid])

    # 3. Mean signed distance per patch.
    ccnt = np.bincount(pid, minlength=m)
    pmean = np.bincount(pid, weights=d, minlength=m) / np.maximum(ccnt, 1)
    # Only flat patches: edges, corners, poles and vegetation give meaningless planes.
    good = (ccnt >= min_pts) & (rcnt >= min_pts) & (flat_rms <= cfg.get("patch_max_rms", 0.015))
    if not good.any():
        return empty
    pm = pmean[good]
    a = np.abs(pm)
    hit = good & (np.abs(pmean) > cfg["alert_shift_m"])
    shifted = np.zeros(n, bool)
    shifted[idx_use[hit[pid]]] = True
    i_max = int(np.argmax(a))
    return {"shifted": shifted, "mean": float(a.mean()), "p95": float(np.percentile(a, 95)),
            "max": float(pm[i_max])}


def cluster(pts: np.ndarray, cfg: dict) -> list[dict]:
    """Group nearby points into entities (Euclidean clustering)."""
    if len(pts) < cfg["entity_min_points"]:
        return []
    if len(pts) > 30000:   # keep the Pi responsive on huge changes
        pts = voxel_average(pts, cfg["cluster_distance"] / 2)
    tree = cKDTree(pts[:, :3])
    pairs = tree.query_pairs(cfg["cluster_distance"], output_type="ndarray")
    from scipy.sparse import coo_matrix
    n = len(pts)
    g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n)) \
        if len(pairs) else coo_matrix((n, n))
    _, labels = connected_components(g, directed=False)

    out = []
    for lab in np.unique(labels):
        p = pts[labels == lab, :3]
        if len(p) < cfg["entity_min_points"]:
            continue
        lo, hi = p.min(axis=0), p.max(axis=0)
        size = hi - lo
        if max(size) < cfg["entity_min_size"]:
            continue
        out.append({
            "kind": "new",
            "points": int(len(p)),
            "center": [round(float(v), 3) for v in p.mean(axis=0)],
            "min": [round(float(v), 3) for v in lo],
            "max": [round(float(v), 3) for v in hi],
            "size": [round(float(v), 3) for v in size],
            "range": round(float(np.linalg.norm(p.mean(axis=0))), 2),
        })
    out.sort(key=lambda e: -e["points"])
    for i, e in enumerate(out[: cfg["entity_max"]]):
        e["id"] = i + 1
    return out[: cfg["entity_max"]]


def track(entities: list[dict], previous: list[dict], match_dist: float) -> list[dict]:
    """Label entities as 'new' or 'persisting' by matching to the previous scan."""
    prev = [e for e in previous if e.get("kind") != "removed"]
    used = set()
    for e in entities:
        if e["kind"] == "removed":
            continue
        best, best_d = None, match_dist
        for j, p in enumerate(prev):
            if j in used:
                continue
            d = math.dist(e["center"], p["center"])
            if d < best_d:
                best, best_d = j, d
        if best is not None:
            used.add(best)
            e["kind"] = "persisting"
            e["moved_m"] = round(best_d, 3)
    return entities


def tilt_deg(a: list | None, b: list | None) -> float | None:
    """Angle between two gravity vectors (IMU accel) -> did the mount move?"""
    if not a or not b:
        return None
    va, vb = np.asarray(a, float), np.asarray(b, float)
    na, nb = np.linalg.norm(va), np.linalg.norm(vb)
    if na < 1e-6 or nb < 1e-6:
        return None
    c = np.clip(np.dot(va, vb) / (na * nb), -1.0, 1.0)
    return float(np.degrees(np.arccos(c)))


# ------------------------------------------------------------ simulation ---

def simulate_scan(seed: int, t_index: int) -> tuple[np.ndarray, dict]:
    """Fake L2 output for testing without hardware: a wall 1.9 m away, the
    ground, a pillar, and occasional 'entities' that come and go."""
    rng = np.random.default_rng(seed)
    parts = []
    # wall: x = 1.9 m, y in [-3,3], z in [-1,2]; slowly bulges over time
    n = 60000
    y = rng.uniform(-3, 3, n); z = rng.uniform(-1, 2, n)
    bulge = 0.002 * t_index * np.exp(-((y - 0.5) ** 2 + (z - 0.5) ** 2) / 0.5)
    x = 1.9 - bulge + rng.normal(0, 0.012, n)
    parts.append(np.c_[x, y, z])
    # ground: z = -1.2
    n = 30000
    parts.append(np.c_[rng.uniform(0.1, 1.9, n), rng.uniform(-3, 3, n),
                       -1.2 + rng.normal(0, 0.01, n)])
    # pillar
    n = 6000
    ang = rng.uniform(0, 2 * np.pi, n)
    parts.append(np.c_[1.2 + 0.15 * np.cos(ang), -2.2 + 0.15 * np.sin(ang),
                       rng.uniform(-1.2, 2, n)])
    # transient entities
    erng = np.random.default_rng(1000 + t_index)
    for _ in range(erng.integers(0, 3)):
        cx, cy = erng.uniform(0.5, 1.6), erng.uniform(-2.5, 2.5)
        h = erng.uniform(0.3, 1.7)
        n = 2500
        parts.append(np.c_[cx + rng.normal(0, 0.1, n), cy + rng.normal(0, 0.12, n),
                           rng.uniform(-1.2, -1.2 + h, n)])
    xyz = np.vstack(parts).astype(np.float32)
    inten = rng.uniform(0, 255, (len(xyz), 1)).astype(np.float32)
    meta = {"ok": True, "points": len(xyz), "accel": [0.0, 0.0, 9.81],
            "dirty_pct": 0.0, "firmware": "simulated"}
    return np.hstack([xyz, inten]), meta
