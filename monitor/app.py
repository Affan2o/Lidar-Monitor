#!/usr/bin/env python3
"""LiDAR area monitor for Unitree L2 on Raspberry Pi.

- Scans every N minutes (default 15), aligned to the clock (:00, :15, ...).
- Compares each scan against a baseline and the previous scan.
- Finds 'entities' (clusters of changed points) and tracks them scan to scan.
- Serves a web dashboard on http://<pi-ip>:8080

Run:  python3 app.py --config ../config.toml
Test without hardware:  python3 app.py --config ../config.toml --simulate
"""
from __future__ import annotations

import argparse
import json
import logging
import os
import shutil
import sqlite3
import subprocess
import threading
import time
import tomllib
from datetime import datetime
from pathlib import Path

import numpy as np
from flask import Flask, jsonify, request, send_from_directory

import processing as proc

log = logging.getLogger("lidar")
HERE = Path(__file__).resolve().parent


# ------------------------------------------------------------------ config ---

DEFAULTS = {
    "general": {"data_dir": "~/lidar-data", "interval_minutes": 15, "keep_scans": 500,
                "web_host": "0.0.0.0", "web_port": 8080, "simulate": False,
                "capture_bin": "capture/bin/lidar_capture"},
    "capture": {"warmup_s": 3, "seconds": 10, "timeout_s": 15, "stop_between_scans": True},
    "processing": {"range_min": 0.1, "range_max": 30.0, "voxel_size": 0.05,
                   "voxel_min_points": 1, "change_threshold": 0.08, "cluster_distance": 0.15,
                   "entity_min_points": 20, "entity_min_size": 0.10, "entity_max": 50,
                   "match_distance": 0.6, "alert_tilt_deg": 0.5, "alert_shift_m": 0.02,
                   "patch_size": 0.2, "patch_min_points": 10, "patch_max_rms": 0.015},
}


def load_config(path: str) -> dict:
    with open(path, "rb") as f:
        user = tomllib.load(f)
    cfg = {k: {**v, **user.get(k, {})} for k, v in DEFAULTS.items()}
    cfg["lidar"] = [l for l in user.get("lidar", []) if l.get("enabled", True)]
    if not cfg["lidar"]:
        raise SystemExit("config: no enabled [[lidar]] entries")
    base = Path(path).resolve().parent
    cfg["general"]["data_dir"] = Path(os.path.expanduser(cfg["general"]["data_dir"]))
    cb = Path(cfg["general"]["capture_bin"])
    cfg["general"]["capture_bin"] = cb if cb.is_absolute() else (base / cb).resolve()
    return cfg


def proc_cfg(cfg: dict, lidar: dict) -> dict:
    p = dict(cfg["processing"])
    if "roi" in lidar:
        p["roi"] = lidar["roi"]
    return p


# ----------------------------------------------------------------- storage ---

class Store:
    def __init__(self, data_dir: Path):
        self.dir = data_dir
        self.dir.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.db = sqlite3.connect(self.dir / "monitor.db", check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.executescript("""
            PRAGMA journal_mode=WAL;
            CREATE TABLE IF NOT EXISTS scans (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                lidar TEXT, ts REAL, ok INTEGER, error TEXT,
                raw_points INTEGER, points INTEGER, cloud_file TEXT,
                mean_shift REAL, p95_shift REAL, max_shift REAL, changed_pct REAL,
                n_entities INTEGER, n_new INTEGER,
                appeared_prev INTEGER, disappeared_prev INTEGER, changed_pct_prev REAL,
                tilt_deg REAL, dirty_pct REAL, accel TEXT, entities TEXT,
                alert TEXT, duration_s REAL);
            CREATE INDEX IF NOT EXISTS scans_lidar_ts ON scans(lidar, ts);
            CREATE TABLE IF NOT EXISTS settings (k TEXT PRIMARY KEY, v TEXT);
        """)

    def q(self, sql, args=()):
        with self.lock:
            return [dict(r) for r in self.db.execute(sql, args).fetchall()]

    def exec(self, sql, args=()):
        with self.lock:
            cur = self.db.execute(sql, args)
            self.db.commit()
            return cur.lastrowid

    def setting(self, k, default=None):
        r = self.q("SELECT v FROM settings WHERE k=?", (k,))
        return json.loads(r[0]["v"]) if r else default

    def set_setting(self, k, v):
        self.exec("INSERT OR REPLACE INTO settings VALUES (?,?)", (k, json.dumps(v)))

    def lidar_dir(self, name: str) -> Path:
        d = self.dir / name
        (d / "clouds").mkdir(parents=True, exist_ok=True)
        return d

    def load_cloud(self, row: dict) -> np.ndarray | None:
        if not row or not row.get("cloud_file"):
            return None
        f = self.dir / row["cloud_file"]
        return np.load(f)["pts"] if f.exists() else None

    def baseline(self, name: str):
        f = self.lidar_dir(name) / "baseline.npz"
        if not f.exists():
            return None, None
        z = np.load(f, allow_pickle=False)
        meta = json.loads(str(z["meta"]))
        return z["pts"], meta

    def set_baseline(self, name: str, row: dict):
        pts = self.load_cloud(row)
        if pts is None:
            raise ValueError("scan has no stored point cloud")
        meta = {"scan_id": row["id"], "ts": row["ts"],
                "accel": json.loads(row["accel"]) if row["accel"] else None}
        tmp = self.lidar_dir(name) / "baseline.tmp.npz"
        np.savez_compressed(tmp, pts=pts, meta=json.dumps(meta))
        os.replace(tmp, self.lidar_dir(name) / "baseline.npz")

    def prune(self, name: str, keep: int):
        rows = self.q("SELECT id, cloud_file FROM scans WHERE lidar=? AND cloud_file IS NOT NULL "
                      "ORDER BY ts DESC LIMIT -1 OFFSET ?", (name, keep))
        for r in rows:
            try:
                (self.dir / r["cloud_file"]).unlink(missing_ok=True)
            except OSError:
                pass
            self.exec("UPDATE scans SET cloud_file=NULL WHERE id=?", (r["id"],))


# ----------------------------------------------------------------- scanner ---

class Monitor:
    def __init__(self, cfg: dict, simulate: bool):
        self.cfg = cfg
        self.simulate = simulate or cfg["general"]["simulate"]
        self.store = Store(cfg["general"]["data_dir"])
        self.scan_lock = threading.Lock()
        self.wake = threading.Event()
        self.state = {"scanning": None, "next_scan": None, "last_error": None}
        self._sim_counter = len(self.store.q("SELECT id FROM scans"))

    @property
    def interval(self) -> int:
        return int(self.store.setting("interval_minutes", self.cfg["general"]["interval_minutes"]))

    # -- capture --------------------------------------------------------------
    def capture(self, lidar: dict) -> tuple[np.ndarray, dict]:
        if self.simulate:
            self._sim_counter += 1
            time.sleep(1.0)
            return proc.simulate_scan(self._sim_counter, self._sim_counter)

        c = self.cfg["capture"]
        tmp = self.store.lidar_dir(lidar["name"]) / "last_raw.bin"
        cmd = [str(self.cfg["general"]["capture_bin"]),
               "--lidar-ip", lidar["ip"], "--lidar-port", str(lidar.get("port", 6101)),
               "--local-ip", lidar.get("local_ip", "192.168.1.2"),
               "--local-port", str(lidar.get("local_port", 6201)),
               "--warmup", str(c["warmup_s"]), "--seconds", str(c["seconds"]),
               "--timeout", str(c["timeout_s"]), "--out", str(tmp)]
        if c["stop_between_scans"]:
            cmd.append("--stop-after")
        budget = c["warmup_s"] + c["seconds"] + c["timeout_s"] + 20
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=budget)
        except subprocess.TimeoutExpired:
            return np.zeros((0, 4), np.float32), {"ok": False, "error": "capture timed out"}
        meta = {"ok": False, "error": f"capture exited {res.returncode}: {res.stderr[-300:]}"}
        for line in reversed(res.stdout.splitlines()):   # SDK prints its own logs first
            if line.startswith("{"):
                meta = json.loads(line)
                break
        if not meta.get("ok"):
            return np.zeros((0, 4), np.float32), meta
        raw = np.fromfile(tmp, dtype=np.float32).reshape(-1, 4)
        return raw, meta

    # -- one scan, full pipeline ---------------------------------------------
    def scan(self, lidar: dict) -> dict:
        name = lidar["name"]
        pc = proc_cfg(self.cfg, lidar)
        t0 = time.time()
        self.state["scanning"] = name
        try:
            raw, meta = self.capture(lidar)
            if not meta.get("ok"):
                self.state["last_error"] = f"{name}: {meta.get('error')}"
                log.warning("scan %s failed: %s", name, meta.get("error"))
                self.store.exec("INSERT INTO scans (lidar, ts, ok, error, duration_s) VALUES (?,?,0,?,?)",
                                (name, t0, meta.get("error"), time.time() - t0))
                return {"ok": False, "error": meta.get("error")}

            cur = proc.preprocess(raw, pc)
            base_pts, base_meta = self.store.baseline(name)
            prev = self.store.q("SELECT * FROM scans WHERE lidar=? AND ok=1 AND cloud_file IS NOT NULL "
                                "ORDER BY ts DESC LIMIT 1", (name,))
            prev = prev[0] if prev else None
            prev_pts = self.store.load_cloud(prev)

            vs_base = proc.compare(cur, base_pts, pc)
            vs_prev = proc.compare(cur, prev_pts, pc)
            prev_entities = json.loads(prev["entities"]) if prev and prev["entities"] else []
            entities = proc.track(vs_base["entities"], prev_entities, pc["match_distance"])
            tilt = proc.tilt_deg(meta.get("accel"), base_meta.get("accel") if base_meta else None)

            alerts = []
            if tilt is not None and tilt > pc["alert_tilt_deg"]:
                alerts.append(f"sensor tilted {tilt:.2f}° vs baseline - check mount")
            if vs_base["max_shift"] is not None and abs(vs_base["max_shift"]) > pc["alert_shift_m"]:
                alerts.append(f"surface moved: p95 {vs_base['p95_shift'] * 100:.1f} cm, "
                              f"max {vs_base['max_shift'] * 100:+.1f} cm")
            n_new = sum(1 for e in entities if e["kind"] == "new")
            if n_new:
                alerts.append(f"{n_new} new entit{'y' if n_new == 1 else 'ies'}")
            if meta.get("dirty_pct", -1) > 10:
                alerts.append(f"window dirty {meta['dirty_pct']:.0f}%")

            ts_name = datetime.fromtimestamp(t0).strftime("%Y%m%d_%H%M%S")
            rel = f"{name}/clouds/{ts_name}.npz"
            np.savez_compressed(self.store.dir / rel, pts=cur)

            sid = self.store.exec(
                """INSERT INTO scans (lidar, ts, ok, raw_points, points, cloud_file, mean_shift,
                   p95_shift, max_shift, changed_pct, n_entities, n_new, appeared_prev, disappeared_prev,
                   changed_pct_prev, tilt_deg, dirty_pct, accel, entities, alert, duration_s)
                   VALUES (?,?,1,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
                (name, t0, len(raw), len(cur), rel, vs_base["mean_shift"], vs_base["p95_shift"], vs_base["max_shift"],
                 vs_base["changed_pct"], len([e for e in entities if e["kind"] != "removed"]),
                 n_new, vs_prev["appeared"], vs_prev["disappeared"], vs_prev["changed_pct"],
                 tilt, meta.get("dirty_pct"), json.dumps(meta.get("accel")),
                 json.dumps(entities), "; ".join(alerts) or None, time.time() - t0))

            if base_pts is None:
                self.store.set_baseline(name, self.store.q("SELECT * FROM scans WHERE id=?", (sid,))[0])
                log.info("%s: first good scan #%d stored as baseline", name, sid)

            self.store.prune(name, self.cfg["general"]["keep_scans"])
            self.state["last_error"] = None
            log.info("scan %s #%d: %d raw -> %d pts, %d entities, %s", name, sid, len(raw),
                     len(cur), len(entities), "; ".join(alerts) or "no alerts")
            return {"ok": True, "id": sid}
        except Exception as e:  # never let one bad scan kill the service
            log.exception("scan %s crashed", name)
            self.state["last_error"] = f"{name}: {e}"
            self.store.exec("INSERT INTO scans (lidar, ts, ok, error, duration_s) VALUES (?,?,0,?,?)",
                            (name, t0, str(e), time.time() - t0))
            return {"ok": False, "error": str(e)}
        finally:
            self.state["scanning"] = None

    def scan_all(self):
        with self.scan_lock:
            for lidar in self.cfg["lidar"]:
                self.scan(lidar)

    # -- scheduler ------------------------------------------------------------
    def run_scheduler(self):
        while True:
            step = self.interval * 60
            nxt = (time.time() // step + 1) * step     # next clock-aligned slot
            self.state["next_scan"] = nxt
            woke = self.wake.wait(timeout=max(0.0, nxt - time.time()))
            if woke:               # interval changed or manual scan requested
                self.wake.clear()
                if self.state.pop("manual", False):
                    self.scan_all()
                continue
            self.scan_all()


# --------------------------------------------------------------------- web ---

def decimate(n: int, cap: int) -> np.ndarray:
    return np.arange(n) if n <= cap else np.linspace(0, n - 1, cap).astype(int)


def make_app(mon: Monitor) -> Flask:
    app = Flask(__name__, static_folder=str(HERE / "static"))
    st = mon.store

    @app.get("/")
    def index():
        return send_from_directory(app.static_folder, "index.html")

    @app.get("/api/status")
    def status():
        lidars = []
        for l in mon.cfg["lidar"]:
            last = st.q("SELECT id, ts, ok, error, alert FROM scans WHERE lidar=? ORDER BY ts DESC LIMIT 1",
                        (l["name"],))
            _, bmeta = st.baseline(l["name"])
            lidars.append({"name": l["name"], "ip": l["ip"], "last": last[0] if last else None,
                           "baseline": bmeta})
        return jsonify({"lidars": lidars, "interval_minutes": mon.interval,
                        "simulate": mon.simulate, "now": time.time(), **mon.state})

    @app.get("/api/scans")
    def scans():
        lidar = request.args.get("lidar")
        limit = min(int(request.args.get("limit", 200)), 5000)
        rows = st.q("SELECT id, lidar, ts, ok, error, points, mean_shift, p95_shift, max_shift, changed_pct, "
                    "n_entities, n_new, appeared_prev, disappeared_prev, changed_pct_prev, tilt_deg, "
                    "dirty_pct, alert, duration_s, cloud_file IS NOT NULL AS has_cloud "
                    "FROM scans WHERE lidar=? ORDER BY ts DESC LIMIT ?", (lidar, limit))
        return jsonify(rows)

    @app.get("/api/scan/<int:sid>")
    def scan_view(sid):
        rows = st.q("SELECT * FROM scans WHERE id=?", (sid,))
        if not rows:
            return jsonify({"error": "not found"}), 404
        row = rows[0]
        cur = st.load_cloud(row)
        if cur is None:
            return jsonify({"error": "point cloud pruned (only metrics kept)"}), 410
        lidar = next((l for l in mon.cfg["lidar"] if l["name"] == row["lidar"]), {"name": row["lidar"]})
        pc = proc_cfg(mon.cfg, lidar)

        ref_kind = request.args.get("ref", "baseline")
        ref_pts, ref_label = None, ref_kind
        if ref_kind == "baseline":
            ref_pts, bm = st.baseline(row["lidar"])
            ref_label = f"baseline (scan #{bm['scan_id']})" if bm else "no baseline"
        else:
            back = {"prev": 0, "1h": 3600, "24h": 86400}.get(ref_kind)
            if back is None:
                return jsonify({"error": "bad ref"}), 400
            cand = st.q("SELECT * FROM scans WHERE lidar=? AND ok=1 AND cloud_file IS NOT NULL "
                        "AND ts <= ? AND id != ? ORDER BY ts DESC LIMIT 1",
                        (row["lidar"], row["ts"] - back + (120 if back else 0), sid))  # 2 min slack
            if cand:
                ref_pts = st.load_cloud(cand[0])
                ref_label = f"scan #{cand[0]['id']} ({datetime.fromtimestamp(cand[0]['ts']):%d %b %H:%M})"
            else:
                ref_label = "no older scan available"

        cmp_ = proc.compare(cur, ref_pts, pc)
        if ref_kind == "baseline":
            entities = json.loads(row["entities"] or "[]")
        else:
            entities = cmp_["entities"]
        idx = decimate(len(cur), 25000)
        pts = np.round(cur[idx, :3], 3)
        return jsonify({
            "scan": {k: row[k] for k in ("id", "lidar", "ts", "points", "alert", "tilt_deg", "dirty_pct")},
            "ref": ref_label,
            "metrics": {k: cmp_[k] for k in ("mean_shift", "p95_shift", "max_shift", "changed_pct",
                                             "appeared", "disappeared")},
            "points": pts.ravel().tolist(),
            # 0 = unchanged, 1 = changed (entity material), 2 = surface moved > alert_shift_m
            "changed": (cmp_["changed"][idx] * 1 + cmp_["shifted"][idx] * 2).clip(0, 2).astype(int).tolist(),
            "entities": entities,
        })

    @app.post("/api/scan_now")
    def scan_now():
        if mon.state["scanning"]:
            return jsonify({"ok": False, "error": "scan already running"}), 409
        mon.state["manual"] = True
        mon.wake.set()
        return jsonify({"ok": True})

    @app.post("/api/baseline")
    def set_baseline():
        sid = int(request.json["scan_id"])
        rows = st.q("SELECT * FROM scans WHERE id=? AND ok=1", (sid,))
        if not rows:
            return jsonify({"ok": False, "error": "scan not found"}), 404
        try:
            st.set_baseline(rows[0]["lidar"], rows[0])
        except ValueError as e:
            return jsonify({"ok": False, "error": str(e)}), 410
        return jsonify({"ok": True})

    @app.post("/api/settings")
    def settings():
        m = int(request.json.get("interval_minutes", mon.interval))
        if m < 1 or m > 1440:
            return jsonify({"ok": False, "error": "interval must be 1..1440 minutes"}), 400
        st.set_setting("interval_minutes", m)
        mon.wake.set()
        return jsonify({"ok": True, "interval_minutes": m})

    return app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=str(HERE.parent / "config.toml"))
    ap.add_argument("--simulate", action="store_true", help="fake LiDAR data for testing")
    ap.add_argument("--scan-on-start", action="store_true")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    cfg = load_config(args.config)
    mon = Monitor(cfg, args.simulate)
    if not mon.simulate and not Path(cfg["general"]["capture_bin"]).exists():
        raise SystemExit(f"capture binary not found: {cfg['general']['capture_bin']} (run capture/build.sh)")
    free_gb = shutil.disk_usage(mon.store.dir).free / 1e9
    log.info("data in %s (%.1f GB free), interval %d min, %d LiDAR(s)%s", mon.store.dir, free_gb,
             mon.interval, len(cfg["lidar"]), " [SIMULATED]" if mon.simulate else "")

    if args.scan_on_start:
        threading.Thread(target=mon.scan_all, daemon=True).start()
    threading.Thread(target=mon.run_scheduler, daemon=True).start()

    app = make_app(mon)
    host, port = cfg["general"]["web_host"], cfg["general"]["web_port"]
    try:
        from waitress import serve
        log.info("dashboard: http://%s:%d (waitress)", host, port)
        serve(app, host=host, port=port, threads=4)
    except ImportError:
        log.info("dashboard: http://%s:%d (flask)", host, port)
        app.run(host=host, port=port, threaded=True)


if __name__ == "__main__":
    main()
