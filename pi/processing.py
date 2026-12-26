"""
IoT Radar - signal processing and tracking (runs on the Raspberry Pi).

Pipeline, once per servo sweep:
  1. Median filter across neighbouring angles -> removes single-reading spikes
  2. Background model per angle bin    -> learns the empty room (mean + std)
  3. Foreground detection              -> bins clearly closer than the background
  4. Clustering                        -> adjacent foreground bins become one target
  5. Kalman tracking                   -> targets matched sweep to sweep, with velocity
  6. Fusion with mmWave (optional)     -> alert only if a confirmed track AND the LD2410C agree;
                                          skipped automatically when no presence data arrives

This module has no MQTT or hardware code, so it can be unit-tested on a laptop.

AI-use note: starter code drafted with an AI assistant (Claude); reviewed and
modified by the team.
"""

from __future__ import annotations

import math
import time
from collections import deque, defaultdict
from dataclasses import dataclass, field

import numpy as np

# ---------------- tunables ----------------
MAX_RANGE_CM = 380          # ignore anything beyond this
MEDIAN_HALF_WIDTH = 1       # median over angle bins [i-1, i, i+1] within one sweep
LEARN_SWEEPS = 4            # sweeps used to learn the empty room
BG_K_SIGMA = 3.0            # foreground if closer than mean - k*std ...
BG_MIN_GAP_CM = 20.0        # ... and at least this many cm closer
BG_MIN_STD_CM = 3.0
CLUSTER_MAX_GAP_BINS = 1    # allow one missing bin inside a cluster
CLUSTER_MIN_BINS = 2        # a person spans several bins; single-bin blips are noise
GATE_CM = 120.0             # max distance (cm) to associate a detection with a track; a walking person moves ~1 m per sweep
TRACK_CONFIRM_HITS = 2      # hits before a track is "confirmed"
TRACK_MAX_MISSES = 3        # sweeps without a hit before a track is dropped
MMWAVE_RECENT_S = 3.0       # how fresh mmWave motion must be to count for fusion
ALERT_COOLDOWN_S = 10.0


def polar_to_xy(angle_deg, dist_cm):
    a = math.radians(angle_deg)
    return dist_cm * math.cos(a), dist_cm * math.sin(a)


def xy_to_polar(x, y):
    return math.degrees(math.atan2(y, x)), math.hypot(x, y)


# ---------------- Kalman track ----------------
class Track:
    """Constant-velocity Kalman filter on state [x, y, vx, vy] (cm, cm/s)."""
    _next_id = 1

    def __init__(self, x, y, t):
        self.id = Track._next_id
        Track._next_id += 1
        self.s = np.array([x, y, 0.0, 0.0])
        self.P = np.diag([400.0, 400.0, 2500.0, 2500.0])
        self.t = t
        self.hits = 1
        self.misses = 0
        self.age = 0
        self.trail = deque([(x, y)], maxlen=20)

    def predict(self, t):
        dt = max(1e-3, t - self.t)
        F = np.array([[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]])
        q = 400.0  # process noise (cm/s^2)^2 -> people change direction
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        Q = G @ G.T * q
        self.s = F @ self.s
        self.P = F @ self.P @ F.T + Q
        self.t = t
        self.age += 1

    def update(self, x, y):
        H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]])
        R = np.diag([100.0, 100.0])  # ~10 cm measurement noise
        z = np.array([x, y])
        yv = z - H @ self.s
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.s = self.s + K @ yv
        self.P = (np.eye(4) - K @ H) @ self.P
        self.hits += 1
        self.misses = 0
        self.trail.append((float(self.s[0]), float(self.s[1])))

    @property
    def confirmed(self):
        return self.hits >= TRACK_CONFIRM_HITS

    def to_dict(self):
        x, y, vx, vy = (float(v) for v in self.s)
        a, r = xy_to_polar(x, y)
        return {
            "id": self.id, "x": round(x, 1), "y": round(y, 1),
            "a": round(a, 1), "r": round(r, 1),
            "vx": round(vx, 1), "vy": round(vy, 1),
            "speed": round(math.hypot(vx, vy), 1),
            "hits": self.hits, "confirmed": self.confirmed,
            "trail": [[round(px, 1), round(py, 1)] for px, py in self.trail],
        }


# ---------------- processor ----------------
@dataclass
class SweepResult:
    sweep: int
    scan: list            # [[angle, filtered_dist], ...]
    detections: list      # [{"a","r","x","y","width"}]
    tracks: list          # [track dicts]
    learning: bool
    alert: dict | None = None


class RadarProcessor:
    def __init__(self):
        self.current = {}            # angle -> latest reading this sweep
        self.sweep_id = None
        self.learn_samples = defaultdict(list)
        self.learned_sweeps = 0
        self.bg_mean = {}
        self.bg_std = {}
        self.tracks: list[Track] = []
        self.last_motion_t = 0.0     # last time mmWave saw motion
        self.mmwave_seen = False     # have we ever heard from an LD2410C?
        self.armed = True
        self.last_alert_t = 0.0
        self.require_mmwave = True

    # ---- inputs ----
    def relearn(self):
        self.learn_samples.clear()
        self.learned_sweeps = 0
        self.bg_mean.clear()
        self.bg_std.clear()
        self.tracks.clear()

    @property
    def learning(self):
        return self.learned_sweeps < LEARN_SWEEPS

    def add_presence(self, msg, t=None):
        t = time.time() if t is None else t
        self.mmwave_seen = True
        state = int(msg.get("state", 0))
        if state in (1, 3) or (state == 2 and msg.get("still_e", 0) > 40):
            self.last_motion_t = t

    def add_reading(self, angle, dist, sweep, t=None):
        """Feed one reading. Returns a SweepResult when a sweep finishes, else None."""
        t = time.time() if t is None else t
        result = None
        if self.sweep_id is not None and sweep != self.sweep_id and self.current:
            result = self._finish_sweep(t)
        self.sweep_id = sweep
        if dist is None or dist <= 0 or dist > MAX_RANGE_CM:
            dist = MAX_RANGE_CM          # treat "no echo" as far away
        a = int(round(angle))
        self.current[a] = (dist, t)
        return result

    # ---- per-sweep processing ----
    def _finish_sweep(self, t):
        angles = sorted(self.current)
        raw = [self.current[a][0] for a in angles]
        times = {a: self.current[a][1] for a in angles}
        h = MEDIAN_HALF_WIDTH
        filtered = {a: float(np.median(raw[max(0, i - h): i + h + 1])) for i, a in enumerate(angles)}
        scan = [[a, round(filtered[a], 1)] for a in angles]
        self.current = {}

        if self.learning:
            for a, d in filtered.items():
                self.learn_samples[a].append(d)
            self.learned_sweeps += 1
            if not self.learning:
                for a, vals in self.learn_samples.items():
                    self.bg_mean[a] = float(np.mean(vals))
                    self.bg_std[a] = max(BG_MIN_STD_CM, float(np.std(vals)))
            return SweepResult(self.sweep_id, scan, [], [], True)

        # foreground bins
        fg = []
        for a in angles:
            if a not in self.bg_mean:
                continue
            gap = max(BG_K_SIGMA * self.bg_std[a], BG_MIN_GAP_CM)
            if filtered[a] < self.bg_mean[a] - gap:
                fg.append(a)

        detections = self._cluster(fg, filtered, times)
        # predict to when the targets were actually seen, not to the end of the sweep
        t_det = float(np.mean([d["t"] for d in detections])) if detections else t
        self._track(detections, t_det)
        tracks = [tr.to_dict() for tr in self.tracks if tr.confirmed and tr.misses <= 1]
        alert = self._check_alert(t)
        return SweepResult(self.sweep_id, scan, detections, tracks, False, alert)

    def _cluster(self, fg, filtered, times):
        if not fg:
            return []
        step = min((b - a for a, b in zip(fg, fg[1:])), default=2) or 2
        groups, cur = [], [fg[0]]
        for a in fg[1:]:
            if a - cur[-1] <= step * (CLUSTER_MAX_GAP_BINS + 1):
                cur.append(a)
            else:
                groups.append(cur)
                cur = [a]
        groups.append(cur)
        out = []
        for g in groups:
            if len(g) < CLUSTER_MIN_BINS:
                continue
            ang = float(np.mean(g))
            r = float(np.median([filtered[a] for a in g]))
            x, y = polar_to_xy(ang, r)
            out.append({"a": round(ang, 1), "r": round(r, 1), "x": round(x, 1),
                        "y": round(y, 1), "width": g[-1] - g[0],
                        "t": float(np.mean([times[a] for a in g]))})
        return out

    def _track(self, detections, t):
        for tr in self.tracks:
            tr.predict(t)
        unmatched = list(range(len(detections)))
        # greedy nearest-neighbour association, closest pairs first
        pairs = []
        for ti, tr in enumerate(self.tracks):
            for di in unmatched:
                d = detections[di]
                dist = math.hypot(tr.s[0] - d["x"], tr.s[1] - d["y"])
                if dist < GATE_CM:
                    pairs.append((dist, ti, di))
        pairs.sort()
        used_t, used_d = set(), set()
        for _, ti, di in pairs:
            if ti in used_t or di in used_d:
                continue
            self.tracks[ti].update(detections[di]["x"], detections[di]["y"])
            used_t.add(ti)
            used_d.add(di)
        for ti, tr in enumerate(self.tracks):
            if ti not in used_t:
                tr.misses += 1
        self.tracks = [tr for tr in self.tracks if tr.misses <= TRACK_MAX_MISSES]
        for di, d in enumerate(detections):
            if di not in used_d:
                self.tracks.append(Track(d["x"], d["y"], t))

    def _check_alert(self, t):
        if not self.armed or t - self.last_alert_t < ALERT_COOLDOWN_S:
            return None
        confirmed = [tr for tr in self.tracks if tr.confirmed and tr.misses == 0]
        if not confirmed:
            return None
        if self.require_mmwave and self.mmwave_seen:
            if t - self.last_motion_t > MMWAVE_RECENT_S:
                return None   # ultrasonic sees something, mmWave disagrees -> likely clutter
        nearest = min(confirmed, key=lambda tr: math.hypot(tr.s[0], tr.s[1]))
        self.last_alert_t = t
        d = nearest.to_dict()
        return {"track_id": d["id"], "a": d["a"], "r": d["r"], "t": t,
                "fused": self.mmwave_seen}
