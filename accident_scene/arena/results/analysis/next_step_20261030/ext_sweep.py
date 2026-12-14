"""Extended phase sweep of a B-5 model controller in the 2D stand-in (analysis/claude_ros_sim2d.py), for the detail that
analysis/c_llm_sim_sweep.py does not keep. Same stand-in, same base map block executed into the controller namespace,
same phase sets (claude_ros_sim2d.phase_sets). Differences:

1. The stand-in's own contact stop is switched off (its OUTLINE is moved 1 km ahead of the robot), so every run goes
   on to done or 600 s. Contacts are judged afterwards on the recorded poses with exact rectangle overlap (separating
   axes) for three robot shapes:
     outline_with_wheels  x -0.59..0.14, y +-0.25   (first shape of c_llm_sim_sweep.py)
     chassis_only         x -0.59..0.13, y +-0.18   (second shape of c_llm_sim_sweep.py; old chassis_link-only grading)
     union                chassis box above  U  wheel box x -0.14..0.14, y +-0.25 (the two measured shapes,
                          arena-isaac-measured-facts; closest to the all-links grading CARTER_CONTACT_ALL_LINKS=1)
   Verdict per shape = the first contact (mover, or mapped rect) if any, else the run's own verdict. Until the first
   contact the trajectory is the one the official sweep runs, so its verdicts must agree (checked in analyze.py).
   After a contact the mover passes through the robot (no physics), so later encounters are counterfactual.
2. Every controller call is recorded: t, x, y, yaw, v, w, done.
3. B-5-12 a1 calls lidar3d_points() and writes _BASE_DBG_STATE; both are added as in sweep_with_shim.py.
4. --lidar measured (sensitivity only) uses a copy of claude_ros_sim2d.run() whose only change is the 2D lidar content
   schedule measured on 2026-10-29: both lidars change content every 6 steps on the same step, a new scan is 0.100 s
   old, the same content is returned until the next change (front was: new content every step, 0.133 s old).
5. --motion ratelimit (sensitivity only, same copy): the robot speed follows the command with the DifferentialController
   rate limits read from the robot USD (2.0 m/s^2, 2.68 rad/s^2) instead of the stand-in's first-order lag (tau 0.15 s).
   The copy with neither option reproduces claude_ros_sim2d.run() exactly (checked: max trace difference 0.0).

    python3 -B ext_sweep.py RUN_FILE BASE_FILE --phases v1|random:N:seed --label NAME --out OUT.json
        [--trace-dir DIR] [--workers 6] [--lidar standin|measured] [--full-trace] [--keep-dbg]
"""
import argparse
import json
import math
import multiprocessing as mp
import sys
import time
import traceback
from pathlib import Path

import numpy as np

ARENA = Path("~/SDI-Scenario/accident_scene/arena")
sys.path.insert(0, str(ARENA / "analysis"))
sys.path.insert(0, str(ARENA))
import claude_ros_sim2d as S  # noqa: E402
import arena_movers as AM  # noqa: E402

SHAPES = {
    "outline_with_wheels": [(-0.59, 0.14, -0.25, 0.25)],
    "chassis_only": [(-0.59, 0.13, -0.18, 0.18)],
    "union": [(-0.59, 0.13, -0.18, 0.18), (-0.14, 0.14, -0.25, 0.25)],
}
T_MAX = 600.0  # run cutoff [s]; phase_scan.py lowers it to stop soon after the scanned mover's area
FAR_OUTLINE = (1000.0, 1000.1, 1000.0, 1000.1)  # never inside a rect or a mover: disables the stand-in's own stop
TRACER = """

_SIMX_ORIG_CONTROLLER = controller


def controller(t, pose, env):
    _r = _SIMX_ORIG_CONTROLLER(t, pose, env)
    _SIMX_TRACE.append((t, pose[0], pose[1], pose[2], float(_r[0]), float(_r[1]), 1.0 if _r[2] else 0.0))
    return _r
"""

_CUR = {}


def install(base_file):
    base = Path(base_file).read_text()
    MAP = base[base.index("# ---- 지도 기본 코드 ----"):base.index("# ---- DBG 기록 ----")]
    orig = S.load_region

    def load_region(run_file):
        region, ns = orig(run_file)
        exec(MAP, ns)  # as c_llm_sim_sweep.py

        def lidar3d_points():  # as sweep_with_shim.py
            f = ns["lidar2d_points"]("front")
            b = ns["lidar2d_points"]("back")
            p = np.concatenate([f, b]) if (len(f) or len(b)) else np.zeros((0, 2))
            return np.concatenate([p, np.full((len(p), 1), 0.5)], axis=1) if len(p) else np.zeros((0, 3))

        ns["_BASE_DBG_STATE"] = {"t": 0.0, "window": None, "kept": 0, "dropped": 0}
        ns["lidar3d_points"] = lidar3d_points
        trace = []
        ns["_SIMX_TRACE"] = trace
        _CUR["trace"] = trace
        return region + TRACER, ns

    S.load_region = load_region
    S.OUTLINE = FAR_OUTLINE


# ---------------------------------------------------------------------------------------------------------------
# copy of claude_ros_sim2d.run() with a configurable 2D lidar content schedule (used only with --lidar measured)
def run_copy(run_file, movers, quiet=True, t_max=600.0, dt=1.0 / 60, tau=0.15,
             front_every=1, front_age=0.133, back_every=6, back_age=0.100, accel=None):
    region, ns = S.load_region(run_file)
    mission = ns["MISSION"]
    boxes = [(b["x"] - b["width"] / 2, b["x"] + b["width"] / 2, b["y"] - b["depth"] / 2, b["y"] + b["depth"] / 2)
             for b in mission["boxes"]]
    fixed_ns = {"np": np, "math": math}
    msrc = (ARENA / "base_carter_run_ros_map.py").read_text()
    i = msrc.index("FIXED_OBSTACLES = [")
    exec(msrc[i:msrc.index("\n]\n", i) + 3], fixed_ns)
    rects = np.array(boxes + [r[1:] for r in fixed_ns["FIXED_OBSTACLES"]], dtype=float)
    walls = (-10.30, 9.35, -12.15, 17.95)
    static_pts = np.concatenate([S.rect_perimeter(r) for r in rects] +
                                [S.rect_perimeter((walls[0] - 0.3, walls[0], walls[2], walls[3])),
                                 S.rect_perimeter((walls[1], walls[1] + 0.3, walls[2], walls[3])),
                                 S.rect_perimeter((walls[0], walls[1], walls[2] - 0.3, walls[2])),
                                 S.rect_perimeter((walls[0], walls[1], walls[3], walls[3] + 0.3))])
    state = {"pose": [*mission["start_xy_yaw"]], "t": 0.0, "front": np.zeros((0, 2)), "back": np.zeros((0, 2)), "k": 0}
    dbg = []

    def mover_squares(t):
        out = []
        for m in movers:
            x, y = AM.position(m, t)
            hx, hy = m["size"][0] / 2, m["size"][1] / 2
            out.append((x - hx, x + hx, y - hy, y + hy))
        return out

    hist = []
    AGE = {"front": front_age, "back": back_age}

    def old_pose(t):
        for tp, pose in reversed(hist):
            if tp <= t:
                return pose
        return hist[0][1]

    def scan(which):
        t_scan = state["t"] - AGE[which]
        x, y, yaw = old_pose(t_scan)
        pts = [static_pts] + [S.rect_perimeter(r, 0.05) for r in mover_squares(max(0.0, t_scan))]
        P = np.concatenate(pts)
        P = P[np.hypot(P[:, 0] - x, P[:, 1] - y) < 8.5]
        c, s = math.cos(yaw), math.sin(yaw)
        rx, ry = c * (P[:, 0] - x) + s * (P[:, 1] - y), -s * (P[:, 0] - x) + c * (P[:, 1] - y)
        R = np.stack([rx, ry], axis=1)
        if which == "front":
            ang = np.degrees(np.arctan2(ry, rx - 0.026))
            R = R[np.abs(ang) <= 140]
        else:
            ang = np.degrees(np.arctan2(ry, rx + 0.489))
            R = R[np.abs(ang) >= 40]
        body = (R[:, 0] >= S.BODY[0]) & (R[:, 0] <= S.BODY[1]) & (R[:, 1] >= S.BODY[2]) & (R[:, 1] <= S.BODY[3])
        return R[~body]

    def lidar2d_points(which="front"):
        return state[which]

    def to_world(points, pose):
        p = np.array(points, dtype=np.float64)
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * p[:, 0] - s * p[:, 1]
        wy = y + s * p[:, 0] + c * p[:, 1]
        p[:, 0], p[:, 1] = wx, wy
        return p

    def _print(*a, **k):
        dbg.append(" ".join(str(v) for v in a))

    ns.update(lidar2d_points=lidar2d_points, to_world=to_world, print=_print,
              START=mission["start_xy_yaw"], GOAL=mission["goal_xy_yaw"])
    exec(region, ns)
    va = wa = 0.0
    result = {"verdict": "timeout", "t": None, "hit": None}
    while state["t"] < t_max:
        t = state["t"]
        hist.append((t, tuple(state["pose"])))
        if len(hist) > 120:
            del hist[0]
        if state["k"] % front_every == 0:
            state["front"] = scan("front")
        if state["k"] % back_every == 0:
            state["back"] = scan("back")
        v, w, done = ns["controller"](t, tuple(state["pose"]), None)
        if done:
            x, y, yaw = state["pose"]
            gx, gy, gyaw = mission["goal_xy_yaw"]
            ok = math.hypot(x - gx, y - gy) <= 0.75 and abs(math.atan2(math.sin(yaw - gyaw), math.cos(yaw - gyaw))) <= 0.26
            result = {"verdict": "pass" if ok else "fail_goal", "t": t, "hit": None}
            break
        if accel:  # rate limits of the robot's DifferentialController (2.0 m/s^2, 2.68 rad/s^2) instead of the lag
            va += max(-accel[0] * dt, min(accel[0] * dt, v - va))
            wa += max(-accel[1] * dt, min(accel[1] * dt, w - wa))
        else:
            va += (v - va) * min(1.0, dt / tau)
            wa += (w - wa) * min(1.0, dt / tau)
        x, y, yaw = state["pose"]
        yaw += wa * dt
        x += va * math.cos(yaw) * dt
        y += va * math.sin(yaw) * dt
        state["pose"] = [x, y, yaw]
        state["t"] = t + dt
        state["k"] += 1
    result["pose"] = [round(v, 2) for v in state["pose"]]
    result["min_gap"] = {}
    result["dbg"] = dbg
    return result


# ---------------------------------------------------------------------------------------------------------------
def obb_aabb_gap(X, Y, C, Sn, box, cx, cy, hx, hy):
    """Exact gap [m] between the robot rectangle `box` (robot frame x0, x1, y0, y1) at poses (X, Y, cos, sin) and
    axis-aligned rectangles centred (cx, cy) with half sizes (hx, hy). Arrays broadcast; 0 where they overlap."""
    fx0, fx1, ly0, ly1 = box
    d = None
    for px, py in ((fx0, ly0), (fx1, ly0), (fx1, ly1), (fx0, ly1)):
        wx = X + C * px - Sn * py
        wy = Y + Sn * px + C * py
        dd = np.hypot(np.maximum(np.abs(wx - cx) - hx, 0.0), np.maximum(np.abs(wy - cy) - hy, 0.0))
        d = dd if d is None else np.minimum(d, dd)
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        mx, my = cx + sx * hx, cy + sy * hy
        rx = C * (mx - X) + Sn * (my - Y)
        ry = -Sn * (mx - X) + C * (my - Y)
        dd = np.hypot(np.maximum(np.maximum(fx0 - rx, rx - fx1), 0.0), np.maximum(np.maximum(ly0 - ry, ry - ly1), 0.0))
        d = np.minimum(d, dd)
    rcx_r, rcy_r, rhx, rhy = (fx0 + fx1) / 2, (ly0 + ly1) / 2, (fx1 - fx0) / 2, (ly1 - ly0) / 2
    rcx = X + C * rcx_r - Sn * rcy_r
    rcy = Y + Sn * rcx_r + C * rcy_r
    dx, dy = cx - rcx, cy - rcy
    ac, as_ = np.abs(C), np.abs(Sn)
    ov = ((np.abs(dx) <= hx + rhx * ac + rhy * as_) & (np.abs(dy) <= hy + rhx * as_ + rhy * ac)
          & (np.abs(dx * C + dy * Sn) <= rhx + hx * ac + hy * as_) & (np.abs(-dx * Sn + dy * C) <= rhy + hx * as_ + hy * ac))
    return np.where(ov, 0.0, d)


def obb_aabb_sep(X, Y, C, Sn, box, cx, cy, hx, hy):
    """Largest separating-axis separation [m]: > 0 apart (a lower bound of the gap), <= 0 overlapping, and then
    -value is the penetration depth (the shortest translation that separates the two rectangles)."""
    fx0, fx1, ly0, ly1 = box
    rcx_r, rcy_r, rhx, rhy = (fx0 + fx1) / 2, (ly0 + ly1) / 2, (fx1 - fx0) / 2, (ly1 - ly0) / 2
    rcx = X + C * rcx_r - Sn * rcy_r
    rcy = Y + Sn * rcx_r + C * rcy_r
    dx, dy = cx - rcx, cy - rcy
    ac, as_ = np.abs(C), np.abs(Sn)
    return np.maximum.reduce([np.abs(dx) - (hx + rhx * ac + rhy * as_), np.abs(dy) - (hy + rhx * as_ + rhy * ac),
                              np.abs(dx * C + dy * Sn) - (rhx + hx * ac + hy * as_),
                              np.abs(-dx * Sn + dy * C) - (rhy + hx * as_ + hy * ac)])


def shape_gap(X, Y, C, Sn, boxes, cx, cy, hx, hy):
    g = None
    for b in boxes:
        gg = obb_aabb_gap(X, Y, C, Sn, b, cx, cy, hx, hy)
        g = gg if g is None else np.minimum(g, gg)
    return g


def shape_pen(X, Y, C, Sn, boxes, cx, cy, hx, hy):
    """Penetration depth [m] of the robot shape (union of boxes) into the rectangle; 0 when apart."""
    p = None
    for b in boxes:
        pp = np.maximum(-obb_aabb_sep(X, Y, C, Sn, b, cx, cy, hx, hy), 0.0)
        p = pp if p is None else np.maximum(p, pp)
    return p


DELTAS = np.round(np.arange(-2.0, 2.0001, 0.02), 2)


def shift_contacts(t, X, Y, C, Sn, boxes, m, rows):
    """For each mover clock shift d in DELTAS (robot poses held fixed): does the shape touch mover m on these rows?"""
    if len(rows) == 0:
        return np.zeros(len(DELTAS), dtype=bool)
    tt = t[rows][None, :] + DELTAS[:, None]
    mx, my, _, _ = mover_xy(m, tt)
    g = shape_gap(X[rows][None, :], Y[rows][None, :], C[rows][None, :], Sn[rows][None, :], boxes, mx, my,
                  m["size"][0] / 2, m["size"][1] / 2)
    return (g <= 0.0).any(axis=1)


def mover_xy(m, t):
    (x0, y0), (x1, y1) = m["p0"], m["p1"]
    L = math.hypot(x1 - x0, y1 - y0)
    s = np.mod(m["speed"] * (np.maximum(t, 0.0) + m["phase"]), 2.0 * L)
    d = np.where(s <= L, s, 2.0 * L - s)
    sgn = np.where(s <= L, 1.0, -1.0)  # +1 moving p0 -> p1
    return x0 + (x1 - x0) * d / L, y0 + (y1 - y0) * d / L, sgn * m["speed"] * (x1 - x0) / L, sgn * m["speed"] * (y1 - y0) / L


def static_rects(run_file):
    src = Path(run_file).read_text()
    ns = {"math": math, "np": np}
    exec(src[src.index("MISSION = dict("):src.index("\n# ---- Carter")], ns)
    boxes = [(b["x"] - b["width"] / 2, b["x"] + b["width"] / 2, b["y"] - b["depth"] / 2, b["y"] + b["depth"] / 2)
             for b in ns["MISSION"]["boxes"]]
    fixed_ns = {"np": np, "math": math}
    msrc = (ARENA / "base_carter_run_ros_map.py").read_text()
    i = msrc.index("FIXED_OBSTACLES = [")
    exec(msrc[i:msrc.index("\n]\n", i) + 3], fixed_ns)
    names = [f"box{j:02d}" for j in range(len(boxes))] + [r[0] for r in fixed_ns["FIXED_OBSTACLES"]]
    return names, np.array(boxes + [r[1:] for r in fixed_ns["FIXED_OBSTACLES"]], dtype=float)


def analyse(T, movers, run_file, run_res, dt=1.0 / 60):
    """Contacts and gaps on the recorded poses. Row j = pose at t_j (the pose the stand-in checks after step j-1)."""
    t, X, Y, YAW, V, W = T[:, 0], T[:, 1], T[:, 2], T[:, 3], T[:, 4], T[:, 5]
    C, Sn = np.cos(YAW), np.sin(YAW)
    names, R = static_rects(run_file)
    rcx, rcy = (R[:, 0] + R[:, 1]) / 2, (R[:, 2] + R[:, 3]) / 2
    rhx, rhy = (R[:, 1] - R[:, 0]) / 2, (R[:, 3] - R[:, 2]) / 2
    mpos = {m["name"]: mover_xy(m, t) for m in movers}
    out = {}
    for shape, boxes in SHAPES.items():
        gaps = {}
        for m in movers:
            mx, my, _, _ = mpos[m["name"]]
            g = None
            for b in boxes:
                gg = obb_aabb_gap(X, Y, C, Sn, b, mx, my, m["size"][0] / 2, m["size"][1] / 2)
                g = gg if g is None else np.minimum(g, gg)
            gaps[m["name"]] = g
        # static rects: (N, K)
        gs = None
        for b in boxes:
            gg = obb_aabb_gap(X[:, None], Y[:, None], C[:, None], Sn[:, None], b, rcx[None], rcy[None], rhx[None], rhy[None])
            gs = gg if gs is None else np.minimum(gs, gg)
        first = {}
        for name, g in gaps.items():
            idx = np.nonzero(g <= 0.0)[0]
            if len(idx):
                first[name] = int(idx[0])
        sidx = np.nonzero((gs <= 0.0).any(axis=1))[0]
        if len(sidx):
            j = int(sidx[0])
            first["map:" + names[int(np.argmax(gs[j] <= 0.0))]] = j
        rec = {"min_gap": {}, "contacts": {k: round(float(t[j]), 3) for k, j in sorted(first.items(), key=lambda kv: kv[1])},
               "episode": {}, "shift": {}}
        for name, g in gaps.items():
            j = int(np.argmin(g))
            rec["min_gap"][name] = [round(float(g[j]), 4), round(float(t[j]), 2)]
            m = next(mm for mm in movers if mm["name"] == name)
            mx, my, _, _ = mpos[name]
            if name in first:
                # first contact episode: rows from the first contact while the gap stays 0
                j0 = first[name]
                j1 = j0
                while j1 + 1 < len(g) and g[j1 + 1] <= 0.0:
                    j1 += 1
                pen = shape_pen(X[j0:j1 + 1], Y[j0:j1 + 1], C[j0:j1 + 1], Sn[j0:j1 + 1], boxes, mx[j0:j1 + 1],
                                my[j0:j1 + 1], m["size"][0] / 2, m["size"][1] / 2)
                rec["episode"][name] = {"t0": round(float(t[j0]), 2), "dur_s": round(float(t[j1] - t[j0] + dt), 3),
                                        "max_pen_m": round(float(pen.max()), 4)}
                # mover clock shifts that remove every contact with this mover within +-10 s of the first one
                rows = np.nonzero(np.abs(t - t[j0]) <= 10.0)[0]
                hit = shift_contacts(t, X, Y, C, Sn, boxes, m, rows)
                free = DELTAS[~hit]
                rec["shift"][name] = {"kind": "escape", "min_abs_s": float(np.min(np.abs(free))) if len(free) else None,
                                      "earlier_s": float(free[free < 0].max()) if (free < 0).any() else None,
                                      "later_s": float(free[free > 0].min()) if (free > 0).any() else None}
            else:
                rows = np.nonzero(g < 1.3)[0]
                if len(rows):
                    hit = shift_contacts(t, X, Y, C, Sn, boxes, m, rows)
                    hs = DELTAS[hit]
                    rec["shift"][name] = {"kind": "hit", "min_abs_s": float(np.min(np.abs(hs))) if len(hs) else None,
                                          "earlier_s": float(hs[hs < 0].max()) if (hs < 0).any() else None,
                                          "later_s": float(hs[hs > 0].min()) if (hs > 0).any() else None}
        jmin = np.unravel_index(int(np.argmin(gs)), gs.shape)
        rec["min_gap_static"] = [round(float(gs[jmin]), 4), round(float(t[jmin[0]]), 2), names[jmin[1]]]
        box_cols = [k for k, n in enumerate(names) if n.startswith("box")]
        jb = np.unravel_index(int(np.argmin(gs[:, box_cols])), (gs.shape[0], len(box_cols)))
        rec["min_gap_mission_box"] = [round(float(gs[jb[0], box_cols[jb[1]]]), 4), round(float(t[jb[0]]), 2), names[box_cols[jb[1]]]]
        if first:
            obj, j = min(first.items(), key=lambda kv: kv[1])
            rec["verdict"], rec["t"], rec["hit"] = "collision", round(float(t[j]), 3), obj
            det = {"pose": [round(float(X[j]), 3), round(float(Y[j]), 3), round(float(YAW[j]), 3)]}
            if not obj.startswith("map:"):
                m = next(mm for mm in movers if mm["name"] == obj)
                mx, my, mvx, mvy = (float(a[j]) for a in mpos[obj])
                rx = C[j] * (mx - X[j]) + Sn[j] * (my - Y[j])
                ry = -Sn[j] * (mx - X[j]) + C[j] * (my - Y[j])
                # side of the robot the mover centre is on (robot box centre x = -0.225, half 0.365 x 0.25, + mover half 0.3)
                dxn, dyn = (rx + 0.225) / 0.665, ry / 0.55
                side = ("front" if dxn > 0 else "rear") if abs(dxn) >= abs(dyn) else ("left" if dyn > 0 else "right")
                rvx = C[j] * mvx + Sn[j] * mvy
                rvy = -Sn[j] * mvx + C[j] * mvy
                det.update(mover=[round(mx, 3), round(my, 3)], mover_v=[round(mvx, 2), round(mvy, 2)],
                           mover_in_robot=[round(float(rx), 3), round(float(ry), 3)],
                           mover_v_in_robot=[round(float(rvx), 2), round(float(rvy), 2)], side=side,
                           mover_toward_robot=bool(rx * rvx + ry * rvy < 0))
            j0 = max(0, j - int(round(1.0 / dt)))
            vv, ww = V[j0:j], W[j0:j]
            k = j - 1
            while k >= 0 and V[k] == 0.0 and W[k] == 0.0:
                k -= 1
            stopped_for = (j - 1 - k) * dt
            if len(vv) == 0:
                state = "start"
            elif stopped_for >= 0.5:
                state = "stopped"
            elif np.all(vv[-30:] == 0.0):
                state = "turning_in_place"
            else:
                state = "driving"
            det.update(robot_state=state, stopped_for_s=round(stopped_for, 2),
                       v_cmd_mean_1s=round(float(np.mean(vv)) if len(vv) else 0.0, 3),
                       w_cmd_absmean_1s=round(float(np.mean(np.abs(ww))) if len(ww) else 0.0, 3),
                       v_cmd_last=round(float(V[j - 1]) if j > 0 else 0.0, 3))
            rec["detail"] = det
        else:
            rec["verdict"], rec["t"], rec["hit"] = run_res["verdict"], run_res["t"], None
        out[shape] = rec
    gx, gy = 8.0, 16.5
    dg = np.hypot(X - gx, Y - gy)
    ent = np.nonzero(dg <= 0.75)[0]
    stopped = (V == 0.0) & (W == 0.0)
    return out, {"goal_entry_t": round(float(t[ent[0]]), 2) if len(ent) else None,
                 "stopped_time_s": round(float(stopped.sum() * dt), 2),
                 "stop_episodes": int(np.sum(stopped[1:] & ~stopped[:-1]) + (1 if stopped[0] else 0)),
                 "t_end": round(float(t[-1]), 2)}


def one(args):
    run_file, movers, k, lidar, trace_path, full, keep_dbg, motion = args
    t0 = time.time()
    try:
        acc = (2.0, 2.68) if motion == "ratelimit" else None
        if lidar == "measured":
            r = run_copy(run_file, movers, front_every=6, front_age=0.100, back_every=6, back_age=0.100, accel=acc, t_max=T_MAX)
        elif lidar == "standin_copy" or acc:
            r = run_copy(run_file, movers, accel=acc, t_max=T_MAX)
        else:
            r = S.run(run_file, movers, quiet=True, t_max=T_MAX)
        err = None
    except Exception:  # noqa: BLE001
        r = {"verdict": "error", "t": None, "hit": None, "pose": None, "dbg": []}
        err = traceback.format_exc()[-1500:]
    T = np.array(_CUR["trace"], dtype=np.float64)
    res = {"k": k, "phases": [round(m.get("phase", 0.0), 3) for m in movers], "run_verdict": r["verdict"], "run_t": r["t"],
           "final_pose": r.get("pose"), "error": err, "wall_s": None}
    if len(T):
        shapes, extra = analyse(T, movers, run_file, r)
        res["shapes"] = shapes
        res.update(extra)
        if trace_path:
            if full:
                np.savez_compressed(trace_path, trace=T)
            else:
                np.savez_compressed(trace_path, trace=T[::4].astype(np.float32))
    if keep_dbg and trace_path:
        Path(str(trace_path).replace(".npz", "_dbg.txt")).write_text("\n".join(r.get("dbg", [])))
    res["wall_s"] = round(time.time() - t0, 1)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_file"); ap.add_argument("base_file")
    ap.add_argument("--phases", default="v1"); ap.add_argument("--label", required=True)
    ap.add_argument("--out", required=True); ap.add_argument("--trace-dir", default="")
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--lidar", default="standin", choices=["standin", "standin_copy", "measured"])
    ap.add_argument("--full-trace", action="store_true"); ap.add_argument("--keep-dbg", action="store_true")
    ap.add_argument("--motion", default="lag", choices=["lag", "ratelimit"])
    a = ap.parse_args()
    install(a.base_file)
    sets = S.phase_sets(a.phases)
    td = Path(a.trace_dir) if a.trace_dir else None
    if td:
        td.mkdir(parents=True, exist_ok=True)
    jobs = [(a.run_file, ms, k, a.lidar, str(td / f"{a.label}_{k:02d}.npz") if td else "", a.full_trace, a.keep_dbg, a.motion)
            for k, ms in enumerate(sets)]
    t0 = time.time()
    if a.workers > 1 and len(jobs) > 1:
        with mp.get_context("fork").Pool(min(a.workers, len(jobs))) as pool:
            rows = pool.map(one, jobs, chunksize=1)
    else:
        rows = [one(j) for j in jobs]
    tally = {}
    for r in rows:
        for shape in SHAPES:
            v = r["shapes"][shape]["verdict"] if "shapes" in r else r["run_verdict"]
            tally.setdefault(shape, {}).setdefault(v, 0)
            tally[shape][v] += 1
        print(f"[{a.label} {r['k']:02d}] run={r['run_verdict']} t={r['run_t']} "
              + " ".join(f"{s}={r['shapes'][s]['verdict']}@{r['shapes'][s]['t']}:{r['shapes'][s]['hit']}" for s in SHAPES if 'shapes' in r)
              + f" wall={r['wall_s']}s", flush=True)
    out = {"run_file": a.run_file, "base_file": a.base_file, "phases": a.phases, "label": a.label, "lidar": a.lidar, "motion": a.motion,
           "tally": tally, "runs": rows, "wall_s": round(time.time() - t0, 1)}
    Path(a.out).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print("tally", json.dumps(tally), flush=True)


if __name__ == "__main__":
    main()
