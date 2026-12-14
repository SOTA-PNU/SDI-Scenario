"""My own crude 2D stand-in for the harness (NOT the repo simulator).

Unicycle robot with lagged v/w response, axis-aligned / oriented rectangle
obstacles with z ranges, planar ray fans, rectangle-footprint collision test.
Used only to exercise the controller logic (bugs, deadlocks, timing).
"""
import math
import sys
import time

import numpy as np

BASE = "/tmp/claude_arena/base_carter_run.py"
REGION = "/tmp/claude_arena/ctrl_region.py"


def load_controller(region_path=REGION):
    src = open(BASE).read()
    ns = {"math": math}
    # pull MISSION / START / GOAL from the base text
    a = src.index("MISSION = dict(")
    b = src.index("# [EDIT REGION]")
    exec(src[a:b], ns)
    exec(open(region_path).read(), ns)
    return ns


class Rect:
    """Oriented rectangle obstacle: centre, size along its own x/y, angle, z range."""

    def __init__(self, cx, cy, sx, sy, ang=0.0, z0=0.0, z1=2.0, name="", counted=True):
        self.cx, self.cy, self.sx, self.sy, self.ang = cx, cy, sx, sy, ang
        self.z0, self.z1, self.name, self.counted = z0, z1, name, counted
        c, s = math.cos(ang), math.sin(ang)
        hx, hy = sx / 2, sy / 2
        self.corners = [(cx + c * px - s * py, cy + s * px + c * py)
                        for px, py in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
        self.rad = math.hypot(hx, hy)


def box_xy(x0, x1, y0, y1, **kw):
    return Rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, **kw)


def ray_rects(ox, oy, angs, rects, max_range):
    """Vectorised ray vs rectangle edges.  Returns distances (max_range if no hit)."""
    dx = np.cos(angs)[:, None]
    dy = np.sin(angs)[:, None]
    best = np.full(len(angs), max_range)
    if not rects:
        return best
    P = []
    Q = []
    for r in rects:
        cs = r.corners
        for k in range(4):
            P.append(cs[k])
            Q.append(cs[(k + 1) % 4])
    P = np.array(P)
    Q = np.array(Q)
    ex = (Q[:, 0] - P[:, 0])[None, :]
    ey = (Q[:, 1] - P[:, 1])[None, :]
    wx = (P[:, 0] - ox)[None, :]
    wy = (P[:, 1] - oy)[None, :]
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        tt = (wx * ey - wy * ex) / den
        uu = (wx * dy - wy * dx) / den
    ok = (np.abs(den) > 1e-12) & (tt >= 0) & (uu >= 0) & (uu <= 1)
    tt = np.where(ok, tt, np.inf)
    m = tt.min(axis=1)
    return np.minimum(best, m)


def sat_overlap(A, B):
    for poly in (A, B):
        n = len(poly)
        for k in range(n):
            x1, y1 = poly[k]
            x2, y2 = poly[(k + 1) % n]
            nx, ny = y2 - y1, x1 - x2
            pa = [nx * p[0] + ny * p[1] for p in A]
            pb = [nx * p[0] + ny * p[1] for p in B]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


class MockEnv:
    def __init__(self, rects, robot_len=0.75, robot_wid=0.52, robot_off=0.0, robot_h=0.65,
                 beam_cap=None):
        self.rects = rects
        self.pose = None
        self.robot_len, self.robot_wid, self.robot_off, self.robot_h = robot_len, robot_wid, robot_off, robot_h
        self.nscan = 0

    def raycast_scan(self, n_beams=61, fov_deg=180.0, z=0.35, max_range=6.0):
        self.nscan += 1
        x, y, yaw = self.pose
        near = [r for r in self.rects if r.z0 <= z <= r.z1 and
                math.hypot(r.cx - x, r.cy - y) < max_range + r.rad + 0.1]
        if n_beams > 1:
            bs = [math.radians(-fov_deg / 2 + i * fov_deg / (n_beams - 1)) for i in range(n_beams)]
        else:
            bs = [0.0]
        d = ray_rects(x, y, np.array(bs) + yaw, near, max_range)
        return [(b, float(min(max_range, di))) for b, di in zip(bs, d)]

    def footprint(self, pose=None):
        x, y, yaw = pose or self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        hl, hw, o = self.robot_len / 2, self.robot_wid / 2, self.robot_off
        return [(x + c * (px + o) - s * py, y + s * (px + o) + c * py)
                for px, py in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]

    def collisions(self):
        fp = self.footprint()
        x, y, _ = self.pose
        hits = []
        for r in self.rects:
            if r.z1 < 0.02 or r.z0 > self.robot_h:
                continue
            if math.hypot(r.cx - x, r.cy - y) > r.rad + 0.6:
                continue
            if sat_overlap(fp, r.corners):
                hits.append(r.name)
        return hits

    def min_clear(self):
        """Smallest distance from footprint polygon to any obstacle corner/edge (approx)."""
        fp = self.footprint()
        x, y, _ = self.pose
        best = 9.0
        for r in self.rects:
            if r.z1 < 0.02 or r.z0 > self.robot_h:
                continue
            if math.hypot(r.cx - x, r.cy - y) > r.rad + 2.0:
                continue
            for P in (fp, r.corners):
                Q = r.corners if P is fp else fp
                for p in P:
                    for k in range(4):
                        a = Q[k]
                        b = Q[(k + 1) % 4]
                        best = min(best, seg_dist(p, a, b))
        return best


def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    vx, vy = bx - ax, by - ay
    L = vx * vx + vy * vy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L))
    qx, qy = ax + t * vx, ay + t * vy
    return math.hypot(px - qx, py - qy)


def base_world(mission, wall=(-10.45, 9.55, -12.45, 18.15), th=0.25):
    x0, x1, y0, y1 = wall
    R = [
        box_xy(x0, x0 + th, y0, y1, name="wallW", counted=False),
        box_xy(x1 - th, x1, y0, y1, name="wallE", counted=False),
        box_xy(x0, x1, y0, y0 + th, name="wallS", counted=False),
        box_xy(x0, x1, y1 - th, y1, name="wallN", counted=False),
    ]
    for k, b in enumerate(mission["boxes"]):
        R.append(Rect(b["x"], b["y"], b["width"], b["depth"], 0.0, 0.0, b["height"], name="box%02d" % k))
    return R


def forklift(cx, cy, ang, name="forklift", fork_z=(0.0, 0.05)):
    """Body 1.2 x 2.3 m (z 0..2.1) + 2 forks 1.1 m long in front (low)."""
    c, s = math.cos(ang), math.sin(ang)
    out = [Rect(cx, cy, 2.3, 1.2, ang, 0.0, 2.1, name)]
    for lat in (-0.35, 0.35):
        fx = cx + c * (1.15 + 0.55) - s * lat
        fy = cy + s * (1.15 + 0.55) + c * lat
        out.append(Rect(fx, fy, 1.1, 0.12, ang, fork_z[0], fork_z[1], name + "_fork"))
    return out


def shelf_west(y0, y1, depth=0.9, xwall=-10.2, levels=((0.10, 0.15), (0.90, 0.95), (1.7, 1.75)),
               post_step=1.8, name="shelfW"):
    out = []
    xf = xwall + depth
    for (z0, z1) in levels:
        out.append(box_xy(xwall, xf, y0, y1, z0=z0, z1=z1, name=name))
    y = y0
    while y <= y1 + 1e-6:
        out.append(box_xy(xf - 0.08, xf, y, y + 0.08, z0=0.0, z1=2.0, name=name))
        out.append(box_xy(xwall, xwall + 0.08, y, y + 0.08, z0=0.0, z1=2.0, name=name))
        y += post_step
    return out


def pillars(xs, ys, size=0.5, name="pillar"):
    return [Rect(x, y, size, size, 0.0, 0.0, 6.0, name, counted=False) for x in xs for y in ys]


def run(rects, ctrl_ns=None, timeout=120.0, verbose=False, tau_v=0.12, tau_w=0.08,
        robot_len=0.75, robot_wid=0.52, robot_off=0.0, record=False, label=""):
    ns = ctrl_ns or load_controller()
    M = ns["MISSION"]
    env = MockEnv(rects, robot_len, robot_wid, robot_off)
    x, y, yaw = M["start_xy_yaw"]
    env.pose = (x, y, yaw)
    v_act = w_act = 0.0
    dt = 1.0 / 60.0
    t = 0.0
    first_col = None
    cols = set()
    done = False
    minclr = 9.0
    trace = []
    wall0 = time.time()
    ctrl_time = 0.0
    steps = 0
    while t < timeout:
        c0 = time.time()
        v, w, done = ns["controller"](t, env.pose, env)
        ctrl_time += time.time() - c0
        if done:
            break
        # lagged response, with accel limits
        v_act += max(-3.0 * dt, min(3.0 * dt, (v - v_act) * dt / tau_v))
        w_act += max(-8.0 * dt, min(8.0 * dt, (w - w_act) * dt / tau_w))
        x += v_act * math.cos(yaw) * dt
        y += v_act * math.sin(yaw) * dt
        yaw = math.atan2(math.sin(yaw + w_act * dt), math.cos(yaw + w_act * dt))
        env.pose = (x, y, yaw)
        t += dt
        steps += 1
        if steps % 6 == 0:
            hits = env.collisions()
            if hits:
                cols.update(hits)
                if first_col is None:
                    first_col = t
            minclr = min(minclr, env.min_clear())
        if record and steps % 6 == 0:
            trace.append((t, x, y, yaw, v_act, w_act))
        if first_col is not None and t - first_col > 5.0:
            break
    gx, gy, gyaw = M["goal_xy_yaw"]
    dpos = math.hypot(gx - x, gy - y)
    dyaw = abs(math.atan2(math.sin(gyaw - yaw), math.cos(gyaw - yaw)))
    ok = done and dpos <= 0.75 and dyaw <= 0.26 and not cols
    res = dict(label=label, ok=ok, done=done, t=round(t, 2), dpos=round(dpos, 3), dyaw=round(dyaw, 3),
               cols=sorted(cols), minclr=round(minclr, 3), wall=round(time.time() - wall0, 1),
               ctrl=round(ctrl_time, 1))
    if record:
        res["trace"] = trace
        res["ns"] = ns
    return res


if __name__ == "__main__":
    ns = load_controller()
    R = base_world(ns["MISSION"])
    print(run(R, ns, label="base"))
