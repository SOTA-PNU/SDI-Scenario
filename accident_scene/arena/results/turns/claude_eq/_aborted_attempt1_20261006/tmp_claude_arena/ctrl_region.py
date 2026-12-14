#
# Approach: occupancy-grid navigation with the MISSION boxes as a prior.
#   * prior map: the outer walls (arena ~20.0 x 30.6 m incl. walls, centred on
#     (-0.45, 2.85)) and every MISSION box - including the low ones
#     (h <= 0.25 m) that a 0.35 m ray fan can not see.
#   * every step one ray fan is cast, cycling through several heights:
#     0.35 m all round (walls, pillars, shelf, forklift body), 0.10 m and
#     0.03 m (forks, pallets, low boxes) and 0.60 m (overhangs).  Every hit is
#     written into the grid.
#   * a clearance field (distance to the nearest occupied cell, capped) feeds
#     an 8-connected A* whose step cost rises near obstacles; the path is
#     replanned when the map changes or the path gets blocked.
#   * pure-pursuit tracking; speed limited by clearance, heading error, the
#     upcoming turn, the free corridor ahead and the goal distance.
#   * at the goal: stop, turn in place to the GOAL yaw, hold still, done.
# Everything is a pure function of the (t, pose, scan) sequence -> deterministic.

_RES = 0.1                            # grid cell [m]
_GX0, _GY0 = -13.2, -15.2             # grid lower-left corner [m]
_NX, _NY = 256, 362                   # -> x in [-13.2, 12.4], y in [-15.2, 21.0]
_WALL = (-10.2, 9.3, -12.2, 17.9)     # assumed inner wall faces (prior only)
_HITWIN = (-10.9, 10.0, -12.9, 18.6)  # ray hits outside this window are ignored
_DMAX = 170       # clearance field cap [cm]
_R_SOFT = 160     # step cost rises below this clearance [cm]
_R_HARD = 55      # path cells need at least this clearance [cm]
_R_MIN = 36       # allowed only close to the robot, to get out of a tight spot [cm]
_K_SOFT = 5.0     # extra step cost factor at _R_HARD
_V_MAX = 1.0      # [m/s]
_W_MAX = 1.2      # [rad/s]
_HALF_W = 0.32    # chassis half width incl. margin [m]
_FRONT = 0.48     # chassis front ahead of the pose origin incl. margin [m]
# ray fans, cycled one per step: (z [m], fov [deg], beams, min / max range used [m])
_SCANS = ((0.35, 360.0, 181, 0.30, 5.9), (0.10, 180.0, 121, 0.45, 4.5),
          (0.35, 360.0, 181, 0.30, 5.9), (0.03, 180.0, 121, 0.45, 4.5),
          (0.35, 360.0, 181, 0.30, 5.9), (0.60, 180.0, 91, 0.45, 4.5))

_S = {}   # controller state (map, path, modes) - filled on the first call


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _cell(x, y):
    return int((y - _GY0) / _RES) * _NX + int((x - _GX0) / _RES)


def _mark(S, i):
    """Occupy cell i and lower the clearance field around it."""
    occ = S["occ"]
    if occ[i]:
        return False
    occ[i] = 1
    dc = S["dc"]
    for off, d in S["ker"]:
        j = i + off
        if d < dc[j]:
            dc[j] = d
    return True


def _setup(S):
    NX, NY, R = _NX, _NY, _RES
    n = NX * NY
    wx0, wx1, wy0, wy1 = _WALL
    occ = bytearray(n)
    dc = [_DMAX] * n
    for iy in range(NY):
        cy = _GY0 + (iy + 0.5) * R
        dy = min(cy - wy0, wy1 - cy)
        row = iy * NX
        for ix in range(NX):
            cx = _GX0 + (ix + 0.5) * R
            d = min(dy, cx - wx0, wx1 - cx)
            if d <= 0.0:
                occ[row + ix] = 1
                dc[row + ix] = 0
            elif d * 100.0 < _DMAX:
                dc[row + ix] = int(d * 100.0)
    rk = _DMAX // 10
    ker = []
    for ky in range(-rk, rk + 1):
        for kx in range(-rk, rk + 1):
            d = int(round(math.hypot(kx, ky) * R * 100.0))
            if d < _DMAX:
                ker.append((ky * NX + kx, d))
    S["occ"], S["dc"], S["ker"] = occ, dc, ker
    # MISSION boxes (+5 cm): interior cells occupied, rim cells stamped
    for b in MISSION["boxes"]:
        x0 = b["x"] - 0.5 * b["width"] - 0.05
        x1 = b["x"] + 0.5 * b["width"] + 0.05
        y0 = b["y"] - 0.5 * b["depth"] - 0.05
        y1 = b["y"] + 0.5 * b["depth"] + 0.05
        ix0 = int(math.ceil((x0 - _GX0) / R - 0.5))
        ix1 = int(math.floor((x1 - _GX0) / R - 0.5))
        iy0 = int(math.ceil((y0 - _GY0) / R - 0.5))
        iy1 = int(math.floor((y1 - _GY0) / R - 0.5))
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                i = iy * NX + ix
                if ix in (ix0, ix1) or iy in (iy0, iy1):
                    _mark(S, i)
                else:
                    occ[i] = 1
                    dc[i] = 0
    # octile-distance heuristic to the goal cell (cost units: 100 per 0.1 m)
    gx = int((GOAL[0] - _GX0) / R)
    gy = int((GOAL[1] - _GY0) / R)
    H = [0] * n
    for iy in range(NY):
        ay = abs(iy - gy)
        row = iy * NX
        for ix in range(NX):
            ax = abs(ix - gx)
            H[row + ix] = 100 * ax + 41 * ay if ax > ay else 100 * ay + 41 * ax
    # extra cost along the west wall (the west shelf stands there)
    pen = [0] * n
    for ix in range(NX):
        cx = _GX0 + (ix + 0.5) * R
        if cx < -8.0:
            p = int(150.0 * (-8.0 - cx))
            for iy in range(NY):
                pen[iy * NX + ix] = p
    # step cost by clearance [cm]: 0 = not traversable
    SO = [0] * (_DMAX + 1)
    SD = [0] * (_DMAX + 1)
    for c in range(_DMAX + 1):
        if c < _R_MIN:
            continue
        if c < _R_HARD:
            f = 20.0
        elif c < _R_SOFT:
            f = 1.0 + _K_SOFT * ((_R_SOFT - c) / float(_R_SOFT - _R_HARD)) ** 2
        else:
            f = 1.0
        SO[c] = int(100.0 * f + 0.5)
        SD[c] = int(141.42 * f + 0.5)
    S.update(H=H, pen=pen, SO=SO, SD=SD, gcell=gy * NX + gx,
             ver=0, pver=-1, pt=-1e9, path=None, cells=None, pi=0, off=0.0,
             mode="NAV", rot=False, ht=0.0, tp=None, v=0.0, w=0.0, k=0,
             custom=True)


def _sense(S, env, x, y, yaw):
    """Cast one ray fan (height cycles per step) and write the hits into the map."""
    z, fov, nb, rmin, rmax = _SCANS[S["k"] % len(_SCANS)]
    S["k"] += 1
    scan = None
    if S["custom"]:
        try:
            scan = env.raycast_scan(n_beams=nb, fov_deg=fov, z=z, max_range=6.0)
        except Exception:
            S["custom"] = False
    if scan is None:
        if z != 0.35:
            return
        scan, rmin, rmax = env.raycast_scan(), 0.30, 5.9
    hx0, hx1, hy0, hy1 = _HITWIN
    new = 0
    for b, d in scan:
        if d < rmin or d > rmax:
            continue
        if d < 0.8 and abs(b) > 1.75:     # behind the robot: maybe its own body
            continue
        a = yaw + b
        px = x + d * math.cos(a)
        py = y + d * math.sin(a)
        if px < hx0 or px > hx1 or py < hy0 or py > hy1:
            continue
        if _mark(S, _cell(px, py)):
            new += 1
    if new:
        S["ver"] += 1


def _plan(S, x, y, esc):
    """A* from the robot cell to the goal; returns (cells, cost) or None."""
    NX = _NX
    dc, H, pen, SO, SD = S["dc"], S["H"], S["pen"], S["SO"], S["SD"]
    sx = int((x - _GX0) / _RES)
    sy = int((y - _GY0) / _RES)
    s = sy * NX + sx
    goal = S["gcell"]
    if dc[goal] < _R_HARD:   # goal cell not admissible: take the closest admissible one
        best, bd = None, 1e9
        for ky in range(-10, 11):
            for kx in range(-10, 11):
                j = goal + ky * NX + kx
                if dc[j] >= _R_HARD and kx * kx + ky * ky < bd:
                    best, bd = j, kx * kx + ky * ky
        if best is None:
            return None
        goal = best
    n = NX * _NY
    big = 1 << 60
    g = [big] * n
    par = [-1] * n
    closed = bytearray(n)
    g[s] = 0
    cf = H[s]
    B = {cf: [s]}
    RH = _R_HARD
    orth = (1, -1, NX, -NX)
    diag = (NX + 1, NX - 1, 1 - NX, -1 - NX)
    found = False
    while B:
        lst = B.get(cf)
        if not lst:
            if lst is not None:
                del B[cf]
            cf += 1
            continue
        i = lst.pop()
        if closed[i]:
            continue
        closed[i] = 1
        if i == goal:
            found = True
            break
        gi = g[i]
        for tab, offs in ((SO, orth), (SD, diag)):
            for off in offs:
                j = i + off
                if closed[j]:
                    continue
                c = dc[j]
                if c < RH:
                    if c < esc or abs(j % NX - sx) > 10 or abs(j // NX - sy) > 10:
                        continue
                    st = tab[c] if c >= _R_MIN else tab[_R_MIN]
                else:
                    st = tab[c]
                ng = gi + st + pen[j]
                if ng < g[j]:
                    g[j] = ng
                    par[j] = i
                    f = ng + H[j]
                    if f < cf:
                        f = cf
                    l2 = B.get(f)
                    if l2 is None:
                        B[f] = [j]
                    else:
                        l2.append(j)
    if not found:
        return None
    cells = []
    i = goal
    while i != -1:
        cells.append(i)
        i = par[i]
    cells.reverse()
    return cells, g[goal]


def _install(S, cells, x, y):
    NX, R = _NX, _RES
    P = [(_GX0 + (i % NX + 0.5) * R, _GY0 + (i // NX + 0.5) * R) for i in cells]
    P[0] = (x, y)
    if cells[-1] == S["gcell"]:
        P[-1] = (GOAL[0], GOAL[1])
    for _ in range(3):   # light smoothing of the grid staircase, ends kept
        Q = P[:]
        for k in range(2, len(P) - 2):
            Q[k] = ((P[k - 2][0] + P[k - 1][0] + P[k][0] + P[k + 1][0] + P[k + 2][0]) / 5.0,
                    (P[k - 2][1] + P[k - 1][1] + P[k][1] + P[k + 1][1] + P[k + 2][1]) / 5.0)
        P = Q
    S["path"], S["cells"], S["pi"], S["off"] = P, cells, 0, 0.0


def _path_cost(S):
    """Remaining cost of the current path on the current map (None if blocked)."""
    cells, dc, pen, SO, SD = S["cells"], S["dc"], S["pen"], S["SO"], S["SD"]
    k0 = S["pi"]
    tot = 0
    for k in range(k0 + 1, len(cells)):
        j = cells[k]
        c = dc[j]
        if c < _R_HARD:
            if k > k0 + 10:
                return None
            c = max(c, _R_MIN)
        dif = abs(j - cells[k - 1])
        tot += (SO[c] if dif == 1 or dif == _NX else SD[c]) + pen[j]
    return tot


def _blocked(S):
    cells, dc = S["cells"], S["dc"]
    for k in range(S["pi"] + 12, min(len(cells), S["pi"] + 70)):
        if dc[cells[k]] < _R_HARD:
            return True
    return False


def _free_ahead(S, x, y, yaw, look):
    """Free distance in front of the chassis inside its swept corridor (map based)."""
    occ = S["occ"]
    c, s = math.cos(yaw), math.sin(yaw)
    lats = [-_HALF_W - 0.05 + k * (2.0 * _HALF_W + 0.1) / 8.0 for k in range(9)]
    d = _FRONT - 0.1
    while d <= _FRONT + look:
        bx, by = x + d * c, y + d * s
        for la in lats:
            if occ[_cell(bx - la * s, by + la * c)]:
                return d - _FRONT
        d += 0.05
    return look


def _nav(S, t, x, y, yaw, dg):
    """Path planning + pure pursuit.  Returns (v, w)."""
    dc = S["dc"]
    clear = dc[_cell(x, y)] / 100.0
    need = S["path"] is None
    forced = need
    if not need and t - S["pt"] >= 0.2 and (S["off"] > 0.6 or _blocked(S)):
        need = forced = True
    if not need and S["ver"] != S["pver"] and t - S["pt"] >= 0.5:
        need = True
    if need:
        S["pt"], S["pver"] = t, S["ver"]
        res = _plan(S, x, y, _R_MIN) or _plan(S, x, y, 10)
        if res is not None:
            cells, cost = res
            keep = False
            if not forced and S["path"] is not None:
                old = _path_cost(S)
                keep = old is not None and cost > old - max(150, 0.03 * old)
            if not keep:
                _install(S, cells, x, y)
    P = S["path"]
    if P is None:            # no route known (should not happen): look around slowly
        return 0.0, 0.3
    n = len(P)
    pi = S["pi"]
    best, bd = pi, 1e18
    for k in range(pi, min(n, pi + 40)):
        d = (P[k][0] - x) ** 2 + (P[k][1] - y) ** 2
        if d < bd:
            best, bd = k, d
    S["pi"], S["off"] = best, math.sqrt(bd)
    # pure pursuit target (shorter lookahead when close to obstacles)
    L = min(1.0, max(0.45, 0.45 + 0.5 * (clear - 0.6)))
    if dg <= L or best >= n - 1:
        tx, ty = GOAL[0], GOAL[1]
    else:
        k = best
        while k < n - 1 and (P[k][0] - x) ** 2 + (P[k][1] - y) ** 2 < L * L:
            k += 1
        tx, ty = P[k]
    alpha = _wrap(math.atan2(ty - y, tx - x) - yaw)
    kf = min(n - 1, best + 20)
    if (P[kf][0] - x) ** 2 + (P[kf][1] - y) ** 2 > 0.09:
        beta = _wrap(math.atan2(P[kf][1] - y, P[kf][0] - x) - yaw)
    else:
        beta = alpha
    v = _V_MAX
    v = min(v, 0.3 + 0.75 * max(0.0, clear - 0.5))
    v = min(v, _V_MAX * max(0.0, 1.0 - abs(alpha) / 1.1))
    v = min(v, _V_MAX * max(0.3, 1.0 - 0.5 * abs(beta)))
    v = min(v, math.sqrt(1.0 * dg), 0.07 + 0.8 * dg)
    fa = _free_ahead(S, x, y, yaw, 1.6)
    v = min(v, math.sqrt(1.6 * max(0.0, fa - 0.1)))
    if S["rot"]:
        if abs(alpha) < 0.35:
            S["rot"] = False
    elif abs(alpha) > 1.0:
        S["rot"] = True
    if S["rot"]:
        w = max(-1.0, min(1.0, 1.8 * alpha))
        if abs(w) < 0.3:
            w = math.copysign(0.3, alpha)
        return 0.0, w
    return v, max(-_W_MAX, min(_W_MAX, 2.0 * alpha))


def controller(t, pose, env):
    """Map -> plan -> track to GOAL, then turn to the GOAL yaw and stop."""
    S = _S
    if not S:
        _setup(S)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    dt = 1.0 / 60.0 if S["tp"] is None else min(0.1, max(1e-3, t - S["tp"]))
    S["tp"] = t
    _sense(S, env, x, y, yaw)
    gx, gy, gyaw = GOAL
    dg = math.hypot(gx - x, gy - y)
    v = w = 0.0
    done = False
    mode = S["mode"]
    if mode == "NAV":
        behind = abs(_wrap(math.atan2(gy - y, gx - x) - yaw)) > 1.6
        if dg < 0.08 or (dg < 0.35 and behind) or (t > 105.0 and dg < 0.6):
            mode = "ALIGN"
        else:
            v, w = _nav(S, t, x, y, yaw, dg)
    if mode == "ALIGN":
        err = _wrap(gyaw - yaw)
        if abs(err) < 0.025:
            mode, S["ht"] = "HOLD", t
        else:
            w = max(-0.8, min(0.8, 1.6 * err))
            if abs(w) < 0.15:
                w = math.copysign(0.15, err)
    if mode == "HOLD":
        v = w = 0.0
        if t - S["ht"] >= 0.5 and abs(S["v"]) < 0.02 and abs(S["w"]) < 0.02:
            err = _wrap(gyaw - yaw)
            if dg <= 0.5 and abs(err) <= 0.12:
                done = True
            elif dg > 0.5:
                mode, S["path"] = "NAV", None
            else:
                mode = "ALIGN"
    S["mode"] = mode
    # acceleration limits
    v = S["v"] + max(-1.5 * dt, min(0.7 * dt, v - S["v"]))
    w = S["w"] + max(-4.0 * dt, min(4.0 * dt, w - S["w"]))
    S["v"], S["w"] = v, w
    return v, w, done
