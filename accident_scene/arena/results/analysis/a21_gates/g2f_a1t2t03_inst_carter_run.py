"""Mission runner - ACCIDENT ARENA (levels_zero2level-style base).

The givens are in the MISSION table below (from
accident_scene/arena/nova_carter_warehouse_arena.yaml): the whole warehouse is
the arena; the robot starts in one corner at START and must reach GOAL in the
opposite corner; static boxes stand in between.

PASS criteria are evaluated by the fixed harness (levels/common/carter_env.py):
  reached_goal      final distance <= position tolerance
                    (and |yaw error| <= yaw tolerance when it is set)
  no_collision      zero chassis contact events (when collision is scored)
  max_time_to_goal  first entry into the goal disc within the bound (when set)
  timeout_s         run cutoff in sim time - a safety stop so a run cannot go on
                    forever, not a pass criterion (there is no time limit)

ROBOT API available to the controller:
  controller(t, pose, env) is called once per 1/60 s sim step and must
  return (v, w, done):
    t     sim seconds since mission start
    pose  (x, y, yaw) ground-truth world pose of the chassis
    env   harness handle: env.raycast_scan(n_beams=61, fov_deg=180.0,
          z=0.35, max_range=6.0) -> [(bearing_rel_to_heading, distance_m),
          ...] - a planar PhysX ray fan around the current heading;
          distance == max_range means nothing hit on that bearing
    v     forward velocity command [m/s] on /cmd_vel
    w     yaw rate command [rad/s] on /cmd_vel
    done  True ends the mission (harness then stops the robot and evaluates)

The ONLY part meant to be modified is the block marked [EDIT REGION].  It
starts as the levels_zero2level default - no control code, the robot never
moves.  Everything outside it is fixed plumbing.
"""

import math  # noqa: F401  (available to the controller)
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "levels" / "common"))
sys.path.insert(0, str(HERE))
from arena_harness import (  # noqa: E402
    ArenaHarness,
    apply_record_quality,
    follow_camera,
    recording,
    setup_topdown_camera,
)

VARIANT = Path(__file__).stem.replace("_carter_run", "")  # "base" | <model name>
OUT = str(HERE / "results")

# scenario givens (from accident_scene/arena/nova_carter_warehouse_arena.yaml - not part of the answer)
# boxes: x, y = centre; width along X, depth along Y; resting on the floor
MISSION = dict(start_xy_yaw=(-9.0, -10.8, 1.0138),
               goal_xy_yaw=(8.0, 16.5, 1.0138), timeout_s=40.0,
               position_tolerance_m=0.75, yaw_tolerance_rad=0.26,
               max_time_to_goal_s=None, check_collision=True,
               boxes=[
                   {"x": -6.96, "y": -6.77, "width": 1.0, "depth": 1.0, "height": 1.0},  # 00
                   {"x": -2.35, "y": -2.57, "width": 1.0, "depth": 1.0, "height": 1.0},  # 01
                   {"x": -2.29, "y": 0.92, "width": 1.0, "depth": 1.0, "height": 1.0},  # 02
                   {"x": 0.5, "y": 4.2, "width": 5.0, "depth": 0.8, "height": 1.0},  # 03
                   {"x": 2.5, "y": 3.0, "width": 1.0, "depth": 1.6, "height": 0.6},  # 04
                   {"x": 3.9, "y": 4.2, "width": 1.8, "depth": 0.8, "height": 0.6},  # 05
                   {"x": 7.625, "y": 13.4, "width": 3.25, "depth": 1.0, "height": 0.6},  # 06
                   {"x": 1.8, "y": 9.0, "width": 1.0, "depth": 1.0, "height": 1.0},  # 07
                   {"x": 3.4, "y": 13.0, "width": 1.0, "depth": 1.0, "height": 1.0},  # 08
                   {"x": -4.5, "y": 7.5, "width": 1.2, "depth": 1.0, "height": 1.0},  # 09
                   {"x": -1.5, "y": 11.5, "width": 1.0, "depth": 1.2, "height": 1.0},  # 10
                   {"x": 3.0, "y": -7.6, "width": 1.2, "depth": 1.0, "height": 1.0},  # 11
                   {"x": 6.6, "y": -9.4, "width": 1.0, "depth": 1.0, "height": 1.0},  # 12
                   {"x": 0.2, "y": -9.6, "width": 1.2, "depth": 0.8, "height": 0.6},  # 13
               ])
START = MISSION["start_xy_yaw"]  # (x, y, yaw) - available to the controller
GOAL = MISSION["goal_xy_yaw"]    # (x, y, yaw) - available to the controller

# [EDIT REGION] mission controller - modify ONLY this block
# ===========================================================================

# ----------------------------------------------------------------------
#  Global configuration (waypoints, controller gains, limits)
# ----------------------------------------------------------------------
# Waypoints are defined in world (x, y) coordinates.  The robot will
# travel from the start position through each waypoint in order,
# finally stopping at the goal pose with the required yaw.
# The list stays clear of every static box defined in MISSION.
_WAYPOINTS = [
    (-9.0, -5.0),   # go north, clear the bottom‑row box (00)
    (-9.0,  2.0),   # continue north, clear lower‑left cluster
    (5.5,  2.0),    # move east below the long box (03) and box (04)
    (5.5, 14.0),    # go north, left of box (06)
    (8.0, 14.0),    # move east to align with goal x
    (8.0, 16.5),    # final goal position (same as GOAL)
]

# Controller gains and limits
_KP_ANGLE = 2.0          # proportional gain for heading error
_KP_DIST  = 0.6          # proportional gain for distance (speed scaling)
_MAX_SPEED = 0.6         # m/s – safe, slow speed
_MAX_ANG   = 1.0         # rad/s – max yaw rate
_WP_TOL    = 0.35        # m – distance to consider a waypoint reached

# State kept between controller calls
_current_wp = 0          # index of the waypoint we are currently heading for
_done = False            # becomes True once the goal pose is satisfied


def _normalize_angle(a: float) -> float:
    """Wrap angle to [-π, π]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def controller(t, pose, env):
    """Waypoint‑following controller.

    Returns (v, w, done) where:
        v – forward speed [m/s]
        w – yaw rate   [rad/s]
        done – True when the robot has reached GOAL with correct yaw.
    """
    global _current_wp, _done

    # ------------------------------------------------------------------
    #  Goal‑check (only after the last waypoint has been reached)
    # ------------------------------------------------------------------
    if _done:
        return 0.0, 0.0, True

    # ------------------------------------------------------------------
    #  If all waypoints have been visited, align to the goal yaw.
    # ------------------------------------------------------------------
    if _current_wp >= len(_WAYPOINTS):
        # Align to goal yaw
        _, _, goal_yaw = GOAL
        cur_yaw = pose[2]
        yaw_err = _normalize_angle(goal_yaw - cur_yaw)
        w = max(-_MAX_ANG, min(_MAX_ANG, _KP_ANGLE * yaw_err))
        v = 0.0
        # Check position tolerance as well (should already be close)
        dx = pose[0] - GOAL[0]
        dy = pose[1] - GOAL[1]
        pos_err = math.hypot(dx, dy)
        if pos_err <= MISSION["position_tolerance_m"] and abs(yaw_err) <= MISSION["yaw_tolerance_rad"]:
            _done = True
            return 0.0, 0.0, True
        return v, w, False

    # ------------------------------------------------------------------
    #  Normal waypoint navigation
    # ------------------------------------------------------------------
    wp_x, wp_y = _WAYPOINTS[_current_wp]
    dx = wp_x - pose[0]
    dy = wp_y - pose[1]
    dist = math.hypot(dx, dy)
    target_yaw = math.atan2(dy, dx)
    yaw_err = _normalize_angle(target_yaw - pose[2])

    # Proportional steering
    w = max(-_MAX_ANG, min(_MAX_ANG, _KP_ANGLE * yaw_err))

    # Speed scaling – slower when a large turn is required and when close.
    turn_factor = max(0.0, 1.0 - min(1.0, abs(yaw_err) / (math.pi / 2)))
    v = _MAX_SPEED * turn_factor * (dist / (dist + 0.5))

    # ------------------------------------------------------------------
    #  Waypoint arrival test
    # ------------------------------------------------------------------
    if dist <= _WP_TOL:
        _current_wp += 1
        # Pause briefly at the waypoint
        v = 0.0
        w = 0.0

    return v, w, False


# ========================= [END EDIT REGION] ===============================

# ---- A-2-1 test-run telemetry (REPORT.md 실험 15) -----------------------------------
# agent_loop.py --a21 appends this block after [END EDIT REGION] in run_isaac_sim test
# runners only; graded runners never contain it. It changes no command and no physics:
#   * run_mission's controller argument is wrapped at the call; the module-level name
#     `controller`, its attributes and globals stay exactly the model's;
#   * env.raycast_scan on the harness instance is wrapped to note what the scans returned;
#   * chassis contacts, scored or not, are read with PhysX get_contact_report() at the
#     start of each controller call (a second contact subscriber would run inside the
#     physics step; polling moved runs no more than two plain runs of the same code differ)
#     and folded into episodes per touched prim on the spot;
#   * a controller exception is noted and re-raised unchanged.
# Everything goes to results/<variant>_a21diag.json when run_mission returns or raises.
_A21_WATCH = ['_KP_ANGLE', '_KP_DIST', '_MAX_ANG', '_MAX_SPEED', '_WAYPOINTS', '_WP_TOL', '_current_wp', '_done', '_normalize_angle', 'controller']  # agent_loop fills in the EDIT REGION's module-level names
_A21_CONTACTS = True


def _a21_install():
    import json as _json
    import os as _os
    import sys as _sys
    import time as _time
    import traceback as _tb
    from pathlib import Path as _Path

    from arena_harness import ArenaHarness as _AH

    _file = _Path(__file__).resolve()
    _variant = _file.stem.replace("_carter_run", "")
    _orig_run = _AH.run_mission
    _CH = "/World/Nova_Carter_ROS/chassis_link"
    _ROBOT = "/World/Nova_Carter_ROS"

    def _run(self, controller_fn, *args, **kwargs):
        rows, raw, episodes, open_ep = [], [], [], {}
        scans = {"calls": 0, "last": None, "args": {}}
        changes, prev, initial = [], {}, {}
        state = {"t": 0.0, "calls": 0, "pose": None}
        error = {}
        orig_scan = self.raycast_scan

        def scan(*a, **k):
            r = orig_scan(*a, **k)
            scans["calls"] += 1
            try:
                key = "raycast_scan(" + ", ".join([repr(x) for x in a]
                                                  + [f"{kk}={vv!r}" for kk, vv in sorted(k.items())]) + ")"
                if key not in scans["args"] and len(scans["args"]) < 6:
                    scans["args"][key] = round(state["t"], 3)
                rng = k.get("max_range", a[3] if len(a) > 3 else 6.0)
                m = min(r, key=lambda bd: bd[1]) if r else (0.0, rng)
                last = scans["last"]
                if last is None or last[0] != state["t"] or m[1] < last[1]:
                    scans["last"] = (state["t"], round(float(m[1]), 3), round(float(m[0]), 3))
            except Exception:  # noqa: BLE001
                pass
            return r

        self.raycast_scan = scan

        def simple(v):
            if isinstance(v, bool) or isinstance(v, int):
                return v
            if isinstance(v, str) and len(v) <= 16:
                return v
            return None

        def snapshot(fn):
            snap = {}
            g = getattr(fn, "__globals__", {})
            for name in _A21_WATCH:
                if name in g and not callable(g[name]):
                    v = simple(g[name])
                    if v is not None:
                        snap[name] = v
            for owner in [fn] + [g[n] for n in _A21_WATCH if callable(g.get(n)) and g.get(n) is not fn]:
                for an, av in list(getattr(owner, "__dict__", {}).items())[:20]:
                    v = simple(av)
                    if v is not None:
                        snap[f"{getattr(owner, '__name__', '?')}.{an}"] = v
            return snap

        poll = None
        try:
            if _A21_CONTACTS:
                import omni.physx
                from pxr import PhysicsSchemaTools

                _iface = omni.physx.get_physx_simulation_interface()
                _paths = {}

                def _p(i):
                    v = _paths.get(i)
                    if v is None:
                        v = _paths[i] = str(PhysicsSchemaTools.intToSdfPath(i))
                    return v

                def poll(now):
                    rep = _iface.get_contact_report()
                    headers, data = rep[0], rep[1]
                    for h_ in headers:
                        typ = str(h_.type).split(".")[-1]
                        if "LOST" in typ:
                            continue
                        a0, a1 = _p(h_.actor0), _p(h_.actor1)
                        # the harness's rule (carter_env.boot.on_contact) decides scored
                        harness_partner = a1 if a0.startswith(_CH) else a0
                        touched, rcol = (a1, _p(h_.collider0)) if a0.startswith(_ROBOT) else (a0, _p(h_.collider1))
                        if touched.startswith(_ROBOT):
                            continue
                        t = round(now, 3)
                        # episodes per touched prim, gaps of 0.5 s or less joined: O(1) per report
                        e = open_ep.get(touched)
                        if e is not None and t - e[3] <= 0.5:
                            e[3] = t
                            e[4] += 1
                            continue
                        pt, sep = None, None
                        if h_.num_contact_data:
                            cd = data[h_.contact_data_offset]
                            pt = [round(cd.position[0], 3), round(cd.position[1], 3), round(cd.position[2], 3)]
                            sep = round(float(cd.separation), 4)
                        e = [touched, harness_partner, t, t, 1, pt, sep, rcol]
                        open_ep[touched] = e
                        if len(episodes) < 5000:
                            episodes.append(e)
                        if len(raw) < 500:
                            raw.append([t, typ, harness_partner, touched, rcol, pt, sep])
        except Exception as e:  # noqa: BLE001
            poll = None
            raw.append([None, "contact_poll_unavailable", repr(e)[:160], None, None, None, None])

        def wrapped(t, pose, env):
            state["t"] = t
            state["pose"] = pose
            if poll is not None:
                try:
                    poll(t)
                except Exception:  # noqa: BLE001
                    pass
            try:
                out = controller_fn(t, pose, env)
            except Exception as e:  # noqa: BLE001
                try:
                    frames = _tb.extract_tb(_sys.exc_info()[2])
                    error.update(type=type(e).__name__, msg=str(e)[:300], t=round(t, 3),
                                 pose=[round(pose[0], 3), round(pose[1], 3), round(pose[2], 3)],
                                 calls_before=state["calls"],
                                 frames=[[_Path(f.filename).name, f.lineno, f.name, (f.line or "")[:160]]
                                         for f in frames][-12:])
                except Exception:  # noqa: BLE001
                    pass
                raise
            state["calls"] += 1
            try:
                if not (isinstance(out, (tuple, list)) and len(out) == 3):
                    raise TypeError("not a 3-tuple")   # left for the harness to judge, as in grading
                v, w, done = out
                last = scans["last"]
                hit = last is not None and last[0] == t
                rows.append((round(t, 3), round(pose[0], 4), round(pose[1], 4), round(pose[2], 4),
                             round(float(v), 4), round(float(w), 4), 1 if done else 0,
                             last[1] if hit else None, last[2] if hit else None))
            except Exception:  # noqa: BLE001
                rows.append((round(t, 3), round(pose[0], 4), round(pose[1], 4), round(pose[2], 4),
                             None, None, None, None, None))
            try:
                if state["calls"] == 1 or state["calls"] % 30 == 0:
                    snap = snapshot(controller_fn)
                    if state["calls"] == 1:
                        initial.update(snap)
                        prev.update(snap)
                    elif len(changes) < 400:
                        for name, val in snap.items():
                            if prev.get(name, "<unset>") != val:
                                changes.append((round(t, 3), name, prev.get(name), val,
                                                round(pose[0], 3), round(pose[1], 3)))
                                prev[name] = val
            except Exception:  # noqa: BLE001
                pass
            return out

        try:
            return _orig_run(self, wrapped, *args, **kwargs)
        finally:
            self.raycast_scan = orig_scan
            try:
                t0 = self._t0 or 0.0
                path = _os.path.join(str(_file.parent / "results"), f"{_variant}_a21diag.json")
                with open(path, "w") as f:
                    _json.dump({"variant": _variant, "written": _time.strftime("%F %T"),
                                "columns": ["t", "x", "y", "yaw", "v_cmd", "w_cmd", "done",
                                            "scan_min_m", "scan_min_bearing"],
                                "rows": rows,
                                "episode_columns": ["touched", "harness_partner", "t0", "t1", "reports",
                                                    "first_point", "first_separation", "robot_collider"],
                                "contact_episodes": episodes,
                                "contacts_raw": raw,
                                "harness_collisions": [(round(c[0] - t0, 3), str(c[1]).split(".")[-1], c[2])
                                                       for c in self.collisions[:2000]],
                                "scan_calls": scans["calls"], "runner": _file.name,
                                "scan_args": [[k, v] for k, v in scans["args"].items()],
                                "state_initial": initial, "state_changes": changes, "watched": list(_A21_WATCH),
                                "controller_error": error or None}, f, separators=(",", ":"))
            except Exception as e2:  # noqa: BLE001
                print(f"[a21] diag write failed: {e2!r}", flush=True)

    _AH.run_mission = _run


_a21_install()
# ---- end A-2-1 test-run telemetry -------------------------------------------------------


h = ArenaHarness(level="accident_arena", variant=VARIANT, out_dir=OUT, **MISSION).boot()

# visualization only (CARTER_RECORD=1): path tracer + an arena camera
ctrl = controller
if recording():
    apply_record_quality()
    if os.environ.get("CARTER_RECORD_VIEW", "topdown") == "follow":
        ctrl = follow_camera(controller, h)
    else:
        # the walled interior incl. walls is ~20.0 m (x) by 30.6 m (y); north to the right
        setup_topdown_camera(h, center_xy=(-0.45, 2.85), view_w=36.4, view_h=20.5)

result = h.run_mission(ctrl, abort_after_collision_s=5.0)
h.close()
sys.exit(0 if result["verdict"] == "pass" else 1)
