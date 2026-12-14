
"""Simple simulation for candidate controller.
Runs a basic kinematic simulation with no obstacles.
"""
import importlib.util
import math
import pathlib
import sys
import time

CANDIDATE_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')

# Load candidate module
spec = importlib.util.spec_from_file_location('candidate', CANDIDATE_PATH)
candidate = importlib.util.module_from_spec(spec)
sys.modules['candidate'] = candidate
spec.loader.exec_module(candidate)

# Dummy environment with raycast_scan
class DummyEnv:
    def raycast_scan(self, n_beams=61, fov_deg=180.0, z=0.35, max_range=6.0):
        # Return empty list meaning no obstacles
        return []

def run_simple_test():
    env = DummyEnv()
    # Use START and GOAL from candidate
    pose = list(candidate.START)  # [x, y, yaw]
    t = 0.0
    dt = 1.0/60.0
    max_time = candidate.MISSION.get('timeout_s', 120.0)
    while t < max_time:
        v, w, done = candidate.controller(t, tuple(pose), env)
        # Update pose
        pose[0] += v * math.cos(pose[2]) * dt
        pose[1] += v * math.sin(pose[2]) * dt
        pose[2] += w * dt
        # Normalize yaw
        while pose[2] <= -math.pi:
            pose[2] += 2*math.pi
        while pose[2] > math.pi:
            pose[2] -= 2*math.pi
        t += dt
        if done:
            break
    # Compute final errors
    goal_x, goal_y, goal_yaw = candidate.GOAL
    pos_err = math.hypot(pose[0] - goal_x, pose[1] - goal_y)
    yaw_err = abs((pose[2] - goal_yaw + math.pi) % (2*math.pi) - math.pi)
    pos_tol = candidate.MISSION['position_tolerance_m']
    yaw_tol = candidate.MISSION['yaw_tolerance_rad']
    passed = (pos_err <= pos_tol) and (yaw_err <= yaw_tol) and done
    return {
        'passed': passed,
        'pos_err': pos_err,
        'yaw_err': yaw_err,
        'time': t,
        'done': done,
    }

if __name__ == '__main__':
    result = run_simple_test()
    print('Simple test result:', result)
