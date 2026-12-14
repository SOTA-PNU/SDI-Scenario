import math

def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2*math.pi
    while angle < -math.pi:
        angle += 2*math.pi
    return angle

def controller(t, pose, env):
    # Global variables GOAL and MISSION must be defined in outer scope.
    # For test, define dummy GOAL and MISSION.
    # This test will just check that code runs with dummy env.
    # Define dummy GOAL and MISSION
    global GOAL, MISSION
    # For test, set GOAL and MISSION if not defined.
    try:
        GOAL
    except NameError:
        GOAL = (8.0, 16.5, 1.0138)
    try:
        MISSION
    except NameError:
        MISSION = {
            "position_tolerance_m": 0.75,
            "yaw_tolerance_rad": 0.26,
        }
    x, y, yaw = pose
    goal_x, goal_y, goal_yaw = GOAL
    dx = goal_x - x
    dy = goal_y - y
    goal_dist = math.hypot(dx, dy)
    # Compute angle to goal
    angle_to_goal = math.atan2(dy, dx)
    angle_error = wrap_angle(angle_to_goal - yaw)
    # Check goal condition
    if goal_dist <= MISSION["position_tolerance_m"] and abs(wrap_angle(goal_yaw - yaw)) <= MISSION["yaw_tolerance_rad"]:
        return 0.0, 0.0, True
    # Sensor scan
    scan = env.raycast_scan()
    # Parameters
    ROBOT_RADIUS = 0.3
    SAFE_DISTANCE = 0.8
    MAX_SPEED = 1.0
    MAX_ANGULAR = 1.0
    K_ANGLE = 2.0
    K_REP = 0.8
    K_TURN = 0.5
    repulsive = 0.0
    min_dist_ahead = 6.0
    left_min = 6.0
    right_min = 6.0
    for bearing, dist in scan:
        # Update min distances for avoidance decisions
        if -0.2 <= bearing <= 0.2:
            if dist < min_dist_ahead:
                min_dist_ahead = dist
        if bearing < 0:
            if dist < left_min:
                left_min = dist
        else:
            if dist < right_min:
                right_min = dist
        # Repulsive angular contribution if obstacle within safe distance
        if dist < SAFE_DISTANCE:
            mag = K_REP * (SAFE_DISTANCE - dist) / SAFE_DISTANCE
            repulsive += mag * (-bearing)
    # Avoidance turning if obstacle directly ahead
    w_avoid = 0.0
    if min_dist_ahead < SAFE_DISTANCE:
        w_avoid = K_TURN * (left_min - right_min)
    # Combine angular velocities
    w = K_ANGLE * angle_error + repulsive + w_avoid
    # Clamp angular velocity
    if w > MAX_ANGULAR:
        w = MAX_ANGULAR
    elif w < -MAX_ANGULAR:
        w = -MAX_ANGULAR
    # Compute forward speed based on alignment
    v = MAX_SPEED * max(0.0, 1.0 - abs(angle_error) / (math.pi/2))
    # Reduce speed if obstacle ahead
    if min_dist_ahead < SAFE_DISTANCE:
        clearance = max(0.0, (min_dist_ahead - ROBOT_RADIUS) / (SAFE_DISTANCE - ROBOT_RADIUS))
        v *= clearance
    # Ensure non-negative speed
    if v < 0.0:
        v = 0.0
    return v, w, False

# Dummy env for testing
def dummy_scan():
    # Return 61 beams from -pi/2 to pi/2 with max_range
    n_beams = 61
    fov = math.pi
    step = fov/(n_beams-1)
    start = -fov/2
    return [(start + i*step, 6.0) for i in range(n_beams)]

class DummyEnv:
    def raycast_scan(self, *args, **kwargs):
        return dummy_scan()

# Test controller at start pose
pose_start = (-9.0, -10.8, 1.0138)
print(controller(0.0, pose_start, DummyEnv()))

# Test at goal pose
pose_goal = (8.0, 16.5, 1.0138)
print(controller(0.0, pose_goal, DummyEnv()))
