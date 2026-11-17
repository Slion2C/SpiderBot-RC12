"""SI-unit three-joint spider leg; +pitch rotates +X toward -Z."""
import math

LEGS = ("FL", "ML", "RL", "FR", "MR", "RR")
ORDER = ("FL", "RR", "ML", "FR", "RL", "MR")
TRIPODS = (("FL", "MR", "RL"), ("FR", "ML", "RR"))
JOINTS = ("hip_yaw", "hip_pitch", "knee_pitch")
BASE_YAW = {"FL": math.pi / 4, "FR": -math.pi / 4,
            "ML": math.pi / 2, "MR": -math.pi / 2,
            "RL": 3 * math.pi / 4, "RR": -3 * math.pi / 4}


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


def rotate_rpy(point,rpy):
    x,y,z=point
    r,p,w=rpy
    y,z=math.cos(r)*y-math.sin(r)*z,math.sin(r)*y+math.cos(r)*z
    x,z=math.cos(p)*x+math.sin(p)*z,-math.sin(p)*x+math.cos(p)*z
    x,y=rotate(x,y,w)
    return [x,y,z]


def hip(leg, cfg):
    if leg[0] == "M":
        return (0.,cfg["middle_hip_y"] if leg[1]=="L" else -cfg["middle_hip_y"])
    return (cfg["hip_x"] if leg[0] == "F" else -cfg["hip_x"],
            cfg["hip_y"] if leg[1] == "L" else -cfg["hip_y"])


def neutral(leg, cfg):
    hx, hy = hip(leg, cfg)
    x, y = rotate(cfg["stance_radius"], 0, BASE_YAW[leg])
    return [hx + x, hy + y, -cfg["stance_height"]]


def forward(q, lengths):
    yaw, pitch, knee = q
    coxa, femur, tibia = lengths
    r = coxa + femur * math.cos(pitch) + tibia * math.cos(pitch + knee)
    return [r * math.cos(yaw), r * math.sin(yaw),
            -femur * math.sin(pitch) - tibia * math.sin(pitch + knee)]


def inverse(point, cfg):
    if len(point) != 3 or not all(math.isfinite(v) for v in point):
        raise ValueError("Non-finite or malformed foot target")
    x, y, z = point
    coxa, femur, tibia = cfg["lengths"]
    radius = math.hypot(x, y)
    if radius < coxa + 1e-6:
        raise ValueError("Target inside hip exclusion radius")
    r = radius - coxa
    cosine = (r * r + z * z - femur * femur - tibia * tibia) / (2 * femur * tibia)
    if not -1 - 1e-9 <= cosine <= 1 + 1e-9:
        raise ValueError("Foot target is unreachable")
    knee = math.acos(max(-1, min(1, cosine)))
    pitch = math.atan2(-z, r) - math.atan2(tibia * math.sin(knee), femur + tibia * math.cos(knee))
    q = [math.atan2(y, x), pitch, knee]
    for angle, (low, high) in zip(q, cfg["joint_limits_deg"]):
        if not math.radians(low) - 1e-8 <= angle <= math.radians(high) + 1e-8:
            raise ValueError("Foot target exceeds joint limits")
    return q


def body_to_leg(point, leg, cfg):
    hx, hy = hip(leg, cfg)
    x, y = rotate(point[0] - hx, point[1] - hy, -BASE_YAW[leg])
    return [x, y, point[2]]


def smooth(t):
    t = max(0., min(1., t))
    return t * t * (3 - 2 * t)


def interpolate(a, b, t):
    return [x + (y - x) * t for x, y in zip(a, b)]


def support_point(points, desired, margin):
    """Project a desired COM into the inset support triangle (CCW halfplanes)."""
    cx = sum(p[0] for p in points) / len(points)
    cy = sum(p[1] for p in points) / len(points)
    polygon = sorted(points, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))
    x, y = desired
    for _ in range(100):
        changed = False
        for a, b in zip(polygon, polygon[1:] + polygon[:1]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            if length < 1e-9:
                raise ValueError("Degenerate support polygon")
            nx, ny = -dy / length, dx / length
            distance = (x - a[0]) * nx + (y - a[1]) * ny
            if distance < margin - 1e-9:
                x += nx * (margin - distance)
                y += ny * (margin - distance)
                changed = True
        if not changed:
            return [x, y]
    raise ValueError("Inset support polygon is infeasible")
