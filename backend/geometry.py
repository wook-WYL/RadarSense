"""Horizontal LD2450 mounting geometry. Metres, clockwise yaw from +Y."""
from math import atan2, cos, degrees, hypot, isfinite, radians, sin


def geometry(config):
    g = config.get("geometry", {"enabled": False})
    if not isinstance(g, dict) or type(g.get("enabled")) is not bool:
        raise ValueError("geometry.enabled 必须为 true 或 false")
    if not g["enabled"]:
        return {"enabled": False}
    if g.get("layout") != "horizontal":
        raise ValueError("geometry.layout 仅支持 horizontal")

    def number(key, low, high):
        v = g.get(key)
        if type(v) not in (float, int) or not low <= v <= high or not isfinite(v):
            unit = "度" if key.endswith("_deg") else "米"
            raise ValueError(f"geometry.{key} 必须是 {low} 至 {high} {unit}的有限数值")
        return float(v)

    a = number("radar_a_length_m", 0.001, 1)
    b = number("radar_b_length_m", 0.001, 1)
    gap = number("gap_m", 0, 12)
    measured = g.get("center_distance_m") is not None
    distance = (number("center_distance_m", 0.001, 13) if measured
                else (a+b)/2 + gap)
    poses = {}
    for name, side in (("a", -1), ("b", 1)):
        poses[name.upper()] = {
            "x_m": side*distance/2 + number(f"offset_{name}_x_m", -1, 1),
            "y_m": number(f"offset_{name}_y_m", -1, 1),
            "yaw_deg": number(f"yaw_{name}_deg", -180, 180),
        }
    return dict(enabled=True, layout="horizontal", gap_m=gap,
                radar_a_length_m=a, radar_b_length_m=b,
                center_distance_m=distance, source="measured" if measured else "computed",
                radars=poses, range_m=6, half_angle_deg=60)


def project(target, pose):
    x, y = target["x_m"], target["y_m"]
    theta = radians(pose["yaw_deg"])
    c, s = cos(theta), sin(theta)
    gx = x*c + y*s + pose["x_m"]
    gy = -x*s + y*c + pose["y_m"]
    distance = hypot(gx, gy)
    return dict(global_x_m=gx, global_y_m=gy, global_distance_m=distance,
                global_angle_deg=degrees(atan2(gx, gy)) if distance > 1e-12 else None)
