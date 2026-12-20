"""Horizontal LD2450 mounting geometry. Metres, clockwise yaw from +Y.

The optional ``origin_mode: front_center`` follows the MATLAB v4.2 reference
model: configuration positions describe the package centre and the detection
origin is ``centre + R * [0, package_length / 2]``. The legacy/default
``origin_mode: center`` keeps the previous behaviour for older configurations.
"""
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
    origin_mode = g.get("origin_mode", "center")
    if origin_mode not in ("center", "front_center"):
        raise ValueError("geometry.origin_mode 仅支持 center 或 front_center")
    reference = g.get("reference")
    if reference is not None and (not isinstance(reference, str) or not reference.strip() or len(reference) > 80):
        raise ValueError("geometry.reference 必须是不超过 80 字符的非空字符串")
    widths = {}
    for name in ("a", "b"):
        key = f"radar_{name}_width_m"
        if key in g:
            widths[name] = number(key, 0.001, 1)

    poses = {}
    for name, length, side in (("a", a, -1), ("b", b, 1)):
        yaw = number(f"yaw_{name}_deg", -180, 180)
        cx = side*distance/2 + number(f"offset_{name}_x_m", -1, 1)
        cy = number(f"offset_{name}_y_m", -1, 1)
        ox, oy = cx, cy
        if origin_mode == "front_center":
            # R = [[cos, sin], [-sin, cos]]; local +Y is the radar forward.
            theta = radians(yaw)
            ox += length/2 * sin(theta)
            oy += length/2 * cos(theta)
        pose = {"x_m": ox, "y_m": oy, "yaw_deg": yaw}
        if origin_mode == "front_center":
            pose.update(center_x_m=cx, center_y_m=cy, package_length_m=length)
        poses[name.upper()] = pose
    model = dict(enabled=True, layout="horizontal", gap_m=gap,
                 radar_a_length_m=a, radar_b_length_m=b,
                 center_distance_m=distance, source="measured" if measured else "computed",
                 origin_mode=origin_mode, radars=poses, range_m=6, half_angle_deg=60)
    if reference is not None:
        model["reference"] = reference
    for name, width in widths.items():
        model[f"radar_{name}_width_m"] = width
    return model


def project(target, pose):
    x, y = target["x_m"], target["y_m"]
    theta = radians(pose["yaw_deg"])
    c, s = cos(theta), sin(theta)
    gx = x*c + y*s + pose["x_m"]
    gy = -x*s + y*c + pose["y_m"]
    distance = hypot(gx, gy)
    return dict(global_x_m=gx, global_y_m=gy, global_distance_m=distance,
                global_angle_deg=degrees(atan2(gx, gy)) if distance > 1e-12 else None)
