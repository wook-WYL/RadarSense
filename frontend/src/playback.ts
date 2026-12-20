import {
  ids,
  type Frame,
  type Target,
  type Sample,
  type Experiment,
} from "./types";
export const offset = (a: bigint, b: bigint) => Number(a - b) / 1e6;
export const date = (ns: bigint) => new Date(Number(ns / 1000000n));
export const time = (ns: bigint) => date(ns).toTimeString().slice(0, 8);
export const day = (ns: bigint) => date(ns).toLocaleDateString("sv-SE");
export function duration(ms: number) {
  const s = Math.floor(ms / 1000);
  return [Math.floor(s / 60), s % 60]
    .map((n) => String(n).padStart(2, "0"))
    .join(":");
}
export function upper(frames: Frame[], stamp: bigint) {
  let l = 0,
    r = frames.length;
  while (l < r) {
    const m = (l + r) >> 1;
    if (frames[m].timestamp_ns <= stamp) l = m + 1;
    else r = m;
  }
  return l;
}
export const stampAt = (exp: Experiment, ms: number) =>
  exp.meta.start_ns + BigInt(Math.round(ms * 1e6));
export function windowAt(exp: Experiment, ms: number) {
  const t = stampAt(exp, ms);
  return exp.frames.slice(
    upper(exp.frames, t - 2500000000n),
    upper(exp.frames, t),
  );
}
export function continuous(a: Target, b: Target, elapsed: number) {
  return (
    elapsed >= 0 &&
    elapsed < 500 &&
    Math.hypot(a.x_m - b.x_m, a.y_m - b.y_m) < 0.8 + elapsed * 0.003
  );
}
export function samples(frames: Frame[], at?: bigint) {
  const result: Sample[] = [];
  for (const id of ids) {
    const local = frames.filter((f) => f.radar_id === id);
    const latest = local.at(-1);
    if (!latest || (at && offset(at, latest.timestamp_ns) > 800)) continue;
    for (const target of latest.targets) {
      if (!target.valid) continue;
      const path = [target];
      for (let i = local.length - 2; i >= 0; i--) {
        const f = local[i],
          p = f.targets.find((t) => t.valid && t.slot === target.slot);
        if (
          !p ||
          offset(at ?? latest.timestamp_ns, f.timestamp_ns) > 2500 ||
          !continuous(
            p,
            path[0],
            offset(local[i + 1].timestamp_ns, f.timestamp_ns),
          )
        )
          break;
        path.unshift(p);
      }
      result.push({ id, key: id + target.slot, target, path });
    }
  }
  return result;
}
export const inRange = (p: Target) =>
  p.distance_m <= 6 && Math.abs(p.angle_deg) <= 60;
export const signed = (n: number, digits: number) =>
  (n > 0 ? "+" : "") + n.toFixed(digits);

export function describe(id: string, t: Target) {
  const local =
    "局部 X " +
    t.x_m.toFixed(3) +
    " m · Y " +
    t.y_m.toFixed(3) +
    " m · 距离 " +
    t.distance_m.toFixed(3) +
    " m · 角度 " +
    signed(t.angle_deg, 1) +
    "°";
  const global =
    t.global_x_m == null
      ? ""
      : "\n全局 X " +
        t.global_x_m.toFixed(3) +
        " m · Y " +
        t.global_y_m?.toFixed(3) +
        " m · 距离 " +
        t.global_distance_m?.toFixed(3) +
        " m · 角度 " +
        (t.global_angle_deg == null
          ? "—"
          : signed(t.global_angle_deg, 1) + "°");
  return (
    "雷达 " +
    id +
    " · 槽位 " +
    t.slot +
    "\n" +
    local +
    global +
    "\n原始径向速度 " +
    signed(t.speed_m_s, 2) +
    " m/s"
  );
}
