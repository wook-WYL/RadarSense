import { parse } from "lossless-json";
import type { Status, Frame, Photo, Session, Experiment, TrackLive } from "./types";
import { offset } from "./playback";
export const decode = <T>(text: string) =>
  parse(text, undefined, {
    parseNumber: (v) => (/^-?\d{16,}$/.test(v) ? BigInt(v) : Number(v)),
  }) as T;
const errors: Record<number, string> = {
  404: "未找到记录",
  409: "记录状态已变化，请重试",
  422: "请求参数错误",
  503: "摄像头不可用",
  507: "存储空间不足",
};
async function request<T>(
  path: string,
  signal?: AbortSignal,
  method = "GET",
  payload?: unknown,
  timeoutMs = 15000,
) {
  const timeout = AbortSignal.timeout(timeoutMs);
  const r = await fetch("/api/" + path, {
    method,
    cache: "no-store",
    headers:
      payload === undefined ? undefined : { "Content-Type": "application/json" },
    body: payload === undefined ? undefined : JSON.stringify(payload),
    signal: signal ? AbortSignal.any([signal, timeout]) : timeout,
  });
  const body = await r.text();
  if (!r.ok) {
    let detail = "";
    try {
      detail = JSON.parse(body).detail;
    } catch {}
    throw Error(
      typeof detail === "string" && /[\u4e00-\u9fff]/.test(detail)
        ? detail
        : errors[r.status] || "请求失败 " + r.status,
    );
  }
  return decode<T>(body);
}
export const status = () => request<Status>("status");
export const session = (id: string, s?: AbortSignal) =>
  request<Session>("sessions/" + id, s);
export const sessions = (s: AbortSignal) => request<Session[]>("sessions", s);
export const record = (active: boolean) =>
  request<Session>(
    "recording/" + (active ? "stop" : "start"),
    undefined,
    "POST",
  );
export const capture = () =>
  request<Photo>("camera/capture", undefined, "POST");
export const setFollow = (enabled: boolean) =>
  request<Record<string, unknown>>("gimbal/follow", undefined, "POST", { enabled });
export const aimGimbal = (bearing_deg: number, hold_ms = 5000) =>
  request<Record<string, unknown>>("gimbal/aim", undefined, "POST", {
    bearing_deg,
    hold_ms,
  });
export const stopGimbal = () =>
  request<Record<string, unknown>>("gimbal/stop", undefined, "POST");
export const setTrackingMode = (mode: "single" | "multi") =>
  request<Record<string, unknown>>("tracking/mode", undefined, "POST", { mode });
export const setTrackingAlgorithm = (algorithm: "B" | "D") =>
  request<Record<string, unknown>>("tracking/algorithm", undefined, "POST", {
    algorithm,
  });
export const selectTarget = (x_m: number, y_m: number) =>
  request<Record<string, unknown>>("tracking/select", undefined, "POST", { x_m, y_m });
export const clearTargetSelection = () =>
  request<Record<string, unknown>>("tracking/clear_selection", undefined, "POST");
export const stream = "/api/camera/stream";
export const image = (p: Photo) => "/api/captures/" + p.capture_id;
export const csv = (id: string) => "/api/sessions/" + id + "/export";
export async function experiment(
  id: string,
  signal: AbortSignal,
): Promise<Experiment> {
  const [meta, all] = await Promise.all([
    session(id, signal),
    request<Photo[]>("captures", signal),
  ]);
  const frames: Frame[] = [];
  let limited = false;
  for (let page = 1; ; page++) {
    const part = await request<{ items: Frame[]; has_more: boolean }>(
      "sessions/" + id + "/frames?page=" + page + "&page_size=500",
      signal,
    );
    frames.push(...part.items);
    if (!part.has_more) break;
    if (frames.length >= 30000) {
      limited = true;
      break;
    }
  }
  const end = limited
    ? frames.at(-1)!.timestamp_ns
    : (meta.end_ns ?? frames.at(-1)?.timestamp_ns ?? meta.start_ns);
  const photos = all
    .filter((p) => p.session_id === id && (!limited || p.timestamp <= end))
    .sort((a, b) => offset(a.timestamp, b.timestamp));
  return {
    meta,
    frames,
    photos,
    duration: Math.max(0, offset(end, meta.start_ns)),
    limited,
  };
}
export function listen(
  frame: (f: Frame) => void,
  online: (v: boolean) => void,
) {
  let stopped = false,
    ws: WebSocket,
    timer = 0,
    delay = 500;
  function connect() {
    ws = new WebSocket(
      (location.protocol === "https:" ? "wss://" : "ws://") +
        location.host +
        "/ws/radar",
    );
    ws.onopen = () => {
      if (!stopped) online(true);
    };
    ws.onmessage = (e) => {
      if (!stopped) {
        delay = 500;
        frame(decode<Frame>(e.data));
      }
    };
    ws.onclose = () => {
      if (!stopped) {
        online(false);
        timer = window.setTimeout(connect, delay);
        delay = Math.min(8000, delay * 2);
      }
    };
  }
  connect();
  return () => {
    stopped = true;
    clearTimeout(timer);
    ws.close();
  };
}
export function listenTracking(
  snapshot: (t: TrackLive) => void,
  online: (v: boolean) => void,
) {
  let stopped = false,
    ws: WebSocket,
    timer = 0,
    delay = 500;
  function connect() {
    ws = new WebSocket(
      (location.protocol === "https:" ? "wss://" : "ws://") +
        location.host +
        "/ws/tracking",
    );
    ws.onopen = () => {
      if (!stopped) online(true);
    };
    ws.onmessage = (e) => {
      if (!stopped) {
        delay = 500;
        snapshot(decode<TrackLive>(e.data));
      }
    };
    ws.onclose = () => {
      if (!stopped) {
        online(false);
        timer = window.setTimeout(connect, delay);
        delay = Math.min(8000, delay * 2);
      }
    };
  }
  connect();
  return () => {
    stopped = true;
    clearTimeout(timer);
    ws.close();
  };
}
import type { CalibrationPoint, CalibrationReport } from "./types";
export const calibrationNow = () =>
  request<{ timestamp_ns: bigint }>("calibration/now");
export const saveCalibrationPoints = (
  session_id: string,
  points: CalibrationPoint[],
) =>
  request<{ points: CalibrationPoint[] }>(
    "calibration/points",
    undefined,
    "POST",
    { session_id, points },
  );
export const loadCalibrationPoints = (session_id: string) =>
  request<{ points: CalibrationPoint[] }>("calibration/points/" + session_id);
export const runCalibration = (
  session_id: string,
  points: CalibrationPoint[],
  min_samples = 20,
) =>
  request<CalibrationReport>("calibration/run", undefined, "POST", {
    session_id,
    points,
    min_samples,
  }, 130000);
export const applyCalibration = (report: CalibrationReport, force = false) =>
  request<{ backup: string; version: string; restart_required: boolean }>(
    "calibration/apply",
    undefined,
    "POST",
    { report, force },
  );
