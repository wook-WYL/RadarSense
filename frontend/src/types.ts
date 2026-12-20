export const ids = ["A", "B"] as const;
export type ID = (typeof ids)[number];
export type Target = {
  global_x_m?: number;
  global_y_m?: number;
  global_distance_m?: number;
  global_angle_deg?: number | null;
  slot: number;
  valid: boolean;
  x_m: number;
  y_m: number;
  distance_m: number;
  angle_deg: number;
  speed_m_s: number;
};
export type Frame = {
  radar_id: ID;
  frame_id: number;
  timestamp_ns: bigint;
  relative_time_ms: number;
  targets: Target[];
};
export type Device = {
  state: "connected" | "disconnected" | "disabled" | "error";
  fps: number;
  age_s: number | null;
  timestamp_ns: bigint | null;
};
export type Status = {
  geometry?: Geometry;
  radars: Partial<Record<ID, Device>>;
  camera: Device;
  gimbal: Device;
  recording: {
    recording: boolean;
    session_id: string | null;
    error: string | null;
  };
};
export type Session = {
  geometry?: Geometry;
  session_id: string;
  start_ns: bigint;
  end_ns?: bigint;
  frames: number;
  state: "finished" | "recording" | "interrupted" | "error";
};
export type Photo = {
  session_id: string | null;
  capture_id: string;
  timestamp: bigint;
  trigger_type: string;
  resolution: number[];
};
export type Experiment = {
  meta: Session;
  frames: Frame[];
  photos: Photo[];
  duration: number;
  limited: boolean;
};
export type Sample = { id: ID; target: Target; key: string; path: Target[] };
export type Selection = {
  list: Session[];
  sid: string;
  select: (v: string) => void;
};
export type Player = {
  ms: number;
  seek: (n: number) => void;
  playing: boolean;
  play: (b: boolean) => void;
  rate: number;
  speed: (n: number) => void;
  loop: boolean;
  repeat: (b: boolean) => void;
};
export type Pose = { x_m: number; y_m: number; yaw_deg: number };
export type Model = {
  enabled: true;
  radars: Record<ID, Pose>;
  center_distance_m: number;
  range_m: number;
  half_angle_deg: number;
};
export type Geometry = Model | { enabled: false };
