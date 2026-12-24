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
export type TrackResult = {
  algorithm: string;
  status: string;
  initialized: boolean;
  updated: boolean;
  reinitialized?: boolean;
  x_m: number | null;
  y_m: number | null;
  vx_m_s: number | null;
  vy_m_s: number | null;
  speed_m_s: number | null;
  position_std_m?: number | null;
  velocity_std_m_s?: number | null;
  missed_frames?: number;
  used_measurements?: number;
  used_radars?: string[];
  predicted_x_m?: number | null;
  predicted_y_m?: number | null;
  track_id?: number | null;
  tracks?: TrackResult[];
  details?: {
    engine?: string;
    fallback_reason?: string | null;
    speed_measurements_used?: number;
    [key: string]: unknown;
  };
};
export type TargetSelection = {
  mode: "auto" | "manual" | string;
  anchor_x_m?: number | null;
  anchor_y_m?: number | null;
  selected_track_id?: number | null;
  selected_motion_amplitude_m?: number | null;
  motion_window_s?: number;
  switch_margin_m?: number;
  grace_frames?: number;
  supported?: boolean;
};
export type TrackLive = {
  type?: string;
  revision: number;
  state: string;
  algorithm: string;
  target_mode?: string;
  target_selection?: TargetSelection;
  available_algorithms?: string[];
  lookahead_s?: number;
  effective_engine?: string | null;
  steps?: number;
  observations?: number;
  fallback_steps?: number;
  last_error?: string | null;
  latest: TrackResult | null;
};
export type GimbalState = Device & {
  direction?: number;
  travel_deg?: number | null;
  target_bearing_deg?: number | null;
};
export type GimbalFollowState = {
  state: string;
  enabled: boolean;
  runnable?: boolean;
  reason?: string | null;
  commands?: number;
  last_bearing_deg?: number | null;
  last_raw_bearing_deg?: number | null;
  last_action_age_s?: number | null;
  smoothing_alpha?: number;
  deadband_deg?: number;
};
export type Status = {
  geometry?: Geometry;
  radars: Partial<Record<ID, Device>>;
  camera: Device;
  gimbal: GimbalState;
  tracking?: TrackLive;
  gimbal_follow?: GimbalFollowState;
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
export type CalibrationParams = Record<
  "tx_m" | "ty_m" | "yaw_deg" | "range_scale" | "range_bias_m" |
  "sigma_range_m" | "sigma_angle_deg",
  number
>;
export type Model = {
  enabled: true;
  radars: Record<ID, Pose>;
  center_distance_m: number;
  range_m: number;
  half_angle_deg: number;
  calibration?: {
    enabled: boolean;
    version?: string | null;
    date?: string | null;
    radars?: Partial<Record<ID, CalibrationParams>>;
    residual_rms_m?: number | null;
    holdout_ab_median_m?: number | null;
  };
};
export type Geometry = Model | { enabled: false };
export type CalibrationPoint = {
  point_id: string;
  x_m: number;
  y_m: number;
  start_ns?: string;
  end_ns?: string;
  state?: "pending" | "collecting" | "done" | "skipped";
};
export type CalibrationReport = {
  session_id?: string;
  report_id?: string;
  points?: number;
  residual_rms_m?: number | null;
  holdout_points?: number;
  holdout_ab_points?: number;
  holdout_error_median_m?: number | null;
  holdout_error_p90_m?: number | null;
  holdout_ab_median_m?: number | null;
  holdout_ab_p90_m?: number | null;
  warnings?: string[];
  radars: Record<
    ID,
    {
      params: Record<string, number>;
      sigma_range_m: number;
      sigma_angle_deg: number;
      points_used: number;
      samples_min?: number;
      samples_median?: number;
      residual_rms_m: number;
      residual_max_m: number;
      condition_number?: number | null;
      warnings?: string[];
    }
  >;
  acceptance?: {
    accepted: boolean;
    median_limit_m: number;
    p90_limit_m: number;
    note: string;
    truth_median_limit_m?: number;
    truth_p90_limit_m?: number;
    holdout_ab_points?: number;
    checks?: Record<string, boolean>;
    failed?: string[];
  };
};
