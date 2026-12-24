import { useEffect, useRef, useState } from "react";
import * as api from "./api";
import type { CalibrationPoint, CalibrationReport, Status } from "./types";

// Guided extrinsic-calibration wizard.  State (including the computed report
// and whether the recording was started for this session) is kept in
// localStorage; point windows are also persisted next to the recording.
// Collection deadlines are derived from backend timestamps, so refreshing the
// page during a point resumes the countdown instead of losing the point.

const STEPS = ["前置检查", "真值点规划", "逐点采集", "计算拟合", "结果与应用"];
const STORE_KEY = "radarsense-calibration-wizard";
const LIMITS = {
  truthMedian: 0.1,
  truthP90: 0.2,
  abMedian: 0.15,
  abP90: 0.25,
  minHoldoutAb: 2,
};

function defaultPoints(): CalibrationPoint[] {
  const rows: [number, number[]][] = [
    [1, [-0.5, 0.5]],
    [2, [-1.5, -0.5, 0.5, 1.5]],
    [3, [-1.5, -0.5, 0.5, 1.5]],
    [4, [-1.5, -0.5, 0.5, 1.5]],
  ];
  const points: CalibrationPoint[] = [];
  for (const [y, xs] of rows)
    for (const x of xs)
      points.push({ point_id: `P${points.length + 1}`, x_m: x, y_m: y, state: "pending" });
  return points;
}

type Applied = { version: string; backup: string };
type WizardState = {
  step: number;
  checks: Record<string, boolean>;
  points: CalibrationPoint[];
  sessionId: string;
  durationS: number;
  current: number;
  recording: boolean;
  report?: CalibrationReport;
  applied?: Applied | null;
};

function fresh(): WizardState {
  return {
    step: 0, checks: {}, points: defaultPoints(), sessionId: "",
    durationS: 30, current: 0, recording: false, report: undefined, applied: null,
  };
}
function loadState(): WizardState {
  try {
    const raw = localStorage.getItem(STORE_KEY);
    if (raw) return { ...fresh(), ...JSON.parse(raw) };
  } catch {}
  return fresh();
}

/** Client-side review mirrors the stricter truth-error + A/B checks. */
function reviewReport(report?: CalibrationReport) {
  if (!report) return { accepted: false, checks: {} as Record<string, boolean> };
  const n = (x?: number | null): x is number => typeof x === "number" && Number.isFinite(x);
  const checks = {
    enoughHoldoutPairs: (report.holdout_ab_points ?? 0) >= LIMITS.minHoldoutAb,
    truthMedian: n(report.holdout_error_median_m) && report.holdout_error_median_m < LIMITS.truthMedian,
    truthP90: n(report.holdout_error_p90_m) && report.holdout_error_p90_m < LIMITS.truthP90,
    abMedian: n(report.holdout_ab_median_m) && report.holdout_ab_median_m < LIMITS.abMedian,
    abP90: n(report.holdout_ab_p90_m) && report.holdout_ab_p90_m < LIMITS.abP90,
  };
  return { accepted: Object.values(checks).every(Boolean), checks };
}

const cm = (x?: number | null) => (x == null ? "—" : (x * 100).toFixed(1) + " cm");

export default function Calibration() {
  const [state, setState] = useState<WizardState>(loadState);
  const stateRef = useRef(state);
  useEffect(() => { stateRef.current = state; }, [state]);
  const [status, setStatus] = useState<Status>();
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState("");
  const [collecting, setCollecting] = useState<number | null>(() =>
    state.points.findIndex((p) => p.state === "collecting") >= 0
      ? state.points.findIndex((p) => p.state === "collecting") : null);
  const [elapsed, setElapsed] = useState(0);
  const timer = useRef(0);
  const collectListRef = useRef<HTMLOListElement>(null);

  useEffect(() => {
    localStorage.setItem(STORE_KEY, JSON.stringify(state));
  }, [state]);
  useEffect(() => {
    const load = () => api.status().then(setStatus).catch(() => setStatus(undefined));
    load();
    const t = window.setInterval(load, 2000);
    return () => clearInterval(t);
  }, []);
  // Keep the active/current collection row visible inside the independently
  // scrolling list (wheel/touch scrolling still works normally).
  useEffect(() => {
    const el = collectListRef.current?.querySelector('li[aria-current="true"]');
    if (el) el.scrollIntoView({ block: "nearest", behavior: "smooth" });
  }, [state.current, collecting, state.step]);

  // Restore point windows from the recording folder after local storage loss.
  useEffect(() => {
    const sid = stateRef.current.sessionId;
    if (!sid) return;
    api.loadCalibrationPoints(sid).then((saved) => {
      if (saved.points?.length)
        setState((s) =>
          s.points.some((p) => p.start_ns) ? s : {
            ...s,
            points: saved.points.map((p) => ({
              ...p, state: p.end_ns ? "done" : "pending",
            })),
          });
    }).catch(() => {});
  }, []);

  const patch = (part: Partial<WizardState>) =>
    setState((s) => ({ ...s, ...part }));
  const setPoints = (points: CalibrationPoint[]) => patch({ points, report: undefined, applied: null });

  async function act(fn: () => Promise<string>) {
    setBusy(true);
    try {
      setMessage(await fn());
    } catch (e) {
      setMessage("操作失败：" + (e as Error).message);
    } finally {
      setBusy(false);
    }
  }

  async function persist(points: CalibrationPoint[], sessionId = stateRef.current.sessionId) {
    if (!sessionId) return;
    try {
      await api.saveCalibrationPoints(sessionId, points);
    } catch (e) {
      setMessage("点位窗口保存失败：" + (e as Error).message);
    }
  }

  const direction = status?.gimbal.direction;
  const followOn = !!status?.gimbal_follow?.enabled;
  const radarsOk = status?.radars.A?.state === "connected" && status?.radars.B?.state === "connected";
  const checks: [string, string][] = [
    ["power", "供电无欠压：树莓派执行 vcgencmd get_throttled 为 0x0；舵机独立供电、共地"],
    ["ab", "A=左、B=右已站位验证（左前方站人时 A 有目标，右前方时 B 有目标）"],
    ["direction", `云台 direction 已按实际转向确认（当前配置值：${direction ?? "未知"}；以现场左右测试为准）`],
    ["gimbal", "云台已转到不挡雷达扇区的位置并保持静止，自动跟随已关闭"],
    ["fixed", "雷达与云台机械位置已固定；标定后任何挪动都会使标定失效"],
  ];
  const allChecked = checks.every(([key]) => state.checks[key]);
  const doneCount = state.points.filter((p) => p.state === "done").length;
  const pendingCount = state.points.filter((p) => p.state === "pending").length;
  const validCoords = state.points.every((p) =>
    Number.isFinite(p.x_m) && Number.isFinite(p.y_m) &&
    p.x_m >= -6 && p.x_m <= 6 && p.y_m >= -1 && p.y_m <= 8);
  const uniqueIds = new Set(state.points.map((p) => p.point_id)).size === state.points.length;
  const pointsValid = state.points.length >= 8 && state.points.length <= 64 && validCoords && uniqueIds;
  const planLocked = !!state.sessionId;
  const recordingNow = state.recording;
  const externalRecording = !!status?.recording.recording && status.recording.session_id !== state.sessionId;
  const canRun = pointsValid && allChecked && !!state.sessionId && !recordingNow && !state.recording && collecting === null && doneCount >= 8;
  const reportReview = reviewReport(state.report);
  const canVisit = [
    true,
    allChecked,
    allChecked && pointsValid,
    allChecked && pointsValid && canRun,
    !!state.report,
  ];
  const activeCal = status?.geometry?.enabled ? status.geometry.calibration : undefined;

  async function startPoint(index: number) {
    if (!stateRef.current.sessionId) throw Error("请先开始录制");
    if (!stateRef.current.recording) throw Error("录制已停止，请重新开始一个新会话采集");
    const now = await api.calibrationNow();
    const base = stateRef.current;
    const points = base.points.map((p, i) =>
      i === index ? { ...p, start_ns: String(now.timestamp_ns), end_ns: undefined, state: "collecting" as const } : p);
    const next = { ...base, points, current: index };
    stateRef.current = next;
    setState(next);
    setCollecting(index);
    setElapsed(0);
    void persist(points);
    return `正在采集 ${points[index].point_id}，请站定小幅晃动`;
  }

  async function finishPoint(index: number, endOverride?: string) {
    clearInterval(timer.current);
    const end_ns = endOverride ?? String((await api.calibrationNow()).timestamp_ns);
    const base = stateRef.current;
    if (!base.points[index] || base.points[index].state !== "collecting") return "";
    const points = base.points.map((p, i) => i === index
      ? { ...p, end_ns, state: "done" as const } : p);
    const next = points.findIndex((p, i) => i !== index && p.state === "pending");
    const nextState = { ...base, points, current: next >= 0 ? next : base.current };
    stateRef.current = nextState;
    setState(nextState);
    setCollecting(null);
    setElapsed(0);
    void persist(points);
    return next >= 0
      ? `${points[index].point_id} 完成，请移动到 ${points[next].point_id}`
      : "全部点位已采集，请停止录制后进入计算";
  }

  function cancelPoint(index: number) {
    clearInterval(timer.current);
    const base = stateRef.current;
    const points = base.points.map((p, i) => i === index
      ? { ...p, start_ns: undefined, end_ns: undefined, state: "pending" as const } : p);
    const nextState = { ...base, points };
    stateRef.current = nextState;
    setState(nextState);
    setCollecting(null);
    setElapsed(0);
    void persist(points);
    setMessage(`${base.points[index].point_id} 本次采集已取消，可重新开始`);
  }

  async function resetWizard() {
    if (busy) return;
    if (!window.confirm("放弃当前会话与已采点位，重新开始？若正在录制会先停止录制。")) return;
    setBusy(true);
    clearInterval(timer.current);
    try {
      if (stateRef.current.recording || status?.recording.recording) await api.record(true);
    } catch {}
    finally {
      localStorage.removeItem(STORE_KEY);
      const f = fresh();
      stateRef.current = f;
      setState(f);
      setCollecting(null);
      setElapsed(0);
      setBusy(false);
      setMessage("已重置标定向导");
    }
  }

  // Deadline/timer is owned by this effect.  It derives elapsed time from the
  // server timestamp + duration, so page refresh resumes correctly.
  useEffect(() => {
    clearInterval(timer.current);
    if (collecting === null) return;
    const base = stateRef.current;
    const p = base.points[collecting];
    if (!p || p.state !== "collecting" || !p.start_ns) { setCollecting(null); return; }
    let cancelled = false;
    (async () => {
      try {
        const now = await api.calibrationNow();
        if (cancelled) return;
        const deadline = Number(p.start_ns) + base.durationS * 1e9;
        const remaining = Math.max(0, (deadline - Number(now.timestamp_ns)) / 1e9);
        const initial = Math.max(0, base.durationS - remaining);
        setElapsed(initial);
        if (remaining <= 0) {
          const msg = await finishPoint(collecting, String(deadline));
          if (!cancelled && msg) setMessage(msg);
          return;
        }
        const startedLocal = Date.now();
        timer.current = window.setInterval(() => {
          const e = initial + (Date.now() - startedLocal) / 1000;
          setElapsed(e);
          if (e >= base.durationS) {
            clearInterval(timer.current);
            void finishPoint(collecting, String(deadline)).then((m) => { if (m) setMessage(m); })
              .catch((err) => setMessage("结束采集失败：" + (err as Error).message));
          }
        }, 200);
      } catch (e) {
        setMessage("恢复采集计时失败：" + (e as Error).message);
      }
    })();
    return () => { cancelled = true; clearInterval(timer.current); };
    // collecting is the trigger; plan/duration are locked while collecting.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [collecting]);

  return (
    <main className="calibration">
      <section className="cal-hero">
        <div>
          <p className="cal-eyebrow">GEOMETRY CALIBRATION</p>
          <h1>几何标定向导</h1>
          <p>用真值点拟合两路雷达的位姿与距离模型。先完成检查，再规划点位、逐点采集、计算复核，最后写入配置并重启生效。</p>
        </div>
        <div className={`cal-current-box ${activeCal?.enabled ? "active" : ""}`}>
          <span>当前几何</span>
          <strong>{activeCal?.enabled ? `已启用标定 ${activeCal.version ?? ""}` : "名义几何（未启用标定）"}</strong>
          <small>{activeCal?.enabled && activeCal.date ? `日期 ${activeCal.date} · 残差 ${cm(activeCal.residual_rms_m)}` : "标定不影响当前运行，写入后重启才生效"}</small>
        </div>
      </section>

      <ol className="cal-steps" aria-label="标定步骤">
        {STEPS.map((label, i) => (
          <li key={label}>
            <button
              className="cal-step"
              disabled={busy || i === state.step || !canVisit[i] || (collecting !== null && i !== 2)}
              aria-current={state.step === i ? "step" : undefined}
              title={!canVisit[i] ? "请先完成前面的步骤" : undefined}
              onClick={() => patch({ step: i })}
            >
              <b>{i + 1}</b>
              <span>{label}</span>
            </button>
          </li>
        ))}
      </ol>

      {message && <aside className="cal-message" role="status">{message}</aside>}
      {state.step === 0 && (
        <section className="cal-card">
          <div className="cal-card-head"><h2>前置检查</h2><span className="cal-chip">准备阶段</span></div>
          <p className="cal-lead">标定数据质量取决于现场条件。逐项确认后才能继续；供电欠压（P0）未解决时不要采集。两路雷达当前状态：A {status?.radars.A?.state ?? "未知"} / B {status?.radars.B?.state ?? "未知"}{radarsOk ? "（已连接）" : "（未全部连接，请先排查）"}。</p>
          <div className="cal-checklist">
            {checks.map(([key, label]) => (
              <label key={key} className={`cal-check ${state.checks[key] ? "checked" : ""}`}>
                <input type="checkbox" checked={!!state.checks[key]}
                  onChange={(e) => patch({ checks: { ...state.checks, [key]: e.target.checked } })} />
                <span>{label}</span>
              </label>
            ))}
          </div>
          <div className="cal-actions">
            <button className="secondary" disabled={busy || !followOn} onClick={() => act(async () => {
              await api.setFollow(false);
              setStatus(await api.status());
              return "自动跟随已关闭";
            })}>
              一键关闭自动跟随{followOn ? "" : "（当前已关）"}
            </button>
            <span className="cal-spacer" />
            <button className="primary" disabled={!allChecked} onClick={() => patch({ step: 1 })}>下一步：真值点规划 →</button>
          </div>
          {!allChecked && <p className="cal-hint">还有 {checks.filter(([key]) => !state.checks[key]).length} 项未确认。</p>}
        </section>
      )}

      {state.step === 1 && (
        <section className="cal-card">
          <div className="cal-card-head"><h2>真值点规划</h2><span className="cal-chip">建议 12–16 点</span></div>
          <p className="cal-lead">原点为两雷达中心连线中点，X 向右、Y 向前（米）。按俯视图在地面贴点，并用卷尺实测修正坐标。覆盖重叠区、近/中/远距离和左右角度；点位不要共线或只落在一个距离环上。</p>
          {planLocked && <p className="cal-warning">已开始录制，点位计划已锁定，避免已采窗口与坐标错配。需要大改点位请点击“重新开始向导”。</p>}
          <div className="cal-plan">
            <div className="cal-map-wrap">
              <svg viewBox="-2.4 -0.6 4.8 5.2" className="cal-map" role="img" aria-label="真值点俯视图">
                <defs>
                  <pattern id="cal-grid" width="0.5" height="0.5" patternUnits="userSpaceOnUse">
                    <path d="M 0.5 0 L 0 0 0 0.5" className="cal-grid" fill="none" />
                  </pattern>
                </defs>
                <rect x="-2.4" y="-0.6" width="4.8" height="5.2" fill="url(#cal-grid)" />
                <line x1="-2.4" y1="0" x2="2.4" y2="0" className="cal-axis" />
                <line x1="0" y1="0" x2="0" y2="4.6" className="cal-axis" />
                <text x="0.10" y="4.42" className="cal-axis-label">+Y 前方 (m)</text>
                <text x="2.05" y="0.16" className="cal-axis-label">+X →</text>
                {[{ x: 0, label: "0" }, { x: 1 }, { x: 2 }, { x: 3 }, { x: 4 }].map(({ x, label }) =>
                  <text key={x} x="-2.24" y={x} className="cal-tick">{label ?? x}</text>)}
                {[-0.2125, 0.2125].map((x, i) => (
                  <g key={i}>
                    <rect x={x - 0.07} y={-0.035} width="0.14" height="0.07" rx="0.02" className="cal-radar" />
                    <text x={x} y={-0.13} textAnchor="middle" className="cal-label">{i === 0 ? "A 左" : "B 右"}</text>
                  </g>
                ))}
                {state.points.map((p) => (
                  <g key={p.point_id}>
                    <circle cx={p.x_m} cy={p.y_m} r="0.085" className={"cal-point " + (p.state ?? "pending")} />
                    <text x={p.x_m} y={p.y_m - 0.14} textAnchor="middle" className="cal-label">{p.point_id}</text>
                    <title>{`${p.point_id} (${p.x_m}, ${p.y_m})`}</title>
                    {p.point_id === state.points[state.current]?.point_id &&
                      <circle cx={p.x_m} cy={p.y_m} r="0.155" className="cal-current" />}
                  </g>
                ))}
              </svg>
              <div className="cal-map-legend"><span><i className="pending" />待采</span><span><i className="done" />已采</span><span><i className="skipped" />跳过</span><span><i className="collecting" />采集中</span></div>
            </div>
            <div className="cal-table-wrap">
              <table className="cal-table cal-plan-table">
                <thead><tr><th>点号</th><th>X (m)</th><th>Y (m)</th><th>状态</th><th /></tr></thead>
                <tbody>
                  {state.points.map((p, i) => (
                    <tr key={p.point_id} className={i === state.current ? "current" : undefined}>
                      <td><b>{p.point_id}</b></td>
                      {(["x_m", "y_m"] as const).map((key) => (
                        <td key={key}>
                          <input type="number" step="0.05" disabled={planLocked} value={p[key]}
                            onChange={(e) => setPoints(state.points.map((q, j) =>
                              j === i ? { ...q, [key]: Number(e.target.value) } : q))} />
                        </td>
                      ))}
                      <td><span className={"cal-status " + (p.state ?? "pending")}>{p.state === "done" ? "已采" : p.state === "skipped" ? "跳过" : p.state === "collecting" ? "采集中" : "待采"}</span></td>
                      <td><button className="ghost" disabled={planLocked || state.points.length <= 4}
                        onClick={() => setPoints(state.points.filter((_, j) => j !== i))}>删除</button></td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </div>
          <div className="cal-actions">
            <button className="secondary" disabled={planLocked || state.points.length >= 64}
              onClick={() => setPoints([...state.points, {
                point_id: `P${Math.max(0, ...state.points.map((p) => Number(p.point_id.slice(1)) || 0)) + 1}`,
                x_m: 0, y_m: 2, state: "pending",
              }])}>＋ 添加点</button>
            <button className="secondary" disabled={planLocked} onClick={() => setPoints(defaultPoints())}>恢复推荐点阵</button>
            <span className="cal-spacer" />
            <button className="secondary" onClick={() => patch({ step: 0 })}>← 上一步</button>
            <button className="primary" disabled={!pointsValid} onClick={() => patch({ step: 2 })}>下一步：逐点采集 →</button>
          </div>
          {!pointsValid && <p className="cal-hint">至少 8 个点（至多 64），坐标须在 X ±6m / Y -1..8m 内且点号唯一，才有留出验证。</p>}
        </section>
      )}

      {state.step === 2 && (
        <section className="cal-card">
          <div className="cal-card-head"><h2>逐点采集</h2><span className="cal-chip">{doneCount}/{state.points.length} 已采</span></div>
          <p className="cal-lead">开始录制后依次站到每个点：站定后点「开始该点」，保持小幅晃动，到时自动完成（也可提前完成），再移动到下一点。所有点必须在同一个录制会话内完成。</p>
          <div className="cal-session-bar">
            <div><span>录制状态</span><strong className={recordingNow ? "on" : ""}>{recordingNow ? "● 录制中" : "未录制"}</strong></div>
            <div><span>会话</span><strong>{state.sessionId ? state.sessionId.slice(0, 12) + "…" : "尚未开始"}</strong></div>
            <div><span>进度</span><strong>{doneCount} 已完成 / {pendingCount} 待采</strong></div>
          </div>
          {externalRecording && <p className="cal-warning">检测到另一个录制正在进行（{status?.recording.session_id?.slice(0, 8)}…）。请先在实时页面停止它，或等它结束后再开始本向导录制。</p>}
          {planLocked && !recordingNow && pendingCount > 0 && <p className="cal-warning">录制已停止但还有待采点；同一会话不能继续写入。可计算已采点（需 ≥8），或“重新开始向导”建立新会话重新采集。</p>}
          <div className="cal-duration-row">
            <label>每点时长（秒）
              <input type="number" min={5} max={300} disabled={collecting !== null} value={state.durationS}
                onChange={(e) => patch({ durationS: Math.min(300, Math.max(5, Number(e.target.value) || 30)) })} />
            </label>
            <span className="cal-hint">建议每点 ≥30 s；修改只影响之后开始的点。</span>
            <span className="cal-spacer" />
            <button className="primary" disabled={busy || !!state.sessionId || externalRecording || !!status?.recording.recording}
              onClick={() => act(async () => {
                const s = await api.record(false);
                patch({ sessionId: s.session_id, recording: true, report: undefined, applied: null });
                await persist(stateRef.current.points, s.session_id);
                setStatus(await api.status());
                return "录制已开始，请站到第一个点";
              })}>开始录制</button>
            <button className="secondary" disabled={busy || !state.sessionId || !recordingNow || collecting !== null}
              onClick={() => act(async () => {
                await api.record(true);
                patch({ recording: false });
                setStatus(await api.status());
                return "录制已停止；完成 ≥8 点且退出采集后可计算";
              })}>停止录制</button>
            <button className="danger-ghost" disabled={busy} onClick={() => void resetWizard()}>重新开始向导</button>
          </div>
          <ol className="cal-collect" ref={collectListRef} tabIndex={0} aria-label="真值点采集列表，可滚动">
            {state.points.map((p, i) => (
              <li key={p.point_id} className={p.state ?? "pending"} aria-current={i === state.current}>
                <span className="cal-collect-id">{p.point_id}</span>
                <span className="cal-collect-coord">({p.x_m.toFixed(2)}, {p.y_m.toFixed(2)}) m</span>
                <span className={"cal-status " + (p.state ?? "pending")}>{p.state === "done" ? "已采" : p.state === "skipped" ? "已跳过" : p.state === "collecting" ? "采集中" : "待采"}</span>
                {collecting === i && <span className="cal-progress">{elapsed.toFixed(0)} / {state.durationS}s</span>}
                <span className="cal-spacer" />
                {collecting === i ? (
                  <>
                    <button className="primary" disabled={busy} onClick={() => void act(async () => finishPoint(i))}>提前完成</button>
                    <button className="ghost" disabled={busy} onClick={() => cancelPoint(i)}>取消本次</button>
                  </>
                ) : (
                  <>
                    <button className="secondary" disabled={busy || !recordingNow || collecting !== null}
                      onClick={() => void act(async () => startPoint(i))}>{p.state === "done" ? "重采" : "开始该点"}</button>
                    <button className="ghost" disabled={busy || collecting !== null || p.state === "done" || p.state === "skipped"}
                      onClick={() => {
                        const points = state.points.map((q, j) => j === i ? { ...q, state: "skipped" as const } : q);
                        setPoints(points);
                        void persist(points);
                      }}>跳过</button>
                  </>
                )}
              </li>
            ))}
          </ol>
          <div className="cal-actions">
            <button className="secondary" disabled={collecting !== null} onClick={() => patch({ step: 1 })}>← 上一步</button>
            <span className="cal-spacer" />
            <button className="primary" disabled={!canRun} onClick={() => patch({ step: 3 })}>下一步：计算拟合 →</button>
          </div>
          {!canRun && <p className="cal-hint">{state.recording ? "请先停止录制。" : doneCount < 8 ? "至少完成 8 个点才能做留出验收。" : "请先完成前置检查与有效点位规划。"}</p>}
        </section>
      )}

      {state.step === 3 && (
        <section className="cal-card">
          <div className="cal-card-head"><h2>计算拟合</h2><span className="cal-chip">每 4 点留 1 点</span></div>
          <p className="cal-lead">服务端复用离线工具：每点每雷达取最密集簇的稳健中位数观测，拟合五参数（tx、ty、yaw、距离缩放、距离偏置），并留出验证。验收同时要求：<b>绝对留出误差</b>中位数 &lt; {cm(LIMITS.truthMedian)}、P90 &lt; {cm(LIMITS.truthP90)}，并且 <b>A/B 投影差</b>中位数 &lt; {cm(LIMITS.abMedian)}、P90 &lt; {cm(LIMITS.abP90)}。</p>
          <ul className="cal-notes">
            <li>最少 8 个已完成点才有足够的 A/B 留出对（至少 {LIMITS.minHoldoutAb} 对）。少于 12 点或点位集中在一侧/一个距离时，五参数可能病态，结果页会警告。</li>
            <li>计算期间请勿继续录制或修改点位；结果会保存在本页向导状态中，写入配置前不会生效。</li>
          </ul>
          <div className="cal-actions">
            <button className="secondary" onClick={() => patch({ step: 2 })}>← 返回采集</button>
            <span className="cal-spacer" />
            <button className="primary" disabled={busy || !canRun} onClick={() => act(async () => {
              const points = stateRef.current.points.filter((p) => p.state === "done");
              const result = await api.runCalibration(state.sessionId, points);
              patch({ report: result, applied: null, step: 4 });
              const review = reviewReport(result);
              return review.accepted ? "拟合完成：绝对误差与 A/B 一致性均达标" : "拟合完成，但未通过全部验收条件，请查看结果";
            })}>{busy ? "计算中…" : "开始计算"}</button>
          </div>
        </section>
      )}

      {state.step === 4 && (
        <section className="cal-card">
          <div className="cal-card-head"><h2>结果与应用</h2><span className={"cal-verdict " + (reportReview.accepted ? "pass" : "fail")}>{state.report ? (reportReview.accepted ? "全部验收通过" : "未通过验收") : "尚无结果"}</span></div>
          {!state.report ? (
            <p>尚无计算结果，请先在“计算拟合”运行。</p>
          ) : (
            <>
              <div className="cal-metrics">
                <div className={reportReview.checks.truthMedian ? "pass" : "fail"}><span>绝对留出误差 中位</span><strong>{cm(state.report.holdout_error_median_m)}</strong><small>限值 &lt; {cm(LIMITS.truthMedian)}</small></div>
                <div className={reportReview.checks.truthP90 ? "pass" : "fail"}><span>绝对留出误差 P90</span><strong>{cm(state.report.holdout_error_p90_m)}</strong><small>限值 &lt; {cm(LIMITS.truthP90)}</small></div>
                <div className={reportReview.checks.abMedian ? "pass" : "fail"}><span>A/B 投影差 中位</span><strong>{cm(state.report.holdout_ab_median_m)}</strong><small>限值 &lt; {cm(LIMITS.abMedian)}</small></div>
                <div className={reportReview.checks.abP90 ? "pass" : "fail"}><span>A/B 投影差 P90</span><strong>{cm(state.report.holdout_ab_p90_m)}</strong><small>限值 &lt; {cm(LIMITS.abP90)}</small></div>
              </div>
              <p className="cal-lead">留出 {state.report.holdout_points ?? 0} 点，其中同时有 A/B 预测的 {state.report.holdout_ab_points ?? 0} 对；总残差 RMS {cm(state.report.residual_rms_m)}。{state.report.acceptance?.note}</p>
              {(state.report.warnings?.length ?? 0) > 0 && (
                <div className="cal-warnings"><b>参数合理性警告（请先复核，不要直接写入）</b><ul>{state.report.warnings!.map((w) => <li key={w}>{w}</li>)}</ul></div>
              )}
              <div className="cal-table-wrap">
                <table className="cal-table cal-result-table">
                  <thead><tr><th>雷达</th><th>tx (m)</th><th>ty (m)</th><th>yaw (°)</th><th>距离缩放</th><th>距离偏置 (m)</th><th>用点</th><th>残差 RMS</th><th>残差 Max</th><th>σr (m)</th><th>σθ (°)</th><th>条件数</th></tr></thead>
                  <tbody>
                    {(["A", "B"] as const).map((id) => {
                      const r = state.report!.radars[id];
                      return <tr key={id}>
                        <td><b>{id}</b></td><td>{r.params.tx_m.toFixed(4)}</td><td>{r.params.ty_m.toFixed(4)}</td>
                        <td>{r.params.yaw_deg.toFixed(2)}</td><td>{r.params.range_scale.toFixed(4)}</td><td>{r.params.range_bias_m.toFixed(4)}</td>
                        <td>{r.points_used}</td><td>{cm(r.residual_rms_m)}</td><td>{cm(r.residual_max_m)}</td>
                        <td>{r.sigma_range_m.toFixed(4)}</td><td>{r.sigma_angle_deg.toFixed(2)}</td>
                        <td>{r.condition_number == null ? "—" : r.condition_number.toExponential(1)}</td>
                      </tr>;
                    })}
                  </tbody>
                </table>
              </div>
              <p className="cal-hint">写入配置会覆盖当前 <code>geometry.calibration</code> 段并置 enabled: true；写入前自动备份带时间戳的 config.yaml。其他配置与注释保留。<b>重启服务才生效</b>，生效后需再次做重叠区 S 形行走复核。</p>
              {state.applied && <p className="cal-success">已写入版本 {state.applied.version}，备份 {state.applied.backup}；请重启服务生效。</p>}
              <div className="cal-actions">
                <button className="secondary" onClick={() => patch({ step: 2 })}>← 返回采集补点</button>
                <span className="cal-spacer" />
                <button className={"primary " + (reportReview.accepted ? "" : "danger")} disabled={busy} onClick={() => void act(async () => {
                  if (!reportReview.accepted && !window.confirm(
                    "当前结果未通过绝对误差和/或 A/B 一致性验收。仍要写入并重启使用这组参数吗？",
                  )) return "已取消写入";
                  const result = await api.applyCalibration(state.report!, !reportReview.accepted);
                  patch({ applied: { version: result.version, backup: result.backup } });
                  return `已写入配置（版本 ${result.version}，备份 ${result.backup}），请重启服务生效`;
                })}>写入配置（覆盖当前标定）</button>
              </div>
            </>
          )}
        </section>
      )}
    </main>
  );
}
