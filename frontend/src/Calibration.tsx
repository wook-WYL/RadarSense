import { useEffect, useRef, useState } from "react";
import * as api from "./api";
import type { CalibrationPoint, CalibrationReport, Status } from "./types";

// Guided extrinsic-calibration wizard.  State is kept in localStorage so a
// page refresh mid-collection does not lose progress; point windows are also
// persisted server-side next to the recording session (calibration_points.json).
// All timestamps come from the backend clock (same clock as frames.jsonl).

const STEPS = ["前置检查", "真值点规划", "逐点采集", "计算拟合", "结果与应用"];
const STORE_KEY = "radarsense-calibration-wizard";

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
      points.push({
        point_id: `P${points.length + 1}`,
        x_m: x,
        y_m: y,
        state: "pending",
      });
  return points;
}

type WizardState = {
  step: number;
  checks: Record<string, boolean>;
  points: CalibrationPoint[];
  sessionId: string;
  durationS: number;
  current: number;
};

function loadState(): WizardState {
  try {
    const raw = localStorage.getItem(STORE_KEY);
    if (raw) return { ...fresh(), ...JSON.parse(raw) };
  } catch {}
  return fresh();
}
function fresh(): WizardState {
  return {
    step: 0,
    checks: {},
    points: defaultPoints(),
    sessionId: "",
    durationS: 30,
    current: 0,
  };
}

export default function Calibration() {
  const [state, setState] = useState<WizardState>(loadState);
  const [status, setStatus] = useState<Status>();
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState("");
  const [report, setReport] = useState<CalibrationReport>();
  const [collecting, setCollecting] = useState<number | null>(null);
  const [elapsed, setElapsed] = useState(0);
  const timer = useRef(0);

  useEffect(() => {
    localStorage.setItem(STORE_KEY, JSON.stringify(state));
  }, [state]);
  useEffect(() => {
    const load = () => api.status().then(setStatus).catch(() => setStatus(undefined));
    load();
    const t = window.setInterval(load, 2000);
    return () => clearInterval(t);
  }, []);
  // Restore point windows from the backend if local state was lost.
  useEffect(() => {
    if (!state.sessionId) return;
    api
      .loadCalibrationPoints(state.sessionId)
      .then((saved) => {
        if (saved.points?.length)
          setState((s) =>
            s.points.some((p) => p.start_ns)
              ? s
              : { ...s, points: saved.points.map((p) => ({
                  ...p,
                  state: p.end_ns ? "done" : "pending",
                })) },
          );
      })
      .catch(() => {});
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  const patch = (part: Partial<WizardState>) =>
    setState((s) => ({ ...s, ...part }));
  const setPoints = (points: CalibrationPoint[]) => patch({ points });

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

  const direction = status?.gimbal.direction;
  const followOn = !!status?.gimbal_follow?.enabled;
  const radarsOk =
    status?.radars.A?.state === "connected" &&
    status?.radars.B?.state === "connected";
  const checks: [string, string][] = [
    ["power", "供电无欠压：在树莓派执行 vcgencmd get_throttled，结果为 0x0（舵机独立供电、共地）"],
    ["ab", "A=左、B=右已站位验证（左前方站人时 A 有目标、右前方时 B 有目标）"],
    ["direction", `云台 direction 已确认（当前配置值：${direction ?? "未知"}，现场实测正确值为 -1）`],
    ["gimbal", "云台已转到不挡雷达扇区的位置并保持静止，自动跟随已关闭"],
    ["fixed", "雷达与云台机械位置已固定，标定后不再挪动（挪动即失效）"],
  ];
  const allChecked = checks.every(([key]) => state.checks[key]);

  const doneCount = state.points.filter((p) => p.state === "done").length;

  function persist(points: CalibrationPoint[], sessionId = state.sessionId) {
    if (sessionId)
      api.saveCalibrationPoints(sessionId, points).catch(() => {});
  }

  async function startPoint(index: number) {
    const now = await api.calibrationNow();
    const points = state.points.map((p, i) =>
      i === index
        ? { ...p, start_ns: String(now.timestamp_ns), end_ns: undefined, state: "collecting" as const }
        : p,
    );
    setPoints(points);
    persist(points);
    setCollecting(index);
    setElapsed(0);
    const t0 = Date.now();
    clearInterval(timer.current);
    timer.current = window.setInterval(() => {
      const s = (Date.now() - t0) / 1000;
      setElapsed(s);
      if (s >= state.durationS) finishPoint(index, points);
    }, 200);
  }

  async function finishPoint(index: number, base = state.points) {
    clearInterval(timer.current);
    const now = await api.calibrationNow();
    const points = base.map((p, i) =>
      i === index
        ? { ...p, end_ns: String(now.timestamp_ns), state: "done" as const }
        : p,
    );
    setPoints(points);
    persist(points);
    setCollecting(null);
    const next = points.findIndex((p) => p.state === "pending");
    if (next >= 0) patch({ points, current: next });
    setMessage(
      next >= 0
        ? `${points[index].point_id} 采集完成，请移动到 ${points[next].point_id}`
        : "全部点位采集完成，可停止录制并进入计算",
    );
  }

  return (
    <main className="calibration">
      <ol className="cal-steps">
        {STEPS.map((label, i) => (
          <li key={label} aria-current={state.step === i}>
            <button
              disabled={busy}
              onClick={() => patch({ step: i })}
              aria-pressed={state.step === i}
            >
              {i + 1}. {label}
            </button>
          </li>
        ))}
      </ol>
      {message && <aside className="cal-message">{message}</aside>}

      {state.step === 0 && (
        <section>
          <h2>前置检查</h2>
          <p>
            标定数据质量取决于现场条件。逐项确认后才能进入下一步；供电欠压（P0）未解决时不要采集。
            两路雷达当前状态：A {status?.radars.A?.state ?? "未知"} / B{" "}
            {status?.radars.B?.state ?? "未知"}
            {radarsOk ? "（已连接）" : "（未全部连接，请先排查）"}。
          </p>
          {checks.map(([key, label]) => (
            <label key={key} className="cal-check">
              <input
                type="checkbox"
                checked={!!state.checks[key]}
                onChange={(e) =>
                  patch({ checks: { ...state.checks, [key]: e.target.checked } })
                }
              />
              {label}
            </label>
          ))}
          <div className="cal-actions">
            <button
              disabled={busy || !followOn}
              onClick={() =>
                act(async () => {
                  await api.setFollow(false);
                  return "自动跟随已关闭";
                })
              }
            >
              一键关闭自动跟随{followOn ? "" : "（当前已关）"}
            </button>
            <button
              disabled={!allChecked}
              onClick={() => patch({ step: 1 })}
            >
              下一步：真值点规划
            </button>
          </div>
          {!allChecked && <p>全部勾选后才能继续。</p>}
        </section>
      )}

      {state.step === 1 && (
        <section>
          <h2>真值点规划</h2>
          <p>
            原点为两雷达中心连线中点，X 向右、Y 向前（米）。按俯视图在地面贴点，
            用卷尺实测后修正坐标。建议 12–16 点，覆盖重叠区与扇区边缘；每点站定小幅晃动。
          </p>
          <div className="cal-plan">
            <svg viewBox="-2.4 -0.6 4.8 5.2" className="cal-map" role="img" aria-label="真值点俯视图">
              <line x1="-2.4" y1="0" x2="2.4" y2="0" className="cal-axis" />
              <line x1="0" y1="0" x2="0" y2="4.6" className="cal-axis" />
              {[-0.2125, 0.2125].map((x, i) => (
                <g key={i}>
                  <rect x={x - 0.06} y={-0.03} width="0.12" height="0.06" className="cal-radar" />
                  <text x={x} y={-0.12} textAnchor="middle" className="cal-label">
                    {i === 0 ? "A 左" : "B 右"}
                  </text>
                </g>
              ))}
              {state.points.map((p, i) => (
                <g key={p.point_id}>
                  <circle cx={p.x_m} cy={p.y_m} r="0.09" className={"cal-point " + (p.state ?? "pending")} />
                  <text x={p.x_m} y={p.y_m - 0.14} textAnchor="middle" className="cal-label">
                    {p.point_id}
                  </text>
                  <title>{`${p.point_id} (${p.x_m}, ${p.y_m})`}</title>
                  {i === state.current && (
                    <circle cx={p.x_m} cy={p.y_m} r="0.16" className="cal-current" />
                  )}
                </g>
              ))}
            </svg>
            <table className="cal-table">
              <thead>
                <tr><th>点号</th><th>X (m)</th><th>Y (m)</th><th>状态</th><th></th></tr>
              </thead>
              <tbody>
                {state.points.map((p, i) => (
                  <tr key={p.point_id}>
                    <td>{p.point_id}</td>
                    {(["x_m", "y_m"] as const).map((key) => (
                      <td key={key}>
                        <input
                          type="number"
                          step="0.05"
                          value={p[key]}
                          onChange={(e) =>
                            setPoints(state.points.map((q, j) =>
                              j === i ? { ...q, [key]: Number(e.target.value) } : q))
                          }
                        />
                      </td>
                    ))}
                    <td>{p.state === "done" ? "已采" : p.state === "skipped" ? "跳过" : "待采"}</td>
                    <td>
                      <button
                        disabled={state.points.length <= 4}
                        onClick={() => setPoints(state.points.filter((_, j) => j !== i))}
                      >
                        删除
                      </button>
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
          <div className="cal-actions">
            <button
              disabled={state.points.length >= 64}
              onClick={() =>
                setPoints([...state.points, {
                  point_id: `P${Math.max(0, ...state.points.map((p) => Number(p.point_id.slice(1)) || 0)) + 1}`,
                  x_m: 0, y_m: 2, state: "pending",
                }])
              }
            >
              添加点
            </button>
            <button onClick={() => setPoints(defaultPoints())}>恢复推荐点阵</button>
            <button onClick={() => patch({ step: 0 })}>上一步</button>
            <button
              disabled={state.points.length < 8}
              onClick={() => patch({ step: 2 })}
            >
              下一步：逐点采集{state.points.length < 8 ? "（至少 8 点才有留出验证）" : ""}
            </button>
          </div>
        </section>
      )}

      {state.step === 2 && (
        <section>
          <h2>逐点采集</h2>
          <p>
            开始录制后，操作者依次站到每个点：站定后点「开始该点」，保持小幅晃动，
            到时自动完成（也可提前完成），然后移动到下一点。时间戳由后端时钟记录，
            与录制帧同一时钟。已完成 {doneCount}/{state.points.length} 点。
            {state.sessionId && <> 会话 {state.sessionId.slice(0, 8)}…</>}
          </p>
          <label>
            每点时长（秒）
            <input
              type="number"
              min={5}
              max={300}
              value={state.durationS}
              onChange={(e) => patch({ durationS: Math.max(5, Number(e.target.value) || 30) })}
            />
          </label>
          <div className="cal-actions">
            <button
              disabled={busy || !!state.sessionId}
              onClick={() =>
                act(async () => {
                  const s = await api.record(false);
                  patch({ sessionId: s.session_id });
                  persist(state.points, s.session_id);
                  return "录制已开始，请站到第一个点";
                })
              }
            >
              开始录制
            </button>
            <button
              disabled={busy || !state.sessionId || collecting !== null}
              onClick={() =>
                act(async () => {
                  await api.record(true);
                  return "录制已停止，可进入计算";
                })
              }
            >
              停止录制
            </button>
            <button
              disabled={busy}
              onClick={() => {
                if (window.confirm("放弃当前会话与已采点位，重新开始？")) {
                  localStorage.removeItem(STORE_KEY);
                  setState(fresh());
                  setReport(undefined);
                }
              }}
            >
              重新开始向导
            </button>
          </div>
          <ol className="cal-collect">
            {state.points.map((p, i) => (
              <li key={p.point_id} aria-current={i === state.current}>
                <span>
                  {p.point_id}（{p.x_m}, {p.y_m}）
                  {p.state === "done" ? " ✓ 已采" : p.state === "skipped" ? " 已跳过" : ""}
                  {collecting === i &&
                    ` 采集中 ${elapsed.toFixed(0)}/${state.durationS}s`}
                </span>
                {collecting === i ? (
                  <button disabled={busy} onClick={() => act(async () => { await finishPoint(i); return ""; })}>
                    提前完成
                  </button>
                ) : (
                  <>
                    <button
                      disabled={busy || !state.sessionId || collecting !== null}
                      onClick={() => act(async () => { patch({ current: i }); await startPoint(i); return `正在采集 ${p.point_id}，请站定小幅晃动`; })}
                    >
                      {p.state === "done" ? "重采" : "开始该点"}
                    </button>
                    <button
                      disabled={busy || collecting !== null || p.state === "done"}
                      onClick={() => {
                        const points = state.points.map((q, j) =>
                          j === i ? { ...q, state: "skipped" as const } : q);
                        setPoints(points);
                        persist(points);
                      }}
                    >
                      跳过
                    </button>
                  </>
                )}
              </li>
            ))}
          </ol>
          <div className="cal-actions">
            <button onClick={() => patch({ step: 1 })}>上一步</button>
            <button
              disabled={!state.sessionId || doneCount < 4 || collecting !== null}
              onClick={() => patch({ step: 3 })}
            >
              下一步：计算拟合（已采 {doneCount} 点）
            </button>
          </div>
        </section>
      )}

      {state.step === 3 && (
        <section>
          <h2>计算拟合</h2>
          <p>
            服务端复用离线标定工具逻辑：每点每雷达取稳健中位数观测，拟合五参数
            （tx、ty、yaw、距离缩放、距离偏置），每 4 点留出 1 点做诚实验证。
            验收线：留出点 A/B 投影差中位数 &lt; 15 cm、P90 &lt; 25 cm。
          </p>
          <div className="cal-actions">
            <button
              disabled={busy || !state.sessionId || doneCount < 4}
              onClick={() =>
                act(async () => {
                  const points = state.points.filter((p) => p.state === "done");
                  const result = await api.runCalibration(state.sessionId, points);
                  setReport(result);
                  patch({ step: 4 });
                  return result.acceptance?.accepted
                    ? "拟合完成，验收达标"
                    : "拟合完成，未达验收线，请查看结果";
                })
              }
            >
              开始计算
            </button>
            <button onClick={() => patch({ step: 2 })}>返回采集</button>
          </div>
        </section>
      )}

      {state.step === 4 && (
        <section>
          <h2>结果与应用</h2>
          {!report ? (
            <p>尚无计算结果，请先在上一步运行计算。</p>
          ) : (
            <>
              <p>
                验收结论：
                <strong>{report.acceptance?.accepted ? "达标" : "未达标"}</strong>
                （{report.acceptance?.note}）。留出点 {report.holdout_points ?? 0} 个，
                A/B 投影差中位数{" "}
                {report.holdout_ab_median_m != null
                  ? (report.holdout_ab_median_m * 100).toFixed(1) + " cm"
                  : "无"}
                ，P90{" "}
                {report.holdout_ab_p90_m != null
                  ? (report.holdout_ab_p90_m * 100).toFixed(1) + " cm"
                  : "无"}
                ；残差 RMS{" "}
                {report.residual_rms_m != null
                  ? (report.residual_rms_m * 100).toFixed(1) + " cm"
                  : "无"}
                。
              </p>
              <table className="cal-table">
                <thead>
                  <tr>
                    <th>雷达</th><th>tx (m)</th><th>ty (m)</th><th>yaw (°)</th>
                    <th>距离缩放</th><th>距离偏置 (m)</th><th>用点</th><th>残差 RMS</th>
                  </tr>
                </thead>
                <tbody>
                  {(["A", "B"] as const).map((id) => {
                    const r = report.radars[id];
                    return (
                      <tr key={id}>
                        <td>{id}</td>
                        <td>{r.params.tx_m.toFixed(4)}</td>
                        <td>{r.params.ty_m.toFixed(4)}</td>
                        <td>{r.params.yaw_deg.toFixed(2)}</td>
                        <td>{r.params.range_scale.toFixed(4)}</td>
                        <td>{r.params.range_bias_m.toFixed(4)}</td>
                        <td>{r.points_used}</td>
                        <td>{(r.residual_rms_m * 100).toFixed(1)} cm</td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
              <p>
                写入配置会把参数写入 config.yaml 的 geometry.calibration 段并置
                enabled: true，写入前自动备份带时间戳的 config.yaml 副本；
                其他配置与注释保持不变。<strong>需重启服务才生效。</strong>
              </p>
              <div className="cal-actions">
                <button
                  disabled={busy}
                  onClick={() =>
                    act(async () => {
                      const force = !report.acceptance?.accepted;
                      if (
                        force &&
                        !window.confirm(
                          "标定未达验收线，仍要写入配置吗？写入后重启服务将使用这组参数。",
                        )
                      )
                        return "已取消写入";
                      const result = await api.applyCalibration(report, force);
                      return `已写入配置（版本 ${result.version}，备份 ${result.backup}），请重启服务生效`;
                    })
                  }
                >
                  写入配置
                </button>
                <button onClick={() => patch({ step: 2 })}>返回采集补点</button>
              </div>
            </>
          )}
        </section>
      )}
    </main>
  );
}
