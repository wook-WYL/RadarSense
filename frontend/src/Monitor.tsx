import { useEffect, useState, useRef } from "react";
import {
  Camera,
  Maximize,
  Pause,
  Play,
  StepForward,
  SkipBack,
  Repeat,
  VideoOff,
} from "lucide-react";
import * as api from "./api";
import { Selector } from "./App";
import Radar from "./Radar";
import {
  ids,
  type Device,
  type Frame,
  type Selection,
  type Experiment,
  type Status,
  type Player,
  type Photo,
  type TrackLive,
} from "./types";
import {
  samples,
  describe,
  windowAt,
  stampAt,
  duration,
  day,
  time,
  offset,
  signed,
  upper,
} from "./playback";

export function Picture({
  src,
  caption,
  empty,
  live = false,
}: {
  src?: string;
  caption?: string;
  empty: string;
  live?: boolean;
}) {
  const [failed, set] = useState(false);
  const img = useRef<HTMLImageElement>(null);
  useEffect(() => {
    const el = img.current;
    return () => {
      if (live && el) el.removeAttribute("src");
    };
  }, [live, src, failed]);

  useEffect(() => {
    set(false);
  }, [src]);
  useEffect(() => {
    if (!failed || !live) return;
    const timer = setTimeout(() => set(false), 2000);
    return () => clearTimeout(timer);
  }, [failed, live]);
  return (
    <div className="picture">
      {src && !failed ? (
        <>
          <img
            ref={img}
            alt={live ? "H65 实时画面" : "历史抓拍"}
            src={src}
            onError={() => set(true)}
          />
          {caption && <time>{caption}</time>}
          <button
            aria-label="全屏查看"
            onClick={(e) =>
              document.fullscreenElement
                ? document.exitFullscreen()
                : e.currentTarget.parentElement?.requestFullscreen()
            }
          >
            <Maximize />
          </button>
        </>
      ) : (
        <div className="empty">
          <VideoOff />
          {failed ? "图像加载失败" : empty}
        </div>
      )}
    </div>
  );
}
function useLive(active: boolean) {
  const [state, set] = useState<Status>(),
    [frames, update] = useState<Frame[]>([]),
    [online, connect] = useState(false);
  const [tracking, setTracking] = useState<TrackLive>();
  const [start, setStart] = useState<bigint>(),
    [now, clock] = useState(Date.now());
  const seq = useRef(0);
  async function refresh() {
    const id = ++seq.current;
    try {
      const s = await api.status();
      if (id !== seq.current) return;
      set(s);
      if (s.recording.session_id) {
        const m = await api.session(s.recording.session_id);
        if (id === seq.current) setStart(m.start_ns);
      } else setStart(undefined);
    } catch {
      if (id === seq.current) set(undefined);
    }
  }
  useEffect(() => {
    if (!active) return;
    const buffer: Frame[] = [];
    let last: Partial<Record<"A" | "B", number>> = {};
    const close = api.listen(
      (f) => {
        const prev = buffer.findLast((x) => x.radar_id === f.radar_id);
        if (prev && prev.frame_id >= f.frame_id) buffer.length = 0;
        last[f.radar_id] = performance.now();
        buffer.push(f);
        while (
          buffer.length > 100 ||
          offset(f.timestamp_ns, buffer[0].timestamp_ns) > 2500
        )
          buffer.shift();
        update([...buffer]);
      },
      (v) => {
        connect(v);
        if (!v) {
          buffer.length = 0;
          last = {};
          update([]);
        }
      },
    );
    const closeTracking = api.listenTracking(
      (snapshot) => setTracking(snapshot),
      (v) => {
        if (!v) setTracking(undefined);
      },
    );
    refresh();
    const poll = setInterval(refresh, 2000);
    const timer = setInterval(() => {
      clock(Date.now());
      const cutoff = performance.now() - 850;
      for (const id of ids)
        if ((last[id] ?? Infinity) < cutoff) {
          delete last[id];
          for (let i = buffer.length - 1; i >= 0; i--)
            if (buffer[i].radar_id === id) buffer.splice(i, 1);
          update([...buffer]);
        }
    }, 200);
    return () => {
      seq.current++;
      clearInterval(poll);
      clearInterval(timer);
      close();
      closeTracking();
      setTracking(undefined);
    };
  }, [active]);
  return {
    state,
    now,
    start,
    refresh,
    online,
    frames: frames.filter(
      (f) => state?.radars[f.radar_id]?.state === "connected",
    ),
    tracking,
  };
}
function Info({
  name,
  d,
  id = "A",
}: {
  name: string;
  d?: Device;
  id?: string;
}) {
  return (
    <span>
      <i className={d?.state === "connected" ? id : d?.state} />
      {name}{" "}
      {d?.state === "connected"
        ? name.startsWith("雷达")
          ? d.fps.toFixed(2) + " Hz"
          : "在线"
        : d?.state === "disabled"
          ? "未启用"
          : d?.state === "error"
            ? "异常"
            : "离线"}
    </span>
  );
}
function Timeline({
  exp,
  p,
  selection,
}: {
  exp?: Experiment;
  p: Player;
  selection: Selection;
}) {
  const total = exp?.duration || 0;
  function next() {
    if (exp) {
      const frame = exp.frames[upper(exp.frames, stampAt(exp, p.ms))];
      p.seek(frame ? offset(frame.timestamp_ns, exp.meta.start_ns) : total);
    }
  }
  return (
    <footer className="timeline">
      <Selector {...selection} />
      <span>历史数据</span>
      <button title="回到起点" onClick={() => p.seek(0)}>
        <SkipBack />
      </button>
      <button
        className="primary"
        disabled={!total}
        title={p.playing ? "暂停" : "播放"}
        onClick={() => {
          if (p.ms >= total) p.seek(0);
          p.play(!p.playing);
        }}
      >
        {p.playing ? <Pause /> : <Play />}
      </button>
      <button title="单帧前进" disabled={!total} onClick={next}>
        <StepForward />
      </button>
      <input
        type="range"
        aria-label="回放进度"
        min={0}
        max={total}
        step="any"
        disabled={!total}
        value={p.ms}
        onChange={(e) => p.seek(+e.target.value)}
      />
      <span>
        {duration(p.ms)} / {duration(total)}
      </span>
      <select
        aria-label="倍速"
        value={p.rate}
        onChange={(e) => p.speed(+e.target.value)}
      >
        {[0.5, 1, 2, 4].map((v) => (
          <option key={v} value={v}>
            {v}×
          </option>
        ))}
      </select>
      <button
        title="循环播放"
        aria-pressed={p.loop}
        onClick={() => p.repeat(!p.loop)}
      >
        <Repeat />
      </button>
    </footer>
  );
}
export default function Monitor({
  replay,
  exp,
  selection,
  player: p,
}: {
  replay: boolean;
  exp?: Experiment;
  selection: Selection;
  player: Player;
}) {
  const live = useLive(!replay);
  const [view, setView] = useState("");
  const model = replay ? exp?.meta.geometry : live.state?.geometry;
  const global = !view && model?.enabled;

  const [selected, chooseKey] = useState(""),
    [showGimbalTest, setShowGimbalTest] = useState(false),
    [busy, lock] = useState(false),
    [notice, notify] = useState(""),
    [photo, setPhoto] = useState<Photo>();
  const s = live.state,
    cam = s?.camera,
    connected = cam?.state === "connected" && (cam.age_s ?? 10) < 1;
  const rec = s?.recording.recording;
  const stamp = exp ? stampAt(exp, p.ms) : 0n;
  const historical =
    replay && exp
      ? exp.photos.findLast((pic) => pic.timestamp <= stamp)
      : undefined;
  const allItems = replay
    ? exp
      ? samples(windowAt(exp, p.ms), stamp)
      : []
    : samples(live.frames);
  const items = allItems.filter((item) => !view || view === item.id);
  const dateNow = BigInt(live.now) * 1000000n;
  const manualTracking = live.tracking?.target_selection?.mode === "manual";
  async function choose(key: string) {
    chooseKey(key);
    if (replay || busy) return;
    const item = allItems.find((x) => x.key === key);
    const target = item?.target;
    if (!item || !target || target.global_x_m == null || target.global_y_m == null) {
      notify("该目标当前没有可用的全局坐标，无法锁定跟踪");
      return;
    }
    lock(true);
    notify("");
    try {
      await api.selectTarget(target.global_x_m, target.global_y_m);
      notify("已锁定跟踪目标 " + key + "；消失后优先跟随最近目标");
    } catch (e) {
      notify((e as Error).message);
    } finally {
      await live.refresh();
      lock(false);
    }
  }
  async function clearTrackSelection() {
    if (replay || busy) return;
    lock(true);
    notify("");
    try {
      await api.clearTargetSelection();
      chooseKey("");
      notify("已改为自动选择：优先跟踪变化幅度最大的目标");
    } catch (e) {
      notify((e as Error).message);
    } finally {
      await live.refresh();
      lock(false);
    }
  }
  useEffect(() => {
    if (!notice) return;
    const timer = setTimeout(() => notify(""), 4500);
    return () => clearTimeout(timer);
  }, [notice]);
  useEffect(() => {
    if (selected)
      document
        .getElementById("row" + selected)
        ?.scrollIntoView({ block: "nearest" });
  }, [selected]);
  async function toggleFollow() {
    if (replay || busy || !s) return;
    lock(true);
    notify("");
    try {
      const next = !s.gimbal_follow?.enabled;
      await api.setFollow(next);
      notify(next ? "自动联动已恢复" : "自动联动已暂停，云台收到 STOP");
    } catch (e) {
      notify((e as Error).message);
    } finally {
      await live.refresh();
      lock(false);
    }
  }
  async function switchTargetMode(mode: string) {
    if (replay || busy || !s || (mode !== "single" && mode !== "multi")) return;
    lock(true);
    notify("");
    try {
      await api.setTrackingMode(mode);
      notify(mode === "multi" ? "已切换到多目标模式（实验）" : "已切换到单目标模式");
    } catch (e) {
      notify((e as Error).message);
    } finally {
      await live.refresh();
      lock(false);
    }
  }
  const algorithm = s?.tracking?.algorithm ?? live.tracking?.algorithm;
  async function switchAlgorithm() {
    if (replay || busy || !s || (algorithm !== "B" && algorithm !== "D"))
      return;
    const next = algorithm === "B" ? "D" : "B";
    lock(true);
    notify("");
    try {
      await api.setTrackingAlgorithm(next);
      notify(
        next === "D"
          ? "已切换到算法 D（径向速度辅助）；运行时切换，重启后恢复配置值"
          : "已切换到算法 B（位置 CV-Kalman）；运行时切换，重启后恢复配置值",
      );
    } catch (e) {
      notify("算法切换失败：" + (e as Error).message);
    } finally {
      await live.refresh();
      lock(false);
    }
  }
  async function gimbalTest(action: "aim" | "stop" | "follow", bearing = 0) {
    if (replay || busy || !s) return;
    lock(true);
    notify("");
    try {
      if (action === "aim") {
        await api.aimGimbal(bearing, 5000);
        notify(
          "已命令云台瞄准方位角 " +
            bearing +
            "°（正值=装置右侧），自动跟随已暂停；请观察云台实际转向",
        );
      } else if (action === "stop") {
        await api.stopGimbal();
        notify("云台已停止，自动跟随保持暂停");
      } else {
        await api.setFollow(true);
        notify("自动跟随已恢复");
      }
    } catch (e) {
      notify("云台方向测试失败：" + (e as Error).message);
    } finally {
      await live.refresh();
      lock(false);
    }
  }
  async function post(shoot: boolean) {
    if (replay || busy) return;
    lock(true);
    setPhoto(undefined);
    notify("");
    try {
      if (shoot) {
        setPhoto(await api.capture());
        notify("抓拍成功");
      } else {
        const m = await api.record(!!rec);
        notify(
          rec
            ? m.state === "finished"
              ? "实验已保存"
              : "实验保存异常，请检查存储"
            : "实验记录已开始",
        );
      }
    } catch (e) {
      notify((e as Error).message);
    } finally {
      await live.refresh();
      lock(false);
    }
  }
  return (
    <>
      <main className="monitor">
        <Radar
          {...{ items, selected, choose, view, setView, model }}
          track={replay ? undefined : live.tracking}
          legacy={!!(replay && exp && !model)}
        />
        <section className="camera">
          <div className="heading">
            <h2>{replay ? "历史抓拍" : "实时画面"}</h2>
            {replay ? (
              <span>{historical && time(historical.timestamp)}</span>
            ) : (
              <span>
                <i className={connected ? "A" : cam?.state} />
                H65 · {connected ? +cam.fps.toFixed(1) + " FPS" : "未连接"}
              </span>
            )}
          </div>
          {replay ? (
            <Picture
              src={historical && api.image(historical)}
              empty="当前时间暂无抓拍记录"
            />
          ) : (
            <Picture
              live
              src={connected ? api.stream : undefined}
              caption={day(dateNow) + "  " + time(dateNow)}
              empty="摄像头未连接"
            />
          )}
        </section>
        <section className="targets">
          <div className="heading">
            <h2>目标数据</h2>
            {!replay && !live.online && <small>数据连接中断，正在重连</small>}
            {!replay && s?.tracking && (
              <span
                className="trackPick"
                title="点击图中原始A/B目标或下方表格行即可锁定跟踪；选定的目标消失后会优先跟随邻近目标。清除选择后自动优先变化幅度最大的目标。"
              >
                <small>
                  {manualTracking
                    ? "已选跟踪目标"
                    : "自动选择 · 变化幅度最大"}
                </small>
                <button
                  type="button"
                  disabled={!manualTracking || busy}
                  onClick={() => clearTrackSelection()}
                >
                  清除选择
                </button>
              </span>
            )}
          </div>
          <div className="scroll">
            <table>
              <thead>
                <tr>
                  {[
                    "目标",
                    global ? "全局距离" : "局部距离",
                    global ? "全局角度" : "局部角度",
                    "径向速度",
                  ].map((n) => (
                    <th key={n}>{n}</th>
                  ))}
                </tr>
              </thead>
              <tbody>
                {items.map(({ target: t, key, id }) => (
                  <tr
                    title={describe(id, t)}
                    id={"row" + key}
                    key={key}
                    aria-selected={selected === key}
                    tabIndex={0}
                    onClick={() => choose(key)}
                    onKeyDown={(e) => {
                      if (e.key === "Enter") choose(key);
                    }}
                  >
                    <td>
                      <i className={id} />
                      <b>{key}</b>
                    </td>
                    <td>
                      {(global ? t.global_distance_m : t.distance_m)?.toFixed(
                        2,
                      ) ?? "—"}{" "}
                      m
                    </td>
                    <td>
                      {global
                        ? t.global_angle_deg == null
                          ? "—"
                          : signed(t.global_angle_deg, 1) + "°"
                        : signed(t.angle_deg, 1) + "°"}
                    </td>
                    <td>{signed(t.speed_m_s, 2)} m/s</td>
                  </tr>
                ))}
              </tbody>
            </table>
            {!items.length && (
              <div className="empty">
                {replay && !exp ? "暂无实验记录" : "当前未检测到目标"}
              </div>
            )}
          </div>
        </section>
      </main>
      {notice && (
        <aside role="status">
          {notice}
          {photo && (
            <a href={api.image(photo)} target="_blank" rel="noreferrer">
              查看照片
            </a>
          )}
        </aside>
      )}
      {replay ? (
        <Timeline exp={exp} p={p} selection={selection} />
      ) : (
        <>
        <section
          className={"gimbal-test" + (showGimbalTest ? " open" : "")}
          aria-label="云台方向测试"
        >
          <button
            type="button"
            className="gimbal-toggle"
            aria-expanded={showGimbalTest}
            onClick={() => setShowGimbalTest((v) => !v)}
          >
            云台方向测试 {showGimbalTest ? "▾" : "▸"}
          </button>
          <span className="gimbal-summary">
            direction：
            {s?.gimbal.direction == null ? "未知（需更新后端）" : s.gimbal.direction}
            {" · "}目标方位角：
            {s?.gimbal.target_bearing_deg == null
              ? "—"
              : s.gimbal.target_bearing_deg.toFixed(1) + "°"}
            {" · "}舵机行程：
            {s?.gimbal.travel_deg == null
              ? "—"
              : s.gimbal.travel_deg.toFixed(1) + "°"}
          </span>
          {showGimbalTest && (
            <div className="gimbal-body">
              <div className="gimbal-actions">
                <button type="button" disabled={!s || busy} onClick={() => gimbalTest("aim", -30)}>
                  左转 -30°
                </button>
                <button type="button" disabled={!s || busy} onClick={() => gimbalTest("aim", 0)}>
                  回中 0°
                </button>
                <button type="button" disabled={!s || busy} onClick={() => gimbalTest("aim", 30)}>
                  右转 +30°
                </button>
                <button type="button" disabled={!s || busy} onClick={() => gimbalTest("stop")}>
                  停止
                </button>
                <button type="button" disabled={!s || busy} onClick={() => gimbalTest("follow")}>
                  恢复自动跟随
                </button>
              </div>
              <small>
                判定：点「右转 +30°」后云台应朝装置右侧转；若朝左侧转，说明
                direction 符号反了，把 config.yaml 的 gimbal.direction
                改为相反值并重启服务。手动瞄准会暂停自动跟随，测完点「恢复自动跟随」。
              </small>
            </div>
          )}
        </section>
        <footer className="controls">
          <div className="ctl-group ctl-status" aria-label="设备状态">
            {ids.map((id) => (
              <Info key={id} id={id} d={s?.radars[id]} name={"雷达 " + id} />
            ))}
            <Info name="相机" d={cam} />
            <Info name="云台" d={s?.gimbal} />
          </div>
          <div className="ctl-group ctl-tracking" aria-label="跟踪设置">
          <label title="跟踪自动驱动云台；手动 aim/stop 后会暂停，可在此恢复或暂停">
            自动联动
            <button
              role="switch"
              aria-checked={!!s?.gimbal_follow?.enabled}
              aria-label="自动云台联动"
              title={s?.gimbal_follow?.reason ?? undefined}
              disabled={!s || busy || !s.gimbal_follow?.runnable}
              onClick={() => toggleFollow()}
            />
          </label>
          <label className="mode" title="单目标为默认；多目标为实验模式，紫色点会显示所有已确认航迹">
            目标
            <select
              aria-label="目标跟踪模式"
              value={s?.tracking?.target_mode ?? "single"}
              disabled={!s || busy || !s.tracking || s.tracking.state === "disabled"}
              onChange={(e) => switchTargetMode(e.target.value)}
            >
              <option value="single">单目标</option>
              <option value="multi">多目标</option>
            </select>
          </label>
          <label
            className="mode"
            title="B：位置 CV-Kalman；D：径向速度辅助 CV-EKF。点击切换，运行时生效，服务重启后恢复 config.yaml 的 tracking.algorithm"
          >
            算法
            <button
              type="button"
              aria-label="切换跟踪算法"
              disabled={
                !s ||
                busy ||
                !s.tracking ||
                s.tracking.state === "disabled" ||
                (algorithm !== "B" && algorithm !== "D")
              }
              onClick={() => switchAlgorithm()}
            >
              {algorithm === "D"
                ? "D（径向速度）"
                : algorithm === "B"
                  ? "B（位置）"
                  : "未知"}
            </button>
          </label>
          </div>
          <div className="ctl-group ctl-actions" aria-label="记录操作">
          <button disabled={!connected || busy} onClick={() => post(true)}>
            <Camera />
            手动抓拍
          </button>
          <button
            className={rec ? "record" : "primary"}
            disabled={!s || busy}
            onClick={() => post(false)}
          >
            {rec ? "停止记录" : "开始记录"}
          </button>
          {rec && (
            <strong>
              ● 记录中{" "}
              {live.start
                ? duration(Math.max(0, offset(dateNow, live.start)))
                : "…"}
            </strong>
          )}
          {s?.recording.error && <small>存储异常</small>}
          </div>
        </footer>
        </>
      )}
    </>
  );
}
