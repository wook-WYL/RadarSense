import { lazy, Suspense, useEffect, useState, useRef } from "react";
import Monitor from "./Monitor";
import { Logo } from "./Radar";
import * as api from "./api";
import { time, day } from "./playback";
import type { Selection, Session, Experiment } from "./types";
const Analytics = lazy(() => import("./Analytics"));
export function Selector({ list, sid, select }: Selection) {
  return (
    <select
      title={sid || "暂无实验"}
      aria-label="实验会话"
      value={sid}
      onChange={(e) => select(e.target.value)}
      disabled={!list.length}
    >
      {!list.length && <option value="">暂无实验</option>}
      {list.map((m, i) => (
        <option value={m.session_id} key={m.session_id}>
          实验 {String(list.length - i).padStart(2, "0")} · {day(m.start_ns)}{" "}
          {time(m.start_ns).slice(0, 5)}
        </option>
      ))}
    </select>
  );
}
function route() {
  return {
    analytics: location.pathname === "/analytics",
    replay: new URLSearchParams(location.search).has("replay"),
  };
}
export default function App() {
  const [{ analytics, replay }, setRoute] = useState(route);
  const [sid, setSid] = useState(sessionStorage.sid || "");
  const [list, setList] = useState<Session[]>([]);
  const [data, setData] = useState<Experiment>();
  const [message, msg] = useState("");
  const [ms, setMs] = useState(Number(sessionStorage.position || 0)),
    [playing, play] = useState(false),
    [rate, speed] = useState(1),
    [loop, repeat] = useState(false);
  const position = useRef(ms);
  position.current = ms;
  const need = analytics || replay;
  const exp = data?.meta.session_id === sid ? data : undefined;
  function select(id: string) {
    if (id !== sid) {
      play(false);
      setMs(0);
      sessionStorage.position = "0";
      sessionStorage.sid = id;
      setSid(id);
      setData(undefined);
    }
  }
  function nav(a: boolean, r: boolean) {
    if (a === analytics && r === replay) return;
    history.pushState(
      {},
      "",
      (a ? "/analytics" : "/") + (r ? "?replay=1" : ""),
    );
    play(false);
    setRoute(route());
  }
  useEffect(() => {
    function back() {
      play(false);
      setRoute(route());
    }
    window.addEventListener("popstate", back);
    return () => window.removeEventListener("popstate", back);
  }, []);
  useEffect(() => {
    if (!need) return;
    const c = new AbortController();
    msg("加载实验…");
    async function load() {
      try {
        const items = await api.sessions(c.signal);
        if (c.signal.aborted) return;
        setList(items);
        const id =
          items.find((m) => m.session_id === sid)?.session_id ||
          items[0]?.session_id ||
          "";
        if (id !== sid) {
          select(id);
          return;
        }
        if (id) {
          const d = await api.experiment(id, c.signal);
          if (c.signal.aborted) return;
          setData(d);
          setMs((v) => Math.min(d.duration, v));
        }
        msg("");
      } catch (e) {
        if (!c.signal.aborted) msg((e as Error).message + "，请刷新重试");
      }
    }
    load();
    return () => c.abort();
  }, [need, sid, analytics]);
  useEffect(() => {
    if (!playing || !exp || !exp.duration) return;
    const t = performance.now(),
      origin = ms;
    let handle = 0;
    function tick(now: number) {
      const next = origin + Math.max(0, now - t) * rate;
      if (next >= exp!.duration && !loop) {
        play(false);
        setMs(exp!.duration);
        return;
      }
      setMs(next % exp!.duration);
      handle = requestAnimationFrame(tick);
    }
    handle = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(handle);
  }, [playing, exp, rate, loop]);
  useEffect(() => {
    if (!playing) sessionStorage.position = String(ms);
  }, [playing, ms]);
  useEffect(() => {
    const save = () => {
      sessionStorage.position = String(position.current);
    };
    window.addEventListener("pagehide", save);
    return () => window.removeEventListener("pagehide", save);
  }, []);
  const selection = { sid, list, select };
  return (
    <>
      <header>
        <div className="brand">
          <Logo />
          RadarSense
        </div>
        <nav>
          {["实时监测", "实验分析"].map((label, i) => (
            <button
              key={label}
              aria-pressed={analytics === !!i}
              onClick={() => nav(!!i, replay)}
            >
              {label}
            </button>
          ))}
        </nav>
        <nav className="modes">
          {["Live", "Replay"].map((label, i) => (
            <button
              key={label}
              aria-pressed={replay === !!i}
              onClick={() => nav(analytics, !!i)}
            >
              {label}
            </button>
          ))}
        </nav>
      </header>
      {need && (message || exp?.limited) && (
        <aside>
          {message || "超长实验仅载入前 30,000 帧，完整记录请导出 CSV"}
        </aside>
      )}
      {analytics ? (
        <Suspense fallback={<div className="empty">加载分析图表…</div>}>
          <Analytics
            key={sid}
            exp={exp}
            selection={selection}
            enter={() => nav(false, true)}
          />
        </Suspense>
      ) : (
        <Monitor
          key={replay ? "replay" + sid : "live"}
          replay={replay}
          exp={exp}
          selection={selection}
          player={{
            ms,
            seek: (n) => {
              play(false);
              setMs(n);
            },
            playing,
            play,
            rate,
            speed,
            loop,
            repeat,
          }}
        />
      )}
    </>
  );
}
