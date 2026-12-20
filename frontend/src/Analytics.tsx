import { useEffect, useRef, useState } from "react";
import { Download, Play } from "lucide-react";
import * as echarts from "echarts/core";
import { LineChart } from "echarts/charts";
import {
  GridComponent,
  TooltipComponent,
  LegendComponent,
  DataZoomComponent,
  MarkLineComponent,
  MarkPointComponent,
} from "echarts/components";
import { CanvasRenderer } from "echarts/renderers";
import {
  ids,
  type Experiment,
  type Selection,
  type Photo,
  type Target,
} from "./types";
import { continuous, day, duration, offset, time } from "./playback";
import { csv, image } from "./api";
import { Selector } from "./App";
import { Picture } from "./Monitor";
echarts.use([
  LineChart,
  GridComponent,
  TooltipComponent,
  LegendComponent,
  DataZoomComponent,
  MarkLineComponent,
  MarkPointComponent,
  CanvasRenderer,
]);
const labels = ["距离变化", "速度变化", "角度变化", "二维轨迹"];
const states = {
  finished: "已结束",
  interrupted: "已中断",
  error: "异常",
  recording: "记录中",
};
const trigger = (p: Photo) =>
  p.trigger_type === "manual" ? "手动抓拍" : p.trigger_type;
function Chart({ exp, photo }: { exp?: Experiment; photo?: Photo }) {
  const [kind, setKind] = useState(0),
    [radar, setRadar] = useState(""),
    [slot, setSlot] = useState(0);
  const box = useRef<HTMLDivElement>(null);
  const xy = kind === 3;
  const unified = xy && exp?.meta.geometry?.enabled;
  useEffect(() => {
    if (!box.current || !exp) return;
    const chart = echarts.init(box.current);
    const unit = ["m", "m/s", "°", "m"][kind];
    const focus = photo
      ? offset(photo.timestamp, exp.meta.start_ns) / 1000
      : null;
    const series = [];
    let width = 0.5,
      low = 0,
      high = 0.5;
    for (const id of ids) {
      if (radar && id !== radar) continue;
      const frames = exp.frames.filter((f) => f.radar_id === id);
      for (const n of [1, 2, 3]) {
        if (slot && n !== slot) continue;
        const data: ([number, number, number] | null)[] = [];
        let prev: Target | undefined,
          prevMs = 0,
          closest: number[] | undefined;
        for (const f of frames) {
          const t = f.targets.find((t) => t.valid && t.slot === n);
          const ms = offset(f.timestamp_ns, exp.meta.start_ns);
          if (prev && (!t || !continuous(prev, t, ms - prevMs)))
            data.push(null);
          prev = t;
          prevMs = ms;
          if (!t) continue;
          const x = unified ? t.global_x_m : t.x_m,
            y = unified ? t.global_y_m : t.y_m;
          if (x == null || y == null) {
            data.push(null);
            prev = undefined;
            continue;
          }
          const v = [t.distance_m, t.speed_m_s, t.angle_deg, y][kind];
          const point: [number, number, number] = [
            xy ? x : ms / 1000,
            v,
            ms / 1000,
          ];
          data.push(point);
          if (
            focus !== null &&
            Math.abs(ms / 1000 - focus) < 0.3 &&
            (!closest ||
              Math.abs(ms / 1000 - focus) < Math.abs(closest[2] - focus))
          )
            closest = point;
          if (xy) {
            width = Math.max(width, Math.abs(x));
            low = Math.min(low, y);
            high = Math.max(high, y);
          }
        }
        if (!data.length) continue;
        series.push({
          type: "line",
          name: id + n,
          color: id === "A" ? "#15805D" : "#C38C20",
          data,
          showSymbol: xy || data.length < 3,
          symbol: "circle",
          symbolSize: xy ? 4 : 7,
          connectNulls: false,
          encode: { x: 0, y: 1 },
          lineStyle: { type: ["solid", "dashed", "dotted"][n - 1], width: 2.6 },
          markLine:
            focus !== null && !xy
              ? {
                  silent: true,
                  symbol: "none",
                  label: { show: false },
                  lineStyle: { color: "#535353" },
                  data: [{ xAxis: focus }],
                }
              : undefined,
          markPoint: closest
            ? {
                symbol: "circle",
                symbolSize: 13,
                data: [{ coord: closest.slice(0, 2) }],
                itemStyle: { borderColor: "white", borderWidth: 2 },
              }
            : undefined,
        });
      }
    }
    const grid = { left: 88, right: 38, top: 46, bottom: 44 };
    function axes() {
      const ratio =
        Math.max(1, chart.getWidth() - grid.left - grid.right) /
        Math.max(1, chart.getHeight() - grid.top - grid.bottom);
      const half = Math.max(width / ratio, (high - low) / 2) * 1.1;
      const middle = (high + low) / 2;
      return {
        xAxis: {
          type: "value",
          min: xy ? -half * ratio : 0,
          max: xy ? half * ratio : Math.max(0.01, exp!.duration / 1000),
          axisLabel: {
            formatter: (v: number) =>
              +v.toFixed(xy ? 2 : 1) + (xy ? " m" : " s"),
            fontSize: 15,
            hideOverlap: true,
          },
          splitLine: { show: xy },
        },
        yAxis: {
          type: "value",
          min: xy ? middle - half : undefined,
          max: xy ? middle + half : undefined,
          axisLabel: {
            formatter: (v: number) => +v.toFixed(2) + " " + unit,
            fontSize: 15,
            hideOverlap: true,
          },
          splitLine: { lineStyle: { color: "#e5e7eb" } },
        },
      };
    }
    chart.setOption({
      animation: false,
      grid,
      ...axes(),
      textStyle: { fontFamily: "system-ui", fontSize: 14, color: "#333" },
      legend: {
        top: 0,
        textStyle: { fontSize: 16 },
        itemGap: 14,
        type: "scroll",
        left: 12,
        right: 18,
        icon: "roundRect",
        itemHeight: 11,
        itemWidth: 20,
      },
      tooltip: {
        trigger: xy ? "item" : "axis",
        confine: true,
        axisPointer: { type: "cross" },
        formatter: (args: any) => {
          const points = (Array.isArray(args) ? args : [args]).filter((a) =>
            Array.isArray(a.data),
          );
          return points
            .map(
              (a) =>
                a.marker +
                " " +
                a.seriesName +
                "　" +
                a.data[2].toFixed(2) +
                " s　" +
                (xy ? "X " + a.data[0].toFixed(2) + " m　Y " : "") +
                a.data[1].toFixed(2) +
                " " +
                unit,
            )
            .join("<br>");
        },
      },
      dataZoom: xy
        ? []
        : [{ type: "inside", filterMode: "none", xAxisIndex: 0 }],
      series,
      graphic: series.length
        ? []
        : [
            {
              type: "text",
              left: "center",
              top: "middle",
              style: {
                text: "当前范围无目标数据",
                fill: "#737373",
                fontSize: 16,
              },
            },
          ],
    });
    const observer = new ResizeObserver(() => {
      chart.resize();
      if (xy) chart.setOption(axes());
    });
    observer.observe(box.current);
    return () => {
      observer.disconnect();
      chart.dispose();
    };
  }, [exp, kind, radar, slot, photo]);
  return (
    <section className="chart">
      <div className="heading">
        <select
          className="chartTitle"
          aria-label="图表类型"
          value={kind}
          onChange={(e) => setKind(+e.target.value)}
        >
          {labels.map((l, i) => (
            <option key={l} value={i}>
              {l}
            </option>
          ))}
        </select>
        <span className="basis">
          {exp && !exp.meta.geometry
            ? "缺少历史标定参数 · 局部坐标"
            : xy
              ? unified
                ? "全局坐标"
                : "局部坐标"
              : kind === 1
                ? "原始径向速度"
                : "局部测量"}
        </span>
        <select
          aria-label="来源"
          value={radar}
          onChange={(e) => setRadar(e.target.value)}
        >
          <option value="">全部雷达</option>
          <option value="A">雷达 A</option>
          <option value="B">雷达 B</option>
        </select>
        <select
          aria-label="槽位"
          value={slot}
          onChange={(e) => setSlot(+e.target.value)}
        >
          <option value="0">全部槽位</option>
          {[1, 2, 3].map((n) => (
            <option key={n} value={n}>
              槽位 {n}
            </option>
          ))}
        </select>
      </div>
      {exp ? (
        <div ref={box} className="plot" />
      ) : (
        <div className="empty">暂无实验数据</div>
      )}
    </section>
  );
}
export default function Analytics({
  exp,
  selection,
  enter,
}: {
  exp?: Experiment;
  selection: Selection;
  enter: () => void;
}) {
  const [index, set] = useState(0);
  const meta = exp?.meta,
    photos = exp?.photos ?? [],
    pic = photos[index];
  const metrics = [
    exp && duration(exp.duration),
    ...ids.map((id) => exp?.frames.filter((f) => f.radar_id === id).length),
    exp && photos.length,
  ];
  useEffect(() => {
    document
      .getElementById("photo" + index)
      ?.scrollIntoView({ block: "nearest" });
  }, [index]);
  return (
    <main className="analytics">
      <div className="tools">
        <Selector {...selection} />
        {meta && (
          <span title={meta.session_id}>
            {day(meta.start_ns)}　{time(meta.start_ns)}　{states[meta.state]}
          </span>
        )}
        <a
          role="button"
          aria-disabled={!meta}
          href={meta ? csv(selection.sid) : undefined}
        >
          <Download />
          导出 CSV
        </a>
        <button disabled={!meta} className="primary" onClick={enter}>
          <Play fill="currentColor" />
          进入回放
        </button>
      </div>
      <section className="metrics">
        {["实验时长", "雷达 A 有效帧数", "雷达 B 有效帧数", "抓拍数量"].map(
          (name, i) => (
            <div key={name}>
              {name}
              <strong>{metrics[i] ?? "—"}</strong>
            </div>
          ),
        )}
      </section>
      <Chart exp={exp} photo={pic} />
      <section className="history">
        <div className="heading">
          <h2>抓拍记录</h2>
        </div>
        <div className="scroll">
          <table>
            <thead>
              <tr>
                <th>抓拍时间</th>
                <th>触发方式</th>
                <th>图片分辨率</th>
                <th>操作</th>
              </tr>
            </thead>
            <tbody>
              {photos.map((p, i) => (
                <tr
                  id={"photo" + i}
                  key={p.capture_id}
                  aria-selected={index === i}
                  onClick={() => set(i)}
                >
                  <td>{time(p.timestamp)}</td>
                  <td>{trigger(p)}</td>
                  <td>{p.resolution.join(" × ")}</td>
                  <td>
                    <button>查看</button>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
          {!pic && <div className="empty">暂无抓拍记录</div>}
        </div>
      </section>
      <section className="review">
        <div className="heading">
          <h2>抓拍复核</h2>
          {pic && <span>{time(pic.timestamp)}</span>}
        </div>
        <Picture src={pic && image(pic)} empty="暂无抓拍照片" />
        {pic && (
          <div className="details">
            <span>{trigger(pic)}</span>
            <span>{pic.resolution.join(" × ")}</span>
            <span>
              {index + 1} / {photos.length}
            </span>
          </div>
        )}
        <div className="actions">
          <button disabled={!index} onClick={() => set(index - 1)}>
            上一张
          </button>
          <button
            disabled={index + 1 >= photos.length}
            onClick={() => set(index + 1)}
          >
            下一张
          </button>
        </div>
      </section>
    </main>
  );
}
