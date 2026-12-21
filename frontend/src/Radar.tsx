import { useState } from "react";
import {
  ids,
  type Sample,
  type Target,
  type ID,
  type Geometry,
  type Model,
  type TrackLive,
} from "./types";
import { inRange, signed, describe } from "./playback";
export function Logo() {
  return (
    <svg viewBox="0 0 48 38" fill="currentColor" aria-hidden="true">
      <path d="M1 10Q24 -8 47 10L41 17Q24 4 7 17ZM9 20Q24 8 39 20L33 27Q24 20 15 27ZM17 30Q24 24 31 30L24 38Z" />
    </svg>
  );
}
const scale = 60;
const point = (p: Target) => [p.x_m * scale, -p.y_m * scale];
const polar = (a: number, r: number) => [
  r * Math.sin((a * Math.PI) / 180),
  -r * Math.cos((a * Math.PI) / 180),
];
const arc = (r: number) =>
  "M" + polar(-60, r) + " A" + r + " " + r + " 0 0 1 " + polar(60, r);
type Props = { items: Sample[]; selected: string; choose: (k: string) => void };
function Fan({
  id,
  items,
  selected,
  choose,
  trail,
}: { id: ID; trail: boolean } & Props) {
  const list = items.filter((p) => p.id === id);
  // Keep scale text on its arc, away from targets close to the centre line.
  const ticks = [1, 2, 3, 4, 5, 6].map((n) => {
    const near = list.some(
      ({ target: t }) => Math.abs(t.x_m) < 0.6 && Math.abs(t.y_m - n) < 0.45,
    );
    return polar(near ? -Math.min(50, 58 / n) : 0, n * scale);
  });
  const used = ticks.slice();
  function labelAt(x: number, y: number) {
    const side = x < 0 ? -1 : 1;
    const choices = [
      [38 * side, -14],
      [42 * side, 12],
      [62 * side, -12],
      [-45 * side, -16],
      [65 * side, 10],
    ];
    const label = choices
      .map(([dx, dy]) => [x + dx, y + dy])
      .find(
        ([a, b]) =>
          Math.abs(a) < 350 &&
          !used.some(([u, v]) => Math.abs(a - u) < 46 && Math.abs(b - v) < 30),
      ) ?? [x + side * 36, y - 20];
    used.push(label);
    return label;
  }
  return (
    <div className={"fan " + id}>
      <svg
        viewBox="-370 -409 740 461"
        aria-label={"雷达 " + id + " 局部坐标"}
        role="group"
      >
        <defs>
          <linearGradient id={id} x2="0" y2="1">
            <stop stopColor="currentColor" stopOpacity=".045" />
            <stop offset="1" stopColor="currentColor" stopOpacity=".12" />
          </linearGradient>
        </defs>
        <path
          d={arc(360) + " L0 0Z"}
          fill={"url(#" + id + ")"}
          stroke="currentColor"
          strokeOpacity=".28"
        />
        {[-60, -40, -20, 0, 20, 40, 60].map((a) => {
          const [x, y] = polar(a, 368),
            [tx, ty] = polar(a, 390);
          return (
            <g key={a}>
              {Math.abs(a) < 60 && (
                <line x2={x} y2={y} stroke="#b4bcb8" strokeDasharray="6 6" />
              )}
              <text x={tx} y={ty + 5}>
                {signed(a, 0)}°
              </text>
            </g>
          );
        })}
        {[1, 2, 3, 4, 5, 6].map((n) => (
          <g key={n}>
            <path
              d={arc(n * scale)}
              fill="none"
              stroke="currentColor"
              opacity=".25"
            />
            <text
              className="meters"
              x={ticks[n - 1][0]}
              y={ticks[n - 1][1] + 6}
            >
              {n} m
            </text>
          </g>
        ))}
        <g transform="translate(-16 2) scale(.67)">
          <path
            fill="currentColor"
            d="M1 10Q24 -8 47 10L41 17Q24 4 7 17ZM9 20Q24 8 39 20L33 27Q24 20 15 27ZM17 30Q24 24 31 30L24 38Z"
          />
        </g>
        <text y="49" fontWeight="700">
          {id}
        </text>
        {list.map(({ target, key, path }) => {
          if (!inRange(target)) return null;
          const [x, y] = point(target);
          const [tx, ty] = labelAt(x, y);
          return (
            <g
              key={key}
              className="dot"
              role="button"
              tabIndex={0}
              aria-label={key}
              onKeyDown={(e) => {
                if (e.key === "Enter") choose(key);
              }}
              onClick={() => choose(key)}
            >
              <title>{describe(id, target)}</title>
              {trail &&
                path
                  .slice(1)
                  .map(
                    (p, i) =>
                      inRange(p) &&
                      inRange(path[i]) && (
                        <path
                          key={i}
                          d={"M" + point(path[i]) + " L" + point(p)}
                          stroke="currentColor"
                          strokeWidth="6"
                          strokeLinecap="round"
                          opacity={(0.68 * (i + 1)) / path.length}
                        />
                      ),
                  )}
              {selected === key && (
                <circle
                  cx={x}
                  cy={y}
                  r="16"
                  fill="none"
                  stroke="currentColor"
                  strokeWidth="3"
                />
              )}
              <circle
                cx={x}
                cy={y}
                r="10"
                fill="currentColor"
                stroke="white"
                strokeWidth="2"
              />
              <text x={tx} y={ty} className="label">
                {key}
              </text>
            </g>
          );
        })}
      </svg>
      <span className="legend">
        <b />
        雷达 {id}
      </span>
      {list.some((p) => !inRange(p.target)) && (
        <small>
          {list
            .filter((p) => !inRange(p.target))
            .map((p) => p.key)
            .join("、")}{" "}
          超出范围
        </small>
      )}
    </div>
  );
}
// Both the sectors and their intersection use one isotropic SVG coordinate system.
function Unified({
  items,
  selected,
  choose,
  model,
  trail,
  track,
}: Props & { model: Model; trail: boolean; track?: TrackLive }) {
  const radius = model.range_m * scale;
  const half = model.half_angle_deg;
  const bounds = [[0, 0]];
  const sectors = ids.map((id) => {
    const pose = model.radars[id];
    const x = pose.x_m * scale,
      y = -pose.y_m * scale;
    const start = pose.yaw_deg - half,
      end = pose.yaw_deg + half;
    const at = (a: number) => {
      const [dx, dy] = polar(a, radius);
      return [x + dx, y + dy];
    };
    bounds.push([x, y], at(start), at(end));
    for (let a = Math.ceil(start / 90) * 90; a <= end; a += 90)
      bounds.push(at(a));
    const d =
      "M" +
      [x, y] +
      " L" +
      at(start) +
      " A" +
      radius +
      " " +
      radius +
      " 0 0 1 " +
      at(end) +
      " Z";
    return { id, x, y, d, pose };
  });
  const xs = bounds.map((p) => p[0]),
    ys = bounds.map((p) => p[1]);
  const left = Math.min(...xs) - 49,
    right = Math.max(...xs) + 49,
    top = Math.min(...ys) - 48,
    bottom = Math.max(...ys) + 58;
  const globalPoint = (p: Target) => [
    p.global_x_m! * scale,
    -p.global_y_m! * scale,
  ];
  const onMap = (t: Target) =>
    inRange(t) && t.global_x_m != null && t.global_y_m != null;
  const dots = items.filter((s) => onMap(s.target));
  const occupied = dots.map((s) => globalPoint(s.target));
  function place(x: number, y: number) {
    const sign = x < 0 ? -1 : 1;
    for (const dy of [-15, 12, -38, 34, -60]) {
      for (const dx of [30, 55, -32, -58, 80]) {
        const a = x + dx * sign,
          b = y + dy;
        if (
          a < left + 16 ||
          a > right - 16 ||
          b < top + 16 ||
          b > bottom - 14 ||
          occupied.some(
            ([px, py]) => Math.abs(px - a) < 34 && Math.abs(py - b) < 21,
          )
        )
          continue;
        occupied.push([a, b]);
        return [a, b];
      }
    }
    return [x + 30, y - 10];
  }
  const outside = items.filter((s) => !onMap(s.target)).map((s) => s.key);
  const rings = Array.from(
    {
      length: Math.ceil(
        (radius + Math.max(...sectors.map((s) => Math.hypot(s.x, s.y)))) /
          scale,
      ),
    },
    (_, i) => i + 1,
  );
  const rays = Array.from({ length: 18 }, (_, i) => i * 20 - 160).filter((a) =>
    sectors.some(
      ({ pose }) => Math.abs(((a - pose.yaw_deg + 540) % 360) - 180) <= half,
    ),
  );
  return (
    <div className="unified">
      <div className="space">
        <svg
          role="group"
          aria-label="双雷达统一空间"
          viewBox={[left, top, right - left, bottom - top].join(" ")}
        >
          <defs>
            <clipPath id="union">
              {sectors.map((s) => (
                <path key={s.id} d={s.d} />
              ))}
            </clipPath>
            <clipPath id="areaA">
              <path d={sectors[0].d} />
            </clipPath>
          </defs>
          {sectors.map((s) => (
            <path
              key={s.id}
              className={s.id}
              d={s.d}
              fill="currentColor"
              fillOpacity=".13"
            />
          ))}
          <path
            className="intersection"
            d={sectors[1].d}
            clipPath="url(#areaA)"
            fill="#e5f6ed"
          >
            <title>两路雷达的名义几何重叠区域；紫色菱形为当前跟踪目标估计位置（tooltip显示融合来源/量测）</title>
          </path>
          <g
            clipPath="url(#union)"
            stroke="#99b3aa"
            strokeOpacity=".56"
            fill="none"
            strokeWidth=".85"
          >
            {rings.map((r) => (
              <circle key={r} r={r * scale} />
            ))}
            {rays.map((a) => {
              const [x, y] = polar(a, rings.length * scale);
              return <line key={a} x2={x} y2={y} strokeDasharray="6 6" />;
            })}
          </g>
          {sectors.map((s) => (
            <path
              key={s.id}
              className={s.id}
              d={s.d}
              stroke="currentColor"
              fill="none"
              strokeWidth="1.35"
              strokeOpacity=".83"
            />
          ))}
          {rays.map((a) => {
            const [x, y] = polar(a, radius + 27);
            if (
              x < left + 20 ||
              x > right - 20 ||
              y < top + 14 ||
              y > bottom - 16
            )
              return null;
            occupied.push([x, y]);
            return (
              <text key={a} x={x} y={y + 4}>
                {signed(a, 0)}°
              </text>
            );
          })}
          {rings.map((n) => {
            const dir = rays.includes(0)
              ? 0
              : rays[Math.floor(rays.length / 2)];
            const [x, y] = polar(dir, n * scale);
            if (
              x < left + 18 ||
              x > right - 18 ||
              y < top + 14 ||
              y > bottom - 14 ||
              occupied.some(
                ([u, v]) => Math.abs(u - x) < 25 && Math.abs(v - y) < 17,
              )
            )
              return null;
            occupied.push([x, y]);
            return (
              <text className="ruler" key={n} x={x} y={y + 5}>
                {n} m
              </text>
            );
          })}
          <circle r="1.1" fill="#171717" />
          {sectors.map(({ id, x, y, pose }) => {
            const dx = id === "A" ? -32 : 32;
            occupied.push([x + dx, y + 35]);
            return (
              <g key={id} className={id}>
                <title>
                  {"雷达 " +
                    id +
                    " · X " +
                    pose.x_m.toFixed(3) +
                    " m · Y " +
                    pose.y_m.toFixed(3) +
                    " m · 偏角 " +
                    pose.yaw_deg +
                    "°"}
                </title>
                <path
                  d={"M" + [x, y] + " l" + [dx, 23]}
                  stroke="currentColor"
                  fill="none"
                />
                <circle
                  data-origin={id}
                  cx={x}
                  cy={y}
                  r="2.2"
                  fill="currentColor"
                />
                <text className="source" x={x + dx} y={y + 42}>
                  {id}
                </text>
              </g>
            );
          })}
          {dots.map(({ key, target, path, id }) => {
            const [x, y] = globalPoint(target),
              [tx, ty] = place(x, y);
            const ring = id === "B";
            return (
              <g
                key={key}
                className={"dot " + id}
                role="button"
                tabIndex={0}
                aria-label={key}
                onClick={() => choose(key)}
                onKeyDown={(e) => {
                  if (e.key === "Enter") choose(key);
                }}
              >
                <title>{describe(id, target)}</title>
                {trail &&
                  path
                    .slice(1)
                    .map(
                      (t, i) =>
                        onMap(t) &&
                        onMap(path[i]) && (
                          <path
                            key={i}
                            d={
                              "M" + globalPoint(path[i]) + " L" + globalPoint(t)
                            }
                            stroke="currentColor"
                            strokeWidth="4"
                            opacity={((i + 1) / path.length) * 0.58}
                            strokeLinecap="round"
                          />
                        ),
                    )}
                {selected === key && (
                  <circle
                    cx={x}
                    cy={y}
                    r="15"
                    stroke="currentColor"
                    fill="none"
                    strokeWidth="2"
                  />
                )}
                <circle
                  data-target={key}
                  cx={x}
                  cy={y}
                  r={ring ? 9 : 6}
                  stroke={ring ? "currentColor" : "white"}
                  fill={ring ? "none" : "currentColor"}
                  strokeWidth={ring ? 3 : 1.5}
                />
                <line
                  x1={x + (tx - x) * 0.35}
                  y1={y + (ty - y) * 0.35}
                  x2={tx}
                  y2={ty}
                  stroke="currentColor"
                  opacity=".55"
                />
                <text className="source" x={tx} y={ty + 5}>
                  {key}
                </text>
              </g>
            );
          })}
          {(() => {
            const latest = track?.latest;
            const list = (latest?.tracks?.length ? latest.tracks : latest ? [latest] : []).filter(
              (tr) =>
                tr.initialized &&
                tr.x_m != null &&
                tr.y_m != null &&
                Number.isFinite(tr.x_m) &&
                Number.isFinite(tr.y_m),
            );
            return list.map((tr, index) => {
              const fx = tr.x_m! * scale,
                fy = -tr.y_m! * scale;
              const [tx, ty] = place(fx, fy);
              const used = new Set(tr.used_radars ?? []);
              const dual = used.has("A") && used.has("B");
              const engine = tr.details?.engine ?? tr.algorithm;
              const suffix = tr.track_id != null ? " #" + tr.track_id : "";
              const isPrimary =
                !latest?.tracks?.length || tr.track_id === latest.track_id;
              const role = isPrimary ? "当前跟踪目标" : "候选目标";
              const fusion = dual ? "A+B融合" : "单雷达";
              const label = role + suffix + " · " + fusion;
              return (
                <g
                  key={tr.track_id ?? "primary-" + index}
                  className={"fusion " + tr.status}
                  data-fused="true"
                  data-primary={isPrimary || undefined}
                  data-track-id={tr.track_id ?? undefined}
                  aria-label={label}
                >
                  <title>
                    {role +
                      suffix +
                      "（跟踪器估计）" +
                      " · X " +
                      tr.x_m!.toFixed(3) +
                      " m · Y " +
                      tr.y_m!.toFixed(3) +
                      " m · 速度 " +
                      (tr.speed_m_s ?? 0).toFixed(3) +
                      " m/s · 预测 " +
                      (tr.predicted_x_m != null
                        ? tr.predicted_x_m.toFixed(3)
                        : "-") +
                      ", " +
                      (tr.predicted_y_m != null
                        ? tr.predicted_y_m.toFixed(3)
                        : "-") +
                      " m · 融合来源 " +
                      (tr.used_radars?.join("+") || "无新观测") +
                      " · 量测 " +
                      (tr.used_measurements ?? 0) +
                      " · 算法 " +
                      engine +
                      " · 模式 " +
                      (track?.target_mode ?? "single") +
                      " · 航迹 " +
                      (tr.track_id ?? "primary") +
                      (tr.status === "coasting" ? " · 预测滑行" : "")}
                  </title>
                  <circle
                    cx={fx}
                    cy={fy}
                    r="15"
                    fill="white"
                    fillOpacity=".88"
                    stroke="#6d4ee8"
                    strokeWidth="1.5"
                    strokeDasharray={tr.status === "coasting" ? "4 3" : undefined}
                  />
                  <rect
                    x={fx - 6.5}
                    y={fy - 6.5}
                    width="13"
                    height="13"
                    transform={"rotate(45 " + fx + " " + fy + ")"}
                    fill="#6d4ee8"
                    stroke="white"
                    strokeWidth="2"
                  />
                  <circle cx={fx} cy={fy} r="2" fill="white" />
                  <line
                    x1={fx + (tx - fx) * 0.45}
                    y1={fy + (ty - fy) * 0.45}
                    x2={tx}
                    y2={ty}
                    stroke="#6d4ee8"
                    opacity=".6"
                  />
                  <text className="fusion-label" x={tx} y={ty + 5}>
                    {label}
                  </text>
                </g>
              );
            });
          })()}
        </svg>
      </div>
      <div className="spaceKey">
        <span className="A">雷达 A</span>
        <span className="B">雷达 B</span>
        <span className="geometryKey" title="仅表示探测扇区交集，不代表目标融合">几何重叠</span>
        <span
          className="fusionKey"
          title="紫色菱形=当前跟踪目标估计位置；tooltip仍显示融合来源/量测数/算法。双雷达同帧参与标 A+B融合，仅单路标 单雷达；多目标模式的其余航迹标候选目标 #ID"
        >
          当前跟踪目标
        </span>
        <span>中心距 {+(model.center_distance_m * 1000).toFixed(2)} mm</span>
      </div>
      {outside.length > 0 && <small>{outside.join("、")} 超出显示范围</small>}
    </div>
  );
}

export default function Radar(
  props: Props & {
    model?: Geometry;
    legacy: boolean;
    view: string;
    setView: (v: string) => void;
    track?: TrackLive;
  },
) {
  const { model, legacy, view: visible, setView: set } = props;
  const [trail, toggle] = useState(true);
  return (
    <section className="radar">
      <div className="heading">
        <h2>双雷达分布</h2>
        <span className="model">LD2450</span>
        <select
          className="compact"
          aria-label="雷达视图"
          value={visible}
          onChange={(e) => {
            props.choose("");
            set(e.target.value);
          }}
        >
          <option value="">双雷达</option>
          <option value="A">雷达 A</option>
          <option value="B">雷达 B</option>
        </select>
        <label>
          轨迹{" "}
          <button
            role="switch"
            aria-checked={trail}
            onClick={() => toggle(!trail)}
          />
        </label>
      </div>
      {legacy && <div className="legacy">缺少历史标定参数 · 局部坐标</div>}
      {!visible && model?.enabled ? (
        <Unified {...props} model={model} trail={trail} />
      ) : (
        <div className={"fans " + (visible ? "single" : "")}>
          {ids
            .filter((id) => !visible || id === visible)
            .map((id) => (
              <Fan {...props} id={id} key={id} trail={trail} />
            ))}
        </div>
      )}
    </section>
  );
}
