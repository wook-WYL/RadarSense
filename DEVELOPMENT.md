# RadarSense 开发与二次开发文档

> 更新：2026-12-20，适用 `feature/raspberry-pi-integration` 当前进度。本文替代原 P5-A 版开发说明中已过时的“云台未实现 / 旧安装几何 / 无跟踪”等内容。配套文档：[README](./README.md)、[用户手册](./USER_GUIDE.md)、[云台串口与自动识别](./docs/gimbal_serial.md)、[可插拔跟踪 B/D](./docs/tracking.md)、[实物部署与标定](./docs/DEPLOYMENT_AND_CALIBRATION.md)、[跟踪方案对比评估](./RADARSENSE_TRACKING_SCHEME_ANALYSIS.md)。阶段一历史快照 [RADARSENSE_PROJECT_ASSESSMENT.md](./RADARSENSE_PROJECT_ASSESSMENT.md) 中“云台未实现/旧几何”只代表当时基线。

## 1. 当前架构与技术栈

```text
LD2450 A/B ─> backend.radar: Radar 线程（pyserial/解析/坐标仅局部）
                   └─> Store.receive: project→全局坐标/时间戳/记录/latest
H65 USB ───> backend.camera: Worker 线程 V4L2 采集、JPEG 缓存
                                      │
FastAPI backend.main.create_app/lifespan: 装配/管理所有线程与路由
  ├─ HTTP/WS（原监测、快照、视频、抓拍、记录/回放/导出）
  ├─ /api/geometry ─ backend.geometry（MATLAB v4.2 基准/前端面原点）
  ├─ /api/gimbal/* ─ GimbalService（独立线程）─ SerialTransport/LoopbackTransport ─ MCU/舵机虚拟/真实
  │                    └─ backend.serial_detect（Linux USB 串口元数据排序/排除/歧义保护）
  └─ /api/tracking/* ─ TrackingService（独立线程/10Hz 聚合雷达最新帧）
                       └─ AlgorithmRegistry ─ B:CVKalmanTracker / D:RadialSpeedCVKalman（纯 NumPy）
back.root/frontend/dist ── FastAPI 静态托管 React 前端
```

- 运行环境：树莓派 5 Debian 12 ARM64；当前 venv `~/.venvs/radarsense` 实际 Python **3.13.5**（旧部署目标 3.11；README 原写 3.11，实际版本以 `python --version` 为准）。`requirements.txt` 精确版本：fastapi 0.168.3、uvicorn 0.58.0、websockets 17.4、pyserial 3.5、numpy 2.4.6、opencv-python-headless 5.1.0.95、PyYAML 6.0.5。`pip check` 通过。
- 前端：React 19.3.1、TypeScript 5.9.3、Vite 7.3.8、ECharts 6.1.0、lossless-json、lucide-react；当前 Node v20.19.2/npm 9.2.0 可 `npm run check`、`npm run build`（Vite 支持 ^20.19.0 或 >=22.12.0；旧文档的推荐22.22不是硬限制）。
- 无硬件测试框架：Python 标准库 `unittest`（`tests/`），不要求 pytest；当前 **35 项通过**。

## 2. 目录与文件职责

| 文件/目录 | 职责/入口 |
|---|---|
| `backend/main.py` | `CONFIG` 读取（`RADARSENSE_CONFIG`/根 `config.yaml`）、`geometry(cfg)`、`create_app`、lifespan 排他锁/创建 Store/Camera/Radar/GimbalService/TrackingService 并启动/停止、所有 HTTP/WS 路由、静态 dist |
| `backend/radar.py` | LD2450 符号位 decode、30B `parse`、`Parser.feed` 流式重同步、`Worker` 异常/状态、`Radar.acquire` 实际 pyserial 读、发布 latest/写 Store |
| `backend/camera.py` | `Camera(Worker)`：OpenCV V4L2 请求格式/分辨率/缓冲、连续采集、`fresh/jpeg`（年龄<1s、编码锁、共享缓存） |
| `backend/geometry.py` | `geometry(config)` 校验并返回有效几何模型；`project(target,pose)` 局部→全局；支持 `origin_mode: front_center`（MATLAB 基准）、可选宽度/`reference`；默认/旧 `center` 保持兼容 |
| `backend/storage.py` | `Store`：sessions `metadata/frames/events`、恢复 recording→interrupted、开始/停止/事件/抓拍、`receive` 在锁外投影后锁内时间戳落盘、`latest` 由雷达各自发布；CSV export |
| `backend/gimbal.py` | 纯协议/控制：CRC-16/CCITT-FALSE、帧编解码、PAN_SET/STOP/ACK、`FrameStreamParser`、`GimbalConfig`、`controller_step`（270°/限幅/180°/s/PWM理论）、`VirtualServo`、`CV…` 无关；不依赖 pyserial/FastAPI |
| `backend/gimbal_service.py` | `GimbalService` 线程：自动检测/重连/目标租约/限速发 PAN_SET/ACK 校验重试/STOP；`SerialTransport`（pyserial+DTR/RTS+**物理掉线健康检查**）、`LoopbackTransport` |
| `backend/serial_detect.py` | Linux 自动识别：`/dev/ttyUSB*`/`ttyACM*` + by-id/by-path、udevadm/sysfs、硬排除 radar ports、hints 加分、多数候选歧义不猜；只读不打开不写 |
| `backend/tracking/models.py` | `Observation`（全局 x/y m、雷达原点、径向速度 m/s、slot/time）与 `TrackResult`（状态/位置/速度/方差/预测/details），纯数据 |
| `backend/tracking/base.py` | `TrackerAlgorithm` Protocol（`algorithm_id/reset/update(obs,dt_s)/predict(lead_s)`）与错误类型 |
| `backend/tracking/registry.py` | `AlgorithmRegistry`（normalize/register/create/names）、`default_registry()` 注册 B/D |
| `backend/tracking/kalman.py` | `CVKalmanConfig`、`RadialSpeedConfig`、B `CVKalmanTracker`、D `RadialSpeedCVKalman`；只依赖 NumPy/dataclass，不 import 框架 |
| `backend/tracking/service.py` | `TrackingService` 适配层：`TrackingServiceConfig`、`status/set_algorithm/reset`、线程轮询 radar.latest→全局 Observation→按 `rate_hz` 调算法、统计/错误、不碰串口/云台 |
| `backend/tracking/__init__.py` | 导出数据模型/协议/注册表/算法/服务 |
| `config.yaml` | 所有部署/几何/相机/云台/跟踪/存储参数（详见配置文件注释）；当前默认几何 MATLAB 推荐名义基准，gimbal enabled true/auto，tracking enabled true/algorithm B |
| `start.sh`, `install.sh`, `requirements.txt` | 启动（venv python -B -m backend.main）、准备 venv/pip check、依赖固定 |
| `tests/` | `test_geometry.py`、`test_gimbal.py`、`test_gimbal_pty.py`（PTY 真实 pyserial 虚拟 MCU+**物理路径消失掉线回归**）、`test_serial_detect.py`、`test_tracking.py` |
| `frontend/src/` | `api.ts` 相对 `/api`+lossless-json 保 ns、`Monitor.tsx` useLive 每2s `/api/status` 并渲染底栏设备状态、`Radar.tsx` 几何扇区、`playback.ts` 短槽位轨迹、Analytics/App/style；没有跟踪/云台控制面板（只用 API/状态栏） |
| `docs/` | `gimbal_serial.md` 云台/自动识别/接口；`tracking.md` B/D/注册替换；`DEPLOYMENT_AND_CALIBRATION.md` 雷达/相机/云台实物标定；根 `RADARSENSE_TRACKING_SCHEME_ANALYSIS.md` 方案对比评估 |

## 3. 启动、配置与当前运行状态

- `bash start.sh` → `$RADARSENSE_VENV` 默认 `$HOME/.venvs/radarsense` 的 python `-B -m backend.main`；入口读取 `RADARSENSE_CONFIG` 或根 `config.yaml`（完整配置，不做局部合并）。
- `server.host: 0.0.0.0`、`port: 8100`。这修复了旧配置写死 `192.168.77.221` 在 DHCP 后 `could not bind` 的问题；有线 IP 当前 `192.168.137.191`。接口无认证，`0.0.0.0` 同时暴露到有线/无线接口，仅可信网络或防火墙/改回指定有线地址。
- lifespan 对工程根目录 `os.open` + `fcntl.flock(LOCK_EX|LOCK_NB)`，同项目根不能双进程。随后创建 `Store(ROOT/cfg["storage"]["directory"], model)`、`Camera`、每个 `Radar`（A/B）、`GimbalService`（enabled 时启动）、`TrackingService`（enabled且 geometry 有效/runnable 时启动）。退出时 `stop_event.set`→依次 `join(12)`→若在记录 `store.stop`→关 fd。Gimbal 线程在退出/send STOP 后关闭；Tracking 线程无硬件/算法异常只写 status 不崩采集。
- 实际配置摘要（完整见 `config.yaml`）：
  - `geometry.enabled:true, layout:horizontal, reference:matlab-v4.2-recommended, origin_mode:front_center, radar_a_length_m:.044, radar_b_length_m:.044, radar_a_width_m/b_width_m:.015, gap_m:.389350298581, center_distance_m:.425, yaw_a_deg:31.25, yaw_b_deg:-31.25, offset_a_y_m/offset_b_y_m:.00625, offset_x=0.,`, `range_m=6, half_angle_deg=60`（range/FOV为名义显示，不用于检测硬切）。
  - `gimbal.enabled:true, port:auto, baudrate:115200, loopback:false, detect_interval_s:2.0, port_hints:[], control_hz:10, ack_timeout_ms:120, ack_retries:1, target_timeout_ms:1000, servo_travel_deg:270, center_travel_deg:135, bearing_range_deg:[-135,135], direction:1, pwm_min_us:500, pwm_max_us:2500, max_rate_deg_s:180, initial_travel_deg:135, lookahead_s:.18, ttl_ms:350, release_dtr:true, release_rts:true, boot_delay_s:1.5`。
  - `tracking.enabled:true, algorithm:B, rate_hz:10.0, poll_hz:50.0, max_frame_age_s:.5, lookahead_s:.18, process_accel_std_m_s2:.3, measurement_std_m:.055, gate_chi2:13.816, fusion_radius_m:.35, init_velocity_std_m_s:.9, init_focus_x_m:0, init_focus_y_m:3.0, max_missed_frames:10`; `radial_speed.enabled:true, measurement_std_m_s:.10, gate_chi2:9.0, min_range_m:.2, max_abs_m_s:10.0`（D用，占位未标定）。
  - `server.host` 之外的旧 IP 只存在于历史/外部示例文档时不要照抄，以 `config.yaml` 为准。`radars[*].port`/`camera.device` 仍是示例路径，实物接入时按标定文档更新（当前无设备）。
- 当前运行服务（若有）地址 `http://192.168.137.191:8100`，`GET /api/health` 可查 PID；**重新启动后才能加载新代码/配置**。服务残留旧进程（PID 会变）可在修好/提交后重启核对。

## 4. 数据流、线程与锁

- 每雷达一个 daemon 线程，`Parser` 实例每次 `acquire` 重建；`serial.Serial(port,baud,timeout=.2,exclusive=True)`，线程读1..4096 bytes→解析→每帧 `frame.update(radar_id,frame_id)`→`Store.receive`。`Store.receive` 先在锁外 `project` 每个 target 补全局字段，再拿 `Store.lock` 写 `timestamp_ns=time.time_ns()`、`relative_time_ms=(monotonic_ns-origin)/1e6`、可写 JSONL 并 `meta.frames++`。返回后 `Radar.lock` 下更新 latest/info。
- `Radar.status()`：`Worker.times` deque≤60、state/fps/age；age≥2s 且 state connected→error/stale；Worker 异常 `OSError→disconnected`，其他→error，清空 times，等待约1s 重试；`acquire` 超过2s无有效帧抛 ValueError；相机 `acquire` 失败每约1s重试，`Camera.jpeg` 编码锁+新鲜度<1s。
- WebSocket `/ws/radar` 每连接独立 `seen`，循环每个雷达 latest 在新 frame_id 且 state=connected 时 `wait_for(send_json,2)`，每约15ms 收客户端断开；HTTP 使用原 FastAPI 线程池。前端 `useLive` 每2s拉 `/api/status` 与 `/api/recording/status`，WS 帧缓冲100/2.5s仅实时显示；replay 走分页历史。**不要把长计算/串口等待放进采集/Store锁/WS循环**。
- 云台 `GimbalService` 独立线程（10Hz）：维护 `_transport`、`_parser`、`_ctrl`、目标 bearing 租约、统计。每轮先 `SerialTransport.check_health()`（Linux：配置路径存在、fd fstat有效、保存的 `(st_dev,st_ino,st_rdev)` 与当前节点一致、`in_waiting` ioctl 不抛异常）；失败→`_drop_transport` 置 `state=disconnected`、`last_disconnect_reason`、关旧 fd、下轮立即重连/检测。ACK 读/写异常也在 `_exchange` 捕获→同样掉线；不再只在下次写才发现。空闲不再显示在线。成功打开后 DTR/RTS 释放+1.5s boot delay 清缓冲。AIM 租约有效→`controller_step`→`build_pan_frame`→`_exchange`（每尝试 `_record_command`，ACK 校验 seq/type/status/applied angle，timeout 按 `ack_retries` 重试；无有效 ACK/协议错→state error；成功→connected 清 error）。租约过期不发 PAN_SET（MCU TTL看门狗）；STOP 清目标/重置目标，MCU ACK acked_type=2 后保持连接但输出禁用，下一 enable PAN_SET 恢复。
- `TrackingService` 独立线程：默认 `poll_hz50` 轮询每雷达 `status()`（必须 connected）与 `latest`（时间戳当前且 age≤max_frame_age_s，`(frame_id,timestamp_ns)` 去重）；把 target 全局 `global_x_m/global_y_m`→Observation(m)，`speed_m_s`→`radial_speed_m_s`，雷达原点取 geometry radars[id].x_m/y_m（前端面基准）。每 `1/rate_hz` s 调用一次当前算法 `update(pending,dt_actual)`；空/无新目标传空列表使 coasting/lost 生效；算法异常 `state=error,last_error` 不杀线程。`set_algorithm/reset` 清 pending/航迹（不重置已见帧去重）；`available_algorithms` 来自 registry。
- 原 P5-A `Store`/前端/CSV 字段保持兼容；新跟踪/云台只追加新 API/status字段，未改变 `/api/radar/latest` frame schema、`/api/sessions/*` 记录结构或 CSV 列。

## 5. 协议与坐标要点

### 5.1 LD2450 接收（未改）
256000 8N1、30B `AA FF 03 00` + 3×8B槽 + `55 CC`、10Hz、无 CRC；每槽 X/Y/speed/resolution 为小端 u16，其中 X/Y/speed 是**符号位非补码**：`decode(v)=(v&0x7fff) if v&0x8000 else -(v&0x7fff)`；X右正/Y前正 mm、速度cm/s正远离；全零槽为空，空帧有效。`Parser.feed` 支持任意分片/粘包/垃圾前缀保留3B/坏帧尾逐字节重同步；`skipped_bytes` 累计。详见原协议与源码注释/README。速度仅径向，不等于全局 VX/VY。

### 5.2 几何（MATLAB v4.2 推荐基准）
- 全局 X 向右/Y向前，角度 `atan2(X,Y)`，局部 x右/y前；yaw=0朝+Y，正 yaw 向右（顺时针）。旋转矩阵 `R=[[cos,sin],[-sin,cos]]`；旧 `project`: `X=x cosθ+y sinθ+tx; Y=-x sinθ+y cosθ+ty`。
- `origin_mode:"center"`（legacy/default）：配置中心 = 探测原点，`tx=s_i*d/2+offset_x, ty=offset_y`，`d=center_distance_m` 若给出否则`(L_A+L_B)/2+gap`。
- 当前 `origin_mode:"front_center"`：配置 x/y 为封装几何中心，探测原点 `O=C+R*[0;L/2]=[cx+(L/2)sinθ, cy+(L/2)cosθ]`；`geometry()` 返回的 `radars.A.x_m/y_m` 即前端面原点供 project/前端画扇区，并额外返回 `center_x_m/center_y_m/package_length_m`；`radar_*_width_m` 校验/记录但不参与二维投影；`reference` 字符串原样返回。当前配置 `d=.425`，A/B中心 `(-.2125,.00625)/(+.2125,.00625)`，L=.044,yaw±31.25° → 前端原点约 `(-.2010869883,.0250580612)/(+.2010869883,.0250580612) m`，与 MATLAB `recommended_layout.m` 数值一致。实物未验证；改几何/尺寸/原点约定应更新 `reference`/记录；旧实验使用其 `meta.geometry`，不重算。

### 5.3 云台 v1（MATLAB v4.2 兼容）
独立第二串口 **115200 8N1**（与雷达256000分开）。帧 `A5 5A | VER=01 | TYPE | SEQ u16LE | LEN u16LE | PAYLOAD | CRC16 u16LE`，总长10+LEN；CRC-16/CCITT-FALSE poly1021 initFFFF 无反射无xor 覆盖 VER..PAYLOAD（不含SOF/CRC自身）；`0x01 PAN_SET LEN6: angle_cdeg u16LE 0..27000(0.01°) | flags bit0 enable | ttl_ms u16LE | reserved0`；`0x02 STOP LEN0`；`0x81 ACK LEN4: acked_type|status(0ok,1CRC,2类型长,3越界,4未就绪)|applied_angle_cdeg u16LE`。固定向量：PAN seq1 180.00° enable TTL350 = `A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C`；ACK=`...96 CB`；STOP seq2=`A5 5A 01 02 02 00 00 00 5B E2`；CRC("123456789")=0x29B1。`controller_step` 默认行程135中位、±135方位限幅、direction+1（行程增→右）、180°/s、PWM理论500..2500us round-half-away、启动中位、lookahead.18s、TTL350ms；`pwm_us`只状态/模型，**不直接驱动 PWM，MCU固件责任**。Python ACK 比 MATLAB SerialTransport 更严格：解析 CRC/seq/type/status/applied angle，超时重发，错误不半更新。`VirtualServo` 仅协议/行程不模拟真实 PWM/TTL。详细段落见 `docs/gimbal_serial.md`。

## 6. HTTP/WS 路由（当前 `backend/main.py`）

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/health` | `{ok,pid}` 仅存活 |
| GET | `/api/status` | `devices`(radars/camera/gimbal/alarm)+`recording`+`geometry`+`tracking` 全量摘要 |
| GET | `/api/devices`, `/api/radar/status`, `/api/camera/status` | 各设备状态；gimbal来自GimbalService（不是固定disabled）；alarm仍固定 disabled（未实现） |
| GET | `/api/geometry` | 当前生效几何模型（origin_mode/reference/radars pose含前端原点+center_x/y等） |
| GET | `/api/radar/latest`, `/api/radar/{A\|B}/latest` | 最新帧 map/单帧；未知雷达404 |
| WS | `/ws/radar` | 同源/明确origins；每条文本为单雷达Frame；不推送tracking/云台 |
| GET | `/api/camera/stream`, POST `/api/camera/capture` | MJPEG; 离线/过期503；抓拍返回Photo |
| GET | `/api/captures`, `/api/captures/{id}` | 抓拍列表/JPEG |
| GET/POST | `/api/recording/status`, `/api/recording/start`, `/api/recording/stop` | 单记录状态；重复409；停止检查error |
| GET | `/api/sessions`, `/api/sessions/{id}`, `/api/sessions/{id}/frames?page=&page_size=`, `/api/sessions/{id}/export` | 列表/详情/分页1..1000默认100/CSV；完整原 API 语义未变 |
| GET | `/api/gimbal/status` | 包括 state/port/error/mode/detection/error/travel_deg/command_count/target_age_s/ttl_ms/stop_pending/frames_sent/acks_ok/ack_timeouts/protocol_errors/last_seq/last_command/last_ack/last_frame/serial_open_trace/handshake_warning/last_disconnect_reason |
| GET | `/api/gimbal/ports` | 自动识别结果 details/status(selected/none/ambiguous)/selected/selected_device/confidence/eligible/excluded/reason/vid/pid/driver/hints；不打开不写口 |
| POST | `/api/gimbal/aim` | JSON `{bearing_deg,hold_ms?}`；禁用409、缺/非法参数422、无可用端口503；成功登记租约返回status |
| POST | `/api/gimbal/stop` | 清目标、请求STOP、wait_stop≤2s返回status |
| GET | `/api/tracking/status`, POST `/api/tracking/algorithm`, POST `/api/tracking/reset` | 详见§7；algorithm body `{"algorithm":"B"|"D"|已注册名}`，未知422；reset清航迹/计数，resume后 waiting；disabled几何不可用时 unavailable/disabled |
| GET | `/`, `/analytics`, `/assets/*`, `/docs`, `/openapi.json` | dist静态/OpenAPI；未有 dist 时前两者不注册 |

错误约定沿用：HTTPException detail字符串，422 FastAPI校验或 tracker错误，OSError handler 507（ENOSPC）否则500。POST `/api/gimbal/aim` 无port时清目标并503。新接口没有鉴权，遵守可信网络约束。

## 7. 跟踪模块与扩展方式（解耦重点）

- 数据契约在 `backend/tracking/models.py`：`Observation(radar_id,x_m,y_m,origin_x_m,origin_y_m,radial_speed_m_s,slot,timestamp_ns)` 已全局/SI；`TrackResult(algorithm,status,initialized,updated,reinitialized,x_m,y_m,vx_m_s,vy_m_s,speed_m_s,position_std_m,velocity_std_m_s,missed_frames,used_measurements,used_radars,predicted_x_m,predicted_y_m,details)`。`details.engine`：B="B"；D成功速度更新="D"；任何回退="B_fallback"，并带 `fallback_reason/speed_channel_enabled/speed_measurements_used/speed_measurements_rejected`。
- `TrackerAlgorithm` Protocol（`base.py`）：`algorithm_id:str`；`reset()`；`update(observations:Sequence[Observation],dt_s:float)->TrackResult`；`predict(lead_s:float)->tuple[float,float]|None`。算法不得 import 框架/服务/串口；只接受已全局化的 Observation 和实际 dt（秒），返回 SI。`kalman.py`只 import numpy/dataclass/base/models/error。
- B `CVKalmanTracker`：MATLAB `track.updateTracker` 的 SI 移植（mm→m、mm/s→m/s）：状态[4] m/m/s；`process_accel_std_m_s2=.3`=300mm/s²; `measurement_std_m=.055`=55mm; R=σm²I; `gate_chi2=13.816`; `fusion_radius_m=.35`; `init_velocity_std_m_s=.9`=900mm/s; `init_focus=(0,3.0)m`; `max_missed_frames=10`; lookahead.18s。未初始化选焦点最近观测并聚类≤radius等权平均得初值，v=0；预测F/Q（dt实际），S HP H'+R，d²卡方门限，最小d²主观测+radius内accepted观测融合均值/R_eff=R/m/Joseph；无有效观测 coasting(仅预测missed++)，>max missed撤销lost x/P0，下一有效重捕。`predict=x+v*lead`。结果 `position_std=sqrt(trace(P_xy))`、`velocity_std=sqrt(trace(P_v))`。与 MATLAB 参考序列 x/y/vx/vy/P关键元素逐值一致（测试）。
- D `RadialSpeedCVKalman`继承B，仅重写 `_assist/_no_update_details/_apply_radial_speed`：每步先做与B完全相同的位置后验；对cluster每个雷达最多一个有效速度，EKF标量：`e=(p−o)/d`，`h=e·v`，`H_pos=(v−h e)/d`，`H_vel=e`，`S=H P Hᵀ+σv²`，NIS=(z−h)²/S ≤ gate（默认9）。接受→K=PHᵀ/S，x+=K innovation，Joseph标量协方差并cholesky检查正定；拒绝原因 `speed_missing/speed_invalid/speed_out_of_range/target_too_close/invalid_innovation_covariance/speed_gate_exceeded:<nis>/numeric_failure/covariance_not_positive_definite/duplicate_radar_speed`。若本步 used=0→恢复位置更新后的base_x/P（即B后验）并engine B_fallback；部分成功→engine D并记录rejected；`radial_speed.enabled:false`→每步speed_channel_disabled且与B逐位一致（测试 atol=0）。coasting/lost 走B逻辑并engine B_fallback reason无观测/位置门限。
- 注册/替换：`AlgorithmRegistry.register(name,factory,replace=False)`，`create(name,cfg)` normalize uppercase，factory结果 `isinstance(result,TrackerAlgorithm)` 检查；`default_registry()` 内置B/D。自定义算法示例（测试中ECHO）只需实现protocol，然后自定义registry注入`TrackingService(raw_cfg,model,radars,registry=registry)`或修改`default_registry()`加注册；`POST /api/tracking/algorithm {"algorithm":"ECHO"}`运行时切换（重置）。切换未知算法→TrackerAlgorithmError→API422（registry需用TrackerAlgorithmError而非裸ValueError）。`set_algorithm`清pending/last_result/steps → state waiting；不写回配置。
- `TrackingService` 参数见config/README；`status`含 state/enabled/runnable/algorithm/available_algorithms/rate_hz/poll_hz/lookahead_s/max_frame_age_s/radial_speed_enabled/steps/observations/frames_seen/fallback_steps/last_error/last_update_age_s/effective_engine/latest/parameters。`parameters`取 `algorithm.cfg.to_dict()`（内置算法）。无 geometry→unavailable、disabled→disabled、无观测每tick调用update([])（state running/latest lost）。`run`用RLock保护 `_collect/_step/set_algorithm/status`；`_collect`只在radar.status connected/fresh/new时读取。速度/位置字段来自 `Store.receive` 投影后的 `global_x_m/global_y_m` 和原始 `speed_m_s`；radar原点来自 geometry `radars[id].x_m/y_m`（前端面）。无硬件/真实雷达未验证，参数需标定；当前仅单主目标，无多目标关联、无航迹历史持久化，无自动云台桥接。
- 新算法开发步骤：复制 `backend/tracking/base.py` protocol → 在独立模块实现纯类（np可选）→ 单元测试（可直接构造Observation/TrackResult，用假dt）→ `registry.register("NAME",factory)` → service切换验证 → 接入真实数据/标定。**不要直接修改 `kalman.py` 或 `TrackingService` 来塞实验逻辑**；不同算法/实验参数放 config 或独立注册表工厂。

## 8. 测试、验证与开发流程

```bash
cd /home/wook/RadarSense
~/.venvs/radarsense/bin/python -m unittest discover -s tests -v   # 35 tests current
(cd frontend && npm run check)                                  # tsc noEmit
(cd frontend && npm run build)                                  # 产 dist，被 gitignore
# 可选：在隔离临时配置下 loopback/PTY 验证云台，再恢复正式 config
```

- `tests/test_geometry.py`：MATLAB推荐中心/前端原点数值、project样例、legacy center兼容、非法origin_mode。
- `tests/test_gimbal.py`：CRC标准向量、PAN/ACK/STOP固定字节、严格长度/CRC/reserved拒绝、FrameStreamParser分片+垃圾+重同步、controller MATLAB数值、VirtualServo、Loopback服务 aim→限速→ACK→STOP→再使能、配置校验。
- `tests/test_gimbal_pty.py`：真实 pyserial+PTY 虚拟MCU往返；**`GimbalHotUnplugTests` 模拟物理路径消失（by-id链接被移除）时，空闲且未发任何指令也必须从connected变disconnected，port清空，记录last_disconnect_reason**（本次bug回归）。`serial_detect`排序/排除/歧义/hint单测。
- `tests/test_tracking.py`：B与MATLAB用同一组观测的x/vx/P关键数值回归；init focus/cluster、位置门限、coasting/lost/reinit、predict；D disabled逐位等于B、missing speed回退、坏速度门限拒绝并回滚B后验、首帧速度误差优于B、部分速度+重复雷达保护、NaN/Inf/超量程不抛；TrackingService B→D→B切换/reset/fallback计数/未知算法拒绝/自定义ECHO注册切换；无geometry/disabled状态；registry误用异常。
- 无硬件已验证：Loopback FastAPI `aim` 0.55s 6帧6ACK limit135→225°、STOP ack；PTY真实pyserial虚拟MCU；PTY注入LD2450帧给真实后端→TrackingService→D engine running/tracking输出。真机 LD2450/H65/舵机/MCU未验收；不做无依据“全部硬件正常”的声明。
- 开发流程：工作必须在 `feature/raspberry-pi-integration` 分支（或后续新 feature），禁止直接改 main；每阶段小提交、`git diff --cached --check`、检查敏感/临时/构建产物（dist/node_modules/__pycache__/data 由 .gitignore排除）。提交身份 `wook-WYL <2172748820@qq.com>`，作者/committer保持一致；完成检查后 push（远端为私有 GitHub，PR #1 跟踪本分支）。历史 `main` 基线 `ba3317c` 不动，合并由维护者决定。文档/配置/固件版本需与提交一致；实物标定输出记录见部署文档。
- 详细硬件步骤/标定表/阈值见 `docs/DEPLOYMENT_AND_CALIBRATION.md`；MATLAB v4.2 原始协议/算法源码本地目录不是本仓库依赖，仅作算法/向量参考。

## 9. 当前已知限制与注意事项

- `config.yaml` 中 `radars[*].port`/`camera.device` 为旧/示例路径；无实物时状态离线属预期。装实物前必须按标定文档确认并修改；当前无自动生成 `config.local.yaml`。
- 云台：真实 MCU 固件不在本仓库；真实 ACK 时延、TTL回中、PWM/限位/回差/方向/电流尚未实测。Python `pwm_us`仅理论值；`VirtualServo`不模拟真实TTL/PWM；`release_dtr/rts`/`boot_delay`按MATLAB v4.2默认，具体板卡需实测。掉线健康检查修复已在无硬件路径消失回归验证；实际 USB 拔插仍建议现场复测并查 `last_disconnect_reason/last_ack/ack_timeouts/protocol_errors`。前端底栏仅显示状态（`connected`→在线，`disconnected`→离线，`disabled`→未启用，`error`→异常）；跟踪/云台详细状态用 API。
- 跟踪：单主目标（不是多目标）；默认B；D速度方差/门限/几何为保守占位未标定；真实传感器噪声/多径/遮挡下精度未知；无自动云台联动、无UI轨迹/切换按钮、无位姿持久化；`tracking.latest`只保留最近一次快照。
- 安装几何为 MATLAB推荐名义值，不是实测；改几何影响新帧/新实验投影及前端扇区。旧实验快照保留不改写。
- 原始 P5-A 功能文件/旧文档中少量历史措辞已被本更新覆盖；若看到 192.168.77.221/0.40m/±31外展/“云台未实现”等是历史快照，以当前 README/USER_GUIDE/config/本文件及 docs/ 为准。
