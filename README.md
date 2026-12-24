# RadarSense — 基于双路24GHz毫米波雷达的目标监测系统

两块 LD2450 各自报告目标位置和径向速度。树莓派把两路测量画到同一坐标系，并提供 H65 摄像头预览。用有线局域网里的 PC 打开浏览器，就能观察运动、抓拍、记录一段实验，再按时间复核轨迹和照片。树莓派无需桌面环境。

**第一次部署或准备答辩**请读 [用户使用手册](./USER_GUIDE.md)。**修改代码或对接控制模块**请读 [开发与二次开发文档](./DEVELOPMENT.md)。

> **当前分支增量说明（2026-12-20）**：本文保留主分支原有章节和 P5-A 说明，只在原文上追加/标注分支改动。当前分支已实现 MATLAB v4.2 推荐名义安装几何、兼容云台协议与 Linux 串口自动识别（含物理掉线降级）、B/D 可插拔目标跟踪；新接口/配置见文末“当前分支新增与修改”及 [云台串口说明](./docs/gimbal_serial.md)、[可插拔跟踪](./docs/tracking.md)、[实物部署与标定](./docs/DEPLOYMENT_AND_CALIBRATION.md)。**2026-12-21 增量**：已加入前端紫色菱形融合/跟踪位置（`/ws/tracking`）和独立的跟踪→云台自动跟随桥接（`tracking.gimbal_follow`、`/api/gimbal/follow`，手动 aim/stop 会暂停它）；并实测到真实硬件可联动、树莓派存在欠压/重启告警，详见文末和部署文档。 **同日后续增量**：默认改为严格的单目标主航迹（每次融合每雷达至多1个观测，优先A+B互证，位置连续而非slot身份，丢失目标3帧重捕获）；新增可选/实验多目标模式与前端底栏“单目标/多目标”切换；自动联动/暂停开关也已接到前端；云台跟随方位增加低通+死区以抑制AB融合/速度预测抖动。现场硬件问题、证据、限制与验证全部记入 [硬件在环调试日志](./docs/HARDWARE_DEBUG_LOG.md)。 **第9轮增量**：前端点击原始A/B目标（或表格行）可锁定需要跟踪的目标；选定目标消失grace2帧后回退到最近仍在测量的候选；清除选择后自动优先跟踪近期位置变化幅度最大的目标（窗口1.5s、速度早启动/并列、0.05m切换滞回）。紫菱形/图例文案改为“当前跟踪目标 · A+B融合/单雷达”，tooltip仍显示融合来源/量测等信息；详见 [docs/tracking.md](./docs/tracking.md) §8。 **2026-12-24（分支 `fix/gimbal-near-interference-tracking`）**：新增“云台近距离干扰抑制”四层防御——近场/全局低Y/云台排除圆/扇区边缘预过滤；ACK/指令角速度+300ms blanking+200ms恢复冷却的云台运动联动；硬新息+9.21马氏+径向速度一致性+max coast5的关联门控；5帧（A+B同帧<350mm时3帧）起始确认。机械后移中心`(0,-0.12)`同步到排除圆与`gimbal_follow`；详见 [docs/tracking.md](./docs/tracking.md) §10、[部署文档§10](./docs/DEPLOYMENT_AND_CALIBRATION.md)、[调试日志](./docs/HARDWARE_DEBUG_LOG.md)。

**目录**

1. [功能与架构](#功能与架构)
2. [硬件与软件](#硬件与软件)
3. [快速安装与启动](#快速安装与启动)
4. [双雷达安装及间距配置](#双雷达安装及间距配置)
5. [范围与后续工作](#范围与后续工作)
6. [当前分支新增与修改](#当前分支新增与修改)

## 功能与架构

| 使用场景 | 页面与输出 |
|---|---|
| 观察运动 | 实时监测支持单雷达局部视图、双雷达统一视图、名义覆盖交集、短轨迹及目标与表格联动 |
| 记录实验 | 按需保存两路原始帧、解析结果和几何快照，手动抓拍保存 JPEG |
| 复核结果 | 实验分析提供距离、速度、角度、二维轨迹、雷达与槽位筛选、照片复核及 CSV 导出 |
| 回看过程 | Replay 按历史帧时间播放，支持单步、定位、倍速、循环和同步显示已发生的抓拍 |

```mermaid
flowchart LR
  A["LD2450 A"] -->|USB 转 TTL| R["两条串口采集线程"]
  B["LD2450 B"] -->|USB 转 TTL| R
  R --> G["协议解析与坐标转换"]
  C["H65 USB 摄像头"] --> V["V4L2 采集与 JPEG 缓存"]
  G --> S["FastAPI 单进程"]
  V --> S
  G -->|记录时| D[("实验与照片")]
  S <-->|抓拍与历史读取| D
  S <-->|有线网络 HTTP / WebSocket| P["PC 浏览器"]
```

## 硬件与软件

- 树莓派 5、匹配的电源和存储介质，2 块 LD2450、2 个 USB 转 TTL 模块、1 台 H65 USB 摄像头、网线和 PC。当前环境为 Debian 12 ARM64、Python 3.11，目标部署机为 8 GB 版树莓派 5。（当前分支实测说明：树莓派 venv 实际为 **Python 3.13.5**，`pip check` 通过；部署目标 3.11 仍可用，以 `python --version` 为准。）
- 后端使用 FastAPI、Uvicorn、WebSocket、pyserial、NumPy、OpenCV Headless 和 PyYAML。前端使用 React、TypeScript、Vite、SVG 和 ECharts。浏览器资源本地打包。（当前分支 Node v20.19.2/npm 9.2.0 实测可 `npm run check`/`build`，满足 Vite `^20.19.0` 或 `>=22.12.0`。）
- `backend/` 包含服务、雷达、摄像头、几何和存储代码。`frontend/src/` 是界面源码，`frontend/dist/` 是构建输出。根目录放置 `config.yaml`、`requirements.txt`、`install.sh` 和 `start.sh`。运行数据按需写入 `data/`。（当前分支新增 `backend/gimbal.py`、`gimbal_service.py`、`serial_detect.py`、`backend/tracking/`、`docs/`、`tests/`；目录/接口说明见文末和 [DEVELOPMENT.md](./DEVELOPMENT.md)。）

## 快速安装与启动

以下命令在树莓派工程根目录执行。准备好 Python 3.11、venv、设备权限及可用依赖源。先按[硬件识别步骤](./USER_GUIDE.md#硬件识别与配置)核对左右雷达和相机。（当前分支实际使用 Python 3.13.5 venv；先用 `~/.venvs/radarsense/bin/python --version`/`pip check` 核对。）

```bash
ip -br addr
ls -l /dev/serial/by-path/ /dev/v4l/by-id/
bash install.sh
```

安装脚本创建或复用 `~/.venvs/radarsense` 并检查依赖。可用 `RADARSENSE_VENV` 指向其他专用虚拟环境。将 `config.yaml` 的 `server.host` 改为本机有线地址，核实设备路径与安装参数。可用 `RADARSENSE_CONFIG` 指定另一份完整配置的绝对路径。（**当前分支更新**：`server.host` 已由失效的 `192.168.77.221` 改为 `0.0.0.0:8100`，当前有线地址 `192.168.137.191`；仍可按环境改回指定有线 IP。接口无认证，`0.0.0.0` 仅用于可信网络。）

**前端静态资源**　完整交付包如已包含有效的 `frontend/dist/index.html` 及对应资源，可直接启动。从源码部署时在具备 Node.js 22.12+ 和 npm 的构建机上，从工程根目录执行下列命令。也可在 PC 构建并将整个 `frontend/dist/` 复制到树莓派相同位置。（当前分支实测 Node v20.19.2 同样满足 Vite 的 `^20.19.0`。）

```bash
(cd frontend && npm ci && npm run build)
```

**启动**　确认没有同项目服务在运行，在树莓派执行以下命令。正式运行只需一个 Python 进程，前台按 Ctrl+C 正常停止。

```bash
bash start.sh
```

**浏览器访问**　把示例地址 `http://192.168.77.221:8100` 换成实际有线地址及端口。`/` 为实时监测，`/analytics` 为实验分析，`/api/status` 检查采集状态，`/docs` 查看接口。仅在可信网络内使用，接口无登录认证。（当前分支实际地址示例 `http://192.168.137.191:8100`；`/api/status` 新增 `tracking`，`gimbal` 为实时状态，新增 `/api/gimbal/*`、`/api/tracking/*`。）

## 双雷达安装及间距配置

面向监测区，A 在左、B 在右，保持同一水平面。名义中心连线中点为系统原点，X 向右、Y 向前，正前方 0°，右偏为正。测量原点近似取板中心。板长指横向宽度，净间距指两板相邻边缘的空隙。

> **以下为原主分支 P5-A 的平行安装公式、表与示例，保留不改**；当前分支的 MATLAB v4.2 推荐基准（44×15 mm 封装、前端面原点、中心距 0.425 m、yaw +31.25°/−31.25°）见本节末尾“当前分支更新”和文末新增小节。旧/其他配置仍可用原 `center` 模式。

平行安装时 $d=L_A/2+g+L_B/2$。两块板均为 50 mm、净间距 40 mm 时，中心距为 90 mm，A、B 原点分别为 $(-0.045,0)$ 和 $(0.045,0)$ m。以下字段属于 `geometry`，保留其余字段。

```yaml
radar_a_length_m: 0.05
radar_b_length_m: 0.05
gap_m: 0.04
center_distance_m: null
yaw_a_deg: 0.0
yaw_b_deg: 0.0
```

| 边缘净间距 | `gap_m`（米） | 中心距 |
|---|---:|---:|
| 20 mm | 0.02 | 70 mm |
| 40 mm | 0.04 | 90 mm |
| 60 mm | 0.06 | 110 mm |
| 100 mm | 0.10 | 150 mm |

- 保持 `center_distance_m: null` 时，平行移动只改 `gap_m`。旋转后建议重新量中心距，填写实测值覆盖公式。向外各转 10° 时 `yaw_a_deg` 填 −10，`yaw_b_deg` 填 10。
- `offset_a_x_m`、`offset_a_y_m` 及 B 的对应项沿系统轴修正原点，未标定填 0。启用几何时忽略 `radars` 旧位姿字段。关闭时只展示局部坐标。板长 0.001–1 m，净间距 0–12 m，实测中心距 0.001–13 m，修正 ±1 m，偏角 ±180°。
- **平行示例与当前配置不同。** 本次审查的配置是 `gap_m: 0.40`、左右偏角 −31°、+31°，计算中心距 450 mm。安装前以实物为准。（**当前分支更新**：正式 `config.yaml` 已改为 MATLAB v4.2 `recommended_layout` 名义基准：`origin_mode: front_center`、`reference: matlab-v4.2-recommended`、板长 0.044 m、宽 0.015 m、`gap_m: 0.389350298581`、`center_distance_m: 0.425`、`yaw_a_deg: 31.25`、`yaw_b_deg: -31.25`、A/B `offset_y=0.00625`、`offset_x=0`。实物未安装验证，测量方法见 [部署标定文档](./docs/DEPLOYMENT_AND_CALIBRATION.md)。）
- 更换板卡或 USB 口后，用 `ls -l /dev/serial/by-path/` 逐个核对左右端口及 `radars` 路径。先停止实验，再按[启停步骤](./USER_GUIDE.md#首次安装与部署)重启后端。刷新页面并核对 `/api/geometry` 的 `center_distance_m`、`source` 和 `radars`。无需重新构建前端。

**当前分支更新：MATLAB v4.2 安装几何基准。** 当前配置把 `radars.A.x_m/y_m`（实际投影端点）定义为**封装前端面探测原点**：配置 x/y 是封装几何中心，探测原点 `O=C+R[0;L/2]` 沿各自 yaw 前向偏移 22 mm；`/api/geometry` 同时返回 `center_x_m/center_y_m/package_length_m`、`origin_mode: front_center`、`reference`、宽度字段。矩阵/公式与原 P5-A 一致：`X=x·cosθ+y·sinθ+tx`，`Y=−x·sinθ+y·cosθ+ty`，`atan2(X,Y)`，右偏为正；只是模型参数/原点按 MATLAB 标准。`origin_mode: center`（旧模式）仍被 `backend/geometry.py` 支持用于旧配置。

## 范围与后续工作

当前完成二维坐标统一。6 m、±60° 是各自的名义扇区，交集只表达几何覆盖。槽位会复用，同一人可能有两个测量点，不能相加计人数。速度始终是原始径向速度。旧实验缺少几何快照时保留局部显示。

历史照片仅含抓拍，没有连续录像。进行中的实验按加载时刻读取，页面最多载入前 30,000 帧，完整数据请导出 CSV。后续可开展实物标定、跨雷达关联、跟踪、云台控制、自动报警及抓拍准确率评价。上述能力尚未交付。（**主分支当时的状态**；当前分支已增量实现云台协议/控制、Linux 云台串口自动识别、单主目标 B/D 跟踪，详见下节。实物标定/多目标关联/自动报警/自动相机联动仍未交付。）

## 当前分支新增与修改

> 本节是追加内容，不替换上文主分支说明。当前分支 `feature/raspberry-pi-integration`；提交作者/推送身份为 `wook-WYL <2172748820@qq.com>`。当前树莓派**未连接** LD2450/H65/云台 MCU，接口显示离线为真实状态；下列新增功能均在无硬件单元/回环/PTY 上验证，实物未验收。

### 1. 运行状态与测试

- `server.host: 0.0.0.0`、`port: 8100`（当前 eth0 192.168.137.191）；`RADARSENSE_CONFIG` 仍可指定完整替代配置。实际 venv Python 3.13.5、Node v20.19.2；`pip check`、`npm run check`、`npm run build` 均通过。无硬件/回环 `python -m unittest discover -s tests -v` 当前 **86 项通过**（含自动跟随、live snapshot、单目标去重/优先双雷达/3帧重捕/槽位改名、多目标航迹与模式切换、方位平滑/死区，以及**目标点选/邻近回退/自动最大运动幅度/选择状态跨模式保留**测试）。
- 当前 `config.yaml`：`gimbal.enabled: true, port: auto, baudrate: 115200, loopback: false`；`tracking.enabled: true, algorithm: B`；完整默认值见配置文件与 [DEVELOPMENT.md](./DEVELOPMENT.md)。

### 2. 云台、串口自动识别与掉线修复

- `backend/gimbal.py`：MATLAB v4.2 兼容的 `PAN_SET(0x01)/STOP(0x02)/ACK(0x81)`、CRC-16/CCITT-FALSE、270° 行程映射、180°/s 限速、PWM 理论值、`VirtualServo`；固定字节向量与 MATLAB 一致。
- `backend/gimbal_service.py`：独立云台线程；自动检测/重连；目标租约（默认 1000 ms）内按 10 Hz 发送带 350 ms TTL 的 PAN_SET；校验 ACK（seq/type/status/回显角度）；超时重试；`/api/gimbal/stop` 与退出时发送 STOP；pyserial DTR/RTS 安全打开顺序（默认 1.5 s boot delay）。`POST /api/gimbal/aim {"bearing_deg":90,"hold_ms":1500}` 手动 API 保留（调用会暂停自动跟随）；独立适配层 `backend/gimbal_follow.py` 已把跟踪预测点接入云台。
- `backend/serial_detect.py`：Linux udev/sysfs 元数据枚举 `/dev/ttyUSB*`、`/dev/ttyACM*`；硬排除 `radars[*].port` 对应真实节点（支持 by-path/by-id）；物理 USB 优先；`gimbal.port_hints` 仅唯一命中生效；只剩唯一物理 USB 串口才自动选，多个候选返回 `ambiguous` 不盲写；检测不打开不写端口。`GET /api/gimbal/ports` 查看候选/排除/歧义。
- **自动联动（2026-12-21）**：`backend/gimbal_follow.py` 独立线程20Hz读取 `TrackingService.live_snapshot()` 的 `predicted_x_m/predicted_y_m`（0.18 s前瞻）→相对云台中心 `(center_x_m,center_y_m)` 方位 `atan2(dx,dy)`→`GimbalService.set_target_bearing(bearing, hold_ms=300)`；仅 tracking/coasting 且initialized、tracking数据年龄≤0.5s、云台端口存在时跟随；无有效航迹/过旧/云台离线→清目标停发，靠MCU TTL/STOP保护。配置 `tracking.gimbal_follow: {enabled:true, center_x_m:0, center_y_m:-0.12, rate_hz:20, hold_ms:300, max_track_age_s:0.5}`（2026-12-24机械后移后的轴心；旧文档的0为历史值）。`GET /api/gimbal/follow` 查看 state/enabled/reason/commands/last_bearing_deg/参数；`POST /api/gimbal/follow {"enabled":true|false}` 恢复/暂停（false会请求STOP）；`/api/gimbal/aim` 或 `/api/gimbal/stop` 会暂停自动跟随，需要重新POST follow启用。`/api/status` 顶层新增 `gimbal_follow`。
- **实物验证与树莓派欠压（2026-12-21）**：真实硬件下 STOP ACK ok status0 applied135.00°；连续 PAN_SET/PAN ACK全部 status0、约10–12ms/条、0超时/0协议错误；自动跟随 active，`frames_sent==acks_ok`，云台随预测方位转到相应行程；`POST /api/gimbal/follow {"enabled":false}` 后最后命令STOP且 frames_sent 冻结，重新启用恢复。**同时实测 `vcgencmd get_throttled=0x50000`、dmesg多次 `Undervoltage detected!`，Pi 多次重启/SSH掉线（uptime复位）——树莓派供电不足/线缆问题必须先解决（足额5V电源，舵机独立供电共地），否则联动会随重启中断；不是下位机舵机控制不响应。**
- **掉线修复**：`SerialTransport.check_health()` 每个控制周期检查路径存在、fd 有效、节点身份 `(st_dev,st_ino,st_rdev)` 未变、`in_waiting` ioctl 不报错；拔掉 USB / by-id 消失 / 重枚举为不同节点时立即关旧 fd、`state: disconnected`、`port: null`、记录 `last_disconnect_reason`，随后自动重检测。空闲未发命令也能发现；I/O 异常同样降级不杀线程。前端 `Monitor.tsx` 的 `useLive` 每 2 s 拉 `/api/status`，`disconnected` 显示离线。原 bug 现场复现：进程 fd 指向 `/dev/ttyUSB2 (deleted)` 而 API 仍 `connected,error:null,frames_sent:0`；修复后重启无设备为 `disconnected`，PTY 路径消失回归测试通过。

### 3. 可插拔跟踪 B / D

- `backend/tracking/`：`models.py`（`Observation`/`TrackResult`）、`base.py`（`TrackerAlgorithm` Protocol）、`registry.py`（`AlgorithmRegistry`/`default_registry`）、`kalman.py`（纯 NumPy B/D）、`service.py`（`TrackingService` 适配）、`__init__.py`。算法不 import FastAPI/串口/Store；只接受全局 SI `Observation` 和实际 `dt`，未来可注册替换为其他算法做实验。
- **B `CVKalmanTracker`**：MATLAB `track.updateTracker` 的 SI 移植（CV-KF、卡方门限 13.816、双雷达等权融合 R/m + Joseph、初始焦点 [0,3] m、coasting/lost/reinit、0.18 s 线性外推）；与 MATLAB 参考数值一致。
- **D `RadialSpeedCVKalman`**：在 B 的位置更新后加入径向速度 EKF 标量更新（`h=e·v`，`e=(target−radarOrigin)/d`，`S=HPHᵀ+σv²`，NIS≤9 默认）。速度缺失/NaN/超量程/过近/新息超门限/协方差非正定等被跳过；若该步无速度成功则整步回退 B 后验，`details.engine="B_fallback"` + `fallback_reason/speed_measurements_rejected`；部分成功仍 D 并记录被拒。`radial_speed.enabled:false` 时 D 与 B 逐位一致（单元测试）。默认 `measurement_std_m_s:0.10` 等是未标定占位值。
- `TrackingService`：轮询雷达 `latest`（connected、age≤max_frame_age_s、新 frame_id/timestamp），全局坐标/速度帧转 Observation；10 Hz 调用当前算法；`GET /api/tracking/status`（含 `algorithm/available_algorithms/effective_engine/fallback_steps/latest/...`）；`POST /api/tracking/algorithm {"algorithm":"B"|"D"}` 运行时切换（重置航迹，不写回配置，重启回默认 B）；`POST /api/tracking/reset`。`/api/status` 顶层增加 `tracking`、`gimbal_follow`；新增 `GET /api/gimbal/follow`、`POST /api/gimbal/follow` 与 `WS /ws/tracking`（revision变化时推送 `{type,revision,state,algorithm,lookahead_s,effective_engine,steps,observations,fallback_steps,last_error,last_update_age_s,latest}`）。当前仍单主目标；无多目标关联/前端跟踪控制面板。
- **前端融合位置（2026-12-21）**：`types.ts`增 `TrackResult/TrackLive`；`api.ts`增 `listenTracking`（自动重连）；`Monitor.useLive`仅实时模式订阅；`Radar.Unified`在SVG上绘制紫色菱形 `data-fused` 标记，位置取 `TrackResult.x_m/y_m`（跟踪器估计），tooltip含X/Y/速度/0.18s预测/`used_radars`/量测数/算法/engine。`used_radars`同时含A/B时标签“融合 A+B”，单路或coasting显示“融合位置”（coasting虚线半透明）；`spaceKey`图例新增紫色菱形“融合位置”。**融合只在通过位置门限且350mm聚类内的观测等权平均/滤波；A/B各自不同目标或相距超阈值不会强行平均。** Replay不订阅实时tracking也不画融合点。实时 `/ws/radar`帧格式、历史/CSV schema不变。**第9轮更新**：可见文案不再是“融合位置”，改为“当前跟踪目标 · A+B融合/单雷达”；tooltip融合信息保留，详见3.2。
- 配置：`tracking.rate_hz:10, poll_hz:50, max_frame_age_s:.5, lookahead_s:.18, process_accel_std_m_s2:.3, measurement_std_m:.055, gate_chi2:13.816, fusion_radius_m:.35, init_velocity_std_m_s:.9, init_focus_x_m:0, init_focus_y_m:3.0, max_missed_frames:10`；`radial_speed.enabled:true, measurement_std_m_s:.10, gate_chi2:9.0, min_range_m:.2, max_abs_m_s:10.0`。

### 3.1 单目标稳定性、单/多目标切换与抖动抑制（2026-12-21 后续）

- **旧逻辑问题**：旧B/D只有一个主航迹，但聚类会把同一雷达多个槽（实测出现过 `used_radars=['A','A']`）一起等权平均；它并不是严格“选一个最准的”，也可能被同雷达鬼影/重复点拉偏；slot编号变化/快速移位超出旧门限时，只能coasting旧B1位置到最长1s。
- **默认严格单目标 `tracking.target_mode: single`**：每次融合**每雷达最多一个观测**；初始化/重捕按 `prefer_dual_radar:true` 优先A+B两路互证簇，同等支持度再用 `init_focus_m=(0,3)`；然后按预测位置门限连续锁定，不把slot号当身份。非主目标不输出为紫色航迹，也不参与主航迹融合（原始A/B点照常显示）。
- **槽位变化/换位重捕**：`reacquire_after_missed_frames:3`（10Hz≈0.3s）。连续3个update有观测但全在旧位置门外→丢弃旧状态/速度，按最新可信候选重捕并标记 `reinitialized=true, details.reacquired=true`；缓慢连续运动在旧门内则正常更新，slot改名不影响。若旧位置鬼影持续被同雷达实测，纯雷达无法判定真人已换位，此限制已写入调试日志，需几何/多目标观察/后续人工或相机确认。
- **可选多目标（实验）**：`tracking.target_mode: multi` / `max_tracks:3`，`POST /api/tracking/mode {"mode":"single"|"multi"}` 运行时切换（不写回配置；切换重建航迹）；新增 `backend/tracking/multi.py` 管理多条独立B/D航迹，逐雷达一对一贪心最近邻分配+马氏门限，未解释观测优先按A+B配对生成新航迹，与已有航迹350mm内重复点不重复建轨；`TrackResult.tracks` 返回全部航迹（稳定 `track_id`），旧primary只coasting而其他航迹在测时立即交接primary。前端底栏“目标 单目标/多目标”下拉；多目标模式紫色菱形画 `latest.tracks` 并标 `#track_id`。实验限制：非JPDA/MHT，交叉/遮挡/近距/持续鬼影可能串号或合并，默认不启用。
- **抖动抑制**：同雷达重复平均、0/1/2路观测交替的R权重/增益跳变、预测速度噪声被20Hz桥接放大是主因。修复：每雷达≤1观测+优先A+B+3帧重捕；`tracking.gimbal_follow` 新增 `smoothing_alpha:0.35`（方位一阶低通）、`deadband_deg:0.5`（小变化保持）、`reset_jump_deg:30`（大跳/重捕直接重置避免慢扫）；状态新增 `last_raw_bearing_deg` 可比较平滑前后。`smoothing_alpha:1.0/deadband:0` 可关闭平滑。
- **UI**：底栏“自动联动”开关已接线（`POST /api/gimbal/follow`，显示真实 `gimbal_follow.enabled`）；“目标 单目标/多目标”下拉调用 `/api/tracking/mode`。页面需刷新加载新dist（`index-DjtJuCjc.js`/`index-BrZeUpEY.css`）。API查询：`GET /api/tracking/status` 的 `target_mode/latest.used_radars/used_measurements/reinitialized/details.tracks`；`GET /api/gimbal/follow` 的 `last_bearing_deg/last_raw_bearing_deg`。
- **实机备注（12:57–12:58补测）**：新代码下连续采样8s、81个更新全部为 `used_radars`同时含A/B且 `used_measurements=2`（single模式 `latest.tracks=[]`）；方位原始值一阶差分RMS=0.528°/更新、最大1.692°，桥接平滑输出RMS=0.464°、最大1.187°（约降12%/30%，同期0.18s预测的travel差分RMS=0.495°）。该段目标本身在缓慢移动（raw约17.8°→13.9°→21.6°），不是纯噪声实验，不能据此宣称抖动已完全消除；但证明A+B融合/平滑链路真实在跑，且输出比raw更稳。仍建议先核对A/B同目标投影一致性（历史曾有约1.55m差，见日志P4）和供电，再按日志做静止/匀速分段量化验收。

### 3.2 点选当前跟踪目标、消失后邻近回退、未选时优先最大变化（2026-12-21 第9轮）

- **选择**：实时统一图原始A/B点或“目标数据”表行可点击；`Monitor.choose(key)`取该目标 `global_x_m/global_y_m` 调 `POST /api/tracking/select {"x_m":..,"y_m":..}`，不靠slot久锁。目标数据区显示“已选跟踪目标”或“自动选择 · 变化幅度最大”，手动时“清除选择”按钮→`POST /api/tracking/clear_selection`。Replay点击仍只本地高亮。
- **内部候选/输出**：默认`single`现在由 `SingleTargetTracker`（`backend/tracking/multi.py`）在内部维护最多 `max_tracks:3` 条候选B/D航迹用于选择/回退；只输出一条primary：`latest.tracks=[]、track_id=None、details.track_count=候选数、target_mode=single`。`multi`仍输出全部`latest.tracks`。状态/WS新增 `target_selection:{mode:auto|manual,anchor_x_m,anchor_y_m,selected_track_id,selected_motion_amplitude_m,motion_window_s,switch_margin_m,grace_frames}`，latest.details也有 `target_selection/selection_mode/motion_amplitude_m`。
- **手动锁定**：`select_target(x,y)`把anchor设为点击全局坐标，选最近已有候选为主航迹；锚点随后跟随被选航迹滤波位置。目标消失后短暂coasting≤`selection.grace_frames:2`（≈0.2s）保持；`missed_frames>2`且有status=tracking的候选时，回退到距anchor最近的**在测**目标，primary/anchor一起更新，仍为manual；清除选择按钮才回auto。没有其他可见候选时继续等，不乱跳。`reset`保留manual anchor；`set_target_mode`/`set_algorithm(B/D)`重建时迁移当前anchor；切自定义算法无选择能力会422。
- **未选择时自动优先变化最大**：`tracking.selection.motion_window_s:1.5`秒滑窗内，对每个正在tracking的候选取“实际更新估计位置两两最大欧氏距离” `motion_amplitude_m`，最大者为主航迹；幅度相同/为0时用滤波器瞬时二维速度`|v|`早启动/并列（再支持度、焦点、id）。`switch_margin_m:0.05`滞回，挑战者需比当前幅度高≥0.05m才切换；两者幅度都<0.05m时速度高0.1m/s以上可先换。旧primary若只coasting，让位给仍在测的tracking候选。目标停下、另一目标开始运动并积累窗口位移后会自动改选（单测左站右动→右，再左开始移动→左）。
- **UI文案**：紫菱形/图例由“融合位置”改为 **“当前跟踪目标 · A+B融合/单雷达”**；tooltip仍显示X/Y、速度、0.18s预测、`used_radars`、`used_measurements`、算法engine、模式、航迹、coasting。`multi`的primary标“当前跟踪目标 #id · …”，其他航迹标“候选目标 #id · …”。实机`POST select`切到A原始目标→manual/id1、坐标/雷达来源切到A、follow持续active；`clear`→auto重选并继续跟随。新增 `tests/test_target_selection.py`覆盖自动最大幅度/切回、手动最近目标/grace2后邻域回退、single隐藏候选、multi主航迹、clear回auto、服务API/跨模式保留/自定义拒绝。**限制**：几何运动显著性/邻近不是人体身份保证；目标交叉、贴近、反射鬼影/持续多人时可能跟错，需现场手动点选/标定、后续可加相机确认。86项测试通过；前端新资源 `index-BfK4vVRq.js`/`index-DPbrOTgg.css`，需刷新页面。

### 3.3 云台近距离干扰抑制（四层防御，2026-12-24）

- **问题**：云台/相机转动时，LD2450把近处转动金属/电机/多径当作近距离运动目标；旧关联可能把远处真人航迹拉向云台（track stealing），并形成“近处假目标驱动云台→转头再产生假目标”的正反馈。机械原轴心(0,0)距每雷达约213mm、相对朝向约60.4°，压±60°扇区边缘；机械优化后云台轴后移`(0,-0.12)m`、相机抬高约120mm、底框700×500；排除圆与`gimbal_follow`轴心同步为`(0,-0.12)`，都是配置项，重测后两处一起改。
- **四层落点**：①`backend/tracking/defense.py` `ObservationFilter`在送入跟踪前过滤雷达本地距离<0.45m、全局近场<0.50m/y<0.30m、云台排除圆静止0.20m/运动0.28m；|局部角|>55°只降权（可维持旧航迹不能起新号）。②`GimbalService`从成功PAN_SET ACK的applied_travel差分算角速度并记录改变行程的命令时间→`GimbalMotionGate`：|ω|>2°/s或命令后300ms内为运动期，运动期及结束后200ms恢复延迟内不允许起始（旧航迹仍可更新）；`/api/gimbal/status`新增`motion`。③`MultiTargetTracker`关联：位置硬门`max(.35, vmax*dt+3σ)`、马氏9.21、速度差>1.5m/s且位置创新>0.2m拒绝；被拒观测进未关联池，滑行>5帧删除，合格观测即恢复。默认single的观测选择用**距预测欧氏距离最近**（非雷达距离/信号强度），旧B/D核心的13.816只作内层后备。④新航迹需连续5帧合格且帧间<0.35m；A+B同帧投影差<350mm互证可3帧；边缘低可信/运动期/冷却期不计起始。
- **配置**：全部在`config.yaml tracking`：`near_gate_m:0.45, global_near_radius_m:0.50, global_min_y_m:0.30, edge_angle_deg:55, gimbal_exclusion:{center_x_m:0,center_y_m:-0.12,radius_m:0.20,radius_moving_m:0.28}, gimbal_motion:{omega_threshold_deg_s:2.0,blanking_after_cmd_ms:300,init_resume_delay_ms:200}, association:{max_innovation_m:0.35,v_max_m_s:3.0,mahalanobis_gate:9.21,radial_speed_diff_max_m_s:1.5,max_coast_frames:5}, initiation:{confirm_frames:5,confirm_frames_dual:3,max_step_m:0.35,max_tentative:6}`；`gimbal_follow.center_y_m:-0.12`同步。每项含义/调参方向见tracking文档§10.3表。未改雷达名义几何/融合350mm门限。
- **诊断/测试**：`tracking.status.defense`增加`last/totals/config`（near gate/global/y/exclusion/edge/init_blocked计数）和`gimbal.motion`来源；`latest.details`保留`tentative_count`。新增`tests/test_near_defense.py`18项+测试适配，总**86项通过**。实机只做启动烟测（见调试日志），**无人2min零航迹/3m不吸/5→1m连续三项验收待现场执行**；已知局限（远处多径、边缘真目标起始延迟、确认/恢复延迟、初始参数需标定）写入tracking文档§10.5。详见 [docs/tracking.md](./docs/tracking.md) §10 与 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md) §10。

### 4. 文档与边界

- 详细文档：[云台串口与自动识别](./docs/gimbal_serial.md) · [可插拔跟踪 B/D 与切换/注册](./docs/tracking.md) · [雷达/摄像头/云台实物部署与标定操作](./docs/DEPLOYMENT_AND_CALIBRATION.md) · [跟踪方案对比评估](./RADARSENSE_TRACKING_SCHEME_ANALYSIS.md) · [阶段一接管评估历史快照](./RADARSENSE_PROJECT_ASSESSMENT.md) · [硬件在环调试日志](./docs/HARDWARE_DEBUG_LOG.md)。
- 当前仍未完成：PWM/限位/TTL等完整实物标定、几何/速度实际标定、多目标关联/去重、自动报警、自动抓拍准确率；前端“自动联动”开关和“目标 单目标/多目标”下拉已接线（实时模式）；`alarm` 仍为 disabled 占位；`/api/geometry` 的 range/FOV 6m/±60°仍是名义显示。**树莓派欠压/重启和舵机独立供电必须先按部署文档/调试日志处理；默认单目标已实现但持续鬼影与A/B几何不一致仍未闭环。**所有参数改动/实物验证请记录到部署标定文档，不要以名义值当实测。


## 2026-12-24 增量：几何标定与加固（分支 feat/geometry-calibration-and-hardening）

`main` 已由 `feature/raspberry-pi-integration` 创建为基线。本分支新增：
每雷达外参标定配置（`geometry.calibration`，默认关闭，启用后标定位姿与
距离修正生效）、协方差加权融合与马氏配对门限、帧到达时间戳与解析
合理性校验、可选 `RADARSENSE_TOKEN` 接口认证（前端暂不支持 token，
启用前看文档）、systemd 自启模板（`deploy/radarsense.service`，不自动
安装）、离线标定工具 `tools/calibrate_geometry.py`。问题、证据、解决
方式与未解决项逐条记录在
[docs/ISSUES_AND_FIXES_2026-12-24.md](./docs/ISSUES_AND_FIXES_2026-12-24.md)，
标定操作流程见
[docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md) §10。
本分支未运行测试/未实机验证，合并前按问题记录中的验证清单执行。

**2026-12-24 晚标定界面/算法补充审查**：向导现支持刷新恢复采集中倒计时、结果/录制状态持久化、步骤前置校验、开始录制后锁定点位计划、至少8完成点才可计算、提前完成/取消当前点/重置时停止服务端录制；重做步骤条/地图/指标卡/结果警告与响应式布局。离线工具与向导复用层改进：0.35m最密簇中位数+主簇inlier样本门槛、LM物理边界、时间窗重叠拒绝、绝对留出误差P90/AB留出对数、Jacobian条件数及参数合理性警告。结果页严格验收同时要求绝对留出误差中位<10cm/P90<20cm、A/B中位<15cm/P90<25cm且≥2个A/B留出对；**后端`/api/calibration/run` acceptance字段仍为旧A/B-only，apply仍信任客户端report（建议后续服务端保存report_id并重算验收）**，详见 [docs/ISSUES_AND_FIXES_2026-12-24.md](./docs/ISSUES_AND_FIXES_2026-12-24.md) 与部署文档§9.7。全量测试102项通过，前端重构建为`index-BCjDeA8Z.js`/`index-DTni2K_b.css`/`Calibration-B3jWbsBk.js`。 **滚动修复**：标定页改为视口内 flex 布局，活动卡片自身可纵向滚动；真值点表的表头粘滞、表格容器独立纵向/横向滚动（`max-height:min(52vh,31rem)`），逐点采集列表独立纵向滚动（`min(48vh,31rem)`）并把当前/采集中行自动滚入视野，窄屏同步限制高度；不再被全局`section{overflow:hidden}`/`main{display:grid}`裁切。
