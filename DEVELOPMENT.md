# RadarSense 开发与二次开发文档

[项目首页](./README.md) · [用户使用手册](./USER_GUIDE.md)

本文以主分支 P5-A 版原文为基线并保留其章节结构。需要改代码时先按[文件索引](#工程目录与模块职责)找入口。准备对接云台时先读[空间定义](#双雷达统一坐标系)、[控制接入建议](#舵机及控制模块二次开发)以及各节“当前分支更新”注记。规划内容均单独标明。

> **当前分支更新（2026-12-20）**：`feature/raspberry-pi-integration` 已在原文基础上新增 MATLAB v4.2 推荐名义几何（前端面原点）、云台协议/控制/串口自动识别（含物理掉线降级）、B/D 可插拔跟踪与运行状态接口。本文原有 P5-A 段落全部保留，凡与当前实现不一致处以各节“当前分支更新”、文末[当前分支增量](#当前分支增量2026-12-20)、当前 `config.yaml` 与 [docs/](./docs/gimbal_serial.md) 为准。 **2026-12-21 增量**：独立 `backend/gimbal_follow.py` 已实现跟踪→云台自动跟随与暂停/恢复，`WS /ws/tracking` + 前端紫色菱形显示融合/跟踪位置；真实硬件验证与树莓派欠压告警见文末。相关文档：[云台串口与自动识别](./docs/gimbal_serial.md)、[可插拔跟踪 B/D](./docs/tracking.md)、[实物部署与标定](./docs/DEPLOYMENT_AND_CALIBRATION.md)、[方案对比](./RADARSENSE_TRACKING_SCHEME_ANALYSIS.md)。

**目录**

1. [系统架构](#系统架构)
2. [工程目录与模块职责](#工程目录与模块职责)
3. [开发环境搭建](#开发环境搭建)
4. [LD2450 通信协议](#ld2450-通信协议)
5. [双雷达统一坐标系](#双雷达统一坐标系)
6. [后端数据采集及运行机制](#后端数据采集及运行机制)
7. [完整接口文档](#完整接口文档)
8. [核心数据结构](#核心数据结构)
9. [前端架构](#前端架构)
10. [配置参数全表](#配置参数全表)
11. [数据存储与历史兼容](#数据存储与历史兼容)
12. [舵机及控制模块二次开发](#舵机及控制模块二次开发)
13. [GitHub 双人协作开发流程](#github-双人协作开发流程)
14. [开发验收清单](#开发验收清单)
15. [当前分支增量（2026-12-20）](#当前分支增量2026-12-20)

## 系统架构

### 总体软件架构

```mermaid
flowchart TB
  YAML["完整 YAML 文件"] --> Main["backend.main / create_app"]
  Main --> Geo["geometry 计算固定模型"]
  Main --> Life["lifespan 进程与设备管理"]
  Life --> RA["Radar A 线程"]
  Life --> RB["Radar B 线程"]
  Life --> Cam["Camera 线程"]
  Geo --> Store["Store"]
  RA --> Store
  RB --> Store
  Store --> Disk[("sessions 与 captures")]
  Life --> API["FastAPI 路由"]
  Cam --> API
  Store --> API
  RA --> API
  RB --> API
  Dist["frontend/dist"] --> API
  API <-->|HTTP 与 WS| UI["浏览器 React"]
```

**当前分支架构增量（原文图保留为 P5-A 基线）**：lifespan 还创建并启动两个独立线程（daemon，均有 `stop_event/join`）：`GimbalService`（云台串口/Loopback→MCU，`/api/gimbal/*`）与 `TrackingService`（读各雷达 `latest`/状态→全局 Observation→按节拍调用可注册算法 B/D，`/api/tracking/*`）。`GimbalService`/`TrackingService` 都不在雷达采集回调或 `Store` 锁中执行长任务；`/api/status` 的 `gimbal` 来自 `GimbalService.status()`、并新增顶层 `tracking`/`gimbal_follow`。**2026-12-21**：新增第三个独立 daemon 线程 `GimbalFollowBridge`（`backend/gimbal_follow.py`，20Hz）只读 `tracking.live_snapshot()` 的预测全局点并调用 `GimbalService.set_target_bearing`，把跟踪与云台解耦；手动 aim/stop 会暂停它，POST `/api/gimbal/follow` 恢复。`WS /ws/tracking` 推送 revision-stamped TrackLive 快照给前端实时绘制紫色菱形融合/跟踪位置。

### 雷达采集与前端展示

```mermaid
flowchart LR
  USB["每个 by-path 独立读取"] --> Feed["Parser.feed 字节流重同步"]
  Feed --> Parse["parse / decode 局部目标"]
  Parse --> ID["Radar.acquire 补来源与帧号"]
  ID --> Receive["Store.receive 投影并打时间戳"]
  Receive -->|记录中| Log[("frames.jsonl")]
  Receive --> Latest["该雷达 latest 与状态"]
  Latest --> HTTP["快照 GET"]
  Latest --> WS["每客户端按帧号推送最新帧"]
  WS --> Hook["api.listen 与 useLive"]
  Hook --> Samples["samples 按雷达和槽位回溯"]
  Samples --> SVG["Fan 或 Unified 与目标表"]
```

### 记录与历史回放

```mermaid
flowchart TB
  Start["开始记录"] --> Meta["Store.start 写几何快照与开始事件"]
  Meta --> Frames["双路帧串行写入"]
  Frames --> Stop["Store.stop 关闭并更新状态"]
  Stop --> Files[("metadata.json / frames.jsonl / events.jsonl")]
  Files --> Read["详情与帧分页接口"]
  Files --> Export["按行生成 CSV"]
  Read --> Exp["api.experiment"]
  Photos["抓拍元数据"] -->|按 session_id 过滤| Exp
  Exp --> Chart["Analytics 曲线与复核"]
  Exp --> Clock["App.tick 与 stampAt"]
  Clock --> Window["upper 与 windowAt"]
  Window --> Replay["Monitor 历史轨迹"]
  Clock --> Match["选择不晚于游标的最近照片"]
```

### 相机与抓拍

```mermaid
flowchart LR
  H["H65 / V4L2"] --> Cap["Camera.acquire"]
  Cap --> Buffer["最新原始帧与采集时间"]
  Buffer --> Fresh{"Camera.jpeg 新鲜且可用"}
  Fresh -->|否| Wait["流等待新帧，抓拍不可用"]
  Fresh -->|是| Cache["编码锁与按时间戳共享的 JPEG"]
  Cache --> Stream["MJPEG 分块响应"]
  Cache --> Capture["Store.capture"]
  Capture --> JPG[("JPEG 与 JSON")]
  Capture -->|有当前实验| Event[("capture 事件")]
  Stream --> Img["Picture 实时 img"]
  JPG --> Review["按抓拍 ID 读取图片"]
```

## 工程目录与模块职责

源码根目录由 [backend/main.py](./backend/main.py) 自身的位置确定。以下为正式文件。表中类型名与函数名可直接搜索。根目录遗留的独立试验脚本和虚拟环境不属于启动链。

| 文件 | 核心入口、输入与输出 | 调用关系与变更影响 |
|---|---|---|
| [backend/__init__.py](./backend/__init__.py) | 空包入口，无业务函数 | 保持 `python -m backend.main` 的包布局 |
| [backend/main.py](./backend/main.py) | `create_app(cfg)`、内部 `lifespan` 和各路由。配置 → ASGI 应用 | 装配 Store、Radar、Camera，负责锁、协议响应、静态页面及退出 |
| [backend/radar.py](./backend/radar.py) | `decode`、`parse`、`Parser.feed`、`Worker`、`Radar.acquire`。串口字节 → 帧字典 | Worker 也供相机继承。符号、时间与状态变化影响实时及归档 |
| [backend/camera.py](./backend/camera.py) | `Camera.acquire/fresh/jpeg`。V4L2 → 最新帧或 JPEG 三元组 | 同时服务视频与抓拍。修改锁或新鲜度影响全部客户端 |
| [backend/geometry.py](./backend/geometry.py) | `geometry(config)` → 模型，`project(target, pose)` → 派生字段 | 前者在建应用时执行，后者由 Store 调用。影响显示和新实验 |
| [backend/storage.py](./backend/storage.py) | `save/rows/export`、`Store.receive/start/stop/event/capture/status` | 帧、照片 → 文件及查询结果。影响历史兼容、性能与恢复 |
| [backend/gimbal.py](./backend/gimbal.py) | CRC-16/CCITT-FALSE、帧编解码、PAN_SET/STOP/ACK、`FrameStreamParser`、`controller_step`、`VirtualServo`、`GimbalConfig` | 纯协议/舵机模型，无 pyserial/FastAPI 依赖；字节向量/限速/PWM 与 MATLAB v4.2 对齐，见 docs/gimbal_serial.md |
| [backend/gimbal_service.py](./backend/gimbal_service.py) | `GimbalService` 线程、`SerialTransport`/`LoopbackTransport`、ACK 校验重试/STOP、目标租约、`check_health()` 掉线检测 | 自动检测/重连/限速发送；Linux 物理掉线（路径/fd/节点身份/ioctl）立即降级 disconnected 并记录 `last_disconnect_reason` |
| [backend/gimbal_follow.py](./backend/gimbal_follow.py) | `GimbalFollowBridge` 线程、`GimbalFollowConfig`：TrackResult.predicted_* → bearing（相对云台轴心）→目标租约；`GET/POST /api/gimbal/follow` | 仅 tracking/coasting且initialized+新鲜+端口在线才跟随；无有效/过旧/离线清目标停发；手动aim/stop自动pause；不修改算法或串口服务，无硬件的桥接单测见 `tests/test_gimbal_follow.py` |
| [backend/serial_detect.py](./backend/serial_detect.py) | `discover_serial_ports`、`rank_serial_ports`（udevadm/sysfs）、排除雷达端口/hints/歧义判定 | Linux 云台下位机串口只读识别；不打开不写候选；`GET /api/gimbal/ports` |
| [backend/tracking/](./backend/tracking/) | `models.py`、`base.py`（Protocol）、`registry.py`（可注册 B/D/实验算法）、`kalman.py`（B CV-KF、D 径向速度 CV-EKF）、`multi.py`（可选实验多目标包装）、`service.py`（适配线程） | 算法纯 NumPy/dataclass，不 import 框架；D 可逐速度/逐帧回退 B；`set_algorithm/reset` 运行时切换；见 docs/tracking.md |
| [tests/](./tests/) | `test_geometry.py`、`test_gimbal.py`、`test_gimbal_pty.py`（PTY+掉线回归）、`test_serial_detect.py`、`test_tracking.py`、`test_gimbal_follow.py`（方位/暂停/恢复/丢失/过期/云台离线清目标）、`test_tracking_live.py`（revision/live snapshot）、`test_target_modes.py`（单目标去重/双雷达优先/3帧重捕/槽位改名/多航迹/模式切换）、`test_follow_smoothing.py`（方位低通/死区/大跳/丢失重置）、`test_target_selection.py`（目标点选/邻近回退/自动最大变化/服务API/跨模式保留）、`test_near_defense.py`（四层云台近距离干扰防御/服务烟测） | 无硬件/回环 unittest，当前 **86 项**；覆盖前述全部 + 单/多目标与桥接平滑 |
| [docs/](./docs/gimbal_serial.md) | `gimbal_serial.md`、`tracking.md`、`DEPLOYMENT_AND_CALIBRATION.md`；根另有 `RADARSENSE_TRACKING_SCHEME_ANALYSIS.md`、`RADARSENSE_PROJECT_ASSESSMENT.md` | 阶段二/三实现、实物标定、跟踪方案与历史评估文档 |
| [config.yaml](./config.yaml) | 完整部署参数 | 在 Python 模块加载时读取，变更需重启 |
| [requirements.txt](./requirements.txt) | Python 运行依赖精确版本 | 决定目标架构 wheel 可用性 |
| [install.sh](./install.sh) | 选择或创建 venv，安装 wheel，执行 pip check | 只准备 Python 依赖 |
| [start.sh](./start.sh) | 进入根目录并 exec Python | 启动进程、工作目录、虚拟环境及退出信号 |
| [frontend/index.html](./frontend/index.html) | 根节点和模块入口 | Vite 生成 HTML 与指纹资源引用 |
| [frontend/src/main.tsx](./frontend/src/main.tsx) | `createRoot` 挂载 App，引入 CSS | 影响整个页面入口 |
| [frontend/src/App.tsx](./frontend/src/App.tsx) | `App`、`route`、`Selector`、内部 `select/nav/load/tick` | URL、实验 ID、时间轴 → Monitor 或延迟加载的 Analytics |
| [frontend/src/Monitor.tsx](./frontend/src/Monitor.tsx) | `Monitor/useLive/Picture/Info/Timeline` | 实时帧或历史切片 → 雷达图、表格、视频、操作栏。Picture 也供分析页使用 |
| [frontend/src/Radar.tsx](./frontend/src/Radar.tsx) | `Logo/Radar/Fan/Unified`，`point/polar/arc` | 槽位路径与位姿 → SVG。影响比例、边界、标签与点选 |
| [frontend/src/Analytics.tsx](./frontend/src/Analytics.tsx) | `Analytics/Chart`，内部 `axes` 和触发方式格式化 | 实验及所选照片 → 指标、曲线、轨迹、复核和下载 |
| [frontend/src/api.ts](./frontend/src/api.ts) | `decode/request/listen/experiment` 及状态、记录、图片、CSV 封装 | 文本 → 无损时间戳及页面数据。影响错误处理、翻页和重连 |
| [frontend/src/types.ts](./frontend/src/types.ts) | `ID/Frame/Target/Device/Status/Session/Photo/Geometry/Experiment/Player` 等 | 供组件共享，类型只覆盖客户端所用字段 |
| [frontend/src/playback.ts](./frontend/src/playback.ts) | `offset/upper/stampAt/windowAt/continuous/samples/inRange/describe` 等 | 时间、测量 → 时窗、轨迹、可见性和提示，Live 与 Replay 共用 |
| [frontend/src/style.css](./frontend/src/style.css) | 全局变量、网格、状态、图形与媒体查询 | 调整尺寸需一起验证控制栏、图片与图表 |
| [frontend/package.json](./frontend/package.json) | 依赖和 `dev/check/build` 脚本 | 驱动 npm 开发与构建 |
| [frontend/package-lock.json](./frontend/package-lock.json) | 锁文件版本 3，记录解析依赖与完整性信息 | 由 npm ci 使用，依赖变更需一起审查 |
| [frontend/tsconfig.json](./frontend/tsconfig.json) | ES2023、严格类型、Bundler 解析、noEmit | 覆盖 src 和 Vite 配置，产物由 Vite 生成 |
| [frontend/vite.config.ts](./frontend/vite.config.ts) | `defineConfig`、React 插件及代理 | 决定开发端口和 HTTP、WS 目标，不改变正式监听 |
| [.gitignore](./.gitignore) | Git 排除规则 | 避免运行数据、凭据及构建输出混入新提交 |

## 开发环境搭建

> **当前分支实测**：树莓派 venv `~/.venvs/radarsense` 实际 Python **3.13.5**（原目标3.11），`pip check` 通过；Node **v20.19.2**/npm9.2.0 可 `npm run check`/`npm run build`（满足 Vite `^20.19.0` 或 `>=22.12.0`，旧推荐22.22不是硬限制）。`npm run build` 有 Analytics 单块>500KB提示但成功。以下原环境说明保留。

### 运行与开发依赖

| 位置 | 依赖与职责 |
|---|---|
| 树莓派 Python 3.11 | FastAPI 0.168.3、Uvicorn 0.58.0、websockets 17.4、pyserial 3.5、NumPy 2.4.6、opencv-python-headless 5.1.0.95、PyYAML 6.0.5 |
| 浏览器打包依赖 | React 与 react-dom 19.3.1、ECharts 6.1.0、lucide-react 1.94.0、lossless-json 4.3.4 |
| PC 或独立构建环境 | npm、Vite 7.3.8、TypeScript 5.9.3、@vitejs/plugin-react 5.2.0 及锁定的类型包。Vite 所需 Node 为 `^20.19.0` 或 `>=22.12.0`，推荐 22.22.0 |
| 单独准备的测试工具 | pytest、httpx、Playwright、浏览器等未列入本工程正式依赖。验收工具不要装进正式源码目录 |

**树莓派**按[部署步骤](./USER_GUIDE.md#首次安装与部署)完成安装。`RADARSENSE_VENV` 选择虚拟环境。`RADARSENSE_CONFIG` 选择完整配置，当前机制不会把局部覆盖项合并到默认文件。没有运行实例且确认设备空闲时再启动。

```bash
cd "$HOME/RadarSense"
export RADARSENSE_VENV="$HOME/.venvs/radarsense"
bash install.sh
cp -n config.yaml config.local.yaml
export RADARSENSE_CONFIG="$PWD/config.local.yaml"
nano "$RADARSENSE_CONFIG"
```

```bash
bash start.sh
```

**PC 联调**。让树莓派保持唯一一份采集服务。在开发副本内设置实际有线地址。Vite 默认代理目标是本机 127.0.0.1:8100，PC 与板端分离时必须覆盖。

```bash
cd "$HOME/RadarSense/frontend"
node -v
npm -v
npm ci
export RADARSENSE_BACKEND=http://192.168.77.221:8100
npm run dev
```

打开终端显示的本机地址，默认端口 5174。`/api` 代理设置 changeOrigin、timeout 0，`/ws` 使用 WS 升级和 Origin 重写。用开发者工具核对接口、升级握手及视频流。不要把代理暴露给不可信网络。不要同时启动另一个真实采集后端。

### 生产构建与交付

在独立源码副本的 frontend 目录运行。`npm run build` 自带 `npm run check`，单独执行 check 便于提前定位类型错误。

```bash
npm ci
npm run check
npm run build
test -s dist/index.html
find dist -type f -empty
(cd dist && find . -type f -exec sha256sum {} +) > ../dist.sha256
```

将同版源码、完整 dist 与校验清单带到树莓派独立候选目录，保留旧版可恢复副本。目标机在候选工程根目录执行以下检查。清单来自上一步，作为交付校验附件保存。

```bash
(cd frontend/dist && sha256sum -c ../../dist.sha256)
find frontend/dist -type f -empty
sync -f frontend/dist
```

确认无空文件，HTML 引用和按需加载的分析页模块均存在。仅在实验已保存、进程归属确认后，通过正常停服流程切换同版文件。保留本机配置与数据目录。启动后逐项验证 `/`、`/analytics`、`/api/status` 和 `/docs`。发现资源损坏时回退到校验过的整套版本，避免混用跨版本文件。正式运行不需要 Vite、npm 或图形桌面。

## LD2450 通信协议

`Radar.acquire` 以配置的 256000 波特打开串口，使用 pyserial 的 8 数据位、无校验、1 停止位默认值，读超时 0.2 秒，独占请求开启。每次读 1 到 4096 字节。程序不发送雷达配置命令。

**帧布局**按零起始字节编号，以下区间包含首尾。

| 绝对偏移 | 长度 | 内容 |
|---|---:|---|
| 0–3 | 4 | 固定头 `AA FF 03 00` |
| 4–11 | 8 | 槽位 1 |
| 12–19 | 8 | 槽位 2 |
| 20–27 | 8 | 槽位 3 |
| 28–29 | 2 | 固定尾 `55 CC` |

`struct.iter_unpack("<4H", raw[4:28])` 每次取四个小端无符号 16 位值。槽位 $k$ 的起址为 $4+8(k-1)$。

| 槽内偏移 | 字段 | 解码 |
|---|---|---|
| 0–1 | X，mm | 特殊符号位 |
| 2–3 | Y，mm | 特殊符号位 |
| 4–5 | 径向速度，cm/s | 特殊符号位 |
| 6–7 | 距离分辨率，mm | 无符号，不走 decode |

四个原始字全零才跳过该槽。空帧有效，返回空数组。前三项按最高位置 1 为正，低 15 位为幅值。最高位为 0 时取负。该规则和有符号补码的正负判断不同。

```python
def decode(v):
    return (v & 0x7fff) if v & 0x8000 else -(v & 0x7fff)
```

```text
AA FF 03 00 0E 03 B1 86 10 00 40 01
00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00
55 CC
```

| 字节 | 小端字 | 推导 |
|---|---|---|
| `0E 03` | `0x030E` | 最高位 0，幅值 $3\times256+14=782$，X = −782 mm |
| `B1 86` | `0x86B1` | 最高位 1，去掉该位为 `0x06B1`，$6\times256+177=1713$，Y = +1713 mm |
| `10 00` | `0x0010` | 幅值 16，最高位 0，速度 −16 cm/s，即 −0.16 m/s |
| `40 01` | `0x0140` | $256+64=320$ mm |

若直接按 int16 读取，X 会成 +782，Y 会成负数。此帧仅槽 1 有效。局部距离为 $\sqrt{x_{mm}^2+y_{mm}^2}/1000$，角度为 $\operatorname{atan2}(x_{mm},y_{mm})$ 转度，约 1.883 m、−24.54°。

`Parser.feed` 将输入接到缓冲区并查找头。未找到时保留至多 3 个可能构成下次帧头的末尾字节。头前垃圾计入 skipped，剩余不足 30 字节就等待。尾不符时只前移 1 字节重新搜索。匹配时消费 30 字节并继续处理粘包。当前仅检查头尾，没有额外校验和。`raw_frame` 保存大写十六进制、字节间空格。

## 双雷达统一坐标系

### 从局部量到系统量

采用水平二维模型。局部坐标以各传感器的测量原点为零，右为 $+x$、前为 $+y$。全局原点取两个名义中心的中点，正前为 $+Y$，右为 $+X$。配置给出板长 $L_A,L_B$ 与边缘净间距 $g$。实测中心距非空时直接采用实测值，否则按平行安装的近似式计算。

$$
d=\frac{L_A}{2}+g+\frac{L_B}{2},\qquad
\mathbf t_i=\begin{bmatrix}s_i d/2+\delta_{ix}\\\delta_{iy}\end{bmatrix},
\quad s_A=-1,\quad s_B=+1
$$

修正沿系统轴施加，不随板旋转。令 $\theta_i=\mathrm{yaw}_i\pi/180$，向右偏为正。`geometry` 计算安装位姿，`project` 计算 $P_i=R_i p_i+\mathbf t_i$。先旋转后平移，等价的齐次矩阵写法如下。

$$
\begin{bmatrix}X\\Y\\1\end{bmatrix}=
\underbrace{\begin{bmatrix}1&0&t_{ix}\\0&1&t_{iy}\\0&0&1\end{bmatrix}}_{T_i}
\underbrace{\begin{bmatrix}\cos\theta_i&\sin\theta_i&0\\-\sin\theta_i&\cos\theta_i&0\\0&0&1\end{bmatrix}}_{R_i^{(h)}}
\begin{bmatrix}x\\y\\1\end{bmatrix}
$$

$$
X=x\cos\theta_i+y\sin\theta_i+t_{ix},\quad
Y=-x\sin\theta_i+y\cos\theta_i+t_{iy}
$$

$$
D=\operatorname{hypot}(X,Y),\qquad
\phi=\frac{180}{\pi}\operatorname{atan2}(X,Y)
$$

`atan2` 的第一个参数为 X。仅当 $D>10^{-12}$ m 时输出全局角度，否则 `global_angle_deg` 为 `null`。局部角度仍按协议解析器处理。速度始终是传感器径向分量。可用局部正前方单位向量检验符号，偏角 +90° 时该向量指向全局正 X。

**理论校验**。在零偏角、零修正、$d=0.09$ m 时，A 原点 $(-0.045,0)$ 加局部 $(0.045,2)$，B 原点 $(0.045,0)$ 加局部 $(-0.045,2)$，都得到 $(0,2)$ m、距离 2 m、角度 0°。这与本机当前 ±31° 的配置是两组条件。

### 几何与历史边界

每路从修正后的原点沿偏角左右各 60° 画 6 m 扇区。`Unified` 在同一画布保留两条边界，用 SVG 裁剪得到交集。`Store.start` 记录实际生效模型，`Store.receive` 保存投影字段。回放依据 `meta.geometry` 和记录中的全局值。历史缺失时不替原始文件补算，保留局部显示。快照存储有效位姿，不等于保存整份 YAML。

| 概念 | 解决的问题 | 当前范围 |
|---|---|---|
| 坐标统一 | 在同一参考系表达各路测量 | 已实现旋转和平移 |
| 空间标定 | 实测估计偏移、偏角和误差 | 支持人工填参，未自动标定 |
| 目标关联 | 确定两路点是否来自同一物体 | 未实现 |
| 多目标跟踪 | 跨帧维护目标身份 | 只有短时槽位轨迹 |
| 数据融合 | 将匹配观测合成估计值 | 未实现，不能推导人数 |

### 当前分支更新：MATLAB v4.2 推荐安装基准（2026-12-20）

上文 P5-A 的 `center` 模式（原点近似板中心、横向长度+净间距公式）原样保留并仍受 `backend/geometry.py` 支持；当前正式 `config.yaml` 改用 MATLAB v4.2 `recommended_layout` 名义基准（实物尚未安装验证）：

- `origin_mode: front_center`：配置 `radars` 的 x/y 是**封装几何中心**；探测原点 `O=C+R[0;L/2]` 沿各自 yaw 前向偏移 `L/2`。全局公式不变：`R=[[cosθ,sinθ],[-sinθ,cosθ]]`，`P_global=O+R·P_local`，角度 `atan2(X,Y)`，右偏正。`geometry()` 返回的 `radars.A.x_m/y_m` 是实际投影用**前端面原点**（不再是几何中心），另返回 `center_x_m/center_y_m/package_length_m`；`radar_a_width_m/radar_b_width_m` 校验/记录但不参与二维投影；`reference` 写入模型。
- 当前值：`radar_a_length_m:0.044`、`radar_b_length_m:0.044`、宽均 `0.015`；`gap_m:0.389350298581`（MATLAB 推荐矩形间隙记录值，`center_distance_m`非空时不参与计算）；`center_distance_m:0.425`；`yaw_a_deg:31.25`、`yaw_b_deg:-31.25`；A/B `offset_a_y_m=offset_b_y_m:0.00625`、X 偏移0。中心 A=(-0.2125,0.00625)m、B=(+0.2125,0.00625)m；前端面原点约 (-0.2010869883,0.0250580612)/(+0.2010869883,0.0250580612)m、yaw同上，与 MATLAB `recommended_layout.m` 数值一致。旧样例 `gap_m:0.40`/±31°外展/50mm板是主分支 P5-A 历史值，不再是当前配置。
- 修改几何/长度/原点约定会改变新帧投影、前端扇区和之后新实验的 `meta.geometry`；旧实验按自身快照保留不重算。请先在 [实物部署与标定](./docs/DEPLOYMENT_AND_CALIBRATION.md) 实测，详析见 [docs/tracking.md](./docs/tracking.md) 与 `tests/test_geometry.py`。


## 后端数据采集及运行机制

1. **启动**。`start.sh` 使用 `-B -m backend.main`。模块读配置，`create_app` 先验证几何。`lifespan` 对工程根目录文件描述符申请非阻塞排他锁，构造 Store、Camera 和各 Radar。重复雷达 ID 会报错。已启用端口解析到同一实际路径时，后者标记 error 并跳过。禁用项不启动。单 worker 且不热重载，另一份工程目录不能依赖同一目录锁防重。
2. **接收顺序**。每台雷达一条守护线程和一个解析器。完成解析后调用 `Store.receive`。投影在记录锁外执行，之后在共享 RLock 中设置 Unix 时间、进程相对时间并按需写文件。返回后才在设备锁内发布 latest，更新帧计数。两路并非同时采样，时间戳为软件接收处理时间。
3. **状态与恢复**。`Worker.received` 维护最近最多 60 个单调时钟样本，状态用样本间隔估算 fps。未收帧时 age_s 可为空。状态年龄达到 2 秒时已连接状态对外报告 error/stale。雷达超过 2 秒无有效帧抛错，串口上下文释放。Worker 捕获异常，OSError 对应 disconnected，其他异常对应 error，清空时间窗口，等待约 1 秒再尝试。最新帧引用可能保留，不要仅检查它是否非空。
4. **推送**。每个 WS 连接单独保存已发送的各路 frame_id，循环仅发送在线且更新的快照，单次发送等待上限 2 秒，接收断开消息的等待窗口约 15 ms。客户端可能跳帧。没有按客户端积压的采集队列，完整分析使用记录文件。
5. **相机**。V4L2 独立线程按配置请求格式并持续替换最新图像，读失败后在 finally 释放句柄、清空图像。`Camera.jpeg` 用编码锁串行化，设备锁只保护读取与缓存更新。相同时间戳复用 JPEG，调用者传上一次时间戳可跳过重复。采集年龄必须小于 1 秒，编码后再检查。流通过 `asyncio.to_thread` 取 JPEG，无新帧时等待约 15 ms。状态在线和可抓拍的新鲜度阈值不同。
6. **退出**。Uvicorn 单 worker，优雅退出等待参数 3 秒。lifespan 对各启动线程设置 stop_event，依次用 `asyncio.to_thread(w.join, 12)` 有限等待，再停止活动实验并关目录文件描述符。超时不代表硬件已完成释放，重启前要核实旧进程已退出。
7. **当前分支扩展线程（2026-12-20）**。lifespan 在 radars/camera 后用配置构造 `GimbalService(cfg.get("gimbal"), radar_ports)`，enabled 时加入 started；`TrackingService(cfg.get("tracking"), model, radars)` 在 geometry 有效且 enabled 时加入 started。
   - 云台线程：默认10Hz，维护 `_transport/_parser/_ctrl/目标租约`；每轮 `SerialTransport.check_health()` 检查配置路径存在、fd `fstat` 有效、打开时保存的 `(st_dev,st_ino,st_rdev)` 节点身份未变、`in_waiting` ioctl 不报 EIO/ENXIO。任一失败（物理拔掉/路径消失/重枚举为不同节点）→ 关旧 fd、`port=null`、`state=disconnected`、`error/last_disconnect_reason` 写原因、`next_detect=0` 立即重检/重连。写/读异常也在 `_exchange` 捕获并同样降级，**空闲不发指令时也能发现，不再等下次写/ACK 超时**。打开时按 MATLAB v4.2 释放 DTR/RTS→flush→等待 `boot_delay_s:1.5`→flush；ACK 校验 seq/acked_type/status/applied_angle，超时 `ack_retries` 重试，错误 state=error；成功 ACK 恢复 connected；STOP/退出时释放。`LoopbackTransport` 用 `VirtualServo` 无 OS 串口，不模拟真实 TTL/PWM。
   - 跟踪线程：默认 `poll_hz:50` 轮询雷达 `status()`（connected）与 `latest`（timestamp age≤`max_frame_age_s:.5`，以 `(frame_id,timestamp_ns)` 去重）；把有限 `global_x_m/global_y_m`（来自 geometry 投影）和 `speed_m_s`（径向 m/s）转为 Observation，radar 原点取 geometry 的有效 x_m/y_m（当前前端面基准）。每 `1/rate_hz=0.1s` 调当前算法 `update(pending,实际dt)`，空/无新目标也调用以便 coasting/lost；算法异常写 state=error/last_error 不杀采集线程。`set_algorithm(name)` 通过 registry 新建算法并清 pending/latest/steps，不写回配置；`reset()` 清航迹/计数。当前单主目标。新增 `live_snapshot()` 与 `revision`：每次算法 update/切换/reset 递增；WS订阅只发轻量快照（见接口章节）。
   - 自动跟随线程（2026-12-21）：`GimbalFollowBridge(cfg.tracking.gimbal_follow, tracking, gimbal)`，runnable要求 tracking.runnable 且 gimbal.enabled。配置 `enabled:true, center_x_m:0.0, center_y_m:-0.12, rate_hz:20.0, hold_ms:300, max_track_age_s:0.5`（2026-12-24后机械轴心；与排除圆同步）。每 tick 先看 `gimbal.status().port`（离线/无端口→清目标+state=gimbal_unavailable）；读 `tracking.live_snapshot()`（非running/无latest→no_track；latest.initialized=false/status非tracking/coasting→tracking_lost且clear_target；last_update_age_s>max→stale_track且clear_target）；取 `predicted_x_m/y_m`（缺失时退回x_m/y_m，须有限）；bearing=`degrees(atan2(px-center_x, py-center_y))`；调用 `gimbal.set_target_bearing(bearing, hold_ms)` 刷新租约，records last_bearing_deg/last_input/last_action_age_s/commands。`pause(reason)` 只清目标不发STOP（供手动aim）；`set_enabled(false)`清目标并发起 `gimbal.request_stop()`，`set_enabled(true)`恢复；状态state: paused/starting/waiting/active/gimbal_unavailable/no_track/tracking_lost/stale_track/error。手动 `/api/gimbal/aim`/`stop` 会先pause自动跟随；要恢复自动发 `POST /api/gimbal/follow {"enabled":true}`。`/api/status`顶层新增gimbal_follow摘要；`GET /api/gimbal/follow`完整状态。注意：**既有前端“自动联动”开关按钮没有接入，不由按钮控制**；自动跟随由配置 enabled 默认true启动，安全停止可先POST follow false或手动stop（都会暂停它）。

采集路径里已有同步文件写入。不要在设备锁、Store 锁或采集回调里追加网络、舵机等待或长计算。需要完整历史时走既有存储路径。低延迟控制另取只读快照，用有界队列或覆盖式最新值，超时丢弃。

## 完整接口文档

部署基址以 `server.host` 和 `server.port` 为准。下表列出主分支 P5-A 的 19 个业务 HTTP 路由，以及单独注册的 WebSocket。成功 HTTP 默认 200。参数为“无”时不用查询串或请求体。原表的 3 个 POST 无请求体，实际调用会改变设备侧文件或记录状态。**当前分支更新（2026-12-20）**：新增 `/api/gimbal/*`、`/api/tracking/*` 共 **9** 个HTTP路由（见本节末尾“当前分支新增/变更接口”，含2026-12-21的 `/api/gimbal/follow` GET/POST）及新 WebSocket `/ws/tracking`；新 POST 中 `/api/gimbal/aim`、`/api/tracking/algorithm`、`/api/gimbal/follow` 带 JSON 请求体；`/api/status` 新增 `tracking`、`gimbal_follow`，`gimbal` 不再是固定 disabled。原下表/示例保留为 P5-A 基线。

类型记号见[核心数据结构](#核心数据结构)。`T?` 表示允许 null，`T[]` 为数组，`map` 为按雷达 ID 索引的对象。JSON 例号对应下方同编号示例。相同数据结构共用示例。媒体及文件响应直接列出原始格式。

| 方法 | URL | 请求参数 | 成功响应及示例 | 常见错误 | 用途 |
|---|---|---|---|---|---|
| GET | `/api/health` | 无 | ok 布尔、pid 整数，例 1 | 进程不可达时无 HTTP 响应 | 存活及进程核对 |
| GET | `/api/status` | 无 | 例 2 的全部字段，包含设备、记录和几何 | 500 | 首屏与状态轮询 |
| GET | `/api/devices` | 无 | 例 2 中的 radars、camera、gimbal、alarm | 500 | 排查硬件 |
| GET | `/api/geometry` | 无 | Geometry，例 2 的 geometry 对象 | 405 不允许写入 | 确认生效位姿 |
| GET | `/api/radar/status` | 无 | map 到 Device，例 2 的 radars 对象 | 设备错误通常仍为 200 | 查看帧率及跳过字节 |
| GET | `/api/radar/latest` | 无 | map 到 Frame?，例 3 | 未收到为 null | 快照检查 |
| GET | `/api/radar/{radar_id}/latest` | 路径字符串 A 或 B，区分大小写 | Frame?，例 3 的 A 对象或 null | 404 未知 ID | 读取单路快照 |
| GET | `/api/camera/status` | 无 | Device，例 2 的 camera 对象 | 未连接通常仍为 200 | 查分辨率及 fps |
| GET | `/api/camera/stream` | 无 | multipart 连续 JPEG，例 8 | 503 建连时相机不可用 | 浏览器预览 |
| POST | `/api/camera/capture` | 无 | Photo，例 4 的单个对象 | 503 离线或过期、500、507 | 写入一张 JPEG |
| GET | `/api/captures` | 无，不支持按会话传参 | Photo[]，例 4，按时间降序 | 500 读取失败 | 在客户端按 session_id 筛选 |
| GET | `/api/captures/{id}` | 路径字符串 capture_id | image/jpeg 二进制，例 8 | 404 不存在或格式不对 | 照片复核 |
| POST | `/api/recording/start` | 无 | Session，例 5a | 409 已在记录、500、507 | 创建实验 |
| POST | `/api/recording/stop` | 无 | Session，例 5b，检查 state 和 error | 409 未记录、500、507 | 收尾及检查保存结果 |
| GET | `/api/recording/status` | 无 | 例 2 的 recording 对象或例 6 | 500 | 刷新恢复记录提示 |
| GET | `/api/sessions` | 无 | Session[]，例 5c，按 start_ns 降序 | 500 元数据异常 | 实验选择器 |
| GET | `/api/sessions/{id}` | 路径字符串 session_id | Session，例 5a 或 5b | 404、500 | 当前实验从内存读，其他从元数据读 |
| GET | `/api/sessions/{id}/frames` | 路径 session_id，查询 page、page_size | page、page_size 整数，items 为 Frame[]，has_more 布尔，例 7 | 404、422 参数越界、500 | 历史回放 |
| GET | `/api/sessions/{id}/export` | 路径字符串 session_id | text/csv 流，例 8 | 404，传输中断需核对行数 | 下载可读取的全部完整帧 |
| WS | `/ws/radar` | 直接连接，无订阅参数 | 每条文本为一个 Frame，例 3 的 A 对象 | 来源不允许会在接受前拒绝，连接中断需重连 | 实时推送 |

**分页与 ID**。page 从 1 开始，默认 1。page_size 默认 100，允许 1–1000，均为整数。超出末尾正常返回空 items 和 false。程序生成的 ID 是不带横线的 32 字符十六进制 UUID，文件查找校验长度 32 和字母数字。没有雷达历史写入、标定修改、删除照片或判定结果接口。

**异常约定**。常见错误体为 `{"detail":"unknown radar"}`、`{"detail":"already recording"}` 或 `{"detail":"camera unavailable or stale"}`。422 通常返回 detail 数组。OSError 的 errno 28 转为 507，其余 OSError 为 500。未捕获异常可能不是 JSON。停止记录遇到部分文件错误仍可能以 200 返回 `state: error`，务必检查。跨域默认关闭，只有配置了明确来源才启用 CORS。WS 检查 Origin，同一 HTTP Host、无 Origin 或明确允许的来源可连接。拒绝分支使用关闭码 1008，握手时客户端可能看到 HTTP 拒绝。

**页面和工具路由**。存在 `frontend/dist/index.html` 时，GET `/`、GET `/analytics` 返回同一 HTML，GET `/assets/{path}` 返回对应静态文件。缺少资源可能 404。FastAPI 提供 GET `/openapi.json`（JSON）、`/docs`、`/redoc`、`/docs/oauth2-redirect`（HTML）。它们不在上述业务表内。自动文档页面的依赖与已打包业务前端不同，断网时可直接读取 OpenAPI。返回字典和流并未全部声明响应模型，OpenAPI 中的空 schema 不能用来推断返回字段。

### 响应示例

以下是按源码整理的示意数据，使用示例 ID 和时间，不代表实际实验。例 2 可按表中指示直接取对应子对象作为独立接口的响应。各例表示不同请求时刻。

**例 1，进程健康**

```json
{"ok":true,"pid":1234}
```

**例 2，设备、记录和几何总览**

```json
{
  "radars": {
    "A": {"state":"connected","frames":30,"error":null,"timestamp_ns":1700000000100000000,"failures":0,"radar_id":"A","bytes_received":900,"skipped_bytes":0,"fps":11.2,"age_s":0.02},
    "B": {"state":"connected","frames":29,"error":null,"timestamp_ns":1700000000090000000,"failures":0,"radar_id":"B","bytes_received":870,"skipped_bytes":0,"fps":11.1,"age_s":0.03}
  },
  "camera": {"state":"connected","frames":50,"error":null,"timestamp_ns":1700000000100000000,"failures":0,"resolution":[1280,720],"fps":20,"age_s":0.02},
  "gimbal": {"state":"disabled"},
  "alarm": {"state":"disabled"},
  "recording": {"recording":false,"session_id":null,"frames":0,"error":null},
  "geometry": {
    "enabled":true,"layout":"horizontal","gap_m":0.4,
    "radar_a_length_m":0.05,"radar_b_length_m":0.05,
    "center_distance_m":0.45,"source":"computed",
    "radars":{"A":{"x_m":-0.225,"y_m":0,"yaw_deg":-31},"B":{"x_m":0.225,"y_m":0,"yaw_deg":31}},
    "range_m":6,"half_angle_deg":60
  }
}
```

**例 3，双路最新帧**。此例采用平行、中心距 90 mm、无修正的理论条件。单路接口及 WS 直接返回 A 的值，不再包 A 键。B 暂未收到帧。

```json
{
  "A": {
    "radar_id":"A","frame_id":8,"timestamp_ns":1700000000100000001,
    "relative_time_ms":720.25,"target_count":1,
    "raw_frame":"AA FF 03 00 2D 80 D0 87 00 00 40 01 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 55 CC",
    "targets":[{
      "slot":1,"valid":true,"x_mm":45,"y_mm":2000,"x_m":0.045,"y_m":2,
      "speed_cm_s":0,"speed_m_s":0,"resolution_mm":320,
      "distance_m":2.0005061859439475,"angle_deg":1.2889375601868953,
      "global_x_m":0,"global_y_m":2,"global_distance_m":2,"global_angle_deg":0
    }]
  },
  "B":null
}
```

**例 4，抓拍列表**。抓拍 POST 只返回数组内的一个对象。未记录时 session_id 为 null。

```json
[{
  "capture_id":"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb",
  "session_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
  "timestamp":1700000000050000001,
  "filename":"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb.jpg",
  "resolution":[1280,720],"trigger_type":"manual"
}]
```

**例 5a，开始记录**。为便于展示，例 5 使用几何关闭时的最简快照。启用时替换为例 2 的 geometry 对象。

```json
{"session_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","state":"recording","geometry":{"enabled":false},"start_ns":1700000000000000000,"frames":0}
```

**例 5b，停止记录或已结束的详情**

```json
{"session_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","state":"finished","geometry":{"enabled":false},"start_ns":1700000000000000000,"end_ns":1700000000200000000,"frames":1,"error":null}
```

**例 5c，实验列表**

```json
[{"session_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","state":"finished","geometry":{"enabled":false},"start_ns":1700000000000000000,"end_ns":1700000000200000000,"frames":1,"error":null}]
```

**例 6，记录中**

```json
{"recording":true,"session_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","frames":1,"error":null}
```

**例 7，历史帧分页**。一个空目标帧仍计入实验帧数。

```json
{"page":1,"page_size":500,"has_more":false,"items":[
  {"radar_id":"B","frame_id":11,"timestamp_ns":1700000000100000000,"relative_time_ms":921.5,"target_count":0,"targets":[],"raw_frame":"AA FF 03 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 55 CC"}
]}
```

**例 8，非 JSON 响应**。图片直接返回 JPEG 字节。MJPEG 响应头为 `multipart/x-mixed-replace; boundary=frame`，每一部分以 CRLF 分行。CSV 通过 Content-Disposition 提供文件名，下面列出分块形态及 CSV 首行。

```text
--frame
Content-Type: image/jpeg

<JPEG 字节>
```

```csv
radar_id,frame_id,timestamp_ns,relative_time_ms,raw_frame,target_count,targets
```

### 调用示例

在能到达树莓派的终端执行。将示例地址换成实际监听地址。

```bash
BASE=http://192.168.77.221:8100
curl -fsS "$BASE/api/status"
curl -fsS "$BASE/api/geometry"
curl -fsS "$BASE/api/radar/A/latest"
curl -fsS "$BASE/api/sessions"
read -r -p '输入已有实验 ID：' SID
curl -fsS "$BASE/api/sessions/$SID/frames?page=1&page_size=10"
curl -fS "$BASE/api/sessions/$SID/export" -o "frames-$SID.csv"
```

Python 读取单次快照并接收两条推送。使用已装有 websockets 的项目虚拟环境运行，Python 整数保留纳秒精度。

```python
import json
from urllib.request import urlopen
from websockets.sync.client import connect

host = "192.168.77.221:8100"
with urlopen(f"http://{host}/api/geometry", timeout=5) as r:
    print(json.load(r))
with connect(f"ws://{host}/ws/radar", proxy=None) as ws:
    for _ in range(2):
        frame = json.loads(ws.recv(timeout=5))
        print(frame["radar_id"], frame["timestamp_ns"], frame["targets"])
```

**以下为写操作示例**。仅在批准的独立测试环境中按需逐条执行。先确认没有其他操作者在记录。开始失败时不要继续，避免停止别人的实验。每条命令都不带请求体。

```bash
BASE=http://192.168.77.221:8100
curl -fsS "$BASE/api/recording/status"
curl -fsS -X POST "$BASE/api/recording/start"
```

```bash
curl -fsS -X POST "$BASE/api/camera/capture"
```

```bash
curl -fsS -X POST "$BASE/api/recording/stop"
```

### 当前分支新增/变更接口（2026-12-20）

| 方法 | 路径 | 请求 | 成功/错误与作用 |
|---|---|---|---|
| GET | `/api/gimbal/status` | 无 | 实时 state/mode/port/error、detection 摘要、travel_deg/command_count、target_bearing_deg/target_age_s、ttl_ms、stop_pending、frames_sent/acks_ok/ack_timeouts/protocol_errors、last_seq/last_command/last_ack/last_frame、serial_open_trace、handshake_warning、**last_disconnect_reason**。原 `gimbal={state:disabled}` 占位被替代 |
| GET | `/api/gimbal/ports` | 无 | Linux 自动识别排序结果：status(selected/none/ambiguous)、selected(稳定 by-id 优先)、selected_device、confidence、details（每口 device/by_id/by_path/score/classification/eligible/excluded/vendor_id/product_id/product/serial/driver/reason/hint_matched）、excluded_ports、hints、method、note。只读，不打开不写端口 |
| POST | `/api/gimbal/aim` | JSON `{"bearing_deg":number,"hold_ms"?:int}` | 禁用409、缺/非法参数422、无可用端口503（清目标）；成功登记目标租约返回 status；后台按10Hz限速发送 PAN_SET（TTL350ms），hold_ms默认 `target_timeout_ms=1000` 范围50..600000 |
| POST | `/api/gimbal/stop` | 无 | 清目标并请求 STOP，最多等待约2s返回最新状态；MCU需下次enable PAN_SET重新使能 |
| GET | `/api/gimbal/follow` | 无 | 自动跟随桥接状态：state(enabled/active/waiting/paused/...)、enabled、configured_enabled、runnable、reason、last_bearing_deg、last_input_x_m/y_m、last_action_age_s、commands、hold_ms/rate_hz/center_x_m/center_y_m/max_track_age_s/parameters |
| POST | `/api/gimbal/follow` | JSON `{"enabled":true|false}` | 恢复/暂停自动跟随；false→pause并请求STOP；true→等待有效track；非bool 422、桥接不可用 503；返回桥接状态。手动 `/api/gimbal/aim`/`stop`也会暂停自动跟随，需重新POST true恢复 |
| GET | `/api/tracking/status` | 无 | state/enabled/runnable/algorithm/available_algorithms/rate_hz/poll_hz/lookahead_s/max_frame_age_s/radial_speed_enabled/steps/observations/frames_seen/fallback_steps/last_error/last_update_age_s/effective_engine/latest/parameters。latest为TrackResult（算法、status、initialized、updated、x_m/y_m/vx_m_s/vy_m_s/speed_m_s、position_std_m、velocity_std_m_s、missed_frames、used_measurements、used_radars、predicted_x_m/y_m、details） |
| POST | `/api/tracking/algorithm` | JSON `{"algorithm":"B"\|"D"\|registry名"}` | 运行时切换（大小写不敏感），重置航迹/pending/last_result/steps；不写回配置，重启恢复 `tracking.algorithm`。未知名称/非法参数422，跟踪禁用或几何不可用相应错误；返回最新status |
| POST | `/api/tracking/reset` | 无 | 保持当前算法，重置航迹/pending/计数，返回status |

`/api/status` 与 `/api/devices`：`gimbal` 来自 `GimbalService.status()`（`connected` 在线、`disconnected` 离线、`error` 异常、`disabled` 未启用）；`alarm` 仍是 `{"state":"disabled"}` 占位（未实现）。`/api/status` 顶层增加 `tracking` 对象（同 tracking/status 摘要）。其它原数据路由/字段不变。API无鉴权；新增接口在可信网络使用。所有错误详情见 `backend/main.py` 与 `docs/gimbal_serial.md`、`docs/tracking.md`。**新增 WebSocket `/ws/tracking`（2026-12-21）**：与 `/ws/radar` 同样Origin检查（同源/配置origins）；接受后每当 tracking revision 变化（默认10Hz，包含空帧coasting/lost）发送 `{type:"tracking", revision, state, algorithm, available_algorithms, lookahead_s, effective_engine, steps, observations, fallback_steps, last_error, last_update_age_s, latest(TrackResult|null)}`；无变化不重复发，最多约20Hz循环检查disconnect；客户端断开自动重连。前端 `api.listenTracking`；Replay 不订阅。


## 核心数据结构

后端使用 Python 字典。以下按实际传输键说明，对应 [types.ts](./frontend/src/types.ts) 的类型往往只是所需字段子集。整数表示 JSON 数字中的整值，数值可含小数。下表中的可空与可缺省不同。

### Frame 与 Target

| 层级及字段 | 类型与单位 | 语义 |
|---|---|---|
| Frame.radar_id | 字符串 | A 或 B。当前 UI 只枚举这两个键 |
| frame_id | 整数，帧 | 每路随有效帧从 1 累加，服务重启重新开始，不能跨进程作全局主键 |
| timestamp_ns | 整数，Unix ns | 软件处理帧时的系统时钟。不是雷达硬件同步时刻 |
| relative_time_ms | 数值，ms | 相对 Store 创建时的单调时钟。不同会话可能共享基准，进程重启会重置 |
| target_count | 整数，0–3 | 本帧非空槽位数，等于 targets 长度 |
| targets | Target 数组 | 按槽序，仅含非空目标。无目标为 `[]` |
| raw_frame | 字符串 | 原始 30 字节的十六进制文本，可用于复核解码 |
| Target.slot | 整数，1–3 | 本帧位置，不能当作稳定身份 |
| valid | 布尔 | 当前解析器只为非空槽输出 true |
| x_mm、y_mm | 整数，mm | 特殊符号解码后的局部坐标 |
| x_m、y_m | 数值，m | 各自除以 1000 |
| distance_m、angle_deg | 数值，m、度 | 以本模块为原点的距离与角度 |
| speed_cm_s、speed_m_s | 整数 cm/s、数值 m/s | 原始有符号径向速度，后者除以 100 |
| resolution_mm | 整数，mm | 无符号距离分辨率字段 |
| global_x_m、global_y_m | 可缺省数值，m | 统一平面位置 |
| global_distance_m | 可缺省数值，m | 相对系统原点的距离 |
| global_angle_deg | 可缺省数值或 null，度 | 相对系统正前方。原点附近为 null；几何未启用时整组 global 字段缺省 |

### Device、Status、Geometry

| 对象 | 字段及类型 | 含义 |
|---|---|---|
| Device | state 字符串、error 字符串或 null | connected、disconnected、disabled、error。最后一次错误在重新收帧后清除 |
| Device | frames、failures 整数 | 线程生命周期内累计有效帧数、异常次数 |
| Device | timestamp_ns 整数或 null、age_s 数值秒或 null、fps 数值帧/秒 | 最近一帧墙钟、按单调时钟计算的新鲜度、近期采样率 |
| 雷达扩展 | radar_id 字符串、bytes_received 与 skipped_bytes 整数（字节） | 来源、累计接收量和解析跳过量 |
| 相机扩展 | resolution 可缺省整数数组 | 采集到首帧后提供 [宽, 高]，像素 |
| Status | radars 对象、camera 对象、gimbal 和 alarm 对象、recording 对象、geometry 对象；当前分支另有 tracking 对象 | 主分支 P5-A 时 gimbal/alarm 固定 disabled；**当前分支更新**：gimbal 为 `GimbalService.status()` 动态字典（state/port/error/last_ack/...），alarm 仍固定 disabled，详见新增接口/数据结构小节。前端类型没有穷举所有运行时字段 |
| Geometry | enabled 布尔 | false 时只有这一项。true 时还包含下列字段 |
| 已启用模型 | layout、source 字符串 | horizontal；computed 或 measured，后者表示直接指定中心距 |
| 已启用模型 | radar_a_length_m、radar_b_length_m、gap_m、center_distance_m、range_m 数值米，half_angle_deg 数值度 | 板长、间距、实际采用的中心距和名义显示扇区 |
| radars.A、radars.B | Pose 对象，x_m、y_m 数值米，yaw_deg 数值度 | 已含修正的有效位姿。此处 radars 与设备状态映射含义不同 |

### Session、Photo 和记录状态

| 对象 | 字段及类型 | 含义 |
|---|---|---|
| Session | session_id 字符串、state 字符串、frames 整数 | recording、finished、interrupted 或 error，双路记录行数 |
| Session | start_ns 整数、end_ns 可缺省整数，Unix ns | 实验起止。中断时可能没有结束时间 |
| Session | geometry 可缺省对象、error 可缺省字符串或 null | 开始时模型和停止结果。旧实验可能无模型 |
| Photo | capture_id 字符串、session_id 字符串或 null | 抓拍标识及关联实验，未记录时为空 |
| Photo | timestamp 整数 Unix ns、filename 字符串 | **键名不带 _ns**。值为图像采集时刻，文件名是 JPEG 基名 |
| Photo | resolution 两个整数（像素）、trigger_type 字符串 | 宽、高，当前为 manual |
| Status.recording | recording 布尔、session_id 字符串或 null、frames 整数、error 字符串或 null | 当前记录状态。空闲时 frames 归零，历史帧数查 Session |

JS 的 Number 无法保留 Unix 纳秒整数。`api.decode` 通过 lossless-json 将 16 位及以上整数转 BigInt，`offset` 先对 BigInt 做差再转毫秒，显示日期先整除 1,000,000。不要先 JSON.parse 再转 BigInt。显示时区取浏览器本地时区，联调前核对两机时钟。

### 当前分支新增数据结构（2026-12-20）

- **Observation**（`backend/tracking/models.py`，算法输入）：`radar_id:str, x_m:float, y_m:float`（全局、m），`origin_x_m/origin_y_m`（该雷达全局探测原点，m），`radial_speed_m_s:float|None`（LD2450 径向速度、m/s、正远离），`slot:int|None, timestamp_ns:int|None`。构造时校验位置/原点有限数值。
- **TrackResult**（算法输出，`to_dict()` JSON）：`algorithm,status(tracking/coasting/lost),initialized,updated,reinitialized,x_m,y_m,vx_m_s,vy_m_s,speed_m_s,position_std_m,velocity_std_m_s,missed_frames,used_measurements,used_radars,predicted_x_m,predicted_y_m,details`。未初始化/lost 的数值字段为 `None`。`details.engine`：B 为 `"B"`；D 成功更新速度为 `"D"`；整步无速度更新回退B为 `"B_fallback"`，附 `fallback_reason/speed_channel_enabled/speed_measurements_used/speed_measurements_rejected`；B 更新的 `mahalanobis_d2` 也在 details。
- **Gimbal status/last_command/last_ack**：overview 见新增接口表；`last_command` 字段 type/seq/time_ns/angle_cdeg/travel_deg/pwm_us/saturated/rate_limited；`last_ack` ok/seq/acked_type/status/applied_angle_cdeg/applied_travel_deg/crc16/time_ns/latency_ms/attempt/error。`GimbalConfig`/`CVKalmanConfig`/`RadialSpeedConfig` dataclass 参数见 `backend/gimbal.py`/`backend/tracking/kalman.py` 与 docs。
- **TrackLive（WS /ws/tracking、Status.tracking 子集）**：`type:"tracking", revision:int`（每次算法update/切换/reset递增）、`state, algorithm, available_algorithms, lookahead_s, effective_engine, steps, observations, fallback_steps, last_error, last_update_age_s, latest:TrackResult|null`。前端 `types.ts` 定义 `TrackLive/TrackResult` 并仅在实时模式订阅。
- **Geometry 新增字段**：`origin_mode:"front_center"|"center"`, `reference`（当前 `"matlab-v4.2-recommended"`）, `radars.X.center_x_m/center_y_m/package_length_m`（front模式）, `radar_a_width_m/radar_b_width_m`（若配置）；`radars.X.x_m/y_m` 在 front 模式是前端面有效原点，原 `center` 模式语义保持不变。旧实验保留自己的 `meta.geometry`；新增字段是追加，不破坏旧记录读取。前端类型定义未穷举全部运行时字段（如追踪/云台详细字典在 API 中）。


## 前端架构

### 组件与状态

`main.tsx` → `App` → `Monitor` 或 `Analytics`。Monitor 组合 Radar、Picture、Info 和 Timeline，Analytics 组合 Chart 与 Picture，两页共用 Selector。只有 `/` 与 `/analytics` 两个页面，URL 含 `replay` 查询键时选择 Replay。`history.pushState` 和 popstate 处理导航，切换会暂停播放。sessionStorage 在标签页内保存实验 ID 与进度。清除浏览器状态不影响服务器记录。

`api.request` 使用相对路径、no-store 和 15 秒超时。服务端中文 detail 优先，其次按状态码回退。`App` 在需要实验数据时加载列表与会话，切换选择或卸载通过 AbortController 取消旧请求。`experiment` 并行取详情及照片元数据，按会话过滤、按时间排序，逐页取 500 帧。还有下一页且已达 30,000 帧时停止，用最后一帧限定时长和照片。快照加载不会持续刷新正在记录的实验。

### 实时与回放

- `useLive` 只在实时监测且非 Replay 时工作，每 2 秒拉取状态；记录时再取实验起始时间。请求序号避免旧结果覆盖新状态。`api.listen` 根据当前协议选择 ws 或 wss。断开从 500 ms 起指数退避，最长 8 秒，收到消息重置退避。卸载关闭连接、取消重连和计时器。
- Live 两路共用按到达顺序排列的缓冲，最多 100 帧且约 2.5 秒。相同来源的帧号不再递增时清缓冲。每 200 ms 检查各路本地收帧时间，超过 850 ms 未更新就移除该路。WS 断开清缓存，设备状态也必须为 connected。
- `samples` 按来源取最新帧，再按槽向前找。`continuous` 要求时间间隔 $0\leq \Delta t<500$ ms 且局部位移小于 $0.8+0.003\Delta t$ m。缺槽、跳点会断开。短轨迹按历史点顺序渐变，不能用作身份关联。
- 回放时 `performance.now()` 和 requestAnimationFrame 推进播放毫秒数，`stampAt` 加回会话 start_ns。`upper` 二分找首个时间严格更晚的帧，`windowAt` 取游标前 2.5 秒内的切片，游标与某路最后一帧相差超过 800 ms 则隐藏该路。二分假设时间戳按文件顺序非递减，系统时间回拨会影响定位。
- `Picture` 实时使用原生 img。卸载时移除流 src，失败时约 2 秒重试。回放时用 findLast 找时间不晚于游标的照片，不建立实时连接。切换或暂停时取消旧动画帧。前端禁用重复提交只作用于当前组件，跨客户端冲突由后端判断。

### 绘图与快速修改索引

SVG 用每米 60 个用户单位。相对坐标映射为 $(u,v)=(60X,-60Y)$，随后由 viewBox 统一缩放平移到屏幕。局部图使用局部 x、y。统一图把扇区起点、两端、弧内各 90° 极值和系统原点计入联合边界，网格按并集裁剪，用 A 的 clipPath 裁切 B 得交集。原点标签和目标文字避让，点位不移动。统一图 A 实心、B 空心。`inRange` 检查的是局部半径和局部角度。

ECharts 按来源和槽位生成系列，时间轴以实验开始为零，缺测或不连续时插入 null。前三张图用原始局部量，时间刻度最多一位小数。二维图根据实验快照选择局部或全局值，用可绘区域宽高比等比例定轴。照片定位在时序图用时间线，在各系列中寻找时间差小于 0.3 秒的最近样本作标记，没有建立照片与目标的身份关系。ResizeObserver 处理尺寸变化，清理函数断开观察并 dispose 图表。

| 要改什么 | 首先查看 | 同步检查 |
|---|---|---|
| 雷达颜色、点型 | `style.css` 的 --a、--b，`Radar.tsx` 的 Fan、Unified | `Analytics.tsx` 的系列色与图例 |
| 目标表、列定义 | `Monitor.tsx` 的 targets 表格 | `playback.ts` 的 describe，区分单双路 |
| 曲线、坐标、筛选 | `Analytics.tsx` 的 Chart、axes | `continuous` 和快照兼容 |
| 设备状态栏 | `Monitor.tsx` 的 Info、controls | `types.ts`、`main.py` 的 devices |
| 增加控制按钮 | `Monitor.tsx` 的 Live 分支 | `api.ts`、错误提示、Replay 隔离、服务端校验 |
| 增加 API | `backend/main.py` 的 create_app | 更新 `api.ts` 和 `types.ts`、接口示例及测试 |

## 配置参数全表

下表从 [config.yaml](./config.yaml) 逐项整理，列表使用零起始下标。示例值反映主分支 P5-A 审查时的文件，实物更换后先核对路径与位姿。所有启用的参数都在后端启动时读取，重启后刷新 Live；旧实验不会被改写。单位为“—”表示无物理单位。**当前分支更新**：下表原样保留为 P5-A 历史值；当前生效配置以仓库 `config.yaml` 为准，新增/变化字段见本节末尾“当前分支配置变更/新增表”与 README 配置摘要。

| 参数路径 | 类型 | 当前示例值 | 单位 | 含义 | 修改影响 | 生效方式 |
|---|---|---|---|---|---|---|
| `server.host` | 字符串 | `192.168.77.221` | — | 绑定的本机有线 IP | 错误地址会导致启动失败 | 重启后端 |
| `server.port` | 整数 | `8100` | 端口 | Uvicorn 监听端口 | 同步调整浏览器地址和开发代理 | 重启后端 |
| `radars[0].id` | 字符串 | `A` | — | 来源键 | 前端固定识别 A、B，不可重复 | 重启后端 |
| `radars[0].enabled` | 布尔 | `true` | — | 开启本路 | 关闭后保留禁用状态 | 重启后端 |
| `radars[0].port` | 字符串 | `/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0` | 路径 | 固定 USB 口的串口链接 | 换口重查，重复物理路径会报错 | 重启后端 |
| `radars[0].baudrate` | 整数 | `256000` | 波特 | 串口速率 | 不匹配会失去有效帧 | 重启后端 |
| `radars[0].x_m` | 数值 | `0.0` | m | 旧横向位移 | 不参与当前投影 | 未使用 |
| `radars[0].y_m` | 数值 | `0.0` | m | 旧纵向位移 | 不参与当前投影 | 未使用 |
| `radars[0].yaw_deg` | 数值 | `0` | 度 | 旧偏角 | 不参与当前投影 | 未使用 |
| `radars[1].id` | 字符串 | `B` | — | 来源键 | 前端固定识别 A、B，不可重复 | 重启后端 |
| `radars[1].enabled` | 布尔 | `true` | — | 开启本路 | 关闭后保留禁用状态 | 重启后端 |
| `radars[1].port` | 字符串 | `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0` | 路径 | 固定 USB 口的串口链接 | 换口重查，重复物理路径会报错 | 重启后端 |
| `radars[1].baudrate` | 整数 | `256000` | 波特 | 串口速率 | 不匹配会失去有效帧 | 重启后端 |
| `radars[1].x_m` | 数值 | `0.0` | m | 旧横向位移 | 不参与当前投影 | 未使用 |
| `radars[1].y_m` | 数值 | `0.0` | m | 旧纵向位移 | 不参与当前投影 | 未使用 |
| `radars[1].yaw_deg` | 数值 | `0` | 度 | 旧偏角 | 不参与当前投影 | 未使用 |
| `camera.enabled` | 布尔 | `true` | — | 相机线程开关 | 禁用后无流及抓拍 | 重启后端 |
| `camera.device` | 字符串 | `/dev/v4l/by-id/usb-H65_USB_CAMERA_H65_USB_CAMERA-video-index0` | 路径 | V4L2 采集节点 | 错误节点会反复重连 | 重启后端 |
| `camera.width` | 整数 | `1280` | px | 请求宽度 | 影响尺寸与带宽，实际值看状态 | 重启后端 |
| `camera.height` | 整数 | `720` | px | 请求高度 | 影响尺寸与带宽，实际值看状态 | 重启后端 |
| `camera.fps` | 整数 | `25` | 帧/秒 | 请求采集速率 | 设备协商结果可能不同 | 重启后端 |
| `camera.format` | 字符串 | `MJPG` | FourCC | 请求视频编码 | 四字符，需设备支持 | 重启后端 |
| `camera.buffer_size` | 整数 | `4` | 帧 | 请求驱动缓冲 | 延迟与容错，驱动可能忽略 | 重启后端 |
| `camera.jpeg_quality` | 整数 | `95` | 质量数值 | OpenCV JPEG 质量 | 影响预览、照片大小与编码开销 | 重启后端 |
| `gimbal.enabled` | 布尔 | `false` | — | 云台预留 | 当前状态固定 disabled | 未接入 |
| `alarm.enabled` | 布尔 | `false` | — | 报警预留 | 当前状态固定 disabled | 未接入 |
| `alarm.min_distance_m` | 数值 | `0.5` | m | 预留最小距离 | 当前不筛选目标 | 未接入 |
| `alarm.max_distance_m` | 数值 | `5.0` | m | 预留最大距离 | 当前不筛选目标 | 未接入 |
| `alarm.confirm_frames` | 整数 | `3` | 帧 | 预留确认帧数 | 当前无确认逻辑 | 未接入 |
| `alarm.cooldown_seconds` | 整数 | `3` | 秒 | 预留冷却时长 | 当前无冷却逻辑 | 未接入 |
| `storage.directory` | 字符串 | `data` | 路径 | 数据根目录，支持相对工程路径和绝对路径 | 影响新写入和可见历史，不自动迁移 | 重启后端 |
| `geometry.enabled` | 布尔 | `true` | — | 启用投影 | 关闭后只保留局部量 | 重启后端 |
| `geometry.layout` | 字符串 | `horizontal` | — | 名义中心排列 | 仅支持 horizontal | 重启后端 |
| `geometry.radar_a_length_m` | 数值 | `0.05` | m | A 板长 0.001–1 | 影响公式中心距 | 重启后端 |
| `geometry.radar_b_length_m` | 数值 | `0.05` | m | B 板长 0.001–1 | 影响公式中心距 | 重启后端 |
| `geometry.gap_m` | 数值 | `0.4` | m | 边缘净距 0–12 | 未指定实测值时影响中心距 | 重启后端 |
| `geometry.center_distance_m` | 数值或空 | `null` | m | 实测值 0.001–13 或 null | 非空优先于公式 | 重启后端 |
| `geometry.yaw_a_deg` | 数值 | `-31.0` | 度 | A 偏角 ±180 | 改变 A 覆盖方向与全局值 | 重启后端 |
| `geometry.yaw_b_deg` | 数值 | `31.0` | 度 | B 偏角 ±180 | 改变 B 覆盖方向与全局值 | 重启后端 |
| `geometry.offset_a_x_m` | 数值 | `0.0` | m | A 沿系统 X 修正 ±1 | 正值右移 A | 重启后端 |
| `geometry.offset_a_y_m` | 数值 | `0.0` | m | A 沿系统 Y 修正 ±1 | 正值前移 A | 重启后端 |
| `geometry.offset_b_x_m` | 数值 | `0.0` | m | B 沿系统 X 修正 ±1 | 正值右移 B | 重启后端 |
| `geometry.offset_b_y_m` | 数值 | `0.0` | m | B 沿系统 Y 修正 ±1 | 正值前移 B | 重启后端 |

配置校验以 `geometry.py` 为准。启用时只接受 horizontal，数值必须有限，不接受布尔量冒充数值。直接指定中心距仍检查板长、净距。当前运行文件未列出可选的 `server.origins`，代码默认使用空列表。如确需独立前端源，后端只允许显式来源列表，禁止通配符。通常优先使用同源静态托管或 Vite 代理。

### 当前分支配置变更/新增表（2026-12-20，当前生效值）

| 参数 | 当前值 | 说明/边界 |
|---|---|---|
| `server.host` | `0.0.0.0` | 修复旧固定IP `192.168.77.221` 无法绑定；`0.0.0.0` 监听全部接口，仅可信网络或改指定有线IP |
| `geometry.reference/origin_mode` | `matlab-v4.2-recommended` / `front_center` | 探测原点=前端面中心；旧 `center` 仍支持；见前文 |
| `geometry.radar_a_length_m/radar_b_length_m` | `0.044` / `0.044` | 封装长边沿前向 m；宽度 `radar_a_width_m/radar_b_width_m:0.015`（记录/校验，不参与投影） |
| `geometry.gap_m/center_distance_m` | `0.389350298581` / `0.425` | center_distance_m非空优先；gap仅记录值；实物后实测更新 |
| `geometry.yaw_a_deg/yaw_b_deg` | `31.25` / `-31.25` | 相向偏转（旧±31外展为历史） |
| `geometry.offset_a_y_m/offset_b_y_m` | `0.00625` / `0.00625` | A/B中心向系统Y +6.25mm；offset_x/y其余0 |
| `gimbal.enabled/port/baudrate/loopback` | `true` / `auto` / `115200` / `false` | 独立线程、自动识别；loopback仅测试；显式port可绕过auto |
| `gimbal.detect_interval_s/port_hints` | `2.0` / `[]` | 自动检测周期/可选唯一元数据hint列表 |
| `gimbal.control_hz/ack_timeout_ms/ack_retries/target_timeout_ms` | `10` / `120` / `1` / `1000` | 发送节拍/ACK超时/重试次数/手动aim租约默认ms |
| `gimbal.servo_travel_deg/center_travel_deg/bearing_range_deg/direction` | `270.0` / `135.0` / `[-135,135]` / `1` | MATLAB默认行程/中位/方位限幅/方向（行程增→右）；需实物标定 |
| `gimbal.pwm_min_us/pwm_max_us/max_rate_deg_s/initial_travel_deg/lookahead_s/ttl_ms` | `500`/`2500`/`180.0`/`135.0`/`0.18`/`350` | pwm_us仅理论状态，不直接输出PWM；TTL/限速由上位机+MCU落实；lookahead用于未来桥接/参数 |
| `gimbal.release_dtr/release_rts/boot_delay_s` | `true`/`true`/`1.5` | MATLAB v4.2安全打开：先DTR false→RTS false→flush→等待→flush；板卡需实测 |
| `tracking.enabled/algorithm/rate_hz/poll_hz` | `true`/`B`/`10.0`/`50.0` | B默认基线；D可配置或运行时API切换；poll读雷达latest聚合，rate为算法更新节拍 |
| `tracking.max_frame_age_s/lookahead_s` | `0.5`/`0.18` | 过旧latest丢弃；预测提前量s；预测输出见TrackResult |
| `tracking.process_accel_std_m_s2/measurement_std_m/gate_chi2/fusion_radius_m/init_velocity_std_m_s` | `0.3`/`0.055`/`13.816`/`0.35`/`0.9` | MATLAB v4.2转换成SI默认：300mm/s²,55mm,13.816,350mm,900mm/s；真实需标定 |
| `tracking.init_focus_x_m/init_focus_y_m/max_missed_frames` | `0.0`/`3.0`/`10` | 初始关注点(0,3)m；连续丢失超过10帧lost |
| `tracking.gimbal_follow.enabled/center_x_m/center_y_m` | `true` / `0.0` / `-0.12` | 跟踪→云台自动跟随桥接（2026-12-21；2026-12-24机械后移更新）；与排除圆同步，实测后可改 |
| `tracking.gimbal_follow.rate_hz/hold_ms/max_track_age_s` | `20.0` / `300` / `0.5` | 桥接刷新节拍/目标租约ms/允许的tracking快照最大年龄s；仅有效跟踪或coasting时发，丢失/过期/云台离线清目标停发 |
| `tracking.radial_speed.enabled` | `true` | 仅D使用；false时D每步退化为B（数值一致） |
| `tracking.radial_speed.measurement_std_m_s/gate_chi2/min_range_m/max_abs_m_s` | `0.10`/`9.0`/`0.2`/`10.0` | D径向速度EKF默认保守占位值，未实物标定；真实后按部署文档测σ/偏差更新 |

完整注释见 `config.yaml` 与 [docs/tracking.md](./docs/tracking.md)。旧表中 `gimbal.enabled` 等“预留/未接入”描述只代表P5-A基线；alarm依旧未实现，参数无需更新。


## 数据存储与历史兼容

- **创建**。`Store.start` 持 RLock，生成 UUID 的 hex 值，创建 `sessions/<id>/`，以排他创建模式打开行缓冲的 `frames.jsonl`，写开始事件，再保存 `metadata.json`。成功后才设置 current。一个服务同时只有一组记录。
- **写入**。每条帧 JSON 带换行，字段见 Frame。两路共用一把锁。正在记录的 metadata 文件不会逐帧刷新，在线详情从内存读。`events.jsonl` 各行包含 type 和 timestamp_ns，当前类型为 start、capture、stop，capture 另带 capture_id。事件时间与 JPEG 采集时间可不同。
- **抓拍**。`captures/<id>.jpg` 先写原画面 JPEG，再写同名 JSON。取 Store 锁时决定 session_id。相机时间戳取自图像本身，可能与按钮点击存在时间差。文件系统异常时尝试撤销本次照片和元数据。没有实验时仍可抓拍。
- **收尾**。`Store.stop` 关闭帧文件、写停止事件及结束时间。状态可能为 finished 或 error。帧写入失败时记录错误并尝试停止。`save` 对 JSON 先写 .part 再同目录替换，不保证断电时数据已全部落盘。JPEG 和 JSONL 不具备跨文件事务。
- **恢复**。启动扫描 metadata，将遗留的 recording 尝试转为 interrupted，按可读完整行重计。`rows` 跳过缺尾换行的行，完整但损坏的 JSON 仍会报错。扫描捕获 OSError 或 ValueError 时记录错误并结束该轮扫描。缺元数据的孤立目录不会自动重建。先复制原件再排查。
- **读取**。列表按 start_ns 降序，照片按 timestamp 降序。帧分页用 islice 从头跳过前页并多读一行判断 has_more，深分页有成本。CSV 使用 csv.writer 逐帧生成，targets 再编码为标准 JSON 字符串。用 csv.DictReader 后对 targets 调用 json.loads，不能直接按逗号拆分。
- **兼容**。保留原始帧与单位，优先添加可选字段。读旧记录用存在性判断区分缺少几何、几何关闭及有效快照。不要在读取时套用当前安装值，也不要把旧实验标成新版本已标定结果。迁移时同时保留 sessions 和 captures 的 ID 与关联关系。

## 舵机及控制模块二次开发

> **当前分支更新（2026-12-20）**：以下主分支原文作为历史安全设计原则保留。原句“当前工程没有执行器驱动…”是 P5-A 基线状态；本分支已实现 MATLAB v4.2 兼容协议/控制器/自动识别/云台API，详见本节目末“当前分支已实现的云台模块”。**2026-12-21 更新**：自动目标跟踪→云台联动已通过独立 `GimbalFollowBridge` 实现并真实硬件验证；自动抓拍仍未接入，alarm仍disabled。

**（主分支 P5-A 历史说明）以下均为建议，当时工程没有执行器驱动、控制 API、目标融合或自动抓拍。当前 devices 固定报告 gimbal 和 alarm 为 disabled，自动联动按钮禁用。不要只把 YAML 开关改成 true 就连接执行器。**

### 在现有生命周期内接入

1. 在 `create_app` 的 lifespan 中复用 radars、camera 和 store。等采集对象构造后再把只读快照获取函数交给独立控制任务。不要重复打开串口、相机或启动第二个采集服务。
2. 从每个 `Radar.latest` 读取已发布帧。可在设备锁下只复制引用和最近单调时刻，释放后再处理。`status()` 内部也会加同一把普通锁，不要持锁再次调用。用 state、age_s、帧号是否推进和任务实际等待时长共同判断。断线、错误、空帧、重复旧帧或超时后立即清除旧期望值，执行经过实物验证的安全停控策略。
3. 读取 `global_x_m`、`global_y_m` 和 `global_angle_deg`，检查字段存在、有限且角度不为 null。缺标定或几何关闭时禁止把局部角度冒充全局角度。槽位切换时重新确认目标。
4. 双雷达可能看到同一个人。最初联调建议人为指定单一来源和唯一候选，候选不明确时暂停。避免把 A、B 当成两次独立动作，未定义关联和去重前不要在两路之间自动切换。
5. 采用可停止的独立线程或异步任务。控制输入按最新值覆盖，设置最大等待时长和看门狗。禁止在雷达读取回调、WS 发送循环或事件循环内执行阻塞式机械等待。状态回传和日志也要有界。
6. 雷达全局方位角以双雷达中点为基准。若云台轴心为 $(x_c,y_c)$，先考虑 $\operatorname{atan2}(X-x_c,Y-y_c)$。这只给出几何方向。仍需标定轴心、相机光轴、舵机零位、方向、比例、死区、机械限位与失效策略。先离线检查，再在受控条件下验证。

以下伪代码只定义数据契约，`快照`、`停控` 等为未来接口名称，不可直接运行。

```text
每个控制周期
  取得指定来源的状态、帧、最近收帧时刻
  若未授权、非在线、超过新鲜度或没有唯一可信目标
      清空待执行指令，停控，本周期结束
  若当前帧已处理
      不重复产生动作，继续监视失效期限
  如果缺少全局位置、角度为空或未完成机械标定
      停控，本周期结束
  由标定模型检查方向与限位
  只将通过检查的最新请求交给独立控制任务
```

### 建议的状态与前端契约

- 可新增只读 `GET /api/control/status` 返回 enabled、state、选定来源、最近输入年龄、标定是否有效和错误原因。需要写操作时另设计有授权、幂等及失效保护的使能请求。此路径仅为规划，不在现有路由表内。
- 在 `Monitor.tsx` 的 Live 分支把自动联动按钮接到真实后端确认状态，未连接、未标定或无权限时禁用，失败恢复原显示。Replay 不发送动作，后端也必须校验，不能只靠按钮禁用。
- 确需复用抓拍时，在独立任务中调用已有 `camera.jpeg()`，检查结果非空后交给 `store.capture(image)`。现有实现固定写 manual。开发自动流程前先扩展触发来源和事件关联，避免将自动动作错记为人工，保留原调用兼容。
- 未来报警事件可沿用 `Store.event` 的 JSONL 形式，新增明确的事件类型、关联照片、来源帧和响应时间。使用 Store 的同步边界核实实验仍在记录，避免跨会话写入。未记录时另定义清晰策略。图片可解码不能证明拍到了指定目标。
- 退出时先禁止接收新动作，停止控制任务并等待其结束，按设备要求进入安全状态、释放控制资源，再关闭共享采集与文件。启动失败和取消路径同样要安排清理。

### 当前分支已实现的云台模块（2026-12-20）

- `backend/gimbal.py`（纯协议/模型）：CRC-16/CCITT-FALSE（`"123456789"→0x29B1`）；帧 `A5 5A|VER01|TYPE|SEQ u16LE|LEN u16LE|PAYLOAD|CRC16 u16LE`（CRC覆盖VER..PAYLOAD）；PAN_SET(0x01,LEN6: angle_cdeg u16LE 0..27000|flags bit0 enable|ttl_ms u16LE|reserved0)、STOP(0x02,LEN0)、ACK(0x81,LEN4: acked_type|status|applied_angle_cdeg)；固定向量 PAN seq1 180° TTL350=`A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C`、ACK=`...96 CB`、STOP seq2=`A5 5A 01 02 02 00 00 00 5B E2`。`controller_step`：默认行程0..270°中位135、±135方位限幅、direction+1右、180°/s限速、PWM理论500..2500µs（round-half-away）、lookahead.18s、ttl350；`pwm_us`只是理论值，**MCU固件输出PWM**，本仓库无固件/未实物验证。
- `backend/gimbal_service.py`：独立线程10Hz，`GimbalConfig.from_mapping` 校验；目标租约→ controller_step→build_pan_frame→`_exchange`：`_record_command`每次尝试计数、ACK必须CRC正确且seq/acked_type/applied角度匹配，超时按 ack_retries 重发；ACK status错/角度错→protocol_errors/state error；成功后acks_ok/state connected。租约过期不发PAN_SET（由真实MCU TTL看门狗保护）；`/api/gimbal/stop` 清目标发STOP并等ACK，下一次enable PAN_SET恢复。LoopbackTransport用VirtualServo做真实测试但不模拟TTL/PWM。DTR/RTS安全打开顺序同MATLAB v4.2，`serial_open_trace/handshake_warning` 可诊断。**物理掉线修复**：`SerialTransport.open`保存真实路径+节点身份 `(st_dev,st_ino,st_rdev)`，每控制周期 `check_health()` 查配置路径、fd、身份、`in_waiting` ioctl；失败→关旧fd/清port/state=disconnected/写error+last_disconnect_reason/立即重检测；读写异常同样降级不杀线程。前端 `useLive` 每2s拉 `/api/status`，因此在线→离线。实测复现过旧进程fd指向`/dev/ttyUSB2 (deleted)`仍connected；修复后重启无设备disconnected，并新增 PTY路径消失回归测试。`SerialTransport`仍为Linux/pyserial路径，真实MCU/舵机未验收。
- `backend/serial_detect.py`：Linux专用版（MATLAB v4.1是Windows COM/注册表/PnP）；枚举 `/dev/ttyUSB*`/`ttyACM*` + by-id/by-path，udevadm优先/sysfs fallback；硬排除 `radars[*].port` 的realpath（by-path/by-id都可），physical USB优先、virtual降权、`port_hints`唯一命中+40分、ttyACM/cdc微加分；有硬排除后仅剩唯一物理USB才自动选，否则ambiguous不猜；不开不写端口。接口 `/api/gimbal/ports` 详情；有多个候选用 `gimbal.port_hints`（唯一文本）/显式 `gimbal.port`。当前真实硬件掉线/重插仍需现场复测。
- 前端目前仅底栏 `Info` 显示云台状态（connected→在线/disconnected→离线/disabled→未启用/error→异常），尚无云台方向/检测设置UI；控制/诊断用 HTTP API/curl。**2026-12-21**：后端自动跟随桥接已启用（见接口/配置表与 `backend/gimbal_follow.py`）；**同日后续**前端底栏“自动联动”开关已接线，新增“目标 单目标/多目标”下拉调用 `/api/tracking/mode`。`alarm`未实现。详见 [docs/gimbal_serial.md](./docs/gimbal_serial.md) 与 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)（云台标定/安全）。

**真实硬件验证与供电告警（2026-12-21）**：带真实两路LD2450、H65、CH340云台时后端运行正常；手动 STOP 返回 ACK `acked_type=2,status=0,applied=135.00°`，20 个 PAN_SET 全部 ACK `status=0`，约10–12ms/条，0超时/协议错误；启用默认自动跟随后 `gimbal_follow.state=active`，跟踪预测方位驱动 travel 变化且 `frames_sent==acks_ok`；POST follow false 后最后一帧STOP且发送计数不再增长，重新true恢复。**树莓派 `vcgencmd get_throttled=0x50000`（bit16欠压发生、bit18节流发生），dmesg 多次 `Undervoltage detected!`（12:08:44、12:10:25、12:10:47等），期间 Pi 多次重启/SSH掉线（uptime复位、8100拒绝连接）——这是树莓派供电/线缆不足而非下位机不响应，须用足额5V电源与短粗线、舵机独立供电共地；解决前不要无人值守自动跟随。** 看到旧文档“尚无自动云台联动”均为2026-12-20前状态。


## GitHub 双人协作开发流程

以下是仓库由负责人另行建立、确认可共享之后的操作指引。命令示例不会自动运行。使用个人凭据管理工具，不在 URL 或配置文件中嵌入令牌。

| 分支 | 建议用途 |
|---|---|
| `main` | 能稳定演示、已验收的版本 |
| `feature/data-ui` | 数据解析、存储、API 和前端 |
| `feature/control` | 控制模块和约定的接入点 |

**首次克隆，在 PC 开发目录。** 先与搭档约定谁维护接口、配置结构与公共组件。每人只选自己的分支。

```bash
read -r -p '团队确认的仓库地址：' REPO
git clone "$REPO" RadarSense
cd RadarSense
git switch main
git pull --ff-only origin main
BRANCH=feature/data-ui
git switch -c "$BRANCH"
```

控制开发者将 BRANCH 换为 `feature/control`。若远端已有个人分支，用 `git fetch origin` 后执行 `git switch --track "origin/$BRANCH"`。已有本地分支直接切换。

**跟进主分支。** 先确认工作区干净，避免混入未提交内容。合并公共接口变化后再做自己的改动。

```bash
git status --short
git fetch origin
git merge origin/main
git diff --check
```

遇到冲突先把接口、数据字段和单位讨论清楚，逐个解决，重新跑验收。不要盲目用一方版本覆盖另一方。

**提交与发起 Pull Request。** 以下为将来文档改动的示例。根据实际改动逐个列出需要的文件，先检查差异，禁止把实验目录或环境文件一并提交。

```bash
git diff
git add -- README.md USER_GUIDE.md DEVELOPMENT.md
git diff --cached --stat
git diff --cached --check
git diff --cached
git commit -m "补充部署步骤与接口说明"
git push -u origin HEAD
```

在 GitHub 将个人分支向 main 发起 Pull Request，写明改动、接口与配置兼容性、已测硬件和未测项。搭档复核后再合并。包含真实画面的截图应先征得同意或脱敏。不要公开 SSH 配置、令牌、人员信息和实验原件。

**配置分工。** 共享 `config.yaml` 作为可解析基线，提交前由双方确认可公开的示例地址和设备路径。每台树莓派单独复制一份 `config.local.yaml`，由 `RADARSENSE_CONFIG` 指定。两人只在变更配置结构时共同审查共享文件，物理间距、USB、IP 和目录差异留在本机副本。新增字段后手动同步完整副本。`.gitignore` 不会取消已跟踪文件，定期用 `git ls-files` 和暂存差异复核。

**回退与标签。** 合并、真机验收并确认 main 指向演示提交后，再约定唯一标签名。在稳定分支标记并单独推送该标签。已共享的错误提交建议在修复分支使用 git revert 产生反向提交，再走评审，不改写公共历史。

```bash
git switch main
git pull --ff-only origin main
git log -1 --oneline
read -r -p '已确认的新标签名：' TAG
git tag -a "$TAG" -m "课程演示验收版本"
git push origin "refs/tags/$TAG"
```

```bash
git switch -c fix/revert-demo
git log --oneline -10
read -r -p '需撤销的普通提交哈希：' BAD
git revert "$BAD"
```

合并提交需先确认父分支，不能直接套用普通提交示例。现场回退优先用已验证的完整交付包，确认旧版能读当前实验和配置，保留数据原件与当前版本备份。源码标签本身不含构建产物。

**当前分支协作实操（2026-12-20）**：本分支 `feature/raspberry-pi-integration` 的提交作者/committer 均设为 `wook-WYL <2172748820@qq.com>`，GitHub API验证归属 `wook-WYL`；原 `main`/`origin/main` 保持 `ba3317c` 未直接改，远端通过 fork/PR #1 流程等待维护者合并（GitHub Contributors 列表需合并默认分支后才显示）。本地修改/提交后需 `git diff --check` 并检查临时文件不提交（`frontend/dist/`、`node_modules/`、`__pycache__/`、`data/` 被忽略）。本仓库私有 GitHub 凭据由操作机提供；不要在仓库/文档写入令牌。


## 开发验收清单

以下是未来每次发布前的检查计划。涉及设备、抓拍、启停和记录的项目需要独立测试时段与临时存储配置，不能与正式采集并开。生产数据只读核对。勾选项不表示本次文档工作已执行这些测试。

- [ ] **依赖和启动**　在专用 venv 执行 pip check，确认唯一进程绑定有线地址，health 与 status 正常。
- [ ] **双雷达**　确认 by-path 不同，A、B 均推进，观察 bytes_received、skipped_bytes 与空帧。用协议样本验证符号、半帧、粘包、错位恢复。
- [ ] **相机**　确认 resolution、fps、新鲜度和 MJPEG，多个客户端共用采集，失联不保存过期图像。
- [ ] **WebSocket**　确认每条为单雷达帧，验证多客户端、慢客户端、断开重连及帧号重置。
- [ ] **抓拍与记录**　在隔离数据目录启动、抓拍、停止，核对 JPEG 可解码、会话关联和 finished。检查重复操作、离线及存储错误的反应。
- [ ] **历史与 CSV**　逐页比对 JSONL，核对导出行数和 targets，验证旧实验无几何、长实验截断提示及照片时间匹配。
- [ ] **空间模型**　跑理论点、不同板长和间距、正负偏角、实测覆盖、非法值、零距离角度和历史快照不变性检查。
- [ ] **浏览器**　检查 Live、Replay、Analytics、拖动倍速、筛选、切换后 WS 和 MJPEG 释放且回放没有写请求。检查 1920×1080、1536×864、1366×768。
- [ ] **前端构建**　在独立副本执行 npm ci、npm run check、npm run build，确认锁文件一致，检查分块警告和空文件。
- [ ] **部署**　备份前版，校验静态资源哈希，确认数据目录未被替换。检查首页、分析页刷新、接口文档、图像与 CSV，验证断开 SSH 后的预期运行方式。

正式源码提供 `install.sh` 的 pip check、前端 check/build 脚本及运行诊断接口。没有随源码交付的 pytest 套件、Playwright 测试工程或 npm test 脚本。以往独立临时环境或 PC 使用的测试脚本和截图不是安装依赖，也不保证在换机后存在。重新验收时请单独记录版本、测试条件、结果和未测试项。

[返回项目首页](./README.md) · [查看演示及故障排查](./USER_GUIDE.md#常见问题排查)

### 当前分支新增验收（2026-12-20）

- [ ] **跟踪/云台回归**：`~/.venvs/radarsense/bin/python -m unittest discover -s tests -v` 当前86项通过；`(cd frontend && npm run check)`通过。新增项见 `tests/test_*`。
- [ ] **云台掉线**：物理拔掉 MCU USB 后前端由在线变离线，`/api/gimbal/status`为disconnected/port null/有`last_disconnect_reason`，旧fd不残留；重插按检测周期恢复或重新选中正确端口。
- [ ] **云台实物**：先loopback/PTY，再空载限流舵机，按标定文档逐项测PWM端点/中位/方向/限位/回差/限速/TTL/STOP/ACK成功率；未标定不得启用自动联动。
- [ ] **几何/速度/相机标定**：按 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md) 测中心/yaw/前伸原点偏差、静态位置误差、径向速度σ/偏差、相机光轴/FOV/时间差，更新geometry/tracking参数并记录。
- [ ] **B/D**：先用B采真实数据；D运行时切换核对 `effective_engine`/`fallback_steps`/`fallback_reason`，禁用speed或缺失速度要退回B；比较位置/速度/0.18s预测误差后再决定默认。实测自动跟随/暂停恢复、前端融合点；多目标不在本轮交付。

## 当前分支增量（2026-12-20）

本节是增量总览；上文 P5-A 原文章节全部保留，涉及旧接口/固定disabled/旧几何/旧Python环境的段落只代表主分支当时状态。新细节文档：[docs/gimbal_serial.md](./docs/gimbal_serial.md)、[docs/tracking.md](./docs/tracking.md)、[docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)、[RADARSENSE_TRACKING_SCHEME_ANALYSIS.md](./RADARSENSE_TRACKING_SCHEME_ANALYSIS.md)、历史快照[RADARSENSE_PROJECT_ASSESSMENT.md](./RADARSENSE_PROJECT_ASSESSMENT.md)。

1. **IP/运行**：`config.yaml` `server.host`由旧的`192.168.77.221`改为`0.0.0.0:8100`，修复Uvicorn无法绑定；当前有线地址`192.168.137.191`，本机Vite默认代理`127.0.0.1:8100`可用。实际venv Python3.13.5、Node20.19.2；86 tests通过；接口无认证仅可信网络。服务当前无硬件，各设备状态应disconnected，不可伪造在线。
2. **几何**：见“双雷达统一坐标系”新增小节与配置新增表。MATLAB推荐名义基准：前端面原点（前伸22mm）、44×15mm、中心±212.5mm/y+6.25mm、yaw±31.25°相向、中心距.425m、gap记录.389350298581m、宽度.015m；旧center模式仍兼容。实物未装，尚未验证；改几何后旧实验不重算。
3. **云台/串口**：见“舵机及控制模块二次开发”新增小节、新增接口/配置表；MATLAB v4.2兼容协议/限速/ACK/TTL/STOP、Loopback虚拟MCU、Linux自动识别、物理掉线检测（路径/fd/节点身份/ioctl）与前端离线联动；新增 `backend/gimbal.py`、`gimbal_service.py`、`serial_detect.py`。尚未真实MCU/舵机在环。
4. **跟踪**：`backend/tracking/` 可替换算法层：B=`CVKalmanTracker`（MATLAB updateTracker的SI单位移植，位置输入，双雷达等权融合R/m+Joseph，门限13.816/fusion.35/init (.0,3m) velocity std.9/max missed10/lookahead.18；与MATLAB实跑数值对齐）；D=`RadialSpeedCVKalman`（继承B，先做相同位置后验，再对每个雷达最多一个速度做EKF标量：e=(target-origin)/d,h=e·v,H_pos=(v−h e)/d,H_vel=e,S=HPHᵀ+σv²,NIS≤gate9；拒绝missing/invalid/out_of_range/too_close/gate/numeric等；整步used=0回滚到B后验并engine B_fallback；部分成功engine D并记rejected；speed.enabled=false时每步与B逐位一致；默认σv0.10是占位未标定）。`TrackingService`从雷达latest（connected、age≤.5、新帧）构造全局Observation，10Hz按实际dt调用，`GET /api/tracking/status`、`POST /api/tracking/algorithm {"algorithm":"B"|"D"}`运行时切换（重置不落盘，重启回默认B）、`POST /api/tracking/reset`；`/api/status`新增tracking。`AlgorithmRegistry`可通过factory注册实验算法（测试ECHO验证切换），算法只依赖NumPy/models Protocol，不依赖FastAPI/serial/service，方便替换。**2026-12-21后续已加 `target_mode/single|multi`、可选 `multi.py`、自动跟随桥接与前端实时标记，详见文末后续增量/`docs/HARDWARE_DEBUG_LOG.md`。**
5. **前端/接口**：`Monitor.tsx` 的 `Info/useLive` 仍每2s轮询；`gimbal`状态现在真实实时（掉线修复后物理拔除→disconnected→“离线”），`tracking`仅在 `/api/status`/`/api/tracking/*`，没有轨迹UI或开关按钮；旧雷达WS/帧/记录/CSV schema不变。新POST aim/algorithm有JSON体，原“3个POST无请求体”仅指原表。
6. **文档/边界**：本 README/USER_GUIDE/DEVELOPMENT 均以主分支原文为基线加增量注记，不是重写；详细标定/接口/算法说明链接见上。仍未完成：完整实物标定/PWM限位/TTL验收、多目标关联/去重、自动报警、自动抓拍准确率；自动跟随桥接已实现并在真实硬件工作（手动aim/stop暂停），但**Pi欠压/重启必须先解决**。2026-12-21新增前端`Radar.Unified`紫色菱形融合/跟踪位置（`data-fused`，`/ws/tracking`，双雷达used_radars同时含A/B标签“融合 A+B”，单路/coasting“融合位置”）；仅350mm内通过门限的观测融合，不强行平均不同目标。range6m/±60°是名义显示FOV非硬切。

## 2026-12-21 后续增量：单目标稳定性、可选多目标与AB融合抖动处理

本节补充当天第二轮现场反馈（多个目标、B1→B2/A↔B换位后旧位置仍被指向、AB融合后抖动）和硬件在环调试记录；完整证据/未决项见 [docs/HARDWARE_DEBUG_LOG.md](./docs/HARDWARE_DEBUG_LOG.md)。

### A. 单目标（默认）行为与数据契约变化

- `tracking.target_mode: single` 为默认，`multi` 为可选实验模式（`config.yaml` 当前single）；`max_tracks:3` 用于multi。运行时 `POST /api/tracking/mode {"mode":"single"|"multi"}` → `TrackingService.set_target_mode`，校验、重建当前算法（B/D）、清pending/latest/last_step、递增revision、state=waiting；**不写回配置，重启回config值**。`tracking.algorithm` 的B/D切换在multi下也重建所有航迹（只支持内置B/D；其他自定义算法目前仅single，会422）。所有切换会重新初始化航迹，现场镜头可能短暂停/重捕。
- `CVKalmanConfig` 新增并写入YAML：`prefer_dual_radar:true`、`reacquire_after_missed_frames:3`。`_cluster_around_seed(seed,candidates)`：种子+每个其他雷达至多一个距种子最近且在 `fusion_radius_m` 内的候选；**同一雷达的其他slot/重复检测绝不进入cluster**。旧版会把 `used_radars=['A','A']` 等重复混入均值，实证问题；单目标每次 `used_measurements≤2` 且 `used_radars`唯一。
- 初始化/重捕 `_initial_cluster(obs)`：`prefer_dual_radar:true` 时枚举每个种子簇，按 `(支持雷达数降序, 簇中心到init_focus距离, index)` 选，因此A+B互证优先于靠近焦点的单雷达鬼影；`prefer_dual_radar:false` 可回到焦点最近种子（但仍限制每雷达一观测）。更新用预测状态马氏门限；得到接受集后取最小d²种子并只用上述簇。旧MATLAB数值参考序列仅A+B/A/A+B，仍通过；旧“同雷达两槽取均值”测试已改为不再平均。
- 槽位连续：Observation.slot不参与状态/身份；缓慢连续移动即使slot1→slot2仍按位置门限更新。快速换位超出旧门导致全部拒绝时，连续 `missed_frames` 达到 `reacquire_after_missed_frames=3`（10Hz约0.3s）且有原始观测 → 立即 `_initial_cluster`重捕、丢弃旧速度/更新协方差、`reinitialized=true,updated=true,status=tracking`，`details={...,"reacquired":true,"reacquire_missed_frames":3}`；`reacquire_after_missed_frames:0`保留旧最长10帧coasting行为。无任何观测仍按旧max_missed_frames=10到lost。**持续被实测的旧B1鬼影不触发missed，纯雷达无可信身份/人体置信度，该情形未宣称解决，需安装/反射/多目标观察或后续人工/相机确认。**

### B. 多目标实验模块 `backend/tracking/multi.py`

- `MultiTargetTracker(config,factory,algorithm_name)` 是内置B/D的包装：持有若干 `_Slot(track_id,core,last_result,last_support,hits)`；`factory`每次新建同配置B或D核心，因此D每航迹独立速度EKF/回退计数由核心产出。`algorithm_id = f"{name}-MULTI"`，实现 Protocol要求的reset/update/predict。
- 关联：先用每条航迹 `core._predict_state(dt)` 的S=P位置协方差+R算d²，门限 `gate_chi2`；**逐雷达**把该雷达观测对航迹的 `(d²,track_id,index)` 排序贪心分配，保证某雷达对每条航迹最多一个观测、一个观测只给一条航迹；A/B可各给同一航迹一份（核心再次用每雷达≤1融合）。未分配观测集合unmatched。
- 更新：每条已有航迹调用core.update(assigned,dt)（空也为coasting/丢失）；初始化核心已initialized才保留。unmatched先用 `_pairs`：按顺序取一个种子，找另一雷达最近且≤fusion_radius的候选配成cross-radar簇（同一雷达不配对）；候选优先双雷达对，再按init_focus距离；如果簇中心距任何现有航迹当前位置≤fusion_radius，认为是同雷达重复/同目标鬼影，不建新航迹；最多 `max_tracks`。新航迹id从1递增，不因slot改名变化；重置归1。
- primary/交接：顶层TrackResult仍是primary（`track_id`+`tracks`全量snapshots，snapshots.tracks=[]防递归），`tracks`每个结果均带稳定track_id及自身used_radars/engine/details；`to_dict`可JSON序列化。若旧primary刚被观测则保持；若旧primary仅coasting而其他航迹status=tracking，primary立即交给在测航迹（按支持度/焦点/id），避免multi下镜头仍指旧滑行B1。单目标模式不创建MultiTargetTracker，`tracks=[]`、`track_id=None`。
- 定位/限制：这是轻量GNN式贪心多目标实验实现，不是JPDA/MHT/全局最优Hungarian；目标交叉/遮挡/相距<fusion_radius/持续多槽鬼影可能串号或合并；无新航迹置信度M-of-N确认，未匹配观测可能立刻成轨；默认single不启用，不以multi作为自动舵机默认依据。

### C. AB融合抖动抑制（桥接/API）

- `GimbalFollowConfig` 新增：`smoothing_alpha` 默认0.35（0.05..1，1关闭低通）、`deadband_deg` 默认0.5（0..30，输出差≤死区保持上次方位但仍刷新租约）、`reset_jump_deg` 默认30（0.1..180，原始方位相对已平滑方位短差≥该值则直接用raw重置滤波）。`_smooth`用角度wrap(-180,180)，避免跨越±180跳变；`_clear_if_needed/pause`清 `_smoothed_bearing/_last_raw_bearing`，丢失或重捕后首帧直接采用新方位不慢扫；`last_bearing_deg`为实际发给GimbalService的目标角，状态新增 `last_raw_bearing_deg` 对照。`GimbalService`仍10Hz限速、TTL保护、ACK校验；桥接仅改输入方位平滑，不改云台协议/限速。
- 状态/接口 `GET /api/gimbal/follow`（或`/api/status.gimbal_follow`）增 `last_raw_bearing_deg,smoothing_alpha,deadband_deg,reset_jump_deg`；`/api/status.tracking` 增 `target_mode`，`latest` 增 `track_id/tracks`（single为None/[]）。`/ws/tracking` 顶层增 `target_mode`，latest中同。前端 `TrackLive/TrackResult`类型同步；`Monitor.useLive`保留target tracking；底栏 `自动联动`开关调用 `api.setFollow` + `live.refresh`；新增 `目标 单目标/多目标`选择调用 `api.setTrackingMode`；`Radar.Unified` 按 `latest.tracks`（若空则 `[latest]`）map多个紫色菱形并标 `#track_id`，tooltip含模式/航迹/来源等。Replay不显示实时点。
- 文档：新增 `docs/HARDWARE_DEBUG_LOG.md` 记录全部硬件问题（P0欠压/重启、P1 CH340by-id/ttyUSB编号、P2下位机ACK与缺桥接、P3抖动与重复观测、P4 A/B同目标投影不一致），以及本轮三个问题的旧逻辑审计、改法、证据、限制、当前实机状态与下次检查顺序。`README/USER_GUIDE/gimbal_serial/tracking/DEPLOYMENT` 同步标注"按钮未接线"为历史、默认单目标/多目标实验/3帧重捕/平滑。**P0供电与P4几何一致性仍未闭环，不能以自动测试代替现场验收。**

### D. 当前测试/实机验证（2026-12-21后续）

- 自动化：`59` 项unittest通过（新增 `tests/test_target_modes.py`、`tests/test_follow_smoothing.py`；扩充 `tests/test_tracking.py`），覆盖：同雷达重复不入融合、优先双雷达vs近焦点单路鬼影、slot改名连续、3帧重捕、多目标双航迹稳定ID/槽改名、重复不建二轨、旧primary coasting交接、multi primary丢失后 survivor、服务级single↔multi切换及D、桥接低通/死区/大跳/丢失重置/参数校验。`npm run check`、`npm run build`通过。
- 实机（新代码，约12:56，PID33128后）：雷达A/B、相机、云台connected；`tracking.algorithm=B,target_mode=single,state=running`；一次采样 `used_radars=['B'],used_measurements=1`、`reinitialized=false`、`tracks=[]`；`gimbal_follow.state=active,enabled=true,commands=104,last_input≈(-.0924,.1251),last_raw_bearing_deg=-36.4404,last_bearing_deg=-36.2351`；`gimbal.frames_sent=46,acks_ok=46,ack_timeouts=0,protocol_errors=0`（实时增长）。运行时API切multi返回 `target_mode=multi,latest.tracks`非空、切回single恢复 `tracks=[]`且follow继续active/ACK。12:57–12:58补测：连续8s共81个tracking更新全部 `used_radars`同时含A/B、`used_measurements=2`（single）；方位raw一阶差分RMS0.528°/max1.692°，平滑输出RMS0.464°/max1.187°，travel差分RMS0.495°；该段目标raw由约17.8°→13.9°→21.6°（含真实运动，非纯噪声），说明A+B融合/平滑在真机工作，但不能证明抖动完全清零，仍需P4几何核对后做静止/匀速量化验收；P0 `get_throttled=0x50000`历史欠压位仍存在（约49分钟运行未再重启，但供电改造未做），需继续处理。

## 2026-12-21 第9轮增量：点击选择当前跟踪目标与自动最大变化幅度

本节是用户第9轮要求（点选跟踪目标、消失后尽量跟邻近目标、未选时优先变化幅度最大、UI“融合位置”改“当前跟踪目标”但保留融合信息）的实现记录；算法说明详见 [docs/tracking.md](./docs/tracking.md) §8，现场证据追加到 [docs/HARDWARE_DEBUG_LOG.md](./docs/HARDWARE_DEBUG_LOG.md)。

### A. 默认single改由候选引擎输出一个primary

- `backend/tracking/multi.py` 重写/扩展：`MultiTargetTracker` 除GNN多目标外增加 `select_target(x,y)`/`clear_selection()`/`selection_status()`；`_Slot` 新增 `history:list[(age_s,x,y)]`、`age_s`，每次result.updated把滤波估计位置入历史，按 `motion_window_s` 滑窗裁剪（coasting不入新点，旧点随age自然过期）。`_motion_amplitude`为滑窗内位置两两最大欧氏距离。
- 新 `SingleTargetTracker(config,factory,algorithm_name)`：内部建 `MultiTargetTracker`，`update`后只返回primary（`replace(result,algorithm=name,track_id=None,tracks=[],details=...target_mode:"single",selection_mode,...,target_selection,motion_amplitude_m)`）；`algorithm_id=f"{name}-SINGLE"`，reset/predict/select/clear委托inner。默认single的`TrackingService._build_algorithm(B/D)`现在返回它；multi仍返回MultiTargetTracker；自定义算法继续registry原核心、无选择能力（`target_selection.supported:false`，select/clear抛 `TrackerAlgorithmError`→API422）。原有B/D数值核/回归不变；service层B/D切换/fallback计数/轨道行为测试仍通过。`status.target_mode`仍single/multi；`latest.tracks=[]`（候选隐藏）、`details.track_count`给内部候选数；`latest.algorithm`是B/D、track_id=None。
- 注意 `max_tracks:3` 同时限制single内部可维护候选数；超过3个目标时只前3条进入选择/回退，UI原始A/B点仍全显示，但紫菱形只有一个primary。要跟更多目标可增大max_tracks（资源允许）或先用multi观察，文档已注明。

### B. 手动选择、邻近回退、anchor

- `MultiTargetTracker.select_target(x,y)` 验证有限米坐标(-10000..10000)后设 `_manual_anchor=(x,y), _selection_dirty=True, _primary_id=None`，立即调 `_primary()`：在现有tracking候选中取到anchor最近者（无tracking则全部候选），写primary并把anchor更新为被选track的核心位置。下一次update继续手动逻辑。
- 手动 `_primary`：`_selection_dirty`或原primary不存在→找距anchor最近tracking候选；原primary仍status=tracking→保持；若原primary仅coasting且 `missed_frames > selection.grace_frames`（默认2）且有tracking候选→选距当前anchor最近的在测候选（不是更远的、也不是旧的coasting自身），anchor跟随新选择；coasting≤grace保持原主（短暂遮挡容忍）；无tracking候选则继续原候选/等。没有在测候选而原lost被删：primary None→新观测再选最近。`clear_selection()`设anchorNone、dirtyTrue、primaryNone并立即用auto重选；`reset()`只清tracks/id/primary并dirty，不清manual anchor；`TrackingService._restore_selection`在set_target_mode/set_algorithm重建B/D时把旧selection_status的anchor重新select到新核心；切自定义无能力则丢弃选择。
- `TrackingService.select_target(x,y,radar_id=None,slot=None)`/`clear_target_selection()`加锁校验运行状态/能力，调用当前算法，`_revision +=1`；status/live_snapshot新增顶层 `target_selection=self._selection_status()`；`_selection_status`无算法支持时返回`{"mode":"auto","supported":False,"selected_track_id":None}`。`radar_id/slot`目前只作为可选请求字段接收（未用于久锁；slot会变），实际身份用全局anchor+候选轨迹连续性。
- HTTP：`POST /api/tracking/select` body需 `x_m,y_m`（可选radar_id/slot）→调用service；`POST /api/tracking/clear_selection`无body；无tracking503、非法/不支持422。`/api/tracking/status`、`/api/status.tracking`、`/ws/tracking`快照自动带target_selection（revision随选择动作递增便于WS即时推状态）。

### C. 自动最大变化幅度与滞回

- `_auto_priority(track)=(motion_amplitude, |v|, last_support, -distance_to_init_focus, -track_id)`；`_primary` auto池=status=tracking候选（全无tracking才用previous/全部）；取max。`switch_margin_m`默认0.05：若previous在候选池且best不是previous，只有 `best_amp >= prev_amp+margin` 才换；两者amp<margin时若best瞬时速度>prev+0.1m/s也可换用于早启动；否则保持previous。旧primary coasting而其他tracking时pool不含previous，直接交给在测候选（已在上一轮multi逻辑，本轮保留）。clear后立即auto重选；之后每次update都可随运动幅度变化切换。
- Config `tracking.selection:{grace_frames:2,motion_window_s:1.5,switch_margin_m:0.05}`；MultiTargetTracker解析并校验 grace int0..100/motion_window0.1..30/switch_margin0..10；无效抛TrackerAlgorithmError。`selection_status`增 `selected_motion_amplitude_m/motion_window_s/switch_margin_m/grace_frames/anchor_x/y/selected_track_id`；`details.target_selection`同。`gimbal_follow`仍读primary预测点，所以手动/自动切换primary后镜头自动跟随新primary，选择动作不会暂停自动跟随（除非手动aim/stop暂停桥接）。

### D. 前端API/UI改动

- `types.ts`增 `TargetSelection`和`TrackLive.target_selection?`；`api.ts`增 `selectTarget(x_m,y_m)`→`tracking/select`、`clearTargetSelection()`→`tracking/clear_selection`；`request`已支持JSON body（上一轮）。`Monitor.tsx`：`selected,choose`改`selected,chooseKey`并定义异步 `choose(key)`：Replay仅本地高亮；实时查`allItems`（当前原始目标）的全局坐标，无则提示；有则 `api.selectTarget`+成功通知+`live.refresh`。`clearTrackSelection`调clear API、清本地高亮、通知“自动选择变化幅度最大”。目标数据标题新增 `.trackPick` 状态文案“已选跟踪目标”/“自动选择·变化幅度最大”+“清除选择”按钮（manual且不busy启用）。底部原自动联动/目标模式开关保留。
- `Radar.tsx`：融合点输出仍取 `latest.tracks.length ? latest.tracks : [latest]`；新增 `isPrimary = !latest.tracks?.length || tr.track_id===latest.track_id`；role=`当前跟踪目标`/`候选目标`，suffix标#track_id，fusion=`A+B融合`/`单雷达`；`<g data-primary ... aria-label=role+…+fusion>`，`<title>`以role开头并保留X/Y、速度、预测、融合来源、量测、engine、模式、航迹等；可见文字从“融合位置/融合 A+B”改为 `当前跟踪目标 [ #id ] · A+B融合|单雷达`（候选类似）。`spaceKey`图例文本“当前跟踪目标”，title解释tooltip仍有融合信息；几何重叠title同步。CSS增`.trackPick`布局和按钮；数据表原样。
- 测试/构建：新增 `tests/test_target_selection.py` 8项；总 **86 项通过**；`npm run check`、`npm run build`通过，新前端资源 `index-BfK4vVRq.js`/`index-DPbrOTgg.css`。实机（PID53188）验证：auto时内部track_count=2但single `tracks=[]`，selected_track_id=2/motion_amplitude≈0.04~0.075；选择A原始目标→manual/id1/anchor→最新primary坐标约(0.102,0.091),used_radars=['A']且follow active；clear→auto重新选择并跟随。见调试日志第9轮。

### E. 限制/待现场验证

- 点选是选“距点击全局坐标最近的已有内部航迹”（最多3条候选），不是人类身份认证；两个目标很近/交叉/遮挡或持续鬼影时会选错或合并。邻域回退是启发式：原目标完全无观测约 `grace_frames+1` 个update（默认3个≈0.3s，与 `reacquire_after_missed_frames=3` 一致）后跳最近tracking目标；原目标如果持续有鬼影观测则不会触发，可能仍锁旧点。此限制继续保留在日志。
- 运动幅度只基于滤波估计位置窗口，不是真实速度/加速度；起转/停止延迟、参数窗口/滞回会影响切换时机，现场多目标测试调参。A/B正式几何标定、供电欠压、PWM/限位/TTL等未闭环项仍见调试日志。

## 2026-12-24 云台近距离干扰抑制（分支 `fix/gimbal-near-interference-tracking`）

完整算法/配置/验收见 [docs/tracking.md](./docs/tracking.md) §10 与 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md) §10；本段是开发实现索引。

### A. 新模块与四层落点

- `backend/tracking/defense.py`（新增）：`NearFieldConfig`（near_gate/global_near/global_min_y/edge_angle）、`GimbalExclusionConfig`（center_x/center_y默认(0,-.12)/radius .20/radius_moving .28）、`GimbalMotionConfig`（omega2°/s/blanking300/init_resume200）、`AssociationConfig`（max_innovation.35/vmax3/gate9.21/speed_diff1.5/max_coast5）、`InitiationConfig`（confirm5/dual3/max_step.35/max_tentative6）、`TrackingDefenseConfig`统一解析校验；`ObservationFilter.apply`只在观测入算法前过滤/打标；`GimbalMotionGate`纯时间/阈值状态机。
- `backend/tracking/models.py`：`Observation`追加`local_range_m/local_angle_deg/low_confidence/allow_initiation`（默认None/False/True），保留旧构造兼容。`local_range`缺省由观测到雷达原点距离计算；局部angle缺省由投影方位-雷达yaw计算；真实`_collect`优先使用原始`distance_m/angle_deg`。
- `backend/tracking/service.py`：构造`TrackingService(...,gimbal=None)`（`main`传真实`GimbalService`）；init解析defense配置、建filter/gate；`_collect`把局部字段写入Observation；每10Hz控制节拍先 `gimbal.motion_snapshot(now_ns)` → `GimbalMotionGate.update` → `ObservationFilter.apply(raw_observations,motion)` → 仅过滤后观测进 `_algorithm.update`；`_observations`计过滤后数量；`status/live_snapshot`增`defense:{totals,last,config}`。`last.gimbal_motion`含moving/init_allowed/reason/omega/命令年龄/冷却；`last.filter`含input/kept/dropped各reason/low_confidence_edge/init_blocked/exclusion半径/中心；累计在totals。
- `backend/tracking/multi.py`：
  * 构造增`association_metric`（默认mahalanobis；`SingleTargetTracker`传euclidean）。新增`_Tentative`、`_tentatives`、`_update_initiation`；`reset`清空tentative和confirmed id。
  * `update`关联before core.update：预测σ=`sqrt(max(P_pred[0,0],P_pred[1,1],0))`；`innovation_limit=max(max_innovation_m,v_max*dt+3σ)`；超硬位置门或d2>mahalanobis_gate=9.21拒绝；径向速度比较需obs有speed且distance>0.2m：e=(obs-origin)/range，pred_radial=x_pred[2:4]·e，差>1.5m/s拒绝；单模式边成本=Euclidean distance，多模式=d²。拒观进unmatched池。confirmed更新后按`missed_frames>max_coast_frames=5`移除，核心自身max_missed/reacquire仅作后备。合格观察命中重置missed即恢复。
  * birth改为tentative连续确认：只取unmatched中`allow_initiation and not low_confidence`；`_pairs`跨雷达配对350mm使用严格`<`；与已有confirmed中心≤350mm重复放弃。tentative下一帧不匹配即丢弃（连续），匹配位移须`<max_step_m=.35`；每帧hits+1，某帧len(cluster)==2则dual_seen；required=`confirm_frames_dual(3)` if dual_seen else `confirm_frames(5)`，达标才创建id/core。容量不足可暂存tentative；同帧新建后重新检查重复以免confirm=1误生二轨。无primary的details带tentative_count/selection；final details `track_count=confirmed数,tentative_count`。
  * 原有滑动窗口motion amplitude、manual anchor/grace、auto max-motion primary保留；新track首次确认后才参与selection/primary；手动选点等待确认。
- `backend/gimbal_service.py`：初始化`deque` motion samples/_last_motion_command_ns/_applied_travel_deg；`_send_pan`发送前若目标行程相对已应用行程变化>0.01°记录命令时间（ACK失败也保留防漏）；成功PAN_SET ACK seq/type/applied匹配后追加`(monotonic,applied_travel)`并更新applied；`motion_snapshot(now_ns)`/status.motion返回omega（相邻样本差/dt，超过`max(.3,2.5/control_hz)`视为陈旧归0）、last_motion_command_age_ms/ns、last_applied_travel、last_sample_age、sample_count；连接/掉线重置状态。`GimbalFollowConfig.center_y_m`默认改-0.12，config同步。
- `backend/main.py`：`TrackingService(..., gimbal=gimbal)`关键接线；未改其他API/前端协议（status多字段向后兼容）。

### B. 配置/回归更新

- `config.yaml tracking`新增近场/排除/运动/关联/起始全部字段+中文/英文注释（含义/调参方向/机械联动）；`gimbal_follow.center_y_m:-0.12`。未改geometry名义值或`fusion_radius_m:.35`。`association.max_coast_frames`是wrapper新有效上限；旧`max_missed_frames:10/reacquire_after_missed_frames:3`仅保留核心备用，不改其原测试。
- 测试适配：旧`test_follow_smoothing`显式给center0避免默认-0.12改变几何预期；旧`test_target_modes/test_target_selection`相关单步初始化测试加`initiation.confirm_frames=1,confirm_frames_dual=1`仅保持旧功能语义；`test_tracking_service/live`加同配置；默认5/3行为由新`tests/test_near_defense.py`专门覆盖。`tests/test_near_defense.py`18项：近场/全局y/排除圆静止/运动半径/边缘降权、omega/命令blanking/200ms冷却、GimbalService回环ACK运动、allow_initiation不计数与连续重置、far track+near云台观测不吸/合格恢复/超5帧删除、速度一致性、单目标最近预测而非最近雷达距离、5帧/双3帧/帧间<.35断streak、边缘不计数可维持旧轨、5→1m连续、service真实gimbal门控时移动期blocked后恢复、service第1层计数、机械默认center同步断言。
- 全量：`~/.venvs/radarsense/bin/python -m unittest discover -s tests -v` → **86 tests OK**（2.22s）；`npm run check`、`npm run build`此前通过且本轮未改前端源代码（新status字段向后兼容；dist仍为2026-12-21第9轮`index-BfK4vVRq.js`/`index-DPbrOTgg.css`）。
- 实机烟测（2026-12-24，Pi `192.168.137.10`，`/api/health pid=19562`）：树莓派重启后up~10min、`vcgencmd get_throttled=0x0`（较之前0x50000有改善，仅一次）、3个ttyUSB存在；启动后两雷达connected约11.2Hz、相机connected、云台connected by-id。`/api/status`：gimbal.motion有omega/last_motion_command_age_ms≈256.7/last_applied_travel153.19/sample16；tracking running B single，latest initialized status tracking x≈0.40 y≈1.12 used B，tentative_count0；`defense.totals` input175/kept110/dropped_near_gate18/global_near13/global_min_y34/exclusion0/edge0/init_blocked61；`gimbal_follow.state=active,center_y_m=-0.12`。仅证明新代码在真实硬件/现有接线启动可运行并产生四层计数，**无人2min零航迹/3m不吸/5→1m连续三项验收尚未人工执行**，不能以烟测代替。

### C. 变更摘要

- 日期2026-12-24，分支`fix/gimbal-near-interference-tracking`（基于`feature/raspberry-pi-integration` `6b4ef8b`），仅修复分支提交，不合并不动main；文档：tracking§10、DEPLOYMENT§10、README§3.3、USER_GUIDE§7、gimbal_serial§5.2、HARDWARE_DEBUG_LOG§6。详细验收/局限/调参见上述文档。
