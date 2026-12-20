# RadarSense 树莓派项目接管与 MATLAB 算法迁移评估

| 项目 | 内容 |
|---|---|
| 评估日期 | 2026-12-20（Asia/Shanghai） |
| 被评估项目 | `/home/wook/RadarSense`（树莓派 `wook@192.168.137.191`） |
| 被评估版本 | `main` 的初始发布提交 `ba3317c`（P1–P5A） |
| 开发分支 | `feature/raspberry-pi-integration`（从 `ba3317c` 新建） |
| MATLAB 对照基线 | 本机 `D:\ZILIAO\MATELAB\radar_layout_simulator_2`，版本 v4.2 |
| 本阶段范围 | 接管评估、IP 绑定修复、协议审查、MATLAB 算法迁移可行性评估；**不迁移算法、不改串口协议和控制逻辑** |

> **阶段二状态说明（2026-12-20 后续提交）**：本文件是阶段一接管时的基线评估快照。随后已按用户决定完成：提交作者/推送身份改为 `wook-WYL <2172748820@qq.com>`；安装几何切换为 MATLAB v4.2 推荐基准；新增 MATLAB 兼容云台协议/控制器与 Linux 下位机串口自动识别；新增跟踪方案对比文档。云台/串口与几何的新状态见 [docs/gimbal_serial.md](./docs/gimbal_serial.md)，跟踪选型见 [RADARSENSE_TRACKING_SCHEME_ANALYSIS.md](./RADARSENSE_TRACKING_SCHEME_ANALYSIS.md)；B/D 跟踪已实现并通过无硬件回归，见 [docs/tracking.md](./docs/tracking.md)，实物部署/标定见 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)。下文保持阶段一原貌，其中“云台未实现/旧几何”等结论仅指当时基线；当前设备仍未接实物，真实硬件验证状态未变。

**结论先行**

1. **项目已具备软件运行条件，但尚不具备完整硬件采集条件。** IP 绑定问题修复后，后端可正常启动，静态前端、HTTP、WebSocket、记录与历史接口可用；用伪终端向真实后端注入官方 LD2450 帧，完整验证了“解析 → 统一坐标 → 实时推送 → 记录 → 回放/CSV”链路。但树莓派当前没有连接两块 LD2450 和 H65 摄像头，真实雷达、相机采集未通过实物验证。
2. **雷达接收协议兼容，云台控制协议不兼容（当前根本未实现）。** RadarSense 后端与 MATLAB 对 LD2450 上报帧的定义一致，可直接接收同一批 30 字节帧。MATLAB 自定义的 `A5 5A … CRC16` 云台 `PAN_SET/STOP/ACK` 协议在 RadarSense 中完全没有对应代码；两套系统的端到端通信并不等价。
3. **MATLAB 算法迁移具备代码和架构基础，但不具备直接“照搬参数即上线”的条件。** 旋转矩阵、角度方向、滤波与预测算法清晰，Python + NumPy 可实现；主要前置条件是先统一安装坐标系与朝向约定、补齐异步到达下的时间/输入适配、增加独立云台控制模块，并把 MATLAB 的单主目标仿真跟踪器扩展或限定为真实场景可接受的方案。

本文先以 `README.md`、`DEVELOPMENT.md`、`USER_GUIDE.md` 和 MATLAB 的 `README.md`、`docs/03_serial_protocol.md`、`docs/04_tracking_algorithm.md` 为主要依据，只在需要核实实现时定向读取源码、配置和接口。

---

## 1. 当前项目结构、运行情况与 IP 问题

### 1.1 技术栈和模块

| 层 | 当前实现 | 关键入口 |
|---|---|---|
| 后端 Web | Python、FastAPI、Uvicorn 单进程、WebSocket | `backend/main.py` 的 `create_app`、`lifespan` |
| 雷达采集 | 每路一个 pyserial 读线程，256000 8N1 读取 LD2450 | `backend/radar.py` 的 `Parser`、`Worker`、`Radar.acquire` |
| 摄像头 | OpenCV V4L2 独立线程，最新帧缓存、JPEG 编码/MJPEG/抓拍 | `backend/camera.py` 的 `Camera` |
| 几何 | 水平安装模型，按偏航角和平移把局部坐标投影为全局坐标 | `backend/geometry.py` 的 `geometry`、`project` |
| 存储 | `data/sessions/<id>/metadata.json`、`frames.jsonl`、`events.jsonl`，抓拍 JPEG；重启恢复 interrupted | `backend/storage.py` 的 `Store` |
| 前端 | React 19、TypeScript、Vite 7、SVG、ECharts；共实时监测与实验分析两页 | `frontend/src/`，构建输出 `frontend/dist/`，由后端静态托管 |
| 预留能力 | `gimbal`、`alarm` 只有配置项和状态占位，没有实现 | `backend/main.py:102` 固定返回 `{"state":"disabled"}` |

依赖锁定在 `requirements.txt` 与 `frontend/package-lock.json`。README 描述的部署目标是 Debian 12 ARM64、Python 3.11、Node.js 22 以上；本机实际为 Debian 12 内核的树莓派 5、Python **3.13.5**（`~/.venvs/radarsense`）、Node **v20.19.2**、npm 9.2.0。实际环境与文档存在版本漂移，但 `pip check` 通过，Node 版本满足 Vite 的 `^20.19.0`，前端可正常类型检查和构建。

启动方式：根目录 `bash start.sh`，其调用 `$HOME/.venvs/radarsense/bin/python -B -m backend.main`。`backend/main.py:24` 在模块加载时读取 `RADARSENSE_CONFIG` 或默认 `config.yaml`；`main.py:235-239` 使用 `server.host`、`server.port` 启动单 worker Uvicorn。正式运行不需要 Vite 或 npm。

### 1.2 IP 绑定问题的根因

- `config.yaml` 的 `server.host` 原值为 **`192.168.77.221`**，但审查时 `ip -br addr` 显示树莓派有线口 `eth0` 的地址为 **`192.168.137.191/24`**（`wlan0` 为 `10.76.84.201/15`）。
- 直接用原配置启动，Uvicorn 输出 `ERROR: could not bind on any address out of [('192.168.77.221', 8100)]`。`main.py:237-239` 把该值原样传给 `uvicorn.run(host=...)`，这是启动失败的直接原因。
- 前端没有写死业务后端 IP：`frontend/src/api.ts:15-35` 使用相对路径 `/api/…`，`api.ts:87-107` 使用 `location.host` 拼 WebSocket 地址；生产环境同源访问，因此改后端绑定后前端无需修改。`frontend/vite.config.ts:3` 的 `127.0.0.1:8100` 只是开发代理默认目标，可由 `RADARSENSE_BACKEND` 覆盖，不是生产绑定错误。
- 其余 `192.168.77.221` 出现在 README、用户手册、开发文档的命令示例中，上下文均说明要换成实际地址，不是运行代码。

### 1.3 修复内容

只在开发分支修改了 `config.yaml`：把 `server.host` 从遗留固定 IP 改为 **`0.0.0.0`**，并加了一行说明注释。`0.0.0.0` 让后端监听本机所有本地接口，不再依赖 DHCP 分配给树莓派的具体地址；也保证本机 Vite 代理默认指向 `127.0.0.1:8100` 时可用。

- 当前访问地址：`http://192.168.137.191:8100/`。
- 安全边界：接口没有登录认证。`0.0.0.0` 同时包含 `eth0` 和 `wlan0`；项目文档要求只在可信网络使用。若无线网络不可信，应在防火墙限制 8100 端口，或将 `server.host` 改回指定有线地址（代价是 IP 变化后需再改配置）。本阶段没有改端口、认证或防火墙。
- 本阶段没有修改 `frontend/` 源码、串口代码或几何算法。

### 1.4 运行与功能验证

所有验证均在修复后的分支上进行，测试用临时配置和临时数据放在 `/tmp`，没有写入仓库跟踪文件。

| 验证 | 结果 |
|---|---|
| Python 环境 | `~/.venvs/radarsense/bin/python --version` 为 3.13.5；`pip check` 输出 `No broken requirements found.` |
| 前端类型检查 | `npm run check` 通过 |
| 前端生产构建 | `npm run build` 通过（8.75 s，2845 modules）；只有既有的单块大于 500 kB 警告（Analytics 约 578 kB），不是构建失败 |
| 修复后真实启动 | 服务保留运行于 `0.0.0.0:8100`，`GET /api/health` 返回 `{"ok":true,"pid":21908}`；PID 重启后会变化 |
| 页面与静态资源 | `/`、`/analytics`、`/docs`、`/openapi.json` 均 200；首页引用的 JS/CSS 资源均 200；不存在的 `/assets/...` 为 404 |
| 业务只读 API | `/api/status`、`/api/geometry`、`/api/devices`、`/api/radar/status`、`/api/radar/latest`、`/api/sessions` 均 200（硬件离线状态在载荷中如实返回） |
| WebSocket | 带同源 Origin 连接 `/ws/radar` 成功；硬件离线时无帧可发，符合预期 |
| 当前硬件状态 | 两路雷达均 `disconnected`、frames=0，错误为配置的 `/dev/serial/by-path/...` 不存在；相机 `disconnected`、frames=0、`error="camera unavailable"`；gimbal/alarm 为 `disabled` |
| 硬件缺失证据 | `/dev/serial/by-path` 不存在、无 `/dev/ttyUSB*` 或 `/dev/ttyACM*`，`lsusb` 只有 root hub；`/dev/v4l/by-id` 不存在，`/dev/video19…` 是 rpi-hevc/pisp 节点而非 H65 |
| 无硬件 API 冒烟（临时配置，端口 8101） | 14 项检查全部符合预期：开始/重复开始 409、记录状态、会话列表/详情、空帧分页、CSV 表头、停止/重复停止 409、离线抓拍与视频流 503、空抓拍列表、未知雷达 404、非法抓拍 ID 404 |
| 虚拟串口端到端（临时配置，端口 8102） | 用 `pty` 构造 256000 串口的 A 路，写入 8 帧官方示例帧（间隔 0.1 s）：A 变 `connected`、frames=8、fps=10；WebSocket 收到 `radar_id=A`；`/api/radar/latest` 解码出 x=-782 mm、y=1713 mm、speed=-16 cm/s、resolution=320 mm 并带统一坐标字段；记录 8 帧、停止 finished、分页 8 条、CSV 8 行，全部通过 |
| 实际传感器/相机 | **未验证**。当前无硬件，不能据此宣称真实采集、视频流、抓拍已验收 |

虚拟串口测试证明现有后端数据通路和官方帧解析在软件上自洽，不替代真实硬件验收。当前服务虽然保持运行，`/api/status` 会诚实地显示硬件离线，这不是“全部功能正常”。

---

## 2. Git 分支管理与提交记录

审查开始时 `git status` 干净，本地和 `origin/main` 都指向 `ba3317c Initial release: RadarSense P1-P5A 双雷达监测系统`。按要求从该提交新建并切换到 **`feature/raspberry-pi-integration`**，随后所有修改都在此分支发生；没有提交到 `main`，没有改写历史，也没有推送到 `origin`（原远程分支不受影响）。

| 顺序 | 提交 | 内容 | 文件 |
|---:|---|---|---|
| 0 | `ba3317c` | 上一任开发者的初始基线，`main` / `origin/main` | 原始全部跟踪文件 |
| 1 | `009f04d` | `fix(config): bind server without stale LAN IP` | 仅 `config.yaml`（+2/-1） |
| 2 | 本文件所在 docs 提交 `docs: add project takeover and MATLAB migration assessment` | 新增综合评估文档 | 仅 `RADARSENSE_PROJECT_ASSESSMENT.md` |

提交前检查：`git diff --check`、`git diff --cached --check` 无空白错误；`frontend/dist/`、`frontend/node_modules/` 属 `.gitignore`，重新构建只更新了被忽略的产物；仓库根目录未产生 `data/` 运行记录；没有加入临时配置、日志、敏感凭据。分支工作树在评估文档提交后应为干净状态（被忽略的构建目录除外）。提交作者使用仓库局部的一次性身份 `DeepSeek Harness <dsh-agent@localhost>`，没有改动全局 Git 配置。

---

## 3. 后端串口通信协议审查及 MATLAB 对比

### 3.1 两条不同链路，不能混为一谈

| 链路 | RadarSense 树莓派当前实现 | MATLAB v4.2 的实现 | 审查结论 |
|---|---|---|---|
| HLK-LD2450 雷达 → 上位机 | **真实串口读取**：`Radar.acquire` 打开配置的串口，持续读字节并解析 30 字节帧；只读，不发送雷达配置命令 | **字节级模拟**：`track.simulate` 生成 30 字节帧，再经 `ld2450.StreamParser`、`decodeReportFrame` 解码；MATLAB 源码中的 `serialport` 仅用于云台发送，未发现实时读取 LD2450 串口的实现 | 字节格式、符号规则、字段单位一致，**雷达接收可直接兼容** |
| 上位机 ↔ 下位机云台 MCU | **不存在**：`config.yaml` 只有 `gimbal.enabled: false`，后端无云台驱动、控制 API、串口帧编码/解码；`backend/main.py:102` 硬编码返回 disabled | 自定义 v1：115200 8N1，`A5 5A` 起始，`PAN_SET/STOP/ACK`，CRC-16/CCITT-FALSE；有 MATLAB 编解码、虚拟下位机回环和可选 `SerialTransport` 物理 COM 发送 | RadarSense 完全未实现该协议，**不能直接驱动 MATLAB 设计的下位机或舵机** |

MATLAB 的云台协议目前也停留在“协议定义 + MATLAB 编解码 + 虚拟舵机回环 + 可选真实 COM 发送”阶段：`SerialTransport` 只发送并排空接收字节，不解析真实 ACK、不自动重传；仓库没有 ESP32 固件，文档明确说明未做真实舵机/硬件在环。因此它的验证强度同样不等同于实物闭环。

### 3.2 LD2450 上报协议逐项对比

RadarSense 依据为 `backend/radar.py:9-57,104-124` 与 `config.yaml` 的 `radars[*].baudrate: 256000`；MATLAB 依据为 `+ld2450/constants.m`、`decodeReportFrame.m`、`decodeTargetBlock.m`、`decodeSigned.m`、`StreamParser.m`、`encodeReportFrame.m` 及 `docs/03_serial_protocol.md` §1。

| 比较项 | RadarSense Python | MATLAB v4.2 | 判断 |
|---|---|---|---|
| 物理层 | pyserial 打开配置端口，`256000`，只显式传 `timeout=.2, exclusive=True`，其余为 pyserial 默认 8N1 | 官方/模拟参数 256000 baud、8N1，10 Hz 典型上报；纯模拟和回环不打开雷达串口 | 参数一致 |
| 帧长与帧头帧尾 | 30 字节，头 `AA FF 03 00`，尾 `55 CC` | 相同 | 一致 |
| 目标槽 | 3 个 8 字节槽，偏移 4/12/20，`struct.iter_unpack("<4H", raw[4:28])` | 3 个 8 字节槽，同一偏移，自写 `u16` 小端 | 一致 |
| 槽内字段顺序 | X、Y、speed、resolution，各 uint16 小端 | 相同 | 一致 |
| 符号规则 | `(v & 0x7fff)` if `v & 0x8000` else `-(v & 0x7fff)` | raw≥0x8000 为 +(raw-0x8000)，否则 -raw | 一致，都是非补码符号位 |
| 单位与方向 | x_mm、y_mm 为 mm，speed_cm_s 为 cm/s；另导出 m、m/s；角度 `atan2(x,y)`；未改写速度符号 | X 右正、Y 前正，mm；速度 cm/s，正值为远离；resolution 为无符号 uint16 mm | 一致；速度正负语义与官方一致，但后端目前只传递径向速度不解算矢量 |
| 空槽 | 四个原始字全零则跳过；全部空槽的帧仍计为有效帧，targets=[] | 全零槽 `present=false`；空帧有效、targetCount=0 | 一致 |
| 校验 | 只检查帧头/帧尾/长度/槽语义，无 CRC | 同左，官方协议本身无 CRC | 一致，都存在无法检测载荷位翻转的协议边界 |
| 流式解析 | `Parser.feed` 支持任意分片、粘包、垃圾字节；无头时保留最多 3 字节潜在帧头前缀；不足 30 字节等待；坏帧尾丢 1 字节重新搜索；`skipped` 累计丢弃字节 | `StreamParser.push` 同样保留帧头前缀、不足 30 字节等待、坏帧尾丢 1 字节；另有 `FramesDecoded/BytesDiscarded/InvalidFrames/Resyncs/BufferedBytes` | 解析语义等价；可观测计数粒度不同：Python 只有 bytes_received 与 skipped_bytes，MATLAB 更细分 |
| 已验证向量 | 本次运行 Python `parse`：官方示例得 x=-782,y=1713,speed=-16,res=320,distance≈1.883 m,angle≈-24.537°；分片+垃圾、坏帧尾后好帧、空帧均符合预期 | 本次实际运行 MATLAB：同一官方帧得到 x=-782、y=1713、speed=-16、res=320、count=1 | 同一输入两边结果一致 |
| 串口异常处理 | 读超时 0.2 s；超过 2 s 无有效帧抛 `no valid frame for 2s`；`OSError` 记 disconnected，其他异常记 error，清空时序窗口，等待约 1 s 重开串口；状态 age≥2 s 且仍 connected 时对外报 error/stale；每帧带软件接收时间 | MATLAB 仿真没有真实读串口链路；`StreamParser` 只有解析计数，不包含设备重连/超时状态机（由调用方负责） | RadarSense 已有真实采集所需的重试/状态机制；MATLAB 此部分不是可直接对比的运行时实现 |

补充：Python 的 `skipped` 包含帧头前垃圾和坏帧尾后逐字节重同步丢弃的全部字节，MATLAB 将“坏帧次数”和“丢弃字节数”分列；两者定位帧的效果相同，只是统计字段不等价。若将来需要远程诊断，可在不改变协议的前提下补齐更细计数。

### 3.3 MATLAB 云台/舵机控制协议（RadarSense 缺失的部分）

MATLAB 源码 `+gimbal/defaultConfig.m`、`encodeFrame.m`、`buildPanFrame.m`、`buildStopFrame.m`、`buildAckFrame.m`、`decodeFrame.m`、`decodeAckFrame.m`、`crc16ccitt.m`、`controllerStep.m`、`bearingToTravel.m`、`travelToPwm.m` 定义并实现了第二套独立串口协议：

- 物理层建议 **115200 baud、8N1**，与雷达 256000 完全分开。
- 帧：`A5 5A | VER=01 | TYPE(1B) | SEQ(u16 LE) | LEN(u16 LE) | PAYLOAD(LEN) | CRC16(u16 LE)`，总长 `10+LEN`。
- CRC 覆盖 VER 到 PAYLOAD 末尾，**CRC-16/CCITT-FALSE**（poly 0x1021，init 0xFFFF，无反射、无最终异或），低字节先发。本次 MATLAB 实跑校验 `"123456789"` → `29B1`。
- `PAN_SET(0x01), LEN=6`：`servo_travel_cdeg` u16 LE（0–27000，即 0.00–270.00°，单位 0.01°）、`flags`（bit0=enable）、`ttl_ms` u16 LE、`reserved=0`。
- `STOP(0x02), LEN=0`：停用/关闭 PWM；`ACK(0x81), LEN=4`：acked_type、status（0 成功、1 CRC 错、2 类型/长度不支持、3 越界、4 未就绪）、applied_angle_cdeg u16 LE。
- 本次实际运行 MATLAB 生成的固定向量与文档一致：

```text
PAN_SET(seq=1, 180.00°, enable=1, TTL=350 ms):
A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C
ACK(seq=1, acked=01, status=0, applied=180.00°):
A5 5A 01 81 01 00 04 00 01 00 50 46 96 CB
STOP(seq=2):
A5 5A 01 02 02 00 00 00 5B E2
```

- 角度模型（`gimbal/defaultConfig.m`）：行程 0–270°，中位 135° 对应全局正前方位 0°；方位范围 ±135°，向右为正；默认 `direction=+1`（行程增大 → 向右）；理论 PWM 500–2500 µs；软件限速 180°/s；启动中位 135°；预测提前量 0.18 s；TTL 350 ms。`controllerStep` 做方位限幅、行程映射、每步限速，再由 `travelToPwm` 换算。本次 MATLAB 实跑：方位 0° → 行程 135.00°、PWM 1500 µs；方位 90°、dt=0.1 s → 行程 153.00°（限速 18°）、PWM 1633 µs、rateLimited=1；方位 200° → 限幅到 135° 并 saturated=1。
- MATLAB 自己并不直接输出 PWM：它把 0.01° 单位的目标行程和使能/TTL 发给下位机，由 MCU 产生 PWM；真实 TTL 看门狗、物理限位和标定仍是下位机责任，当前没有固件实现。`SerialTransport` 还有 DTR/RTS 安全打开握手（先 DTR 后 RTS、flush、等待等），这属于物理发送实现细节，RadarSense 当前没有对应代码。

**兼容性结论（通信）**

- 雷达字节流：**兼容**，RadarSense 可直接消费 MATLAB 模拟/文档所定义的 LD2450 帧；无硬件条件下已用相同官方向量交叉核对。
- 云台/舵机：**不兼容且缺失**。RadarSense 没有任何 `A5 5A` 协议实现，不能直接接 MATLAB 云台固件或舵机；现有 `gimbal.enabled`、前端占位和配置项只是规划，不要把开关改为 true 当作可用。
- 因此整体端到端（雷达 → 跟踪 → 预测 → 云台）**尚不能由现有 RadarSense 直接完成**。本阶段未修改任何协议和串口控制代码。

---

## 4. MATLAB 坐标映射、目标跟踪与轨迹预测迁移评估

### 4.1 坐标映射：旋转规则相同，原点和安装位姿不一致

MATLAB 的规范化模型见 `+radar/poseToGeometry.m`、`localToGlobal.m`、`globalToLocal.m`、`rotateYaw.m`、`defaultParams.m`、`recommended_layout.m`：

- 全局 X 向右、Y 向前；局部 x 向右、y 向前；`atan2d(x,y)`，正前方 0°、右偏为正。
- 旋转矩阵 `R=[cos(yaw) sin(yaw); -sin(yaw) cos(yaw)]`；`P_global = O + R·P_local`。
- MATLAB 的 `pose.x/y` 是封装几何中心，**探测原点 O 是封装前端面中心**：`O = C + R·[0; L/2]`；官方裸模块取 44×15 mm，长边沿前向，因此原点比封装中心前移 22 mm。实际运行 MATLAB 的 `poseToGeometry` 对推荐 R1 得原点 `[-201.08698832, 25.05806115] mm`。
- `recommended_layout.m` 当前推荐：R1 中心 (-212.5, 6.25) mm、yaw **+31.25°**；R2 中心 (212.5, 6.25) mm、yaw **−31.25°**；中心距 425 mm，矩形最小欧氏间隙 389.350298581 mm。即两个推荐雷达是朝内转的。
- MATLAB 的 `defaultParams.m` 中 ±150、∓45° 只是仿真初始起点，不应与推荐布局混用。

RadarSense 的实现见 `backend/geometry.py:5-48` 和 `/api/geometry`：

- 同样以全局 X 右、Y 前、正前方 0°、右偏为正；`project` 的旋转公式与 MATLAB 的 `R` 完全一致：`X=x·cosθ+y·sinθ+t_x`，`Y=−x·sinθ+y·cosθ+t_y`；`global_angle_deg=atan2(X,Y)`。
- 单位是 **m**，局部坐标直接取雷达 mm 值除以 1000；平移量 `t_i` 是名义中心 `(s_i·d/2 + offset_x, offset_y)`，其中 `d=(L_A+L_B)/2+gap`（未填实测中心距时），A 在左 s=-1、B 在右 s=+1。
- **没有前端面 22 mm 原点偏移**；文档 README 明确说“测量原点近似取板中心”。只用长度/横向间距与偏航角，不含宽度、旋转矩形碰撞或 MATLAB 的 ROI/覆盖约束模型。
- 当前 `config.yaml`（运行中 `/api/geometry` 已确认）：`radar_a_length_m=0.05`、`radar_b_length_m=0.05`、`gap_m=0.40`、`center_distance_m=null` → 计算中心距 **0.45 m**；A=(-0.225, 0, **−31°**)，B=(+0.225, 0, **+31°**)。这与 MATLAB 推荐的 R1 +31.25°、R2 −31.25° 的**偏航符号相反**，位置、中心距和原点定义也不同。按 README 的 RadarSense 符号说明，负的 A 偏角/正的 B 偏角表示两雷达向外转，而 MATLAB 推荐为向内汇聚。

数值示例（只为说明两套配置不可互换，并非比较同一物理安装的精度）：对同一局部读数 `(-782, 1713) mm`，用当前 RadarSense A 位姿投影得到全局约 `(-1.777565, 1.065568) m`、`-59.06°`；用 MATLAB 推荐 R1 位姿和前伸原点计算得到约 `(0.019031, 1.895203) m`、`0.58°`。差异来自位姿/原点约定不同，足以让直接移植的跟踪门限、初始位置和云台指向全部失配。

**可行性判断**：旋转/平移的数学概念迁移可行且 RadarSense 已经有可用的 `project`，不需要把 MATLAB 代码逐行照搬；但要在工程上保证两端结果一致，必须先确认实际机械安装到底采用哪套位姿，并决定是否把 22 mm 前端面原点偏移、44×15 mm 封装模型及实测标定纳入 RadarSense。若物理安装确实是 MATLAB 推荐布局，当前树莓派配置的偏航方向需要纠正；若当前 ±31° 外展是实际要求，则 MATLAB 的推荐布局指标不能直接作为本机预期。该字段和历史实验几何快照已写入记录，后续改变原点/模型应显式版本化，避免用新公式重算旧实验。本阶段**没有修改**几何参数或投影逻辑。

### 4.2 MATLAB 跟踪与预测算法

依据 `+track/defaultConfig.m`、`initTracker.m`、`updateTracker.m`、`predictAt.m`、`gimbalBearing.m`、`+gimbal/controllerStep.m`、`docs/04_tracking_algorithm.md`：

| 项目 | MATLAB v4.2 实现 |
|---|---|
| 状态与模型 | 单主目标恒速 Kalman：`x=[X;Y;VX;VY]`，全局坐标 **mm / (mm/s)**；F/Q 由 `dt_s=0.1` 和过程加速度标准差 `σa=300 mm/s²` 构造；H 只观测位置 X/Y；量测方差 `R=55²·I mm²` |
| 航迹起始 | 尚未建航迹时，从当前观测中选离 `initFocus=[0,3000] mm` 最近者；同帧距其 ≤350 mm 的观测等权平均作为初始位置，速度初值 0、速度标准差初值 900 mm/s |
| 关联/门限 | 对每个全局观测做马氏距离 `d²≤13.816`（2 自由度 99.9%）门限；取最小者为主观测，合并 350 mm 内通过门限的观测 |
| 双雷达融合 | 同一帧来自两雷达的全局观测等权平均 `zF`，`R_eff=R/m`，用 Joseph 形式更新协方差；不是维护两条雷达航迹 |
| 丢失/遮挡 | 无有效观测时只做预测外推，状态 `coasting`，仍用预测位置控制；连续丢失超过 10 帧（约 1 s）撤销航迹为 `lost`；下一有效观测重新起始（重捕） |
| 预测 | `predictAt`：`p(t+Δ)=[X+VX·Δ; Y+VY·Δ]`，默认 `Δ=lookahead_s=0.18 s`；这是**恒速短期外推**。`track.randomPath`/`trajectory` 是产生仿真真值的轨迹生成器，不是可迁移的预测器 |
| 云台指向 | `gimbalBearing=atan2d(Xp−Xc, Yp−Yc)`（0°=+Y，右正）；默认云台中心 `[0;0]`。再进入 270° 行程映射、限幅、限速、PWM 理论换算，最终生成 PAN_SET/STOP 帧 |

重要边界：MATLAB 跟踪器**只使用位置观测**，没有把 `speed_cm_s` 径向速度放入观测向量；它只维护一条主航迹，不能直接处理真实场景中的多目标、临时漏检后的多候选、槽位复用；`dt` 固定 0.1 s、噪声/过程参数针对仿真设定（模拟每轴 35 mm 高斯噪声），文档中 241 帧闭环指标（例如推荐布局随机路径下 0.18 s 预测 RMS 约 72 mm）是仿真结果，不是实测精度承诺。本次 MATLAB 实跑仅验证初始化：以 `[0;3000] mm` 起始得到 `tracking`、位置 [0,3000] mm，预测值同点；未重新跑完整 241 帧测试套件。

### 4.3 RadarSense 现状与接入点

- 现有后端没有任何 Kalman、tracker、track id、预测或云台控制代码；`git grep` 在 `backend/` 无跟踪/预测命中。每个雷达线程完成一帧后直接调用 `Store.receive(frame)`：它只对当前帧各 target 做 `project` 并补 `global_x_m/global_y_m/global_distance_m/global_angle_deg`，随后写时间戳、可选落盘并作为 `Radar.latest` 发布（`backend/storage.py:105-123`、`radar.py:104-122`）。
- 前端 `frontend/src/playback.ts:37-67` 只是按雷达/槽位在短时间窗内回溯并画短轨迹，`continuous` 还受 500 ms 间隔和位移阈值限制；槽位 1/2/3 会被复用，不是身份关联，不能当跟踪器使用。
- 因此 MATLAB 的输入 `measurements(k).global_mm` 不能从现有 API 直接取到：需要新增软件层，把 RadarSense 每帧的 `global_x_m/global_y_m`（m → mm 或统一改 SI）转换为全局观测列表，并保证只在 `geometry.enabled` 且 `global_*` 存在、有限、角度非 null 时才使用；几何关闭时只能用局部量，不能冒充全局输入。
- 当前两路雷达是独立线程、异步软件时间戳，一帧在 `Store.receive` 之后才发布 latest；不是 MATLAB 固定 `dt=0.1 s` 的同步离散节拍。迁移时必须由真实时间差驱动：可按单调时钟/帧时间戳计算实际 dt，或做带超时的固定周期聚合窗口（例如约 100 ms）把同一时刻附近两路观测合并；进程卡顿、重复旧帧、空帧、单路离线、乱序到达都要有明确策略。空帧不应被当成目标在原点，超过约 1 s 无观测要进入 MATLAB 已有 `coasting/lost` 语义的对应实现。
- 算法应放在独立的跟踪/控制任务或纯计算模块，读取只读快照，不占用雷达采集线程、`Store.lock` 或 WebSocket 发送循环；这与 `DEVELOPMENT.md` 的“舵机及控制模块二次开发”约束一致。

### 4.4 迁移方案建议（仅评估，未开发）

1. **语言**：在树莓派生产环境用 **Python + NumPy** 重写 CV-KF/门限/融合/Joseph 更新/predictAt 更合适；NumPy 已是运行依赖，无需额外 MATLAB Runtime。MATLAB 代码和测试向量作为参考与回归 oracle。不建议在 ARM 上部署 MATLAB 或外部服务作为在线实时依赖。
2. **模块划分建议**：`backend/tracking.py`（纯算法、可单测、输入时间戳+全局观测、输出航迹与预测）；`backend/gimbal.py`（帧编码/解码/CRC/传输）；独立控制任务（聚合调度、安全状态机、超时/STOP）。HTTP/WS 只读状态可加到 `/api/tracking/status` 等新路径，保持现有 `/api/radar/latest` 的原始帧结构兼容；前端只读取可选新字段，回放不得触发控制。
3. **算法迁移顺序**：先单一来源、单一目标、只输出估计/预测（不驱动舵机），用 MATLAB 的数值向量和实测原始帧离线回放验证位置/速度/协方差/预测；再接入云台输出。真实多目标场景需要另加航迹管理、全局最近邻/匈牙利分配、出生/死亡、误检/遮挡策略；若短期只支持单目标，应在产品上明确“选定关注目标”，不能把最近目标或槽位 1 当作已解决多目标跟踪。
4. **控制协议迁移**：在实现 `gimbal.py` 时按 MATLAB 向量做逐字节回归（PAN/ACK/STOP、CRC、异常长度/CRC/越界），先 Loopback，再硬件；独立串口线程/任务、TTL 保护和 STOP 失效安全必须在树莓派侧和 MCU 侧都成立，且不得在雷达读线程或事件循环里阻塞等待。当前 `/api/status` 的 gimbal 占位不足以驱动任何硬件。
5. **效果标定**：真实 LD2450 的噪声、安装偏差、虚警/遮挡与仿真不同；MATLAB 的默认 σ/R/Q/门限/融合半径只能作为初值，必须采集真实静止/运动目标数据重新调参。径向速度是原始径向分量，不是全局 `VX/VY`，如需利用可把单位视线投影加入观测模型，但那超出 MATLAB 现有单位置跟踪器。

**迁移可行性结论**：算法数学本身成熟度和文档完整度足够，Python 实现可行，属于“中等工作量、可落地”；决定能否上线的是上面的坐标系与硬件前置项，而不是 MATLAB 公式难度。**当前不具备直接进入算法开发的交付条件**，但具备实施基础：需先完成实际安装/硬件确认和接口设计评审，随后从离线单目标跟踪器开始分阶段开发。

---

## 5. 后续开发建议与关键问题

| 优先级 | 事项 | 要解决的问题/验收依据 |
|---|---|---|
| P0 | 接上两块 LD2450、USB-TTL、H65 摄像头并核对实际 by-path/by-id | 当前 `/api/status` 雷达仍是 disconnected、相机 offline；只有两路均 connected、fps/帧数持续增长、相机分辨率/fps 正常且 MJPEG/抓拍可用，才算完整硬件运行条件 |
| P0 | 现场确认安装基准 | 明确实际是外展 ±31° 还是 MATLAB 推荐内聚 ±31.25°；决定雷达测量原点取封装中心还是前端面、是否采用 44×15 mm 封装和 22 mm 前移；量中心距/偏角/偏移并更新配置前保留旧实验快照 |
| P0 | 网络与部署收口 | `0.0.0.0` 无认证暴露所有接口，按可信网络限制；旧文档示例 IP 与实际配置的漂移应统一；实际 venv 为 Python 3.13.5，若必须复现文档的 3.11 需固定环境 |
| P1 | 协议/驱动补齐 | 若要驱动云台，先新增独立舵机串口模块并完成 MATLAB 向量一致性、CRC、错误帧、ACK/STOP、Loopback 单元测试；再评估 Linux 下 DTR/RTS 等串口打开细节和 MCU 固件。当前阶段没有改协议 |
| P1 | 跟踪器移植与回放验证 | 先实现纯函数/类并添加数值基准，离线回放真实原始帧；处理异步 dt、单路掉线、空帧、coasting/lost、重启；测量真实噪声后再调 R/Q/门限 |
| P2 | 多目标与产品化 | 多航迹关联/融合、误检与槽位切换、相机与雷达时间对齐、前端展示与可观测性；MATLAB `randomPath` 仅作为测试激励，不当作生产能力 |

**资料缺失及其影响**

- MATLAB 核心源码、协议文档、跟踪算法文档、官方样例与输出文件均存在，本次还实际运行了 MATLAB 关键函数做交叉核对；没有“缺少 MATLAB 源码导致无法评估”的问题。
- 未提供/未发现：可烧录的 ESP32 等云台下位机固件源码；真实串口 ACK、TTL 回中、舵机 PWM 的硬件在环记录；真实 LD2450/H65 的采集记录与标定数据；实际机械安装测量或雷达一致性数据。影响是：协议在真实下位机上的互操作性、真实噪声下的跟踪精度与云台稳定性都不能保证，只能给出代码/仿真层面的可行性结论。没有真实历史记录也意味着无法在接管时回放真实数据做基线。
- 树莓派缺少真实硬件连接，本轮“正常运行”的证据只覆盖软件服务、接口及虚拟串口注入。

---

## 6. 最终结论

- **当前项目是否具备正常运行条件？** 修复 IP 绑定后，**软件服务已可正常启动并对外提供页面、HTTP/WebSocket、记录和历史功能**；但两路雷达和相机实际离线，**完整硬件采集运行条件尚不具备**，真实功能未经实物验收。
- **通信协议是否兼容？** **LD2450 雷达上报链路兼容**（帧格式、符号规则、单位、流式重同步语义一致）；**云台控制链路在 RadarSense 中缺失，不兼容**。不能把现有 RadarSense 直接接到 MATLAB 设计的云台 MCU 上使用，且 MATLAB 侧的真实下位机也尚未实测。
- **MATLAB 算法迁移是否具备实施基础？** **具备实施基础**：坐标映射、CV 卡尔曼跟踪/双雷达等权融合/0.18 s 外推和云台映射均有可读源码、文档和仿真结果，用 Python/NumPy 迁移可行；但必须先解决安装位姿与原点一致性、异步时间适配、真实参数标定和独立云台驱动缺失问题。当前按任务要求**暂停在评估阶段**，未开展算法迁移开发、未修改串口协议和控制逻辑。
