# RadarSense 雷达 / 摄像头 / 云台实物部署建议与标定需求

> 版本：2026-12-21，适用开发分支 `feature/raspberry-pi-integration`。
> **当前状态（2026-12-21）**：已接入实际硬件：`/dev/ttyUSB0/1/2`（3×CH340）、`/dev/v4l/by-id/usb-H65...`→video0/1；后端实测两雷达connected约11Hz、相机connected 1280×720约20fps、云台connected（按排除雷达端口后自动选剩余tty/ by-id）。已实测STOP/PAN_SET ACK与自动跟随闭环，详见 `docs/gimbal_serial.md` §5.1、`docs/tracking.md` §7。**同时树莓派出现欠压/重启，需先处理§0供电项**。本文其余是部署/标定操作与记录要求；未实测的标定项仍须按表完成，不能把当前连通当成标定完成。
> 参考：MATLAB `recommended_layout.m`/`+radar/defaultParams.m`/`+radar/poseToGeometry.m`、MATLAB `docs/06_serial_port_detection.md`、LD2450 官方协议 V1.03、本项目 `docs/gimbal_serial.md`、`docs/tracking.md`。

## 0. 安全边界与部署顺序

- 任何参数修改前先备份 `config.yaml`（运行配置可用 `RADARSENSE_CONFIG=/home/wook/RadarSense/config.yaml` 指定），并确认没有实验在记录（`GET /api/recording/status`）。
- 建议顺序：**机械安装/走线 → 两台雷达分别接入识别 → H65 相机 → 云台先 Loopback/虚拟 MCU 验证 → 接真实 MCU（舵机先脱开负载、限流供电）→ 标定与验收 → 最后才考虑启用 D/自动联动**。
- 舵机动力电源与树莓派逻辑电源分开；MCU/舵机 5–6 V 大电流不要从 GPIO 取电。树莓派 UART IO 是 3.3 V，USB-TTL 与 MCU 逻辑电平需匹配，信号地共地；接线前断电。
- **2026-12-21 实机供电告警（P0）**：接上两雷达+H65+云台后观察到 `vcgencmd get_throttled` 返回 `0x50000`（bit16欠压已发生、bit18节流已发生），`dmesg` 多次 `Undervoltage detected!`，期间SSH/网络掉线、8100拒绝连接、uptime复位（多次重启）。这是树莓派5供电/线缆或舵机大电流拉低电源的问题，不是下位机协议问题。处理：足额5V/5A树莓派5电源、短粗USB-C线、舵机独立5–6V电源并共地、避免舵机电流经过Pi；开机后空载/满载检查 `vcgencmd get_throttled` 应无欠压位、`dmesg | grep -i undervoltage` 无新记录，重启后不应再掉线。未解决前不要无人值守开自动跟随。
- 当前后端接口无认证，`server.host: 0.0.0.0` 仅在可信有线网络使用；调试电脑不要同时运行第二个 RadarSense 采集后端。

## 1. 安装前的硬件与软件准备

| 类别 | 清单/检查 | 备注 |
|---|---|---|
| 主控 | 树莓派 5（Debian 12 ARM64），项目 venv `~/.venvs/radarsense` | `pip check` 应通过；当前实际 Python 3.13.5，文档旧目标 3.11，需在报告中记录实际版本 |
| 雷达 | 2× HLK-LD2450，2× USB-TTL 模块；供电 5 V、能力>200 mA，IO 3.3 V | 官方协议默认 256000 8N1，10 Hz；每路每帧最多 3 目标；板卡裸模块约 44×15 mm |
| 相机 | 1× H65 USB 摄像头（UVC/MJPEG） | 镜头/云台支架固定牢靠，线缆留活动余量 |
| 云台 | 水平 270° 舵机、支持本项目自定义协议（或可烧录）的 MCU、独立舵机电源 | 当前仓库无 MCU 固件；MCU 必须实现 `docs/gimbal_serial.md` 的 CRC/帧/ACK/TTL 语义。只控制水平方位，不含俯仰 |
| 工具 | 卷尺/直尺、角度尺或倾角仪、标记胶带、可调限流电源、绝缘/固定件、测试参考靶（角反/静止人/带标记移动物） | 标定数据用 CSV/JSON 保存并注明日期、固件、接线、人员 |
| 软件 | `git status` 在开发分支；`bash start.sh` 可启动；`python -m unittest discover -s tests -v` 通过 | 无实物时 API 会如实返回雷达/相机/云台 disconnected，不是故障 |

当前配置是 MATLAB v4.2 **推荐名义基准**（尚未实物验证）：两端是 44×15 mm 封装、前端面探测原点（前伸 22 mm）、中心 (-212.5, 6.25)/(+212.5, 6.25) mm、yaw +31.25°/−31.25°。它要求两块雷达**左右对称、长边朝各自局部 +Y 前向、向外/内按 MATLAB 推荐的相向偏转**（左雷达正 yaw 指向右前；右雷达负 yaw 指向左前）。安装时不要仅凭“看起来对称”判断，最终以实测 yaw/中心位置为准。

## 2. 机械安装建议

### 2.1 基准定义（先统一语言）

- 全局 X 向右、Y 向前；原点为两雷达名义封装中心连线的中点；`atan2(X,Y)` 度，0°=+Y，右偏为正。局部 x 右、y 前；LD2450 原始 X 正值对应面向雷达时的右侧，Y 正向前；速度原始径向，正=远离。
- MATLAB 基准中 `pose.x/y` 是**封装几何中心**，探测原点 `O=C+R[0;L/2]`；本项目 `/api/geometry` 返回的 `radars.A.x_m/y_m` 是投影实际使用的**前端面原点**，同时给出 `center_x_m/center_y_m` 方便和卷尺实测的中心位置对照。两者不要混用。
- 全球坐标系原点/云台转轴暂约定为雷达中心中点；如果机械云台转轴和该点有偏移，自动跟随桥接使用 `tracking.gimbal_follow.center_x_m/center_y_m`（**2026-12-24机械优化后默认(0,-0.12)**，旧0为历史），必须实测该偏移并更新配置；排除圆`tracking.gimbal_exclusion.center_x_m/center_y_m`必须同步。不能用手动 `/api/gimbal/aim` 的角度直接当目标相对云台轴的方位。2026-12-21 起自动跟踪已通过独立桥接接入云台（见§0/§7、§9）。

### 2.2 安装步骤

1. 选刚性安装板/支架（MATLAB 仿真底板边界 `boardX ±350 mm, boardY ±300 mm` 仅其模型假设，可作为起始布置参考；以实际固定结构为准）。两雷达保持同一水平高度（二维模型假设），镜头/雷达朝向同向基准，紧固防松、减少振动。
2. 按名义基准放置 A（左）、B（右）：封装中心约 A(-212.5, +6.25) mm、B(+212.5, +6.25) mm，中心距 425 mm；A 的 yaw≈+31.25°、B≈−31.25°（朝内交叉覆盖）。用胶带标记理论中心/前方轴；**只作为起始名义值**。
3. 板卡长边沿前向，模块前方（探测方向）不要被支架/线缆/外壳遮挡；雷达面朝监测区，镜头在云台轴上并且尽量与雷达基准同高。
4. 预留 USB 线弯曲半径与应力释放，USB 插头固定；两路雷达的 USB-TTL 建议插在可复现的固定物理口，记录 `by-path`；云台 MCU 用自己的 USB 串口/线（勿与雷达 UART 共用）。
5. 记录：实物照片（俯视/正视）、中心距、yaw（用角度尺/手机水平仪或贴纸几何测量）、两雷达探测原点与基准原点的偏差、相机光轴中心坐标、云台轴坐标。**未实测前保持配置 `reference: matlab-v4.2-recommended`，仅代表名义基准。**

> 注意：当前物理安装要求是按 MATLAB 推荐值布置，非说当前房间已经如此。若现场空间导致必须改角度/间距，先记录实测值再改配置，并重新评估覆盖/重叠以及 MATLAB 仿真的参数是否还适用。

## 3. 雷达接入、识别与标定

### 3.1 接入与固定设备名

```bash
ip -br addr                     # 核对有线地址，例如当前 eth0 192.168.137.191
ls -l /dev/serial/by-path/ /dev/serial/by-id/
id                              # 确认用户属于 dialout 组；否则 sudo usermod -aG dialout $USER 后重新登录
```

- 逐个拔插 USB-TTL，观察哪些 `/dev/ttyUSB*` 和 by-path/by-id 出现；把 A 的线插回 A 的固定口，B 同理。Linux 的 `/dev/ttyUSB0/1` 数字可能随枚举顺序变化，配置优先用 `/dev/serial/by-path/...` 或 `/dev/serial/by-id/...` 稳定链接。当前 `config.yaml` 里两个 `platform-xhci-hcd...` 是示例/上一环境的值，本机必须用 `ls` 看到的名字替换。
- 对应修改 `config.yaml` 的 `radars[0].port`（A 左）和 `radars[1].port`（B 右）；**不要交换 A/B**。保持 `baudrate: 256000`、`enabled: true`，后端不发送雷达配置命令。
- 云台自动识别以当前配置的雷达端口为排除项；确认 `radars[*].port` 在接入后能 resolve 到实际 tty，之后 `GET /api/gimbal/ports` 才能正确把它们排除。

### 3.2 上电验收（先看状态，不急着调参数）

```bash
curl -fsS http://127.0.0.1:8100/api/status | python3 -m json.tool | less
curl -fsS http://127.0.0.1:8100/api/radar/A/latest
curl -fsS http://127.0.0.1:8100/api/radar/B/latest
```

合格基线（记录实际值）：A、B `state=connected`；`frames`/`bytes_received` 持续增长；`fps` 应接近 LD2450 典型 10 Hz（由后端按实际收帧时间估算，记录偏差）；`age_s` 小且稳定；`skipped_bytes` 不持续快速增长；`raw_frame` 为 30 字节大写 hex；`target_count` 0–3。用静止参考物确认目标只在对应扇区出现；越过 2 s 无有效帧应转 error/stale，这是预期异常处理。若只有一路在线，先查 `by-path`/线缆/供电/USB口；不要把 A 的端口填到 B。

可在 `RADARSENSE_CONFIG` 指向的隔离配置里只启用 A，逐个核对左右/坐标符号；记录每路独立检测结果。记录真实录制的数据目录（默认 `data/sessions/<id>/frames.jsonl`）用于离线标定，避免覆盖原始数据。

### 3.3 雷达标定项目与方法

| 标定项 | 操作 | 输出/配置动作 |
|---|---|---|
| 设备映射 | 屏蔽 A/B 单个雷达，观察 `/api/status`、`/api/radar/latest`；确认 A 在左、B 在右；用手从右向左移动，检查局部 `x_m`/`angle_deg` 右正左负 | 固定 by-path/by-id；错误则改端口或安装朝向，不改协议 |
| 安装中心位姿 | 用卷尺/卡尺量两封装中心间距（或按实际 `center_distance_m` 实测值）、中点偏移；角度尺测各 yaw；确认雷达 A/B 封装朝向 | 更新 `geometry.center_distance_m`（实测优先）、`offset_*_x_m/y_m`、`yaw_*_deg`、`radar_*_length_m`；`gap_m` 可留作记录值 |
| 前端面原点/偏差 | 在若干已知参考点比较 `/api/geometry` 前端面原点与投影结果；若偏差系统方向一致可先核对中心/偏角，不要盲调软件 offset 补偿错误安装 | 若原点定义/封装尺寸与实物不符，记录并评估 `origin_mode`/尺寸；修改后旧实验几何快照不重算 |
| 静态位置噪声/偏差 | 在 ROI 内选至少 7–9 个点（推荐覆盖 X：−2.5、0、+2.5 m，Y：1、2、3、4 m 中可行点；避开盲区）；静止参考靶（或站定的人，记录姿态）每点采 ≥60 s；保存原始 `frames.jsonl` | 统计每路局部/全局 x、y 误差均值、标准差、分距离/角度误差、漏检率、检测率；用于 `measurement_std_m` 与安装修正 |
| 角度/距离范围 | 沿不同距离（1、2、3、4、6 m）与角度（0°、±30°、±55°附近）测；记录边界丢检 | 确认名义 6 m/±60° 是否满足现场；实际 FOV/盲区以实测为准，不把仿真当保证 |
| 速度标定 | 让反射目标沿已知方向匀速远离/接近（例如直轨道或受控人行走，记录参考速度）；比较每路 `speed_m_s` 的符号、偏差、重复性、零速噪声；覆盖纯径向、纯切向、斜向 | 得到每路径向速度偏差 b_i 与标准差 σ_v,i；写入标定记录，按需设置 `tracking.radial_speed.measurement_std_m_s`，D 门限/权重需据此调整（当前 0.10 m/s 是占位） |
| 双雷达一致性 | 同一静止/运动目标同时被 A/B 看见，比较两路投影到全局位置差、方位差、速度投影一致性；检查是否有明显固定偏差 | 作为融合半径 `fusion_radius_m`、是否需要 per-radar 修正、D 速度权重依据；偏差大先查安装/时钟/标定 |

**速度标定注意**：LD2450 速度是每路相对视距的径向分量，cm/s 量化，正=远离、负=接近；纯切向运动径向≈0 是物理正常，不可据此判静止/无效。用直尺/轨道/标记物做参考或录制视频人工核对。所有标定结果写表：日期、固件、雷达序列号、点点位、样本数、均值/标准差/单位；原始数据保留。

## 4. H65 摄像头接入与标定

### 4.1 接入与端口

```bash
ls -l /dev/v4l/by-id/ /dev/v4l/by-path/ /dev/video*
```

- 只插 H65 后看新增的 `/dev/video*` 与 `/dev/v4l/by-id/usb-...`；把稳定的 `/dev/v4l/by-id/...` 写到 `camera.device`。当前配置的 `usb-H65_USB_CAMERA_H65_USB_CAMERA-video-index0` 是上一环境示例，必须按本机实际替换；缺 `/dev/v4l/by-id` 时用 `v4l2-ctl --list-devices`（如装了 v4l-utils）确认节点；不要盲填 `/dev/video19` 等 rpi 编解码节点。
- 确认运行用户在 `video` 组（当前 wook 在 video 组）；`camera.enabled: true`。当前后端用 OpenCV V4L2 请求 `width=1280,height=720,fps=25,format=MJPG,buffer_size=4`；实际驱动可能协商成不同分辨率/帧率，以 `/api/camera/status` 的 `resolution/fps` 为准。
- 启动后验证 `GET /api/camera/status`：`state=connected`、frames 增长、`age_s<1`、resolution 合理；浏览器打开 `/` 或直接访问 `/api/camera/stream` 看到 MJPEG；`POST /api/camera/capture` 返回 Photo，再取 `/api/captures/<id>` 可解码查看。手动抓拍在相机离线/过期时按设计返回 503，不写坏照片。抓拍/视频流目前只在页面打开时保持；这是运行机制。

### 4.2 摄像头标定/部署验证项

| 项目 | 方法 | 记录/用途 |
|---|---|---|
| 光轴/安装几何 | 把相机装到云台旋转轴上方/轴线上；在正前方已知距离（如 1 m、2 m、3 m）放置居中参考靶，调支架使靶心落在图像中心附近；对比雷达 0° 参考线与图像中心 | 记录光轴相对雷达/云台零位的水平、垂直偏差；当前没有自动相机标定代码，先机械调整并记录 |
| 像素—方位对应 | 固定距离，把标记物沿水平圆弧移动多个角度（如 −30°、−15°、0°、15°、30°，确保在雷达 ROI 与画面内），记录图像像素列 u 与雷达全局/云台方位角；重复不同距离 | 拟合每米/像素或焦距/主点、水平 FOV、镜头畸变；用于后续相机—雷达对齐/抓拍定位；不要仅凭常见 FOV 假定 H65 参数 |
| 视场覆盖/盲区 | 对比相机画面四角与两雷达并集/交集覆盖；记录目标在画面内但雷达丢失、或雷达有点但不在画面的区域 | 决定安装高度/俯仰/位置；当前不做自动融合目标识别 |
| 时间差 | 同时看带毫秒显示/移动光源的相机画面与雷达 `timestamp_ns`，重复采样估计相机捕获时刻相对雷达软件时间偏移 | 记录偏移/抖动；后续抓拍关联目标时补偿 |
| 图像质量/延迟 | 实际分辨率、帧率、整机 CPU/温度、网络 MJPEG 延迟；灯光/逆光/运动模糊 | 在 `camera.*` 记录最终配置；若需要手动曝光/对焦需评估扩展相机参数（当前代码仅设置宽高、FPS、FOURCC、缓冲、JPEG质量） |
| 云台运动联动 | 手动 `/api/gimbal/aim` 不同方位后，看相机画面是否随云台转动、目标是否保持在预测画面区域；检查线缆不拉扯、限位不顶 | 记录可用水平范围、画面中心与云台行程映射；相机随云台转动的安装稳固性 |

视频/图像仅是监控证据，不用于本阶段自动跟踪；真实相机参数和 FOV 需以实际镜头/标定结果记录。

## 5. 云台 MCU 接入与标定

### 5.1 先无实物验证，再接 MCU

1. 无硬件时运行 `python -m unittest discover -s tests -v`；云台协议/舵机映射/PAN_SET/ACK/STOP 已通过 MATLAB 向量与 PTY 虚拟 MCU 测试。
2. 可临时把 `gimbal.loopback` 设为 `true`（配置副本，不要提交到正式配置）启动：`GET /api/gimbal/status` 应 `connected/mode=loopback`；`POST /api/gimbal/aim {"bearing_deg":30,"hold_ms":1000}` 后 `frames_sent/acks_ok` 增长、`last_ack.ok=true`、`travel_deg` 按 180°/s 限速移动；`POST /api/gimbal/stop` 返回 `acked_type=2,ok=true`。该模式仅协议仿真，不驱动实物。
3. 真实接线（**舵机先不装摆臂/空载限流**）：MCU 使用 MATLAB v4.2 自定义协议，建议 115200 8N1：`A5 5A 01 01 seq(LE2) 06 00 angle_cdeg(LE2) flags(bit0 enable) ttl_ms(LE2) 00 crc16(LE2)`；`STOP 0x02 LEN0`；`ACK 0x81 LEN4(acked_type,status,applied_cdeg)`；CRC-16/CCITT-FALSE 覆盖 VER..PAYLOAD。详细见 `docs/gimbal_serial.md` 与 MATLAB `docs/03_serial_protocol.md`。当前仓库不含 MCU 固件，MCU 必须先实现并验证该协议（含 CRC 错误/越界/未知类型响应、TTL 看门狗、上电中位/安全策略）。
4. 接 MCU 后查看 `GET /api/gimbal/ports`：应列出 `/dev/ttyUSB*`/`ttyACM*` 与 by-id，两个雷达端口应 `excluded=true`。若仅剩唯一物理 USB 串口（MCU）自动选中 `state=selected`；若多个候选 `ambiguous`，把 MCU 的 `/dev/serial/by-id/...` 写入 `gimbal.port`，或在 `gimbal.port_hints` 填唯一可识别文本（例如厂商/型号/VID/PID/序列号片段）。识别不打开不写候选，不会向雷达发云台帧。确认 `GET /api/gimbal/status` 最终 `state=connected`、`port` 是期望设备、`mode=auto`（或 serial）。
5. DTR/RTS：配置默认 `release_dtr/release_rts: true`、`boot_delay_s: 1.5`，按 MATLAB v4.2 先 DTR false→RTS false→清缓冲→等待 1.5 s→再清缓冲。若自制 MCU 的 DTR/RTS 接复位/BOOT 引脚不当，可能进 Boot/复位；先空载确认串口打开日志 `serial_open_trace`/`handshake_warning`，再按板卡调整。不要自动假定所有 USB 串口都是 MCU。

### 5.2 舵机与协议标定项目

| 标定项 | 方法与安全 | 需要记录的参数/结果 |
|---|---|---|
| PWM 端点/中位 | 空载/限流；MCU 分别以安全小步输出近似 0°/中位/最大行程，找不抖动、不顶机械限位范围；核对 MATLAB 默认 500/2500 µs、中位1500 µs 是否适合实际舵机 | 实际 `pwm_min_us/pwm_max_us`、行程端点、中心角度；**当前 Python 只算理论 `pwm_us` 不直接输出 PWM，MCU 固件的 PWM 标定必须与其一致**；将实际值同步到配置/固件 |
| 行程范围与方向 | `aim` 小角度（±10°、±20°先试），观察镜头是否向命令方位（正=右）转；比较 `travel_deg` 与量角器/IMU读数；若反向检查 `direction`（+1/-1）并确认机械 | `servo_travel_deg`（默认270）、`center_travel_deg`（135）、`bearing_range_deg`（±135）、`direction`、实际机械限位（必要时缩小范围）；方向错先断电排查不能硬顶 |
| 零位/轴心 | 目标0°应为全局+Y；把镜头正对前方标定0°；量出云台转轴相对雷达中心原点的 x/y 偏移 | `initial_travel_deg`/中位；云台轴心偏移（后续自动跟踪桥接需用；当前 `GimbalService` 只接受方位角，校正需在桥接层/机械对齐） |
| 线性和回差 | 在安全范围取 −90、−60、−30、0、+30、+60、+90°（或实际可用范围）每个点停稳读角度，往返各多次 | 最大角度误差、回差/齿隙、死区、重复性；如需补偿在标定记录注明，当前软件不做非线性补偿 |
| 限速/阶跃 | 从0°给+60°目标，记录实际行程随时间/ACK applied角度；检查每步≤18°（`max_rate_deg_s=180, control_hz=10`）且机械不剧烈冲击 | 实际最大角速度、稳定时间、超调/振荡；必要时减小 `max_rate_deg_s`（MCU 与上位机都应限速） |
| TTL/失效保护 | 安全范围内发一次目标（`hold_ms` 短于持续发送），停止调用 `/api/gimbal/aim` 等租约过期，不再有 PAN_SET；确认 MCU 在 TTL=350 ms 后按约定回中/释放并置 link lost；发送 STOP 后确认禁用，下一次 enable PAN_SET 才恢复 | 实测 TTL 延迟/行为；若不符合必须修 MCU 固件再允许自动联动；注意当前 Python VirtualServo 不模拟 TTL 计时，实物 TTL 只能硬件验证 |
| ACK/通信质量 | `/api/gimbal/status` 记录 frames_sent、acks_ok、ack_timeouts、protocol_errors、last_ack.latency_ms/attempt；连续跑≥5–10 min | 目标 ACK成功率100%、超时0/极少、延迟记录；若 timeout/CRC 错需查接线/地/波特率/固件，不盲目增大 retries；协议错误计入 `protocol_errors` |
| 物理掉线/重插 | 在空闲和手动 aim 两种状态拔掉 MCU USB：前端应在一次2 s状态轮询内由“在线”变“离线”，`/api/gimbal/status` 为 `disconnected`、`port=null`、`last_disconnect_reason` 记录路径消失；重新插上后在 `detect_interval_s` 内自动重新识别/连接（或显式 port 重开）。确认旧 fd 不再被持有（`/proc/<pid>/fd` 无 `(deleted)` tty） | 记录掉线/恢复延迟、重插后的新 by-id；若显示仍在线/一直错误，记录 `state/error/port/last_disconnect_reason/serial_open_trace`。Linux 热拔插回归已由 PTY 路径消失测试覆盖，真实 USB 行为仍须现场验证 |
| 云台—相机—雷达联合 | 手动 aim 扫 −60°..+60°安全范围，在固定距离看画面目标位置与雷达方位一致性；用已知方位参考物记录 sys angle -> camera pixel -> radar angle | 联合偏差表；用于后续自动瞄准的轴心/零位校正。手动阶段不要开启无人监控自动控制 |

## 6. 标定后需要写入配置/固件的参数清单

| 配置/文件 | 参数 | 标定来源/说明 |
|---|---|---|
| `config.yaml` `geometry.*` | `center_distance_m`（实测优先）、`yaw_a_deg/yaw_b_deg`、`offset_a_x_m/offset_a_y_m/offset_b_x_m/offset_b_y_m`、`radar_a_length_m/radar_b_length_m`、可选宽度 | 卷尺/角度尺/静态点残差；`gap_m` 记实际边距；`origin_mode: front_center` 对应前端面原点，改尺寸/基准需版本记录旧实验不重算 |
| `config.yaml` `radars[*].port` | 两个稳定 by-path/by-id | 必须与左右 A/B 对应；保持256000 |
| `config.yaml` `camera.*` | `device`、宽高/FPS/MJPEG、质量 | `ls /dev/v4l/by-id/` 与实际协商；记录实际 resolution/fps |
| `config.yaml` `gimbal.*` | `port/port_hints`、`servo_travel_deg/center_travel_deg/bearing_range_deg/direction/pwm_min_us/pwm_max_us/max_rate_deg_s/initial_travel_deg/ttl_ms/boot_delay_s/release_dtr/rts` | 舵机/机械/MCU实测；`lookahead_s=0.18`先作初始，后续用运动数据评估；`control_hz`、ACK timeout/retries据实调 |
| `config.yaml` `tracking.*` | `measurement_std_m`（静态位置残差标准差）、`process_accel_std_m_s2`（运动加速度统计/调参）、`gate_chi2`、`fusion_radius_m`、`max_missed_frames`、`init_*`; `radial_speed.measurement_std_m_s`（径向速度标定残差）、`gate_chi2`、`min_range_m/max_abs_m_s` | 先 `algorithm: B` 采集标定数据；D 的速度方差/门限必须由实测确定，当前 0.10 m/s 等是占位。运行时切换 B/D 做消融对照；D 失败看 `fallback_steps/engine/fallback_reason` |
| 舵机 MCU 固件 | TTL、PWM端点/中位、方向、限速、CRC/ACK状态码/限位 | 本仓库无固件源码；需按 `docs/gimbal_serial.md`/MATLAB `docs/03_serial_protocol.md` 在 MCU 中实现并记录版本 |

标定完成后应更新本文档同目录的后续实测记录（日期/人员/版本/数据文件路径），不要只把结果口头记住。修改 `config.yaml` 后重启 `bash start.sh` 才生效。

**2026-12-21 自动跟随/融合显示相关参数与检查**：`config.tracking.gimbal_follow.enabled:true, center_x_m:0.0, center_y_m:-0.12`（2026-12-24机械后移后；旧0为历史）, `rate_hz:20.0, hold_ms:300, max_track_age_s:0.5`；`center_x_m/y_m`是云台转轴相对全局原点的坐标，必须按实际机械轴心标定后更新，否则预测方位有固定偏差。`GET /api/gimbal/follow` 看 state/enabled/reason/last_bearing_deg/commands；`POST /api/gimbal/follow {"enabled":false}`安全暂停并STOP、`{"enabled":true}`恢复；`/api/gimbal/aim`/`stop`手动操作也会暂停自动跟随。融合位置显示需 `used_radars`同时含A/B；若两路投影点相距>350mm不会融合，先按§3查几何/同一目标可见性。已验证：真实MCU对STOP/连续PAN_SET全部ACK status0（约10–12ms、0超时/协议错误），自动跟随active、travel随预测方位变化、暂停后frames_sent冻结、恢复后继续。仍需按本表完成PWM端点/限位/回差/TTL实际计时、几何/速度/相机标定和欠压处理。

## 7. 验收检查表（每一项留记录）

- [ ] `git status` 分支正确；备份配置；`pip check`、`npm run check`、`python -m unittest discover -s tests -v` 通过。
- [ ] 两路雷达均 `connected`，各自帧率/字节持续增长、skipped 稳定、raw_frame 30B、无目标帧 target_count=0 正常；A/B 左右和正负方向正确。
- [ ] 至少 7–9 个静态参考点、每点 ≥60 s 原始数据保存；记录位置均值误差/标准差/漏检率；安装测量值已写 `geometry` 并复测 `/api/geometry`。
- [ ] 已知速度径向远离/接近/切向测试完成；记录每路速度符号、偏差、标准差、零速噪声及 D 参数来源（未标定不得启用未经确认的强速度权重）。
- [ ] H65 在 `/dev/v4l/by-id` 被识别，`/api/camera/status` connected 且 Resolution/FPS 正常；stream 可见、手动 capture 得到可解码 JPEG；机械光轴/像素-角度/FOV/时间差记录完成。
- [ ] 云台先 loopback→PTY/单元测试→空载真 MCU：`/api/gimbal/ports` 雷达排除、MCU selected 或显式 hint 正确；`state=connected`；ACK 成功率/延迟记录；STOP/TTL回中/重新使能符合；行程/PWM/中位/方向/回差/限速在安全范围确认。
- [ ] B 基线先跑通并记录；D 切换后 `effective_engine` 多数为 D，速度缺失/异常时 `B_fallback` 可见且位置结果合理；对比 B/D 位置、速度、0.18s预测误差/航迹连续性，选定的 `measurement_std_m`、`radial_speed.measurement_std_m_s` 等写入配置并记入标定记录。
- [ ] 未解决项明确（例如相机未标定、云台 TTL 未实测、D 权重未定）时，不要把自动联动/自动部署当成已验收；保持 B 或只用手动 `/api/gimbal/aim`。
- [ ] **供电（2026-12-21新增，优先）**：`vcgencmd get_throttled` 无欠压/节流位（观察值0x50000表示已发生欠压+节流），`dmesg`无新Undervoltage，连续运行/舵机动作/重启后SSH与8100稳定；舵机独立电源共地；未解决前不无人值守自动跟随。
- [ ] **前端融合位置（2026-12-21新增）**：浏览器刷新加载新dist；实时统一图显示紫色菱形 `data-fused`（`/ws/tracking`），悬停有X/Y/速度/预测/来源；`used_radars`含A/B时“融合 A+B”，单路/coasting时“融合位置”（虚线/半透明）；Replay不显示；同目标两路投影差≤350mm才融合，不强行平均不同目标。
- [ ] **自动跟随（2026-12-21新增）**：`GET /api/gimbal/follow`为active且 `/api/gimbal/status` frames_sent≈acks_ok、travel随预测方位变化；`POST /api/gimbal/follow {"enabled":false}`后最后命令stop且frames_sent冻结；`{"enabled":true}`恢复；手动aim/stop会暂停自动；无track/过期/云台离线不发送并清目标；云台转轴 `center_x_m/y_m` 已标定；供电稳定后做限位/急停/长时验证。

## 8. 2026-12-21 后续：单目标/多目标与槽位换位、AB抖动现场问题记录

> 当天现场反馈与全部硬件调试证据统一记录在 [HARDWARE_DEBUG_LOG.md](./HARDWARE_DEBUG_LOG.md)：P0树莓派欠压/重启，P1 CH340/ttyUSB编号重启变化，P2下位机STOP/PAN_SET ACK验证及Pi缺桥接根因，P3同雷达多槽重复/AB融合抖动，P4同目标A/B投影差约1.55m未闭环。此处只列部署/验收补充。

- **默认单目标**：`tracking.target_mode:single`；每次融合每雷达最多一个观测（旧版实机出现 `used_radars=['A','A']` 的同雷达重复平均，已被禁止）；初始化/重捕 `prefer_dual_radar:true` 优先A+B互证，再按 `init_focus_m=(0,3)m`；锁定后按位置门限连续跟踪，slot编号不是身份。验收：目标缓动从B的slot1→slot2应不换航迹；快速换位超出旧门时应在 `reacquire_after_missed_frames:3` (10Hz≈0.3s)内重捕，看 `latest.reinitialized=true,details.reacquired=true`、镜头及时跟随；纯遮挡无观测仍coast到10帧后lost。持续被实测的旧B1鬼影纯雷达无法判真，若现场仍有需先查几何/反射或用多目标模式观察，不能声称已解决。
- **多目标可选/实验**：`config.yaml tracking.target_mode:single|multi,max_tracks:3` 或 `POST /api/tracking/mode {"mode":"single"|"multi"}`（运行时切换不落盘、清空航迹重新初始化，可能短暂停止/重捕；重启回single）；只支持内置B/D。multi由`multi.py`管理多条独立航迹：逐雷达一对一贪心最近邻+马氏门限，未匹配观测优先跨雷达配对生成新轨，350mm内已有航迹的重复同雷达槽不另建轨；`latest.tracks`返回全部、每条稳定track_id，顶层latest为primary，旧primary只coasting而其他在测时立即交接。前端底栏“目标”下拉/紫色菱形按tracks画多点标#ID；实机运行时切multi得到`track_count=1`（当时现场仅一条航迹）、切回single正常。**限制：轻量GNN/贪心，非JPDA/MHT；交叉、遮挡、相距<350mm、持续鬼影可能串号/合并；无新轨M-of-N确认，默认不用于自动舵机。**
- **AB融合抖动**：禁止同雷达多槽平均+优先A+B+3帧重捕；`tracking.gimbal_follow` 新 `smoothing_alpha:0.35, deadband_deg:0.5, reset_jump_deg:30.0` 方位低通/死区/大跳重置；状态 `last_raw_bearing_deg` 对比 `last_bearing_deg`；丢失/过期/离线/暂停清滤波。单元测试通过；12:57–12:58连续8s/81个更新全部A+B `used_measurements=2`，raw方位差分RMS0.528°/max1.692°→平滑输出RMS0.464°/max1.187°，travel差分RMS0.495°；目标同期在移动（raw约17.8°→13.9°→21.6°）故非纯噪声，需在A/B几何一致（历史曾差约1.55m）后按静止/匀速分段做最终现场验收；不要为融合放宽门限。
- **前端验收更新**：刷新新dist后底栏“自动联动”开关已接线，点击改变真实`gimbal_follow.enabled`并POST `/api/gimbal/follow`；“目标 单目标/多目标”下拉调用`POST /api/tracking/mode`；多目标时紫色菱形多枚带#id。云台手动aim/stop仍会暂停自动跟随，需开关/API恢复。
- [ ] **单目标/槽位重捕验收**：一个人从B1槽位运动/换到B2槽（再走到A/B交界）记录原始帧与track；检查 `used_measurements≤2`、`used_radars`无重复、`slot`改名不变ID、快速换位3帧内`reacquired`、云台不再长时间停B1；若持续鬼影记录其slot/位置并先校几何或切multi观察。
- [ ] **多目标模式验收（可选实验）**：两个相距>350mm且朝不同方向移动的目标，在multi下`latest.tracks`各自稳定track_id、位置/速度；检查交叉/遮挡/近距时的限制并记录；验收后切回single；不要把multi作为默认自动舵机验收。
- [ ] **AB抖动现场验收**：同目标真实A+B且`used_radars=['A','B']`，记录 `last_raw_bearing_deg/last_bearing_deg/travel_deg/frames_sent` 一段静止与匀速移动，比较平滑前后方位变化/舵机小幅反向量；若仍抖按日志调 `measurement_std_m/process_accel_std_m_s2/smoothing_alpha` 并记录依据，不预设已清零。
- [ ] **供电与几何仍优先**：`vcgencmd get_throttled`历史0x50000、dmesg曾多次Undervoltage/多次重启；A/B同目标投影差约1.55m（某次双侧各1目标样本）未排查，先完成P0/P4再评价融合准确性与抖动。


## 9. 几何标定工具流程（2026-12-24 新增，分支 feat/geometry-calibration-and-hardening）

> 背景与问题记录见 [ISSUES_AND_FIXES_2026-12-24.md](./ISSUES_AND_FIXES_2026-12-24.md)。
> 本节只讲操作流程；供电欠压未解决、固定架未就位前不要正式标定。

### 9.1 标定前粗查（先排除粗大错误）
1. yaw 符号：A（左）+31.25° 朝内、B（右）-31.25°，与配置/代码旋转方向一致。
2. 局部坐标手性：人站雷达正前方偏左/偏右，局部 x 符号右正左负。
3. A/B 未接反：逐个遮挡/断开确认软件 A/B 与物理左右一致（固定 by-path）。
4. 原点定义统一：配置中心为封装中心，投影原点为前端面（front_center）。

### 9.2 真值点采集
1. 以固定架原点十字线为全局原点、+Y 向前，地面贴网格标记，卷尺/激光
   实测每点坐标（不要步测）。建议 12–16 点：y=1/2/3/4 m ×
   x=-1.5/-0.5/0.5/1.5 m 的可行子集，覆盖重叠区与各自扇区，点位不共线。
2. 云台静止并避开雷达扇区；开启录制（POST /api/recording/start），
   每点人站定小幅晃动 ≥30 s，记录每点起止墙钟时间（纳秒）。
3. 停止录制，取 data/sessions/<id>/frames.jsonl；真值表写成 CSV：
   `point_id,x_m,y_m,start_ns,end_ns`。

### 9.3 离线拟合与写回
```bash
python tools/calibrate_geometry.py data/sessions/<id>/frames.jsonl points.csv \
    --version 2026-12-25-v1 --date 2026-12-25 --output calibration.yaml
```
工具对每点每雷达取鲁棒中位数，拟合每台 5 参数（tx/ty/yaw/range_scale/
range_bias，角度零偏并入 yaw），每 4 点留一做留出验证，输出残差报告与
可粘贴到 config.yaml `geometry:` 下的 calibration 段。验收参考：拟合
残差 RMS <8 cm，留出点 A/B 投影差中位数 <15 cm（3 m 内）；不达标先查
粗查四项与点位坐标，不要放大融合半径掩盖。

把输出段替换 config.yaml 中旧 calibration 段（enabled: true），重启后端，
核对 GET /api/geometry 的 calibration 版本与 radars 位姿，再做重叠区
S 形行走验收：A/B 投影差、used_radars 是否稳定 A+B、航迹不分裂不跳变。

### 9.4 失效条件
雷达/固定架任何机械变动（拆装、挪动、角度调整）后标定作废：先把
calibration.enabled 改回 false 恢复名义几何，重新采集拟合并 bump
version/date，残差与留出指标一并更新。

### 9.5 可选 token 与开机自启
- token：设置环境变量 RADARSENSE_TOKEN 后 /api/*（/api/health 除外）与
  /ws/* 需 Bearer 头或 ?token=；前端暂不支持 token，启用后网页 UI
  无法加载数据，启用前确认使用方式。未设置时行为与旧版一致。
- 自启：deploy/radarsense.service 为 systemd 模板，按文件内注释调整
  User/WorkingDirectory/venv 后 cp 到 /etc/systemd/system/ 并
  systemctl enable --now radarsense；模板不自动安装。

### 9.6 引导与自动标定向导界面（2026-12-24 新增）

前端顶部导航「标定向导」（/calibration）把 9.1–9.3 串成五步向导，
与离线工具共用同一套拟合逻辑（后端加载 tools/calibrate_geometry.py）：

1. 前置检查：供电无欠压（vcgencmd get_throttled 为 0x0，手动勾选确认）、
   A=左/B=右、direction（现场实测 -1）、云台静止且自动跟随关闭
   （可一键关闭）、机械位置固定；全部勾选才能继续。
2. 真值点规划：默认 14 点推荐点阵（y=1/2/3/4 m），俯视图显示点位与
   雷达位置，可增删改坐标；贴点后用卷尺实测修正。
3. 逐点采集：向导内开始/停止录制；逐点高亮，站定点「开始该点」，
   默认 30 s 到时自动完成（可调、可提前完成、可跳过/重采）。点位起止
   时间戳由后端时钟记录，与 frames.jsonl 同一时钟。
4. 计算拟合：服务端拟合五参数并做留出验证。**晚间优化后结果页严格验收**同时要求：绝对留出误差中位数<10cm、P90<20cm；A/B 投影差中位数<15cm、P90<25cm；至少2个同时有A/B的留出对。注意后端 `/api/calibration/run` 返回的 `acceptance` 字段仍是旧 A/B-only 规则，前端用新增的绝对误差指标另行审查；合并前应把后端规则同步。
5. 结果与应用：展示绝对/A-B误差指标、总残差、逐雷达参数与残差max/σr/σθ/条件数/警告；「写入配置」把结果写入 config.yaml 的 geometry.calibration 段并 enabled: true，写入前自动备份带时间戳 config.yaml 副本，其他配置与注释不变；未通过严格验收时按钮标红并二次确认。写入后必须重启服务生效，再按 9.3 做 S 形行走验收。

向导状态（含计算结果/是否录制）存浏览器 localStorage，点位窗口同时存录制会话目录的 `calibration_points.json`；刷新后按 `start_ns+durationS` 与后端时钟恢复采集中倒计时，超时按原截止时间收尾。相关接口：`GET /api/calibration/now`、`POST/GET /api/calibration/points`、`POST /api/calibration/run`、`POST /api/calibration/apply`，均在 `/api/` 下，受可选 `RADARSENSE_TOKEN` 鉴权覆盖。离线工具流程（9.2/9.3）继续可用。

### 9.7 标定算法审查与向导界面优化（2026-12-24 晚）

完整审查记录见 [ISSUES_AND_FIXES_2026-12-24.md](./ISSUES_AND_FIXES_2026-12-24.md) 晚间补充；摘要：

- **算法合理但原验收不充分**：每雷达5参数(tx,ty,yaw,range_scale,range_bias)的绝对标定思路成立；但原验收仅 A/B 互差，两台雷达一起偏到同一错误全局位置仍可能通过。工具现增加绝对留出误差 P90/中位数及至少2组 A/B 留出对；前端结果页按绝对中位<10cm/P90<20cm + A/B中位<15cm/P90<25cm + ≥2对严格判定。**后端 acceptance 仍旧规则（未改）**，需合并前同步。
- **已改的数值稳健性**：`robust_median` 先找0.35m邻域最密簇再取簇内中位（避免操作者+鬼影两簇之间取平均）；`min_samples`要求主簇 inlier 数而非全部原始点；LM每步裁剪到与geometry一致的物理边界；新增列归一化Jacobian条件数与 yaw/位置/scale/bias/残差合理性警告并在结果页显示。重叠真值时间窗由工具 `load_points` 拒绝；Web保存点接口本身尚未提前拒绝，但计算会失败。
- **未改的高风险项**：`/api/calibration/apply` 仍接收客户端完整 report 并信任其中 `acceptance.accepted`/指标（虽限制参数范围），可信网络内可伪造。建议后续服务端保存 `/run` 报告、用不可猜 report_id 应用并服务端重算验收；当前向导不是安全边界，需可信局域网/token。另 `range_scale/range_bias` 为经验线性模型，需多点多距离验证；条件数差/警告时应补点而非写入。
- **界面优化**：重做步骤条/卡片/当前几何/检查清单/网格地图/会话栏/指标卡/结果警告/响应式表格；未满足条件步骤禁用；开始录制锁定点位计划；至少8完成点才可计算；报告与录制状态持久化；刷新恢复倒计时；取消当前点/提前完成；重置会先停服务端录制；结果展示绝对/A-B误差、限值、条件数/警告、备份重启，未过严格验收需二次确认。
- 测试：全量 `python -m unittest discover -s tests -v` → **102 tests OK**；`npm run check`/`npm run build`通过；新前端资源 `index-BCjDeA8Z.js`/`index-DTni2K_b.css`/`Calibration-B3jWbsBk.js`。工作区原 `gimbal.direction: -1` 未改动/未纳入代码提交。实机标定流程/刷新恢复/真实数据拟合仍需现场验证，不能以单测替代。

## 10. 云台近距离干扰抑制：机械配套、四层防御与验收（2026-12-24，分支 `fix/gimbal-near-interference-tracking`）

### 10.1 机械背景与软件配套

- 原机械：H65相机装在水平云台，云台轴心全局(0,0)，距每台LD2450约213mm，相对雷达朝向约60.4°，正压±60°扇区边缘/近场强反射。云台/相机转动会把金属/电机/支架及多径变成近距离运动目标；旧位置关联可能把远处真人航迹吸到近处云台观测（track stealing），云台又跟着假目标转，形成正反馈。
- **机械优化（已给定实测）**：云台/相机轴后移至全局`(0,-0.12)m`，相机抬高约`120mm`，底框`700×500mm`。本仓库不负责机械模型，仅将轴心用于：`tracking.gimbal_follow.center_x_m=0.0, center_y_m=-0.12`（方位指向）与`tracking.gimbal_exclusion.center_x_m=0.0, center_y_m=-0.12`（排除圆圆心）。**两个配置项必须同步；重新量轴心或改机械后同时改并重测**。相机抬高/底框尺寸本身没有进入雷达几何名义值（中心距425mm、yaw±31.25°、±60°扇区）或350mm融合门限；本次也未修改这些名义值/门限。
- 软件四层防御：①近场/全局低Y/排除圆/扇区边缘预过滤；②云台ACK/指令角速度运动联动、运动期放大排除圆、禁止起始、结束后200ms冷却；③硬位置新息+马氏9.21+径向速度一致性+最大5帧滑行；④单雷达5帧（A+B同帧<350mm互证3帧）连续确认且帧间<0.35m。算法落点/配置完整表/单目标选观测注意见 [docs/tracking.md](./docs/tracking.md) §10；调试日志见 [docs/HARDWARE_DEBUG_LOG.md](./docs/HARDWARE_DEBUG_LOG.md) §6。

### 10.2 现场标定/检查补充项

- [ ] **机械尺寸复测**：记录云台轴全局坐标（应为(0,-0.12)m附近）、相机相对雷达高度约+120mm、底框700×500；量测初值误差写入报告/配置；`gimbal_follow.center_y_m`与`gimbal_exclusion.center_y_m`一致。若只改一项，表现为自动跟随方位有固定偏差或排除圆错位。
- [ ] **四层阈值初始值**：`near_gate_m=.45,global_near_radius_m=.50,global_min_y_m=.30,edge_angle_deg=55,gimbal_exclusion radius .20/.28,gimbal_motion omega2°/s/300ms/200ms,association max_innovation.35/vmax3/chi9.21/speeddiff1.5/max_coast5,initiation 5/3/.35m/max_tentative6`均为初始工程值，需要按现场多径/噪声/真目标调参并记录依据；不能为“看起来有效”放宽350mm融合门限。
- [ ] **云台反馈**：`GET /api/gimbal/status`的`motion.omega_deg_s`（由成功PAN_SET ACK的applied_travel差分）、`last_motion_command_age_ms`（实际改变行程的PAN_SET下发时间）持续可用；自动跟随/手动aim时运动期应触发`tracking.defense.last.gimbal_motion.moving=true`，`filter.exclusion_radius_m=0.28`，停止后200ms冷却内`init_allowed=false`，之后恢复。检查 `tracking.defense.totals` `dropped_near_gate/dropped_global_near/dropped_global_min_y/dropped_gimbal_exclusion/low_confidence_edge/init_blocked_observations`。无云台反馈时gate不阻塞（测试/回退），真实部署main已把`GimbalService`传入`TrackingService`。

### 10.3 必须现场完成的验收标准与记录

> 操作前先确认供电/串口/固定支架正常；不要只看单元测试。三项均需记录日期、分支、配置、视频或原始数据。

| 验收项 | 操作 | 通过标准 | 记录方法 |
|---|---|---|---|
| 无人，云台连续往返2分钟 | 现场清空人员/移走会活动的反光物；手动或脚本让云台左右连续往返（覆盖转动+停止段）≥120s | 已确认航迹数=0（`latest.initialized=false`且`details.track_count=0`；tentative假候选也不应确认） | 每≥100ms采样`/api/tracking/status`或`/api/status.tracking`，记 `latest.status/initialized/x_m/y_m/track_count/tentative_count`、`defense.totals/last`、`gimbal.motion`、`gimbal_follow.state`；统计任何假track出现次数/时刻/坐标。 |
| 人在3m处、云台自动跟随 | 一人站/缓动于3m标记，开启自动跟随；观察云台转动段 | 航迹不跳到`hypot(x,y)<0.5m`（无吸航迹）；保持目标接近3m | 记录`tracking.latest.x/y/used_radars/reinitialized`、`gimbal.travel_deg/target_bearing`、`gimbal_follow.state`、`defense`；统计低于0.5m次数/最小距离并保存相机画面/录屏。 |
| 人从5m走到1m | 一人沿直线从约5m走到约1m（如1m/s），云台跟随 | 过程 `status=tracking` 连续，无lost/不合理新track_id；位置沿人移动，不向0.5m内云台点跳；到1m仍initialized且 `hypot>0.8m`，近距离门不误杀 | 每100ms记`track_id/status/missed_frames/reinitialized/x/y/used_radars`与现场视频时间轴；失败记录首个丢轨/重捕/跳变步骤和当时`gimbal.motion/defense`；原始frames用“开始记录”导出。 |
| A/B投影差 | 同一真目标在交叠区静止/缓动 | 记录`/api/radar/latest`的A/B全局点差，统计中位/95分位及超350mm次数；>350mm先标定安装，不许调大融合门限 | 记录A/B各自global_x/y、`used_radars/used_measurements`与时间戳；只满足≤350mm才声称A+B融合。 |

### 10.4 已知局限

- 多径鬼影可能出现在远处（>0.5m/排除圆外），第1层不必然滤掉；第3/4层降发送/确认但不能保证识别所有远处鬼影，需现场查反射/遮挡，不能宣称已根除。
- 扇区边缘 `|angle|>55°` 降权会延迟侧方真目标起始；确认5/3帧、运动期起始禁止及200ms恢复延迟会增加新目标可见延迟（10Hz约0.4–0.5s单雷达/0.2–0.3s双雷达）并可能在快速进出时重置tentative；不可在没有安全权衡时取消。
- 初始阈值未经现场统计标定；机械后移/相机抬高是已知优化，若再改需同步两处中心并重测验收。之前P0欠压/重启、USB断线、A/B投影标定等硬件问题可能仍影响验收，见调试日志；软件防御不修复供电/机械接触问题。

### 10.5 变更记录

- **2026-12-24，分支 `fix/gimbal-near-interference-tracking`**：实现云台近距离干扰四层防御并同步机械轴心`(0,-0.12)`到跟随/排除圆；新增完整配置注释、`Observation`局部字段、ACK运动反馈、`tracking.defense`诊断和`tests/test_near_defense.py`18项；总86项测试通过。改动仅在修复分支，未合并。实机三项验收见§10.3，待现场执行；启动烟测仅证明进程/接口/预过滤在真实硬件接线状态可运行，不代表吸航迹问题已在现场验证解决。
