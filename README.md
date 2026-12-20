# RadarSense — 双路 24 GHz 毫米波雷达监测与云台跟踪平台

RadarSense 是运行在树莓派 5 上的双 LD2450 目标监测系统：后端读取两路雷达和 H65 USB 摄像头，统一到同一全局二维坐标系，支持实时查看、实验记录、MJPEG 预览、抓拍、历史回放与 CSV 导出；开发分支还实现了 MATLAB v4.2 兼容的云台协议/控制、Linux 云台串口自动识别，以及可插拔的 B/D 目标跟踪算法。

> **当前进度（2026-12-20）**
> - 运行状态：软件服务可在 `http://192.168.137.191:8100` 启动（监听 `0.0.0.0:8100`）。**树莓派当前没有连接两块 LD2450、H65 相机或云台 MCU**，`/api/status` 会如实显示雷达/相机/云台离线。
> - 安装基准：已切换为 MATLAB v4.2 推荐名义基准（44×15 mm 封装、前端面原点、中心 ±212.5 mm、yaw +31.25°/−31.25°），**实物尚未安装验证**。
> - 云台：已实现 MATLAB 兼容协议、270°/限速/TTL/ACK 与 `/api/gimbal/*`；Linux 下自动发现 USB 串口并排除两路雷达端口；物理掉线会降级为 `disconnected`，前端 2 s 轮询内显示离线。
> - 跟踪：已实现 B（纯位置 CV-Kalman）和 D（径向速度辅助 CV-EKF）；默认 B，可运行时切 D；D 的速度通道缺失/被拒/数值异常时按步回退 B。当前为单目标跟踪，**尚未自动驱动云台**。
> - 文档入口：[用户使用手册](./USER_GUIDE.md) · [开发与二次开发文档](./DEVELOPMENT.md) · [实物部署与标定要求](./docs/DEPLOYMENT_AND_CALIBRATION.md) · [云台串口与自动识别](./docs/gimbal_serial.md) · [可插拔跟踪](./docs/tracking.md) · [跟踪方案对比评估](./RADARSENSE_TRACKING_SCHEME_ANALYSIS.md) · [阶段一接管评估（历史快照）](./RADARSENSE_PROJECT_ASSESSMENT.md)

## 功能与架构

```text
LD2450 A/B ──USB-TTL──> backend.radar（串口线程/流式解析/局部数据）
                              │ 全局坐标 project（backend.geometry）
                              ▼
H65 USB 相机 ──V4L2──> backend.camera ──> Store（latest/记录/抓拍）──> FastAPI HTTP/WS ──> React 前端
                              │
                              ├─> TrackingService（10 Hz 聚合最新帧）──> 可插拔算法 B / D ──> /api/tracking/*
                              │
云台 MCU/舵机 <──115200 8N1── backend.gimbal_service（自动识别/ACK/TTL/限速）<── /api/gimbal/aim
```

| 能力 | 当前状态 |
|---|---|
| 双雷达实时监测 | 原 P5-A 能力保留：单雷达局部图、双雷达统一扇区、短时槽位轨迹、目标表、视频预览 |
| 记录/回放/分析 | 原能力保留：实验记录 JSONL、历史回放、曲线/轨迹/照片复核、CSV 导出 |
| 几何投影 | MATLAB v4.2 推荐名义基准 + `origin_mode: front_center` 前端面探测原点，兼容旧 `center` 模式 |
| 云台控制 | MATLAB v4.2 兼容 `PAN_SET/STOP/ACK`（CRC-16/CCITT-FALSE）、270° 映射、180°/s 限速、ACK 超时重试/STOP、Loopback 虚拟 MCU、物理掉线检测 |
| 串口自动识别 | Linux udev/sysfs 枚举 `/dev/ttyUSB*`、`/dev/ttyACM*`；硬排除两路雷达端口；单一候选/唯一 hint 自动选用，多个歧义不猜测；支持 `gimbal.port` 显式指定 |
| 目标跟踪 | 单主目标 B/D：`backend/tracking/` 纯算法 + 注册表 + `TrackingService` 适配；`GET /api/tracking/status`、运行时切换/重置 |
| 硬件诊断 | 雷达/相机/云台状态；`GET /api/gimbal/ports` 候选详情；`last_disconnect_reason`、`last_ack`、`ack_timeouts` 等 |
| 未完成/边界 | 实物标定、舵机 MCU 固件、真实云台/相机/雷达硬件在环、多目标关联、跟踪自动接云台、自动报警均未交付 |

## 技术栈与目录

- 树莓派 5，Debian 12 ARM64。实际虚拟环境 `~/.venvs/radarsense` 使用 **Python 3.13.5**（历史目标为 3.11）；`requirements.txt` 固定 FastAPI、Uvicorn、websockets、pyserial、NumPy、OpenCV headless、PyYAML，`pip check` 通过。
- 前端：React 19、TypeScript、Vite 7、ECharts、SVG；实际 Node v20.19.2/ npm 9.2.0 可 `npm run check`/`npm run build`（Vite 需要 `^20.19.0` 或 `>=22.12.0`）。`frontend/dist/` 为构建产物，由后端托管。
- 后端入口 `backend/main.py`（`create_app`、lifespan、路由、静态前端）；`radar.py`、`camera.py`、`geometry.py`、`storage.py` 为原采集/投影/存储；`gimbal.py` + `gimbal_service.py` + `serial_detect.py` 为云台；`tracking/` 为可替换跟踪；`tests/` 为无硬件单元/集成测试；详细说明与配置见 [DEVELOPMENT.md](./DEVELOPMENT.md)。
- 工程根目录放 `config.yaml`、`requirements.txt`、`start.sh`、`install.sh`；运行数据按需写入 `config.storage.directory`（默认 `data/`）。

## 快速安装与启动

```bash
cd /home/wook/RadarSense
# 首次安装/核对 Python 依赖（已存在 venv 时无需重复）
bash install.sh                    # 创建或复用 ~/.venvs/radarsense 并 pip check

# 前端（仅修改前端源码或缺少 dist 时需要）
(cd frontend && npm ci && npm run check && npm run build)

# 启动唯一后端（前台；Ctrl+C 正常退出）
bash start.sh
```

- 浏览器/接口地址用树莓派当前有线地址，例如 `http://192.168.137.191:8100/`；`/analytics` 为实验分析，`/api/status` 查看状态，`/docs` 为 OpenAPI。
- `config.yaml` 的 `server.host: 0.0.0.0` 允许从有线局域网访问，同时本机 Vite 默认代理 `127.0.0.1:8100` 可用。**接口无登录认证**，只应在可信网络使用；如无线网络不可信应设防火墙或把 `server.host` 改为指定有线 IP。另一份完整配置可用 `RADARSENSE_CONFIG=/abs/path.yaml` 指定。
- 启停前确认没有同项目第二个进程（lifespan 对工程根目录加排他锁）；系统温度/相机失败重试等运行现象见用户手册。

## 当前配置要点（完整值见 `config.yaml`）

```yaml
server: {host: 0.0.0.0, port: 8100}
geometry:
  enabled: true
  origin_mode: front_center
  reference: matlab-v4.2-recommended
  radar_a_length_m: 0.044        # 封装长边沿前向；宽 0.015 m
  radar_b_length_m: 0.044
  gap_m: 0.389350298581          # MATLAB 推荐矩形间隙记录值
  center_distance_m: 0.425       # 中心距 425 mm（名义值，待实物量测）
  yaw_a_deg: 31.25
  yaw_b_deg: -31.25
  offset_a_y_m: 0.00625
  offset_b_y_m: 0.00625
gimbal:
  enabled: true
  port: auto                     # 或显式 /dev/serial/by-id/...；port_hints 可辅助唯一识别
  baudrate: 115200
  loopback: false
  control_hz: 10
  ttl_ms: 350
  max_rate_deg_s: 180
  # release_dtr/rts: true, boot_delay_s: 1.5（MATLAB v4.2 安全打开）
tracking:
  enabled: true
  algorithm: B                   # B=位置 CV-Kalman 基线（默认）；D=径向速度辅助 CV-EKF
  rate_hz: 10
  measurement_std_m: 0.055       # MATLAB 默认 55 mm，待实物标定
  fusion_radius_m: 0.35
  lookahead_s: 0.18
  radial_speed:
    enabled: true                # 仅 D 使用；false 时 D 每一步退化为 B
    measurement_std_m_s: 0.10    # 保守占位值，需径向速度实测标定
```

- 当前 `config.yaml` 的 `radars[*].port`、`camera.device` 还是示例/上一环境路径；接入实物后必须按 [用户使用手册](./USER_GUIDE.md) 与 [实物部署与标定要求](./docs/DEPLOYMENT_AND_CALIBRATION.md) 替换。
- 运行时切换跟踪算法：`POST /api/tracking/algorithm {"algorithm":"D"}` 或 `{"algorithm":"B"}`（不写回配置文件，重启恢复默认）；`POST /api/tracking/reset` 清空航迹；`GET /api/tracking/status` 查看 `effective_engine`、`fallback_steps` 等。D 的自动回退和配置详见 [docs/tracking.md](./docs/tracking.md)。
- 云台手动方位控制：`POST /api/gimbal/aim {"bearing_deg":30,"hold_ms":1500}`（0°=全局 +Y，右正）、`POST /api/gimbal/stop`；离线时返回 503/状态说明，详见 [docs/gimbal_serial.md](./docs/gimbal_serial.md)。

## 测试与验收

```bash
cd /home/wook/RadarSense
~/.venvs/radarsense/bin/python -m unittest discover -s tests -v   # 无硬件：协议/几何/串口识别/跟踪/掉线回归
(cd frontend && npm run check)
```

当前无硬件测试 **35 项通过**：MATLAB 几何与云台字节向量、舵机映射/限速、ACK 流解析、串口自动识别排序/排除、PTY 虚拟 MCU、云台物理路径消失掉线、B 的 MATLAB 数值回归、D 辅助/回退、运行时切换、算法注册替换等。真实雷达/相机/舵机/云台 MCU 尚未验收；具体操作、标定项和验收表见 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)。

## 范围与后续工作

当前保留 P5-A 的双雷达实时监测、实验记录、回放与分析能力，并新增阶段二的 MATLAB 基准几何、云台兼容层与自动识别，以及阶段三的 B/D 可插拔跟踪。后续顺序建议：接实物并完成几何/相机/云台/速度标定 → 验证云台 TTL/限速/ACK 与真实 MCU 固件 → 用实测数据比较 B/D 并调 `measurement_std_m`、`radial_speed.measurement_std_m_s` → 单目标稳定后扩展多目标关联 → 独立桥接层把 `TrackResult.predicted_*` 转为 `GimbalService.set_target_bearing`（自动控制默认不启用，须先通过安全验收）。跨雷达关联、人数去重、自动报警、完整云台视觉闭环等仍未实现。
