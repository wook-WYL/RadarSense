# RadarSense 用户使用手册

> 更新：2026-12-20，适用开发分支 `feature/raspberry-pi-integration`。本手册面向树莓派和浏览器使用者；硬件安装/标定的详细数值方法见 [实物部署与标定操作](./docs/DEPLOYMENT_AND_CALIBRATION.md)。当前实物尚未接入：页面/Api 显示离线是真实状态，不是软件故障。

## 1. 系统能做什么

- 两块 LD2450 各自通过 USB-TTL 串口接入，后端解析官方 30 字节帧并在统一全局坐标系给出目标位置/径向速度；H65 USB 摄像头提供 MJPEG 预览、手动抓拍。
- 浏览器 `/` 实时监测（雷达图、目标表、相机画面、记录/抓拍）；`/analytics` 回看实验曲线、二维轨迹、照片和 CSV；Replay 回放历史。
- 阶段二新增：MATLAB v4.2 兼容云台协议/控制（270° 水平舵机、限速、TTL、ACK、STOP）、Linux 云台串口自动识别、MATLAB 推荐名义安装几何。
- 阶段三新增：单主目标 B（纯位置 CV-Kalman）与 D（径向速度辅助 CV-EKF）跟踪、运行时开关、D 自动回退 B；目前跟踪结果只通过接口读取，**不自动驱动云台**。

## 2. 网络与访问

- 当前树莓派有线口 `eth0` 地址是 `192.168.137.191/24`（DHCP，可能变化）；`wlan0` 是另一个地址。后端 `config.yaml` 的 `server.host: 0.0.0.0` 监听所有本机接口、端口 `8100`，所以有线/本机均可访问；如只想暴露有线口可改成实际有线 IP 并重启。
- 浏览器打开 `http://192.168.137.191:8100/`（换成当时 `ip -br addr` 得到的地址）。Windows 可用 `ssh 用户名@地址` 登录；当前 SSH 用户 `wook`，家目录 `/home/wook/RadarSense`。
- 接口**没有登录鉴权**，能访问 8100 的设备可以抓拍、启停记录、发送云台指令；仅在可信网络使用，不要在公共无线网络开放端口。详见部署文档的网络安全说明。

## 3. 服务启停与基本检查

```bash
cd /home/wook/RadarSense
git branch --show-current                  # 应为 feature/raspberry-pi-integration
~/.venvs/radarsense/bin/python --version   # 当前实际 3.13.5；历史目标 3.11 也可用（需依赖兼容）
~/.venvs/radarsense/bin/python -m pip check

# 若项目服务尚未运行，前台启动（Ctrl+C 正常退出；同项目根目录有锁，不能重复启动）
bash start.sh

# 另开终端/PC：
curl -fsS http://127.0.0.1:8100/api/health
curl -fsS http://127.0.0.1:8100/api/status
curl -fsS http://127.0.0.1:8100/api/geometry
curl -fsS http://127.0.0.1:8100/api/gimbal/status
curl -fsS http://127.0.0.1:8100/api/tracking/status
```

- `/api/health` 只表示 HTTP 服务存活；`/api/status` 判断雷达/相机/云台/记录实际状态。`/api/status` 顶层现包含 `tracking`，`gimbal` 为实时状态。
- 无硬件时预期：`radars.A/B.state=disconnected`、`camera.state=disconnected`、`gimbal.state=disconnected`（或 `disabled` 如配置关闭）、`tracking.state=running` 但 `latest.status=lost`/观测数为 0。日志中的相机 OpenCV 重试警告不代表服务退出。
- 前台停止用 `Ctrl+C`；若由后台启动，先 `curl -fsS http://127.0.0.1:8100/api/health` 查 PID，再用 `kill -INT <pid>`（不要杀错其他进程）。修改配置后需要重启后端才生效。
- 前端源码/静态资源变更：`cd frontend && npm run check && npm run build`；构建产物 `frontend/dist/` 被 `.gitignore` 忽略，仅改源码不会自动刷新已打开页面，需重新构建并刷新浏览器。正式运行不需要 Vite。

## 4. 首次接入实物：先识别设备，再拷贝路径

> 详细机械/电气/标定流程见 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)。以下为快速操作要点，**断电接线、舵机先空载限流**。

```bash
ip -br addr
ls -l /dev/serial/by-path/ /dev/serial/by-id/ /dev/v4l/by-id/
id                                   # 雷达/相机用户需在 dialout/video 组
curl -fsS http://127.0.0.1:8100/api/gimbal/ports
```

1. **雷达 A/B**：逐个插拔两个 USB-TTL，找出各自稳定的 `/dev/serial/by-path/...` 或 by-id；A=左、B=右，写入 `config.yaml` 的 `radars[0].port`/`radars[1].port`，保持 `baudrate: 256000`。不要填错左右，不要使用会变化的 `/dev/ttyUSB0` 猜。
2. **摄像头 H65**：把 `/dev/v4l/by-id/usb-...` 实际链接写入 `camera.device`；保持/核对 `width:1280,height:720,fps:25,format:MJPG`。`/api/camera/status` 应 `connected`、frames 增长、resolution/fps 为驱动实际协商值；浏览器能看到视频、`POST /api/camera/capture` 能抓拍并用 `/api/captures/<id>` 读回。
3. **云台 MCU**：保持 `gimbal.enabled: true`、`port: auto`。`GET /api/gimbal/ports` 会列出 USB 串口候选，并排除两路已配置雷达端口；若只剩一个物理 USB 串口自动选中；如果多个候选返回 `ambiguous`，用 `gimbal.port_hints: ["STM32"]`（按真实厂商/型号/序列号字符串）或 `gimbal.port: /dev/serial/by-id/...` 明确指定。检测只读元数据，不会向雷达发测试帧。`GET /api/gimbal/status` 的 `state=connected`、`port` 正确后，才尝试 `/api/gimbal/aim`。
4. **首次真实舵机**：先不装摆臂、限流供电；确认 MCU 实现协议（115200 8N1、CRC16、PAN_SET/STOP/ACK、TTL 看门狗）。先测试 `POST /api/gimbal/stop`、小角度 `aim`、限速/中位/机械限位，再扩大范围。仓库不含 MCU 固件。

## 5. 安装几何基准（当前名义值，未实物验证）

当前 `config.yaml` 采用 MATLAB v4.2 `recommended_layout` 的名义基准：坐标全局 X 向右、Y 向前，0°=+Y，右偏为正；封装 44×15 mm（长边沿前向），**探测原点为封装前端面中心**（由中心沿 yaw 前向偏移 22 mm）。中心（封装几何中心）A=(-212.5, 6.25) mm、B=(+212.5, 6.25) mm；yaw A=+31.25°、B=−31.25°（相向偏转）；中心距 425 mm，MATLAB 推荐矩形间隙记录值 389.350298581 mm；偏移 X 均 0，Y 均 +6.25 mm。

- 该基准**只是软件名义配置**；实物必须量中心距、yaw、原点偏差后更新 `geometry.center_distance_m/yaw_*_deg/offset_*`，不能用配置值替代卷尺测量。
- 与旧文档的 50 mm 板/0.40 m gap/±31°外展不同：现在已改为 44×15 mm、0.425 m 中心距、+31.25°/−31.25° 内聚。`gap_m` 在有 `center_distance_m` 时只作记录，不再用旧横向公式推算中心距。
- `/api/geometry` 的 `radars.A.x_m/y_m` 是实际投影用**前端面原点**，`center_x_m/center_y_m` 是封装中心，二者相差约22 mm；`reference: matlab-v4.2-recommended`、`origin_mode: front_center`。旧 `origin_mode: center` 仍兼容历史/其他配置，但当前正式配置不用旧值。
- 软件前端扇区图按前端面原点和 yaw 绘制；如果现场测量后发现 yaw/中心/原点偏差，请按标定文档修正后重启；历史实验保留旧几何快照，不会用新参数重算。

## 6. 页面与数据使用

- `/` 实时监测：A/B 单雷达/统一视图、目标表（局部/全局坐标、距离、角度、径向速度）、H65 预览、开始/停止记录、手动抓拍。底栏显示 A/B 频率、相机及云台状态：`在线`仅当对应后端状态 `connected`；`离线/未启用/异常`分别排查硬件连接、配置开关、错误详情。
- `/analytics`：按实验看距离/速度/角度曲线、二维轨迹、照片复核与 CSV 导出；Replay 可拖动/单步/倍速/循环；回放不会向云台或设备发写指令（按原设计）。页面最多载入前 30,000 帧，完整数据用 CSV/原始文件；没有连续录像，只有抓拍。
- `/api/recording/start`、`/stop` 控制记录；当前只有一组记录，重复启停按 409 失败。`data/sessions/<id>/` 保存 `metadata.json`、`frames.jsonl`、`events.jsonl`；抓拍在 `data/captures/`。原始数据是标定的依据，标定/调参前先备份，勿覆盖。
- `/docs` 可查看 OpenAPI（新接口也在其中）；项目没有登录/权限管理，实验数据/照片/云台控制对同网段可见，注意可信网络和隐私。

## 7. 云台状态与手动控制

- 云台已启用（`gimbal.enabled: true`），但只有检测到真实 USB 串口并成功打开才 `connected`。无硬件时自动检测为 `none`，状态 `disconnected`；这是正常离线。`GET /api/gimbal/status` 看 `port/error/detection/last_ack/serial_open_trace/last_disconnect_reason`。
- **掉线显示修复**：物理拔掉/路径消失（如 `/dev/serial/by-id/...` 被移除、tty 被重新枚举成不同设备）后，后端仍在运行的云台线程会在下一次健康检查（约一个控制周期）发现路径/fd/设备身份不一致，状态立即降为 `disconnected` 并关闭旧 fd；前端每 2 s 轮询 `/api/status`，因此会从“在线”变为“离线”。重新插上后按 `detect_interval_s` 重试并自动选择（或显式端口重新打开）。若状态 `error` 表示 ACK 超时/协议错误/打开失败等，详情见 `error`。`last_disconnect_reason` 保留最近掉线原因（如 `serial path is gone` / `device disappeared` / `changed or re-enumerated`）。
- 手动控制（只在可信网络使用）：
  ```bash
  BASE=http://192.168.137.191:8100
  curl -fsS "$BASE/api/gimbal/status"
  curl -fsS -X POST "$BASE/api/gimbal/aim" -H 'Content-Type: application/json' \
    -d '{"bearing_deg": 30, "hold_ms": 1500}'
  curl -fsS -X POST "$BASE/api/gimbal/stop"
  ```
  `bearing_deg` 为全局 +Y 基准的方位，右正左负，内部限幅 ±135°；`hold_ms` 省略默认 `target_timeout_ms=1000`（50..600000）。`aim` 只登记租约，后台按 `control_hz=10` 限速发 PAN_SET；租约过期不再发命令，真实 MCU 必须靠 TTL=350 ms 回中/失效保护（Loopback 虚拟 MCU 不模拟真实 TTL/PWM）。`stop` 清目标并请求 STOP，最多等待约2 s 返回最新状态。无硬件/无可用端口时 `aim` 返回 503，禁用时 409，参数问题 422。
- 舵机角度方向/行程/限位未标定时不要用大角度；先看部署标定文档的 PWM 端点、中位、方向、回差、限速、TTL 验收项。当前跟踪器不自动发云台指令。

## 8. 目标跟踪使用（B / D）

- 默认 `tracking.enabled: true`、`tracking.algorithm: B`（未标定时稳妥基线）。只有 `geometry.enabled` 且两路有全局坐标目标、雷达 `connected` 且帧年龄≤0.5 s 时才会产生观测；无雷达时显示 `state=running` 但 `latest.status=lost`、observations=0。
- 查看状态：`curl -fsS http://127.0.0.1:8100/api/tracking/status`（简表见下）；`latest` 为最近一次 `TrackResult`。
  ```bash
  curl -fsS http://127.0.0.1:8100/api/tracking/status | python3 -m json.tool | less
  # 运行时切换（不写回配置，重启回到配置值；切换会重置航迹）
  curl -fsS -X POST http://127.0.0.1:8100/api/tracking/algorithm \
    -H 'Content-Type: application/json' -d '{"algorithm":"D"}'
  curl -fsS -X POST http://127.0.0.1:8100/api/tracking/algorithm \
    -H 'Content-Type: application/json' -d '{"algorithm":"B"}'
  curl -fsS -X POST http://127.0.0.1:8100/api/tracking/reset
  ```
- `GET /api/tracking/status` 关键字段：`algorithm`（当前选择）、`available_algorithms`（内置 B、D）、`state`（disabled/unavailable/waiting/running/error）、`observations/frames_seen/steps`、`effective_engine`（B/D/B_fallback）、`fallback_steps`、`latest.details.engine/fallback_reason/speed_measurements_used/rejected`、`latest.x_m/y_m/vx_m_s/vy_m_s/predicted_x_m/predicted_y_m/position_std_m`。
- D 的设计是“位置量测主、径向速度辅助 EKF”：速度缺失/非法/过近/超量程/新息超门限/数值异常时该速度被跳过，若整帧无速度成功则回退到 B 后验；`radial_speed.enabled: false` 时 D 每步等同 B。`settings`/`parameters` 可在 status 查看当前方差/门限。**当前 measurement_std_m 0.055、radial_speed.measurement_std_m_s 0.10 等只是 MATLAB/保守占位值，须实物标定**；D 的精度/鲁棒性未在真实数据验证，先用 B 采集数据再对比切换。
- 跟踪目前为单主目标，`latest` 只是最后状态，不存储每帧航迹历史；不自动控制云台、不改变原 `/api/radar/latest`/WS 帧格式或实验 CSV。

## 9. 常见问题排查

| 现象 | 先查 | 处理 |
|---|---|---|
| 打不开页面/连接拒绝 | `curl http://127.0.0.1:8100/api/health`、`ss -ltnp \| grep 8100`、服务日志 | 确认 `bash start.sh` 在运行且只有一个进程；若手动指定旧 IP，改为 `0.0.0.0` 或当前有线地址；查端口占用 |
| 页面显示雷达离线 | `/api/status` 的 `radars.A/B.error`、`/dev/serial/by-path` 是否存在 | 对照标定文档接好 USB-TTL/供电；更新 `radars[*].port` 为当前 by-path；检查 `dialout` 权限/线缆/USB口 |
| 相机离线/503 | `/api/camera/status`、`/dev/v4l/by-id` | 更正 `camera.device`；确认不是 rpi 编解码节点；检查 `video` 组/线缆；相机新鲜度超时/抓拍失败为设计行为 |
| 云台一直离线 | `GET /api/gimbal/ports` 的 status/details、`GET /api/gimbal/status` 的 error | 无候选查 USB/驱动；`ambiguous` 配 `port_hints`/显式 `gimbal.port`；雷达端口被排除项是否准确；看 `handshake_warning/serial_open_trace` |
| 云台刚还在线、拔掉后仍在线 | 升级到含掉线修复的版本；`/proc/<pid>/fd` 不应长期持有 `(deleted)` tty | 本版后台健康检查会在下一控制周期标 `disconnected` 并关闭旧 fd；前端最多再等一次2 s轮询。如仍在线查看是否运行旧进程，需要重启服务加载新代码 |
| 云台状态 error/ACK timeout | `last_ack/ack_timeouts/protocol_errors/last_command` | 检查 MCU 固件 CRC/波特率/回显角度/接线/地；先 `loopback` 验证 Python 协议，再查真实 MCU |
| 跟踪一直 lost/observations=0 | `/api/tracking/status` 的 state/last_error、`/api/status` 雷达是否 connected、geometry 是否 enabled、帧年龄/geometry 全局字段 | 先恢复雷达与几何；确认 `tracking.enabled`/geometry 开启，查看 `max_frame_age_s`；无目标/空帧属正常 lost/coasting；D 若 B_fallback 看 fallback_reason |
| 前端页面显示旧内容/无新接口 | 是否重新 `npm run build`，后端是否重启；浏览器强制刷新 | 新接口以 `/api/...` 与 `/docs` 为准，当前 UI 只显示云台状态，尚无跟踪轨迹/切换按钮（用 API/curl） |
| 配置改了不生效 | 是否重启服务；是否设置 `RADARSENSE_CONFIG` 指向别处 | 正式配置文件默认 `config.yaml`；修改后重启，区分历史快照 |

## 10. 验收/记录建议

1. 先完成 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md) 的静态位置/速度标定和云台标定，不要跳过。
2. 记录每次配置/固件/几何/算法版本、日期、采数据点、样本数、误差统计和原始数据路径；改动几何/标定后旧实验仍按当时快照保留。
3. 最终验收按部署文档第7节清单逐项打勾；未验证项保持 `B` 跟踪并只手动 `aim`，不要把自动联动/多目标/真实精度当作已交付。
