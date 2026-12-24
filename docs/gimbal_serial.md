# 云台串口兼容层与 Linux 下位机自动识别

本文说明 2026-12-20 阶段二新增的云台控制代码。它按 MATLAB v4.2 的 `+gimbal` 协议和舵机模型实现，并把 Windows COM 口识别移植为适合本树莓派项目的 Linux USB 串口识别。**当前实物尚未安装**：协议/控制逻辑已在 Python 回环和伪终端虚拟 MCU 上验证，不代表真实下位机、舵机、PWM、TTL 已通过硬件在环测试。

## 1. 模块与对应关系

| 模块 | 作用 | MATLAB 对应 |
|---|---|---|
| `backend/gimbal.py` | CRC-16/CCITT-FALSE、帧编解码、PAN_SET/STOP/ACK、流式 ACK 解析、270° 舵机映射/限速/PWM 理论值、VirtualServo | `+gimbal/crc16ccitt.m`、`encodeFrame.m`、`decodeFrame.m`、`buildPanFrame.m`、`buildAckFrame.m`、`decodePanCommand.m`、`decodeAckFrame.m`、`bearingToTravel.m`、`controllerStep.m`、`travelToPwm.m`、`VirtualServo.m` |
| `backend/gimbal_service.py` | 独立云台线程、目标方位租约、PAN_SET 周期发送、ACK 校验/超时重试、STOP、pyserial 发送、DTR/RTS 释放顺序 | `+gimbal/SerialTransport.m` 与 `+track/simulate.m` 的发送/ACK 流程 |
| `backend/serial_detect.py` | Linux `/dev/ttyUSB*`、`/dev/ttyACM*` 自动识别与排序 | `+gimbal/listSerialPorts.m`、`rankSerialPorts.m` 的 Linux 版本 |
| `backend/main.py` | 新增 `/api/gimbal/*`；`/api/devices`、`/api/status` 的 gimbal 从占位改为真实状态 | — |

没有改动 LD2450 接收协议、前端现有数据流或原 `main` 历史；原有实验记录仍可读取。

## 2. 协议与 MATLAB 固定向量

链路独立于雷达：**115200 baud、8N1**，与 LD2450 的 256000 分开。

```text
A5 5A | VER=01 | TYPE(1B) | SEQ(u16 LE) | LEN(u16 LE) | PAYLOAD | CRC16(u16 LE)
CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, 无反射、无最终异或；覆盖 VER..PAYLOAD
0x01 PAN_SET LEN6: servo_travel_cdeg u16LE | flags(bit0=enable) | ttl_ms u16LE | reserved=0
0x02 STOP    LEN0
0x81 ACK     LEN4: acked_type | status | applied_angle_cdeg u16LE
```

Python 输出已与 MATLAB 实际构造的字节逐一核对：

```text
PAN_SET seq=1, 180.00°, enable=1, TTL=350ms:
A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C
ACK seq=1, acked=01, status=0, applied=180.00°:
A5 5A 01 81 01 00 04 00 01 00 50 46 96 CB
STOP seq=2:
A5 5A 01 02 02 00 00 00 5B E2
CRC("123456789") = 29B1
```

`controller_step` 与 MATLAB 一致：默认行程 0..270°、中位 135°、方位 ±135° 限幅、行程增大向右（`direction=+1`）、最大速率 180°/s、PWM 理论值 500..2500 µs（仅模型，不是直接驱动 PWM）。例如方位 0° → 行程 135°、PWM 1500 µs；从 0° 到 90°、dt=0.1 s → 只走到 153°、PWM 1633 µs、`rate_limited=true`；方位 200° → 限幅到 135°、`saturated=true`。

新增的 Python 侧 ACK 处理比 MATLAB `SerialTransport` 的“只发送/排空接收”更完整：它会解析并校验 `ACK` 的帧长、CRC、`seq`、`acked_type`、`status`、回显角度，超时按 `ack_retries` 重发同一帧并计数；CRC/长度错误不会进入目标角度。`VirtualServo` 只模拟协议和行程（与 MATLAB 一致），**不模拟真实 PWM、电流、机械限位或 TTL 定时**。

## 3. 配置

`config.yaml` 新增的云台配置如下；MATLAB v4.2 推荐安装几何基准见 `config.yaml` 的 `geometry` 注释与 README 顶部阶段二说明：

```yaml
gimbal:
  enabled: true
  port: auto          # 或显式 /dev/serial/by-id/... /dev/ttyACM0 等
  baudrate: 115200
  loopback: false     # true 时使用内置虚拟 MCU，不打开 OS 串口
  detect_interval_s: 2.0
  port_hints: []      # 可选，按厂商/型号/VID/PID/序列号文本匹配的优先级提示
  control_hz: 10
  ack_timeout_ms: 120
  ack_retries: 1
  target_timeout_ms: 1000
  servo_travel_deg: 270.0
  center_travel_deg: 135.0
  bearing_range_deg: [-135.0, 135.0]
  direction: 1
  pwm_min_us: 500
  pwm_max_us: 2500
  max_rate_deg_s: 180.0
  initial_travel_deg: 135.0
  lookahead_s: 0.18
  ttl_ms: 350
  release_dtr: true   # MATLAB v4.2 安全打开顺序：先 DTR false、再 RTS false
  release_rts: true
  boot_delay_s: 1.5
```

当前实物未接，`gimbal.enabled: true` 时服务启动不会报错：自动检测得不到候选，状态为 `disconnected`，错误原因写入 `/api/gimbal/status`；串口插入后会按 `detect_interval_s` 重试检测并自动连接。`port` 为非 `auto` 的显式路径时不进行自动选择。`loopback: true` 只用于无硬件仿真/测试。

**物理掉线检测（bug 修复）**：Linux 上 USB 串口被拔掉后，进程仍可能持有指向 `(deleted)` tty 的旧 fd，旧实现只在下次写失败/ACK 超时才发现，空闲时会一直显示 `connected`。现在 `SerialTransport` 在 `open` 时记录真实设备路径与节点身份 `(st_dev, st_ino, st_rdev)`；每个控制周期（默认约 100 ms）执行 `check_health()`：配置路径仍存在 → fd 仍有效 → 节点身份未被替换（重新枚举）→ `port.in_waiting` ioctl 不报 EIO/ENXIO。任一失败即 `_drop_transport` 关闭旧 fd、清空 `port`、`state` 置 `disconnected`、写入 `error/last_disconnect_reason`，并立即安排重新自动检测；写/读 IO 异常也会走同一路径，不会杀死服务线程。前端 `useLive` 每 2 s 轮询 `/api/status`，因此底栏会由“在线”变为“离线”。`state=error` 则代表 ACK 超时/协议错等链路仍打开但控制异常。

## 4. 下位机串口自动识别

MATLAB v4.1 在 Windows 用 `serialportlist`+SERIALCOMM+PnP FriendlyName 排序，避免盲取 COM1。树莓派是 Linux，没有 COM/PnP，因此 `backend/serial_detect.py` 改为：

1. 只枚举当前存在的 `/dev/ttyUSB*`、`/dev/ttyACM*`（并可用 `/dev/serial/by-id` 映射到稳定路径）；不扫 `ttyS*`，不打开、不写任何候选口。
2. 通过 `udevadm info --query=property --name <dev>` 读取 `ID_BUS/ID_VENDOR_ID/ID_MODEL_ID/ID_MODEL/ID_SERIAL/ID_USB_DRIVER`；`udevadm` 不可用时回退读 `/sys/class/tty/...` 的 USB 属性。不把普通 `ttyS*` 或蓝牙类虚拟口当首选。
3. **硬排除**配置中两路雷达使用的端口，按真实设备节点比较（`/dev/ttyUSB0`、`/dev/serial/by-path/...` 或 by-id 指向同一节点都会排除），不会给雷达发送云台测试帧。
4. 物理 USB 串口优先，虚拟/蓝牙降权；`ttyACM`/`cdc_acm` 仅作微小加分和排序依据，不单独决定。
5. 可选 `port_hints` 在该端口所有元数据文本里不区分大小写匹配，命中加 40 分；只有**唯一**命中才直接选中。
6. 选择规则偏保守：硬排除后仅剩 **1 个物理 USB 串口** → 自动选中；多个可区分不了 → 返回 `ambiguous`、`selected=null`，不会像“取第一个”那样猜；没有候选 → `none`。同分时按端口数字自然降序（ttyUSB10 在 ttyUSB2 前）仅作确定性排序。

返回结构（`/api/gimbal/ports`）包含 `status`（selected/none/ambiguous）、`selected`（优先稳定 by-id 路径）、`selected_device`（实际 `/dev/ttyUSBx`）、`confidence`、`details`（每口 `score/classification/eligible/excluded/vendor_id/product_id/product/serial/driver/reason/hint_matched`）、`excluded_ports`、`hints`、`method`、`note`。

典型情况：两块雷达各占一个 CH340/CP210x，适配器接在配置的 by-path 上，剩下唯一的 STM32/CH340 等 USB 串口就是 MCU → 自动选中。如果还有额外的 USB 串口无法区分，或者雷达线换口导致配置路径失效，应在 `gimbal.port_hints` 中加入唯一可识别文本（如 `"STM32"`、`"USB VID:PID=0483:5740"` 中的 `0483` 等），或显式设置 `gimbal.port: /dev/serial/by-id/usb-...`。这是**元数据启发式**，不是给未知串口发探测帧的协议握手；没有实物时不能验证实际厂商字符串。

## 5. HTTP 接口

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/gimbal/status` | 完整状态：state/port/mode/error、last_command（seq、angle_cdeg、pwm_us、rate_limited、saturated）、last_ack（ok/status/applied_angle_cdeg/latency_ms/attempt）、frames_sent、acks_ok、ack_timeouts、protocol_errors、travel_deg、target_bearing_deg/target_age_s、detection 摘要、serial_open_trace、handshake_warning、last_disconnect_reason |
| GET | `/api/gimbal/ports` | 本次自动识别/排序的完整候选明细（只读，不打开端口） |
| POST | `/api/gimbal/aim` | JSON：`{"bearing_deg": 90.0, "hold_ms": 1500}`；`bearing_deg` 为全局前向 0°、右正左负；`hold_ms` 可省略（默认 `target_timeout_ms`，50..600000）。服务按 control_hz 持续发送带 TTL 的 PAN_SET，到期无新目标则不再发送（由 MCU TTL 看门狗负责中位/失效保护；Python 虚拟伺服不模拟 TTL 计时）。返回状态；gimbal 禁用 409、参数错误 422、无可用串口 503 |
| POST | `/api/gimbal/stop` | 立即清目标并请求 STOP；服务线程发送/等待 ACK（最多约 2 s）后返回最新状态；MCU 需下一次显式 `enable=1` 的 PAN_SET 才重新使能 |

`/api/status` 和 `/api/devices` 的 `gimbal` 现在来自 `GimbalService.status()`；离线时为 `state: disconnected`（有错误原因），不再是固定的 `disabled`。2026-12-21 起已新增独立桥接 `backend/gimbal_follow.py` 把跟踪器的预测全局点换算为 `bearing_deg` 并调用 `set_target_bearing`（见下节）；手动 aim/stop 仍保留并会自动暂停桥接。

示例：

```bash
BASE=http://192.168.137.191:8100
curl -fsS "$BASE/api/gimbal/status"
curl -fsS "$BASE/api/gimbal/ports"
curl -fsS -X POST "$BASE/api/gimbal/aim" -H 'Content-Type: application/json' \
  -d '{"bearing_deg": 30.5, "hold_ms": 1500}'
curl -fsS -X POST "$BASE/api/gimbal/stop"
```

## 5.1 自动跟踪→云台桥接（2026-12-21 新增）

- 配置 `tracking.gimbal_follow: {enabled:true, center_x_m:0.0, center_y_m:-0.12, rate_hz:20.0, hold_ms:300, max_track_age_s:0.5}`（2026-12-24机械后移后轴心；旧0为历史，需与`tracking.gimbal_exclusion`圆心同步）。`backend/gimbal_follow.py` 的 `GimbalFollowBridge` 是独立 daemon 线程，不依赖具体跟踪算法：读 `TrackingService.live_snapshot()` 的 `latest.predicted_x_m/predicted_y_m`（缺失退回 x/y），以云台轴心全局坐标 `(center_x_m,center_y_m)` 算 `bearing=degrees(atan2(px-cx,py-cy))`，调用 `GimbalService.set_target_bearing(bearing, hold_ms=300)`；舵机限幅/限速/ACK/TTL仍由 `GimbalService`+MCU负责。
- 仅在 `tracking.state=="running"`、latest已初始化且 status为 `tracking`/`coasting`、快照年龄≤`max_track_age_s`、云台端口仍存在时刷新目标租约。无有效航迹/tracking_lost/stale_track/云台离线时 `clear_target()` 停止发新 PAN_SET（租约到期，由 MCU TTL 看门狗保护）。桥接state：`waiting/active/paused/tracking_lost/stale_track/no_track/gimbal_unavailable/error`，`status()`返回last_bearing_deg/last_input_x_m/y_m/commands/last_action_age_s/参数。
- 接口：`GET /api/gimbal/follow` 查看状态；`POST /api/gimbal/follow {"enabled":true|false}` 恢复/暂停（false→暂停+清目标+`request_stop`发STOP）。`/api/gimbal/aim` 与 `/api/gimbal/stop` 手动操作先 `pause()` 自动跟随以防覆盖，需要再次 POST follow true 才恢复；`/api/status` 顶层有 `gimbal_follow` 摘要。**2026-12-21后续**：前端底栏“自动联动”开关已接线（显示真实enabled并调用本接口）；后端桥接按配置 enabled 自动运行，另新增“目标 单目标/多目标”下拉（见 tracking.md §7）。
- **实机结论（2026-12-21）**：在真实 A/B 雷达+相机+云台连接下，STOP 得到正确 ACK（acked_type2,status0,applied135.00°）；手动 PAN_SET 20帧全部ACK status0（约10–12ms/帧，0超时/0协议错误）；启用桥接后 state=active、预测方位驱动 travel 随之变化、`frames_sent==acks_ok`（累计数百帧）；POST follow false 后最后命令STOP且 frames_sent 冻结，再true恢复。因此“舵机没有联动”的直接原因是树莓派侧原先缺少跟踪→云台的自动桥接（并非MCU不响应）；本轮已补齐。**但同时树莓派 `vcgencmd get_throttled=0x50000`、dmesg多次 `Undervoltage detected!`、期间多次重启/SSH掉线（uptime复位）→ 树莓派供电/线缆不足（舵机负载加重）；必须更换足额5V电源/短粗线、舵机独立供电共地后再无人值守自动跟随。** 早期“仅手动 API/未接实物”段为历史状态。

### 5.2 2026-12-21 后续：方位低通/死区与前端开关

- 为抑制用户反馈的AB融合后舵机/画面小幅抖动，`GimbalFollowConfig`新增并写入config：`smoothing_alpha:0.35`（方位一阶低通，范围.05..1，1关闭）、`deadband_deg:0.5`（0..30°，原方位与输出差≤死区则保持上次输出但仍刷新300ms租约）、`reset_jump_deg:30`（.1..180°，raw相对已平滑方位短差≥该值则直接用raw重置，适配重捕/真正大摆角）。`_smooth`做±180° wrap；目标丢失/过期/云台离线/暂停清平滑器，下次有效目标首帧直接用新raw；`last_bearing_deg`=实际下发目标，状态新增`last_raw_bearing_deg`与3项参数供现场对比。限速/TTL/ACK/PAN_SET协议未改。
- 造成抖动的其他原因已处理在追踪侧：每次融合每雷达最多一个观测（不再平均同雷达多槽）、优先A+B互证、快速位置跳变3帧重捕；详见`docs/tracking.md`§7与`docs/HARDWARE_DEBUG_LOG.md`P3/P4。12:57–12:58补测连续8s/81个更新均 `used_radars`含A+B、`used_measurements=2`（single模式），raw方位一阶差分RMS0.528°/max1.692°→平滑输出RMS0.464°/max1.187°，同期travel差分RMS0.495°；该段目标本身移动（raw约17.8°→13.9°→21.6°）非纯噪声，说明平滑链路生效但不能宣称抖动完全清零，仍需A/B同目标投影一致（历史P4曾约1.55m差）后做静止/匀速量化验收。
- 前端底栏“自动联动”开关已接线（`POST /api/gimbal/follow`，显示真实`gimbal_follow.enabled`；停止/手动aim后开关会反映暂停，可再打开恢复）。原“按钮未接线”记录为历史。云台/跟踪硬件调试证据和未闭环项（Pi欠压/重启、CH340编号变化、下位机ACK、A/B投影差）见`docs/HARDWARE_DEBUG_LOG.md`。
- **2026-12-24 云台运动反馈（供tracking第2层防云台近距离干扰）**：`GimbalService._send_pan`记录实际改变行程的PAN_SET下发时间；成功PAN_SET ACK后以applied_travel_deg相邻样本差分/时间计算`omega_deg_s`（超过陈旧窗口归0）。`GET /api/gimbal/status`新增`motion:{omega_deg_s,last_motion_command_age_ms,last_motion_command_ns,last_applied_travel_deg,last_sample_age_s,sample_count}`，`GimbalService.motion_snapshot()`供`TrackingService`每节拍读取。`TrackingService`据此由`tracking.gimbal_motion`阈值判断运动期/冷却，并把结果写`tracking.defense.last.gimbal_motion`；详见`docs/tracking.md`§10。手动aim/自动follow发出的PAN_SET都会经过同一反馈。

## 6. 无硬件验证与边界

- `python -m unittest discover -s tests -v`：当前 **86 项通过**（含几何、云台、串口、掉线、B/D 跟踪、自动跟随桥接、live snapshot、单目标去重/双雷达优先/3帧重捕、多目标/模式切换、方位平滑）。覆盖 CRC/固定字节向量、坏 CRC/长度/reserved 拒绝、分片+垃圾 ACK 解析、舵机限幅/限速/PWM、VirtualServo、Linux 检测排序/排除/多候选歧义/hint、几何 MATLAB 基线、回环服务完整 aim→PAN_SET→ACK→限速→STOP→重新使能。
- `tests/test_gimbal_pty.py`：真实 pyserial 打开 Linux PTY，另一端以 `VirtualServo` 回 ACK；验证了真实的 8N1 串口读写路径、seq/角度回显、STOP。DTR/RTS 在 PTY 上可能不生效，只记录警告。`GimbalHotUnplugTests` 模拟 by-id/设备路径消失：空闲且不发任何指令时约一个控制周期内必须 `connected`→`disconnected`、`port=null`、`last_disconnect_reason` 记录 `gone`，并有完整回归断言。
- 现场复现记录：修复前后端 PID fd21 指向 `/dev/ttyUSB2 (deleted)`、`/dev/ttyUSB*` 与 `/dev/serial/by-id` 已不存在，但 `/api/gimbal/status` 仍 `state=connected,error=null,frames_sent=0`；修复后重启在无设备状态为 `disconnected`，并用上述 PTY 路径消失测试覆盖同一 stale-fd 场景。
- 临时配置 `gimbal.loopback: true` 启动真实 FastAPI 服务（端口 8103）：`POST /api/gimbal/aim {"bearing_deg":90,"hold_ms":1500}` 后 0.55 s 内发送 6 帧、6 个 ACK、0 超时、0 协议错，行程由 135° 平滑到 225°，seq 连续；`POST /api/gimbal/stop` 收到 STOP ACK（acked_type=2，ok=true），非法 bearing/missing 字段返回 422。
- 无设备时（当前 `/dev/ttyUSB*`、`/dev/ttyACM*`、`/dev/serial/by-id` 不存在）真实配置启动后 `/api/gimbal/status` 为 `disconnected`、`/api/gimbal/ports` 为 `none`，没有伪造在线。实际热插拔后自动重连/重枚举仍需按部署文档在实物上复测。
- **当前硬件验证状态（2026-12-21）**：真实下位机已能正确回 STOP/ACK 和连续 PAN_SET ACK，自动跟随桥接实际驱动了行程（见5.1）；仍需完成 PWM 端点/中位/行程/限位/回差/方向/TTL实物计时/稳态精度标定，以及供电（`get_throttled`必须排除欠压）稳定后的长时运行。`/api/gimbal/ports` 已实际识别3个CH340，其中按 by-id 的 ttyUSB0 被识别为云台；断电重启后 tty 编号可能变化，自动检测/排除雷达端口逻辑有效。早期“实物未安装/仅手动API”为历史状态。
