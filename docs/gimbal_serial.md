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

`/api/status` 和 `/api/devices` 的 `gimbal` 现在来自 `GimbalService.status()`；离线时为 `state: disconnected`（有错误原因），不再是固定的 `disabled`。当前只有**手动方位 API**，尚未接入跟踪器自动输出：算法迁移阶段需在独立任务中把预测点换算为 `bearing_deg` 并调用 `set_target_bearing`，不能在雷达采集线程/Store 锁/WS 循环里直接发送。

示例：

```bash
BASE=http://192.168.137.191:8100
curl -fsS "$BASE/api/gimbal/status"
curl -fsS "$BASE/api/gimbal/ports"
curl -fsS -X POST "$BASE/api/gimbal/aim" -H 'Content-Type: application/json' \
  -d '{"bearing_deg": 30.5, "hold_ms": 1500}'
curl -fsS -X POST "$BASE/api/gimbal/stop"
```

## 6. 无硬件验证与边界

- `python -m unittest discover -s tests -v`：当前 **35 项通过**（含几何、云台、串口、掉线、B/D 跟踪）。覆盖 CRC/固定字节向量、坏 CRC/长度/reserved 拒绝、分片+垃圾 ACK 解析、舵机限幅/限速/PWM、VirtualServo、Linux 检测排序/排除/多候选歧义/hint、几何 MATLAB 基线、回环服务完整 aim→PAN_SET→ACK→限速→STOP→重新使能。
- `tests/test_gimbal_pty.py`：真实 pyserial 打开 Linux PTY，另一端以 `VirtualServo` 回 ACK；验证了真实的 8N1 串口读写路径、seq/角度回显、STOP。DTR/RTS 在 PTY 上可能不生效，只记录警告。`GimbalHotUnplugTests` 模拟 by-id/设备路径消失：空闲且不发任何指令时约一个控制周期内必须 `connected`→`disconnected`、`port=null`、`last_disconnect_reason` 记录 `gone`，并有完整回归断言。
- 现场复现记录：修复前后端 PID fd21 指向 `/dev/ttyUSB2 (deleted)`、`/dev/ttyUSB*` 与 `/dev/serial/by-id` 已不存在，但 `/api/gimbal/status` 仍 `state=connected,error=null,frames_sent=0`；修复后重启在无设备状态为 `disconnected`，并用上述 PTY 路径消失测试覆盖同一 stale-fd 场景。
- 临时配置 `gimbal.loopback: true` 启动真实 FastAPI 服务（端口 8103）：`POST /api/gimbal/aim {"bearing_deg":90,"hold_ms":1500}` 后 0.55 s 内发送 6 帧、6 个 ACK、0 超时、0 协议错，行程由 135° 平滑到 225°，seq 连续；`POST /api/gimbal/stop` 收到 STOP ACK（acked_type=2，ok=true），非法 bearing/missing 字段返回 422。
- 无设备时（当前 `/dev/ttyUSB*`、`/dev/ttyACM*`、`/dev/serial/by-id` 不存在）真实配置启动后 `/api/gimbal/status` 为 `disconnected`、`/api/gimbal/ports` 为 `none`，没有伪造在线。实际热插拔后自动重连/重枚举仍需按部署文档在实物上复测。
- **尚未验证**：真实下位机固件是否严格实现 MATLAB 协议、真实 ACK 时延/丢帧/TTL 回中/PWM/机械限位；CH340/CP210x 等实际 `ID_MODEL`/串口名，需接硬件后运行 `/api/gimbal/ports` 核对并按需填 `port_hints`。真实云台运动测试不属于本轮（实物未安装）。
