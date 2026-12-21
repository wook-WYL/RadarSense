# 可插拔目标跟踪：B 基线、D 速度辅助与运行时切换

本轮实现了跟踪方案对比文档中推荐的 **B（纯位置 CV-Kalman 基线）** 与 **D（径向速度辅助 CV-EKF）**。默认配置使用稳妥的 B；D 的每个速度更新都可单独失败并回退到 B 后验，可通过配置或运行时 API 在 B/D 间切换。当前仍是**单主目标**跟踪，不包含多目标数据关联。2026-12-21 已新增：`/ws/tracking` 实时推送与前端紫色菱形融合/跟踪位置；独立 `backend/gimbal_follow.py` 桥接已默认用 `TrackResult.predicted_*` 自动驱动云台（可暂停/恢复，手动aim/stop会暂停它）；详见本文§6。

## 1. 分层与可替换性

```text
backend/tracking/
  models.py    Observation（全局位置、来源雷达、原点、径向速度、时间）
               TrackResult（算法无关输出快照）
  base.py      TrackerAlgorithm Protocol：algorithm_id / reset() / update(obs, dt_s) / predict(lead_s)
  registry.py  AlgorithmRegistry：名称 -> 工厂，可注册第三方实验算法；default_registry() 注册 B、D
  kalman.py    CVKalmanTracker(B)、RadialSpeedCVKalman(D) 及其 CVKalmanConfig/RadialSpeedConfig
  service.py   TrackingService：唯一与项目框架耦合的适配层（读取雷达最新帧、按节拍聚合、发 API 状态）
```

- `kalman.py` **不 import** FastAPI、pyserial、Store、GimbalService 或 `service.py`；只依赖 NumPy/Python 标准库和 `models.Observation/TrackResult`。
- 算法只接收已经投影到全局坐标系的 `Observation` 和实际经过时间 `dt_s`（秒），输出 `TrackResult`（m、m/s、SI 单位），不感知 HTTP、线程、串口。
- `TrackingService` 只依赖 `TrackerAlgorithm` 协议和 `AlgorithmRegistry`，不依赖 B/D 的具体类型；切换/替换算法不需要改服务或路由。
- 权重/门限/过程噪声全部在算法配置中（`CVKalmanConfig.from_mapping`），便于后续用实测数据做实验对比，不需修改框架代码。

### 注册一个实验算法

```python
from backend.tracking import AlgorithmRegistry, TrackResult, TrackingService

class MyTracker:
    algorithm_id = "MY"
    def __init__(self, cfg): self.cfg = cfg
    def reset(self): ...
    def update(self, observations, dt_s) -> TrackResult: ...
    def predict(self, lead_s):
        return None  # 或返回 (x_m, y_m)

registry = AlgorithmRegistry()          # 也可先 default_registry() 保留 B/D
registry.register("MY", lambda cfg: MyTracker(cfg))
service = TrackingService(raw_cfg, geometry_model, radars, registry=registry)
```

运行时 `POST /api/tracking/algorithm {"algorithm":"MY"}` 即可切换；未知名称/工厂结果不符合协议会被拒绝。切换或 `POST /api/tracking/reset` 会清空旧航迹与待处理观测，避免不同算法的内部状态混用。

## 2. B：位置量测 CV-Kalman（MATLAB v4.2 移植）

实现 `CVKalmanTracker`，状态 `[X,Y,VX,VY]`（m、m/s），与 MATLAB `track.updateTracker` 等价（mm→m、mm/s→m/s 换算）：

- F/Q 由实际 `dt_s` 与 `process_accel_std_m_s2=0.3`（原 300 mm/s²）构造；量测 H 只取 X/Y；`measurement_std_m=0.055`（原 55 mm）。
- 未初始化：在全部观测中选离 `init_focus=(0,3.0) m` 最近者；同帧距其 ≤`fusion_radius_m=0.35` 的观测等权平均作为位置初值；速度初值 0、速度标准差 `init_velocity_std_m_s=0.9`。
- 已初始化：一步预测 → 2×2 位置新息协方差 → 卡方门限 `gate_chi2=13.816` → 取马氏距离最小观测，并合并其 350 mm 内通过门限的观测（等权 `R_eff=R/m`）→ Joseph 协方差更新。
- 无有效观测/全部被门限拒绝：只预测，`coasting`、`missed_frames+1`；超过 `max_missed_frames=10` → `lost`、清空状态；新有效观测重新起始。
- `predict(lead_s)=[X+VX·lead, Y+VY·lead]`；`TrackResult` 中 `lookahead_s=0.18` 自动给出 `predicted_x_m/predicted_y_m`。`position_std_m=sqrt(trace(P_xy))`、`velocity_std_m_s=sqrt(trace(P_v))`。
- 复现验证：用本地 MATLAB `track.updateTracker` 生成同一组 3 帧+空帧序列参考值；Python 的 x、y、vx、vy、P 关键元素、状态/usedMeasurements 与 MATLAB 输出一致到数值精度（见 `tests/test_tracking.py::BBaselineTests`）。

## 3. D：径向速度辅助 CV-EKF 与回退

实现 `RadialSpeedCVKalman`，继承/复用 B 的全部预测、初始化、位置门控、双雷达位置融合与生命周期。每帧先做完 **B 的位置更新**，再对分配到该航迹的观测尝试径向速度 EKF 标量更新：

```text
目标状态 x=[X,Y,VX,VY]^T，第 i 路雷达原点 p_i，e_i=(target−p_i)/‖target−p_i‖
量测 h_i(x)=e_i·[VX,VY]^T（LD2450 正=远离）
∂h/∂[VX,VY]=e_i^T；∂h/∂[X,Y]=([VX,VY]−h_i·e_i)/d_i
S=H P H^T + σ_v²；γ=(z−h)²/S；γ>gate_chi2_speed 拒绝；Joseph/标量形式更新协方差
```

- 每个雷达每帧最多使用它的一个观测的速度（优先 cluster 中第一个），避免同一雷达多个散射点重复计数；重复 radar 后续速度标记 `duplicate_radar_speed` 并跳过。
- 新航迹初始化后也按顺序尝试速度更新；从 0 初速+0.9 m/s 大方差出发，两路非共线径向速度可快速给出二维初速，单路/缺失时退化为 B 的 0 初速。
- **逐帧/逐速度回退规则**（`result.details` 可见）：
  - 配置 `tracking.radial_speed.enabled: false` → 每一步直接走 B，数值上与同配置 B **逐位一致**（单元测试 `atol=0` 验证）；`details.engine="B_fallback"`、`fallback_reason="speed_channel_disabled"`。
  - 速度缺失/NaN/Inf/非数值/绝对值超 `max_abs_m_s` /目标距雷达小于 `min_range_m` / `S` 退化 / 速度新息超过 `gate_chi2` / 协方差非有限或非正定 → 跳过该速度更新；若这一帧没有任何速度成功，则整段回退到 B 的位置更新后验（`engine="B_fallback"`），不会半更新。
  - 只要某帧至少一个速度成功参与更新，`engine="D"`，被拒的速度记录在 `speed_measurements_rejected`；下帧继续尝试，不改变算法身份。
  - 位置门限拒绝/无观测进入 coasting、lost 时 D 也使用 B 的预测/丢失逻辑，`details.engine="B_fallback"`。
- D 采用的位置通道仍是位置测量主导，EKF 仅将速度作为辅助信息；速度权重由 `radial_speed.measurement_std_m_s` 控制。**当前 0.10 m/s、门限 9.0、min_range 0.2 m、max_abs 10 m/s 是保守占位值，尚非标定结果**，实物部署阶段须按 `docs/DEPLOYMENT_AND_CALIBRATION.md` 测得的径向速度残差/偏差调整。
- 无噪声匀速双雷达仿真中，B 第一帧速度为 0，D 第一帧即用两路径向速度得到明显更接近真值的速度（误差 < B）；噪声仿真中需以现场实测比较来选定 σ_v 和门限。D 当前增益不改变 B 的状态维度与数值稳定性边界。

## 4. 配置与开关

`config.yaml` 新增 `tracking`：

```yaml
tracking:
  enabled: true
  algorithm: B          # B=纯位置基线（默认，未标定前稳妥）；D=径向速度辅助；大小写不敏感
  rate_hz: 10.0         # TrackingService 更新节拍；应围绕传感器10Hz，dt 用实际经过时间
  poll_hz: 50.0         # 读取雷达 latest 的频率（聚合窗口内可收集两路帧）
  max_frame_age_s: 0.5  # 丢弃过旧帧（例如掉线后遗留 latest）
  lookahead_s: 0.18
  process_accel_std_m_s2: 0.3
  measurement_std_m: 0.055
  gate_chi2: 13.816
  fusion_radius_m: 0.35
  init_velocity_std_m_s: 0.9
  init_focus_x_m: 0.0
  init_focus_y_m: 3.0
  max_missed_frames: 10
  radial_speed:
    enabled: true       # 仅影响 D；false 时 D 永久退化为 B
    measurement_std_m_s: 0.10
    gate_chi2: 9.0
    min_range_m: 0.2
    max_abs_m_s: 10.0
```

开关方式：

1. **启动默认**：改 `tracking.algorithm` 为 `B` 或 `D`，`tracking.radial_speed.enabled` 控制 D 内速度通道，重启后端生效。
2. **运行时切换**（不写回配置文件，重启恢复默认）：
   - `POST /api/tracking/algorithm`，JSON `{"algorithm":"D"}` 或 `{"algorithm":"B"}`；切换会重置航迹/清空 pending。
   - `POST /api/tracking/reset` 保持当前算法，重置航迹与计数。
3. **D 自动回退 B**：无需人工切换；状态里的 `fallback_steps` 累计 `engine="B_fallback"` 的步数，最近一步的 `effective_engine` 与 `latest.details.fallback_reason` 可观测。如果持续 fallback，检查速度缺失/门限/`radial_speed.enabled`/传感器速度字段；若要强制实验纯 B，直接切 `B`。

## 5. 后端适配与接口

- `TrackingService` 在 `backend/main.py` 的 lifespan 中创建/启动；仅当 `tracking.enabled` 且 `geometry.enabled`（全局坐标可用）时运行，否则状态 `disabled`/`unavailable` 并说明原因。
- 采集：以 `poll_hz` 轮询各雷达 `latest`；只接受 `radar.status()["state"]=="connected"` 且 `timestamp_ns` 年龄≤`max_frame_age_s` 的**新**帧（以 `(frame_id,timestamp_ns)` 去重）。把该帧所有具有有限 `global_x_m/global_y_m` 的目标转为 `Observation`，`radial_speed_m_s` 取 `speed_m_s`（LD2450 原始径向、正远离，后端已从 cm/s 转 m/s）；原点取 `/api/geometry` 中该雷达当前生效位姿（MATLAB 基准为前端面中心）。`geometry.enabled=false` 时不把局部值当全局值。
- 每个 `rate_hz` 节拍调用一次当前算法 `update(pending_observations, dt)`；空帧/无新目标会传空列表，让 B/D 的 coasting/lost 生效；`dt` 是实际单调时钟间隔。算法异常只变成 `state="error"` 与 `last_error`，不会打崩采集。
- 新接口：
  - `GET /api/tracking/status`：state、enabled、runnable、algorithm、available_algorithms、rate_hz、poll_hz、lookahead_s、radial_speed_enabled、steps、observations、frames_seen、fallback_steps、last_error、last_update_age_s、effective_engine、latest（完整 TrackResult 含 details）、parameters。
  - `POST /api/tracking/algorithm`、`POST /api/tracking/reset` 如上。
  - `/api/status` 顶层增加 `tracking` 子对象；原 `/api/radar/latest`、`/ws/radar`、`/api/geometry`、存储/回放格式不变，前端现有代码不受影响。
- 跟踪线程独立于雷达读取/相机/云台线程；算法计算不在 `Store.lock`、`Radar.acquire` 或 WebSocket 循环中执行。**2026-12-21**：独立 `backend/gimbal_follow.py`（`GimbalFollowBridge`）读取 `TrackingService.live_snapshot()` 预测点并调用 `GimbalService.set_target_bearing`，算法仍不感知云台；详见§6。

## 6. 实时融合位置显示与自动云台跟随（2026-12-21）

### 7.1 前端紫色菱形：融合/跟踪位置

- `TrackingService.status()`/`live_snapshot()` 新增 `revision`（每次算法 update、`set_algorithm`、`reset` 递增）；新增 `WS /ws/tracking`，每 revision 发送 `{type:"tracking",revision,state,algorithm,available_algorithms,lookahead_s,effective_engine,steps,observations,fallback_steps,last_error,last_update_age_s,latest(TrackResult|null)}`。前端 `api.listenTracking` 自动重连；`useLive` 仅实时模式订阅并 `setTracking`，组件卸载/切Replay关闭。
- `Radar.tsx` 的 `Unified` 在统一图叠加紫色菱形 `data-fused`：坐标=`latest.x_m * scale, -latest.y_m*scale`（跟踪器状态估计，非直接把两个原始点算中点）；仅当 `latest.initialized` 且 x/y 有限才显示；`coasting` 时虚线外圈+半透明；title显示X/Y/速度/0.18s预测/`used_radars`/`used_measurements`/算法/details.engine。`used_radars`同时包含A和B时标签显示“融合 A+B”，单路更新/coasting显示“融合位置”；图例 `spaceKey` 增加紫色菱形“融合位置”。types.ts增TrackResult/TrackLive，CSS增加`--fusion`/`.fusion/.fusion-label/.fusionKey`并允许spaceKey换行。Replay不订阅、不显示；原A/B点和短轨迹保持原样。
- **融合条件**：B/D的位置更新仍只用通过卡方门限且距主观测≤`fusion_radius_m=0.35m` 的观测聚类等权平均（R_eff=R/m），再Joseph更新。所以同一目标在重合区由双雷达同时贡献时，`used_radars=['A','B']`且前端标签“融合 A+B”；只有一路贡献或coasting时标签仍是融合位置（估计器输出），tooltip可见实际来源。**两路投影位置相差超过350mm不会强行平均**——那通常是两个不同目标/反射点或安装几何未标定，应查几何/放置而不是调大融合半径掩盖。
- 真实2026-12-21采样：硬件A/B均connected并有帧；某段A有1目标时tracker used_radars=['A']，另一段B有1目标时=['B']，A同一帧多槽/多反射时可见['A','A']；部分时刻两路各1目标但投影后相差约1.5m（A约-0.8,1.4m/B约+0.7,1.4m）未通过0.35m同目标聚类，前端只跟当前单主航迹并仍显示原始A/B点。需要现场把同一目标放入真实交集并核对 `/api/geometry`/安装后，`融合 A+B` 才会出现——这是融合目标关联的物理前提，不是简单画点缺失（紫色跟踪点本轮已显示）。

### 7.2 自动云台跟随桥接

- `backend/gimbal_follow.py`：`GimbalFollowConfig.from_mapping` 校验 `tracking.gimbal_follow`：enabled(bool, 当前 config 为true)、center_x_m/center_y_m(m,默认0=全局原点/云台转轴名义位置，实物需标定)、rate_hz20、hold_ms300、max_track_age_s0.5。桥接线程不属于跟踪算法/云台协议层，只调用二者的公开接口。
- 每 tick：gimbal端口不存在→清目标停发(`gimbal_unavailable`)；tracking非running/无latest→`no_track`；latest未初始化或状态非tracking/coasting→`tracking_lost`+clear_target；last_update_age_s>max→`stale_track`+clear_target；否则取predicted_x/y（缺失用x/y），有限性检查，`bearing=degrees(atan2(px-center_x,py-center_y))`，`set_target_bearing(bearing,hold_ms=300)`刷新租约，最后状态`active`，记录last_bearing_deg/last_input_x_m/last_input_y_m/commands/last_action_age_s。云台服务再按10Hz、180°/s限速、TTL350ms发送PAN_SET并等ACK。
- `GET /api/gimbal/follow` 状态；`POST /api/gimbal/follow {"enabled":true|false}` 恢复/暂停；false时pause→clear_target→gimbal.request_stop()发STOP；`/api/gimbal/aim`和`/api/gimbal/stop`先pause自动跟随，再次POST true恢复；`/api/status`有`gimbal_follow`摘要。前端原自动联动按钮仍未接线；后端按配置默认自动运行。安全停止不发心跳即可靠TTL，但为立即禁用用POST follow false。
- **实机诊断**：真实STOP ACK正确；PAN_SET/PAN ACK 20/20（10–12ms、0超时/0协议错）；开启桥接后`gimbal_follow.state=active`，`last_bearing_deg`与`travel_deg`随有效track变化且`frames_sent==acks_ok`；POST follow false后最后命令STOP、frames_sent稳定不增，再true恢复。结论：此前“不联动”是Pi侧缺少桥接代码（本轮已实现），不是下位机问题。**Pi供电**：同期 `vcgencmd get_throttled=0x50000`、dmesg多次Undervoltage、多次重启/掉线，须先修供电/舵机独立电源，否则任何联动都会中断。


## 7. 测试

`python -m unittest discover -s tests -v`（Linux 树莓派 venv，无硬件）：

- `tests/test_tracking.py`：B 的 MATLAB 数值回归（x/vx/P 对齐）、初始化 focus/fusion、位置门限/coasting/lost/重捕、预测；D 禁用速度与 B 逐位一致、缺失速度回退、坏速度门限拒绝并回滚到 B 后验、第一帧速度改善、部分速度/重复雷达保护、异常速度不抛错；TrackingService 运行时 B→D→B 切换/reset/fallback 计数、未知算法拒绝、自定义 ECHO 算法注册与切换、无几何/禁用状态。
- 之前的 `tests/test_geometry.py`、`test_gimbal.py`、`test_gimbal_pty.py`、`test_serial_detect.py` 继续回归通过；总计见提交说明/测试输出。
- 尚未验证真实 LD2450、实际运动轨迹、真实噪声/丢帧下的精度；上线前按部署标定文档先采数据、跑 B、标定 σ_v 后再切换 D。
