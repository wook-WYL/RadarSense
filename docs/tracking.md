# 可插拔目标跟踪：B 基线、D 速度辅助与运行时切换

本轮实现了跟踪方案对比文档中推荐的 **B（纯位置 CV-Kalman 基线）** 与 **D（径向速度辅助 CV-EKF）**。默认配置使用稳妥的 B；D 的每个速度更新都可单独失败并回退到 B 后验，可通过配置或运行时 API 在 B/D 间切换。当前仍是**单主目标**跟踪，不包含多目标数据关联。2026-12-21 已新增：`/ws/tracking` 实时推送与前端紫色菱形融合/跟踪位置；独立 `backend/gimbal_follow.py` 桥接已默认用 `TrackResult.predicted_*` 自动驱动云台（可暂停/恢复，手动aim/stop会暂停它）；详见本文§6。**同日后续**：默认严格单目标/每雷达≤1观测/优先双雷达/3帧重捕、可选实验多目标模式(`target_mode`)与前端开关、桥接方位平滑；旧多槽混均/槽位换位/抖动问题分析与限制见§7，硬件证据见 `HARDWARE_DEBUG_LOG.md`。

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
- `Radar.tsx` 的 `Unified` 在统一图叠加紫色菱形 `data-fused`：坐标=`latest.x_m * scale, -latest.y_m*scale`（跟踪器状态估计，非直接把两个原始点算中点）；仅当 `latest.initialized` 且 x/y 有限才显示；`coasting` 时虚线外圈+半透明；title显示X/Y/速度/0.18s预测/`used_radars`/`used_measurements`/算法/details.engine。**第9轮已改可见文案：`当前跟踪目标 [ #id ] · A+B融合|单雷达`（候选同理），tooltip融合信息仍在；详见§8。** types.ts增TrackResult/TrackLive，CSS增加`--fusion`/`.fusion/.fusion-label/.fusionKey`并允许spaceKey换行。Replay不订阅、不显示；原A/B点和短轨迹保持原样。
- **融合条件**：B/D的位置更新仍只用通过卡方门限且距主观测≤`fusion_radius_m=0.35m` 的观测聚类等权平均（R_eff=R/m），再Joseph更新。所以同一目标在重合区由双雷达同时贡献时，`used_radars=['A','B']`且前端标签“融合 A+B”；只有一路贡献或coasting时标签仍是融合位置（估计器输出），tooltip可见实际来源。**两路投影位置相差超过350mm不会强行平均**——那通常是两个不同目标/反射点或安装几何未标定，应查几何/放置而不是调大融合半径掩盖。
- 真实2026-12-21采样：硬件A/B均connected并有帧；某段A有1目标时tracker used_radars=['A']，另一段B有1目标时=['B']，A同一帧多槽/多反射时可见['A','A']；部分时刻两路各1目标但投影后相差约1.5m（A约-0.8,1.4m/B约+0.7,1.4m）未通过0.35m同目标聚类，前端只跟当前单主航迹并仍显示原始A/B点。需要现场把同一目标放入真实交集并核对 `/api/geometry`/安装后，`融合 A+B` 才会出现——这是融合目标关联的物理前提，不是简单画点缺失（紫色跟踪点本轮已显示）。

### 7.2 自动云台跟随桥接

- `backend/gimbal_follow.py`：`GimbalFollowConfig.from_mapping` 校验 `tracking.gimbal_follow`：enabled(bool, 当前 config 为true)、center_x_m/center_y_m(m，2026-12-24机械后移后默认 `(0,-0.12)`，与排除圆圆心同步；实测后需改)、rate_hz20、hold_ms300、max_track_age_s0.5。桥接线程不属于跟踪算法/云台协议层，只调用二者的公开接口。
- 每 tick：gimbal端口不存在→清目标停发(`gimbal_unavailable`)；tracking非running/无latest→`no_track`；latest未初始化或状态非tracking/coasting→`tracking_lost`+clear_target；last_update_age_s>max→`stale_track`+clear_target；否则取predicted_x/y（缺失用x/y），有限性检查，`bearing=degrees(atan2(px-center_x,py-center_y))`，`set_target_bearing(bearing,hold_ms=300)`刷新租约，最后状态`active`，记录last_bearing_deg/last_input_x_m/last_input_y_m/commands/last_action_age_s。云台服务再按10Hz、180°/s限速、TTL350ms发送PAN_SET并等ACK。
- `GET /api/gimbal/follow` 状态；`POST /api/gimbal/follow {"enabled":true|false}` 恢复/暂停；false时pause→clear_target→gimbal.request_stop()发STOP；`/api/gimbal/aim`和`/api/gimbal/stop`先pause自动跟随，再次POST true恢复；`/api/status`有`gimbal_follow`摘要。**2026-12-21后续**：前端底栏“自动联动”开关已接线（真实enabled→POST follow），并可暂停/恢复；安全停止不发心跳靠TTL，但立即禁用用POST follow false。
- **实机诊断**：真实STOP ACK正确；PAN_SET/PAN ACK 20/20（10–12ms、0超时/0协议错）；开启桥接后`gimbal_follow.state=active`，`last_bearing_deg`与`travel_deg`随有效track变化且`frames_sent==acks_ok`；POST follow false后最后命令STOP、frames_sent稳定不增，再true恢复。结论：此前“不联动”是Pi侧缺少桥接代码（本轮已实现），不是下位机问题。**Pi供电**：同期 `vcgencmd get_throttled=0x50000`、dmesg多次Undervoltage、多次重启/掉线，须先修供电/舵机独立电源，否则任何联动都会中断。


## 7. 后续（2026-12-21）：严格单目标、可选多目标、槽位换位重捕与AB抖动

### 7.1 默认单目标与目标选择规则

- 旧逻辑审计：单一CV状态并非多目标输出；初始化/更新取焦点或预测最近种子后，把350mm内**全部**观测等权平均，确实可能包含同一雷达多个slot（实机曾输出 `used_radars=['A','A']`, `used_measurements=2`）。因此旧版不是严格“选最准/融合优”;同雷达多槽不是双雷达融合，会人为R_eff=R/m、拉偏均值并抖动。
- 当前默认 `tracking.target_mode: single`。`CVKalmanConfig` 增 `prefer_dual_radar:true`、`reacquire_after_missed_frames:3`。`_cluster_around_seed(seed,candidates)` 只保留种子和每个**其他雷达**距种子最近且在 `fusion_radius_m=.35` 内的一个观测；同一雷达的其他slot不进簇。故每次融合 `used_measurements≤2` 且 `used_radars` 不重复。
- `_initial_cluster` 在prefer_dual时枚举候选簇，按 `(-支持雷达数, 中心到init_focus距离, index)` 排序：A+B双雷达互证优先于单雷达近焦点鬼影；同支持度取焦点最近。`prefer_dual_radar:false`回退旧焦点优先但仍每雷达≤1。锁定后的update仍用预测马氏门限/最小d²种子，只在该种子周围按每雷达≤1组簇；不再取所有同雷达点。`details.engine`/`used_radars/used_measurements/mahalanobis_d2`含义不变（MATLAB数值参考序列使用A+B/单A，仍通过）。
- **slot不是身份**：Observation.slot从不用于状态/ID；连续位置在旧门内时slot1→slot2也照常更新。快速位置跳变全部被旧门拒绝时，连续missed达到 `reacquire_after_missed_frames=3`（10Hz≈0.3s）且有观测 → `_initial_cluster`在新位置立即重捕，`reinitialized=true,updated=true,status=tracking`，丢弃旧速度/协方差，`details.reacquired=true,details.reacquire_missed_frames=3`；0关闭此快速重捕保留旧10帧coasting。看不到任何目标时仍按max_missed_frames=10 coast后lost。
- 限制：初始化选的是双雷达一致/焦点候选，不是“人体检测”。若旧B1鬼影持续被同雷达实测（missed保持0），纯位置无法知道真人已换到B2；需先查几何/反射或切multi看所有航迹，后续可加人工选择/相机确认。不能把此情形宣称已完全解决。

### 7.2 多目标实验开关

- `config.yaml`: `tracking.target_mode: single`（默认）/`multi`（实验），`max_tracks:3`；`POST /api/tracking/mode {"mode":"single"|"multi"}`→`TrackingService.set_target_mode`（校验，重建当前B/D核心为空，清pending/latest/last_step/revision++，state=waiting；不写回配置，重启回config；切换会短暂清跟踪，现场云台可能停/重捕）。只支持内置B/D；multi下切自定义算法422。`status/live_snapshot`均增 `target_mode`。
- `backend/tracking/multi.py` `MultiTargetTracker(config,factory,algorithm_name)` 包装多个独立B/D `_Slot`。预测 `core._predict_state(dt)`，逐雷达把该雷达观测对航迹按 `(d²,track_id,index)` 贪心一对一分配（每雷达到每航迹≤1），各航迹 `core.update(assigned,dt)` 或空coast；未匹配观测 `_pairs`优先跨雷达配成种子簇（同雷达不配对），排除与现有航迹当前位置≤fusion_radius的重复点后最多生成max_tracks条新轨（无额外M-of-N确认）。track_id稳定递增，reset归1。
- `TrackResult`新字段 `track_id: int|None`、`tracks: list[TrackResult]`；single为None/[]；multi顶层是primary（primary和nested字段复制，nested `tracks=[]`防递归）；`latest.tracks`每条含id/used_radars/engine等。旧primary仅coasting而其他航迹tracking时primary交给在测航迹，防止multi仍指旧滑行点；仍无有效track则lost。
- 实验限制：轻量GNN/贪心，不是JPDA/MHT/全局最优；交叉/遮挡/间距<.35m/持续多槽鬼影可能串号/合并；可能立刻成新轨；默认不用于自动云台。实机运行时切multi曾 `track_count=1`（现场只一条航迹），之后切回single恢复。前端单目标只画主点；multi画 `latest.tracks`多个紫菱形并标 `#track_id`；底栏“目标”下拉。

### 7.3 AB融合抖动抑制

- 代码审计原因：同雷达重复平均（旧实测A+A）、每步0/1/2路观测参与导致R/m和Kalman增益变化、速度预测噪声由20Hz桥接→10Hz PAN_SET/180°/s限速放大。另有A/B同目标投影一致性未标定（见调试日志P4），不能用调大融合半径掩盖。
- 修复：单目标每雷达≤1+优先双雷达+3帧快速重捕；桥接 `GimbalFollowConfig` 增 `smoothing_alpha:0.35`（0.05..1，1关低通）、`deadband_deg:.5`（≤死区保持但仍刷新租约）、`reset_jump_deg:30`（raw相对已平滑短差≥该值直接重置避免慢扫）。`_smooth`角度wrap；目标丢失/过期/云台离线/暂停清平滑状态，恢复首帧直接用新raw；状态增 `last_raw_bearing_deg`（实际发 `last_bearing_deg`），参数进`gimbal_follow`配置/status。底层GimbalService限速/TTL/ACK不变。
- 测试：`tests/test_follow_smoothing.py`覆盖低通、死区、大跳重置、丢失重置、配置校验；`tests/test_target_modes.py`覆盖双目标稳定ID/槽改名/旧primary coasting交接/3帧重捕/模式API；`tests/test_tracking.py`更新每雷达去重/双雷达优先/快速重捕测试。**后续实机补测**：12:57–12:58连续8s共81个更新全部 `used_radars`同时含A+B、`used_measurements=2`；raw方位一阶差分RMS0.528°/max1.692°→平滑输出RMS0.464°/max1.187°，同期travel差分RMS0.495°；该段目标raw约17.8°→13.9°→21.6°含真实运动而非纯噪声，不能宣称抖动完全消除，但说明AB融合/平滑真实生效。仍需在A/B几何一致（历史P4曾差1.55m）且静止/匀速分段下做最终量化，不能把单测当现场清零证明；监控 `last_raw_bearing_deg→last_bearing_deg→travel_deg`。

## 8. 2026-12-21 第9轮更新：点击选定跟踪目标、清除后按最大变化幅度自动选择

### 8.1 目标选择/前后端数据流

- 前端图中原始A/B点或“目标数据”表格行原本只做本地高亮；现在实时模式点击会取该原始目标的 `global_x_m/global_y_m`（有全局坐标才可锁定），调用 `POST /api/tracking/select {"x_m":..,"y_m":..}`（可带 `radar_id/slot`仅作来源记录，不靠slot久锁）。`api.selectTarget`；目标数据标题旁显示“已选跟踪目标/自动选择 · 变化幅度最大”，手动时出现“清除选择”按钮→`POST /api/tracking/clear_selection`。Replay仍只做本地高亮，不调用后端。
- `TrackingService.select_target(x_m,y_m)` / `clear_target_selection()` 校验后调用当前算法适配层，`revision++`（WS立即广播target_selection状态），不清空滤波状态。状态/WS新增顶层 `target_selection:{mode:"auto"|"manual",anchor_x_m,anchor_y_m,selected_track_id,selected_motion_amplitude_m,motion_window_s,switch_margin_m,grace_frames}`；`latest.details`也带 `target_selection/motion_amplitude_m/selection_mode`。`/api/tracking/status`同。自定义算法没选择能力时返回 `supported:false`/手动select 422，服务不崩。
- **默认single的内部实现改为 `SingleTargetTracker`**（`backend/tracking/multi.py`）：仍然在内部运行多条候选B/D航迹（用于手动选目标/邻域回退/自动最大变化判断），但只输出primary：`tracks=[]、track_id=None、details.target_mode="single"`，`details.track_count`为内部候选数（默认最多3）。算法输出仍是所选B/D核心的 `algorithm/engine/details`，D的速度回退/计数照旧。`multi`模式直接用 `MultiTargetTracker`，`latest.tracks`全部可见。自定义算法仍走原registry，不包候选引擎。
- **手动锁定**：`MultiTargetTracker.select_target(x,y)`把anchor设为点击的全局坐标，立即从现有候选中选距anchor最近的航迹为主航迹；下一次update继续用最近关联。anchor之后跟随被选航迹的滤波位置更新。前端紫菱形标签/图例从“融合位置”改为 **“当前跟踪目标 · A+B融合/单雷达”**；tooltip仍显示X/Y、速度、0.18s预测、`used_radars`、`used_measurements`、算法engine、模式、航迹ID、coasting。多目标模式primary标“当前跟踪目标 #id · …”，其余标“候选目标 #id · …”，不再是所有点都叫融合位置。
- **选定目标消失→邻近目标回退**：`tracking.selection.grace_frames:2`（默认10Hz≈0.2s）。手动选中的航迹短暂coasting≤2帧时保持它；`missed_frames>2`且还有status=tracking的候选时，选距当前anchor最近的**仍在测量**的航迹，primary/anchor一起切换到该邻域目标（不选更远的，也不选旧的coasting自身）。之后仍保持manual模式（anchor已跟随新目标）；只有点击“清除选择”才回auto。若没有在测邻目标则继续等原/唯一航迹，不胡乱跳；原航迹lost被删后同样按最近在测候选取代。同帧位置最近是2D全局距离；LD2450没有身份/人脸置信度，邻近假设只在目标切换距离合理且目标没有混叠时有效，交叉/遮挡/多鬼影时可能跟错，日志已注明。
- 保留：`reset`清航迹但保留manual anchor；`set_target_mode(single↔multi)`重建候选引擎时把旧manual anchor按当前实际跟随位置迁移（`_restore_selection`）；`set_algorithm`内置B/D同样保留，切自定义会失去选择能力；运行时切换会短暂清track/revision。`clear_target_selection`回auto后`_primary()`立即按当前候选的最近运动幅度重选，不等下一次update。

### 8.2 未手动选择时：优先“变化幅度最大的”目标

- 自动模式在主航迹持续被观测时不保留“先到先得”，而是对内部所有正在tracking的候选计算：
  1. **近期位置变化幅度 `motion_amplitude_m`**＝在 `tracking.selection.motion_window_s:1.5` 秒的滑窗内，该候选所有“实际更新时”的估计位置 `(x_m,y_m)` 两两之间的最大欧氏距离（m）。目标走动/往返范围越大分数越高；停止更新后旧点随窗口老化，分数会降。
  2. `motion_amplitude_m`相等或仍为0时，用滤波器的瞬时二维速度 `|v|` 作为早启动/并列打破；再相同才用双雷达支持数、`init_focus_m`近者、较小track_id。实现 `_auto_priority`。
- 自动primary从这些候选中取第一。为避免两个噪声幅度接近时来回切，加入 `switch_margin_m:0.05`：只有挑战者amplitude≥当前primary+0.05m才换；若两者窗口幅度都<0.05m，则瞬时速度明显高0.1m/s以上的挑战者可先接过早启动。候选只从“最近被实测tracking”的航迹选；旧primary若只coasting，其他在测航迹会接任。没有手动选择时，目标停下、另一个开始运动并拉开窗口位移后，primary/云台也会自动改选变化更大的那条（自动测试中左站右动切到右，随后左开始大幅移动又切回左）。
- 配置新增 `tracking.selection:{grace_frames:2,motion_window_s:1.5,switch_margin_m:0.05}`（校验范围：grace0..100、window0.1..30、margin0..10）。可在 `config.yaml` 调节，不需要修改算法层；`motion_window_s`越长越稳但换目标更慢，`switch_margin_m`越大越抗抖越难换。选择策略目前内置B/D（single/multi）均适用。
- 自动模式不是“选瞬时速度最大的一帧”，而是**近期运动范围最大**（带速度早启动/并列打破），更符合“变化幅度最大”；这仍只是几何运动显著性，不是人体识别。目标拥挤/反射鬼影/快速交叉时任何纯雷达启发式都可能选错，现场请结合手动点选锁定，或先做几何/安装标定。

### 8.3 本轮实机验证与限制

- 新代码重启后 `/api/health pid=53188`；现场两个原始目标分别A(约0.11,0.09)m、B(约-0.05,0.18)m时，`target_mode=single, state=running`，`target_selection.mode=auto, selected_track_id=2, selected_motion_amplitude_m≈0.04..0.075m`，`latest.tracks=[]`仅输出主航迹，`details.track_count=2`；原始候选从A/B都可见，但只显示一个“当前跟踪目标”紫点。
- 运行时 `POST /api/tracking/select`（选A原始目标全局坐标）→`mode=manual,selected_track_id=1,anchor≈A位置`，0.5s后 `latest.x_m≈0.102,y≈0.091,used_radars=['A']`，云台`gimbal_follow.state=active`跟随新目标；`POST /api/tracking/clear_selection`→`mode=auto`，主航迹重新按运动幅度选出并继续跟随。本轮实机同时看到两原始目标全局距离约0.19m，而内部 `track_count=2`（说明历史航迹/分配使它们保持为两条候选）；如此近的目标在新建轨/交叉时仍有被合并风险，不能据一次样本认为近距多目标可靠。
- 自动测试 `tests/test_target_selection.py` 新增：近期最大运动幅度切换/再切回、single隐藏候选且auto选运动最大、手动选最近/消失后grace2再选最近在测邻居/anchor跟随、clear回auto、multi手动选primary且全轨可见、配置校验、服务select/clear+跨single↔multi保留manual anchor+自定义算法拒绝；全部通过。实际室内连续值守/多人交叉、真实目标消失后邻域切换仍需现场反复验证，不能把单测当人体身份可靠保证。

## 9. 测试

`python -m unittest discover -s tests -v`（Linux 树莓派 venv，无硬件）：

- `tests/test_tracking.py`：B 的 MATLAB 数值回归（x/vx/P 对齐）、初始化 focus/fusion、位置门限/coasting/lost/重捕、预测；D 禁用速度与 B 逐位一致、缺失速度回退、坏速度门限拒绝并回滚到 B 后验、第一帧速度改善、部分速度/重复雷达保护、异常速度不抛错；TrackingService 运行时 B→D→B 切换/reset/fallback 计数、未知算法拒绝、自定义 ECHO 算法注册与切换、无几何/禁用状态。
- 之前的 `tests/test_geometry.py`、`test_gimbal.py`、`test_gimbal_pty.py`、`test_serial_detect.py` 继续回归通过；总计见提交说明/测试输出。
- 尚未验证真实 LD2450、实际运动轨迹、真实噪声/丢帧下的精度；上线前按部署标定文档先采数据、跑 B、标定 σ_v 后再切换 D。


## 10. 云台近距离干扰抑制（四层防御，2026-12-24，分支 `fix/gimbal-near-interference-tracking`）

### 10.1 问题现象与根因（几何/多径）

- H65 相机装在水平云台上，云台/相机转动时，LD2450 雷达会把这个运动中的近距离金属/电机/支架及多径反射当成一个或多个**近距离运动目标**。旧 B/D 关联主要使用当前位置预测协方差下的马氏门限；只要这个新观测落在门限内，就会被当成原有远处目标的更新，或者以很高权重把远处航迹的位置拉向云台附近，即 **track stealing/航迹被吸走**。云台和相机还会随新航迹继续转，形成“近处假目标驱动云台→云台再制造近处观测”的正反馈。
- 机械几何（本轮已确认的实测背景）：原云台轴心在全局 (0,0)，距每台雷达约 213 mm，相对雷达朝向约 60.4°——正压 LD2450 ±60° 扇区边缘/近场强反射区。机械优化后云台/相机轴后移到 `(0,-0.12)m`、相机抬高约 `120mm`、底框 `700×500mm`。因此排除圆圆心与自动跟随轴心都改为 `(0,-0.12)`；但**机械尺寸/反射仍存在**，不能只靠移轴解决，需要四层软件防御。两个中心都是配置项，实测有偏差时须同时更新。
- 不能质疑/改动名义雷达几何（中心距 425mm、yaw +31.25°/-31.25°、扇区±60°）与 A/B 融合门限 350mm；本次不改这些值，只增加近场预过滤、运动联动、严格关联门控和航迹起始确认。

### 10.2 四层防御落在哪、各自解决什么

| 层 | 代码落点 | 行为 |
|---|---|---|
| 1 观测预过滤 | `backend/tracking/defense.py` 的 `NearFieldConfig`、`GimbalExclusionConfig`、`ObservationFilter`；`service.py::_collect` 把原始局部 `distance_m/angle_deg` 写入 `Observation.local_range_m/local_angle_deg`，每控制节拍在 `_algorithm.update` **之前** `apply` | 雷达局部 range < `near_gate_m` 直接丢；全局 `hypot(x,y)<global_near_radius_m` 或 `y<global_min_y_m` 丢；落入云台排除圆（静止半径/运动放大半径）丢；`|local_angle|>edge_angle_deg` 的观测保留但标 `low_confidence=True,allow_initiation=False`：可维持已有航迹，不能起始新航迹；运动期观测 `allow_initiation=False` 但可更新旧航迹。每节拍过滤计数/累计计数写 `status.tracking.defense`。 |
| 2 云台运动联动 | `GimbalService._send_pan`（发送运动命令的时间戳、成功 PAN_SET ACK 的 applied_travel 与时间→`motion_snapshot()/status.motion`）；`GimbalMotionGate`（`defense.py`）+ `TrackingService.run` | `GimbalService` 用 ACK 实际 `applied_travel_deg` 相邻样本差/时间算 `omega_deg_s`（超过 stale 窗口视为0）；记录“实际改变行程”的 PAN_SET 下发时 `last_motion_command_ns`。`GimbalMotionGate`：`|omega|>omega_threshold_deg_s` 或运动命令年龄≤`blanking_after_cmd_ms` 即 motion；motion 结束后还需等待 `init_resume_delay_ms` 才允许新航迹计数。运动期/冷却期旧航迹照常预测/更新，但新号 `allow_initiation=False`。 |
| 3 关联门控/防吸 | `backend/tracking/multi.py::MultiTargetTracker.update`（默认 single 由 `SingleTargetTracker` 包装同一引擎） | 对每条已确认航迹先 `core._predict_state(dt)`：硬位置门 `distance ≤ max(max_innovation_m, v_max_m_s*dt+3σ)`（σ=预测位置最大方向标准差）、马氏门限 `d²≤mahalanobis_gate=9.21`；径向速度一致时预测径向速度=`v_pred·e_obs`，若 `|v_obs−v_pred_radial|>radial_speed_diff_max_m_s` 且位置创新>0.2m 拒绝。拒绝的观测不进 core.update，进入未关联池；航迹本步纯预测滑行；连续 `missed_frames>max_coast_frames=5` 才移除；窗内合格观测命中即恢复。 |
| 4 航迹起始确认 | `backend/tracking/multi.py::_update_initiation`＋`_Tentative` | 新号先进入 tentative，连续合格帧每帧命中计数；帧间 tentative 中心位移必须 `<max_step_m=0.35m`（否则断 streak 重计）；单雷达需 `confirm_frames=5` 连续命中；某帧 A+B 两路观测种子/配对投影差严格 `<350mm`（`fusion_radius_m`，本层 `_pairs` 用 `<`）时 `dual_seen=True`，可用 `confirm_frames_dual=3`。扇区边缘 low_confidence、云台运动/恢复冷却 allow_initiation=False、近场/排除圆已过滤的观测都不计数。连续帧必须有合格观测，中间空帧/低可信帧会结束旧 tentative；已确认候选半径350mm内的重复同雷达槽不再生新轨。 |

- 第2层的数据来源：优先 `GimbalService` 的实际下发命令与ACK应用行程；不是猜测跟踪器的期望角。`gimbal.motion` 同时暴露于 `/api/gimbal/status`，`TrackingService` 每节拍读取 `motion_snapshot`。若没有云台对象/反馈，gate 视为无运动（不阻塞），但真实部署 `main` 会把 `GimbalService` 传入 `TrackingService`。
- **单目标选观测的注意事项（关键）**：默认 `SingleTargetTracker` 给内部 `MultiTargetTracker` 传 `association_metric="euclidean"`：第1层过滤后，每条雷达观测先经过第3层全部硬/马氏/速度门限，再按**距航迹预测位置的欧氏距离最近**分配给航迹；**绝不按原始雷达距离最近、slot编号或信号强弱选**（那正是云台近处鬼影抢主航迹的路径）。只有一个主目标对外可见；内部候选仍为多目标选择/回退服务但不会把近处云台反射升级为主目标。Multi 模式保留马氏代价做数据关联；两种模式都受第1-4层约束。无航迹时按原有起始偏好（双雷达互证、焦点）选 tentative，但必须满足第2层运动空白与第4层确认。
- 新增 `Observation` 字段（`models.py`）：`local_range_m/local_angle_deg/low_confidence/allow_initiation`，仅用于防御预过滤；原 x/y/radial_speed等契约保持。

### 10.3 全部新增/调整配置（`config.yaml` 的 `tracking`）

> 命名沿用仓库嵌套映射；默认值均为初始工程值，**需现场标定**，不是已证明最优。调大“更严格”不一定更好：可能延迟真正目标或漏检。

| 参数 | 默认 | 物理含义/调参方向/机械联动 |
|---|---:|---|
| `near_gate_m` | 0.45 m | 雷达本地距离下限；调大过滤更多近场反射，但会杀掉贴近的真实目标（5→1m验收要求1m不能误杀，故初始0.45）。 |
| `global_near_radius_m` | 0.50 m | 全局投影到原点距离下限；调大更严格，可能会杀掉1m内真人；与近场/机械安装高度关联。 |
| `global_min_y_m` | 0.30 m | 全局Y下限（雷达前方为+Y）；调大过滤更多雷达后/云台底座侧，过大会漏近处真人。 |
| `gimbal_exclusion.center_x_m` | 0.0 m | 排除圆/云台轴X；需与`tracking.gimbal_follow.center_x_m`同步（本项默认相同）。机械实测后改。 |
| `gimbal_exclusion.center_y_m` | -0.12 m | 排除圆/云台轴Y；机械优化后后移，**必须同时与`gimbal_follow.center_y_m`一致**；重新量轴心后改。 |
| `gimbal_exclusion.radius_m` | 0.20 m | 云台静止时排除半径；调大保护更强但可能把身边真人/近场有效目标滤掉。 |
| `gimbal_exclusion.radius_moving_m` | 0.28 m | 云台运动期放大半径（转动反射更强/位置更飘）；调大更保守，过大会扩大近场盲区。 |
| `gimbal_motion.omega_threshold_deg_s` | 2.0 °/s | 由ACK行程样本得到的云台角速度阈值；调小更敏感（更多冻结起始），调大只有快速转动才触发。 |
| `gimbal_motion.blanking_after_cmd_ms` | 300 ms | 实际改变行程的PAN_SET命令后，即便omega未超阈值仍算运动期的时长；调大更保守、延迟更久；太短可能漏掉启动瞬间反射。 |
| `gimbal_motion.init_resume_delay_ms` | 200 ms | 运动标记结束后，额外冷却多久才重新累计新航迹起始；调大更稳但目标出现延迟更久；0则立即恢复。 |
| `association.max_innovation_m` | 0.35 m | 位置创新硬下限（与新息公式取max）；调大允许更快机动但更容易被近处观测拉走；调小更防吸但快速真实运动可能滑行。 |
| `association.v_max_m_s` | 3.0 m/s | 新息公式速度项；调大允许更快真目标，过大会放宽防吸门。 |
| `association.mahalanobis_gate` | 9.21 | 2自由度卡方门（约99%置信）；调大更宽松、更容易关联，调小更严格/可能漏真目标。B/D核心原有的13.816仅作内部后备；外层实际先按9.21过滤。 |
| `association.radial_speed_diff_max_m_s` | 1.5 m/s | 径向速度一致性门；调大容忍Doppler噪声，但可能放行云台“快速近目标”；调小更严格但速度噪声可能误拒。 |
| `association.max_coast_frames` | 5 帧 | 连续miss超过5才删航迹；调大抗遮挡更强但被盗/旧点滞留更久；调小更快清除但遮挡后更易丢。 |
| `initiation.confirm_frames` | 5 帧 | 单雷达连续合格命中数；调大抗假目标更强但新目标出现延迟（10Hz约多0.1s/帧）；调小更快但假目标风险高。 |
| `initiation.confirm_frames_dual` | 3 帧 | 出现A+B同帧<350mm互证后的确认帧数，必须≤confirm_frames；调小更快但依赖双雷达质量；调大更保守。 |
| `initiation.max_step_m` | 0.35 m | 相邻tentative中心允许位移；调大忍耐更快目标但弱化连续确认；调小更严格但快速行人可能起不来。 |
| `initiation.max_tentative` | 6 条 | 未确认候选池上限（CPU/内存约束）；调大容纳更多同时出现目标，过大可能增加噪声假候选计算；confirmed仍受`max_tracks:3`限制。 |
| `tracking.gimbal_follow.center_x_m` | 0.0 m | 自动跟随方位计算的云台轴X；须与`gimbal_exclusion.center_x_m`一致，机械重测同步改。 |
| `tracking.gimbal_follow.center_y_m` | **-0.12 m**（本次从0调整） | 自动跟随轴Y；机械后移后必须是-0.12；如果只改这一项不改排除圆或反之会方位偏差/排除圆错位。 |

- 原有 `gate_chi2:13.816/fusion_radius_m:0.35/prefer_dual.../max_missed_frames/reacquire.../selection...` 保留；本次没有放宽融合350mm，新增外层 `association.mahalanobis_gate=9.21` 在 wrapper 关联阶段先收紧。Direct `CVKalmanTracker` 单元数值回归仍保留原默认，生产默认 single/multi 均经 wrapper 的四层。

### 10.4 实机验收标准与记录方法（**待实机完成，不得以单元测试替代**）

| 标准（必须现场完成） | 记录/判定方法 |
|---|---|
| **无人、云台连续往返转动2分钟：确认航迹数=0** | 记录起始时间/云台手动往返程序（例如aim ±角度或连续sweep，确保覆盖运动段和停止后冷却）；每≥100ms采样 `/api/tracking/status`（或 `/api/status.tracking`）记录 `latest.initialized/status/tracks/track_id/details.track_count/details.tentative_count`。无人期间任何 `initialized=true/status=tracking` 或已确认候选数>0即失败；记录总帧数、假航迹数、出现时刻/坐标、`defense.totals`（near/exclusion/edge/init_blocked）与 `gimbal.motion`、`gimbal_follow.state`。预期：运动期init_blocked/排除计数增加，恢复200ms后仍0航迹。 |
| **人在3m处、云台自动跟随：航迹不跳到0.5m内** | 目标站在/缓动3m参考点；记录目标真实距离（卷尺/地面标记）、`latest.x_m/y_m`、`gimbal.travel_deg/target_bearing`、`gimbal_follow.state`、`defense`、`used_radars/used_measurements/reinitialized`。统计运动段内track估计的 `hypot(x,y)` 低于0.5m的次数/最短距离；任何一次跳到0.5m内（尤其伴随gimbal刚转动）即失败；同时保存相机录屏/截图确认镜头方向。 |
| **人从5m走到1m：航迹连续不断、不被吸、近距离门不误杀** | 沿预定直线从y≈5m走到y≈1m（如1m/s，约4s），每100ms记录track `x/y/status/missed_frames/reinitialized/track_id`与现场视频/时间戳。判定：整个行走过程 `status=tracking`（允许≤max_coast_frames短暂滑行但不得 `lost` 或新track_id无合理重建）；位置沿人运动方向连续，不出现向云台/0.5m内的跳变；到达1m时仍 `initialized=true` 且 `hypot>0.8m`（1m真目标未被`near_gate_m/global_near_radius_m`误杀）。若失败记录首个丢轨/重捕步骤及当时 `defense.totals`/gimbal motion。 |
| 投影差/融合质量记录 | 同一人物在真实交叠区时，记录 `/api/radar/latest` A/B各自 `global_x_m/global_y_m`，计算 `hypot(A-B)`；`<=350mm`才允许A+B融合，`used_radars`应同时含A/B；记录分布（中位/95分位/失败样例）而不是只看一次。若差>350mm先标定安装几何，不准调大融合门限。 |

- 记录原始数据建议用现有“开始记录”存 frames，再导出CSV/JSONL；实时另端100ms HTTP/WS日志便于看 `defense.totals/last` 与gimbal motion。验收报告写日期、机械中心(camera/gimbal)、git分支、配置哈希、环境/供电状态、每项通过/失败、假航迹次数、吸航迹最短距离、投影差统计。仅做本机启动烟测≠实机验收，详见 `docs/HARDWARE_DEBUG_LOG.md`。

### 10.5 已知局限（必须随部署说明保留）

- **多径鬼影可能在远处**：LD2450在云台转动/金属环境可能产生不只落在`<0.5m`或排除圆的鬼影，远处的鬼影可能通过第1层；第3/4层用位置/速度门控和连续确认抑制，但不能保证识别所有多径。若持续远处鬼影，需查环境/反射/机械遮挡，不能只调大近距离阈值。
- **边缘降权可能延迟侧方真目标起始**：`|angle|>55°`的观测只维持已有航迹不能起新号；真实人从扇区边缘进入需先走到低可信区外连续确认，因此比中央首次出现慢/可能一开始不显示。若现场确认真目标只在边缘出现，先评估安装，不可直接取消edge降权。
- **确认延迟/运动期盲区**：单雷达5帧、10Hz约0.4–0.5s才能确认；双雷达约0.2–0.3s；云台运动期及结束后200ms不计数，运动结束后新目标可能额外延迟；快速进出/遮挡可能因不连续重置tentative。若真实应用需要更快反应，需在安全与误报间权衡参数并现场验证。
- **参数是初始值需实机标定**：0.45/0.50/0.30/0.20/0.28/55°/2°/300/200ms、0.35/3.0/9.21/1.5/5帧、5/3/0.35m等未经现场噪声/多径统计标定；未完成验收前不能宣称已解决。机械后移(0,-0.12)是给定实测背景，若后续机械再改须同时更新`gimbal_follow.center_*`与`gimbal_exclusion.center_*`并重测。
- **旧物理/供电问题仍独立**：先前欠压/重启、USB掉线、A/B投影差标定等在调试日志记录；四层防御不修复供电/机械松动。当前只做了软件单元/回环与启动烟测，不能替代上表人工实机验收。

### 10.6 版本/变更记录

- **2026-12-24，分支 `fix/gimbal-near-interference-tracking`**：初始实现云台近距离干扰四层防御（近场/排除圆/边缘预过滤、云台ACK/指令运动联动与冷却、硬新息+9.21马氏+径向速度一致性+max_coast5关联门控、5帧/双雷达3帧起始确认），同步机械中心`(0,-0.12)`到`gimbal_follow`与排除圆，新增完整配置注释、`Observation`局部字段与`/api/status tracking.defense`诊断；新增`tests/test_near_defense.py`18项和回环motion反馈测试，总86项通过；未改雷达名义几何/350mm融合门限。文档新增本节、部署文档§10、README/USER_GUIDE/DEVELOPMENT/HARDWARE_DEBUG_LOG本轮记录。**实机验收（无人2min/3m跟随/5→1m行走）待执行**。
