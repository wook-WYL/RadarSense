# 问题与解决记录（2026-12-24 审阅）

> 本文件记录 2026-12-24 对 `wook-WYL/RadarSense` 的静态审阅发现的问题、证据位置、
> 在分支 `feat/geometry-calibration-and-hardening` 上的解决方式，以及仍未解决/
> 待实机验证的事项。历史记录不删除；后续进展在本文件追加或新建日期文件。
>
> 背景：`main` 已由 `feature/raspberry-pi-integration`（`6b4ef8b`）创建为
> 主分支基线；本分支从 `main` 开出，只做本文件所列改造，未合并、未改
> `main`/`feature/*`/`fix/*`。本次改造在无实物、无运行测试的环境完成，
> 只做了静态自检（语法编译检查与人工审阅）；**测试未运行**，需在树莓派/
> 本地运行 `python -m unittest discover -s tests -v` 后再合并。

## 已解决（本分支代码改造）

### 1. 几何模型没有标定参数，名义值与实物不一致时融合失效
- 证据：`backend/geometry.py` 只有中心距/offset/yaw，`project()` 为纯刚体
  变换；`config.yaml` 几何为 MATLAB v4.2 名义值（未实物验证）；硬件日志 P4
  记录同目标 A/B 投影差约 1.55 m（两路局部方位角约 -55.6°/+51.8°，贴近
  扇区边缘，不能排除双反射）。
- 解决：`config.yaml` 新增 `geometry.calibration`（默认 `enabled: false`，
  含 version/date、每台 tx/ty/yaw/range_scale/range_bias/sigma_range/
  sigma_angle、residual/holdout）；`geometry()` 解析校验并随 `/api/geometry`
  返回；启用时标定位姿覆盖名义位姿，`project()` 先做极坐标距离修正
  （角度零偏并入 yaw）；禁用时与旧版行为一致。
- 配套：新增离线工具 `tools/calibrate_geometry.py`（真值点 CSV + 录制
  frames.jsonl，鲁棒中位数 + LM 拟合每台 5 参数，留出验证，输出 YAML）。
- 待实机：现场采真值点、拟合、写回并开启；验收目标 3 m 内 A/B 投影差
  中位数 <15 cm。标定前先粗查 yaw 符号、局部坐标手性、A/B 是否接反、
  原点定义（1.55 m 量级更像符号/定义错误或双目标，不是安装误差）。

### 2. 融合等权平均、固定融合半径，权重不随距离/角度变化
- 证据：`tracking.measurement_std_m=0.055` 各向同性常数，`kalman.py`
  等权平均 `R_eff=R/m`，`fusion_radius_m=0.35` 固定值同时用于聚类与
  重复轨抑制；`Observation` 无协方差字段。
- 解决：`Observation` 增加可选协方差（cov_xx/cov_xy/cov_yy，完整性与
  半正定校验）；`TrackingService` 按标定 sigma 构造协方差（径向
  sigma_range、切向 r·sigma_angle；无标定时退化为各向同性）；`kalman.py`
  改信息加权融合、关联 S 矩阵用观测自身协方差；配对判据保留
  fusion_radius 钳制并加入马氏门限（d2<=9.21 且距离 <=2 倍半径），
  `multi.py` 配对与重复轨抑制同步；融合 details 记录 cluster_spread_m
  与 fusion_pair_d2 便于现场诊断。超差不平均的旧行为保留。

### 3. 时间戳在存储锁内打，A/B 观测被当作同时刻
- 证据：`Store.receive()` 投影后才打 `timestamp_ns`；跟踪以 10 Hz 轮询
  两路 latest，`max_frame_age_s=0.5` 过宽。
- 解决：`radar.py` 解析出帧即打墙钟 `timestamp_ns` + 单调 `monotonic_ns`；
  `storage.py` 不再覆盖已有时间戳，relative_time_ms 用单调时间；
  `max_frame_age_s` 改 0.25；跟踪收集的观测按时间戳排序。
- 未做：按航迹速度把旧观测外推对齐到节拍时刻（中期项）；相机与雷达
  时钟校准仍未做。

### 4. 解析层不做量测合理性校验
- 证据：`backend/radar.py:parse()` 后方点、超量程、异常速度直接进跟踪。
- 解决：丢弃 y<0、range>6.5 m、|angle|>65°、|speed|>10 m/s 的目标，
  帧内计数 `rejected_targets`（名义扇区 ±60°/6 m 留小裕量）。
- 未做：`resolution_mm` 仍未利用；无目标置信度可用（协议本身没有）。

### 5. 接口无认证，0.0.0.0 暴露云台控制与相机流
- 证据：`server.host: 0.0.0.0`，全部 /api/*、/ws/* 无认证。
- 解决：可选 token 认证（`backend/auth.py` + `main.py` 中间件/WS 校验）：
  设置环境变量 `RADARSENSE_TOKEN` 后，/api/*（/api/health 除外）与 /ws/*
  需 `Authorization: Bearer <token>` 或 `?token=`（相机流/WS 用 query）；
  未设置时行为不变，不破坏现有局域网使用。
- 限制：**前端暂不支持 token**，启用后网页 UI 将无法加载数据，直到前端
  学会携带 token；启用前请确认使用方式。静态页面本身不设防。

### 6. 无开机自启，重启后服务不恢复
- 证据：硬件日志记录多次欠压重启后需人工重启后端。
- 解决：新增 `deploy/radarsense.service` systemd 单元模板与启用说明
  （不自动安装；含可选 EnvironmentFile 注入 token）。
- 待实机：在树莓派上按模板安装并验证 enable/重启恢复。

## 未解决 / 待决策（本分支未处理）

### 7. 仓库公开与个人信息
- 迁移后仓库为公开（private=false），README 含个人邮箱，配置/文档含
  内网 IP 与设备路径。是否公开、是否清理个人信息需仓库所有者与协作者
  AKA-qing 确认；本分支未改可见性、未删历史记录。

### 8. 供电欠压与 USB 掉线（P0，硬件）
- Pi 欠压 `0x50000`、多次重启、云台 CH340 USB 断开重枚举。需足额
  5V/5A 电源、短粗线、舵机独立供电共地；供电未稳定前标定数据不可信，
  不要无人值守自动跟随。软件侧只能靠自启与掉线降级兜底。

### 9. fix 分支未合并
- `fix/gimbal-near-interference-tracking`（云台干扰四层防御）已推送但
  不在主线，三项实机验收（无人云台往返 2 分钟、3 m 跟随不跳近处、
  5 m→1 m 航迹连续）未做。建议尽快决定合并或废弃，避免长期分叉；
  合并时注意与本分支在 tracking 层的改动叠加。

### 10. 关联与选择策略仍是启发式
- 多目标逐雷达贪心关联（非全局最优）、建轨配对顺序相关、自动选主目标
  用运动幅度（风扇/云台回波易胜出）。标定与协方差改造能减少误配，
  但身份判定仍需人工点选/相机确认兜底；在线自标定未实现（默认不应
  在离线标定完成前开启）。

### 11. 工程项
- 无 CI；requirements 精确钉版与文档 Python 版本说法不一致；前端
  dist 不在仓库，克隆后需 Node 构建；文档增量追加、新旧说法并存，
  建议后续收敛（README 只留当前状态，历史归档调试日志）。
- 录制写盘在雷达线程锁内，磁盘慢可能拖住另一路采集；本次未改。

## 验证清单（合并前）

- [ ] `python -m unittest discover -s tests -v` 全绿（含新增
      `tests/test_calibration.py`：合成外参反解、project 修正、
      协方差加权、配对门限、解析校验、token 逻辑）。
- [ ] 前端 `npm run check && npm run build`，刷新页面确认融合显示正常。
- [ ] 树莓派实机：两路雷达 connected、帧率约 11 Hz、rejected_targets
      无异常增长；token 开/关两种模式各验一次（含 /api/health 免认证）。
- [ ] systemd 模板安装后重启恢复验证。
- [ ] 现场标定：真值点采集 → 工具拟合 → 留出验证达标 → 写回配置开启
      calibration → 重叠区 S 形行走验收（投影差/航迹连续性）。
- [ ] fix 分支三项云台干扰验收（已手工合并进本分支，fix 分支保留；见文末追加记录）。

## 追加记录：合并 fix 云台干扰防御（2026-12-24）

> 用户要求：把 `fix/gimbal-near-interference-tracking`（HEAD `f467b11`，
> 基线 `6b4ef8b`）合进本分支 `feat/geometry-calibration-and-hardening`
> （合并前 HEAD `0f52956`），**fix 分支继续保留**，不删除、不改动；
> `main` 与 `feature/raspberry-pi-integration` 亦不动。

### 合并方式与冲突
- 先建 PR #1（base=本分支，head=fix 分支）检查，GitHub 报告
  `mergeable_state=dirty`，故未强行 PR 合并，改为逐文件三方对照
  （基线 `6b4ef8b` / feat 版 / fix 版）手工合并后提交到本分支，
  PR #1 随后关闭并注明已手工合并、fix 分支保留。
- fix 相对基线改动 21 个文件；其中 feat 未动的文件直接取 fix 版
  （含新增 `backend/tracking/defense.py`、`tests/test_near_defense.py`）；
  `config.yaml`、`backend/main.py`、`README.md` 三方自动合并无冲突
  （配置同时保留标定段、`max_frame_age_s=0.25` 与四层防御参数、
  云台轴心 `center_y_m=-0.12` 两处同步；main 同时保留 token 认证与
  把 `gimbal` 传入 `TrackingService`）。
- 冲突文件 4 个，共 10 处，处理原则：两边功能都保留，参数取更保守者：
  1. `backend/tracking/models.py`（2 处）：`Observation` 同时保留协方差
     字段（feat）与局部距离/角度、低可信、允许起始字段（fix），两组
     校验都保留，`has_covariance` 属性保留。
  2. `backend/tracking/service.py`（3 处）：观测先按时间戳排序（feat）
     再过四层预过滤（fix）；构造观测同时填协方差（feat）与局部
     距离/角度（fix）。
  3. `backend/tracking/multi.py`（4 处）：
     - 配对：取更保守判据——同帧 A+B 距离严格 < fusion_radius
       （fix 双雷达互证）且协方差兼容（feat 马氏门限）才配对；
       已有航迹的融合聚类仍走 kalman 的协方差门限，不受影响。
     - `_explains`（feat 协方差重复轨抑制）与 `_update_initiation`
       （fix 多帧确认）都保留，并把 `_explains` 接入起始候选的
       重复检查，替代原固定半径检查。
     - 关联门控：保留 fix 硬新息上限/径向速度一致性/滑行上限，
       马氏门限改用每观测自身协方差（feat `base + R_obs`），
       不再用统一 `core._R()` 预计算。
     - 建轨：采用 fix 多帧确认（单雷达 5 帧、A+B 互证 3 帧），
       取代 feat 即时建轨；即时建轨的重复抑制逻辑已由上一条保留。
  4. `docs/DEPLOYMENT_AND_CALIBRATION.md`（1 处）：feat 标定流程保留
     为 §9，fix 云台干扰章节顺延为 §10（子节同步改号），README/
     DEVELOPMENT/USER_GUIDE/tracking 文档中的部署文档 §9 引用
     同步改为 §10。

### 合并后状态与待验证
- 本分支同时含：几何标定/协方差融合/时间戳/解析校验/token 认证/
  systemd 模板/标定工具（feat）+ 云台干扰四层防御（fix）。
- `fix/gimbal-near-interference-tracking` 分支保留未删、HEAD 未变
  （合并后已核对）；第 9 项「fix 分支未合并」自此关闭为
  「已手工合并进 feat 分支，fix 分支保留」。
- 静态自检：改动 Python 文件 `py_compile` 语法检查通过（不 import
  仓库代码）；**未运行测试**。合并后测试总数 = fix 记录 86 项 +
  feat 新增标定测试，确切数字待本地运行确认，文档中 86 项为
  fix 分支历史记录。
- 建议运行：`python -m unittest discover -s tests -v`（重点
  `test_near_defense`、`test_calibration`、`test_target_modes`、
  `test_tracking`），前端 `npm run check && npm run build`。
- 三项云台干扰实机验收仍待做（见部署文档 §10.3）：无人云台连续
  往返 2 分钟零确认航迹；人 3 m 云台自动跟随航迹不跳近场；
  人 5 m→1 m 航迹连续不被抢。供电欠压（第 8 项）未解决前，
  验收与标定数据可信度受限。

## 2026-12-24 增补：前端跟踪算法切换按键

- 需求：前端加一个按键，可在跟踪算法 B（位置 CV-Kalman）与
  D（径向速度辅助 CV-EKF）之间切换，无需改配置或发 curl。
- 实现位置：`frontend/src/Monitor.tsx` 底部控制栏「目标」模式
  选择旁新增「算法」按键，显示当前算法（B（位置）/
  D（径向速度）），数据来自 `/api/status` 的
  `tracking.algorithm`（2 秒轮询刷新，WebSocket 快照兜底）；
  点击调用新增的 `frontend/src/api.ts` 中
  `setTrackingAlgorithm()`，即既有后端
  `POST /api/tracking/algorithm`（body `{"algorithm":"B"|"D"}`）。
  切换期间按键随全局 busy 状态禁用防重复点击；失败时在界面
  通知条显示「算法切换失败：…」，成功时提示已切换到的算法。
  后端 status 本已返回 `algorithm` 字段，未改后端。
- 注意：这是运行时切换，服务重启后恢复 `config.yaml` 中
  `tracking.algorithm` 的配置值；想长期用 D 仍需改配置。
  D 依赖 `tracking.radial_speed.enabled: true`，关闭时退化为 B。
- 验证：改动文件做 TypeScript 语法级检查；未在本次环境运行
  完整前端构建，树莓派更新后需 `cd frontend && npm run build`
  并刷新页面确认按键显示与切换效果。


## 增补：前端云台方向测试模块（2026-12-24）

- 需求：现场云台疑似逆着人转，雷达坐标与预测已验证正确，嫌疑为 `config.yaml` 的 `gimbal.direction` 符号；需要在前端直接测试 direction 是否正确。
- 实现：`frontend/src/Monitor.tsx` 底部控制栏上方新增「云台方向测试」模块（左转 -30°/回中 0°/右转 +30°/停止/恢复自动跟随），`frontend/src/api.ts` 新增 `aimGimbal()`/`stopGimbal()` 调用既有 `POST /api/gimbal/aim`（hold_ms=5000）与 `POST /api/gimbal/stop`，恢复跟随走既有 `POST /api/gimbal/follow`；`backend/gimbal_service.py` 的 status 新增 `direction` 字段，前端同时显示 direction、target_bearing_deg、travel_deg。
- 判定方法：点「右转 +30°」后云台应朝装置右侧转（方位角正值=装置右侧，舵机行程=135+direction×方位角）；若朝左侧转，说明 direction 符号反了，把 `config.yaml` 的 `gimbal.direction` 改为相反值并重启服务。手动瞄准会自动暂停自动跟随，测完点「恢复自动跟随」。

## 增补：direction 实测结论与前端布局优化（2026-12-24）

- direction 判定结果：用户用云台方向测试模块实测确认，
  `config.yaml` 的 `gimbal.direction = -1` 时云台转向正确，
  此前云台逆着人转即 direction 符号问题，现已解决。
- 问题：加入算法切换按键与云台方向测试模块后，整个前端
  界面比例糟糕。根源包括根字号随视口宽度涨到 26px、
  底部控制栏固定 10vh 高且内容不换行、云台测试模块长期
  占一整行高度挤压主监控区。
- 优化（只改布局/样式与 JSX 分组，不改功能与接口调用）：
  根字号改为 clamp(14px, 0.92vw, 18px)，间距与标题层级
  收紧；主监控区保持雷达图跨两行、摄像头与目标数据右列
  的比例并占主要面积；底部控制栏改为自动高度、可换行，
  按「设备状态 / 跟踪设置（自动联动、目标模式、算法）/
  记录操作（抓拍、记录）」三组分组，组间分隔线，按钮
  高度与最小宽度统一；「云台方向测试」改为可折叠次要
  面板，默认收起为一行（折叠按键 + direction/方位角/
  行程摘要），展开后才显示瞄准按键与判定说明；导航按键
  改为最小宽度而非视口宽度比例；窄屏下分组分隔线去除、
  摘要可换行，避免重叠与溢出。视觉风格与配色不变。
- 验证：本地复制前端到临时目录跑通完整 `npm run build`
  （含 tsc 类型检查与 vite 打包）；未做浏览器视觉渲染验证，
  实际比例效果以树莓派页面为准。
  树莓派更新只需拉取后 `cd frontend && npm run build`
  并刷新页面，本次只改前端，不用重启后端服务。

## 增补：引导与自动标定向导界面（2026-12-24）

- 需求：基于现有标定脚本与流程（tools/calibrate_geometry.py + 录制接口 +
  手册 §9），新做一个引导与自动标定界面，避免手工记时间戳、拼 CSV、
  粘贴 YAML 出错。
- 实现：前端新增「标定向导」页（/calibration，frontend/src/Calibration.tsx，
  App.tsx 导航/路由，style.css 向导样式，保持布局优化后的比例规范）：
  五步向导（前置检查含一键关跟随与 direction 显示、真值点规划含 SVG
  俯视图与增删改、逐点采集含倒计时自动完成/跳过/重采、计算拟合、
  结果与应用）。后端新增 backend/calibration.py 与接口
  GET /api/calibration/now（后端时钟时间戳）、POST/GET
  /api/calibration/points（点位窗口存会话目录 calibration_points.json，
  刷新可恢复）、POST /api/calibration/run（服务端复用离线工具拟合，
  120 s 超时，返回五参数/残差/留出 A/B 中位数与 P90/验收判定）、
  POST /api/calibration/apply（文本级替换 geometry.calibration 段，
  保留其他配置与注释，写入前带时间戳备份，未达验收线需 force 二次
  确认，写入后校验几何配置可解析）。工具 calibrate() 报告新增
  holdout_ab_p90_m。接口均在 /api/ 下，受可选 token 鉴权覆盖；
  session_id/点位/参数均做校验，防路径穿越。
- 前置检查采用「全部勾选才能继续」的硬门槛（含供电欠压手动确认，
  前端无法直接执行 vcgencmd）。
- 验证：后端 py_compile 通过；合成数据（已知五参数 + 噪声、14 点）
  在临时目录跑通 run/apply 逻辑，参数恢复误差 tx/ty 约 1 mm、yaw 约
  0.02°，留出 A/B 中位数约 0.4 cm，验收判定、配置写入、备份、
  enabled 生效均正确；前端完整 npm run build（含 tsc）通过。
  未实机验证：真实雷达采集、向导全流程、写入后重启效果待树莓派实测。
- 树莓派更新：git pull 后 cd frontend && npm run build，并重启后端服务
  （新增后端接口与 /calibration 路由）。

## 晚间补充：标定算法审查与向导界面优化（2026-12-24）

本段是在 `feat/geometry-calibration-and-hardening` 上继续标定任务时的独立审查记录；
不改动前文历史结论。晚间已实际运行测试（`Ran 102 tests OK`），前文“测试未运行”是早先状态。

### A. 算法审查发现

1. **验收只看 A/B 互差不够（高风险）**：两台雷达可以一起共享同一个全局偏差而 A/B 投影差很小。原 `run_calibration` 只检查 `holdout_ab_median_m<.15`、`holdout_ab_p90_m<.25`，未检查留出点到真值的绝对误差，可能“互相一致但都错”。离线工具现已新增 `holdout_error_p90_m`；向导结果页现在**同时要求**：绝对留出误差中位<10 cm、P90<20 cm；A/B 中位<15 cm、P90<25 cm；至少2个同时有 A/B 的留出对。满足才标“全部验收通过”，否则写入必须二次确认。注意：**后端 `/api/calibration/run` 的 `acceptance` 字段仍是旧 A/B 逻辑**（前端另做严格审查）；合并前应把后端 acceptance 同步为同一规则。
2. **apply 接口信任客户端报告（高风险，未改）**：`POST /api/calibration/apply` 接收整个 `report` 并读取客户端提供的 `acceptance.accepted`，只检查数值范围；有权限的客户端可伪造“已验收”报告或参数。建议后续改为服务端保存 `/run` 结果并用不可猜 `report_id` 应用，服务端重算验收，不接受客户端 acceptance。当前向导不是安全边界，部署仍需可信局域网/token。
3. **多目标/鬼影混入局部坐标中位（已改工具）**：原 `robust_median` 先对全部点取分量中位再按0.5m筛选；两个相近大小的簇（操作者+第二人/反射）会让中位落在两簇之间的空区。现在选“0.35m 邻域内样本最多的种子”，再对该簇取中位；`min_samples` 改为要求**主簇内点数**达标，不再仅看原始总数。向导用的服务端复用同一工具逻辑。
4. **LM 无参数边界（已改工具）**：原 fit 可给出 range_scale<0、bias 或 yaw 越界，到写配置时才失败。现 `fit_radar` 在每步把候选投影到与 `geometry._calibration` 相同的物理边界（tx/ty ±2m、yaw±180、scale .5..1.5、bias±1m），仍用 Huber 稳健重加权。
5. **可观测性/参数物理合理性无提示（已改工具/UI）**：新增列归一化 Jacobian 条件数（参数共线/病态提示）、相对名义 yaw/位置/scale/bias 偏移过大警告、残差过大警告、样本簇数。结果页显示条件数与警告，警告不阻断计算但要求人工复核。条件数大/点位近共线/只在一个距离环时，五参数（尤其 scale+bias）容易过拟合，应补点而非盲写。
6. **重叠时间窗归属不确定（工具已拒）**：工具 `load_points` 现在拒绝重叠 `start_ns/end_ns` 窗口（同一帧不能同时归两点）；`collect_observations` 仍取首个匹配窗口。Web `/api/calibration/points` 保存阶段仍只做坐标校验，真正计算时由工具拒绝重叠窗口；建议后续保存也提前提示。计算结果要求会话已停止（前端已禁止计算中发现录制，旧后端仅工具读取当前文件；不要在录制中 apply）。
7. **边界**：仍为每雷达独立5参数模型，不使用跨雷达联合优化/时间同步；`range_scale/range_bias` 为经验线性修正，标定只在安装不动、固定架、供电稳定时有效。A/B互证阈值/绝对误差阈值是初始工程值，必须用真实多点/多距离数据确认。建议至少12点覆盖不同距离/角度；保留原始录制与可复现报告。

### B. 向导界面/状态流优化（`frontend/src/Calibration.tsx` + `style.css`）

- 重做视觉层级：标题/当前生效几何卡、5步步骤条、卡片式内容、检查项、计划地图网格与图例、会话进度条、指标卡、结果/警告块、响应式表格/窄屏布局。当前步骤高亮，未满足前置条件的步骤禁用；采集进行中禁止跳步/回规划。所有按钮逻辑在原 API 上，无需改后端。
- **刷新恢复计时**：旧版刷新后采集中点失去定时器，永远停在 collecting。现以点位 `start_ns + durationS` 与后端 `/calibration/now` 计算剩余时间；刷新后继续倒计时，已超时则用原截止时间收尾并持久化。支持“提前完成”“取消本次”（取消重取起点，不写结束窗）。
- **状态持久化**：报告、`recording`、applied 写入 localStorage；刷新步骤4不再丢结果。会话点窗仍落盘 `calibration_points.json`。
- **锁定计划/防误操作**：开始录制后锁定点位坐标/删除/恢复推荐/跳过（注：跳过为采集状态动作仍可用；计划锁定是防止已采窗口与坐标错配）。开始点要求正在录制；停止录制后不允许给旧会话新增窗口，提示需新会话/重算已有点。重置向导会先停止服务端录制并清定时器，避免后台录制遗留。
- **至少8个已完成点**才允许进入计算/下一步（4点模型数值上可拟合但无留出验证，不能验收）；写入按钮对未通过严格验收结果标红二次确认；显示当前几何标定版本/是否启用/残差，报告显示绝对误差+AB误差及限值、总残差、逐雷达参数/残差Max/σr/σθ/条件数/用点、警告列表、备份与重启提示。
- **输入校验**：界面即时检查坐标范围（X±6m,Y-1..8m）、唯一点编号、8..64点；保存失败不再静默吞掉，提示消息。仍保留推荐14点阵（y=1..4m）。

### C. 验证与变更记录

- `tools/calibrate_geometry.py`：主簇稳健中位、主簇样本门槛、窗口重叠拒绝、参数边界、条件数/警告、绝对误差 P90/AB留出对数、YAML/CLI输出新增指标（跳过缺失字段以兼容旧报告）。
- `tests/test_calibration.py` 扩展合成报告检查；新增 `tests/test_calibration_audit.py`（双簇中位不落空区、重叠窗口拒绝、主簇 inlier 门槛、LM物理边界）。全量 **102 tests OK**（2.3s）；`npm run check`、`npm run build`通过。
- 文档：`docs/DEPLOYMENT_AND_CALIBRATION.md` §9.6/9.7更新界面/审查；README/DEVELOPMENT如追加见对应分支增量。
- 未提交的工作区原改动 `gimbal.direction: -1` 保持原样（用户现场标定值，不属于本次 UI/算法代码改动）。

- **晚间追加（列表滚动修复）**：标定页整体改为 `main.calibration{display:flex;flex-direction:column;min-height:0;overflow:hidden}`，活动 `.cal-card{flex:1;min-height:0;overflow-y:auto}`（覆盖全局 `section{overflow:hidden}` 裁切）；`.cal-table-wrap{overflow:auto;max-height:min(52vh,31rem)}` + 粘滞 `thead th`，`.cal-collect{overflow-y:auto;max-height:min(48vh,31rem)}`，窄屏用更小高度；当前/采集中列表项 `scrollIntoView` 自动可见；全局底部操作栏在卡片内粘滞。修复真值点规划表与逐点采集列表在桌面/窄屏无法滚动查看。前端重建资源 `index-BCjDeA8Z.js`/`index-DTni2K_b.css`/`Calibration-B3jWbsBk.js`；`npm run check`/`build`通过，102 tests OK。
