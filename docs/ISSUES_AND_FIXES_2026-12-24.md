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
- [ ] fix 分支三项云台干扰验收（合并决策后）。
