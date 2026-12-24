# RadarSense 硬件在环调试日志

> 日期：2026-12-21（Asia/Shanghai）。本文件记录**现场真实硬件**调试中实际遇到的问题、证据、处理与未决项，不等同于完成全部标定。安装/验收步骤仍以 [DEPLOYMENT_AND_CALIBRATION.md](./DEPLOYMENT_AND_CALIBRATION.md) 为准；接口/算法细节见 [gimbal_serial.md](./gimbal_serial.md)、[tracking.md](./tracking.md)。

## 0. 当天设备和软件环境

- 树莓派 5 / Debian 12 ARM64；仓库 `/home/wook/RadarSense`，分支 `feature/raspberry-pi-integration`。
- 实际 venv Python 3.13.5、Node v20.19.2；后端 `127.0.0.1:8100` / `192.168.137.191:8100`。
- 3 个 USB 串口均为 CH340（`1a86:7523`，`ch341`，无唯一序列号）：A 雷达、B 雷达、云台 MCU 各一个。H65 相机由 `/dev/v4l/by-id/usb-H65_USB_CAMERA_H65_USB_CAMERA-video-index0` 提供 video0/1。
- 项目**没有开机自启的 systemd 服务**；树莓派重启后需重新执行 `setsid -f bash start.sh >/tmp/radarsense-eval.log 2>&1 </dev/null` 并检查 `/api/health`（本轮多次重启后均由人工重启后端）。
- 当天实际服务 PID 变更：`1978`（约12:04启动）→ Pi重启 → `4819`（约12:10启动）→ `30908`（12:55新版本）→ `33128`（约12:56最终验证版本）。PID只是本次日志证据，不是配置。

## 1. 硬件问题记录（按发现顺序）

### P0 树莓派供电欠压与重启

- **证据**：`vcgencmd get_throttled` 在带双雷达+H65+云台运行时返回 **`0x50000`**。bit16=自启动以来发生过欠压（under-voltage has occurred），bit18=发生过节流（throttling has occurred）；bit0/1等当前位为0，不代表没发生过。`dmesg --time-format iso | grep -i undervoltage` 出现多次 `hwmon hwmon3: Undervoltage detected!`，记录到的时间包括 `12:08:44.804451`、`12:10:25.608965`、`12:10:47.786112`。
- **伴随现象**：约12:00–12:06期间多次 SSH 在命令执行中断开、`ping`失败、8100端口拒绝连接；Pi恢复后 `uptime` 很小，确认是整机重启而非仅后端退出。重启后服务不会自动恢复。12:50、12:55检查时系统连续运行41/46分钟，其间未再重启，但 `get_throttled` 的历史位仍为 `0x50000`，说明历史欠压告警仍被锁存。
- **影响**：重启会中断采集、跟踪和云台自动跟随；欠压也可能导致 USB/串口/相机瞬时异常，不能把“掉线/不联动”全归因于软件或下位机。
- **处理建议（未完成，属现场供电改造）**：使用足额树莓派5电源（官方5V/5A或等效）与短粗USB-C线；舵机用独立5–6V电源并与树莓派/MCU共地，舵机大电流不要经过Pi GPIO或细USB线；上电后空载/满载分别检查 `vcgencmd get_throttled` 应无欠压/节流位、`dmesg`无新Undervoltage，再跑长时自动跟随。**供电未稳定前不要无人值守运行自动跟随。**

### P1 CH340/ttyUSB 编号重启后变化、by-id 不唯一标识云台

- **证据**：`/dev/serial/by-id/` 只剩 `usb-1a86_USB_Serial-if00-port0`（CH340无唯一序列号），一次启动时指向 ttyUSB2（实际是雷达B），后续启动变为指向 ttyUSB0（此时是云台）；`/dev/serial/by-path` 才稳定区分物理USB口。
- **处理**：`config.yaml` 的雷达A/B用 by-path；云台 `port:auto`，`serial_detect` 排除 `radars[*].port` 对应的实际节点，剩余唯一物理USB才自动选。不能仅凭 by-id 判断“哪个是云台”，也不要在重启前后盲信 ttyUSB编号。
- **当前核对**：最后一次核对 by-path 为 `platform-xhci-hcd.0-usb-0:2:1.0-port0 -> ttyUSB1`（A）、`platform-xhci-hcd.1-usb-0:2:1.0-port0 -> ttyUSB2`（B）；by-id→ttyUSB0为云台（`/api/status` gimbal connected、STOP/PAN_SET 有正确ACK）。若更换USB口或开机顺序变化，用 `/api/gimbal/ports` 与 `/api/status` 重新核对。

### P2 下位机控制链路验证（区分Pi软件与MCU）

- **现象（用户最初反馈）**：舵机没有联动；下位机舵机控制部分已在 MATLAB 验证成功。
- **实测**：对当时自动选中的 `/dev/ttyUSB0` 发 `POST /api/gimbal/stop` → `acks_ok`增加，`last_ack={ok:true,acked_type:2,status:0,applied_angle_cdeg:13500,applied_travel_deg:135.0,latency_ms≈12.5}`。随后 `POST /api/gimbal/aim {"bearing_deg":0,"hold_ms":600}` → 连续 PAN_SET 6帧左右、ACK全部ok，`status=0`、applied135.00°、0超时/0协议错误；后续20个PAN_SET全部ACK（约10–12ms/条）。说明 Pi 的串口打开、115200波特率、CRC16、PAN_SET/STOP/ACK协议和所选端口对MCU都正确，**下位机不是“不响应”**。
- **根因（Pi侧软件）**：当时后端只有手动 `/api/gimbal/aim`，`TrackingService` 的结果从未被送入 `GimbalService`，缺少自动桥接。已新增独立线程 `backend/gimbal_follow.py`（详见下一节/`gimbal_serial.md` §5.1），默认 `tracking.gimbal_follow.enabled:true`。
- **真实跟随验收**：打开桥接后 `gimbal_follow.state=active`，`last_bearing_deg` 随track预测变化，`GimbalService` 以10Hz发带TTL的PAN_SET且 `frames_sent==acks_ok`（2026-12-21曾累计观察到2170/2170、后18528/18528且0超时/0协议错误）。`POST /api/gimbal/follow {"enabled":false}` 后 `last_command=stop`、随后 `frames_sent` 冻结（0.8s/1s观察不增长）、ACK ok；重新 `{"enabled":true}` 后恢复 active/发送。手动 aim/stop 也会暂停自动跟随，重新POST follow true恢复。

### P3 自动跟随残留抖动与显示（用户第8轮反馈，已处理一部分）

- 现场反馈：AB成功融合后云台/融合位置仍会抖动。代码审计发现并已实测抓到同雷达多槽重复观测：旧版一次更新出现过 `used_radars=['A','A']`、`used_measurements=2`，把同一雷达的两个槽（可能是同一人的重复反射或旧槽鬼影）等权平均，`R_eff=R/m` 人为变大且目标点会被拉偏；切到单雷达/双雷达更新交替时增益突变。另有 `TrackingService` 10Hz取数窗口与雷达约11.24Hz帧周期不整除、每步可有0/1/2个雷达观测参与，以及桥接20Hz直接使用含速度估计噪声的0.18s预测点→PWM每10ms重新限速跟踪，导致小幅来回。
- 处理：B/D每次融合**每雷达最多一个观测**；初始化优先双雷达互证；桥接增加方位低通/死区/大跳重置（见下一节）；桥接在无有效目标/过期时清目标停发。
- **12:57–12:58真机补测**：连续采样8s、81个tracking更新**全部 `used_radars`同时含A+B、`used_measurements=2`**（single模式，`tracks=[]`），说明新版A+B真实融合已发生且没有A+A重复。target position x≈0.033–0.062m,y≈0.117–0.134m，方位raw由约17.8°→13.9°→21.6°（目标本身在动）。raw方位一阶差分RMS=0.528°/更新、max=1.692°；桥接平滑输出（`last_bearing_deg`）RMS=0.464°/max=1.187°（RMS约降12%，峰值约降30%）；同期 `travel_deg` 差分RMS=0.495°。该段不是纯噪声/受控摆动实验，不能把RMS下降当成“抖动已清零”，但证明平滑在真实A+B数据生效且镜头仍跟随目标运动。仍需按P4确认几何一致，并用静止站立/匀速移动分段和更高频采样评估残余抖动/滞后；如仍有抖动可调 `measurement_std_m/process_accel_std_m_s2/smoothing_alpha` 并保留原始数据。

### P4 同一目标A/B投影位置不一致（未闭环，需几何/安装标定）

- **实测样本（2026-12-21约12:11）**：某段A、B各自 `target_count=1`，A局部约 `(-1.256,0.861)m` → 全局约 `(-0.828,1.413)m`；B局部约 `(1.179,0.929)m` → 全局约 `(+0.727,1.431)m`；投影后两者相差约 **1.55m**，且位于左右两侧。tracker因此不能把它们关联为同一目标（`fusion_radius_m=0.35m`），旧版只能选其中一个（采样中 `used_radars`只有`['A']`或`['B']`，从未在这一段得到A+B）。
- **含义**：这不是简单“前端没画融合点”，而是这两组观测在当前名义几何/实际摆放/反射条件下不满足同一目标位置一致性。可能原因包括实际雷达偏航/中心距与MATLAB推荐名义值不一致、两路并非看到同一人（分别看到左右两侧不同反射/多人）、或同一人/风扇等的多径。**不能靠把 `fusion_radius_m` 任意放大来掩盖**。
- **下一步**：按部署文档量测/校正安装几何；把一个明确目标放在两雷达真实交叠区，要求两路投影差≤350mm，再核对 `used_radars==['A','B']` 和前端“融合 A+B”。该问题未解决前，AB融合抖动/准确性的最终现场验收也不完整。

## 2. 2026-12-21 后续三个跟踪问题与处理

### 问题1：会同时识别多个目标；旧逻辑到底以融合还是“准确目标”为准？

- **旧行为审计**：`CVKalmanTracker`/`RadialSpeedCVKalman` 只有一个主航迹（单状态向量），并非真正的多目标分类输出；旧初始化在所有原始观测中只取离固定 `init_focus_m=(0,3)m` 最近的一个种子，再把350mm内的**所有**观测（包括同一雷达的多个slot）等权平均；旧更新取马氏距离最小的通过门限观测，再同样把350mm内所有观测纳入均值。所以旧版既不是“对多个航迹择优”，也不是“只取最可靠单个点”，而可能把同一雷达的鬼影/多槽点混进均值；多目标时只是“离预测最近的那一组”，没有明确的可信度/双雷达优先策略。
- **本轮策略（默认 `target_mode: single`）**：
  1. 每次融合**同一雷达最多贡献一个观测**（种子优先，其他雷达只取距种子最近且在 `fusion_radius_m=0.35m` 内的一个候选）；不再出现 `A+A` 平均。
  2. 初始化/重捕候选按 `prefer_dual_radar:true` 优先选择**A+B两路都有的双雷达互证簇**，同等支持度才用 `init_focus_m` 最近；单雷达只能作为没有双雷达候选时的回退。这回答了“以哪个为准”：**先以双雷达一致的融合目标为准，其次才以预测/初始化焦点的较可信单路目标为准；不会把同一雷达多槽算成融合。**
  3. 锁定后按预测位置马氏门限连续跟踪，不因slot编号变化换航迹；不使用B1/B2作为身份。
  4. 单目标模式不输出多条紫色航迹，也不自动把多个人都当主目标；默认只维护一个主航迹，其余雷达原始点仍只作为原始点显示，不参与主航迹。
- **新增多目标模式（可选、实验）**：`config.yaml` `tracking.target_mode: single|multi`、`max_tracks:3`；运行时 `POST /api/tracking/mode {"mode":"single"|"multi"}`（不写回配置，切换重建航迹，返回 `target_mode`；未知/不支持的组合422）。多目标模式新增 `backend/tracking/multi.py`：为所选B/D算法建多个独立CV航迹，逐雷达用“一个观测对一条航迹”的贪心最近邻关联，马氏门限内分配；未解释的观测优先按A+B配对生成新航迹，与已有航迹350mm内重复的同一雷达slot不重复建航迹；`TrackResult.tracks` 返回全部已确认航迹（每个带稳定 `track_id`），顶层仍为primary。旧主航迹失去观测只处于coasting而另一条航迹正在被测量时，primary立即交给在测航迹（不再让云台指着旧滑行点）。**限制：这是GNN式轻量多目标实验实现，非JPDA/MHT；交叉、遮挡、相距<350mm或持续鬼影仍可能串号/合并，默认不启用，生产先用single。** 前端底栏已加“目标 单目标/多目标”下拉（实时模式可用）；多目标时紫色菱形会按 `latest.tracks` 画多个并标 `#track_id`。
- **不能做的承诺**：LD2450上送字段只有坐标/速度等，没有“人/静物置信度/身份ID”；单雷达持续报一个静止鬼影时，纯雷达无法百分百判断谁是真人。单目标模式策略是几何/双雷达一致性优先+连续跟踪；若现场仍出现这种持续鬼影，应使用多目标模式观察所有航迹后排查安装/反射，或后续增加人工点选/相机确认锁定，不能靠盲调低门限解决。

### 问题2：先识别人物B1，人物运动/换位成B2后融合位置仍停在旧B1，摄像头还指B1；A/B切换也出现

- **根因**：LD2450的slot编号只是每帧槽位编号，会随目标移动/重捕/多人变化，不能当身份。旧B/D虽然没存slot，但只有旧预测位置附近通过马氏门的观测被接受；当人快速换槽/换到另一位置，新位置超出旧门的观测被拒绝，旧航迹只能coasting，继续外推旧B1位置（最长 `max_missed_frames=10` 帧≈1s）；旧初始化还把其他槽/雷达点混入均值，越混越偏。A/B切换本质相同：哪一路/哪个slot被旧门拒绝或混入旧簇，旧状态就停在先前位置；并不存在真正持久的目标身份。
- **本轮处理**：位置而非slot为连续性依据；每次每雷达最多一个观测；默认 `reacquire_after_missed_frames:3`（10Hz下约0.3s）——当连续3个update有观测但全部在旧位置门限外时，丢弃旧速度/旧状态，按上述“优先双雷达互证、其次焦点/最近”的 `_initial_cluster` 立即在新位置重捕，`reinitialized=true`、`details.reacquired=true`、`details.reacquire_missed_frames=3`。不再等满10帧。若目标只是缓慢移动且新位置仍通过旧门限，则照常连续更新（slot名变化完全不影响）；连续观测不到（无原始目标）时仍按旧规则coasting到10帧后lost。`reacquire_after_missed_frames:0`保留旧行为供对照。多目标模式old primary coasting时交给在测航迹（见问题1）。
- **剩余限制**：若旧B1鬼影仍被雷达连续实测（missed不增加、旧门限仍接受），纯位置策略会继续锁定它，无法仅凭LD2450判断B2才是那个“人”。这不是slot逻辑能自动判断的；建议先校准几何/换安装位置、查看`used_radars/slot`与多目标模式；需要时后续加人工选择/相机目标一致性。文档不把此情形宣称为已完全解决。

### 问题3：AB成功融合后抖动

- 见 P3：根因不是“AB融合本身越多越准”而是**同雷达多槽重复平均 + 0/1/2路观测交替的增益/权重 + 预测速度噪声经20Hz桥接放大到舵机**；另有P4几何不一致时融合失败/在两者间选择的风险。
- 本轮处理：
  1. 单目标组合/融合每次每雷达≤1观测；`used_measurements`最多2（A+B），不会再出现A+A；初始化优先A+B稳定来源；丢目标3帧重捕，避免旧速度驱动预测乱跳。
  2. `tracking.gimbal_follow` 新增 `smoothing_alpha:0.35`（方位一阶低通，0.05..1，1为关闭）、`deadband_deg:0.5`（输出差≤0.5°时保持上次方位并仍刷新租约）、`reset_jump_deg:30.0`（重捕/大角度跳变>30°时直接重置滤波，避免慢扫）。桥接状态新增 `last_raw_bearing_deg`、`smoothing_alpha/deadband_deg/reset_jump_deg`，可比较原始与平滑后方位。目标丢失/过期/云台离线/暂停时清平滑状态，恢复后首帧直接采用新方位。
  3. 未改B/D的Kalman门限/过程噪声标定，也未用“调大融合半径”掩盖P4；若消除重复/平滑后仍有抖动，应现场用 `used_radars/used_measurements/missed_frames/reinitialized`、`last_raw_bearing_deg vs last_bearing_deg` 与 `travel_deg` 录一段A+B数据再调 `measurement_std_m/process_accel_std_m_s2/smoothing_alpha`，不能凭感觉改。
- 自动测试：新增 `tests/test_follow_smoothing.py`（低通、死区、大跳重置、丢失后重置、配置校验）、`tests/test_target_modes.py`（单/多目标、同雷达重复不建二轨、槽位改名保持ID、变位置3帧重捕、多目标主航迹交接、运行时切换）等；全部通过（数量见README/最终状态）。

## 3. 本轮最终代码/实机状态记录

- 2026-12-21约12:56以新代码重启后端，`/api/health` `pid=33128`；`/api/status`：雷达A/B connected、约11.2Hz，H65 connected，gimbal connected `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`；`tracking.algorithm=B, target_mode=single, state=running`；一次快照 `latest.used_radars=['B'],used_measurements=1`，`gimbal_follow.state=active,enabled=true`，`gimbal.frames_sent=46,acks_ok=46,ack_timeouts=0,protocol_errors=0`；`gimbal_follow.last_raw_bearing_deg=-36.4404,last_bearing_deg=-36.2351`（平滑输出）。之后数字会持续增长，不应当作固定值。**12:57–12:58补测**：连续8s、81个更新全部 `used_radars`含A+B、`used_measurements=2`、`tracks=[]`，follow持续active，Gimbal累计995→1010帧且 `acks_ok==frames_sent`、0超时/0协议错误；详见上文P3。
- 运行时API实测 `POST /api/tracking/mode {"mode":"multi"}` → `target_mode=multi,state=running,latest.tracks`非空（当时现场只有1条主航迹，`track_count=1`）；切回 `single` → `target_mode=single,latest.tracks=[]`、主结果仍正常；期间 `gimbal_follow` 自动恢复active、`frames_sent==acks_ok`继续增长。说明模式切换不杀死服务/桥接；切换会清空当前航迹重新初始化，现场切换瞬间摄像头可能短暂停止/重新指向。
- 最新前端 `npm run check`、`npm run build` 通过，新资源带hash；浏览器必须刷新加载新dist。底栏“自动联动”开关已接线（调用 `/api/gimbal/follow`），旁边“目标 单目标/多目标”下拉调用 `/api/tracking/mode`；这与上一版文档“按钮未接线”不同，旧记录仅作历史。
- **仍未闭环**：P0供电欠压（硬件改造）；P4的正式几何标定/误差量化（虽12:57–12:58补测已观察到同一目标A+B同时进入融合，说明不能仅凭早先一次1.55m差断言当前总是失败，但安装/偏航/中心距仍未按标定表完成）；持续鬼影的单目标身份歧义（需要多目标观察/人工确认/相机）；完整PWM/限位/TTL/速度/相机标定。此日志随每次现场调试追加，不删除旧证据。

## 4. 下次上电现场检查建议顺序

1. 检查供电告警（`vcgencmd get_throttled`、`dmesg | grep -i undervoltage`），必要时先换电源/舵机独立供电；确认后端 `/api/health` 正常、不必依赖重启后的旧PID。
2. `/api/gimbal/ports` 与 `/api/status` 核对A/B/云台实际串口节点（ttyUSB编号会变）。确认gimbal connected且ACK正常。
3. 核对几何：同一目标在两雷达真实交叠区，看 `/api/radar/latest` A/B全局点差是否≤350mm；否则先调安装/几何，再看 `used_radars` 是否出现A+B。
4. 默认 `target_mode=single` 做人物从近到远/从A区到B区/B1槽变B2槽的连续运动测试：观察候选是否持续锁定、何时出现 `reinitialized/details.reacquired`、镜头是否及时跟随；记录意外B1→B2切换的原始帧。
5. 有需要时底栏切多目标或POST mode multi，看 `latest.tracks` 的 `track_id` 是否稳定，比较后再切回single。多目标为实验模式，不作为默认自动舵机依据。
6. 自动联动测试用短租约/安全角度：先 `POST /api/gimbal/follow {"enabled":false}` 验证STOP和计数冻结，再恢复true；观察 `last_raw_bearing_deg→last_bearing_deg→travel_deg/acks`；结束后按现场安全决定是否暂停。

## 5. 2026-12-21 第9轮（点选跟踪目标/自动最大变化）实机与测试记录

- **需求/现象**：此前前端原始A/B点只能本地点选高亮，不能决定后端主航迹；希望点选要跟踪的目标，选定目标消失后尽量跟随邻近目标；未选时优先跟踪“变化幅度最大”的目标；紫菱形/图例文字应由“融合位置”改为“当前跟踪目标”，但不能丢掉融合来源/量测信息。
- **实现要点**：`SingleTargetTracker`在默认single内部维护最多`max_tracks:3`候选B/D轨并只暴露primary；`MultiTargetTracker.select_target/clear_selection`+`tracking.selection`配置+`POST /api/tracking/select|clear_selection`+WS/status `target_selection`；前端点击原始A/B点或表格行选择、标题旁显示选择状态/“清除选择”、紫菱形文案`当前跟踪目标 [ #id ] · A+B融合|单雷达`/候选同理、tooltip保留融合来源/量测/算法/预测等；未选时按1.5s滤波位置最大两两位移（motion_amplitude_m）优先，速度早启动/并列，0.05m滞回；手动目标消失grace2帧后回退到最近tracking邻居。详见`docs/tracking.md`§8、`DEVELOPMENT.md`第9轮增量、`USER_GUIDE.md`§6。
- **新代码实机（约13:20，`/api/health pid=53188`）**：雷达A/B connected约11.2Hz、H65相机connected、云台connected，`tracking state=running algorithm=B target_mode=single`；现场原始A目标约`(0.113,0.091)m`、B目标约`(-0.048,0.185)m`（不同时刻两次快照），auto时 `target_selection={mode:auto,selected_track_id:2,selected_motion_amplitude_m:0.0396→0.0751,motion_window_s:1.5,switch_margin_m:0.05,grace_frames:2}`，`latest.status=tracking,x≈-0.030,y≈0.178,used_radars=['B']`，`latest.tracks=[]`且`details.track_count=2`（内部两候选，前端只画一个主目标）。
- **点选/清除实机**：`POST /api/tracking/select {"x_m":0.113,"y_m":0.091}`（从当前原始A点取全局坐标）→`mode=manual,selected_track_id=1,anchor≈(0.088,0.110)`（anchor立即贴近所选内部航迹）；0.5s后`latest.x_m≈0.1025,y≈0.0909,used_radars=['A'],used_measurements=1`；`gimbal_follow.state=active`且frames/acks持续增加（此前该次重启后48/48，0超时/0协议错误），确认云台follow的是新选中的A目标而不是旧主。`POST /api/tracking/clear_selection`→`mode=auto`，0.5s后继续auto跟踪（当时A目标运动幅度仍最大，selected_track_id=1，latest≈(0.088,0.102)m），镜头/follow保持active。接口返回200；无硬件异常新增，但 `vcgencmd get_throttled`仍为历史0x50000（截至13:18 uptime约1:10、未再重启），供电改造仍未完成。
- **自动化**：新增`tests/test_target_selection.py`8项，全部 **86项通过**（约0.94s）；含auto选最大幅度/动态切换、manual最近目标、选右侧1.0m目标消失grace2帧后回退到0.45m中目标而非-1.0m、clear回auto、multi primary选择且全轨仍返回、服务选择API/跨single↔multi保留anchor/自定义算法拒绝。`npm run check`、`npm run build`通过，新前端资源`index-BfK4vVRq.js`/`index-DPbrOTgg.css`。**限制**：邻近回退是启发式，不识别身份；交叉、贴近、持续鬼影仍可能错跟；现场需多目标反复测试并保留手动清除能力。
- **第9轮最新硬件异常（13:20，新增，需现场处理）**：在上面手动选择/follow验证时云台仍active；随后发现 dmesg 在12:54:17、12:54:45、12:54:57、12:58:47、12:59:41、13:01:26、13:17:36、13:18:20 多次记录 `Undervoltage detected!`（电压约8–30s后normalised但反复），与P0供电问题一致、比早先记录更频繁。**云台CH340（USB 1-1 / ttyUSB0）在13:12:29 `USB disconnect`，15s后13:12:44重新枚举；13:20:00.557再次 `USB disconnect`/`failed to send control message: -19`，之后 /dev/ttyUSB0消失，/dev/serial/by-id只剩指向ttyUSB2（雷达B）**。`/api/gimbal/status`：state=disconnected,port=null,error=没有可用USB串口候选,last_disconnect_reason=`gimbal serial device disappeared: /dev/ttyUSB0 (No such file or directory)`；最后成功ACK为13:19:59.465（status0,applied99.84°,latency10.41ms），frames_sent=acks_ok=590、0超时/0协议错误，之后冻结。trackers/两雷达/相机仍connected，`gimbal_follow.state=gimbal_unavailable,enabled=true`并已清目标停发；`tracking`选择功能不受影响。`vcgencmd get_throttled=0x50000`, uptime约1:11未整机重启。**根因候选：供电欠压/舵机大电流导致USB瞬断或线缆/接口接触，不是本次选择逻辑导致；需换足额电源/短粗线、舵机独立供电共地并检查USB线/口，必要时重新插拔/重启后核对 `/api/gimbal/ports`；本轮未擅自改供电硬件/重启Pi。** 掉线保护与自动重检已按设计工作（不会继续把旧状态报connected），重新出现后应能自动重连。

## 6. 2026-12-24 云台近距离干扰抑制与启动烟测（分支 `fix/gimbal-near-interference-tracking`）

- **现场问题（用户反馈/本轮任务）**：云台相机转动会被LD2450报为近距离运动目标，已有远处真人航迹被吸到近处（track stealing）；需要算法四层防御，且不能误杀从5m走到1m的真人。根因/几何：云台原轴心(0,0)距两雷达约213mm、相对雷达朝向约60.4°，压±60°扇区边缘；旋转金属/电机/支架与多径形成近处运动回波。机械优化后云台轴后移到`(0,-0.12)m`、相机抬高约120mm、底框700×500mm；`gimbal_follow.center_y_m`与`gimbal_exclusion.center_y_m`同步为-0.12并留配置项。完整算法/参数表/局限/验收见`docs/tracking.md`§10、`docs/DEPLOYMENT_AND_CALIBRATION.md`§9。
- **实现/自动化**：新增`backend/tracking/defense.py`（第1层过滤、第2层运动gate/配置）；`GimbalService`增加ACK applied_travel角速度与运动命令时间`motion_snapshot/status.motion`；`TrackingService`每节拍先gimbal motion→filter→algorithm并将`tracking.defense`暴露；`MultiTargetTracker`增加硬新息/马氏9.21/速度一致性/max coast5和5/3帧连续确认（tentative），single选择按距预测欧氏距离最近非雷达距离/信号；配置全部进`config.yaml`。新增`tests/test_near_defense.py`18项+测试适配，总**86项通过**（2.22s）；未改雷达名义几何/350mm融合门限。
- **本次硬件/服务状态（2026-12-24 13:37–13:42左右，Asia/Shanghai）**：树莓派新地址`192.168.137.10`，重启后up约10min；`vcgencmd get_throttled=0x0`（此前12-21为0x50000锁存欠压；当前一次检查为0，不能据此宣称供电已彻底解决，仍需负载/长时观察）；`/dev/ttyUSB0/1/2`均存在。此前服务未运行（无自启），人工执行`setsid -f bash start.sh >/tmp/radarsense-near-defense.log`得到`/api/health pid=19562`。启动后`/api/status`：A/B雷达connected约11.2Hz，H65相机connected，云台connected `by-id→ttyUSB0`；`gimbal.motion={omega_deg_s:0.0,last_motion_command_age_ms:256.7,last_applied_travel_deg:153.19,last_sample_age_s:.0238,sample_count:16}`（真实ACK运动反馈正在更新）。
- **启动烟测结果**：启动约3s后`tracking.state=running,algorithm=B,target_mode=single,steps78,observations110,frames_seen177,fallback0,last_error=null`；`latest.initialized=true,status=tracking,x≈0.402,y≈1.123,used_radars=['B'],used_measurements=1,track_count1,tentative_count0`；`gimbal_follow.state=active,center_y_m=-0.12`。`tracking.defense.totals`：`input175,kept110,dropped_near_gate18,dropped_global_near13,dropped_global_min_y34,dropped_gimbal_exclusion0,low_confidence_edge0,init_blocked_observations61,dropped65`；`defense.last.gimbal_motion`曾为`moving:true,init_allowed:false,reason:"recent_command",omega0,last_motion_command_age_ms167.9`且`exclusion_radius_m:.28`，说明云台刚发运动命令时第2层确实在真实接线状态进入运动期并阻止起始计数。**这说明新代码可启动、预过滤/运动gate在真实硬件状态有计数；不是验收通过。**
- **仍待/未验证**：三项人工实机验收（无人云台连续往返2分钟确认航迹数0；人在3m自动跟随航迹不跳到0.5m内；人从5m走到1m航迹连续不被吸不误杀）**本轮尚未执行**，需现场按部署§9.3记录假航迹数/吸航迹最短距离/投影差；远处多径鬼影、侧方边缘目标起始延迟、5/3帧确认与200ms冷却延迟、初始参数标定仍属已知局限。此前P0供电/P1 CH340编号/P2下位机ACK/P4 A/B投影等历史问题仍保留在本日志前文；当前`get_throttled=0x0`只是一次最新观测。服务PID19562仍在运行，若Pi重启需重新启动并复测；不要把自动跟随运行在未完成安全验收/供电不稳定的现场无人值守。
