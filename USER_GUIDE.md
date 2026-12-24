# RadarSense 用户使用手册

[返回项目首页](./README.md) · [开发与二次开发文档](./DEVELOPMENT.md)

**目录**

> **当前分支增量说明（2026-12-20）**：本手册以主分支 P5-A 原文与章节结构为基线，保留全部原有操作说明；各节带“当前分支更新”的注记和文末“当前分支新增功能与操作”为 `feature/raspberry-pi-integration` 的增量。新增内容：`server.host:0.0.0.0` 修复绑定、MATLAB v4.2 推荐名义几何、云台协议/控制与 Linux 自动识别（物理掉线会显示离线）、B/D 可插拔跟踪与 API。详细标定见 [实物部署与标定](./docs/DEPLOYMENT_AND_CALIBRATION.md)，云台见 [docs/gimbal_serial.md](./docs/gimbal_serial.md)，跟踪见 [docs/tracking.md](./docs/tracking.md)。2026-12-21更新：已接入真实硬件并验证云台自动跟随（需重新刷新前端页面以加载新 dist）；同时发现树莓派欠压/重启告警，必须先改善供电，见文末“2026-12-21增量”。 **同日后续**：默认严格单目标（每雷达每步至多一个观测、优先A+B互证、3帧换位重捕），底栏增加“单目标/多目标”下拉与已接线的“自动联动”开关，云台方位增加低通/死区抑制抖动；硬件问题/限制集中记录在 [硬件在环调试日志](./docs/HARDWARE_DEBUG_LOG.md)。 **第9轮**：可点击图中原始目标/表格行锁定要跟踪的目标，选定目标消失后按邻近仍可见目标回退；点“清除选择”后自动优先跟踪近期变化幅度最大的目标；紫菱形/图例文案改为“当前跟踪目标 · A+B融合/单雷达”，融合tooltip信息保留，详见§6。 **2026-12-24**：新增云台近距离干扰四层防御（近场/排除圆/边缘预过滤、云台运动禁起、严格关联门控、5帧或双雷达3帧确认），机械轴心(0,-0.12)同步到跟随/排除圆；详见§7/tracking文档§10。

1. [系统简介](#系统简介)
2. [硬件准备](#硬件准备)
3. [网络连接](#网络连接)
4. [首次安装与部署](#首次安装与部署)
5. [硬件识别与配置](#硬件识别与配置)
6. [双雷达安装与几何参数配置](#双雷达安装与几何参数配置)
7. [实时监测页面](#实时监测页面)
8. [实验分析页面](#实验分析页面)
9. [历史回放](#历史回放)
10. [实验数据管理](#实验数据管理)
11. [标准功能验收与答辩演示](#标准功能验收与答辩演示)
12. [常见问题排查](#常见问题排查)
13. [当前分支新增功能与操作](#当前分支新增功能与操作2026-12-20)

## 系统简介

这套设备用两路毫米波雷达记录运动目标相对于各自模块的位置，用摄像头提供画面。树莓派负责采集、计算和保存，PC 只需要浏览器。课程实验可先让一人走近、横移、离开，再把两路读数和同时段照片放在一起复核。

首次部署按下文顺序操作。若只是展示已安装的设备，先打开 `/api/status`，确认三台设备在线，再跳到[五分钟演示](#标准功能验收与答辩演示)。下文所说的工程根目录是能同时看到 `start.sh` 和 `config.yaml` 的目录。

> **当前分支更新**：除原两路雷达和相机外，还可接 270° 水平舵机云台 MCU（协议与标定见 docs）；后端新增独立 `GimbalService`/`TrackingService` 线程与 `/api/gimbal/*`、`/api/tracking/*`。前端底栏的云台状态现在是真实实时状态；跟踪状态/切换目前通过 API/curl 查看，未有 UI 面板。原 P5-A 实时监测/记录/回放说明继续适用。

## 硬件准备

| 物品 | 数量 | 连接与用途 |
|---|---:|---|
| Raspberry Pi 5 与可启动的存储介质 | 各 1 | 运行 Debian 12 ARM64 与后端，目标机可采用 8 GB 版、无桌面环境 |
| LD2450 | 2 | 左 A、右 B，安装在同一水平面 |
| USB 转 TTL 模块 | 2 | 当前为 CH340，每路雷达独占一个适配器和固定 USB 口 |
| H65 USB 摄像头 | 1 | 接树莓派 USB，使用视频采集节点 |
| 网线 | 1 根 | PC 直连树莓派，或接入已有可信有线网络 |
| 合适的供电设备 | 1 套 | 按树莓派、雷达和适配器的实际规格配置 |
| 云台 MCU 与 270° 水平舵机（当前分支新增） | 各 1（可选） | MATLAB v4.2 自定义串口协议；舵机独立 5–6 V 大电流供电、3.3 V TTL 与树莓派/MCU 共地，先空载限流标定。本仓库不含 MCU 固件，协议/标定见 [docs/gimbal_serial.md](./docs/gimbal_serial.md)、[docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md) |
| PC 与现代浏览器 | 1 台 | 有线访问，建议使用较新的 Edge 或 Chrome |

先断电再接线。按已确认的只读链路，将每块雷达的 TX 接到对应适配器 RX，并连接共同参考地。现有程序无需向雷达发送配置，适配器 TX 无需用于采集。给两条线及固定 USB 口贴上 A、B 标签。

**接线前自行核对**模块丝印、供电要求、逻辑电平、接插件朝向与适配器档位。工程代码无法确定线色、电压和引脚顺序。无法核实前不要通电。相机先固定并核对上下方向。演示前征得入镜人员同意。

**当前分支云台接线补充**：云台控制是第二条独立串口（115200 8N1），不要与雷达256000串口共用适配器；舵机动力电源不要从树莓派GPIO取电，MCU/舵机逻辑地共地、3.3V电平匹配。首次接 MCU 前先跑无硬件测试/Loopback，舵机不装摆臂、限流供电。

## 网络连接

1. 接好网线，确认两端链路正常。直连时两端须已有可互通的地址。没有 DHCP 或可用地址时，先按实验室网络方案取得地址，不要照搬示例或覆盖已有网络设置。
2. 在树莓派本地终端或已有管理终端查看有线接口。无屏设备首次连接可从已配置的地址记录或路由器租约中查找。`eth0` 是示例，实际名称以输出为准。
3. PC 确认本机有线地址。Windows 用 `ipconfig`，Linux 用 `ip -br addr`。直连时通常在同一子网且地址不能重复。不要把 PC 地址填到树莓派的 `server.host`。

**树莓派**

```bash
ip -br link
ip -br addr
ip -br addr show eth0
```

**PC 终端**。以下命令使用 Bash，Windows PowerShell 可直接用 `ping 192.168.137.191` 和 `ssh 用户名@192.168.137.191`，替换实际用户名及 IP。使用设备所有者提供的账户和实际地址。首次登录先核对主机指纹，密码只在 SSH 提示中输入。

```bash
PI=192.168.137.191
read -r -p '树莓派登录用户名：' PI_USER
ping -c 3 "$PI"
ssh "$PI_USER@$PI"
```

ping 超时也可能是网络不响应 ICMP，请结合 SSH 和 HTTP 判断。登录后终端执行位置变为树莓派。换机时先将 `server.host` 改为新树莓派**已经拥有**的有线 IPv4 地址，再启动服务。`server.port` 示例为 8100。改 YAML 不会给网卡分配地址。

**PC 浏览器**打开 `http://192.168.137.191:8100/`。后文所有 URL 都需要换成自己的地址和端口。`/api/health` 返回进程号说明后端可达，`/api/devices` 才能判断硬件。系统没有登录鉴权，能访问的客户端可以抓拍或控制记录，请限制在可信有线网络使用。

> **当前分支网络更新**：`config.yaml` 的 `server.host` 已由失效的 `192.168.77.221` 改为 `0.0.0.0`（监听全部本地接口，当前 eth0 `192.168.137.191`、端口8100），无需再把 `server.host` 改成固定有线 IP 才能启动；如无线口不可信，请设防火墙或改回指定有线 IP。本手册原 IP 示例已换为当前地址；若 DHCP 改变以 `ip -br addr` 为准。

## 首次安装与部署

### 判断交付形式

| 手上有什么 | 应做什么 |
|---|---|
| 含完整静态资源的交付包 | 解压到新目录，核对资源，安装 Python 依赖。无需 Node 常驻 |
| 仓库源码或缺少静态资源的压缩包 | 使用锁文件构建前端，再启动后端 |
| 已部署的运行设备 | 先查进程和记录状态，不要再启动第二份服务 |

**PC** 可用下面的命令复制交付包，按提示输入已知文件名及设备地址。

```bash
read -r -p '本机压缩包路径：' PACKAGE
read -r -p '树莓派 用户名@有线IP：' DEST
scp "$PACKAGE" "$DEST:~/RadarSense-delivery.tar.gz"
```

**树莓派，路径一**。先查看归档清单，只解压可信包。以下命令要求压缩包顶层直接包含 `backend/` 和 `start.sh`。若已有同名目录，先选择另一个新目录，避免覆盖原数据。

```bash
tar -tzf "$HOME/RadarSense-delivery.tar.gz" | head -30
mkdir "$HOME/RadarSense" && tar -xzf "$HOME/RadarSense-delivery.tar.gz" -C "$HOME/RadarSense"
```

**树莓派，路径二**。获得项目维护者确认的仓库地址和访问权限后执行。若无外网，可在 PC 克隆、构建，再用可信离线介质传输带静态资源的工程。

```bash
read -r -p '实际仓库地址：' REPO
git clone "$REPO" "$HOME/RadarSense"
```

### 准备 Python 环境

**树莓派**。下文用 `$HOME/RadarSense` 表示工程根目录，若路径不同请相应调整。

```bash
cd "$HOME/RadarSense"
python3 --version
command -v python3
command -v git
command -v curl
df -h .
```

建议使用 Python 3.11。若缺少 venv、Git 或诊断工具，由有权限的人员在 Debian 上按需安装。下面的命令会更新软件包索引并安装系统软件，已具备时跳过。不要用 sudo 安装 Python 包。

```bash
sudo apt-get update
sudo apt-get install python3-venv git curl usbutils v4l-utils
```

```bash
cd "$HOME/RadarSense"
export RADARSENSE_VENV="$HOME/.venvs/radarsense"
bash install.sh
"$RADARSENSE_VENV/bin/python" -m pip check
```

安装脚本按需创建虚拟环境，只接受预编译 wheel，然后检查依赖。不要使用工程里遗留的 `.venv`。安装需要可用的依赖源，离线时需事先准备匹配 Python 3.11 与 ARM64 的完整 wheel 集合。提示找不到发行包时，先核对架构、Python 版本、包源及网络，不要随意改版本。自定义环境变量需在每个新终端重新设置。

### 检查与构建前端

**树莓派**先检查交付资源。确认 `index.html` 非空，`assets/` 包含相应 JS 和 CSS，最后一条检查不应打印空文件。

```bash
cd "$HOME/RadarSense"
ls -lh frontend/dist/index.html frontend/dist/assets/
find frontend/dist -type f -empty
```

若缺失，请在**准备构建的 PC 或树莓派**上的新源码副本执行。建议 Node.js 22.12 或更高的兼容版本并配套 npm。`npm ci` 会重装该副本的依赖，`npm run build` 会更新该副本的 dist。不要在提供演示的现场目录直接覆盖构建。

```bash
cd "$HOME/RadarSense/frontend"
node -v
npm -v
npm ci
npm run build
test -s dist/index.html && ls -lh dist/assets/
find dist -type f -empty
```

在 PC 构建时，把整个 `dist` 连同 `assets` 放在目标树莓派工程的 `frontend/` 下。仅传生成物，不传 PC 的 `node_modules`。已有版本先独立备份，避免新旧资源混用。后端启动时决定是否挂载页面，补齐 dist 后需要重新启动。

### 启动与停止

先完成下两节的设备路径和几何配置。**树莓派**在工程根目录检查监听状态。`ss` 只出现表头通常表示该端口无人监听。

```bash
cd "$HOME/RadarSense"
ss -ltnp 'sport = :8100'
```

若已有服务，从另一终端检查以下接口。端口空闲且确认没有其他采集进程时才执行 `bash start.sh`。

```bash
BASE=http://192.168.137.191:8100
curl -fsS "$BASE/api/health"
curl -fsS "$BASE/api/recording/status"
curl -fsS "$BASE/api/status"
```

**前台运行**便于首次诊断。脚本自行切换到工程根目录。保持 SSH 会话打开，在 PC 浏览器访问首页。先在页面停止记录，确认已保存后按 Ctrl+C。

```bash
bash "$HOME/RadarSense/start.sh"
```

**后台运行**可在断开 SSH 后继续服务。与前台方式二选一。日志写入个人状态目录，长时间运行要检查空间。

```bash
cd "$HOME/RadarSense"
mkdir -p "$HOME/.local/state/radarsense"
nohup bash start.sh >>"$HOME/.local/state/radarsense/server.log" 2>&1 </dev/null &
echo "本次启动 PID 为 $!"
```

**安全停止后台服务**。在同一树莓派终端设好 `BASE`。先看记录状态，若正在记录，让操作者从 Live 页面完成保存。以下检查会显示当前进程工作目录和启动参数。

```bash
BASE=http://192.168.137.191:8100
curl -fsS "$BASE/api/recording/status"
PID=$(curl -fsS "$BASE/api/health" | python3 -c 'import sys,json; print(int(json.load(sys.stdin)["pid"]))')
readlink -f "/proc/$PID/cwd"
ps -p "$PID" -o user,pid,args
```

仅在目录、用户及 `backend.main` 均符合预期，且 `recording` 为 false 后，才在原终端执行下面命令。它会停止整个服务并断开所有客户端。不要用历史 PID，也不要终止不明进程。

```bash
kill -TERM "$PID"
ss -ltnp 'sport = :8100'
```

等待旧进程退出、端口释放，再执行前台或后台启动步骤。重启后 PID 会改变。脚本未安装开机服务，断电恢复后须重新启动。正常关机前先停止记录及服务，完成磁盘写入。

## 硬件识别与配置

在**树莓派**执行下表命令。设备不存在时某些目录会缺失。不要另开串口监视器或第二个相机程序与后端争用设备。

| 只读命令 | 用途与判断 |
|---|---|
| `lsusb` | 比对两只 USB 串口适配器和摄像头是否枚举 |
| `ls -l /dev/ttyUSB*` | 看当前编号、所有者与设备组。重启后 0、1 可能互换 |
| `ls -l /dev/serial/by-path/` | 看实际 USB 端口拓扑与 tty 的映射，作为 A、B 绑定依据 |
| `ls -l /dev/serial/by-id/` | 核对适配器标识。两个同型号 CH340 可能缺少唯一序列号，链接不足以区分两路 |
| `v4l2-ctl --list-devices` | 按相机名称查看其关联的视频节点 |
| `ls -l /dev/v4l/by-id/` | 查 H65 的稳定链接，当前配置使用 video-index0 |
| `groups` | 核对登录用户的组。常见为 dialout 和 video，以设备实际权限为准 |
| `vcgencmd get_throttled` | 可用时检查树莓派节流标志。非零时保留完整输出并检查供电、散热和历史状态。命令不存在不代表设备故障 |

**确认左右对应**。首次装配、停服且安全断电时先接好左侧模块和适配器。开机记下唯一的 by-path，标作 A。按相同方式补接 B，确认新增链接。也可沿线缆追踪到固定端口标签。两条链接应指向不同 tty。换 USB 口后重新核对，不要凭 tty 编号猜左右。

用编辑器打开实际配置。建议保留共享配置，复制为本机专用文件。以下第一条复制命令不会覆盖已有副本。启动前在同一终端设置环境变量。若使用 nano，按 Ctrl+O 和回车保存，Ctrl+X 退出。

```bash
cd "$HOME/RadarSense"
cp -n config.yaml config.local.yaml
export RADARSENSE_CONFIG="$PWD/config.local.yaml"
nano "$RADARSENSE_CONFIG"
```

在 `radars` 列表分别找到 `id: A`、`id: B`，填写各自 `port` 的完整 by-path，保持 `baudrate: 256000`。只使用一块时将另一项的 `enabled` 改为 false。启动后分别切换单雷达视图，用靠近一侧的移动目标交叉确认。两侧视野高度重叠时优先以线缆核对为准。

相机有多个节点时先核对 H65 名称、by-id 链接及视频采集能力。确认没有服务占用相机时，可用下列查询，将节点名替换为实际候选项。

```bash
v4l2-ctl -d /dev/video0 --all
v4l2-ctl -d /dev/video0 --list-formats-ext
```

选支持 Video Capture 和所需 MJPG 模式的节点，将对应稳定路径填入 `camera.device`。没有相机可以关闭 `camera.enabled`，独立使用雷达。若权限不够，请管理员按设备组授权并重新登录。不要把设备权限开放给全部用户。

## 双雷达安装与几何参数配置

> **当前分支更新（2026-12-20）**：本节原 P5-A 的 `center` 模型（板中心为近似原点、横向板长+净间距）保持原文与兼容性；当前正式 `config.yaml` 已采用 MATLAB v4.2 推荐名义基准，见本节末尾“当前分支采用的 MATLAB v4.2 名义基准”。旧“本次审查配置 gap0.40/±31°”只代表主分支当时值，不再是当前正式配置。

### 先确定测量基准

站在两块板后面朝监测区看，A 在左、B 在右，同一水平面上两块板的名义中心连线沿 X 轴。中点为系统原点，正 X 向右，正 Y 向前。方位角从前方起算，向右为正。Yaw 是水平转向，不能用于修正俯仰、翻滚或高度差。

**所有长度填米，角度填度。** 用尺量横向板长 $L_A,L_B$，再量相邻边缘之间的净空 $g$。两板平行时名义中心距为

$$
d = L_A / 2 + g + L_B / 2
$$

两板各 50 mm，净空 40 mm 时，25 + 40 + 25 = 90 mm。零修正时 A 在左侧 −45 mm，B 在右侧 +45 mm。`gap_m: 0.04` 表示 40 mm，`0.40` 表示 400 mm，直接写 `40` 会超出校验范围。

| 字段（位于 `geometry`） | 使用规则 |
|---|---|
| `enabled`、`layout` | 启用时用 `true` 和 `horizontal`。horizontal 指中心排列方向，允许两块板朝向不同 |
| `radar_a_length_m`、`radar_b_length_m` | 分别填各板实际水平长度，各 0.001–1 m |
| `gap_m` | 净间距，允许 0–12 m。平行安装且没有指定实测中心距时只改此项 |
| `center_distance_m` | 填 `null` 使用公式。实测中心距 0.001–13 m 优先，板长和净距仍需合法 |
| `yaw_a_deg`、`yaw_b_deg` | 各 −180° 至 +180°，左偏负、右偏正。旋转后重新测量两中心之间距离 |
| `offset_a_x_m`、`offset_a_y_m`、`offset_b_x_m`、`offset_b_y_m` | 对名义中心沿系统 X、Y 轴平移，各 ±1 m。正值向右或向前，未实测先填 0 |

启用时仅按上表确定安装位姿，`radars` 中的旧 `x_m`、`y_m`、`yaw_deg` 不叠加。关闭或缺少整段几何配置时保留局部测量。不要把实测中心距与原点修正重复相加。

### 四种配置示例

**示例一，平行安装基准。** 将原配置中的同名段替换为以下内容，文件中只应有一个 `geometry`。这是 40 mm 的装配示例。

```yaml
geometry:
  enabled: true
  layout: horizontal
  radar_a_length_m: 0.05
  radar_b_length_m: 0.05
  gap_m: 0.04
  center_distance_m: null
  yaw_a_deg: 0.0
  yaw_b_deg: 0.0
  offset_a_x_m: 0.0
  offset_a_y_m: 0.0
  offset_b_x_m: 0.0
  offset_b_y_m: 0.0
```

以下三个示例**分别以示例一为起点**，仅替换段内展示的字段，保持原缩进和其他字段。

**示例二，净间距 200 mm。** 中心距应为 250 mm，两个原点的 X 分别是 −0.125 m 和 +0.125 m。

```yaml
gap_m: 0.20
center_distance_m: null
```

**示例三，向外各偏 15°。** 假设旋转后重新量得中心距 100 mm。实际装配时用自己的实测值替换 0.10。向内旋转则相应改变偏角符号。

```yaml
yaw_a_deg: -15.0
yaw_b_deg: 15.0
center_distance_m: 0.10
```

**示例四，实测中心距覆盖。** 名义值仍为 90 mm，若夹具测得 110 mm，应以实测值为准。预期 `source` 为 `measured`，两个 X 分别为 −0.055 m 和 +0.055 m。

```yaml
gap_m: 0.04
center_distance_m: 0.11
```

### 核实当前参数

主分支 P5-A 审查时树莓派配置与示例一不同。板长各 50 mm，净间距 **400 mm**，偏角 A −31°、B +31°，`center_distance_m` 为空，四项修正为零。软件给出的名义中心距为 450 mm，X 为 ±0.225 m。该数值来自公式，不能当作旋转后实际量过的距离。（**当前分支更新**：正式配置已改为下节 MATLAB v4.2 推荐名义基准，见下。）

1. 确认编辑的是启动时使用的完整 YAML。`RADARSENSE_CONFIG` 指向的文件优先于工程根目录的 `config.yaml`。
2. 保存，结束实验，按[启停步骤](#首次安装与部署)重启后端。前端不需要重新打包。只刷新浏览器无法让已运行的 Python 进程重新读取配置。
3. PC 浏览器打开 `/api/geometry`，对照 `enabled`、`source`、`center_distance_m` 和 `radars.A`、`radars.B` 内的 `x_m`、`y_m`、`yaw_deg`。`computed` 表示按公式计算。刷新 Live 查看中心距。回放仍使用旧实验快照。
4. 让单人站在中线附近并移动，比较两侧测量。板中心只是近似原点，时间差、噪声、安装误差都会造成偏差。名义扇区交集无法替代物理标定。

### 当前分支采用的 MATLAB v4.2 名义基准（2026-12-20，实物未验证）

当前 `config.yaml` 的 `geometry`（完整见文件注释）改用 MATLAB `recommended_layout.m` 推荐名义值，配置中 x/y 是**封装几何中心**，但 `backend/geometry.py` 的 `origin_mode: front_center` 会把实际探测/投影原点移到**封装前端面中心**：`O=C+R[0;L/2]`，其中长边沿局部 +Y、L=44 mm，所以沿各自 yaw 前向偏移 22 mm。`/api/geometry` 的 `radars.A.x_m/y_m` 是实际有效**前端面原点**（前端画面扇区按它画），另给 `center_x_m/center_y_m/package_length_m`；旧 `origin_mode: center` 仍兼容，但当前正式配置不用。

| 字段 | 当前值 | 说明 |
|---|---|---|
| `reference` / `origin_mode` | `matlab-v4.2-recommended` / `front_center` | 名义基准标记/前端面原点 |
| `radar_a_length_m` / `radar_b_length_m` | `0.044` / `0.044` | 封装长边沿前向，m；宽度 `radar_a_width_m`/`radar_b_width_m:0.015` 仅记录校验，不参与二维投影 |
| `gap_m` / `center_distance_m` | `0.389350298581` / `0.425` | 中心距425 mm为名义优先值；gap仅MATLAB矩形间隙记录，不再用旧平行公式推算 |
| `yaw_a_deg` / `yaw_b_deg` | `+31.25` / `-31.25` | A左朝右前、B右朝左前（相向内聚）；区分原来的 −31/+31 外展 |
| `offset_a_y_m` / `offset_b_y_m` | `0.00625` / `0.00625` | A/B中心向系统Y前移6.25 mm；X偏移为0 |

由此前端面原点约 A=(-0.2010869883, 0.0250580612) m、B=(+0.2010869883, 0.0250580612) m，与 MATLAB `recommended_layout.m` 数值一致。球心/中心与探测原点不要混用：测中心距用卷尺量封装中心，验证 `/api/geometry` 用返回的 `radars.X.x_m/y_m`（前端原点）和 `center_x_m/center_y_m` 对照。**当前只是软件名义基准，实物尚未安装验证**；实测后按 [docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md) 修 `center_distance_m/yaw_*_deg/offset_*`，旧实验仍按自己的 `meta.geometry` 回放不重算。原始四种配置示例的方法仍适用于 `origin_mode: center` 的旧模型或另行设置。

## 实时监测页面

打开 `/`，选顶部“实时监测”和右上角 Live。先核对底栏频率和相机状态，再观察点位。

| 操作位置 | 怎么看、怎么用 |
|---|---|
| 双雷达分布 | 下拉选“双雷达”。启用几何时，共用系统坐标。绿色实心点是 A，琥珀色空心环是 B，浅薄荷色为两个名义扇区的交集。引导线只移动标签 |
| 单雷达 | 选“雷达 A”或“雷达 B”只看该路，图和表都切到模块自身局部坐标。局部视图用对应颜色实心点。几何未启用时双路分别展示局部扇形 |
| 轨迹 | 开关控制短轨迹，最多约 2.5 秒。目标消失、跳变、断线会断开。扇区按局部 6 m、±60° 显示，越界测量不吸附到边缘 |
| 目标数据 | 点图中的目标或点表格行，另一处同步高亮。悬停查看来源、槽位、局部值和可用的全局值。目标多时在表内滚动 |
| 距离与角度 | 双路统一图相对系统原点，单路相对模块。单位 m 和度。全局原点处方位无定义，显示横线 |
| 径向速度 | m/s，保留各自雷达的有符号读数。横移时即使人还在走，径向分量也可能很小。靠近与远离可用现场实验确认符号 |
| 实时画面 | 右上显示相机状态及采集帧率。画面时间来自浏览器时钟。点击全屏图标放大，按 Esc 返回。离线时查看提示 |
| 手动抓拍 | 相机可用时点击，成功提示出现后点“查看照片”。保存原画面 JPEG，不带网页叠加时间。要在分析页找到照片，须在记录期间抓拍 |
| 开始与停止 | 点击“开始记录”，确认出现“记录中”和时长。完成后点击“停止记录”，等待“实验已保存”。刷新、离开页面或切换到 Replay 不会代替停止操作 |
| 底栏 | 检查 A/B 频率、相机及云台状态。离线、异常、未启用分别排查硬件、错误和配置。（**当前分支更新**：`gimbal` 状态来自真实 `GimbalService`：`connected`=在线、`disconnected`=离线、`error`=异常、`disabled`=未启用；物理拔掉云台后约一个控制周期+2s前端轮询显示离线。底栏“自动联动”开关已接线（显示真实 `gimbal_follow.enabled`，点击POST `/api/gimbal/follow`；手动aim/stop会暂停它，开关可恢复）；“目标 单目标/多目标”下拉切换 `tracking.target_mode`（默认单目标，多目标实验）。统一图紫色菱形显示当前主航迹融合/跟踪位置；多目标模式显示全部已确认航迹并标#ID；报警仍未实现，见文末2026-12-21增量） |

**A1、A2、B1、B2 表示雷达来源与本帧槽位。** 一个槽位以后可能被另一个目标占用。同一人位于重叠区时可能出现两个测量点。不能用点数统计人数，也不能用短轨迹认定持续身份。设备在线且收到空帧时显示“当前未检测到目标”。

## 实验分析页面

1. 点击“实验分析”或访问 `/analytics`。左上从新到旧选择实验，以日期、时间和状态确认会话。悬停选择器可以看到完整 ID。若是“记录中”，当前页只反映加载时的快照，停止记录后刷新。
2. 查看实验时长、雷达 A 有效帧数、雷达 B 有效帧数和抓拍数量。有效帧包含无目标帧。抓拍数量表示该实验关联的照片数，不表示抓拍准确率。
3. 使用图表标题下拉切换“距离变化”“速度变化”“角度变化”“二维轨迹”。前三项分别是局部距离、原始径向速度、局部方位角。横轴为相对实验起点的秒数。二维轨迹在有有效几何快照时使用全局 X、Y，单位均为 m。
4. 按来源和槽位筛选，例如雷达 B、槽位 1。悬停检查数值，用图例显隐系列。时间曲线可在图内缩放。断点可能表示空槽、时间间隔或跳变，不要按连续轨迹补读。
5. 在“抓拍记录”选择行或点“查看”。右侧“抓拍复核”显示照片、时间、触发方式和分辨率，可用“上一张”“下一张”或全屏。曲线上的时间提示只说明时间接近，无法证明照片中某人对应某槽位。
6. 点“导出 CSV”下载所选实验的逐帧数据。建议记录结束后再导出。只导出 CSV 不会带走照片或完整配置。

## 历史回放

在分析页选实验后点击“进入回放”，或在“实时监测”右上选择 Replay，再从底栏选择实验。确认上方写着“历史抓拍”。

| 控件 | 行为 |
|---|---|
| 回到起点、播放、暂停 | 从实验开始时间计时，按实际帧间隔推进。可暂停对照表格 |
| 单帧前进 | 跳到下一条时间更晚的记录，可能来自另一块雷达 |
| 进度条 | 拖动后暂停并重建附近轨迹。当前时间与总时长按分、秒显示 |
| 倍速与循环 | 可选 0.5×、1×、2×、4×，启用循环后抵达末尾返回开头 |
| 历史抓拍 | 仅显示本实验内时间不晚于当前游标的最近一张照片。首张之前或未抓拍时会提示暂无记录。照片停留是正常的 |
| 返回实时 | 选“实时监测”再点 Live。回放中没有实时抓拍或开始、停止记录按钮 |

没有保存连续录像。旧实验没有几何快照时显示“缺少历史标定参数 · 局部坐标”，不会按今天的间距重算。页面每次读取 500 帧，最多载入前 30,000 帧。截断时可见时长、计数、照片也仅覆盖已加载部分，请导出完整 CSV 或备份原始目录。

## 实验数据管理

默认相对于工程根目录保存，实际位置由 `storage.directory` 决定。一次实验一个 ID，照片通过元数据中的 `session_id` 关联。

```text
data/
├── sessions/<实验ID>/
│   ├── metadata.json    状态、时间、帧数、几何快照
│   ├── frames.jsonl     每行一帧，保留来源、时间、原始帧和目标数组
│   └── events.jsonl     开始、抓拍、停止等事件
└── captures/
    ├── <抓拍ID>.jpg    照片
    └── <抓拍ID>.json   关联实验、时间、文件名、尺寸及触发方式
```

未开始记录时，实时雷达帧不会持续落盘。单独手动抓拍仍会保存，`session_id` 为空，不会自动归入下一次实验。请成对保留照片和 JSON。

| 实验状态 | 说明 |
|---|---|
| `recording` | 正在写入。运行时以网页或记录状态接口为准，磁盘元数据可能仍为开始时的帧数 |
| `finished` | 正常停止，已写结束信息 |
| `interrupted` | 启动时发现上次未正常结束，程序尝试按完整行重计。可能没有结束时间 |
| `error` | 写盘、关闭或事件保存发生异常。检查记录状态的 error 与剩余空间。严重写入错误也可能使磁盘元数据停留在旧状态 |

CSV 一行一帧，列为 `radar_id`、`frame_id`、`timestamp_ns`、`relative_time_ms`、`raw_frame`、`target_count`、`targets`。最后一列是带引号转义的 JSON 数组。用电子表格导入时将纳秒列设为文本，避免丢失末位。`relative_time_ms` 相对本次后端存储对象启动，分析不同实验请以元数据开始时间重新归零。

**备份**。先停止记录，避免备份期间抓拍。树莓派根目录执行，若改了存储路径请相应替换。确认剩余空间足以容纳压缩包。将包复制到受控的另一台设备，避免连同代码公开。

```bash
cd "$HOME/RadarSense"
df -h .
du -sh data data/sessions data/captures
umask 077
ARCHIVE="$HOME/radarsense-data-$(date +%Y%m%d-%H%M%S).tar.gz"
tar -czf "$ARCHIVE" data
tar -tzf "$ARCHIVE" | head
sha256sum "$ARCHIVE"
```

**迁移**。在目标机核对哈希，检查归档清单。在新建的空目录中解压自己可信的备份，保留整个目录层次和 ID。停止目标服务后，可将本机专用配置的 `storage.directory` 指向解压所得 data 的绝对路径，重启并检查实验列表、帧和照片。不要覆盖已有目录。若要合并两份数据，应先排查 ID 冲突并分别保留原件。

断电后先保留原始副本。末尾未换行的帧会被读取器跳过，不能保证恢复所有内容。发现损坏行、零字节文件或残留 `.part` 时，不要在原件上尝试修复。

## 标准功能验收与答辩演示

提前完成安装和接线，选择有活动空间且允许拍摄的场地。PC 准备监测页和状态页。演示开始前确认没有其他同学正在记录。

| 时间 | 操作 | 预期现象 |
|---|---|---|
| 0:00–0:25 | 查端口和健康接口。未运行时在树莓派执行 `bash start.sh` | 获得 PID，首页打开 |
| 0:25–0:50 | 检查 A、B、相机状态，分别看单雷达 | 已连接，帧计数增加，相机有实时画面 |
| 0:50–1:15 | 一人沿中线靠近再远离 | 观察距离先减后增，记录速度符号变化 |
| 1:15–1:40 | 保持前向距离大致不变，左右横移 | X 和角度随位置变化，径向速度可能较小 |
| 1:40–2:00 | 选双雷达，打开轨迹，在重叠区移动 | 可比较两路独立读数；解释两点不必重合 |
| 2:00–2:20 | 点“开始记录”，重复移动 | 显示记录时长和停止按钮 |
| 2:20–2:45 | 在两个位置分别手动抓拍，等待各次成功提示 | 可打开照片，后续有两个复核时间点 |
| 2:45–3:00 | 点“停止记录” | 提示已保存，底栏恢复 |
| 3:00–3:50 | 选择刚才的实验，切换距离曲线、二维轨迹和照片 | 两路帧数可查，照片与时间联动 |
| 3:50–4:35 | 进入回放，拖动、单步、倍速播放 | 游标移动，首张抓拍后才显示历史照片 |
| 4:35–5:00 | 返回分析，导出 CSV，检查表头和来源列 | 浏览器下载文件，可按 A、B 分组分析 |

## 常见问题排查

先查状态和接线，再考虑停止服务。下表中的命令默认在树莓派执行。保留错误原文及发生时间，提交故障信息前去除照片、账号和私有地址。

| 现象 | 先检查 | 后续处理 |
|---|---|---|
| 浏览器无法访问 | PC 访问 `/api/health`，树莓派查 `ip -br addr`、`ss -ltnp` | 核对网线、监听地址、端口。健康正常而首页 404 时检查 dist |
| SSH 登录失败 | PC 核对有线网段、主机地址、用户名和 SSH 提示 | 区分超时、拒绝连接、认证失败。指纹改变先经设备所有者核实，不跳过校验 |
| 找不到雷达 | `lsusb`、`ls -l /dev/serial/by-path/`、`groups` | 确认供电、数据线、串口组与 enabled。换口后更新路径 |
| 左右颠倒 | 沿线追踪到两个物理端口，核对 A/B 单路显示 | 在本机配置中纠正两个 port，按正常流程重启 |
| 在线但无目标 | 看 `/api/radar/latest` 的 target_count、帧号及状态年龄 | 让一人在有效方向移动。空帧、超出显示范围和断线分别处理 |
| 串口占用 | 看 `/api/radar/status` 的 error，若已安装可运行 `fuser /dev/ttyUSB*` | 核对占用者和重复路径，由所有者正常关闭冲突程序 |
| 相机无画面 | 看 `/api/camera/status`、by-id 和 video 组 | 确认采集节点、USB 连接、相机是否被其他程序占用 |
| 帧率低于配置 | 对比实际 fps、分辨率、设备支持的格式与供电标志 | 配置值是请求值。复核带宽、光照、供电，停服后再调整支持的组合 |
| 两点不重合 | 查 `/api/geometry`、实际中心距、安装角和时间差 | 确认正负方向及测量基准，不能凭目测合并 |
| 修改配置未生效 | 对比当前运行参数、配置路径和启动终端的环境变量 | 核对米与毫米、优先级、是否处于回放。保存后重启后端 |
| 记录失败 | 查 `/api/recording/status`、`ls -ld . data`、`df -h .` | 409 先确认是否已在记录。检查目录权限和磁盘错误，避免反复提交 |
| 空间不足 | `df -h .`、`df -i .`、`du -sh data` | 先停止记录、备份并验证。由数据所有者决定归档清理范围 |
| 前端白屏 | 看浏览器网络面板和控制台，检查 HTML 引用的 JS、CSS 是否返回成功 | 强制刷新。确认完整版本文件和资源名匹配 |
| 断电后静态资源损坏 | `find frontend/dist -type f -empty`，对照可信构建哈希 | 备份现场，在独立目录重建或恢复完整同版 dist。校验、同步落盘后按流程重启，勿覆盖 data |
| 重启后服务未启动 | 查 `ss -ltnp`、启动终端或自选日志 | 脚本不设自启。确认设备路径和有线 IP 后手动启动一份服务 |
| 云台离线/找不到候选 | `GET /api/gimbal/ports` 的 status/details、`GET /api/gimbal/status` 的 error | 无 `/dev/ttyUSB*`/`ttyACM*` 是未接或驱动；`ambiguous` 用 `gimbal.port_hints` 唯一文本或显式 `gimbal.port`（by-id）。确认两项雷达端口有效并已排除；先 `loopback` 验证协议，再真实 MCU |
| 云台原先在线、拔掉后还显示在线 | 是否运行旧版本服务；查 `/api/gimbal/status` 的 state/port/error/last_disconnect_reason 与进程 fd | 本分支 `SerialTransport.check_health()` 每控制周期查路径/fd/节点身份/ioctl，拔掉或重枚举立即 `disconnected`/`port:null`/`last_disconnect_reason`，关闭旧fd并自动重检；前端2s内离线。若仍在线先重启加载新代码并用 `ps`/`/proc/<pid>/fd` 查旧进程 |
| 云台状态 error / ACK timeout | `last_ack/ack_timeouts/protocol_errors/last_command/serial_open_trace/handshake_warning` | 检查MCU固件CRC/波特率/回显角度/TTL/接线共地；先Loopback/PTY无硬件测试通过，再查真实MCU；STOP后需下一次enable PAN_SET才恢复 |
| 跟踪一直 lost / observations=0 | `/api/tracking/status` 的 state/last_error/parameters；`/api/status` 雷达connected/geometry enabled；`camera`和帧年龄 | 先恢复雷达与geometry；无目标/空帧会lost/coasting；仅用有限 `global_x_m/y_m` 及 `speed_m_s`（m/s径向），`max_frame_age_s=.5` 会丢过旧帧。若D显示B_fallback看fallback_reason/speed_measurements_rejected；默认B，可切换D对比 |
| 跟踪切换不生效/重启复位 |  `/api/tracking/status` 的 algorithm/available_algorithms/latest/steps；配置 tracking.algorithm | 运行时 `POST /api/tracking/algorithm {"algorithm":"D"}` 不写回配置且重置航迹/待处理，重启回 `tracking.algorithm`（默认B）；reset仅清航迹；未知算法422。已有后端自动跟随桥接（`GET/POST /api/gimbal/follow`）和前端紫色融合/跟踪位置；底栏已接自动联动开关和目标单/多切换下拉，仍无独立历史跟踪轨迹面板；D需标定σv后再考虑使用 |


## 当前分支新增功能与操作（2026-12-20）

> 本节是增量，不替代上文 P5-A 手册。详细协议/实现：[docs/gimbal_serial.md](./docs/gimbal_serial.md)、[docs/tracking.md](./docs/tracking.md)、[docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)；当前服务默认配置 `gimbal.enabled:true/port:auto/loopback:false`、`tracking.enabled:true/algorithm:B`、`server.host:0.0.0.0`。

### 1. 云台手动控制与状态

- 先看 `curl -fsS http://127.0.0.1:8100/api/gimbal/status`（或当前实际IP）：`state` 只有连接真实串口并打开成功才 `connected`；无硬件/路径消失 `disconnected`，ACK超时/协议错为 `error`，配置关闭为 `disabled`。检测候选：`curl -fsS "$BASE/api/gimbal/ports"`：列出 `/dev/ttyUSB*`/`ttyACM*` 的 by-id/厂商/型号/VID/PID/分数；已配置雷达端口 `excluded:true`；只剩唯一物理USB串口才自动选，多个候选 `ambiguous` 时在 `config.yaml` 设 `gimbal.port: /dev/serial/by-id/...` 或 `gimbal.port_hints: ["唯一厂商/型号文本"]`，重启。不向候选口发探测帧。
- 手动 aim（仅在可信网络）：`curl -fsS -X POST "$BASE/api/gimbal/aim" -H 'Content-Type: application/json' -d '{"bearing_deg":30,"hold_ms":1500}'`。`bearing_deg` 全局前方0°、右正左负，内部限幅±135°；`hold_ms` 默认 `target_timeout_ms=1000`（50..600000）。后台10Hz在租约内发带TTL350ms的PAN_SET并按180°/s限速；租约过期不再发PAN_SET，真实MCU应按TTL回中/失效保护（Loopback虚拟MCU只协议/行程，不模拟真实TTL/PWM）。`curl -fsS -X POST "$BASE/api/gimbal/stop"` 清目标并请求STOP，最多等约2s返回状态；下一次显式enable PAN_SET才恢复。无可用端口 aim返回503、禁用409、参数错422。
- `gimbal.enabled`、波特率、行程270/中位135/±135、direction、PWM理论500..2500us、限速180°/s、DTR/RTS释放+1.5s boot delay 等见 `config.yaml` 与 docs。**`pwm_us` 只是状态里的理论值，PWM由MCU固件产生，本仓库无固件且实物未验证**；先空载限流再标定行程/限位/方向/回中/速率/TTL/ACK；不要直接大角度驱动未标定舵机。
- **物理掉线修复**：`SerialTransport.open`保存节点身份，后台每控制周期查路径、fd、节点身份和 `in_waiting` ioctl；拔掉USB/by-id消失/重枚举为不同节点时立即关旧fd、清 `port`、state `disconnected`、记录 `last_disconnect_reason` 并自动重检，读写异常同样降级。前端 `Monitor.tsx` 的 `useLive` 每2s轮询 `/api/status`，所以底栏从“在线”变“离线”。原P5-A“云台与自动联动当前不可用”已更新：云台状态/手动API和后端自动跟随都可用；2026-12-21后续前端“自动联动”开关也已接线，控制状态用 `/api/status` 的 `gimbal_follow` 或 `/api/gimbal/follow` 查看。

### 2. 目标跟踪 B/D（当前为单主目标，API 查看）

- `config.yaml` `tracking.enabled:true, algorithm:B` 默认纯位置 CV-Kalman（MATLAB updateTracker 的 SI 移植）。`GET /api/tracking/status` 查看：`state`(disabled/unavailable/waiting/running/error)、`algorithm`、`available_algorithms:["B","D"]`、`steps/observations/frames_seen/fallback_steps/effective_engine/latest/parameters/last_error`。`latest` 是最近 TrackResult：`status` tracking/coasting/lost、`x_m/y_m/vx_m_s/vy_m_s/speed_m_s/position_std_m/velocity_std_m_s/predicted_x_m/predicted_y_m/used_meas/used_radars/details`；无雷达时 `state=running`但observations=0、latest lost属正常。
- D（径向速度辅助 CV-EKF）在 B 的位置更新后按每雷达最多一个有效速度更新：`details.engine="D"` 表示本步有速度成功；`B_fallback` 表示本步退回B后验（`fallback_reason`：speed_missing/speed_channel_disabled/speed_gate_exceeded...，另有 `speed_measurements_rejected`）。`radial_speed.enabled:false` 时 D 每步与 B 数值一致。默认 `measurement_std_m:0.055`、`radial_speed.measurement_std_m_s:0.10` 等是未标定占位值；先用B采真实数据，按部署文档标定后再保守启用D并比较位置/速度/0.18s预测误差。
- 运行时切换（不写回配置，重启回到config值；切换会重置航迹/pending/steps）：`curl -fsS -X POST "$BASE/api/tracking/algorithm" -H 'Content-Type: application/json' -d '{"algorithm":"D"}'`；切回B把值换"B"；`curl -fsS -X POST "$BASE/api/tracking/reset"` 仅重置。`/api/status` 顶层新增 `tracking`、`gimbal_follow` 摘要。未知算法422，tracking禁用409类/几何不可用状态 unavailable。**2026-12-21**：新增 `WS /ws/tracking`（每次revision变化推送 `latest` TrackResult等）驱动前端实时紫色菱形融合/跟踪位置；没有独立跟踪轨迹面板/算法切换按钮，切换仍用API。后端独立桥接 `GimbalFollowBridge` 已自动驱动云台（默认配置 `tracking.gimbal_follow.enabled:true`），详见下节。
- 跟踪服务只接受雷达 `connected`、timestamp年龄≤`max_frame_age_s:0.5` 的新帧全局坐标；无 geometry（`global_x_m/global_y_m`）时不可用。算法层在 `backend/tracking/` 可注册替换（见 docs/tracking.md 的 Protocol/AlgorithmRegistry），默认单主目标，不含多目标关联/去重/历史轨迹持久化。

### 3. 当前分支运行/测试与文档

- 当前树莓派实测环境 Python 3.13.5（原目标3.11）、Node v20.19.2/npm9.2.0（可 `npm run check`/`build`）；无硬件/回环测试 `~/.venvs/radarsense/bin/python -m unittest discover -s tests -v` 当前 **86 项通过**（几何/云台固定字节/限速/ACK/串口识别/PTY虚拟MCU/**路径消失掉线**/B的MATLAB数值回归/D回退/切换/自定义算法注册/**自动跟随桥接方位、暂停恢复、丢失/过期/云台离线清目标、live snapshot revision、单目标去重/优先双雷达/3帧重捕/slot改名、多目标稳定航迹/模式切换、方位平滑/死区**）。**2026-12-21**：已检测到3个CH340串口（A/B雷达+云台）、H65相机 video0；`/api/status` 两雷达connected约11Hz、相机connected 1280x720约20fps、云台connected ttyUSB0 by-id；这些都是真实在线，不是仍无硬件。
- 新增详细操作/标定要求：[docs/DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)（雷达/相机/云台机械、接线、安全、静态位置/速度/相机光轴/像素—方位/PWM/行程/TTL/ACK/掉线验收表）；跟踪选型对比 [RADARSENSE_TRACKING_SCHEME_ANALYSIS.md](./RADARSENSE_TRACKING_SCHEME_ANALYSIS.md)。仍待完成：完整实物标定/PWM限位/TTL验收、多目标关联/人数去重、自动报警、自动抓拍准确率；**树莓派欠压/重启必须先处理**。自动跟随桥接已实现并实物验证，详见下节。


### 4. 2026-12-21 增量：前端融合位置、自动跟随与供电告警

**前端融合/跟踪位置（需刷新页面加载新 dist）**：无硬件时已 `npm run build`，`index.html` 引用新带hash资源；打开实时Live后 `useLive`额外连接 `/ws/tracking`（断线重连），统一图新增紫色菱形标记（`data-fused`），图例有“融合位置”。标记坐标取 `TrackResult.x_m/y_m`（跟踪器估计，非原始简单平均）；tooltip显示X/Y、速度、0.18s预测、`used_radars`、`used_measurements`、算法及details.engine。`used_radars`同时含A和B时标签 **“融合 A+B”**；单路更新或coasting时显示“融合位置”（coasting虚线半透明，预测滑行）。只有通过位置门限并在 `fusion_radius_m=0.35` 内聚类的观测才等权融合/进入同一航迹；A/B相距超阈值、属于不同反射点/目标时不会强行平均。Replay不订阅实时tracking、不画融合点。当前跟踪仍单主目标，如果A/B各自报告不同目标，图中紫色点只跟随当前那一条主航迹，另外的A/B原始点仍按原颜色显示。若希望重合区稳定出现“融合 A+B”，需保证两路观测投影后的距离在门限内，否则先按标定文档校几何/安装。工具/状态：`GET /api/tracking/status` 的 `used_radars/used_measurements/effective_engine`；WS `/ws/tracking` 推送 revision-stamped `{state,algorithm,latest,...}`。

**自动跟踪→云台（默认启用）**：`config.yaml` 新增 `tracking.gimbal_follow: {enabled:true, center_x_m:0.0, center_y_m:-0.12, rate_hz:20.0, hold_ms:300, max_track_age_s:0.5}`（2026-12-24机械后移后；旧0为历史，需与排除圆圆心同步）；独立桥接 `backend/gimbal_follow.py` 读取有效的 `latest.predicted_x_m/predicted_y_m`（0.18s前瞻，累计估计点位），相对云台轴心 `(center_x_m,center_y_m)` 求 `bearing=atan2(dx,dy)`（度，右正），以20Hz调用云台服务刷新300ms目标租约。`predicted`缺失退回当前估计x/y；tracking非running/无latest→停止；latest未初始化或非tracking/coasting→停止并清目标；tracking快照年龄>0.5s→停止；云台串口断线/无端口→清目标停止。平台侧只发带TTL的PAN_SET并按180°/s限速；真机TTL/STOP仍由MCU固件落实。状态：`GET /api/gimbal/follow`（或 `/api/status` 的 `gimbal_follow`）查看 `state`：waiting=等待有效track；active=正在跟随；paused=被手动操作停用；tracking_lost/stale_track/no_track/gimbal_unavailable/error=无有效输入已停止；另看 `reason/last_bearing_deg/last_input_x_m/y_m/commands/last_action_age_s`。`commands`是桥接调用次数（20Hz），实际串口发送次数看 `/api/gimbal/status` 的 `frames_sent/acks_ok`。**暂停/恢复**：`curl -fsS -X POST "$BASE/api/gimbal/follow" -H 'Content-Type: application/json' -d '{"enabled":false}'` → 桥接paused并请求STOP，`frames_sent`不再增长（安全停止）；`-d '{"enabled":true}'` → 恢复自动跟随；`/api/gimbal/aim` 和 `/api/gimbal/stop` 手动操作也会先暂停自动跟随（避免被覆盖），要恢复自动跟随需再POST follow true。前端底栏“自动联动”开关现已接线（点击调用同一个follow接口，状态由真实 `gimbal_follow.enabled` 决定）；若不想自动跟随可点开关或POST false，也可把配置 `gimbal_follow.enabled:false` 重启。

**本次实机诊断结论（2026-12-21）**：下位机控制部分与Pi协议兼容。停止状态发STOP得到ACK `acked_type=2,status=0,applied_angle=135.00°`；随后连续PAN_SET在10–12ms内收到正确ACK，0超时/0协议错误；启用上面桥接后 `gimbal_follow.state=active`，跟踪预测方位约20–56°时 `travel_deg`相应变化，`frames_sent==acks_ok`（实测数百帧）；POST follow false后last_command=stop、frames_sent不再增长且ACK ok，重新true后恢复发送。可见“舵机没有联动”的直接原因是Pi侧之前只实现了手动aim/stop而**没有跟踪→云台桥接**（本轮已补），不是下位机不响应。
**另发现树莓派供电问题（必须处理）**：运行期间 `vcgencmd get_throttled` 返回 **`0x50000`**（bit16欠压已发生、bit18节流已发生），dmesg出现多次 **`hwmon hwmon3: Undervoltage detected!`**（如12:08:44、12:10:25、12:10:47），并伴随SSH掉线、8100拒绝连接、Pi uptime复位（多次重启）；重启后可用但会反复。这是树莓派电源/线缆/同时带载（舵机大电流）问题，不是下位机协议问题。处理：使用足额树莓派5电源（如官方5V/5A）和短粗USB-C线；舵机用独立5–6V电源且与MCU/树莓派共地，不经GPIO取电；可先只接Pi+H65+雷达测 `vcgencmd get_throttled`（开机后应0x0，负载下bits0–3保持0，重插后bits16–19不应再全1），再看dmesg无Undervoltage；供电未稳定前不要让自动跟随无人值守运行。原硬件/标定要求仍见 [DEPLOYMENT_AND_CALIBRATION.md](./docs/DEPLOYMENT_AND_CALIBRATION.md)。


### 5. 2026-12-21 后续：严格单目标、多目标开关与抖动抑制

**为什么多目标会干扰**：旧B/D只有一个主航迹，但会把350mm内**同一雷达多个slot也等权平均**（现场曾出现 `used_radars=['A','A']`，`used_measurements=2`），既不是“选最准的”，也会把同雷达重复/旧鬼影混入位置；初始只按离固定焦点(0,3m)最近选，不优先更可信的双雷达互证。现场反馈B1→B2换位后相机仍指B1：本质是slot不是身份，旧门限拒绝新位置后旧状态coasting外推旧位置最长1s，A↔B切换同理；若旧B1鬼影持续被雷达实测，纯雷达无法判断哪一个是真人（此项限制未消失）。

**默认严格单目标（`tracking.target_mode:single`）**：每次融合每雷达最多一个观测（掉同雷达重复）；初始化/重捕优先A+B两路互证簇，同等支持度才按 `init_focus_m=(0,3)m`；锁定后按预测位置门限跟踪，**slot改名不是换目标**。快速换位超出旧门限时，`reacquire_after_missed_frames:3`（10Hz≈0.3s）连续3次有观测但旧门拒绝→丢弃旧速度/旧位置，按最新可信候选重捕（API `latest.reinitialized=true, details.reacquired=true`）；无任何目标的遮挡仍按max_missed_frames=10 coasting后丢失。`prefer_dual_radar:true`、`reacquire_after_missed_frames:3` 在 `config.yaml tracking` 下。缓步连续移动且在旧门内不会重捕，永远沿用同一航迹；A/B切换只要全局投影与上一状态连续就能更新，不再由某个slot/雷达固定持有。**若旧B1鬼影一直存在且连续被测量，自动逻辑仍可能锁B1；需先按几何/安装/反射排查或使用多目标观察，后续可加人工选择/相机确认，不能靠调大融合半径掩盖。**

**可选多目标（实验，`target_mode:multi`, `max_tracks:3`）**：`POST /api/tracking/mode {"mode":"single"|"multi"}` 或底栏“目标”下拉运行时切换（不写回配置，重启回single；切换重建航迹会清空当前跟踪、镜头短暂停/重捕）。后端 `backend/tracking/multi.py`：多条独立B/D核心，逐雷达一对一贪心最近邻+马氏门限，未解释观测优先A+B配对生成新航迹、不把350mm内已有航迹的重复同雷达槽另建轨；每条有稳定 `track_id`，`latest.tracks` 返回全部，顶层 `latest` 是primary；旧primary仅coasting而另一条在测时primary立即交接。前端紫色菱形按tracks画多点并标 `#1/#2...`，单目标时只画主点。**这是轻量GNN式实验实现，不是JPDA/MHT：交叉/遮挡/相距<350mm/持续鬼影可能串号或合并；默认不要用它自动驱动舵机，先single。** 无新轨置信度确认，观测出现即可成轨；算法仍单目标B/D每轨独立。

**AB融合抖动处理**：旧同雷达重复平均、0/1/2路观测交替导致R_eff/增益跳变、10Hz滤波预测点经20Hz桥接/PWM放大小噪声。已改每雷达≤1观测、优先A+B、3帧重捕；`tracking.gimbal_follow` 新增 `smoothing_alpha:0.35`（方位低通，1=关）、`deadband_deg:0.5`（小变化保持并继续刷新租约）、`reset_jump_deg:30`（重捕/大跳直接重置，不慢扫）。状态 `last_raw_bearing_deg` 对 `last_bearing_deg` 可看平滑效应；目标丢失/过期/离线/暂停清平滑器，恢复首帧直接取新方位。`GimbalService` 10Hz限速/TTL/ACK未改。**12:57–12:58实机补测**：连续8s共81个更新全部 `used_radars`同时含A+B、`used_measurements=2`（single，tracks=[]）；raw方位一阶差分RMS0.528°/max1.692°→桥接平滑输出RMS0.464°/max1.187°，travel差分RMS0.495°；同期target在动（raw约17.8°→13.9°→21.6°），不是纯噪声，只能说明平滑链路真实生效、不能宣称抖动已清零。仍需核对A/B同目标投影一致性（历史曾差约1.55m，P4）并按静止/匀速分段做最终量化验收；仅通过单元测试不代表现场已清零。

**硬件调试记录**：全部写入 [docs/HARDWARE_DEBUG_LOG.md](./docs/HARDWARE_DEBUG_LOG.md)：P0 Pi欠压`get_throttled=0x50000`/多次Undervoltage/重启（需足额电源，舵机独立供电共地）；P1 3×CH340无唯一序列号、ttyUSB编号重启会变、by-id曾指B雷达，以by-path+自动排除为准；P2 下位机STOP/PAN_SET全部ACK status0约10–12ms/0超时，原不联动是Pi缺少跟踪→云台桥接；P3同雷达多槽重复/抖动及改法；P4同目标A/B投影不一致。实机新版本PID33128快照：雷达A/B、相机、云台connected，tracking single/B running，早期一次 `used_radars=['B'],used_measurements=1`，follow active，frames/acks继续增加；运行时切multi得到 `latest.tracks`非空，再切single恢复。**后续12:57–12:58连续8s采样81/81更新为A+B `used_measurements=2`（single），`latest.tracks=[]`；gimbal.frames_sent≈acks_ok持续增加（该时段995→1010）、0超时/0协议错误**，证明了真机A+B融合链路。`59`项单测通过；前端已重建（需刷新）。


### 6. 2026-12-21 第9轮：点击选择要跟踪的目标；未选择时优先变化幅度最大

**如何点选**：刷新页面（新 dist `index-BfK4vVRq.js` / `index-DPbrOTgg.css`）。在实时统一图中点击某个原始A/B点，或在右侧“目标数据”表格点击对应行。目标必须有 `global_x_m/global_y_m`（几何已启用）；前端调用 `POST /api/tracking/select {"x_m":全局X米,"y_m":全局Y米}`，锁定距该点最近的当前候选航迹。紫色菱形/图例可见文字改为 **“当前跟踪目标 · A+B融合 / 单雷达”**，若多目标模式primary带 `#id`，其余候选标“候选目标 #id · …”；悬停tooltip仍显示X/Y、速度、0.18s预测、`used_radars`（融合来源）、`used_measurements`、算法engine、模式、航迹、coasting，**融合信息没有删掉，只是标题改成当前跟踪目标**。

**如何取消/自动选择**：目标数据标题旁显示状态：手动时“已选跟踪目标”并出现“清除选择”按钮（`POST /api/tracking/clear_selection`）；自动时显示“自动选择 · 变化幅度最大”。再次自动后主航迹按最近运动范围重选，不需要重启。底栏原来的“目标 单目标/多目标”与“自动联动”开关仍在；选择跟踪目标不会暂停自动联动，云台跟随primary。手动 `aim/stop`仍会暂停自动联动，可用底栏开关/接口恢复。

**手动目标的规则**：点击只是按全局坐标选最近已有航迹（默认single内部最多 `max_tracks:3` 条候选；只显示一条当前紫点，`latest.tracks=[]`，`details.track_count`是内部候选数），不是人脸身份。选定目标若短暂漏检≤`selection.grace_frames:2`帧（10Hz约0.2s）先保持原目标coasting；之后若原目标仍无更新且有其他正在tracking的候选，就选距当前anchor**最近的在测目标**，primary/anchor一起跟过去（实测测试选右侧1.0m目标，消失2帧后回退到0.45m中间目标，而非-1.0m左目标；仍为manual模式）。若原目标持续有鬼影观测/其他候选更远或交叉遮挡，仍可能跟错；此时点目标重新选或“清除选择”，并先查安装/反射。原目标完全消失约0.3s后trigger邻域回退；没有任何在测候选则继续等/旧航迹到lost。

**未手动选择时如何选“变化幅度最大”**：`tracking.selection.motion_window_s:1.5` 秒内对每条正在tracking的候选计算“实际更新时的滤波估计位置两两最大欧氏距离”＝`motion_amplitude_m`；优先最大者。若幅度并列或仍为0，用滤波器瞬时二维速度`|v|`早启动/打破并列；`switch_margin_m:0.05m`为滞回，挑战者幅度比当前高≥5cm才换，避免噪声频繁切换（若两者幅度都<5cm，速度高>0.1m/s可早启动）。目标走/来回范围越大分数越高；停下后旧位置点1.5s窗口会老化，分数下降；另一目标开始更大运动后会切过去。例：测试中左站右动先切右目标，左开始大幅移动后又切回左。它是运动显著性启发，不是人体识别；拥挤/多径/快速交叉可能选错，现场用点选手动锁定更可控。

**API/状态查看**：`GET /api/tracking/status` / `/api/status` / WS `/ws/tracking` 新增 `target_selection:{mode:"auto"|"manual",anchor_x_m,anchor_y_m,selected_track_id,selected_motion_amplitude_m,motion_window_s,switch_margin_m,grace_frames}`；`latest.details`有`target_selection/selection_mode/motion_amplitude_m/track_count`。`revision`改变时WS会推。`POST /api/tracking/select`（无tracking503，缺x/y或自定义不支持422），`POST /api/tracking/clear_selection`；`reset`保留manual anchor；`POST /api/tracking/mode`切换single/multi保留manual anchor并重建候选；自定义算法没有点选能力（422）。配置：`tracking.selection: {grace_frames:2, motion_window_s:1.5, switch_margin_m:0.05}`、`max_tracks:3`在`config.yaml`。详细算法见 [docs/tracking.md](./docs/tracking.md) §8。

**实机与测试（2026-12-21第9轮）**：新代码 PID53188；自动选择时两个原始A/B目标、`details.track_count=2`但single只输出1主航迹，`target_selection.mode=auto,selected_motion_amplitude_m≈0.04–0.075m`；点A原始目标后`mode=manual,selected_track_id=1`，0.5s后latest约`(0.102,0.091)m,used_radars=['A']`，`gimbal_follow.state=active`；清选择后回auto并继续跟随。新增`tests/test_target_selection.py`8项（自动最大幅度/再切回、manual最近目标/grace2后回退最近在测邻居/anchor跟随、clear回auto、multi primary选择/全部轨仍返回、配置校验、服务API/跨模式保留、自定义算法拒绝）；总 **86项通过**，`npm run check/build`通过。浏览器需刷新；仍待现场多目标交叉/持续鬼影/供电与A/B几何标定验证，详见[硬件在环调试日志](./docs/HARDWARE_DEBUG_LOG.md)。


### 7. 2026-12-24：云台近距离干扰抑制（四层防御，初始参数需标定）

**问题/根因**：云台相机转动时，LD2450会把云台/相机附近的转动金属、电机、支架及多径当成近距离运动目标；旧关联可能把这个近处观测当成远处真人航迹的更新，将航迹吸到云台附近（track stealing），云台随后跟着假目标转，形成正反馈。机械原轴心(0,0)距两雷达约213mm，相对朝向约60.4°，正压±60°扇区边缘。机械优化后轴后移`(0,-0.12)m`、相机抬高约120mm、底框700×500mm；本分支把轴心配置同步到`tracking.gimbal_follow.center_y_m=-0.12`与`tracking.gimbal_exclusion.center_y_m=-0.12`。两者**必须一致**，重新机械测量后同时改。

**四层防御（代码落点详见 [docs/tracking.md](./docs/tracking.md) §10）**：
1. **观测预过滤（进融合/跟踪前）**：每雷达每个目标，雷达本地range<`near_gate_m:0.45m`、全局`hypot(x,y)<global_near_radius_m:0.50m`、全局`y<global_min_y_m:0.30m`，或落入云台排除圆（圆心0,-0.12，半径静止`0.20m`/运动期`0.28m`）→直接丢弃。局部`|angle|>edge_angle_deg:55°`只标记低可信：可维持已有航迹，不能起始新航迹。过滤发生在进融合/跟踪前，不修改雷达名义几何或350mm融合门限。
2. **云台运动联动**：`GimbalService`从PAN_SET **ACK applied_travel**差分算角速度，并记录实际改变行程的命令时间，`/api/gimbal/status.motion`与`tracking.defense.last.gimbal_motion`可见。`|ω|>2°/s`或运动命令后`300ms`内→运动期：禁止新航迹起始（已有航迹照常预测/更新），排除圆用0.28m；运动标记结束后还需`200ms`才恢复起始计数。
3. **关联门控防吸航迹（关键）**：观测对航迹预测位置创新超过`max(max_innovation_m:0.35m, v_max_m_s:3.0*dt + 3σ)`拒绝；协方差马氏距离门限`9.21`；径向速度与预测径向速度差>`1.5m/s`且位置创新>`0.2m`拒绝。被拒观测进未关联池，航迹本步纯预测滑行；连续滑行超过`max_coast_frames:5`才删除，合格观测出现立即恢复。默认单目标模式对通过第1层和门控的观测，按**与航迹预测的欧氏距离最近**选；不按雷达距离最近/信号最强/slot编号选。
4. **航迹起始确认**：新航迹要连续`5帧`合格观测且帧间位移<`0.35m`；同一帧A+B投影差<`350mm`互证时可缩短到`3帧`。边缘低可信、云台运动期/恢复冷却期观测不计起始计数；中间空帧/低可信帧会重置连续streak。新航迹确认前不显示/不成为主目标。

**完整配置**：`config.yaml tracking`下 `near_gate_m:0.45, global_near_radius_m:0.50, global_min_y_m:0.30, edge_angle_deg:55, gimbal_exclusion:{center_x_m:0,center_y_m:-0.12,radius_m:0.20,radius_moving_m:0.28}, gimbal_motion:{omega_threshold_deg_s:2.0,blanking_after_cmd_ms:300,init_resume_delay_ms:200}, association:{max_innovation_m:0.35,v_max_m_s:3.0,mahalanobis_gate:9.21,radial_speed_diff_max_m_s:1.5,max_coast_frames:5}, initiation:{confirm_frames:5,confirm_frames_dual:3,max_step_m:0.35,max_tentative:6}`；`gimbal_follow.center_y_m:-0.12`同步。全部参数含义/调大调小影响/机械联动项见tracking文档§10.3表；这些是初始值，不能当已标定最优。

**查看诊断**：`GET /api/tracking/status`或`/api/status`返回`tracking.defense:{totals,last,config}`。`totals`累计 `input/kept/dropped_near_gate/dropped_global_near/dropped_global_min_y/dropped_gimbal_exclusion/low_confidence_edge/init_blocked_observations`；`last.gimbal_motion`显示moving/init_allowed/reason/omega/命令年龄/冷却；`last.filter.exclusion_radius_m`静止0.20/运动0.28。`latest.details.tentative_count`是尚未确认的候选数，`track_count`是已确认内部候选。`GET /api/gimbal/status`的`motion.omega_deg_s/last_motion_command_age_ms/last_applied_travel_deg`来自真实ACK/下发记录。

**实机验收三项（必须现场人工执行，不能以单元测试/启动烟测代替）**：
- **无人、云台连续往返转动2分钟：确认航迹数=0**（记录`latest.initialized/status/track_count/tentative_count`，统计假track数/时刻/坐标与defense计数）。
- **人在3m处、云台自动跟随：航迹不跳到0.5m内**（记录x/y、travel、follow状态、defense，统计`hypot(x,y)<0.5`次数/最短距离并留视频）。
- **人从5m走到1m：航迹连续不断、不被吸、近距离门不误杀**（记录tracking状态/位置/used_radars/reinitialized每100ms，到1m仍initialized且hypot>0.8m）。详细记录字段见部署文档§10.3。
- 尚需同时记录A/B投影差（用作融合质量，不超过350mm才融合）；测量参数/失败坐标写入HARDWARE_DEBUG_LOG。**已知局限**：多径鬼影可能在远处（>0.5m）通过第1层，需现场查反射；扇区边缘降权会使侧方真目标起始延迟；5/3帧确认/运动期空白+200ms恢复会增加新目标显示延迟并可能被快速遮挡重置；参数未实机标定。此前供电/USB/几何问题仍未由本软件修复。

**测试/交付**：新增`tests/test_near_defense.py`18项（单目标选最近预测、硬门/马氏/速度、max coast、5/3帧/帧间<.35断streak、边缘不计数、云台运动期禁起与恢复、GimbalService回环motion等），总**86项通过**（`~/.venvs/radarsense/bin/python -m unittest discover -s tests -v`）；本分支`fix/gimbal-near-interference-tracking`软件已实现并启动烟测（PID19562），但三项实机验收未完成，详见 [docs/HARDWARE_DEBUG_LOG.md](./docs/HARDWARE_DEBUG_LOG.md) §6。


[返回项目首页](./README.md) · [查看接口与实现](./DEVELOPMENT.md)
