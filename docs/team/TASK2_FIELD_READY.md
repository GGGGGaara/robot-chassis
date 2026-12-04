# 任务二实车验收准备与现场顺序

新场地没有可用参考地图时，使用[新场地实时导航入口](TASK2_LIVE_MAP.md)。本页后续操作适用于已具备参考地图的验收场地。

本文件是当前现场执行入口，配合 [安装与使用说明](TASK2_RELEASE.md)。只完成任务二，沿用 Navigate v0.1。当前离线准备不能证明真实到达、物理尺度、精确外参、整车上部净空或动态避障通过。正式 A/B 尚未登记，历史标点与合成 A/B 不作为现场地点。

## 现在已准备的工具

| 工具 | 用途 | 执行边界 |
|---|---|---|
| `start_task2.sh --check` | 检查环境、源码覆盖、地图绑定、启动配置、ROS 包及本地回环路由 | 不启动 ROS 节点、不接触 CAN、不修路由；可选诊断，不是每天新增的人工门槛 |
| `create_destinations.py` | 用实测 map x/y/yaw 创建两个地图哈希绑定的地点 | 不覆盖已有文件；填写真实数据后使用 |
| `task2_field_client.py` | 通过同一个 Navigate Action 请求具名目标，取消自己的任务，保存原始回执 | 默认只显示计划；显式 `--execute` 才发目标，不发布速度、不调用解锁服务 |
| `task2_report.py` | 分开统计 physical / synthetic_ros / bag，并复核位置、朝向及保存的停车证据 | 仅审计，不控制车辆，不将轮速积分当尺量 |

Linux 命令从仓库根目录运行。可选离线诊断如下。

```bash
bash tracer_navigation/start_task2.sh --check
```

如需保存，增加 `--output /absolute/new-report.json`，已有文件不会覆盖。`passed=true` 只表示离线依赖检查通过，不能代表实时就绪。未登记地点和估计外参会单独提示。路由失效时使用已有 `prepare_ros_loopback.sh`；不通过增大 Action 超时掩盖通信问题。

## 接车后的启动与登记

1. 接线与供电，现场保持硬件急停可用。在仓库根目录打开管理员 PowerShell。

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\tracer_navigation\prepare_windows.ps1" -Connect
   ```

2. Ubuntu WSL：

   ```bash
   bash tracer_navigation/prepare_wsl.sh
   bash tracer_navigation/start_task2.sh --execute
   ```

   页面为 `http://localhost:9880/`，初始不解锁，不自动恢复旧任务。核对新鲜定位、感知、轮速、门控及地图方向；日常不要求重复零速脉冲、前进/左转、签署或指纹验收。安装或方向有变化时做对应维护检查。

3. 在实际场地选定短距离、可观测通行的 A/B，记录 map 坐标、期望朝向、参考地图 SHA256、现场照片编号和尺量方式。采用 [现场记录模板](TASK2_FIELD_RECORD_TEMPLATE.md)。记录值不能从旧网页标点直接搬用。

4. 在另一个 WSL 终端按实际值创建文件；下列大写变量均需填写，不是示例地点：

   ```bash
   source tracer_navigation/ros_env.sh
   source tracer_navigation/task2_ros_env.sh
   python tracer_navigation/create_destinations.py \
     --a "$AX" "$AY" "$AYAW" --b "$BX" "$BY" "$BYAW" \
     --output tracer_navigation/local_destinations/site.json
   ```

5. 等待无活动任务，正常退出统一入口；在启动它的终端设置 `TRACER_DESTINATIONS` 后重新启动。运行中不替换地点文件。

   ```bash
   export TRACER_DESTINATIONS=tracer_navigation/local_destinations/site.json
   bash tracer_navigation/start_task2.sh --execute
   ```

不要同时运行 MOCK Navigate、旧 `tracer_adapter` 或另一套同名 Nav2/TF。`--preview` 不启动底盘驱动，但会启动其他后端；离线检查使用 `--check`。

## 现场用例与证据

所有目标都显式提交，不自动重试。先完成短程及两点闭环，再扩展整层。下表异常测试各使用单独任务；定位失效测试应采用可恢复的数据源隔离，保持独立门控和轮速链运行，不通过修改保护阈值模拟通过。

| 编号 | 测试与方法 | 通过条件与记录 |
|---|---|---|
| F01 | 页面提交短距离相对目标；首轮选开阔、实时已观测路线，建议 0.3–0.5m，受现场条件约束 | 保存冻结起点/目标；对照原始/平滑/碰撞检查后/最终速度、轮速积分、LIO 位移、尺量。不按固定脉冲凑距离 |
| F02 | A/B 交替，各 3 次；登记朝向分别验证 | 每次 Nav2 成功，停车后位置误差 ≤0.20m、朝向误差 ≤0.15rad，停车证据完整，Action 为 SUCCEEDED 且 success=true；六次均入表，失败不删除 |
| F03 | 具名客户端请求 `__unregistered_field_target__`，先确认它未登记 | 明确 unknown_target、success=false，不启动导航；不计入真实地点到达率的分母 |
| F04 | 对足够长的具名目标使用 `--cancel-after`；时间应早于到达 | Action CANCELED，后续输出停止，收到撤销后新的轮速和门控证据；仅“已请求取消”不算通过 |
| F05 | 独立启动会话中将服务 mission_timeout_sec 临时设短，执行未能在限时内完成的目标 | mission_timeout、失败结束且停车确认；不能用客户端超时冒充服务端超时。测试完恢复原值并重启 |
| F06 | 真实登记且位于地图内的目标，现场通路确实封闭 | 明确规划失败、不可达或限时失败；记录真实原因，不将“没有路线”伪称成功，不因网页历史障碍拒收 |
| F07 | 行驶中可恢复地隔离定位数据源，保留门控和独立轮速 | 定位过期停车，任务明确失败，不恢复后自动续跑；保存断流/停车时间、速度链及故障原因 |
| F08 | 在车体扫掠路径上放置可被雷达观测的障碍，再移走；障碍位置与人员保持分离 | 障碍出现时停车/等待，移除后仅在实时观测允许时继续；记录降速、近车保护和扫掠状态，不推断上部全部净空通过 |
| F09 | F01/F02/F08 过程中检查模型状态与保存产物 | 有新鲜点云、持续模型记录和对应快照；模型异常单列，不能冒称建模通过；关键感知失效仍停车 |

F05 的临时限时可在无任务、正常退出后编辑 `robot.yaml` 的 `task2.mission_timeout_s`，例如 3–5 秒；保存改前/改后值，测试结束恢复 180 秒并重启。不要修改共享接口、调度策略或感知/轮速时效。客户端 `--deadline` 默认 240 秒，取消窗口 20 秒，须覆盖服务端任务和停车时间。

F07 可核对统一启动日志中 `lio_bridge` 的唯一 PID，短时对该进程发送 SIGSTOP，约 1 秒后发送 SIGCONT；只操作核对过的单一进程，保持独立门控、底盘驱动和轮速反馈运行。记录实际触发原因；该进程同时承载感知，可能先报感知失效或门控故障，这只能证明组合断流停车，不能冒称纯定位失效验收。若未取得单独定位失效证据，相关项继续标记待验证。恢复进程后不恢复旧任务。

停车证据要求：解除使能响应成功、Nav2 已结束、门控未使能且输出为零、停止请求之后的新轮速至少 3 个不同样本、连续稳定至少 0.15 秒。轮速线速度绝对值 <0.01m/s、角速度绝对值 <0.02rad/s。实时新鲜度由服务判断，离线工具复核回执结构和数值。停车无法确认时停止后续任务并处理现场问题，不自动清锁或重试。

## 具名目标与取消命令

在另一个 WSL 终端加载环境，每次使用新的输出文件名：

```bash
source tracer_navigation/ros_env.sh
source tracer_navigation/task2_ros_env.sh
# 只显示计划，无 ROS 初始化或动作请求
python tracer_navigation/task2_field_client.py --target A
# 真正请求 A；仅接车、登记及实时就绪后执行
python tracer_navigation/task2_field_client.py --target A --execute \
  --output tracer_navigation/results/field_session/client/A_01.json
# 取消自己的 B 任务；2 秒仅为测试设置，须确保尚未到达
python tracer_navigation/task2_field_client.py --target B --cancel-after 2 --execute \
  --output tracer_navigation/results/field_session/client/cancel_01.json
```

客户端 Ctrl+C/终止信号会请求取消并继续等待结果；若接收或结果仍无法确认，回执保留 `*_unconfirmed`，现场按急停/停车处理。进程强杀、终端消失和取消响应都不独立证明车辆已停。网页“停止导航”只管理网页提交的坐标任务，具名任务由其客户端取消。

## 记录、汇总与版本

- 任务服务原始回执：`tracer_navigation/results/task2_runs/*.json`；客户端副本：所选 `--output`。一次试验只取其中一份参与汇总，避免重复计数。服务目录含旧试验，先按本次 task_id/run_id 复制到独立的会话目录，不删除原件。
- 服务回执的速度链是约 10Hz 采样，轮速时间线保留接收样本；要对照原始指令、最终发送值和时延，另录下面的低流量话题。ROS 最终话题仍不等同于 CAN 总线独立抓包，不能据此单独结案 CAN 丢包根因。外部尺量、照片和安装检查写入现场记录表，不由程序推断。
- 现场开始前记录两个仓库 HEAD、当前源码清单、地图哈希及 robot.yaml；结束时复核有无改动。哈希用于追溯，不作为日常人工启动门槛。未提交源码必须随本次快照保留。
- 模型目录通常为 `tracer_navigation/model_sessions/ros2_*`，另有 `--output_dir` 时按实际路径记录；不要把模型/录包上传源码仓库。只读诊断报告、现场表、照片与原始 JSON 留在忽略的 results 会话目录。

接车后的取证终端先加载 `ros_env.sh` 和团队 setup，再开始记录（本机 rosbag2_transport 已安装）；只记录以下话题，不使用 `--all` 或重复录大点云，以控制负载。目录必须是新目录。试验开始前确认 recorder 已订阅所需话题；试验停车并取得回执后 Ctrl+C 正常结束录制。模型由原有独立记录器保存。

```bash
ros2 bag record -o tracer_navigation/results/field_session/telemetry \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel_collision_checked /tracer/cmd_vel \
  /tracer/wheel_odom /lio/odom /tf /tf_static /plan \
  /navigation/safety_status /navigation/localization_valid /navigation/perception_valid \
  /tracer/ready /tracer/driver_diagnostics /classroom/navigation/status /mapping/recorder_status
```

```bash
# 会话目录中每个任务只放一份服务格式 JSON，表格、诊断和汇总输出放别处。
python tracer_navigation/task2_report.py tracer_navigation/results/field_session/runs \
  --output tracer_navigation/results/field_session/summary.json
```

到达率使用已解析目标的尝试数作为分母，正常到点测试与故障注入会话分开存放；未知地点单列，不混进到达率。错误/取消任务仍保留。统计文件的 `physical_scale_verified=false` 表示工具不自行认定尺度通过；物理测量结论另见现场记录。

发布版本和安装方式见[使用说明](TASK2_RELEASE.md)。实车证据取得后记录在对应会话。

## 历史准备验证（2026-11-24）

新增准备代码的 13 项定向检查通过，其中包含具名目标成功/未知目标、主动取消、后端接收等待时取消、客户端限时取消和 SIGINT 后等待停车回执。ROS 联调仅在域 43 的合成后端执行，没有真实驱动或 CAN。基线 110/38 项结果沿用，未重复全量构建。

域 42 的只读诊断通过；外参未正式标定和真实地点未登记单独提示。WSL 镜像网络的 ROS UDP 回环路由已用既有脚本恢复，域 42/43 均核对为 `dev lo`；重启 WSL 后仍应由现有启动准备流程处理，不视为永久不变。

本轮收尾已观察到 WSL 空闲后自动退出并重新启动，临时规则随之消失；新启动时 `--check` 可能再次提示路由问题。`start_ros2.sh` 在启动任何导航进程前调用既有回环准备脚本，诊断不会自行修改网络。无需常驻后台进程维持本轮临时规则。

本机日志：`tracer_navigation/results/task2_field_prep_20261124/`。已准备空白现场会话：`tracer_navigation/results/field_session_prepared_20261124/`，只有模板和待测元信息，不包含虚构的实车结果。
