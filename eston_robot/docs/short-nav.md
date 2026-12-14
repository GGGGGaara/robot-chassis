# 埃斯顿空图短距离导航

启动链从空地图运行 SLAM Toolbox。双雷达分别供局部代价地图与 Collision Monitor 使用，融合扫描供 SLAM 使用。全局代价地图读取当前 SLAM 栅格。定位链为 `eston_map → eston_odom → eston_base`。Nav2 规划仅使用当次地图中已观测区域，控制器输出先经过 Collision Monitor，再进底盘执行适配器。就绪信号检查两个雷达、里程计、SLAM 地图和 TF 的时效，以及 Nav2 和 Collision Monitor 的激活状态。

配置按 SRC 汇总状态记录的前、后各 0.405 m，宽 0.545 m 设置。接车时用实测外廓核对包含整机突出部位；碰撞区以底盘坐标计前后各 0.60 m、左右各 0.39 m。雷达覆盖和经过 Collision Monitor 的速度仍须在实车预览时确认。[Nav2 Humble Collision Monitor](https://api.nav2.org/nav2-humble/html/md_nav2_collision_monitor_README.html)

## 离线验证

在 Ubuntu 22.04 / ROS 2 Humble 加载 `classroom_interfaces` 和已构建的 `tracer_bringup`。在本目录开启同一 ROS 域的两个终端。离线启动没有 SRC 地址，也不创建实车 TCP 连接。

```bash
export ROS_DOMAIN_ID=69 ROS_LOCALHOST_ONLY=1
ros2 launch nav2/eston_nav.launch.py mode:=offline
```

另一个终端使用相同环境。

```bash
export ROS_DOMAIN_ID=69 ROS_LOCALHOST_ONLY=1
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" \
  python3 tests/ros_nav2_closed_loop.py --reports /path/to/local/synthetic-reports
```

测试用合成房间提供双雷达与轮速，实际运行 SLAM Toolbox、Nav2 规划控制、Collision Monitor 和团队 Navigate。依次验证短程目标、独立停车、前方障碍对输出的抑制、扫描中断后的失效状态。

## 接车时的短程验收

1. 使用实际 SRC 地址先读回底盘型号和状态，再用 `mode:=preview host:=控制器地址 bind:=本机直连地址` 启动。预览应出现新地图、双雷达、位姿和电机反馈。核对车体与近车观测，标记起点、目标和期望方向。
2. 现场确认行驶区域空旷、人员可以操作实体急停后，关闭预览，在同一目录启动 `mode:=execute host:=控制器地址 bind:=本机直连地址 footprint_confirmed:=true reports:=本地报告目录`。所有模式都用 `ros2 launch nav2/eston_nav.launch.py`，预览和执行各启动独立空图会话。
3. 观察新地图和就绪状态后，在另一终端提交一次前进目标。使用相同 ROS 域，目标相对坐标在服务端冻结。默认 0.40 m，允许 0.30–0.50 m。

```bash
python3 -m eston_robot.short_goal --distance 0.40 --execute --receipt /path/to/short-goal.json
```

报告保存起点、最终地图位姿、位置和朝向误差、任务状态及停车后采样。停车证据含车体速度时间线和最后一对独立电机的控制器时间戳、反馈速度及静止标志。另记录尺量的终点位置与实际朝向，和系统估计分开填写。

## 有障碍的相对坐标目标

`--x` 向前、`--y` 向左，均为米。目标由任务服务使用提交时位姿换算一次。较长任务可设置独立的服务端和客户端超时。以下为本次目标的参数示例，实际执行前先在预览中确认目标有已知路径，或能找到安全的首个观测点。

```bash
ros2 launch nav2/eston_nav.launch.py mode:=execute host:=192.0.2.10 bind:=192.0.2.20 \
  footprint_confirmed:=true reports:=/path/to/local/field-reports \
  explore_unknown:=true mission_timeout:=225
python3 -m eston_robot.short_goal --x 4.5 --y -2.0 --timeout 245 --execute
```

全局规划使用 SLAM 当前障碍栅格，局部代价地图和 Collision Monitor 继续分别读取前后雷达。探索模式给任务服务提供固定范围的实时栅格，保留障碍和未知格，避免 SLAM 地图扩展时改变已登记的目标。探索只选择已观测且能容纳转向外廓的候选观测点，每段独立确认停车后重新规划。找不到安全观测点时，任务以明确原因结束。

## 从空图滚动重规划

用 `optimistic_planning:=true` 启用。初始候选图允许规划穿过未知格，实际观测栅格仍保留未知、空闲和障碍三种状态。前后雷达的新障碍点写入实时导航栅格，SLAM 同时更新自己的占据地图。Nav2 每秒重新求路，短暂停止后可在新路线可通行时继续。

执行链依次为 Nav2、双雷达 Collision Monitor、局部扫掠检查、底盘适配器。局部检查使用实时地图、当前位姿和实际速度验证接下来 1.2 秒的车体扫掠。遇到未知、障碍或输入过期时发布零速；停车和到位回执沿用双轮独立验证。若近处盲区仍没有足够观测，候选路径可以生成，但系统会保持停车。

离线启动示例。在第二个终端加载同一 ROS 环境和 ROS 域。

```bash
ros2 launch nav2/eston_nav.launch.py mode:=offline optimistic_planning:=true
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" \
  python3 tests/ros_nav2_closed_loop.py --dynamic --reports /path/to/local/synthetic-reports
```

`optimistic_planning` 与 `explore_unknown` 是两种独立的规划模式，每个会话只选一种。两种模式均保留原目标，只重新求通往目标的路线。

相邻雷达帧可能因缺测或 TF 发布先后出现短暂空洞。滚动模式保留每台雷达最近三份已完成时间对齐的扫描，最长 0.42 秒；任一雷达过期或地图坐标发生明显修正时，丢弃对应旧证据。栅格中实测障碍优先于空闲射线。扫掠检查将贴近车体边界的未知格细分为 1 cm，以减少 5 cm 网格把车体当前位置与新进入区域归入同一格时的误判。日志中 `unknown_sweep` 附带实测速度、地图延迟及触发检查。

直行前缘若被 5 cm 未知格挡住，守卫可用同一地图时间戳的 1 cm 双雷达覆盖图复核扫掠区。细图沿粗图对齐，保留占用格，并且只用连续的有效测距射线补足未知区。只有实际扫掠区已覆盖时才放行。日志记录触发格的地图坐标、车体坐标及其属于车身还是前方余量，并附地图与轮速时间戳。双雷达扫描、TF、两张栅格和轮速应同时录制，供停车回放。
