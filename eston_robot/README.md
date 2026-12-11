# 埃斯顿移动底盘 · 阶段一

本目录包含底盘安全状态机与仿真、SEER RoboKit 只读状态接口、前后雷达融合、反馈里程计，以及从空图启动的 ROS 2 SLAM。实车低速往返的结果见[阶段一验收记录](docs/stage1-validation.md)。

后续开发与实车验收见[任务二实施计划](docs/task2-plan.md)。

## 无设备验证

需要 Python 3.10+。从本目录运行。

```bash
python -m unittest discover -s tests -v
python -m eston_robot base-sim
```

仿真覆盖速度指令、反馈超时和停车确认。速度在车体坐标系下使用 m/s 和 rad/s。停车确认使用停止请求后收到的连续静止反馈。

## 读取底盘状态

把示例地址换成现场控制器地址和电脑有线接口地址。可用查询包括 `info`、`speed`、`alarms` 和 `summary`。RoboKit 状态服务使用 TCP 19204。部分固件已弃用旧的 `mode` 查询。

```bash
python -m eston_robot base-status --host 192.0.2.10 --bind 192.0.2.20 --query speed
```

## 双雷达实时建图

在 Ubuntu 22.04 或同版本 WSL 安装 ROS 2 Humble 和 `ros-humble-slam-toolbox`。在两个终端进入本目录，加载同一 ROS 环境并设置同一 ROS 域。启动时读取本目录的 mapping 配置，会话从空地图开始。

```bash
# 终端一
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false slam_params_file:="$PWD/slam.yaml"
```

```bash
# 终端二，替换为现场地址
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
python3 -m eston_robot.slam_bridge --host 192.0.2.10 --bind 192.0.2.20
```

在 RViz 将固定坐标系设为 `eston_map`。检查 `/map`、`/eston/scan`、`/eston/odom`，以及 `/eston/laser_front/scan` 和 `/eston/laser_rear/scan`。位姿通过 `eston_map → eston_odom → eston_base` 的 TF 获取。

桥接程序按雷达安装位置将两台雷达的测距投影到底盘中心，并以真实反馈的 `vx/vy/w` 从会话原点积分里程计。运动中反馈间隔超过 0.5 秒时会结束会话。已有本地采集数据时，可用 `python3 -m eston_robot.slam_bridge --replay /path/to/status-frames.json` 替换终端二的实机命令。回放文件为按时间排序的 RoboKit `summary` 响应 JSON 数组，每帧包含两个带递增时间戳的雷达扫描及底盘速度反馈。

公开入口提供仿真、状态读取和建图。实车往返由现场试验程序执行，完整测量数据和现场程序留在本地。目标点自主导航仍待验收。
