# 埃斯顿移动底盘 · 任务二建图导航与到位反馈

本目录包含底盘安全状态机与仿真、SEER RoboKit 只读状态接口、前后雷达融合、反馈里程计，以及从空图启动的 ROS 2 SLAM。实车低速往返的结果见[阶段一验收记录](docs/stage1-validation.md)。

[任务二任务书](docs/02-navigation.md) · [实施计划与验收标准](docs/task2-plan.md) · [2026-12-14 验证记录](docs/validation-20261214.md)

## 静止放箱与轮速复核

- [单次空图会话采集、地图更新计时与报告](docs/box-session.md)
- [停车判定、单轮速度尖峰复核与离线回归](docs/wheel-check.md)

## 无设备验证

需要 Python 3.10+；探索栅格测试需要 NumPy。从本目录运行。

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

ROS 2 速度、控制权、轮速及停车接口见[底盘执行适配器](docs/drive-adapter.md)。

Nav2 空图启动、离线闭环和实车短程验收见[空图短距离导航](docs/short-nav.md)。

## WASD 键盘遥控

从本目录运行。Windows 自带 Tk 的 Python 可直接打开窗口。把示例地址换成底盘 IP 和有线网卡 IP。

```powershell
python -m eston_robot.keyboard_teleop --host 192.0.2.10 --bind 192.0.2.20 --execute
```

关闭其他底盘控制程序，再在窗口点击「启用键盘控制」。按住 W 前进、S 后退、A 左转、D 右转。松键、窗口失焦、按空格或 Esc 都会停车，换向前会等双轮停稳。遥控最高线速度为 0.035 m/s，最高角速度为 0.10 rad/s。

省略 `--execute` 可只读检查连接、双雷达和轮速。遥控器直接连接底盘接口，实时检查近距回波和反馈时效。 保护条件解除并确认双轮停稳后，窗口保持启用且方向键仍按住时会继续移动。现场保持实体急停可用，窗口会提示停车应答和双轮反馈状态。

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

阶段一实车往返由现场试验程序执行，完整测量数据和现场程序留在本地。ROS 2 执行适配器另有假 Nav2 和轮速回放验证入口。短距单次到点已有实车记录。完整往返、绕障、正式地点及新版停车判定仍待实车验收。
