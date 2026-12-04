# 任务二使用说明

本版本使用 TRACER、MID-360 和 ROS 2 Humble。在未知场地提交坐标后，系统边建图、边规划。若目标路线暂时未知，车辆先驶向已有观测支持的观察点，再用新地图重新规划到原目标。参考地图模式也可继续使用，正式具名地点需要按现场重新登记。

## 下载

从仓库 [Releases](https://github.com/GGGGGaara/robot-chassis/releases) 下载任务二源码 ZIP 和同名 `.sha256` 文件。将两个文件放在同一目录，在 Ubuntu 中核对并解压。

```bash
sha256sum -c robot-chassis-task2-2026.12.04.zip.sha256
python3 -m zipfile -e robot-chassis-task2-2026.12.04.zip .
cd robot-chassis-task2-2026.12.04
```

也可用 Git 检出同一版本。

```bash
git clone --branch task2-2026.12.04 https://github.com/GGGGGaara/robot-chassis.git
cd robot-chassis
```

## 安装和构建

使用 Ubuntu 22.04（原生或 WSL2）、ROS 2 Humble 和 Nav2。若已有 Humble 基础环境，先装 Nav2 和本仓库工具依赖。

```bash
sudo apt-get update
sudo apt-get install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-collision-monitor python3-pytest
bash tools/team/install_visualization.sh
bash tools/team/install_ros_adapter.sh
```

接入任务二网页和任务调度需要团队已有的 `classroom_interfaces`，其中提供 Navigate v0.1。用有权限的团队检出，只在本机生成接口。修改下面的 `team_src` 路径后运行，或直接使用团队提供的 Humble 接口安装目录。

```bash
team_src="$HOME/future-classroom-ros2"
interface_ws="$HOME/classroom_interface_ws"
mkdir -p "$interface_ws"
(
  source /opt/ros/humble/setup.bash
  cd "$interface_ws"
  colcon build --base-paths "$team_src/src/classroom_interfaces" \
    --packages-select classroom_interfaces
)
export TRACER_TEAM_SETUP="$interface_ws/install/setup.bash"
```

需要每次使用时自动加载的话，可把 `TRACER_TEAM_SETUP` 的实际路径填入本机 `config/local.env`，参考 [环境模板](../../config/team.env.example)。升级时如仍指向旧任务二覆盖包，请改为接口安装目录。本发布包提供 `tracer_bringup` 中的常驻任务服务；调度仍调用 `/classroom/navigation/navigate`。预期同一路径只有一个服务端。

新场地构建命令会编译 SDK、底盘驱动与 ROS 包。成功后无需已有地图。

```bash
bash tracer_navigation/build.sh --live-map
```

只更新 Python/launch 源码时，可运行 `bash tracer_navigation/build_ros2.sh`。参考地图部署可按[环境说明](ENVIRONMENT.md)配置已授权的二维和三维参考资源，并用默认 `build.sh` 生成对应配置。

实际接收雷达数据还需要独立的 Python 3.12 DimOS、FAST-LIO2 和原生光追后端。使用 `python3 tools/team/fetch_dimos.py` 取回锁定提交及补丁，再按[环境说明](ENVIRONMENT.md#真实后端的第二阶段交接)完成原生构建。按实际情况设置 `TRACER_DIMOS_ROOT` 和 `TRACER_MAPPING_VENV`，ROS 侧使用系统 Python 3.10。新场地模式直接读取实时点云，可以跳过环境说明中获取参考地图的步骤。

## 新场地操作

从仓库根目录运行。第一条仅检查配置和建图程序，第二条启动雷达预览，底盘驱动关闭。

```bash
bash tracer_navigation/start_task2.sh --live-map --explore --check
bash tracer_navigation/start_task2.sh --live-map --explore --preview
```

打开 [本机坐标页](http://localhost:9880/)。初始化时保持车体静止，确认出现实时定位和已观测区域。相对坐标使用提交瞬间的底盘中心和朝向，X 向前、Y 向左，单位为米。目标也可在本次会话地图上点选。

经现场核对连接、雷达外参、近车观测和底盘反馈后，先在预览终端 Ctrl+C 退出，再使用执行入口。底盘初始未使能，提交目标才开始任务。

```bash
bash tracer_navigation/start_task2.sh --live-map --explore --execute
```

网页的“停止导航”取消该网页提交的任务，结果页显示停车确认。观察点不可达、两次观察均无新发现、地图过期和停车无法确认都分别报告。只有最终位置、朝向和独立轮速停车验证通过才报到达。点云外参估计文件仅用于预览。更多状态和参数见[新场地说明](TASK2_LIVE_MAP.md)，参考地图与具名地点见[现场验收指南](TASK2_FIELD_READY.md)。

## 离线验证与输出

安装并构建后，可以用合成后端验证完整任务和独立停车流程。

```bash
source tracer_navigation/ros_env.sh
source tracer_navigation/task2_ros_env.sh
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1
(
  cd tracer_navigation
  python -m unittest -v test_frontier test_persistent_task2 test_task2_cross_process \
    test_task2_launch test_live_navigation test_safety test_task2_report
  python -m pytest -q test_navigation_core.py
)
```

以上测试使用本机通信。WSL 回环路由异常时，按 `tracer_navigation/prepare_ros_loopback.sh` 的输出处理。无团队接口时，可构建公开包并按[快速开始](QUICKSTART.md)运行独立合成可视化。

发布检查从源码 ZIP 解压开始，重新构建 SDK、ROS 消息、驱动和启动包。通过 25 项合成任务及跨进程测试、65 项规划和安全回归、12 项目标与到位规则测试，以及离线网页坐标提交检查。另用实际 Humble Nav2 和合成传感器验证了无参考地图闭环到点和观测失效停止预览速度。

任务回执保存到 `tracer_navigation/results/task2_runs/`，三维模型保存到 `tracer_navigation/model_sessions/`。源码包包括运行程序、ROS 包、构建脚本、配置模板、第三方来源和测试。现场地图、模型、录包、本机配置、安装树和团队私有源码通过各自渠道管理。软件验证使用 Ubuntu 22.04 / Humble。实车到点、物理停车和近车雷达覆盖仍待现场验收。
