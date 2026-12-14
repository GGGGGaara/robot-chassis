# 同一空图会话的静止放箱试验

目标是测量前雷达出现新回波后，实时导航栅格 `/eston/map` 与 SLAM 栅格 `/map` 首次出现新增占用所需的时间。每次启动只创建一个 SLAM Toolbox 进程，复用本工程的双雷达桥和滚动栅格。不会启动 Nav2 任务、底盘控制端或遥控器。两张图有共同上游，实时图还合入双雷达观测，二者的延迟不代表两条独立的探测链。

## 两种参数

- 默认参数复现当前滚动导航。地图间隔 0.30 s，最小移动距离 0.05 m、最小转角 0.08 rad。静止时可能反复发布内容未变的 SLAM 地图。用它测现行参数下的表现。
- `--stationary-profile` 仅用于停车实验。两个移动门槛置零，关闭扫描匹配和回环。基线就绪后继续读取双雷达、轮速和时间戳，继续发布前后独立扫描及 TF。为避免长时间重复累积空闲射线，暂停向 SLAM 送入重复的融合扫描。相对基线任意方向有连续三个角度出现新回波或距离缩短超过 10 cm 时，恢复连续送入融合扫描，进程和地图不重置。期间人员或其他物体也可能触发，查看 `resumed_ns` 和事件日志。此模式的结果不能作为行驶配置验收，也不能用来驱动车辆。

## 无车复现

从工程的 `eston_robot` 目录运行，WSL Ubuntu 22.04 + ROS 2 Humble。使用未被其他会话占用的本机 ROS 域。不要与其他重负载试验并行。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
scene=/path/to/forward-run/telemetry.jsonl
out=/path/to/new-output-directory
python3 -m eston_robot.box_session --scene "$scene" --out "$out" --stationary-profile --wait 185
python3 tests/recheck_box.py "$out"
```

第一行记录须包含静止标志、双雷达及 motor_info。程序冻结首帧场景、生成递增时钟和静止状态，等待指定秒数，在车体前方 1.55 m 注入一段宽 35 cm 的虚拟箱面，再采集约 10 s。不会创建 SRC 连接。用另一新目录去掉 `--stationary-profile` 可测默认参数。两次试验各自都有完整的放箱前后记录，不能跨目录拼基线。

## 实车只读采集

先由现场确保停车、关闭其他控制程序、移走箱子，核对有线接口。仅使用状态接口读取设备身份、双轮和雷达，不请求控制权，不主动制动。沿用上述环境，另选全新的输出目录。

```bash
python3 -m eston_robot.box_session --host "$SRC_IP" --bind "$LOCAL_IP" --out "$out" --stationary-profile
```

1. 程序检查设备身份、底盘就绪、急停、故障、车体与电机静止、采样时钟。实车超过 350 ms 没有新样本或发现移动时，本次结果无效。遇到不确定的速度尖峰，只有双轮标志静止且编码器位移支持时才允许跳过一帧等待下一帧复核。只读采集不能代替现场停车措施。
2. 等本次目录出现 `ready` 文件。默认区域为车体初始中心前方 X 从 1.45 到 1.65 m，Y 从 −0.15 到 0.30 m，左为正。两张图按同一 eston_map 坐标采样，36 个 5 cm 栅格。需连续 10 帧无回波落入区域，两图各连续 3 帧零占用、已知空闲占比至少 80%。现场位置不同可在启动前用 `--roi xmin xmax ymin ymax` 指定 ±2 m 窗口内的新区域。
3. 从侧面放箱，让箱子近侧面落在统计区，人员离开雷达截面。保持车辆和箱子不动，查看 `report.json`。等出现 `echo_ns` 后建议至少再观察 10 秒。实车无固定等待超时，注意磁盘空间。另一终端在同一个输出目录执行 `touch "$out/capture"` 保存退出，或 `touch "$out/cancel"` 取消。仅 `outcome=saved` 表示采集正常结束，写图状态要逐图检查。
4. 检查现场视频或放箱时刻、位置和原始回波，排除手脚、路人等误触发。缺少基线、回波或地图，或时间戳倒退、进程退出、出现多个地图源时，不能据此宣告通过。现场控制权、物理测量与环境记录另存。

## 如何读结果

- `events.jsonl` 记录主机单调纳秒、原始电机与激光时间戳、速度、位置、波束和栅格区域。源时钟顺序为左轮、右轮、前雷达、后雷达。地图另存 ROS 头时间和原点。主机计时从读取 SRC 响应后开始，到地图回调入口为止，包含排队，不包含箱子落地至设备上报的延迟。不能直接相减两张图的 ROS 头时间。
- `report.json` 给出基线、首个连续回波和更新时间。前雷达连续三帧每帧至少三个点命中，回溯第一帧为起点。先前已有占用剔除，`first_seen_ms` 为首次单帧变化，`delay_ms` 为连续两张时间戳推进的地图有共同新增格后回溯至第一张图的延迟。若只有瞬时占用，两者可不同。`new_occupied` 是结束时相对基线的新增数，`first_new_occupied` 是首次稳定更新时的新增数。文件被 Windows 占用时优先读 `final-report.json`。
- `updated` 表示有持续的新增占用，`not_observed` 表示观察期内没有稳定更新，`no_fresh_map` 表示地图没有新数据，`no_echo` 和 `no_baseline` 表示试验条件不足。缺失时间为 null。
- `comparison.html` 可离线打开，展示时间曲线、放箱前、首次写入及末帧。原始快照为 NPY。独立复核运行 `python3 tests/recheck_box.py "$out"`，从日志重算并写入 `audit.json`。需要重建图表时运行 `python3 -m eston_robot.box_report "$out"`。

进程退出时先关闭栅格订阅进程，再关闭直接启动的 SLAM 节点。检查 shutdown.json 中两个返回码均为 0。报告保存与节点退出分别记录，退出异常会导致程序以失败状态结束。
