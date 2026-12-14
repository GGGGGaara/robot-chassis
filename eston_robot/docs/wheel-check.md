# 停车判定和单轮速度尖峰复核

键盘遥控与 ROS 2 执行适配器共用 `wheel_check.py`。轮速和电机位置来自同一个 SRC 状态包，两者交叉核对不能替代独立硬件测速。原始速度、实测位置差分和停车标志分开处理。原始轮速不被替换成零。

## 哪些情况会停车

- 松键、窗口失焦、换向、急停、故障、近距保护、雷达过期、反馈过期、指令超时和速度未应答沿用原有保护。急停和故障优先显示。
- 直行时，任一轮位置差分速率达到 0.070 m/s、双轮同时达到该阈值，或单轮超限而缺少可信的反证，进入停车流程。转向时左右轮存在正常差速，不套用直行复核。角速度及避障保护维持原样。
- 只有单轮异常、前面至少五次连续比较一致、左右位置差分支持低速近直行、另一轮速度可信时，才进入单帧复核。运动时立即下发零速，保留当次控制状态，等待下一对新反馈。没有向前推进的双轮时间戳不算新样本。下一帧不一致或复核超过 150 ms 时撤销使能并请求停车。下一帧通过也仍需有效的控制输入、健康状态及原有避障检查。
- 复核帧不发布成新的轮速里程计，也不计入停车证据。已停车发生异常时撤销已有静止计数，直到取得新的连续正常样本。至少三帧且稳定 0.15 s，车体、双电机和停车标志同时满足条件才可确认。控制器应答与实测停车分开。
- 位置字段缺失或采样间隔不在 22–200 ms 时无法交叉检查。正常反馈沿用原始判断，单轮峰值不能获得复核例外。历史文件里的位置单位按当前 SRC 工程解释为米，换车或固件变更后需要复核。

## 如何查看停车原因

遥控窗口显示最近一次停车原因，区分底盘急停、故障、双轮反馈、前后雷达、按键超时、速度超限等。ROS 的 `/eston/navigation/safety_status` 增加 `wheel_check`、`encoder_rates` 与 `last_protective_stop`。后者保留最近保护停车时的实测速度、时间戳、反馈与指令时龄，便于后续调度撤销许可后查找原始原因。下一次启用后清空。滚动导航的临时零速还要查看 `/eston/navigation/rolling_guard_status`。未知扫掠区不能仅凭轮速正常改判为可通行。

## 离线复核

在工程目录执行。提供的原始记录留在本机。

```bash
python3 -m unittest discover -s tests
PYTHONPATH=. python3 tests/replay_wheel_check.py /path/to/eston-wheel-encoder-stops.json /path/to/forward-run/telemetry.jsonl --out /path/to/wheels.json
```

在 ROS 2 Humble、classroom_interfaces 和 tracer_bringup 环境中运行下列命令。与其他试验使用不同的 ROS 域。

```bash
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD:$PYTHONPATH"
python3 tests/ros_drive_replay.py --capture /path/to/trajectory-scans.jsonl
bash tests/offline_dynamic.sh /path/to/new-dynamic-report
```

录包测试使用已记录的阶段一 outbound 片段。原始起步段有一帧左轮约 0.072 m/s、车体约 0.0704 m/s，保留作超限停车用例。到点、取消与重复时间戳测试从该片段第 5 条记录开始，未缩放速度。Nav2 对端和目标位姿为模拟。动态闭环则用 ROS 2 Nav2、SLAM Toolbox 及合成底盘，不能据此宣布实车避障或真实停车验证通过。

### 仿真时钟

动态闭环脚本在隔离域以 test_clock:=true 启动。launch 仅允许 offline 使用这个参数。测试进程发布来自单调时钟的 /clock，ROS 节点启用 use_sim_time，测试子进程把导航适配器模块内用于校验消息时间的 time.time 和 time.time_ns 对齐到同一时基。未改动已安装的适配器、系统时钟和任何超时阈值。回执中的 timestamp 是仿真秒数。timing.json 包含真实系统时间相对单调时钟的跳变、轮速和激光间隔、保护原因及合成轨迹。

实际执行仍依赖系统时钟。若发生大幅校时，定位、地图或轮速可能超时并导致停车。实车接入前先排查主机时钟稳定性；不能用测试时钟替代设备时钟或跨时钟校验。实车问题需结合该次的定位、双雷达、轮速和控制日志判断。
