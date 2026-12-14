# 埃斯顿底盘 ROS 2 执行适配器

适配器以 SRC1100 状态 `1100` 读取底盘与左右电机反馈，向控制端口发送速度 `2010` 和停止 `2000`。使用现场验证过的差速控制条件，ROS 输入限幅为 0.055 m/s 和 0.17 rad/s。RoboKit 连接和命令应答的超时各自独立于停车确认。[SEER 报文与速度接口](https://github.com/seer-robotics/Robokit_TCP_API_py/blob/master/netprotocol/rbkNetProtoEnums.py)

## ROS 2 接口

以下名称相对于底盘命名空间。与现有任务服务联调时，设置 `backend_namespace` 为同一命名空间，`map_frame=eston_map`、`base_frame=eston_base`。坐标、到点和取消继续由现有 Navigate v0.1 任务服务处理。

| 接口 | 用途 |
| --- | --- |
| `cmd_vel_collision_checked` | 实时避障链的唯一速度输入，类型为 `geometry_msgs/Twist` |
| `navigation/localization_valid`、`navigation/perception_valid` | 上游定位和感知有效性心跳，类型为 `std_msgs/Bool` |
| `navigation/arm` | `std_srvs/SetBool`。真值请求取得本适配器的执行许可，假值撤销许可并请求停车。停车服务成功表示 SRC 接受停止请求 |
| `navigation/safety_status` | 发布执行许可、停车状态和已确认的输出。停止后按独立轮速结果发布零输出证据 |
| `tracer/ready`、`tracer/cmd_vel`、`tracer/wheel_odom` | 与现有任务服务兼容的就绪、已应答速度输出和车速反馈接口。轮速里程计不发布 TF |

运行环境为 ROS 2 Humble。从埃斯顿目录启动只读模式，地址换成实际控制器地址。需要绑定特定电脑网口时用 `--bind`。ROS 参数由 `--ros-args` 传入。

```bash
python3 -m eston_robot.drive_bridge --host 192.0.2.10 --ros-args -r __ns:=/eston
```

实机写入由 `--enable-motion` 显式开启。底盘先检查 SRC 未被锁定、无活动任务、开环运动条件满足、ROS 指令源唯一且上游有效。首次就绪前先发送停止请求并验证轮速。运行中反馈、指令或上游心跳失效时撤销本地执行许可并请求停止。适配器检查 SRC 的现有控制权状态，不抢占其他控制端。

停车要求两电机的原始采样时间都向前推进，车体速度、两个轮速和停止标志满足条件。至少 3 个新反馈样本保持稳定 0.15 秒。停止应答丢失期间保持撤销许可并重试停止。ROS 2 适配器同时需要上游感知、定位及已完成碰撞检查的速度输出，完整埃斯顿实车 Nav2 配置留待下一轮联调。

## 离线验证

在 Ubuntu 22.04 / ROS 2 Humble 加载团队 `classroom_interfaces` 和已有 TRACER `tracer_bringup` 的安装环境。在本目录执行。录包使用阶段一实车轨迹的 JSONL 文件。

```bash
python3 -m unittest discover -s tests -v
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=68
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" \
  python3 tests/ros_drive_replay.py --capture /path/to/trajectory-scans.jsonl
```

测试以阶段一录包中的实际轮速代替 SRC 网络输入，假 Nav2 提供目标、位姿和速度。复用团队任务服务验证到点、取消、重复轮速无法确认停车三条链路。测试运行不连接机器人。
