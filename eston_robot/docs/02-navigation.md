# 任务二：建图导航与到位反馈

> 本文保存[团队任务书原文](https://github.com/xiaoaozuio/future-classroom-ros2/blob/6db3f66f11a9c28982828d5392b7739cafabdf6a/docs/tasks/02-navigation.md)（版本 6db3f66），文中进度描述对应团队框架接手阶段。埃斯顿底盘的当前进度见[实施计划](task2-plan.md)与[验证记录](validation-20261214.md)。

新增开发接入与操作说明见 [TRACER 适配器](https://github.com/xiaoaozuio/future-classroom-ros2/blob/6db3f66f11a9c28982828d5392b7739cafabdf6a/docs/tasks/02-tracer-integration.md)。示例地点不是现场标定；合成联调与实车验收分别记录。

负责人：待团队认领。当前为框架接手任务，真实算法尚未实现。

## 负责范围

- 主目录：`src/classroom_navigation/`；配套任务测试和本文档。
- 分支示例：`task2/navigation-adapter`，PR 合入 `main`。
- 输入：Navigate goal 的 task_id 和符号 target_location；后续传感器、定位和地图输入。
- 输出：导航过程反馈、明确的 Action 成功/失败/取消结果，到位后允许调度继续操作。
- 共享接口：实现 `/classroom/navigation/navigate` 服务端；后续可在内部调用 Nav2 等导航后端。

详见[接口契约](https://github.com/xiaoaozuio/future-classroom-ros2/blob/6db3f66f11a9c28982828d5392b7739cafabdf6a/docs/interfaces.md)和[开发环境](https://github.com/xiaoaozuio/future-classroom-ros2/blob/6db3f66f11a9c28982828d5392b7739cafabdf6a/docs/environment.md)。依赖共享接口 v0.1；若必须修改接口，先协调影响模块，同步提交定义、调用方与测试。三项任务可用 MOCK 后端并行开发；集成以已合并的共享接口为准，不直接依赖他人未合并分支。

## 建议里程碑

1. 新增目标名称到地图位姿的显式配置，拒绝未登记目标；位置单位与坐标系写清。
2. 以适配器接入现有建图/定位和导航实现，保持共享 Navigate Action，不要求其他模块了解算法细节。
3. 处理目标取消、不可达、定位失效、超时与停靠；携物导航与动态避障分里程碑验证。

## 验收与提交证据

- [ ] 至少两个登记目标能按请求执行，未知目标明确失败。
- [ ] 只有定位/停靠验证满足条件才返回 SUCCEEDED 且 success=true。
- [ ] 取消和超时停止后续规划/输出，实际停车确认另有设备证据。
- [ ] 提供到达率、停靠误差、路径/耗时和失败原因；PC 模拟、录包、真机分别标注。
- [ ] `bash scripts/build_and_test.sh` 通过；PR 附 Ubuntu/ROS 版本、提交 SHA、操作步骤和测试结果。
- [ ] 保留模拟回归测试；新增逻辑先覆盖正常、失败及取消行为。
- [ ] 没有模型权重、数据集、录包、API token 或设备备份进入提交。

## 边界

不修改语音意图解析或操作策略；不将 Nav2 的目标接收成功当作到达成功。

目前推荐 Ubuntu 24.04/Jazzy 原生开发，后续目标为 Ubuntu 22.04/Humble。成员自行确认 PC 配置；新增依赖说明两种环境的兼容情况，不能把当前 PC 通过视为未来本体已经通过。

## 提交方式

按[贡献规范](https://github.com/xiaoaozuio/future-classroom-ros2/blob/6db3f66f11a9c28982828d5392b7739cafabdf6a/CONTRIBUTING.md)从最新 main 开功能分支，提交本模块的一次可验证改动，发起 PR 并关联对应 GitHub Issue。负责人/受影响成员评审后合并；姓名与账号由团队认领时补充。
