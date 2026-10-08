# 自动驾驶业务场景中的基础：公开工程资料

**类型**: doc / code
**添加日期**: 2026-10-08
**URL/路径**: 下表中的官方文档与公开源码
**状态**: 已提炼（选定模块和字段；未运行驾驶系统）

## 一句话描述

用急刹、定位、跟踪、训练、换道和发布任务说明基础知识的作用。

## 为什么值得学

已有材料有数学和模型定义。这组来源补上业务接口：哪些信息进入模块，哪个量在改变，输出怎样影响下一步。

## 来源与核读范围

2026-10-08 核读以下公开资料，范围限表中条目。文档的 main/master 会继续变化，后续修改模块事实时应回读；本次没有把未来版本变化当成已经核验。

| 一手来源 | 本次实际核读的范围 | 支撑哪段材料 |
|---|---|---|
| [Autoware AEB](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_autonomous_emergency_braking/) | Purpose、算法步骤、目标对象和使用场景 | 1：从预测路径、对象运动到紧急停车信号 |
| [Autoware 纵向控制](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_pid_longitudinal_controller/) | Purpose、状态、前馈和反馈 | 1：目标与实际速度之间的控制职责 |
| [ROS REP 103 源码](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) | SI 单位、车体轴和参考系约定 | 2：向量和坐标含义；ROS 官网访问返回防爬页面，采用官方仓库正文 |
| [ROS REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst) | 坐标定义与参考系关系 | 2：连续运动与全局定位修正；通过官方仓库正文核读 |
| [Autoware 多目标跟踪](https://autowarefoundation.github.io/autoware_universe/main/perception/autoware_multi_object_tracker/) | Purpose、对象关联、EKF、输入输出 | 3：身份和速度估计；不声称复刻完整滤波实现 |
| [PyTorch 优化教程](https://docs.pytorch.org/tutorials/beginner/basics/optimization_tutorial.html) | 损失、优化器、梯度回传与训练/评价循环 | 4：参数更新的职责；本篇单参数算例为独立推导 |
| [Autoware 换道](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_lane_change_module/) | 候选生成、有效性/安全检查、执行期间监测 | 5：允许集合与轨迹选择；教学概率和代价不来自该模块 |
| [nuScenes splits.py](https://github.com/nutonomy/nuscenes-devkit/blob/master/python-sdk/nuscenes/utils/splits.py) | 场景名与 train/val/test 划分 | 6：按 scene 组织切分；不推断城市泛化 |
| [nuPlan 指标说明](https://github.com/motional/nuplan-devkit/blob/master/docs/metrics_description.md) | 轨迹误差、碰撞、进度和舒适等指标定义 | 6：指标分别回答什么；合成表不是官方成绩 |
| [CARLA 同步与时间步](https://carla.readthedocs.io/en/latest/adv_synchrony_timestep/) | 时间步、同步等待、多传感器与仿真时序 | 6：仿真时间与现实耗时的区别 |

## 关键收获

1. 位置和动作必须带对象、参考系、单位和时刻，维度正确不能代替业务含义正确。
2. 估计更新、模型训练、当前规划在改变不同对象，不能把概率、损失或代价混为一个分数。
3. 数据、分组统计、闭环和设备时间分别需要证据，总分不能代替整条运行链。

## 对应阅读材料

- [六个业务场景基础课与阅读入口](../foundations/business/index.md)。

## 边界说明

- 所有场景数字、概率、模型权重与成绩表均为人工教学设定。算式是独立推导，不是公开项目的阈值、训练配置或实测。
- 未下载道路数据集，未运行 Autoware、CARLA、nuPlan 或驾驶模型，未做实车操作。
- 页面完成、代码算术运行与网站发布不代表学习者掌握。
- nuScenes 在线教程及猜测的 schema 路径本次未成功取得正文，未用于结论；只用实际取得的 splits.py 支撑场景切分。

## 标签

autonomous-driving, foundations, scene-first, math, model-training, evaluation
