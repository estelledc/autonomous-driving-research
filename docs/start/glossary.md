# 术语速查

看到陌生词时来这里查，不用按顺序背。这里给入门解释，链接指向更完整的机制、来源与边界。模型、参数、特征和梯度见[模型准备](models.md)，数学符号见[数学准备](math.md)。

## 系统与运动

| 术语 | 先这样理解 |
|---|---|
| [自车 / ego](../topics/001-occlusion.md) | 正在研究或控制的这辆车。 |
| [感知 / perception](../topics/001-occlusion.md) | 把测量整理成对象、道路和空间等信息的任务。 |
| [定位 / localization](../topics/031-gnss.md) | 估计自身相对于参考坐标的位置与朝向等状态。 |
| [预测 / prediction](../topics/041-kinematic-prediction.md) | 根据当前可用信息推测可能的未来。 |
| [规划 / planning](../topics/051-behavior-planning.md) | 选择自车的行为、路径或轨迹。 |
| [控制 / control](../topics/058-trajectory-tracking.md) | 根据目标和实际状态生成执行指令。 |
| [路线、路径、轨迹](../topics/001-occlusion.md) | 依次强调经过哪些道路、空间曲线、随时间变化的运动。 |
| [闭环 / closed loop](../topics/003-evaluation-loops.md) | 执行动作影响后续输入，再依据反馈调整。 |
| [ODD / 运行设计域](../topics/010-odd.md) | 系统被设计用于哪些运行条件；不要与 OOD 混淆。 |

## 测量与表示

| 术语 | 先这样理解 |
|---|---|
| [坐标系 / coordinate frame](../topics/018-coordinate-frames.md) | 描述位置和方向时使用的参考约定。 |
| [标定 / calibration](../topics/015-calibration.md) | 估计投影或传感器安装关系等参数。 |
| [时间戳 / timestamp](../topics/016-time-sync.md) | 说明数据对应时间的标记，需确认标的是哪个事件。 |
| [协方差 / covariance](../topics/019-covariance.md) | 描述多个量的误差分散程度及相关性。 |
| [三维框 / 3D box](../topics/022-detection-3d.md) | 用位置、尺寸和朝向等量表示对象的空间范围。 |
| [跟踪 / tracking](../topics/023-tracking.md) | 关联不同时刻的观测并维护对象状态。 |
| [BEV / 鸟瞰表示](../topics/026-bev.md) | 在俯视空间组织信息，不一定是一张图片。 |
| [Occupancy / 占用](../topics/028-occupancy.md) | 描述空间是否被占据，通常还需保留空闲与未知的区别。 |
| [SLAM / 同时定位与建图](../topics/036-visual-slam.md) | 同时估计自身运动与环境地图。 |

## 预测与学习

| 术语 | 先这样理解 |
|---|---|
| [多模态预测 / multimodal prediction](../topics/042-multimodal-prediction.md) | 保留多种可能未来；这里的模态指未来分支。 |
| [联合预测 / joint prediction](../topics/045-joint-prediction.md) | 描述多个参与者一起发生的未来及其关联。 |
| [OOD / 分布外](../topics/048-ood-behavior.md) | 相对于参考数据而言的陌生条件；与 ODD 含义不同。 |
| [策略 / policy](../topics/061-imitation-learning.md) | 根据可用信息选择动作的规则。 |
| [模仿学习 / imitation learning](../topics/061-imitation-learning.md) | 从专家示范中学习如何行动。 |
| [强化学习 / reinforcement learning](../topics/063-reinforcement-learning.md) | 根据行动后的回报改进策略。 |
| [端到端 / end-to-end](../topics/064-modular-end-to-end.md) | 连接指定输入与输出的学习路线；需具体核对端点和训练范围。 |
| [VLM / 视觉语言模型](../topics/069-vlm-vla.md) | 处理视觉和语言信息的模型，能力需看具体任务与输出。 |
| [VLA / 视觉语言动作模型](../topics/069-vlm-vla.md) | 将视觉、语言与动作联系起来的模型，动作接口因实现而异。 |
| [世界模型 / world model](../topics/070-world-models.md) | 描述或生成世界演化的模型，需核对是否以及怎样以动作为条件。 |

## 规划、评价与运行

| 术语 | 先这样理解 |
|---|---|
| [代价与约束 / cost & constraint](../topics/054-optimization-planning.md) | 代价用于比较选择，约束限定允许的选择。 |
| [MPC / 模型预测控制](../topics/059-model-predictive-control.md) | 反复预测并优化一段动作，执行当前一步后重新计算。 |
| [jerk / 加加速度](../topics/060-comfort-feasibility.md) | 加速度随时间的变化率，用来描述运动变化。 |
| [TTC / 预计碰撞时间](../topics/072-ttc.md) | 在指定运动与几何假设下推算的碰撞时间，不是通用风险分数。 |
| [ADE / 平均位移误差](../topics/049-prediction-metrics.md) | 在约定时刻聚合预测位置与参考位置的距离。 |
| [场景覆盖 / coverage](../topics/075-scenario-coverage.md) | 评价涉及了哪些运行条件及其组合。 |
| [benchmark / 评测基准](../topics/077-nuplan.md) | 一套任务、输入、环境和计分约定。 |
| [数据泄漏 / data leakage](../topics/084-data-splits.md) | 评价信息不当进入训练、预处理或方法选择过程。 |
| [降级 / degradation](../topics/088-degradation.md) | 根据剩余能力调整功能或运行方式。 |
| [回归检查 / regression check](../topics/089-release-regression.md) | 检查更新有没有损害已有行为。 |
| [Robotaxi / 无人驾驶出租车](../topics/091-product-roles.md) | 一种服务形态，具体职责与运行条件仍应查对应说明。 |

[回到零基础导读](index.md) · [回到课程总览](../course/index.md)
