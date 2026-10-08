# 和 AI 一起读懂自动驾驶

车还没看见公交车后的行人，为什么先减速？一张照片怎样变成未来轨迹？论文里分数提高了，又能说明什么？

从同一辆车的一次出发讲起，沿着观测、状态、预测、规划、控制和反馈，走到模型训练与论文判断。第一次接触这个领域，可以直接开始；不用预习、编程或先做测验。

[从主书第一章开始](book/index.md#chapter-01){ .md-button .md-button--primary }
[查看八阶段阅读路线](start/reading-route.md){ .md-button }

[在业务场景里补牢基础](foundations/business/index.md){ .md-button }

## 新增：六个业务场景基础课

前车停下，观测已经旧了两百毫秒，车会多走多少？左转之后，同一个障碍物怎样从车体坐标传到地图？模型成绩提高，雨夜表现为什么仍可能退步？

从公开工程的任务和接口出发，逐步展开单位、运动、矩阵、估计、梯度和统计。每篇都给完整算例，并接回主书对应章节。希望基础更牢，可以先顺着这一组读。

| 业务场景 | 在场景里补的基础 |
|---|---|
| [前车停下，什么时候开始刹](foundations/business/01-braking.md) | 单位、变化率、累积、反馈 |
| [左转后，障碍物在哪一侧](foundations/business/02-coordinates.md) | 向量、旋转矩阵、逆变换、张量 |
| [行人检测抖动，该信哪一次](foundations/business/03-estimation.md) | 方差、加权估计、条件概率 |
| [让模型学会制动，参数怎样变](foundations/business/04-training.md) | 特征、归一化、损失、梯度 |
| [准备汇入，旁车会不会让](foundations/business/05-merging.md) | 多个未来、期望、约束、轨迹选择 |
| [新模型要上线，哪些成绩算数](foundations/business/06-release.md) | 数据独立性、分组统计、开闭环、时延 |

场景机制对应 Autoware、ROS、PyTorch、nuScenes、nuPlan 与 CARLA 的[公开来源](references/business-foundations.md)；算例数字为教学设定，不是道路实测或产品参数。

## 按眼前的问题进入

| 想读什么 | 从哪里开始 |
|---|---|
| 从头认识车辆怎样作决定 | [十二章主书](book/index.md)：跟着同一辆车，从路边出发 |
| 把像素、坐标、停车和反馈算清楚 | [从观测到控制的一次完整计算](examples/observation-to-control.md) |
| 看参数怎样根据误差更新 | [九参数神经网络的一次完整训练](examples/neural-network-training.md) |
| 看图像、注意力、轨迹怎样接到真实论文 | [从输入到论文结论的完整算例](examples/from-input-to-paper.md) |
| 卡在单位、概率、张量或训练术语 | [位置与数学基础](foundations/math-and-state.md) · [模型与论文基础](foundations/models-and-papers.md) |
| 想打开原图、原表读一种方法 | [DriveZero](papers/drivezero.md) · [ReCogDrive](papers/recogdrive.md) · [FIVE-VLA](papers/five-vla.md) · [DriveLaW / ReWorld](papers/drivelaw-reworld.md) |
| 有一个具体问题要回查 | [100 篇专题目录](catalog.md) |

## 主书怎样往下走

第一至四章从驾驶任务进入传感器、位置和场景表示。第五至七章考虑其他人的未来，选择自己的轨迹，再看动作怎样真正执行。

第八、九章把过程接到模型训练和端到端方法。第十、十一章回到实验条件、原图和消融表，判断结果支持什么。第十二章把论文放回车辆、数据与运行系统。

三份算例在对应章节接入，给出完整计算过程。Agent 的解释也放在当前数字、图表和疑问旁边；直接读正文即可，需要慢下来时再沿当前一步展开。基础与专题用于回查，不必先全部读完。

想先看一个短场景，可以读[一次减速怎样接起整条链](intro/01-what-is-autonomous-driving.md)。原有[十章专题分组](course/index.md)也继续可用。

## 本次更新与来源范围

网站更新于 **2026-10-08**，本轮新增六个业务场景基础课，并接入主书、八阶段路线与导航。此前同步的三份算例、八篇简短概览、100 篇专题及论文导读继续可用。来源范围见[业务场景基础来源](references/business-foundations.md)、[基础与研究来源](references/foundations-frontiers.md)、[计算与接口来源](references/calculations.md)。

各篇保留原有日期、固定论文版本、作者结果与教学推演的区别。网站发布没有新增模型训练、仿真或实车验证；这套材料尚未经过零基础读者完整试读，阅读材料的准备也不代表学习者已经掌握。
