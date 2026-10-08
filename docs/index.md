# 和 AI 一起读懂自动驾驶

车还没看见公交车后的行人，为什么先减速？一张照片怎样变成未来轨迹？论文里分数提高了，又能说明什么？

从同一辆车的一次出发讲起，沿着观测、状态、预测、规划、控制和反馈，走到模型训练与论文判断。第一次接触这个领域，可以直接开始；不用预习、编程或先做测验。

[从主书第一章开始](book/index.md#chapter-01){ .md-button .md-button--primary }
[查看八阶段阅读路线](start/reading-route.md){ .md-button }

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

网站更新于 **2026-10-08**，同步主书、三份算例、八篇简短概览、100 篇专题，以及基础和论文导读的最新正文。新增论文图表和来源记录见[基础与研究来源](references/foundations-frontiers.md)、[计算与接口来源](references/calculations.md)。

各篇保留原有日期、固定论文版本、作者结果与教学推演的区别。网站发布没有新增模型训练、仿真或实车验证；这套材料尚未经过零基础读者完整试读，阅读材料的准备也不代表学习者已经掌握。
