# 自动驾驶基础与近期研究对读：六篇原文来源

**类型**: article
**添加日期**: 2026-09-25
**URL/路径**: 见下表固定版 arXiv 原文
**状态**: 已提炼

## 一句话描述

用三篇基础论文连接行动记忆、扩散规划与世界表示。

## 为什么值得学

服务《和 AI 一起读懂自动驾驶》的第八至十一章：先理解状态分布、生成过程与预测表示，再读近期方法改了哪里。目标是支持独立判断论文；材料产出不代表用户掌握，也不代表作者结果已复现。

## 原文与实际读取范围

| 原文固定版 | 版本时间 | 本次读取范围（物理 PDF 页） | 原文链接 |
|---|---|---|---|
| [DAgger：A Reduction of Imitation Learning and Structured Prediction to No-Regret Online Learning](https://arxiv.org/abs/1011.0686v3) | AISTATS 2011；v3 为 2011-03-16 | pp.1–4：问题、状态分布、Algorithm 3.1 与保证条件；未审计全部证明 | [9 页 PDF](https://arxiv.org/pdf/1011.0686v3) |
| [Denoising Diffusion Probabilistic Models](https://arxiv.org/abs/2006.11239v2) | 2020 | pp.2–4：前向／反向定义、Eq. 4、Algorithm 1–2；不涉及榜单复核 | [25 页 PDF](https://arxiv.org/pdf/2006.11239v2) |
| [World Models](https://arxiv.org/abs/1803.10122v4) | 2018；v4 为 2018-05-09 | pp.2–5 的 V/M/C 与 CarRacing；pp.6–8 中区分两种梦中训练的相关段落；p.9 模型利用 | [21 页 PDF](https://arxiv.org/pdf/1803.10122v4) |
| [FIVE-VLA](https://arxiv.org/abs/2609.18623v1) | 2026-09-16 | §3–5，pp.3–11 的输入、RAM、训练和比较；附录 A.8 限制 | [34 页 PDF](https://arxiv.org/pdf/2609.18623v1) |
| [ReCogDrive](https://arxiv.org/abs/2506.08052v2) | 首发 2025-06-09；v2 为 2025-09-29 | pp.4–9 方法及主表；pp.17–19 相关问答；p.22 配置／限制；p.33 失败类别 | [37 页 PDF](https://arxiv.org/pdf/2506.08052v2) |
| [ReWorld](https://arxiv.org/abs/2606.27504v2) | 首发 2026-06-25；v2 为 2026-08-24 | pp.4–11 方法、设置与消融；p.2 Figure 1 | [15 页 PDF](https://arxiv.org/pdf/2606.27504v2) |

六份原件直接从 arXiv 固定版本取得，已核首页身份与页数。FIVE-VLA Figure 2、Table 5/7，ReCogDrive Figure 3、Table 3，以及 ReWorld Figure 1、Table 7/8 已回原页视觉核对，裁为八张无损 WebP。ReCogDrive Eq. 9–12 与 p.22 也回原页核对。图表置于对应讲解中，保留编号、图注与来源；页码以下载原件为准。

ReCogDrive 的网页 PDF 工具入口曾失败，后续直接下载成功。没有把网页失败写成来源不存在，也没有把下载成功写成全文精读。全部论文仅做上述定向核读；未运行代码、模型或模拟器，未验证实车部署、录用或量产采用。

## 近期候选怎样选择

2026-09-25 用 `journal-search` 的公开 `papers` scope 检索 `autonomous driving vision language action world model`，限定 2026-01-01 至 2026-09-25、按近期排序、返回上限 8。本次 arXiv API 请求成功，返回八个候选；未调用登录态、内部或付费来源。候选列表本身不是正文证据，也没有 TraceFetch 正文验签收据。

| 候选 | 本轮取舍 |
|---|---|
| [FIVE-VLA，2609.18623v1](https://arxiv.org/abs/2609.18623v1) | 选入，提供历史输入、闭环结果与计算代价的具体比较 |
| [ZYT-World，2609.21712v2](https://arxiv.org/abs/2609.21712v2) | 暂缓，实时多相机仿真是另一条工程主线 |
| [RAF-VLA，2609.17728v1](https://arxiv.org/abs/2609.17728v1) | 暂缓，未来表示对齐先借已有 ReWorld 入口深入 |
| [World-Action Models for Robot Learning and Control: A Survey，2609.16074v1](https://arxiv.org/abs/2609.16074v1) | 暂缓，当前需要具体机制与原表，不新增整套概览 |
| [CoLT-Drive，2609.00242v1](https://arxiv.org/abs/2609.00242v1) | 暂缓，长尾基准值得单独围绕评测协议展开 |
| [Beyond Textual Chain-of-Thought，2609.01659v1](https://arxiv.org/abs/2609.01659v1) | 暂缓，先用 FIVE-VLA 的实际模式读清语言与动作关系 |
| [Planning-Oriented End-to-End Autonomous Driving，2608.20111v1](https://arxiv.org/abs/2608.20111v1) | 暂缓，与现有领域概览重叠 |
| [World-Model-Grounded LLM Planning for AUV and ASV Navigation，2608.19661v1](https://arxiv.org/abs/2608.19661v1) | 不纳入，道路车辆之外的水下／水面导航 |

以上未选候选仅按检索元数据与摘要作范围选择，不计精读。ReCogDrive、ReWorld 来自已有小米方法材料，本轮补其原文深度；三个基础来源按机制需要选入。配对是教学关系，未核实为逐一直接继承关系；这次检索不代表穷尽近期研究。

## 关键收获

1. 专家记录与策略自己产生的历史不同；增加历史输入的效果，要分别读开环与闭环证据。
2. 完整轨迹的奖励与内部去噪更新属于两种索引；综合分上升也可能伴随某个子项退步。
3. 规划可以读取视频模型的中间特征，不必在线生成整段未来视频；训练监督、推理计算和成本范围需要分开。

## 对应阅读材料

- [主书：和 AI 一起读懂自动驾驶](../book/index.md)
- [基础对读：从 DAgger、DDPM、World Models 进入新方法](../foundations/foundations-to-frontiers.md)
- [FIVE-VLA：行动记忆与直接驾驶](../papers/five-vla.md)
- [ReCogDrive：轨迹生成与模拟奖励](../papers/recogdrive.md)
- [ReWorld：表示监督与规划](../papers/drivelaw-reworld.md)

## 边界说明

“已提炼”表示指定范围已形成可回查的讲解，不表示所有附录、代码与结果均已验证。ReCogDrive 原文的消融起点、噪声裁剪、BC 权重存在表文差异，已在笔记中保留；未替作者补配置。作者报告、教学算例、AI 解释与用户能力分别记录。

## 标签

autonomous-driving, imitation-learning, diffusion, world-model, VLA, paper-reading
