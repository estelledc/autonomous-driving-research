# 自动驾驶教材计算与接口的一手来源

**类型**: article
**添加日期**: 2026-10-06
**URL/路径**: 下表官方文档、作者教材与固定版论文
**状态**: 已提炼

## 一句话描述

支撑观测、车辆运动、网络训练和统计判断的基础解释。

## 为什么值得学

为十二章主书补齐从概念到可计算过程的连接。读者不需先安装软件、读完基础课或准备自己的笔记；计算与参考解释已经放进正文。范围是教材机制与独立教学算例，不是作者实验复现或驾驶安全证明。

## 原始来源与读取范围

| 来源 | 本次读取范围 | 用途 |
|---|---|---|
| [OpenCV 4.13.0 相机标定与三维重建](https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html) | Detailed Description 的针孔投影、内外参、坐标变换与图像缩放 | 明确像素、视线、深度与参考系；数值由本篇设定 |
| [Dellaert/Hutchinson 教材 §6.2](https://www.roboticsbook.org/S62_driving_actions.html) | 车体坐标、虚拟前轮、运动学 Eq.6.20–6.25 | 车体不能任意横移，朝向与转向的关系 |
| [同教材 §6.4](https://www.roboticsbook.org/S64_driving_perception.html) | 因子图、锚点、回环与最小二乘相关段落 | 多时刻位置怎样受到共同证据约束 |
| [同教材 §6.6](https://www.roboticsbook.org/S66_driving_DRL.html) | 状态、策略、奖励与后续价值的定义及关系 | 分开动作选择、眼前奖励与累计后果 |
| [PyTorch 2.14 Conv2d](https://docs.pytorch.org/docs/2.14/generated/torch.nn.Conv2d.html) | 局部加权、通道与权重定义 | 像素怎样形成可学习特征 |
| [ViT v2](https://arxiv.org/html/2010.11929v2) | §3.1 的图块展开、投影和序列组织 | 从图像连接到 token 与注意力 |
| [PyTorch 2.14 Linear](https://docs.pytorch.org/docs/2.14/generated/torch.nn.Linear.html) | 仿射定义与输入输出形状 | 数学列向量与库批次布局的对应 |
| [PyTorch 2.14 ReLU](https://docs.pytorch.org/docs/2.14/generated/torch.nn.ReLU.html) | 逐元素定义及形状 | 中间层非线性及局部梯度 |
| [PyTorch 2.14 BCEWithLogitsLoss](https://docs.pytorch.org/docs/2.14/generated/torch.nn.BCEWithLogitsLoss.html) | 合并 sigmoid 与 BCE 的数值稳定定义 | 概率、logit 与分类损失的区别 |
| [PyTorch 2.14 Adam](https://docs.pytorch.org/docs/2.14/generated/torch.optim.Adam.html) | 算法框、梯度统计及参数说明 | 优化器状态与模型参数分开 |
| [NIST 比例区间](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm) | Wilson 区间公式、单侧与小样本部分 | 有限样本比例的不确定性；正文单独注明统计假设 |
| [Transformer v7](https://arxiv.org/html/1706.03762v7) | §3.1–3.5，重点关注形状、多头、可见性 mask 和位置表示 | 注意力的信息流与损失计分分开 |
| [DDPM v2](https://arxiv.org/html/2006.11239v2) | Eq.4、§3.2、Algorithm 1–2 | 加噪标签来源、训练与采样的区别 |
| [LoRA v2](https://arxiv.org/html/2106.09685v2) | §4.1 的低秩更新、冻结与矩阵形状 | 分开可训练参数计数与整套训练成本 |
| [UniAD v2](https://arxiv.org/abs/2212.10156v2) | 本地物理 pp.3–5：Figure 2、§2.1–2.4；已有 p.8 Table 10 | 查询连接，以及训练目标优化与推理规划优化的定位 |
| [NHTSA 自动化分级](https://www.nhtsa.gov/vehicle-safety/automated-vehicle-safety) | The Road to Full Automation 的职责分级说明 | 重核主书的职责直觉，不据此判断任何具体产品 |

公开网页由浏览工具读取，固定版 UniAD 复用本地 PDF；没有重新下载权重或数据集。PyTorch stable 入口只返回跳转页，后续实际读取 2.14 目标页，未把跳转页计为定义证据。ROS Pure Pursuit 文档请求返回反爬页，没有作为新增来源；几何推导复用既有 058 专题，未执行导航控制器。

## 关键收获

1. 几何、时间、车体参考点与动力学前提共同决定运动计算，不能只凭图像中心或路径终点作判断。
2. 反向传播计算梯度，优化器更新参数，历史状态随观测更新；冻结参数不表示停止前向计算或运行记忆。
3. 指标差值需要明确分母、比较关系、样本独立性与不确定性；零失败不能推出失败概率为零。

## 对应阅读材料

- [主书十二章](../book/index.md)
- [观测到控制的完整计算](../examples/observation-to-control.md)
- [九参数神经网络的完整训练](../examples/neural-network-training.md)
- [已有图像到论文的连续算例](../examples/from-input-to-paper.md)

## 边界说明

独立算例的参数、标签、概率和代价是人为教学设定。标准库已执行制动与反馈计算、网络前向和更新；九个梯度与有限差分逐项比较。主书其余新增算术按对应定义核对。统计区间与零失败上界只在正文声明的抽样模型下解释。

UniAD 仍为定向方法与局部结果核读，未全文审计全部附录或当前代码。其原图中的地图叠层是展示，训练的运动标签优化与推理的占用规划优化发生在不同阶段。来源定义、本文推导、作者实验、车辆实测和学习者掌握保持可区分。

## 标签

autonomous-driving, camera-geometry, control, neural-network, statistics, paper-reading
