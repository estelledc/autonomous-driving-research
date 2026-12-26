# 工程场景 4：制动策略训练——特征标准化、统计泄漏与小批量梯度更新

在采集的跟车制动日志里，一条记录写着“相对接近速度 $4.0\text{ m/s}$、前车净距 $10\text{ m}$，人类驾驶员踩出 $3.6\text{ m/s}^2$ 减速度”；另一条记录写着“同样接近速度 $4.0\text{ m/s}$，但前车远在 $50\text{ m}$ 外，人类驾驶员仅轻收油门减速 $1.2\text{ m/s}^2$”。如果模型只拿“接近速度”单特征做回归，这两个物理上截然不同的场景就会撞成相互冲突的监督标签。

本课构造一个同时接收**相对接近速度 $\Delta v$** 与**车距倒数（接近紧迫度）$d^{-1}$** 的双特征纵向制动回归模型，对照 [PyTorch 官方优化循环机制](https://docs.pytorch.org/tutorials/beginner/basics/optimization_tutorial.html)与 [061 模仿学习专题](../../topics/061-imitation-learning.md)，手算**训练集统计量标准化、验证集统计泄漏反例、以及小批量（Mini-batch）三参数梯度同步更新**。

## 一、双特征建模与训练集 Z-score 标准化

选取 $N = 3$ 条训练集跟车制动样本 $\mathcal{D}_{\text{train}}$ 与 $1$ 条独立验证集样本 $\mathcal{D}_{\text{val}}$（车端因果输入均为制动决策时刻已测得的相对接近速度 $x_1 = \Delta v > 0$ 与纵向净距倒数 $x_2 = \frac{10}{d}$，监督标签 $y$ 为人类示范减速度幅值，单位：$\text{m/s}^2$）：

| 数据集划分 | 样本编号 | 接近速度 $x_1 = \Delta v$ ($\text{m/s}$) | 净距 $d$ ($\text{m}$) $\to$ 紧迫度 $x_2 = 10/d$ | 示范减速度标签 $y$ ($\text{m/s}^2$) |
|---|---|---:|---:|---:|
| **训练集** $\mathcal{D}_{\text{train}}$ | 样本 1 | $2.0$ | $20.0\text{ m} \to 0.50$ | $1.20$ |
| **训练集** $\mathcal{D}_{\text{train}}$ | 样本 2 | $4.0$ | $50.0\text{ m} \to 0.20$ | $1.20$ |
| **训练集** $\mathcal{D}_{\text{train}}$ | 样本 3 | $6.0$ | $12.5\text{ m} \to 0.80$ | $4.20$ |
| **验证集** $\mathcal{D}_{\text{val}}$ | 样本 4（雨夜急刹） | $10.0$ | $10.0\text{ m} \to 1.00$ | $6.40$ |

看原始特征尺度：$x_1$ 的数值范围在 $2 \sim 10$，而原始车距倒数 $1/d$ 仅在 $0.02 \sim 0.10$（即便乘 $10$ 后仍在 $0.2 \sim 1.0$）。若直接把量纲和数量级相差几十倍的原始物理量喂给神经网络，损失曲面对大数值特征方向的曲率极陡、对小数值特征方向极平缓，同一学习率下要么在大尺度方向梯度爆炸，要么在小尺度方向几乎不更新。

为此执行 **Z-score 特征标准化** $\tilde{x}_{i,j} = \frac{x_{i,j} - \mu_j}{\sigma_j}$。**铁律：均值 $\mu_j$ 与标准差 $\sigma_j$ 只能由训练集 $\mathcal{D}_{\text{train}}$（前 3 条样本）计算，随后冻结为部署常量，原样用于验证集与实车推理！**

仅在 $\mathcal{D}_{\text{train}}$（$N=3$）上计算各特征总体均值与总体标准差：

- 特征 1（$\Delta v = [2.0, 4.0, 6.0]$）：$\mu_1 = 4.0$，$\sigma_1 = \sqrt{\frac{(-2)^2 + 0^2 + 2^2}{3}} = \sqrt{\frac{8}{3}} \approx 1.632993$；
- 特征 2（$10/d = [0.50, 0.20, 0.80]$）：$\mu_2 = 0.50$，$\sigma_2 = \sqrt{\frac{0^2 + (-0.3)^2 + 0.3^2}{3}} = \sqrt{0.06} \approx 0.244949$。

据此得到训练集标准化特征矩阵 $\tilde{X}_{\text{train}}$（注意两列已严格满足零均值、单位方差）：

$$\tilde{X}_{\text{train}} = \begin{bmatrix} \tilde{x}_{1,1} & \tilde{x}_{1,2} \\ \tilde{x}_{2,1} & \tilde{x}_{2,2} \\ \tilde{x}_{3,1} & \tilde{x}_{3,2} \end{bmatrix} \approx \begin{bmatrix} -1.224745 & 0.000000 \\ 0.000000 & -1.224745 \\ +1.224745 & +1.224745 \end{bmatrix}$$

### 工程防线：预处理统计泄漏（Preprocessing Data Leakage）如何扭曲评估

如果在切分数据集**之前**先对全量 4 条数据调用 `StandardScaler().fit_transform(X_all)`，验证集样本 4 的极端高速值 $x_1 = 10.0$ 就会把特征均值从 $4.0$ 拉高到 $5.5$、标准差从 $1.633$ 拉宽到 $2.958$，导致验证样本在测试时的输入坐标被偷偷压缩了近一半（从正确冻结统计下的 $\frac{10 - 4}{1.633} \approx +3.674$ 缩水为泄漏统计下的 $\frac{10 - 5.5}{2.958} \approx +1.521$）。在时序滑动窗口任务中（如用全段行车日志的未来帧均值去平滑当前帧，或验证集的 BatchNorm 直接使用测试批自身统计而非训练期 `running_mean / running_var`），这类统计泄漏会让离线指标虚假偏高，一上实车处理单帧流数据立刻失准（详见 [084 数据切分与泄漏](../../topics/084-data-splits.md)）。

## 二、小批量前向预测与均方误差损失

定义带偏置的双特征线性回归模型（共 3 个可训练参数 $\theta = [w_1, w_2, b]^T$）：

$$\hat{y}_i = w_1 \tilde{x}_{i,1} + w_2 \tilde{x}_{i,2} + b$$

设定初始参数 $w_1 = 0.5,\; w_2 = 0.5,\; b = 1.0$。对训练集批量（Batch size $N=3$）一次算完前向预测与残差 $e_i = \hat{y}_i - y_i$：

1. **样本 1**（$y_1 = 1.20$）：$\hat{y}_1 = 0.5(-1.224745) + 0.5(0) + 1.0 \approx 0.387628$，残差 $e_1 = -0.812372$；
2. **样本 2**（$y_2 = 1.20$）：$\hat{y}_2 = 0.5(0) + 0.5(-1.224745) + 1.0 \approx 0.387628$，残差 $e_2 = -0.812372$；
3. **样本 3**（$y_3 = 4.20$）：$\hat{y}_3 = 0.5(1.224745) + 0.5(1.224745) + 1.0 \approx 2.224745$，残差 $e_3 = -1.975255$。

计算整个小批量的均方误差（MSE）损失：

$$\mathcal{L}(\theta) = \frac{1}{N} \sum_{i=1}^N (\hat{y}_i - y_i)^2 = \frac{(-0.812372)^2 + (-0.812372)^2 + (-1.975255)^2}{3} \approx \frac{0.659949 + 0.659949 + 3.901633}{3} \approx 1.740510\text{ (m/s}^2)^2$$

## 三、批量梯度向量解析求导与参数同步更新

对 $\mathcal{L}(\theta) = \frac{1}{N}\sum_{i=1}^N (w_1 \tilde{x}_{i,1} + w_2 \tilde{x}_{i,2} + b - y_i)^2$ 关于三个参数分别求偏导数，得到批量平均梯度向量 $\nabla_\theta \mathcal{L}$：

$$\begin{aligned}
\frac{\partial \mathcal{L}}{\partial w_1} &= \frac{2}{3} \sum_{i=1}^3 e_i \tilde{x}_{i,1} = \frac{2}{3}\left[(-0.812372)(-1.224745) + (-0.812372)(0) + (-1.975255)(1.224745)\right] \approx -0.949490 \\
\frac{\partial \mathcal{L}}{\partial w_2} &= \frac{2}{3} \sum_{i=1}^3 e_i \tilde{x}_{i,2} = \frac{2}{3}\left[(-0.812372)(0) + (-0.812372)(-1.224745) + (-1.975255)(1.224745)\right] \approx -0.949490 \\
\frac{\partial \mathcal{L}}{\partial b} &= \frac{2}{3} \sum_{i=1}^3 e_i = \frac{2}{3}(-0.812372 - 0.812372 - 1.975255) = \frac{2}{3}(-3.600000) = -2.400000
\end{aligned}$$

观察梯度分量的物理指向：因为标准化后特征零均值，$\frac{\partial \mathcal{L}}{\partial b} = -2.40$ 完全由整体平均预测偏低（均值 $1.0$ vs 标签均值 $2.2$）驱动；而 $w_1, w_2$ 的负梯度同时指示“速度差越大、车距越近，制动强度都应调高”。

取学习率 $\eta = 0.5$ 执行一步梯度下降 $\theta' = \theta - \eta \nabla_\theta \mathcal{L}$：

$$\begin{aligned}
w_1' &= 0.5 - 0.5 \times (-0.949490) \approx 0.974745 \\
w_2' &= 0.5 - 0.5 \times (-0.949490) \approx 0.974745 \\
b' &= 1.0 - 0.5 \times (-2.400000) = 2.200000
\end{aligned}$$

用更新后的参数 $\theta'$ 重新评估：

- **训练集 3 条样本**：新预测依次为 $[1.0062, 1.0062, 4.5876]\text{ m/s}^2$（样本 2“高速但远距 $50\text{ m}$”维持 $1.01\text{ m/s}^2$ 轻柔减速，样本 3“高速且近距 $12.5\text{ m}$”输出 $4.59\text{ m/s}^2$ 强力制动，成功消解了单特征冲突！），训练 MSE 从 $1.7405$ 骤降至 **$\mathbf{0.0751}$**；
- **独立验证样本 4**（用**训练集冻结的 $\mu, \sigma$** 变换：$\tilde{x}_{4,1} = \frac{10 - 4}{1.632993} \approx 3.674235$，$\tilde{x}_{4,2} = \frac{1.0 - 0.5}{0.244949} \approx 2.041241$）：更新前仅输出 $3.858\text{ m/s}^2$，一步更新后输出 $7.771\text{ m/s}^2$（对比标签 $6.40\text{ m/s}^2$，同时暴露线性外推在分布外极端值处可能过冲，车端必须加减速度限幅保护）。

## 四、可复核标准库代码与梯度清零契约

```python
import math

train = [(2.0, 0.5, 1.2), (4.0, 0.2, 1.2), (6.0, 0.8, 4.2)]
val = (10.0, 1.0, 6.4)

# 1. 仅用训练集计算并冻结标准化统计量
mu1 = sum(r[0] for r in train) / len(train)
mu2 = sum(r[1] for r in train) / len(train)
std1 = math.sqrt(sum((r[0] - mu1) ** 2 for r in train) / len(train))
std2 = math.sqrt(sum((r[1] - mu2) ** 2 for r in train) / len(train))

norm_train = [((x1 - mu1) / std1, (x2 - mu2) / std2, y) for x1, x2, y in train]

w1, w2, b, lr = 0.5, 0.5, 1.0, 0.5
preds = [w1 * tx1 + w2 * tx2 + b for tx1, tx2, _ in norm_train]
errs = [p - y for p, (_, _, y) in zip(preds, norm_train)]
loss_before = sum(e ** 2 for e in errs) / len(errs)

# 2. 批量平均解析梯度与同步更新
gw1 = 2.0 * sum(e * tx1 for e, (tx1, _, _) in zip(errs, norm_train)) / len(errs)
gw2 = 2.0 * sum(e * tx2 for e, (_, tx2, _) in zip(errs, norm_train)) / len(errs)
gb = 2.0 * sum(errs) / len(errs)
w1, w2, b = w1 - lr * gw1, w2 - lr * gw2, b - lr * gb

preds_after = [w1 * tx1 + w2 * tx2 + b for tx1, tx2, _ in norm_train]
loss_after = sum((p - y) ** 2 for p, (_, _, y) in zip(preds_after, norm_train)) / len(norm_train)
print(f"loss: {loss_before:.6f} -> {loss_after:.6f} | params: w1={w1:.6f}, w2={w2:.6f}, b={b:.6f}")
```

在 PyTorch 等自动微分框架中，`loss.backward()` 默认将新算出的梯度**累加（`+=`）**到参数张量的 `.grad` 缓冲区（以便支持大批量梯度累积 Gradient Accumulation）。因此在常规独立 Mini-batch 循环中，每次更新前必须显式调用 `optimizer.zero_grad()` 清空上一批残留梯度，否则步进方向会被历史批次污染（多层非线性与交叉熵反传详见[九参数神经网络完整训练](../../examples/neural-network-training.md)）。

---

**继续阅读：** [场景 5：匝道汇入决策——动作条件期望与受约束可行域](05-merging.md) · [场景课总览](index.md) · [主书第八章](../../book/index.md#chapter-08)
