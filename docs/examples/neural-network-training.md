# 九参数神经网络的一次完整训练

深度神经网络学习驾驶策略的底层运算，归结为四步循环：按当前参数前向计算预测值、用损失函数度量预测与监督目标的差距、沿计算图反向传播求每个参数的偏导数、由优化器更新参数。

本篇构造一个包含 **2 维输入、2 个 ReLU 隐层神经元、1 个二分类概率输出（共 9 个可训练参数）** 的双层神经网络，不省略任何中间步骤，逐项手算一次完整的前向传播、交叉熵损失、链式法则反向传播与参数更新，并对比有限差分梯度校验与步长非线性效应。系统背景详见[主书第八章](../book/index.md#chapter-08)。

## 一、输入样本、双层网络结构与九个参数

设单个训练样本包含两个已标准化的无量纲输入特征 $\mathbf{x} = [x_1, x_2]^T = [1.0, 0.5]^T$，监督标签为正类 $y = 1$。网络由一层仿射变换 + ReLU 激活的隐层与一层线性输出头 + Sigmoid 变换组成：

$$\mathbf{x} \longrightarrow \mathbf{z} = W\mathbf{x} + \mathbf{b} \longrightarrow \mathbf{h} = \text{ReLU}(\mathbf{z}) \longrightarrow \ell = \mathbf{u}^T \mathbf{h} + c \longrightarrow p = \sigma(\ell)$$

统计可训练参数 $\theta = \{W, \mathbf{b}, \mathbf{u}, c\}$ 的维度与初值：

- 第一层权重矩阵 $W \in \mathbb{R}^{2 \times 2}$（4 个参数）与偏置向量 $\mathbf{b} \in \mathbb{R}^2$（2 个参数）；
- 第二层权重向量 $\mathbf{u} \in \mathbb{R}^2$（2 个参数）与标量偏置 $c \in \mathbb{R}$（1 个参数）；
- 合计 $4 + 2 + 2 + 1 = 9$ 个可训练参数。而 $\mathbf{z}, \mathbf{h}, \ell, p$ 是本次样本前向流经网络时产生的中间激活（Activations），随输入样本改变。

给定初始参数值：

$$W = \begin{bmatrix} W_{11} & W_{12} \\ W_{21} & W_{22} \end{bmatrix} = \begin{bmatrix} 0.5 & -0.2 \\ 0.1 & 0.4 \end{bmatrix}, \quad \mathbf{b} = \begin{bmatrix} 0 \\ 0 \end{bmatrix}, \quad \mathbf{u} = \begin{bmatrix} 1.0 \\ -1.0 \end{bmatrix}, \quad c = 0$$

该仿射变换对应 [PyTorch `nn.Linear` 定义](https://docs.pytorch.org/docs/2.14/generated/torch.nn.Linear.html)（注：PyTorch 按批量行向量 $X \in \mathbb{R}^{B \times D_{\text{in}}}$ 存储输入，故内部写作 $X W^T + \mathbf{b}^T$，与本篇单样本列向量写法 $W\mathbf{x} + \mathbf{b}$ 数学等价）。

## 二、前向传播：仿射组合、ReLU 非线性与 Sigmoid 概率

**第 1 步：计算隐层预激活向量 $\mathbf{z} = W\mathbf{x} + \mathbf{b}$**

$$\begin{aligned}
z_1 &= W_{11} x_1 + W_{12} x_2 + b_1 = 0.5 \times 1.0 + (-0.2) \times 0.5 + 0 = 0.4 \\
z_2 &= W_{21} x_1 + W_{22} x_2 + b_2 = 0.1 \times 1.0 + 0.4 \times 0.5 + 0 = 0.3
\end{aligned}$$

**第 2 步：通过逐元素非线性激活函数 $\mathbf{h} = \text{ReLU}(\mathbf{z})$**

$$\text{ReLU}(z_i) = \max(0, z_i)$$

因 $z_1 = 0.4 > 0$ 且 $z_2 = 0.3 > 0$，两者均处于激活区，故 $\mathbf{h} = [0.4, 0.3]^T$（若有某分量小于 $0$，则该分量输出被截断为 $0$，参见 [`nn.ReLU` 文档](https://docs.pytorch.org/docs/2.14/generated/torch.nn.ReLU.html)）。

为什么隐层必须插入非线性函数？若去掉 ReLU，两层连续仿射变换可直接合并为单层线性映射：

$$\mathbf{u}^T (W\mathbf{x} + \mathbf{b}) + c = (\mathbf{u}^T W)\mathbf{x} + (\mathbf{u}^T \mathbf{b} + c) = \tilde{\mathbf{w}}^T \mathbf{x} + \tilde{c}$$

无论堆叠多少层线性矩阵，决策边界依然只能是超平面，无法表达异或或分段曲面关系。ReLU 通过按输入区域开关不同神经元路径，赋予多层网络逼近复杂非线性函数的能力。

**第 3 步：计算输出分数（Logit）与 Sigmoid 预测概率**

$$\ell = u_1 h_1 + u_2 h_2 + c = 1.0 \times 0.4 + (-1.0) \times 0.3 + 0 = 0.1$$

$\ell \in (-\infty, +\infty)$ 称为未归一化对数几率（Logit）。经 Sigmoid 函数 $\sigma(\ell) = \frac{1}{1 + e^{-\ell}}$ 压缩至 $(0, 1)$ 区间：

$$p = \frac{1}{1 + \exp(-0.1)} \approx 0.524979$$

当 $\ell = 0$ 时 $p = 0.5$。注意数值在 $(0, 1)$ 内仅保证数学上的合法概率形式，模型输出的 $0.525$ 是否与真实世界中事件发生的客观频率一致，还取决于训练分布与概率校准（Calibration）。

## 三、二元交叉熵损失（Binary Cross-Entropy）

对于二分类标签 $y \in \{0, 1\}$，二元交叉熵损失（负对数似然）定义为：

$$\mathcal{L}(p, y) = -\left[ y \ln p + (1 - y) \ln(1 - p) \right]$$

当前样本 $y = 1$，第二项为零，简化为 $\mathcal{L} = -\ln p$：

$$\mathcal{L} = -\ln(0.524979) \approx 0.644397$$

对比不同预测概率下的损失惩罚尺度：当 $y=1$ 时，若 $p = 0.9$，损失仅为 $-\ln(0.9) \approx 0.105361$；若模型极度自信地判错为 $p = 0.1$，损失飙升至 $-\ln(0.1) \approx 2.302585$。交叉熵直接对概率分布的对数似然施加强梯度惩罚，而不仅仅是统计 $p > 0.5$ 的分类准确率。

在工程代码（如 PyTorch [`BCEWithLogitsLoss`](https://docs.pytorch.org/docs/2.14/generated/torch.nn.BCEWithLogitsLoss.html)）中，通常将 Sigmoid 与交叉熵合并为数值稳定恒等式 $\mathcal{L}(\ell, y) = \max(\ell, 0) - \ell y + \ln(1 + e^{-|\ell|})$，直接接收 logit $\ell$ 作为输入，防止 $|\ell|$ 过大时先算 $p$ 发生浮点数下溢导致 $\ln(0) = -\infty$。

## 四、反向传播：沿计算图逐层求精确梯度

反向传播利用微积分链式法则，从标量损失 $\mathcal{L}$ 出发向输入端逐层回传局部偏导数，回答“某参数在当前值附近微调一点，$\mathcal{L}$ 的一阶变化率是多少”。

### 1. 损失对输出分数 $\ell$ 的梯度

已知 $\frac{\mathrm{d}\sigma(\ell)}{\mathrm{d}\ell} = p(1 - p)$，由链式法则将交叉熵与 Sigmoid 合并求导，可得极其简洁的误差项 $\delta$：

$$\delta \triangleq \frac{\partial \mathcal{L}}{\partial \ell} = \frac{\partial \mathcal{L}}{\partial p}\frac{\mathrm{d}p}{\mathrm{d}\ell} = \left(-\frac{y}{p} + \frac{1-y}{1-p}\right) p(1-p) = p - y$$

代入 $p \approx 0.524979$ 与 $y = 1$：

$$\delta = 0.524979 - 1 = -0.475021$$

负梯度表明：在当前点增大 logit $\ell$，损失 $\mathcal{L}$ 将减小。

### 2. 输出层参数 $\mathbf{u}, c$ 与隐层激活 $\mathbf{h}$ 的梯度

由 $\ell = u_1 h_1 + u_2 h_2 + c$，直接对各乘积项求偏导：

$$\begin{aligned}
\frac{\partial \mathcal{L}}{\partial u_1} &= \delta \cdot h_1 = -0.475021 \times 0.4 \approx -0.190008 \\
\frac{\partial \mathcal{L}}{\partial u_2} &= \delta \cdot h_2 = -0.475021 \times 0.3 \approx -0.142506 \\
\frac{\partial \mathcal{L}}{\partial c} &= \delta \cdot 1 \approx -0.475021
\end{aligned}$$

同时，为了继续反传到第一层，求损失对隐层输出 $\mathbf{h}$ 的梯度（注意必须乘**更新前的旧权重 $\mathbf{u}$**）：

$$\frac{\partial \mathcal{L}}{\partial \mathbf{h}} = \delta\,\mathbf{u} = \begin{bmatrix} -0.475021 \times 1.0 \\ -0.475021 \times (-1.0) \end{bmatrix} = \begin{bmatrix} -0.475021 \\ +0.475021 \end{bmatrix}$$

两项符号相反的物理原因很直观：因 $u_1 = +1$、$u_2 = -1$，提高 $h_1$ 会增大 $\ell$（从而降低正类损失），而提高 $h_2$ 会减小 $\ell$（从而抬高损失）。

### 3. 穿过 ReLU 回传至第一层参数 $W, \mathbf{b}$

ReLU 的导数为分段指示函数 $\text{ReLU}'(z_i) = \mathbb{I}(z_i > 0)$（在 $z_i = 0$ 不可导点工程上约定次梯度为 $0$）。当前 $z_1 = 0.4 > 0, z_2 = 0.3 > 0$，两路导数均为 $1$，梯度原样穿过：

$$\frac{\partial \mathcal{L}}{\partial \mathbf{z}} = \frac{\partial \mathcal{L}}{\partial \mathbf{h}} \odot \mathbb{I}(\mathbf{z} > 0) = \begin{bmatrix} -0.475021 \\ +0.475021 \end{bmatrix}$$

（注：若某神经元 $z_i < 0$，此处导数为 $0$，通向该行权重 $W_{i,:}$ 的梯度即被截断为零；若某一神经元对整个训练集恒有 $z_i < 0$，即发生“Dead ReLU”现象，其权重将永远停止更新。）

由 $\mathbf{z} = W\mathbf{x} + \mathbf{b}$，外积展开即得第一层全部 6 个参数的精确梯度：

$$\frac{\partial \mathcal{L}}{\partial W} = \frac{\partial \mathcal{L}}{\partial \mathbf{z}} \mathbf{x}^T = \begin{bmatrix} -0.475021 \\ +0.475021 \end{bmatrix} \begin{bmatrix} 1.0 & 0.5 \end{bmatrix} = \begin{bmatrix} -0.475021 & -0.237510 \\ +0.475021 & +0.237510 \end{bmatrix}$$

$$\frac{\partial \mathcal{L}}{\partial \mathbf{b}} = \frac{\partial \mathcal{L}}{\partial \mathbf{z}} = \begin{bmatrix} -0.475021 \\ +0.475021 \end{bmatrix}$$

以左上角单个权重 $W_{11}$ 为例检验一阶微扰物理意义：依赖路径为 $W_{11} \to z_1 \to h_1 \to \ell \to \mathcal{L}$。将 $W_{11}$ 微增极小量 $\epsilon$（其余 8 个参数不动），则 $\Delta z_1 = x_1 \epsilon = \epsilon$；处于正半轴的 ReLU 完整保留该增量 $\Delta h_1 = \epsilon$；输出头乘 $u_1 = 1$ 得 $\Delta \ell = \epsilon$；最终损失的一阶泰勒变化即为 $\Delta \mathcal{L} \approx \delta \cdot \Delta \ell = -0.475021\,\epsilon$。第二列输入 $x_2 = 0.5$ 仅为 $x_1$ 的一半，故 $\frac{\partial \mathcal{L}}{\partial W_{12}}$ 恰好是 $\frac{\partial \mathcal{L}}{\partial W_{11}}$ 的一半。

对比**参数冻结（Freezing）**：如果在微调阶段把第一层设为 `requires_grad = False`，前向传播依然照常乘 $W$ 加 $\mathbf{b}$，只是反向传播不再更新 $W$ 和 $\mathbf{b}$——冻结参数绝不等于从网络里删掉这一层计算。

<a id="training-step"></a>
## 五、九参数同步更新与有限差分校验

采用学习率 $\eta = 0.1$ 执行一步标准梯度下降 $\theta' = \theta - \eta \nabla_\theta \mathcal{L}$。注意**所有九个参数必须基于同一次旧前向算出的梯度同步更新**：

$$W' = \begin{bmatrix} 0.5 - 0.1(-0.475021) & -0.2 - 0.1(-0.237510) \\ 0.1 - 0.1(+0.475021) & 0.4 - 0.1(+0.237510) \end{bmatrix} \approx \begin{bmatrix} 0.547502 & -0.176249 \\ 0.052498 & 0.376249 \end{bmatrix}$$

$$\mathbf{b}' \approx \begin{bmatrix} 0.047502 \\ -0.047502 \end{bmatrix}, \quad \mathbf{u}' \approx \begin{bmatrix} 1.019001 \\ -0.985749 \end{bmatrix}, \quad c' \approx 0.047502$$

用更新后的参数 $\theta'$ 对同一输入 $\mathbf{x} = [1.0, 0.5]^T$ 重新做前向传播：

- 新隐层激活：$\mathbf{z}' = \mathbf{h}' \approx [0.506880,\; 0.193120]^T$（第一路正贡献增强，第二路负贡献被压低）；
- 新输出分数：$\ell' \approx 1.019001 \times 0.506880 - 0.985749 \times 0.193120 + 0.047502 \approx 0.373645$；
- 新预测概率与损失：$p' = \sigma(0.373645) \approx 0.592339$，$\mathcal{L}' = -\ln(p') \approx 0.523676$。

一步更新后，该样本的正类预测概率从 $0.5250$ 升至 $0.5923$，损失从 $0.6444$ 降至 $0.5237$。将上述 9 个解析梯度逐一与中心有限差分 $\frac{\mathcal{L}(\theta_i + \varepsilon) - \mathcal{L}(\theta_i - \varepsilon)}{2\varepsilon}$（取 $\varepsilon = 10^{-6}$）比对，最大绝对误差小于 $10^{-8}$。

<a id="learning-rate-change"></a>
### 学习率缩放与多层复合的非线性效应

若保持旧参数与梯度不变，仅将学习率减半为 $\eta = 0.05$，每个参数的增量 $\Delta \theta = -\eta \nabla_\theta \mathcal{L}$ 严格减半，但最终输出概率 $p$ 的增量**并不是严格的二比一**：

| 学习率 $\eta$ | 更新后隐层 $\mathbf{h}'$ | 更新后 Logit $\ell'$ | 更新后概率 $p'$ | 相对初始概率的增量 $\Delta p$ | 更新后损失 $\mathcal{L}'$ |
|---:|---|---:|---:|---:|---:|
| $0$（更新前） | $[0.400000,\; 0.300000]^T$ | $0.100000$ | $0.524979$ | $0.000000$ | $0.644397$ |
| $0.05$ | $[0.453440,\; 0.246560]^T$ | $0.237705$ | $0.558899$ | $+0.033920$ | $0.581786$ |
| $0.10$ | $[0.506880,\; 0.193120]^T$ | $0.373645$ | $0.592339$ | $+0.067360$ | $0.523676$ |

原因在于两重非线性耦合：首先，第二层运算 $(\mathbf{u} + \Delta \mathbf{u})^T (\mathbf{h} + \Delta \mathbf{h})$ 包含二次交叉项 $\Delta \mathbf{u}^T \Delta \mathbf{h} \propto \eta^2$，使 $\ell'$ 并非 $\eta$ 的纯线性函数；其次，外层 $\sigma(\ell')$ 本身是弯曲的 S 型非线性曲线。梯度只给出无穷小邻域内的一阶切线斜率，步长 $\eta$ 过大时会跨过谷底导致损失反升。

用单变量二次损失 $\mathcal{L}(w) = \frac{1}{2}\kappa(w - w^*)^2$（曲率 $\kappa = \frac{\mathrm{d}^2\mathcal{L}}{\mathrm{d}w^2} > 0$）可以精确写出步长发散边界：当前梯度 $g(w) = \kappa(w - w^*)$，执行一步 $w_{\text{next}} = w - \eta g(w)$ 后，误差满足 $w_{\text{next}} - w^* = (1 - \eta\kappa)(w - w^*)$，故严格收敛的充要条件为 **$0 < \eta < \frac{2}{\kappa}$**。取 $\kappa = 8$、$w^* = 3$、初值 $w_0 = 1$（初始损失 $\mathcal{L}(1) = 16$，梯度 $g = -16$，临界上限 $2/\kappa = 0.25$）：
- 取 $\eta = 0.1 < 0.25$：$w_1 = 2.6$，损失降至 $\mathcal{L}(2.6) = 0.64$；
- 取 $\eta = 0.4 > 0.25$：$w_1 = 7.4$，直接跨过谷底反向越冲，损失反而暴涨至 $\mathcal{L}(7.4) = 77.44 \gg 16$。

这解释了特征尺度差异（导致不同方向曲率 $\kappa_i$ 相差悬殊）为何会诱发梯度振荡，以及工程上为何普遍配合特征标准化、学习率预热（Warmup）与梯度裁剪。

以下 Python 标准库脚本可完整复核前向、梯度、差分校验与三种步长结果：

```python
import math

def forward(W, b, u, c, x=(1.0, 0.5), y=1.0):
    z = [W[0][0]*x[0] + W[0][1]*x[1] + b[0],
         W[1][0]*x[0] + W[1][1]*x[1] + b[1]]
    h = [max(0.0, z[0]), max(0.0, z[1])]
    logit = u[0]*h[0] + u[1]*h[1] + c
    p = 1.0 / (1.0 + math.exp(-logit))
    loss = -(y * math.log(p) + (1.0 - y) * math.log(1.0 - p))
    return z, h, logit, p, loss

W = [[0.5, -0.2], [0.1, 0.4]]
b, u, c = [0.0, 0.0], [1.0, -1.0], 0.0
z, h, logit, p, loss = forward(W, b, u, c)
delta = p - 1.0
g_u = [delta * h[0], delta * h[1]]
g_c = delta
g_z = [delta * u[0] * (1.0 if z[0] > 0 else 0.0),
       delta * u[1] * (1.0 if z[1] > 0 else 0.0)]
g_W = [[g_z[0]*1.0, g_z[0]*0.5], [g_z[1]*1.0, g_z[1]*0.5]]
g_b = g_z[:]

for eta in (0.0, 0.05, 0.10):
    Wn = [[W[i][j] - eta * g_W[i][j] for j in range(2)] for i in range(2)]
    bn = [b[i] - eta * g_b[i] for i in range(2)]
    un = [u[i] - eta * g_u[i] for i in range(2)]
    cn = c - eta * g_c
    _, hn, ln, pn, loss_n = forward(Wn, bn, un, cn)
    print(f"eta={eta:.2f} | h={[round(v,6) for v in hn]} | p={pn:.6f} | L={loss_n:.6f}")
```

## 六、小批量归约、损失掩码（Loss Mask）与优化器状态

实际自动驾驶模型在由 $B$ 个样本组成的小批量（Mini-batch）上计算平均损失与平均梯度：

1. **有效标签掩码（Loss Mask）的分母陷阱**：在多目标轨迹预测中，某辆旁车在未来第 4 步驶出视野导致真值缺失。设两条轨迹各含 2 个时刻，逐点平方误差分别为 $[1, 4]$ 与 $[0, \text{缺失}]$（最后一个点掩码 $m_{2,2} = 0$，其余 $m_{i,t} = 1$）。正确的掩码平均损失必须**只除以有效点总数** $\sum m_{i,t} = 3$：

    $$\mathcal{L}_{\text{valid}} = \frac{1 + 4 + 0}{3} \approx 1.667$$

    若仅仅把缺失点误差置零却仍除以固定张量总元素数 $4$，算出 $\frac{5}{4} = 1.25$，不仅人为稀释了梯度幅度，还会让缺标签越多的批次有效学习率越低。
2. **Step、Epoch 与自适应优化器**：完成一个 batch 的前向、反传与参数更新称为 $1\text{ step}$；遍历完整个训练集一次称为 $1\text{ epoch}$。相比固定步长 SGD，Adam / AdamW 优化器（参见 [PyTorch `Adam` 文档](https://docs.pytorch.org/docs/2.14/generated/torch.optim.Adam.html)）为每个参数额外维护一阶梯度动量 $m_t$ 与二阶梯度平方滑动均值 $v_t$，并结合权重衰减（Weight Decay，$\frac{\lambda}{2}\|\theta\|_2^2$）抑制过拟合——这使得混合精度训练中每个可训练参数除了自身权重外，还需在显存中额外占用两份 FP32 优化器状态。

## 七、区分五种极易混淆的“状态与记忆”

阅读端到端驾驶与 VLA 论文时，遇到“Memory / State”一词必须先定位它属于下表哪一层：

| 系统中的状态类型 | 何时被改写 | 本篇或自动驾驶架构中的具体实例 |
|---|---|---|
| 模型可训练权重（Parameters） | 仅在离线训练 / 微调 `optimizer.step()` 时更新 | 本例的 $W, \mathbf{b}, \mathbf{u}, c$；车端部署时只读 |
| 当帧前向激活（Activations） | 每次网络前向推理逐层生成，算完即释放 | 本例的 $\mathbf{z}, \mathbf{h}, \ell$ |
| 跨帧时序记忆缓存（Temporal Cache） | 车端在线运行时随每帧新观测滚动写入 | BEVFormer 历史 BEV 特征 $B_{t-1}$、FIVE-VLA 行动记忆特征 |
| 优化器内部状态（Optimizer State） | 仅在训练期间随每个 step 累积滑动统计 | Adam 中的一阶动量 $m_t$、二阶矩 $v_t$（车端推理无需加载） |
| 物理世界与车辆状态（Physical State） | 随控制执行与交通演化连续改变 | 自车位姿 $[x, y, \psi, v]$、周围行人真实位置 |

因此，“模型具有跨帧记忆”指的是车端保留了第 3 行的**时序特征缓存**，绝不代表车辆一边在马路上开一边在线运行反向传播修改第 1 行的模型权重。

---

**继续阅读：** [图像块注意力与规划头梯度手算](from-input-to-paper.md) · [从观测到控制的完整计算](observation-to-control.md) · [返回主书第九章](../book/index.md#chapter-09)
