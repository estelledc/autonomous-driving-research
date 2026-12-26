# 029 场景流：自车与目标刚体运动分解、软对应流嵌入与孔径退化

前一秒，三维占据网格在路口边缘标出了一团不属于任何已知车辆类别的异形点云簇（比如一辆推着大号纸箱平板车正在转向的三轮车，或一扇突然向外推开的车门）。单帧占据只知道“它此刻占着哪几格”，却不知道**这团未分类点云表面每一个点正在朝哪个方向移动、速度有多快**。如果直接拿前后两帧激光雷达局部坐标相减，自车自己往前开了 $1.0\text{ m}$ 并左转了 $2^\circ$，连路边整排静止建筑物的点都在向后旋转退移；更麻烦的是，激光雷达第二帧重新发射激光束，根本不会打在第一帧的同一个物理原子点上。

**三维场景流（3D Scene Flow）**直接估计动态三维场景中表面点从 $t_0$ 到 $t_1$ 的稠密三维运动向量场 [1]。它是底层不依赖封闭类别框的通用运动感知基石：既能把静态背景与任意异形移动物体剥离开（运动目标分割 MOS），又能揭示正在掉头或开门的物体局部表面各处的非均匀速度分布。

---

## 一、参考系对齐与刚体表面点场景流的严格分解

设连续两个时刻 $t_0$ 与 $t_1 = t_0 + \Delta t$，激光雷达在各自瞬时传感器坐标系 $\mathcal{S}_0, \mathcal{S}_1$ 下采集到两帧无序点云 $P = \{\mathbf{x}_i \in \mathbb{R}^3\}_{i=1}^{N_1}$ 与 $Q = \{\mathbf{y}_j \in \mathbb{R}^3\}_{j=1}^{N_2}$（注意通常 $N_1 \neq N_2$，且无逐点索引对应 [1, §3]）。

### 1. 扣除自车六自由度运动（Ego-Motion Compensation）

设里程计/定位模块给出两个时刻传感器系到局部固定世界系 $\mathcal{W}$ 的刚体位姿变换 $T_{\mathcal{W}\mathcal{S}_0} = [R_0 \mid \mathbf{t}_0]$ 与 $T_{\mathcal{W}\mathcal{S}_1} = [R_1 \mid \mathbf{t}_1]$（等价相对运动 $T_{\mathcal{S}_0 \leftarrow \mathcal{S}_1} = T_{\mathcal{W}\mathcal{S}_0}^{-1} T_{\mathcal{W}\mathcal{S}_1}$）。先将第二帧点云全部对齐回第一帧传感器系 $\mathcal{S}_0$（或统一投到世界系 $\mathcal{W}$）：

$$\tilde{\mathbf{y}}_j^{(\mathcal{S}_0)} = T_{\mathcal{S}_0 \leftarrow \mathcal{S}_1} \circ \mathbf{y}_j = R_0^T \big(R_1 \mathbf{y}_j + \mathbf{t}_1 - \mathbf{t}_0\big)$$

完成这一步自车补偿后，**一切真实静止的地面、墙体与护栏点，其真实世界场景流恒为零向量 $\mathbf{f}_i^* = \mathbf{0}$**；任何非零真实位移 $\mathbf{f}_i^* = \mathbf{x}'_i - \mathbf{x}_i \in \mathbb{R}^3$（其中 $\mathbf{x}'_i$ 为第一帧采样点 $\mathbf{x}_i$ 附着的那个物理表面质点在 $t_1$ 时刻经自车对齐后的真实空间位置）才纯粹反映外部物体的客观运动，除以 $\Delta t$ 即得该表面点的区间平均三维线速度 $\mathbf{v}_i = \mathbf{f}_i^* / \Delta t$（单位 $\text{m/s}$）。

> **阅读论文与开源代码必查契约**：部分早期点云场景流基准（如 FlyingThings3D 或未提供里程计的原始帧对）将监督真值定义为**未扣除自车运动的总相对流** $\mathbf{f}_{\text{total}, i} = \mathbf{x}_i^{(\mathcal{S}_1)}(t_1) - \mathbf{x}_i^{(\mathcal{S}_0)}(t_0)$；而在自动驾驶标准协议（如 Argoverse 2 / Waymo 场景流基准）中，必须先用自车位姿扣除自车运动诱导流 $\mathbf{f}_{\text{ego}, i} = (T_{\mathcal{S}_1 \leftarrow \mathcal{S}_0} \circ \mathbf{x}_i) - \mathbf{x}_i$，仅预测与评测残差目标真实运动流，否则网络 $90\%$ 的容量都在重复拟合自车里程计。

### 2. 为什么同一辆刚体车上的点，场景流向量并不相等？

很多人直觉以为“同一辆刚体车上所有点的位移向量都一样”。**这只在目标做纯平移运动（无任何转向角速度）时才成立！**

设外部目标在 $\mathcal{W}$ 系内绕其自身质心 $\mathbf{c}_0$ 经历了一次刚体旋转 $R_{\text{obj}} \in SO(3)$ 并产生质心平移 $\mathbf{d}_{\text{obj}} \in \mathbb{R}^3$，则目标表面任意点 $\mathbf{p}_0$ 在 $t_1$ 时刻移动到 $\mathbf{p}_1 = R_{\text{obj}}(\mathbf{p}_0 - \mathbf{c}_0) + \mathbf{c}_0 + \mathbf{d}_{\text{obj}}$。由此导出刚体表面逐点场景流的精确分解公式：

$$\mathbf{f}(\mathbf{p}_0) = \mathbf{p}_1 - \mathbf{p}_0 = \underbrace{(R_{\text{obj}} - I)(\mathbf{p}_0 - \mathbf{c}_0)}_{\text{绕质心旋转杠杆臂位移}} + \underbrace{\mathbf{d}_{\text{obj}}}_{\text{整体质心平移}}$$

当帧间时间 $\Delta t$ 很短、目标瞬时角速度向量为 $\boldsymbol{\omega}_{\text{obj}}$、质心线速度为 $\mathbf{v}_{\text{obj}}$ 时，一阶近似 $R_{\text{obj}} \approx I + [\boldsymbol{\omega}_{\text{obj}}]_\times \Delta t$ 给出瞬时速度场分解：

$$\mathbf{v}(\mathbf{p}_0) = \frac{\mathbf{f}(\mathbf{p}_0)}{\Delta t} \approx \mathbf{v}_{\text{obj}} + \boldsymbol{\omega}_{\text{obj}} \times (\mathbf{p}_0 - \mathbf{c}_0)$$

离旋转中心越远的车头与车尾，旋转叉乘项 $\boldsymbol{\omega}_{\text{obj}} \times (\mathbf{p}_0 - \mathbf{c}_0)$ 越大；而对于挥手横穿的行人或推开车门的非刚体过程，不同部位的场景流进一步呈现分段铰接或非刚性速度场。

---

## 二、无精确点对应下的场景流估计架构与自监督损失

```mermaid
flowchart LR
  P0["t_0 点云 (已对齐世界/S_0 系)<br/>P: [N_1, 3]"] --> FE0["多尺度点特征提取<br/>(PointNet++ / 体素主干)<br/>{(x_i, f_i)}"]
  P1["t_1 点云 (经自车位姿补偿)<br/>Q_aligned: [N_2, 3]"] --> FE1["同权重点特征提取<br/>{(y_j, g_j)}"]
  FE0 --> EMB["软对应流嵌入层 (Flow Embedding)<br/>半径 r 邻域聚合特征相似度与位移差<br/>y_j - x_i 投票"]
  FE1 --> EMB
  EMB --> UP["平滑精修与上采样解码<br/>输出逐点 3D 场景流 [N_1, 3]<br/>及动静分割掩码"]
```

### 1. FlowNet3D 软对应流嵌入层（Flow Embedding Layer）

激光雷达每帧独立扫描，第二帧点集 $Q$ 里通常根本不存在第一帧点 $\mathbf{x}_i$ 的精确物理同一点 $\mathbf{x}'_i$。**FlowNet3D** [1, §4.2] 摒弃了“强行找唯一最近邻点相减”的脆弱做法，设计了**流嵌入层**：对第一帧每个采样点 $(\mathbf{x}_i, \mathbf{f}_i)$（$\mathbf{f}_i \in \mathbb{R}^c$ 为局部几何特征），在第二帧点云中搜索欧氏距离不超过搜索半径 $r$ 的所有候选邻点 $(\mathbf{y}_j, \mathbf{g}_j)$，将双方特征与相对位移向量 $\mathbf{y}_j - \mathbf{x}_i \in \mathbb{R}^3$ 一并送入可训练共享多层感知机 $h(\cdot)$ 并做逐通道最大池化，聚合软对应运动投票 [1, 式 2]：

$$\mathbf{e}_i = \max_{\{j \mid \|\mathbf{y}_j - \mathbf{x}_i\|_2 \le r\}} \Big\{ h\big(\mathbf{f}_i,\ \mathbf{g}_j,\ \mathbf{y}_j - \mathbf{x}_i\big) \Big\} \in \mathbb{R}^{c'}$$

随后经多层集合卷积扩大空间感受野（在局部平坦区域传播边界处的清晰运动线索），再通过可学习上采样层（Set Upconv）恢复全分辨率逐点流向量 $\hat{\mathbf{d}}_i \in \mathbb{R}^3$ [1, §4.3]。在大规模车载点云实时部署中（如 FastFlow3D / DeFlow），为避免逐点球查询 $\mathcal{O}(N_1 N_2)$ 的耗时瓶颈，进一步将两帧点云先编码为 PointPillars 柱体伪图像特征，在规则 BEV/体素网格上直接做跨帧特征相关与解码，将单帧耗时从百毫秒级压回 $10\text{–}20\text{ ms}$。

### 2. 有监督 $L_2$ 损失 vs 自监督 Chamfer 距离与刚性平滑正则

- **有监督训练**：当具备 3D 跟踪框合成或仿真真值流 $\mathbf{d}_i^*$ 时，直接最小化端点误差（End-Point Error, EPE）：$\mathcal{L}_{\text{sup}} = \frac{1}{N_1}\sum_{i=1}^{N_1} \|\hat{\mathbf{d}}_i - \mathbf{d}_i^*\|_2$。
- **无真值自监督训练**（如 *Just Go with the Flow* [2] / PointPWC-Net）：真实街景难以为每个非刚体表面点手工标注逐点真值流。自监督路线将第一帧点按预测流前推得到变形点云 $\hat{P}' = \{\mathbf{x}_i + \hat{\mathbf{d}}_i\}_{i=1}^{N_1}$，最小化 $\hat{P}'$ 与第二帧观测点云 $Q$ 之间的双向 **Chamfer 距离（最近邻几何贴合度）**，并辅以**局部拉普拉斯空间平滑正则**（约束相邻点流向量一致）与**前向—反向循环一致性（Cycle Consistency）**损失：

    $$\mathcal{L}_{\text{Chamfer}}(\hat{P}', Q) = \frac{1}{N_1}\sum_{\mathbf{p}' \in \hat{P}'} \min_{\mathbf{q} \in Q} \|\mathbf{p}' - \mathbf{q}\|_2^2 + \frac{1}{N_2}\sum_{\mathbf{q} \in Q} \min_{\mathbf{p}' \in \hat{P}'} \|\mathbf{q} - \mathbf{p}'\|_2^2$$

---

## 三、不跳步算例：自车转弯补偿与 $12\text{ m}$ 大客车旋转表面流场

### 算例 1：自车既前进又左转时，剥离静止墙面点的表观运动

设局部水平面（$X$ 前、$Y$ 左，$z$ 略），$t_0 = 0\text{ s}$ 时自车位于世界原点 $(0, 0)$、航向 $\psi_0 = 0$；经过 $\Delta t = 0.10\text{ s}$ 到 $t_1$ 时，自车前进并微左转至世界位姿 $\mathbf{t}_1 = [1.00,\ 0.05]^T\text{ m}$、航向 $\psi_1 = 0.10\text{ rad}$（约 $5.73^\circ$，$\cos 0.10 \approx 0.9950,\ \sin 0.10 \approx 0.0998$）。

考察路边一处**完全静止的消防栓点**，其真实世界坐标恒为 $\mathbf{p}_{\mathcal{W}} = [20.00,\ -2.00]^T\text{ m}$：

1. **$t_0$ 时刻传感器读数**：因 $T_{\mathcal{W}\mathcal{S}_0} = I$，得 $\mathbf{p}_{\mathcal{S}_0} = [20.00,\ -2.00]^T\text{ m}$；
2. **$t_1$ 时刻传感器读数**：$\mathbf{p}_{\mathcal{S}_1} = R(\psi_1)^T (\mathbf{p}_{\mathcal{W}} - \mathbf{t}_1)$，其中 $\mathbf{p}_{\mathcal{W}} - \mathbf{t}_1 = [19.00,\ -2.05]^T$：

    $$\begin{bmatrix} x_{\mathcal{S}_1} \\ y_{\mathcal{S}_1} \end{bmatrix} = \begin{bmatrix} 0.9950 & 0.0998 \\ -0.0998 & 0.9950 \end{bmatrix} \begin{bmatrix} 19.00 \\ -2.05 \end{bmatrix} \approx \begin{bmatrix} 18.905 - 0.205 \\ -1.896 - 2.040 \end{bmatrix} = \begin{bmatrix} 18.700\text{ m} \\ -3.936\text{ m} \end{bmatrix}$$

3. **对比未补偿与已补偿结果**：
    - 若不做完整 $SE(3)$ 自车位姿变换，直接拿传感器坐标相减：$\mathbf{p}_{\mathcal{S}_1} - \mathbf{p}_{\mathcal{S}_0} = [-1.300,\ -1.936]^T\text{ m}$，甚至只做一维纵向里程 $+1.0\text{ m}$ 加回补偿，仍会残留高达 **$-1.94\text{ m}$（折合横向伪速度 $-19.4\text{ m/s}$！）** 的旋转杠杆臂假运动——因为自车仅转了 $0.10\text{ rad}$，在 $20\text{ m}$ 远处就会扫出 $20 \times 0.10 = 2.0\text{ m}$ 的横向表观横移！
    - 用完整刚体变换 $\mathbf{p}_{\mathcal{W}}(t_1) = R(\psi_1)\mathbf{p}_{\mathcal{S}_1} + \mathbf{t}_1 = [20.00,\ -2.00]^T\text{ m}$ 还原后，世界场景流 $\mathbf{f}_{\mathcal{W}} = \mathbf{p}_{\mathcal{W}}(t_1) - \mathbf{p}_{\mathcal{W}}(t_0) = [0.00,\ 0.00]^T\text{ m}$，精确归零。

### 算例 2：正在路口左转的 $12\text{ m}$ 大客车，车头与车尾点流向量截然相反

设世界系下，一辆长 $L_{\text{bus}} = 12.0\text{ m}$ 的公交车质心位于 $\mathbf{c}_0 = [25.0,\ 0.0,\ 1.5]^T\text{ m}$，车身此刻沿 $X$ 轴正向摆放；公交车正以质心线速度 $\mathbf{v}_{\text{obj}} = [4.0,\ 0.0,\ 0.0]^T\text{ m/s}$、绕 $+Z$ 轴左转角速度 $\boldsymbol{\omega}_{\text{obj}} = [0,\ 0,\ 0.50]^T\text{ rad/s}$ 转弯。计算 $\Delta t = 0.10\text{ s}$ 内车头中心点 $\mathbf{p}_{\text{front}} = [31.0,\ 0.0,\ 1.5]^T\text{ m}$（相对质心杠杆臂 $\mathbf{r}_f = [+6.0,\ 0,\ 0]^T\text{ m}$）与车尾中心点 $\mathbf{p}_{\text{rear}} = [19.0,\ 0.0,\ 1.5]^T\text{ m}$（杠杆臂 $\mathbf{r}_r = [-6.0,\ 0,\ 0]^T\text{ m}$）的速度与场景流：

- **车头点瞬时速度与 $0.1\text{ s}$ 场景流**：

    $$\mathbf{v}(\mathbf{p}_{\text{front}}) = \begin{bmatrix} 4.0 \\ 0 \\ 0 \end{bmatrix} + \begin{bmatrix} 0 \\ 0 \\ 0.50 \end{bmatrix} \times \begin{bmatrix} +6.0 \\ 0 \\ 0 \end{bmatrix} = \begin{bmatrix} 4.0 \\ +3.0 \\ 0 \end{bmatrix}\text{ m/s} \implies \mathbf{f}_{\text{front}} \approx [0.40,\ +0.30,\ 0.00]^T\text{ m}$$

- **车尾点瞬时速度与 $0.1\text{ s}$ 场景流**：

    $$\mathbf{v}(\mathbf{p}_{\text{rear}}) = \begin{bmatrix} 4.0 \\ 0 \\ 0 \end{bmatrix} + \begin{bmatrix} 0 \\ 0 \\ 0.50 \end{bmatrix} \times \begin{bmatrix} -6.0 \\ 0 \\ 0 \end{bmatrix} = \begin{bmatrix} 4.0 \\ -3.0 \\ 0 \end{bmatrix}\text{ m/s} \implies \mathbf{f}_{\text{rear}} \approx [0.40,\ -0.30,\ 0.00]^T\text{ m}$$

车头正以 $+3.0\text{ m/s}$ 向左侧车道摆入，而车尾同时以 $-3.0\text{ m/s}$ 向右侧外甩（即大型车转弯致命的“车尾扫堂腿外摆效应”），**首尾横向速度整整相差 $6.0\text{ m/s}$**！如果把整车所有点粗暴赋予单一质心平移速度 $[4.0, 0, 0]\text{ m/s}$，自车紧贴大客车尾部右侧通行时就会被外甩车尾迎面刮撞。

---

## 四、失效边界与工程权衡

1. **激光扫描环与光滑墙面的孔径退化（Aperture Problem）**：旋转式激光雷达在平坦长墙或路面上打出一条条稀疏同心圆弧扫描线（Ring）。当自车前移时，环线在地面/墙面上跟着前移；自监督 Chamfer 距离只求“推过去离第二帧某个点最近”，极易把静止地面点误吸附到跟着车走的新扫描环上，算出静止地面“跟着自车一起往前滑”的假场景流！工程上必须先做地面分割滤除（Ground Removal）或施加实例级刚体聚类一致性约束（如 ICP / RANSAC 分簇拟合）。
2. **静态背景主导下的全局平均 EPE 指标假象**：真实道路一帧点云里 $85\%\text{–}95\%$ 的点都属于静止地面、建筑与植被。一个永远输出恒零向量 $\hat{\mathbf{d}}_i \equiv \mathbf{0}$ 的废物模型，在全点集上计算的总体平均端点误差（Overall EPE）也能低至几厘米，却对真正移动的行人和车辆 $100\%$ 漏测。因此评测场景流必须拆开报告 **Dynamic Foreground EPE（动态前景端点误差）** 与 **Three-way EPE**（前景动态、前景静态、背景静态三类等权平均）。
3. **搜索半径 $r$ 对高速对向来车的截断失效**：两车对向各以 $20\text{ m/s}$（$72\text{ km/h}$）会车时，相对速度达 $40\text{ m/s}$；在 $10\text{ Hz}$ 激光雷达帧间隔 $\Delta t = 0.10\text{ s}$ 内，即使扣除了自车运动，对方车辆在世界系也位移了 $2.0\text{ m}$（高速路 $120\text{ km/h}$ 时更达 $3.3\text{ m}$）。若流嵌入层邻域球搜索半径固定设为 $r = 1.5\text{ m}$，第二帧的真对应点早已飞出搜索球外，邻域内只剩背景杂波，必须采用多尺度由粗到细金字塔（Coarse-to-Fine Warping）逐级追回大位移。

---

## 参考来源

- **[1]** Xingyu Liu, Charles R. Qi, Leonidas J. Guibas, *FlowNet3D: Learning Scene Flow in 3D Point Clouds*, CVPR 2019（馆藏 `[257]`，§3 点云场景流问题定义、§4.1–4.3 Set Conv、式 2 软对应 Flow Embedding Layer 与 Set Upconv 架构）。
- **[2]** Himangi Mittal, Brian Okorn, David Held, *Just Go with the Flow: Self-Supervised Scene Flow Estimation*, CVPR 2020（馆藏 `[366]`，基于最近邻 Chamfer 距离与前向—反向循环一致性的无真值自监督点云场景流学习）。

关联阅读：[主书第 4 章](../book/index.md#chapter-04) · [017 运动畸变与去畸变](017-motion-distortion.md) · [018 车体与地图坐标](018-coordinate-frames.md) · [023 多目标跟踪](023-tracking.md) · [028 Occupancy 占用表征](028-occupancy.md) · [返回专题总目录](../catalog.md)
