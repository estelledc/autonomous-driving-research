# 035 因子图与滑动窗口优化：最大后验最小二乘、舒尔补边缘化与鲁棒核

车辆在立交桥底层辅路穿行了 $20\text{ s}$，期间轮速与 IMU 预积分每隔 $1\text{ s}$ 留下一个相对位移增量，累计推算此刻车在 $40.0\text{ m}$ 处；刚驶出桥底，一帧高精度激光地图重定位（或回环检测）确认车此刻实际在 $46.0\text{ m}$。如果用上一篇的单步卡尔曼滤波，它只能把当前这一刻的位置一把拉到 $46.0\text{ m}$，导致轨迹在桥口出现一个 $6.0\text{ m}$ 的瞬时断崖；但如果这 $6.0\text{ m}$ 其实是过去 $20\text{ s}$ 每一步轮速与陀螺零偏慢慢攒出来的，难道不应该**顺着整条历史链条回头把过去各时刻的位姿与 IMU 零偏一起平滑摊平，并在新的轨迹点上重新计算非线性雅可比吗？**

**因子图（Factor Graph）优化**正是把“单步往前推”升级为“多时刻多约束联合求解”的现代状态估计标准语言（支撑了 GTSAM [1]、VINS-Mono [2] 与 LIO-SAM [3] 等几乎所有紧耦合 SLAM 与组合定位框架）。

---

## 一、二部图建模与最大后验（MAP）非线性最小二乘导出

因子图是一张由两类节点组成的**二部图（Bipartite Graph）** [1]：

- **变量节点（Variable Nodes，画作圆圈）**：待估计的多时刻连续状态集合 $\mathcal{X} = \{\mathbf{x}_0, \mathbf{x}_1, \dots, \mathbf{x}_K\}$。例如在紧耦合激光惯性系统 **LIO-SAM** [3, §III-A 式 1] 中，每个关键帧时刻的状态节点为 $\mathbf{x}_k = [R_k,\ \mathbf{p}_k,\ \mathbf{v}_k,\ \mathbf{b}_k]$（三维姿态、位置、速度与六轴 IMU 零偏）；
- **因子节点（Factor Nodes，画作实心方块）**：每一条物理观测或先验对它所连接的变量子集 $\mathcal{X}_i \subseteq \mathcal{X}$ 施加的概率似然约束 $\phi_i(\mathcal{X}_i)$。连线仅代表“该观测数学上依赖哪几个状态变量”，不代表因果流向。

以 LIO-SAM 的多传感器融合架构 [3, Fig. 1] 为例，四类异构传感器自然挂载到同一张因子图上：

```mermaid
flowchart LR
  P0["先验/边缘化因子"] --- X0(("x_0"))
  X0 --- IMU1["IMU 预积分因子"]
  IMU1 --- X1(("x_1"))
  X0 --- LIO1["激光里程计因子"]
  LIO1 --- X1
  X1 --- IMU2["IMU 预积分因子"]
  IMU2 --- X2(("x_2"))
  X1 --- LIO2["激光里程计因子"]
  LIO2 --- X2
  X2 --- GPS2["GNSS 绝对位置因子"]
  X0 -. "回环闭合因子 (跨长时域连接)" .- LOOP["回环配准因子"]
  LOOP -.- X2
```

### 从贝叶斯最大后验（MAP）到稀疏高斯—牛顿正规方程

在各观测噪声条件独立且服从零均值高斯分布 $\mathbf{r}_i(\mathcal{X}_i) \sim \mathcal{N}(\mathbf{0}, \Sigma_i)$ 的假设下，每个因子的概率势函数为 $\phi_i(\mathcal{X}_i) \propto \exp\left(-\frac{1}{2} \mathbf{r}_i(\mathcal{X}_i)^T \Sigma_i^{-1} \mathbf{r}_i(\mathcal{X}_i)\right)$。最大化全体变量的联合后验概率 $p(\mathcal{X} \mid \mathcal{Z}) \propto \prod_i \phi_i(\mathcal{X}_i)$，取负对数后严格等价于**非线性加权最小二乘（Nonlinear Least Squares）问题** [1, 3]：

$$\mathcal{X}^* = \arg\min_{\mathcal{X}} \frac{1}{2} \sum_{i} \left\| \mathbf{r}_i(\mathcal{X}_i) \right\|_{\Sigma_i}^2 = \arg\min_{\mathcal{X}} \frac{1}{2} \sum_{i} \mathbf{r}_i(\mathcal{X}_i)^T \Sigma_i^{-1} \mathbf{r}_i(\mathcal{X}_i)$$

其中 $\mathbf{r}_i(\mathcal{X}_i) = h_i(\mathcal{X}_i) - \mathbf{z}_i$ 为第 $i$ 个因子的残差向量，协方差逆矩阵 $\Omega_i = \Sigma_i^{-1}$ 称为**信息矩阵**（自动完成跨量纲归一化：标准差 $0.05\text{ m}$ 的精密激光约束获得 $400\text{ m}^{-2}$ 高权重，标准差 $2.0\text{ m}$ 的粗糙伪距仅获得 $0.25\text{ m}^{-2}$ 低权重）。

求解非线性目标时，高斯—牛顿（Gauss-Newton）或 Levenberg-Marquardt 算法在当前迭代轨迹点 $\hat{\mathcal{X}}$ 处将每个残差做一阶泰勒展开 $\mathbf{r}_i(\hat{\mathcal{X}}_i \oplus \delta\mathcal{X}_i) \approx \mathbf{r}_i(\hat{\mathcal{X}}_i) + J_i \delta\mathcal{X}_i$，导出稀疏线性**正规方程（Normal Equation）**：

$$\underbrace{\left( \sum_i J_i^T \Sigma_i^{-1} J_i \right)}_{\Lambda\ (\text{全局信息/近似海森矩阵})} \delta\mathcal{X} = -\underbrace{\sum_i J_i^T \Sigma_i^{-1} \mathbf{r}_i(\hat{\mathcal{X}}_i)}_{\mathbf{g}\ (\text{梯度向量})}$$

由于每个因子只连接 $1\text{–}2$ 个局部状态变量，雅可比 $J$ 与海森信息矩阵 $\Lambda$ 绝大多数元素恒为零（高度块稀疏），用稀疏乔列斯基分解或 **iSAM2 增量贝叶斯树** [3, §III-A] 即可在几毫秒内解出整段轨迹的同步修正量 $\delta\mathcal{X}$。

---

## 二、不跳步算例：三时刻联合修正、无锚点零空间与鲁棒核抑制粗差

### 算例 1：终点观测如何顺着图结构反向修正历史中间位置？

设一维轨迹有三个时刻位置 $x_0, x_1, x_2$。起点由高精度锚点固定在 $x_0 = 0.0\text{ m}$；两段里程计增量分别测得 $d_{01} = 2.0\text{ m}$、$d_{12} = 2.0\text{ m}$；终点到达时收到一帧定位观测 $z_2 = 6.0\text{ m}$。先设三项观测相互独立且标准差均为 $\sigma = 1.0\text{ m}$（信息权重 $\sigma^{-2} = 1.0\text{ m}^{-2}$）。待求变量为 $\mathbf{x} = [x_1,\ x_2]^T$，总目标函数（省去 $\frac{1}{2}$ 常数因子）为：

$$J(x_1, x_2) = \underbrace{(x_1 - 0 - 2.0)^2}_{\text{里程计因子 } r_{01}^2} + \underbrace{(x_2 - x_1 - 2.0)^2}_{\text{里程计因子 } r_{12}^2} + \underbrace{(x_2 - 6.0)^2}_{\text{终点绝对因子 } r_{z2}^2}$$

写出堆叠雅可比矩阵 $J_{\text{mat}}$，直接构造海森信息矩阵 $\Lambda = J_{\text{mat}}^T J_{\text{mat}}$ 与右端项求解：

$$J_{\text{mat}} = \begin{bmatrix} 1 & 0 \\ -1 & 1 \\ 0 & 1 \end{bmatrix} \implies \Lambda = J_{\text{mat}}^T J_{\text{mat}} = \begin{bmatrix} 2 & -1 \\ -1 & 2 \end{bmatrix}$$

对 $x_1, x_2$ 分别令偏导为零：

$$\begin{cases}
\dfrac{\partial J}{\partial x_1} = 2(x_1 - 2) - 2(x_2 - x_1 - 2) = 4x_1 - 2x_2 = 0 \\[8pt]
\dfrac{\partial J}{\partial x_2} = 2(x_2 - x_1 - 2) + 2(x_2 - 6) = -2x_1 + 4x_2 - 16 = 0
\end{cases} \implies \begin{bmatrix} 2 & -1 \\ -1 & 2 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = \begin{bmatrix} 0 \\ 8 \end{bmatrix}$$

求逆 $\Lambda^{-1} = \frac{1}{3}\begin{bmatrix} 2 & 1 \\ 1 & 2 \end{bmatrix}$，一次算出全局唯一最优解与后验协方差：

$$\begin{bmatrix} x_1^* \\ x_2^* \end{bmatrix} = \frac{1}{3}\begin{bmatrix} 2 & 1 \\ 1 & 2 \end{bmatrix} \begin{bmatrix} 0 \\ 8 \end{bmatrix} = \begin{bmatrix} \mathbf{8/3\text{ m}} \\ \mathbf{16/3\text{ m}} \end{bmatrix} \approx \begin{bmatrix} \mathbf{2.667\text{ m}} \\ \mathbf{5.333\text{ m}} \end{bmatrix}$$

对比三种处理方案的残差分配账本：

| 轨迹修正方式 | $x_1$ ($\text{m}$) | $x_2$ ($\text{m}$) | 三项残差 $(r_{01}, r_{12}, r_{z2})$ | 加权平方和总代价 $J$ |
|---|---:|---:|---|---:|
| 只信里程计忽略终点观测 | $2.000$ | $4.000$ | $(0,\ 0,\ -2.0)$ | $4.000$ |
| 单步硬改终点（不回溯历史） | $2.000$ | $6.000$ | $(0,\ +2.0,\ 0)$ | $4.000$ |
| **因子图全局联合最小二乘** | **$2.667$** | **$5.333$** | **$(+2/3,\ +2/3,\ -2/3)$** | **$4/3 \approx 1.333$** |

终点观测 $z_2$ 明明没有与 $x_1$ 连边，却通过中间的相对里程计因子把 $2.0\text{ m}$ 的总矛盾均匀分摊到了两段路程与终点测量上，使整条轨迹保持连续平顺！若此时得知终点 GNSS 受多径影响不确定性更大，将其标准差放大一倍为 $\sigma_{z2} = 2.0\text{ m}$（权重降为 $1/4$），方程立即变为 $\begin{bmatrix} 2 & -1 \\ -1 & 5/4 \end{bmatrix}\begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = \begin{bmatrix} 0 \\ 7/2 \end{bmatrix}$，解自动平滑退向里程计一侧：$x_1^* = 7/3 \approx 2.333\text{ m},\ x_2^* = 14/3 \approx 4.667\text{ m}$。

### 算例 2：拿掉绝对锚点后，海森矩阵奇异与基准自由度（Gauge Freedom）

如果把起点锚点 $x_0 = 0$ 和终点绝对观测 $z_2$ 全拿掉，只保留针对 $[x_0, x_1, x_2]^T$ 的两条相对里程计因子 $(x_1 - x_0 - 2)^2 + (x_2 - x_1 - 2)^2$，此时的三维海森矩阵变为：

$$\Lambda_{\text{rel}} = \begin{bmatrix} -1 & 1 & 0 \\ 0 & -1 & 1 \end{bmatrix}^T \begin{bmatrix} -1 & 1 & 0 \\ 0 & -1 & 1 \end{bmatrix} = \begin{bmatrix} 1 & -1 & 0 \\ -1 & 2 & -1 \\ 0 & -1 & 1 \end{bmatrix}$$

拿全一向量 $\mathbf{v} = [1,\ 1,\ 1]^T$ 右乘：$\Lambda_{\text{rel}}\mathbf{v} = [0,\ 0,\ 0]^T$！**矩阵 $\Lambda_{\text{rel}}$ 不可逆（存在特征值 $\lambda = 0$，零空间维度为 $1$）**，因为 $[0, 2, 4]$、$[100, 102, 104]$ 具有完全相同的相对差。在三维视觉惯性 SLAM（VINS-Mono）无 GPS 时，重力方向锁住了横滚和俯仰，全局海森矩阵精确拥有 **4 个零空间自由度（三维全局平移 $x,y,z$ + 绕重力轴的全局航向角 $\psi$）**[2, §VIII]，工程求解时必须显式固定第一帧位姿锚点或加 Levenberg-Marquardt 阻尼 $\Lambda + \mu I$ 才能稳定求逆。

### 算例 3：异常粗差 $z_2 = 20.0\text{ m}$ 下，二次损失崩溃 vs Huber 鲁棒核函数

回到算例 1，若终点 GNSS 发生严重多径跳变报出极端离群值 $z_2 = \mathbf{20.0\text{ m}}$（偏离真值 $4.0\text{ m}$ 高达 $16.0\text{ m}$！）：
- **普通二次（$L_2$）损失**：误差一平方变成 $16^2 = 256$ 的恐怖拉力，直接解出 $x_1^* = 20/3 \approx \mathbf{6.67\text{ m}}$，$x_2^* = 40/3 \approx \mathbf{13.33\text{ m}}$——**一颗坏观测把整条原本准确的里程计轨迹硬生生拽偏了 $9.33\text{ m}$！**
- **改用 Huber 鲁棒核函数** $\rho_H(e)$（阈值取 $\delta = 1.5\text{ m}$）[4]：

    $$\rho_H(e) = \begin{cases} \frac{1}{2} e^2, & |e| \le \delta \\ \delta\left(|e| - \frac{1}{2}\delta\right), & |e| > \delta \end{cases}$$

    当 $|x_2 - 20.0| > 1.5$ 时，该离群因子的导数被恒定限幅在 $-\delta = -1.5$（不再随残差增大而线性暴涨！）。重新令总梯度为零：

    $$\begin{cases} (x_1 - 2) - (x_2 - x_1 - 2) = 2x_1 - x_2 = 0 \\ (x_2 - x_1 - 2) - 1.5 = 0 \end{cases} \implies x_2 - x_1 = 3.5 \implies \mathbf{x_1^* = 3.50\text{ m},\ x_2^* = 7.00\text{ m}}$$

    即便面对 $+16\text{ m}$ 粗差，Huber 核也将受扰幅度限制在有限上界；若换用导数在大残差区趋向于 $0$ 的非凸 **Cauchy / Geman-McClure 核** 或动态协方差缩放（DCS），$x_1^*, x_2^*$ 更能直接回落到接近 $[2.0,\ 4.0]\text{ m}$ 的无损轨迹。

---

## 三、滑动窗口与舒尔补（Schur Complement）边缘化

车在路上连续开几个小时，变量节点会累积到几十万个，不可能无上限留在图里全量求逆。工程实时系统（如 GTSAM `FixedLagSmoother` [5] 与 VINS-Mono [2, §VI]）维护一个仅包含最近 $N_{\text{win}}$ 帧（如最近 $2\text{ s}$ 内的 $10$ 个关键帧）的**滑动窗口**。

当新帧移入、最老变量 $\delta\mathbf{x}_m$ 即将移出窗口时，绝不能直接把 $\mathbf{x}_m$ 及其关联因子粗暴删掉（否则会丢失历史先验与基准约束，导致窗口悬空漂移）。正确做法是对当前正规方程按“待边缘化旧变量 $m$”与“窗口内保留变量 $r$”分块，执行一次高斯消元（**舒尔补 Schur Complement**）：

$$\begin{bmatrix} \Lambda_{mm} & \Lambda_{mr} \\ \Lambda_{rm} & \Lambda_{rr} \end{bmatrix} \begin{bmatrix} \delta\mathbf{x}_m \\ \delta\mathbf{x}_r \end{bmatrix} = \begin{bmatrix} \mathbf{g}_m \\ \mathbf{g}_r \end{bmatrix} \implies \underbrace{\Big(\Lambda_{rr} - \Lambda_{rm} \Lambda_{mm}^{-1} \Lambda_{mr}\Big)}_{\Lambda_{\text{prior}}}\delta\mathbf{x}_r = \underbrace{\mathbf{g}_r - \Lambda_{rm} \Lambda_{mm}^{-1} \mathbf{g}_m}_{\mathbf{g}_{\text{prior}}}$$

消元得到的 $(\Lambda_{\text{prior}}, \mathbf{g}_{\text{prior}})$ 把旧状态携带的全部观测信息等效浓缩成作用在保留变量 $\mathbf{x}_r$ 上的一个**边缘化先验因子（Marginalization Prior Factor）**，既把每次求解复杂度严格封死在 $\mathcal{O}(1)$ 常数时间，又不丢弃历史约束。

---

## 四、失效边界与工程权衡

1. **边缘化破坏稀疏性与线性化点冻结（Fill-in & FEJ 问题）**：舒尔补项 $-\Lambda_{rm}\Lambda_{mm}^{-1}\Lambda_{mr}$ 会让原本在图上互不直接相连的多个保留关键帧（比如都看过同一个被边缘化路标点的 $8$ 帧相机）之间全部长出非零稠密交叉项（称为 **Fill-in 填充效应**）；更微妙的是，被边缘化变量线性化点固定在旧估计值，而保留变量在后续迭代中移动到了新线性化点，两套雅可比评估点不一致会把原本不可观的全局航向角零空间错误变成“虚假可观”，导致协方差低估（工程上需采用 First-Estimates Jacobians FEJ 对齐线性化点）。
2. **错误回环闭合（False Loop Closure）的灾难性拉扯**：在长相高度相似的城市十字路口或地下车库不同楼层，若词袋或点云描述符把 B 路口错认成 A 路口并塞入一条高权重回环因子，即使加了 Huber 核，多帧连续误回环组成的强团簇仍会把整张百米轨迹图拧成麻花（通常需先过两步 RANSAC 几何验证与位姿图一致性开关校验 Switchable Constraints / PCM）。
3. **非凸目标对初值的依赖**：因子图非线性优化求解的是当前初值附近的**局部极小值**，不是全局搜索器。如果 IMU 预积分因时间同步错位 $50\text{ ms}$ 给出完全错误的初值猜测，再精妙的因子图也会收敛到错误的盆地里。

---

## 参考来源

- **[1]** Frank Dellaert, Michael Kaess, *Factor Graphs for Robot Perception*, Foundations and Trends in Robotics 2017 & GTSAM Official Tutorial (`gtsam.org/tutorials/intro.html`)：二部图定义、`FactorGraph` / `Values` 解耦与 MAP 非线性最小二乘。
- **[2]** Tong Qin, Peiliang Li, Shaojie Shen, *VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator*, IEEE T-RO 2018（馆藏 `[121]`，§VI 紧耦合滑动窗口非线性优化与舒尔补双步边缘化、§VIII 四自由度位姿图）。
- **[3]** Tixiao Shan et al., *LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping*, IROS 2020（馆藏 `[124]`，§III 四类因子构建与 iSAM2 增量优化）。
- **[4]** GTSAM Technical Documentation, *Robust Noise Models* & *`FixedLagSmoother`*（Huber / Cauchy 鲁棒核函数与滑动窗口固定延迟平滑实现）。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [032 惯性测量 IMU](032-inertial-measurement.md) · [034 卡尔曼滤波](034-kalman-filter.md) · [036 视觉 SLAM](036-visual-slam.md) · [037 激光雷达定位](037-lidar-localization.md) · [返回专题总目录](../catalog.md)
