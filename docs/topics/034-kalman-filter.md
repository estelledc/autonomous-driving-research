# 034 卡尔曼滤波与 EKF 定位融合：协方差交叉耦合、雅可比线性化与过信坍缩

上一秒系统估计自车在纵向刻度 $0.0\text{ m}$ 处、车速 $2.0\text{ m/s}$。按匀速模型推进 $1.0\text{ s}$ 后，预测此刻应该在 $2.0\text{ m}$；但刚收到的一帧卫星/地图定位观测却报告车在 $3.0\text{ m}$。这 $1.0\text{ m}$ 的冲突，究竟是上一秒位置就偏后了，还是刚才车速估低了，亦或是新来的这帧观测本身有噪声？

**卡尔曼滤波（Kalman Filter, KF）及其非线性扩展（EKF / ESKF）**不靠拍脑袋硬选信谁，而是把每个状态的不确定性以及状态误差之间的相关性显式编码在**协方差矩阵 $P$** 中：先用高频运动模型（IMU / 轮速）向前推演状态并传播膨胀协方差，每当低频异构观测（GNSS / 激光配准 / 轮速）到达时，按双方方差之比算出最优增益矩阵 $K$，不仅修正被直接测量的位置，还会顺着协方差非对角交叉项**一并修正从未被该传感器直接测量的速度、航向与零偏**。

---

## 一、线性卡尔曼滤波五步闭环方程与量纲核对

设离散时刻 $k$ 待估计的状态向量为 $\mathbf{x}_k \in \mathbb{R}^n$，状态估计误差协方差矩阵为 $P_k \in \mathbb{R}^{n \times n}$（对称半正定）。在线性状态转移与线性观测模型：

$$\mathbf{x}_k = F_k \mathbf{x}_{k-1} + B_k \mathbf{u}_k + \mathbf{w}_k \quad (\mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, Q_k)), \qquad \mathbf{z}_k = H_k \mathbf{x}_k + \mathbf{v}_k \quad (\mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, R_k))$$

且过程噪声 $\mathbf{w}_k$、测量噪声 $\mathbf{v}_k$ 与初始误差彼此独立、零均值高斯的假设下，递推分为**预测（Predict）**与**更新（Update）**两阶段五条核心方程（上标 $-$ 表先验预测，$+$ 表后验更新）[1, 2]：

```mermaid
flowchart LR
  PREV["上一时刻后验<br/>x̂_{k-1}^+, P_{k-1}^+"] --> PRED["预测步 (高频 IMU/运动学)<br/>x̂_k^- = F x̂_{k-1}^+ + B u_k<br/>P_k^- = F P_{k-1}^+ F^T + Q_k"]
  PRED --> INNOV["投影到观测空间求新息<br/>y_k = z_k - H x̂_k^-<br/>S_k = H P_k^- H^T + R_k"]
  OBS["外部传感器测量 z_k<br/>及测量噪声协方差 R_k"] --> INNOV
  INNOV --> GATE{"马氏距离门限 χ² 检验<br/>y_k^T S_k^{-1} y_k ≤ τ ?"}
  GATE -->|"通过"| UPD["更新步 (Joseph 数值稳定形式)<br/>K_k = P_k^- H^T S_k^{-1}<br/>x̂_k^+ = x̂_k^- + K_k y_k<br/>P_k^+ = (I-KH)P^-(I-KH)^T + KRK^T"]
  GATE -->|"超限拒绝 (异常粗差)"| REJ["丢弃异常测量 z_k<br/>维持先验 x̂_k^-, P_k^-"]
```

1. **状态与协方差预测**：

    $$\hat{\mathbf{x}}_k^- = F_k \hat{\mathbf{x}}_{k-1}^+ + B_k \mathbf{u}_k, \qquad P_k^- = F_k P_{k-1}^+ F_k^T + Q_k$$

2. **新息（Innovation / 残差）及其协方差**：

    $$\mathbf{y}_k = \mathbf{z}_k - H_k \hat{\mathbf{x}}_k^-, \qquad S_k = H_k P_k^- H_k^T + R_k$$

3. **卡尔曼增益与后验更新**（协方差采用工程源码标准的 **Joseph 对称正定保障形式** [2]，防止浮点舍入减法破坏 $P_k^+$ 的对称正定性导致滤波崩溃）：

    $$K_k = P_k^- H_k^T S_k^{-1}, \qquad \hat{\mathbf{x}}_k^+ = \hat{\mathbf{x}}_k^- + K_k \mathbf{y}_k, \qquad P_k^+ = (I - K_k H_k) P_k^- (I - K_k H_k)^T + K_k R_k K_k^T$$

> **工程必查量纲陷阱**：$P, Q, R$ 存的都是**方差（标准差 $\sigma$ 的平方）**！若激光配准横向定位标准差 $\sigma = 0.10\text{ m}$，$R$ 中对应对角元必须填 $\sigma^2 = \mathbf{0.01\text{ m}^2}$；若传感器手册写“精度 $2.0\text{ m}$”而代码随手填成 $R = 2.0$（隐含 $\sigma = \sqrt{2} \approx 1.41\text{ m}$），或对 $0.10\text{ m}$ 误填 $R = 0.10$（方差被夸大 $10$ 倍），融合权重会全部算歪。

---

## 二、不跳步算例：只测位置，为什么滤波器能自动修正速度？

回到开篇问题，完整手算一次二维状态 $\mathbf{x} = [p,\ v]^T$（纵向位置 $\text{m}$、速度 $\text{m/s}$）的一步预测与单位置观测更新，看清**协方差非对角元 $P_{pv}$** 是如何凭运动学因果关系把位置残差传导给速度的。

设采样步长 $\Delta t = 1.0\text{ s}$，匀速状态转移矩阵 $F = \begin{bmatrix} 1 & \Delta t \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix}$。在 $k=0$ 时刻，初始估计 $\hat{\mathbf{x}}_0^+ = [0.0,\ 2.0]^T$，初始位置与速度误差互不相关：$P_0^+ = \begin{bmatrix} 1.0 & 0.0 \\ 0.0 & 1.0 \end{bmatrix}$（单位分别为 $\text{m}^2$ 与 $\text{m}^2/\text{s}^2$）；为纯粹隔离耦合机制，暂设本步过程噪声 $Q = \mathbf{0}$。

### 第 1 步：预测步自动生长出正的非对角交叉协方差 $P_{pv}^- = 1.0$

$$\hat{\mathbf{x}}_1^- = \begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} 0.0 \\ 2.0 \end{bmatrix} = \begin{bmatrix} 2.0\text{ m} \\ 2.0\text{ m/s} \end{bmatrix}$$

$$P_1^- = F P_0^+ F^T = \begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} 1 & 0 \\ 1 & 1 \end{bmatrix} = \begin{bmatrix} \mathbf{2.0} & \mathbf{1.0} \\ \mathbf{1.0} & \mathbf{1.0} \end{bmatrix}$$

盯住矩阵里的两个变化：
- 左上角位置先验方差从 $1.0$ 涨到了 **$2.0\text{ m}^2$**：因为 $1\text{ s}$ 后的位置不确定性既继承了起点的 $1.0\text{ m}^2$，又叠加上了 $1.0\text{ m}^2/\text{s}^2$ 速度不确定性在 $1\text{ s}$ 内的积分扩散；
- 非对角元从 $0$ 变成了 **$P_{pv}^- = +1.0\text{ m}^2/\text{s}$**：物理意义直白极了——**“如果刚才初速度估低了，那么此刻预测出的位置也必然跟着偏后（两者误差强正相关）”**！

### 第 2 步：仅输入纯位置测量 $z_1 = 3.0\text{ m}$，同时拉高位置与速度

新到达的传感器**只测位置、不测速度**，故观测矩阵 $H = [1,\ 0]$，设测量噪声方差 $R = 1.0\text{ m}^2$：

1. **新息与新息协方差标量 $S_1$**：

    $$y_1 = z_1 - H\hat{\mathbf{x}}_1^- = 3.0 - 2.0 = +1.0\text{ m}, \qquad S_1 = H P_1^- H^T + R = 2.0 + 1.0 = 3.0\text{ m}^2$$

2. **二维卡尔曼增益列向量 $K_1$**：

    $$K_1 = P_1^- H^T S_1^{-1} = \begin{bmatrix} 2.0 & 1.0 \\ 1.0 & 1.0 \end{bmatrix} \begin{bmatrix} 1 \\ 0 \end{bmatrix} \cdot \frac{1}{3.0} = \begin{bmatrix} 2/3 \\ \mathbf{1/3} \end{bmatrix}$$

    注意 $K_1$ 的第二个分量 $\frac{1}{3}\text{ s}^{-1}$ 正是由非对角项 $P_{vp}^- = 1.0$ 除以 $S_1 = 3.0$ 直接贡献的！（倘若 $P_{vp}^- = 0$，速度增益必为 $0$。）
3. **更新后验状态与后验协方差**：

    $$\hat{\mathbf{x}}_1^+ = \begin{bmatrix} 2.0 \\ 2.0 \end{bmatrix} + \begin{bmatrix} 2/3 \\ 1/3 \end{bmatrix} \times 1.0 = \begin{bmatrix} 8/3\text{ m} \\ 7/3\text{ m/s} \end{bmatrix} \approx \begin{bmatrix} \mathbf{2.667\text{ m}} \\ \mathbf{2.333\text{ m/s}} \end{bmatrix}$$

    $$P_1^+ = (I - K_1 H) P_1^- = \left(\begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} - \begin{bmatrix} 2/3 & 0 \\ 1/3 & 0 \end{bmatrix}\right) \begin{bmatrix} 2 & 1 \\ 1 & 1 \end{bmatrix} = \begin{bmatrix} 1/3 & 0 \\ -1/3 & 1 \end{bmatrix} \begin{bmatrix} 2 & 1 \\ 1 & 1 \end{bmatrix} = \begin{bmatrix} \mathbf{2/3} & \mathbf{1/3} \\ \mathbf{1/3} & \mathbf{2/3} \end{bmatrix}$$

位置方差从 $2.0\text{ m}^2$ 收缩至 $0.667\text{ m}^2$，**连从未被直接测量的速度方差也从 $1.0$ 同步收缩到了 $0.667\text{ m}^2/\text{s}^2$**！在完整车载 GNSS/INS 滤波器中，正是靠完全相同的矩阵耦合机制，利用水平位置与速度观测通过重力投影交叉项 $P_{\mathbf{v}\boldsymbol{\theta}}, P_{\mathbf{v}\mathbf{b}_g}$ 反过来在线收敛并锁住未直接测量的姿态角与 IMU 零偏。

---

## 三、实车非线性定位：EKF 雅可比线性化、误差状态 ESKF 与 $\chi^2$ 抗差门限

真实车辆在二维/三维空间转向时，运动方程 $\mathbf{x}_k = f(\mathbf{x}_{k-1}, \mathbf{u}_k)$ 含有三角函数 $(\cos\theta, \sin\theta)$ 及三维旋转矩阵 $R \in SO(3)$，不再是线性矩阵乘法：

### 1. 扩展卡尔曼滤波（EKF）一阶泰勒雅可比展开

以平面位姿状态 $\mathbf{x} = [x,\ y,\ \theta]^T$、轮速/陀螺输入 $\mathbf{u} = [v,\ \omega]^T$ 为例，离散非线性转移为 $f(\mathbf{x}, \mathbf{u}) = [x + v\Delta t\cos\theta,\ y + v\Delta t\sin\theta,\ \theta + \omega\Delta t]^T$。**EKF** 在当前最优估计点 $\hat{\mathbf{x}}_{k-1}^+$ 处求一阶偏导**雅可比矩阵（Jacobian）** $F_k = \left.\frac{\partial f}{\partial \mathbf{x}}\right|_{\hat{\mathbf{x}}_{k-1}^+}$ 替代线性矩阵传播协方差：

$$F_k = \begin{bmatrix} 1 & 0 & -v \Delta t \sin\hat{\theta}_{k-1}^+ \\ 0 & 1 & \phantom{-}v \Delta t \cos\hat{\theta}_{k-1}^+ \\ 0 & 0 & 1 \end{bmatrix}$$

第三列精确刻画了“航向角偏差 $\delta\theta$ 乘以前进距离 $v\Delta t$ 转化为横向位置误差”的物理杠杆关系。

### 2. 误差状态卡尔曼滤波（Error-State KF, ESKF）

在三维六自由度视觉/激光惯性定位（如 R-LINS / Autoware EKF Localizer）中，三维旋转 $R \in SO(3)$ 不是欧氏向量空间（直接把 $3\times 3$ 矩阵 9 个数塞进状态向量会导致协方差奇异，用欧拉角又会在俯仰 $\pm 90^\circ$ 万向节死锁）。工程界标准做法是采用 **ESKF**：
- **名义状态（Nominal State）** $[\hat{\mathbf{p}}, \hat{\mathbf{v}}, \hat{R}, \hat{\mathbf{b}}_a, \hat{\mathbf{b}}_g]$（16 维四元数或流形表示）直接按高频非线性惯导方程无损积分；
- **误差状态（Error State）** $\delta\mathbf{x} = [\delta\mathbf{p}^T,\ \delta\mathbf{v}^T,\ \delta\boldsymbol{\theta}^T,\ \delta\mathbf{b}_a^T,\ \delta\mathbf{b}_g^T]^T \in \mathbb{R}^{15}$（其中三维微小失准角 $\delta\boldsymbol{\theta} \in \mathbb{R}^3$ 位于李代数切空间）始终在 $\mathbf{0}$ 附近做小量线性卡尔曼滤波；每次外部观测更新算出后验修正量 $\delta\hat{\mathbf{x}}^+$ 后，通过流形广义加法 $\hat{R} \leftarrow \hat{R}\operatorname{Exp}(\delta\hat{\boldsymbol{\theta}}^+)$ 注入名义状态，随即把误差状态重置为零。

### 3. 新息卡方门限（$\chi^2$ Mahalanobis Gating）拦截城市峡谷跳变

当自车驶过玻璃幕墙下收到一帧跳偏 $6.0\text{ m}$ 的多径 GNSS 坐标 $\mathbf{z}_k$ 时，若直接执行线性更新 $\hat{\mathbf{x}}^+ = \hat{\mathbf{x}}^- + K\mathbf{y}$，定位轨迹瞬间就会发生跳变。在一致高斯模型下，$m$ 维观测新息的马氏距离平方服从自由度为 $m$ 的卡方分布：

$$d_M^2 = \mathbf{y}_k^T S_k^{-1} \mathbf{y}_k \sim \chi^2_m$$

对水平二维位置观测（$m = 2$），查卡方表知 $99\%$ 置信分位数为 $\chi^2_{2, 0.99} = 9.21$（$99.9\%$ 为 $13.82$）。若当前 $S_k = \operatorname{diag}(0.25,\ 0.25)\text{ m}^2$，突发 $6.0\text{ m}$ 横跳会产生 $d_M^2 = 6.0^2 / 0.25 = \mathbf{144.0 \gg 9.21}$，门限检验当场识别出异常粗差并拒绝该帧更新（或改用 Huber 软降权）。

---

## 四、失效边界与工程权衡

1. **同源相关测量重复融合导致的协方差虚假坍缩（Overconfidence）**：`robot_localization` 官方文档专门警告过这一高频工程事故 [3]——假设底盘从同一对轮速编码器同时解算出了“轮速积分位置 $\mathbf{p}_{\text{odom}}$”与“瞬时线速度 $v_{\text{odom}}$”，开发者把这两路同源数据同时作为独立观测喂给 EKF。就像把同一帧方差 $R = 4\text{ m}^2$ 的测量对先验 $P^- = 4\text{ m}^2$ 连喂三次：第一次合法降为 $P_1 = 2.0\text{ m}^2$，第二次谎称独立再喂竟降到 $4/3\text{ m}^2$，第三次降到 $1.0\text{ m}^2$！**现实世界没有新增半点物理证据，协方差矩阵 $P$ 却在错误独立性假设下急速缩水趋零**，导致增益 $K \to 0$，此后真正准确的激光/GNSS 校正进来时反而被彻底拒之门外。
2. **一阶线性化在大初值误差下的不可逆发散**：EKF 雅可比矩阵 $F_k, H_k$ 是在**当前估计值 $\hat{\mathbf{x}}$** 而非未知真值 $\mathbf{x}^*$ 处展开的。若上电初始化航向角错了 $45^\circ$，雅可比方向严重偏转，不仅状态改错方向，还会在错误梯度方向上把协方差 $P^+$ 压缩，陷入再也拉不回来的滤波自锁发散（此时需改用无迹卡尔曼滤波 UKF、粒子滤波 MCL，或走下一篇可反复重线性化的因子图优化）。
3. **单步马尔可夫边缘化对延迟消息与慢变斜坡偏差的无力感**：标准 EKF 只保留最新一帧状态，历史状态已被永久浓缩进单一矩阵 $P_{k-1}^+$。如果视觉/激光配准耗时 $120\text{ ms}$ 才算出结果（乱序延迟观测 Out-of-Sequence Measurement），必须维护状态与 IMU 环形历史缓冲回滚重播；而对于从 $0.2\text{ m}$ 缓慢爬升到 $3.0\text{ m}$ 的城市峡谷多径斜坡误差（每帧残差都钻在 $\chi^2$ 门限以内），单步滤波器会被温水煮青蛙式地一路拖偏，必须靠保留多时刻窗口的因子图联合检验与平滑（见 [035 因子图](035-factor-graph.md)）。

---

## 参考来源

- **[1]** Roger R. Labbe, *Kalman and Bayesian Filters in Python* & `FilterPy` v1.4.4 Documentation (`KalmanFilter` 状态、转移/观测矩阵与新息接口定义)。
- **[2]** `FilterPy` Source Implementation (`filterpy.kalman.kalman_filter`)：预测/更新矩阵运算与数值稳定的 Joseph 形式协方差更新 $P^+ = (I-KH)P^-(I-KH)^T + KRK^T$。
- **[3]** ROS `robot_localization` Official Documentation, *Configuring `robot_localization`*（同源轮编码器推导出的位置与速度相关性及禁止重复独立融合规范）。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [019 不确定性与协方差](019-covariance.md) · [032 惯性测量 IMU](032-inertial-measurement.md) · [033 轮速里程计](033-wheel-odometry.md) · [035 因子图优化](035-factor-graph.md) · [返回专题总目录](../catalog.md)
