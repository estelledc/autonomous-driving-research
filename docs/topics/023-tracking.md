# 023 多目标跟踪：跨帧关联代价矩阵、卡尔曼状态更新与身份跳变

两辆同款白色轿车在相邻车道以 $10\text{ m/s}$ 并排向前行驶。激光雷达在 $t_0 = 0.0\text{ s}$ 和 $t_1 = 0.1\text{ s}$ 两帧都毫无误差地框出了它们的三维位置，但单帧检测器输出的只是一组无序列表——它并不知道“本帧列表里的第 2 个框，到底对应上一帧的哪辆车”。一旦关联模块把左车的新框接到了右车的旧历史上，系统不仅会交换两车的 ID，更会在 $0.1\text{ s}$ 间隔内算出莫须有的剧烈横移、急加速甚至倒车速度，直接诱导下游规划器紧急误刹。

三维多目标跟踪（3D Multi-Object Tracking, 3D MOT）的核心任务，是在统一的世界/里程计参考系下，持续维护每个动态目标的**跨帧唯一身份（Track ID）、滤波平滑运动状态与生命周期**。

---

## 一、输入输出与在线跟踪四步闭环（以 AB3DMOT 为基准）

工程上最广泛部署的在线“检测后跟踪（Tracking-by-Detection）”架构以 **AB3DMOT** [1] 与 Autoware `multi_object_tracker` [2] 为代表。每一帧到达时，模块接收两路输入：

1. **当前帧三维检测集合** $\mathcal{D}_t = \{\mathbf{d}_t^1, \dots, \mathbf{d}_t^N\}$，每个检测框已在车体系给出 $(x, y, z, \theta, l, w, h, s)$；
2. **自车位姿变换** $T_{\mathcal{W}\mathcal{B}}(t) \in SE(3)$（由里程计/定位模块提供），用于扣除自车自身运动，将所有检测框与已有轨迹统一对齐到局部固定世界系 $\mathcal{W}$（否则自车以 $15\text{ m/s}$ 前进时，路边静止邮筒在车体系下会被当成以 $-15\text{ m/s}$ 迎面冲来的移动物体）。

设上一时刻存活着 $M$ 条已关联轨迹 $\mathcal{T}_{t-1} = \{\mathbf{T}_{t-1}^1, \dots, \mathbf{T}_{t-1}^M\}$。在 AB3DMOT [1, §III-B] 中，每条轨迹维护一个 **11 维状态向量**（位置、朝向、尺寸、分数与三维线速度，消融实验表明省去角速度 $v_\theta$ 更简洁稳健 [1, Table IV]）：

$$\mathbf{x} = [x, y, z, \theta, l, w, h, s, v_x, v_y, v_z]^T \in \mathbb{R}^{11}$$

以及对应的状态误差协方差矩阵 $P \in \mathbb{R}^{11 \times 11}$。单帧跟踪按严格四步闭环执行：

```mermaid
flowchart LR
  TRK["上一帧存活轨迹 T_{t-1}<br/>(含状态 x_{t-1} 与协方差 P_{t-1})"] --> PRED["1. 卡尔曼状态预测<br/>恒速外推至当前时刻 t<br/>得预测集 T_est"]
  DET["当前帧 3D 检测框 D_t<br/>+ 自车位姿变换 T_WB(t)"] --> ASSOC["2. 门限过滤与二分图匹配<br/>构造 M×N 代价矩阵 C<br/>匈牙利算法求全局最优配对"]
  PRED --> ASSOC
  ASSOC -->|"匹配对 (T_match, D_match)"| UPD["3. 卡尔曼更新 + 朝向 π 翻转校正<br/>融合预测与观测输出 T_t"]
  ASSOC -->|"未匹配轨迹 / 未匹配新框"| LIFE["4. 生命周期管理<br/>连续命中 Bir_min 帧建新轨<br/>失配超 Age_max 帧销旧轨"]
  LIFE --> UPD
```

### 1. 卡尔曼一步预测（State Prediction）

按帧间采样间隔 $\Delta t$，采用三维恒速（Constant Velocity, CV）运动模型将每条旧轨迹推进到当前曝光时刻 $t$：

$$x_{\text{est}} = x + v_x \Delta t, \quad y_{\text{est}} = y + v_y \Delta t, \quad z_{\text{est}} = z + v_z \Delta t$$

矩阵形式写作 $\hat{\mathbf{x}}_{t|t-1} = F \hat{\mathbf{x}}_{t-1|t-1}$，先验误差协方差同步膨胀为 $P_{t|t-1} = F P_{t-1|t-1} F^T + Q$（$Q$ 为建模目标机动加减速的过程噪声协方差）。注意**关联比较的对象必须是推进到当前时刻的预测位置 $\hat{\mathbf{x}}_{t|t-1}$**，绝不能拿上一帧旧位置 $\hat{\mathbf{x}}_{t-1|t-1}$ 直接和当前检测比距离——一辆 $30\text{ m/s}$（$108\text{ km/h}$）的高速车在 $\Delta t = 0.1\text{ s}$ 内已前移 $3.0\text{ m}$，接近一整辆车的车长。

### 2. 马氏距离门限与匈牙利二分图匹配（Data Association）

对 $M$ 条预测轨迹与 $N$ 个当前检测框，构造关联代价矩阵 $C \in \mathbb{R}^{M \times N}$。常用代价度量有三类：

- **负三维交并比**：$C_{ij} = -\text{IoU}_{3\text{D}}(\mathbf{T}_{\text{est}}^i, \mathbf{d}_t^j)$（适合点云框尺寸稳定的近距车辆 [1]）；
- **中心欧氏距离或速度回推距离**：CenterPoint 直接用当前检测预测的速度 $\hat{\mathbf{v}}_j$ 反向回推上一帧中心 $\hat{\mathbf{p}}_{t-1}^j = \mathbf{p}_t^j - \hat{\mathbf{v}}_j \Delta t$ 做最近邻关联，仅耗时 $1\text{ ms}$ [3, §4]；
- **统计马氏距离（Mahalanobis Distance）**（nuScenes 首届跟踪冠军 StanfordIPRL-TRI 与 Autoware 采用 [2, 4]）：令观测残差 $\mathbf{r}_{ij} = \mathbf{z}_j - H \hat{\mathbf{x}}_{t|t-1}^i$，新息协方差 $S_i = H P_{t|t-1}^i H^T + R_j$，定义为：

    $$d_M^2(i, j) = \mathbf{r}_{ij}^T S_i^{-1} \mathbf{r}_{ij}$$

    马氏距离自动按不确定性缩放标尺：刚被跟稳的车协方差小，$1.5\text{ m}$ 横跳极其可疑；已被货车遮挡 $0.5\text{ s}$ 的轨迹协方差已张开，$1.5\text{ m}$ 偏差仍在合理门限内。

求解器在满足门限（如 $d_M^2 \le \tau_{\text{gate}}$ 或 $\text{IoU}_{3\text{D}} \ge \text{IoU}_{\min}$）的候选边上，用**匈牙利算法（Hungarian / Kuhn-Munkres）**在多项式时间内求解二元分配矩阵 $\Pi \in \{0, 1\}^{M \times N}$（每行和 $\le 1$、每列和 $\le 1$），使总匹配代价 $\sum_{i,j} C_{ij} \Pi_{ij}$ 全局最小；超出门限的配对必须拒绝，绝不强行凑对。

### 3. 状态更新与朝向 $\pi$ 翻转校正（Orientation Correction）

配对成功后，按卡尔曼增益 $K_t = P_{t|t-1} H^T S_t^{-1}$ 更新状态 $\hat{\mathbf{x}}_{t|t} = \hat{\mathbf{x}}_{t|t-1} + K_t (\mathbf{z}_t - H\hat{\mathbf{x}}_{t|t-1})$。这里有一个经典的点云三维框工程陷阱 [1, §III-D]：单帧检测器偶尔会把车头车尾判反，输出与历史轨迹相差约 $\pi$（$180^\circ$）的偏航角 $\theta_{\text{det}}$。若直接把 $\theta_{\text{est}} = 0$ 与 $\theta_{\text{det}} = \pi$ 送进线性加权更新，更新后的角度会落到中间值 **$\theta' \approx \pi/2$（车身瞬间横转 $90^\circ$）**，导致 3D IoU 暴跌！AB3DMOT 专门加入朝向一致性校正：因为真实车辆不可能在 $0.1\text{ s}$ 内掉头 $180^\circ$，凡检测到 $|\theta_{\text{det}} - \theta_{\text{est}}| > \frac{\pi}{2}$，先将其中一方加减 $\pi$ 对齐到锐角差以内再做滤波更新。

### 4. 新生与消亡记忆库（Birth & Death Memory）

- **防单帧噪点变鬼影（$\text{Bir}_{\min}$）**：未匹配的新检测框先进入试用态，只有连续 $\text{Bir}_{\min}$ 帧（AB3DMOT 设为 $3$ 帧）均成功关联才正式分配稳定 ID 输出；若设为 $1$ 帧，单帧点云杂波误检会立刻变成正式目标触发误刹（KITTI Val 上 FP 从 $365$ 暴增至 $797$ [1, Table IV]）。
- **防短暂遮挡立刻断轨（$\text{Age}_{\max}$）**：未匹配到检测的旧轨迹并不立即删除，而是按预测速度继续外推至多 $\text{Age}_{\max}$ 帧（设为 $2\text{–}3$ 帧），标记“距上次实测帧数（coast age）”，超时仍无观测才销毁。

---

## 二、不跳步算例：贪心错配、身份接反污染速度与卡尔曼修正

### 算例 1：为什么局部贪心匹配会输给匈牙利全局匹配？

设路口有两条预测轨迹 $A, B$ 与两个新检测框 $a, b$，门限上限为 $10.0$，马氏距离平方代价矩阵 $C$ 如下：

| 关联代价 $C_{ij}$ | 检测框 $a$ | 检测框 $b$ |
|---|---:|---:|
| **轨迹 $A$** | $1.0$ | $2.0$ |
| **轨迹 $B$** | $1.1$ | $100.0$（超门限） |

- **按行局部贪心**：先看轨迹 $A$，挑最便宜的 $a$（代价 $1.0$）；轮到轨迹 $B$ 时，$a$ 已被占用，只剩 $b$（代价 $100.0 > 10.0$ 被门限拒绝，若强行分配则总代价高达 $101.0$），结果 $B$ 被迫断轨、$b$ 被当成新目标；
- **匈牙利全局最优**：令 $A \to b$、$B \to a$，两条边均在门限内，总代价仅为 $2.0 + 1.1 = 3.1$，两车身份均完整保持。

### 算例 2：身份接反（ID Switch）如何凭空造出 $30\text{ m/s}$ 飙车与倒车

设世界系纵向 $X$ 轴上，两辆并排同速车在 $t_0 = 0\text{ s}$ 时：$A$ 在 $10.0\text{ m}$，$B$ 在 $12.0\text{ m}$；在 $t_1 = 0.1\text{ s}$ 时：$A$ 前进至 $11.0\text{ m}$，$B$ 前进至 $13.0\text{ m}$（真实速度均为 $v_A = v_B = 10.0\text{ m/s}$）。

- **正确关联（$A \to 11.0\text{ m},\ B \to 13.0\text{ m}$）**：位移均为 $+1.0\text{ m}$，速度估计为 $\frac{11.0 - 10.0}{0.1} = 10.0\text{ m/s}$。
- **身份接反（$A \to 13.0\text{ m},\ B \to 11.0\text{ m}$）**：四个空间位置测量值**零误差**，但差分速度瞬间变成：

    $$\hat{v}_A = \frac{13.0 - 10.0}{0.1} = +30.0\text{ m/s}\ (108\text{ km/h}), \quad \hat{v}_B = \frac{11.0 - 12.0}{0.1} = -10.0\text{ m/s}\ (\text{高速倒车!})$$

再代入卡尔曼滤波做一步定量更新，看滤波器也救不回错误身份：设轨迹 $A$ 在 $t_0$ 后针对纵向状态 $[x, v_x]^T$ 的先验预测为 $\hat{\mathbf{x}}^- = [11.0, 10.0]^T$，预测协方差 $P^- = \begin{bmatrix} 0.25 & 0.50 \\ 0.50 & 2.00 \end{bmatrix}$，仅观测位置 $H = [1, 0]$，检测位置噪声方差 $R = 0.25\text{ m}^2$。若错误喂入 $B$ 的观测 $z = 13.0\text{ m}$：

1. **新息（残差）与新息协方差**：

    $$y = z - H\hat{\mathbf{x}}^- = 13.0 - 11.0 = +2.0\text{ m}, \quad S = H P^- H^T + R = 0.25 + 0.25 = 0.50\text{ m}^2$$

2. **卡尔曼增益与被污染的后验状态**：

    $$K = P^- H^T S^{-1} = \begin{bmatrix} 0.25 \\ 0.50 \end{bmatrix} \frac{1}{0.50} = \begin{bmatrix} 0.50 \\ 1.00 \end{bmatrix} \implies \hat{\mathbf{x}}^+ = \begin{bmatrix} 11.0 \\ 10.0 \end{bmatrix} + \begin{bmatrix} 0.50 \\ 1.00 \end{bmatrix} \times 2.0 = \begin{bmatrix} 12.0\text{ m} \\ 12.0\text{ m/s} \end{bmatrix}$$

    虽然滤波阻尼把 $30\text{ m/s}$ 的极端跳变平滑到了 $12.0\text{ m/s}$，但轨迹 $A$ 的位置已被硬拽到两车中间的空地上（$12.0\text{ m}$），且凭空多出了 $+20\text{ m/s}^2$（超 $2g$）的虚假正向加速度！**曲线平滑绝不证明关联正确。**

---

## 三、跟踪评测指标：从单阈值 MOTA 到全召回积分 AMOTA

传统 CLEAR MOT 指标在单一固定置信度阈值下计算 **MOTA** [1, §V]：

$$\text{MOTA} = 1 - \frac{\text{FP} + \text{FN} + \text{IDS}}{N_{\text{gt}}}$$

其中 $\text{IDS}$ 为身份跳变次数，$N_{\text{gt}}$ 为所有帧真值目标总数。MOTA 有一个致命缺陷：所有提交轨迹被视作等置信度，若检测器保留低分候选框会导致 $\text{FP}$ 暴增使 MOTA 跌成负数，迫使研究者在特定验证集上手工微调截断门槛；而且当系统最高召回率为 $r < 1$ 时，$\text{FN} \ge (1-r)N_{\text{gt}}$ 导致 $\text{MOTA}_r \le r$，对不同召回区间极不公平。

为此，AB3DMOT 与 nuScenes 跟踪基准引入按轨迹置信度排序、在 $L = 40$ 个离散召回率采样点 $\mathcal{R} = \{0.025, 0.050, \dots, 1.0\}$（nuScenes 取 $[0.1, 1.0]$）上积分的 **AMOTA** 与经过召回率归一化缩放的 **sAMOTA** [1, §V-C; 4, §3.2]：

$$\text{sMOTA}_r = \max\left(0,\ 1 - \frac{\text{FP}_r + \text{FN}_r + \text{IDS}_r - (1 - r) N_{\text{gt}}}{r \cdot N_{\text{gt}}}\right), \quad \text{sAMOTA} = \frac{1}{|\mathcal{R}|} \sum_{r \in \mathcal{R}} \text{sMOTA}_r$$

同时 nuScenes 专门增设了面向驾驶安全的两个时间型跟踪指标：**轨迹初始化延迟 TID**（目标首次出现到被稳定建轨确认的平均秒数）与**最长失跟缺口时长 LGD**（轨迹中途连续漏跟的最长秒数）[4, §3.2]——因为连续 $1.5\text{ s}$ 丢失前车，远比零散跳丢 $3$ 个单帧危险得多。

---

## 四、失效边界与工程权衡

1. **遮挡盲区内的非线性机动使恒速外推发散**：被大货车遮挡的 $\text{Age}_{\max}$ 维持期内，屏幕上的跟踪框本质是**无实测支撑的纯模型外推（Coasting）**。若被遮挡车辆在此期间急刹停死，恒速外推框会继续向前穿过货车，等真车重新露头时已超出马氏关联门限，导致旧轨销毁、新轨重建（延迟 $\text{Bir}_{\min}$ 帧才能恢复确认）。下游消费跟踪结果时必须读取 `time_since_update` 字段区分“实测更新”与“盲推维持”。
2. **密集平行车流与交叉行人的外观/几何不可分辨性**：纯三维几何跟踪器（只看位置、框尺寸和运动模型）在十字路口多行人擦肩交叉时，马氏门彼此高度重叠，极易发生 ID 互换；工程上常融合相机 RoI 深度外观特征（Re-ID Embedding）或端到端跨帧 Track Query（如 MOTR / UniAD TrackFormer）增强遮挡重识别能力。
3. **自车位姿跳变对全局速度场的集体污染**：由于目标世界系速度 = 车体系相对速度 + 自车世界系速度，一旦自车定位模块在出隧道瞬间发生 $0.5\text{ m}$ 的全局坐标重定位阶跃（见 [018 车体与地图坐标](018-coordinate-frames.md)），切忌在跳变的全局地图系下做帧间差分，否则全场景几十个静止路牌与周边车辆会在同一帧集体爆出虚假速度尖峰（工程上多采用连续平滑的局部里程计系 Odom Frame 运行跟踪器）。

---

## 参考来源

- **[1]** Xinshuo Weng, Jianren Wang, David Held, Kris Kitani, *3D Multi-Object Tracking: A Baseline and New Evaluation Metrics (AB3DMOT)*, IROS 2020（馆藏 `[070]`，§III 11 维三维卡尔曼滤波、匈牙利二分图匹配、$\pi$ 朝向翻转校正与生命周期管理，§V AMOTA / sAMOTA 推导及 Table IV 消融实验）。
- **[2]** Autoware Universe Documentation, *`autoware_multi_object_tracker`*（数据关联门限、马氏距离与 EKF 状态估计分工、自车里程计变换输入接口）。
- **[3]** Tianwei Yin, Xingyi Zhou, Philipp Krähenbühl, *CenterPoint: Center-based 3D Object Detection and Tracking*, CVPR 2021（馆藏 `[040]`，§4 基于二维速度头反向偏移的最近邻快速跟踪，Table 3–4）。
- **[4]** Holger Caesar et al., *nuScenes: A Multimodal Dataset for Autonomous Driving*, CVPR 2020（馆藏 `[005]`，§3.2 跟踪评测协议、sAMOTA / TID / LGD 定义及 Table 8 评测结果）。

关联阅读：[主书第 4 章](../book/index.md#chapter-04) · [018 车体与地图坐标](018-coordinate-frames.md) · [019 不确定性与协方差](019-covariance.md) · [022 三维目标检测](022-detection-3d.md) · [034 卡尔曼滤波](034-kalman-filter.md) · [返回专题总目录](../catalog.md)
