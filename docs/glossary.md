# 核心术语与量纲速查

阅读自动驾驶文献与代码时，最常见的错误是**只看变量名或张量形状，忽略了参考坐标系、物理单位、采样时刻和条件概率右边省略的前提**。本表按系统链路整理高频术语的物理/计算本质、标准表达式与站内对应章节。

---

## 一、时空参考系与车辆几何运动

| 术语 | 物理/计算本质 | 表达式、典型单位或张量约定 | 深入入口 |
|---|---|---|---|
| **路线 / 路径 / 轨迹**<br/>Route / Path / Trajectory | **路线**规定经过哪些道路拓扑序列；**路径**规定空间几何曲线 $(x(s), y(s))$；**轨迹**在路径上进一步绑定时间与速度安排 $(x(t), y(t), \psi(t), v(t))$ | 位置：$\text{m}$；航向角 $\psi$：$\text{rad}$；速度 $v$：$\text{m/s}$（$1\text{ m/s} = 3.6\text{ km/h}$） | [主书第 1 章](book/index.md#chapter-01) · [001](topics/001-occlusion.md) |
| **车体 / 里程计 / 地图系**<br/>`base_link` / `odom` / `map` | 按 ROS REP 103/105：`base_link` 固连车身（常用后轴中心为原点，$x$ 向前、$y$ 向左、$z$ 向上 FLU）；`odom` 连续平滑但随时间累积漂移；`map` 全局对齐但重定位修正时会发生跳变 | 速度控制只能用平滑局部状态，不能把 `map` 重定位跳变 $\Delta x / \Delta t$ 当成真实物理瞬移速度 | [018 坐标系](topics/018-coordinate-frames.md) · [现场 2](foundations/business/02-coordinates.md) |
| **相机内参矩阵与针孔投影**<br/>Intrinsics $K$ | 把相机坐标系（通常 $X$ 向右、$Y$ 向下、$Z$ 沿光轴向前）下的三维点投影到二维像素平面，丢失沿视线方向的深度尺度 | $u = f_x \frac{X}{Z} + c_x,\; v = f_y \frac{Y}{Z} + c_y$（$f_x, f_y, c_x, c_y$ 单位：$\text{px}$；图像缩放 $s$ 倍时内参同步缩放 $s$ 倍） | [011 相机](topics/011-camera.md) · [015 标定](topics/015-calibration.md) |
| **外参刚体变换**<br/>Extrinsics $T \in SE(3)$ | 把传感器局部测量点 $\mathbf{p}_S$ 通过旋转矩阵 $R \in SO(3)$（满足 $R^T R = I, \det R = 1$）与平移向量 $\mathbf{t} \in \mathbb{R}^3$ 变换到车体或世界参考系 | $\mathbf{p}_B = R_{BS}\mathbf{p}_S + \mathbf{t}_{BS}$；逆变换为 $\mathbf{p}_S = R_{BS}^T(\mathbf{p}_B - \mathbf{t}_{BS})$ | [015 标定](topics/015-calibration.md) · [现场 2](foundations/business/02-coordinates.md) |
| **结果年龄（数据新鲜度）**<br/>Age of Information | 控制指令真正作用于执行器时刻 $t_{\text{act}}$ 与该决策所依据传感器原始曝光/采样时刻 $t_{\text{capture}}$ 之差，而非仅算 GPU 推理耗时 | $\Delta t_{\text{age}} = t_{\text{act}} - t_{\text{capture}}$ [$\text{s}$]；匀速直行期间消耗盲开距离 $d_{\text{wait}} = v \cdot \Delta t_{\text{age}}$ [$\text{m}$] | [016 时间同步](topics/016-time-sync.md) · [087 实时链路](topics/087-realtime-latency.md) |
| **单轨（自行车）运动学模型**<br/>Kinematic Bicycle Model | 低速无轮胎侧滑假设下，合并左右车轮，描述车体位置、航向受车速 $v$ 与等效前轮转角 $\delta$ 约束的非完整几何关系（车辆不能横向平移） | $\dot{x}=v\cos\psi,\; \dot{y}=v\sin\psi,\; \dot{\psi}=\frac{v}{L}\tan\delta,\; \dot{v}=a$（$L$ 为轴距 [$\text{m}$]；瞬时转弯半径 $R \approx L/\tan\delta$） | [057 车辆模型](topics/057-vehicle-models.md) · [主书第 6 章](book/index.md#chapter-06) |
| **曲率与加加速度**<br/>Curvature $\kappa$ / Jerk $j$ | **曲率** $\kappa = 1/R$ 衡量路径弯曲程度，决定横向向心加速度 $a_{\text{lat}} = v^2 \kappa$；**加加速度** $j = \dot{a}$ 衡量加减速突变剧烈度，直接决定乘坐平顺性与执行器跟随意愿 | $\kappa$：$\text{m}^{-1}$；$a$：$\text{m/s}^2$；$j = \frac{\mathrm{d}a}{\mathrm{d}t}$：$\text{m/s}^3$ | [060 舒适与可执行性](topics/060-comfort-feasibility.md) · [074 舒适评分](topics/074-comfort-metrics.md) |

---

## 二、物理测量与状态估计

| 术语 | 物理/计算本质 | 表达式、典型单位或张量约定 | 深入入口 |
|---|---|---|---|
| **飞行时间（ToF）与多普勒径向速度**<br/>LiDAR ToF & Radar Doppler | 脉冲激光雷达按光往返时间 $\Delta t$ 测距并结合发射方位/俯仰角生成点云；FMCW 毫米波雷达由差频与多普勒相移直接测距离及**沿视线方向**的相对速度分量（非完整二维速度） | $r = \frac{c\Delta t}{2}$（$c \approx 3\times 10^8\text{ m/s}$）；径向相对速度 $v_r = (\mathbf{v}_{\text{obj}} - \mathbf{v}_{\text{ego}}) \cdot \hat{\mathbf{u}}_{\text{los}}$ [$\text{m/s}$] | [012 激光雷达](topics/012-lidar.md) · [013 毫米波雷达](topics/013-radar.md) |
| **点云运动畸变补偿**<br/>Motion Undistortion | 机械/半固态激光雷达一帧扫描跨越 $50\text{–}100\text{ ms}$，车辆在扫描期间发生平移与旋转；须按每个点的采样时间戳 $t_i$ 将其统一插值变换到帧参考时刻 $t_0$（仅消除自车运动，不消除动态目标自身位移） | $\mathbf{p}_{S(t_0)} = T_{WS}^{-1}(t_0)\, T_{WS}(t_i)\, \mathbf{p}_{S(t_i)}$ | [017 运动畸变](topics/017-motion-distortion.md) |
| **协方差矩阵**<br/>Covariance Matrix $P$ | 对角线元素是各状态分量误差的方差（标准差的平方），非对角线交叉项刻画不同状态误差的正负相关性（例如速度估高导致外推位置同步偏前，从而使纯位置测量也能修正速度） | 状态 $[p, v]^T$ 的协方差单位为 $\begin{bmatrix}\text{m}^2 & \text{m}^2/\text{s}\\ \text{m}^2/\text{s} & \text{m}^2/\text{s}^2\end{bmatrix}$ | [019 协方差](topics/019-covariance.md) |
| **卡尔曼滤波（KF / EKF）**<br/>Kalman Filter | 递推维护高斯状态均值 $\mathbf{x}$ 与协方差 $P$：先用运动模型外推（不确定性增大），再按预测不确定性与观测噪声协方差 $R$ 的比值计算卡尔曼增益 $K$ 加权修正残差 | $\mathbf{y} = \mathbf{z} - H\mathbf{x}^-,\; K = P^- H^T(H P^- H^T + R)^{-1},\; \mathbf{x}^+ = \mathbf{x}^- + K\mathbf{y}$ | [034 卡尔曼滤波](topics/034-kalman-filter.md) · [现场 3](foundations/business/03-estimation.md) |
| **因子图优化**<br/>Factor Graph Optimization | 将一段时间窗口或全局轨迹上的多个时刻位姿共同作为待求变量，把里程计相对运动、GNSS、地标配准与回环写成信息矩阵 $\Omega_k = \Sigma_k^{-1}$ 加权的残差平方和联合求解 | $\min_{\mathcal{X}} \sum_k \lVert\mathbf{r}_k(\mathcal{X})\rVert_{\Omega_k}^2 = \sum_k \mathbf{r}_k^T \Omega_k \mathbf{r}_k$；高斯-牛顿迭代 $(J^T \Omega J)\Delta \mathbf{x} = -J^T \Omega \mathbf{r}$ | [035 因子图](topics/035-factor-graph.md) · [036 SLAM](topics/036-visual-slam.md) |

---

## 三、三维感知与空间表征

| 术语 | 物理/计算本质 | 表达式、典型单位或张量约定 | 深入入口 |
|---|---|---|---|
| **三维检测框与多目标跟踪**<br/>3D Bounding Box & MOT | 3D 检测在单帧或短时窗口输出有向长方体及类别置信度；多目标跟踪通过运动外推与匈牙利二分图匹配关联跨帧检测框，维持连续身份 ID 并估计目标速度 | 常用 7/9 自由度框：`[x, y, z, l, w, h, ψ, (v_x, v_y)]`；重叠度 $\text{IoU} = \frac{\lvert B_1 \cap B_2\rvert}{\lvert B_1 \cup B_2\rvert} \in [0,1]$ | [022 三维检测](topics/022-detection-3d.md) · [023 跟踪](topics/023-tracking.md) |
| **鸟瞰图特征表征**<br/>Bird's-Eye View (BEV) | 在自车周围统一米制水平网格上组织多相机/多模态特征，消除透视图像近大远小的尺度畸变。前向式（如 LSS）按离散深度概率向外投射视锥特征；后向查询式（如 BEVFormer）由网格预设 3D 参考点反投回多相机特征采样 | 张量形状常见 `[B, C, H_bev, W_bev]`（例：$100\times 100\text{ m}$、分辨率 $0.5\text{ m}$ 对应 $200\times 200$ 格）；历史帧融合须先按自车位移做 ego-motion 对齐 | [026 BEV](topics/026-bev.md) · [066 BEVFormer](topics/066-bevformer.md) |
| **三维占用栅格 / 体素**<br/>3D Occupancy | 将三维空间划分为体素网格，直接估计每个体素是否被实体占据（及可选语义类别/速度流），不强迫异形障碍物（倾倒树木、施工护栏、悬空物）塞进标准长方体框，且能显式区分**已观测空闲**与**遮挡未知** | 张量形状 `[B, X, Y, Z]` 或 `[B, C_cls, X, Y, Z]`；分辨率每轴加倍，体素总数与稠密显存呈 $2^3 = 8$ 倍增长 | [028 Occupancy](topics/028-occupancy.md) |
| **场景流**<br/>Scene Flow | 同一物理表面点在相邻两帧之间于固定世界参考系下的三维真实位移（扣除自车运动之后），粒度细于刚体整车框，但面临激光点云跨帧重新采样无严格点对应的难题 | $\mathbf{f}_W = T_{WS}(t_1)\mathbf{p}_{S_1} - T_{WS}(t_0)\mathbf{p}_{S_0} \in \mathbb{R}^3$ [$\text{m}$] | [029 场景流](topics/029-scene-flow.md) |
| **在线矢量化地图（无图输入）**<br/>Online Vectorized HD Map | 运行时不加载预先测绘的离线局部高精地图，而由车载传感器实时预测车道中心线、路缘与人行横道的有序点集（polyline）及车道拓扑连接关系（仍需宏观导航路线指定去向） | $N_m$ 条地图元素、每条采样 $P$ 个二维/三维点：`[B, N_m, P, 2]` | [025 车道拓扑](topics/025-lane-topology.md) · [039 无图驾驶](topics/039-mapless-driving.md) |

---

## 四、交互预测、运动规划与控制

| 术语 | 物理/计算本质 | 表达式、典型单位或张量约定 | 深入入口 |
|---|---|---|---|
| **多模态轨迹预测与 WTA 损失**<br/>Multimodal Prediction & WTA | 路口车辆存在左转/直行、左绕/右绕等多个合法未来分支；若用单条轨迹最小化均方误差（MSE），最优解会坍缩到所有分支的概率加权均值（如撞向障碍物正中央）。多模态输出 $K$ 条候选及概率，训练时仅对离真值最近的一条计算回归损失（Winner-Takes-All） | 输出轨迹 `[B, N_agent, K, T, 2]` 与模态概率 $\pi_{1:K}$；最佳模态索引 $k^* = \arg\min_k \lVert\hat{Y}^{(k)} - Y_{\text{gt}}\rVert$ | [042 多模态预测](topics/042-multimodal-prediction.md) · [主书第 5 章](book/index.md#chapter-05) |
| **ADE / FDE / $\text{minADE}_K$**<br/>位移误差指标 | **ADE** 为预测时域 $T$ 个未来时刻欧氏距离的均值；**FDE** 为末尾时刻 $T$ 的距离误差；**$\text{minADE}_K$** 用事后真值从 $K$ 条候选中挑误差最小的一条计分（反映覆盖上界，不等于在线决策选中那条的真实运行误差） | $\text{ADE} = \frac{1}{T}\sum_{t=1}^T \lVert\hat{\mathbf{p}}_t - \mathbf{p}_t\rVert_2$ [$\text{m}$]；$\text{FDE} = \lVert\hat{\mathbf{p}}_T - \mathbf{p}_T\rVert_2$ [$\text{m}$] | [049 预测指标](topics/049-prediction-metrics.md) |
| **动作条件预测**<br/>Action-Conditioned Prediction | 将自车候选运动计划 $A_{\text{ego}}$ 显式放入预测条件 $p(Y \mid O, A_{\text{ego}})$，区分“我等待时旁车通过”与“我切入时旁车减速或不让”；需警惕被动观测日志中的混杂相关性不等同于真实主动干预的因果响应 | 条件分布 $p(Y_{1:T} \mid O_{\le 0}, A_{\text{ego}, 1:T})$ | [002 拥挤汇入](topics/002-merging.md) · [046 动作条件预测](topics/046-action-conditioned-prediction.md) |
| **硬约束 vs 软代价惩罚**<br/>Hard Constraints vs Soft Cost | **硬约束** $g(\tau) \le 0$ 直接剔除不可行解（无共同解时求解器报不可行）；**软代价** $\lambda \max(g(\tau), 0)^2$ 允许与其他目标折中（有限权重 $\lambda < \infty$ 下最优点仍可能保留非零越界量） | $\min_{\tau} J(\tau) \quad \text{s.t. } \mathbf{x}_{k+1}=f(\mathbf{x}_k,\mathbf{u}_k),\; g(\mathbf{x}_k,\mathbf{u}_k)\le 0$ | [054 优化规划](topics/054-optimization-planning.md) · [现场 5](foundations/business/05-merging.md) |
| **三类最优化与 $\min$ vs $\arg\min$**<br/>Train / Plan / Eval Objectives | 外观相似的目标函数按决策变量分属三个完全不同的生命周期：**离线训练**求权重 $\theta^* = \arg\min_\theta \mathcal{L}(\theta)$；**车端在线规划**每拍在可行域求轨迹 $\tau^* = \arg\min_{\tau\in\mathcal{F}} J(\tau)$；**离线评测**仅固定策略统计汇总指标 $M(\pi)$ | $\min_\tau J(\tau)$ 返回**最小标量代价值**，$\arg\min_\tau J(\tau)$ 返回**取得最小值的轨迹 $\tau^*$ 本身** | [主书第 6 章](book/index.md#chapter-06) · [主书第 8 章](book/index.md#chapter-08) |
| **模型预测控制（MPC）**<br/>Model Predictive Control | 每个控制周期以最新状态估计 $\hat{\mathbf{x}}_k$ 为初值，向前预测 $N$ 步（时域 $N\Delta t$）带约束求解最优控制序列 $\mathbf{u}^*_{0:N-1\mid k}$，**仅下发执行第一步 $\mathbf{u}^*_{0\mid k}$**，下一周期拿到真实车辆反馈后滚动重算 | 区分预测步长 $\Delta t$、预测时域 $N\Delta t$ 与控制重算周期 $T_c$；必须附加终端代价/终端集防止把无解绝境推给窗口末尾之后 | [058 轨迹跟踪](topics/058-trajectory-tracking.md) · [059 MPC](topics/059-model-predictive-control.md) |

---

## 五、端到端学习、大模型与闭环评测

| 术语 | 物理/计算本质 | 表达式、典型单位或张量约定 | 深入入口 |
|---|---|---|---|
| **模仿学习分布偏移与 DAgger**<br/>Covariate Shift & DAgger | 纯行为克隆（BC）只在人类专家访问过的居中状态分布 $d_{\pi^*}$ 上训练；部署时模型微小误差使其进入未见过的偏离状态分布 $d_{\pi_\theta}$，误差在时域 $T$ 内可按 $\mathcal{O}(T^2\epsilon)$ 复合雪崩。DAgger 让当前策略采样状态、由专家补标纠偏动作并合入训练集 | 训练分布 $s \sim d_{\pi^*}$ vs 闭环测试分布 $s \sim d_{\pi_\theta}$ | [061 模仿学习](topics/061-imitation-learning.md) · [062 分布偏移](topics/062-policy-distribution-shift.md) · [主书第 8 章](book/index.md#chapter-08) |
| **缩放点积注意力**<br/>Scaled Dot-Product Attention | 用查询矩阵 $Q \in \mathbb{R}^{N_q \times d_k}$ 与键矩阵 $K \in \mathbb{R}^{N_k \times d_k}$ 计算匹配内积，缩放 $1/\sqrt{d_k}$ 防止大维度内积使 softmax 饱和，得到每行和为 1 的读取权重对值矩阵 $V \in \mathbb{R}^{N_k \times d_v}$ 加权聚合（注意力权重是特征读取配比，不是碰撞概率） | $\text{Attention}(Q,K,V) = \text{softmax}\!\left(\frac{QK^T}{\sqrt{d_k}} + M\right)V \in \mathbb{R}^{N_q \times d_v}$ | [算例：图像注意力](examples/from-input-to-paper.md) · [主书第 9 章](book/index.md#chapter-09) |
| **低秩微调（LoRA）**<br/>Low-Rank Adaptation | 冻结预训练大模型权重 $W_0 \in \mathbb{R}^{d_{\text{out}}\times d_{\text{in}}}$，旁路训练低秩分解增量 $\Delta W = s B A$（秩 $r \ll \min(d_{\text{in}}, d_{\text{out}})$）；大幅减少可训练参数与优化器状态，但前向仍需计算 $W_0$ 激活，不等同于整车显存同比缩小 | $W = W_0 + s B A,\; A \in \mathbb{R}^{r \times d_{\text{in}}},\; B \in \mathbb{R}^{d_{\text{out}} \times r}$ | [主书第 8 章](book/index.md#chapter-08) · [DriveZero](papers/drivezero.md) |
| **扩散/流匹配轨迹生成双时间轴**<br/>Denoising Step $k$ vs Horizon $t$ | 将一整条包含 $T$ 个未来道路时刻的轨迹张量 `[T, D]` 作为单个生成样本，从高斯噪声 $x_K \sim \mathcal{N}(0,I)$ 出发经 $K$ 次去噪/流匹配迭代整段改写为干净轨迹 $x_0$。**去噪迭代索引 $k \in \{K..1\}$ 与物理行驶时刻 $t \in \{1..T\}$ 是两条正交坐标轴** | DDPM 加噪：$x_k = \sqrt{\bar{\alpha}_k}\,x_0 + \sqrt{1-\bar{\alpha}_k}\,\epsilon,\; \epsilon \sim \mathcal{N}(0,I)$ | [ReCogDrive](papers/recogdrive.md) · [主书第 9 章](book/index.md#chapter-09) |
| **VLM / VLA 与世界模型**<br/>VLM / VLA & World Model | **VLM** 输入图像与文本输出文本问答；**VLA** 进一步通过离散动作 token、MLP 路径/速度头或扩散/流匹配专家输出可执行运动；**世界模型**刻画状态随动作演化 $z_{t+1} = f(z_t, a_t)$，可用于离线训练监督、中间特征提取或策略仿真（视频逼真度 FVD 低不代表可当无偏策略裁判） | 核查重点：推理时是否逐字生成 CoT（时延代价）、动作条件是否满足真实因果物理 | [068 Alpamayo](topics/068-alpamayo.md) · [069 VLA](topics/069-vlm-vla.md) · [070 世界模型](topics/070-world-models.md) |
| **开环 / 非响应式闭环 / 响应式闭环**<br/>Evaluation Loops | **开环**每帧重置回专家录像，仅比单次输出偏差；**非响应式闭环**（含 NAVSIM v1 伪闭环及 nuPlan `nonreactive`）由控制器推进自车真实状态，但旁车仍按原日志刚性回放；**响应式闭环**（如 nuPlan IDM / CARLA Bench2Drive）让部分旁车按行为模型响应自车动作 | 综合指标（如 PDMS、nuPlan Score）常采用“硬安全乘数 $\times$ 加权进度舒适平均”，总分上升可能伴随碰撞子项微降 | [003 回放与闭环](topics/003-evaluation-loops.md) · [077 nuPlan](topics/077-nuplan.md) · [078 Bench2Drive](topics/078-bench2drive.md) |
| **预计碰撞时间（TTC）**<br/>Time-to-Collision | 在“当前时刻以后双方保持恒定速度/航向不变”的强运动假设下，推算两车几何边界首次接触剩余的时间；两车同速跟车或拉开距离时 $\text{TTC} = \infty$，但在前车急刹瞬间会骤降，不能单独充当全工况安全证明 | 一维追尾（$v_{\text{ego}} > v_{\text{lead}}$）：$\text{TTC} = \frac{\Delta d}{v_{\text{ego}} - v_{\text{lead}}}$ [$\text{s}$] | [072 TTC](topics/072-ttc.md) |
| **ODD vs OOD 与 SOTIF**<br/>运行设计域 / 分布外 / 预期功能安全 | **ODD**（Operational Design Domain）是系统设计承诺工作的外部条件集合（道路、车速、天气、光照等）；**OOD**（Out-of-Distribution）是偏离训练数据分布的陌生样本；**功能安全**（ISO 26262）防软硬件随机/系统故障，**SOTIF**（ISO 21448）防无硬件故障但感知/算法本身能力不足与未知触发条件 | 零失败观测样本数 $n$ 下的独立二项单侧 $95\%$ 失效率上界：$p \le 1 - 0.05^{1/n}$（$n=1000$ 时仍高达 $\approx 0.30\%$） | [010 ODD](topics/010-odd.md) · [075 场景覆盖](topics/075-scenario-coverage.md) · [080 SOTIF](topics/080-functional-safety-sotif.md) |
