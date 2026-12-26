<div class="adr-hero" markdown="1">
<div class="adr-hero__eyebrow">AUTONOMOUS DRIVING · FULL-STACK ENGINEERING STATION · 126 DOCS</div>

# 自动驾驶系统：从传感器信号到闭环决策

<p class="adr-hero__lead">自动驾驶解决的核心工程矛盾非常具体：<strong>输入端拿到的是局部、有噪声、带延迟的物理测量，输出端却必须在每秒 10–50 次的周期内，生成满足轮胎与转向几何限制且能应对旁车动态反馈的运动指令。</strong></p>

<div class="adr-contradictions" markdown="1">
<div class="adr-contradiction" markdown="1">
**遮挡盲区不是空闲路面**
公交车挡住站台时，传感器不返回检测框；若接口把“未检出”当“空闲”，行人走出时剩余距离小于 $d_{\text{stop}} = v\tau + \frac{v^2}{2b}$ 就已无法避免碰撞。
</div>
<div class="adr-contradiction" markdown="1">
**延迟直接吃掉制动空间**
车速 $36\text{ km/h}$（$v = 10\text{ m/s}$）时，即便推理只花 $30\text{ ms}$，曝光、传输、排队与制动建立合计 $\tau = 200\text{ ms}$，指令生效前车已盲开 $2\text{ m}$。
</div>
<div class="adr-contradiction" markdown="1">
**开环低误差 ≠ 闭环更稳**
离线回放永远喂给下一帧专家真值；闭环执行时，上一帧偏离 $0.2\text{ m}$ 会让下一帧落入陌生视角，单步小误差沿时间累积放大。
</div>
</div>

<div class="adr-cta-row" markdown="1">
[从十二章系统导论开始](book/index.md#chapter-01){ .md-button .md-button--primary }
[六个工程现场定量推演](foundations/business/index.md){ .md-button }
[检索 100 篇技术专题](catalog.md){ .md-button }
</div>
</div>

## 驾驶闭环与模块接口

无论是按功能拆分的模块化软件栈（如 Autoware），还是把特征共享、联合训练的端到端大模型（如 UniAD、VAD、VLA），在物理世界里都必须闭环处理以下六个环节的信息转换：

```mermaid
flowchart TB
  subgraph UP["感知与表征：把物理观测变成可计算状态"]
    direction LR
    S["1. 物理测量<br/>图像 [N_cam,3,H,W]<br/>点云 [N_pts,4] / 雷达 v_r / IMU"] --> E["2. 时空对齐与定位<br/>SE(3) 外参 & 去畸变<br/>EKF / 因子图 → (x,y,ψ,v), P"]
    E --> R["3. 场景表征<br/>3D 框 & 跟踪 ID<br/>BEV [B,C,H,W] / 3D Occupancy"]
  end
  subgraph DN["决策与执行：把状态变成带约束动作"]
    direction LR
    P["4. 多模态交互预测<br/>条件分布 p(Y | O, A_ego)<br/>K 条轨迹 [K,T,2] 与概率"] --> L["5. 运动规划<br/>硬约束可行域 + 代价优化<br/>参考轨迹 τ*(t)"]
    L --> C["6. 轨迹跟踪与执行<br/>MPC / 纯追踪 / 纵向 PID<br/>转角 δ 与加速度 a"]
  end
  R --> P
  C --> W["车辆动力学与旁车博弈（轴距 L / 附着 μg / 执行滞后）→ 改变下一帧观测"]
  W --> S
```

阅读任何一个具体算法或论文时，先定位它在这张图里**吃进什么物理量或张量、改了哪一步计算、吐出什么接口、训练监督加在哪里、推理时谁被冻结**。

---

## 三条选读路线

<div class="adr-routes" markdown="1">
<div class="adr-route-card" markdown="1">
<div class="adr-route-card__tag">ROUTE 01 · SYSTEM SPINE</div>

### 系统主线顺读
从第 1 章闭环建模一路读到第 12 章车端系统与 UniAD 归因，配 3 个端到端手算算例与 6 个工程现场推演。
</div>
<div class="adr-route-card" markdown="1">
<div class="adr-route-card__tag">ROUTE 02 · BY PROBLEM</div>

### 按具体问题直达
带着手头问题直接跳进 100 篇专题（标定、BEV、Occupancy、MPC、nuPlan、车端量化），随时查[术语量纲表](glossary.md)。
</div>
<div class="adr-route-card" markdown="1">
<div class="adr-route-card__tag">ROUTE 03 · FRONTIER PAPERS</div>

### 端到端 / VLA / 世界模型
先读[经典基石与前沿对读](foundations/foundations-to-frontiers.md)，再拆 UniAD、VAD、DriveZero、ReCogDrive、FIVE-VLA、ReWorld 与小米三篇原论文。
</div>
</div>

全站内容无强制顺序，按你当前的背景和手头问题选择入口即可：

### 路线一：系统主线顺读（建立完整物理与数学链条）

适合希望从头把自动驾驶全栈与端到端建模脉络串通的读者：

1. **车辆闭环与物理感知（第 1–4 章）**：从[十二章系统导论](book/index.md#chapter-01)第 1 章出发，顺读相机针孔投影与视差、激光雷达/毫米波测距测速、$SE(2)/SE(3)$ 坐标变换、卡尔曼滤波与因子图状态估计、3D 检测/跟踪与 BEV/Occupancy 空间表征。可同步对照[现场 1 紧急制动](foundations/business/01-braking.md)、[现场 2 路口左转坐标](foundations/business/02-coordinates.md)、[现场 3 行人跟踪估计](foundations/business/03-estimation.md)。
2. **预测、规划与反馈控制（第 5–7 章）**：理解为什么多峰未来均值会撞上障碍物、动作条件预测 $p(Y \mid O, A)$、Frenet 坐标与搜索/采样/二次规划（QP）、单轨运动学约束及 MPC 滚动优化。配套走一遍[从相机像素到制动反馈的完整手算算例](examples/observation-to-control.md)与[现场 5 匝道汇入](foundations/business/05-merging.md)。
3. **神经网络训练与端到端架构（第 8–9 章）**：搞清模仿学习复合误差、强化学习奖励设计、LoRA 低秩微调、缩放点积注意力 $QK^T/\sqrt{d_k}$、VLA 动作接口与扩散去噪时间轴。配套手算[九参数网络前向与反向传播](examples/neural-network-training.md)与[从图像注意力到扩散策略训练](examples/from-input-to-paper.md)前半篇。
4. **闭环评测、论文拆解与车端系统（第 10–12 章）**：区分开环回放、非响应式闭环与响应式闭环，核查指标分母、置信区间与分组退步（配合[现场 6 上线评测](foundations/business/06-release.md)），并对照 UniAD 原图原表完成完整系统归因。

### 路线二：按具体问题直接切入

| 你眼前关心的问题 | 推荐直达入口 | 关联专题模块 |
|---|---|---|
| 相机像素怎么算到道路坐标、延迟 $0.2\text{ s}$ 怎么吃掉刹车距离？ | [算例：从相机像素到制动反馈](examples/observation-to-control.md) · [时空坐标与概率基础](foundations/math-and-state.md) | `011`–`020` 传感器与时空同步 |
| 激光雷达运动畸变、外参标定、时间同步与协方差怎么建模？ | [015 内外参标定](topics/015-calibration.md) · [017 点云运动畸变](topics/017-motion-distortion.md) · [019 协方差](topics/019-covariance.md) | `011`–`020` 传感器与时空同步 |
| 多相机图像怎么升维成 BEV 网格或三态 3D Occupancy？ | [026 BEV 表示](topics/026-bev.md) · [028 Occupancy](topics/028-occupancy.md) · [066 BEVFormer](topics/066-bevformer.md) | `021`–`030` 三维感知与场景表征 |
| GNSS/IMU/轮速计怎么在卡尔曼滤波与因子图里融合？无图驾驶省掉了什么图？ | [034 卡尔曼滤波](topics/034-kalman-filter.md) · [035 因子图](topics/035-factor-graph.md) · [039 无图驾驶](topics/039-mapless-driving.md) | `031`–`040` 状态估计、定位与建图 |
| 多模态轨迹预测怎么防止坍缩？旁车响应与博弈怎么接到规划？ | [042 多模态预测](topics/042-multimodal-prediction.md) · [046 动作条件预测](topics/046-action-conditioned-prediction.md) · [050 预测规划耦合](topics/050-prediction-planning-coupling.md) | `041`–`050` 运动预测与多车交互 |
| 搜索、采样、QP 优化规划与单轨模型、纯追踪、MPC 控制怎么衔接？ | [054 优化规划](topics/054-optimization-planning.md) · [057 车辆模型](topics/057-vehicle-models.md) · [059 MPC](topics/059-model-predictive-control.md) | `051`–`060` 运动规划与车辆控制 |
| 反向传播、Q/K/V 注意力与扩散轨迹策略的梯度到底怎么算？ | [算例：九参数网络训练](examples/neural-network-training.md) · [算例：从图像注意力到扩散策略](examples/from-input-to-paper.md) | `061`–`070` 学习方法与端到端 |
| nuPlan 与 Bench2Drive 在测什么？为什么开环 ADE 降了、闭环成功率却跌了？ | [003 回放与闭环](topics/003-evaluation-loops.md) · [077 nuPlan 源码拆解](topics/077-nuplan.md) · [078 Bench2Drive](topics/078-bench2drive.md) | `071`–`080` 闭环仿真与安全评测 |
| 车端 INT8 量化、吞吐 vs 端到端时延、数据切分泄漏与故障降级怎么核查？ | [084 数据切分与泄漏](topics/084-data-splits.md) · [086 车端推理](topics/086-onboard-inference.md) · [087 实时链路](topics/087-realtime-latency.md) | `081`–`090` 数据闭环与车端工程 |
| L2 监督辅助与 L4 Robotaxi 安全统计、运营单位经济（UE）与论文消融表怎么读？ | [092 Waymo 安全统计](topics/092-waymo-safety-statistics.md) · [096 单车经济与利润](topics/096-unit-economics.md) · [098 论文消融核查](topics/098-reading-papers.md) | `091`–`100` 产品统计与论文核查 |

陌生符号、物理单位与张量轴定义可随时检索[核心术语与量纲速查](glossary.md)。

### 路线三：端到端、VLA 与世界模型前沿精读

先通过[经典基石与前沿对读](foundations/foundations-to-frontiers.md)打通三组核心问题（**DAgger 分布偏移 → FIVE-VLA 行动记忆**、**DDPM 去噪步与物理时间双轴 → ReCogDrive 扩散规划**、**World Models 表征/控制解耦 → ReWorld 中间监督**），再进入具体论文的原图、公式与消融表拆解：

| 论文 / 专题 | 核心技术问题与机制锚点 |
|---|---|
| [065 UniAD](topics/065-uniad.md) · [067 VAD](topics/067-vad.md) · [068 Alpamayo](topics/068-alpamayo.md) | 查询连接的多任务规划导向端到端（Track/Map/Motion/Occ → Planner）、矢量化场景约束规划、VLM KV Cache 交接流匹配动作专家 |
| [DriveZero](papers/drivezero.md) | 结构化状态强化学习教师（DriveRL）+ 多基础模型视觉蒸馏（DriveVFM）+ 目标增强轨迹监督纯视觉学生（WTA 回归 + PDM 评分头） |
| [ReCogDrive](papers/recogdrive.md) | VLM 隐状态特征 $F_h \in \mathbb{R}^{L\times D}$ 作为条件输入扩散轨迹规划器，再用组内相对优势（DiffGRPO）在去噪链上微调采样分布 |
| [FIVE-VLA](papers/five-vla.md) | 跨帧传递上一时刻内部行动特征（RAM，帧间截断梯度 + 主副记忆交替预热）替代显式专家历史轨迹外推，并提供省去固定文本生成的直接驾驶模式 |
| [DriveLaW 与 ReWorld](papers/drivelaw-reworld.md) | 规划器单次前向读取视频世界模型 DiT 中间层特征（无需在线解码完整视频），结合流匹配中间层监督、交叉注意力方向对齐与离线低分硬负样本排斥 |
| [驾驶 VLA](papers/xiaomi-vla.md) · [世界模型](papers/xiaomi-worldmodel.md) · [数据与风险挖掘](papers/xiaomi-data.md) | 空间感知与语义推理解耦（MoT）、隐式思维链并行推理、3D Gaussian 前馈重建与多模态视频-LiDAR 联合生成、自然语言代码迭代挖掘与风险合成评测 |
