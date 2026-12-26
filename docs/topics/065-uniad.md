# 自动驾驶 065：UniAD——全栈查询串联接口、规划头设计与消融拆解

自车准备向左变道汇入主路，左后方一辆轿车正高速逼近。要做出不刮蹭也不死锁的变道轨迹，系统不能只知道“左后方 $15\text{ m}$ 有个框”：它必须持续跟踪这辆车的历史速度（跟踪）、看清左侧虚线是否允许跨越（在线建图）、预判对方未来 $3\text{ s}$ 会加速抢行还是维持车道（运动预测）、确认自车即将扫过的地面网格届时是否被占据（占用预测），最后生成自车轨迹。

传统方案要么把五个任务拆成独立模型靠边界框串行通信（误差逐级放大），要么在共享 BEV 主干上并列挂五个互不通信的任务头（多任务抢夺容量发生负迁移）。**UniAD（Unified Autonomous Driving，CVPR 2023 Best Paper）**的核心突破在于：**保留感知与预测全部五个中间任务，但废除硬截断几何框交接，改用统一的 Transformer 查询向量（Query）把全栈模块按规划需求串联成一条可微特征流水线。**

---

## 1. 全栈 Query 串联架构与张量流向

对照原论文 Figure 2，不要把它看成“从左到右一条单线管道”，而要盯紧**圆圈 `B`（稠密 BEV 特征）**、**方形实例/地图/网格 Query**以及**三角形/空心圆标出的自车专属查询（Ego-vehicle Query）**这三条并行交汇的数据流：

![UniAD 全栈架构：从多视角相机 BEV 编码到五个模块的 Query 接口连接](../assets/uniad-v2-figure2.webp)

*图源：Hu et al., UniAD ([arXiv:2212.10156v2](https://arxiv.org/pdf/2212.10156v2)，物理第 3 页 Figure 2)。蓝色 TrackFormer 与紫色 MapFormer 从共享 BEV 特征 $B$ 提取动态参与者与静态拓扑查询，汇入绿色 MotionFormer 做场景中心多模态交互预测，再分两路进入黄色 OccFormer 与红色 Planner。*

把整条前向链按输入输出张量逐级拆开（nuScenes 默认特征维度 $D = 256$）：

1. **视觉主干与 BEV 编码（Backbone）**：多相机环视图像经图像主干与 BEVFormer 编码器，汇总为以自车为中心的俯视特征图 $B \in \mathbb{R}^{H \times W \times C}$（默认 $200 \times 200 \times 256$）。注意图中灰圈 `B` 不仅喂给感知层，还直接拉了跳跃连接直通 MotionFormer、OccFormer 和 Planner，防止上游查询漏检抹掉原始空间线索。
2. **TrackFormer（检测与多目标跟踪合一，§2.1）**：维护两类查询——每帧新初始化的 `detection queries` 负责捕获新进入视野的目标，跨帧继承的 `track queries` 负责与历史帧自注意力融合以维持同一目标身份，无需不可微的匈牙利后关联滤波，最终输出 $N_a$ 个有效动态目标查询 $Q_A \in \mathbb{R}^{N_a \times D}$。**关键设计**：集合中专门包含 **1 个自车查询（图中空心三角形）**，把自车本身当作场景里的一个动态主体送入下游交互。
3. **MapFormer（稀疏全景道路查询，§2.1）**：基于 Panoptic SegFormer，将车道线、分隔带、人行横道建模为实例级 `things`，将可行驶区域建模为 `stuff`，最后一层更新后的地图查询 $Q_M \in \mathbb{R}^{N_m \times D}$ 作为键（Key）和值（Value）传向预测模块。
4. **MotionFormer（场景中心联合运动预测，§2.2 Eq. 1–3）**：在统一自车坐标系下，单次前向同时预测全部 $N_a$ 个目标的 $K=6$ 种多模态未来轨迹 $\{\hat{x}_{i,k} \in \mathbb{R}^{T \times 2}\}$（$T=12$ 步，$2\text{ Hz}$ 下覆盖 $6\text{ s}$），省去对每个目标单独旋转平移全图坐标系的重复开销。每层对运动查询 $Q$ 并行做三组注意力并拼接过 MLP：
    - **参与者间交互**：$Q_a = \text{MHCA}(\text{MHSA}(Q),\; Q_A)$；
    - **参与者—地图交互**：$Q_m = \text{MHCA}(\text{MHSA}(Q),\; Q_M)$；
    - **意图终点空间精修**：以上一层预测的轨迹终点 $\hat{\mathbf{x}}_T^{l-1}$ 为参考点，回到稠密 BEV 特征 $B$ 做可变形采样 $Q_g = \text{DeformAttn}(Q,\; \hat{\mathbf{x}}_T^{l-1},\; B)$。位置编码 $Q_{\text{pos}}$ 叠加了全局聚类锚点 $I^s$、局部意图锚点 $I^a$、当前起点 $\hat{\mathbf{x}}_0$ 与动态终点 $\hat{\mathbf{x}}_T^{l-1}$；训练期还对真值轨迹做多打靶非线性运动学平滑（Eq. 4–5）以容忍上游检测框位姿噪声。
5. **OccFormer（实例级未来占用预测，§2.3 Eq. 6–8）**：解决“目标中心轨迹没有车身轮廓、传统 RNN 稠密占用又丢掉个体身份”的两难。先将 MotionFormer 输出沿模态维最大池化得 $Q_X \in \mathbb{R}^{N_a \times D}$，拼接跟踪查询与位置编码生成时间步特征 $G^t = \text{MLP}_t([Q_A, P_A, Q_X])$；在 $1/8$ 下采样稠密场景特征 $F_{\text{ds}}^t$ 上，以占用掩码 $O_m^t$ 约束像素只向占据该格的实例特征做交叉注意力（Eq. 7），上采样解码后直接用矩阵乘法生成保留个体身份的未来 $T_o$ 步占用图：

    $$
    \hat{O}_A^t = U^t \cdot F_{\text{dec}}^t, \qquad U^t \in \mathbb{R}^{N_a \times C},\; F_{\text{dec}}^t \in \mathbb{R}^{C \times H \times W}
    $$

---

## 2. 规划头（Planner）：查询融合、梯度边界与牛顿法避障优化

红色 `Planner`（§2.4 Eq. 9–11 及官方实现 `planning_head.py`）并非只看占用图，而是汇合了四路信息并在训练期与推理期采用不同计算路径：

### 前向轨迹回归与模式池化算例

1. **构造规划查询（Plan Query）**：读取 MotionFormer 输出的自车多模态运动查询（含 $K$ 个模态）、TrackFormer 输出的自车跟踪查询，以及离散高层导航命令（左转 / 右转 / 保持直行）对应的可学习嵌入向量 `command embedding`。在模式维度上对特征做**逐通道最大池化（Max-Pooling）**融合——注意这是特征空间聚合而非“挑出概率最高的一条轨迹”：例如两个模式在两维通道上的特征为 $(1, 4)$ 与 $(3, 2)$，逐通道取最大得到 $(3, 4)$，再经线性层压成单一自车规划查询；
2. **回查 BEV 特征**：规划查询与稠密 BEV 特征 $B$ 做注意力交互（即消融表中的 `BEV Att.`），解码出未来 $6$ 步（$3\text{ s}$，$2\text{ Hz}$）的初始自车路点序列 $\hat{\tau} = \{\hat{\tau}_t \in \mathbb{R}^2\}_{t=1}^6$。

### 推理期专属的占用排斥轨迹优化（Eq. 9–11）

仅靠网络前向回归的 $\hat{\tau}$ 仍可能擦碰预测障碍物。UniAD 在**推理阶段（非训练反传路径）**将 OccFormer 输出的实例占用合并为二值未来占用栅格 $\hat{O}^t \in \{0,1\}^{H \times W}$，在多打靶候选集上利用牛顿法求解以下无约束非线性代价最小化：

$$
\tau^* = \arg\min_\tau \left[ \lambda_{\text{coord}} \|\tau - \hat{\tau}\|_2 + \lambda_{\text{obs}} \sum_{t} \sum_{(x,y) \in \mathcal{S}_t} \frac{1}{\sigma \sqrt{2\pi}} \exp\!\left(-\frac{\|\tau_t - (x,y)\|_2^2}{2\sigma^2}\right) \right]
$$

其中邻域危险占用集合 $\mathcal{S}_t = \{(x,y) \mid \|(x,y) - \tau_t\|_2 < d,\; \hat{O}_{x,y}^t = 1\}$。第一项用权重 $\lambda_{\text{coord}}$ 把轨迹拉向网络原始预测 $\hat{\tau}$，第二项用高斯排斥势场把未来各时刻的路点 $\tau_t$ 推离半径 $d$ 内所有预测被占据的网格 $(x,y)$。

### “端到端联合训练”的真实梯度边界

对照论文 §2.5、附录训练配置与固定提交源码（`40eba34`），UniAD 的梯度并非从规划损失一路无阻穿回像素：
- **两阶段冻结策略**：第一阶段（6 epochs）仅联合训练感知层（TrackFormer + MapFormer）；第二阶段（20 epochs）接入全栈五个模块联合训练，但**全程冻结图像主干网络，且第二阶段冻结 BEV 编码器**以控制多帧时序显存；
- **局部张量 `detach()` 与推理分支**：在 `planning_head.py` 中，进入规划头的自车跟踪查询执行了 `.detach()`（切断该支路向 TrackFormer 的直接反传）；而上述牛顿法占用避障优化器会将张量转为 NumPy 数组在 `not self.training` 分支中执行，完全处于反向传播计算图之外。

---

## 3. 原表消融精读：为什么碰撞率降了 $24.5\%$，L2 误差反而升高了？

打开原论文物理第 8 页 Table 10，逐行追踪规划头三项核心设计（`BEV Att.` 查询回读 BEV、`Col. Loss` 训练碰撞损失、`Occ. Optim.` 推理占用优化）在 nuScenes 验证集 $1\text{s} / 2\text{s} / 3\text{s}$ 上的真实作用：

![UniAD Table 10：规划模块三项设计消融对比](../assets/uniad-v2-table10.webp)

*图源：Hu et al., UniAD ([arXiv:2212.10156v2](https://arxiv.org/pdf/2212.10156v2)，物理第 8 页 Table 10)。L2 为相对人类记录轨迹的位置欧氏误差（单位 $\text{m}$），Col. Rate 为开环几何重叠碰撞率（单位 $\%$）。*

把四行数字放在一起算一笔清楚的账：

1. **ID 1 $\to$ ID 2（加入 `BEV Att.`）**：$3\text{ s}$ 碰撞率从 $1.64\%$ 降至 $1.58\%$（$1\text{ s}$ 从 $0.56\%$ 降至 $0.35\%$），但 $3\text{ s}$ L2 从最漂亮的 **$1.71\text{ m}$** 上升到 $1.81\text{ m}$——不看 BEV 空间特征、只顺着自车运动惯性回归最容易贴近人类平均轨迹（L2 最低），却最容易撞上障碍；
2. **ID 2 $\to$ ID 3（加入训练期 `Col. Loss`）**：同时改善两项指标，$3\text{ s}$ L2 回落至 $1.76\text{ m}$，碰撞率进一步降至 $1.39\%$；
3. **ID 3 $\to$ ID 4（开启推理期 `Occ. Optim.`）**：碰撞率在所有时刻大幅跳水——$1\text{ s}$ 从 $0.30\%$ 降至 **$0.13\%$**（相对下降 $56.7\%$），$3\text{ s}$ 从 $1.39\%$ 降至 **$1.05\%$**（相对下降 **$24.46\%$**）；与此同时，L2 误差在三个时刻全线上浮（$1\text{ s}: 0.44 \to 0.54\text{ m}$，$2\text{ s}: 1.02 \to 1.09\text{ m}$，$3\text{ s}: 1.76 \to 1.81\text{ m}$）。

这组数据直接戳破了开环评测的常见直觉：**在真实交通中，“离录像里的人类轨迹更近（更低 L2）”与“离预测障碍物更远（更低碰撞率）”经常存在直接几何冲突**。当预测占用存在边缘不确定性时，牛顿排斥势场主动把轨迹向外推开 $5\text{–}10\text{ cm}$ 以换取安全余量，自然会增大与原人类轨迹的 L2 偏差。此外，论文 Table 2 的全栈消融也证实：去掉 Motion 与 Occ 任一预测模块，规划平均碰撞率都会从 $0.430\%$ 退化至 $0.717\%$ 以上——实例级轨迹与空间级占用互为补充。

---

## 4. 失效边界与工程代价

1. **高算力与高时延代价**：五个级联 Transformer 模块外加稠密占用解码与多打靶优化带来了沉重的车端部署负担。据后续 VAD（Jiang et al., ICCV 2023, Table 1）基准实测，UniAD 在单张服务端 Tesla A100 GPU 上单帧推理耗时达 **$555.6\text{ ms}$（仅 $1.8\text{ FPS}$）**，无法不经裁剪直接满足车端 $10\text{ Hz}$（$\le 100\text{ ms}$）实时控制闭环。
2. **场景中心联合注意 $\ne$ 反事实博弈响应**：MotionFormer 让自车查询与旁车查询互做注意力，能捕捉常规协同分布；但它**并没有把“自车未来准备强行切入还是礼让”的多个候选动作分别喂进去重算旁车反应**（动作条件交互见 [046 动作条件预测](046-action-conditioned-prediction.md)）。
3. **开环代理指标与闭环表现鸿沟**：Table 7 与 Table 10 均在 nuScenes 固定日志回放（开环）下测得，`PlanningMetric` 仅检查预测路点对应车体框与日志真值占用是否几何重叠（且对真值轨迹本就重叠的异常帧做掩码屏蔽），既未经过车辆动力学控制器跟踪，旁车也不会因自车变道而加速或减速。当迁移到 CARLA 闭环基准 Bench2Drive（NeurIPS 2024, Table 3，base 训练集）时，UniAD-Base 开环 L2 虽低至 $0.73\text{ m}$，闭环全程成功率（Success Rate）仍只有 **$16.36\%$**（综合驾驶分 $45.81$），长尾大货车尺寸误判与窄路会车过度保守（原文 Supplementary Fig. 13–14）仍是主要瓶颈。

---

## 参考文献与核验锚点

- **UniAD 原文**：Yihan Hu et al., *Planning-oriented Autonomous Driving*, CVPR 2023 Best Paper, [arXiv:2212.10156v2](https://arxiv.org/pdf/2212.10156v2)（§2.1–2.5 全栈模块与 Eq. 1–11、Figure 2、Table 2 全栈模块消融、Table 7 主结果、Table 10 规划头消融、Supplementary 训练冻结配置与 Fig. 12–14）。
- **固定提交源码参考**：OpenDriveLab/UniAD commit `40eba340477e80c0339efd2d942d1205a6c8f7fe`（`uniad_e2e.py` 模块串联、`planning_head.py` 模式池化/跟踪支路 `detach`/推理占用优化分支、`planning_metrics.py` 开环碰撞几何统计）。
- **闭环与时延独立对照**：Bo Jiang et al., *VAD*, ICCV 2023, Table 1（A100 推理帧率对照）；Xiaosong Jia et al., *Bench2Drive*, NeurIPS 2024, Table 3–4（CARLA 220 路线闭环重测数据）。
- **关联章节**：[十二章导论 · 第十一章](../book/index.md#chapter-11) · [064 模块化与端到端](064-modular-end-to-end.md) · [066 BEVFormer](066-bevformer.md) · [067 VAD](067-vad.md) · [返回百篇总目录](../catalog.md)。
