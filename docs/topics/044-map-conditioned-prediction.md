# 044 地图条件预测：道路结构与地图误差

早期预测模型把高精地图的车道线、人行横道和历史轨迹统一画成一张 $400 \times 400$ 像素的彩色鸟瞰图（BEV Raster），再丢给 ResNet 卷积提取特征。这种做法立刻撞上两堵墙：第一是**分辨率与感受野死结**——像素画细了（$0.25\text{ m/px}$），$3\times 3$ 卷积核一眼只能看 $0.75\text{ m}$，看不见百米外汇流车道与红绿灯关联；像素画粗了（$1.0\text{ m/px}$），车道边缘几何全糊成马赛克。第二是**空间邻近不等于拓扑连通**——隔着中央护栏的对向车道、或者高架桥上与桥下辅路在二维平面上紧挨着，普通二维卷积核一视同仁地把它们卷在一起。

地图条件预测（Map-Conditioned Prediction）经历了从**栅格图像（Rasterized CNN）**到**矢量折线分层图（VectorNet / LaneGCN）**，再到**相对时空查询中心流式缓存（HiVT / QCNet）**的三代演进。理解这三代表示的张量结构、坐标变换与定位/鲜度失效边界，是读懂所有现代预测与端到端规划主干的基础。

## 一、从栅格图到矢量折线与有向车道拓扑图

高精地图或在线矢量化建图（见 [025 车道拓扑](025-lane-topology.md)、[038 高精地图](038-hd-map.md)、[039 无图驾驶](039-mapless-driving.md)）向预测器提供四层结构信息：**几何形状**（中心线折点曲率）、**有向拓扑连接**（前驱、后继、合法左右邻道）、**语义属性**（公交道、人行横道、停止线）与**规则绑定**（受哪组信号灯控制）。

```mermaid
flowchart LR
  A["矢量地图折线 [B, N_m, P, D_m]"] --> C["折线子图 / 四向扩张图卷积 (MapNet)"]
  B["参与者历史位移 [B, N_a, T_h, D_a]"] --> D["时序特征编码 (1D CNN / Transformer)"]
  C --> E["跨元素交互 (A2L → L2L → L2A → A2A)"]
  D --> E
  E --> F["多模态轨迹解码 [B, N_a, K, T_f, 5]"]
```

### 1. VectorNet：统一折线子图 + 全局自注意力 + 掩码节点重建
Gao 等在 VectorNet（CVPR 2020, `arXiv:2005.04259v1` 第 3.1–3.4 节）彻底抛弃栅格渲染，将连续车道样条按固定空间间距采样、将智能体轨迹按 $0.1\text{ s}$ 时间间隔采样，全部表示为有向向量节点（式 (1)）：

$$
\mathbf{v}_i = \big[\mathbf{d}_i^s,\ \mathbf{d}_i^e,\ \mathbf{a}_i,\ j\big]
$$

其中 $\mathbf{d}_i^s, \mathbf{d}_i^e \in \mathbb{R}^2$（或 $\mathbb{R}^3$）是第 $i$ 段向量的起点与终点局部坐标，$\mathbf{a}_i$ 为属性特征（时间戳、目标类别、限速或道路类型），$j$ 为所属折线 $\mathcal{P}_j$ 的整数编号。
- **局部折线子图（Polyline Subgraph，式 (2)–(3)）**：同一条折线 $\mathcal{P}_j$ 内的向量节点经 $3$ 层“共享 MLP + LayerNorm + ReLU $\to$ 折线内 MaxPooling 聚合 $\to$ 与原节点特征 Concat”提取局部几何与方向，最后再经一次 MaxPooling 得到折线级特征向量 $\mathbf{p}_j \in \mathbb{R}^D$，排成特征矩阵 `[B, N_total, D]`；
- **全局交互图与自监督补全（式 (5)–(9)）**：对 $L_2$ 归一化后的所有折线节点做全局自注意力 $\text{softmax}(\mathbf{P}_Q \mathbf{P}_K^\top)\mathbf{P}_V$；训练时随机掩盖部分地图或轨迹折线特征（仅保留该折线所有向量最小起点坐标构成的标识符嵌入 $\mathbf{p}_i^{\text{id}}$），用 Huber 损失 $\mathcal{L}_{\text{node}}$ 迫使网络靠上下文重建被掩盖的车道与轨迹，总损失 $\mathcal{L} = \mathcal{L}_{\text{traj}} + \alpha \mathcal{L}_{\text{node}}$（$\alpha = 1.0$）。

### 2. LaneGCN：四向拓扑邻接矩阵 + 沿车道扩张卷积 + 四步闭环融合
VectorNet 把整条长车道压成一个折线节点并用无向全连接交互，精细拓扑有所损失。Liang 等在 LaneGCN（ECCV 2020, `arXiv:2007.13732v1` 第 3.2–3.3 节）直接把中心线**每一小段线段**定义为车道图节点（总节点数 $N_m$，中心坐标 $\mathbf{v}_i$，形状向量 $\mathbf{v}_i^{\text{end}} - \mathbf{v}_i^{\text{start}}$），显式构造 **4 个 $N_m \times N_m$ 稀疏有向邻接矩阵** $\{\mathbf{A}_{\text{pre}}, \mathbf{A}_{\text{suc}}, \mathbf{A}_{\text{left}}, \mathbf{A}_{\text{right}}\}$，并引入沿前驱/后继链条跨 $c$ 步跳跃的**多尺度扩张车道卷积（Dilated LaneConv，式 (2) 扩展）**：

$$
\mathbf{Y} = \mathbf{X}\mathbf{W}_0 + \sum_{i \in \{\text{left}, \text{right}\}} \mathbf{A}_i \mathbf{X}\mathbf{W}_i + \sum_{c \in \{1, 2, 4, 8, \dots\}} \left(\mathbf{A}_{\text{pre}}^{(c)} \mathbf{X}\mathbf{W}_{\text{pre}, c} + \mathbf{A}_{\text{suc}}^{(c)} \mathbf{X}\mathbf{W}_{\text{suc}, c}\right)
$$

这样无需巨大二维卷积核，信息就能顺着弯曲连通的车道一次性传出数十米，且绝不会串到隔壁护栏对面的反向车道上。随后 `FusionNet` 按严格物理因果顺序串联四类空间注意力模块（式 (5)）：
1. **A2L（参与者 $\to$ 车道，半径 $7\text{ m}$）**：把当前哪些车道被慢车或停驶车堵住的实时交通状态写进车道节点；
2. **L2L（车道 $\to$ 车道，LaneGCN）**：把前方车道拥堵/占用信号沿车道拓扑向上游和邻道传播；
3. **L2A（车道 $\to$ 参与者，半径 $6\text{ m}$）**：把带有下游路况与拓扑可达性的更新后地图特征喂回给每辆车；
4. **A2A（参与者 $\to$ 参与者，半径 $100\text{ m}$）**：完成远距车辆间直接交互，送入 WTA 预测头（Smooth-$L_1$ 回归 + Max-Margin 分类损失，式 (7)–(10)）。

## 二、多智能体在线推理瓶颈：从目标中心（agent-centric）到查询中心（query-centric）流式缓存

VectorNet 与早期方法采用 **目标中心（agent-centric）归一化**：为了预测场景里 $N_a$ 辆车的未来，必须把全场地图折线和所有轨迹复制 $N_a$ 份，分别平移旋转到每辆车当前帧 $t=0$ 的局部坐标系下重跑编码器，计算量随智能体数量成倍膨胀；更致命的是，**每过 $0.1\text{ s}$ 新来一帧观测，“当前时刻 $t=0$”的车辆位置和车头朝向就变了**，哪怕滑动窗口里前 $T_h - 1$ 帧（例如 $50$ 帧中的 $49$ 帧！）历史数据完全重叠，所有历史帧与地图元素的归一化输入坐标也全部失效，被迫每帧从头全量重算。

```mermaid
flowchart TD
  A["新到达第 t 帧观测 (前 T_h-1 帧已在缓存)"] --> B["QCNet: 每个时空状态 (p_i^t, t, θ_i^t) 建自身局部极坐标傅里叶特征"]
  B --> C["注意力 Key/Value 注入相对时空位姿 r = (‖Δp‖, atan2, Δθ, Δt)"]
  C --> D["历史缓存 [A, T_h-1, D] 与地图缓存 [M, D] 免重算直接复用"]
  D --> E["仅对新帧增量做分解注意力: O(AT_h) + O(AM) + O(A²)"]
```

Zhou 等在 HiVT（CVPR 2022）与 **QCNet（CVPR 2023 第 3.2 节）**中彻底破解了这一在线推理瓶颈：
- **每个场景元素拥有自己固定的局部时空参考系**：第 $i$ 个智能体在时刻 $t$ 的自身参考系绑定在 $(\mathbf{p}_i^t, t, \theta_i^t)$，每条车道多边形绑定在其入口点与切向；所有自身几何属性（如该步速度向量、多边形内采样点）都在各自专属局部系下转为极坐标并编码为傅里叶特征，因而**与全局坐标无关，且永远不会随未来时刻推进而改变**；
- **注意力交互注入相对时空位置嵌入**：当元素 $(i, t)$ 查询元素 $(j, s)$ 时，动态计算两局部系之间的相对几何与时间差：

    $$
    \mathbf{r}_{j \to i}^{s \to t} = \Big(\|\mathbf{p}_j^s - \mathbf{p}_i^t\|_2,\ \text{atan2}\big((\mathbf{p}_j^s - \mathbf{p}_i^t)_y, (\mathbf{p}_j^s - \mathbf{p}_i^t)_x\big) - \theta_i^t,\ \theta_j^s - \theta_i^t,\ s - t\Big)
    $$

- **流式增量复用账本**：在线滑动窗口每推进一帧，静态地图特征 `[M, D]` 和过去 $T_h - 1$ 帧智能体特征完全不变直接读缓存，只需对新增的 $1$ 帧计算时间注意力 $\mathcal{O}(N_a T_h)$、车图注意力 $\mathcal{O}(N_a N_m)$ 和车车注意力 $\mathcal{O}(N_a^2)$，比非流式全窗口重算整整降低一个时间维度阶次 $T_h$。

## 三、手算算例：局部刚体归一化、弯道弧弦时差与定位错道反例

1. **局部坐标归一化与逆变换手算**：
    设某时刻目标车在世界系位于 $\mathbf{p}_0 = (100.0, 50.0)\text{ m}$，车头朝正北 $\psi_0 = +\frac{\pi}{2}\text{ rad}$（$\cos\psi_0 = 0, \sin\psi_0 = 1$）。前方停止线中心在世界系为 $\mathbf{p}_{\text{stop}} = (100.0, 70.0)\text{ m}$，右侧车道点为 $\mathbf{p}_{\text{right}} = (103.5, 70.0)\text{ m}$。代入归一化矩阵 $\tilde{\mathbf{p}} = \begin{bmatrix} 0 & 1 \\ -1 & 0 \end{bmatrix}(\mathbf{p} - \mathbf{p}_0)$：
    - $\tilde{\mathbf{p}}_{\text{stop}} = \begin{bmatrix} 0 & 1 \\ -1 & 0 \end{bmatrix}\begin{bmatrix} 0 \\ 20.0 \end{bmatrix} = (20.0,\ 0.0)\text{ m}$（局部系正前方 $20\text{ m}$）；
    - $\tilde{\mathbf{p}}_{\text{right}} = \begin{bmatrix} 0 & 1 \\ -1 & 0 \end{bmatrix}\begin{bmatrix} 3.5 \\ 20.0 \end{bmatrix} = (20.0,\ -3.5)\text{ m}$（局部系前方 $20\text{ m}$、右侧 $3.5\text{ m}$）。
    若模型在局部系下预测 $2\text{ s}$ 后车辆左转至 $\hat{\tilde{\mathbf{y}}} = (15.0, +3.5)\text{ m}$，交回世界系规划器时乘逆旋转 $\mathbf{R}(+\psi_0)\hat{\tilde{\mathbf{y}}} + \mathbf{p}_0 = (-3.5, 15.0) + (100.0, 50.0) = (96.5,\ 65.0)\text{ m}$。
2. **定位偏差触发离散车道身份跳变**：
    设两条平行车道中心线分别位于 $y_1 = 0.0\text{ m}$（直行道）和 $y_2 = 3.5\text{ m}$（右转专用道）。前车真实行驶在 $y_1 = 0.0\text{ m}$，若自车定位或外参标定存在 $\Delta y = +2.0\text{ m}$ 的横向偏差（见 [040 定位完整性](040-localization-integrity.md)），前车在地图坐标系中被投到 $y = 2.0\text{ m}$——距直行道 $2.0\text{ m}$、距右转专用道仅 $1.5\text{ m}$！硬性最近邻关联会瞬间将其划入右转专用道，导致预测轨迹拐向完全错误的路口出口。同理，若自车定位航向偏了 $\Delta\psi = 3^\circ \approx 0.0524\text{ rad}$，在前方 $60\text{ m}$ 远处就会造成 $60 \times 0.0524 = 3.14\text{ m}$ 的横向错位，整整错开一条车道。
3. **几何中心线不等于到达时刻**：
    半径 $R = 20\text{ m}$ 的四分之一圆弯道，沿中心线弧长为 $\frac{\pi}{2} \times 20 \approx 31.42\text{ m}$，首尾直线弦长仅 $20\sqrt{2} \approx 28.28\text{ m}$；以 $5\text{ m/s}$ 通过弯道耗时 $6.28\text{ s}$，比直线距离估算慢 $0.63\text{ s}$，若弯中还有礼让减速，仅靠地图几何中心线根本无法确定冲突时刻。

## 四、一手论文证据锚点

- **VectorNet（Gao 等，CVPR 2020，`arXiv:2005.04259v1`）**：第 4.2 节 Table 1 量化展示了栅格地图的感受野困境——在 Argoverse 上将渲染分辨率从 $200\times 200$ 翻倍至 $400\times 400$（固定 $3\times 3$ 卷积核与 $1\times 1$ 裁剪），由于物理感受野缩水一半，`DE@3s` 反而从 $4.96\text{ m}$ 略微退化或停滞在 $4.94\text{ m}$；换成 VectorNet 矢量图表示后，不仅精度全面超越最优 ResNet-18 栅格基线，还**削减了超过 $70\%$ 的模型参数量并降低一个数量级的 FLOPs**（第 1 节与第 4.4 节 Table 4）。
- **HiVT（Zhou 等，CVPR 2022）**：第 4.2 节 Table 3 消融证明，在 Argoverse 1 验证集上，非平移不变的场景中心点集表示 `minFDE_6` 高达 $1.89\text{ m}$（`MR = 26%`），改为平移不变相对向量后骤降至 $1.13\text{ m}$，再叠加局部旋转不变交叉注意力进一步降至 **$1.04\text{ m}$**（HiVT-128 达 **$0.96\text{ m}$**，`MR = 9%`）。
- **QCNet（Zhou 等，CVPR 2023）**：第 4.2–4.3 节 Table 1–3 在 Argoverse 2（$5\text{ s}$ 历史预测 $6\text{ s}$ 未来）上取得单模型 `b-minFDE_6 = 1.91`、集成模型 `1.78` 的榜首成绩；在包含 **$190$ 个交通参与者与 $169$ 个地图多边形**的最稠密交通场景中（NVIDIA A40 GPU 实测，Table 3），开启 Query-Centric 流式历史缓存复用将 $2$ 层编码器的在线推理耗时从 **$82 \pm 1\text{ ms}$ 直接压缩至 $13 \pm 1\text{ ms}$**（提速 **$6.3$ 倍**），证明了相对时空坐标设计在车端实时系统中的决定性工程价值。

## 五、失效边界与工程代价

1. **硬地图裁剪 vs 施工改道/违规驾驶的矛盾**：若在系统中写死“删掉一切偏离高精地图车道边界的预测候选”，一旦遇到临时施工锥桶改道借用路肩（见 [004 施工改道](004-construction.md)），或是社会车辆压双黄线违规掉头，真实危险轨迹会在预处理阶段被直接抹除。**约束自车合法行驶的地图硬边界，绝不能直接照搬为预测他车可能行为的硬过滤器**。
2. **无图（Mapless）在线矢量感知噪声传播**：切换到车端实时在线建图（如 MapTR / StreamMapNet）提供折线输入时，远距遮挡处的车道线会出现拓扑断裂、端点闪烁和帧间抖动——此时不仅 QCNet 静态地图缓存无法跨帧永久冻结（需随在线建图刷新重编码），过度依赖精确前驱后继矩阵 $\mathbf{A}_{\text{suc}}$ 的图卷积也会因断边而阻断特征传播。

---

- **对应导论章节**：[第五章 别人接下来会怎么走：预测与交互](../book/index.md#chapter-05) · [核心术语速查](../glossary.md)
- **上一篇**：[043 意图与目标：从线索到目标条件轨迹](043-intent-goals.md) · **下一篇**：[045 联合预测：共同未来与条件分解](045-joint-prediction.md) · [返回百篇总目录](../catalog.md)
