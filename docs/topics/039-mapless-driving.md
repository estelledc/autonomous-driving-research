# 039 无图驾驶与在线建图：MapTR 排列等价点集匹配损失 $\mathcal{L}_{\text{match}}$ 与导航先验边界

为了把城市领航辅助驾驶从几个测绘过的核心城市推向全国所有县城和城郊公路，系统必须在**运行时不加载预制厘米级高精地图（HD Map）**的前提下开过陌生路口——这就是行业通称的**“无图驾驶（Mapless Driving）”**。

但“无高精地图”绝不意味着“什么图都不用、脑子里也没有道路结构”：第一，乘客要去火车站，车到了陌生十字路口不知道该左转还是右转，**运行时依然必须输入米级标准导航地图（SD-Map）或转向路由指令**；第二，车端必须用环视相机当场把眼前的车道分隔线、路缘石和人行横道实时重建为供规划器消费的局部矢量化折线——即**在线矢量化高精建图（Online Vectorized HD Map Construction）**[1]。要写透这一方向，必须搞懂为什么给车道折线硬编一个固定顶点顺序会把网络训崩，完整推导 **MapTR** 的排列等价点集二分图匹配损失 $\mathcal{L}_{\text{match}}$，并看清感知射程与 SD-Map 先验融合的真实失效边界。

---

## 一、先拆清四份容易混为一谈的“图”

评判任何一套宣称“无图”的系统前，先按阶段（训练期 vs 推理期）与精度层级核对它的真实输入输出契约：

| 地图/表征类型 | 空间精度与形态 | 运行时（车端推理）角色 | 与“无图驾驶”声明的真实关系 |
|---|---|---|---|
| **离线预制高精地图（HD Map）** | $10\text{–}20\text{ cm}$，含三维车道线、停止线、信号灯绑定与精密拓扑 | **已被裁撤的运行时外部输入** | “无图”真正省掉的对象，摆脱跨城测绘与天级鲜度维护包袱 |
| **标准导航地图（SD-Map / 路由指令）** | $5\text{–}15\text{ m}$ 道路中心折线、路口转向拓扑与道路等级（如 OpenStreetMap / 商用导航图） | **运行时必需的全局任务引导** | 绝未省掉！既告诉车“下个路口右转”，又可通过交叉注意力充当超视距道路走向先验（如 SMERF / PriorMapNet [2]） |
| **车端在线矢量化局部地图** | 自车周围局部范围（如纵向 $[-30, 30]\text{ m}$、横向 $[-15, 15]\text{ m}$）的有序二维/三维点集 [1] | **感知网络实时推理输出**（或隐式潜空间查询，如 VAD [3]） | 在线当场从相机/激光生成，鲜度为零毫秒，但严格受限于当前视线与遮挡 |
| **离线真值标注地图** | 数据集（nuScenes / Argoverse 2）中由高精地图裁切出的局部矢量真值标签 | **仅在训练期充当监督信号** | 推理期不读高精地图，不代表模型训练时没用高精地图真值做监督 |

---

## 二、MapTR 在线矢量化建图：排列等价点集建模与分层匹配损失 $\mathcal{L}_{\text{match}}$

早期在线建图（如 HDMapNet）先在 BEV 网格做像素分割，再用启发式聚类和形态学骨架后处理抠出折线，耗时上百毫秒且在路口交汇处极易断裂；VectorMapNet 改用自回归逐点生成，推理慢且受起点顺序困扰 [1, §2]。**MapTR**（ICLR 2023）[1] 将在线建图彻底改造为单阶段并行集合预测（RTX 3090 上 MapTR-nano 达 **$25.1\text{ FPS}$** [1, §1]），其最核心的突破是解决了**地图几何元素的顶点排列歧义（Permutation Ambiguity）**。

### 1. 为什么强行规定单一顶点顺序会产生矛盾梯度？

把每条地图元素均匀采样为 $N_v$ 个有序二维点（典型值 $N_v = 20$）$V = [\mathbf{v}_0, \mathbf{v}_1, \dots, \mathbf{v}_{N_v - 1}]$：

- **开放折线（Polyline，如车道分隔线 `divider`、道路边界 `boundary`）**[1, §3.1 Fig. 2a]：夹在双向对开两条车道中间的一条黄实线，没有天然的“唯一起点”——从近端排到远端 $[\mathbf{v}_0, \mathbf{v}_1, \dots, \mathbf{v}_{N_v-1}]$ 与从远端倒序排回近端 $[\mathbf{v}_{N_v-1}, \dots, \mathbf{v}_1, \mathbf{v}_0]$，描绘的是**物理世界里完全同一条几何折线**！因此它拥有包含 **$2$ 种等价排列**的置换群 $\Gamma_{\text{polyline}} = \{\gamma^0, \gamma^1\}$ [1, 式 1]：

    $$\gamma^0(j) = j, \qquad \gamma^1(j) = (N_v - 1) - j, \qquad j \in \{0, \dots, N_v - 1\}$$

- **闭合多边形（Polygon，如人行横道斑马线外框 `ped_crossing`）**[1, §3.1 Fig. 2b]：$N_v$ 个顶点中**任意一个顶点都可以选作起点 $\mathbf{v}_0$**，且既可以**顺时针**绕一圈也可以**逆时针**绕一圈，几何形状丝毫不变！因此它拥有包含 **$2 N_v$ 种循环正反向等价排列**的置换群 $\Gamma_{\text{polygon}} = \{\gamma^0, \dots, \gamma^{2N_v - 1}\}$（$N_v = 20$ 时多达 **$40$ 种等价点序**！）[1, 式 2]：

    $$\gamma^{2k}(j) = (j + k) \bmod N_v, \qquad \gamma^{2k+1}(j) = \big((N_v - 1) - (j + k)\big) \bmod N_v, \qquad k \in \{0, \dots, N_v - 1\}$$

如果按传统固定点序做 $L_1$ 回归监督，模型预测出完全正确的逆序折线时，却会被损失函数当成大错特错施加强烈反向梯度，导致折线端点在训练中来回打架、扭成麻花。MapTR 将每个真值地图元素统一建模为**点集与等价置换群的二元组 $y_i = (c_i,\ V_i,\ \Gamma_i)$** [1, §3.1]。

### 2. 分层查询（Hierarchical Query）与分层二分图匹配损失 $\mathcal{L}_{\text{match}}$

```mermaid
flowchart LR
  CAM["环视多摄图像<br/>[B, N_cam, 3, H, W]"] --> BEV["2D 主干 + 视角变换<br/>BEV 特征 [B, C, H_bev, W_bev]"]
  Q["分层查询广播相加<br/>实例查询 [N, 1, C] + 点查询 [1, N_v, C]<br/>→ 联合查询 [B, N, N_v, C]"] --> DEC["Map Decoder<br/>层内实例/点自注意力<br/>+ BEV 可变形交叉注意力"]
  BEV --> DEC
  DEC --> OUT["并行输出 N 个地图元素<br/>类别概率 p̂: [B, N, K_cls]<br/>点集坐标 V̂: [B, N, N_v, 2]"]
  OUT --> MATCH["分层匹配与监督 (仅训练期)<br/>1. 匈牙利实例级最优匹配 π̂<br/>2. 置换群 Γ 内点级最优排列 γ̂_i<br/>3. L_cls + L_p2p + L_dir"]
```

网络预定义 $N$ 个实例级查询 $\mathbf{q}_{\text{ins}} \in \mathbb{R}^{N \times C}$（如 $N = 50$，大于单帧最大地图元素数）和 $N_v$ 个共享点级查询 $\mathbf{q}_{\text{pts}} \in \mathbb{R}^{N_v \times C}$，通过广播相加构造分层查询张量 $\mathbf{q} = \mathbf{q}_{\text{ins}} + \mathbf{q}_{\text{pts}} \in \mathbb{R}^{N \times N_v \times C}$ [1, 2]，经 Decoder 一次性并行输出 $N$ 个预测元素 $\hat{Y} = \{\hat{y}_i = (\hat{\mathbf{p}}_i,\ \hat{V}_i)\}_{i=0}^{N-1}$（真值集不足 $N$ 个用空类 $\varnothing$ 补齐）。

训练时分两层执行最优匹配 [1, §3.2 式 3–5]：

1. **实例级匈牙利二分图匹配（Instance-level Matching）**：在 $N$ 个元素的所有排列 $\Pi_N$ 中搜索总实例匹配代价最小的双射 $\hat{\pi} \in \Pi_N$，单对实例匹配代价同时考量类别 Focal 代价与**遍历该真值所有等价点序后的最小曼哈顿（$L_1$）几何距离**：

    $$\hat{\pi} = \arg\min_{\pi \in \Pi_N} \sum_{i=0}^{N-1} \mathcal{L}_{\text{match}}\big(\hat{y}_{\pi(i)},\ y_i\big)$$

    $$\mathcal{L}_{\text{match}}\big(\hat{y}_{\pi(i)},\ y_i\big) = \mathcal{L}_{\text{Focal}}\big(\hat{\mathbf{p}}_{\pi(i)},\ c_i\big) + \min_{\gamma \in \Gamma_i} \sum_{j=0}^{N_v - 1} D_{\text{Manhattan}}\Big(\hat{\mathbf{v}}_{\pi(i), j},\ \mathbf{v}_{i, \gamma(j)}\Big)$$

2. **点级最优等价排列锁定（Point-level Matching）**：对每个匹配上非空真值（$c_i \neq \varnothing$）的正样本实例，从其等价置换群 $\Gamma_i$ 中选出几何距离最小的那一种排列 $\hat{\gamma}_i$ [1, 式 5]：

    $$\hat{\gamma}_i = \arg\min_{\gamma \in \Gamma_i} \sum_{j=0}^{N_v - 1} \left\| \hat{\mathbf{v}}_{\hat{\pi}(i), j} - \mathbf{v}_{i, \gamma(j)} \right\|_1$$

3. **三项联合训练损失（分类 + 逐点位置 + 边方向余弦损失）**[1, §3.3 式 6–9]：仅监督顶点坐标容易在折线局部产生锯齿抖动，因此 MapTR 在逐点曼哈顿损失 $\mathcal{L}_{\text{p2p}}$ 之外，显式计算相邻顶点连成的有向边向量 $\hat{\mathbf{e}}_{\hat{\pi}(i), j} = \hat{\mathbf{v}}_{\hat{\pi}(i), j+1} - \hat{\mathbf{v}}_{\hat{\pi}(i), j}$ 与真值边 $\mathbf{e}_{i, \hat{\gamma}_i(j)}$ 的余弦相似度，联合优化总损失：

    $$\mathcal{L} = \lambda \mathcal{L}_{\text{cls}} + \alpha \mathcal{L}_{\text{p2p}} + \beta \mathcal{L}_{\text{dir}}, \qquad \mathcal{L}_{\text{dir}} = -\sum_{i=0}^{N-1} \mathbb{I}_{\{c_i \neq \varnothing\}} \sum_{j=0}^{N_v - 1} \frac{\hat{\mathbf{e}}_{\hat{\pi}(i), j} \cdot \mathbf{e}_{i, \hat{\gamma}_i(j)}}{\|\hat{\mathbf{e}}_{\hat{\pi}(i), j}\|_2 \, \|\mathbf{e}_{i, \hat{\gamma}_i(j)}\|_2}$$

---

## 三、不跳步算例：固定点序惩罚 $16.0\text{ m}$ vs 等价排列匹配 $0.4\text{ m}$，以及前瞻射程缺口

### 算例 1：一条 $4$ 顶点车道分隔线的等价排列匹配手算

设自车前方有一条真值纵向分隔折线（采样 $N_v = 4$ 个点），真值标注按由近及远存储为：

$$V = \big[(10.0, 2.0),\ (14.0, 2.0),\ (18.0, 2.0),\ (22.0, 2.0)\big]\text{ m}$$

网络某查询准确看清了这条线，只是内部查询按由远及近的相反顺序输出了预测点集（仅含 $\pm 0.1\text{ m}$ 微小测量噪声）：

$$\hat{V} = \big[(22.1, 2.0),\ (17.9, 2.0),\ (14.1, 2.0),\ (9.9, 2.0)\big]\text{ m}$$

对比固定顺序监督与 MapTR 置换群 $\Gamma_{\text{polyline}} = \{\gamma^0, \gamma^1\}$ 监督的点级曼哈顿（$L_1$）损失：

1. **按固定正序 $\gamma^0 = [0, 1, 2, 3]$ 硬配对**：

    $$D(\gamma^0) = |22.1 - 10.0| + |17.9 - 14.0| + |14.1 - 18.0| + |9.9 - 22.0| = 12.1 + 3.9 + 3.9 + 12.1 = \mathbf{32.0\text{ m}}$$

    （平均每点被罚 $8.0\text{ m}$ 巨额梯度，强迫首尾四个点在空间里交叉对穿翻转，直接把中间过渡帧折线扯碎！）
2. **遍历逆序等价排列 $\gamma^1 = [3, 2, 1, 0]$**：

    $$D(\gamma^1) = |22.1 - 22.0| + |17.9 - 18.0| + |14.1 - 14.0| + |9.9 - 10.0| = 0.1 + 0.1 + 0.1 + 0.1 = \mathbf{0.4\text{ m}}$$

3. **取 $\min\big(D(\gamma^0), D(\gamma^1)\big) = \min(32.0,\ 0.4) = \mathbf{0.4\text{ m}}$**，锁定 $\hat{\gamma} = \gamma^1$，梯度精准指向消除那 $\pm 0.1\text{ m}$ 的真实定位微差，彻底根除了起点顺序歧义。

### 算例 2：在线建图射程（$30\text{ m}$）与高速规划时域（$100\text{ m}$）及延迟错位账本

标准在线建图基准（如 MapTR 在 nuScenes 上的标准评测框）感知范围为自车前后 **$[-30.0,\ +30.0]\text{ m}$**、左右 $[-15.0,\ +15.0]\text{ m}$。把这个范围放进城快或高速实车算两笔硬账：

1. **前瞻时域缺口**：当自车以 $72\text{ km/h}$（$v = 20.0\text{ m/s}$）巡航、下游轨迹规划器需要向前滚动规划 $T_{\text{plan}} = 5.0\text{ s}$ 时，候选轨迹总长度达 $20.0 \times 5.0 = \mathbf{100.0\text{ m}}$！单靠 $\pm 30\text{ m}$ 在线建图只够覆盖前 **$1.5\text{ s}$** 的路面，后 $70.0\text{ m}$（$3.5\text{ s}$）完全处于在线局部图边界之外。工程上必须将纵向建图范围拉长至 $80\text{–}120\text{ m}$（配合前视长焦相机），并融合 SD-Map 导航道路曲率作为远场引导。
2. **$100\text{ ms}$ 推理时延下的自车坐标过期错位**：同样在 $v = 20.0\text{ m/s}$、横摆角速度 $\omega = 0.15\text{ rad/s}$ 过弯时，若在线建图从相机曝光 $t_0$ 到输出矢量折线送抵规划器 $t_1$ 耗时 $\Delta t = 100\text{ ms}$，期间自车已前移 $2.00\text{ m}$ 并转过 $0.015\text{ rad}$（$0.86^\circ$）。若规划器未按时间戳把折线从 $t_0$ 车体系刚体变换到 $t_1$ 当前车体系，直接当成当前车身坐标使用，$30\text{ m}$ 前方的弯道边界将出现纵向 $2.0\text{ m}$、横向 $30 \times 0.015 = \mathbf{0.45\text{ m}}$ 的陈旧错位（见 [016 时间同步](016-time-sync.md)）。

---

## 四、SD-Map 导航先验融合与真实失效边界

为弥补纯视觉在超大十字路口与遮挡下的视野局限，新一代轻图架构（如 **SMERF**、**P-MapNet** 及馆藏 **PriorMapNet** [2, §2.2]）将米级标准导航地图（SD-Map）编码为折线 Token，与环视 BEV 特征做 Transformer 交叉注意力融合，并用长时序流式记忆（如 **StreamMapNet** 传递历史 BEV 与历史查询）维持连续性。但工程落地必须严防三大边界：

1. **SD-Map 导航图自身偏移与主辅路错绑的“先验毒害”**：商用导航 SD-Map 存在 $5\text{–}15\text{ m}$ 几何偏移，且在高架桥旁主辅路并行的复杂立交口，手机级 GNSS 经常把车错绑到一墙之隔的辅路上。如果交叉注意力网络在训练中学会了“偷懒照抄 SD-Map 走向”，一旦运行时 SD-Map 错绑到了右转辅道，模型甚至可能无视眼前明明封闭的混凝土物理护栏，在护栏上凭空脑补出一个虚假的右转开口！因此**现场物理路缘与护栏几何感知必须对导航拓扑先验拥有否决权**。
2. **恶劣天气标线淹没与无标线城乡混行路**：大雪覆盖路面、暴雨夜晚镜面反光或刚铺完沥青尚未画线的改扩建路段，地面车道分隔线（`divider`）在物理上根本不可见，此时在线建图只能退化为依靠路缘石、护栏与前车历史行驶轨迹流（Track-as-Lane）推断虚拟通行走廊。
3. **重度遮挡下的路口对岸连接幻觉**：双向十车道的超宽十字路口跨度超 $60\text{ m}$，若左前方并排停着两辆公交车完全挡住对面错位出口车道的入口（一侧 $4$ 车道变对岸 $3$ 车道），单帧甚至短时记忆的在线建图输出的连接线本质上是高不确定性猜测，下游规划通过路口中心时必须保留横向修正裕量随视野打开动态重规划。

---

## 参考来源

- **[1]** Bencheng Liao et al., *MapTR: Structured Modeling and Learning for Online Vectorized HD Map Construction*, ICLR 2023（馆藏 `[130]`，§3.1 式 1–2 折线与多边形排列等价点集建模、§3.2 式 3–5 分层匈牙利二分图匹配代价、§3.3 式 6–9 分类/逐点曼哈顿/边余弦方向损失及 $25.1\text{ FPS}$ 实时架构）。
- **[2]** Romain Loiseau / PriorMapNet Authors (Wang et al.), *PriorMapNet: Enhancing Online Vectorized HD Map Construction with Priors*, 2024（馆藏 `[265]`，§2.2 SD-Map 导航拓扑先验融合 SMERF / P-MapNet 综述与位置结构先验查询初始化）。
- **[3]** Bo Jiang et al., *VAD: Vectorized Scene Representation for Efficient Autonomous Driving*, ICCV 2023（矢量化场景地图查询与规划约束耦合接口，详见 [067 VAD 专题](067-vad.md)）。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [016 时间同步](016-time-sync.md) · [025 车道与道路拓扑](025-lane-topology.md) · [038 高精地图](038-hd-map.md) · [067 VAD 矢量化端到端](067-vad.md) · [返回专题总目录](../catalog.md)
