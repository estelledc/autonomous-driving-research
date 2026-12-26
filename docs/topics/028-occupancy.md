# 028 Occupancy 三维占据网络：体素分辨率显存账本、三态物理语义与 Lovász-Softmax 损失

前方车道上横着一根台风吹断的树枝，旁边停着一辆吊臂向前斜伸出 $3\text{ m}$ 的工程抢险车。面对这两类障碍物，传统三维边界框检测器（3D Bounding Box）会同时撞上两堵墙：**第一是类别封闭墙**——训练类别表里只有 `car / truck / pedestrian / traffic_cone`，不认识“断树枝”或“异形水泥块”就可能直接漏检；**第二是长方体几何墙**——斜伸在半空的吊臂如果用大长方体包住，吊臂下方原本可安全观察或通行的空间全被填死；如果框只包住底盘车体，伸出来的金属吊臂就会被削掉，造成致命漏防。

**三维占据预测（3D Occupancy Prediction）**把感知提问从“这里有个什么类别的盒子”改写为**“自车周围每一小块三维立方体体素（Voxel）此刻是否被实体占据、属于什么语义”** [1, 2, 3]。先不管它叫什么名字，只要那块空间有实体占着，车就不能撞上去。要写实这套表征，必须算清体素分辨率随三次方爆炸的显存与感知距离折中、严格区分“自由 / 占据 / 未知”三种物理状态，并推演应对极端类别失衡的联合损失函数。

---

## 一、体素网格分辨率、感知距离与显存开销的三次方折中

将自车周围的三维米制空间 $[X_{\min}, X_{\max}] \times [Y_{\min}, Y_{\max}] \times [Z_{\min}, Z_{\max}]$ 按边长 $\Delta v$ 切分为均匀体素网格 $W_v \times H_v \times D_v$，网络最终输出语义占据张量 $\hat{O} \in [0, 1]^{B \times |\mathcal{C}| \times W_v \times H_v \times D_v}$（其中 $|\mathcal{C}|$ 包含各个前景/背景语义类、开放世界通用障碍物类 `General Object (GO)` 以及 `free` 空闲类 [1, §3.1]）。

三维稠密体素最残酷的工程约束是：**在相同感知范围下，体素边长缩小一半（$\Delta v \to \Delta v / 2$），体素总数与稠密 3D 卷积的计算量/显存占用严格膨胀 $2^3 = 8$ 倍。** 对照馆藏两大权威环视基准 **Occ3D-nuScenes** [1, §3.2 Table 1] 与 **OpenOccupancy（nuScenes-Occupancy）**[2, §3.3] 的真实配置账本：

| 基准 / 配置方案 | 空间感知范围 ($X \times Y \times Z$, $\text{m}$) | 体素边长 $\Delta v$ | 三维网格维度 ($W_v \times H_v \times D_v$) | 总体素数 $N_{\text{vox}}$ | 单层 $C=64$ 通道 FP16 特征张量显存 |
|---|---|---:|---|---:|---:|
| **Occ3D-nuScenes** [1] | $[-40, 40] \times [-40, 40] \times [-1, 5.4]$ | **$0.40\text{ m}$** | $200 \times 200 \times 16$ | $640{,}000$ | **$78.1\text{ MiB}$** |
| **同范围加密一倍** | $[-40, 40] \times [-40, 40] \times [-1, 5.4]$ | **$0.20\text{ m}$** | $400 \times 400 \times 32$ | $5{,}120{,}000$ | **$625.0\text{ MiB}$**（$8\times$） |
| **OpenOccupancy** [2] | $[-51.2, 51.2] \times [-51.2, 51.2] \times [-3, 5]$ | **$0.20\text{ m}$** | $512 \times 512 \times 40$ | $10{,}485{,}760$ | **$1280.0\text{ MiB} = 1.25\text{ GiB}$**（$16.4\times$） |

手算核对最后一列显存（以单样本 $B=1$、特征通道 $C=64$、半精度浮点 `FP16 = 2 Bytes` 计）：

- $0.40\text{ m}$ 配置：$640{,}000 \times 64 \times 2\text{ B} = 81{,}920{,}000\text{ B} \div 1024^2 = 78.125\text{ MiB}$；
- $0.20\text{ m}$ OpenOccupancy 配置：$10{,}485{,}760 \times 64 \times 2\text{ B} = 1{,}342{,}177{,}280\text{ B} \div 1024^3 = \mathbf{1.25\text{ GiB}}$！

注意这 **$1.25\text{ GiB}$ 仅仅是网络中单个三维特征张量静态存放的体积**，一旦堆叠多层 3D 卷积 U-Net（如 SurroundOcc 多尺度 3D 反卷积 [3, §3.4]）并保留训练期反向传播激活值或部署在车端有限带宽 SoC 上，稠密 $0.20\text{ m}$ 网格若覆盖到高速公路所需的 $100\text{ m}$ 前瞻距离，显存与时延会直接失控；但若退回 $0.40\text{ m}$ 粗粒度，直径 $0.10\text{ m}$ 的路边细立柱、铁丝网或 $0.15\text{ m}$ 高的路缘台阶又会被粗体素抹平或过度膨胀成 $0.40\text{ m}$ 的厚墙。

为破解这一矛盾，工程与学术界演化出三条降本路径：
1. **三正交平面分解（TPVFormer）** 或 **高度折入通道（FlashOCC）**：用三个二维正交平面（$XY, XZ, YZ$）或二维 BEV 通道重塑近似三维体素，避开昂贵 3D 卷积；
2. **由粗到细稀疏 Token 选择（如 Occ3D 的 CTF-Occ）**[1, §5 Fig. 5]：利用三维户外场景超过 $90\%$ 体素都是空气的稀疏本质，在金字塔每一层先用轻量二分类器筛出排名前 $K$ 的非空与高不确定性前景体素 Token，仅对这些稀疏体素做多视角可变形交叉注意力细化；
3. **近细远粗（或柱坐标/极坐标网格）**：在自车近场 $\pm 20\text{ m}$ 泊车与城区博弈区保持 $0.10\text{–}0.20\text{ m}$ 高分辨率，远场切换为大尺度体素或与长距 3D 目标框双流并行。

---

## 二、自由（Free）、占据（Occupied）与未知（Unobserved）的三态物理边界

无论在经典概率机器人建图（如基于八叉树的 **OctoMap** [4]）还是现代视觉占据基准 **Occ3D** [1, §3.1 & §3.3.2] 中，三维空间绝不是只有 `{0: 没东西, 1: 有东西}` 的二值布尔网格，而必须严格拆分为**三种证据状态**。

以一束从传感器原点 $\mathbf{o}$ 发出、在前方 $10.0\text{ m}$ 处击中不透明货车尾门并返回的测距射线为例：

```mermaid
flowchart LR
  O["传感器原点 o<br/>(0m)"] -->|"射线穿透路径 (0~10m)<br/>状态: Free (已确认空闲)"| S["击中货车尾门表面 (10m)<br/>状态: Occupied (已确认占据)"]
  S -. "视线被挡阴影区 (>10m)<br/>状态: Unobserved / Unknown (未知, 绝非空闲!)" .-> U["货车后方盲区"]
```

1. **经典概率占据更新（对数几率 Log-Odds）**[4]：OctoMap 为每个体素 $n$ 维护占据概率 $P(n)$ 的对数几率 $L(n) = \ln\frac{P(n)}{1 - P(n)}$（初始完全未知时先验 $P_0 = 0.5 \implies L_0 = 0$）。每当一帧新测量 $z_t$ 到来，沿射线穿透路径上的体素累加上负增量 $l_{\text{free}} < 0$，终点命中体素累加上正增量 $l_{\text{occ}} > 0$，而被遮挡后方体素完全不被访问、保持 $L = 0$（未知）：

    $$L(n \mid z_{1:t}) = \operatorname{clip}\Big(L(n \mid z_{1:t-1}) + L(n \mid z_t),\ L_{\min},\ L_{\max}\Big)$$

    上下界截断 $[L_{\min}, L_{\max}]$ 保证了当原本停着的车开走后，后续穿透射线只需有限次更新就能迅速将旧占据体素翻转回 `Free`，避免永久残留鬼影。
2. **现代视觉占据真值构建与相机可见性掩码（Visibility Mask）**[1, §3.3 Fig. 2–3; 3, §4 Fig. 4]：单帧激光雷达点云非常稀疏，直接体素化会让车顶和路面上布满漏扫空洞。Occ3D 与 SurroundOcc 的离线自动真值管线必须先**将动态目标（变换回各自 3D 框局部系）与静态背景（变换到全局世界系）分离做整段序列多帧点云拼接**，再用 VDBFusion（TSDF）或泊松表面重建（Poisson Reconstruction）构网填洞生成稠密体素，最后从当前帧激光与相机光心发射光线投射（Ray Casting）生成**相机可见性掩码 $M_{\text{cam}} \in \{0, 1\}^{W_v \times H_v \times D_v}$** [1, §3.3.2 Fig. 3a]。
    - 在 Occ3D 评测协议中，指标仅在 $M_{\text{cam}} = 1$ 的当前帧可见体素上计算：因为纯视觉网络若对完全被水泥墙挡住的墙后区域画出了一辆车，那是依赖先验分布的“场景补全猜测（Hallucination）”，而非当前传感器真正观测到的事实；规划器绝不能把模型脑补的“墙后为 Free”当成无需减速的物理实证（见 [001 遮挡行人](001-occlusion.md)）。

---

## 三、极端类别失衡与 Lovász-Softmax + 加权交叉熵损失推演

在 $200 \times 200 \times 16 = 640{,}000$ 个三维体素中，通常 **$>90\%$ 的体素都是 `free`（空气）**，剩下的占据体素里绝大部分又是路面、建筑和植被，而真正决定生死的细小障碍物（如施工锥桶 `traffic_cone`、自行车 `bicycle` 或掉落异物 `GO`）在一帧里往往只占 **$5\text{–}30$ 个体素（占比不足 $0.005\%$）**！

### 1. 为什么普通交叉熵准确率 $99.9\%$ 时，小障碍物 IoU 依然是 $0$？

设某局部切片含 $1000$ 个可见体素，其中 $990$ 个真值为 `free`（类 0），$10$ 个真值为 `traffic_cone`（类 1）。若一个偷懒模型对全部 $1000$ 个体素都输出 $p(\text{free}) = 0.99,\ p(\text{cone}) = 0.01$：
- 总体素分类准确率高达 **$990 / 1000 = 99.0\%$**，全局平均交叉熵损失极低（仅 $\approx 0.056$）；
- 但按 `argmax` 判定，锥桶类的预测正例 $\text{TP} = 0,\ \text{FP} = 0,\ \text{FN} = 10$，其体素交并比 **$\text{IoU}_{\text{cone}} = \frac{0}{0 + 0 + 10} = 0.0\%$**——车辆对眼前的锥桶完全失明！

### 2. 加权交叉熵 + Lovász-Softmax 联合损失公式

为直接对齐评测目标 **mIoU**（各类别体素交并比均值）并拯救稀有小体积类，主流三维占据网络（如 OpenOccupancy [2]、SurroundOcc [3]、TPVFormer 与 OccWorld）普遍采用**类别逆频率加权交叉熵（$\mathcal{L}_{\text{WCE}}$）**与 **Lovász-Softmax 损失（$\mathcal{L}_{\text{Lovász}}$）**[5] 联合监督：

$$\mathcal{L}_{\text{occ}} = \mathcal{L}_{\text{WCE}} + \lambda_{\text{ls}} \mathcal{L}_{\text{Lovász}}$$

1. **逆频率加权交叉熵**：设第 $c$ 类在训练集中的体素频率为 $f_c$，赋予类别权重 $\alpha_c = 1 / \sqrt{f_c}$（或逆对数频率），对 $N_{\text{vis}}$ 个有效可见体素计算：

    $$\mathcal{L}_{\text{WCE}} = -\frac{1}{N_{\text{vis}}} \sum_{i=1}^{N_{\text{vis}}} \alpha_{y_i} \ln p_i(y_i)$$

2. **Lovász-Softmax 损失（离散 Jaccard / IoU 损失的凸次模连续延拓）**[5]：
    对类别 $c \in \mathcal{C}$，离散误判集合上的非重合度（$1 - \text{IoU}_c$）定义为集合函数 $\Delta_{J_c}(\mathcal{M}_c) = 1 - \frac{| \{y=c\} \setminus \mathcal{M}_c |}{| \{y=c\} \cup \mathcal{M}_c |}$（其中 $\mathcal{M}_c$ 为类别 $c$ 上预测错误的体素集合），该函数不可微。Berman 等人先构造每个体素 $i$ 在类别 $c$ 上的连续概率裕量误差 $m_i(c) \in [0, 1]$：

    $$m_i(c) = \begin{cases} 1 - p_i(c), & \text{若真值 } y_i = c \\ p_i(c), & \text{若真值 } y_i \neq c \end{cases}$$

    再将误差向量 $\mathbf{m}(c)$ 按从大到小排序为 $m_{\pi_1}(c) \ge m_{\pi_2}(c) \ge \dots \ge m_{\pi_N}(c)$，利用次模函数（Submodular Function）的 **Lovász 延拓**给出精确可微代理：

    $$\mathcal{L}_{\text{Lovász}} = \frac{1}{|\mathcal{C}|} \sum_{c \in \mathcal{C}} \sum_{k=1}^{N_{\text{vis}}} m_{\pi_k}(c) \cdot g_k(c), \qquad g_k(c) = \Delta_{J_c}\big(\{\pi_1, \dots, \pi_k\}\big) - \Delta_{J_c}\big(\{\pi_1, \dots, \pi_{k-1}\}\big)$$

### 3. 最小三体素 Lovász-Softmax 手算算例

设仅考察 $N_{\text{vis}} = 3$ 个体素上的“锥桶类 $c$”，真值为 $\mathbf{y} = [c,\ \text{free},\ \text{free}]$（仅体素 1 是锥桶），模型当前预测为锥桶类的 Softmax 概率为 $\mathbf{p}(c) = [0.60,\ 0.70,\ 0.10]$（体素 2 发生了高置信度误报）：

1. **逐体素计算误差向量 $\mathbf{m}(c)$**：
    - 体素 1（$y_1 = c$）：$m_1 = 1 - 0.60 = 0.40$；
    - 体素 2（$y_2 \neq c$）：$m_2 = 0.70$；
    - 体素 3（$y_3 \neq c$）：$m_3 = 0.10$。
2. **降序排列误差得 $\pi = (2, 1, 3)$**，即 $(m_2, m_1, m_3) = (0.70,\ 0.40,\ 0.10)$，逐步计算累积错判集上的离散 Jaccard 损失 $\Delta_{J_c}$ 与差分梯度权重 $g_k$（已知真值正例集 $\mathcal{G} = \{1\}$，$|\mathcal{G}| = 1$）：
    - $k=1$，错判集 $S_1 = \{2\}$（假阳性 $+1$）：交集 $|\mathcal{G} \setminus S_1| = |\{1\}| = 1$，并集 $|\mathcal{G} \cup S_1| = |\{1, 2\}| = 2 \implies \Delta_{J_c}(S_1) = 1 - \frac{1}{2} = 0.50 \implies g_1 = 0.50 - 0 = \mathbf{0.50}$；
    - $k=2$，错判集 $S_2 = \{2, 1\}$（假阳性 $+1$ 且唯一真锥桶漏检）：交集 $|\mathcal{G} \setminus S_2| = |\varnothing| = 0$，并集 $|\{1, 2\}| = 2 \implies \Delta_{J_c}(S_2) = 1 - \frac{0}{2} = 1.00 \implies g_2 = 1.00 - 0.50 = \mathbf{0.50}$；
    - $k=3$，错判集 $S_3 = \{2, 1, 3\}$：交集 $0$，并集 $|\{1, 2, 3\}| = 3 \implies \Delta_{J_c}(S_3) = 1 - \frac{0}{3} = 1.00 \implies g_3 = 1.00 - 1.00 = \mathbf{0.00}$。
3. **加权求和得该类 Lovász 损失**：

    $$\mathcal{L}_{\text{Lovász}, c} = m_2 g_1 + m_1 g_2 + m_3 g_3 = 0.70 \times 0.50 + 0.40 \times 0.50 + 0.10 \times 0.00 = \mathbf{0.55}$$

    注意看梯度权重 $g_k$：由于真值锥桶总数只有 $1$ 个，体素 1 和体素 2 各自拿到了高达 **$0.50$ 的一阶梯度权重**（不随背景空气体素增加到几十万个而被 $1/N_{\text{vis}}$ 稀释为零！），直接把优化力集中在压低假阳性体素 2 与拉高真锥桶体素 1 上。

---

## 四、失效边界与工程权衡

1. **占据网格不能完全替代目标检测与跟踪（缺乏实例 ID 与刚体速度）**：标准三维语义占据只回答“体素 $(i,j,k)$ 此刻有辆车”，却没有切分“相邻 $80$ 个车类体素究竟属于一辆加长卡车，还是紧挨着的两辆小轿车”，更没有直接给出运动速度向量。因此实车架构要么采用**“3D 检测跟踪管动态刚体交通参与者 + Occupancy 管静态环境与通用异形障碍物（GO）”**的双塔互补分工，要么升级为联合预测实例 ID 与体素运动场的全景/4D 占据网络（如 Panoptic-FlashOCC / Cam4DOcc，并衔接下一篇 [029 场景流](029-scene-flow.md)）。
2. **相邻体素高度空间相关，单格占用概率 $\neq$ 整车碰撞概率**：一辆车同时覆盖几十个相邻体素，它们的预测误差高度正相关。下游风险评估绝不能把自车扫掠包络覆盖的 $K$ 个体素的空闲概率 $(1 - p_k)$ 当作独立事件连乘 $\prod_{k=1}^K (1 - p_k)$——否则哪怕每个空气体素只有 $p_k = 0.01$ 的微弱底噪，连乘 $200$ 个体素后算出的虚假碰撞概率也会高达 $1 - 0.99^{200} \approx 86.6\%$，导致寸步难行。
3. **地面与可通行坡道的几何分离**：轮胎赖以支撑的沥青路面本身也是被实体占据的体素（语义类为 `driveable_surface`）。若下游只读取无语义的二值几何占用 `occupied` 而不结合语义标签或局部地面法向高度场滤除支撑路面，任何轻微上坡都会在自车前方水平切面上表现为一堵实心占据墙。

---

## 参考来源

- **[1]** Xiaoyu Tian et al., *Occ3D: A Large-Scale 3D Occupancy Prediction Benchmark for Autonomous Driving*, NeurIPS 2023（馆藏 `[371]`，§3.1–3.3 任务三态定义、$0.4\text{ m}$ 网格与动静分离自动真值管线、射线可见性掩码，§5 CTF-Occ 稀疏不确定体素选择）。
- **[2]** Xiaofeng Wang et al., *OpenOccupancy: A Large Scale Benchmark for Surrounding Semantic Occupancy Perception*, ICCV 2023（馆藏 `[060]`，§3.3 $0.2\text{ m}$ 高分辨率 $40\times 512\times 512$ 评测协议与 AAP 稠密标注管线）。
- **[3]** Yi Wei et al., *SurroundOcc: Multi-Camera 3D Occupancy Prediction for Autonomous Driving*, ICCV 2023（馆藏 `[063]`，§3 2D-3D 空间交叉注意力与多尺度 3D 反卷积监督、§4 泊松网格重建真值生成）。
- **[4]** Armin Hornung et al., *OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees*, Autonomous Robots 2013（三维八叉树对数几率概率更新与占据/空闲/未知三态区分）。
- **[5]** Maxim Berman, Amal Rannen Triki, Matthew B. Blaschko, *The Lovász-Softmax Loss: A Tractable Surrogate for the Optimization of the Intersection-over-Union Measure in Neural Networks*, CVPR 2018（次模 Jaccard 延拓损失推导）。

关联阅读：[主书第 4 章](../book/index.md#chapter-04) · [001 遮挡行人](001-occlusion.md) · [022 三维目标检测](022-detection-3d.md) · [026 BEV 鸟瞰表征](026-bev.md) · [029 场景流](029-scene-flow.md) · [返回专题总目录](../catalog.md)
