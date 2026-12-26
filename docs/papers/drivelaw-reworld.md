# DriveLaW 与 ReWorld：把视频世界模型的内部潜特征真正练成规划状态

用视频生成式世界模型辅助端到端驾驶时，常常遇到一个尴尬现象：**世界模型已经能画出相当逼真的未来道路视频，可接在后面的轨迹规划器还是会开出擦碰障碍物的坏路线。**

问题出在“想象未来”与“决定动作”怎么连接、以及连接处的中间特征受过什么训练。小米汽车与华中科技大学、复旦大学等团队先后发表的两篇工作把这条技术链走成了上下半场：

- **上半场 DriveLaW**（CVPR 2026，[arXiv:2512.23421](https://arxiv.org/abs/2512.23421)）：把过去“视频生成头与规划头并排挂在骨干后面各干各的（并联）”，改造成**串联式世界—动作模型（Chained World-Action Model, WAM）**——直接把视频扩散模型在**第 $1$ 步去噪前向**中产生的各层中间特征缓存下来喂给扩散规划器，规划时根本不用等完整未来视频解码出来。
- **下半场 ReWorld**（[arXiv:2606.27504v2](https://arxiv.org/abs/2606.27504v2)）：不改 DriveLaW 的推理架构，专门治理串联通路上的**三大表示瓶颈**——给视频网络中间层加上未来流目标深度监督、强迫动作网络在交叉注意力之后留住刚读到的世界特征、再用仿真器筛出“几何紧贴专家但评分极低”的难负样本把危险近邻轨迹推开。

前置基础可对照 [基础对读中的 World Models](../foundations/foundations-to-frontiers.md)、[070 世界模型](../topics/070-world-models.md)、[模型基础里的注意力与梯度](../foundations/models-and-papers.md) 及 [003 评测循环](../topics/003-evaluation-loops.md)。

---

## 1. 上半场 DriveLaW：串联潜空间接口与单步特征缓存

### 1.1 为什么“并联”不够好，而“先生成完视频再规划”又太慢？

早期驾驶世界模型（如 Epona 等）多采用并联双头：同一个编码特征既要应付像素级高频纹理生成，又要应付低维几何轨迹规划，两边梯度在共享层里互相拉扯；而如果先用扩散模型跑完几十步去噪生成未来视频、再喂给感知规划栈，数秒级延迟直接判了车端部署死刑。

DriveLaW 由 **2B 参数的 `DriveLaW-Video`**（基于 LTX-Video 因果时空 VAE 与 Video DiT）与 **133M 参数的 `DriveLaW-Act`**（基于流匹配的 Action DiT）串联组成（DriveLaW §3.3–3.4）：

1. **视频侧高频掩码噪声重注入（Noise Reinjection）**：为兼顾大压缩比与高速行驶时的远处车道线/车辆边缘清晰度，`DriveLaW-Video` 在视频生成时将粗去噪潜变量解码转灰度图，用离散拉普拉斯算子 $K_L$ 检测高频边缘响应 $H_f = |G_f * K_L|$，对超过自适应阈值 $\beta \cdot \text{std}(H_f)$ 的边缘区域生成二值掩码 $M$，下采样回潜空间后定向补注微幅可控噪声（DriveLaW 式 5–6）：

    $$L'_t = L_t + \sigma'_t \cdot M \odot \varepsilon_t, \qquad \varepsilon_t \sim \mathcal{N}(0, I)$$

    逼迫去噪网络专门重绘动态物体与标线高频细节，同时保持天空等平滑区不产生伪影；再配合“低分辨率长时程（$740 \times 352 \times 121$ 帧）→ 高分辨率短窗口（$1280 \times 704 \times 25$ 帧）→ 串联规划微调”三阶段课程。
2. **规划侧“首步去噪特征缓存”接口（核心加速机制）**：
    在规划推理时，`DriveLaW-Video` **只需要执行第 $1$ 步反向流匹配去噪前向**（不必跑满 $30$ 步采样，更不必过 VAE 解码器渲染出像素视频），直接把 $B$ 个 Video DiT 块的中间激活提取并缓存为条件特征组 $F = \{f^{(1)}, f^{(2)}, \dots, f^{(B)}\}$。
    随后 `DriveLaW-Act` 在连续流匹配时间 $t_a \in [0, 1]$ 上对插值带噪轨迹 $a_{t_a} = (1 - t_a)a_0 + t_a \epsilon$（$\epsilon \sim \mathcal{N}(0, I)$）做多步去噪迭代时，全程**复用同一份缓存特征 $F$**，结合自车状态 $s_t$ 与导航命令 $g_t$ 预测流速度场（DriveLaW 式 7–9）：

    $$\mathcal{L}_{\text{FM}} = \mathbb{E}_{t_a, a_0, \epsilon}\left\| f_\theta\!\left(a_{t_a}, t_a \mid E_{\text{ctx}}([s_t; g_t]),\; F\right) - (a_0 - \epsilon) \right\|_2^2$$

凭借这一串联结构，DriveLaW 在未加任何强化学习后训练或测试时轨迹打分器的条件下，在 nuScenes 单视角视频生成拿到 $4.6\text{ FID} / 81.3\text{ FVD}$，并在 NAVSIM `navtest` 拿到 **$89.1\text{ PDMS}$**（比并联世界模型 Epona 的 $86.2$ 高出 $+2.9$ 分，见 DriveLaW Tables 1–2）。

---

## 2. 下半场 ReWorld：治理串联通路上的三大表示瓶颈

ReWorld 保留了上述 2B Video DiT + 133M Action DiT 的完全相同架构（训练期视频流时间 $t_v$ 与动作流时间 $t_a$ 各自独立采样），但一针见血地指出：DriveLaW 只在视频最末端和轨迹最末端加损失，导致中间串联通路存在三处失控：
1. **视频中间层未必提前编码未来**：Action DiT 读取的中间层激活只是最后一层生成像素的跳板，缺乏显式的未来动态预测约束；
2. **交叉注意力读完即忘**：动作 token 经交叉注意力检索出视频特征后，经过残差连接与前馈网络很容易把刚读到的空间线索冲淡；
3. **纯流匹配分不清“紧贴专家的坏轨迹”**：模仿损失 $\mathcal{L}_{\text{FM}}$ 只看坐标距离，对“离专家仅差 $0.2\text{ m}$ 却刚好蹭上护栏”的危险近邻缺乏排斥力。

为此，ReWorld 设计了有严格先后依赖的三阶段表示学习课程（ReWorld §3.2–3.5，Figure 1）：

![ReWorld Figure 1：中间表示瓶颈与三阶段监督目标](../assets/reworld-2606.27504v2-figure1.webp)

*图源：arXiv:2606.27504v2，Figure 1，p.2（局部裁切）。绿色为 Video DiT 分支（中部挂载 $\mathcal{L}_{\text{Mid}}$），蓝色为 Action DiT 分支（跨分支读取处施加 $\mathcal{L}_{\text{align}}$，输出端用离线挖掘的难负样本施加 $\mathcal{L}_{\text{RDE}}$）。注意三项辅助损失分属三个递进训练阶段，并非单阶段一把混训。*

### 2.1 Stage 1：中间层原生流监督 $\mathcal{L}_{\text{Mid}}$ 与推理期自引导

不请 DINOv2 或 VideoMAE 等任何外部视觉教师，ReWorld 直接在选定的 Video DiT 第 $l \in S$ 层（消融表 6a 显示挂在第 $8$ 层 $S=\{8\}$ 最优）旁接一个极轻量的预测头 $q_l$，强迫第 $8$ 层中间特征直接预测**与最终输出头完全相同的流匹配速度目标** $v^*_{t_v} = \varepsilon_z - z_0$（式 8–10）：

$$\mathcal{L}_{\text{Mid}} = \frac{1}{|S|}\sum_{l \in S} \mathbb{E}_{z_0, \varepsilon_z, t_v}\left\| q_l\!\left(f^{(l)}_{t_v}\right) - (\varepsilon_z - z_0) \right\|_2^2, \qquad \mathcal{L}_{\text{Video}} = \mathcal{L}_{\text{Gen}} + \lambda_{\text{Mid}}\mathcal{L}_{\text{Mid}}$$

注意这里的 $v^*_{t_v}$ 是潜空间从高斯噪声流向干净视频帧的**生成路径导数**，不是道路上汽车行驶的 $\text{m/s}$ 物理车速。把监督前推到第 8 层相当于架了一条深度监督梯度捷径，使视频训练收敛加速约 $2\times$（训练 $20\text{k}$ 步，batch 64，lr $10^{-5}$）。

更有意思的是它顺带送出的免费采样技巧——**免外部模型的自引导（Self-Guidance，式 11）**：在需要完整生成未来视频时，第 8 层中间头的粗预测 $v_i$ 与最后一层最终头的精预测 $v_f$ 之间恰好指明了“从模糊结构走向精细动力学”的修正方向。采样时按权重 $\gamma$（默认 $\gamma = 1.4$）沿该差值外推：

$$v_w = v_i + \gamma\,(v_f - v_i)$$

阅读实验表时必须把**训练机制**和**采样技巧**拆开算账（§4.2，Table 1 & 6b）：
- 仅靠 $\mathcal{L}_{\text{Mid}}$ 训练、保持标准采样（$\gamma = 1.0$）：nuScenes FVD 从 DriveLaW 的 $81.3$ 降至 **$78.9$**（净降 $2.4$）；
- 叠加 $\gamma = 1.4$ 自引导采样（30 步）：FVD 才进一步暴跌至 **$61.9$**（FID 从 $4.6$ 降至 $4.4$；若 $\gamma$ 继续加大到 $1.6$，FVD 反而回弹恶化至 $69.7$）。
- 而在驾驶规划推理时，Action DiT 只读取第 1 步前向特征 $F$，根本不跑 30 步视频自引导采样——规划涨分靠的是实打实的中间特征改善。

### 2.2 Stage 2：交叉注意力读出保留对齐 $\mathcal{L}_{\text{align}}$

第二阶段**冻结 Video DiT 权重**（训练 $6\text{k}$ 步，batch 128），专训 Action DiT。在选定的交叉注意力层 $k \in K$（默认第 $12$ 层），记第 $i$ 个动作 token 通过注意力权重 $\alpha_{ij}^{(k)}$ 从视频特征值向量 $v_j^{(k)}$ 检索出的**即时世界读出向量**为 $r_i^{(k)} = \sum_j \alpha_{ij}^{(k)} v_j^{(k)}$，经过该注意力子块更新后的动作状态为 $a_i^{(k)}$。ReWorld 用余弦相似度强迫更新后的动作状态保留刚读到的世界信息方向（式 12–13）：

$$\mathcal{L}_{\text{align}} = \frac{1}{|K|\,N_a}\sum_{k \in K}\sum_{i=1}^{N_a}\left(1 - \cos\!\Big(a_i^{(k)},\; \text{sg}\!\left(r_i^{(k)}\right)\Big)\right), \qquad \mathcal{L}_{\text{act}}^{(2)} = \mathcal{L}_{\text{FM}} + \lambda_{\text{align}}\mathcal{L}_{\text{align}}$$

默认权重 $\lambda_{\text{align}} = 0.05$。这里有两个极易混淆的“不变”必须厘清（§3.4）：
1. **视频参数冻结 $\neq$ 对齐目标固定不变**：Video DiT 权重虽冻结，但不同驾驶样本画面不同，且 Action DiT 自身的查询矩阵在不断更新，注意力权重 $\alpha_{ij}^{(k)}$ 和读出向量 $r_i^{(k)}$ 在每一步迭代都是实时动态重算的；
2. **目标侧截断梯度 $\text{sg}(r_i^{(k)})$ 的防作弊作用**：如果不截断 $r_i$ 一侧的梯度，网络为了偷懒减小余弦距离，可以把交叉注意力退化成输出一个毫无信息量的恒定常向量去迁就 $a_i$；加上 $\text{sg}(\cdot)$ 后，只能由动作状态更新支路主动去贴合检索出的世界特征。

### 2.3 Stage 3：几何最近邻难负样本排斥 $\mathcal{L}_{\text{RDE}}$ 与解冻回传

第三阶段解决模仿学习的“危险近邻盲区”（§3.5，式 15–20）。作者先在离线阶段用流匹配生成器为每个训练场景采样 $64$ 条候选轨迹，全部送入 NAVSIM PDM 模拟器打分，筛出低分危险集合 $\mathcal{U}_b = \{ \tau : S_{\text{PDM}}(\tau) < \delta \}$（阈值 $\delta = 0.6$），再从中挑出**在归一化坐标空间里离人类专家真值 $\tau_b^{\text{gt}}$ 最近的那一条**作为难负样本 $\tau_b^{\text{neg}}$：

$$\tau_b^{\text{neg}} = \arg\min_{\tau \in \mathcal{U}_b} \left\| \tilde{\tau} - \tilde{\tau}_b^{\text{gt}} \right\|_2$$

用一组三候选数字算清**为什么要挑“离专家最近”的低分轨迹**：
假设专家轨迹从路边违停货车左侧 $0.8\text{ m}$ 处安全绕过（横向偏移 $y = +0.8\text{ m}$）。候选池里有两条低分轨迹：
- 候选 A：猛打方向冲进对向逆行车道（$y = +3.5\text{ m}$，$\text{PDM} = 0.2$，距专家 $2.7\text{ m}$）；
- 候选 B：路线形状几乎与专家重合，但偏右了 $0.35\text{ m}$ 刚好擦碰货车后视镜（$y = +0.45\text{ m}$，$\text{PDM} = 0.2$，距专家仅 $0.35\text{ m}$）。

候选 A 靠原本的模仿损失 $\mathcal{L}_{\text{FM}}$ 就能轻松拉开；真正让纯模仿学习失效的正是候选 B——它在 L2 距离上看似“误差很小”，后果却是撞车。把候选 B 选为 $\tau_b^{\text{neg}}$，再将整条 $L$ 步轨迹转换到步间增量空间 $\Delta(\tau)_\ell = (\Delta x_\ell, \Delta y_\ell, \sin\psi_\ell, \cos\psi_\ell) \in \mathbb{R}^4$，施加负向 L1 排斥损失（式 19–20）：

$$\mathcal{L}_{\text{RDE}} = -\frac{1}{|V|}\sum_{b \in V}\frac{1}{L}\sum_{\ell=1}^{L}\frac{1}{4}\sum_{d=1}^{4}\left| \Delta(\hat{\tau}_b)_\ell^{(d)} - \Delta(\tau_b^{\text{neg}})_\ell^{(d)} \right|, \qquad \mathcal{L}_{\text{act}}^{(3)} = \mathcal{L}_{\text{FM}} + \lambda_{\text{RDE}}\mathcal{L}_{\text{RDE}}$$

式中 $V$ 为存在有效难负样本（$\mathcal{U}_b \neq \emptyset$）的场景集合（若 64 条候选全都高于 $0.6$ 分，该场景不计此项），默认权重 $\lambda_{\text{RDE}} = 0.04$（训练 $10\text{k}$ 步，batch 160）。

尤为关键的是训练课程切换：**Stage 3 解冻了 Video DiT，同时不再保留 Stage 2 的 $\mathcal{L}_{\text{align}}$**。因为 Stage 2 需要固定住视频特征当稳固靶子；到了 Stage 3，恰恰需要规划与难负样本排斥的梯度穿过交叉注意力反向流入 Video DiT，把视频中间表示重塑得对“擦碰与安全绕行的细微边界”高度敏感。

---

## 3. 原表实验证据、非单调权重敏感性与成本口径

### 3.1 消融增益与过强排斥引发的崩溃（Table 7 & Table 8）

先看 ReWorld 在 NAVSIM `navtest` 上的组件消融（Table 7，p.11）：在 DriveLaW 基线（$89.1\text{ PDMS}$）之上，单加读出对齐升至 $89.5$（$+0.4$），单加难负样本排斥升至 $89.8$（$+0.7$），按三阶段课程完整组合达到 **$90.4\text{ PDMS}$（净增 $+1.3$ 分）**——全程未用在线强化学习或测试时多候选仿真打分。

![ReWorld Table 7：对齐与难负样本排斥消融](../assets/reworld-2606.27504v2-table7.webp)

*图源：arXiv:2606.27504v2，Table 7，p.11（局部裁切）。表中第四行的两个勾代表先后经历了 Stage 2 对齐与 Stage 3 难负样本塑形课程，而非在同一阶段把两个损失简单相加。*

再看紧挨着的 **Table 8 权重扫描**——这是工程复现时最该警惕的一张表：

![ReWorld Table 8：辅助损失权重敏感性](../assets/reworld-2606.27504v2-table8.webp)

*图源：arXiv:2606.27504v2，Table 8，p.11（局部裁切）。上半部扫描 Stage 2 的 $\lambda_{\text{align}}$，下半部固定最优 Stage 2 检查点后扫描 Stage 3 的 $\lambda_{\text{RDE}}$。*

注意 $\mathcal{L}_{\text{RDE}}$ 在数学上是一个**没有下界的负距离函数**（预测轨迹离负样本越远，损失越趋向 $-\infty$）：
- 当 $\lambda_{\text{RDE}} = 0.04$ 时，排斥力恰好帮模仿损失推开危险近邻，PDMS 达峰值 **$90.4$**；
- 一旦把 $\lambda_{\text{RDE}}$ 调大到 **$0.10$**，无下界的排斥梯度开始压倒流匹配模仿项，把轨迹推向远离道路的荒谬位置，PDMS 直接**暴跌 $4.9$ 分至 $85.5$**（比什么都不加的 DriveLaW 基线 $89.1$ 还低 $3.6$ 分）！同理，$\lambda_{\text{align}}$ 从 $0.05$ 加大到 $0.10$ 也会使分数掉回 $87.7$。两项正则的有效工作窗口都非常窄。

### 3.2 四类指标与“仅多花 $0.3\%$ 开销”的真实分母

原论文跨多个维度验证了表示质量，但阅读时绝不能把不同分母的数字混成一个笼统结论：

| 评测维度与指标 | DriveLaW → ReWorld 变化 | 原表出处 | 真实物理含义与不可越界的比较范围 |
|---|---|---|---|
| **nuScenes 视频 FVD ($\downarrow$)** | $81.3 \to \mathbf{61.9}$（标准采样为 $78.9$） | Table 1, 6 | 视频生成时空分布更逼真；其中 $78.9 \to 61.9$ 来自 $\gamma=1.4$ 自引导采样，且视频逼真度不自动等于规划安全 |
| **UCF-101 冻结线性探测 ($\uparrow$)** | $68.3\% \to \mathbf{80.2\%}$（LTX 基座 $66.8\%$） | Table 3 | 冻结 Video DiT 中间特征训线性分类器识别人体动作，涨 $+11.9$ 个百分点，直接证实 Stage 1+3 让中间层学到了通用运动语义 |
| **从零训练表示对比 FVD ($\downarrow$)** | 原生流 $304.1 \to$ ReWorld $\mathbf{270.4}$ | Table 4 | 统一 $224\times 224\times 25$ 从零训 $120\text{k}$ 步协议下，优于对齐外部编码器的 REPA（DINOv2 $295.9$、VideoMAEv2 $328.3$） |
| **NAVSIM 规划 PDMS ($\uparrow$)** | $89.1 \to \mathbf{90.4}$ | Table 2, 7 | DAC $97.1\to 98.2$，TTC $96.7\to 97.7$，NC $99.0\to 99.1$，EP $81.3\to 82.0$，但舒适度 Comf. 从 $100$ 微降至 $99.8$ |
| **每步训练开销倍率** | **$1.003\times$**（对比 REPA $\approx 1.7\times$） | Table 5 | **仅统计 $224\times 224\times 25$、batch 1 下 Stage 1 视频侧加轻量预测头的单步耗时** |

特别要看清最后一行 **`1.003×`（只多 $0.3\%$ 成本）** 的统计边界：它只对比了 Stage 1 给第 8 层挂小预测头相比不挂头的单步视频训练耗时（因为省掉了 REPA 每步跑外部视觉大模型提特征的开销），**并没有把 Stage 3 离线为每个训练场景采样 64 条轨迹并跑遍 NAVSIM 模拟器打分的挖掘成本算进分母**。此外，“无需外部教师编码器”也不等于没有外部监督信号——难负样本的生死判定完全依赖外部 PDM 规则模拟器。

---

## 4. 真实失效边界与工程代价

1. **车端仍需背负 2B 视频主干的首步前向成本**：
    虽然串联架构省掉了 30 步视频采样和 VAE 像素解码，但每次规划决策前，**20 亿参数的 Video DiT 仍然必须实打实跑完第 $1$ 步去噪前向**来产出缓存特征 $F$，与轻量化纯视觉端到端规划器相比，车端显存占用与单帧算力门槛依然沉重。
2. **单目单视角与非响应式评测局限**：
    DriveLaW 与 ReWorld 当前均围绕单路前视相机视频与单模态动作展开，尚未覆盖多相机 360° 环视空间几何一致性（作者在结论中列为未来工作）；同时难负样本挖掘与主规划评测均建立在 NAVSIM v1 非响应式仿真之上（周围车辆按原日志刚性回放，不响应自车动作）。
3. **架构绑定与课程顺序刚性**：
    整套中间层优化专为“Video DiT 缓存特征经交叉注意力喂给 Action DiT”的串联通路定制，无法直接平移到共享自回归词表的统一 token 世界模型；且三个训练阶段的初始化传承（Stage 1 从 LTX-Video 起步，Stage 2/3 沿串联检查点分步解冻并切换损失）顺序严格锁死，不能合并成单阶段端到端简配配方。
