# 自动驾驶 061：模仿学习——行为克隆、多峰坍缩与因果混淆

人类驾驶员每天在路面上产出海量“传感器画面 + 车辆控制记录”。把人类观测当输入、人类动作当标签，用监督学习直接拟合驾驶策略，就是**行为克隆（Behavioral Cloning, BC）**。

行为克隆实现最简单，但在真实路口立刻会撞上三个硬障碍：

1. **多峰动作坍缩**：同一路口既能左转绕行也能右转绕行，缺少意图条件或单峰回归损失会把左右转向平均成“直冲障碍物”；
2. **因果混淆（Causal Confusion）与惯性冻结**：网络发现“上一帧车速为 0，这一帧大概率继续踩刹车”，干脆偷懒只看车速表开车、不看红绿灯，结果停在绿灯前永远不起步；
3. **闭环协变量偏移**：人类专家很少把车开偏到压线边缘，模型一旦出现微小误差进入陌生视角，由于训练集缺乏纠偏样本，单步误差 $\epsilon$ 会在时长 $T$ 内按 $\mathcal{O}(T^2 \epsilon)$ 二次方累积放大。

---

## 1. 输入、动作接口与监督目标

设离线示范数据集 $\mathcal{D} = \{(h_i, c_i, u_i^E)\}_{i=1}^N$ 包含 $N$ 个时间对齐的样本。策略网络 $\pi_\theta$ 的经验风险最小化目标为：

$$
\theta^* = \arg\min_\theta \frac{1}{N} \sum_{i=1}^N \ell\big(\pi_\theta(h_i, c_i),\; u_i^E\big)
$$

式中的三个核心张量与接口语义决定了模型到底在学什么，绝不能混用：

| 接口变量 | 典型张量形态与物理单位 | 工程边界与常见错配 |
|---|---|---|
| **历史观测 $h_i$** | 多视角图像序列 $[T_h, N_{\text{cam}}, 3, H, W]$、自车运动状态 $[v_x, a_x, \dot{\psi}]$ | 只能包含当前推理时刻 $t$ 已到达传感器的历史信息，严禁混入未来帧特征 |
| **导航条件 $c_i$** | 离散路口指令 one-hot $\in \{0,1\}^3$（左转/直行/右转）或自车系目标点 $(x_g, y_g)\text{ [m]}$ | 表达“去哪条路”的高层路线意图，不规定“哪一毫秒开始打方向盘” |
| **专家标签 $u_i^E$** | ① 底层控制量：转向曲率 $\kappa = 1/r\text{ [m}^{-1}\text{]}$ 或 $[\delta\text{ (rad)}, a\text{ (m/s}^2\text{)}]$<br/>② 自车未来轨迹：$\tau_{1:T_f} \in \mathbb{R}^{T_f \times 2}\text{ [m]}$（固定时间步 $\Delta t$） | 方向盘转角、前轮转角 $\delta$ 与路径曲率 $\kappa \approx \tan\delta / L$ 差着转向传动比与轴距 $L$；输出轨迹仍需下游跟踪控制器（MPC/LQR）闭环执行 |

```mermaid
flowchart LR
  Log["专家驾驶日志"] --> Align["时间戳与坐标系对齐<br/>(h_i, c_i, u_i^E)"]
  Align --> Train["离线监督训练<br/>min_θ (1/N) Σ ℓ(π_θ(h_i,c_i), u_i^E)"]
  Train --> Policy["冻结参数部署 π_θ*"]
  Obs["当前传感器与导航输入 (h_t, c_t)"] --> Policy
  Policy --> Act["输出控制指令或未来轨迹 û_t"]
  Act --> Veh["底盘执行与交通环境演化"]
  Veh -->|"动作改变下一帧观测分布"| Obs
```

### 时间戳对齐与早期任务边界

- **采集—执行时延对齐**：相机在时刻 $t$ 曝光成像，人类驾驶员看到画面、做出反应到线控底盘实际建压存在响应滞后，同时总线记录控制指令也存在传输偏移。若记录系统误把 $t+0.3\text{ s}$ 的转向记录当成 $t$ 时刻画面的同步动作，或反过来忽略执行器滞后，模型就会把动作归因到错误帧（时间同步细节见 [016 时间同步](016-time-sync.md)）。
- **“端到端”输出接口的任务边界**：早期代表作 DAVE-2（Bojarski et al., 2016, §2, §4, §5.1）将单目相机图像映射为**转弯半径倒数** $\kappa = 1/r\text{ [m}^{-1}\text{]}$（直行对应 $\kappa = 0$，避免直行时转弯半径 $r \to \infty$ 导致数值发散），并在训练车道保持时人工筛除变道与路口片段，再用左右偏置双相机通过视点几何变换合成偏离纠偏样本。它解决的是无分叉道路的**横向车道保持**，既不含纵向加减速决策，也不含城市路口拓扑导航。

---

## 2. 多峰示范与均方误差（MSE）均值坍缩

在均方误差损失 $\ell(\hat{u}, u^E) = \|\hat{u} - u^E\|_2^2$ 下，单峰确定性网络的理论最优输出是标签在给定输入下的**条件期望** $\pi^*(x) = \mathbb{E}[u^E \mid x]$。一旦专家动作分布 $p(u^E \mid x)$ 呈现多峰（Multimodal），条件期望就会落入两个波峰之间的低概率危险区。

### 最小算例：漏掉条件或同条件多解

设前方正中央有一处施工障碍物（或无导航指令的丁字路口），专家示范中一半样本向左绕行（无量纲转向标签 $u_1^E = -0.4$），另一半样本向右绕行（$u_2^E = +0.4$），两段样本的视觉输入 $h$ 完全相同。若模型只输出单一标量 $a$，两样本平均平方损失为：

$$
L(a) = \frac{1}{2}\big[(a - (-0.4))^2 + (a - 0.4)^2\big] = a^2 + 0.16
$$

对 $a$ 求导令 $\frac{dL}{da} = 2a = 0$，唯一全局最优解是 $a^* = 0$（残余损失 $0.16$）——**笔直撞向正中间的障碍物**。这并非网络容量不够，而是单点平方损失在数学上强制取多峰均值。

工程上拆解多峰坍缩分两层：

1. **消解意图歧义（条件模仿学习 CIL）**：Codevilla et al.（ICRA 2018, §III–IV-A）提出把高层导航指令 $c_t \in \{\text{Left, Straight, Right, Follow}\}$ 引入策略，采用“共享视觉骨干 + 按指令切换专属输出头（Command-conditional Branching）”结构。加入 $c_t$ 后，左转与右转不再共享同一条件分布，路口意图歧义被拆开。
2. **建模同条件下的多峰动作分布**：即便固定“直行绕障”同一指令，向左借道与向右借道依然同时合法。现代端到端规划器因此放弃单点 L2 回归，改用**多模态锚点评分（Winner-Takes-All + 分类头）**、**高斯混合分布（GMM）**，或**截断扩散 / 流匹配生成头**（详见 [042 多模态预测](042-multimodal-prediction.md) 与 [069 驾驶 VLM 与 VLA](069-vlm-vla.md)）。

---

## 3. 因果混淆（Causal Confusion）与惯性冻结陷阱

即便补齐了导航指令，行为克隆在闭环测试中仍频繁出现一种反常故障：车辆在红灯前正常刹停后，**绿灯亮起却原地死锁不动**，直到超时（在文献中称为 **Inertia Problem / Copycat Problem**）。

### 为什么喂入越丰富的自车状态，模型越容易“失明”？

Codevilla et al.（ICCV 2019, *CILRS*）与 de Haan et al.（NeurIPS 2019, *Causal Confusion in Imitation Learning*）揭示了其统计根源：**监督学习只最小化训练集上的相关性损失，无法区分“真实因果父节点”与“历史状态捷径（Shortcut）”**。

用一组具体数字看清网络怎样“作弊”：
- 在 $10\text{ Hz}$ 连续采集的城市等红灯片段中，红灯持续 $30\text{ s}$（共 $300$ 帧）。除最初减速刹停的十余帧外，其余 **$285$ 帧全部满足“上一帧车速 $v_{t-1} = 0\text{ m/s}$ 且专家动作 $u_t^E = \text{保持刹车}$”**；只有绿灯刚亮起的 **$1\text{–}2$ 帧**出现“$v_{t-1} = 0\text{ m/s}$ 但 $u_t^E = \text{松刹踩油门}$”。
- 对神经网络而言，从高维图像 `[6, 3, 900, 1600]` 中定位远处几十像素的交通灯、识别灯色并关联受控车道非常困难；而直接读取输入向量里的标量自车速度 $v_{t-1}$ 只需一层线性权重，就能在 $99\%$ 以上的帧拿到极低训练损失：
  - **真实因果链**：$\text{红灯画面} \longrightarrow u_t = \text{刹车}$；
  - **伪相关捷径**：$v_{t-1} = 0 \longrightarrow u_t = \text{刹车}$（或直接外推前 2 秒历史轨迹惯性）。
- 一旦进入闭环运行，只要车辆有一次刹停使 $v_t = 0$，策略就会自己锁定在“因为当前车速为 0，所以下一帧继续刹车”的自循环中，绿灯亮起也视而不见（DriveAdapter, Jia et al., ICCV 2023, Appendix A Fig. 5 对该死锁现象给出了完整可视化对比）。

### 四类工程消解与干预手段

| 干预方向 | 具体技术机制 | 代表工作与代价边界 |
|---|---|---|
| **特征层正则与辅助速度分支** | 不把真实车速直接硬拼进决策层捷径，或对自车状态施加随机丢弃（Speed Dropout），同时强制视觉编码器通过辅助头预测车速以保留动态线索 | CILRS（Codevilla et al., ICCV 2019）：缓解红灯死锁，但完全丢弃自车速度会削弱高速制动与弯道动力学精度 |
| **禁绝开环自车状态泄漏** | 开环训练/评测时关闭真实自车运动状态直通（或用上一帧预测速度替代真值速度初始化自车实例） | VAD（Jiang et al., ICCV 2023, Table 1）与 SparseDrive（Sun et al., 2024）：VAD 开启 `ego status` 时开环 L2 从 $0.72\text{ m}$ 骤降至 $0.37\text{ m}$，实为运动学外推捷径 |
| **残差动作与关键帧重采样** | 预测相对上一动作的**变化量（Action Residual）**而非绝对动作，或对“起步/变灯/切入”状态跃迁帧加大采样权重 | Chuang et al.（ECCV 2022）：打破恒等映射捷径，但对传感器状态噪声更敏感 |
| **反事实因果干预与解耦规划** | 对结构化感知 token 做置零消融与反事实干预诊断，或用强化学习训练无惯性偏置的特权教师指导感知学生 | DriveInsight（ECCV 2024）与 DriveAdapter（ICCV 2023, Table 6：纯 BC 学生路线完成率仅 $61.2\%$，特征对齐教师提升至 $100\%$） |

---

## 4. 离线指标假象与 $\mathcal{O}(T^2 \epsilon)$ 复合误差前瞻

除多峰坍缩与因果混淆外，行为克隆在数据与评测层面还存在两重隐蔽边界：

1. **长尾样本淹没平均损失**：假设 $1,000$ 帧验证数据包含 $990$ 帧直行（$u^E = 0$）和 $10$ 帧紧急避障转向（$u^E = 1.0$）。一个永远输出 $\hat{u} = 0$ 的瞎子模型，整体均方误差仅为 $\frac{10 \times 1^2}{1000} = 0.01$，离线损失曲线极漂亮，但关键避障成功率为 **$0\%$**。若训练集与验证集按随机帧切分而非按独立行程/地理区域切分，相邻视频帧泄漏还会进一步虚增离线精度（见 [084 数据切分与泄漏](084-data-splits.md)）。
2. **从单步 $\epsilon$ 到多步 $\mathcal{O}(T^2 \epsilon)$ 的闭环漂移**：普通图像分类满足样本独立同分布（i.i.d.），测试集错误率就是 $\epsilon$；但驾驶策略在 $t$ 时刻输出的微小误差 $\delta u_t$ 会通过车辆运动学方程改变 $t+1$ 时刻的车道横向偏移与航向角，把车辆推入专家示范集 $d_{\pi^*}$ 从未覆盖的状态区。Ross & Bagnell（2010）与 Ross et al.（AISTATS 2011）严格证明：在步长 $T$ 的闭环序列中，纯行为克隆的期望累积代价上界会从线性 $\mathcal{O}(T\epsilon)$ 恶化为**二次方量级 $\mathcal{O}(T^2\epsilon)$**。下一篇 [062 策略分布偏移](062-policy-distribution-shift.md) 将完整推导这一上界并拆解在线/离线纠偏机制。

---

## 参考文献与核验锚点

- **DAVE-2**：Mariusz Bojarski et al., *End to End Learning for Self-Driving Cars*, [arXiv:1604.07316v1](https://arxiv.org/pdf/1604.07316v1)（§2 侧向相机视点变换纠偏、§4 曲率 $1/r$ 输出定义、§5.1 车道保持片段筛选）。
- **CIL & CILRS**：Felipe Codevilla et al., *End-to-end Driving via Conditional Imitation Learning*, ICRA 2018, [arXiv:1710.02410v2](https://arxiv.org/abs/1710.02410v2)（§III–IV 条件分支架构）；Felipe Codevilla et al., *Exploring the Limitations of Behavior Cloning for Autonomous Driving*, ICCV 2019（速度捷径导致的惯性冻结问题与速度预测正则）。
- **Causal Confusion & DriveAdapter**：Pim de Haan, Dinesh Jayaraman, Sergey Levine, *Causal Confusion in Imitation Learning*, NeurIPS 2019；Xiaosong Jia et al., *DriveAdapter: Breaking the Coupling Barrier of Perception and Planning in End-to-End Autonomous Driving*, ICCV 2023, [arXiv:2308.00398](https://arxiv.org/abs/2308.00398)（Table 6 与 Appendix A Fig. 5 路口绿灯死锁案例）。
- **序列复合误差理论**：Stéphane Ross, Geoffrey J. Gordon, J. Andrew Bagnell, *A Reduction of Imitation Learning and Structured Prediction to No-Regret Online Learning*, AISTATS 2011, [arXiv:1011.0686v3](https://arxiv.org/pdf/1011.0686v3)（§2.1 Theorem 2.1）。
- **关联章节**：[十二章导论 · 第八章](../book/index.md#chapter-08) · [003 回放与闭环](003-evaluation-loops.md) · [062 策略分布偏移](062-policy-distribution-shift.md) · [返回百篇总目录](../catalog.md)。
