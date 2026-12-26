# 040 定位完好性监测：保护水平 PL、告警限 AL、RAIM 卡方检验与同源故障盲区

车辆驶过一排立面高度相似的商业街连廊，激光与视觉重定位模块不小心吸附到了前面相差一个柱距（$6.0\text{ m}$）的次优局部极小峰上，或者 RTK 载波相位错锁了 $5$ 周整周模糊度。可怕的是，在接下来的整整 $4\text{ s}$ 里，定位输出轨迹**无比平滑、没有半点跳变，卡尔曼滤波器报告的位置标准差只有 $\sigma = 0.06\text{ m}$**——于是下游规划器满怀信心地提前 $6.0\text{ m}$ 打死方向盘“右转进路口”，直直撞向路边护栏。

在安全关键导航与自动驾驶系统中，**最致命的从来不是“定位算不准并当场报错停机”，而是“定位实际已经偏出了车道，系统却自以为精度极高、继续闭眼驾驶”**。**定位完好性（Localization Integrity）**解决的正是运行时自我诊断的核心命题：**系统在不知道真实位置真值的前提下，如何实时给出一个覆盖潜在故障模式的统计误差上界（保护水平 PL），并在该上界突破任务安全红线（告警限 AL）时，在规定时限（TTA）内向规划器拉响降级警报** [1]。

---

## 一、完好性四核心参数与 Stanford 状态四象限

借鉴航空卫星导航完好性体系（ESA Navipedia [1]）并映射至自动驾驶车道级控制任务，同一物理方向（如车辆横向 Lateral 或纵向 Longitudinal）上存在三个长度量与一个时间预算：

| 参数符号 | 名称与定义 | 运行时谁知道 / 谁规定？ |
|---|---|---|
| **$\text{PE}$** | **真实位置误差（Position Error）**：$\lvert\hat{p} - p_{\text{true}}\rvert$ | **车端运行时永远不可直接获知**（仅离线评测有更高精真值设备时可事后统计） |
| **$\text{PL}$** | **保护水平（Protection Level）**：监测算法根据当前观测几何、噪声协方差与预设故障假设实时算出的统计误差置信上界（要求 $\Pr(\text{PE} > \text{PL}) \le P_{\text{IR}}$，$P_{\text{IR}}$ 为极低目标完好性风险率，如 $10^{-7}/\text{h}$） | **定位完好性监测模块每帧实时计算输出** |
| **$\text{AL}$** | **告警限（Alert Limit）**：当前驾驶功能允许承受的最大位置误差硬红线（例如在 $3.5\text{ m}$ 车道内高速巡航横向容差设为 $\text{HAL}_{\text{lat}} = 0.50\text{ m}$） | **由下游驾驶任务与车辆几何包络硬性规定**，定位器无权自行放宽 |
| **$\text{TTA}$** | **告警时间（Time-to-Alert）**：从真实误差突破 $\text{AL}$ 的那一刻起，到有效无效标志送达规划并触发响应所容许的最长延迟（车载常见百毫秒级） | **由车速与碰撞安全裕量硬性规定** |

```mermaid
flowchart LR
  OBS["多源冗余观测 z<br/>(GNSS 伪距/载波、IMU、轮速、激光/视觉配准)"] --> EST["状态估计器 (EKF / 因子图)<br/>输出位姿估计 x̂ 与形式协方差 P"]
  OBS --> MON["完好性监测器 (RAIM / 残差检验 / 解分离)<br/>1. 卡方一致性检验 SSE ≤ T_th<br/>2. 最坏故障斜率外推保护水平 PL"]
  EST --> MON
  MON --> CMP{"实时可用性裁决<br/>PL < AL 且检验通过?"}
  CMP -->|"是 (正常可用)"| GO["下发位姿 x̂ + 有效标志 VALID<br/>允许执行车道级自动驾驶"]
  CMP -->|"否 (系统不可用 / 告警)"| MRM["在 TTA 时限内下发 INVALID 告警<br/>规划器切换实时局部感知或触发 MRC 降级"]
```

将未知的事后真实误差 $\text{PE}$（横轴）与运行时算出的保护界 $\text{PL}$（纵轴）同时与红线 $\text{AL}$ 对比，即构成经典的 **Stanford 完好性四象限判据** [1]（以横向 $\text{AL} = 0.50\text{ m}$ 为例）：

| 象限情形 | 示例数值（$\text{AL} = 0.50\text{ m}$） | 运行时系统宣告 | 真实系统安全状态判定 |
|---|---|---|---|
| **1. 正常可用** ($\text{PE} \le \text{PL} < \text{AL}$) | $\text{PE} = 0.12\text{ m},\ \text{PL} = 0.30\text{ m}$ | **可用** | 安全合规：保护界包住了真实误差，且满足任务精度需求 |
| **2. 合规告警不可用** ($\text{PL} \ge \text{AL}$) | $\text{PE} = 0.12\text{ m},\ \text{PL} = 0.80\text{ m}$ | **不可用（主动告警）** | **安全保守（非算法故障！）**：哪怕事后发现这帧碰巧只偏了 $0.12\text{ m}$，当时观测几何/冗余不足以担保误差 $<0.50\text{ m}$，拒用损失的是**可用性（Availability）**，守住的是安全底线 |
| **3. 误导信息 MI** ($\text{PL} < \text{PE} < \text{AL}$) | $\text{PE} = 0.42\text{ m},\ \text{PL} = 0.25\text{ m}$ | 可用 | **统计包络失守隐患**：此次虽未撞破 $0.50\text{ m}$ 红线，但误差模型已严重低估真实偏差，需排查未建模偏置 |
| **4. 危险误导信息 HMI** ($\text{PE} \ge \text{AL} > \text{PL}$) | $\text{PE} = 1.20\text{ m},\ \text{PL} = 0.25\text{ m}$（逾 $\text{TTA}$ 未报） | **谎报可用！** | **灾难性完好性失效（Integrity Failure）**：车已偏出车道 $1.2\text{ m}$，定位器却拍胸脯担保误差 $<0.25\text{ m}$ |

### 为什么卡尔曼滤波协方差的 $3\sigma$ 绝不能直接拿来充当 $\text{PL}$？

初学者最常见的错误写法是直接令 $\text{PL} = 3\sqrt{P_{yy}^+}$。这在两处根本不成立：
1. **概率量级差四个数量级**：即便在完美零均值高斯白噪声下，双侧 $3\sigma$ 越界概率高达 $2.7 \times 10^{-3}$（以 $10\text{ Hz}$ 运行，平均每 **$37\text{ s}$** 就会超界一次！），而 $10^{-7}$ 完好性风险对应的正态分位数至少是 $k \approx 5.33\sigma$；
2. **形式协方差对未建模偏置完全失明**：滤波器协方差 $P^+$ 只随矩阵公式 $P^+ = (I-KH)P^-$ 机械收缩，根本不知道输入里混进了 $+1.2\text{ m}$ 的多径反射偏置、错误模糊度固定或点云锁错桥墩。真正的 $\text{PL}$ 必须显式计入**潜藏在残差检测阈值底下的最坏未检出故障偏置**！

---

## 二、RAIM 残差卡方检验、故障特征斜率（Slope）与同源盲区推演

接收机自主完好性监测（**RAIM**）[2] 展示了在没有外部上帝真值时，如何利用**冗余观测（观测条数 $m >$ 待估未知状态维数 $n$，冗余自由度 $df = m - n \ge 1$）**之间的内部自洽性揪出故障并计算 $\text{PL}$。

### 1. 冗余最小二乘残差投影矩阵与 $\chi^2_{m-n}$ 检验

设线性化观测方程为 $\mathbf{z} = H \mathbf{x} + \mathbf{b} + \boldsymbol{\varepsilon}$，其中 $\mathbf{x} \in \mathbb{R}^n$ 为待估状态，$\boldsymbol{\varepsilon} \sim \mathcal{N}(\mathbf{0}, \sigma^2 I_m)$（一般协方差 $R$ 可先左乘 $R^{-1/2}$ 白化为单位阵），$\mathbf{b} \in \mathbb{R}^m$ 为未知故障偏置向量（无故障时 $\mathbf{b} = \mathbf{0}$）。最小二乘状态估计及其估计误差为：

$$\hat{\mathbf{x}} = (H^T H)^{-1} H^T \mathbf{z} \implies \mathbf{e}_x = \hat{\mathbf{x}} - \mathbf{x} = \underbrace{(H^T H)^{-1} H^T}_{A \in \mathbb{R}^{n \times m}} (\mathbf{b} + \boldsymbol{\varepsilon})$$

代回求观测拟合残差向量 $\mathbf{r} = \mathbf{z} - H\hat{\mathbf{x}}$：

$$\mathbf{r} = \big(I_m - H(H^T H)^{-1} H^T\big) \mathbf{z} = S_{\text{proj}} (\mathbf{b} + \boldsymbol{\varepsilon}), \qquad S_{\text{proj}} \triangleq I_m - H(H^T H)^{-1} H^T$$

幂等对称投影矩阵 $S_{\text{proj}}$（秩为 $m - n$，且满足 **$S_{\text{proj}} H \equiv \mathbf{0}$**！）把真实状态 $\mathbf{x}$ 彻底消掉，只留下故障偏置与噪声在奇偶校验子空间（Parity Space）的投影：
- **无故障时（$\mathbf{b} = \mathbf{0}$）**：归一化残差平方和 $q = \frac{\|\mathbf{r}\|_2^2}{\sigma^2}$ 严格服从自由度为 $m - n$ 的中心卡方分布 $\chi^2_{m-n}$。给定最大允许误警率 $P_{\text{FA}}$（如 $10^{-4}$），查表定出报警阈值 $T_{\text{th}} = \chi^2_{m-n,\ 1 - P_{\text{FA}}}$：一旦实测 $q > T_{\text{th}}$，立即报警隔离故障！
- **第 $i$ 路观测发生单源偏置故障（$\mathbf{b} = b_i \mathbf{e}_i$）时的最坏特征斜率（Fault Slope）**[2]：故障对我们关心的某个状态分量（如横向位置，取 $A$ 的对应行 $\mathbf{a}_{\text{lat}}^T$）造成的偏差为 $|\Delta x_{\text{lat}}| = |a_{\text{lat}, i}| \, |b_i|$，而在残差统计量上激起的期望非中心参数为 $\lambda_{\text{nc}} = \frac{b_i^2 (S_{\text{proj}})_{ii}}{\sigma^2}$。两者之比定义了第 $i$ 路观测的**故障特征斜率 $\text{Slope}_i$**：

    $$\text{Slope}_i = \frac{|a_{\text{lat}, i}| \, \sigma}{\sqrt{(S_{\text{proj}})_{ii}}}$$

    $\text{Slope}_i$ 越大，说明第 $i$ 颗星一旦坏了，**它把位置拉得很歪，却只在残差里激起极小的水花（最难被卡方检验抓获）**！因此单故障假设下的保护水平 $\text{PL}$ 必须按全场最大斜率 $\text{Slope}_{\max} = \max_i \text{Slope}_i$ 乘上漏警非中心卡方偏置界 $p_{\text{bias}}$ 再加正常噪声项：

    $$\text{PL} \approx \text{Slope}_{\max} \cdot p_{\text{bias}}(P_{\text{FA}}, P_{\text{MD}}) + k_{\text{ff}} \sigma_{\text{lat}}$$

---

## 三、不跳步算例：单源故障成功抓获 vs 同源地图偏移“零残差全盲”

用一组无需计算器就能一眼跟到底的四传感器冗余测横位置算例，看透 RAIM 何时管用、何时彻底失明。

设车辆真实横向坐标为 $x^* = 10.00\text{ m}$（$n = 1$ 个未知数），此刻同时有 $m = 4$ 路等权观测直接测量 $x$（故设计矩阵为全一列向量 $H = [1,\ 1,\ 1,\ 1]^T$，冗余自由度 $df = m - n = 3$），正常独立高斯噪声标准差均为 $\sigma = 0.20\text{ m}$（$\sigma^2 = 0.04\text{ m}^2$）。设定误警率 $P_{\text{FA}} = 10^{-3}$，查自由度为 $3$ 的卡方分布表得报警红线 **$T_{\text{th}} = \chi^2_{3,\ 0.999} = 16.27$**。

### 情形 A：第 4 路传感器突发 $+1.20\text{ m}$ 单源故障，卡方检验一击命中

设四路读数为 $\mathbf{z} = [10.00,\ 10.00,\ 10.00,\ \mathbf{11.20}]^T\text{ m}$（前三路正常，第 4 路偏了 $+1.20\text{ m}$）：
1. 最小二乘均值估计：$\hat{x} = \frac{10.00 + 10.00 + 10.00 + 11.20}{4} = \mathbf{10.30\text{ m}}$（已被拉偏 $0.30\text{ m}$）；
2. 计算残差向量 $\mathbf{r} = \mathbf{z} - \hat{x}\mathbf{1}$：

    $$\mathbf{r} = [-0.30,\ -0.30,\ -0.30,\ +0.90]^T\text{ m}$$

3. 计算归一化卡方检验统计量 $q$：

    $$\|\mathbf{r}\|_2^2 = 3 \times (-0.30)^2 + 0.90^2 = 0.27 + 0.81 = 1.08\text{ m}^2 \implies q = \frac{1.08}{0.04} = \mathbf{27.00 > T_{\text{th}} = 16.27}$$

    统计量远超红线！监测器当场触发故障告警，并通过逐一剔除子集检验（FDE：剔除 $z_4$ 后剩余三路残差平方和瞬间降为 $0$）精准揪出并隔离坏掉的第 4 路传感器，将定位恢复回无偏的 $10.00\text{ m}$。

### 情形 B：四路观测共享 $+1.20\text{ m}$ 同源偏差，残差恒等于零（共模盲区）

现在考虑自动驾驶多传感器融合中最隐蔽的共模故障：前视相机车道线匹配（$z_1$）、左视相机路牌匹配（$z_2$）、前激光雷达墙面 NDT（$z_3$）、补盲激光路缘 ICP（$z_4$）这四路“异构传感器”，全都去配准**同一张整体偏移了 $+1.20\text{ m}$ 的地图瓦片**（或在高架桥下四颗可见卫星同侧经过同一面玻璃幕墙发生同向多径反射）。此时故障向量为 $\mathbf{b} = [+1.20,\ +1.20,\ +1.20,\ +1.20]^T = 1.20 \cdot H$，四路读数变为 $\mathbf{z} = [11.20,\ 11.20,\ 11.20,\ 11.20]^T\text{ m}$：

1. 最小二乘估计：$\hat{x} = \mathbf{11.20\text{ m}}$（真实误差 $\text{PE} = 1.20\text{ m} \gg \text{AL} = 0.50\text{ m}$，已完全跨进邻道！）；
2. 计算残差向量与卡方统计量：

    $$\mathbf{r} = S_{\text{proj}} \mathbf{z} = S_{\text{proj}} (11.20 \cdot H) \equiv \mathbf{0} \implies q = \mathbf{0.00 \ll 16.27}$$

**残差精确等于零！** 因为共模故障向量 $\mathbf{b}$ 恰好平行于设计矩阵的列空间 $\operatorname{col}(H)$，完全落在残差奇偶投影阵 $S_{\text{proj}}$ 的零空间里——哪怕你再加十颗激光雷达去配同一张歪地图，残差依然是零，单靠内部一致性检查永远无法察觉这类危险误导信息（HMI）！

---

## 四、多源独立性审计、告警时延账本与工程兜底防线

1. **严禁“融合输出与参与融合的输入自我对账”**：工程代码审查中常见一种假交叉检验——把 GNSS 喂进 EKF 得到了融合位姿 $\hat{\mathbf{p}}_{\text{EKF}}$，监测节点又拿 $|\hat{\mathbf{p}}_{\text{EKF}} - \mathbf{p}_{\text{GNSS}}|$ 小于 $0.3\text{ m}$ 作为“交叉验证通过”的证据。当隧道口激光退化、EKF 增益 $K \to 1$ 完全跟着 GNSS 跑时，GNSS 跳偏 $5\text{ m}$，$\hat{\mathbf{p}}_{\text{EKF}}$ 也跟着跳 $5\text{ m}$，两者之差当然接近零！真正的独立交叉监测必须采用**解分离（Solution Separation）**架构：分别运行不含传感器 $i$ 的独立子滤波器 $\hat{\mathbf{x}}^{(i)}$ 与全量主滤波器 $\hat{\mathbf{x}}^{(0)}$ 比对差值，或直接用**不依赖全局地图的本车实时前视车道线/路缘感知**去校验“全局定位投射出来的地图车道线是否真的压在眼前柏油路的白线上”！
2. **告警时间预算（TTA）与车速盲开账本**：完好性不只是算个数字，还是一条带硬实时截止期的控制链路。设车辆在高速公路以 $108\text{ km/h}$（$v = 30.0\text{ m/s}$）巡航：若定位在 $t_0$ 失锁吸附错峰，监测器累积 $3$ 帧滑窗确认耗时 $150\text{ ms}$、中间件消息队列与规划器缓存旧位姿延迟 $100\text{ ms}$（总延迟 $250\text{ ms}$），自车在告警生效前已经按错误位姿盲开了 $30.0 \times 0.25 = \mathbf{7.50\text{ m}}$；若错误位姿还附带 $3.0^\circ$ 虚假航向偏角，控制器猛纠方向盘在这 $7.5\text{ m}$ 内已产生明显的横向摆动。因此规划与控制模块每一拍消费位姿时，必须同步校验**当前帧时间戳匹配的 `integrity_status` 与 $\text{PL} < \text{AL}$ 门限**，严禁缓存沿用旧的 `VALID` 标志。
3. **分级最小风险降级（MRC）而非一刀切急刹**：当高速行驶中 $\text{PL}_{\text{global}}$ 突破 $0.50\text{ m}$ 宣告全局地图定位不可信时，绝不意味着要在高速公路快车道上原地急刹停死！正确的系统级降级状态机（详见 [088 故障降级](088-degradation.md)）应立即切断对高精地图先验路径的依赖，**无缝降级切换至“车体局部坐标系下的实时视觉车道线 + 激光防撞保持（类无图 LCC 模式）”**，同时发出接管提示或沿当前可见车道平顺减速靠边进入最小风险状态。

---

## 参考来源

- **[1]** European Space Agency (ESA) Navipedia, *Integrity — Integrity vs. Accuracy, Protection Level (PL), Alert Limit (AL), Time-to-Alert (TTA) & Stanford Diagram*（导航完好性核心参数体系与危险误导信息 HMI 判定标准）。
- **[2]** R. Grover Brown, *A Baseline GPS RAIM Scheme and a Note on the Equivalence of Three RAIM Methods*, Navigation 1992 & ESA Navipedia *Receiver Autonomous Integrity Monitoring (RAIM)*（冗余最小二乘奇偶残差卡方检验、故障特征斜率 $\text{Slope}$ 与保护水平外推公式）。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [019 不确定性与协方差](019-covariance.md) · [031 GNSS 与 RTK](031-gnss.md) · [034 卡尔曼滤波](034-kalman-filter.md) · [037 激光雷达定位](037-lidar-localization.md) · [080 功能安全与 SOTIF](080-functional-safety-sotif.md) · [088 故障降级](088-degradation.md) · [返回专题总目录](../catalog.md)
