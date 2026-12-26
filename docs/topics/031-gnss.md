# 031 GNSS 与 RTK 卫星定位：伪距钟差、载波整周模糊度与城市峡谷多径失效

测试车在环城高架开阔路段行驶时，车载 RTK 卫导模块一直稳定输出 `RTK_FIXED`（厘米级固定解），定位轨迹严丝合缝地贴在车道中线上；可刚拐下匝道进入两侧 $150\text{ m}$ 玻璃幕墙摩天大楼夹峙的商业街，方向盘明明端平直行，地图上的自车图标却在 $2\text{ s}$ 内横向跳出 $4.5\text{ m}$ 落进了对向车道。

**卫星从来没有给车发过一条写着“你在东三环主路第二车道”的消息。** 接收机拿到的只是一组受时钟偏差、大气折射与楼宇反射严重污染的电磁波传播观测量。要明白厘米级 RTK 为什么会在高楼间突然失守，必须拆开码伪距钟差联立方程、载波相位双差整周模糊度固定机制，以及观测几何因子（DOP）与非视距多径（NLOS）的耦合放大算式。

---

## 一、从码伪距单点定位到 RTK 载波相位整周模糊度

全球导航卫星系统（GNSS，涵盖北斗 BDS、GPS、Galileo、GLONASS）提供两类精度跨越两个数量级的底层无线电观测量：**码伪距（Code Pseudorange，米级噪声）**与**载波相位（Carrier Phase，毫米级噪声但含整周未知数）**[1, 2]。

```mermaid
flowchart LR
  SAT["多颗导航卫星 s_i<br/>发射测距码 + L1/L2 载波"] --> OBS["车载接收机原始观测<br/>码伪距 P_i (米级)<br/>载波相位 Φ_i (毫米级 + 整周未知数 N)"]
  BASE["地面 RTK 基准站 / NTRIP 网络<br/>已知精确坐标, 发送实时观测流"] --> DD["站星双差 (∇Δ)<br/>消去星钟差、接收机钟差<br/>与公共电离层/对流层延迟"]
  OBS --> DD
  DD --> FLOAT["实数滤波得浮点解 (Float)<br/>精度 ~0.2–0.5 m"]
  FLOAT --> LAMBDA["整数最小二乘搜索 (LAMBDA)<br/>+ Ratio 检验锁定整周数 N ∈ Z<br/>输出固定解 (Fixed, 1–2 cm)"]
```

### 1. 码伪距观测方程与接收机钟差四未知数

接收机将本地时钟读取的信号到达时刻减去卫星发射时刻，再乘光速 $c \approx 2.9979 \times 10^8\text{ m/s}$。由于车载石英晶振与卫星原子钟存在微秒至毫秒级不同步（仅 $10\text{ ns}$ 钟差就对应 $c \cdot 10^{-8}\text{ s} \approx 3.0\text{ m}$ 测距偏移！），加上电离层延迟 $I_i$、对流层延迟 $T_i$ 与多径反射误差 $M_i$，这个表观距离被称为**伪距（Pseudorange）** $P_i$ [1]：

$$P_i = \|\mathbf{s}_i - \mathbf{p}\|_2 + c(\delta t_r - \delta t^i) + I_i + T_i + M_i + \varepsilon_{P, i}$$

其中 $\mathbf{s}_i \in \mathbb{R}^3$ 为由广播星历解算的卫星瞬时位置，$\delta t^i$ 为星历给出的卫星钟差，待求未知量为**接收机天线三维位置 $\mathbf{p} = [x, y, z]^T$ 与接收机钟差等效距离 $b_r = c\,\delta t_r$（共 4 个未知数）**。因此在单一星座时间基准下，至少需要 **4 颗不共面的可见卫星**才能通过迭代线性化最小二乘解出单点位置（Single Point Positioning，开阔地水平精度通常为 $1.5\text{–}5.0\text{ m}$，无法分辨 $3.5\text{ m}$ 宽的车道）。

### 2. RTK 载波相位双差与整周模糊度（Integer Ambiguity）

要将精度从米级推进到车道内厘米级，实时动态差分定位（**RTK**）改用高频正弦载波本身做尺子。以 GPS L1 频段（$f_1 = 1575.42\text{ MHz}$）为例，其电磁波波长仅为：

$$\lambda_1 = \frac{c}{f_1} \approx \frac{2.99792458 \times 10^8}{1.57542 \times 10^9} \approx 0.1903\text{ m} \approx 19.0\text{ cm}$$

接收机锁相环能将不足一整周的相位小数部分测准到约 $0.01$ 周（即 **$1.9\text{ mm}$** 量级！），但它无法直接数出信号从两万公里外卫星飞到车顶一共转过了多少个**完整的波长整周数 $N_i \in \mathbb{Z}$**。

引入距自车 $10\text{–}20\text{ km}$ 以内、坐标精确已知的地面基准站 $B$，将移动站 $R$ 与基准站 $B$ 同时观测两颗卫星 $k, l$ 的载波相位做**站间—星间双差（Double Difference, $\nabla\Delta$）**：卫星钟差与接收机钟差被**严格代数消零**，强空间相关的电离层与对流层延迟也绝大部分相互抵消，得到简洁的双差载波观测方程：

$$\lambda \nabla\Delta \Phi_{BR}^{kl} = \nabla\Delta \rho_{BR}^{kl}(\mathbf{p}) + \lambda \nabla\Delta N_{BR}^{kl} + \nabla\Delta M_{\Phi} + \varepsilon_{\Phi}, \qquad \nabla\Delta N_{BR}^{kl} \in \mathbb{Z}$$

其中 $\nabla\Delta \rho_{BR}^{kl}(\mathbf{p})$ 为几何距离双差，$\nabla\Delta N_{BR}^{kl}$ 为必须取**严格整数**的双差整周模糊度。RTK 解算分为两步跳跃：

1. **浮点解（RTK Float）**：把 $\nabla\Delta N$ 先当成普通连续实数与位置 $\mathbf{p}$ 一起送入扩展卡尔曼滤波估计，随多历元卫星几何变化收敛到分米级（$0.2\text{–}0.5\text{ m}$）；
2. **固定解（RTK Fixed）**：利用浮点模糊度向量及其协方差矩阵，通过 **LAMBDA（最小二乘模糊度去相关平差）** 算法在整数格网中搜索残差二次型最小的最优整数向量 $\check{\mathbf{N}} \in \mathbb{Z}^m$，并检验次优整数解与最优整数解的残差比值（Ratio Test，通常要求 $\frac{\|\hat{\mathbf{N}} - \check{\mathbf{N}}_2\|_{Q_{\hat{N}}}^2}{\|\hat{\mathbf{N}} - \check{\mathbf{N}}_1\|_{Q_{\hat{N}}}^2} \ge 3.0$）。一旦 Ratio 达标把 $\nabla\Delta N$ 钉死为整数，约 $19\text{ cm}$ 的标尺刻度瞬间锁死，定位精度跃迁至 **$1\text{–}2\text{ cm}$**！

---

## 二、城市峡谷为什么会崩：多径/NLOS、周跳与几何放大算例

高楼峡谷同时从三个物理环节摧毁上述 RTK 链条 [2, 3]：

- **非视距绕行反射（NLOS）与多径干涉（Multipath）**：街道两侧高楼挡住了卫星直达视线，玻璃幕墙把信号反射一折才送进车顶天线。注意：**双差（$\nabla\Delta$）只能消除基准站与车端共有的大气和钟差，绝不能消除车端独有的大厦反射额外路程 $\Delta L_{\text{NLOS}}$！**
- **频繁遮挡引发周跳（Cycle Slip）与错误固定（Wrong Fix）**：行道树冠、天桥横梁不断打断载波锁相环，整周计数 $N$ 瞬间跳丢几十周；若多径污染导致浮点协方差失真，LAMBDA 搜索可能把整周数**错锁到隔壁错误的整数格点上**（例如错锁 $3$ 周），此时接收机状态字依然骄傲地报着 `RTK_FIXED` 与极小标准差，实际坐标却已硬生生平移了半米到一米多！
- **卫星几何窄带退化（高 HDOP）**：两侧横向卫星全被大楼遮死，头顶可见星排成沿街道走向的一条窄缝，使横向误差放大倍数暴涨。

### 算例 1：单侧 $6.0\text{ m}$ 多径绕行如何同时欺骗位置与钟差（零残差陷阱）

先用一维简化双站模型看清“残差为零却算错位置”的机制：设两颗卫星投影在横向轴 $x_1 = 0\text{ m}$ 与 $x_2 = 100.0\text{ m}$ 处，车辆真实横向位置在 $x^* = 40.0\text{ m}$，接收机共同钟差等效距离为 $b^* = 10.0\text{ m}$。

- **无多径正常情况**：两路伪距为 $P_1 = x^* + b^* = 50.0\text{ m}$，$P_2 = (100.0 - x^*) + b^* = 70.0\text{ m}$。联立两式精确解得 $\hat{x} = \frac{P_1 - P_2 + 100}{2} = 40.0\text{ m}$，$\hat{b} = \frac{P_1 + P_2 - 100}{2} = 10.0\text{ m}$。
- **右侧卫星被幕墙反射多走 $\Delta L = +6.0\text{ m}$（延迟 $20\text{ ns}$）**：读数变为 $P_1 = 50.0\text{ m},\ P_2 = 76.0\text{ m}$。代入同一方程组解得：

    $$\hat{x} = \frac{50.0 - 76.0 + 100.0}{2} = \mathbf{37.0\text{ m}}\ (\text{横向偏离 }-3.0\text{ m}!), \qquad \hat{b} = \frac{50.0 + 76.0 - 100.0}{2} = \mathbf{13.0\text{ m}}$$

    不仅车辆位置横跳了整整一条车道的宽度（$-3.0\text{ m}$），而且代回检验 $\hat{x} + \hat{b} = 50.0 = P_1$、$100 - \hat{x} + \hat{b} = 76.0 = P_2$，**两条观测方程的拟合残差全等于 $0$**！在卫星数刚好等于未知数（无冗余自由度）的峡谷深处，接收机内部根本没有任何残差告警线索。

### 算例 2：街道窄缝观测几何（DOP）把 $1\text{ m}$ 测距误差放大为 $5.76\text{ m}$ 横移

在真实三维定位中，将伪距观测在当前估计位置线性化，得到视线单位方向余弦组成的几何设计矩阵 $G \in \mathbb{R}^{m \times 4}$。在独立同分布零均值测距方差 $\sigma_{\text{URE}}^2$ 假设下，状态误差协方差为 $\operatorname{Cov}(\Delta\mathbf{x}) = \sigma_{\text{URE}}^2 (G^T G)^{-1}$，对角线元素的平方根之和即**精度衰减因子（DOP，如水平精度因子 HDOP）**[3]。

构造一个直观的二维局部水平面几何对照（设钟差已消去，第一条视线沿街道纵向给出 $\Delta x = e_1$，第二条视线与纵向夹角为 $\theta$ 给出 $\cos\theta\,\Delta x + \sin\theta\,\Delta y = e_2$），解出横向位置误差 $\Delta y$：

$$\Delta y = \frac{e_2 - \cos\theta \cdot e_1}{\sin\theta}$$

设纵向测量无误差（$e_1 = 0$），第二颗星仅存在 $e_2 = 1.00\text{ m}$ 的多径误差：

- **开阔路口（两星正交，$\theta = 90^\circ$）**：$\sin 90^\circ = 1.0 \implies \Delta y = \mathbf{1.00\text{ m}}$（无几何放大）；
- **高楼峡谷（横向低仰角星全被遮挡，两星夹角缩至 $\theta = 10^\circ$）**：$\sin 10^\circ \approx 0.17365 \implies \Delta y = \frac{1.00}{0.17365} \approx \mathbf{5.76\text{ m}}$！
- **同理，在 RTK 载波固定解中**：若 L1 载波发生仅 **$\Delta N = 3$ 周（$3 \times 0.1903 \approx 0.571\text{ m}$）** 的错误模糊度固定，叠加峡谷横向几何放大系数 $1/\sin 20^\circ \approx 2.92$，固定解坐标也会静默横移 $0.571 \times 2.92 \approx \mathbf{1.67\text{ m}}$，足以让自车骑上隔壁车道线。

---

## 三、车顶天线到后轴中心的杆臂转换（Lever-Arm Effect）

即使 RTK 天线相位中心在地球坐标系（如 WGS84 转局部东北天 ENU 系 $\mathcal{W}$）拿到了真真正正的 $1\text{ cm}$ 精度，下游规划器控制的也不是车顶天线，而是**车辆后轴中心** $\mathbf{p}_{\text{ego}}$。

设天线在车体系 $\mathcal{B}$ 中相对于后轴中心的安装偏移向量（杆臂）为 $\mathbf{l}_{\mathcal{B}} = [l_x, l_y, l_z]^T$（例如前移 $l_x = 0.80\text{ m}$、高出后轴 $l_z = 1.40\text{ m}$），自车当前三维姿态旋转矩阵为 $R_{\mathcal{W}\mathcal{B}}$（由 INS/IMU 融合给出），则后轴中心位置必须通过刚体杆臂扣除求得：

$$\mathbf{p}_{\text{ego}}^{(\mathcal{W})} = \mathbf{p}_{\text{ant}}^{(\mathcal{W})} - R_{\mathcal{W}\mathcal{B}} \, \mathbf{l}_{\mathcal{B}}$$

**姿态误差通过杆臂直接污染位置**：若车辆驶上横坡或姿态估计存在 $\Delta\phi = 3.0^\circ$（$\approx 0.0524\text{ rad}$）的横滚角误差，高达 $l_z = 1.40\text{ m}$ 的车顶天线垂直杆臂就会在横向投影出 $l_z \sin(3.0^\circ) \approx 1.40 \times 0.0523 \approx \mathbf{7.3\text{ cm}}$ 的额外横向偏移；若单天线 GNSS 在低速停车时航向角漂了 $5^\circ$，纵向杆臂 $l_x = 0.80\text{ m}$ 也会带来 $7.0\text{ cm}$ 横移（工程上常配前后/左右双天线测姿基线锁死航向角）。

---

## 四、失效边界与工程权衡

1. **绝不可单靠接收机自报协方差做融合权重**：许多商用 GNSS/RTK 板卡输出的 `position_covariance` 字段属于**内部形式精度（Formal Accuracy，仅由无偏白噪声假设乘 DOP 算出）**[3]。在城市峡谷发生镜面反射或模糊度错固定时，它自报的标准差可能低至 $0.03\text{ m}$，实际误差却是 $2.5\text{ m}$。若下游卡尔曼滤波器或因子图盲信这 $0.03\text{ m}$ 的极小方差，整条平滑轨迹会被一把拽进大楼里（必须配合新息卡方门限 $\chi^2$ Gating 或激光/视觉地图残差交叉校验，见 [034 卡尔曼滤波](034-kalman-filter.md) 与 [040 定位完整性](040-localization-integrity.md)）。
2. **地下车库、长隧道与高架桥底的完全盲区**：双层高架下层辅路与隧道内卫星信号完全遮断，退出隧道瞬间接收机重新搜星、收敛浮点解再重新固定整周模糊度往往需要 **$5\text{–}30\text{ s}$**（冷启动或无双频宽巷辅助时更久），这段窗口期内定位全靠 IMU、轮速与视觉/激光特征接管。
3. **大地坐标基准（Datum）与地图历元错配**：RTK 移动站输出的坐标严格依附于所连 NTRIP 基准站采用的参考框架（如 CGCS2000、WGS84 或 ITRF2014，板块漂移每年可达数厘米）。若高精地图三年前按旧基准站坐标采集，而今日接入的云端虚拟参考站（VRS）切换了基准框架或存在分米级站址标定偏差，全城道路都会出现恒定的几十厘米系统平移。

---

## 参考来源

- **[1]** European Space Agency (ESA) Navipedia, *GNSS Basic Observables & Pseudorange Positioning Equations*（码伪距与载波相位观测方程、钟差与大气误差项建模）。
- **[2]** P.J.G. Teunissen, *The Least-Squares Ambiguity Decorrelation Adjustment: A Method for Fast GPS Integer Ambiguity Estimation (LAMBDA)*, Journal of Geodesy 1995；以及 ESA Navipedia *Multipath & RTK Fundamentals*（站星双差消元、整周模糊度固定与多径误差边界）。
- **[3]** ESA Navipedia, *Positioning Error & Dilution of Precision (DOP)*（线性化几何矩阵 $(G^TG)^{-1}$、形式精度与实测精度区分）。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [018 车体与地图坐标](018-coordinate-frames.md) · [032 惯性测量 IMU](032-inertial-measurement.md) · [034 卡尔曼滤波](034-kalman-filter.md) · [040 定位完整性](040-localization-integrity.md) · [返回专题总目录](../catalog.md)
