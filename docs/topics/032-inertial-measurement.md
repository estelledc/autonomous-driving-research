# 032 惯性测量（IMU）：比力重力耦合、机体系预积分与三次方漂移账本

车辆以 $80\text{ km/h}$ 驶入一条全长 $2\text{ km}$ 的山体隧道，车顶 GNSS 信号瞬间归零；与此同时，车载激光雷达每 $100\text{ ms}$（$10\text{ Hz}$）才扫完一圈，相机每 $33\text{ ms}$（$30\text{ Hz}$）才曝光一帧。在这几十毫秒的传感器空白期乃至整段卫星盲区内，唯一能以 **$100\text{–}400\text{ Hz}$** 持续不间断感知车身自身旋转与加减速、且完全不受隧道黑暗、暴雪或玻璃反光干扰的器件，就是焊死在底盘上的六轴**惯性测量单元（IMU）**。

然而 IMU 也是自动驾驶里最不能“单独长期相信”的传感器：把它静静平放在办公桌上，它的 $Z$ 轴加速度计读数不是 $0$，而是约 $+9.81\text{ m/s}^2$；只要姿态倾角估偏了区区 $1^\circ$，或者陀螺仪带着每秒 $0.02^\circ$ 的微小零偏，不加外部观测拉住它，纯惯性推算在 $30\text{ s}$ 内就能把静止的车算到二十多米开外。

---

## 一、六轴 IMU 物理测量方程：为什么静止在桌上读出 $+9.81\text{ m/s}^2$？

车载六轴 MEMS IMU 由三轴**陀螺仪（Gyroscope）**与三轴**加速度计（Accelerometer）**正交封装而成。约定局部世界参考系 $\mathcal{W}$ 的 $Z$ 轴竖直向上，重力加速度向量为 $\mathbf{g}_{\mathcal{W}} = [0,\ 0,\ -9.81]^T\text{ m/s}^2$；传感器机体系为 $\mathcal{B}$，机体系到世界系的旋转矩阵为 $R_{\mathcal{W}\mathcal{B}} \in SO(3)$。忽略微弱的地球自转哥氏项（约 $7.29 \times 10^{-5}\text{ rad/s} \approx 15^\circ/\text{h}$，远小于普通车载 MEMS 陀螺随机噪声），两路原始测量值 $\tilde{\boldsymbol{\omega}}_{\mathcal{B}}$ 与 $\tilde{\mathbf{f}}_{\mathcal{B}}$ 的标准物理观测模型为 [1, 2, 3]：

$$\begin{aligned}
\tilde{\boldsymbol{\omega}}_{\mathcal{B}}(t) &= \boldsymbol{\omega}_{\mathcal{B}}(t) + \mathbf{b}_g(t) + \mathbf{n}_g(t) \quad (\text{单位: }\text{rad/s}) \\
\tilde{\mathbf{f}}_{\mathcal{B}}(t) &= R_{\mathcal{W}\mathcal{B}}^T(t) \Big(\mathbf{a}_{\mathcal{W}}(t) - \mathbf{g}_{\mathcal{W}}\Big) + \mathbf{b}_a(t) + \mathbf{n}_a(t) \quad (\text{单位: }\text{m/s}^2)
\end{aligned}$$

把加速度计的式子看透，就不会再踩重力的坑：

1. **加速度计测的不是运动加速度 $\mathbf{a}_{\mathcal{W}}$，而是“比力（Specific Force）”**——即除万有引力外，外部支撑面通过弹簧质量块施加给传感器的单位质量非引力合力 $(\mathbf{a}_{\mathcal{W}} - \mathbf{g}_{\mathcal{W}})$ 在机体系上的投影 [1]：
    - **平放桌面静止时**：真实运动加速度 $\mathbf{a}_{\mathcal{W}} = \mathbf{0}$，两系对齐 $R_{\mathcal{W}\mathcal{B}} = I$，桌面向上顶住质量块抵消重力，故理想读数为 $\mathbf{0} - [0, 0, -9.81]^T = [0,\ 0,\ +9.81]^T\text{ m/s}^2$（正契合 ROS `REP-145` 标准约定 [1]）；
    - **真空自由落体时**：$\mathbf{a}_{\mathcal{W}} = \mathbf{g}_{\mathcal{W}}$，弹簧不受任何外力形变，尽管物体正以 $9.81\text{ m/s}^2$ 向下加速坠落，三轴加速度计读数反而等于 **$\mathbf{0}$**！
2. **慢变零偏（Bias）$\mathbf{b}_g, \mathbf{b}_a$ 与白噪声 $\mathbf{n}_g, \mathbf{n}_a$**：$\mathbf{n}_g, \mathbf{n}_a$ 是零均值高斯测量白噪声；而 $\mathbf{b}_g(t), \mathbf{b}_a(t)$ 是随温度、供电电压与器件老化缓慢游走的零偏（通常建模为随机游走 $\dot{\mathbf{b}}_g = \mathbf{n}_{bg},\ \dot{\mathbf{b}}_a = \mathbf{n}_{ba}$）[2, 3]。每次车辆重新上电或芯片温升 $15^\circ\text{C}$，零偏都会移动，因此绝不能只在出厂时扣一个固定常数，必须在滤波器或因子图中把 $[\mathbf{b}_a, \mathbf{b}_g]$ 作为实时状态量在线联合估计！

---

## 二、捷联惯导递推链与因子图 IMU 预积分机制

已知上一时刻 $t_k$ 的世界系状态 $(R_k, \mathbf{v}_k, \mathbf{p}_k)$ 及当前零偏估计 $(\hat{\mathbf{b}}_g, \hat{\mathbf{b}}_a)$，经过采样步长 $\Delta t$（如 $200\text{ Hz}$ 对应 $\Delta t = 0.005\text{ s}$），**捷联惯导（Strapdown INS）**必须严格按“**先积旋转姿态 $\to$ 再转系抠掉重力 $\to$ 最后二次积分速度与位置**”的因果链解算 [2, 4]：

```mermaid
flowchart LR
  GYRO["陀螺角速度 ω̃_B - b̂_g"] --> ROT["1. SO(3) 姿态积分<br/>R_{k+1} = R_k Exp(ω̂ Δt)"]
  ACC["加速度计比力 f̃_B - b̂_a"] --> GRAV["2. 转至世界系并加重力向量<br/>â_W = R_k (f̃_B - b̂_a) + g_W"]
  ROT --> GRAV
  GRAV --> VEL["3. 一次积分更新速度<br/>v_{k+1} = v_k + â_W Δt"]
  VEL --> POS["4. 二次积分更新位置<br/>p_{k+1} = p_k + v_k Δt + ½ â_W Δt²"]
```

离散步推进方程（中值或欧拉一阶形式）写作：

$$\begin{aligned}
R_{k+1} &= R_k \operatorname{Exp}\Big((\tilde{\boldsymbol{\omega}}_k - \hat{\mathbf{b}}_g)\Delta t\Big) \\
\hat{\mathbf{a}}_{\mathcal{W}, k} &= R_k (\tilde{\mathbf{f}}_k - \hat{\mathbf{b}}_a) + \mathbf{g}_{\mathcal{W}} \\
\mathbf{v}_{k+1} &= \mathbf{v}_k + \hat{\mathbf{a}}_{\mathcal{W}, k}\Delta t, \qquad \mathbf{p}_{k+1} = \mathbf{p}_k + \mathbf{v}_k \Delta t + \frac{1}{2}\hat{\mathbf{a}}_{\mathcal{W}, k}\Delta t^2
\end{aligned}$$

其中 $\operatorname{Exp}(\boldsymbol{\phi}) = \exp([\boldsymbol{\phi}]_\times) \in SO(3)$ 为李代数旋转向量到旋转矩阵的罗德里格斯指数映射（三维旋转不可交换，绝不能把三个欧拉角直接做标量累加）。

### 为什么视觉/激光紧耦合 SLAM 必须做“IMU 预积分（Preintegration）”？

在 **VINS-Mono** [2, §IV-B] 与 **LIO-SAM** [3, §III-B] 等滑动窗口因子图优化器中，两帧相机或激光关键帧 $[t_i, t_j]$ 之间夹着 $10\text{–}40$ 帧高频 IMU 数据。注意看上面的 $\hat{\mathbf{a}}_{\mathcal{W}, k}$：它乘了世界系姿态 $R_k$！如果直接按世界系积分，每当非线性优化器微调了一次起始关键帧姿态 $R_i$，中间几十帧 IMU 都得从头重新积分一遍。

Forster 等人提出的流形 **IMU 预积分**通过把 $R_i^T$ 乘到等式左边，将重力项与起始位姿 $(R_i, \mathbf{v}_i, \mathbf{p}_i)$ 剥离开，只利用 $[t_i, t_j]$ 区间内的局部机体系测量累积三个与起始世界位姿无关的相对运动观测量 $(\Delta R_{ij}, \Delta \mathbf{v}_{ij}, \Delta \mathbf{p}_{ij})$：

$$\Delta R_{ij} = \prod_{k=i}^{j-1} \operatorname{Exp}\big((\tilde{\boldsymbol{\omega}}_k - \hat{\mathbf{b}}_g)\Delta t\big), \quad \Delta \mathbf{v}_{ij} = R_i^T (\mathbf{v}_j - \mathbf{v}_i - \mathbf{g}_{\mathcal{W}}\Delta t_{ij}), \quad \Delta \mathbf{p}_{ij} = R_i^T \left(\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i\Delta t_{ij} - \frac{1}{2}\mathbf{g}_{\mathcal{W}}\Delta t_{ij}^2\right)$$

甚至当优化器微调零偏 $\hat{\mathbf{b}} \leftarrow \hat{\mathbf{b}} + \delta\mathbf{b}$ 时，也无需重新遍历原始帧，直接用预存的一阶雅可比矩阵线性修正 $\Delta R_{ij} \leftarrow \Delta R_{ij}\operatorname{Exp}\big(\frac{\partial \Delta R_{ij}}{\partial \mathbf{b}_g}\delta\mathbf{b}_g\big)$ [2]，从而把几百赫兹的惯导约束变成了因子图里两个相邻状态节点之间的一条轻量二元边。

---

## 三、不跳步算例：二次方加速度漂移 vs 三次方陀螺重力泄漏漂移

很多人背过“IMU 位置误差随时间平方 $t^2$ 增长”，却忽略了在实车纯惯导推算中，**真正起主导破坏作用的往往是陀螺仪零偏通过重力耦合产生的 $t^3$ 三次方位置漂移！** 下面把一条隧道盲开 $T = 30\text{ s}$ 的三项误差账本逐项手算清楚（设初始静止或匀速初值完全无偏，期间无任何外部观测校正）：

### 1. 加速度计常值残余零偏 $b_a$：二次方增长 $\frac{1}{2} b_a t^2$

设姿态完全准确，但纵向加速度计存在残余未扣净零偏 $b_a = 0.020\text{ m/s}^2$（仅约 $2\text{ mg}$，两千分之一重力加速度）：

$$\Delta v_a(t) = \int_0^t b_a \,\mathrm{d}\tau = b_a t, \qquad \Delta p_a(t) = \int_0^t b_a \tau \,\mathrm{d}\tau = \frac{1}{2} b_a t^2$$

- $t = 5\text{ s}$：$\Delta v_a = 0.10\text{ m/s}$，$\Delta p_a = \mathbf{0.25\text{ m}}$；
- $t = 10\text{ s}$：$\Delta v_a = 0.20\text{ m/s}$，$\Delta p_a = \mathbf{1.00\text{ m}}$；
- $t = 30\text{ s}$：$\Delta v_a = 0.60\text{ m/s}$，$\Delta p_a = 0.5 \times 0.020 \times 900 = \mathbf{9.00\text{ m}}$。

注意：**把 IMU 采样频率从 $100\text{ Hz}$ 提高到 $1000\text{ Hz}$ 对消除这项 $9.00\text{ m}$ 漂移毫无帮助**——积分步长变细 $\frac{1}{10}$、累加步数增 $10$ 倍，总积分时间 $30\text{ s}$ 与常值偏差 $b_a$ 乘积丝毫未变。

### 2. 初始俯仰/横滚角常值估计偏差 $\delta\theta_0 = 1.0^\circ$：重力投影泄漏

设车辆实际水平静止（$\tilde{\mathbf{f}}_{\mathcal{B}} = [0, 0, +9.81]^T\text{ m/s}^2$），但进入隧道瞬间初始俯仰角估偏了恒定 $\delta\theta_0 = 1.0^\circ$（$\approx 0.01745\text{ rad}$）。系统误以为车头翘起了 $1^\circ$，将竖直比力旋转到世界系扣重力时，会在水平方向凭空漏出一个恒定虚假加速度：

$$\Delta a_{\text{tilt}} = g \cdot \sin(1.0^\circ) \approx 9.81 \times 0.017452 \approx \mathbf{0.1712\text{ m/s}^2}$$

看这个量级：**仅仅 $1^\circ$ 的倾角误差，就等效于注入了比上面 $0.020\text{ m/s}^2$ 大 $8.5$ 倍的水平加速度偏差！** 仅仅维持 $10\text{ s}$，位置就会漂出 $\frac{1}{2} \times 0.1712 \times 10^2 \approx \mathbf{8.56\text{ m}}$（$30\text{ s}$ 更达 $77.0\text{ m}$）！

### 3. 陀螺仪俯仰/横滚轴常值零偏 $b_g$：致命的三次方增长 $\frac{1}{6} g b_g t^3$

更一般地，设进入隧道时姿态完全准确（$\delta\theta(0) = 0$），但俯仰轴陀螺仪存在微小常值零偏 $b_g = 0.020^\circ/\text{s}$（换算弧度：$b_g = 0.020 \times \frac{\pi}{180} \approx 3.4907 \times 10^{-4}\text{ rad/s}$，这是典型车载工业级 MEMS 陀螺温漂量级）：

1. **一次积分产生线性增长的倾角误差**：$\delta\theta(t) = \int_0^t b_g \,\mathrm{d}\tau = b_g t$（$30\text{ s}$ 时倾角累计偏了 $0.60^\circ$）；
2. **倾角误差把竖直重力泄漏到水平轴**（小角度近似 $\sin\delta\theta \approx \delta\theta$）：$\Delta a_{\text{horiz}}(t) \approx g \cdot \delta\theta(t) = g b_g t$；
3. **对斜坡加速度再做两次时间积分得到速度与位置误差**：

    $$\Delta v_g(t) = \int_0^t g b_g \tau \,\mathrm{d}\tau = \frac{1}{2} g b_g t^2, \qquad \Delta p_g(t) = \int_0^t \frac{1}{2} g b_g \tau^2 \,\mathrm{d}\tau = \mathbf{\frac{1}{6} g b_g t^3}$$

代入 $g = 9.81\text{ m/s}^2,\ b_g = 3.4907 \times 10^{-4}\text{ rad/s}$ 对比不同断网时长：

| 纯惯导推算时长 $t$ | 累计倾角误差 $b_g t$ | 加速度零偏项 $\frac{1}{2}b_a t^2$ | 陀螺重力泄漏项 $\frac{1}{6}g b_g t^3$ | 两项叠加总水平漂移 |
|---:|---:|---:|---:|---:|
| $5\text{ s}$ | $0.10^\circ$ | $0.25\text{ m}$ | $0.07\text{ m}$ | **$0.32\text{ m}$** |
| $10\text{ s}$ | $0.20^\circ$ | $1.00\text{ m}$ | $0.57\text{ m}$ | **$1.57\text{ m}$** |
| $30\text{ s}$ | $0.60^\circ$ | $9.00\text{ m}$ | **$15.41\text{ m}$** | **$24.41\text{ m}$** |
| $60\text{ s}$ | $1.20^\circ$ | $36.00\text{ m}$ | **$123.28\text{ m}$** | **$159.28\text{ m}$** |

这就是为什么纯车载 MEMS IMU 只能在 $0.1\text{–}2.0\text{ s}$ 尺度内充当极高精度的帧间运动桥梁与激光点云去畸变骨架（见 [017 运动畸变](017-motion-distortion.md)），一旦跨越数十秒长隧道，必须引入轮速里程计（约束纵向速度）、相机视觉特征或激光雷达墙面几何来持续锁住速度和俯仰/横滚倾角。

---

## 四、失效边界与工程权衡

1. **横滚/俯仰与航向（Yaw）的可观性不对称**：车辆静止在水平路面时，重力向量 $\mathbf{g}_{\mathcal{W}}$ 是一把天然的铅垂线标尺——通过加速度计三轴比力读数可以直接算出横滚角（Roll）和俯仰角（Pitch）；但**绕重力铅垂轴旋转任意航向角（Yaw），加速度计读数纹丝不动**！对于测不出地球自转的车载 MEMS IMU，静止单点上电时**绝对航向角完全不可观**，必须靠双天线 GNSS 测姿、先验地图点云/视觉匹配，或车辆起步产生足够水平加减速配合 GNSS 速度方向才能激励收敛出航向角与陀螺 $Z$ 轴零偏 [2, §V]。
2. **持续加减速机动与重力方向的混淆**：部分低成本 AHRS（航姿参考系统）内部互补滤波器默认“长期平均比力方向就是竖直向上”。当汽车在长距离环形匝道持续转弯产生 $0.3g$ 向心加速度、或在高速公路长距离加速时，该简化假设会把水平惯性力误当成重力倾斜，算歪横滚与俯仰角；自动驾驶多传感器融合必须直接消费 IMU **原始未滤波的角速度与比力（Raw Gyro & Accel）**，在统一状态估计器中耦合轮速/位置观测解耦运动加速度与重力 [1, 4]。
3. **器件选型规格辨析与底盘振动混叠**：阅读 IMU 数据手册时，必须区分**零偏不稳定性（Bias Instability，单位 $^{\circ}/\text{h}$ 或 $\mu g$，决定长时漂移底线）**、**角度/速度随机游走（ARW / VRW，决定白噪声积分扩散速率）**、**比例因子误差（Scale Factor Error，如急转弯 $100^\circ/\text{s}$ 时 $0.5\%$ 比例偏差即产生 $0.5^\circ/\text{s}$ 瞬时误差）**与**输出采样率/模拟带宽** [5]。若 IMU 支架刚度不足与车身悬架发生高频共振，且硬件抗混叠低通滤波未对齐采样率，高频对称振动会在非线性姿态积分中整流成持续单向漂移（圆锥误差 Coning / 划桨误差 Sculling）。

---

## 参考来源

- **[1]** ROS Enhancement Proposal `REP-145`, *Conventions for IMU Sensor Drivers*（坐标系约定、静止比力 $+g$ 读数规范及原始测量与内部姿态估计区分）。
- **[2]** Tong Qin, Peiliang Li, Shaojie Shen, *VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator*, IEEE Transactions on Robotics 2018（馆藏 `[121]`，§IV-B 流形 IMU 预积分与一阶零偏雅可比修正、§V 视觉惯性尺度与重力方向初始化）。
- **[3]** Tixiao Shan et al., *LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping*, IROS 2020（馆藏 `[124]`，§III-B IMU 测量模型与因子图预积分因子）。
- **[4]** VectorNav Technologies, *Inertial Navigation Primer — Theory of Operation (GNSS/INS)* & *Specifications and Error Budgets*（捷联姿态—重力—位置误差传递链路与器件误差预算指标定义）。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [017 运动畸变与去畸变](017-motion-distortion.md) · [031 GNSS 与 RTK](031-gnss.md) · [033 轮速里程计](033-wheel-odometry.md) · [034 卡尔曼滤波](034-kalman-filter.md) · [返回专题总目录](../catalog.md)
