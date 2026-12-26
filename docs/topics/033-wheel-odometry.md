# 033 轮速里程计：阿克曼转弯几何、非完整约束与轮胎打滑边界

上一篇算清了纯 IMU 在隧道断网 $30\text{ s}$ 会因二次与三次积分漂出二十多米。其实汽车底盘自带了一把无需额外花钱的地面接触尺子——四个车轮上的 ABS/ESP 轮速脉冲编码器与转向柱转角传感器。只要轮胎在地面上纯滚动，车轮每转一圈，轮心就实打实向前走过一个滚动周长，**直接给出一次积分后的线速度，彻底斩断了加速度二次积分的 $t^2$ 发散链**。

但“车轮转了多少角度”绝不直接等于“车身在地图上走了多少米”：转弯时左右轮本来就转得不一样快；胎压掉 $0.2\text{ bar}$ 或满载压扁轮胎会让滚动半径悄悄缩水；而在雨雪地砖或急加速起步时，车轮原地飞转、车身却几乎没动。吃透**轮速里程计（Wheel Odometry）**，就是要把从编码器脉冲到平面刚体位姿递推的运动学方程、非完整侧向零速约束以及比例/滑移失效算清楚。

---

## 一、从编码器脉冲到单轨自行车运动学与非完整约束

### 1. 脉冲计数、有效滚动半径与非驱动轴优选

磁电或霍尔轮速传感器在轮毂齿圈每转过一个齿时产生一次脉冲计数。设每转一圈总脉冲数为 $N_{\text{PPR}}$（乘用车 ABS 齿圈常见 $48$ 或 $96$ 齿，四倍频采样或电机旋变可达上千计数；若取自电机轴还需除以减速器传动比 $i_g$），在采样窗口 $\Delta t$ 内捕获有符号脉冲增量 $\Delta N$（需结合正交相位或挡位/电磁方向信号区分前进与倒车，低速濒停时某些普通霍尔传感器丢失方向符号是泊车里程计的经典坑），则车轮转角增量与纯滚动假设下的轮心轨迹弧长增量为：

$$\Delta \phi = \frac{2\pi}{N_{\text{PPR}}} \Delta N \quad (\text{rad}), \qquad \Delta s_w = r_{\text{eff}} \cdot \Delta \phi, \qquad v_w = r_{\text{eff}} \cdot \frac{\Delta \phi}{\Delta t} = r_{\text{eff}}\,\omega_w$$

这里的 **$r_{\text{eff}}$ 是有效滚动半径（Effective Rolling Radius）**，它既不等于轮胎自由卸载外半径，也不严格等于轮心离地静力受压高度，而是受胎压、车重载荷、温度及车速离心膨胀影响的标定参数。对于前驱或后驱两驱车，工程上优先选取**非驱动从动轴**的左右轮计算车速，因为从动轮不承受驱动扭矩，起步时远比驱动轮更不容易发生纵向打滑。

### 2. 阿克曼左右轮差速几何与单轨自行车运动学模型

选定车辆**后轴中心**作为车体系 $\mathcal{B}$ 参考原点（$X_{\mathcal{B}}$ 沿车身朝前、$Y_{\mathcal{B}}$ 朝左），设前后轴距为 $L$，左右后轮轮距（Track Width）为 $B$，车辆在水平面内的位姿为 $(x, y, \theta)$ [1]。

```mermaid
flowchart LR
  ENC["左右后轮脉冲 ΔN_L, ΔN_R<br/>+ 有效半径 r_eff"] --> WHEEL["左右后轮线速度 v_L, v_R<br/>后轴中心纵向速度 v = ½(v_L + v_R)"]
  STEER["转向角反馈 / 左右轮差速<br/>等效前轮转角 δ 或 ω = (v_R - v_L)/B"] --> KIN["平面无侧滑运动学递推<br/>ẋ = v cosθ, ẏ = v sinθ, θ̇ = ω"]
  WHEEL --> KIN
  KIN --> NHC["非完整约束 (NHC) + 零速更新 (ZUPT)<br/>v_{y,B} ≈ 0, v_{z,B} ≈ 0 锁死 IMU 横垂向漂移"]
```

在**低速、平面、轮胎无侧向滑动**的阿克曼（Ackermann）转向条件下，整车绕后轴延长线上的瞬时旋转中心（ICR，距后轴中心横向距离为转弯半径 $R$）转动，角速度为 $\omega = \dot{\theta}$：

1. **左右后轮天然差速关系**（以左转 $\omega > 0$ 为例，左后轮在内圈半径 $R - B/2$，右后轮在外圈半径 $R + B/2$）：

    $$v_L = \omega \left(R - \frac{B}{2}\right), \qquad v_R = \omega \left(R + \frac{B}{2}\right)$$

    两式相加除以 $2$ 与相减除以 $B$，立即给出**后轴中心纵向线速度 $v$ 与横摆角速度 $\omega$**：

    $$v = \frac{v_L + v_R}{2} = \omega R, \qquad \omega = \dot{\theta} = \frac{v_R - v_L}{B}$$

2. **与等效前轮转角 $\delta$ 的单轨自行车模型（Bicycle Model）等价式** [1]：将左右前轮折合为前轴中心一个虚拟车轮，等效前轮转角 $\delta$（注意 $\delta \approx \delta_{\text{sw}} / i_{\text{steer}}$，方向盘转角 $\delta_{\text{sw}}$ 与车轮转角之间隔着约 $14:1 \sim 16:1$ 的转向传动比及阿克曼非线性连杆映射！）满足 $\tan\delta = L / R$，故连续运动学微分方程为：

    $$\dot{x} = v \cos\theta, \qquad \dot{y} = v \sin\theta, \qquad \dot{\theta} = \frac{v \tan\delta}{L}$$

### 3. 车载组合导航的两大定海神针：NHC 与 ZUPT

在 GNSS/INS/轮速紧耦合定位器中，轮速计除了直接提供纵向速度测量 $z_v = v$ 外，还附赠两条极具价值的虚拟运动学观测：

- **非完整运动学约束（Non-Holonomic Constraints, NHC）**：汽车不是气垫船，只要不发生剧烈侧滑漂移或弹跳离地，后轴中心在车体系下的**横向速度与垂向速度恒接近于零**（即虚拟观测 $\mathbf{z}_{\text{NHC}} = [v_{y, \mathcal{B}},\ v_{z, \mathcal{B}}]^T = [0,\ 0]^T + \boldsymbol{\varepsilon}_{\text{NHC}}$），能把隧道内 IMU 在横向与垂向的二次积分发散牢牢按死！
- **零速更新（Zero-Velocity Update, ZUPT）**：当四轮轮速连续为零且 IMU 角速度与比力方差均低于静止门限时，确知车辆完全停稳（如等红灯），立即向滤波器注入 $\mathbf{v}_{\mathcal{W}} = \mathbf{0}$ 与 $\boldsymbol{\omega}_{\mathcal{B}} = \mathbf{0}$ 强观测，当场现场标定并清零陀螺仪当前瞬时零偏 $\hat{\mathbf{b}}_g$！

---

## 二、不跳步算例：转弯圆弧积分、轮径失配诱发假转弯与滑移率误差

### 算例 1：左右轮差速自洽核验与精确圆弧积分 vs 欧拉折线误差

设自车轴距 $L = 2.80\text{ m}$，后轮距 $B = 1.60\text{ m}$，$t = 0$ 时位于局部原点 $(x_0, y_0, \theta_0) = (0, 0, 0)$。车辆保持等效前轮左转角 $\delta = \arctan(0.28) \approx 15.64^\circ$（转弯半径 $R = L / \tan\delta = 2.80 / 0.28 = 10.00\text{ m}$）、后轴中心速度 $v = 5.00\text{ m/s}$ 行驶 $\Delta t = 1.00\text{ s}$：

1. **检查左右后轮正常差速读数**：横摆角速度 $\omega = v / R = 5.00 / 10.00 = 0.50\text{ rad/s}$。左、右后轮真实纯滚动线速度分别为：

    $$v_L = 0.50 \times (10.00 - 0.80) = \mathbf{4.60\text{ m/s}}, \qquad v_R = 0.50 \times (10.00 + 0.80) = \mathbf{5.40\text{ m/s}}$$

    两轮存在 $0.80\text{ m/s}$（逾 $16\%$）的速度差，完全由转弯内外圈弧长差产生，绝不能看到 $v_L \neq v_R$ 就误报单侧车轮打滑。
2. **精确圆弧积分（Exact Arc Integration）vs 粗糙前向欧拉步（Forward Euler）**：
    在这 $\Delta t = 1.00\text{ s}$ 内，后轴中心走过的弧长为 $\Delta s = 5.00\text{ m}$，航向转过 $\Delta\theta = \omega\Delta t = 0.50\text{ rad}$（$\approx 28.65^\circ$）。当 $\omega \neq 0$ 时，对 $\dot{x} = v\cos(\theta_0 + \omega t),\ \dot{y} = v\sin(\theta_0 + \omega t)$ 解析积分得精确终点：

    $$\begin{aligned}
    x_1 &= x_0 + \frac{v}{\omega}\big(\sin(\theta_0 + \Delta\theta) - \sin\theta_0\big) = 10.00 \times \sin(0.50) \approx \mathbf{4.794\text{ m}} \\
    y_1 &= y_0 - \frac{v}{\omega}\big(\cos(\theta_0 + \Delta\theta) - \cos\theta_0\big) = 10.00 \times (1 - \cos 0.50) \approx \mathbf{1.224\text{ m}}
    \end{aligned}$$

    若低频采样代码偷懒用一阶前向欧拉公式 $x_1 \approx x_0 + v\cos\theta_0 \Delta t = 5.000\text{ m},\ y_1 \approx y_0 + v\sin\theta_0 \Delta t = 0.000\text{ m}$，仅仅 $1\text{ s}$ 横向就漏算了 **$1.224\text{ m}$**！因此在离散递推代码中，即使步长 $\Delta t = 0.02\text{ s}$，也应采用圆弧精确积分或中值航向角 $\bar{\theta} = \theta_k + \frac{1}{2}\Delta\theta$（Runge-Kutta 二阶：$x_{k+1} = x_k + \Delta s \cos\bar{\theta}$）。

### 算例 2：单侧胎压不足导致轮径仅差 $0.5\%$，直行 $100\text{ m}$ 硬拐偏 $17.9^\circ$

- **双轮同比例偏大 $+1.0\%$**：真实有效半径 $r^* = 0.3000\text{ m}$，软件配置为 $\hat{r} = 0.3030\text{ m}$。车辆真实直行 $100.0\text{ m}$ 时，里程计计为 $101.0\text{ m}$（纯纵向 $1\%$ 比例尺误差）。
- **单侧胎压亏气导致左右轮径不对称 $0.5\%$**：设左后轮因慢撒气有效半径缩至 $r_L^* = 0.2985\text{ m}$，右后轮正常 $r_R^* = 0.3000\text{ m}$，而软件对两轮统一使用名义半径 $\hat{r} = 0.3000\text{ m}$。当车辆真实笔直前进 $S = 100.0\text{ m}$ 时：
    左轮为了走满 $100.0\text{ m}$ 实际多转了圈数 $\phi_L = 100.0 / 0.2985 \approx 335.008\text{ rad}$，软件算出的左轮表观路程为 $\hat{s}_L = 0.3000 \times 335.008 = \mathbf{100.503\text{ m}}$，而右轮表观路程 $\hat{s}_R = \mathbf{100.000\text{ m}}$！
    若用双轮差速计算航向增量：

    $$\Delta\hat{\theta} = \frac{\hat{s}_R - \hat{s}_L}{B} = \frac{100.000 - 100.503}{1.60} \approx -0.314\text{ rad} \approx \mathbf{-18.0^\circ}$$

    明明笔直开了 $100\text{ m}$，差速航向却认为车向右拐了 $18^\circ$，横向轨迹终点更是偏出去十多米！这解释了为什么乘用车融合定位**只信任轮速计提供的纵向线速度标量 $v$，而把横摆角速度 $\omega$ 的主导权交给陀螺仪与地图配准**，并在直行 GNSS 良好路段在线自适应标定左右轮有效半径比例因子。

### 算例 3：湿滑环氧地坪起步纵向滑移率 $\kappa = 20\%$ 的里程过冲

在地下车库潮湿环氧地坪起步持续 $2.0\text{ s}$ 期间，驱动轮轮周线速度 $\hat{v}_w = r_{\text{eff}}\omega_w = 10.0\text{ m/s}$，而车身相对地面的真实纵向速度仅为 $v_x = 8.0\text{ m/s}$（纵向驱动滑移率 $\kappa = \frac{r_{\text{eff}}\omega_w - v_x}{r_{\text{eff}}\omega_w} = 20\%$）。两秒内轮速计积分报告前进了 $20.0\text{ m}$，真实车身仅前进了 $16.0\text{ m}$，瞬间产生 **$+4.0\text{ m}$** 纵向过冲；反之急刹触发 ABS 车轮近似抱死（$\omega_w \to 0$）滑行时，轮速计报告已经停稳，车身却仍在向前滑移。因此融合器必须对比 IMU 纵向比力积分加速度与轮速差分加速度 $\dot{v}_w$：一旦 $|\dot{v}_w - a_{x,\text{IMU}}|$ 突破物理附着极限（如 $> 1.2g$），立即调大轮速观测噪声方差 $R_v$ 或临时剔除轮速观测。

---

## 三、工程接口审查：开环指令、传感器反馈与同源重复融合

对接底盘 CAN 总线或 ROS 控制栈（如 `ros2_controllers` 的 `steering_controllers_library` [2]）时，拿到一个名为 `/odom` 的话题绝不能盲目接入定位器，必须核查三件事：

1. **闭环传感器反馈 vs 开环控制指令（`open_loop`）**：部分底盘控制器支持在无编码器反馈时直接拿上游下发的期望车速指令 $v_{\text{cmd}}$ 和转角指令 $\delta_{\text{cmd}}$ 积分输出 `open_loop` 里程计 [2]。遇到上坡动力受限、制动饱和或打滑时，控制意图与真实运动严重脱节，绝不可将控制指令当作独立物理测量。
2. **参考点坐标归算**：本篇公式全部推导自**后轴中心**。若激光雷达或定位主状态定义在车体几何中心或前保险杠，速度向量在转弯时满足刚体速度场变换 $\mathbf{v}_P = \mathbf{v}_{\text{rear}} + \boldsymbol{\omega} \times \mathbf{r}_{P/\text{rear}}$（前轴中心比后轴中心多出侧向速度分量 $\omega L$！）。
3. **禁止同源信息当作独立观测重复喂入滤波器**：如果底盘节点已经用左右轮编码器算出了 `/wheel_odom` 位姿与速度喂给 EKF，绝不能再把原始四轮轮速当作另一路“独立传感器”二次喂入同一个 EKF（详见下一篇 [034 卡尔曼滤波](034-kalman-filter.md) 的协方差过信坍缩机制）。

---

## 四、失效边界与工程权衡

1. **高速大侧向加速度下的轮胎侧偏角（Slip Angle）破缺**：单轨运动学模型与 NHC 假设车轮速度方向严格平行于车轮平面（$v_{y, \mathcal{B}} = 0$）。当车辆以 $100\text{ km/h}$ 过急弯或紧急麋鹿变道（侧向加速度 $> 0.4g$）时，橡胶轮胎弹性形变会产生 $2^\circ\text{–}6^\circ$ 的侧偏角 $\alpha$，后轴中心真实横向速度可达 $v \tan 3^\circ \approx 1.5\text{ m/s}$；此时若仍给 NHC 设死 $0.05\text{ m/s}$ 的极紧观测噪声，会把姿态与位置硬拉偏，必须切换到包含轮胎侧偏刚度的车辆动力学模型（见 [057 车辆模型](057-vehicle-models.md)）或随侧向加速度动态放宽 NHC 方差。
2. **坡道三维高程退化**：二维平面轮速里程计在驶上地下车库螺旋坡道（如坡度 $12\% \approx 6.8^\circ$）时，车轮滚过的是斜面斜边长 $\Delta s$，水平投影实为 $\Delta s \cos 6.8^\circ$，垂向爬升为 $\Delta s \sin 6.8^\circ$；必须在三维姿态矩阵 $R_{\mathcal{W}\mathcal{B}}$ 下将车体系三维速度 $[v,\ 0,\ 0]^T$ 旋转到世界系积分，才能正确追踪跨楼层高程变化。
3. **相对航位推算没有绝对锚点**：轮速计即使与顶级光纤陀螺仪组合（如机器人差速里程计 [3]），本质上依然是从初始位姿 $(x_0, y_0, \theta_0)$ 出发的路径积分（Dead Reckoning），对初始位置误差零纠正能力，且航向微小误差乘行驶里程后仍会线性发散，必须由 GNSS 或视觉/激光地图匹配提供全局绝对位姿锚定。

---

## 参考来源

- **[1]** `ros2_controllers` Documentation, *Mobile Robot Kinematics — Car-like Vehicles & Ackermann Steering*（平面无侧滑单轨自行车运动学方程与后轴参考点差速关系）。
- **[2]** ROS 2 Jazzy Control Documentation, *Steering Controllers Library*（驱动轮/转向位置状态反馈接口与 `open_loop` 开环里程计区分）。
- **[3]** WPILib Kinematics & Odometry Documentation, *Differential Drive Odometry*（编码器弧长与陀螺航向组合积分及其累积漂移边界）。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [018 车体与地图坐标](018-coordinate-frames.md) · [032 惯性测量 IMU](032-inertial-measurement.md) · [034 卡尔曼滤波](034-kalman-filter.md) · [057 车辆运动学与动力学模型](057-vehicle-models.md) · [返回专题总目录](../catalog.md)
