# 自动驾驶系统导论：从传感器信号到闭环决策

自动驾驶系统在真实物理时空中与周围交通连续博弈：传感器收到的是带噪声、有遮挡、滞后几十至几百毫秒的局部测量，算法必须在百毫秒预算内估计自车与周围参与者的三维状态、预测多模态交互演化、在动力学与安全约束下求解可行轨迹，并通过底盘执行器持续闭环修正偏差。

本书沿着同一辆车从路边起步、经过公交站遮挡区、汇入主路、绕过施工改道直至泊入车位的完整行程，将感知、定位、预测、规划、控制、端到端/VLA 学习以及闭环评测与车端工程串联成一套严密的定量体系。每一章从具体失效场景出发，交代清楚模块的输入输出维度与物理单位、核心数学方程与手算算例、一手论文或开源代码锚点，以及方法成立的前提与失效边界。

配套深入入口：六个具体工程现场的定量边界推演见[自动驾驶工程现场基础课](../foundations/business/index.md)；从像素投影到比例反馈、从双层网络反传到论文原表核验的逐行手算过程见三份完整算例（[从观测到控制](../examples/observation-to-control.md)、[九参数网络训练](../examples/neural-network-training.md)、[从输入到论文结论](../examples/from-input-to-paper.md)）；百篇细分机制查阅见[全部专题目录](../catalog.md)。

## 全书结构与导航

| 模块划分 | 核心章节 |
|---|---|
| **第一部分：观测、定位与空间表征** | [第一章 出发之前：驾驶任务、状态空间与闭环系统](#chapter-01) · [第二章 传感器物理与时空对齐](#chapter-02) · [第三章 状态估计与定位](#chapter-03) · [第四章 感知与三维场景表征](#chapter-04) |
| **第二部分：交互预测、约束规划与车辆控制** | [第五章 运动预测与多智能体交互](#chapter-05) · [第六章 运动规划：Frenet 解耦与轨迹优化](#chapter-06) · [第七章 车辆控制与实时链路](#chapter-07) |
| **第三部分：数据驱动学习、前沿架构与闭环评测** | [第八章 从数据中学会驾驶：模仿复合误差与微调](#chapter-08) · [第九章 端到端、VLA 与世界模型](#chapter-09) · [第十章 评测协议与统计证据](#chapter-10) |
| **第四部分：论文证据核验与车端系统工程** | [第十一章 论文精读方法论：从 UniAD 的架构与消融表开始](#chapter-11) · [第十二章 系统交付与工程闭环](#chapter-12) |

后半部分可随时切入[从经典理论进入前沿论文](#frontier-reading)与书末[核心术语与符号速查索引](#reading-index)。

---

<a id="chapter-01"></a>
## 第一章　出发之前：驾驶任务、状态空间与闭环系统

设定一段城市日常行程：自车从路边起步，经过停靠大巴的公交站，从匝道汇入主路，绕过半幅封闭的施工区，最终泊入狭窄车位。车载导航在出发前已经规划好了途经道路，但真正的自动驾驶计算在车轮转动那一刻才刚刚开始——大巴车头后方是否会突然走出横穿行人？主路左后方来车是减速让行还是加速抢行？施工锥桶收窄后的净空够不够车身扫掠通过？

### 1.1 路线（Route）、路径（Path）与轨迹（Trajectory）的三层解耦

工程接口与论文公式中严格区分三个几何与时空层次：

1. **路线（Route）**：拓扑路网图 $G = (V, E)$ 上的有向道路序列（如“学院路直行 $\to$ 北四环辅路右转汇入主路”），只规定宏观拓扑次序，不含车道内连续坐标；
2. **路径（Path）**：二维或三维空间中的连续参数曲线 $\mathbf{p}(s) = [x(s), y(s)]^T \in \mathbb{R}^2$（$s$ 为沿曲线累积弧长，单位：$\text{m}$），规定车轮在空间中沿哪条几何线行驶，**不包含时间与速度信息**；
3. **轨迹（Trajectory）**：绑定了时间戳的空间与运动状态序列 $\tau = \{[x_k, y_k, \psi_k, v_k, a_k]^T,\; t_k\}_{k=0}^N$，同时规定车辆**在什么时刻到达哪个位置、车头朝向哪里、以多大速度与加速度通过**。

<a id="same-path"></a>
以驶向公交站前的一段平直车道中心线为例（以当前车头位置为弧长原点 $s = 0$），对比空间路径完全重合但时间分配不同的两条恒速轨迹：

| 相对当前时刻 $t$ ($\text{s}$) | 轨迹 A（维持巡航 $v = 10\text{ m/s}$）纵向位置 | 轨迹 B（预防性降速至 $v = 5\text{ m/s}$）纵向位置 |
|---:|---:|---:|
| $0.0\text{ s}$ | $0.0\text{ m}$ | $0.0\text{ m}$ |
| $1.0\text{ s}$ | $10.0\text{ m}$ | $5.0\text{ m}$ |
| $2.0\text{ s}$ | $20.0\text{ m}$ | $10.0\text{ m}$ |

两条轨迹压过完全相同的空间直线（路径相同），但当 $t = 1.5\text{ s}$ 有行人从大巴前方探身进入车道（设冲突点位于 $s = 15\text{ m}$）时，轨迹 A 恰好与行人在同一时空点碰撞，而轨迹 B 此时尚在 $7.5\text{ m}$ 处且制动距离仅为轨迹 A 的四分之一。阅读规划代码（如 [Autoware Planning 架构文档](https://docs.autoware.org/main/design/autoware-architecture-v1/components/planning/)）时，务必先查清数据结构里的 `Path` 与 `Trajectory` 消息各自携带了哪些物理字段。

### 1.2 部分可观测性与连续闭环反馈

真实驾驶不是对着一张静态图片做一次性开环问答，而是一个受物理惯性约束的**部分可观测闭环控制系统**。

```mermaid
flowchart LR
  A["传感器原始测量 z_t"] --> B["状态估计与三维场景表征 x̂_t"]
  B --> C["多参与者交互与未来预测 Ŷ"]
  C --> D["受约束运动规划 τ*"]
  D --> E["横纵向反馈控制 u_t"]
  E --> F["车辆动力学与交通环境演化 x_{t+1}"]
  F --> A
```

理解这张图需要抓住两对核心物理区分：

- **真实状态（State $\mathbf{x}_t$）vs 传感器观测（Observation $\mathbf{z}_t$）**：状态是完整刻画运动与决策所需的最小物理量集合。例如平面刚体自车至少需要位姿与速度向量 $\mathbf{x}_{\text{ego}} = [x, y, \psi, v]^T$——两辆车处于同一个坐标 $(x, y)$，若航向角 $\psi$ 相差 $180^\circ$ 或车速 $v$ 相差 $20\text{ m/s}$，下一秒的可达区域截然不同。而观测 $\mathbf{z}_t$ 是传感器交出的带噪局部投影：被大巴挡住的行人客观存在于环境状态 $\mathbf{x}_t$ 中，却在当前相机观测 $\mathbf{z}_t$ 里完全不可见（$\mathcal{O} \neq \mathcal{S}$）。把“当前网络收到的观测”等同于“完整客观世界”，是一切盲区碰撞事故的起点。
- **开环推理 vs 闭环演化**：自车在时刻 $t$ 执行的控制动作 $\mathbf{u}_t$（转向角、驱动/制动力矩）不仅改变下一时刻的自车位姿与传感器视角，还会触发周围人类驾驶员的加减速或变道反应。一个在离线录像帧上误差极小的模型，尚未回答“如果自己在上一拍向右偏了 $0.3\text{ m}$，下一拍面对偏航画面能否平稳纠偏”。

### 1.3 单轮闭环的模块输入输出契约

无论系统采用显式模块化架构，还是将部分环节合并进同一个神经网络，单轮控制周期（典型如 $100\text{ ms}$）在物理上都必须完成下表规定的信息转换：

| 功能环节 | 核心输入（带物理量纲与时标） | 核心输出（交往下游的接口形态） |
|---|---|---|
| **传感器观测** | 场景反射光子、激光脉冲回波、毫米波差频信号、比力与角速度 | 带硬件同步时间戳 $t_{\text{exp}}$ 的图像张量、点云 $\{[x,y,z,I]\}$、径向多普勒测量与 IMU 帧 |
| **定位与状态估计** | 多源观测、历史状态先验、车辆运动学/惯导模型、地图特征 | 自车位姿与速度均值 $\hat{\mathbf{x}}_t \in SE(3)\times\mathbb{R}^3$ 及误差协方差矩阵 $P_t$ |
| **三维感知与表征** | 标定对齐后的多模态观测帧与历史时序缓存 | 3D 实例框与跟踪航迹、在线矢量车道图、BEV 特征图或三态 3D 占用网格（含未知掩码） |
| **运动预测** | 周围参与者历史轨迹、道路拓扑结构、（可选）自车候选动作 | 各参与者未来 $T_f$ 秒的多模态轨迹假设 $\{\hat{Y}^{(k)}, \hat{\pi}_k\}_{k=1}^K$ 及不确定性 |
| **运动规划** | 自车状态、障碍物预测与占用走廊、道路规则、车辆动力学边界 | 未来 $3\text{--}5\text{ s}$ 无碰撞且动力学可行的时空参考轨迹 $\tau^* = \{[x_i, y_i, \psi_i, v_i, a_i, t_i]\}$ |
| **控制与底盘执行** | 规划参考轨迹 $\tau^*$ 与高频局部里程计状态测量（$50\text{--}100\text{ Hz}$） | 前轮等效转角/方向盘转角请求 $\delta_{\text{cmd}}$、纵向加速度或油门/制动扭矩请求 |

当后文第 9 章讨论“端到端自动驾驶”时，首先就要对照这张表查清它的起点与终点：许多论文中的端到端模型输入多视角图像与导航指令、输出未来 $3\text{ s}$ 的 $6$ 个二维路点 $(x_i, y_i)$，它合并了感知、预测与路径规划，但**既没有省掉上游相机内外参标定与时间同步，也没有取代下游把离散路点变成方向盘力矩的底层控制器**。

### 1.4 运行设计域（ODD）与人机后备职责边界

任何自动驾驶系统的安全性主张都严格绑定在其**运行设计域（Operational Design Domain, ODD）**之内——即系统设计允许运行的道路等级（封闭高速 vs 城区混行路口）、最高车速、降水与能见度阈值、地图覆盖以及传感器完好状态。在晴天干燥低速园区取得的零接管统计，对大雨夜间 $100\text{ km/h}$ 高速工况没有任何外推效力。

同时必须厘清自动化分级（参考 [SAE J3016 / NHTSA 自动化分级说明](https://www.nhtsa.gov/vehicle-safety/automated-vehicle-safety)）中的**动态驾驶任务后备（DDT Fallback）职责归属**：

- **L2 组合驾驶辅助**：即便功能覆盖城区领航转弯与汇入，人类驾驶员仍承担全时段环境监控与即时接管兜底职责，系统遇到超出能力边界的场景可请求人工立即接管；
- **L4 限定域高度自动驾驶（如指定区域 Robotaxi）**：在声明的 ODD 范围内不依赖车内乘客接管；一旦系统检测到传感器失效或天气越出 ODD 边界，系统自身必须独立执行**最小风险策略（Minimal Risk Maneuver）**将车辆导入**最小风险状态（MRC，如平稳靠边停车并开启双闪）**。分级数字描述的是安全兜底责任的法律与工程划分，绝不能当作“算法模型智商排行榜”。

**延伸专题：** [001 遮挡行人：系统全景](../topics/001-occlusion.md) · [010 ODD：系统能力与运行条件](../topics/010-odd.md) · [091 辅助驾驶与 Robotaxi 职责边界](../topics/091-product-roles.md)

---

<a id="chapter-02"></a>
## 第二章　传感器物理与时空对齐：车究竟拿到了什么测量

自车驶近路边停靠的公交大巴。前视相机画面里大巴前方车道空无一人，激光雷达点云在大巴左侧车身形成一面致密点墙，大巴车头前方的阴影区没有任何激光回波。

此刻必须严格钉死一条认识论铁律：**物理世界里客观存在什么、传感器原始信号测到了什么、感知算法推断那里有什么，是三个完全不同的集合。** 大巴车头前方“没有回波点”，物理真相是**视线被车体刚性遮挡导致信息缺失（Unobserved）**，绝不等于“已观测确认无人（Free）”。

### 2.1 针孔相机投影矩阵与深度病态性

车载相机将三维场景反射光汇聚到二维感光靶面。设世界坐标系（或车体系）下某空间点为 $\mathbf{p}_w = [X_w, Y_w, Z_w]^T$（单位：$\text{m}$）。首先通过相机外参——旋转矩阵 $R \in SO(3)$ 与平移向量 $\mathbf{t} \in \mathbb{R}^3$——将其刚体变换至相机坐标系 $\mathbf{p}_c = [X_c, Y_c, Z_c]^T$（按视觉惯例，$X_c$ 向右、$Y_c$ 向下、$Z_c$ 沿光轴向前，要求 $Z_c > 0$）：

$$\mathbf{p}_c = R \mathbf{p}_w + \mathbf{t}$$

在消除了镜头径向与切向畸变（参见 [OpenCV 相机模型与标定规范](https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html)）的理想针孔模型下，三维相机坐标通过 $3 \times 3$ **相机内参矩阵 $K$** 齐次投影到像素平面 $(u, v)$：

$$s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = K (R \mathbf{p}_w + \mathbf{t}) = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix}, \qquad \text{其中尺度因子 } s = Z_c$$

展开齐次除法即得像素坐标显式方程：

$$u = f_x \frac{X_c}{Z_c} + c_x, \qquad v = f_y \frac{Y_c}{Z_c} + c_y$$

式中 $f_x, f_y$ 为等效像素焦距（物理焦距除以单个像元尺寸，单位：$\text{px}$），$(c_x, c_y)$ 为光轴与图像平面交点（主点，单位：$\text{px}$）。

这一投影公式直接决定了纯视觉感知的两条硬工程边界：

1. **单目射线投影不可逆与双目误差平方恶化**：对任意正比例系数 $\lambda > 0$，相机系点 $\lambda [X_c, Y_c, Z_c]^T$ 除以 $\lambda Z_c$ 后落入完全相同的像素 $(u, v)$。设 $f_x = 800\text{ px}, c_x = 640\text{ px}$，则 $(1, 0, 20)\text{ m}$ 与 $(2, 0, 40)\text{ m}$ 均投影至 $u = 680\text{ px}$。若引入基线间距为 $B$ 的水平对齐双目相机，由左右图横向像素视差 $d = u_L - u_R$ 恢复深度：

    $$Z_c = \frac{f_x B}{d} \implies \left|\frac{\partial Z_c}{\partial d}\right| = \frac{f_x B}{d^2} = \frac{Z_c^2}{f_x B}$$

    **测距误差随真实距离 $Z_c$ 的平方急剧放大！** 代入 $f_x = 800\text{ px}$、基线 $B = 0.25\text{ m}$（$f_x B = 200\text{ px}\cdot\text{m}$），假设立体匹配存在 $\Delta d = 1.0\text{ px}$ 的常见亚像素/纹理匹配抖动：
    - 在近处 $Z_c = 20\text{ m}$ 时（视差 $d = 10\text{ px}$），深度误差仅 $\Delta Z \approx \frac{20^2}{200}\times 1.0 = 2.0\text{ m}$；
    - 到中远距 $Z_c = 60\text{ m}$ 时（视差仅剩 $d = 3.33\text{ px}$），同样 $1\text{ px}$ 视差误差会导致深度跳变 $\Delta Z \approx \frac{60^2}{200}\times 1.0 = 18.0\text{ m}$！
2. **图像预处理与内参矩阵 $K$ 同步变换铁律**：端到端或 BEV 网络在送入骨干前常对原图做缩放（Resize）与裁剪（Crop）。若将 $1920 \times 1080$ 原图长宽各下采样一半至 $960 \times 540$，再去顶裁剪掉天空 $100\text{ px}$，则传给三维投影层的内参矩阵**必须同步左乘像素仿射变换矩阵**：

    $$K_{\text{new}} = \begin{bmatrix} 0.5 & 0 & 0 \\ 0 & 0.5 & -100 \\ 0 & 0 & 1 \end{bmatrix} K = \begin{bmatrix} 0.5 f_x & 0 & 0.5 c_x \\ 0 & 0.5 f_y & 0.5 c_y - 100 \\ 0 & 0 & 1 \end{bmatrix}$$

    训练或车端推理若改了图像分辨率却忘了同步更新 $K$，所有 3D 射线都会偏离真实物体位置。

### 2.2 激光雷达（LiDAR）与 FMCW 毫米波雷达的物理测量方程

主动传感器通过发射电磁波并解调回波直接测量几何与运动量，但各自带有独特的物理盲区：

#### 1. 飞行时间（ToF）激光雷达：精确测距、远距角稀疏与扫描运动畸变
脉冲激光雷达发射近红外光脉冲（典型波长 $905\text{ nm}$ 或 $1550\text{ nm}$），测量发射到目标表面漫反射回接收器的往返飞行时间 $\Delta t$，光速 $c \approx 3.0 \times 10^8\text{ m/s}$：

$$R = \frac{c\,\Delta t}{2}$$

分母的 $2$ 对应光脉冲一去一回双程路径（例如 $\Delta t = 200\text{ ns}$ 对应单程距离 $R = 30.0\text{ m}$）。结合发射瞬间的方位角 $\alpha$ 与俯仰角 $\omega$，即可转换出三维点 $[R\cos\omega\cos\alpha,\; R\cos\omega\sin\alpha,\; R\sin\omega]^T$。其工程失效边界有三条：
- **角采样远距稀疏化**：相邻激光束夹角 $\Delta\theta$ 固定，点间距随距离线性拉宽 $\Delta l \approx R \Delta\theta$。以垂直角分辨率 $\Delta\omega = 0.4^\circ \approx 0.00698\text{ rad}$ 为例，在 $R = 80\text{ m}$ 处相邻两线激光垂直间距已达 $80 \times 0.00698 \approx 0.56\text{ m}$，横躺路面的轮胎或矮箱子极易卡在两束扫描线之间漏检；
- **帧内旋转运动畸变（Motion Distortion）**：一帧 $10\text{ Hz}$ 扫描持续 $T_{\text{scan}} = 100\text{ ms}$，每个点拥有不同的采样时刻 $t_i$。若自车以 $v = 20\text{ m/s}$ 直行，帧首第一束点与帧尾最后一束点对应的自车原点已位移了 $2.0\text{ m}$（转弯时更叠加航向角扭曲），必须利用高频 IMU/轮速里程计将每个点从采样时刻位姿 $T(t_i)$ 插值补偿到帧统一时刻 $T(t_{\text{ref}})$（去畸变 Deskewing）；
- **大雨浓雾与黑亮表面退化**：水滴米氏散射会在车前产生近距噪点雾团并衰减远距能量，纯黑吸光漆面或低掠射角镜面积水则可能令回波强度低于检出阈值。

#### 2. 调频连续波（FMCW）毫米波雷达：差频测距、多普勒径向测速与切向盲区
车载毫米波雷达（典型 $77\text{ GHz}$，波长 $\lambda = \frac{c}{f_c} \approx 3.90\text{ mm}$）连续发射频率随时间线性爬升的调频脉冲（Chirp，扫频带宽 $B$，单脉冲持续时间 $T_c$，调频斜率 $S = B / T_c$）。回波滞后 $\tau = \frac{2R}{c}$ 到达混频器，与当前发射波混频产生**差拍频率（Beat Frequency）$f_b$**：

$$f_b = S \tau = \frac{2 B R}{c T_c} \implies R = \frac{c T_c f_b}{2 B}, \qquad \text{距离分辨率 } \Delta R = \frac{c}{2 B}$$

例如扫频带宽 $B = 1.0\text{ GHz}$ 时，理论距离分辨率为 $\Delta R = \frac{3\times 10^8}{2\times 10^9} = 0.15\text{ m}$。同时，连续两个间隔 $T_c$ 的 Chirp 之间，目标沿雷达视线方向（径向单位向量 $\hat{\mathbf{r}}$）的相对径向速度 $v_r = \mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{r}}$ 会引起回波相位差 $\Delta \phi$：

$$\Delta \phi = \frac{4\pi v_r T_c}{\lambda} \implies v_r = \frac{\lambda\,\Delta \phi}{4\pi T_c}, \qquad \text{最大无模糊测速 } |v_{r,\max}| = \frac{\lambda}{4 T_c}$$

通过距离-多普勒二维快速傅里叶变换（2D-FFT）与多接收天线阵列波达方向（AoA）估计，毫米波雷达能穿透雨雾灰尘直接输出 $(R, v_r, \theta_{\text{az}})$。但阅读与设计融合算法时必须警惕其三大物理局限：
- **只测径向分量，横穿目标多普勒为零**：当行人从大巴前方**垂直于自车视线横穿马路**时，$\mathbf{v}_{\text{rel}} \perp \hat{\mathbf{r}}$，径向投影 $v_r = 0$，其多普勒特征与路边静止邮筒完全重合；
- **角分辨率粗糙与鬼影多径**：受限于厘米级天线孔径，方位/俯仰角分辨率远逊于激光与相机，立交桥金属护栏与井盖极易造成多径镜面反射虚像或静态杂波；
- **自车速度耦合**：路边静止护栏相对于以 $v_{\text{ego}}$ 前进的自车同样具有 $-v_{\text{ego}}\cos\theta$ 的非零径向相对速度，必须结合自车速度与方位角解算静态背景与动态目标。

### 2.3 时空对齐与遮挡盲区的几何传递

多传感器融合绝不是“把框放一起取平均”，而要跨过三道硬门槛（从像素一直算到制动的完整手算链见[观测到控制完整算例](../examples/observation-to-control.md)）：

1. **硬件时间同步与外参杠杆放大**：相机、激光雷达与 IMU 必须通过 IEEE 1588 PTP / PPS 脉冲对齐到统一硬件时钟。若相机帧比雷达帧滞后 $100\text{ ms}$，在 $20\text{ m/s}$ 车速下空间位置已错开 $2.0\text{ m}$；外参旋转误差则随距离线性放大——仅 $\Delta\theta = 0.5^\circ \approx 0.00873\text{ rad}$ 的相机俯仰标定偏差，在 $Z = 60\text{ m}$ 远处就会产生 $60 \times 0.00873 \approx 0.52\text{ m}$ 的高度偏移。
2. **遮挡几何与预防性限速边界**：回到公交站遮挡现场，哪怕同时装了最高线数的激光雷达、高清相机和毫米波雷达，电磁波也无法穿透金属大巴车身。

| 当前传感器通道与先验 | 能提供的有效证据 | 物理上无法观测的盲区（必须向下游显式标记） |
|---|---|---|
| 相机透视图像 | 大巴车身外观、转向灯/双闪状态、公交站牌语义 | 被大巴车体遮挡的横向阴影锥内部是否有行人 |
| LiDAR 三维点云 | 大巴左侧与尾部精确三维边界（决定遮挡射线切线角度） | 射线被大巴截断后的阴影体素（属于 `Unobserved` 而非 `Free`） |
| 毫米波雷达回波 | 前方纵向金属目标距离（偶有车底多径反射但不可作为无人的保证） | 径向速度近零且被大巴金属面遮蔽的横穿行人 |

融合系统的职责，不只是把看得见的车框准，更是利用激光/视觉测出的大巴边界精确切割出**视线遮挡多边形（Occlusion Polygon）**，把这块“未知区域”原封不动移交给第四章的场景表征与第六章的预防性减速规划。

**延伸专题：** [011 相机成像](../topics/011-camera.md) · [012 激光雷达](../topics/012-lidar.md) · [013 毫米波雷达](../topics/013-radar.md) · [014 传感器融合](../topics/014-sensor-fusion.md) · [015 内参与外参标定](../topics/015-calibration.md) · [016 时间同步](../topics/016-time-sync.md) · [017 运动畸变补偿](../topics/017-motion-distortion.md)

---

<a id="chapter-03"></a>
## 第三章　状态估计与定位：从带噪测量到最优轨迹

路边一根静止灯杆，自车向前行驶 $2.0\text{ m}$ 后，它在车体坐标系下的纵向位置从 $+12.0\text{ m}$ 变为 $+10.0\text{ m}$。灯杆没有移动，改变的是车体自身的参考原点与朝向。要把多帧传感器测量拼接到同一个空间、或者沿着高精度车道中心线行驶，自车必须实时估计自身在三维世界中的位姿与运动状态。

### 3.1 局部里程计系 `odom`、全局地图系 `map` 与多源互补

为什么单靠一种定位传感器无法支撑全天候自动驾驶？核查各物理信道的误差特性：

- **GNSS / RTK 卫星导航**：提供全局绝对经纬度锚点，开阔天空 RTK 固定解可达厘米级；但在高架桥下、城市峡谷高楼多径反射或地下隧道中信号失锁或跳变数米；
- **IMU（惯性测量单元）与轮速计**：以 $100\text{--}1000\text{ Hz}$ 高频测量三轴角速度 $\boldsymbol{\omega}$ 与比力 $\mathbf{f}$，不受外部遮挡影响。但位置由加速度经**二次时间积分**获得——即便加速度计仅存在微小的未校准零偏 $b_a = 0.02\text{ m/s}^2$，盲积分 $t = 30\text{ s}$ 后位置漂移也高达 $\Delta p = \frac{1}{2} b_a t^2 = 0.5 \times 0.02 \times 900 = 9.0\text{ m}$（陀螺仪姿态零偏更会把重力加速度 $9.8\text{ m/s}^2$ 错投到水平轴，令漂移按 $\mathcal{O}(t^3)$ 爆炸）；轮速计则在湿滑急刹或大转向打滑时失真；
- **视觉 / 激光雷达环境特征匹配**：通过将当前点云或图像特征与先验地图（或历史关键帧）配准提供高精度相对位姿约束，但依赖环境具有充足的几何或纹理结构。

在工程架构（遵循 [ROS REP 105 坐标系规范](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)）中，系统同时维护两套世界参考系（完整三维 $SE(3)$ 齐次变换矩阵算例见[工程场景课 2：左转刚体变换](../foundations/business/02-coordinates.md)）：

1. **连续平滑的局部里程计系 `odom`**：仅融合轮速、IMU 与连续帧间里程计，严禁引入离散全局跳变。假定车辆停稳时 `map` 系因收到一帧新的路标回环修正，把自车全局位置在 $\Delta t = 0.1\text{ s}$ 内从 $12.0\text{ m}$ 修正到 $11.5\text{ m}$——如果底层控制器直接对 `map` 位置求时间导数，会算出 $\frac{11.5 - 12.0}{0.1} = -5.0\text{ m/s}$ 的虚假倒车速度并猛踩油门撞车！因此高频反馈控制与短时多帧跟踪一律基于连续无跳变的 `odom` 系；
2. **全局无累积漂移的地图系 `map`**：通过持续更新跳变偏移变换 $T_{\text{map}\leftarrow\text{odom}}$ 吸收长期累积漂移，供车道级路由与先验地图要素查询使用。

### 3.2 扩展卡尔曼滤波（EKF）：非线性线性化雅可比与方差融合

车辆运动与传感器观测大多是非线性函数。设离散时刻 $k$ 的待估状态向量为 $\mathbf{x}_k \in \mathbb{R}^n$，控制/惯导输入为 $\mathbf{u}_k$，传感器观测为 $\mathbf{z}_k \in \mathbb{R}^m$，非线性系统方程为：

$$\mathbf{x}_k = f(\mathbf{x}_{k-1}, \mathbf{u}_k) + \mathbf{w}_k, \quad \mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, Q_k)$$

$$\mathbf{z}_k = h(\mathbf{x}_k) + \mathbf{v}_k, \quad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, R_k)$$

其中 $Q_k \in \mathbb{R}^{n\times n}$ 为过程噪声协方差矩阵，$R_k \in \mathbb{R}^{m\times m}$ 为观测噪声协方差矩阵。**扩展卡尔曼滤波（EKF）** 在当前状态估计点处对非线性函数 $f$ 和 $h$ 做一阶泰勒展开，计算**状态转移雅可比矩阵 $F_k$** 与**观测雅可比矩阵 $H_k$**：

$$F_k = \left.\frac{\partial f(\mathbf{x}, \mathbf{u}_k)}{\partial \mathbf{x}}\right|_{\mathbf{x} = \hat{\mathbf{x}}_{k-1|k-1}}, \qquad H_k = \left.\frac{\partial h(\mathbf{x})}{\partial \mathbf{x}}\right|_{\mathbf{x} = \hat{\mathbf{x}}_{k|k-1}}$$

单步递归由**预测（Predict）**与**更新（Update）**两组矩阵方程闭环完成（实现接口参考 [FilterPy 卡尔曼滤波文档](https://filterpy.readthedocs.io/en/latest/kalman/KalmanFilter.html)）：

1. **先验状态与协方差预测**：

    $$\hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1|k-1}, \mathbf{u}_k), \qquad P_{k|k-1} = F_k P_{k-1|k-1} F_k^T + Q_k$$

2. **卡尔曼增益、后验状态与后验协方差更新**：

    $$K_k = P_{k|k-1} H_k^T \left(H_k P_{k|k-1} H_k^T + R_k\right)^{-1}$$

    $$\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + K_k \left(\mathbf{z}_k - h(\hat{\mathbf{x}}_{k|k-1})\right), \qquad P_{k|k} = (I - K_k H_k) P_{k|k-1}$$

#### 算例 1：极坐标观测雅可比 $H_k$ 与一维方差加权更新
先看雅可比矩阵 $H_k$ 如何把非线性极坐标测量连接到笛卡尔坐标：设待估目标在平面上的位置状态为 $\mathbf{x} = [x, y]^T$，雷达测得极坐标距离与方位角 $h(\mathbf{x}) = \left[\sqrt{x^2 + y^2},\; \arctan2(y, x)\right]^T$。对 $[x, y]$ 求偏导即得 $2\times 2$ 观测雅可比：

$$H_k = \begin{bmatrix} \dfrac{\partial r}{\partial x} & \dfrac{\partial r}{\partial y} \\[6pt] \dfrac{\partial \theta}{\partial x} & \dfrac{\partial \theta}{\partial y} \end{bmatrix}_{\hat{\mathbf{x}}_{k|k-1}} = \begin{bmatrix} \dfrac{\hat{x}}{\hat{r}} & \dfrac{\hat{y}}{\hat{r}} \\[6pt] -\dfrac{\hat{y}}{\hat{r}^2} & \dfrac{\hat{x}}{\hat{r}^2} \end{bmatrix}, \qquad \hat{r} = \sqrt{\hat{x}^2 + \hat{y}^2}$$

当先验位置在 $\hat{\mathbf{x}}_{k|k-1} = [3.0, 4.0]^T\text{ m}$（即 $\hat{r} = 5.0\text{ m}$）时，直接代入得 $H_k = \begin{bmatrix} 0.60 & 0.80 \\ -0.16 & 0.12 \end{bmatrix}$。

再看卡尔曼增益如何按不确定性分配权重：设在一维纵向位置上（$H_k = 1$），运动外推先验认为自车在 $\hat{x}_{k|k-1} = 10.0\text{ m}$、预测方差 $P_{k|k-1} = 4.0\text{ m}^2$（标准差 $2.0\text{ m}$）；新路标观测报出 $z_k = 12.0\text{ m}$、观测方差 $R_k = 1.0\text{ m}^2$（标准差 $1.0\text{ m}$）。则：

$$K_k = \frac{4.0}{4.0 + 1.0} = 0.80, \qquad \hat{x}_{k|k} = 10.0 + 0.80 \times (12.0 - 10.0) = 11.6\text{ m}, \qquad P_{k|k} = (1 - 0.80)\times 4.0 = 0.80\text{ m}^2$$

新观测与预测相差 $2.0\text{ m}$，因观测方差更小，滤波器采纳了残差的 $80\%$（修正 $+1.6\text{ m}$）；若进入高楼区导致卫星观测方差恶化至 $R_k = 16.0\text{ m}^2$，同一公式下增益自动降为 $K_k = \frac{4}{4+16} = 0.20$，仅修正 $+0.4\text{ m}$ 得 $\hat{x}_{k|k} = 10.4\text{ m}$。注意 EKF 的致命前提是**局部一阶线性化有效且噪声协方差 $Q_k, R_k$ 诚实准确**——若初值航向角偏差过大导致泰勒一阶展开失真，或把遮挡多径野值标上极小的方差 $R_k$ 喂入滤波器，EKF 就会严重发散（马氏距离抗野值门限见[工程场景课 3：行人跟踪](../foundations/business/03-estimation.md)）。

### 3.3 因子图优化（Factor Graph）与高斯-牛顿正规方程

EKF 只维护当前单时刻状态（将历史信息边缘化压缩进先验协方差 $P_{k-1|k-1}$），一旦早期线性化点有偏就无法回头重算。现代 SLAM 与紧耦合组合导航（参考 [Dellaert & Hutchinson 因子图章节](https://www.roboticsbook.org/S64_driving_perception.html)）采用**因子图（Factor Graph）滑动窗口或全局批量优化**：将多个时刻的状态 $\mathbf{x} = [\mathbf{x}_1^T, \dots, \mathbf{x}_M^T]^T$ 同时保留为图中的变量节点，将先验、IMU 预积分、轮速里程计和激光/视觉回环配准建模为连接相应变量的因子（观测残差项 $\mathbf{r}_i(\mathbf{x})$）。

在独立高斯噪声假设下，最大后验估计（MAP）等价于求解如下非线性加权最小二乘问题（其中信息矩阵 $\Omega_i = \Sigma_i^{-1}$ 为第 $i$ 项测量协方差矩阵的逆）：

$$\mathbf{x}^* = \arg\min_{\mathbf{x}} \frac{1}{2} \sum_{i} \mathbf{r}_i(\mathbf{x})^T \Omega_i \mathbf{r}_i(\mathbf{x}) = \arg\min_{\mathbf{x}} \frac{1}{2} \mathbf{r}(\mathbf{x})^T \Omega\,\mathbf{r}(\mathbf{x})$$

在当前迭代点 $\mathbf{x}$ 处对拼接残差向量做一阶泰勒展开 $\mathbf{r}(\mathbf{x} + \Delta\mathbf{x}) \approx \mathbf{r}(\mathbf{x}) + J \Delta\mathbf{x}$（其中总雅可比矩阵 $J = \frac{\partial \mathbf{r}}{\partial \mathbf{x}}$），代入目标函数并对增量 $\Delta\mathbf{x}$ 求导令其为零，即导出**高斯-牛顿正规方程（Gauss-Newton Normal Equation）**：

$$\left(J^T \Omega J\right) \Delta\mathbf{x} = -J^T \Omega\,\mathbf{r}(\mathbf{x})$$

每次迭代求解该稀疏线性方程组得到增量 $\Delta\mathbf{x}$，更新 $\mathbf{x} \leftarrow \mathbf{x} \oplus \Delta\mathbf{x}$ 直至收敛。

#### 算例 2：两时刻位姿图正规方程手算求解
设一维轨迹含两个时刻位置 $\mathbf{x} = [x_1, x_2]^T$，受三项单位方差（$\Omega = I_3$）约束：先验因子 $r_1 = x_1 - 1.0$，帧间里程计因子 $r_2 = x_2 - x_1 - 1.0$，$t_2$ 时刻新地标因子 $r_3 = x_2 - 2.2$。从初值 $\mathbf{x}^{(0)} = [1.0, 2.0]^T$ 出发，此时残差向量 $\mathbf{r} = [0.0,\; 0.0,\; -0.2]^T$，雅可比矩阵 $J$ 与海森近似矩阵 $H_{\text{GN}} = J^T \Omega J$ 为：

$$J = \begin{bmatrix} 1 & 0 \\ -1 & 1 \\ 0 & 1 \end{bmatrix}, \qquad J^T J = \begin{bmatrix} 2 & -1 \\ -1 & 2 \end{bmatrix}, \qquad -J^T \mathbf{r} = -\begin{bmatrix} 0 \\ -0.2 \end{bmatrix} = \begin{bmatrix} 0 \\ 0.2 \end{bmatrix}$$

求解线性方程组 $\begin{bmatrix} 2 & -1 \\ -1 & 2 \end{bmatrix} \begin{bmatrix} \Delta x_1 \\ \Delta x_2 \end{bmatrix} = \begin{bmatrix} 0 \\ 0.2 \end{bmatrix}$，得 $\Delta\mathbf{x} = \left[\frac{0.2}{3},\; \frac{0.4}{3}\right]^T \approx [0.0667,\; 0.1333]^T$，一步即达全局最优解 $\mathbf{x}^* \approx [1.0667,\; 2.1333]^T$，三项残差平衡分配为 $[+0.0667,\; +0.0667,\; -0.0667]^T$。与单向滤波不同，$t_2$ 时刻的新观测通过里程计因子反向顺滑修正了历史状态 $x_1$。

### 3.4 长走廊与隧道几何退化（Degeneracy）的物理与代数本质

为什么激光 SLAM 或点云地图定位在城区十字路口稳如磐石，一进笔直平滑的高速隧道、跨海大桥或无纹理长走廊，纵向位置就会突然漂移数米？

直接检查高斯-牛顿正规方程左端的信息海森矩阵 $H_{\text{GN}} = J^T \Omega J$ 即可看清物理本质（经典理论分析见 Zhang et al., *On Degeneracy of Optimization-based State Estimation Problems*, ICRA 2016）：

- 点到平面（Point-to-Plane ICP）配准的单个点残差为 $r_i = \mathbf{n}_i^T (R \mathbf{p}_i + \mathbf{t} - \mathbf{q}_i)$，其中 $\mathbf{n}_i$ 为地图局部平面单位法向量。残差对平移向量 $\mathbf{t} = [t_x, t_y, t_z]^T$ 的雅可比行向量恰为该平面的法向量 $\frac{\partial r_i}{\partial \mathbf{t}} = \mathbf{n}_i^T$；
- 在沿 $x$ 轴无限延伸的平直光滑隧道中，地面法向量全为 $[0, 0, 1]^T$，左右两侧墙壁法向量全为 $[0, \pm 1, 0]^T$，**整个点云中几乎没有任何法向量在前进方向 $x$ 上有非零分量（$n_{i,x} \approx 0$）**！
- 这导致雅可比矩阵 $J$ 对应纵向平移 $t_x$ 的那一列接近全零向量，从而使 $H_{\text{GN}} = J^T \Omega J = \sum_i \omega_i \mathbf{n}_i \mathbf{n}_i^T$（平移子块）在 $[1, 0, 0]^T$ 方向上的**最小特征值 $\lambda_{\min} \to 0$（矩阵秩亏 / 病态奇异）**。车辆在隧道里向前开出 $5\text{ m}$ 与停在原地，扫描到的点云截面一模一样——点云观测本身在纵向维度**不可观（Unobservable）**，微小的传感器噪声除以趋近于 $0$ 的特征值 $\lambda_{\min}$ 就会引发纵向解的无界滑移。

工程对策是在求解正规方程时实时监测 $H_{\text{GN}}$ 的特征值分解：一旦检测到某特征向量 $\mathbf{v}_d$ 对应的特征值 $\lambda_d < \lambda_{\text{th}}$，立即沿着该退化子空间截断激光点云更新（Solution Remapping），无缝退回依赖轮速里程计与 IMU 预积分因子锁定纵向位移，同时向规划模块输出扩张后的定位保护界（Protection Level）。

定位不确定性直接影响下游规划的安全边界：若障碍物估计中心距车道线外侧仅 $0.20\text{ m}$，而当前自车横向定位标准差 $\sigma_y = 0.35\text{ m}$（$95\%$ 置信半宽约 $0.70\text{ m}$），规划器若只读点估计中心而忽略协方差 $P_k$，车身就有显著概率擦碰障碍物。

**延伸专题：** [018 车体与地图坐标](../topics/018-coordinate-frames.md) · [019 不确定性与协方差](../topics/019-covariance.md) · [031 GNSS](../topics/031-gnss.md) · [032 惯性测量 IMU](../topics/032-inertial-measurement.md) · [034 卡尔曼滤波](../topics/034-kalman-filter.md) · [035 因子图](../topics/035-factor-graph.md) · [037 激光定位与几何退化](../topics/037-lidar-localization.md) · [040 定位完整性](../topics/040-localization-integrity.md)

---

<a id="chapter-04"></a>
## 第四章　感知与三维场景表征：从透视像素到 BEV 与 3D Occupancy

定位确定了自车在道路参考系中的位姿后，感知模块需要将环视多相机图像与雷达点云压缩成规划器可直接消费的场景表征（Representation）：哪些三维空间可自由通行？动态参与者的精确包围盒、朝向与速度是多少？哪些区域被前车遮挡仍处于未知状态？

### 4.1 三维实例框、多目标跟踪与长尾语义盲区

结构化道路上最紧凑的表征是**面向对象（Object-centric）的 3D 边界框与跟踪列表**。每个检测实例通常参数化为 9 维状态向量：

$$\mathbf{b}_j = [x, y, z,\; l, w, h,\; \psi,\; v_x, v_y]^T$$

分别表示车体系下框中心三维坐标（$\text{m}$）、长宽高尺寸（$\text{m}$）、航向偏航角 $\psi$（$\text{rad}$）以及水平速度分量（$\text{m/s}$），外加类别概率分布与置信度分数。多目标跟踪器（MOT）利用匈牙利算法将当前帧检测框与历史航迹做最优二分图匹配，维护每个对象的唯一 `track_id` 与平滑运动状态。

评价检测精度需联合阅读交并比（IoU）、精确率（Precision）与召回率（Recall）：

- **交并比 $\text{IoU} = \frac{|B_{\text{pred}} \cap B_{\text{gt}}|}{|B_{\text{pred}} \cup B_{\text{gt}}|}$**：例如两个 $2\text{ m} \times 2\text{ m}$ 俯视方框横向错开 $1\text{ m}$，交集面积 $2\text{ m}^2$，并集面积 $4 + 4 - 2 = 6\text{ m}^2$，$\text{IoU} = \frac{1}{3} \approx 0.333$（nuScenes 3D 检测还常用中心欧氏距离阈值 $\{0.5, 1, 2, 4\}\text{ m}$ 替代 3D IoU 进行匹配）；
- **精确率与召回率权衡**：设场景有 $10$ 个真实障碍，检测器输出 $9$ 个框，其中 $8$ 个正确匹配真值（$\text{TP}=8$）、$1$ 个背景误检（$\text{FP}=1$）、漏掉 $2$ 个真值（$\text{FN}=2$），则 $\text{Precision} = \frac{8}{9} \approx 88.9\%$，$\text{Recall} = \frac{8}{10} = 80.0\%$。平均精度（AP）对整个置信度阈值区间下的 P-R 曲线积分（详见 [030 感知评价专题](../topics/030-perception-evaluation.md)），**AP 是排序与匹配汇总分，不是单次检测正确的校准概率**。

然而，仅靠预定义类别（车、人、骑行者、锥桶）的刚性长方体框存在两大天然盲区：一是无法贴合倾倒的树木、挖掘机伸出的悬空吊臂、洒落在路面的异形货箱等**开放世界未知类别（General Objects）**；二是框列表本身不表达可行驶路面拓扑与视线遮挡边界。

### 4.2 多视角相机到鸟瞰图（BEV）的两条张量变换路线

为了在与规划器同构的自车水平俯视空间中融合环视多摄像头（如 nuScenes 的 $N_{\text{cam}} = 6$ 路环视相机）与历史帧，现代纯视觉/多模态感知先将各路透视图像统一映射到**鸟瞰图（Bird's-Eye-View, BEV）特征张量**。追踪从输入像素到 BEV 特征图的精确张量形状流：

- **原始输入张量**：$I \in \mathbb{R}^{B \times N_{\text{cam}} \times 3 \times H \times W}$（批次大小 $B$，$N_{\text{cam}}$ 路相机，RGB $3$ 通道，图像高 $H$、宽 $W$）；
- **2D 图像主干（ResNet / VoVNet / ViT + FPN）输出**：下采样步幅 $s$（如 $s=16$）后得到多视角透视特征图 $F_{\text{2D}} \in \mathbb{R}^{B \times N_{\text{cam}} \times C \times H_f \times W_f}$（其中 $H_f = H/s, W_f = W/s$，特征通道数 $C$ 如 $256$）；
- **视角变换目标 BEV 张量**：$F_{\text{BEV}} \in \mathbb{R}^{B \times C \times X \times Y}$（例如覆盖自车周围 $[-50, 50]\text{ m} \times [-50, 50]\text{ m}$、网格分辨率 $0.5\text{ m}$ 时，空间维度为 $X = 200, Y = 200$）。

如何跨过“透视图像缺深度”这道鸿沟完成 $[B, N_{\text{cam}}, C, H_f, W_f] \longrightarrow [B, C, X, Y]$ 的几何映射？两篇奠基工作确立了正反两条主流范式：

1. **自底向上前向推（2D $\to$ 3D Lift-Splat，Philion & Fidler, *Lift, Splat, Shoot (LSS)*, ECCV 2020 §3.1–3.2）**：
    既然单目深度不确定，网络为每个图像特征像素 $(h, w)$ 同时预测一个 $C$ 维语义上下文向量 $\mathbf{c} \in \mathbb{R}^C$ 和沿视线离散化的 $|D|$ 个深度桶上的概率分布 $\boldsymbol{\alpha} \in \Delta^{|D|}$（如 $4\text{--}45\text{ m}$ 每 $1\text{ m}$ 一桶，$|D|=41$，经 Softmax 归一化），通过外积 $\mathbf{c}_d = \alpha_d \mathbf{c}$ 将 2D 特征“抬升”为庞大的**视锥特征点云张量** $[B, N_{\text{cam}}, |D|, H_f, W_f, C]$；随后利用各相机内外参 $(K_i, R_i, \mathbf{t}_i)$ 将每个视锥点反投影到自车三维坐标系，落入对应的 BEV 垂直柱体（Pillar）内做快速累积和池化（Frustum Sum Pooling），输出与相机数量无关的 $F_{\text{BEV}} \in \mathbb{R}^{B \times C \times 200 \times 200}$。
    *失效边界*：视锥点总数高达 $N_{\text{cam}} \cdot |D| \cdot H_f \cdot W_f$，深度离散粒度与截断上限（如 $45\text{ m}$）形成硬边界；在无真实深度监督的单帧设定下，远距离及夜间场景精度相对激光雷达显著退化（见 LSS 原文 Table 1 与 Table 5 / Figure 10）。
2. **自顶向下反向查（3D $\to$ 2D Query Aggregation，Li et al., *BEVFormer*, ECCV 2022 §3.2–3.4）**：
    先在自车系预定义网格状可学习查询参数 $Q \in \mathbb{R}^{(X \times Y) \times C}$（$200 \times 200 = 40{,}000$ 个 BEV Query）。每层编码依次执行两步注意力：
    - **时序自注意力（Temporal Self-Attention）**：先用自车帧间里程计位姿变换将上一帧缓存的 $B_{t-1}$ 在空间网格上对齐到当前自车系（消除自车平移旋转造成的背景错位，防止移动目标叠出五个重影），再由当前 $Q$ 查询对齐后的历史特征，恢复单帧难以观测的瞬时速度与短暂遮挡目标；
    - **空间交叉注意力（Spatial Cross-Attention）**：在每个 BEV 网格位置 $(x, y)$ 沿高度轴预设 $N_{\text{ref}} = 4$ 个 3D 参考点 $(x, y, z_j)$，用已知相机内外参精确投影回命中的相机视图 $(u_{ij}, v_{ij})$，仅在投影落点周围采样少量局部特征做可变形注意力（Deformable Attention），避免与全图所有像素做昂贵的全局稠密匹配。

### 4.3 三维语义占用网格（3D Occupancy）与可见性三态接口

BEV 将高度轴 $Z$ 压扁进通道维 $C$，难以区分“悬空限高杆/高架路牌（车底可钻过）”与“贴地石墩（不可逾越）”。**3D 语义占用预测（3D Semantic Occupancy）** 将自车周围三维空间完整体素化，完成从环视图像到三维体素语义张量的映射：

$$[B,\; N_{\text{cam}},\; 3,\; H,\; W] \longrightarrow O \in \mathbb{R}^{B \times C_{\text{sem}} \times X \times Y \times Z}$$

以权威基准 **Occ3D-nuScenes**（Tian et al., NeurIPS 2023 §3–§4）为例核查物理规模：感知空间范围取 $x \in [-40, 40]\text{ m}$、$y \in [-40, 40]\text{ m}$、$z \in [-1.0, 5.4]\text{ m}$，体素边长 $\Delta = 0.4\text{ m}$，则三维空间分辨率为 $X \times Y \times Z = 200 \times 200 \times 16 = 640{,}000$ 个体素，预测类别数 $C_{\text{sem}} = 18$（含 $16$ 类常规语义、$1$ 类通用未知异形障碍 General Object 以及 `Free` 空闲类）。**工程代价随体素边长呈立方级 $\mathcal{O}(1/\Delta^3)$ 暴涨**：若像 Occ3D-Waymo 那样将体素细化 $8$ 倍至 $0.05\text{ m}$，相同体积内的体素数量会激增 $8^3 = 512$ 倍，直接逼爆车端显存与带宽，因此实用模型常采用多尺度金字塔稀疏细分或三平面（Tri-Perspective View）分解。

更关键的是**空间证据的三态严格分离**：

1. **已观测占用（Occupied）**：传感器射线打到物体表面，确认存在实体障碍；
2. **已观测空闲（Free）**：激光或视觉可见性射线（Ray Casting）完整穿透该体素到达更远表面，证明该空间此刻确实无障碍；
3. **遮挡未观测（Unobserved / Unknown）**：位于前景大巴或墙体阴影锥内部，没有任何传感器射线穿过（Occ3D §3.2 专门通过相机与激光射线投射生成 `camera_visibility_mask`，严禁把未观测体素当作 `Free` 训练或评测）。

对比感知向下游规划交付的接口设计如何直接决定公交站场景的安全性：

| 感知交往下游的表征接口 | 规划器收到的公交车前阴影区状态 | 下游同一安全规则输出的决策 |
|---|---|---|
| **仅输出检测框列表**（默认无框即空闲） | 未收到行人框，隐式当作 `Free` 空闲路面 | 维持 $10\text{ m/s}$ 原速贴大巴冲过（鬼探头高危） |
| **输出检测框 + 三态占用/可见性网格** | 阴影区显式标记为 `Unobserved` 未知盲区 | 按盲区可能蹿出行人的制动包络提前备刹降速观察 |

模型并没有获得透视眼看穿大巴铁皮，只是**没有在感知到规划的接口处把“没看见（Unobserved）”篡改成“没人（Free）”**。

**延伸专题：** [022 三维检测](../topics/022-detection-3d.md) · [023 多目标跟踪](../topics/023-tracking.md) · [026 BEV 鸟瞰表示](../topics/026-bev.md) · [027 多视角特征融合](../topics/027-multiview-fusion.md) · [028 Occupancy 占用网格](../topics/028-occupancy.md) · [030 感知评价指标](../topics/030-perception-evaluation.md) · [066 BEVFormer 专题](../topics/066-bevformer.md)

---

<a id="chapter-05"></a>
## 第五章　运动预测与多智能体交互：多模态分布与条件依赖

驶过公交站后，自车沿匝道准备汇入主路，左后方主路有一辆蓝车正以 $18\text{ m/s}$ 驶近。即便第四章的感知与跟踪把蓝车过去 $2\text{ s}$ 的位置和当前速度测得毫厘不差，自车规划器依然面临本质不确定性：未来 $3\text{--}5\text{ s}$ 内，蓝车会松油门减速让行、维持原速直行，还是向左变道避让？

### 5.1 向量化场景输入、多峰分布坍缩与 WTA 训练损失

现代运动预测网络（如 VectorNet、MultiPath++、QCNet）摒弃高开销的栅格渲染图，直接以**向量化（Vectorized）几何序列**作为输入：

- **参与者历史轨迹张量**：$S_{\text{hist}} \in \mathbb{R}^{N_a \times T_h \times D_a}$，记录场景内 $N_a$ 个参与者过去 $T_h$ 步（如 $10\text{ Hz}$ 下过去 $2\text{ s}$ 共 $20$ 步）的位置、位移差分、航向角 $(\cos\psi, \sin\psi)$、速度及有效掩码；
- **高清/在线矢量地图张量**：$M \in \mathbb{R}^{N_m \times L_m \times D_m}$，将车道中心线、人行横道与停止线离散为 $N_m$ 条有向折线（每条含 $L_m$ 个折线段向量与交通灯/车道类型属性）；
- **多模态预测输出**：对目标参与者输出 $K$ 条候选未来轨迹及对应模态归一化概率 $\left\{\left(\hat{Y}^{(k)}, \hat{\pi}_k\right)\right\}_{k=1}^K$，其中单条轨迹 $\hat{Y}^{(k)} = [\hat{\mathbf{y}}_1^{(k)}, \dots, \hat{\mathbf{y}}_{T_f}^{(k)}]^T \in \mathbb{R}^{T_f \times 2}$（如未来 $6\text{ s}$ 共 $T_f = 60$ 步，满足 $\sum_{k=1}^K \hat{\pi}_k = 1$）。

#### 为什么预测绝不能只回归单条“平均轨迹”？
设前方施工路障居中，前车有 $0.5$ 概率向左绕行（终点横向坐标 $y_L = -2.0\text{ m}$），有 $0.5$ 概率向右绕行（终点横向坐标 $y_R = +2.0\text{ m}$）。若模型只输出单一预测点 $\hat{y}$ 并最小化期望均方误差 $\mathbb{E}[(\hat{y} - y)^2]$，对 $\hat{y}$ 求导令其为零：

$$\frac{\mathrm{d}}{\mathrm{d}\hat{y}}\left[0.5(\hat{y} - (-2.0))^2 + 0.5(\hat{y} - 2.0)^2\right] = 0 \implies \hat{y}^* = \mathbb{E}[y] = 0.0\text{ m}$$

数学上误差平方和最小的唯一最优解，物理上却正对中间路障撞上去！这证明了面对**偶然不确定性（Aleatoric Uncertainty，同一历史下客观存在多种合法人类意图）**，输出结构本身必须支持多峰分布（混合高斯 GMM、离散意图锚点或扩散采样）。（与之相对，因遇到了训练集从未见过的异国交警手势而导致的不确定性称为**认知不确定性 Epistemic Uncertainty**，多吐几条分支无法凭空补齐知识盲区。）

#### Winner-Takes-All (WTA) 多模态损失函数
数据集中每段真实录像最终只发生了一个实际未来 $Y^{\text{gt}}$。如果强迫全部 $K$ 条预测头都向同一个 $Y^{\text{gt}}$ 回归，$K$ 条曲线又会全部坍缩成同一条均值线。为此，主流多模态预测器（参考 Chai et al., *MultiPath*, CoRL 2019 与 Zhou et al., *QCNet*, CVPR 2023）采用 **Winner-Takes-All（赢家通吃）混合损失**：

1. 在当次前向输出的 $K$ 条候选中，找出与真值 $Y^{\text{gt}}$ 距离最近的最佳匹配模态索引 $k^*$：

    $$k^* = \arg\min_{k \in \{1, \dots, K\}} \frac{1}{T_f} \sum_{t=1}^{T_f} \left\|\hat{\mathbf{y}}_t^{(k)} - \mathbf{y}_t^{\text{gt}}\right\|_2$$

2. **仅对赢家分支 $k^*$ 计算轨迹回归损失**（Smooth L1 或高斯负对数似然），防止其他代表合法替代意图的分支被错误拉偏，同时用交叉熵损失训练模态分类器将高概率 $\hat{\pi}_{k^*}$ 赋给赢家模态：

    $$\mathcal{L}_{\text{pred}} = \mathcal{L}_{\text{reg}}\!\left(\hat{Y}^{(k^*)},\; Y^{\text{gt}}\right) - \lambda_{\text{cls}} \ln \hat{\pi}_{k^*}$$

### 5.2 多模态预测核心评测指标与事后选优陷阱

阅读预测论文实验表（nuScenes / Argoverse 2 / Waymo Motion）必须认准候选预算 $K$（常见 $K=6$）及四项耦合指标的精确定义：

$$\text{minADE}_K = \min_{k \in \{1..K\}} \frac{1}{T_f} \sum_{t=1}^{T_f} \left\|\hat{\mathbf{y}}_t^{(k)} - \mathbf{y}_t^{\text{gt}}\right\|_2, \qquad \text{minFDE}_K = \min_{k \in \{1..K\}} \left\|\hat{\mathbf{y}}_{T_f}^{(k)} - \mathbf{y}_{T_f}^{\text{gt}}\right\|_2$$

$$\text{MissRate}_K(d_{\text{th}}) = \frac{1}{N} \sum_{i=1}^N \mathbb{I}\!\left(\text{minFDE}_{K, i} > d_{\text{th}}\right), \qquad \text{Brier-minFDE}_K = \text{minFDE}_K + \left(1 - \hat{\pi}_{k^*}\right)^2$$

**数值算例**：设某样本预测 $T_f = 3$ 个未来时刻，$K = 2$ 条候选轨迹与真值的逐时刻欧氏距离误差如下：
- 候选 1（预测概率 $\hat{\pi}_1 = 0.85$）：三时刻误差为 $[1.0,\; 2.0,\; 3.0]\text{ m} \implies \text{ADE}^{(1)} = 2.0\text{ m},\; \text{FDE}^{(1)} = 3.0\text{ m}$；
- 候选 2（预测概率 $\hat{\pi}_2 = 0.15$）：三时刻误差为 $[0.5,\; 1.0,\; 1.5]\text{ m} \implies \text{ADE}^{(2)} = 1.0\text{ m},\; \text{FDE}^{(2)} = 1.5\text{ m}$。

按上述公式计算：赢家为候选 2（$k^* = 2$），故 $\text{minADE}_2 = 1.0\text{ m}$，$\text{minFDE}_2 = 1.5\text{ m}$；若失误阈值设为 $d_{\text{th}} = 2.0\text{ m}$，因 $1.5 \le 2.0$，该样本不计入 Miss（$\text{Miss}=0$）。但请注意：车端规划器在真实路口无法偷看未来真值，若按最高置信度挑选候选 1（$\hat{\pi}_1 = 0.85$），实际承受的终点误差高达 $3.0\text{ m}$！此时 $\text{Brier-minFDE}_2 = 1.5 + (1 - 0.15)^2 = 2.2225$，专门惩罚了这种“几何碰巧蒙中一条低概率分支、主概率却严重给错”的失准模型。此外，候选数 $K$ 从 $6$ 扩到 $60$ 会天然压低 $\text{minADE}_K$，跨论文对比绝不允许忽略 $K$ 值差异。

### 5.3 边缘预测、联合一致性与动作条件预测

传统流水线对每辆周围车独立输出**边缘分布（Marginal Prediction）** $p(Y_j \mid O)$，在强交互汇入场景会产生两大结构性矛盾：

1. **场景级不一致（Scene Inconsistency）**：车 A 的高概率分支是抢先进空隙，车 B 的高概率分支也是同一时刻占领同一空隙；单看每条边缘轨迹都平滑合理，笛卡尔积组合起来却发生多车重叠碰撞。**联合预测（Joint Prediction）** $p(Y_1, \dots, Y_{N_a} \mid O)$ 直接对多车协同未来场景建模以消除物理冲突；
2. **开环单向预测切断了博弈闭环**：主路蓝车让不让行，取决于自车正在考虑的候选轨迹 $\tau_{\text{ego}}$。引入**动作条件预测（Action-conditioned Prediction）** $p(Y_{\text{other}} \mid O, \tau_{\text{ego}})$ 后，预测与规划便耦合为期望风险评估：

| 自车候选计划 $\tau_{\text{ego}}$ | 蓝车让行代价（设条件概率 $1-p$） | 蓝车抢行不让代价（设条件概率 $p$） | 给定 $p = 0.30$ 时的期望代价 |
|---|---:|---:|---:|
| 立即切入主路 | $1.0$ | $100.0$ | $0.70 \times 1.0 + 0.30 \times 100.0 = 30.70$ |
| 匝道控速等待空隙 | $5.0$ | $5.0$ | $5.00$ |

期望准则下，立即切入的代价为 $(1 - p)\cdot 1 + 100p = 1 + 99p$。令 $1 + 99p = 5$ 解得决策翻转临界概率 $p^* = \frac{4}{99} \approx 4.04\%$：只要模型将对方抢行不让的概率低估至 $4\%$ 以下，纯软期望就会激进切入。因此在真实规划器中，概率期望只用于可行候选间的偏好排序，高概率碰撞分支必须通过下一章的硬安全约束予以排除（详细交互约束算例见[工程场景课 5：匝道汇入](../foundations/business/05-merging.md)）。

**延伸专题：** [041 运动学预测基线](../topics/041-kinematic-prediction.md) · [042 多模态预测](../topics/042-multimodal-prediction.md) · [045 联合预测](../topics/045-joint-prediction.md) · [046 动作条件预测](../topics/046-action-conditioned-prediction.md) · [047 博弈交互视角](../topics/047-game-theory.md) · [049 预测评价指标](../topics/049-prediction-metrics.md) · [050 预测与规划耦合](../topics/050-prediction-planning-coupling.md)

---

<a id="chapter-06"></a>
## 第六章　运动规划：Frenet 解耦与受约束轨迹优化

汇入主路并驶向半幅施工区时，规划模块收到了道路边界、静态锥桶包络、动态旁车的多模态预测以及自车当前位姿与速度。它不能只输出一句“向左微调绕障”，而必须在几十毫秒内计算出一条满足车辆非完整几何约束、轮胎动力学极限与无碰撞走廊的平滑时空轨迹 $\tau^*$。

### 6.1 Frenet $(s, l)$ 自然坐标系解耦及其大曲率奇异边界

在弯曲道路上直接在全局笛卡尔坐标 $(x, y)$ 中耦合求解横纵向避障是一个高度非凸的时空难题。工业界主流模块化规划器（奠基文献见 Werling et al., *Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame*, IJRR 2010；以及 Apollo EM Planner）引入沿平滑参考车道中心线的 **Frenet 坐标系 $(s, l)$**：

- **纵向弧长进度 $s$**：自车投影在参考中心线上的累积弧长（单位：$\text{m}$），描述沿路前进了多远；
- **横向法向偏移 $l$**：自车距参考线投影点的有符号垂直距离（向左为正，单位：$\text{m}$），描述偏离车道中心线多宽。

给定参考线上投影点 $\mathbf{r}(s) = [x_r(s), y_r(s)]^T$、切向角 $\theta_r(s)$ 与参考曲率 $\kappa_r(s)$，笛卡尔坐标与 Frenet 坐标满足正交变换关系：

$$\begin{bmatrix} x \\ y \end{bmatrix} = \begin{bmatrix} x_r(s) \\ y_r(s) \end{bmatrix} + l \begin{bmatrix} -\sin\theta_r(s) \\ \cos\theta_r(s) \end{bmatrix}, \qquad \dot{s} = \frac{v \cos(\psi - \theta_r)}{1 - \kappa_r(s)\,l}$$

借此，原本耦合的二维时空规划被近似解耦为两级低维子问题：
1. **路径规划 $l(s)$**：在 $s\text{--}l$ 空间走廊内避开静态施工锥桶与路沿，优化横向偏移及对弧长的导数 $l'(s) = \frac{\mathrm{d}l}{\mathrm{d}s}, l''(s) = \frac{\mathrm{d}^2 l}{\mathrm{d}s^2}$；
2. **速度规划 $s(t)$**：将动态旁车在未来各时刻侵入本车路径的区间投射到 **$s\text{--}t$ 时空图（ST-Graph）** 上作为禁入障碍块，先通过动态规划/搜索决定从某障碍块上方（加速抢先通过）还是下方（减速让行）穿过，选出拓扑连通的凸时空走廊，再用二次规划平滑速度曲线。

**Frenet 变换的硬失效边界**：注意速度变换式分母中的因子 **$1 - \kappa_r(s)\,l$**！当参考线曲率很大（如路口急掉头弯或小半径匝道，曲率半径 $R_r = 1/\kappa_r = 6.0\text{ m}$）且车辆横向偏离较宽（$l \ge 6.0\text{ m}$，越过了参考圆弧的圆心）时，$1 - \kappa_r l \le 0$，同一个笛卡尔点会对应多个投影 $s$，Frenet 映射发生**数学奇异（Singularity）**，且在急弯处将横纵向动能强行拆开会扭曲真实的合成向心加速度约束。因此在狭窄车位泊车（需频繁倒车换向 $\dot{s}$ 变号）或无参考线的大曲率路口，工程上必须切回笛卡尔空间运动规划（如 Hybrid A* + 笛卡尔非线性轨迹优化）。

### 6.2 时间压缩对横向速度与加速度的平方放大

几何路径看似平滑可行，一旦把完成时间压缩，动力学需求就会急剧越界。考察一条在时间 $T$ 内从当前车道中心 $l(0) = 0$ 平滑换道至左侧 $l(T) = 1.0\text{ m}$、且起止时刻横向速度均为零（$\dot{l}(0) = \dot{l}(T) = 0$）的三次多项式横向轨迹：

$$l(t) = 3\left(\frac{t}{T}\right)^2 - 2\left(\frac{t}{T}\right)^3, \qquad t \in [0, T]$$

对时间 $t$ 连续求一阶导（横向速度）与二阶导（横向加速度）：

$$\dot{l}(t) = \frac{6}{T}\left[\frac{t}{T} - \left(\frac{t}{T}\right)^2\right] \implies \dot{l}_{\max} = \dot{l}\!\left(\frac{T}{2}\right) = \frac{1.5}{T}$$

$$\ddot{l}(t) = \frac{6}{T^2}\left(1 - \frac{2t}{T}\right) \implies |\ddot{l}|_{\max} = |\ddot{l}(0)| = |\ddot{l}(T)| = \frac{6.0}{T^2}$$

直接对比 $T = 3.0\text{ s}$（平顺换道）与 $T = 1.0\text{ s}$（紧急猛切）的物理导数量级：

| 换道总时长 $T$ | 空间横向终点 $l(T)$ | 峰值横向速度 $\dot{l}_{\max} \propto 1/T$ | 峰值横向加速度 $\lvert\ddot{l}\rvert_{\max} \propto 1/T^2$ | 舒适与稳定性判断 |
|---:|---:|---:|---:|---|
| $T = 3.0\text{ s}$ | $1.0\text{ m}$ | $0.50\text{ m/s}$ | $0.67\text{ m/s}^2$ | 平顺舒适（远低于日常舒适阈值 $2.0\text{ m/s}^2$） |
| $T = 1.0\text{ s}$ | $1.0\text{ m}$ | $1.50\text{ m/s}$（**$3$ 倍**） | $6.00\text{ m/s}^2$（**$9$ 倍**） | 逼近湿滑路面侧滑极限，且起止瞬时 Jerk 冲击巨大 |

空间位移完全相同，时间缩短为三分之一，加速度需求暴涨九倍。此外，该三次多项式在 $t=0$ 处加速度从 $0$ 阶跃至 $+6/T^2$（加加速度 Jerk 无界，方向盘无法瞬时打到位），因此工业级轨迹生成至少采用**五次多项式（Quintic Polynomial，固定起止位置、速度、加速度共 6 个边界条件）**或分段三次样条二次规划。

### 6.3 搜索、采样与二次规划（QP）轨迹优化的标准矩阵形式

规划算法族按问题结构分工协作：离散图搜索（如在 $[x, y, \psi]$ 连续状态上扩展运动基元的 **Hybrid A***）与随机采样（RRT* / 状态格 Lattice）擅长在非凸障碍物之间找出一条**连通同伦类（粗糙初始解与凸走廊边界）**；随后交由**数值最优化**在凸走廊内精细打磨平顺轨迹。

以分段加加速度恒定（Piecewise-Jerk）的路径或速度平滑为例，在 $N$ 个离散网格点上定义状态决策向量 $\mathbf{z} = [s_0, \dot{s}_0, \ddot{s}_0,\; \dots,\; s_{N-1}, \dot{s}_{N-1}, \ddot{s}_{N-1}]^T \in \mathbb{R}^{3N}$。当目标函数为各状态偏差与导数的二次加权和、且碰撞走廊与动力学均为线性边界时，问题化归为**凸二次规划（Convex Quadratic Programming, QP）**：

$$\min_{\mathbf{z}} \;\frac{1}{2} \mathbf{z}^T P \mathbf{z} + \mathbf{q}^T \mathbf{z} \qquad \text{s.t.} \quad A_{\text{eq}} \mathbf{z} = \mathbf{b}_{\text{eq}}, \quad \mathbf{l}_{\text{ineq}} \le A_{\text{ineq}} \mathbf{z} \le \mathbf{u}_{\text{ineq}}$$

逐项拆解矩阵中的物理含义：

1. **半正定代价矩阵 $P \succeq 0$ 与线性项 $\mathbf{q}$**：汇总参考速度跟踪误差 $w_v \sum (\dot{s}_k - v_{\text{ref}})^2$、舒适度加速度惩罚 $w_a \sum \ddot{s}_k^2$ 以及平滑度加加速度惩罚 $w_j \sum \left(\frac{\ddot{s}_{k+1} - \ddot{s}_k}{\Delta t}\right)^2$；
2. **线性等式约束 $A_{\text{eq}} \mathbf{z} = \mathbf{b}_{\text{eq}}$**：锁死初始测量状态 $[s_0, \dot{s}_0, \ddot{s}_0]^T = \mathbf{x}_{\text{init}}$，以及相邻步之间的三阶泰勒运动学积分连续性（令 $j_k = \frac{\ddot{s}_{k+1} - \ddot{s}_k}{\Delta t}$）：

    $$\dot{s}_{k+1} - \dot{s}_k - \frac{\Delta t}{2}\ddot{s}_k - \frac{\Delta t}{2}\ddot{s}_{k+1} = 0, \qquad s_{k+1} - s_k - \dot{s}_k \Delta t - \frac{\Delta t^2}{3}\ddot{s}_k - \frac{\Delta t^2}{6}\ddot{s}_{k+1} = 0$$

3. **线性不等式硬边界 $\mathbf{l}_{\text{ineq}} \le A_{\text{ineq}} \mathbf{z} \le \mathbf{u}_{\text{ineq}}$**：强制满足时空无碰撞走廊 $s_{\min, k} \le s_k \le s_{\max, k}$、道路限速且禁止倒车 $0 \le \dot{s}_k \le v_{\text{limit}, k}$、驱动与制动物理包络 $a_{\min} \le \ddot{s}_k \le a_{\max}$。

凸 QP 的巨大工程优势是拥有成熟的毫秒级求解器（如 OSQP），只要可行域非空即保证收敛到全局唯一最优解。但阅读与实现时必须防住两类边界故障：
- **硬约束冲突导致无可行解（Infeasibility）**：当感知噪声突然让障碍物框侵入缓冲区导致 $s_{\min, k} > s_{\max, k}$ 时，纯硬约束求解器会直接报错返回空解！工程上必须为软安全缓冲边界引入非负松弛变量 $\xi_k \ge 0$（并在目标函数中附加高额惩罚 $\rho \sum \xi_k^2$），且配置无解时的确定性保底减速轨迹；
- **离散点间穿模（Tunneling）与主动信息探查**：若时间步长过大（如 $\Delta t = 1.0\text{ s}$），车辆可能在 $t_k$ 与 $t_{k+1}$ 两个均无碰撞的采样点之间扫过细杆障碍物，必须加密采样并采用车体矩形双圆/多圆包络或连续扫掠体积（Swept Volume）做几何碰撞检验。此外，面对第二章的公交站遮挡盲区，安全规划通过主动降速并微调横向位置扩大视线张角，本身也是在用当前动作降低下一拍的感知不确定性。

**延伸专题：** [051 行为规划状态机](../topics/051-behavior-planning.md) · [052 搜索规划 A* 与 Hybrid A*](../topics/052-search-planning.md) · [053 采样规划 RRT*](../topics/053-sampling-planning.md) · [054 优化规划 QP 与 iLQR](../topics/054-optimization-planning.md) · [055 时空联合规划](../topics/055-spatiotemporal-planning.md) · [056 风险敏感规划](../topics/056-risk-planning.md) · [060 舒适性与动力学可行性](../topics/060-comfort-feasibility.md)

---

<a id="chapter-07"></a>
## 第七章　车辆控制与实时链路：动力学约束、MPC 与结果新鲜度

规划模块给出了未来 $3\text{ s}$ 的平滑参考轨迹，但路面横坡、阵风扰动、轮胎非线性侧偏以及转向电机与制动液压的响应滞后，都会让车辆实际轨迹偏离参考线。控制器的核心任务是以 $50\text{--}100\text{ Hz}$ 高频读取局部状态反馈，实时解算转向与加减速指令把跟踪误差压回零附近。

### 7.1 运动学单轨（自行车）模型与高速侧偏失效条件

汽车前桥两轮与后桥两轮在低速转向时可合并简化为前后共面的单轨两轮模型（Kinematic Single-Track / Bicycle Model，推导参见 [Dellaert & Hutchinson 车辆运动学 §6.2](https://www.roboticsbook.org/S62_driving_actions.html) 与 Rajamani *Vehicle Dynamics and Control* Ch.2）。以**后轴中心** $(x, y)$ 为参考点，设轴距为 $L$、车头航向角为 $\psi$、后轴纵向车速为 $v$、等效前轮转角为 $\delta$、纵向加速度为 $a$，连续时间运动学微分方程组为：

$$\dot{x} = v \cos\psi, \qquad \dot{y} = v \sin\psi, \qquad \dot{\psi} = \frac{v}{L}\tan\delta, \qquad \dot{v} = a$$

前两式直接编码了**非完整运动约束（Nonholonomic Constraint）** $\dot{y}\cos\psi - \dot{x}\sin\psi = 0$：后轮不能像桌面鼠标一样直接向侧面平移，必须借由纵向滚动配合前轮偏角逐步改变航向。

**数值算例**：设乘用车轴距 $L = 2.80\text{ m}$、等效前轮转角 $\delta = 0.10\text{ rad}$（约 $5.73^\circ$；若转向传动比为 $15:1$，对应方向盘转角约 $86^\circ$）。瞬时转弯半径为 $R = \frac{L}{\tan\delta} \approx \frac{2.80}{0.10033} \approx 27.91\text{ m}$。
- 当低速行驶 $v = 5.0\text{ m/s}$ 时，横摆角速度 $\dot{\psi} = \frac{5.0}{27.91} \approx 0.179\text{ rad/s}$，所需向心横向加速度仅 $a_y = \frac{v^2}{R} \approx 0.90\text{ m/s}^2$；
- 当车速提升 $3$ 倍至 $v = 15.0\text{ m/s}$（$54\text{ km/h}$）且保持同一转角时，所需向心横向加速度按车速平方暴涨 $9$ 倍至 $a_y = \frac{15^2}{27.91} \approx \mathbf{8.06\text{ m/s}^2}$（已逾 $0.82g$）！

#### 运动学模型的物理失效边界：轮胎侧偏角与摩擦圆
上述运动学方程依赖一条严苛的几何假设：**前后轮胎零侧偏（车轮质心速度方向严格等于车轮平面指向）**。这一假设仅在低速或小横向加速度（经验工程边界通常为 **$|a_y| \lesssim 0.3g \approx 3.0\text{ m/s}^2$**，参见 Kong et al., *Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design*, IEEE IV 2015）下近似成立。一旦进入高速紧急变道或湿滑弯道，运动学模型从两方面彻底失效：

1. **轮胎侧偏动力学（Tire Slip Angle）**：真实橡胶轮胎必须发生弹性侧向形变、在车轮速度方向与朝向之间张开**侧偏角 $\alpha_f, \alpha_r$**，才能产生侧向抓地力（线性区近似为 $F_{yf} \approx C_{\alpha f}\alpha_f$，$C_{\alpha f}$ 为轮胎侧偏刚度）。此时车辆真实运动方向偏离航向角 $\psi$（出现质心侧偏角 $\beta$），必须在状态向量中纳入横向速度 $v_y$ 与横摆角速度 $r = \dot{\psi}$、车辆质量 $m$ 及横摆转动惯量 $I_z$，升级为**动力学自行车模型（Dynamic Bicycle Model）**；
2. **轮胎摩擦圆耦合饱和（Friction Circle）**：轮胎纵向驱动/制动力 $F_x$ 与侧向转向力 $F_y$ 的矢量和受路面法向载荷 $F_z$ 与附着系数 $\mu$ 硬性封顶：

    $$\sqrt{F_x^2 + F_y^2} \le \mu F_z$$

    在冰雪路面（$\mu \approx 0.20$，最大总水平加速度不足 $2.0\text{ m/s}^2$）若一边重刹耗尽 $F_x$、一边按纯运动学公式猛打前轮转角 $\delta$，轮胎侧向力饱和打滑，车辆将发生严重推头（不足转向冲出弯外）或甩尾失稳。

### 7.2 几何纯追踪、比例反馈极点与模型预测控制（MPC）

先看两类轻量级基础控制律的机理与边界：

- **横向纯追踪（Pure Pursuit）**：在参考路径前方截取距离后轴为前视距离 $L_d$ 的目标点（该点视线与车头航向夹角为 $\alpha$），令后轴经过一段恒曲率圆弧命中该点，几何导出前轮转角：

    $$\delta = \arctan\!\left(\frac{2 L \sin\alpha}{L_d}\right)$$

    设 $L = 2.5\text{ m}, L_d = 10.0\text{ m}, \alpha = 0.10\text{ rad}$，则 $\delta \approx 0.0499\text{ rad}$（$2.86^\circ$）。$L_d$ 选得过短在高速下极易高频蛇行振荡，$L_d$ 选得过长则会在急弯内侧严重“切弯（Cutting Corners）”压线（工程上常令 $L_d = l_0 + k_v v$ 随车速线性拉长）。
- **离散反馈增益不能无限调大**：考虑周期 $\Delta t = 0.5\text{ s}$、底盘执行效率 $\beta = 0.8$ 的速度比例反馈 $a_{\text{cmd}} = k_p(v_{\text{ref}} - v_k)$，速度误差递推满足 $e_{k+1} = (1 - 0.4 k_p)e_k$。当 $k_p = 1.0\text{ s}^{-1}$ 时误差按 $0.6^k$ 平稳衰减；当增益调大至 $k_p = 6.0\text{ s}^{-1}$ 时，极点落到 $-1.4$（$|-1.4| > 1$），系统在加减速间剧烈正负发散振荡（叠加通信延迟后稳定裕度进一步收窄）。

#### 模型预测控制（MPC）：带物理约束的多步滚动二次规划
为了同时处理横纵向多变量耦合、前瞻未来弯道曲率变化并严格遵守方向盘转角与转角速率极限，现代跟踪控制广泛采用**模型预测控制（Model Predictive Control, MPC）**（详见 [059 MPC 专题](../topics/059-model-predictive-control.md) 与 [OSQP 官方 MPC 求解规范](https://osqp.org/docs/examples/mpc.html)）。

将非线性车辆模型沿参考轨迹 $(\mathbf{x}_{\text{ref}, k}, \mathbf{u}_{\text{ref}, k})$ 线性化并离散化，得到误差状态状态空间方程 $\tilde{\mathbf{x}}_{k+1} = A_k \tilde{\mathbf{x}}_k + B_k \tilde{\mathbf{u}}_k$。在每个控制拍，以当前实测误差 $\tilde{\mathbf{x}}_0$ 为起点，求解向前看 $N_p$ 步的受约束有限时域最优控制问题：

$$\begin{aligned}
\min_{\tilde{\mathbf{u}}_{0:N_p-1}} \quad & \tilde{\mathbf{x}}_{N_p}^T Q_f \tilde{\mathbf{x}}_{N_p} + \sum_{k=0}^{N_p-1} \left(\tilde{\mathbf{x}}_k^T Q \tilde{\mathbf{x}}_k + \tilde{\mathbf{u}}_k^T R \tilde{\mathbf{u}}_k + \Delta\tilde{\mathbf{u}}_k^T R_\Delta \Delta\tilde{\mathbf{u}}_k\right) \\
\text{s.t.} \quad & \tilde{\mathbf{x}}_{k+1} = A_k \tilde{\mathbf{x}}_k + B_k \tilde{\mathbf{u}}_k, \quad \mathbf{u}_{\min} \le \mathbf{u}_{\text{ref}, k} + \tilde{\mathbf{u}}_k \le \mathbf{u}_{\max}, \quad |\Delta\mathbf{u}_k| \le \Delta\mathbf{u}_{\max}
\end{aligned}$$

式中 $Q \succeq 0, Q_f \succeq 0$ 惩罚横向位置、航向与速度跟踪偏差，$R \succ 0$ 与 $R_\Delta \succ 0$ 抑制控制量幅度与方向盘抽动速率（$\Delta\mathbf{u}_k = \mathbf{u}_k - \mathbf{u}_{k-1}$）。**滚动时域（Receding Horizon）核心机制是：每次算出未来一整串最优序列 $\{\mathbf{u}_0^*, \mathbf{u}_1^*, \dots, \mathbf{u}_{N_p-1}^*\}$，只把第一个动作 $\mathbf{u}_0^*$ 下发给底盘；下一拍拿到真实环境反馈的新状态后，推翻旧计划重新求解未来 $N_p$ 步。**

**两步标量滚动算例**：设无量纲离散系统 $x_{k+1} = x_k + u_k$，初始偏差 $x_0 = 1.5$，预测时域 $N_p = 2$，最小化终端状态与两步控制代价之和 $J = x_2^2 + u_0^2 + u_1^2 = (x_0 + u_0 + u_1)^2 + u_0^2 + u_1^2$。对 $u_0, u_1$ 求偏导令为零：

$$\begin{cases} 2(1.5 + u_0 + u_1) + 2u_0 = 0 \\ 2(1.5 + u_0 + u_1) + 2u_1 = 0 \end{cases} \implies u_0^* = -0.5,\quad u_1^* = -0.5$$

开环预期状态序列为 $1.5 \to 1.0 \to 0.5$。控制器仅执行首步 $u_0^* = -0.5$；设此拍遭遇路面横坡扰动 $w_0 = +0.2$，下一拍实测状态变为 $x_1 = 1.5 - 0.5 + 0.2 = 1.2$。第二拍控制器绝不机械照搬旧计划里的 $-0.5$，而是从新测量 $x_1 = 1.2$ 重新向后看两步，立即算出修正后的首步最优指令 $u_{\text{new}, 0}^* = -\frac{1.2}{3} = -0.4$。

### 7.3 推理耗时、输出频率与结果数据年龄（Age of Information）

车端实时控制最容易掉进的性能误区，是把“神经网络单次推理耗时 $30\text{ ms}$”或“规划输出频率 $20\text{ Hz}$”等同于“控制延迟只有 $30\text{ ms}$”。

必须沿统一硬件时钟轴追踪一帧观测从光子曝光到轮缸发力的**完整数据年龄 $t_{\text{age}} = t_{\text{act}} - t_{\text{exp}}$**：如果一帧图像在异步消息队列里排队等待了 $150\text{ ms}$，网络推理花 $30\text{ ms}$，规划与底盘CAN总线传输建压又花 $50\text{ ms}$，那么当执行器真正响应时，这份动作依据的是 **$230\text{ ms}$ 以前**的旧世界——在 $20\text{ m/s}$ 车速下自车已向前驶出 $4.6\text{ m}$！因此在 MPC 或轨迹跟踪入口，控制器必须读取轨迹附带的原始基准时间戳 $t_{\text{ref}}$，先用高频 IMU/轮速积分将自车当前状态前推（或在轨迹上按当前时刻 $t_{\text{now}}$ 插值截断已过期的头几百毫秒轨迹段），并对底盘转向滞后做前向预测补偿（三段式液压建压与队列延迟账本详见[工程场景课 1](../foundations/business/01-braking.md)与[场景课 6](../foundations/business/06-release.md)）。

**延伸专题：** [057 车辆运动学与动力学模型](../topics/057-vehicle-models.md) · [058 横纵向轨迹跟踪](../topics/058-trajectory-tracking.md) · [059 模型预测控制 MPC](../topics/059-model-predictive-control.md) · [086 车端推理与量化](../topics/086-onboard-inference.md) · [087 实时链路与结果新鲜度](../topics/087-realtime-latency.md)

---

<a id="chapter-08"></a>
## 第八章　从数据中学会驾驶：模仿复合误差、DAgger 与参数微调

面对千变万化的非结构化路口博弈与复杂视觉语义，手工编写全覆盖的 `if-else` 状态机与启发式代价权重很快遭遇天花板。数据驱动学习通过大规模驾驶样本拟合从传感器观测到场景表征或驾驶轨迹的参数化映射 $f_\theta$，把工程重心转移到了**监督信号设计、闭环分布偏移抑制与数据隔离切分**上。

### 8.1 损失函数汇总尺度、多层反向传播与多任务冲突

模型训练与车端推理在生命周期上严格隔离：**离线训练**通过损失函数梯度修改参数 $\theta$；**车端推理**冻结参数 $\theta$ 只做前向计算；**独立评测**在密封场景上统计行为表现。

即使预测目标相同，不同损失范数也会给出截然不同的惩罚尺度与梯度性质。设某条两步预测轨迹在两个时刻的欧氏距离偏差分别为 $e_1 = 1.0\text{ m}$ 和 $e_2 = 3.0\text{ m}$：

- **平均绝对距离（L1 / ADE）**：$\frac{1.0 + 3.0}{2} = 2.0\text{ m}$，各点梯度幅值恒定，对异常标注噪声鲁棒；
- **均方误差（MSE）**：$\frac{1.0^2 + 3.0^2}{2} = 5.0\text{ m}^2$（注意单位是平方米），误差为 $3.0\text{ m}$ 的点产生的梯度是 $1.0\text{ m}$ 点的 $3$ 倍，训练优先压制大偏差，但也易被脏标签带偏；
- **均方根误差（RMSE）**：$\sqrt{5.0} \approx 2.236\text{ m}$，量纲还原为米，但因平方加权故恒有 $\text{RMSE} \ge \text{ADE}$。

深度网络通过多层仿射变换与逐元素非线性激活（如 ReLU / GELU）复合表达复杂特征：前向产生激活与标量损失 $\mathcal{L}$，反向传播（Backpropagation）沿计算图依赖链应用链式法则求精确偏导 $\nabla_\theta \mathcal{L}$，再由优化器（如维护一二阶梯度动量的 AdamW）执行参数更新（含隐层与交叉熵的 9 参数逐项手算见[九参数神经网络完整训练算例](../examples/neural-network-training.md)；特征标准化防泄漏手算见[工程场景课 4](../foundations/business/04-training.md)）。当端到端网络联合优化多任务损失 $\mathcal{L}_{\text{total}} = \mathcal{L}_{\text{plan}} + \lambda_{\text{det}}\mathcal{L}_{\text{det}} + \lambda_{\text{occ}}\mathcal{L}_{\text{occ}}$ 时，各损失原始数值量级与权重系数 $\lambda$ 直接决定共享骨干收到的合成梯度方向——感知子指标上升并不自动保证规划轨迹更安全。

### 8.2 行为克隆（BC）复合误差 $\mathcal{O}(T^2 \epsilon)$ 与 DAgger / 闭环纠偏

自动驾驶中最基础的学习范式是**行为克隆（Behavior Cloning, BC）**：收集人类专家驾驶日志 $\mathcal{D} = \{(o_t, a_t^*)\}$，直接将其当作标准独立同分布（i.i.d.）监督学习问题，最小化单步模仿损失 $\mathbb{E}_{s \sim d_{\pi^*}}[\ell(\pi_\theta(s), \pi^*(s))]$。

为什么离线验证集上单步误差极低的行为克隆模型，一放到闭环道路上连续开几十秒就容易画龙甚至冲出马路？Ross 与 Bagnell（*Efficient Reductions for Imitation Learning*, AISTATS 2010；以及 [DAgger, AISTATS 2011 §2–§3](https://arxiv.org/abs/1011.0686v3)）给出了著名的**复合误差二次爆炸定理**：

1. **标准 i.i.d. 监督测试（开环）**：每一拍的测试状态 $s_t$ 都强制从专家轨迹分布 $d_{\pi^*}$ 中独立抽取。若策略在专家分布上的单步犯错概率（或一步期望偏差）上界为 $\epsilon$，则 $T$ 步累计期望错误仅按线性增长：$\mathbb{E}\left[\sum_{t=1}^T c_t\right] \le T \epsilon = \mathcal{O}(T\epsilon)$。
2. **闭环序列执行（分布偏移 Covariate Shift）**：自车由学习策略 $\pi_\theta$ 自己控制，第 $t$ 步所处状态采样自策略自身诱导的分布 $d_{\pi_\theta}^t$。一旦 $\pi_\theta$ 在第 $1$ 步以概率 $\epsilon$ 犯了一个小错（例如入弯转角少了 $2^\circ$），车辆在第 $2$ 步就会滑到车道边缘——**人类老司机从不会把车开到那个歪斜位置，因此离线训练集中根本没有“车歪在路边该如何打方向救回来”的纠偏样本**！进入训练未覆盖的分布外状态后，模型的单步犯错率退化至最坏情况 $\mathcal{O}(1)$，导致该次失误在此后剩余的 $(T - t)$ 步里步步错下去。对所有步求和后，$T$ 步闭环期望代价相对专家的差距上界恶化为**随时间步平方增长**：

    $$J(\pi_\theta) - J(\pi^*) \le T^2 \epsilon = \mathcal{O}(T^2 \epsilon)$$

    例如控制周期 $10\text{ Hz}$ 下连续行驶 $10\text{ s}$（$T = 100$ 步），即便单步失误率低至 $\epsilon = 0.1\%$，开环线性累积仅 $0.1$，闭环二次最坏上界却高达 $100^2 \times 0.001 = 10$（彻底脱轨）！

#### 破解复合误差的三类工程路线及其现实代价
- **在线交互数据聚合（DAgger）**：让当前学习策略 $\hat{\pi}_i$ 亲自在环境中闭环驾驶以采样真实状态分布 $s \sim d_{\hat{\pi}_i}$，由专家策略 $\pi^*(s)$ 标注这些偏航状态下的正确纠偏动作并并入训练集重训，理论上可将误差界压回线性的 $\mathcal{O}(T\epsilon)$（若专家本身具备快速恢复稳定性）。*实车难点*：在真实交通中让半生不熟的网络故意开偏极度危险，且人类安全员一旦接管就切断了后续状态，因此工程上主要在**高保真闭环仿真器中用特权规则/RL 专家充当在线标注教师**；
- **轨迹噪声注入与视角合成增强**：离线训练时人为对自车当前位姿施加横向偏移与航向角扰动（并用 3D 重建/NeRF/3DGS 合成偏航视角图像），结合运动学构造平滑拉回中心线的纠偏参考轨迹作为监督标签（见 Laskey et al. DART 及 [DriveZero 精读](../papers/drivezero.md)）；
- **切断运动学惯性外推捷径（Causal Confusion）**：如 [FIVE-VLA Table 5](../papers/five-vla.md) 实证所示，直接把过去 3 帧自车位置坐标喂给模仿网络，虽使开环 ADE 从 $0.549\text{ m}$ 降至 $0.373\text{ m}$，却让模型偷懒学会沿历史轨迹惯性外推而忽视视觉路况，闭环成功率从 $73.03\%$ 跌至 $64.39\%$。抑制自车状态捷径（如对历史状态做 Dropout 或改用隐式动作特征）是端到端模仿学习上车前的必查项。

### 8.3 强化学习、特权教师蒸馏与大模型低秩微调（LoRA）

1. **强化学习（RL）与奖励黑客边界**：将驾驶建模为马尔可夫决策过程（MDP），策略最大化未来累积折扣回报 $G_t = \sum_{k=0}^\infty \gamma^k r_{t+k}$（$\gamma \in [0, 1)$，原理参考 [Dellaert & Hutchinson 强化学习章节](https://www.roboticsbook.org/S66_driving_DRL.html)）。例如动作 A 当步奖励 $1$、下一状态价值 $8$（$\gamma = 0.9 \implies 1 + 0.9\times 8 = 8.2$）优于短视动作 B（当步奖励 $3$、后续价值 $3 \implies 3 + 0.9\times 3 = 5.7$）。但 RL 绝非免调参银弹：若碰撞罚分极重而进度激励不足，策略会收敛到“原地停车永不碰撞”的**奖励黑客（Reward Hacking）**局部最优；而离线强化学习（Offline RL）一旦选出超出历史日志覆盖支撑集（Out-of-Support）的动作，Q 值网络极易产生虚高幻觉。
2. **特权教师-学生蒸馏（Privileged Distillation）**：先在仿真器中给教师模型喂入无遮挡的完美 3D 真值框与高清拓扑地图（特权信息），用 RL 或搜索高效学出强驾驶策略；再冻结教师，监督仅输入多相机图像的学生网络对齐教师动作或中间表征。评估时必须死守信息边界：**绝不能把上帝视角教师的成绩汇报成纯视觉学生的部署能力**，且当障碍物处于物理完全遮挡区时，必须防止学生盲目拟合教师只有靠透视特权才能做出的动作。
3. **预训练基座与 LoRA 低秩适配账本**：接入十亿参数级视觉语言模型（VLM）时，全量微调显存开销巨大且易冲毁通用视觉表征。[LoRA（Hu et al., ICLR 2022 §4.1）](https://arxiv.org/html/2106.09685v2) 冻结原预训练权重矩阵 $W_0 \in \mathbb{R}^{d_{\text{out}} \times d_{\text{in}}}$，仅训练一对秩为 $r \ll \min(d_{\text{in}}, d_{\text{out}})$ 的低秩矩阵 $A \in \mathbb{R}^{r \times d_{\text{in}}}, B \in \mathbb{R}^{d_{\text{out}} \times r}$：

    $$W = W_0 + \frac{\alpha}{r} B A$$

    **参数账本手算**：对单层 $4096 \times 4096$ 投影矩阵，原参数量为 $16{,}777{,}216$；取秩 $r = 8$，可训练增量参数仅为 $2 \times 4096 \times 8 = 65{,}536$，仅占该层原参数的 **$0.39\%$**（显著压缩 Adam 优化器状态显存，推理期还可将 $\frac{\alpha}{r}BA$ 直接合并回 $W_0$ 实现零额外推理延迟）。但注意：前向与反向激活仍需流经庞大的 $W_0$，因此该 $0.39\%$ **不能**等价改写为训练总显存或车端整网推理耗时下降 $99.6\%$。

**延伸专题：** [061 模仿学习](../topics/061-imitation-learning.md) · [062 策略分布偏移与 DAgger](../topics/062-policy-distribution-shift.md) · [063 驾驶强化学习](../topics/063-reinforcement-learning.md) · [081 数据飞轮闭环](../topics/081-data-loop.md) · [083 自动标注与误差传播](../topics/083-labeling.md) · [084 数据切分与防泄漏](../topics/084-data-splits.md)

---

<a id="chapter-09"></a>
## 第九章　端到端、VLA 与世界模型：计算图、注意力与生成规划

传统模块化流水线在感知与规划之间隔着人工设计的“3D 框列表”窄带宽瓶颈：一旦检测阈值卡掉了半遮挡异形障碍或漏传了不确定性分布，下游规划器再精巧也无从补救；而且感知框的回归目标与最终安全平顺驾驶目标并不完全一致。端到端（End-to-End）架构将多环节打通为可联合求导的特征网络，但前面八章的几何、动态与闭环问题一个都没有消失，只是转移到了神经网络的内部接口与训练协议中。

### 9.1 拆清计算图里的三条线：前向推理、训练监督与反向梯度

阅读任何端到端、VLA 或世界模型架构图，第一步是用三支不同颜色的笔分开以下三条链路：

```mermaid
flowchart LR
  I["车端因果输入: 多摄图像 + 自车状态 + 导航指令"] --> E["时空视觉/多模态编码器 f_θ"]
  E --> Z["中间表征 z (BEV / 稀疏 Query / VLM Tokens)"]
  Z --> H["规划解码头 g_φ"]
  H --> T["输出未来轨迹 τ̂"]
  Z --> Aux["辅助感知/占用解码头 (仅训练或可解释监控)"]
  T --> L["多任务训练损失 L_total"]
  Aux --> L
  GT["离线真值: 未来 3s 专家轨迹 + 3D 框/占用标签"] --> L
  L -. "反向更新 φ" .-> H
  L -. "按阶段决定冻结或更新 θ" .-> E
```

- **实线前向流（车端推理可见）**：只能使用当前时刻 $t \le t_0$ 已采集到的传感器与导航输入；
- **离线真值监督流（仅训练期存在）**：未来 $3\text{ s}$ 的专家轨迹与全局真值框只允许汇入损失节点 $\mathcal{L}_{\text{total}}$。若因时序窗口双向注意力未加掩码而让 $t > t_0$ 的帧特征流入了前向编码器 $f_\theta$，即构成严重的未来信息泄漏；
- **虚线梯度流（决定谁被改写）**：“接在同一个网络里”不等于“所有参数全程一起端到端更新”。例如多阶段训练常先用感知任务预训练 $f_\theta$，再冻结 $f_\theta$ 单独训练扩散规划头 $g_\phi$，或在特定分支插入 `stop_gradient` 阻断有害梯度干扰。

### 9.2 从图像卷积/分块到缩放点积注意力的张量账本

视觉信号进入注意力交互前需先转化为特征序列：

1. **2D 卷积（CNN）局部滑动滤波**：用共享权重核提取局部空间模式（接口见 [PyTorch `Conv2d`](https://docs.pytorch.org/docs/2.14/generated/torch.nn.Conv2d.html)）。例如在 $2\times 2$ 灰度块 $\begin{bmatrix}1 & 2 \\ 3 & 4\end{bmatrix}$ 上作用核 $\begin{bmatrix}1 & 0 \\ 0 & -1\end{bmatrix}$，逐元素乘加得 $1\times 1 + 2\times 0 + 3\times 0 + 4\times(-1) = -3$；
2. **视觉 Transformer（ViT）图块序列化**：依据 [Dosovitskiy et al., ViT §3.1](https://arxiv.org/html/2010.11929v2)，一张 $224 \times 224 \times 3$ 的图像按 $16 \times 16$ 无重叠切块，共得 $N = (224/16)^2 = 196$ 个 Patch，每块展平为 $16 \times 16 \times 3 = 768$ 维向量，经线性投影并叠加位置编码（Positional Encoding，弥补无序集合缺乏空间坐标的缺陷）送入注意力层。注意稠密全局自注意力的匹配矩阵规模为 $N \times N$：当多相机多尺度特征将 Token 数 $N$ 从 $196$ 推高至 $20{,}000$ 时，$N^2 = 4 \times 10^8$ 项匹配会直接引爆车端显存与延迟，因此车载 BEV/VLA 普遍改用可变形局部采样、池化压缩或稀疏实例 Query。

#### 注意力张量形状速查与掩码区分
设单场景下有 $N_q = 4$ 个规划/对象查询、$N_k = 100$ 个场景特征 Token，匹配键维数 $d_k = 32$，内容值维数 $d_v = 64$，即 $Q \in \mathbb{R}^{4 \times 32},\; K \in \mathbb{R}^{100 \times 32},\; V \in \mathbb{R}^{100 \times 64}$。对照 [Transformer §3.2](https://arxiv.org/html/1706.03762v7) 逐行核查维度变换（两图块手算全流程见[输入到论文完整算例](../examples/from-input-to-paper.md#attention-weights)）：

$$\begin{aligned}
S = \frac{Q K^T}{\sqrt{d_k}} + M_{\text{attn}} &\quad\longrightarrow\quad [4, 32] \times [32, 100] \to [4, 100] \quad (\text{除以 } \sqrt{32} \text{ 防止高维点积方差过大令 Softmax 梯度饱和}) \\
A = \text{softmax}_{\text{row}}(S) &\quad\longrightarrow\quad [4, 100] \quad (\text{逐行对 } 100 \text{ 个来源归一化，每行和为 } 1) \\
O = A V &\quad\longrightarrow\quad [4, 100] \times [100, 64] \to [4, 64] \quad (\text{每个查询聚合出 } 64 \text{ 维特征})
\end{aligned}$$

多头注意力（Multi-Head Attention）若将总维数 $D = 256$ 拆分为 $h = 8$ 个并行头，则每头子空间维数为 $d_k = 256 / 8 = 32$，拼接后再做线性投影，并非把计算量无条件放大 8 倍。同时严格区分两类 **Mask**：
- **注意力掩码 $M_{\text{attn}}$**：在 Softmax **之前**将禁止访问的位置（如自回归未来 Token 或跨批次无效 Padding）置为 $-\infty$，经 $\exp(-\infty) = 0$ 彻底切断信息流入；
- **损失掩码 $M_{\text{loss}}$**：在网络输出**之后**剔除真值缺失的时间步不计入梯度，它管不住前向传播的因果泄漏。

### 9.3 驾驶 VLA 的动作输出接口与言行脱节风险

视觉-语言-动作模型（VLA）借力大规模图文预训练的视觉语言基座处理罕见长尾语义（如读懂临时施工改道文字牌、识别交警手势），但在接入实车控制时面临关键的**动作输出接口折中**：

1. **离散词表动作 Token 自回归**：将未来路点坐标区间（如横向 $[-10, 10]\text{ m}$）均匀量化为词表中的离散编号（如每 $0.2\text{ m}$ 一档）。缺点是引入固有量化台阶误差，且逐 Token 串行自回归解码延迟高（若先逐字生成几十个汉字的思维链推理文本再吐动作，耗时往往达数百毫秒至秒级，远超 $100\text{ ms}$ 车端预算）；
2. **隐状态直连连续规划头（或快慢双系统）**：不在每次实时控制拍都生成可见文字，而是提取 VLM 一次前向的认知隐特征，直接喂给轻量级 MLP、流匹配或扩散动作专家一次性并行解码整段连续轨迹（Action Chunking）。例如 [FIVE-VLA](../papers/five-vla.md) 同时支持离线/慢速图文推理问答与车端固定提示标记直通路径-速度解码器的高速驾驶模式。

核查 VLA 论文还必须警惕**语言解释与动作输出的解耦脱节**：文字头吐出“前方红灯且有行人，正在减速停车”，并不证明动作头输出的轨迹真的减了速——除非架构设计证明动作严格受该推理条件因果支配并在闭环中实测验证，否则漂亮的事后文字有很大概率只是并行拟合的装饰性旁白。

### 9.4 扩散轨迹生成与驾驶世界模型的工程边界

1. **扩散规划器的前向加噪与双时间轴**：
    基于 [DDPM (Ho et al., NeurIPS 2020 Eq. 4)](https://arxiv.org/html/2006.11239v2) 的规划器通过反向去噪建模多模态轨迹分布。设干净轨迹坐标 $x_0 = 2.0$，噪声层级 $k$ 的信号保留率 $\bar{\alpha}_k = 0.64$，训练程序自行采样标准高斯噪声 $\epsilon = -1.0$，合成为带噪输入：

    $$x_k = \sqrt{\bar{\alpha}_k}\,x_0 + \sqrt{1 - \bar{\alpha}_k}\,\epsilon = 0.8 \times 2.0 + 0.6 \times (-1.0) = 1.0$$

    网络输入 $(x_k, k, \text{场景条件})$ 预测噪声 $\hat{\epsilon}$。若预测有偏 $\hat{\epsilon} = -0.5$（噪声平方误差 $0.25$），反推原样本即偏至 $\hat{x}_0 = \frac{1.0 - 0.6\times(-0.5)}{0.8} = 1.625$。实车部署时切记两点：一是坐标各维度物理范围差异巨大（纵向 $0\text{--}60\text{ m}$ vs 横向 $\pm 5\text{ m}$），加标准单位噪声前必须先做通道归一化；二是 $K$ 步去噪迭代耗时与车端帧率直接博弈（常需配合 DDIM / 一致性蒸馏 / Flow Matching 压缩至 $2\text{--}5$ 步），且后训练常需引入如 [ReCogDrive DiffGRPO](../papers/recogdrive.md) 的仿真奖励微调以抑制不安全模态。
2. **驾驶世界模型（World Models）的三种角色与滚雪球漂移**：
    论文里同叫“世界模型”，实际承担的职责可能完全不同：① **离线数据合成与三维重建**（NeRF / 3DGS / 视频扩散合成闭环新视角）；② **训练期未来预测辅助表征**（如 [ReWorld](../papers/drivelaw-reworld.md) 在推理时仅跑一次前向抽取含未来动态线索的潜特征直通规划头，无需渲染完整视频）；③ **车端或训练期多步想象推演（Model-based Rollout）**。若用第三种方式在模型内部多步推演动作好坏，必须严查**动作条件因果性**（换一个转向动作是否真能引起合理的物理未来变化，而非背诵固定视频背景）以及**推演漂移累积（Rollout Drift）**：每步仅偏差 $0.15\text{ m}$，自回归滚 $20$ 步后场景几何就会面目全非，策略极易学会钻世界模型物理失真的漏洞骗取虚假高分。

**延伸专题：** [064 模块化与端到端](../topics/064-modular-end-to-end.md) · [065 UniAD 专题](../topics/065-uniad.md) · [067 VAD 向量化端到端](../topics/067-vad.md) · [068 Alpamayo 推理与动作专家](../topics/068-alpamayo.md) · [069 驾驶 VLM 与 VLA](../topics/069-vlm-vla.md) · [070 驾驶世界模型](../topics/070-world-models.md)

---

<a id="chapter-10"></a>
## 第十章　评测协议与统计证据：为什么开环 L2 与闭环表现会背离

模型 A 在离线真实数据集上的 3 秒轨迹平均 L2 误差低至 $0.65\text{ m}$，模型 B 的开环 L2 误差为 $0.90\text{ m}$ 却在闭环仿真里碰撞率低一半、完成率高十几个百分点。到底谁开得更好？不拆开评测协议的反馈回路、指标聚合公式与统计分母，任何排行榜数字都可能把研发引向死胡同。

### 10.1 开环 L2 误差与闭环驾驶表现背离的三重机制与一手实证

```mermaid
flowchart TB
  subgraph OpenLoop ["开环回放评测 (Open-Loop Log Replay)"]
    R1["日志第 t 帧传感器 + 专家历史状态"] --> M1["待测模型预测未来轨迹 τ̂_t"]
    M1 --> E1["与人类日志轨迹算 L2 / 代理碰撞"]
    R2["日志第 t+1 帧 (完全无视 τ̂_t，强制重置回人类轨迹!)"] --> M2["下一帧独立预测"]
  end
  subgraph ClosedLoop ["闭环仿真评测 (Closed-Loop Simulation)"]
    S1["仿真第 t 帧当前状态与传感器渲染"] --> M3["待测模型输出轨迹/控制动作"]
    M3 --> Dyn["车辆动力学执行 + 交通环境更新 (非反应式 / 反应式)"]
    Dyn --> S1
  end
```

如上图对比所示，近年来多篇基准研究（Dauner et al., **NAVSIM**, CVPR 2024；Jia et al., **Bench2Drive**, NeurIPS 2024）用大规模对照实验证实：**开环位移误差（Avg. L2 / ADE）与真实闭环驾驶能力之间缺乏可靠相关性，甚至经常反向背离**。其底层机制有三点：

1. **自然驾驶日志的直行偏置与盲人自车状态捷径**：
    在 nuScenes 等常规采集日志中，约 **$75\%$ 的片段只需匀速直行**。只要给一个多层感知机喂入自车当前速度、加速度与过去几步运动状态——**完全蒙住所有摄像头和激光雷达（即盲人基线 Ego Status MLP / AD-MLP）**——就能靠运动学惯性外推刷出媲美多模态大模型的开环 L2 误差！一旦放到筛除了平凡直行或需要真实交互避障的测试中，盲人捷径立刻原形毕露：
    - 在 **NAVSIM `navtest`**（CVPR 2024 Table 1，共 $12\text{k}$ 个有挑战的真实传感器场景）上，`Constant Velocity` 恒速基线 PDMS 仅 $20.6$，`Ego Status MLP` 仅拿到 **$65.6$**，而真正读取相机/激光感知的 `LTF`（$83.8$）、`TransFuser`（$84.0$）与 `UniAD`（$83.4$）拉开其近 $18$ 分（人类专家为 $94.8$）；
    - 在 **Bench2Drive**（NeurIPS 2024 Table 3，`base` 训练集统一重训后在 CARLA $220$ 条交互路线闭环测试）上，`AD-MLP` 开环 L2 恶化至 $3.64\text{ m}$，**闭环驾驶分数 DS 仅 $18.05$，路线成功率 SR 为 $\mathbf{0.00\%}$**。
2. **单一日志真值错误惩罚合法的多模态避险轨迹**：
    遇到前方压线慢车时，人类示范司机选择了稍微减速跟车，而待测规划器选择了保持安全横向净距向左微绕 $0.4\text{ m}$——物理上反而离障碍更安全，但在开环 L2 眼里却被扣了 $0.4\text{ m}$ 的“偏离真值罚分”（正如 UniAD v2 Table 10 加入占用避碰优化后 3s L2 从 $1.76\text{ m}$ 升至 $1.81\text{ m}$，碰撞率却从 $1.39\%$ 降至 $1.05\%$）。
3. **开环每帧重置，彻底掩盖了闭环复合误差与交互短板**：
    开环评测每过 $0.5\text{ s}$ 就由上帝之手把偏航的车拎回人类专家原位；而在闭环中微小偏航会持续累积。在 Bench2Drive Table 3 与 Table 4 同数据公平对比中，`UniAD-Base` 的开环 Avg. L2（$0.73\text{ m}$）优于 `VAD`（$0.91\text{ m}$），但在汇入、超车、紧急制动等 5 项强交互多能力闭环成功率均值上，`UniAD-Base`（$15.55\%$）反而低于 `VAD`（$18.07\%$）。

### 10.2 三类主流评测协议的折中与聚合公式解剖

既然纯开环不可靠，为什么不全用真实感闭环仿真？因为“真实相机传感器域保真度”与“反应式交通闭环”之间存在工程两难，当前领域形成了两条互补的标准化折中协议：

1. **真实传感器数据驱动的非反应式短时程推演（以 NAVSIM 为代表）**：
    保留真实实车采集的 8 路高清图像与激光点云（零渲染域差），仅在场景初始帧查询一次规划器输出未来 $4.0\text{ s}$ 轨迹，随后不再刷新图像，而是用 **LQR 控制器 + 运动学自行车模型以 $10\text{ Hz}$ 物理展开这 $4.0\text{ s}$**（其他背景车按真实日志非反应式移动），计算综合分数 **PDMS（Predictive Driver Model Score，NAVSIM Eq. 1）**：

    $$\text{PDMS} = \left(\prod_{m \in \{\text{NC},\, \text{DAC}\}} \text{score}_m\right) \times \frac{5 \cdot \text{score}_{\text{EP}} + 5 \cdot \text{score}_{\text{TTC}} + 2 \cdot \text{score}_{\text{C}}}{5 + 5 + 2}$$

    看清这个聚合公式的硬约束结构：前半部分 **无责任碰撞（NC）** 与 **可行驶区域合规（DAC）** 采用**连乘一票否决制**——一旦自车负主责撞车（$\text{NC}=0$）或冲出马路牙子（$\text{DAC}=0$），无论后面自车进度（EP）、碰撞时间裕度（TTC）和舒适度（C）拿多高分，整场景 PDMS 直接归零！同时在阅读总分提升时必须拆查子项：例如 ReCogDrive Table 3 加入 DiffGRPO 后 PDMS 从 $86.5$ 涨至 $90.8$（$+4.3$），核心拉动项是进度 EP 从 $80.9$ 涨至 $87.3$（$+6.4$），而碰撞子分 NC 实际从 $98.1$ 微降至 $97.9$（$-0.2$）。
2. **反应式传感器仿真与原子化短路线闭环（以 nuPlan Reactive / CARLA Bench2Drive 为代表）**：
    在虚拟引擎中实时渲染新视角并让周围背景车通过 IDM 等智能体模型对自车动作做出加减速响应。传统 CARLA Leaderboard v2 采用 $7\text{--}10\text{ km}$ 混合长路线，驾驶分数 $\text{DS} = \text{路线完成率 } R_c \times \prod_k p_k^{n_k}$ 对违规次数做指数衰减连乘——同一水平模型在 $90\%$ 完成率下碰巧闯 $0, 1, 2$ 次红灯（设单次惩罚因子 $0.7$），得分会剧烈跳变为 $90,\; 63,\; 44.1$（标准差高达 $18.9$ 分），绝大多数端到端方法都被压在 $10$ 分以下难以区分。Bench2Drive 将其重构为 **$44$ 类交互场景 $\times 5 = 220$ 条约 $150\text{ m}$ 的原子化短路线**，每条只考单一交互技能，既显著降低了连乘方差，又能直接定位模型究竟是死在无保护左转还是匝道汇入上。

### 10.3 统计严谨性：缺失分母、置信区间、配对回归与零失败上界

拿到实验结果表后，还需过四道基础数理统计关：

1. **崩溃/超时缺失样本的分母边界**：计划评测 $100$ 条等权路线，日志只收回 $90$ 条记录且其中 $81$ 条成功。绝不能静默丢掉缺失的 $10$ 条直接汇报“成功率 $81/90 = 90.0\%$”！在查明原因前，全体 $100$ 条路线的真实成功率只能界定在区间 **$[81.0\%,\; 91.0\%]$** 内（若 $10$ 条缺失系模型驶入死角引发仿真器崩溃，按 Bench2Drive 协议应全部记 $0$ 分，真实成功率为下界 $81.0\%$）。
2. **有限样本波动与 Wilson 二项置信区间**：设在 $n = 100$ 个独立场景上，基线 A 成功 $60$ 次（$\hat{p}_A = 60.0\%$），新方法 B 成功 $64$ 次（$\hat{p}_B = 64.0\%$，提高 $4.0$ 个百分点，相对提升 $6.67\%$）。取双侧 $95\%$ 置信水平 $z = 1.96$，按小样本及边界表现更稳健的 [NIST Wilson 比例区间公式](https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm) 计算中心 $C$ 与半宽 $H$：

    $$C = \frac{\hat{p} + \frac{z^2}{2n}}{1 + \frac{z^2}{n}}, \qquad H = \frac{z \sqrt{\frac{\hat{p}(1 - \hat{p})}{n} + \frac{z^2}{4n^2}}}{1 + \frac{z^2}{n}}$$

    代入 $n=100, \hat{p}_A = 0.60$ 得 $C_A \approx 0.5963, H_A \approx 0.0943$，即 A 的 $95\%$ 置信区间为 $[50.2\%,\; 69.1\%]$；同理 B 为 $[54.2\%,\; 72.7\%]$，仅凭独立比例抽样波动很大。由于 A、B 跑在**同一批 $100$ 个场景**上，必须检查**配对 $2\times 2$ 表**：若两者同成 $55$ 次、仅 A 成 $5$ 次、仅 B 成 $9$ 次、同败 $31$ 次，虽然净增 $9 - 5 = +4$ 次，但 B 在修好 $9$ 个旧痛点的同时**新改坏了 $5$ 个原本能过的场景（退化回归）**，配对差值显著性需用 McNemar 检验或场景配对 Bootstrap 评估（注意相邻视频帧高度自相关，绝不能把 $10{,}000$ 帧当作 $n=10{,}000$ 个独立试验套进公式骗窄置信区间！）。
3. **$N = 1000$ 次零失败能证明多高的安全水平？**
    路测或仿真连续跑了 $n = 1000$ 次独立同分布场景出现 **$0$ 次失败**，绝不等于真实失败概率 $p = 0$。若真实单次失败率为 $p$，连续 $1000$ 次全过的概率为 $(1 - p)^{1000}$。令 $(1 - p)^{1000} = 0.05$（单侧 $95\%$ 置信度“三倍法则” $\approx 3/n$）：

    $$p_{\text{upper}} = 1 - 0.05^{1/1000} \approx 0.002991 \approx 0.299\%$$

    即 $1000$ 次零失败最多只能以 $95\%$ 把握排除“单次失败率高于 $0.3\%$”的劣质策略；要验证 $10^{-6}$ 量级的低风险主张，既需要数量级更大的里程分母，更需要重要性采样加速测试与形式化安全边界配合。
4. **严格单变量受控归因**：若新模型同时换了更大图像主干、翻倍了私有训练数据并加了新损失，总分上涨无法归功于新损失；公平消融必须锁死骨干、数据、训练步数与推理采样候选预算 $K$。

**延伸专题：** [003 开环回放与闭环评测](../topics/003-evaluation-loops.md) · [071 碰撞指标定义](../topics/071-collision-metrics.md) · [072 TTC 碰撞时间](../topics/072-ttc.md) · [073 通行效率与完成率](../topics/073-progress-efficiency.md) · [074 舒适性采样与导数阈值](../topics/074-comfort-metrics.md) · [075 场景覆盖与零失败边界](../topics/075-scenario-coverage.md) · [077 nuPlan 协议解剖](../topics/077-nuplan.md) · [078 Bench2Drive 传感器闭环](../topics/078-bench2drive.md)

---

<a id="chapter-11"></a>
## 第十一章　论文精读方法论：从 UniAD 的架构图与消融表建立证据链

掌握了前十章的物理模型、张量接口与评测统计后，我们打开端到端代表作 **UniAD**（Hu et al., *Planning-oriented Autonomous Driving*, CVPR 2023 Best Paper, 固定核对版本 [arXiv:2212.10156v2](https://arxiv.org/pdf/2212.10156v2)，配套精读见 [065 UniAD 专题](../topics/065-uniad.md)），实战演练如何四遍拆透一篇系统论文，拒绝被宏大摘要牵着走。

### 11.1 第一遍：定位架构图里的信息载体与任务拓扑

翻开 UniAD v2 物理 PDF 第 3 页的 Figure 2，不急着背六个模块缩写，只追一个核心问题：**左前方一辆旁车的像素，究竟经过哪几条张量通道影响了自车最终规划出的未来轨迹？**

![UniAD v2 Figure 2，物理 PDF 第 3 页：任务查询连接感知、预测与规划](../assets/uniad-v2-figure2.webp)

顺着自左向右的数据流逐级核对接口载体：

1. **多视角到共享 BEV 底座**：环视多相机图像经骨干网络与 BEVFormer 编码器聚合为统一的鸟瞰图特征张量 $B$；
2. **稀疏实例与矢量地图查询（TrackFormer & MapFormer）**：上方蓝色 `TrackFormer` 用可学习的目标查询（Track Queries）跨帧关联并提取周围动态参与者的身份与状态特征；下方紫色 `MapFormer` 用地图查询（Map Queries）提取车道线、分道线与人行横道的结构化向量表征；
3. **以自车参与交互的运动预测（MotionFormer）**：绿色 `MotionFormer` 汇聚目标查询、地图查询以及专门设立的**自车查询（Ego-vehicle Query）**，通过多轮目标-目标、目标-地图注意力建模多模态未来轨迹；
4. **实例引导未来占用与规划解码（OccFormer & Planner）**：黄色 `OccFormer` 结合动态目标运动特征与稠密 BEV 特征预测未来多步网格占用图；红色 `Planner` 将携带着全局交互上下文的自车查询与离散导航指令嵌入（Command Embedding：左转/右转/直行的可学习向量，**注意这是离散类别向量映射，并非大语言模型自然语言推理**）相加，从 BEV 空间交叉读取特征解码出初始未来轨迹 $\hat{\tau}$，最后利用预测占用图做碰撞规避后优化输出最终轨迹 $\tau^*$（注：原图注明确说明叠在占用图上的高清地图仅作可视化展示，并非额外输入真值高精地图）。

看清这条链路，就打破了“端到端等于黑盒删掉一切中间模块”的刻板印象：UniAD 显式保留了跟踪、在线建图、运动预测与占用预测四个中间任务及其监督损失，只是把模块间的手工硬阈值框接口换成了**全程可导的高维 Query 向量流**。

### 11.2 第二遍：严格区分训练期优化与推理期优化

论文中同叫“Optimization”，作用位置可能天差地别。核对 UniAD v2 原文 pp.3–5 的两处关键机制：

- **训练期运动监督目标平滑（原文 §2.2）**：由于上游感知预测出的目标起点 $\hat{\mathbf{p}}_0$ 相对真值起点 $\mathbf{p}_0^{\text{gt}}$ 存在定位误差，若强迫下游预测头从有偏差的 $\hat{\mathbf{p}}_0$ 硬生生跳接到真值未来轨迹点，会在第 1 步制造出违背物理惯性的非自然急折速度。作者因此在**离线计算训练损失前**通过非线性优化器平滑修正监督真值轨迹——这一步只在训练期算 Loss 时运行，车端推理时完全不存在；
- **推理期占用引导轨迹避碰优化（原文 §2.4, Occ. Optim.）**：车端在线前向推理时，在 `Planner` 神经网络吐出初始轨迹 $\hat{\tau} \in \mathbb{R}^{T \times 2}$ **之后**，以其为初值、将 `OccFormer` 预测出的未来占用概率网格作为排斥代价场，调用高斯-牛顿数值优化器微调推开靠近高占用网格的路点，产出最终轨迹 $\tau^*$：

    $$\text{车端在线推理链：当前多摄图像} \longrightarrow \text{网络直出轨迹 }\hat{\tau} \xrightarrow{\;\text{Occ. Optim. 数值推开占用区}\;} \text{最终规划轨迹 }\tau^* \longrightarrow \text{底层控制}$$

精确定位了 `Occ. Optim.` 位于网络输出末端之后，你就绝不会在看到后面消融表碰撞率下降时，写出“因为后处理让上游感知编码器提取的特征更准了”这种颠倒因果的外行归因。

### 11.3 第三遍：核对消融原表中的指标反向折中

打开 UniAD v2 物理 PDF 第 8 页的 Table 10（nuScenes 开环规划消融）：

![UniAD v2 Table 10：规划消融](../assets/uniad-v2-table10.webp)

锁定第 3 行（已含全部上游跟踪、地图、运动与占用特征查询，无后优化）与第 4 行（加入 `Occ. Optim.`）在 `3s` 列（及 `Avg.` 列）的真实数值变化：

- **开环位置误差 L2 (@3s)**：从 $1.76\text{ m}$ 上升至 $1.81\text{ m}$，**误差增大了 $+0.05\text{ m}$**；
- **开环碰撞率 Col. Rate (@3s)**：从 $1.39\%$ 下降至 $1.05\%$，**绝对下降 $0.34$ 个百分点**（相对降幅 $\frac{1.39 - 1.05}{1.39} \approx 24.46\%$）。

为什么碰撞少了，L2 位置误差反而变大了？结合第十章与刚才的机制定位，因果链一目了然：`Occ. Optim.` 在推理期根据预测占用场主动把轨迹 $\hat{\tau}$ 从障碍物边缘向外推开了一小段安全余量；这一推，自然让轨迹偏离了人类示范司机贴边开过的原始记录轨迹（导致参照日志打分的 L2 涨了 $5\text{ cm}$），同时换来了几何重叠碰撞率显著下降。

### 11.4 第四遍：收敛证据边界，迁移到新一代论文群

把这次阅读收束为四句滴水不漏的判断：① **改了哪里**：UniAD 用全栈 Query 连接多感知预测任务并在推理末端叠加占用避碰数值优化；② **证据支撑什么**：在 nuScenes 开环评测中，联合任务查询与末端占用优化显著压低了代理碰撞指标，并呈现 L2 与避碰的合理几何折中；③ **尚未覆盖什么**：Table 10 仍属于无动作反馈的 nuScenes 开环回放（后续放到第十章提到的 NAVSIM `navtest` 与 CARLA Bench2Drive 反应式闭环中，UniAD 才真正接受闭环累积误差与算力开销的硬检验）；④ **外推禁区**：不得将开环代理碰撞指标相对下降 $24.46\%$ 表述为“实车道路事故率降低 $24.46\%$”。

沿同一套四遍核查法，可直接切入本站的前沿论文精读与算例后半篇：
- 在 [DriveZero 精读](../papers/drivezero.md) 中拆分特权教师训练、轨迹增强合成、纯视觉学生蒸馏与在线部署四个阶段的信息差；
- 在 [输入到论文完整算例后半篇](../examples/from-input-to-paper.md) 对照 [ReCogDrive](../papers/recogdrive.md)（VLM + 扩散规划 + DiffGRPO 子分折中）与 [FIVE-VLA](../papers/five-vla.md)（历史位置开环降误差 vs 闭环掉成功率）；
- 在 [DriveLaW 与 ReWorld](../papers/drivelaw-reworld.md)、[小米 VLA 方法组](../papers/xiaomi-vla.md)、[世界模型与三维重建组](../papers/xiaomi-worldmodel.md) 与 [数据挖掘与长尾场景组](../papers/xiaomi-data.md) 中横评不同技术路线在车端延迟与数据闭环上的真实取舍。

**延伸专题：** [065 UniAD 详解](../topics/065-uniad.md) · [098 论文精读核查法](../topics/098-reading-papers.md) · [099 技术演示与新闻核查](../topics/099-checking-news.md)

---

<a id="chapter-12"></a>
## 第十二章　系统交付与工程闭环：车端部署、回归分桶与安全论证

自车绕过施工锥桶，平稳倒入终点车位。回到工程研发团队的发布现场：假设新版模型在离线与闭环基准测试中综合分创新高，是不是只要把 `.onnx` / `.engine` 权重文件拷进车载域控制器，就完成了一次安全升级？

在实车系统里，神经网络权重只是十几个紧耦合环节中的一环。预处理色彩通道、内参缩放、INT8 量化截断、中间件异步队列、地图版本以及底盘控制器增益中的任何一处微小失配，都足以让离线拿高分的权重在马路上变成危险源。

### 12.1 相同权重产生迥异行为：车端运行时一致性契约

一份有效的实车测试证据，绑定的不是“某个模型名字”，而是完整的**软硬件配置快照（Configuration Bill of Materials）**：

1. **预处理与几何标定严格对齐（Preprocessing Parity）**：训练代码用 OpenCV 读入 `BGR` 归一化而车端 ISP 硬件直出 `RGB`、图像缩放插值算子不一致、或裁剪后未同步更新相机内参矩阵 $K$，都会在第一层卷积前就喂入分布偏移的数值；
2. **车端量化与算子编译边界**：为塞进车端 SoC（几十至几百 TOPS 功耗受限预算），FP16/FP32 模型常经 TensorRT 编译算子融合并量化至 INT8。若校准集（Calibration Set）未覆盖夜间高动态范围强眩光或极端远距激活值，量化截断误差可能令远距小目标置信度或轨迹末端坐标发生系统性偏移；
3. **吞吐量（Throughput / FPS）不等于端到端延迟（Latency）**：开启多帧 Batch 或多级流水线能把平均帧率刷高，却可能拉长单帧等待队列；安全制动只认最坏尾部耗时——必须监控从传感器曝光到底盘建压的 **p99 端到端数据年龄**（例如要求 $99\%$ 的控制周期内总数据年龄 $\le 120\text{ ms}$）。

### 12.2 分桶回归门禁与跨层根因排错矩阵

全局平均分上涨极易掩盖高风险长尾子集的严重退化。例如在 $1{,}000$ 个密封回归场景中：常规日间跟车（$900$ 个）通过数从 $855$（$95.0\%$）升至 $882$（$98.0\%$），而高危遮挡/无保护左转（$100$ 个）通过数从 $90$（$90.0\%$）跌至 $80$（$80.0\%$）——总体通过率虽从 $94.5\%$ 涨到 $96.2\%$，高危子桶失败率却翻了一倍！准出流程必须对核心安全子桶设置**零退步红线**并逐案审查配对回归表中的 `旧成新败` 样本（详见[工程场景课 6：上线门禁](../foundations/business/06-release.md)）。

当路测或闭环回归发生一次“制动偏晚险些追尾”事件时，切忌拍脑袋归咎于“模型参数太小要加数据”，而应沿系统时间戳自顶向下逐层取证定责：

| 调取的车端黑匣子日志证据 | 排查锁定的系统层级与具体故障模式 |
|---|---|
| 曝光时刻原始图像/点云及视线几何 | 障碍物当时是否尚在物理完全遮挡盲区，或强逆光/水雾令原始信噪比彻底丧失？ |
| 感知框、3D 占用网格与接口字段 | 传感器已拍清，但模型漏检、置信度被阈值误杀，还是 `Unobserved` 盲区在接口处被抹成了 `Free`？ |
| 定位位姿、外参版本与各帧硬件时间戳 | 激光与相机时间戳是否失步？急刹点头俯仰角或 `map` 跳变是否污染了相对速度估计？ |
| 网络直出轨迹 $\hat{\tau}$ vs 后处理优化轨迹 $\tau^*$ | 是网络选错了抢行模态，还是末端 QP / 占用平滑器因约束权重失调把减速轨拉平了？ |
| 控制器加速度请求 $a_{\text{cmd}}$ vs 底盘轮速/油压反馈 | 规划已按时要 $-5\text{ m/s}^2$，但底层 PID 限幅饱和、CAN 报文丢帧、液压建压慢还是湿滑路面触发了 ABS？ |
| 全链路各节点进出时间戳（排队耗时分布） | 单模块算得都对，但图像在中间件队列积压了 $1.0\text{ s}$（如[停车算例延迟对照](../examples/observation-to-control.md#delay-change)中等待从 $0.2\text{ s}$ 变 $1.2\text{ s}$ 让停车点远移 $10\text{ m}$）？ |

时间戳错位靠加一百万帧训练数据也修不好；路面附着饱和改感知骨干也无济于事。准确锁定故障发生的那一层接口，是一切有效迭代的前提。

### 12.3 功能安全（ISO 26262）、预期功能安全（SOTIF）与安全论证

整车安全工程将系统风险严格划分为两条互补防线：

- **功能安全（Functional Safety, ISO 26262）**：防范**电子电气软硬件随机硬件失效或系统性故障**（如电源掉电、相机 GMSL 链路断连、内存位翻转、CAN 制动指令丢包），依靠双冗余供电/制动、看门狗监控、CRC 校验与确定性降级状态机保障；
- **预期功能安全（SOTIF, ISO 21448）**：软硬件**没有任何故障码、完全按设计代码运行**，但因传感器物理局限、算法泛化不足或罕见触发条件（如夕阳低角度直射加白色横置货箱、团雾加施工改道）导致行为不安全。端到端与视觉大模型面临的核心挑战绝大部分属于 SOTIF——必须通过明确划定 ODD 边界、实时分布外（OOD）/定位完好性监测，以及可靠的**最小风险降级策略（MRC）**闭环兜底（注意“立即原地急刹”在高速主路或十字路口中央本身就是高危动作，降级轨迹同样依赖剩余冗余传感与控制能力支撑）。

将限定 ODD 内的具体安全主张（Claims）、分层工程论证（Arguments）与可复核测试/分析证据（Evidence）严密挂钩并诚实列出剩余风险，即构成结构化**安全案例（Safety Case）**。

### 12.4 从反常现象提炼值得深挖的研究问题

走完十二章全栈闭环，你面对新论文与真实工程瓶颈时便拥有了一张精确的物理与计算坐标系。有价值的研究问题极少来自“把两个热门模块拼在一起刷榜”，而往往诞生于**具体可测的系统矛盾**——例如：
- *“为什么目标运动预测的 $\text{minADE}_6$ 降低了 $20\%$，接上闭环规划器后匝道汇入成功率却原地踏步？”*（排查候选概率校准是否失真引发冻结机器人、预测是否缺失自车动作条件、或规划器只用了均值没用多模态分布）；
- *“为什么世界模型生成的未来视频清晰逼真，用它做动作评分微调却在强交互路口频繁撞车？”*（排查世界模型对反事实转向动作的因果响应保真度与多步推演累积漂移）。

先沿着输入输出接口、数学前提与评测协议把一个反常实验现象拆解到证据允许的最深处，提出可被对照实验证伪的假设——这就是从自动驾驶学习者走向独立研究者的起点。

**延伸专题：** [079 安全案例（Safety Case）](../topics/079-safety-case.md) · [080 功能安全与 SOTIF](../topics/080-functional-safety-sotif.md) · [088 故障降级与最小风险策略](../topics/088-degradation.md) · [089 发布回归测试](../topics/089-release-regression.md) · [090 远程协助边界](../topics/090-remote-assistance.md) · [094 乘用车辅助驾驶手册边界](../topics/094-china-adas-manuals.md) · [096 Robotaxi 单位经济模型](../topics/096-unit-economics.md) · [100 领域总图：三个场景串联全栈](../topics/100-domain-map.md)

---

<a id="frontier-reading"></a>
## 从经典理论进入近期前沿：三条专题对读线

读至第八至十一章时，可沿着[从经典理论到前沿架构](../foundations/foundations-to-frontiers.md)整理的以下三条问题演进线，直接对读奠基论文与近年前沿工作的固定版本原图原表：

| 核心系统问题 | 经典奠基机制锚点 | 前沿系统论文实证精读 |
|---|---|---|
| 闭环策略偏航改变状态分布后，历史轨迹输入为何会变成错误外推捷径？ | **DAgger (2011)**：专家状态分布 $d_{\pi^*}$ vs 学习策略自产分布 $d_\pi$ 与 $\mathcal{O}(T^2\epsilon)$ 复合误差 | [FIVE-VLA (2026)：隐式行动记忆 vs 显式位置历史的开闭环反转](../papers/five-vla.md) |
| 多条绕行路线均合法时，如何生成多峰连续轨迹并用闭环指标微调？ | **DDPM (2020)**：前向加噪、反向去噪马尔可夫链与正交双时间轴 $(k, t)$ | [ReCogDrive (2025)：VLM 条件扩散规划与 DiffGRPO 组内相对优势微调](../papers/recogdrive.md) |
| 预测未来演化所学到的动态表征，如何低延迟服务当前时刻的规划决策？ | **World Models (2018)**：视觉 V / 动态记忆 M / 控制器 C 分工与模拟器漏洞风险 | [DriveLaW 与 ReWorld (2026)：潜特征直通规划与离线行为负样本偏好优化](../papers/drivelaw-reworld.md) |

更多企业公开技术路线横评见：[DriveZero 特权教师-学生蒸馏](../papers/drivezero.md) · [小米理解、感知与行动 VLA 方法组](../papers/xiaomi-vla.md) · [世界模型与三维场景重建组](../papers/xiaomi-worldmodel.md) · [数据挖掘与风险场景基准组](../papers/xiaomi-data.md)。

---

<a id="reading-index"></a>
## 核心术语、符号与配套资料速查索引

不同论文可能用同一字母表示不同物理量，查阅时优先核对目标论文的输入输出维度、参考坐标系与损失归约定义。

| 论文高频术语 | 物理/计算本质与核查要点 | 正文与算例位置 |
|---|---|---|
| `route` / `path` / `trajectory` | 拓扑道路序列 / 空间几何曲线 $\mathbf{p}(s)$ / 带时间速度的时空状态序列 $\tau(t)$ | [第一章](#chapter-01) |
| `ODD`（运行设计域） / `MRC` | 系统承诺安全覆盖的外部与自身运行条件集合 / 超出边界后的最小风险安全状态 | [第一、十二章](#chapter-01) |
| `state` $\mathbf{x}_t$ / `observation` $\mathbf{z}_t$ | 决定系统后续演化的物理状态 / 传感器交出的带噪且受遮挡的局部测量 | [第一章](#chapter-01) |
| `intrinsics` $K$ / `extrinsics` $(R,\mathbf{t})$ | 相机三维射线到二维像素的投影内参矩阵 / 传感器与车体等参考系间的 $SE(3)$ 刚体安装变换 | [第二章](#chapter-02) · [场景课 2](../foundations/business/02-coordinates.md) |
| `depth` $Z_c$ / `disparity` $d$ | 相机光轴前向深度 / 双目对齐图像横向视差（测距误差 $\Delta Z \propto Z^2 \Delta d$） | [第二章](#chapter-02) |
| `ToF` / `FMCW` / `radial velocity` $v_r$ | 激光往返飞行时间测距 / 调频连续波差频测距与多普勒测速 / 仅沿视线方向的相对速度投影 | [第二章](#chapter-02) |
| `odom` / `map` / `pose` | 连续平滑但会累积漂移的局部里程计系 / 无长期漂移但会离散跳变的全局地图系 / 位置加姿态 | [第三章](#chapter-03) · [数学速查](../foundations/math-and-state.md) |
| `EKF` / `Jacobian` $F_k, H_k$ | 扩展卡尔曼滤波 / 非线性状态转移与观测函数在当前估计点处的一阶偏导数矩阵 | [第三章](#chapter-03) |
| `factor graph` / `degeneracy` 几何退化 | 多时刻状态与测量残差的二分图最小二乘优化 / 长走廊等结构令 $J^T\Omega J$ 某方向特征值趋零不可观 | [第三章](#chapter-03) |
| `BEV` / `3D Occupancy` / `unobserved` | 鸟瞰俯视特征网格 $[B,C,X,Y]$ / 三维体素占用 $[B,C_{\text{sem}},X,Y,Z]$ / 视线遮挡未知态（严禁混同 `free`） | [第四章](#chapter-04) |
| `IoU` / `Precision` / `Recall` / `AP` | 几何交并比 / 检出框中真值占比 / 真值中被检出占比 / P-R 曲线面积汇总分 | [第四章](#chapter-04) · [030 专题](../topics/030-perception-evaluation.md) |
| `calibration`（概率校准） | 模型输出的置信度数值与大量同类样本中真实事件发生频率的一致程度 | [第四、五章](#chapter-04) |
| `multimodal prediction` / `WTA` | 同一历史下多个离散行为模态未来假设（勿与多传感器输入混淆） / 仅对最近真值模态回传回归梯度的损失 | [第五章](#chapter-05) |
| `minADE_K` / `minFDE_K` / `MissRate` | $K$ 条候选中事后离真值最近一条的平均/终点误差 / 全部 $K$ 条终点误差均超阈值的失误率 | [第五章](#chapter-05) |
| `Frenet frame` $(s, l)$ | 沿参考中心线的纵向弧长进度 $s$ 与法向横向偏移 $l$（在 $1-\kappa_r l \le 0$ 急弯处奇异失效） | [第六章](#chapter-06) |
| `hard constraint` / `soft cost` / `QP` | 限定可行域 $\mathcal{F}$ 的不等式或等式边界 / 可行域内权衡偏好的目标项 / 二次目标加线性约束凸优化 | [第六章](#chapter-06) · [场景课 5](../foundations/business/05-merging.md) |
| `bicycle model` / `slip angle` / `jerk` | 前后单轨车辆模型（高速大侧向力下因轮胎侧偏角与摩擦圆饱和使纯运动学失效） / 加速度对时间的导数 | [第六、七章](#chapter-07) · [场景课 1](../foundations/business/01-braking.md) |
| `PID` / `Pure Pursuit` / `MPC` | 比例-积分-微分误差反馈 / 前视圆弧几何转向律 / 受约束多步预测滚动优化并仅执行首拍控制 | [第七章](#chapter-07) |
| `Age of Information` 数据年龄 $t_{\text{age}}$ | 底盘实际发力时刻与该决策所依据传感器帧曝光时刻之差（含传输、队列积压、推理与执行滞后） | [第七、十二章](#chapter-07) · [场景课 6](../foundations/business/06-release.md) |
| `loss` / `gradient` / `backpropagation` | 训练误差标量目标 / 损失对参数的局部一阶偏导向量 / 沿计算图链式法则逐层回传求导 | [第八章](#chapter-08) · [九参数算例](../examples/neural-network-training.md) |
| `logit` / `sigmoid` / `cross-entropy` | 未归一化实数打分 $\ell \in \mathbb{R}$ / 单变量概率映射 $\sigma(\ell)$ / 负对数似然分类损失 | [九参数算例](../examples/neural-network-training.md) |
| `compounding error` $\mathcal{O}(T^2\epsilon)$ / `DAgger` | 行为克隆在闭环状态分布偏移下引发的二次步数误差累积 / 在策略自访状态上查询专家纠偏标签聚合重训 | [第八章](#chapter-08) · [经典对读](../foundations/foundations-to-frontiers.md) |
| `LoRA` / `frozen` 冻结 | 冻结原矩阵 $W_0$ 仅训练低秩增量 $\frac{\alpha}{r}BA$ / 前向照常计算但切断该模块权重的梯度更新 | [第八、九章](#chapter-08) |
| `Q / K / V` / `mask` | 注意力查询、匹配键与内容值投影 / 区分注意力前 $-\infty$ 因果屏蔽与输出端无效标签损失屏蔽 | [第九章](#chapter-09) · [输入到论文算例](../examples/from-input-to-paper.md) |
| `VLA` / `diffusion` / `world model` | 视觉-语言-动作接口模型 / 多步反向去噪轨迹生成（区分去噪步 $k$ 与物理时间 $t$） / 建模环境动态演化 | [第九章](#chapter-09) · [模型速查](../foundations/models-and-papers.md) |
| `open-loop` / `closed-loop` / `PDMS` / `DS` | 固定日志每帧重置评估 / 动作改变后续状态闭环评估 / NAVSIM 硬惩罚乘加权子分 / CARLA 完成率乘违规衰减 | [第十章](#chapter-10) |
| `Wilson CI` / `paired regression` | 二项比例有限样本置信区间 / 同一场景集前后配对拆解新修复数与新引入退步数 | [第十、十二章](#chapter-10) |
| `ISO 26262` / `SOTIF (ISO 21448)` | 电子电气软硬件故障功能安全 / 无硬件故障但因感知算法局限与罕见触发条件导致的预期功能不足 | [第十二章](#chapter-12) |

### 全站专题与配套材料分工地图

- **三条从头手算到底的完整算例**：
    1. [从观测到控制的一次完整计算](../examples/observation-to-control.md)：针孔像素框高测距 $\to$ 车体与地图刚体变换 $\to$ 时延净距扣减与制动剖面 $\to$ 比例速度反馈收敛与振荡边界；
    2. [九参数神经网络的一次完整训练](../examples/neural-network-training.md)：双层 ReLU 网络前向 $\to$ 二元交叉熵 $\to$ 链式法则 9 项梯度解析手算与差分核对 $\to$ 步长非线性效应与状态记忆分类；
    3. [从输入到论文结论的完整算例](../examples/from-input-to-paper.md)：图块编码 $\to Q/K/V$ 注意力权重与查询切换 $\to$ 轨迹模仿更新 $\to$ ReCogDrive DiffGRPO 高斯密度梯度与 FIVE-VLA 开闭环原表对读。
- **按模块检索 100 篇细分专题（总入口：[全部专题目录](../catalog.md)）**：

| 技术模块 | 主书对应章节 | 细分专题编号范围 |
|---|---|---|
| 典型场景与运行边界 | 第一章 | `001` – `010` |
| 传感器物理、标定与时空同步 | 第二、三章 | `011` – `020` |
| 三维感知、BEV 与 Occupancy 表征 | 第四章 | `021` – `030` |
| 多源融合定位、滤波、因子图与地图 | 第三章 | `031` – `040` |
| 多模态运动预测与博弈交互 | 第五章 | `041` – `050` |
| 搜索、采样、优化规划与车辆控制 | 第六、七章 | `051` – `060` |
| 模仿/强化学习、端到端、VLA 与世界模型 | 第八、九、十一章 | `061` – `070` |
| 开闭环评测基准、指标与安全论证 | 第十、十二章 | `071` – `080` |
| 数据飞轮、防泄漏切分、车端推理与降级 | 第八、十二章 | `081` – `090` |
| 产品分级、安全统计、商业化与论文核查 | 第一、十一、十二章 | `091` – `100` |
