# 工程场景 2：路口左转的 $SE(3)$ 刚体变换与多帧目标速度解算

自车在十字路口向左转弯至航向角 $\psi = 60^\circ$ 时，车顶前倾安装的激光雷达检测到前方有一名骑行者。要让下游地图模块判断骑行者处于哪条斑马线、并算出骑行者的真实对地移动速度，系统必须打通三维空间刚体变换链：**传感器系 $L \to$ 车体系 $B \to$ 全局地图系 $W$**，并严格区分**位置点变换**与**自由向量变换**。

本课依据 [ROS REP 103（坐标系轴向与右手定则）](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)与 [REP 105（车体、里程计与地图坐标系）](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)，用齐次变换矩阵 $T \in SE(3)$ 完整推演这一跨模块坐标与速度解算过程。

## 一、三维齐次变换矩阵 $SE(3)$：把旋转与平移合为一次矩阵乘法

按右手坐标系 FLU 约定，车体坐标系 $B$ 原点在后轴中心地面投影点，$+x_B$ 向前、$+y_B$ 向左、$+z_B$ 竖直向上（单位：$\text{m}$）。

设车顶激光雷达坐标系 $L$ 安装在后轴中心前方 $1.5\text{ m}$、横向居中 $0\text{ m}$、离地高度 $1.8\text{ m}$ 处，即安装平移向量为 $\mathbf{t}_{BL} = [1.5,\; 0.0,\; 1.8]^T\text{ m}$；同时为兼顾近处地面盲区，雷达绕自身 $+y_L$ 轴向下俯仰了 $\theta = 5^\circ$（右手螺旋绕 $+y$ 轴俯仰角 $\theta = +5^\circ$ 时，$+x_L$ 朝斜下方倾斜，$\cos 5^\circ \approx 0.9962,\; \sin 5^\circ \approx 0.0872$）。绕 $y$ 轴的三维旋转矩阵 $R_y(\theta) \in SO(3)$ 为：

$$R_{BL} = R_y(5^\circ) = \begin{bmatrix} \cos 5^\circ & 0 & \sin 5^\circ \\ 0 & 1 & 0 \\ -\sin 5^\circ & 0 & \cos 5^\circ \end{bmatrix} \approx \begin{bmatrix} 0.9962 & 0 & 0.0872 \\ 0 & 1 & 0 \\ -0.0872 & 0 & 0.9962 \end{bmatrix}$$

引入齐次坐标（在三维坐标末尾补 $1$ 成为四维列向量 $\tilde{\mathbf{p}} = [x, y, z, 1]^T$），即可把“先旋转 $R$、再加平移 $\mathbf{t}$”统一封装为 $4 \times 4$ 齐次刚体变换矩阵 $T_{BL} \in SE(3)$：

$$T_{BL} = \begin{bmatrix} R_{BL} & \mathbf{t}_{BL} \\ \mathbf{0}^T & 1 \end{bmatrix} = \begin{bmatrix} 0.9962 & 0 & 0.0872 & 1.5 \\ 0 & 1 & 0 & 0.0 \\ -0.0872 & 0 & 0.9962 & 1.8 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

**外参俯仰角验证**：设激光雷达测得正前方 $20.0\text{ m}$、偏左 $3.0\text{ m}$、雷达自身水平面（$z_L = 0$）上的一处目标中心 $\mathbf{p}_L = [20.0,\; 3.0,\; 0.0]^T\text{ m}$。左乘 $T_{BL}$ 换算到车体系 $B$：

$$\tilde{\mathbf{p}}_B = T_{BL} \begin{bmatrix} 20.0 \\ 3.0 \\ 0.0 \\ 1 \end{bmatrix} = \begin{bmatrix} 0.9962 \times 20.0 + 1.5 \\ 3.0 + 0.0 \\ -0.0872 \times 20.0 + 1.8 \\ 1 \end{bmatrix} = \begin{bmatrix} 21.424 \\ 3.000 \\ 0.056 \\ 1 \end{bmatrix}$$

看第三行高度分量 $z_B = 0.056\text{ m}$：因为雷达向下俯仰了 $5^\circ$，雷达水平面在 $20\text{ m}$ 远处已经向下扎了 $20 \sin 5^\circ \approx 1.744\text{ m}$，加上雷达离地安装高度 $1.8\text{ m}$，该点实际紧贴地面（高度仅 $5.6\text{ cm}$，实为路沿或路面标识！）。**如果标定文件漏填了这 $5^\circ$ 俯仰外参（误设 $R_{BL} = I_3$），系统就会把 $20\text{ m}$ 外的地面反射点误判成悬在半空 $z_B = 1.8\text{ m}$ 处的障碍物并触发幽灵刹车！**

## 二、链式变换到全局地图系与正交逆变换

现在把车体系点 $\mathbf{p}_B = [21.424,\; 3.000,\; 0.056]^T\text{ m}$ 继续投向水平全局地图系 $W$。设当前时刻 $t_1$ 自车在地图中的位姿为后轴位置 $\mathbf{t}_{WB,1} = [80.0,\; 40.0,\; 0.0]^T\text{ m}$，左转航向角 $\psi_1 = 60^\circ$（绕 $+z$ 轴旋转，$\cos 60^\circ = 0.5,\; \sin 60^\circ \approx 0.8660$，路面平坦无横滚俯仰）：

$$T_{WB,1} = \begin{bmatrix} \cos 60^\circ & -\sin 60^\circ & 0 & 80.0 \\ \sin 60^\circ & \cos 60^\circ & 0 & 40.0 \\ 0 & 0 & 1 & 0.0 \\ 0 & 0 & 0 & 1 \end{bmatrix} \approx \begin{bmatrix} 0.5000 & -0.8660 & 0 & 80.0 \\ 0.8660 & 0.5000 & 0 & 40.0 \\ 0 & 0 & 1 & 0.0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

链式相乘 $\tilde{\mathbf{p}}_W = T_{WB,1} T_{BL} \tilde{\mathbf{p}}_L = T_{WB,1} \tilde{\mathbf{p}}_B$（注意变换顺序**从右向左读**：先把 $L$ 变到 $B$，再把 $B$ 变到 $W$）：

$$\begin{aligned}
x_W &= 0.5000 \times 21.424 - 0.8660 \times 3.000 + 80.0 = 10.712 - 2.598 + 80.0 = 88.114\text{ m} \\
y_W &= 0.8660 \times 21.424 + 0.5000 \times 3.000 + 40.0 = 18.553 + 1.500 + 40.0 = 60.053\text{ m} \\
z_W &= 0.056\text{ m}
\end{aligned}$$

### 刚体逆变换 $T^{-1}$：地图车道线如何反投回车体系

下游横向控制器需要把全局地图里的参考点 $\mathbf{p}_W$ 变回自车坐标系 $B$。对任意刚体变换矩阵 $T = \begin{bmatrix} R & \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}$，因旋转矩阵正交（$R^{-1} = R^T$），**绝不需要调用通用的 $4\times 4$ 高斯消元求逆**，其闭式精确逆矩阵为：

$$T_{BW} = T_{WB}^{-1} = \begin{bmatrix} R_{WB}^T & -R_{WB}^T \mathbf{t}_{WB} \\ \mathbf{0}^T & 1 \end{bmatrix}$$

请注意右上角平移项是 **$-R^T \mathbf{t}$** 而非 $-\mathbf{t}$！先在地图系算出相对位移 $\mathbf{p}_W - \mathbf{t}_{WB} = [8.114,\; 20.053,\; 0.056]^T\text{ m}$，再左乘 $R_{WB,1}^T$：

$$\begin{bmatrix} x_B \\ y_B \end{bmatrix} = \begin{bmatrix} 0.5000 & 0.8660 \\ -0.8660 & 0.5000 \end{bmatrix}\begin{bmatrix} 8.114 \\ 20.053 \end{bmatrix} = \begin{bmatrix} 4.057 + 17.366 \\ -7.027 + 10.027 \end{bmatrix} \approx \begin{bmatrix} 21.423 \\ 3.000 \end{bmatrix}\text{ m}$$

精确还原车体系坐标（末位 $0.001\text{ m}$ 为 $\sin 60^\circ$ 四位小数舍入）。

## 三、点（Point）与自由向量（Vector）的齐次区分及动态速度解算

接口中最隐蔽的 Bug 之一，是把**速度向量或法向量**当作**位置点**塞进了同一个 `transformPoint()` 函数。

- **位置点**依赖坐标原点，齐次坐标第 4 维填 **$1$**：$\tilde{\mathbf{p}} = [x, y, z, 1]^T \implies T\tilde{\mathbf{p}} = \begin{bmatrix} R\mathbf{p} + \mathbf{t} \\ 1 \end{bmatrix}$；
- **速度 / 加速度 / 方向法向量**只具有方向与大小，与地图原点选在城市哪里无关，齐次坐标第 4 维填 **$0$**：$\tilde{\mathbf{v}} = [v_x, v_y, v_z, 0]^T \implies T\tilde{\mathbf{v}} = \begin{bmatrix} R\mathbf{v} \\ 0 \end{bmatrix}$（**只旋转，绝不能把 $[80, 40, 0]\text{ m}$ 的地图坐标加到 $\text{m/s}$ 的速度上！**）。

**左转多帧运动目标对地速度手算**：设在时刻 $t_1 = 0.0\text{ s}$（自车位姿 $[80, 40]\text{ m}, \psi_1 = 60^\circ$），车体系测得一名骑行者位于平面 $\mathbf{p}_{B,1} = [10.0,\; 0.0]^T\text{ m}$；经过 $\Delta t = 0.5\text{ s}$ 到时刻 $t_2 = 0.5\text{ s}$，自车一边前进一边继续左转，新位姿变为 $\mathbf{t}_{WB,2} = [82.0,\; 43.5]^T\text{ m}$、新航向角 $\psi_2 = 90^\circ$，此时车体系测得同一名骑行者位于 $\mathbf{p}_{B,2} = [7.5,\; -1.66]^T\text{ m}$。

如果错误地在车体系直接相减 $\frac{\mathbf{p}_{B,2} - \mathbf{p}_{B,1}}{0.5} = [-5.0,\; -3.32]^T\text{ m/s}$，会把自车转弯横扫造成的视线移动全部算到骑行者头上！正确的解法是**先各自变换到固定地图系（或局部 `odom` 系），再做时间差分**：

1. $t_1$ 时刻骑行者地图坐标：

    $$\mathbf{p}_{W,1} = R(60^\circ)\begin{bmatrix} 10.0 \\ 0.0 \end{bmatrix} + \begin{bmatrix} 80.0 \\ 40.0 \end{bmatrix} = \begin{bmatrix} 5.0 \\ 8.66 \end{bmatrix} + \begin{bmatrix} 80.0 \\ 40.0 \end{bmatrix} = \begin{bmatrix} 85.00 \\ 48.66 \end{bmatrix}\text{ m}$$

2. $t_2$ 时刻骑行者地图坐标（$R(90^\circ) = \begin{bmatrix}0 & -1 \\ 1 & 0\end{bmatrix}$）：

    $$\mathbf{p}_{W,2} = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}\begin{bmatrix} 7.5 \\ -1.66 \end{bmatrix} + \begin{bmatrix} 82.0 \\ 43.5 \end{bmatrix} = \begin{bmatrix} 1.66 \\ 7.50 \end{bmatrix} + \begin{bmatrix} 82.0 \\ 43.5 \end{bmatrix} = \begin{bmatrix} 83.66 \\ 51.00 \end{bmatrix}\text{ m}$$

3. 骑行者真实对地速度向量：

    $$\mathbf{v}_W = \frac{\mathbf{p}_{W,2} - \mathbf{p}_{W,1}}{\Delta t} = \frac{1}{0.5}\begin{bmatrix} 83.66 - 85.00 \\ 51.00 - 48.66 \end{bmatrix} = \begin{bmatrix} -2.68 \\ +4.68 \end{bmatrix}\text{ m/s}, \qquad \|\mathbf{v}_W\|_2 \approx 5.39\text{ m/s}$$

这名骑行者实际上正以约 $5.39\text{ m/s}$（约 $19.4\text{ km/h}$）沿路口斜向横穿！

## 四、批量轨迹与状态张量的接口契约

当跟踪与预测模块把路口内 $N_a = 12$ 个交通参与者各自 $K = 6$ 条候选未来轨迹（未来 $3.0\text{ s}$、每 $0.5\text{ s}$ 一点共 $T = 6$ 步，每点含 $[x, y, v_x, v_y]$ 共 $D = 4$ 个物理量）打包传给规划模块时，单帧接口张量形状为 `[N_a, K, T, D] = [12, 6, 6, 4]`（离线训练加批次轴 $B$ 则为 `[B, N_a, K, T, D]`）。

跨模块接口文档除写明张量维度外，必须强制绑定四项元数据：**参考坐标系（如当前帧 `base_link` 还是固定 `odom`）、各分量单位（$\text{m}$ 与 $\text{m/s}$，角度是弧度还是度）、基准时间戳 $t_0$，以及空缺对象的有效掩码 `valid_mask`（形状 `[N_a, T]`）**。任何一项隐式靠猜，都会在转弯路口酿成严重的轨迹错位。

---

**继续阅读：** [场景 3：遮挡边缘行人跟踪：方差融合与关联门限](03-estimation.md) · [场景课总览](index.md) · [主书第三章](../../book/index.md#chapter-03)
