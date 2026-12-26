# 015 内参与外参标定：三维激光点投到图像上偏了半米，错在哪一步？

车顶激光雷达测到前方 $50\text{ m}$ 处有一根路灯杆，感知调试界面把点云投影叠画到前视相机画面上核对时，发现整排路灯杆和远处车辆的点云全部向画面右侧偏出了二十多个像素，正好落在了隔壁车道的轿车检测框上。有人去改相机焦距，有人去调图像缩放比例，结果近处 $8\text{ m}$ 的标定板对齐了，远处 $50\text{ m}$ 偏得更厉害。

要把跨传感器空间对齐查准，必须严格拆开两段物理性质完全不同的变换：**外参（Extrinsics）刻画两台传感器在三维空间中的刚体安装位姿关系，内参（Intrinsics）与畸变参数刻画相机自身将三维视线映射为二维像素的光学与图像裁剪尺度。**

---

## 一、从激光雷达到像素平面的完整变换链

设空间某点在激光雷达坐标系 $L$（常用右手系：$x_L$ 向前、$y_L$ 向左、$z_L$ 向上）下的三维坐标为 $\mathbf{p}_L = [x_L, y_L, z_L]^T$，投到相机像素平面 $(u, v)$ 必须按固定顺序经过四步运算 [1]：

```mermaid
flowchart LR
  P1["1. LiDAR 局部点 p_L<br/>(x_L 前, y_L 左, z_L 上) [m]"] --> P2["2. 外参刚体变换 T_CL ∈ SE(3)<br/>p_C = R_CL p_L + t_CL<br/>(X_c 右, Y_c 下, Z_c 前) [m]"]
  P2 --> P3["3. 透视归一化 (要求 Z_c > 0)<br/>x_n = X_c / Z_c, y_n = Y_c / Z_c"]
  P3 --> P4["4. 镜头畸变映射 (若原图未去畸变)<br/>(x_n, y_n) → (x_d, y_d)"]
  P4 --> P5["5. 内参仿射映射 K<br/>u = f_x x_d + c_x, v = f_y y_d + c_y [px]"]
```

### 1. 外参矩阵 $T_{CL} \in SE(3)$ 及其逆变换陷阱

外参由正交旋转矩阵 $R_{CL} \in SO(3)$（满足 $R_{CL}^T R_{CL} = I,\; \det R_{CL} = +1$）和平移向量 $\mathbf{t}_{CL} \in \mathbb{R}^3$ 组成：

$$\begin{bmatrix} \mathbf{p}_C \\ 1 \end{bmatrix} = T_{CL} \begin{bmatrix} \mathbf{p}_L \\ 1 \end{bmatrix} = \begin{bmatrix} R_{CL} & \mathbf{t}_{CL} \\ \mathbf{0}^T & 1 \end{bmatrix} \begin{bmatrix} \mathbf{p}_L \\ 1 \end{bmatrix} \iff \mathbf{p}_C = R_{CL}\mathbf{p}_L + \mathbf{t}_{CL}$$

- **$\mathbf{t}_{CL}$ 的精确物理指向**：令 $\mathbf{p}_L = \mathbf{0}$ 代入上式得 $\mathbf{p}_C = \mathbf{t}_{CL}$，即 $\mathbf{t}_{CL}$ 是**激光雷达原点在相机光学坐标系下的坐标**（注意不是在车体系或雷达系下的位移！）。
- **逆变换绝不是简单把平移取负号**：当需要反过来把相机系下的三维估计转回激光雷达系时，两边左乘 $R_{CL}^T$ 解出 $\mathbf{p}_L$：

    $$\mathbf{p}_L = R_{CL}^T (\mathbf{p}_C - \mathbf{t}_{CL}) = R_{CL}^T \mathbf{p}_C - R_{CL}^T \mathbf{t}_{CL} \implies T_{LC} = T_{CL}^{-1} = \begin{bmatrix} R_{CL}^T & -R_{CL}^T \mathbf{t}_{CL} \\ \mathbf{0}^T & 1 \end{bmatrix}$$

    由于相机光学系（右-下-前）与激光雷达系（前-左-上）本身相差一次 $90^\circ$ 轴置换旋转 $R_0 = \begin{bmatrix} 0 & -1 & 0 \\ 0 & 0 & -1 \\ 1 & 0 & 0 \end{bmatrix}$，若写代码时漏乘 $-R_{CL}^T$ 而直接填 $-\mathbf{t}_{CL}$，会把原本“前后 $1.2\text{ m}$ 的安装间距”错算成“左右或上下 $1.2\text{ m}$ 的横移”！

---

## 二、手算算例：坐标轴置换投影、图像缩放与 $0.5^\circ$ 外参微偏放大

### 1. 完整投影与图像缩放核对

设前视相机安装在车顶雷达正前方 $1.0\text{ m}$、下方 $0.4\text{ m}$ 处（在雷达 FLU 系中相机原点位置为 $\mathbf{p}_L^{\text{cam}} = [1.0, 0.0, -0.4]^T\text{ m}$），两传感器光轴严格平行朝前（纯轴系置换 $R_{CL} = R_0$）。

先求外参平移项 $\mathbf{t}_{CL} = -R_0 \mathbf{p}_L^{\text{cam}}$：

$$\mathbf{t}_{CL} = -\begin{bmatrix} 0 & -1 & 0 \\ 0 & 0 & -1 \\ 1 & 0 & 0 \end{bmatrix} \begin{bmatrix} 1.0 \\ 0.0 \\ -0.4 \end{bmatrix} = \begin{bmatrix} 0.0 \\ -0.4 \\ -1.0 \end{bmatrix}\text{ m}$$

（物理核验：雷达在相机后方 $1.0\text{ m}$ 故 $Z_c = -1.0\text{ m}$，在相机上方 $0.4\text{ m}$、而相机 $Y_c$ 向下故 $Y_c = -0.4\text{ m}$，符号完全吻合。）

现雷达测得前方路灯杆上一处反射点 $\mathbf{p}_L = [21.0, -2.0, 1.6]^T\text{ m}$（雷达前方 $21\text{ m}$、右侧 $2\text{ m}$、上方 $1.6\text{ m}$）：

1. **转入相机光学系**：

    $$\mathbf{p}_C = R_0 \begin{bmatrix} 21.0 \\ -2.0 \\ 1.6 \end{bmatrix} + \begin{bmatrix} 0.0 \\ -0.4 \\ -1.0 \end{bmatrix} = \begin{bmatrix} 2.0 \\ -1.6 \\ 21.0 \end{bmatrix} + \begin{bmatrix} 0.0 \\ -0.4 \\ -1.0 \end{bmatrix} = \begin{bmatrix} 2.0 \\ -2.0 \\ 20.0 \end{bmatrix}\text{ m}$$

2. **已去畸变图像的内参投影**（设原图 $1920\times 1080$，$f_x = f_y = 1200\text{ px}, c_x = 960\text{ px}, c_y = 540\text{ px}$）：

    $$u = 1200 \times \frac{2.0}{20.0} + 960 = \mathbf{1080\text{ px}}, \qquad v = 1200 \times \frac{-2.0}{20.0} + 540 = \mathbf{420\text{ px}}$$

3. **图像缩放到 $960\times 540$（$s = 0.5$）后的联动关系**：该像素在新图上必须位于 $(540, 210)\text{ px}$。内参同步缩放 $f'_x = 600, c'_x = 480$ 后，$u' = 600 \times 0.1 + 480 = 540\text{ px}$ 完全对齐；若外参丝毫没动却忘了缩放内参 $K$，投影仍算成 $1080\text{ px}$，直接飞出 $960$ 宽度的图像右边界！

### 2. 外参偏航角微偏 $\Delta\psi = 0.5^\circ$ vs 平移微偏 $\Delta t = 5\text{ cm}$ 的距离特性

很多工程师疑惑：怎么快速区分投影错位是**外参平移错**、**外参旋转错**还是**时间不同步**？看误差随距离 $Z_c$ 与运动速度的变化规律即可一锤定音：

| 误差根源 | 空间横向错位 $\Delta X_c(Z_c)$ | 图像像素错位 $\Delta u(Z_c) \approx f_x \frac{\Delta X_c}{Z_c}$ | 现象特征（$f_x = 1200\text{ px}$） |
|---|---|---|---|
| **外参横向平移偏 $5\text{ cm}$** | 恒为 $0.05\text{ m}$（与距离无关） | $\frac{60}{Z_c}\text{ px}$ | **近大远小**：$5\text{ m}$ 处偏 $12\text{ px}$，$60\text{ m}$ 处仅偏 $1\text{ px}$ |
| **外参偏航旋转偏 $0.5^\circ$** ($0.00873\text{ rad}$) | $Z_c \tan 0.5^\circ \approx 0.00873 Z_c$（**随距离线性放大**） | $f_x \tan 0.5^\circ \approx \mathbf{10.5\text{ px}}$（全距离恒定像素偏置） | $5\text{ m}$ 处空间仅偏 $4.4\text{ cm}$，**$60\text{ m}$ 处空间横偏达 $0.52\text{ m}$**，足以跨进隔壁目标框！ |
| **时间同步差 $50\text{ ms}$** | $v_{\text{rel}} \cdot 0.05\text{ s}$ | 随相对角速度变化 | **静态路牌完全对齐**，只有自车转弯或动态横穿车辆才错位（见 [016](016-time-sync.md)） |

---

## 三、标定优化目标的过拟合与实车漂移边界

离线标定通常采集多组棋盘格角点或三维靶标对应点 $\{(\mathbf{P}_i, \mathbf{u}_i^{\text{obs}})\}_{i=1}^N$，通过非线性最小二乘（如 Levenberg-Marquardt）最小化**重投影误差（Reprojection Error）** [1]：

$$\min_{K, \mathbf{d}, R, \mathbf{t}} \sum_{i=1}^N \rho\!\left(\left\|\mathbf{u}_i^{\text{obs}} - \pi(K, \mathbf{d}, R, \mathbf{t}, \mathbf{P}_i)\right\|_2^2\right)$$

重投影均方根误差降到 $< 0.5\text{ px}$ 并不自动代表实车全视场对齐：

1. **近场中心过拟合（外推病态）**：若标定板全部摆在车前 $3\text{–}6\text{ m}$ 的画面中心区域，径向畸变高次项 $(k_2, k_3)$ 在图像四角完全缺乏约束，且微小旋转误差与平移误差在固定近距离处高度耦合互相抵消；一到 $50\text{ m}$ 远场或广角边缘，投影误差立即爆发。因此标定采集必须覆盖图像四角边缘及远近不同深度层。
2. **机械热胀冷缩与振动导致外参随时间缓慢漂移**：车顶铝合金传感器支架在夏季暴晒（$60^\circ\text{C}$）与冬季严寒（$-20^\circ\text{C}$）下的非均匀热形变，加上长期过减速带的橡胶衬套老化，很容易产生 $0.2^\circ\text{–}0.6^\circ$ 的姿态漂移。量产车不能只靠出厂车间一次性离线标定，必须配套基于路面车道线、竖直杆状物与平面法向量的**在线无靶标外参自检与微调（Online Targetless Calibration）**，一旦残差超限立即告警或下调前融合权重。

---

## 参考来源

- **[1]** OpenCV 4.13.0 Documentation, *Camera Calibration and 3D Reconstruction (`calib3d`)* (`docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html`)：$SE(3)$ 外参刚体变换、内参与畸变投影链、PnP 与重投影误差最小二乘标定模型。

关联阅读：[011 相机成像与畸变](011-camera.md) · [014 多传感器融合](014-sensor-fusion.md) · [016 时间同步](016-time-sync.md) · [018 坐标系树](018-coordinate-frames.md) · [返回专题总目录](../catalog.md)
