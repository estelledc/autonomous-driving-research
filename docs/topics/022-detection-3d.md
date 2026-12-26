# 022 三维目标检测：九自由度框、点云体素编码与跨模态外参错位

前车停在距自车 $10\text{ m}$ 的邻道边缘。二维检测只能在照片上圈出车尾像素；要判断自车以 $2.0\text{ m}$ 车宽从旁边驶过是否会擦碰后视镜，感知系统必须在自车米制三维坐标系下回答三个几何问题与一个运动问题：**盒子中心放在哪、长宽高占多大空间、车头朝哪个方向摆、此刻正以多大速度移动。**

三维目标检测（3D Object Detection）将离散点云或多视角图像映射为带朝向与速度的三维有向长方体（Oriented 3D Bounding Box）。读懂这一模块，不仅要分清框参数的锚点与旋转约定，更要掌握点云从无序集合变成规整张量的体素/柱体编码账本，以及多传感器融合中极微小的外参角度抖动如何在 $50\text{ m}$ 远处撕裂跨模态特征。

---

## 一、三维框的九自由度参数化与锚点契约

在平坦路面假设下，自动驾驶系统普遍忽略目标自身的横滚（Roll）与俯仰（Pitch），采用直立三维长方体近似。在 KITTI 等静态帧基准中，一个三维框由 **7 自由度几何参数** $(x, y, z, l, w, h, \theta)$ 定义 [1, 2]；而在 nuScenes 等面向规划与跟踪的多模态基准中，进一步扩展为包含地面二维速度向量的 **9 自由度状态框** [3, 4]：

$$\mathbf{b}_{3\text{D}} = (x, y, z, l, w, h, \theta, v_x, v_y) \in \mathbb{R}^9$$

以右手车体/激光雷达坐标系（$X$ 向前、$Y$ 向左、$Z$ 向上）为准，各项物理定义与常见工程踩坑点如下：

| 参数分量 | 物理含义与单位 | 跨框架接口必须核对的契约差异 |
|---|---|---|
| $(x, y, z)$ | 框参考锚点的三维米制坐标（$\text{m}$） | **几何中心 vs 底面中心**：nuScenes 采用三维几何中心；MMDetection3D 的 `LiDARInstance3DBoxes` 采用**底面中心** $(x, y, z_{\text{bot}})$，两者相差 $z_{\text{center}} = z_{\text{bot}} + h/2$ [5]。混用会让 $2\text{ m}$ 高的车整体悬空或入地 $1\text{ m}$。 |
| $(l, w, h)$ | 沿目标局部前向的长、侧向的宽、竖直的高（$\text{m}$） | 部分代码库写作 $(w, l, h)$ 或 $(dx, dy, dz)$；网络回归时常对尺寸取对数 $(\ln l, \ln w, \ln h)$ 保证正值并平衡大小车梯度 [1, 4]。 |
| $\theta$（或 $\psi$） | 绕 $+Z$ 轴从 $+X$ 转向目标车头前向的偏航角（$\text{rad}$） | 直接回归标量角在 $\pm\pi$ 处不连续；CenterPoint 改为连续回归 $(\sin\theta, \cos\theta) \in \mathbb{R}^2$ [4]，PointPillars 则在角度回归外附加离散方向分类损失 $\mathcal{L}_{\text{dir}}$ 消除车头车尾 $180^\circ$ 翻转歧义 [2]。 |
| $(v_x, v_y)$ | 目标在水平面内的绝对或相对速度分量（$\text{m/s}$） | 单帧点云无法测速；通常需将过去 $0.5\text{ s}$（如 nuScenes 10 帧 $20\text{ Hz}$ 扫描）经自车运动补偿叠入当前系并附加相对时间戳 $\Delta t$，由速度头回归帧间位移 [3, 4]。 |

### 从框参数到八个空间角点的刚体变换

在目标局部坐标系中，以几何中心为原点的八个顶点为 $\mathbf{q} = [\pm l/2,\ \pm w/2,\ \pm h/2]^T$。绕 $Z$ 轴旋转 $\theta$ 并平移至 $(x, y, z)$ 后，车体系下的八个角点坐标为：

$$\begin{bmatrix} p_x \\ p_y \\ p_z \end{bmatrix} = \begin{bmatrix} \cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} q_x \\ q_y \\ q_z \end{bmatrix} + \begin{bmatrix} x \\ y \\ z \end{bmatrix}$$

注意一个关键几何性质：将 $\theta$ 替换为 $\theta + \pi$（车头与车尾对调），长方体八个角点的集合与三维空间占用体积**完全不变**（$\text{3D IoU} = 1.0$），但对下游意图预测而言，一辆“正朝前停放的车”变成了“逆行迎面停放的车”。

---

## 二、点云体素化、柱体编码与多模态融合架构

一帧 32 线或 64 线激光雷达点云包含 $3\times 10^4 \sim 1.2\times 10^5$ 个无序点 $\{\mathbf{p}_i = (x_i, y_i, z_i, r_i)\}$（$r_i$ 为反射强度），空间稀疏度超过 $95\%$，无法直接喂给常规卷积。主流点云与融合三维检测按“网格化编码 $\to$ 主干特征提取 $\to$ 检测头”演进：

```mermaid
flowchart LR
  PC["无序激光点云<br/>N_pts × 4 (x,y,z,r)"] --> ENC["柱体/体素编码<br/>PointPillars [9, P, N] → [64, P]<br/>散射为伪图像 [64, H, W]"]
  ENC --> LBEV["2D/稀疏3D 主干<br/>LiDAR BEV 特征 [B, C_L, X, Y]"]
  CAM["多路环视图像<br/>[B, N_cam, 3, H_i, W_i]"] --> CBEV["2D 主干 + 视角变换<br/>Camera BEV 特征 [B, C_C, X, Y]"]
  LBEV --> FUS["BEVFusion 动态融合<br/>Concat + 3×3 Conv + SE 通道加权"]
  CBEV --> FUS
  FUS --> HEAD["3D 检测头 (Anchor / Center / Query)<br/>输出 9-DoF 框 (x,y,z,l,w,h,θ,vx,vy)"]
```

### 1. VoxelNet 三维体素编码 vs PointPillars 二维柱体编码

对比两篇奠基工作在 KITTI 车辆检测范围 $X \in [0, 70.4]\text{ m}$、$Y \in [-40, 40]\text{ m}$、$Z \in [-3, 1]\text{ m}$ 上的精确张量维度与耗时账本 [1, 2]：

- **VoxelNet（三维体素 + 3D 卷积）**[1, §2.3 & §3.1]：
    按体素尺寸 $(v_W, v_H, v_D) = (0.2, 0.2, 0.4)\text{ m}$ 切分空间，得到三维网格 $W' \times H' \times D' = 352 \times 400 \times 10$。通过哈希表在 $\mathcal{O}(n)$ 时间内将点归入至多 $K$ 个非空体素，每体素最多随机采样 $T = 35$ 个点，并为每点拼入相对体素质心偏移 $(x_i - \bar{x}, y_i - \bar{y}, z_i - \bar{z})$ 构成 **7 维输入缓冲张量 $[K, T, 7]$**。经两层体素特征编码（VFE：$7 \to 32 \to 128$）后散射回四维稀疏张量 **$[128, 10, 400, 352]$**，再用三层 3D 卷积将高度维 $10$ 压缩至 $2$ 得 $[64, 2, 400, 352]$，展平高度与通道后得到 RPN 输入特征图 **$[128, 400, 352]$**。代价是 3D 卷积极其昂贵：TitanX 上单帧总耗时 **$225\text{ ms}$（$4.4\text{ Hz}$）**，其中 3D 中间卷积独占 $170\text{ ms}$。（后续 SECOND 改用稀疏 3D 卷积 SparseConv 将耗时压至 $50\text{ ms}$。）
- **PointPillars（无限高垂直柱体 + 全 2D 卷积）**[2, §2.1 & §4.2 & §6]：
    直接取消 $Z$ 轴分桶，在 $XY$ 平面按 $0.16 \times 0.16\text{ m}$ 划分垂直柱体（画布网格 $W \times H = 440 \times 500$，约 $97\%$ 为空柱体）。截取至多 $P = 12{,}000$ 个非空柱体、每柱至多 $N = 100$ 个点（不足补零），每点在 $(x, y, z, r)$ 与质心偏移 $(x_c, y_c, z_c)$ 外，再加相对柱体几何中心偏移 $(x_p, y_p)$ 形成 **$D = 9$ 维稠密张量 $[9, P, N]$**。用一个 $1 \times 1$ 卷积 + BN + ReLU（等价于逐点共享 MLP）升维至 **$[64, P, N]$**，沿点数维 $N$ 取最大池化（Max Pooling）凝缩为 **$[64, P]$**，最后按柱体索引散射回二维伪图像（Pseudo-Image）**$[64, H, W]$**。由于彻底消除了 3D 卷积，多尺度 2D CNN 主干拼接上采样输出 $[384, H/2, W/2]$ 送入检测头，在 1080Ti GPU（TensorRT）上全链路仅需 **$16.2\text{ ms}$（$62\text{ Hz}$）**，其中柱体特征编码仅耗时 $1.3\text{ ms}$。

### 2. 三类 3D 检测头的张量组织对比

在得到统一鸟瞰特征图 $M \in \mathbb{R}^{B \times C_{\text{bev}} \times H_{\text{bev}} \times W_{\text{bev}}}$（例如 $C_{\text{bev}}=384$ 或 $256$）后，检测头有三种设计：

1. **旋转 Anchor 头（如 PointPillars / SECOND）**：每个网格预设 $0^\circ$ 与 $90^\circ$ 两个朝向锚框，按二维 BEV IoU 与真值匹配，回归归一化残差 $\Delta x = (x^{gt}-x^a)/d^a, \Delta y = (y^{gt}-y^a)/d^a, \Delta z = (z^{gt}-z^a)/h^a$（其中底面对角线 $d^a = \sqrt{(l^a)^2 + (w^a)^2}$）[1, 2]。缺点是斜向 $45^\circ$ 车辆与轴对齐锚框匹配较差。
2. **无锚中心点热力图头（CenterPoint）**[4, §4]：点云俯视图没有透视近大远小畸变，目标中心天然分离。CenterPoint 用并联二维卷积分支直接密集预测：类别高斯热力图 $\hat{Y} \in [0, 1]^{B \times K_{\text{cls}} \times H_{\text{bev}} \times W_{\text{bev}}}$、子体素中心量化补偿 $\mathbf{o} \in \mathbb{R}^{B \times 2 \times H_{\text{bev}} \times W_{\text{bev}}}$、离地高度 $h_g \in \mathbb{R}^{B \times 1 \times \dots}$、对数尺寸 $\mathbf{s} \in \mathbb{R}^{B \times 3 \times \dots}$、连续朝向 $(\sin\theta, \cos\theta) \in \mathbb{R}^{B \times 2 \times \dots}$ 与二维速度 $\mathbf{v} \in \mathbb{R}^{B \times 2 \times \dots}$。旋转不变的中心表征显著提升了斜向目标精度：在 Waymo 验证集 $30^\circ\text{–}45^\circ$ 偏航角车辆与行人上，Level-2 mAPH 分别从 Anchor 基线的 $45.4 / 26.5$ 跃升至 $51.6 / 35.7$ [4, Table 7]。
3. **跨模态 BEV 特征融合与 Query 检测头（BEVFusion / TransFusion）**[6, §3]：早期点级前融合（如 PointPainting 将图像语义投影涂色到激光点上）一旦激光雷达在雨雾或吸光黑色车漆上丢点，图像信息也随之丢失。BEVFusion 让相机流（经 LSS 视角投影与空间转通道 S2C 压缩）独立生成 $F_{\text{Camera}} \in \mathbb{R}^{X \times Y \times C_{\text{cam}}}$，与激光流 $F_{\text{LiDAR}} \in \mathbb{R}^{X \times Y \times C_{\text{lidar}}}$ 沿通道拼接，经 $3\times 3$ 卷积与全局平均池化通道注意力 $\sigma(W f_{\text{avg}}(F)) \odot F$ 动态融合 [6, 式 1–2]。在 nuScenes 验证集上，将相机流接入 CenterPoint 激光基线后，mAP 从 $57.1\%$ 提升至 $64.2\%$，NDS 从 $65.4\%$ 提升至 $68.0\%$ [6, Table 1]。

---

## 三、不跳步算例：旋转包络翻转与 $0.5^\circ$ 外参抖动错位

### 算例 1：中心不动、旋转 $90^\circ$ 导致横向碰撞状态翻转

设目标车几何中心位于车体系 $(x, y, z) = (10.0, 0.0, 1.0)\text{ m}$，尺寸 $(l, w, h) = (4.0, 2.0, 2.0)\text{ m}$。考察自车左前侧一个待通行轨迹检查点 $\mathbf{p}_{\text{chk}} = (10.0, 1.5, 1.0)\text{ m}$：

- 当目标车同向直行（$\theta = 0\text{ rad}$）：$\cos 0 = 1, \sin 0 = 0$，盒子占据范围为 $X \in [8.0, 12.0]\text{ m}$、$Y \in [-1.0, 1.0]\text{ m}$、$Z \in [0.0, 2.0]\text{ m}$。检查点横向坐标 $1.5\text{ m} > 1.0\text{ m}$，位于盒外，留有 $0.5\text{ m}$ 横向净距。
- 当目标车在路口横摆（$\theta = \pi/2\text{ rad}$）：$\cos(\pi/2) = 0, \sin(\pi/2) = 1$，车长 $4.0\text{ m}$ 转为沿 $Y$ 轴展开，占据范围变为 $X \in [9.0, 11.0]\text{ m}$、$Y \in [-2.0, 2.0]\text{ m}$。此时两者中心距离依然是 $10.0\text{ m}$ 毫厘未变，但检查点 $y = 1.5\text{ m} \in [-2.0, 2.0]\text{ m}$ **已深入车身内部 $0.5\text{ m}$**。这证明下游碰撞校验绝不能用质心圆近似替代有向多边形包络。

### 算例 2：外参角度微抖 $\Delta\alpha = 0.5^\circ$ 在 $50\text{ m}$ 处的跨模态投影错位

多模态融合（无论是点级染色前融合还是 BEVFusion 特征级融合）均依赖相机与激光雷达之间的刚体外参 $T_{\text{cam}\leftarrow\text{lidar}} = [R \mid \mathbf{t}]$。实车经历颠簸、暴晒热胀冷缩或支架微变形后，极易产生 $0.3^\circ\text{–}0.8^\circ$ 的外参旋转偏移。

设距离自车正前方 $d = 50.0\text{ m}$ 处站立一名宽 $w_{\text{ped}} = 0.60\text{ m}$ 的行人，激光雷达与前视相机之间出现仅 **$\Delta\alpha = 0.5^\circ$**（弧度 $\Delta\alpha = 0.5 \times \frac{\pi}{180} \approx 0.008727\text{ rad}$）的航向或俯仰外参偏差：

1. **计算 $50\text{ m}$ 处的米制横向/垂向投影偏移量 $\Delta s$**：

    $$\Delta s = d \cdot \tan(\Delta\alpha) = 50.0 \times \tan(0.5^\circ) \approx 50.0 \times 0.0087269 \approx 0.4363\text{ m} \approx 0.44\text{ m}$$

2. **折算到像素平面与 BEV 栅格的后果**：
    - 若前视相机焦距 $f = 1000\text{ px}$，该 $0.44\text{ m}$ 错位对应图像像素偏移 $\Delta u = f \cdot \tan(0.5^\circ) \approx 8.7\text{ px}$，而 $50\text{ m}$ 处整名行人的像素宽度仅为 $1000 \times 0.60 / 50.0 = 12.0\text{ px}$——**超过 $72\%$ 的行人激光点会直接脱靶投到行人身后的背景路面上**，点级前融合会把背景语义错赋给行人点云；
    - 在分辨率 $0.20\text{ m}$ 的特征级 BEV 网格（如 CenterPoint-Pillars nuScenes 配置 [4, §5]）中，$0.44\text{ m}$ 意味着相机 BEV 特征峰与激光雷达 BEV 特征峰硬生生错开 **$\lfloor 0.44 / 0.20 \rfloor = 2$ 个以上栅格**，若融合层仅用感受野极窄的 $1\times 1$ 逐格拼接，网络要么分裂出重影双框，要么被迫弱化相机分支权重（这正是 BEVFusion 采用 $3\times 3$ 卷积做空间邻域对齐及后续工作引入可变形跨模态注意力的工程动因）。

---

## 四、失效边界与工程权衡

1. **单侧表面观测与长方体尺寸先验幻觉**：激光雷达在 $30\text{ m}$ 外追尾前车时，激光束仅能打亮车尾垂直面（呈“一”字形或“L”形折线点集），根本看不见车头。网络能画出 $4.5\text{ m}$ 长的完整三维框，全靠训练集学到的轿车尺寸先验；一旦前方是一辆车斗后伸出 $2.5\text{ m}$ 细钢筋的改装货车，长方体回归极易按常规车斗截断，削掉致命的后伸突出物（需由 [028 Occupancy 占用表征](028-occupancy.md) 兜底）。
2. **远距稀疏点云与垂直柱体高度混叠**：PointPillars 将 $Z \in [-3, 1]\text{ m}$ 内所有点压进单一柱体做 Max Pooling，虽换来了 $62\text{ Hz}$ 高帧率，但丢失了精细垂向分层结构，对悬空路牌下方停靠的小目标、高架桥底净空及行人与路边细杆的区分能力弱于保留三维体素结构的编码器 [2, §5 Qualitative Analysis]。
3. **几何姿态角 $\theta$ 不等于运动速度方向**：车辆挂倒挡倒车时速度向量 $\mathbf{v}$ 与车头朝向 $\theta$ 相差 $180^\circ$；大侧偏漂移或横风行驶时两者也存在夹角。下游轨迹预测必须同时读取 $(v_x, v_y)$ 与历史跟踪关联，绝不能直接沿框的 $\theta$ 方向盲目外推未来轨迹。

---

## 参考来源

- **[1]** Yin Zhou, Oncel Tuzel, *VoxelNet: End-to-End Learning for Point Cloud Based 3D Object Detection*, CVPR 2018（馆藏 `[035]`，§2.1–2.3 VFE 编码与 $[K, T, 7]$ 张量缓冲、§3.1 网格维度与 $225\text{ ms}$ 耗时拆解）。
- **[2]** Alex H. Lang et al., *PointPillars: Fast Encoders for Object Detection from Point Clouds*, CVPR 2019（馆藏 `[036]`，§2.1 九维点特征 $[D, P, N]$ 到伪图像 $[C, H, W]$ 散射、§3.2 角度回归与方向分类损失、§6 $16.2\text{ ms}$ 实时推理剖析）。
- **[3]** Holger Caesar et al., *nuScenes: A Multimodal Dataset for Autonomous Driving*, CVPR 2020（馆藏 `[005]`，§3.1 三维框位置/尺寸/朝向/速度/属性任务定义与多帧点云累积）。
- **[4]** Tianwei Yin, Xingyi Zhou, Philipp Krähenbühl, *CenterPoint: Center-based 3D Object Detection and Tracking*, CVPR 2021（馆藏 `[040]`，§4 鸟瞰中心热力图与连续朝向/速度回归头、Table 5–7 旋转不变性消融实验）。
- **[5]** MMDetection3D v1.4.0 Documentation & Source, *Coordinate System Tutorial & `LiDARInstance3DBoxes`*（底面中心锚点约定与角点旋转公式）。
- **[6]** Tingting Liang et al., *BEVFusion: A Simple and Robust LiDAR-Camera Fusion Framework*, NeurIPS 2022（馆藏 `[055]`，§3 双流独立 BEV 映射、S2C 压缩与式 1–2 动态通道融合模块、Table 1 实验对比）。

关联阅读：[主书第 4 章](../book/index.md#chapter-04) · [015 内参与外参标定](015-calibration.md) · [018 车体与地图坐标](018-coordinate-frames.md) · [021 二维目标检测](021-detection-2d.md) · [023 多目标跟踪](023-tracking.md) · [返回专题总目录](../catalog.md)
