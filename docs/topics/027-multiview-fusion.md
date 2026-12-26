# 027 多视角特征融合：3D-to-2D 空间交叉注意力、视差几何与遮挡边界

在上一篇的前向 Lift-Splat 路线中，每个图像像素自己猜深度往三维空间“推”特征：一旦深度猜偏，特征就撒错了格子；而且远处射线像扇骨一样散开，留下许多没被点命中的空栅格。

反过来想：**既然自车周围的米制空间网格是确定的，为什么不先在三维空间摆好查询锚点，再用相机内外参把三维点精确投影回各路相机图像去“拉”特征？** 这条“自顶向下（Top-down / 3D-to-2D）”反向投影聚合路线以 **DETR3D** [1] 与 **BEVFormer** [2] 为代表。要真正吃透多视角融合，必须算清多相机投影几何与视差深度敏感度、可变形空间交叉注意力的复杂度账本，以及“投影坐标合法 $\neq$ 物理视线未被遮挡”的采样失效边界。

---

## 一、从三维空间向多相机提问：BEVFormer 空间交叉注意力机制

设自车水平面预定义一组网格状可学习 BEV 查询参数 $Q \in \mathbb{R}^{H_{\text{bev}} \times W_{\text{bev}} \times C}$（BEVFormer 默认配置 $H_{\text{bev}} \times W_{\text{bev}} = 200 \times 200$，每格物理边长 $s = 0.512\text{ m}$，覆盖 $[-51.2, 51.2]\text{ m}$，通道维 $C = 256$ [2, §3.2]）。在时刻 $t$，$N_{\text{view}} = 6$ 台环视相机经共享骨干提取出多视角多尺度二维特征图 $F_t = \{F_t^i \in \mathbb{R}^{C \times H_f \times W_f}\}_{i=1}^{N_{\text{view}}}$。

如果直接用标准全局 Transformer 让 $40{,}000$ 个 BEV 查询与 $6$ 张特征图的所有像素做全连接点积注意力，单层注意力矩阵规模将高达 $40{,}000 \times (6 \times H_f W_f) \sim 10^9$ 量级，显存与延时完全无法承受。BEVFormer 结合三维几何投影与可变形注意力（Deformable Attention），分三步将计算压至稀疏局部采样 [2, §2.1 & §3.3]：

```mermaid
flowchart LR
  Q["BEV 网格查询 Q_p<br/>位于平面坐标 p=(x, y)"] --> PILLAR["1. 柱体高度采样<br/>取 N_ref=4 个三维参考点<br/>(x, y, z_j), j=1..4"]
  PILLAR --> PROJ["2. 多相机透视投影<br/>用内外参投向 6 路视图<br/>筛出命中视角集 V_hit"]
  PROJ --> DEFORM["3. 2D 可变形局部采样<br/>在投影点周围仅采 N_key 个偏移点<br/>双线性插值并加权求和"]
  FEAT["6 路相机特征图 F_t^i<br/>[B, N_view, C, H_f, W_f]"] --> DEFORM
  DEFORM --> OUT["更新该格 BEV 特征<br/>进入下一编码层"]
```

### 1. 三维柱体参考点生成与命中视角筛选（$\mathcal{V}_{\text{hit}}$）

对位于平面网格索引 $p$（对应自车米制平面坐标 $(x, y)$）的单个查询向量 $Q_p \in \mathbb{R}^C$，在预设高度区间（如 $Z \in [-5\text{ m}, 3\text{ m}]$）均匀采样 $N_{\text{ref}} = 4$ 个不同高度的三维参考点 $\mathbf{P}_{p,j} = [x,\ y,\ z_j]^T$。用第 $i$ 台相机的外参 $(R_i, \mathbf{t}_i)$ 与内参 $K_i$ 做针孔透视投影 $\mathcal{P}(p, i, j)$：

$$\mathbf{P}_{\text{cam}, i, j} = \begin{bmatrix} X_{c} \\ Y_{c} \\ Z_{c} \end{bmatrix} = R_i \mathbf{P}_{p,j} + \mathbf{t}_i, \qquad \begin{bmatrix} u_{ij} \\ v_{ij} \end{bmatrix} = \begin{bmatrix} f_{x,i} \dfrac{X_c}{Z_c} + c_{x,i} \\[6pt] f_{y,i} \dfrac{Y_c}{Z_c} + c_{y,i} \end{bmatrix}$$

由于单台相机水平视场角通常为 $60^\circ\text{–}70^\circ$，一个三维点只会落入 $1$ 台（最多相邻重叠区的 $2$ 台）相机的有效成像面内。凡满足**相机前方条件 $Z_c > 0$ 且像素落在图像边界 $[0, W) \times [0, H)$ 内**的相机编号，记入命中视角集合 $\mathcal{V}_{\text{hit}}$（通常 $|\mathcal{V}_{\text{hit}}| \in \{1, 2\}$）。

### 2. 空间交叉注意力（Spatial Cross-Attention, SCA）公式

围绕每个命中视角上的二维参考投影点 $\mathbf{p}_{ij} = \mathcal{P}(p, i, j)$，可变形注意力模块由查询 $Q_p$ 经线性层直接预测 $N_{\text{head}}$ 个注意力头、每头仅 $N_{\text{key}}$ 个（典型值 $4$ 或 $8$ 个）二维采样偏移量 $\Delta \mathbf{p}_{m k} \in \mathbb{R}^2$ 与归一化注意力权重 $A_{m k} \in [0, 1]$（$\sum_{k=1}^{N_{\text{key}}} A_{m k} = 1$）[2, 式 1 & §3.3]：

$$\text{DeformAttn}(Q_p, \mathbf{p}_{ij}, F_t^i) = \sum_{m=1}^{N_{\text{head}}} W_m \sum_{k=1}^{N_{\text{key}}} A_{m k} \cdot W'_m F_t^i(\mathbf{p}_{ij} + \Delta \mathbf{p}_{m k})$$

其中 $F_t^i(\mathbf{p}_{ij} + \Delta \mathbf{p}_{m k})$ 表示在二维特征图连续浮点坐标上的**双线性插值（Bilinear Interpolation）**采样。将所有命中视角与 $N_{\text{ref}}$ 个高度参考点的响应对命中相机数求均值，即得该 BEV 格的空间交叉注意力输出 [2, §3.3]：

$$\text{SCA}(Q_p, F_t) = \frac{1}{|\mathcal{V}_{\text{hit}}|} \sum_{i \in \mathcal{V}_{\text{hit}}} \sum_{j=1}^{N_{\text{ref}}} \text{DeformAttn}\big(Q_p,\ \mathcal{P}(p, i, j),\ F_t^i\big)$$

这一设计消除了远距空栅格问题（每个 BEV 格都主动回图像插值取值），并将每个查询每层的采样次数固定在 $|\mathcal{V}_{\text{hit}}| \times N_{\text{ref}} \times N_{\text{key}} \approx 1.2 \times 4 \times 4 \approx 20$ 次局部访存，结合历史 BEV 时序自注意力后，在 nuScenes 测试集上将纯视觉 3D 检测 NDS 从 DETR3D 的 $47.9\%$ 大幅推高至 **$56.9\%$** [2, §1]。

---

## 二、不跳步算例：共视视差几何敏感度与特征图坐标换算

### 算例 1：多相机共视三角几何 vs 远距视差误差平方级放大

为什么两台相机同时看到同一个目标能约束深度，而到了 $50\text{ m}$ 外精度仍会急剧退化？考虑一个理想平行双相机简化模型：左、右两台前视相机光轴平行朝前（光学系 $X$ 向右、$Y$ 向下、$Z$ 向前），右相机相对左相机向右平移基线 $b = 0.50\text{ m}$，焦距均为 $f = 800\text{ px}$，主点相同。

1. **$Z_1 = 10.0\text{ m}$ 处的投影与视差**：设目标点在左相机系位于 $(X, Z) = (1.0,\ 10.0)\text{ m}$（则在右相机系横向坐标为 $1.0 - 0.50 = 0.50\text{ m}$）。相对主点的水平像素偏移分别为：

    $$\Delta u_L = 800 \times \frac{1.0}{10.0} = 80.0\text{ px}, \quad \Delta u_R = 800 \times \frac{0.50}{10.0} = 40.0\text{ px} \implies \text{视差 } d = \Delta u_L - \Delta u_R = 40.0\text{ px}$$

    可见同一三维点在两张图像上的像素位置相差 $40\text{ px}$——若不经三维空间坐标对齐，直接把两张特征图的相同像素列相加，比较的是两条根本不相交的空间射线。
2. **深度对 $1\text{ px}$ 采样/匹配误差的平方敏感度**：由 $Z = \frac{f b}{d}$ 对视差 $d$ 求导取绝对值：

    $$|\Delta Z| \approx \frac{f b}{d^2} |\Delta d| = \frac{Z^2}{f b} |\Delta d|$$

    代入 $f b = 800 \times 0.50 = 400\text{ px}\cdot\text{m}$，对比 $|\Delta d| = 1.0\text{ px}$ 亚特征级偏差在不同距离造成的深度误差：
    - 在 **$Z = 10.0\text{ m}$** 处：$|\Delta Z| \approx \frac{10.0^2}{400} \times 1.0 = \mathbf{0.25\text{ m}}$（约束极紧）；
    - 在 **$Z = 50.0\text{ m}$** 处（此时真实视差仅剩 $d = 400 / 50 = 8.0\text{ px}$）：$|\Delta Z| \approx \frac{50.0^2}{400} \times 1.0 = \mathbf{6.25\text{ m}}$（误差暴涨 $25$ 倍，超过一辆轿车全长！）。

    更要注意实车环视布局的现实约束（见 [020 传感器布局](020-sensor-layout.md)）：nuScenes 等量产环视 6 相机朝向六个不同方位，**绝大部分视野只有单台相机覆盖（$|\mathcal{V}_{\text{hit}}| = 1$），属于“拼接 $360^\circ$ 视野覆盖”而非“立体双目测距”**；仅在相邻相机边缘 $10^\circ\text{–}15^\circ$ 窄带内存在双视角重叠（$|\mathcal{V}_{\text{hit}}| = 2$），且跨视角光心基线多为斜向短基线，不能把“上了 6 台环视相机”误认为全周都具备立体视觉测深能力。

### 算例 2：原图像素坐标到下采样特征图 `grid_sample` 归一化坐标换算

工程复现 3D-to-2D 投影采样时，高频隐蔽 Bug 出在**图像预处理裁剪与特征下采样步幅的像素中心对齐**上。设原图 $1600 \times 900$ 先裁去顶部天空 $p_{\text{crop\_top}} = 260\text{ px}$ 得 $1600 \times 640$，再缩放 $\frac{1}{2}$ 得网络输入 $800 \times 320$，经步幅 $s = 16$ 主干得到特征图尺寸 $W_f \times H_f = 50 \times 20$。

若某三维点经原始内参 $K_0$ 投影到原图浮点坐标 $(u_0, v_0) = (816.0,\ 596.0)\text{ px}$：

1. **先映射到网络输入图坐标**：

    $$u_{\text{in}} = 816.0 \times 0.5 = 408.0\text{ px}, \quad v_{\text{in}} = (596.0 - 260.0) \times 0.5 = 168.0\text{ px}$$

2. **再对齐到 PyTorch `F.grid_sample(..., align_corners=False)` 的 $[-1, 1]$ 归一化视口坐标**：在 `align_corners=False` 约定下，输入图像范围 $[0, W_{\text{in}}) \times [0, H_{\text{in}})$ 与特征图 $[0, W_f) \times [0, H_f)$ 的外边界严格对齐，直接除以输入宽高映射到 $[-1, 1]$：

    $$x_{\text{norm}} = 2 \cdot \frac{u_{\text{in}}}{W_{\text{in}}} - 1 = 2 \times \frac{408.0}{800.0} - 1 = +0.020, \quad y_{\text{norm}} = 2 \cdot \frac{v_{\text{in}}}{H_{\text{in}}} - 1 = 2 \times \frac{168.0}{320.0} - 1 = +0.050$$

    若误用未扣除裁剪偏移 $260\text{ px}$ 的原内参直接除以原图高 $900$，归一化纵坐标会算成 $2 \times 596/900 - 1 = +0.324$，在 $20$ 行特征图上整整偏离近 $3$ 行（对应原图近百像素），导致空间交叉注意力采到的全是车顶上方的背景特征。

---

## 三、遮挡穿透采样（Occlusion Leakage）：投影合法不等于实际可见

纯几何 3D-to-2D 投影（式 $\mathcal{P}(p, i, j)$）只检查“三维点是否在相机前方且落在画幅内”，**完全不包含深度遮挡测试（Z-buffering）**！

考虑如下物理场景：自车前方 $10\text{ m}$ 处停着一辆高 $3.2\text{ m}$ 的厢式货车，货车正后方 $20\text{ m}$ 处是空旷车道（或一名被完全挡住的行人）。当更新位于 $(x=20\text{ m}, y=0\text{ m})$ 的 BEV 查询 $Q_{20\text{m}}$ 时：

1. 三维参考点 $(20, 0, 1.0)\text{ m}$ 投影到前视相机，精确落在图像正中央 $(u, v) = (c_x, c_y)$，满足 $Z_c = 20\text{ m} > 0$ 且在画幅内部，因此前视相机被判定为有效命中（$i \in \mathcal{V}_{\text{hit}}$）；
2. 然而该视线在 $10\text{ m}$ 处早已被货车车厢截断，图像 $(c_x, c_y)$ 像素处记录的完全是**前景货车尾门的纹理特征**；
3. 若缺乏深度门控，反向投影会把货车特征沿着射线一路复制到 $20\text{ m}, 25\text{ m}, 30\text{ m}$ 的所有后方 BEV 查询中，造成特征沿射线拖尾（Ray Artifact）。这也是为什么后续方法（如 BEVFormer v2 引入透视三维检测双监督、DFA3D 引入深度分布加权的三维可变形注意力、以及 BEVFusion 融合激光雷达硬几何特征）致力于在采样阶段抑制被遮挡深度的错误响应。

---

## 四、失效边界与工程权衡

1. **多相机异步曝光的时间错位（Rolling Shutter & Trigger Skew）**：当一辆摩托车以相对横向速度 $20\text{ m/s}$ 穿过前视相机与左前相机的视野交界区时，若两路相机硬件触发曝光时刻相差 $\Delta t = 25\text{ ms}$（未做到亚毫秒级硬件 PTP/PPS 同步曝光，见 [016 时间同步](016-time-sync.md)），摩托车在两帧曝光之间已移动 $20 \times 0.025 = 0.50\text{ m}$。用同一时刻的三维参考点投向两张不同时刻拍摄的图像，目标会在重叠区碎裂为两个错位的低置信度重影。
2. **重复周期纹理下的跨视角错配（Aliasing）**：隧道壁瓷砖、高速公路连续等距护栏立柱或高架隔音屏具有高度重复的外观特征。某个错误距离上的三维查询投向左右两路相机时，可能恰好分别落到第 $k$ 根与第 $k+1$ 根一模一样的立柱上，使网络误以为多视角特征高度自洽而输出虚假高分结构。
3. **同源位姿与标定误差不会因多视角平均而抵消**：6 路环视相机固定在同一车体刚架上，共享同一套自车里程计位姿与离线标定场基准。若整车悬架因后备箱满载下沉导致车身整体后仰 $0.8^\circ$，前视相机看远处路面整体偏高、后视相机整体偏低，错误并非零均值独立噪声，必须在车端运行在线外参俯仰角实时估计与补偿（见 [015 内参与外参标定](015-calibration.md)）。

---

## 参考来源

- **[1]** Yue Wang et al., *DETR3D: 3D Object Detection from Multi-view Images via 3D-to-2D Queries*, CoRL 2021（馆藏 `[043]`，稀疏三维对象查询反向投影多相机双线性特征采样范式）。
- **[2]** Zhiqi Li et al., *BEVFormer: Learning Bird's-Eye-View Representation from Multi-Camera Images via Spatiotemporal Transformers*, ECCV 2022（馆藏 `[046]`，§2.1 式 1 可变形注意力、§3.2–3.3 BEV 网格查询、柱体高度采样点与空间交叉注意力 SCA 公式及 nuScenes 实验对比）。

关联阅读：[主书第 4 章](../book/index.md#chapter-04) · [015 内参与外参标定](015-calibration.md) · [016 时间同步](016-time-sync.md) · [026 BEV 鸟瞰表征](026-bev.md) · [066 BEVFormer 专题](066-bevformer.md) · [返回专题总目录](../catalog.md)
