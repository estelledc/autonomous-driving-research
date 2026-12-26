# 014 多传感器融合：为什么不是“三个传感器少数服从多数”？

路口斑马线前站着一名行人，行人正后方 $4\text{ m}$ 处立着一根金属交通指示牌立柱。相机目标检测器准确框出了二维“行人”边界框；激光雷达聚类出了两团三维点云（前景行人点簇 $12.0\text{ m}$、背景路牌点簇 $16.0\text{ m}$）；毫米波雷达在金属立柱上产生了一个极强的回波峰（$16.1\text{ m}$），而在人体软组织上回波较弱未过门限。如果融合模块按粗糙的“少数服从多数”或仅凭二维投影框重叠就把图像“行人”标签绑给回波最强的 $16\text{ m}$ 距离，规划器就会认为行人还在 $16\text{ m}$ 外，晚刹 $4\text{ m}$ 直接撞人！

多传感器融合绝不是同类答案的简单投票或无脑求平均，而是要依次跨过三道硬门槛：**异构测量的时空投影关联、基于误差协方差的最优加权，以及对共模偏差（Common-mode Bias）与不对称退化的防御**。

---

## 一、早期、特征级与目标级融合的接口与代价对比

相机（密集颜色语义、缺直接深度）、激光雷达（精细三维几何表面、缺颜色且受雨雾消光）、毫米波雷达（直接径向多普勒速度与远距穿透、角分辨率粗且多径杂波多）测量的是**不同维度的物理子空间**：

| 融合层级 | 输入与交互数据结构 | 代表机制锚点 | 核心优势 | 致命脆弱点与工程开销 |
|---|---|---|---|---|
| **前融合 / 点级装饰**<br/>(Point-level / Early) | 将 3D 点投影至图像取 RGB 或语义分割特征，拼成装饰点 `[x,y,z,I,cls_prob]` | PointPainting；Autoware `roi_cluster_fusion` [1] | 保留细粒度三维几何，拯救远处稀疏点云的小目标分类 | 对**外参标定微偏与时间同步极度敏感**：$0.5^\circ$ 旋转偏差就会把背景墙语义刷到前景行人点上 |
| **中间特征级融合**<br/>(Feature / BEV-level) | 各模态骨干网独立编码后，统一转换到共享米制 BEV 空间拼接或交叉注意力聚合 `[B, C_cam+C_lidar, H, W]` | BEVFusion；RadarNet 早期体素融合；Seeing Through Fog 熵门控融合 [3] | 允许网络端到端学习跨模态软对齐，单路局部漏检仍可在特征层恢复 | 显存与带宽开销大；若训练数据全是晴天标定完美样本，一路传感器损坏会污染整个共享特征图 |
| **后融合 / 航迹级融合**<br/>(Object / Track-level) | 各模态独立输出 3D 框或航迹 $(x,y,v_x,v_y,P)$，经匈牙利匹配与卡尔曼更新合并 | 经典工业界多源 EKF 跟踪器 | 模块解耦、带宽极低、单传感器掉线易做故障隔离 | **上游硬阈值截断不可逆**：若单模态因置信度 $0.48 < 0.50$ 先把暗处行人删了，后融合永远救不回来 |

```mermaid
flowchart TD
  C["相机 2D 框 / 图像特征 (带曝光时刻 t_c)"] --> A["1. 时空对齐 (Calibration & Time Sync)<br/>外参 T_CL + 运动补偿至公共时刻 t_ref"]
  L["LiDAR 点簇 / 体素 (带逐点时刻 t_l)"] --> A
  R["毫米波点 / 径向速度 v_r (时刻 t_r)"] --> A
  A --> G["2. 空间关联与门控 (Association & Gating)<br/>防前景遮挡背景深度串扰 (近距优先/射线可见性)"]
  G --> W["3. 协方差加权与共模误差剥离<br/>输出融合状态 x_hat 与真实后验协方差 P_hat"]
```

### 投影关联反例：Autoware `roi_cluster_fusion` 中的前景-背景串扰

在 Autoware 的 `roi_cluster_fusion` 模块中，算法将激光雷达 3D 点云簇经外参与内参投影到二维图像平面形成凸包或 2D 包围盒，计算与相机 2D 检测框的交并比（IoU），对超过阈值的簇赋予图像语义类别 [1]。回到开头的“行人站在路牌前”场景：因为行人（$12\text{ m}$）与后方路牌（$16\text{ m}$）位于同一条相机视线上，**两团三维相距 $4\text{ m}$ 的点云投到二维图像上都会与同一个行人 2D 框高度重合**！若关联规则只比 2D IoU 而不引入深度遮挡排序（相机只能看见视线上最近的非透明前景簇，被挡在后面的 $16\text{ m}$ 点簇不可能产生该视觉框），就会把行人标签错误复制给后方路牌。

---

## 二、逆方差最优加权 vs 共模相关误差的定量推导

假设空间关联已完成，两路传感器在同一参考时刻对同一目标的纵向距离给出无偏测量 $z_1, z_2$：

$$z_1 = x + e_1, \quad z_2 = x + e_2$$

设随机误差均值为零，$\text{Var}(e_1) = \sigma_1^2$，$\text{Var}(e_2) = \sigma_2^2$，两路误差的相关系数为 $\rho \in (-1, 1)$（即协方差 $\text{Cov}(e_1, e_2) = \rho \sigma_1 \sigma_2$）。考虑线性无偏融合估计 $\hat{x} = w z_1 + (1-w) z_2$：

### 1. 误差完全独立（$\rho = 0$）时的最小方差线性无偏估计（BLUE）

当 $e_1, e_2$ 独立时，$\text{Var}(\hat{x}) = w^2 \sigma_1^2 + (1-w)^2 \sigma_2^2$，对 $w$ 求导置零得**逆方差加权公式**：

$$w^* = \frac{1/\sigma_1^2}{1/\sigma_1^2 + 1/\sigma_2^2} = \frac{\sigma_2^2}{\sigma_1^2 + \sigma_2^2}, \qquad \sigma_{\text{fused}}^2 = \frac{\sigma_1^2 \sigma_2^2}{\sigma_1^2 + \sigma_2^2} < \min(\sigma_1^2, \sigma_2^2)$$

- **数值代入**：设双目视觉在 $20\text{ m}$ 处测得 $z_1 = 20.0\text{ m}$、标准差 $\sigma_1 = 2.0\text{ m}$（方差 $\sigma_1^2 = 4.0\text{ m}^2$）；雷达测得 $z_2 = 18.0\text{ m}$、标准差 $\sigma_2 = 1.0\text{ m}$（方差 $\sigma_2^2 = 1.0\text{ m}^2$）。则权重 $w^* = \frac{1}{4+1} = 0.20$，$1 - w^* = 0.80$：

    $$\hat{x} = 0.20 \times 20.0 + 0.80 \times 18.0 = \mathbf{18.40\text{ m}}, \qquad \sigma_{\text{fused}}^2 = \frac{4 \times 1}{4 + 1} = \mathbf{0.80\text{ m}^2}\;(\sigma_{\text{fused}} \approx 0.894\text{ m})$$

    融合不仅没有简单折中取 $19.0\text{ m}$，而且后验方差 $0.80\text{ m}^2$ 比单用更准的那路雷达（$1.0\text{ m}^2$）还进一步下降了 $20\%$。

### 2. 共模偏差与同源相关误差（$\rho > 0$）破坏独立性假设

如果两路传感器的地图坐标测量都经过了**同一个有偏差的自车定位位姿** $\hat{p}_{\text{ego}} = p_{\text{ego}} + b_{\text{ego}}$（例如 GNSS/SLAM 整体偏了 $b_{\text{ego}} = +1.8\text{ m}$）转换到全局地图系，则：

$$z_1^{\text{map}} = x^{\text{map}} + b_{\text{ego}} + \tilde{e}_1, \qquad z_2^{\text{map}} = x^{\text{map}} + b_{\text{ego}} + \tilde{e}_2$$

此时无论加多少路车载传感器做加权平均，$w b_{\text{ego}} + (1-w) b_{\text{ego}} \equiv b_{\text{ego}}$——**共模系统偏差 $b_{\text{ego}} = +1.8\text{ m}$ 一分一毫都不会被平均掉**！而且由于两路地图坐标误差高度正相关（例如设总方差同为 $\sigma_1^2 = \sigma_2^2 = 1.0\text{ m}^2$，相关系数 $\rho = 0.80$），等权平均后的**真实方差**为：

$$\text{Var}_{\text{true}}\!\left(\frac{z_1 + z_2}{2}\right) = \frac{\sigma_1^2 + \sigma_2^2 + 2\rho\sigma_1\sigma_2}{4} = \frac{1.0 + 1.0 + 1.6}{4} = \mathbf{0.90\text{ m}^2}$$

若滤波器错误假设两路独立（$\rho = 0$），每次更新会把账面协方差缩成 $\frac{1.0}{2} = \mathbf{0.50\text{ m}^2}$（若同一帧数据被下游两个节点重复融合 $k$ 次，账面方差更会假性坍缩至 $1/k$！）。这会让下游风险规划器产生严重的**虚假确定性（Overconfidence）**，压缩安全避障边距。

---

## 三、异步等待超时与不对称退化边界

1. **配对等待窗口 vs 结果新鲜度折中**：不同传感器帧率不同（如相机 $12\text{ Hz}$、毫米波 $13\text{ Hz}$、激光雷达 $20\text{ Hz}$）。Autoware `image_projection_based_fusion` 采用带超时上限（Timeout）的消息收集器（Collector）：若主 3D 点云到达后等待配对相机 ROI，等满超时阈值仍未集齐则直接按已有数据或降级分支触发，缺少必需 3D 输入时则放弃该帧融合 [2]。等待窗口设得过宽虽然提高了跨模态配对率，却直接拉长了整条感知链的结果年龄（见 [016 时间同步](016-time-sync.md)）。
2. **禁止“无条件一票否决”**：黑夜无路灯或强逆光下相机漏检远距离深色行人（图像置信度 $0.05$），而激光雷达与毫米波雷达均有稳定回波；反之浓雾中激光雷达有效视距跌至 $20\text{ m}$，毫米波雷达仍在 $70\text{ m}$ 测到前车减速。融合架构必须支持不对称置信度路由（如基于观测熵的动态特征门控 [3]），绝不能写成“必须相机和雷达同时确认才保留障碍物”的交集死锁逻辑，否则多传感器的安全性将退化为所有传感器短板的交集。

---

## 参考来源

- **[1]** Autoware Universe Documentation, *ROI Cluster Fusion* (`autoware_image_projection_based_fusion/docs/roi-cluster-fusion/`)：3D 点云簇图像平面投影、2D IoU 重叠关联与语义标签赋权逻辑。
- **[2]** Autoware Universe Documentation, *Image Projection Based Fusion Framework* (`autoware_image_projection_based_fusion`)：多源异步时间戳偏移对齐、Collector 等待与 Timeout 超时契约。
- **[3]** Bijelic, M. et al., *Seeing Through Fog Without Seeing Fog: Deep Multimodal Sensor Fusion in Unseen Adverse Weather*, CVPR 2020 (arXiv:1902.08913)：恶劣天气下多模态传感器不对称退化特征自适应门控融合。

关联阅读：[007 声光数据关联](007-emergency-vehicles.md) · [015 内外参标定](015-calibration.md) · [016 时间同步](016-time-sync.md) · [019 协方差与相关性](019-covariance.md) · [返回专题总目录](../catalog.md)
