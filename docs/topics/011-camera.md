# 011 相机成像：三维世界压成二维像素，深度与清晰度丢在了哪一步？

前视相机画面里出现了一个高 $40\text{ px}$ 的橙色交通锥。仅凭单张图像的几何投影方程，一个高 $0.45\text{ m}$、距相机 $18\text{ m}$ 的小型锥桶，与一个高 $0.90\text{ m}$、距相机 $36\text{ m}$ 的大型施工桶，在像素平面上会形成**一模一样的 $40\text{ px}$ 高度**。到了夜间，为了看清暗处行人把相机曝光时间从 $5\text{ ms}$ 拉长到 $30\text{ ms}$，画面亮度上来了，横穿马路的行人边缘却在图像上拖出了十几个像素的运动残影，导致边界框和深度估计大幅跳变。

理解车载视觉感知的第一步，是把相机从“拍出一张彩色照片的黑盒”还原为精确的**透视投影几何、双目/多视视差误差放大律、镜头径向/切向畸变模型，以及光电曝光动态范围与运动模糊的物理折中**。

---

## 一、针孔透视投影矩阵与单目尺度歧义

按标准相机光学坐标系约定（光心为原点，$X_c$ 水平向右、$Y_c$ 垂直向下、$Z_c$ 沿光轴向前，单位：$\text{m}$；注意与车体 FLU 系 $x$ 向前、$y$ 向左、$z$ 向上相差一次坐标轴置换），忽略镜头畸变时，前方三维点 $\mathbf{P}_c = [X_c, Y_c, Z_c]^T$（$Z_c > 0$）到像素坐标 $(u, v)$ 的齐次透视投影为 [1]：

$$Z_c \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = K \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix} \implies u = f_x \frac{X_c}{Z_c} + c_x, \quad v = f_y \frac{Y_c}{Z_c} + c_y$$

其中 $f_x, f_y$ 为以像素为单位的等效焦距（物理焦距 $f_{\text{mm}}$ 除以单个感光像元尺寸 $s_x, s_y$），$(c_x, c_y)$ 为主点像素坐标，$K \in \mathbb{R}^{3\times 3}$ 为**相机内参矩阵**。

- **射线不可逆性（深度丢失）**：对任意正实数 $\lambda > 0$，三维点 $\lambda \mathbf{P}_c = [\lambda X_c, \lambda Y_c, \lambda Z_c]^T$ 的比值 $\frac{\lambda X_c}{\lambda Z_c} = \frac{X_c}{Z_c}$ 完全不变，全部坍缩到同一个像素 $(u, v)$。也就是说，**单个像素只确定空间中的一条半射线** $\mathbf{P}_c(Z_c) = Z_c K^{-1}[u, v, 1]^T$。
- **单目深度估计的信息来源与失效点**：单目网络（或 BEV 里的 LSS 深度头）之所以能预测深度 $Z_c$，依靠的是：① **目标真实尺寸先验** $Z_c \approx f_y \frac{H_{\text{real}}}{h_{\text{px}}}$（遇到儿童、微缩模型或异形非标特种车时尺寸先验直接失效）；② **平坦地面几何约束**（假设目标底边紧贴 $Y_{\text{ground}}$ 水平路面，一旦遇到上下坡道、悬空横杆或车轮被前车遮挡，接地点像素 $v_{\text{bottom}}$ 偏移会引发巨大测距误差）。

---

## 二、双目视差深度误差随距离平方恶化的手算算例

若采用光轴平行、水平基线间距为 $B$（单位：$\text{m}$）的已极线校正双目相机（或运动相机前后帧三角测量），同一空间点在左、右图像上的水平像素坐标差称为**视差（Disparity）** $d = u_L - u_R > 0$，深度由三角相似唯一确定 [1]：

$$Z_c = \frac{f_x B}{d}$$

对视差 $d$ 求导并代入 $d = \frac{f_x B}{Z_c}$，立即得到**立体视觉测距误差随距离平方增长的基本定律**：

$$\frac{\partial Z_c}{\partial d} = -\frac{f_x B}{d^2} = -\frac{Z_c^2}{f_x B} \implies |\Delta Z_c| \approx \frac{Z_c^2}{f_x B} |\Delta d|$$

### 数值算例：$0.5\text{ px}$ 匹配误差在近处与远处的天壤之别

设车载前视双目焦距 $f_x = 1200\text{ px}$，基线间距 $B = 0.24\text{ m}$（故乘积 $f_x B = 288\text{ px}\cdot\text{m}$），立体匹配存在常见的亚像素级误差 $|\Delta d| = 0.5\text{ px}$：

| 真实距离 $Z_c$ | 理论视差 $d = \frac{288}{Z_c}$ | $0.5\text{ px}$ 视差偏差造成的深度误差 $\lvert\Delta Z_c\rvert \approx \frac{Z_c^2}{288}\times 0.5$ | 相对测距误差 $\lvert\Delta Z_c\rvert/Z_c$ |
|---:|---:|---:|---:|
| $10\text{ m}$ | $28.80\text{ px}$ | $\frac{100}{288}\times 0.5 \approx \mathbf{0.17\text{ m}}$ | $1.7\%$ |
| $30\text{ m}$ | $9.60\text{ px}$ | $\frac{900}{288}\times 0.5 \approx \mathbf{1.56\text{ m}}$ | $5.2\%$ |
| $60\text{ m}$ | $4.80\text{ px}$ | $\frac{3600}{288}\times 0.5 \approx \mathbf{6.25\text{ m}}$ | $10.4\%$ |
| $100\text{ m}$ | $2.88\text{ px}$ | $\frac{10000}{288}\times 0.5 \approx \mathbf{17.36\text{ m}}$ | **$17.4\%$** |

这就是纯视觉在远距离纵向位置与纵向速度估计上的硬物理瓶颈：$100\text{ m}$ 处半个像素的纹理匹配抖动就会引起超 $17\text{ m}$ 的深度跳变（而脉冲激光雷达或毫米波雷达的测距误差主要由时钟/带宽决定，不随 $Z_c^2$ 二次方爆炸）。

---

## 三、镜头畸变、图像裁剪缩放与光电曝光边界

```mermaid
flowchart LR
  L["真实三维光线"] --> O["广角/鱼眼镜头折射<br/>引入径向(k1,k2,k3)与切向(p1,p2)畸变"]
  O --> E["CMOS 曝光积分 Δt_exp<br/>(动态范围饱和 vs 运动模糊 Δu) + 卷帘快门逐行时差"]
  E --> P["ISP 与网络前处理<br/>去畸变 (Undistort) → 裁剪 (Crop) → 缩放 (Resize)"]
  P --> T["同步更新有效内参矩阵 K'<br/>送入 BEV 几何投影模块"]
```

工程落地中还有三处高频踩坑点：

1. **Brown-Conrady 畸变模型与去畸变顺序**：车载广角相机镜头并非理想针孔。归一化相机平面坐标 $(x_n, y_n) = (X_c/Z_c, Y_c/Z_c)$（记 $r^2 = x_n^2 + y_n^2$）经径向畸变 $(k_1, k_2, k_3)$ 与切向畸变 $(p_1, p_2)$ 扭曲后变为 [1]：

    $$x_d = x_n(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + 2 p_1 x_n y_n + p_2(r^2 + 2 x_n^2)$$

    $$y_d = y_n(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + p_1(r^2 + 2 y_n^2) + 2 p_2 x_n y_n$$

    最后才乘焦距加主点得到原图像素 $u = f_x x_d + c_x$。若图像已经过 `cv::undistort` 重采样成理想针孔图，下游投影必须使用去畸变后的新内参矩阵且**畸变系数置零**，严禁重复叠算畸变。
2. **前处理裁剪与缩放必须联动修正内参 $K'$**：神经网络输入前常把 $1600 \times 900$ 原图先裁掉顶部天空 $\Delta v_0 = 260\text{ px}$，再把剩余 $1600 \times 640$ 等比缩小 $s = 0.5$ 倍送入骨干网（变成 $800 \times 320$）。此时新像素 $(u', v') = \bigl(s(u - \Delta u_0),\; s(v - \Delta v_0)\bigr)$，对应的内参矩阵必须同步左乘仿射变换矩阵：

    $$K' = \begin{bmatrix} s & 0 & -s \Delta u_0 \\ 0 & s & -s \Delta v_0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} = \begin{bmatrix} s f_x & 0 & s(c_x - \Delta u_0) \\ 0 & s f_y & s(c_y - \Delta v_0) \\ 0 & 0 & 1 \end{bmatrix}$$

    在 BEVFormer / LSS 等多相机网络中，漏乘这个前处理变换矩阵会让 3D 参考点全部投偏几十到上百个像素，且网络完全不会报错，只会表现为 3D mAP 断崖式下跌。
3. **曝光时长、HDR 频闪与卷帘快门（Rolling Shutter）畸变**：
    - **运动模糊**：设 $15\text{ m}$ 处行人以 $v_{\text{lat}} = 2.0\text{ m/s}$ 横穿，相机 $f_x = 1200\text{ px}$，像面角速度为 $\dot{u} = f_x \frac{v_{\text{lat}}}{Z_c} = 1200 \times \frac{2.0}{15} = 160\text{ px/s}$。白天 $2\text{ ms}$ 曝光拖影仅 $0.32\text{ px}$；夜间若拉长曝光至 $25\text{ ms}$ [2]，单帧拖影高达 $160 \times 0.025 = \mathbf{4.0\text{ px}}$（若自车同时以 $30^\circ/\text{s}$ 转弯，全图背景还会叠加 $1200 \times 0.5236 \times 0.025 \approx \mathbf{15.7\text{ px}}$ 的旋转拖影！）。
    - **动态范围与 LED 脉冲闪烁**：隧道出口正午强阳光与隧道内阴影照度差可达 $>100\text{ dB}$，车规级 CMOS 常采用大小像素或多次短长曝光合成高动态范围（HDR），但这又容易在捕捉高频 PWM 调光的 LED 交通信号灯或车尾灯时产生频闪漏拍伪影；而廉价卷帘快门 CMOS 从第一行读到最后一行存在 $15\text{–}30\text{ ms}$ 行间时差，高速转弯时会把路边竖直电线杆拍成斜杆。

---

## 参考来源

- **[1]** OpenCV 4.13.0 Documentation, *Camera Calibration and 3D Reconstruction (`calib3d`)* (`docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html`)：针孔透视投影矩阵、Brown-Conrady 径向/切向畸变公式与图像尺度内参变换关系。
- **[2]** Basler Product Documentation, *Exposure Time & Shutter Mode* (`docs.baslerweb.com/exposure-time`)：CMOS 曝光积分时间、信噪比饱和与运动模糊成像约束。

关联阅读：[主书第 2 章](../book/index.md#chapter-02) · [012 激光雷达](012-lidar.md) · [015 内外参标定](015-calibration.md) · [026 BEV 视角转换](026-bev.md) · [返回专题总目录](../catalog.md)
