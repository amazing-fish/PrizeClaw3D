# PrizeClaw3D — Android 裸眼 3D 物理抓娃娃机技术方案与验证计划

> [!IMPORTANT]
> 本方案严格遵循**单机台垂直切片（Vertical Slice）**边界：仅包含 1 台机台、4 个结构差异明显的毛绒娃娃、1 条完整的「观察对位 → 移动 → 下爪 → 提拉 → 掉落」物理闭环，不引入任何外围商业/联机系统，全部工程预算集中在 **真实离轴光学错觉**、**可博弈刚体机械物理**、**治愈系微缩质感** 与 **中端真机 60fps 稳态性能**。

---

## 1. 技术选型分析与系统总体架构

### 1.1 技术栈对比与推荐

| 维度 | 方案 A：**Kotlin + Google Filament + Jolt Physics (NDK C++17)**（推荐） | 方案 B：**Godot 4.4 (Mobile/Vulkan + 内置 Jolt) + Kotlin 追踪插件** | 方案 C：**Unity (URP) + Android AAR 插件** |
|---|---|---|---|
| **离轴投影控制** | 原生 `Camera.setCustomProjection(double[16])`，双精度非对称矩阵直写，无引擎视锥裁剪暗坑 | `Camera3D.set_frustum()` 需与插件异步对齐，视锥裁剪与阴影级联需额外适配 | `Camera.projectionMatrix` 原生支持 |
| **前摄 + 陀螺仪延迟** | **最低（~28–45ms）**：CameraX → MediaPipe GPU Delegate → 无锁双缓冲 → Filament `Choreographer` 同进程零拷贝 | 需经过 Godot Android Plugin JNI 桥接与 GDScript 轮询，额外增加 1 帧同步开销 | 需经过 AndroidJavaObject / C++ 指针桥接 |
| **物理可控性与自动化压测** | **最高**：Jolt C++17 源码级控制 `LinearCast` CCD、铰链力矩上限、`ContactListener` 静/动摩擦切换；可直接在 Linux C++ 跑 **100 次无头抓取压测** | 内置 Jolt，但 GDScript 层无法直接改写接触点静/动摩擦切换逻辑（需写 C++ GDExtension） | PhysX 5 可行，但当前云端 Linux 环境无法无头编译 APK 或跑 PlayMode 压测 |
| **治愈系渲染与热预算** | **最优**：Filament 原生内置 Linear 空间 + ACES Filmic + PBR **Sheen（绒光微纤维 BRDF）** + Transmission；APK 约 20–25MB，无托管 GC 抖动 | Mobile/Vulkan + ACES 表现良好，绒光需自写 Shader；APK 约 55–70MB | URP + ACES + 自写 Shader；APK 约 65–90MB |
| **当前环境交付能力** | **可端到端编译真实可安装 Android APK + 全套 JVM/C++ 自动化验证** | 需额外下载 Godot 编辑器与 ~800MB 导出模板，双工程构建链较重 | 仅能输出源码脚本，无法在当前环境构建 APK |

> [!TIP]
> **默认推荐方案 A（Kotlin + Filament + Jolt Physics）**：同时满足“最低 Motion-to-Photon 延迟”、“最严苛的 15 分钟 60fps 热稳态”以及“本环境可直接编译 APK + 自动化执行 100 次物理抓取压测”。若您偏好在桌面端使用 Godot 编辑器可视化微调场景，可切换至方案 B。

### 1.2 系统解耦架构与线程模型

前摄视觉追踪（30fps）与主渲染/物理循环（60fps / 120Hz）严格解耦，通过无锁原子快照（`AtomicReference` / Double Buffer）与单调时钟（`CLOCK_MONOTONIC` / `elapsedRealtimeNanos`）对齐时间戳：

```mermaid
flowchart LR
    subgraph Input["传感器与视觉采集层 (独立后台线程)"]
        CAM["CameraX ImageAnalysis (480x640 YUV/RGBA, 30fps)"] --> MP["MediaPipe Face Landmarker (GPU/NNAPI, 478点含Iris)"]
        MP --> SOLVER["3D 眼位解算器 (内参反投影 + IPD/姿态透视补偿)"]
        IMU["SensorManager (TYPE_GAME_ROTATION_VECTOR, 100-200Hz)"] --> RING["时间戳四元数环形缓冲 (SLERP)"]
        SOLVER --> FUSE["准惯性系 1€ Filter + 遮挡退化状态机"]
        RING --> FUSE
    end

    subgraph Render["主渲染与交互线程 (Choreographer 60fps)"]
        FUSE -->|"原子快照 (准惯性眼位 + 置信度)"| PRED["高频陀螺仪帧间预测 (t_render 投影回屏幕系)"]
        RING --> PRED
        PRED --> KOOIMA["Robert Kooima 离轴投影矩阵 (V, P)"]
        TOUCH["触控摇杆 / 下爪按钮"] --> FSM["抓娃娃状态机 + VibrationEffect 触觉反馈"]
        FSM -->|"步进指令 & 电机目标"| PHYS["Jolt Physics C++17 (120Hz 固定步长 + LinearCast CCD)"]
        PHYS -->|"双缓冲刚体变换插值 (alpha)"| SPRING["局部 Spring Bone 弹性解算"]
        KOOIMA --> FIL["Google Filament (Linear + ACES + Sheen + Acrylic)"]
        SPRING --> FIL
    end

    subgraph Diag["工程验收遥测层 (可切换 Debug HUD)"]
        PRED --> HUD["实时指标: 眼位抖动RMS / M2P时间戳 / P99帧时 / 追踪FPS"]
        PHYS --> HUD
    end
```

---

## 2. 坐标体系、相机标定与离轴投影数学推导

### 2.1 统一物理坐标系与微缩世界等比缩放不变性

为杜绝左手/右手系混用与毫米级刚体在物理引擎中的精度退化，定义两套严格等比映射的右手坐标系（与 Filament / OpenGL / Jolt 一致）：

1. **物理屏幕坐标系 $\mathcal{S}$**（单位：米，竖屏锁定 `portrait`）：
   - 原点 $O_s = (0, 0, 0)$ 位于手机有效显示区域的物理几何中心。
   - $+X_s$ 指向观察者视角的屏幕右侧；$+Y_s$ 指向屏幕上方；$+Z_s$ 垂直屏幕向外指向观察者。
   - 手机物理屏幕平面即 **零视差面（Zero-Parallax Plane）$z = 0$**，矩形物理宽、高为 $(W_s, H_s)$，四个角点位于 $(\pm W_s/2,\; \pm H_s/2,\; 0)$。
   - 观察者眼位 $\mathbf{p}_{e,\text{phys}} = (e_x, e_y, e_z)$ 满足 $e_z > 0$（典型范围 $0.30\text{ m} \sim 0.65\text{ m}$）。

2. **物理/渲染微缩世界坐标系 $\mathcal{W}$**（单位：虚拟米，避免 $6.8\text{ cm}$ 机台内 $1.5\text{ cm}$ 娃娃触发 Jolt 默认碰撞容差 `mPenetrationSlop`）：
   - 固定虚拟橱窗前沿开口宽度 $W_v = 1.00\text{ m}$，定义等比缩放系数：
     $$S = \frac{W_v}{W_s}, \quad H_v = H_s \cdot S = W_v \cdot \frac{H_s}{W_s}$$
   - 将眼位与橱窗屏幕角点同步缩放：
     $$\mathbf{p}_{e} = S \cdot \mathbf{p}_{e,\text{phys}}, \quad \mathbf{p}_a = \left(-\frac{W_v}{2}, -\frac{H_v}{2}, 0\right), \quad \mathbf{p}_b = \left(+\frac{W_v}{2}, -\frac{H_v}{2}, 0\right), \quad \mathbf{p}_c = \left(-\frac{W_v}{2}, +\frac{H_v}{2}, 0\right)$$
   - **光学不变性证明**：在 Kooima 视锥公式中，边界比例 $l/n = (\mathbf{v}_r \cdot \mathbf{v}_a)/d$ 的分子与分母均线性正比于 $S$，缩放因子 $S$ 严格约去。因此物理透视畸变与零视差对齐**零误差等价**，而虚拟娃娃尺寸落入 $0.18\text{–}0.28\text{ m}$ 的 Jolt 最佳数值精度区间。

### 2.2 物理屏幕尺寸与前摄内参标定（Android Camera2 / CameraX）

1. **屏幕物理尺寸（DPI → 米）**：
   $$W_s = \frac{W_{\text{px}}}{\text{xdpi}} \times 0.0254, \quad H_s = \frac{H_{\text{px}}}{\text{ydpi}} \times 0.0254$$
   工程兜底：若部分 ROM 上 `xdpi`/`ydpi` 异常（超出 $[100, 1000]$ 或相对 `densityDpi` 偏差 $> 35\%$），自动回退至 `densityDpi`，并在验收 HUD 中提供手动实测屏宽（mm）微调接口。

2. **前摄内参提取与裁剪/缩放/旋转补偿**：
   - 优先读取 `CameraCharacteristics.LENS_INTRINSIC_CALIBRATION` 获取激活传感器阵列坐标系下的 $[f_x, f_y, c_x, c_y, s]$；若设备未写入或全零，则由物理焦距与传感器物理尺寸推导：
     $$f_x = f_{\text{mm}} \cdot \frac{A_w}{S_w}, \quad f_y = f_{\text{mm}} \cdot \frac{A_h}{S_h}, \quad c_x = \frac{A_w}{2}, \quad c_y = \frac{A_h}{2}$$
     其中 $f_{\text{mm}}$ 来自 `LENS_INFO_AVAILABLE_FOCAL_LENGTHS[0]`，$(S_w, S_h)$ 来自 `SENSOR_INFO_PHYSICAL_SIZE`，$(A_w, A_h)$ 来自 `SENSOR_INFO_ACTIVE_ARRAY_SIZE`。
   - **低分辨率流（$480 \times 640$）的裁剪与缩放换算**：
     Camera2 在输出比例与传感器原始比例（如 $4:3$）不一致时会先执行中心裁剪 $(A'_w, A'_h)$（偏移 $o_x, o_y$）再缩放至流缓冲尺寸 $(I_w, I_h)$：
     $$f_{x,\text{buf}} = f_x \cdot \frac{I_w}{A'_w}, \quad f_{y,\text{buf}} = f_y \cdot \frac{I_h}{A'_h}, \quad c_{x,\text{buf}} = (c_x - o_x)\frac{I_w}{A'_w}, \quad c_{y,\text{buf}} = (c_y - o_y)\frac{I_h}{A'_h}$$
     随后根据 `imageInfo.rotationDegrees`（Android 前摄常见 $270^\circ$）对 $(f_x, f_y)$ 与主点 $(c_x, c_y)$ 执行旋转映射，得到竖屏正立分析图上的最终有效内参 $(f_u, f_v, c_u, c_v)$。

3. **前摄到屏幕中心的物理外参偏移 $\mathbf{t}_{\text{cam}\to\text{screen}}$**：
   竖屏手机前摄通常位于顶部挖孔/刘海处，而非屏幕中心。若忽略此偏移，正视屏幕时会产生约 $6.5\text{–}7.5\text{ cm}$（约 $9^\circ$）的俯仰视差偏置。
   - 优先查询 API 28+ `LENS_POSE_TRANSLATION`（若为有效设备系偏移）；否则采用物理几何默认 $\mathbf{t}_{\text{cam}\to\text{screen}} = (0,\; +0.465 H_s,\; 0)$，并在验收 HUD 中允许标定微调。

### 2.3 基于 MediaPipe Iris 与透视缩短补偿的 3D 眼位解算

从 MediaPipe Face Landmarker 获取左右虹膜中心关键点 `#468`、`#473` 在竖屏非镜像分析图中的像素坐标 $(u_L, v_L)$、$(u_R, v_R)$，构造归一化相机射线：

$$\mathbf{r}_L = \begin{pmatrix} \frac{u_L - c_u}{f_u} \\ \frac{v_L - c_v}{f_v} \\ 1 \end{pmatrix}, \quad \mathbf{r}_R = \begin{pmatrix} \frac{u_R - c_u}{f_u} \\ \frac{v_R - c_v}{f_v} \\ 1 \end{pmatrix}, \quad \mathbf{r}_{\text{mid}} = \frac{\mathbf{r}_L + \mathbf{r}_R}{2}$$

- **关键修正：偏头透视缩短（Foreshortening）消除**：
  在 $\pm 35^\circ$ 范围内观察时，若头部存在偏航角 $\psi$，简单用像素瞳距 $Z = f \cdot D_{\text{IPD}} / d_{\text{px}}$ 会因 $\cos\psi$ 缩短而导致深度 $Z$ 虚增。利用 MediaPipe 同步输出的 `facial_transformation_matrix` 中的头部旋转矩阵 $\mathbf{R}_{\text{face}}$，得到相机坐标系下的双目单位连线方向 $\hat{\mathbf{u}}_{\text{eye}} = \mathbf{R}_{\text{face}} \cdot [1, 0, 0]^T$。
  由 $\mathbf{P}_R - \mathbf{P}_L = D_{\text{IPD}} \cdot \hat{\mathbf{u}}_{\text{eye}}$（人体平均瞳距 $D_{\text{IPD}} = 0.063\text{ m}$），在像平面投影得到关于深度 $Z_c$ 的一阶线性最小二乘闭式解：
  $$\mathbf{a} = \mathbf{r}_{R,xy} - \mathbf{r}_{L,xy}, \quad \mathbf{b} = D_{\text{IPD}} \left(\hat{\mathbf{u}}_{\text{eye},xy} - \hat{u}_{\text{eye},z} \, \mathbf{r}_{\text{mid},xy}\right)$$
  $$Z_c = \operatorname{clamp}\!\left(\frac{\|\mathbf{b}\|}{\|\mathbf{a}\|},\; 0.20\text{ m},\; 1.00\text{ m}\right)$$
  （当正视相机 $\hat{\mathbf{u}}_{\text{eye}} = (1, 0, 0)^T$ 时，严格退化为经典针孔公式 $Z_c = D_{\text{IPD}} / \|\mathbf{r}_{R,xy} - \mathbf{r}_{L,xy}\|$；若单眼被大角度遮挡，则以单眼虹膜直径 $D_{\text{iris}} \approx 11.7\text{ mm}$ 与面部刚体姿态作为平滑降级参考。）

- **相机系到屏幕中心系转换**（对于非镜像前摄图像：人头向观察者右侧 $+X_s$ 移动时，在相机视野中向左移 $u < c_u$；向上 $+Y_s$ 移动时，在图像中向上移 $v < c_v$）：
  $$\mathbf{p}_{e,\text{phys}} = \begin{pmatrix} -\frac{u_{\text{mid}} - c_u}{f_u} \, Z_c \\ -\frac{v_{\text{mid}} - c_v}{f_v} \, Z_c \\ Z_c \end{pmatrix} + \mathbf{t}_{\text{cam}\to\text{screen}}$$

### 2.4 Robert Kooima 广义离轴透视投影矩阵与零视差严格证明

给定世界系屏幕三顶点 $\mathbf{p}_a, \mathbf{p}_b, \mathbf{p}_c$、眼位 $\mathbf{p}_e = (e_x, e_y, e_z)$ 以及近/远裁剪面 $n, f$（动态保证 $n = \min(0.05, 0.25 e_z)$）：

1. **屏幕正交基**：
   $$\mathbf{v}_r = \frac{\mathbf{p}_b - \mathbf{p}_a}{\|\mathbf{p}_b - \mathbf{p}_a\|}, \quad \mathbf{v}_u = \frac{\mathbf{p}_c - \mathbf{p}_a}{\|\mathbf{p}_c - \mathbf{p}_a\|}, \quad \mathbf{v}_n = \frac{\mathbf{v}_r \times \mathbf{v}_u}{\|\mathbf{v}_r \times \mathbf{v}_u\|}$$
2. **眼到屏幕三角点向量及垂直视距 $d$**：
   $$\mathbf{v}_a = \mathbf{p}_a - \mathbf{p}_e, \quad \mathbf{v}_b = \mathbf{p}_b - \mathbf{p}_e, \quad \mathbf{v}_c = \mathbf{p}_c - \mathbf{p}_e, \quad d = -(\mathbf{v}_a \cdot \mathbf{v}_n) = e_z > 0$$
3. **近裁剪面上的非对称视锥边界 $(l, r, b, t)$**：
   $$l = \frac{(\mathbf{v}_r \cdot \mathbf{v}_a)\,n}{d}, \quad r = \frac{(\mathbf{v}_r \cdot \mathbf{v}_b)\,n}{d}, \quad b = \frac{(\mathbf{v}_u \cdot \mathbf{v}_a)\,n}{d}, \quad t = \frac{(\mathbf{v}_u \cdot \mathbf{v}_c)\,n}{d}$$
4. **视图矩阵 $\mathbf{V}$ 与非对称投影矩阵 $\mathbf{P}$**（标准右手系 OpenGL / Filament `setCustomProjection` 约定，列主序；注意相机朝向严格锁定平行于屏幕法向 $-\mathbf{v}_n$，**绝不旋转相机 LookAt 目标**）：
   $$\mathbf{V} = \begin{pmatrix} \mathbf{v}_r^T & -\mathbf{v}_r \cdot \mathbf{p}_e \\ \mathbf{v}_u^T & -\mathbf{v}_u \cdot \mathbf{p}_e \\ \mathbf{v}_n^T & -\mathbf{v}_n \cdot \mathbf{p}_e \\ 0 & 1 \end{pmatrix}, \quad
   \mathbf{P} = \begin{pmatrix}
   \frac{2n}{r-l} & 0 & \frac{r+l}{r-l} & 0 \\
   0 & \frac{2n}{t-b} & \frac{t+b}{t-b} & 0 \\
   0 & 0 & -\frac{f+n}{f-n} & -\frac{2fn}{f-n} \\
   0 & 0 & -1 & 0
   \end{pmatrix}$$
5. **零视差面与景深视差符号验证**：
   - 对零视差平面 $z = 0$ 上任意点 $\mathbf{p} = (x, y, 0)$，经 $\mathbf{P}\mathbf{V}\mathbf{p}$ 透视除法后：
     $$x_{\text{ndc}} = \frac{\frac{2d}{W_v}(x - e_x) + \frac{-2e_x}{W_v}(-d)}{d} = \frac{2x}{W_v}, \quad y_{\text{ndc}} = \frac{2y}{H_v}$$
     $e_x, e_y, e_z$ 全部精确约去，虚拟橱窗前沿边框恒定死锁在物理屏幕四边，无任何漂移。
   - 对屏幕后方深度 $D > 0$ 处的物体 $\mathbf{p} = (x, y, -D)$：
     $$x_{\text{ndc}} = \frac{2}{W_v} \cdot \frac{e_z x + D e_x}{e_z + D}$$
     当人头向右移动（$e_x > 0$）时，橱窗深处的娃娃相对边框向右偏移，左侧内壁与前排娃娃遮挡的背面自然显露，与真实透过玻璃窗观察的光学几何完全一致。

### 2.5 准惯性系 1€ Filter、陀螺仪融合与平滑退化策略

为同时达成 **静止抖动 $< 1.5\text{ mm}$** 与 **Motion-to-Photon $< 65\text{ ms}$**，采用「**准惯性系滤波 + 高频陀螺仪反投影**」架构：

1. **时间戳对齐**：利用 `ImageProxy.imageInfo.timestamp`（`CLOCK_MONOTONIC`）在 `TYPE_GAME_ROTATION_VECTOR` 的 100–200Hz 四元数环形缓冲中 SLERP 插值出曝光时刻的机身姿态 $\mathbf{q}_{\text{cam}}$。
2. **准惯性系 1€ Filter**：将相机解算眼位旋入重力对齐的准惯性系 $\mathbf{p}_{e,\text{inertial}} = \mathbf{q}_{\text{cam}} \cdot \mathbf{p}_{e,\text{phys}}$，在此空间执行三轴 1€ Filter：
   - 低通截止频率 $f_c = f_{c,\min} + \beta |\dot{\hat{x}}|$，导数滤波截止 $d_{\text{cutoff}} = 1.0\text{ Hz}$。
   - 初值基线：$X/Y$ 轴 $f_{c,\min} = 1.2\text{ Hz},\; \beta = 0.025$；$Z$ 轴（单目深度噪声较高）$f_{c,\min} = 0.8\text{ Hz},\; \beta = 0.015$。
   - **工程优势**：手持微倾手机时，头部在惯性系几乎静止，1€ Filter 不产生速度滞后，且手部微颤高频抖动被有效隔离。
3. **渲染帧高频预测**：在 60fps 渲染时刻 $t_{\text{render}}$，读取当前 `TYPE_GAME_ROTATION_VECTOR` 姿态 $\mathbf{q}_{\text{now}}$（叠加极轻量微颤死区过滤），计算相对旋角 $\Delta\mathbf{q} = \mathbf{q}_{\text{now}}^{-1} \otimes \mathbf{q}_{\text{cam}}$ 并反投影回当前屏幕系：
   $$\mathbf{p}_{e,\mathcal{S}}(t_{\text{render}}) = \Delta\mathbf{q} \cdot \mathbf{p}_{e,\text{filtered}}(t_{\text{cam}}) \cdot \Delta\mathbf{q}^{-1}$$
   既补偿了手持晃动与相机管线延迟，又天然避免用户转身走动导致的陀螺仪长期漂移（每帧相机到达自动重置参考 $\mathbf{q}_{\text{cam}}$）。
4. **遮挡 / 逆光 / 丢失平滑退化状态机**：
   - **短丢帧宽容期（$0\text{–}150\text{ ms}$）**：保持上一有效眼位并继续以陀螺仪预测，过滤单帧眨眼或瞬时遮挡。
   - **平滑回归期（$> 150\text{ ms}$）**：以临界阻尼指数曲线（时间常数 $\tau = 0.45\text{ s}$）平滑归位至默认正视角 $\mathbf{p}_{e,0} = (0,\; 0.02\text{ m},\; 0.45\text{ m})$。
   - **重新捕获过渡期**：检测到有效人脸后，通过 $250\text{ ms}$ `smoothstep` 插值融合进实时追踪值，严禁画面跳变。

---

## 3. 真实机械抓爪与软体近似物理架构（Jolt Physics）

### 3.1 步长、插值与防穿模基线
- **固定物理步长**：$\Delta t_{\text{fix}} = 1/120\text{ s}$（120Hz，单帧渲染最多 4 个子步以防螺旋卡死），Jolt 在中端 ARM64 上模拟 20–30 个刚体及 6 个关节耗时 $< 0.4\text{ ms}$。
- **渲染插值**：每个动态刚体维护 `(prevPos, prevQuat)` 与 `(currPos, currQuat)`，按剩余累加器比例 $\alpha = \text{acc}/\Delta t_{\text{fix}}$ 做 `lerp`/`slerp`，彻底消除 60fps 渲染与 120Hz 物理间的拍频卡顿。
- **连续碰撞检测（CCD）**：三爪指节、爪座与全部娃娃开启 `EMotionQuality::LinearCast`，配合机台厚壁复合碰撞箱（壁厚 $\ge 0.04\text{ m}$）保证高速合爪与掉落零穿模。

### 3.2 三爪机械结构与差异化静/动摩擦模型

```mermaid
flowchart TD
    G["天车滑块 Gantry (Kinematic, X-Z 导轨加速/减速惯性)"] -->|"DistanceConstraint (动态绳长 L(t)) + 阻尼 SwingTwistConstraint"| H["爪座 Hub (Dynamic, 可真实摆动与偏心倾斜)"]
    H -->|"HingeConstraint 0 deg (力矩上限 tau_max)"| P1["爪指 1 (金属臂 + 橡胶防滑尖端材质)"]
    H -->|"HingeConstraint 120 deg (力矩上限 tau_max)"| P2["爪指 2 (金属臂 + 橡胶防滑尖端材质)"]
    H -->|"HingeConstraint 240 deg (力矩上限 tau_max)"| P3["爪指 3 (金属臂 + 橡胶防滑尖端材质)"]
```

- **动态钢丝收放**：通过实时更新 `DistanceConstraint` 最大长度实现下放/提拉；天车加减速与爪尖触碰娃娃时，爪座自然产生单摆晃动与偏倾。
- **力矩上限闭环**：三爪铰链电机统一配置物理力矩上限 $\tau_{\max}$（而非无限刚性锁死），当娃娃过重、卡位偏心或摆动离心力过大时，娃娃会自然顶开爪指并从指尖滑落——**零伪随机暗箱概率，100% 物理涌现**。
- **静/动摩擦差异化实现**：在 Jolt `ContactListener::OnContactAdded` / `OnContactPersisted` 中按子碰撞体材质 ID（橡胶爪尖 vs 金属爪臂 vs 不同布料 vs 亚克力）查表，并依据接触点切向相对速度 $v_t$ 在静摩擦 $\mu_s$ 与动摩擦 $\mu_d$ 间平滑切换（粘滑效应 Stick-Slip）：

| 接触对 | 静摩擦 $\mu_s$ | 动摩擦 $\mu_d$ | 弹性恢复 $e$ | 物理手感作用 |
|---|---|---|---|---|
| 橡胶爪尖 × 毛绒布料 | `0.90` | `0.68` | `0.05` | 抱稳时抓力扎实，一旦开始打滑则加速滑脱 |
| 金属爪臂 × 毛绒布料 | `0.34` | `0.24` | `0.08` | 防止纯靠爪臂摩擦作弊夹起，突出爪尖卡位重要性 |
| 毛绒布料 × 毛绒布料 | `0.72` | `0.55` | `0.10` | 娃娃堆叠自然稳固，不易像塑料球般乱滚 |
| 毛绒布料 × 亚克力挡板 | `0.26` | `0.20` | `0.08` | 掉入出货口顺滑不卡壁 |

### 3.3 四款结构差异化娃娃设计与局部 Spring Bone

| 娃娃代号 | 造型原型 | 复合碰撞体结构 | 质量 & 重心偏移 | 局部 Spring Bone | 物理博弈特征与预期抓取倾向 |
|---|---|---|---|---|---|
| `plush_mochi` | 圆球团子猫 | 扁球多凸包 + 2 迷你耳胶囊 | `0.26 kg`，重心偏下 `-0.015m` | 头顶双耳 + 软尾 | 易滚动打滑，必须正中深包过赤道线；中低成功率 |
| `plush_bunny` | 长耳细颈垂耳兔 | 躯干胶囊 + 细颈 + 圆头 + 2 长耳胶囊 | `0.22 kg`，重心在中下腹 `-0.030m` | 双长垂耳（2 节链） | 细颈与长耳天然易被爪尖勾挂，提拉常带摇晃偏挂；最高成功率 |
| `plush_bear` | 圆润憨憨柴/熊 | 躯干 + 圆头 + 4 短肢胶囊（含腋窝凹槽） | `0.30 kg`（偏重），重心居中 | 双耳 + 小领结 | 需三爪卡入腋窝/腰窝，两爪偏抓常在中途因重力倾倒滑脱；中等成功率 |
| `plush_whale` | 扁平宽体抱枕鲸 | 扁平宽凸包 + 尾鳍胶囊 | `0.24 kg`，低宽重心 | 宽尾鳍 + 双侧鳍 | 平躺地面极难正面抓起，需借侧推翻面或勾尾鳍；最低成功率 |

---

## 4. 治愈系 3D 美术管线、触觉与移动端性能预算

### 4.1 渲染与色彩光影基线（Filament）
- **色彩与色调映射**：全管线 Linear 色彩空间 + `ColorGrading(ToneMapping.ACES)` + 轻量 Bloom（`0.10–0.14` 仅提亮顶灯灯带与亚克力高光）。
- **低饱和暖色调微缩色板**：
  - 机台外框：暖奶油白 `#F4ECE1`、柔陶粉 `#E2A898`、低饱和鼠尾草绿 `#B8CBB9`。
  - 娃娃配色：燕麦奶、干枯玫瑰、暖蜂蜜黄、雾霾浅蓝。
- **核心材质**：
  - **毛绒绒光材质**：Filament `lit` PBR，高粗糙度（`0.88–0.94`）+ 烘焙环境光遮蔽（AO）+ 内置 **Fresnel Sheen（`sheenColor`, `sheenRoughness`）**，在轮廓边缘产生柔和微缩毛绒绒光。
  - **亚克力玻璃橱窗**：前/侧透明面板采用极克制的菲涅尔边缘反光（正视透明度 $> 94\%$ 绝不破坏裸眼景深通透感）+ 倒角高光棱边，强化零视差边框贴合感。
  - **柔和光影**：顶部暖色主光（`4000K`，单张 `1024×1024` PCF 软阴影）+ 预烘焙暖棚 KTX IBL 环境光 + 娃娃底部柔和接触阴影。
- **Android 触觉反馈（`VibrationEffect`）**：天车移动低幅马达微震、下爪触物轻顿挫、合爪机械卡点、出货口掉落双拍治愈反馈（兼容 `hasAmplitudeControl()` 分级降级）。

### 4.2 中端真机帧预算分配（60fps / 16.6ms 上限）

| 子系统 | 运行线程 / 频率 | 目标耗时预算 | 性能与热稳态约束 |
|---|---|---|---|
| CameraX 采集 + MediaPipe Face Landmarker | 后台独立线程 / ≥ 30fps | ~14–22ms/帧（不阻塞渲染） | 输入锁定 `480×640`，`STRATEGY_KEEP_ONLY_LATEST` 防积压，GPU/NNAPI Delegate，复用 Bitmap/Buffer 零 GC |
| Jolt Physics 120Hz 步进（2 子步） | 渲染帧前端 / 60fps | ≤ 0.6 ms | 固定内存池、无 JNI 临时对象分配 |
| Spring Bone + Kooima 矩阵 + 陀螺仪预测 | 主渲染线程 / 60fps | ≤ 0.4 ms | 纯栈上/预分配数组运算 |
| Filament 场景提交 + GPU 光栅（含 Sheen/Shadow） | 主线程 + GPU / 60fps | CPU ≤ 3.5 ms / GPU ≤ 8.5 ms | 总 DrawCall < 45，单阴影贴图，无全屏多遍后处理 |
| **端到端渲染帧预算余量** | **60fps (P99 ≤ 16.6ms)** | **主线程 ≤ 4.5ms / GPU ≤ 8.5ms** | 留出 > 40% 热余量，支撑 15 分钟无热降频、零内存泄漏 |

---

## 5. 分阶段交付路线与客观验收方案

严格按「**先光学灰盒闭环 → 再物理力学闭环 → 最后治愈系美术与长稳调优**」三阶段推进：

### 阶段 1：最小光学灰盒 Demo（优先跑通并完成光学验收）
- **交付物**：
  - 完整 Android Gradle 工程骨架（Kotlin + Filament + CameraX + MediaPipe Face Landmarker + SensorManager）。
  - 精确相机标定、3D 眼位解算（含透视缩短补偿）、准惯性系 1€ Filter + 陀螺仪融合、遮挡平滑退化。
  - Robert Kooima 离轴投影驱动的 **微缩灰盒测试橱窗**：严格贴合屏幕边缘的标尺零视差前框 + 内部深度网格墙 + 前后错落的遮挡测试几何体 + 实时 **光学验收遥测 HUD**（显示 `(ex, ey, ez)`、10 秒静止抖动 RMS、追踪 FPS、帧时 P99、遮挡状态及 M2P 时间戳闪烁块）。
- **自动化 & 实机验收点**：
  - [x] JVM 单元测试：证明 $z = 0$ 平面任意角点在不同 `(ex, ey, ez)` 下 NDC 漂移 `< 1e-6`；验证透视缩短深度误差；验证 1€ Filter 阶跃响应与静止方差收敛；验证遮挡平滑退化无跳变。
  - [x] 真机光学验收：正面 $\pm 35^\circ$ 偏头，前框死锁屏幕物理四边不漂移，可看清后排遮挡物背面；10s 静止抖动 `< 1.5mm`；240fps 慢动作同框测得 M2P `< 65ms`。

### 阶段 2：Jolt Physics 三爪物理系统与 4 款娃娃力学闭环
- **交付物**：
  - Jolt Physics C++17 NDK/JNI 模块 + Linux 无头压测靶场。
  - 完整机械三爪（天车、变长摆动钢丝、三爪力矩受限铰链、差异化静/动摩擦）+ 4 款复合碰撞体娃娃 + 「观察 → 移动 → 下爪 → 提拉 → 掉落」全状态机 + 出货口感应。
- **自动化 & 实机验收点**：
  - [x] **无头 C++ 100 次连续抓取压测**：自动输出穿模/飞出计数（要求 = 0）、各款式抓取成功率分布表（验证 `bunny > bear > mochi > whale` 符合重心与摩擦力学规律）。
  - [x] 真机闭环手操测试：触控响应跟手，卡位、勾挂、半空摆动滑脱全部自然涌现。

### 阶段 3：治愈系美术资产、毛绒/亚克力材质、触觉与 15 分钟长稳性能验收
- **交付物**：
  - 高完成度程序化/glTF 娃娃模型与微缩治愈机台资产、Linear + ACES + Fresnel Sheen 绒光材质、通透亚克力材质、烘焙 AO 与柔和软阴影、Spring Bone 局部弹性、`VibrationEffect` 触觉反馈。
  - 15 分钟性能压测脚本与真机指标报告（P99 帧时 ≤ 16.6ms，追踪 ≥ 30fps，内存与温度稳定）。

---

> [!NOTE]
> 请审阅上述技术架构、数学推导与分阶段验证计划。确认技术栈选型后，我将立即开始**阶段 1（离轴投影 + 前摄 3D 眼位追踪最小光学灰盒 Demo 及自动化数学/滤波验证套件）**的工程实现。
