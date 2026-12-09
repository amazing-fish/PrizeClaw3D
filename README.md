# PrizeClaw3D

Android 端单机台高完成度 3D 物理抓娃娃机垂直切片（Vertical Slice）：基于 **Kotlin + Google Filament 1.68.5 + Jolt Physics v5.2.0 (C++17 NDK)**，以真实几何与物理原始数据实现裸眼 3D 离轴投影、可博弈三爪机械物理与治愈系微缩质感。

## 当前交付进度
- [x] **阶段 1 — 最小光学灰盒 Demo（已完成并打包）**
  - Robert Kooima 广义离轴透视投影（`KooimaProjection.kt`），手机物理屏面锁定为零视差面（`z = 0`）
  - Android Camera2/CameraX 内参裁剪/缩放/旋转标定 + DPI 米制换算 + 前摄外参偏移（`DeviceCalibration.kt`）
  - MediaPipe Face Landmarker（Iris `#468/#473` + 35° 偏航透视缩短补偿，GPU Delegate 加速 + CPU 回退）3D 眼位解算（`EyePositionSolver.kt`、`FrontCameraTracker.kt`）
  - 准惯性系 1€ Filter + `TYPE_GAME_ROTATION_VECTOR` 高频陀螺仪帧间预测 + 遮挡平滑退化（`OneEuroFilter.kt`、`GyroRingBuffer.kt`、`HeadPoseFusion.kt`）
- [x] **阶段 2 — Jolt Physics 三爪机械物理与 4 款结构差异娃娃（已完成并通过 100 次无头压测）**
  - 120Hz 固定物理步长 + 60fps 渲染插值 + `LinearCast` 连续碰撞检测（`ClawWorld.cpp`）
  - 真实天车惯性 + 可松弛钢丝绳（`DistanceConstraint` + 真实绳松弛触底停降）+ 3 爪力矩上限铰链（`HingeConstraint`, `0.082 N·m`）+ `ContactListener` 静/动粘滑摩擦切换
  - 4 款多凸包/胶囊复合碰撞体与偏心重心娃娃（`plush_mochi`、`plush_bunny`、`plush_bear`、`plush_whale`），**100 次连续抓取压测：0 穿模、0 飞出、0 NaN、平均单步 `96.1 μs`**，抓取率由几何与摩擦自然涌现（`whale 32% / mochi 36% / bunny 48% / bear 84%`）
- [x] **阶段 3 — 治愈系微缩质感、亚克力玻璃、毛绒绒光、Spring Bone 与触觉反馈（已完成并打包）**
  - Linear 色彩空间 + `ToneMapper.ACES()` + 暖棚烘焙 IBL（`warm_studio_ibl.ktx`）+ 柔和实时阴影
  - 毛绒微纤维绒光材质（`plush_velvet.mat` Fresnel Sheen）、克制菲涅尔反光亚克力玻璃（`acrylic_glass.mat`）、暖奶油微缩机台与真实开放出货口/下层接物槽（`ClawMachineScene.kt`）
  - 局部 Spring Bone 弹性解算（垂耳兔长耳、鲸鱼尾鳍、团子猫耳与憨熊双耳，`SpringBoneSolver.kt`）+ `VibrationEffect` 细腻触觉反馈（`ClawHaptics.kt`）
- [x] **v0.4.0（P0 视觉惯性追踪深度升级）**
  - Camera2 硬件曝光中点校准（`CaptureResult.SENSOR_TIMESTAMP` + `SENSOR_EXPOSURE_TIME / 2` + `ClockDomainCalibrator` 统一对齐至 `CLOCK_BOOTTIME`）+ 原始 200Hz+ `TYPE_GYROSCOPE` OOSM 固定延迟回溯重积分（`RawGyroRingBuffer`），消除移动时 30Hz 相位锯齿抖动
  - 射线角 $(r_x, r_y)$ 与逆深度 $\rho = 1/Z$ 解耦的各向异性二阶恒速 Kalman 滤波（`HeadPoseFusion.kt`），切断单目深度噪声向横向视差的耦合
  - 正视在线个体解剖标定 + 单眼遮挡连续降权 + 多点刚体颅骨 PnP（`CranialPoseModel.kt`、`EyePositionSolver.kt`）+ 1.5s **Edge-Hold** 边缘保持与陀螺仪相对姿态延续，根治侧脸弹回屏幕中央
  - Debug HUD 内置 **Rec Trace 15s** 零卡顿内存录制 JSONL 轨迹（保存至 `Android/data/com.amazingfish.prizeclaw3d/files/traces/`）与离线 JVM 回放回归验证套件（`TrackingTraceRecorder.kt`、`TrackingTraceReplayTest.kt`）
- [x] **v0.5.0（`v0.5.0-steady-wide`：眼球微颤绝缘 + 临界阻尼平滑 + 宽视角离轴扩张）**
  - **刚体颅骨主导 PnP & 眨眼门控**：以鼻根、眉心桥（`#197`）与内外眼角等刚体骨性特征为主导，大幅下调虹膜权重并加入 EAR 眨眼门控（`CranialPoseModel.kt`、`EyePositionSolver.kt`），消除“手机与头静止、仅眼球扫视或眨眼”引发的镜头微颤
  - **无传输偏置时钟校准 & 双缓冲防撕裂**：`ClockDomainCalibrator` 基于同步成对硬件时间戳对齐 `CLOCK_BOOTTIME` / `CLOCK_MONOTONIC`，消除 15–25ms ISP 传输延迟偏置；`FrontCameraTracker` 改用双槽 Ping-Pong 图像缓冲与原子飞行门控，杜绝异步撕裂
  - **二阶临界阻尼稳像 & 2.0s Edge-Hold**：微死区各向异性恒速 Kalman、18ms 头部前瞻上限与零 Z 轴速度外推叠加陀螺仪前馈参考系下的二阶临界阻尼 `smoothDamp3D`（`HeadPoseFusion.kt`），兼顾跟手性与静态稳定性
  - **宽视角离轴透视 & 深化机台空间**：`KooimaProjection.computeForDioramaWindow()` 引入水平 `1.65x` / 垂直 `1.40x` 广角视差增益与 `62°` 平滑 `tanh` 软限幅（保持 $z=0$ 零视差严格锁死），配合 `ClawMachineScene.kt` 深化加宽舞台围壁，并通过 GitHub Actions（`.github/workflows/release-apk.yml`）自动构建并随 GitHub Release 分发 Debug APK
- [x] **v0.5.1（`v0.5.1-steady-wide`：回退陀螺仪死区累积修复与 Gemini PR 审查落盘）**
  - **非 OOSM 回退死区锚定修复**：在 `HeadPoseFusion.kt` 中保持死区内参考四元数锚定，使缓慢连续转动可跨帧累积触发前馈而不丢增量，同时保留 OOSM 分支常规刷新，并补充 `slowContinuousFallbackRotationAccumulatesAcrossDeadband` 回归单测（JVM 24/24 PASS）
  - **仓库审查与自动发布闭环**：主干已落盘标准 `Gemini PR Review` 工作流与 `Release Android APK` 自动打包挂载链路
- [x] **v0.6.0（`v0.6.0-photo-window`：真实摄影窗口光学 + 真机度量闭环 + 低延迟预测）**
  - **固定签名与陀螺仪缓冲（Issue #6，PR #8）**：Release APK 改用固定签名证书并在 CI 中校验指纹，此后可直接覆盖升级；`RawGyroRingBuffer` 扩容到 4096 并使用二分查找，覆盖率不足 85% 时退回 game-rotation 增量
  - **物理正确窗口光学（Issue #7，PR #9）**：默认 `PHYSICAL_WINDOW`，虚拟眼位 = 物理眼位 × 屏幕缩放，修复方形机台侧看时侧壁被夸张拉长；旧版放大透视保留为 `Diorama`，可通过 Optics 按钮 A/B 切换
  - **真机度量 v2（Issue #6，PR #10）**：HUD 新增 M2P / 分段延迟 / 屏幕像素抖动 / 按实际刷新率判卡顿 / 丢脸率 / 温控 / 机型信息；轨迹包含 `header` / `tel` / `summary`，录制结束后自动弹出分享，方便上传到 Issue
  - **光子时刻预测与低延迟管线（Issue #7，PR #11）**：运动门控的自适应前瞻把头部平移预测到预计上屏时刻；相机 AE 锁定 ≥30fps；请求最高刷新率；HUD 新增 `Pred` 行
- [x] **v0.6.1（`v0.6.1-vio-rootfix`：Issue #13/#14/#15/#16 VIO 根因修复与零过冲阻尼闭环）**
  - **原子离群门控与零过冲 C1 阻尼（Issue #14，PR #17）**：`HeadPoseFusion` 按 `arrivalAgeSec` 判定流状态延迟、先门控后更新且剔除帧零副作用、`monotonicSmoothDamp3D` 消除急停反向回弹过冲，并将稳态视觉速率随流健康度衰减
  - **Camera2 管线瘦身与分段遥测（Issue #15，PR #18）**：优选接近 `640×480` 横屏分析流并限制正立推理长边 `<= 480 px`，新增 `Cam`（`e2a / a2s / s2r`）原子分段遥测与 `MP: GPU/CPU` 运行时切换按钮
  - **在线 VIO 自标定、裁剪内参与 Choreographer 去重（Issue #16，PR #19）**：支持 `SCALER_CROP_REGION` / `CONTROL_ZOOM_RATIO` / 非正方形物理像素归一化、跨设备 `VioCameraSelfCalibrator` `(kfx, kfy, lagOffsetMs)` 自标定、`EDGE_HOLD` 广角球面半径保护、`Choreographer.doFrame` 时间戳去重与 HUD 文本缓存
- [x] **v0.6.2（`v0.6.2-choreo-hotfix`：Issue #21 LTPO 渲染循环保活热修复）**
  - **永不断链的 Choreographer 渲染循环与单调时间戳保护（Issue #21）**：修复 `v0.6.1` 中提前 `return` 未重投递 `postFrameCallback` 导致 SGT-AL10 LTPO 切帧时物理/追踪/Touch Sim 整环停摆的问题；引入 [`ChoreographerFrameGate`](app/src/main/java/com/amazingfish/prizeclaw3d/telemetry/QualityMath.kt) 区分 `< 2 ms` 重复派发与刷新率切换、保障 `renderer.beginFrame` 严格单调并增加 500ms UI 看门狗自愈
- [x] **v0.7.0（`v0.7.0-headtrack-optics`：头部追踪去冗余 + 物理单一光学 + 1:1 正方比例落地机台，Issues #23 / #24 / #25）**
  - **头部追踪去冗余与线程调度升级（Issue #24，PR #26）**：修复 `HeadPoseFusion` 中 `roughZ` 死锁与双重 Huber/`innovationScale` 压缩，改为物理速度门控与按设备角速度包络区分静止摆头（`2.20 rad/s`、`32ms`）与手持防抖（`0.32 rad/s`、`65ms`）的增益调度；`FrontCameraTracker` 提升至 `THREAD_PRIORITY_DISPLAY`、正立推理长边 `<= 320 px` 并默认以 GPU delegate 启动；新增实机 `Issue23HeadTrackingRegressionTest`
  - **锁定物理光学、各向同性 VIO 标定与真实比例正方形机台（Issue #25，PR #27）**：移除 `DIORAMA_LEGACY`、`ProjectionMode` 与 `Optics` 切换持久化，全链路锁定 `PHYSICAL_WINDOW` 并写入 `header.optics`；`VioCameraSelfCalibrator` 收敛为单一各向同性 `kf`（`kfx == kfy`）并增加 `vis/gyro` 与方向对齐准入；`ClawWorld` / `ClawMachineScene` 按真机落地机台比例 `0.74 × 0.74 × 1.68 m`（严格 `1:1` 正方形底面 + 踢脚底座 + 内嵌取物槽与投币门 + 凸出操控台 + 顶部灯箱）重建（100 次 Jolt 压测 0 穿模/0 飞出/0 NaN）
- [x] **v0.7.1（`v0.7.1-eye-stable`：摆头急停/反向跟手根因修复与 4 轨迹标准化回放回归基线，Refs #29，PR #30）**
  - **去抖静止判别 + 角度包络衰减调度（`HeadPoseFusion`）**：保留手持旋转 `0.03s` 快速建压与完整防抖，同时追踪连续静止时长 `deviceStillDurationSec`；当近期总转动角位移仅为握持微晃（`< 0.12..0.18 rad`）且持续静止超过 `0.08..0.16s` 时，将陀螺包络衰减常数从 `1.20s` 缩短至 `0.15s`，并区分静止/手持 `EDGE_HOLD` 退出恢复速度（`1.85 rad/s` / `0.25s` vs `0.32 rad/s` / `0.85s`）与卡尔曼方向反转泄动量（`22ms` 预测保护），消除摆头结束与反向跟手滞后
  - **近距 PnP 深度与射线同源（`EyePositionSolver`）**：分离最小有效深度门槛（`MIN_SANITY_DEPTH_METERS = 0.07f`）与最小钳位深度（`MIN_CLAMPED_DEPTH_METERS = 0.22f`），消除近距探头误入 `EDGE_HOLD` 及垂直偏移跳变
  - **4 轨迹离线回放基准（`TrackingReplayBenchmark` / `TraceCorpusRegressionTest`）**：冻结 `#13` Trace 1/2、`#23` v0.6.2、`#29` v0.7.0 实机轨迹为 4 轨迹回归基线（全量 70 项单测通过）
- [x] **v0.7.2（`v0.7.2-projection-lock`：1:1 投影长度永久固化 + M2/M3 路线图拆解，Issues #32 / #34–#40）**
  - **硬件指纹持久化 VIO 焦距倍率（`VioCalibrationStore` + `FrontCameraTracker`）**：按不可变相机指纹持久化已收敛 `kf` 与 `lagOffsetMs`，解决无出厂内参设备在静置冷启动时退回 `kf=1.00` 引发的 `1.27×–1.57×` 纵深拉长；HUD/trace 暴露 `vio_src` 状态微标（`[SAVED]` / `[LOCKED]` / `[LENS]` / `[TILT-2S]`）
  - **温和手持倾角多帧滑动锚点（`VioCameraSelfCalibrator`）**：新增 `0.50s / 0.075 rad / cos>=0.88` 滑动锚点准入窗口，兼顾 `~16°/s` 轻缓倾角收敛与静止微抖零误触发
  - **正方形屏幕 DPI 归一化 & 唯一机台契约 & 锚点同期重置（`DeviceCalibration` / `CabinetDimensions` / `TrackingTraceRecorder`）**：消除 `3.2%` OEM 非等比 DPI 垂直压缩畸变，冻结单一 `0.74×0.74×1.68 m` 几何源，并在 `|Δkf|>=0.04` 时重置 `UserFaceCalibrator`；新增 [`ProjectionLengthSolidificationTest`](app/src/test/java/com/amazingfish/prizeclaw3d/ProjectionLengthSolidificationTest.kt) 6 项回归测试（全量 76 项单测通过）
  - **M2 (`v1.x`) & M3 (`v2.x`) 执行拆解**：见 [docs/ROADMAP_M2_M3.md](docs/ROADMAP_M2_M3.md) 及跟踪 Issue `#34`–`#40`
- [x] **v1.0.0（首个可完整游玩街机里程碑：JniBridge v2 + 6 款结构差异娃娃 + 街机投币/倒计时/急停循环与图鉴，Issues #34 / #35，PR #42 / #43）**
  - **Jolt Physics 技能抓爪物理与 JniBridge v2（Issue #35，PR #42）**：修复抓力下限误钳位、触底钢丝绳过放、单值 `lastWonPlush` 多赢覆盖及硬编码偏移（冻结 `SnapshotLayout` v2 `OUTPUT_FLOAT_COUNT = 112` 与 `ClawSnapshotLayoutTest`）；引入真实二段式电磁抓力曲线（`0.132 → 0.064 N·m` + 顶轨阻停冲量，`13.1%` 抬升滑脱张力）、下爪 80ms 防抖中段急停 `triggerStopDescent()`、6 款复合凸包娃娃（`Mochi Cat` / `Lop Bunny` / `Chubby Bear` / `Pancake Whale` / `Shiba Loaf` / `Octo Star`）与接物槽跨局保留/自动补货；切换 `JobSystemSingleThreaded` 将 120Hz 单步耗时压缩至 **`40.7 μs/step`**（288 局无头压测 0 穿模/0 飞出/0 NaN，技能单调性 `45.8% > 43.8% > 22.9%`，6 娃娃难度分布 `15.6%–75.0%`）；同时校正近垂直瞄准投影主光并柔化背景网格对比度
  - **纯 Kotlin 玩法循环与持久化图鉴（Issue #34，PR #43）**：新增无 Android 依赖的 `PlushCatalog`、`CollectionStore` / `CollectionJsonCodec`（版本化抗损坏 JSON 持久化）与 `GameSessionController`（初始 5 币 + 归零免费 `+5 COIN` 补币、推杆自动投币、25s 瞄准倒计时与超时自动落爪、`onPause` 暂停冻结计时、落爪动态切换 `STOP!` 急停、原子 `AtomicInteger` 多赢位掩码结算、连胜与压哨入洞恢复连胜）；主界面点击顶部徽章可打开轻量化奖品图鉴弹窗（含 `Restock Tray` 与 `+5 Coins`），全套 QA HUD 与轨迹录制能力完整保留（JVM 全量 86/86 单元测试通过）
- [x] **v1.1.0（多感官机械音效 + 触觉反馈 v2 + 垂向瞄准根因修复，Issues #36 / #37，PR #46 / #47）**
  - **垂向瞄准根因修复（`ClawMachineScene.kt` / `VerticalAimingCalculator.kt` / `MeshBuilder.kt`，PR #46）**：解除顶部灯箱顶盖与冠檐对头顶主光的阴影遮挡（`castShadows = false` + `2048` 阴影贴图），使三爪与中心毂在娃娃顶部与毛毡台面上投出真实垂向阴影；同步新增零分配地板落点瞄准环、中心点与随下爪动态缩短的垂向准线（过出货口自动下沉至 `TRAY_Y`、抬升与回程自动隐藏）
  - **触觉反馈 v2（Issue #37，PR #46）**：新增纯 Kotlin 零分配 `HapticPatternPlanner`（严格优先级抢占、分材质独立防抖、`contactImpulseNorm` 连续缩放与非有限浮点防护），升级 `ClawHaptics` 在 API 30+ 启用 `VibrationEffect.Composition` 硬件原语（`PRIMITIVE_LOW_TICK` 毛绒柔震、`PRIMITIVE_TICK` 亚克力清脆撞击、`PRIMITIVE_THUD` 底板闷震、`PRIMITIVE_CLICK` 锁爪/急停、`PRIMITIVE_QUICK_RISE` 赢奖递增庆典），API 26–29 无损降级
  - **机械分层音效引擎（Issue #36，PR #47）**：通过 [`scripts/generate_sfx_assets.py`](scripts/generate_sfx_assets.py) 生成 10 份轻量化（总计 121.4 KB）无缝循环与材质碰撞 WAV 资产；新增零分配 `AudioEventPlanner` 与异步预加载 `SoundPool` 驱动的 `ClawSoundEngine`（天车步进变频、钢丝绞盘下放/负重抬升变调、急停双段电磁刹、毛绒/底板/亚克力冲量映射碰撞音、投币清脆双响与治愈出奖和弦），支持右上角 `SFX On/Off` 一键静音与 `onPause`/`onDestroy` 零残留释放（JVM 全量 **95/95** 单元测试通过）
- [x] **v1.1.1（斜向视角 VIO 焦距防污染加固 + GitHub Actions PR CI 永久门禁固化，Issues #49 / #32，PR #50）**
  - **斜向投射角度非真实根因修复（`VioCameraSelfCalibrator.kt` / `VioCalibrationStore.kt`）**：定位 `v0.7.2`–`v1.1.0` 中已持久化的 `kf` 在重启或斜向玩法中被 6 对头动/手腕支点样本覆写污染（漂移至 `0.76` 或 `1.55`，致 35° 斜视侧壁虚拉 `1.81×`）的根因；升级持久化 Schema `v1 → v2`（自动清零旧版潜在污染值），为单帧/锚点样本统一增加视觉-陀螺仪余弦方向对齐（`>= 0.92 / 0.94`）与 IPD 深度稳定校验、4 轮斜视角非线性求解、归一化残差/MAD 质量门禁，以及 `PERSISTED`/`CONVERGED` 双轴各向同性锁保护
  - **斜向投影不变量测试 & 永久 PR CI 门禁（`ObliqueProjectionInvariantTest.kt` / `.github/workflows/ci-verify.yml`）**：新增 5 项斜向视角/垂直准线/抗污染回归单测（JVM 全量 **100/100** 通过），并固化每次 PR 与 push 到 `main` 自动执行的 `CI Verify` 工作流（Kotlin↔C++ `CabinetDimensions` 1:1 契约校验 + 强制 JUnit XML `tests>0 && failures==0 && errors==0 && skipped==0` fail-closed 门禁 + 跨标准库确定性 C++ Jolt 288 周期无头物理压测）
- [x] **v1.1.2（按真实街机正面宽比例重构机台 `0.86×0.52m` + 真机冷启 VIO 收敛门禁修复，Issue #52 / Refs #49, #32，PR #53）**
  - **真实街机“正面宽、侧面短”比例重构（`CabinetDimensions.kt` / `ClawWorld.h` / `ClawWorld.cpp` / `ClawMachineScene.kt`）**：定位旧版 `0.74×0.74m` 正方箱体叠加 `0.11m` 操控台（总侧深 `0.85m >` 正面宽 `0.74m`）与 `2.05m` 深隧道展厅导致 35°–45° 斜看时侧面长度反超正面的观感根因；将外机台重构为真实街机横向宽比例 **`0.86 × 0.52 m`（`W:D = 1.65:1`，内腔 `0.80 × 0.46 m` / `1.74:1`）**，操控台收窄至 `0.06m`（总侧深 `0.58m`，正面宽:总侧深 = `1.48:1`），展厅收紧为 `1.15m` 紧凑壁龛，使 35°–45° 斜视角下侧壁投影比降至 `0.43–0.60`，正面在全视角下始终明显长于侧面；同步重排 6 款娃娃初始点位与 `±0.32m` 均匀避障天车边界（288 周期 Jolt 无头压测 `38.4 μs/step`、0 违规、技能单调性 `37.5% > 31.2% > 21.9%`、6 娃娃难度分布 `15.6%–68.8%`）
  - **真机冷启 VIO 收敛门禁校准 & CI 锁定（`VioCameraSelfCalibrator.kt` / `TraceCorpusRegressionTest.kt` / `ObliqueProjectionInvariantTest.kt` / `ci-verify.yml`）**：修复 `v1.1.1` 冷启初始门禁过严导致 `issue23_v062` 实机轨迹在 `v2` 清空缓存后停留在 `kf=1.000`（额外拉长侧壁 `1.35×`）的回归，同时保留 `PERSISTED`/`sessionLocked` 严格双轴抗污染锁；CI 永久固化 `W/D >= 1.50`、45° `side/front < 0.65` 及全部 3 条真实手持轨迹收敛至 `kf ∈ [1.20, 1.38]`（JVM 全量 **100/100** 通过）
- [x] **v1.1.3（Optical Bench 50 mm 物理标定台 + 固定眼位旁路 + 逐帧原始求解导出与离线四阶段残差审计，Issue #55 / Refs #52, #49, #32，PR #56）**
  - **Optical Bench 50×50×50 mm 物理标定立方体与 `Fixed-Eye Bypass`（`OpticalBenchConfig.kt` / `ClawMachineScene.kt` / `FilamentRenderer.kt` / `MainActivity.kt`）**：右上角 `Bench Off/On` 无损切换高对比暗底 `50.0 × 50.0 × 50.0 mm` 零视差物理标定立方体（带 `10 mm` 物理尺刻度与 8 角点标记），并支持 `Eye: LIVE / Fix 0° / Fix 25°R / Fix 35°R / Fix 25°U (@35cm)` 固定眼位旁路，彻底隔离静态投影与追踪链路
  - **逐帧原始求解 `solve` 事件 + 离线四阶段审计（`EyePositionSolver.kt` / `TrackingTraceRecorder.kt` / `scripts/audit_optical_bench.py`）**：保留未钳位 `rawSolvedDepthMeters` 与 `depthClamped` 标志（HUD 实时显示 `RawZ` 与 `[CLAMP!]`），轨迹新增向后兼容 `solve` 与增强 `render`（含 `bench`/`mode`/`vp`/`P` 矩阵）记录，配合 `scripts/audit_optical_bench.py` 量化 Stage A/B/C/D 误差贡献（含径向视野分桶 `vis/gyro` 桶形畸变检测与 `0.22 m` 钳位率审计，JVM 全量 **103/103** 通过）

## 构建与验证

```bash
# 1. 拉取 JoltPhysics v5.2.0
./scripts/fetch_jolt.sh

# 2. 编译 Filament 材质与暖棚 IBL（已预编译于 app/src/main/assets/）
./scripts/build_assets.sh

# 3. 运行 Linux 无头 288 局 Jolt 连续抓取与技能单调性压力测试
cmake -S app/src/main/cpp -B build-headless -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_HEADLESS_TEST=ON
cmake --build build-headless --target prizeclaw_stress_test -j$(nproc)
./build-headless/prizeclaw_stress_test

# 4. 运行全部 JVM 数学/光学/滤波/物理布局/玩法/音效/触觉单元测试并打包 Android APK
gradle testDebugUnitTest assembleDebug
```

真机光学与物理验收手册见 [docs/OPTICAL_ACCEPTANCE_GUIDE.md](docs/OPTICAL_ACCEPTANCE_GUIDE.md)、[docs/TECHNICAL_DESIGN.md](docs/TECHNICAL_DESIGN.md) 与 [docs/ROADMAP_M2_M3.md](docs/ROADMAP_M2_M3.md)。

## 安装与升级（固定签名）

- GitHub Releases 中的 APK 自 `v0.6.0-photo-window` 起统一使用固定签名证书（SHA-256 `eaaf023c1c180d633ab94c8af64ca898e25ad790d769a9db578f54083e69aefc`）；**从 `v0.6.x` / `v0.7.x` / `v1.0.0` / `v1.1.x` 升级到 `v1.1.3` 均可直接覆盖安装，无需卸载重装**。
- `v0.5.1` 及更早版本由 CI 临时密钥签名，从这些旧版本升级时需先卸载一次，之后不再需要。
- 发布流水线从仓库 Secrets（`APK_SIGNING_KEYSTORE_B64` / `APK_SIGNING_STORE_PASSWORD` / `APK_SIGNING_KEY_ALIAS` / `APK_SIGNING_KEY_PASSWORD`）解码签名密钥，缺失时直接失败，并在发布前用 `apksigner` 校验证书指纹；本地构建未设置 `PRIZECLAW_KEYSTORE_*` 环境变量时仍使用本机默认 debug 密钥。