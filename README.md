# PrizeClaw3D

Android 端单机台高完成度 3D 物理抓娃娃机垂直切片（Vertical Slice）：基于 **Kotlin + Google Filament + Jolt Physics (C++17 NDK)**，以真实几何与物理原始数据实现裸眼 3D 离轴投影、可博弈三爪机械物理与治愈系微缩质感。

## 当前交付进度
- [x] **阶段 1 — 最小光学灰盒 Demo（已完成并构建验证）**
  - Robert Kooima 广义离轴透视投影（`KooimaProjection.kt`），手机物理屏面锁定为零视差面（`z = 0`）
  - Android Camera2/CameraX 内参裁剪/缩放/旋转标定 + 屏幕 DPI 米制换算 + 前摄外参偏移（`DeviceCalibration.kt`）
  - MediaPipe Face Landmarker（含 Iris `#468/#473` + 头部姿态透视缩短补偿，GPU Delegate 加速 + CPU 自动回退）3D 眼位解算（`EyePositionSolver.kt`、`FrontCameraTracker.kt`）
  - 准惯性系 1€ Filter + `TYPE_GAME_ROTATION_VECTOR` 高频陀螺仪帧间预测 + 遮挡平滑退化（`OneEuroFilter.kt`、`GyroRingBuffer.kt`、`HeadPoseFusion.kt`）
  - Linear 色彩空间 + ACES Filmic 色调映射 + 暖棚烘焙 IBL + 实时抗锯齿 3D 深度网格灰盒场景 + 光学验收 HUD（`FilamentRenderer.kt`、`GrayboxOpticalScene.kt`、`OpticalTelemetry.kt`）
- [ ] **阶段 2 — Jolt Physics 三爪机械物理与 4 款结构差异娃娃（含 100 次无头抓取压测）**
- [ ] **阶段 3 — 治愈系微缩美术资产、毛绒 Fresnel Sheen / 亚克力材质、Spring Bone、`VibrationEffect` 触觉与 15 分钟性能长稳调优**

## 构建与验证

```bash
# 1. 可选：重新编译 Filament .mat 材质与暖棚 IBL（已预编译提交于 app/src/main/assets/）
./scripts/build_assets.sh

# 2. 运行数学、标定、眼位解算、1€ Filter 与陀螺仪融合单元测试
gradle testDebugUnitTest

# 3. 构建可安装 Debug APK
gradle assembleDebug
```

真机光学验收步骤见 [docs/OPTICAL_ACCEPTANCE_GUIDE.md](docs/OPTICAL_ACCEPTANCE_GUIDE.md)。