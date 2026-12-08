# PrizeClaw3D — M2 & M3 架构拆解与 Claude 额度最优交接路线图

> **当前基线**：`v1.1.0`（`versionCode = 15`，已完成 `[M2-1]` `#34`、`[M2-2]` `#35`、`[M2-3]` `#36`、`[M2-4]` `#37` 与垂向瞄准根因修复；进阶投币经济登记于 `#45`，`#29` / `#32` 保留待实机复测）。

---

## 1. 核心架构原则：为什么严格先 M2 (`v1.x`)、后 M3 (`v2.x`)

由于高精美学/前端细节表现力更强的 Claude 模型额度有限，如果在 `v0.7.x` 阶段直接让 Claude 参与玩法/物理/资产加载的混合开发，大量宝贵额度会被耗费在“猜接口、调 C++ 胶水、修追踪兼容和解决屏幕/相机冲突”上。

因此将后续演化严格切分为两大阶段：
- **M2（`v1.x`，标准开发推进，零消耗 Claude 额度）**：先完成可玩性闭环、物理抓力、机械音效、分材质触觉，并在收官节点 **`[M2-6]` 彻底冻结 5 道视觉/前端插件契约**，将渲染、模型与 UI 审美隔离成清晰的插槽。
- **M3（`v2.x`，保留给 Claude 集中攻坚）**：Claude 无需阅读或修改追踪、光学、C++ 物理或状态管理代码，只需在已冻结的插槽内交付高精度模型 `.glb`、毛绒/亚克力 PBR 材质、移动端混合光追观感光照与治愈街机 UI。

```mermaid
flowchart LR
    V072["v0.7.2 光学与投影固化 (#32/#29验收)"] --> M2_1["M2-1 玩法状态机与图鉴 (#34 ✅ v1.0.0)"]
    V072 --> M2_2["M2-2 物理娃娃扩展与Jni v2 (#35 ✅ v1.0.0)"]
    M2_2 --> M2_3["M2-3 机械分层音效 (#36 ✅ v1.1.0)"]
    M2_2 --> M2_4["M2-4 Composition 触觉 (#37 ✅ v1.1.0)"]
    M2_1 --> M2_5["M2-5 单向UI契约与折叠HUD (#38)"]
    M2_3 --> M2_5
    M2_2 --> M2_6["M2-6 冻结视觉插槽与对比脚手架 (#39)"]
    M2_5 --> M2_6
    M2_6 -->|"签发 Claude M3 交接包"| M3["M3 v2.x Claude 专项视觉升级 (#40)"]
```

---

## 2. M2 → M3 五道冻结契约边界（Contract Seams）

| 契约名称 | 权威文件 / 符号 | 冻结责任与不变量 |
| --- | --- | --- |
| **1. 光学与尺寸锁** | [`KooimaProjection.kt`](../app/src/main/java/com/amazingfish/prizeclaw3d/math/KooimaProjection.kt)、[`CabinetDimensions.kt`](../app/src/main/java/com/amazingfish/prizeclaw3d/render/CabinetDimensions.kt)、[`VioCalibrationStore.kt`](../app/src/main/java/com/amazingfish/prizeclaw3d/tracking/VioCalibrationStore.kt) | 严禁在 M2/M3 中更改 `PHYSICAL_WINDOW` 公式、`z = 0` 零视差玻璃面或 `0.74 × 0.74 × 1.68 m` 正方机台比例；任何新模型外形必须严格包络于既有尺寸契约内。 |
| **2. 物理与事件缓冲 v2（已冻结）** | [`ClawWorld.h`](../app/src/main/cpp/ClawWorld.h)、[`JniBridge.cpp`](../app/src/main/cpp/JniBridge.cpp)、[`ClawSnapshotLayout.kt`](../app/src/main/java/com/amazingfish/prizeclaw3d/physics/ClawSnapshotLayout.kt)、[`NativeClawPhysics.kt`](../app/src/main/java/com/amazingfish/prizeclaw3d/physics/NativeClawPhysics.kt) | 已在 `v1.0.0` 冻结 `LAYOUT_VERSION = 2` / `OUTPUT_FLOAT_COUNT = 112` 零分配快照协议、6 款娃娃、法向冲量强度、`triggerStopDescent()` 与多赢位掩码，后续对渲染/UI 只读稳定。 |
| **3. glTF 视觉资产插槽** | `render/PlushVisualRegistry.kt` *(`M2-6` 新增)* | 按 `plushId` 自动查找 `assets/models/<id>.glb`（Filament `gltfio-android`），同步绑定 Jolt `BodyPose` 与 `SpringBoneSolver` 节点；缺失 `.glb` 时无缝回退至程序化原语。 |
| **4. 光照与后处理预设** | `render/LightingAndMaterialPreset.kt` *(`M2-6` 新增)* | 开放 `DirectionalLight` 阴影选项、`View.AmbientOcclusionOptions`、`View.BloomOptions`、IBL 与画质分级（Ultra / Balanced），严禁绕开 `FilamentRenderer` 修改相机投影矩阵。 |
| **5. 单向 UI 状态契约** | `ui/GameUiContract.kt` *(`M2-5` 新增)* | 冻结不可变 `GameUiState` 与 `GameUiAction`；M3 替换 UI 布局/控件/动效时无需碰触相机追踪、MediaPipe 或 `Choreographer` 渲染主循环。 |

---

## 3. M2（`v1.x`）可执行工作流拆解

| Issue | 版本 | 模块名称 | 核心交付物与目标文件 | 验收硬门槛 |
| --- | --- | --- | --- | --- |
| [#34](https://github.com/amazing-fish/PrizeClaw3D/issues/34) | `v1.0.0` ✅ | **玩法核心循环与图鉴** | `game/PlushCatalog.kt`、`game/CollectionStore.kt`、`game/AndroidCollectionStore.kt`、`game/GameSessionController.kt`（投币/补币、25s 倒计时、下爪急停、多赢位掩码与持久化图鉴） | 已合入 PR #43，JVM 单测 86/86 全绿，零触碰 `tracking/` |
| [#35](https://github.com/amazing-fish/PrizeClaw3D/issues/35) | `v1.0.0` ✅ | **抓爪物理与娃娃扩充** | `ClawWorld.h/.cpp`、`JniBridge.cpp`、`StressTestMain.cpp`、`ClawSnapshotLayout.kt`、`NativeClawPhysics.kt`（6 款复合凸包娃娃、二段式抓力 `0.132→0.064 N·m`、急停接口与接物槽保留） | 已合入 PR #42，C++ 288 局无头压测全绿（0 穿模/0 飞出/0 NaN，`40.7 μs/step`） |
| [#36](https://github.com/amazing-fish/PrizeClaw3D/issues/36) | `v1.1.0` ✅ | **多感官机械音效引擎** | `audio/ClawSoundEngine.kt`、`audio/AudioEventPlanner.kt`、`scripts/generate_sfx_assets.py`、`res/raw/sfx_*.wav`（天车步进变频、绞盘变调、急停/绒碰/底板/亚克力/投币/赢奖与静音开关） | 已合入 PR #47，零分配规划器与 121.4 KB 资产，JVM 单测 95/95 全绿 |
| [#37](https://github.com/amazing-fish/PrizeClaw3D/issues/37) | `v1.1.0` ✅ | **触觉反馈 v2 + 垂向瞄准** | `haptics/HapticPatternPlanner.kt`、`ClawHaptics.kt`（API 30+ `VibrationEffect.Composition` + API 26–29 回退）与 `VerticalAimingCalculator.kt`（解除顶盖阴影遮挡 + 地板落点环/垂向准线） | 已合入 PR #46，优先级/冲量缩放/NaN 防护与垂向瞄准单测全绿 |
| [#38](https://github.com/amazing-fish/PrizeClaw3D/issues/38) | `v1.2` | **UI 状态契约与折叠诊断** | `ui/GameUiContract.kt`、`MainActivity.kt`、`activity_main.xml`（单向状态树 + 将 `Rec Trace 15s` / `10s Jitter` 等调试器收入一键抽屉；后续可叠加 [#45](https://github.com/amazing-fish/PrizeClaw3D/issues/45) 进阶投币经济） | 归约器单测通过，全部 QA 排障能力一键可达 |
| [#39](https://github.com/amazing-fish/PrizeClaw3D/issues/39) | `v1.3` | **M3 视觉契约与对比脚手架** | `gltfio-android:1.68.5`、`PlushVisualRegistry.kt`、`LightingAndMaterialPreset.kt`、`VisualVerificationHarness.kt` | 三视角定机位对照可复现，退化路径与 `v0.7.2` 一致 |

---

## 4. M3（`v2.x`）Claude 目标拆解（Issue [#40](https://github.com/amazing-fish/PrizeClaw3D/issues/40)，在 `#39` 完成后解锁）

> **⚠️ 门禁约束**：在 `[M2-6]`（Issue `#39`）合入前，不启动 M3 实现，仅保留本节规范供交接使用。

### 4.1 五大美术与交互目标
1. **M3-1 高精机台与多款娃娃建模**：依据 `CabinetDimensions` 细化天车滑轨/卷筒/铰链连杆/硅胶爪套/发声灯箱与 6+ 款细分曲面 `.glb` 娃娃（误差 ≤ 5mm）。
2. **M3-2 真实触感 PBR 材质（`materials/*.mat`）**：细化毛绒绒光 Sheen + 微织物法线/粗糙度、双面低浊度光学亚克力玻璃反光（保内部清晰度）、拉丝金属与烤漆漆面层次。
3. **M3-3 移动端“混合光追观感”光照管线（Filament 1.68.5，兼顾 60–120fps）**：
   - **目标预算**：维持实机 `P99` 达标与温控不过热，通过 **VSM/PCF 软阴 + 接触阴影（Contact Shadows）+ GTAO 屏幕空间环境光遮蔽 + 多层烘焙暖棚 IBL + 克制 ACES Bloom + 玻璃反射** 实现近路径追踪级立体质感。
   - **热降频保护**：依据实机帧耗时与 `PowerManager.THERMAL_STATUS_*` 在 `ULTRA`（120Hz 全开）与 `BALANCED`（降采样 AO / 精简后处理）间平滑降级。
4. **M3-4 真实机械微动细节**：钢丝绳微摆阻尼与触底弯曲视觉表现、防滑爪尖缓冲微压、落槽亚克力门挡碰撞摆动。
5. **M3-5 治愈街机前端 UI 与图鉴陈列**：基于 `GameUiState`/`GameUiAction` 构建微缩街机视觉操控台、投币出奖仪式动效与可拖拽旋转的 3D 奖品陈列架。

### 4.2 Claude M3 上下文交接包清单（在 `#39` 完成后随 PR 一并发送）
- **允许写入目录**：`app/src/main/assets/models/`、`app/src/main/assets/ibl/`、`materials/`、`app/src/main/assets/materials/`、`app/src/main/java/.../render/`（仅限场景/材质/视觉辅助文件，禁改相机与 `CabinetDimensions`）、`app/src/main/java/.../ui/` 与 `app/src/main/res/`。
- **严格只读禁区**：`tracking/` 全目录、`KooimaProjection.kt`、`ClawWorld.h/.cpp`、`JniBridge.cpp`、所有既有轨迹回归测试（`TraceCorpusRegressionTest`、`ProjectionLengthSolidificationTest` 等）。
- **验证清单**：`VisualVerificationHarness` 三定机位对比 + `gradle testDebugUnitTest` 100% 通过 + `SGT-AL10` 真机热/帧率复测。
