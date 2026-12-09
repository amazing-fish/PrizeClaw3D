package com.amazingfish.prizeclaw3d.render

import android.content.Context
import android.os.SystemClock
import android.os.Trace
import android.view.Choreographer
import android.view.Surface
import android.view.SurfaceView
import com.amazingfish.prizeclaw3d.audio.ClawSoundEngine
import com.amazingfish.prizeclaw3d.haptics.ClawHaptics
import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics
import com.amazingfish.prizeclaw3d.physics.SpringBoneSolver
import com.amazingfish.prizeclaw3d.telemetry.ChoreographerFrameGate
import com.amazingfish.prizeclaw3d.telemetry.FramePacing
import com.amazingfish.prizeclaw3d.telemetry.MonoToBootClock
import com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry
import com.amazingfish.prizeclaw3d.telemetry.ScreenProbe
import com.amazingfish.prizeclaw3d.tracking.AndroidDeviceCalibration
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import com.amazingfish.prizeclaw3d.tracking.HeadTrackerController
import com.amazingfish.prizeclaw3d.tracking.ScreenPhysicalSpec
import com.google.android.filament.Camera
import com.google.android.filament.ColorGrading
import com.google.android.filament.Engine
import com.google.android.filament.EntityManager
import com.google.android.filament.Filament
import com.google.android.filament.Renderer
import com.google.android.filament.Scene
import com.google.android.filament.SwapChain
import com.google.android.filament.ToneMapper
import com.google.android.filament.View
import com.google.android.filament.Viewport
import com.google.android.filament.android.DisplayHelper
import com.google.android.filament.android.UiHelper
import com.google.android.filament.utils.Utils
import java.util.concurrent.atomic.AtomicInteger

/**
 * 60fps Filament renderer combining:
 *  - Linear lighting + ACES Filmic tone mapping
 *  - Per-frame Robert Kooima asymmetric off-axis projection from [HeadTrackerController]
 *  - 120Hz fixed-timestep Jolt Physics ([NativeClawPhysics]) + render interpolation
 *  - Secondary Spring Bone plush elasticity ([SpringBoneSolver])
 *  - Android VibrationEffect haptics ([ClawHaptics])
 */
class FilamentRenderer(
    private val context: Context,
    private val surfaceView: SurfaceView,
    private val trackerController: HeadTrackerController,
    private val onScreenSpecUpdated: (ScreenPhysicalSpec) -> Unit
) : Choreographer.FrameCallback {

    companion object {
        init {
            // Utils.init() invokes Filament.init() AND loads libfilament-utils-jni.so required by KTX1Loader!
            Utils.init()
        }
    }

    data class GameStatusSnapshot(
        val phase: NativeClawPhysics.GamePhase,
        val totalAttempts: Int,
        val totalWins: Int,
        val lastWonPlushIndex: Int,
        val playfieldPlushMask: Int = ClawSnapshotLayout.ALL_PLUSH_MASK,
        val contactImpulseNorm: Float = 0f,
        val activeGripTorqueNorm: Float = 1f
    )

    private val choreographer = Choreographer.getInstance()
    private val displayHelper = DisplayHelper(context)
    private val uiHelper = UiHelper(UiHelper.ContextErrorPolicy.DONT_CHECK)

    private val physics = NativeClawPhysics(seed = 2026)
    private val springSolver = SpringBoneSolver()
    private val haptics = ClawHaptics(context)
    private val soundEngine = ClawSoundEngine(context)
    private val pendingWonMask = AtomicInteger(0)

    private lateinit var engine: Engine
    private lateinit var renderer: Renderer
    private lateinit var scene: Scene
    private lateinit var view: View
    private lateinit var camera: Camera
    private lateinit var colorGrading: ColorGrading
    private lateinit var clawScene: ClawMachineScene

    private var cameraEntity: Int = 0
    private var swapChain: SwapChain? = null
    private var isRunning = false
    private var lastFrameNanos = 0L

    @Volatile
    var screenSpec: ScreenPhysicalSpec = AndroidDeviceCalibration.readScreenSpec(context, 0, 0)
        private set

    @Volatile
    var gameStatus: GameStatusSnapshot = GameStatusSnapshot(
        phase = NativeClawPhysics.GamePhase.IDLE_OBSERVE,
        totalAttempts = 0,
        totalWins = 0,
        lastWonPlushIndex = -1,
        playfieldPlushMask = ClawSnapshotLayout.ALL_PLUSH_MASK,
        contactImpulseNorm = 0f,
        activeGripTorqueNorm = 1f
    )
        private set

    @Volatile
    private var overrideScreenWidthMm: Float? = null

    @Volatile
    private var opticalBenchMode: Boolean = false

    @Volatile
    private var opticalBenchEyePreset: OpticalBenchEyePreset = OpticalBenchEyePreset.LIVE

    fun setOpticalBenchMode(enabled: Boolean) {
        opticalBenchMode = enabled
        if (::clawScene.isInitialized) {
            clawScene.setOpticalBenchMode(enabled)
        }
    }

    fun isOpticalBenchMode(): Boolean = opticalBenchMode

    fun setOpticalBenchEyePreset(preset: OpticalBenchEyePreset) {
        opticalBenchEyePreset = preset
    }

    fun opticalBenchEyePreset(): OpticalBenchEyePreset = opticalBenchEyePreset

    fun init() {
        engine = Engine.create()
        renderer = engine.createRenderer()
        scene = engine.createScene()
        view = engine.createView()
        cameraEntity = EntityManager.get().create()
        camera = engine.createCamera(cameraEntity)
        camera.setExposure(16.0f, 1.0f / 125.0f, 100.0f)

        // Strict Linear color space + ACES Filmic tone mapping per engineering spec.
        colorGrading = ColorGrading.Builder()
            .toneMapper(ToneMapper.ACES())
            .build(engine)

        view.scene = scene
        view.camera = camera
        view.colorGrading = colorGrading
        view.antiAliasing = View.AntiAliasing.FXAA
        view.dithering = View.Dithering.TEMPORAL
        view.setShadowingEnabled(true)

        renderer.clearOptions = renderer.clearOptions.apply {
            clear = true
            clearColor = floatArrayOf(0.10f, 0.09f, 0.08f, 1.0f)
        }

        clawScene = ClawMachineScene(engine, scene, context.assets)
        clawScene.initMaterialsAndLighting()

        uiHelper.renderCallback = object : UiHelper.RendererCallback {
            override fun onNativeWindowChanged(surface: Surface) {
                swapChain?.let { engine.destroySwapChain(it) }
                swapChain = engine.createSwapChain(surface)
                surfaceView.display?.let { displayHelper.attach(renderer, it) }
            }

            override fun onDetachedFromSurface() {
                displayHelper.detach()
                swapChain?.let {
                    engine.destroySwapChain(it)
                    engine.flushAndWait()
                }
                swapChain = null
            }

            override fun onResized(width: Int, height: Int) {
                view.viewport = Viewport(0, 0, width, height)
                updateScreenCalibration(width, height)
            }
        }
        uiHelper.attachTo(surfaceView)
    }

    fun setJoystickInput(moveX: Float, moveZ: Float) {
        physics.setJoystick(moveX, moveZ)
    }

    fun triggerDrop() {
        physics.triggerDrop()
    }

    fun triggerStopDescent(): Boolean = physics.triggerStopDescent()

    fun resetPlushies() {
        physics.resetPlushies((SystemClock.uptimeMillis() and 0xFFFF).toInt())
    }

    fun restockWonPlushies(): Int =
        physics.restockWonPlushies((SystemClock.uptimeMillis() and 0xFFFF).toInt())

    /**
     * Atomically drains all plush win bits accumulated across render frames since the last UI tick.
     * Prevents any win event from being missed between 60/120Hz `doFrame()` and 10Hz UI polling.
     */
    fun drainNewlyWonPlushMask(): Int = pendingWonMask.getAndSet(0)

    fun setOverrideScreenWidthMm(widthMm: Float?) {
        overrideScreenWidthMm = widthMm
        val vp = view.viewport
        if (vp.width > 0 && vp.height > 0) {
            updateScreenCalibration(vp.width, vp.height)
        }
    }

    private fun updateScreenCalibration(widthPx: Int, heightPx: Int) {
        val spec = AndroidDeviceCalibration.readScreenSpec(
            context = context,
            surfaceWidthPx = widthPx,
            surfaceHeightPx = heightPx,
            overrideWidthMm = overrideScreenWidthMm
        )
        screenSpec = spec
        val aperture = KooimaProjection.createScreenAperture(
            physicalWidthMeters = spec.widthMeters,
            physicalHeightMeters = spec.heightMeters
        )
        clawScene.rebuildCabinetForAperture(
            virtualWidth = aperture.width.toFloat(),
            virtualHeight = aperture.height.toFloat(),
            scaleFactor = aperture.scaleFactor.toFloat()
        )
        onScreenSpecUpdated(spec)
    }

    private val frameGate = ChoreographerFrameGate()
    private var lastDoFrameCallbackBootNanos = 0L

    fun setAudioMuted(muted: Boolean) {
        soundEngine.muted = muted
    }

    fun isAudioMuted(): Boolean = soundEngine.muted

    fun playCoinInsertSound() {
        soundEngine.playCoinInsert()
    }

    fun resume() {
        if (isRunning) return
        isRunning = true
        soundEngine.resume()
        val now = SystemClock.elapsedRealtimeNanos()
        lastFrameNanos = now
        lastDoFrameCallbackBootNanos = now
        frameGate.reset()
        choreographer.removeFrameCallback(this)
        choreographer.postFrameCallback(this)
    }

    fun pause() {
        isRunning = false
        lastDoFrameCallbackBootNanos = 0L
        frameGate.reset()
        choreographer.removeFrameCallback(this)
        soundEngine.pause()
    }

    /**
     * Self-heals the Choreographer loop if an OEM display-mode glitch stalls callbacks for > 500ms.
     */
    fun ensureLoopAlive(nowBootNanos: Long = SystemClock.elapsedRealtimeNanos()) {
        if (isRunning &&
            lastDoFrameCallbackBootNanos > 0L &&
            (nowBootNanos - lastDoFrameCallbackBootNanos) > 500_000_000L
        ) {
            lastDoFrameCallbackBootNanos = nowBootNanos
            frameGate.reset()
            choreographer.removeFrameCallback(this)
            choreographer.postFrameCallback(this)
        }
    }

    fun destroy() {
        pause()
        soundEngine.release()
        uiHelper.detach()
        clawScene.destroy()
        physics.destroy()
        engine.destroyColorGrading(colorGrading)
        engine.destroyRenderer(renderer)
        engine.destroyView(view)
        engine.destroyScene(scene)
        engine.destroyCameraComponent(cameraEntity)
        EntityManager.get().destroy(cameraEntity)
        engine.destroy()
    }

    override fun doFrame(frameTimeNanos: Long) {
        if (!isRunning) return
        // Unconditionally strip duplicates and schedule the next vsync BEFORE any early-return
        // so LTPO mode switches or transient null swapChains can never permanently kill rendering.
        choreographer.removeFrameCallback(this)
        choreographer.postFrameCallback(this)

        val nowNanos = SystemClock.elapsedRealtimeNanos()
        lastDoFrameCallbackBootNanos = nowNanos
        if (!frameGate.shouldRender(frameTimeNanos, nowNanos)) return

        val sc = swapChain ?: return
        Trace.beginSection("FilamentDoFrame")
        try {
            val dtSec = if (lastFrameNanos == 0L) {
                1f / 60f
            } else {
                ((nowNanos - lastFrameNanos) * 1e-9).toFloat().coerceIn(1e-4f, 0.05f)
            }
            lastFrameNanos = nowNanos

            // 1. Step 120Hz Jolt Physics + render interpolation + Spring Bones + tactile haptics v2 + SFX engine.
            val snapBuf = physics.step(dtSec)
            springSolver.stepFromSnapshot(snapBuf, dtSec)
            clawScene.applyPhysicsSnapshot(snapBuf, springSolver)
            val currentPhase = physics.phase()
            val hapticBits = physics.hapticBits()
            val motorSpeedNorm = physics.motorSpeedNorm()
            val contactImpulseNorm = physics.contactImpulseNorm()
            haptics.processPhysicsEvents(hapticBits, motorSpeedNorm, contactImpulseNorm)
            soundEngine.processPhysicsFrame(dtSec, currentPhase, hapticBits, motorSpeedNorm, contactImpulseNorm)

            val newlyWon = physics.newlyWonPlushMask()
            if (newlyWon != 0) {
                pendingWonMask.accumulateAndGet(newlyWon) { acc, mask -> acc or mask }
            }

            gameStatus = GameStatusSnapshot(
                phase = currentPhase,
                totalAttempts = physics.totalAttempts(),
                totalWins = physics.totalWins(),
                lastWonPlushIndex = physics.lastWonPlushIndex(),
                playfieldPlushMask = physics.playfieldPlushMask(),
                contactImpulseNorm = contactImpulseNorm,
                activeGripTorqueNorm = physics.activeGripTorqueNorm()
            )

            // 2. Sample the gyro-predicted physical 3D eye (meters, screen center). Head translation is
            //    predicted to the estimated photon time (vsync + 2 periods, same model as telemetry's
            //    present estimate) so camera + display pipeline lag is compensated (Issue #7).
            if (refreshPollCountdown-- <= 0) {
                refreshPollCountdown = 60
                surfaceView.display?.refreshRate?.let { if (it >= 10f) cachedRefreshHz = it }
            }
            val vsyncNanos = FramePacing.vsyncPeriodNanos(cachedRefreshHz)
            val photonLeadNanos = (frameTimeNanos + 2L * vsyncNanos - System.nanoTime()).coerceAtLeast(0L)
            val fused = trackerController.sampleEyeForRender(
                renderTimestampNanos = nowNanos,
                photonLeadNanos = photonLeadNanos,
                recordToTrace = false
            )
            val preset = opticalBenchEyePreset
            val benchActive = opticalBenchMode
            clawScene.setOpticalBenchMode(benchActive)
            val activeEyeMeters = preset.fixedEyeMeters ?: fused.eyeScreenMeters
            val activeStateName = if (preset.fixedEyeMeters != null) "BENCH_FIXED" else fused.state.name

            // 3. Compute exact Robert Kooima 1:1 physical-window off-axis projection (orthoscopic, z = 0 locked).
            val matrices = KooimaProjection.computePhysicalWindow(
                physicalScreenWidthMeters = screenSpec.widthMeters,
                physicalScreenHeightMeters = screenSpec.heightMeters,
                eyePhysicalMeters = activeEyeMeters
            )

            // 4. Apply exact asymmetric frustum + screen-aligned camera model matrix (NO LookAt!).
            camera.setCustomProjection(matrices.projectionMatrix, matrices.near, matrices.far)
            camera.setModelMatrix(matrices.cameraModelMatrix)

            if (trackerController.traceRecorder.isRecording()) {
                val p = matrices.projectionMatrix
                val vp = view.viewport
                trackerController.recordRenderedOpticalFrame(
                    renderTimestampNanos = nowNanos,
                    eyeScreenMeters = activeEyeMeters,
                    stateName = activeStateName,
                    benchMode = benchActive,
                    eyeMode = preset.wireTag,
                    viewportWidthPx = vp.width,
                    viewportHeightPx = vp.height,
                    projDiag = floatArrayOf(
                        p[0].toFloat(),
                        p[5].toFloat(),
                        p[8].toFloat(),
                        p[9].toFloat()
                    )
                )
            }

            // 4b. Telemetry v2 (Issue #6): latency stages, screen-space probe jitter, frame pacing.
            recordQualityTelemetry(frameTimeNanos, nowNanos, matrices, fused)

            // 5. Render frame with strictly monotonic timestamp for Filament.
            val safeBeginFrameNanos = frameGate.monotonicBeginFrameNanos(frameTimeNanos)
            if (renderer.beginFrame(sc, safeBeginFrameNanos)) {
                renderer.render(view)
                renderer.endFrame()
            }
        } finally {
            Trace.endSection()
        }
    }

    // --- Telemetry v2 (Issue #6 item 3) -------------------------------------------------------
    private val monoToBootClock = MonoToBootClock()
    private val probePx = FloatArray(4)
    private var lastVsyncMonoNanos = 0L
    private var cachedRefreshHz = 60f
    private var refreshPollCountdown = 0

    private fun recordQualityTelemetry(
        frameTimeNanos: Long,
        renderBootNanos: Long,
        matrices: KooimaProjection.OffAxisCameraMatrices,
        fused: HeadPoseFusion.FusedEyeState
    ) {
        // Choreographer frameTimeNanos is CLOCK_MONOTONIC; the tracker runs on CLOCK_BOOTTIME.
        val bootBefore = SystemClock.elapsedRealtimeNanos()
        val mono = System.nanoTime()
        val bootAfter = SystemClock.elapsedRealtimeNanos()
        monoToBootClock.observe(bootBefore, mono, bootAfter)

        // Refresh rate is polled in doFrame() before eye sampling; reuse the cached value here.
        val vsyncNanos = FramePacing.vsyncPeriodNanos(cachedRefreshHz)
        val intervalNanos = if (lastVsyncMonoNanos != 0L) frameTimeNanos - lastVsyncMonoNanos else 0L
        lastVsyncMonoNanos = frameTimeNanos
        // Present estimate = vsync timestamp + 2 vsync periods (typical GPU + compositor latch).
        val presentBoot = monoToBootClock.monoToBoot(frameTimeNanos + 2L * vsyncNanos)

        val vp = view.viewport
        ScreenProbe.projectToPixels(matrices, QualityTelemetry.PROBE_MID_Z, vp.width, vp.height, probePx, 0)
        ScreenProbe.projectToPixels(matrices, QualityTelemetry.PROBE_BACK_Z, vp.width, vp.height, probePx, 2)

        val sample = trackerController.telemetry.quality.onFrame(
            renderBootNanos = renderBootNanos,
            presentBootNanos = presentBoot,
            frameIntervalNanos = intervalNanos,
            displayRefreshHz = cachedRefreshHz,
            probeMidX = probePx[0],
            probeMidY = probePx[1],
            probeBackX = probePx[2],
            probeBackY = probePx[3],
            tracking = fused.state == HeadPoseFusion.TrackingState.TRACKING,
            stateName = fused.state.name,
            predictionHorizonMs = fused.predictionHorizonMs
        )
        val recorder = trackerController.traceRecorder
        if (recorder.isRecording()) recorder.recordFrameTelemetry(sample)
    }
}
