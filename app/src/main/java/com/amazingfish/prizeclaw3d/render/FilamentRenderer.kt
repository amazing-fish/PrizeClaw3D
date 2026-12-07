package com.amazingfish.prizeclaw3d.render

import android.content.Context
import android.os.SystemClock
import android.view.Choreographer
import android.view.Surface
import android.view.SurfaceView
import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.tracking.AndroidDeviceCalibration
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
import com.google.android.filament.View
import com.google.android.filament.Viewport
import com.google.android.filament.android.DisplayHelper
import com.google.android.filament.android.UiHelper

/**
 * 60fps Filament renderer configured with Linear lighting, ACES Filmic tone mapping,
 * and per-frame Robert Kooima asymmetric off-axis projection driven by [HeadTrackerController].
 */
class FilamentRenderer(
    private val context: Context,
    private val surfaceView: SurfaceView,
    private val trackerController: HeadTrackerController,
    private val onScreenSpecUpdated: (ScreenPhysicalSpec) -> Unit
) : Choreographer.FrameCallback {

    companion object {
        init {
            Filament.init()
        }
    }

    private val choreographer = Choreographer.getInstance()
    private val displayHelper = DisplayHelper(context)
    private val uiHelper = UiHelper(UiHelper.ContextErrorPolicy.DONT_CHECK)

    private lateinit var engine: Engine
    private lateinit var renderer: Renderer
    private lateinit var scene: Scene
    private lateinit var view: View
    private lateinit var camera: Camera
    private lateinit var colorGrading: ColorGrading
    private lateinit var grayboxScene: GrayboxOpticalScene

    private var cameraEntity: Int = 0
    private var swapChain: SwapChain? = null
    private var isRunning = false
    private var startTimeNanos = 0L

    @Volatile
    var screenSpec: ScreenPhysicalSpec = AndroidDeviceCalibration.readScreenSpec(context, 0, 0)
        private set

    @Volatile
    private var overrideScreenWidthMm: Float? = null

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
            .toneMapper(com.google.android.filament.ToneMapper.ACES())
            .build(engine)

        view.scene = scene
        view.camera = camera
        view.colorGrading = colorGrading
        view.antiAliasing = View.AntiAliasing.FXAA
        view.dithering = View.Dithering.TEMPORAL
        view.setShadowingEnabled(true)

        // Warm cream clear color matching bezel fallback.
        renderer.clearOptions = renderer.clearOptions.apply {
            clear = true
            clearColor = floatArrayOf(0.12f, 0.10f, 0.09f, 1.0f)
        }

        grayboxScene = GrayboxOpticalScene(engine, scene, context.assets)
        grayboxScene.initMaterialsAndLighting()

        uiHelper.renderCallback = object : UiHelper.RendererCallback {
            override fun onNativeWindowChanged(surface: Surface) {
                swapChain?.let { engine.destroySwapChain(it) }
                swapChain = engine.createSwapChain(surface)
                displayHelper.attach(renderer, surfaceView.display)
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
        grayboxScene.rebuildForAperture(
            virtualWidth = aperture.width.toFloat(),
            virtualHeight = aperture.height.toFloat()
        )
        onScreenSpecUpdated(spec)
    }

    fun resume() {
        if (isRunning) return
        isRunning = true
        if (startTimeNanos == 0L) startTimeNanos = SystemClock.elapsedRealtimeNanos()
        choreographer.postFrameCallback(this)
    }

    fun pause() {
        isRunning = false
        choreographer.removeFrameCallback(this)
    }

    fun destroy() {
        pause()
        uiHelper.detach()
        grayboxScene.destroy()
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
        choreographer.postFrameCallback(this)

        val sc = swapChain ?: return
        val nowNanos = SystemClock.elapsedRealtimeNanos()
        val elapsedSec = ((nowNanos - startTimeNanos) * 1e-9).toFloat()

        // 1. Sample 1-Euro + gyro-predicted physical 3D eye coordinate (meters, screen center).
        val fused = trackerController.sampleEyeForRender(nowNanos)

        // 2. Compute exact Robert Kooima generalized off-axis projection & view matrices.
        val matrices = KooimaProjection.computeFromPhysicalEye(
            physicalScreenWidthMeters = screenSpec.widthMeters,
            physicalScreenHeightMeters = screenSpec.heightMeters,
            eyePhysicalMeters = fused.eyeScreenMeters,
            nearVirtual = 0.05,
            farVirtual = 25.0
        )

        // 3. Apply exact asymmetric frustum + screen-aligned camera model matrix (NO LookAt!).
        camera.setCustomProjection(matrices.projectionMatrix, matrices.near, matrices.far)
        camera.setModelMatrix(matrices.cameraModelMatrix)

        // 4. Update subtle claw proxy idle pendulum animation.
        grayboxScene.updateIdleAnimation(elapsedSec)

        // 5. Render frame.
        if (renderer.beginFrame(sc, frameTimeNanos)) {
            renderer.render(view)
            renderer.endFrame()
        }
    }
}
