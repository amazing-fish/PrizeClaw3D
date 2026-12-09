package com.amazingfish.prizeclaw3d.tracking

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Paint
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.TotalCaptureResult
import android.os.Build
import android.os.SystemClock
import android.os.Trace
import android.util.Log
import android.util.Range
import android.util.Size
import androidx.annotation.OptIn
import androidx.camera.camera2.interop.Camera2Interop
import androidx.camera.camera2.interop.ExperimentalCamera2Interop
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.OpticalTelemetry
import com.google.mediapipe.framework.image.BitmapImageBuilder
import com.google.mediapipe.framework.image.MPImage
import com.google.mediapipe.tasks.core.BaseOptions
import com.google.mediapipe.tasks.core.Delegate
import com.google.mediapipe.tasks.vision.core.ImageProcessingOptions
import com.google.mediapipe.tasks.vision.core.RunningMode
import com.google.mediapipe.tasks.vision.facelandmarker.FaceLandmarker
import com.google.mediapipe.tasks.vision.facelandmarker.FaceLandmarkerResult
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.roundToInt

/**
 * Decoupled 480x640 front-camera pipeline backed by CameraX + Camera2Interop and
 * MediaPipe Face Landmarker (Iris + Cranial anchors + Eyelids + Facial Transformation Matrix).
 *
 * Key v0.5.0 upgrades:
 *  - Ping-pong double-buffered upright Bitmaps + atomic `inFlight` gate (150ms watchdog)
 *    eliminating async `detectAsync` Bitmap read/write races and inference queue oscillation.
 *  - Passes both `CLOCK_BOOTTIME` (`elapsedRealtimeNanos`) and `CLOCK_MONOTONIC` (`System.nanoTime`)
 *    into [ClockDomainCalibrator] for zero-transport-bias hardware exposure midpoint alignment.
 *  - Extracts mid-bridge (#197) and eyelid blink landmarks (#159/#145, #386/#374) so
 *    [EyePositionSolver.solveWithCranialPnP] locks onto rigid facial bone immune to eye saccades.
 */
class FrontCameraTracker(
    private val context: Context,
    private val fusion: HeadPoseFusion,
    private val gyroRingBuffer: GyroRingBuffer,
    private val rawGyroRingBuffer: RawGyroRingBuffer,
    private val telemetry: OpticalTelemetry,
    private val traceRecorder: TrackingTraceRecorder? = null,
    private val vioCalibrationStore: VioCalibrationStore = SharedPreferencesVioCalibrationStore(context)
) {
    enum class PreferredDelegate(val label: String) {
        GPU("GPU"),
        CPU("CPU");

        fun next(): PreferredDelegate = if (this == GPU) CPU else GPU

        companion object {
            fun fromPersisted(raw: String?): PreferredDelegate = when (raw) {
                CPU.name -> CPU
                else -> GPU
            }
        }
    }

    companion object {
        private const val TAG = "FrontCameraTracker"
        private const val MODEL_ASSET_PATH = "face_landmarker.task"
        private const val IN_FLIGHT_WATCHDOG_NANOS = 400_000_000L
        // Sensor-native landscape dimensions so CameraX picks 640x480 instead of 960x720 (Issue #15).
        private val TARGET_ANALYSIS_SIZE = Size(640, 480)
        private const val MAX_UPRIGHT_LONG_EDGE_PX = 320
    }

    private data class CaptureExposureMeta(
        val exposureTimeNanos: Long,
        val captureCompletedBootNanos: Long,
        val cropRegion: SensorCropRect? = null,
        val zoomRatio: Float = 1.0f
    )

    private data class PendingFrameMeta(
        val exposureMidpointBootNanos: Long,
        val arrivalBootNanos: Long,
        val analyzeStartBootNanos: Long,
        val submitBootNanos: Long,
        val sensorHwTimestampNanos: Long,
        val exposureTimeNanos: Long,
        val intrinsics: CameraIntrinsics
    )

    private var cameraProvider: ProcessCameraProvider? = null
    private var faceLandmarker: FaceLandmarker? = null
    private var cameraExecutor: ExecutorService? = null
    @Volatile
    private var preferredDelegate: PreferredDelegate = PreferredDelegate.GPU
    @Volatile
    private var activeDelegateName: String = "NONE"

    @Volatile
    private var hardwareProfile: AndroidDeviceCalibration.FrontCameraHardwareProfile? = null

    @Volatile
    private var activeScreenSpec: ScreenPhysicalSpec? = null

    @Volatile
    private var cameraOffsetOverrideMeters: Vec3? = null

    private val isRunning = AtomicBoolean(false)
    private val inFlight = AtomicBoolean(false)
    @Volatile
    private var inFlightStartedBootNanos = 0L

    private val pendingMeta = ConcurrentHashMap<Long, PendingFrameMeta>()
    private val exposureBySensorTs = ConcurrentHashMap<Long, CaptureExposureMeta>()
    @Volatile
    private var lastKnownExposureNanos: Long = 10_000_000L
    @Volatile
    private var lastKnownCropRegion: SensorCropRect? = null
    @Volatile
    private var lastKnownZoomRatio: Float = 1.0f
    private val cameraClockCalibrator = ClockDomainCalibrator()
    private val faceCalibrator = UserFaceCalibrator()
    private val vioSelfCalibrator = VioCameraSelfCalibrator()
    private val vioStateLock = Any()
    @Volatile
    private var activeVioHardwareKey: String? = null
    private var lastPersistedKf: Float = Float.NaN
    private var lastPersistedLagMs: Float = Float.NaN
    private var lastFaceCalKf: Float = 1.0f
    private var lastSubmittedTimestampMs = 0L
    private var lastAdjustedExposureBootNanos = 0L

    // Reused RGBA buffers + ping-pong upright Bitmaps on the camera executor (zero GC & zero race).
    private var reusableRawBitmap: Bitmap? = null
    private val reusableUprightBitmaps = arrayOfNulls<Bitmap>(2)
    private val reusableUprightCanvases = arrayOfNulls<android.graphics.Canvas>(2)
    private var uprightSlot = 0
    private var reusableTightRgba: java.nio.ByteBuffer? = null
    private var reusableRowTmp: ByteArray? = null
    private val rotationMatrix = android.graphics.Matrix()
    private val uprightDrawPaint = Paint(Paint.FILTER_BITMAP_FLAG)

    fun setCameraOffsetMeters(offsetMeters: Vec3) {
        cameraOffsetOverrideMeters = offsetMeters
    }

    fun isFaceCalibrated(): Boolean = faceCalibrator.isCalibrated()

    fun vioSelfCalSnapshot(): VioCameraSelfCalibrator.Snapshot = vioSelfCalibrator.snapshot()

    fun preferredDelegate(): PreferredDelegate = preferredDelegate

    fun setPreferredDelegate(pref: PreferredDelegate) {
        if (preferredDelegate == pref) return
        preferredDelegate = pref
        if (!isRunning.get()) return
        val exec = cameraExecutor ?: return
        exec.execute {
            if (!isRunning.get()) return@execute
            try {
                faceLandmarker?.close()
            } catch (e: Exception) {
                Log.w(TAG, "Error closing FaceLandmarker during delegate switch", e)
            }
            faceLandmarker = null
            pendingMeta.clear()
            inFlight.set(false)
            initFaceLandmarker()
        }
    }

    /** Runtime camera facts for the telemetry device header (Issue #6 quality loop). */
    data class CameraRuntimeInfo(
        val cameraId: String,
        val cameraOffsetMeters: Vec3,
        val cameraOffsetSource: String,
        val aeTargetFpsRanges: List<String>,
        val requestedAnalysisSize: String,
        val actualAnalysisSize: String,
        val delegate: String,
        /** AE target fps range requested by [AeFpsRangePicker] ("default" = HAL default). */
        val aeSelectedRange: String = "default",
        val activeArraySize: String = "n/a",
        val physicalSizeMm: String = "n/a",
        val focalLengthMm: Float = Float.NaN,
        val zoomRatioRange: String = "n/a",
        val timestampSource: String = "n/a",
        val cropRegion: String = "n/a",
        val zoomRatio: Float = 1.0f,
        val vioKfx: Float = 1.0f,
        val vioKfy: Float = 1.0f,
        val vioLagMs: Float = 0.0f,
        val vioSamples: Int = 0,
        val vioSource: String = "NOMINAL"
    )

    @Volatile
    private var actualAnalysisSize: String = "pending"

    @Volatile
    private var aeSelectedRange: String = "default"

    fun runtimeInfo(): CameraRuntimeInfo {
        val profile = hardwareProfile
        val override = cameraOffsetOverrideMeters
        val vioSnap = vioSelfCalibrator.snapshot()
        return CameraRuntimeInfo(
            cameraId = profile?.cameraId ?: "n/a",
            cameraOffsetMeters = override ?: profile?.cameraOffsetFromScreenCenterMeters ?: Vec3.ZERO,
            cameraOffsetSource = when {
                override != null -> "override"
                profile == null -> "none"
                profile.cameraOffsetFromLensPose -> "lens_pose"
                else -> "fallback"
            },
            aeTargetFpsRanges = profile?.aeTargetFpsRanges ?: emptyList(),
            requestedAnalysisSize = "${TARGET_ANALYSIS_SIZE.width}x${TARGET_ANALYSIS_SIZE.height}",
            actualAnalysisSize = actualAnalysisSize,
            delegate = activeDelegateName,
            aeSelectedRange = aeSelectedRange,
            activeArraySize = profile?.let { "${it.activeArrayWidth}x${it.activeArrayHeight}" } ?: "n/a",
            physicalSizeMm = profile?.let { String.format(java.util.Locale.US, "%.2fx%.2f", it.sensorWidthMm, it.sensorHeightMm) } ?: "n/a",
            focalLengthMm = profile?.focalLengthMm ?: Float.NaN,
            zoomRatioRange = profile?.zoomRatioRange ?: "n/a",
            timestampSource = profile?.timestampSource ?: "n/a",
            cropRegion = lastKnownCropRegion?.toCompactString() ?: "n/a",
            zoomRatio = lastKnownZoomRatio,
            vioKfx = vioSnap.kfx,
            vioKfy = vioSnap.kfy,
            vioLagMs = vioSnap.lagOffsetMs,
            vioSamples = vioSnap.sampleCount,
            vioSource = vioSnap.source.name
        )
    }

    fun start(
        lifecycleOwner: LifecycleOwner,
        screenSpec: ScreenPhysicalSpec
    ) {
        activeScreenSpec = screenSpec
        if (!isRunning.compareAndSet(false, true)) return

        inFlight.set(false)
        inFlightStartedBootNanos = 0L
        cameraClockCalibrator.reset()
        lastAdjustedExposureBootNanos = 0L
        lastKnownCropRegion = null
        lastKnownZoomRatio = 1.0f
        exposureBySensorTs.clear()
        val profile = AndroidDeviceCalibration.readFrontCameraProfile(context, screenSpec)
        hardwareProfile = profile
        synchronized(vioStateLock) {
            vioSelfCalibrator.reset()
            faceCalibrator.reset()
            val hwKey = profile?.let { VioCalibrationKey.fromProfile(it) }
            activeVioHardwareKey = hwKey
            val k = profile?.lensIntrinsic5
            if (k != null && k.size >= 4 && k[0] > 10f && k[1] > 10f) {
                vioSelfCalibrator.markFactoryCalibrated()
            }
            val saved = hwKey?.let { vioCalibrationStore.load(it) }
            if (saved != null) {
                vioSelfCalibrator.seedFromPrior(
                    kf = saved.kf,
                    lagOffsetMs = saved.lagOffsetMs,
                    fromPersistedStore = true
                )
                lastPersistedKf = saved.kf
                lastPersistedLagMs = saved.lagOffsetMs
            } else {
                lastPersistedKf = Float.NaN
                lastPersistedLagMs = Float.NaN
            }
            lastFaceCalKf = vioSelfCalibrator.snapshot().kfx
        }
        cameraExecutor = Executors.newSingleThreadExecutor { r ->
            Thread({
                android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_DISPLAY)
                r.run()
            }, "PrizeClaw-CamTrack")
        }

        cameraExecutor?.execute {
            initFaceLandmarker()
        }

        val cameraProviderFuture = ProcessCameraProvider.getInstance(context)
        cameraProviderFuture.addListener({
            if (!isRunning.get()) return@addListener
            try {
                val provider = cameraProviderFuture.get()
                cameraProvider = provider
                bindCameraUseCase(lifecycleOwner, provider)
            } catch (e: Exception) {
                Log.e(TAG, "Failed to bind CameraX front camera", e)
            }
        }, ContextCompat.getMainExecutor(context))
    }

    fun stop() {
        if (!isRunning.compareAndSet(true, false)) return
        inFlight.set(false)
        try {
            cameraProvider?.unbindAll()
        } catch (e: Exception) {
            Log.w(TAG, "Error unbinding CameraX", e)
        }
        cameraProvider = null
        pendingMeta.clear()
        exposureBySensorTs.clear()

        val exec = cameraExecutor
        cameraExecutor = null
        exec?.execute {
            try {
                faceLandmarker?.close()
            } catch (e: Exception) {
                Log.w(TAG, "Error closing FaceLandmarker", e)
            }
            faceLandmarker = null
            reusableRawBitmap?.recycle()
            reusableRawBitmap = null
            for (i in reusableUprightBitmaps.indices) {
                reusableUprightBitmaps[i]?.recycle()
                reusableUprightBitmaps[i] = null
                reusableUprightCanvases[i] = null
            }
            reusableTightRgba = null
            reusableRowTmp = null
        }
        exec?.shutdown()
    }

    private fun initFaceLandmarker() {
        val delegates = if (preferredDelegate == PreferredDelegate.CPU) {
            listOf(Delegate.CPU to "CPU", Delegate.GPU to "GPU")
        } else {
            listOf(Delegate.GPU to "GPU", Delegate.CPU to "CPU")
        }
        for ((delegate, label) in delegates) {
            try {
                val baseOptions = BaseOptions.builder()
                    .setDelegate(delegate)
                    .setModelAssetPath(MODEL_ASSET_PATH)
                    .build()

                val options = FaceLandmarker.FaceLandmarkerOptions.builder()
                    .setBaseOptions(baseOptions)
                    .setRunningMode(RunningMode.LIVE_STREAM)
                    .setNumFaces(1)
                    .setMinFaceDetectionConfidence(0.45f)
                    .setMinFacePresenceConfidence(0.50f)
                    .setMinTrackingConfidence(0.50f)
                    .setOutputFaceBlendshapes(false)
                    .setOutputFacialTransformationMatrixes(true)
                    .setResultListener(::onLandmarkerResult)
                    .setErrorListener { err ->
                        inFlight.set(false)
                        Log.w(TAG, "MediaPipe FaceLandmarker error ($label): ${err.message}")
                    }
                    .build()

                faceLandmarker = FaceLandmarker.createFromOptions(context, options)
                activeDelegateName = label
                Log.i(TAG, "MediaPipe FaceLandmarker initialized on $label delegate")
                return
            } catch (e: Throwable) {
                Log.w(TAG, "Failed to initialize FaceLandmarker on $label delegate, trying fallback", e)
            }
        }
        activeDelegateName = "FAILED"
    }

    @OptIn(ExperimentalCamera2Interop::class)
    private fun bindCameraUseCase(
        lifecycleOwner: LifecycleOwner,
        provider: ProcessCameraProvider
    ) {
        val resolutionSelector = ResolutionSelector.Builder()
            .setResolutionStrategy(
                ResolutionStrategy(
                    TARGET_ANALYSIS_SIZE,
                    ResolutionStrategy.FALLBACK_RULE_CLOSEST_LOWER_THEN_HIGHER
                )
            )
            .build()

        val analysisBuilder = ImageAnalysis.Builder()
            .setResolutionSelector(resolutionSelector)
            .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
            .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)

        val interop = Camera2Interop.Extender(analysisBuilder)
        // Issue #7: lock AE to >= 30 fps so dim indoor light cannot stretch exposure to ~66 ms
        // (which adds both frame-interval and exposure-midpoint latency to head tracking).
        val aeRange = AeFpsRangePicker.pick(hardwareProfile?.aeTargetFpsRanges ?: emptyList())
        if (aeRange != null) {
            interop.setCaptureRequestOption(
                CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE,
                Range(aeRange.lower, aeRange.upper)
            )
            aeSelectedRange = aeRange.toString()
        } else {
            aeSelectedRange = "default"
        }
        interop.setSessionCaptureCallback(
            object : CameraCaptureSession.CaptureCallback() {
                override fun onCaptureCompleted(
                    session: CameraCaptureSession,
                    request: CaptureRequest,
                    result: TotalCaptureResult
                ) {
                    val sensorTs = result.get(CaptureResult.SENSOR_TIMESTAMP) ?: return
                    val exposureNs = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: 0L
                    if (exposureNs in 100_000L..120_000_000L) {
                        lastKnownExposureNanos = exposureNs
                    }
                    val cropRect = result.get(CaptureResult.SCALER_CROP_REGION)?.let {
                        SensorCropRect(it.left, it.top, it.right, it.bottom)
                    }
                    if (cropRect != null) {
                        lastKnownCropRegion = cropRect
                    }
                    val zoomRatio = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                        result.get(CaptureResult.CONTROL_ZOOM_RATIO) ?: 1.0f
                    } else {
                        1.0f
                    }
                    if (zoomRatio.isFinite() && zoomRatio > 0f) {
                        lastKnownZoomRatio = zoomRatio
                    }
                    val bootNow = SystemClock.elapsedRealtimeNanos()
                    if (exposureBySensorTs.size > 24) {
                        exposureBySensorTs.clear()
                    }
                    exposureBySensorTs[sensorTs] = CaptureExposureMeta(
                        exposureTimeNanos = exposureNs,
                        captureCompletedBootNanos = bootNow,
                        cropRegion = cropRect,
                        zoomRatio = zoomRatio
                    )
                }
            }
        )

        val analysis = analysisBuilder.build()

        val executor = cameraExecutor ?: return
        analysis.setAnalyzer(executor) { imageProxy ->
            analyzeFrame(imageProxy)
        }

        provider.unbindAll()
        provider.bindToLifecycle(
            lifecycleOwner,
            CameraSelector.DEFAULT_FRONT_CAMERA,
            analysis
        )
    }

    private fun copyRgbaPlaneToBitmap(imageProxy: ImageProxy): Bitmap {
        val width = imageProxy.width
        val height = imageProxy.height
        val plane = imageProxy.planes[0]
        val buffer = plane.buffer
        val rowStride = plane.rowStride
        val rowBytes = width * 4

        var rawBmp = reusableRawBitmap
        if (rawBmp == null || rawBmp.width != width || rawBmp.height != height) {
            rawBmp?.recycle()
            rawBmp = Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888)
            reusableRawBitmap = rawBmp
        }

        buffer.rewind()
        if (rowStride == rowBytes) {
            rawBmp.copyPixelsFromBuffer(buffer)
        } else {
            val totalBytes = rowBytes * height
            var tight = reusableTightRgba
            if (tight == null || tight.capacity() != totalBytes) {
                tight = java.nio.ByteBuffer.allocateDirect(totalBytes)
                reusableTightRgba = tight
            }
            var rowTmp = reusableRowTmp
            if (rowTmp == null || rowTmp.size != rowBytes) {
                rowTmp = ByteArray(rowBytes)
                reusableRowTmp = rowTmp
            }
            tight.clear()
            for (y in 0 until height) {
                buffer.position(y * rowStride)
                buffer.get(rowTmp, 0, rowBytes)
                tight.put(rowTmp, 0, rowBytes)
            }
            tight.flip()
            rawBmp.copyPixelsFromBuffer(tight)
        }
        return rawBmp
    }

    private fun rotateBitmapUprightPingPong(rawBmp: Bitmap, rotationDegrees: Int): Bitmap {
        val normRot = ((rotationDegrees % 360) + 360) % 360
        val rawW = rawBmp.width
        val rawH = rawBmp.height
        val baseUprightW = if (normRot == 90 || normRot == 270) rawH else rawW
        val baseUprightH = if (normRot == 90 || normRot == 270) rawW else rawH
        val longEdge = maxOf(baseUprightW, baseUprightH)
        val downscale = if (longEdge > MAX_UPRIGHT_LONG_EDGE_PX) {
            MAX_UPRIGHT_LONG_EDGE_PX.toFloat() / longEdge.toFloat()
        } else {
            1.0f
        }
        val uprightW = (baseUprightW * downscale).roundToInt().coerceAtLeast(1)
        val uprightH = (baseUprightH * downscale).roundToInt().coerceAtLeast(1)

        val slot = uprightSlot
        uprightSlot = 1 - slot

        var dst = reusableUprightBitmaps[slot]
        var canvas = reusableUprightCanvases[slot]
        if (dst == null || dst.width != uprightW || dst.height != uprightH || canvas == null) {
            dst?.recycle()
            dst = Bitmap.createBitmap(uprightW, uprightH, Bitmap.Config.ARGB_8888)
            canvas = android.graphics.Canvas(dst)
            reusableUprightBitmaps[slot] = dst
            reusableUprightCanvases[slot] = canvas
        }

        rotationMatrix.reset()
        if (normRot != 0) {
            rotationMatrix.postTranslate(-rawW * 0.5f, -rawH * 0.5f)
            rotationMatrix.postRotate(normRot.toFloat())
            rotationMatrix.postTranslate(baseUprightW * 0.5f, baseUprightH * 0.5f)
        }
        if (uprightW != baseUprightW || uprightH != baseUprightH) {
            rotationMatrix.postScale(
                uprightW.toFloat() / baseUprightW.toFloat(),
                uprightH.toFloat() / baseUprightH.toFloat()
            )
        }
        canvas.drawBitmap(rawBmp, rotationMatrix, uprightDrawPaint)
        return dst
    }

    @Volatile
    var mirrorHorizontalX: Boolean = false

    @Volatile
    var lastRawSolvedDepthMeters: Float = Float.NaN
        private set

    @Volatile
    var lastDepthClamped: Boolean = false
        private set

    private fun analyzeFrame(imageProxy: ImageProxy) {
        try {
            val landmarker = faceLandmarker ?: return
            if (!isRunning.get()) return

            val arrivalBootNanos = SystemClock.elapsedRealtimeNanos()
            val arrivalMonoNanos = System.nanoTime()

            // Gate overlapping async MediaPipe submissions so queue buildup never causes latency oscillation.
            if (inFlight.get() && (arrivalBootNanos - inFlightStartedBootNanos) < IN_FLIGHT_WATCHDOG_NANOS) {
                return
            }

            val width = imageProxy.width
            val height = imageProxy.height
            val rotationDegrees = imageProxy.imageInfo.rotationDegrees
            val sensorHwTs = imageProxy.imageInfo.timestamp

            val expMeta = exposureBySensorTs.remove(sensorHwTs)
            val exposureNs = expMeta?.exposureTimeNanos?.takeIf { it > 0L } ?: lastKnownExposureNanos
            val calibAnchorBoot = expMeta?.captureCompletedBootNanos ?: arrivalBootNanos
            val exposureMidpointBootNanos = cameraClockCalibrator.calibrateCameraExposureMidpoint(
                sensorTimestampNanos = sensorHwTs,
                exposureTimeNanos = exposureNs,
                arrivalBootNanos = minOf(arrivalBootNanos, calibAnchorBoot),
                arrivalMonoNanos = arrivalMonoNanos
            )

            val timestampMs = maxOf(SystemClock.uptimeMillis(), lastSubmittedTimestampMs + 1L)
            lastSubmittedTimestampMs = timestampMs

            // Copy RGBA plane safely and render into dedicated ping-pong upright Bitmap slot.
            val rawBmp: Bitmap
            Trace.beginSection("CamCopy")
            try {
                rawBmp = copyRgbaPlaneToBitmap(imageProxy)
            } finally {
                Trace.endSection()
            }
            val uprightBmp: Bitmap
            Trace.beginSection("CamRotate")
            try {
                uprightBmp = rotateBitmapUprightPingPong(rawBmp, rotationDegrees)
            } finally {
                Trace.endSection()
            }
            actualAnalysisSize = "${width}x${height}@${rotationDegrees}->${uprightBmp.width}x${uprightBmp.height}"

            val cropRect = expMeta?.cropRegion ?: lastKnownCropRegion
            val zoomRatio = expMeta?.zoomRatio ?: lastKnownZoomRatio
            val profile = hardwareProfile
            val rawIntrinsics = if (profile != null) {
                DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
                    activeArrayWidth = profile.activeArrayWidth,
                    activeArrayHeight = profile.activeArrayHeight,
                    lensIntrinsic5 = profile.lensIntrinsic5,
                    focalLengthMm = profile.focalLengthMm,
                    sensorWidthMm = profile.sensorWidthMm,
                    sensorHeightMm = profile.sensorHeightMm,
                    bufferWidthPx = width,
                    bufferHeightPx = height,
                    rotationDegrees = rotationDegrees,
                    cropRegion = cropRect,
                    zoomRatio = zoomRatio
                )
            } else {
                val approxF = uprightBmp.width * 0.90f
                CameraIntrinsics(
                    fx = approxF,
                    fy = approxF,
                    cx = uprightBmp.width * 0.5f,
                    cy = uprightBmp.height * 0.5f,
                    imageWidthPx = uprightBmp.width,
                    imageHeightPx = uprightBmp.height,
                    calibratedFromLensIntrinsic = false
                )
            }
            val intrinsics = DeviceCalibrationMath.scaleIntrinsics(
                src = rawIntrinsics,
                newWidthPx = uprightBmp.width,
                newHeightPx = uprightBmp.height
            )

            traceRecorder?.let { rec ->
                if (rec.isRecording()) {
                    val spec = activeScreenSpec
                    val camOff = cameraOffsetOverrideMeters
                        ?: hardwareProfile?.cameraOffsetFromScreenCenterMeters
                        ?: Vec3.ZERO
                    rec.updateMetaIfMissing(
                        TrackingTraceCodec.TraceMeta(
                            version = "1.1.3",
                            screenWidthMeters = spec?.widthMeters ?: 0.068,
                            screenHeightMeters = spec?.heightMeters ?: 0.150,
                            intrinsics = intrinsics,
                            cameraOffsetMeters = camOff,
                            imageHorizontallyMirrored = mirrorHorizontalX
                        )
                    )
                }
            }

            val mpImage: MPImage = BitmapImageBuilder(uprightBmp).build()
            val procOptions = ImageProcessingOptions.builder()
                .setRotationDegrees(0)
                .build()

            val submitBootNanos = SystemClock.elapsedRealtimeNanos()
            if (pendingMeta.size > 8) {
                pendingMeta.clear()
            }
            pendingMeta[timestampMs] = PendingFrameMeta(
                exposureMidpointBootNanos = exposureMidpointBootNanos,
                arrivalBootNanos = arrivalBootNanos,
                analyzeStartBootNanos = arrivalBootNanos,
                submitBootNanos = submitBootNanos,
                sensorHwTimestampNanos = sensorHwTs,
                exposureTimeNanos = exposureNs,
                intrinsics = intrinsics
            )

            inFlightStartedBootNanos = submitBootNanos
            inFlight.set(true)
            Trace.beginSection("CamDetectAsync")
            try {
                landmarker.detectAsync(mpImage, procOptions, timestampMs)
            } finally {
                Trace.endSection()
            }
        } catch (e: Exception) {
            inFlight.set(false)
            Log.w(TAG, "Frame analysis exception", e)
        } finally {
            imageProxy.close()
        }
    }

    private fun onLandmarkerResult(result: FaceLandmarkerResult, @Suppress("UNUSED_PARAMETER") input: MPImage) {
        inFlight.set(false)
        val meta = pendingMeta.remove(result.timestampMs()) ?: return
        val resultBootNanos = SystemClock.elapsedRealtimeNanos()
        telemetry.quality.onCameraPipelineStages(
            exposureMidpointBootNanos = meta.exposureMidpointBootNanos,
            analyzeStartBootNanos = meta.analyzeStartBootNanos,
            submitBootNanos = meta.submitBootNanos,
            resultBootNanos = resultBootNanos
        )
        val landmarksList = result.faceLandmarks()

        if (landmarksList.isEmpty() || landmarksList[0].size <= EyePositionSolver.RIGHT_IRIS_CENTER_INDEX) {
            traceRecorder?.recordCamera(
                exposureMidpointBootNanos = meta.exposureMidpointBootNanos,
                arrivalBootNanos = resultBootNanos,
                sensorHwTimestampNanos = meta.sensorHwTimestampNanos,
                exposureTimeNanos = meta.exposureTimeNanos,
                observation = null
            )
            vioSelfCalibrator.onFaceLost()
            fusion.onFaceLost(meta.exposureMidpointBootNanos)
            telemetry.recordTrackingFrame(
                timestampNanos = resultBootNanos,
                usedForeshortening = false,
                calibratedFromLensIntrinsic = meta.intrinsics.calibratedFromLensIntrinsic,
                delegateName = activeDelegateName,
                gyroRateHz = rawGyroRingBuffer.estimatedRateHz(),
                faceCalibrated = faceCalibrator.isCalibrated()
            )
            return
        }

        val lm = landmarksList[0]
        val w = meta.intrinsics.imageWidthPx.toFloat()
        val h = meta.intrinsics.imageHeightPx.toFloat()

        fun lmAt(idx: Int): Landmark2D? {
            if (idx !in lm.indices) return null
            val p = lm[idx]
            return Landmark2D(p.x(), p.y())
        }

        val leftIris = Landmark2D(
            lm[EyePositionSolver.LEFT_IRIS_CENTER_INDEX].x(),
            lm[EyePositionSolver.LEFT_IRIS_CENTER_INDEX].y()
        )
        val rightIris = Landmark2D(
            lm[EyePositionSolver.RIGHT_IRIS_CENTER_INDEX].x(),
            lm[EyePositionSolver.RIGHT_IRIS_CENTER_INDEX].y()
        )

        val leftIrisDiamPx = if (lm.size >= 473) {
            val d1 = hypot(((lm[469].x() - lm[471].x()) * w).toDouble(), ((lm[469].y() - lm[471].y()) * h).toDouble())
            val d2 = hypot(((lm[470].x() - lm[472].x()) * w).toDouble(), ((lm[470].y() - lm[472].y()) * h).toDouble())
            ((d1 + d2) * 0.5).toFloat()
        } else null

        val rightIrisDiamPx = if (lm.size >= 478) {
            val d1 = hypot(((lm[474].x() - lm[476].x()) * w).toDouble(), ((lm[474].y() - lm[476].y()) * h).toDouble())
            val d2 = hypot(((lm[475].x() - lm[477].x()) * w).toDouble(), ((lm[475].y() - lm[477].y()) * h).toDouble())
            ((d1 + d2) * 0.5).toFloat()
        } else null

        val faceMatrix: FloatArray? = result.facialTransformationMatrixes()
            .takeIf { it.isPresent && it.get().isNotEmpty() }
            ?.get()
            ?.get(0)

        val obs = FaceObservation(
            leftIris = leftIris,
            rightIris = rightIris,
            leftIrisDiamPx = leftIrisDiamPx,
            rightIrisDiamPx = rightIrisDiamPx,
            leftOuterCorner = lmAt(FaceObservation.LM_LEFT_OUTER_CORNER),
            leftInnerCorner = lmAt(FaceObservation.LM_LEFT_INNER_CORNER),
            rightInnerCorner = lmAt(FaceObservation.LM_RIGHT_INNER_CORNER),
            rightOuterCorner = lmAt(FaceObservation.LM_RIGHT_OUTER_CORNER),
            nasion = lmAt(FaceObservation.LM_NASION),
            noseBridge = lmAt(FaceObservation.LM_NOSE_BRIDGE),
            glabella = lmAt(FaceObservation.LM_GLABELLA),
            faceTransformColumnMajor4x4 = faceMatrix,
            midBridge = lmAt(FaceObservation.LM_MID_BRIDGE),
            leftUpperLid = lmAt(FaceObservation.LM_LEFT_UPPER_LID),
            leftLowerLid = lmAt(FaceObservation.LM_LEFT_LOWER_LID),
            rightUpperLid = lmAt(FaceObservation.LM_RIGHT_UPPER_LID),
            rightLowerLid = lmAt(FaceObservation.LM_RIGHT_LOWER_LID)
        )

        traceRecorder?.recordCamera(
            exposureMidpointBootNanos = meta.exposureMidpointBootNanos,
            arrivalBootNanos = resultBootNanos,
            sensorHwTimestampNanos = meta.sensorHwTimestampNanos,
            exposureTimeNanos = meta.exposureTimeNanos,
            observation = obs
        )

        val effIntrinsics: CameraIntrinsics
        val adjExpNs: Long
        val vioSnapSnapshot: VioCameraSelfCalibrator.Snapshot
        synchronized(vioStateLock) {
            vioSelfCalibrator.onObservation(
                expBootNanos = meta.exposureMidpointBootNanos,
                rawObs = obs,
                nominalIntrinsics = meta.intrinsics,
                imageHorizontallyMirrored = mirrorHorizontalX,
                rawGyroBuffer = rawGyroRingBuffer
            )
            val vioSnap = vioSelfCalibrator.snapshot()
            vioSnapSnapshot = vioSnap
            if (abs(vioSnap.kfx - lastFaceCalKf) >= 0.04f) {
                faceCalibrator.reset()
                lastFaceCalKf = vioSnap.kfx
            }
            val hwKey = activeVioHardwareKey
            if (hwKey != null && vioSnap.source == VioCameraSelfCalibrator.CalibrationSource.CONVERGED) {
                val kfChanged = lastPersistedKf.isNaN() || abs(vioSnap.kfx - lastPersistedKf) >= 0.01f
                val lagChanged = lastPersistedLagMs.isNaN() || abs(vioSnap.lagOffsetMs - lastPersistedLagMs) >= 5.0f
                if (kfChanged || lagChanged) {
                    vioCalibrationStore.save(
                        hwKey,
                        PersistedVioCalibration(
                            kf = vioSnap.kfx,
                            lagOffsetMs = vioSnap.lagOffsetMs,
                            updatedEpochMs = System.currentTimeMillis()
                        )
                    )
                    lastPersistedKf = vioSnap.kfx
                    lastPersistedLagMs = vioSnap.lagOffsetMs
                }
            }
            effIntrinsics = vioSelfCalibrator.adjustIntrinsics(meta.intrinsics)
            adjExpNs = vioSelfCalibrator.adjustExposureNanos(meta.exposureMidpointBootNanos)
        }
        val effExpNs = if (lastAdjustedExposureBootNanos > 0L && adjExpNs <= lastAdjustedExposureBootNanos) {
            lastAdjustedExposureBootNanos + 1_000_000L
        } else {
            adjExpNs
        }
        lastAdjustedExposureBootNanos = effExpNs

        val camOffset = cameraOffsetOverrideMeters
            ?: hardwareProfile?.cameraOffsetFromScreenCenterMeters
            ?: Vec3.ZERO

        val solved = EyePositionSolver.solveWithCranialPnP(
            intrinsics = effIntrinsics,
            obs = obs,
            calibrator = faceCalibrator,
            cameraOffsetFromScreenMeters = camOffset,
            imageHorizontallyMirrored = mirrorHorizontalX,
            priorDepthMeters = fusion.lastDepthMetersOrNull()
        )

        if (solved != null) {
            lastRawSolvedDepthMeters = solved.rawSolvedDepthMeters
            lastDepthClamped = solved.depthClamped
            val ipdPx = hypot(
                ((obs.rightIris.u - obs.leftIris.u) * w).toDouble(),
                ((obs.rightIris.v - obs.leftIris.v) * h).toDouble()
            ).toFloat()
            traceRecorder?.recordSolve(
                timestampBootNanos = effExpNs,
                rawDepthMeters = solved.rawSolvedDepthMeters,
                clampedDepthMeters = solved.depthMeters,
                depthClamped = solved.depthClamped,
                eyeScreenMeters = solved.eyeScreenMeters,
                vioKf = vioSnapSnapshot.kfx,
                vioSource = vioSnapSnapshot.source.name,
                faceCalibrated = faceCalibrator.isCalibrated(),
                yawDeg = solved.yawDeg,
                pitchDeg = solved.pitchDeg,
                trackingMode = solved.trackingMode.name,
                ipdPx = ipdPx
            )
            val deviceQuatAtExposure = gyroRingBuffer.sampleAt(effExpNs)
            fusion.onCameraEyeSample(
                rawEyeScreenMeters = solved.eyeScreenMeters,
                confidence = solved.confidence,
                frameTimestampNanos = effExpNs,
                deviceQuatAtFrame = deviceQuatAtExposure,
                trackingMode = solved.trackingMode,
                yawDeg = solved.yawDeg,
                rayNoiseScale = solved.rayNoiseScale,
                depthNoiseScale = solved.depthNoiseScale,
                arrivalTimestampNanos = resultBootNanos,
                pitchDeg = solved.pitchDeg
            )
            telemetry.quality.onCameraResult(meta.exposureMidpointBootNanos, resultBootNanos)
            telemetry.recordTrackingFrame(
                timestampNanos = resultBootNanos,
                usedForeshortening = solved.usedForeshorteningCompensation,
                calibratedFromLensIntrinsic = effIntrinsics.calibratedFromLensIntrinsic,
                delegateName = activeDelegateName,
                gyroRateHz = rawGyroRingBuffer.estimatedRateHz(),
                faceCalibrated = faceCalibrator.isCalibrated()
            )
        } else {
            vioSelfCalibrator.onFaceLost()
            fusion.onFaceLost(effExpNs)
        }
    }
}
