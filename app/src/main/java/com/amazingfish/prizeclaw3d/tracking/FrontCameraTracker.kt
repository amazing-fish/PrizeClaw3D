package com.amazingfish.prizeclaw3d.tracking

import android.content.Context
import android.graphics.Bitmap
import android.os.SystemClock
import android.util.Log
import android.util.Size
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
import kotlin.math.hypot

/**
 * Decoupled 480x640 front-camera pipeline backed by CameraX ImageAnalysis and
 * MediaPipe Face Landmarker (with Iris landmarks + facial transformation matrix).
 *
 * Runs strictly off the UI/render thread with STRATEGY_KEEP_ONLY_LATEST and
 * reusable RGBA Bitmap allocation to prevent GC pressure and latency buildup.
 */
class FrontCameraTracker(
    private val context: Context,
    private val fusion: HeadPoseFusion,
    private val gyroRingBuffer: GyroRingBuffer,
    private val telemetry: OpticalTelemetry
) {
    companion object {
        private const val TAG = "FrontCameraTracker"
        private const val MODEL_ASSET_PATH = "face_landmarker.task"
        private val TARGET_ANALYSIS_SIZE = Size(480, 640)
    }

    private data class PendingFrameMeta(
        val frameTimestampNanos: Long,
        val intrinsics: CameraIntrinsics
    )

    private var cameraProvider: ProcessCameraProvider? = null
    private var faceLandmarker: FaceLandmarker? = null
    private var cameraExecutor: ExecutorService? = null
    private var activeDelegateName: String = "NONE"

    @Volatile
    private var hardwareProfile: AndroidDeviceCalibration.FrontCameraHardwareProfile? = null

    @Volatile
    private var cameraOffsetOverrideMeters: Vec3? = null

    private val isRunning = AtomicBoolean(false)
    private val pendingMeta = ConcurrentHashMap<Long, PendingFrameMeta>()
    private var lastSubmittedTimestampMs = 0L

    // Reused RGBA buffers on the single-threaded camera executor (zero per-frame GC).
    private var reusableRawBitmap: Bitmap? = null
    private var reusableUprightBitmap: Bitmap? = null
    private var reusableUprightCanvas: android.graphics.Canvas? = null
    private var reusableTightRgba: java.nio.ByteBuffer? = null
    private var reusableRowTmp: ByteArray? = null
    private val rotationMatrix = android.graphics.Matrix()

    fun setCameraOffsetMeters(offsetMeters: Vec3) {
        cameraOffsetOverrideMeters = offsetMeters
    }

    fun start(
        lifecycleOwner: LifecycleOwner,
        screenSpec: ScreenPhysicalSpec
    ) {
        if (!isRunning.compareAndSet(false, true)) return

        hardwareProfile = AndroidDeviceCalibration.readFrontCameraProfile(context, screenSpec)
        cameraExecutor = Executors.newSingleThreadExecutor { r ->
            Thread(r, "PrizeClaw-CamTrack").apply {
                priority = Thread.NORM_PRIORITY
            }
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
        try {
            cameraProvider?.unbindAll()
        } catch (e: Exception) {
            Log.w(TAG, "Error unbinding CameraX", e)
        }
        cameraProvider = null
        pendingMeta.clear()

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
            reusableUprightBitmap?.recycle()
            reusableUprightBitmap = null
            reusableUprightCanvas = null
            reusableTightRgba = null
            reusableRowTmp = null
        }
        exec?.shutdown()
    }

    private fun initFaceLandmarker() {
        // Try GPU delegate first for low-latency mobile inference, with automatic CPU fallback.
        val delegates = listOf(Delegate.GPU to "GPU", Delegate.CPU to "CPU")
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
                    .setMinFaceDetectionConfidence(0.5f)
                    .setMinFacePresenceConfidence(0.5f)
                    .setMinTrackingConfidence(0.5f)
                    .setOutputFaceBlendshapes(false)
                    .setOutputFacialTransformationMatrixes(true)
                    .setResultListener(::onLandmarkerResult)
                    .setErrorListener { err ->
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

    private fun bindCameraUseCase(
        lifecycleOwner: LifecycleOwner,
        provider: ProcessCameraProvider
    ) {
        val resolutionSelector = ResolutionSelector.Builder()
            .setResolutionStrategy(
                ResolutionStrategy(
                    TARGET_ANALYSIS_SIZE,
                    ResolutionStrategy.FALLBACK_RULE_CLOSEST_HIGHER_THEN_LOWER
                )
            )
            .build()

        val analysis = ImageAnalysis.Builder()
            .setResolutionSelector(resolutionSelector)
            .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
            .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
            .build()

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
            // Strip per-row alignment padding present on Snapdragon/Exynos/Dimensity devices.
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

    private fun rotateBitmapUpright(rawBmp: Bitmap, rotationDegrees: Int): Bitmap {
        val normRot = ((rotationDegrees % 360) + 360) % 360
        if (normRot == 0) return rawBmp

        val rawW = rawBmp.width
        val rawH = rawBmp.height
        val uprightW = if (normRot == 90 || normRot == 270) rawH else rawW
        val uprightH = if (normRot == 90 || normRot == 270) rawW else rawH

        var dst = reusableUprightBitmap
        var canvas = reusableUprightCanvas
        if (dst == null || dst.width != uprightW || dst.height != uprightH || canvas == null) {
            dst?.recycle()
            dst = Bitmap.createBitmap(uprightW, uprightH, Bitmap.Config.ARGB_8888)
            canvas = android.graphics.Canvas(dst)
            reusableUprightBitmap = dst
            reusableUprightCanvas = canvas
        }

        rotationMatrix.reset()
        rotationMatrix.postTranslate(-rawW * 0.5f, -rawH * 0.5f)
        rotationMatrix.postRotate(normRot.toFloat())
        rotationMatrix.postTranslate(uprightW * 0.5f, uprightH * 0.5f)
        canvas.drawBitmap(rawBmp, rotationMatrix, null)
        return dst
    }

    @Volatile
    var mirrorHorizontalX: Boolean = false

    private fun analyzeFrame(imageProxy: ImageProxy) {
        try {
            val landmarker = faceLandmarker ?: return
            if (!isRunning.get()) return

            val width = imageProxy.width
            val height = imageProxy.height
            val rotationDegrees = imageProxy.imageInfo.rotationDegrees

            // Use unified CLOCK_BOOTTIME (elapsedRealtimeNanos) matching IMU and render loop.
            // Using imageProxy.imageInfo.timestamp directly breaks on Xiaomi/Qualcomm devices
            // whose camera HAL reports CLOCK_MONOTONIC (causing camAgeSec to jump by hours!).
            val frameTimestampNanos = SystemClock.elapsedRealtimeNanos()
            val timestampMs = maxOf(SystemClock.uptimeMillis(), lastSubmittedTimestampMs + 1L)
            lastSubmittedTimestampMs = timestampMs

            // Copy RGBA plane safely (handling padded rowStride) and rotate into upright portrait
            // frame so MediaPipe landmarks and facial transformation matrix match upright intrinsics.
            val rawBmp = copyRgbaPlaneToBitmap(imageProxy)
            val uprightBmp = rotateBitmapUpright(rawBmp, rotationDegrees)

            val profile = hardwareProfile
            val intrinsics = if (profile != null) {
                DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
                    activeArrayWidth = profile.activeArrayWidth,
                    activeArrayHeight = profile.activeArrayHeight,
                    lensIntrinsic5 = profile.lensIntrinsic5,
                    focalLengthMm = profile.focalLengthMm,
                    sensorWidthMm = profile.sensorWidthMm,
                    sensorHeightMm = profile.sensorHeightMm,
                    bufferWidthPx = width,
                    bufferHeightPx = height,
                    rotationDegrees = rotationDegrees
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

            // Cap map size in case a callback is dropped during teardown.
            if (pendingMeta.size > 8) {
                pendingMeta.clear()
            }
            pendingMeta[timestampMs] = PendingFrameMeta(frameTimestampNanos, intrinsics)

            val mpImage: MPImage = BitmapImageBuilder(uprightBmp).build()
            val procOptions = ImageProcessingOptions.builder()
                .setRotationDegrees(0)
                .build()

            landmarker.detectAsync(mpImage, procOptions, timestampMs)
        } catch (e: Exception) {
            Log.w(TAG, "Frame analysis exception", e)
        } finally {
            imageProxy.close()
        }
    }

    private fun onLandmarkerResult(result: FaceLandmarkerResult, @Suppress("UNUSED_PARAMETER") input: MPImage) {
        val meta = pendingMeta.remove(result.timestampMs()) ?: return
        val landmarksList = result.faceLandmarks()

        if (landmarksList.isEmpty() || landmarksList[0].size <= EyePositionSolver.RIGHT_IRIS_CENTER_INDEX) {
            fusion.onFaceLost(meta.frameTimestampNanos)
            telemetry.recordTrackingFrame(
                timestampNanos = SystemClock.elapsedRealtimeNanos(),
                usedForeshortening = false,
                calibratedFromLensIntrinsic = meta.intrinsics.calibratedFromLensIntrinsic,
                delegateName = activeDelegateName
            )
            return
        }

        val lm = landmarksList[0]
        val leftIris = lm[EyePositionSolver.LEFT_IRIS_CENTER_INDEX]
        val rightIris = lm[EyePositionSolver.RIGHT_IRIS_CENTER_INDEX]

        // Compute average iris diameter in pixels from iris contour points (469..472 and 474..477)
        val avgIrisDiamPx = if (lm.size >= 478) {
            val w = meta.intrinsics.imageWidthPx.toFloat()
            val h = meta.intrinsics.imageHeightPx.toFloat()
            val dL1 = hypot(((lm[469].x() - lm[471].x()) * w).toDouble(), ((lm[469].y() - lm[471].y()) * h).toDouble())
            val dL2 = hypot(((lm[470].x() - lm[472].x()) * w).toDouble(), ((lm[470].y() - lm[472].y()) * h).toDouble())
            val dR1 = hypot(((lm[474].x() - lm[476].x()) * w).toDouble(), ((lm[474].y() - lm[476].y()) * h).toDouble())
            val dR2 = hypot(((lm[475].x() - lm[477].x()) * w).toDouble(), ((lm[475].y() - lm[477].y()) * h).toDouble())
            ((dL1 + dL2 + dR1 + dR2) * 0.25).toFloat()
        } else {
            null
        }

        val faceMatrix: FloatArray? = result.facialTransformationMatrixes()
            .takeIf { it.isPresent && it.get().isNotEmpty() }
            ?.get()
            ?.get(0)

        val camOffset = cameraOffsetOverrideMeters
            ?: hardwareProfile?.cameraOffsetFromScreenCenterMeters
            ?: Vec3.ZERO

        // CameraX ImageAnalysis front-camera buffers are normally non-mirrored; mirrorHorizontalX
        // allows instant verification if a specific OEM HAL flips front-cam buffers.
        val solved = EyePositionSolver.solve(
            intrinsics = meta.intrinsics,
            leftIrisNormU = leftIris.x(),
            leftIrisNormV = leftIris.y(),
            rightIrisNormU = rightIris.x(),
            rightIrisNormV = rightIris.y(),
            faceTransformColumnMajor4x4 = faceMatrix,
            avgIrisDiameterPx = avgIrisDiamPx,
            cameraOffsetFromScreenMeters = camOffset,
            imageHorizontallyMirrored = mirrorHorizontalX
        )

        if (solved != null) {
            val deviceQuatAtExposure = gyroRingBuffer.sampleAt(meta.frameTimestampNanos)
            fusion.onCameraEyeSample(
                rawEyeScreenMeters = solved.eyeScreenMeters,
                confidence = solved.confidence,
                frameTimestampNanos = meta.frameTimestampNanos,
                deviceQuatAtFrame = deviceQuatAtExposure
            )
            telemetry.recordTrackingFrame(
                timestampNanos = SystemClock.elapsedRealtimeNanos(),
                usedForeshortening = solved.usedForeshorteningCompensation,
                calibratedFromLensIntrinsic = meta.intrinsics.calibratedFromLensIntrinsic,
                delegateName = activeDelegateName
            )
        } else {
            fusion.onFaceLost(meta.frameTimestampNanos)
        }
    }
}
