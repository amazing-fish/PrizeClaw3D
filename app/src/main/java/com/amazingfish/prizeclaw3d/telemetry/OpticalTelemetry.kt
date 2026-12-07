package com.amazingfish.prizeclaw3d.telemetry

import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import java.util.Arrays
import kotlin.math.sqrt

/**
 * Rolling optical and performance telemetry matching the project's objective acceptance criteria:
 *  - 10-second stationary 3D eye jitter RMS (target < 1.5 mm)
 *  - Render frame time P99 (target <= 16.6 ms / 60 fps)
 *  - Front-camera MediaPipe tracking FPS (target >= 30 fps)
 *  - Pipeline age (camera timestamp -> render timestamp) for Motion-to-Photon verification
 */
class OpticalTelemetry {

    data class Snapshot(
        val eyeScreenMm: Vec3,
        val jitter10sRmsMm: Float,
        val jitterWindowSeconds: Float,
        val trackingFps: Float,
        val renderFps: Float,
        val renderP99Ms: Float,
        val cameraAgeMs: Float,
        val trackingState: HeadPoseFusion.TrackingState,
        val gyroPredicted: Boolean,
        val usedForeshortening: Boolean,
        val calibratedFromLensIntrinsic: Boolean,
        val activeDelegate: String
    )

    // Render frame time ring buffer (300 frames ~ 5s at 60fps)
    private val frameTimesMs = FloatArray(300)
    private val frameTimesSorted = FloatArray(300)
    private var frameHead = 0
    private var frameCount = 0
    private var lastRenderNanos = 0L

    // Tracking FPS ring buffer (45 timestamps ~ 1.5s at 30fps)
    private val trackTimestampsNanos = LongArray(45)
    private var trackHead = 0
    private var trackCount = 0

    // 10-second eye position ring buffer (640 samples ~ 10.6s at 60fps)
    private val eyeBufCapacity = 640
    private val eyeTimeNanos = LongArray(eyeBufCapacity)
    private val eyeX = FloatArray(eyeBufCapacity)
    private val eyeY = FloatArray(eyeBufCapacity)
    private val eyeZ = FloatArray(eyeBufCapacity)
    private var eyeHead = 0
    private var eyeCount = 0

    private var latestEyeMeters = Vec3(0f, 0.02f, 0.45f)
    private var latestState = HeadPoseFusion.TrackingState.DEGRADING_TO_DEFAULT
    private var latestCameraAgeMs = 0f
    private var latestGyroPredicted = false
    private var latestUsedForeshortening = false
    private var latestCalibratedLens = false
    private var latestDelegate = "INIT"

    @Synchronized
    fun recordTrackingFrame(
        timestampNanos: Long,
        usedForeshortening: Boolean,
        calibratedFromLensIntrinsic: Boolean,
        delegateName: String
    ) {
        trackTimestampsNanos[trackHead] = timestampNanos
        trackHead = (trackHead + 1) % trackTimestampsNanos.size
        if (trackCount < trackTimestampsNanos.size) trackCount++
        latestUsedForeshortening = usedForeshortening
        latestCalibratedLens = calibratedFromLensIntrinsic
        latestDelegate = delegateName
    }

    @Synchronized
    fun recordRenderFrame(
        renderTimestampNanos: Long,
        fused: HeadPoseFusion.FusedEyeState
    ) {
        if (lastRenderNanos != 0L) {
            val dtMs = ((renderTimestampNanos - lastRenderNanos) * 1e-6).toFloat()
            if (dtMs in 0.5f..250f) {
                frameTimesMs[frameHead] = dtMs
                frameHead = (frameHead + 1) % frameTimesMs.size
                if (frameCount < frameTimesMs.size) frameCount++
            }
        }
        lastRenderNanos = renderTimestampNanos

        latestEyeMeters = fused.eyeScreenMeters
        latestState = fused.state
        latestCameraAgeMs = fused.lastCameraSampleAgeMs
        latestGyroPredicted = fused.gyroPredicted

        eyeTimeNanos[eyeHead] = renderTimestampNanos
        eyeX[eyeHead] = fused.eyeScreenMeters.x
        eyeY[eyeHead] = fused.eyeScreenMeters.y
        eyeZ[eyeHead] = fused.eyeScreenMeters.z
        eyeHead = (eyeHead + 1) % eyeBufCapacity
        if (eyeCount < eyeBufCapacity) eyeCount++
    }

    @Synchronized
    fun resetJitterWindow() {
        eyeHead = 0
        eyeCount = 0
    }

    @Synchronized
    fun snapshot(nowNanos: Long): Snapshot {
        // Compute render P99 and average FPS
        var p99Ms = 0f
        var renderFps = 0f
        if (frameCount > 0) {
            System.arraycopy(frameTimesMs, 0, frameTimesSorted, 0, frameCount)
            Arrays.sort(frameTimesSorted, 0, frameCount)
            val p99Idx = ((frameCount - 1) * 0.99f).toInt().coerceIn(0, frameCount - 1)
            p99Ms = frameTimesSorted[p99Idx]
            var sum = 0f
            for (i in 0 until frameCount) sum += frameTimesSorted[i]
            val meanMs = sum / frameCount
            if (meanMs > 0.1f) renderFps = 1000f / meanMs
        }

        // Compute tracking FPS
        var trackFps = 0f
        if (trackCount >= 2) {
            val oldestIdx = (trackHead - trackCount + trackTimestampsNanos.size) % trackTimestampsNanos.size
            val newestIdx = (trackHead - 1 + trackTimestampsNanos.size) % trackTimestampsNanos.size
            val spanSec = (trackTimestampsNanos[newestIdx] - trackTimestampsNanos[oldestIdx]) * 1e-9
            if (spanSec > 0.05) {
                trackFps = ((trackCount - 1) / spanSec).toFloat()
            }
        }

        // Compute 10-second 3D RMS jitter in millimeters
        val cutoffNanos = nowNanos - 10_000_000_000L
        var n = 0
        var sumX = 0.0
        var sumY = 0.0
        var sumZ = 0.0
        var earliestInWin = Long.MAX_VALUE
        var latestInWin = Long.MIN_VALUE

        for (i in 0 until eyeCount) {
            val idx = (eyeHead - 1 - i + eyeBufCapacity) % eyeBufCapacity
            val t = eyeTimeNanos[idx]
            if (t < cutoffNanos) break
            sumX += eyeX[idx]
            sumY += eyeY[idx]
            sumZ += eyeZ[idx]
            if (t < earliestInWin) earliestInWin = t
            if (t > latestInWin) latestInWin = t
            n++
        }

        var rmsMm = 0f
        var winSec = 0f
        if (n >= 2) {
            val mx = sumX / n
            val my = sumY / n
            val mz = sumZ / n
            var sqSum = 0.0
            for (i in 0 until n) {
                val idx = (eyeHead - 1 - i + eyeBufCapacity) % eyeBufCapacity
                val dx = eyeX[idx] - mx
                val dy = eyeY[idx] - my
                val dz = eyeZ[idx] - mz
                sqSum += dx * dx + dy * dy + dz * dz
            }
            rmsMm = (sqrt(sqSum / n) * 1000.0).toFloat()
            winSec = ((latestInWin - earliestInWin) * 1e-9).toFloat().coerceAtLeast(0f)
        }

        return Snapshot(
            eyeScreenMm = latestEyeMeters * 1000f,
            jitter10sRmsMm = rmsMm,
            jitterWindowSeconds = winSec,
            trackingFps = trackFps,
            renderFps = renderFps,
            renderP99Ms = p99Ms,
            cameraAgeMs = latestCameraAgeMs,
            trackingState = latestState,
            gyroPredicted = latestGyroPredicted,
            usedForeshortening = latestUsedForeshortening,
            calibratedFromLensIntrinsic = latestCalibratedLens,
            activeDelegate = latestDelegate
        )
    }
}
