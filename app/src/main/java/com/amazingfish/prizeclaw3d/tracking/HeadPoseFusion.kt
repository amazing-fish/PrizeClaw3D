package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.OneEuroFilter3D
import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.exp
import kotlin.math.tan

/**
 * Quasi-inertial 1-Euro Filter + TYPE_GAME_ROTATION_VECTOR complementary fusion
 * with smooth occlusion/backlight degradation and zero-jump reacquisition.
 */
class HeadPoseFusion(
    val defaultEyeMeters: Vec3 = Vec3(0f, 0.02f, 0.45f),
    minCutoffXY: Float = 1.2f,
    betaXY: Float = 0.025f,
    minCutoffZ: Float = 0.8f,
    betaZ: Float = 0.015f,
    private val occlusionHoldSeconds: Float = 0.15f,
    private val degradeTimeConstantSeconds: Float = 0.45f,
    private val reacquireBlendSeconds: Float = 0.25f,
    private val maxParallaxAngleDeg: Float = 45f
) {

    enum class TrackingState {
        TRACKING,
        OCCLUSION_HOLD,
        DEGRADING_TO_DEFAULT,
        REACQUIRING,
        MANUAL_PREVIEW
    }

    data class FusedEyeState(
        val eyeScreenMeters: Vec3,
        val state: TrackingState,
        val lastCameraSampleAgeMs: Float,
        val gyroPredicted: Boolean
    )

    private val inertialFilter = OneEuroFilter3D(
        minCutoffXY = minCutoffXY,
        betaXY = betaXY,
        minCutoffZ = minCutoffZ,
        betaZ = betaZ,
        dCutoff = 1.0f
    )

    private val maxTanAngle = tan(Math.toRadians(maxParallaxAngleDeg.toDouble())).toFloat()

    // State protected by synchronized lock (tiny O(1) critical sections, zero allocation).
    private var hasEverTracked = false
    private var lastCameraTimestampNanos = 0L
    private var lastValidEyeInertial = defaultEyeMeters
    private var lastValidCamQuat = Quat.IDENTITY
    private var lastFilteredEyeScreen = defaultEyeMeters

    private var currentRenderedEyeScreen = defaultEyeMeters
    private var lastRenderTimestampNanos = 0L

    private var state: TrackingState = TrackingState.DEGRADING_TO_DEFAULT
    private var reacquireStartEye = defaultEyeMeters
    private var reacquireElapsedSec = 0f

    // Micro hand-tremor angular deadband (~0.12 deg) for render-time gyro prediction
    private val tremorDeadbandRad = Math.toRadians(0.12).toFloat()

    // Optional manual override (for touch-drag optical inspection when camera is unavailable)
    private var manualOverrideEye: Vec3? = null

    @Synchronized
    fun setManualOverride(eyeMeters: Vec3?) {
        manualOverrideEye = eyeMeters?.let { clampSafeEye(it) }
        if (manualOverrideEye != null) {
            state = TrackingState.MANUAL_PREVIEW
            currentRenderedEyeScreen = manualOverrideEye!!
        } else {
            state = TrackingState.DEGRADING_TO_DEFAULT
        }
    }

    /**
     * Ingests a new valid 3D eye measurement from the front-camera MediaPipe thread.
     */
    @Synchronized
    fun onCameraEyeSample(
        rawEyeScreenMeters: Vec3,
        confidence: Float,
        frameTimestampNanos: Long,
        deviceQuatAtFrame: Quat?
    ) {
        if (manualOverrideEye != null) return

        val clampedRaw = clampSafeEye(rawEyeScreenMeters)
        val qCam = (deviceQuatAtFrame ?: Quat.IDENTITY).normalized()

        // Transform into gravity-aligned quasi-inertial frame before 1-Euro filtering so
        // intentional handheld tilts do not trigger velocity lag in the filter.
        val rawInertial = qCam.rotate(clampedRaw)

        val wasLost = !hasEverTracked ||
            state == TrackingState.DEGRADING_TO_DEFAULT ||
            state == TrackingState.OCCLUSION_HOLD

        val filteredInertial: Vec3
        if (!hasEverTracked || lastCameraTimestampNanos == 0L || wasLost) {
            inertialFilter.snapTo(rawInertial)
            filteredInertial = rawInertial
            reacquireStartEye = currentRenderedEyeScreen
            reacquireElapsedSec = 0f
            state = TrackingState.REACQUIRING
        } else {
            val dtSec = ((frameTimestampNanos - lastCameraTimestampNanos) * 1e-9).toFloat()
                .coerceIn(1e-3f, 0.25f)
            filteredInertial = inertialFilter.filter(rawInertial, dtSec)
            if (state != TrackingState.REACQUIRING) {
                state = TrackingState.TRACKING
            }
        }

        hasEverTracked = true
        lastCameraTimestampNanos = frameTimestampNanos
        lastValidEyeInertial = filteredInertial
        lastValidCamQuat = qCam
        lastFilteredEyeScreen = clampSafeEye(qCam.conjugate().rotate(filteredInertial))
    }

    /**
     * Notifies the fusion module that a camera frame completed with no valid face/iris detection.
     */
    @Synchronized
    fun onFaceLost(frameTimestampNanos: Long) {
        if (manualOverrideEye != null) return
        if (!hasEverTracked) {
            state = TrackingState.DEGRADING_TO_DEFAULT
            return
        }
        val ageSec = ((frameTimestampNanos - lastCameraTimestampNanos) * 1e-9).toFloat()
            .coerceAtLeast(0f)
        state = if (ageSec <= occlusionHoldSeconds) {
            TrackingState.OCCLUSION_HOLD
        } else {
            TrackingState.DEGRADING_TO_DEFAULT
        }
    }

    /**
     * Samples the smoothed, gyro-compensated 3D eye pose for the current 60fps render frame.
     */
    @Synchronized
    fun sampleForRender(
        renderTimestampNanos: Long,
        latestDeviceQuat: Quat?
    ): FusedEyeState {
        manualOverrideEye?.let { manual ->
            currentRenderedEyeScreen = manual
            return FusedEyeState(
                eyeScreenMeters = manual,
                state = TrackingState.MANUAL_PREVIEW,
                lastCameraSampleAgeMs = 0f,
                gyroPredicted = false
            )
        }

        val dtRender = if (lastRenderTimestampNanos == 0L) {
            1f / 60f
        } else {
            ((renderTimestampNanos - lastRenderTimestampNanos) * 1e-9).toFloat()
                .coerceIn(1e-4f, 0.1f)
        }
        lastRenderTimestampNanos = renderTimestampNanos

        if (!hasEverTracked) {
            currentRenderedEyeScreen = dampToward(currentRenderedEyeScreen, defaultEyeMeters, dtRender, degradeTimeConstantSeconds)
            return FusedEyeState(
                eyeScreenMeters = currentRenderedEyeScreen,
                state = TrackingState.DEGRADING_TO_DEFAULT,
                lastCameraSampleAgeMs = Float.POSITIVE_INFINITY,
                gyroPredicted = false
            )
        }

        val camAgeSec = ((renderTimestampNanos - lastCameraTimestampNanos) * 1e-9).toFloat()
            .coerceAtLeast(0f)

        // Transition automatically if camera frames stopped arriving (occlusion / stall).
        if (camAgeSec > occlusionHoldSeconds && state != TrackingState.DEGRADING_TO_DEFAULT) {
            state = TrackingState.DEGRADING_TO_DEFAULT
        } else if (camAgeSec > 0.06f && state == TrackingState.TRACKING) {
            // Brief inter-frame or single-frame drop: stay in TRACKING/HOLD smoothly.
        }

        // Compute gyro-compensated eye position in current screen frame:
        // p_screen(t_render) = q_now^-1 * q_cam * p_screen(t_cam) = q_now^-1 * p_inertial.
        var gyroPredicted = false
        val predictedScreenEye: Vec3 = if (latestDeviceQuat != null && camAgeSec < 0.35f) {
            val qNow = latestDeviceQuat.normalized()
            val angleRad = qNow.angularDistanceRad(lastValidCamQuat)
            if (angleRad <= tremorDeadbandRad) {
                lastFilteredEyeScreen
            } else {
                // Smoothly ramp out the deadband to eliminate tiny hand-tremor shimmer
                val gain = ((angleRad - tremorDeadbandRad) / (tremorDeadbandRad * 2f)).coerceIn(0f, 1f)
                val qEffective = Quat.slerp(lastValidCamQuat, qNow, gain)
                gyroPredicted = true
                clampSafeEye(qEffective.conjugate().rotate(lastValidEyeInertial))
            }
        } else {
            lastFilteredEyeScreen
        }

        val finalEye: Vec3 = when (state) {
            TrackingState.TRACKING, TrackingState.OCCLUSION_HOLD -> {
                predictedScreenEye
            }
            TrackingState.REACQUIRING -> {
                reacquireElapsedSec += dtRender
                val u = (reacquireElapsedSec / reacquireBlendSeconds).coerceIn(0f, 1f)
                val smoothU = u * u * (3f - 2f * u) // Cubic smoothstep
                if (u >= 1f) {
                    state = TrackingState.TRACKING
                }
                Vec3.lerp(reacquireStartEye, predictedScreenEye, smoothU)
            }
            TrackingState.DEGRADING_TO_DEFAULT -> {
                dampToward(currentRenderedEyeScreen, defaultEyeMeters, dtRender, degradeTimeConstantSeconds)
            }
            TrackingState.MANUAL_PREVIEW -> currentRenderedEyeScreen
        }

        currentRenderedEyeScreen = clampSafeEye(finalEye)
        return FusedEyeState(
            eyeScreenMeters = currentRenderedEyeScreen,
            state = state,
            lastCameraSampleAgeMs = camAgeSec * 1000f,
            gyroPredicted = gyroPredicted
        )
    }

    @Synchronized
    fun reset() {
        inertialFilter.reset()
        hasEverTracked = false
        lastCameraTimestampNanos = 0L
        lastRenderTimestampNanos = 0L
        lastValidEyeInertial = defaultEyeMeters
        lastValidCamQuat = Quat.IDENTITY
        lastFilteredEyeScreen = defaultEyeMeters
        currentRenderedEyeScreen = defaultEyeMeters
        state = TrackingState.DEGRADING_TO_DEFAULT
        manualOverrideEye = null
    }

    private fun dampToward(current: Vec3, target: Vec3, dt: Float, tau: Float): Vec3 {
        val alpha = 1f - exp((-dt / tau.coerceAtLeast(1e-3f)).toDouble()).toFloat()
        return Vec3.lerp(current, target, alpha)
    }

    private fun clampSafeEye(eye: Vec3): Vec3 {
        val z = eye.z.coerceIn(0.22f, 0.90f)
        val maxLateral = z * maxTanAngle
        val x = eye.x.coerceIn(-maxLateral, maxLateral)
        val y = eye.y.coerceIn(-maxLateral, maxLateral)
        return Vec3(x, y, z)
    }
}
