package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.hypot
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Decoupled Ray-Angle + Inverse-Depth Anisotropic Kalman / ES-EKF with:
 *  1. **OOSM (Out-Of-Sequence Measurement) Fixed-Lag Retro-Reintegration** over high-rate
 *     (200Hz+) raw `TYPE_GYROSCOPE` angular velocities (`RawGyroRingBuffer`), eliminating the
 *     30Hz phase-fighting sawtooth jitter between delayed camera frames and handheld motion.
 *  2. **Ray (`rx = X/Z`, `ry = Y/Z`) vs. Inverse-Depth (`rho = 1/Z`) decoupling** with
 *     independent 2-state Constant-Velocity Kalman filters and anisotropic noise covariances,
 *     cutting off monocular depth noise from leaking into lateral parallax and providing
 *     smooth 60fps velocity extrapolation during head sway.
 *  3. **1.5-second Edge-Hold + relative gyroscope continuation** on temporary side-profile
 *     face loss, only gently damping back toward neutral after complete loss exceeds 1.5s.
 */
class HeadPoseFusion(
    val defaultEyeMeters: Vec3 = Vec3(0f, 0.02f, 0.45f),
    private val rawGyroBuffer: RawGyroRingBuffer? = null,
    private val edgeHoldSeconds: Float = 1.50f,
    private val degradeTimeConstantSeconds: Float = 0.90f,
    private val reacquireBlendSeconds: Float = 0.26f,
    private val maxParallaxAngleDeg: Float = 42f
) {

    enum class TrackingState {
        TRACKING,
        EDGE_HOLD,
        OCCLUSION_HOLD,
        DEGRADING_TO_DEFAULT,
        REACQUIRING,
        MANUAL_PREVIEW
    }

    data class FusedEyeState(
        val eyeScreenMeters: Vec3,
        val state: TrackingState,
        val lastCameraSampleAgeMs: Float,
        val gyroPredicted: Boolean,
        val trackingMode: EyeTrackingMode = EyeTrackingMode.BINOCULAR,
        val yawDeg: Float = 0f,
        val oosmGyroActive: Boolean = false
    )

    /**
     * 2-state Constant-Velocity scalar Kalman filter `[x, v]` with exponential velocity decay
     * and innovation-adaptive process noise (calm when stationary, responsive during motion).
     */
    private class ScalarCvKalman(
        private val baseMeasSigma: Float,
        private val qAccelStill: Float,
        private val qAccelMoving: Float,
        private val velDecayTauSec: Float,
        private val huberThreshold: Float,
        private val maxAbsVel: Float
    ) {
        var x: Float = 0f
        var v: Float = 0f
        var p00: Float = 1e-2f
        var p01: Float = 0f
        var p11: Float = 1e-1f
        var innovEma: Float = 0f
        var initialized: Boolean = false

        fun reset(initialX: Float) {
            x = initialX
            v = 0f
            p00 = baseMeasSigma * baseMeasSigma * 4f
            p01 = 0f
            p11 = 0.05f
            innovEma = 0f
            initialized = false
        }

        fun snapTo(value: Float) {
            x = value
            v = 0f
            p00 = baseMeasSigma * baseMeasSigma
            p01 = 0f
            p11 = 0.015f
            innovEma = 0f
            initialized = true
        }

        /**
         * Shifts position directly (e.g. for known rigid gyro rotation already accounted for)
         * without distorting the residual head velocity estimate.
         */
        fun setPositionFromGyro(newX: Float) {
            x = newX
        }

        /**
         * Predicts state forward by [dtSec] and updates with observation [meas], returning the
         * normalized innovation `|z - x_pred| / sqrt(S)` for cross-axis motion adaptation.
         */
        fun predictAndUpdate(
            dtSec: Float,
            meas: Float,
            measNoiseScale: Float,
            motionActivityHint: Float = 0f
        ): Float {
            if (!initialized) {
                snapTo(meas)
                return 0f
            }
            val dt = dtSec.coerceIn(1e-3f, 0.25f)
            val gamma = exp((-dt / velDecayTauSec).toDouble()).toFloat()

            // State prediction: x' = x + v * dt, v' = gamma * v
            val xPred = x + v * dt
            val vPred = (v * gamma).coerceIn(-maxAbsVel, maxAbsVel)

            val innov = meas - xPred
            val sigmaR = baseMeasSigma * measNoiseScale.coerceAtLeast(0.5f)
            var rVar = sigmaR * sigmaR

            // Smooth Huber downweighting on outlier measurement spikes (protects depth especially).
            val absInnov = abs(innov)
            if (absInnov > huberThreshold) {
                val ratio = absInnov / huberThreshold
                rVar *= (ratio * ratio).coerceAtMost(64f)
            }

            // Compute normalized innovation using predicted stationary covariance; update EMA so
            // single-frame Gaussian noise does NOT pump process noise up while sustained motion does.
            val roughS = p00 + 2f * dt * p01 + dt * dt * p11 + rVar
            val roughZ = absInnov / sqrt(roughS.coerceAtLeast(1e-10f))
            innovEma = innovEma * 0.65f + roughZ * 0.35f

            val velHint = abs(vPred) / (maxAbsVel * 0.14f)
            val activity = maxOf(
                smoothRamp(roughZ, 2.6f, 5.2f),
                smoothRamp(innovEma, 1.55f, 3.0f),
                smoothRamp(velHint, 0.30f, 1.0f),
                motionActivityHint.coerceIn(0f, 1f)
            )
            val qAccel = qAccelStill + (qAccelMoving - qAccelStill) * activity

            // Continuous white-noise acceleration process covariance Q(dt).
            val dt2 = dt * dt
            val dt3 = dt2 * dt
            val dt4 = dt2 * dt2
            val q00 = 0.25f * dt4 * qAccel
            val q01 = 0.5f * dt3 * qAccel
            val q11 = dt2 * qAccel

            // Predicted covariance P^- = F P F^T + Q
            val pp00 = p00 + 2f * dt * p01 + dt2 * p11 + q00
            val pp01 = gamma * (p01 + dt * p11) + q01
            val pp11 = gamma * gamma * p11 + q11

            // Kalman gain K = P^- H^T / (H P^- H^T + R), with H = [1, 0].
            val s = (pp00 + rVar).coerceAtLeast(1e-10f)
            val k0 = pp00 / s
            val k1 = pp01 / s

            x = xPred + k0 * innov
            v = (vPred + k1 * innov).coerceIn(-maxAbsVel, maxAbsVel)

            // Joseph-like stabilized covariance update: P = (I - K H) P^-
            p00 = ((1f - k0) * pp00).coerceAtLeast(1e-9f)
            p01 = (1f - k0) * pp01
            p11 = (pp11 - k1 * pp01).coerceAtLeast(1e-7f)

            return absInnov / sqrt(s)
        }

        /**
         * Extrapolates position smoothly ahead by [dtAheadSec]: strictly linear up to
         * [linearHorizonSec] so consecutive 30fps camera updates are mathematically additive
         * (zero 30Hz velocity-reset step), then smoothly saturates with [tailTauSec] beyond.
         */
        fun extrapolate(dtAheadSec: Float, linearHorizonSec: Float, tailTauSec: Float): Float {
            if (!initialized || dtAheadSec <= 0f) return x
            val effDt = if (dtAheadSec <= linearHorizonSec) {
                dtAheadSec
            } else {
                val excess = dtAheadSec - linearHorizonSec
                linearHorizonSec + tailTauSec * (1f - exp((-excess / tailTauSec).toDouble()).toFloat())
            }
            return x + v * effDt
        }

        private fun smoothRamp(value: Float, low: Float, high: Float): Float {
            if (value <= low) return 0f
            if (value >= high) return 1f
            val u = (value - low) / (high - low)
            return u * u * (3f - 2f * u)
        }
    }

    // Decoupled anisotropic Kalman filters:
    //  - Lateral rays (rx, ry): sharp measurement precision (~0.0040 rad ≈ 1.8mm @ 45cm), agile motion tracking
    //  - Inverse depth (rho = 1/Z): heavy noise suppression (~0.035 m^-1 ≈ 7mm @ 45cm), robust Huber gating
    private val kfRx = ScalarCvKalman(
        baseMeasSigma = 0.0040f,
        qAccelStill = 0.014f,
        qAccelMoving = 20.0f,
        velDecayTauSec = 0.45f,
        huberThreshold = 0.14f,
        maxAbsVel = 3.5f
    )
    private val kfRy = ScalarCvKalman(
        baseMeasSigma = 0.0040f,
        qAccelStill = 0.014f,
        qAccelMoving = 20.0f,
        velDecayTauSec = 0.45f,
        huberThreshold = 0.14f,
        maxAbsVel = 3.5f
    )
    private val kfInvZ = ScalarCvKalman(
        baseMeasSigma = 0.060f,
        qAccelStill = 0.004f,
        qAccelMoving = 1.5f,
        velDecayTauSec = 0.18f,
        huberThreshold = 0.25f,
        maxAbsVel = 1.8f
    )

    private val maxTanAngle = tan(Math.toRadians(maxParallaxAngleDeg.toDouble())).toFloat()

    // Anchored filter state at `lastCameraExpNanos` (protected by @Synchronized).
    private var hasEverTracked = false
    private var lastCameraExpNanos = 0L
    private var lastValidCamQuat = Quat.IDENTITY
    private var lastTrackingMode = EyeTrackingMode.BINOCULAR
    private var lastYawDeg = 0f
    private var pendingOutlierCount = 0

    // Render loop state
    private var currentRenderedEyeScreen = defaultEyeMeters
    private var lastRenderTimestampNanos = 0L
    private var state: TrackingState = TrackingState.DEGRADING_TO_DEFAULT
    private var reacquireStartEye = defaultEyeMeters
    private var reacquireElapsedSec = 0f
    private var recentMotionActivity = 0f

    // Angular limits: tiny tremor deadband (~0.07 deg) for raw gyro, generous clamp so fast tilts
    // never fight camera OOSM, and safe cap during 1.5s Edge-Hold.
    private val tremorDeadbandRad = Math.toRadians(0.07).toFloat()
    private val maxTrackingGyroDeltaRad = Math.toRadians(22.0).toFloat()
    private val maxEdgeHoldGyroDeltaRad = Math.toRadians(30.0).toFloat()

    private var manualOverrideEye: Vec3? = null

    init {
        resetFiltersTo(defaultEyeMeters)
    }

    private fun resetFiltersTo(eye: Vec3) {
        val z = eye.z.coerceIn(0.20f, 1.00f)
        kfRx.reset(eye.x / z)
        kfRy.reset(eye.y / z)
        kfInvZ.reset(1f / z)
    }

    private fun snapFiltersTo(eye: Vec3) {
        val z = eye.z.coerceIn(0.20f, 1.00f)
        kfRx.snapTo(eye.x / z)
        kfRy.snapTo(eye.y / z)
        kfInvZ.snapTo(1f / z)
    }

    @Synchronized
    fun lastDepthMetersOrNull(): Float? {
        if (!hasEverTracked || !kfInvZ.initialized) return null
        return (1f / kfInvZ.x.coerceIn(1.0f, 5.0f)).coerceIn(0.22f, 0.90f)
    }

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
     * Ingests a new valid 3D eye measurement from the front-camera pipeline, anchored at its
     * true hardware exposure midpoint `[frameTimestampNanos]` on `CLOCK_BOOTTIME`.
     */
    @Synchronized
    fun onCameraEyeSample(
        rawEyeScreenMeters: Vec3,
        confidence: Float,
        frameTimestampNanos: Long,
        deviceQuatAtFrame: Quat?,
        trackingMode: EyeTrackingMode = EyeTrackingMode.BINOCULAR,
        yawDeg: Float = 0f,
        rayNoiseScale: Float = 1.0f,
        depthNoiseScale: Float = 1.0f
    ) {
        if (manualOverrideEye != null) return

        // Drop strictly out-of-order older camera frames so OOSM timestamp stays monotonic.
        if (hasEverTracked && lastCameraExpNanos > 0L && frameTimestampNanos <= lastCameraExpNanos) {
            return
        }

        val clampedRaw = clampSafeEye(rawEyeScreenMeters)
        val qCam = (deviceQuatAtFrame ?: Quat.IDENTITY).normalized()

        val rawZ = clampedRaw.z.coerceIn(0.20f, 1.00f)
        val obsRx = clampedRaw.x / rawZ
        val obsRy = clampedRaw.y / rawZ
        val obsInvZ = 1f / rawZ

        val wasDegrading = !hasEverTracked || state == TrackingState.DEGRADING_TO_DEFAULT

        if (!hasEverTracked || lastCameraExpNanos == 0L || wasDegrading) {
            snapFiltersTo(clampedRaw)
            reacquireStartEye = currentRenderedEyeScreen
            reacquireElapsedSec = 0f
            state = TrackingState.REACQUIRING
            hasEverTracked = true
            lastCameraExpNanos = frameTimestampNanos
            lastValidCamQuat = qCam
            lastTrackingMode = trackingMode
            lastYawDeg = yawDeg
            pendingOutlierCount = 0
            return
        }

        val dtSec = ((frameTimestampNanos - lastCameraExpNanos) * 1e-9).toFloat()
            .coerceIn(1e-3f, 0.50f)

        // 1. Account for exact device rotation over [lastCameraExpNanos, frameTimestampNanos]
        //    via raw 200Hz gyroscope integration (or legacy quaternion delta fallback).
        //    Rotating the previous eye estimate into the new frame BEFORE Kalman prediction
        //    ensures handheld device tilt does NOT excite false head velocity!
        val deltaQuat = computeDeviceDeltaQuat(
            fromNanos = lastCameraExpNanos,
            toNanos = frameTimestampNanos,
            fromQuat = lastValidCamQuat,
            toQuat = deviceQuatAtFrame
        )
        if (deltaQuat != null) {
            val prevEye = reconstructEyeFromFilters()
            val rotatedPrev = clampSafeEye(deltaQuat.conjugate().rotate(prevEye))
            val rz = rotatedPrev.z.coerceIn(0.20f, 1.00f)
            kfRx.setPositionFromGyro(rotatedPrev.x / rz)
            kfRy.setPositionFromGyro(rotatedPrev.y / rz)
            kfInvZ.setPositionFromGyro(1f / rz)
        }

        // 2. Decoupled ray-only outlier gate (~16 deg single-frame jump requires 2 corroborating
        //    frames). Crucially, a monocular depth spike can NEVER reject valid lateral rays!
        val predRx = kfRx.x + kfRx.v * dtSec.coerceAtMost(0.10f)
        val predRy = kfRy.x + kfRy.v * dtSec.coerceAtMost(0.10f)
        val rayJump = hypot((obsRx - predRx).toDouble(), (obsRy - predRy).toDouble()).toFloat()
        if (rayJump > 0.30f) {
            pendingOutlierCount++
            if (pendingOutlierCount < 2) {
                return
            }
        }
        pendingOutlierCount = 0

        // 3. Anisotropic decoupled Kalman updates (ray precision vs heavily damped inverse-depth).
        val confScale = (1f / confidence.coerceIn(0.35f, 1.0f))
        val effRayNoise = rayNoiseScale * confScale
        val effDepthNoise = depthNoiseScale * confScale

        val zRx = kfRx.predictAndUpdate(dtSec, obsRx, effRayNoise, recentMotionActivity)
        val zRy = kfRy.predictAndUpdate(dtSec, obsRy, effRayNoise, recentMotionActivity)
        val rayActivity = ((maxOf(zRx, zRy) - 2.0f) / 2.5f).coerceIn(0f, 1f)
        // Strictly decouple inverse depth from lateral ray motion activity so head sway or
        // handheld pans never pump monocular Z noise into depth!
        kfInvZ.predictAndUpdate(dtSec, obsInvZ, effDepthNoise, 0f)

        // Clamp inverse depth strictly inside safe physical viewing envelope.
        kfInvZ.x = kfInvZ.x.coerceIn(1f / 0.90f, 1f / 0.22f)
        kfRx.x = kfRx.x.coerceIn(-maxTanAngle, maxTanAngle)
        kfRy.x = kfRy.x.coerceIn(-maxTanAngle, maxTanAngle)

        val speedMag = hypot(kfRx.v.toDouble(), kfRy.v.toDouble()).toFloat()
        val instMotion = maxOf(rayActivity, ((speedMag - 0.08f) / 0.45f).coerceIn(0f, 1f))
        recentMotionActivity = recentMotionActivity * 0.75f + instMotion * 0.25f

        // Smoothly re-enter TRACKING from EDGE_HOLD without triggering a harsh center-reacquire blend.
        if (state == TrackingState.EDGE_HOLD || state == TrackingState.OCCLUSION_HOLD) {
            state = TrackingState.TRACKING
        } else if (state != TrackingState.REACQUIRING) {
            state = TrackingState.TRACKING
        }

        lastCameraExpNanos = frameTimestampNanos
        lastValidCamQuat = qCam
        lastTrackingMode = trackingMode
        lastYawDeg = yawDeg
    }

    /**
     * Notifies the fusion module that a camera frame completed with no valid face detection.
     * Enters 1.5s Edge-Hold with gyro continuation instead of snapping back to center!
     */
    @Synchronized
    fun onFaceLost(frameTimestampNanos: Long) {
        if (manualOverrideEye != null) return
        if (!hasEverTracked) {
            state = TrackingState.DEGRADING_TO_DEFAULT
            return
        }
        val ageSec = ((frameTimestampNanos - lastCameraExpNanos) * 1e-9).toFloat()
            .coerceAtLeast(0f)
        state = if (ageSec <= edgeHoldSeconds) {
            TrackingState.EDGE_HOLD
        } else {
            TrackingState.DEGRADING_TO_DEFAULT
        }
    }

    /**
     * Samples the OOSM gyro-reintegrated, velocity-extrapolated 3D eye pose for the current
     * 60fps render frame at `[renderTimestampNanos]` (`CLOCK_BOOTTIME`).
     */
    @Synchronized
    fun sampleForRender(
        renderTimestampNanos: Long,
        latestDeviceQuat: Quat? = null
    ): FusedEyeState {
        manualOverrideEye?.let { manual ->
            currentRenderedEyeScreen = manual
            return FusedEyeState(
                eyeScreenMeters = manual,
                state = TrackingState.MANUAL_PREVIEW,
                lastCameraSampleAgeMs = 0f,
                gyroPredicted = false,
                trackingMode = EyeTrackingMode.BINOCULAR,
                yawDeg = 0f,
                oosmGyroActive = false
            )
        }

        val prevRenderNanos = lastRenderTimestampNanos
        val dtRender = if (prevRenderNanos == 0L) {
            1f / 60f
        } else {
            ((renderTimestampNanos - prevRenderNanos) * 1e-9).toFloat()
                .coerceIn(1e-4f, 0.1f)
        }
        lastRenderTimestampNanos = renderTimestampNanos

        if (!hasEverTracked) {
            currentRenderedEyeScreen = dampToward(
                currentRenderedEyeScreen,
                defaultEyeMeters,
                dtRender,
                degradeTimeConstantSeconds
            )
            return FusedEyeState(
                eyeScreenMeters = currentRenderedEyeScreen,
                state = TrackingState.DEGRADING_TO_DEFAULT,
                lastCameraSampleAgeMs = Float.POSITIVE_INFINITY,
                gyroPredicted = false,
                trackingMode = EyeTrackingMode.BINOCULAR,
                yawDeg = 0f,
                oosmGyroActive = false
            )
        }

        val camAgeSec = ((renderTimestampNanos - lastCameraExpNanos) * 1e-9).toFloat()
            .coerceAtLeast(0f)

        // State machine transitions:
        //  - 0 .. 1.5s without camera update -> EDGE_HOLD (parked at edge + gyro continuation)
        //  - > 1.5s without camera update    -> DEGRADING_TO_DEFAULT (slow gentle drift)
        if (camAgeSec > edgeHoldSeconds) {
            state = TrackingState.DEGRADING_TO_DEFAULT
        } else if (camAgeSec > 0.14f && state == TrackingState.TRACKING) {
            state = TrackingState.EDGE_HOLD
        }

        // 1. Extrapolate anchored head state forward over the camera pipeline lag using the
        //    anisotropic Kalman velocity states (smoothly damped so Edge-Hold parks cleanly).
        val inEdgeHold = state == TrackingState.EDGE_HOLD || state == TrackingState.OCCLUSION_HOLD
        val rxExtrapolated = if (inEdgeHold) {
            kfRx.extrapolate(camAgeSec, linearHorizonSec = 0.0f, tailTauSec = 0.028f)
        } else {
            kfRx.extrapolate(camAgeSec, linearHorizonSec = 0.080f, tailTauSec = 0.025f)
        }
        val ryExtrapolated = if (inEdgeHold) {
            kfRy.extrapolate(camAgeSec, linearHorizonSec = 0.0f, tailTauSec = 0.028f)
        } else {
            kfRy.extrapolate(camAgeSec, linearHorizonSec = 0.080f, tailTauSec = 0.025f)
        }
        // Conservative depth velocity extrapolation so monocular Z jitter stays silent.
        val invZExtrapolated = kfInvZ.extrapolate(
            camAgeSec,
            linearHorizonSec = 0.015f,
            tailTauSec = 0.015f
        ).coerceIn(1f / 0.90f, 1f / 0.22f)

        val zAtExp = 1f / invZExtrapolated
        val eyeAtExp = clampSafeEye(Vec3(rxExtrapolated * zAtExp, ryExtrapolated * zAtExp, zAtExp))

        // 2. OOSM Fixed-Lag Raw Gyro Retro-Reintegration over [lastCameraExpNanos, renderTimestampNanos]!
        var gyroPredicted = false
        var oosmGyroActive = false
        val predictedScreenEye: Vec3 = if (camAgeSec <= edgeHoldSeconds) {
            val maxAngle = if (inEdgeHold) maxEdgeHoldGyroDeltaRad else maxTrackingGyroDeltaRad
            val rawGyro = rawGyroBuffer
            val deltaResult = if (rawGyro != null && rawGyro.hasSamples()) {
                val res = rawGyro.integrateDeltaQuat(lastCameraExpNanos, renderTimestampNanos)
                if (res.intervalsIntegrated > 0) {
                    oosmGyroActive = true
                    res.deltaQuat to res.angleRad
                } else {
                    null
                }
            } else {
                null
            }

            val fallbackDelta = if (deltaResult == null && latestDeviceQuat != null && camAgeSec <= edgeHoldSeconds) {
                val qNow = latestDeviceQuat.normalized()
                val dq = (lastValidCamQuat.conjugate() * qNow).normalized()
                dq to dq.angularDistanceRad(Quat.IDENTITY)
            } else {
                null
            }

            val activeDelta = deltaResult ?: fallbackDelta
            if (activeDelta != null) {
                val (dq, angleRad) = activeDelta
                if (angleRad <= tremorDeadbandRad) {
                    eyeAtExp
                } else {
                    val clampedFrac = (maxAngle / angleRad).coerceAtMost(1f)
                    val deadbandRamp = ((angleRad - tremorDeadbandRad) / (tremorDeadbandRad * 2f))
                        .coerceIn(0f, 1f)
                    val qEffective = Quat.slerp(Quat.IDENTITY, dq, clampedFrac * deadbandRamp)
                    gyroPredicted = true
                    clampSafeEye(qEffective.conjugate().rotate(eyeAtExp))
                }
            } else {
                eyeAtExp
            }
        } else {
            eyeAtExp
        }

        // 3. Zero-lag gyro-forwarded render polish:
        //    Rotate `currentRenderedEyeScreen` by the inter-frame raw gyro step BEFORE damping
        //    toward `predictedScreenEye`, eliminating smoothing phase lag during handheld tilts
        //    while preserving silky 60fps camera innovation smoothing!
        val gyroForwardedCurrent: Vec3 = if (oosmGyroActive && prevRenderNanos > 0L && renderTimestampNanos > prevRenderNanos) {
            val stepRes = rawGyroBuffer!!.integrateDeltaQuat(prevRenderNanos, renderTimestampNanos)
            if (stepRes.intervalsIntegrated > 0 && stepRes.angleRad > tremorDeadbandRad * 0.5f) {
                clampSafeEye(stepRes.deltaQuat.conjugate().rotate(currentRenderedEyeScreen))
            } else {
                currentRenderedEyeScreen
            }
        } else {
            currentRenderedEyeScreen
        }

        val headSpeed = hypot(kfRx.v.toDouble(), kfRy.v.toDouble()).toFloat()
        val moveFactor = maxOf(
            (headSpeed / 0.25f).coerceIn(0f, 1f),
            recentMotionActivity
        )
        val renderTauSec = 0.020f - 0.015f * moveFactor // 20ms still -> 5ms fast head motion

        val targetEye: Vec3 = when (state) {
            TrackingState.TRACKING -> {
                dampToward(gyroForwardedCurrent, predictedScreenEye, dtRender, renderTauSec)
            }
            TrackingState.EDGE_HOLD, TrackingState.OCCLUSION_HOLD -> {
                dampToward(gyroForwardedCurrent, predictedScreenEye, dtRender, 0.014f)
            }
            TrackingState.REACQUIRING -> {
                reacquireElapsedSec += dtRender
                val u = (reacquireElapsedSec / reacquireBlendSeconds).coerceIn(0f, 1f)
                val smoothU = u * u * (3f - 2f * u)
                if (u >= 1f) {
                    state = TrackingState.TRACKING
                }
                Vec3.lerp(reacquireStartEye, predictedScreenEye, smoothU)
            }
            TrackingState.DEGRADING_TO_DEFAULT -> {
                dampToward(
                    currentRenderedEyeScreen,
                    defaultEyeMeters,
                    dtRender,
                    degradeTimeConstantSeconds
                )
            }
            TrackingState.MANUAL_PREVIEW -> currentRenderedEyeScreen
        }

        currentRenderedEyeScreen = clampSafeEye(targetEye)
        return FusedEyeState(
            eyeScreenMeters = currentRenderedEyeScreen,
            state = state,
            lastCameraSampleAgeMs = camAgeSec * 1000f,
            gyroPredicted = gyroPredicted,
            trackingMode = lastTrackingMode,
            yawDeg = lastYawDeg,
            oosmGyroActive = oosmGyroActive
        )
    }

    @Synchronized
    fun reset() {
        resetFiltersTo(defaultEyeMeters)
        hasEverTracked = false
        lastCameraExpNanos = 0L
        lastRenderTimestampNanos = 0L
        lastValidCamQuat = Quat.IDENTITY
        currentRenderedEyeScreen = defaultEyeMeters
        lastTrackingMode = EyeTrackingMode.BINOCULAR
        lastYawDeg = 0f
        recentMotionActivity = 0f
        pendingOutlierCount = 0
        state = TrackingState.DEGRADING_TO_DEFAULT
        manualOverrideEye = null
    }

    private fun computeDeviceDeltaQuat(
        fromNanos: Long,
        toNanos: Long,
        fromQuat: Quat,
        toQuat: Quat?
    ): Quat? {
        val rawGyro = rawGyroBuffer
        if (rawGyro != null && rawGyro.hasSamples() && toNanos > fromNanos) {
            val res = rawGyro.integrateDeltaQuat(fromNanos, toNanos)
            if (res.intervalsIntegrated > 0 && res.coverageRatio > 0.3f) {
                return res.deltaQuat
            }
        }
        if (toQuat != null) {
            val qTo = toQuat.normalized()
            val dq = (fromQuat.conjugate() * qTo).normalized()
            if (dq.angularDistanceRad(Quat.IDENTITY) > 1e-5f) {
                return dq
            }
        }
        return null
    }

    private fun reconstructEyeFromFilters(): Vec3 {
        val z = (1f / kfInvZ.x.coerceIn(1f / 0.90f, 1f / 0.22f))
        return Vec3(kfRx.x * z, kfRy.x * z, z)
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
