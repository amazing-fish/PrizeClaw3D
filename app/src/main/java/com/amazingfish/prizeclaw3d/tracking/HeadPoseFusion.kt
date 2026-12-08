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
 *     independent 2-state Constant-Velocity Kalman filters, micro-innovation deadband, and
 *     bounded 18ms head-only lookahead (preventing velocity-noise amplification on still-phone
 *     head movements).
 *  3. **Zero-Overshoot Monotonic C1 Critically-Damped Spring in the Gyro-Forwarded Render Frame**,
 *     eliminating 30Hz step-and-shudder on 60Hz/120Hz displays while shedding excess momentum on
 *     stops/reversals, keeping handheld rotation zero-lag and atomic VIO outlier gating zero-side-effect.
 *  4. **2.0-second Edge-Hold + relative gyroscope continuation** up to ±56° for comfortable
 *     wide-angle side-profile peeking without center snap-back.
 */
class HeadPoseFusion(
    val defaultEyeMeters: Vec3 = Vec3(0f, 0.02f, 0.45f),
    private val rawGyroBuffer: RawGyroRingBuffer? = null,
    private val edgeHoldSeconds: Float = 2.00f,
    private val degradeTimeConstantSeconds: Float = 0.90f,
    private val reacquireBlendSeconds: Float = 0.26f,
    private val maxParallaxAngleDeg: Float = 56f,
    private val tuning: PredictionTuning = PredictionTuning()
) {

    /**
     * Photon-time prediction tuning (Issue #7 P1). Exposed so trace replays / unit tests can A/B
     * parameter sets against the same input; [LEGACY_V051] reproduces the v0.5.1 behaviour.
     *
     * @property baseHorizonSec linear lookahead for a still head (no velocity-noise amplification).
     * @property maxHorizonSec cap on the motion-gated lookahead measured from the camera exposure.
     * @property maxPhotonLeadSec cap on the render→photon lead accepted from the renderer.
     * @property motionConfLowRadPerSec / motionConfHighRadPerSec smoothstep ramp on the Kalman
     *   ray-angle speed (0.04 rad/s ≈ 18 mm/s at 45 cm, 0.20 rad/s ≈ 90 mm/s).
     * @property smoothStillSec / smoothMovingSec critically-damped spring smooth time.
     * @property smoothLagCompensation fraction of the spring's ramp lag (= smoothTime × v) that is
     *   pre-compensated by extending the lookahead while moving (0 = none).
     */
    data class PredictionTuning(
        val baseHorizonSec: Float = 0.018f,
        val maxHorizonSec: Float = 0.100f,
        val maxPhotonLeadSec: Float = 0.060f,
        val motionConfLowRadPerSec: Float = 0.04f,
        val motionConfHighRadPerSec: Float = 0.20f,
        val smoothStillSec: Float = 0.048f,
        val smoothMovingSec: Float = 0.018f,
        val smoothLagCompensation: Float = 0f
    ) {
        companion object {
            val LEGACY_V051 = PredictionTuning(
                maxHorizonSec = 0.018f,
                maxPhotonLeadSec = 0f,
                smoothMovingSec = 0.032f
            )
        }
    }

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
        val oosmGyroActive: Boolean = false,
        /**
         * Translation prediction horizon actually applied, measured from the camera exposure
         * midpoint (ms). Effective residual head-translation latency ≈ motion-to-photon − this.
         */
        val predictionHorizonMs: Float = 0f
    )

    /**
     * 2-state Constant-Velocity scalar Kalman filter `[x, v]` with exponential velocity decay,
     * innovation micro-deadband (suppresses noise-driven Q inflation), and smooth Huber gating.
     */
    private class ScalarCvKalman(
        private val baseMeasSigma: Float,
        private val qAccelStill: Float,
        private val qAccelMoving: Float,
        private val velDecayTauSec: Float,
        private val huberThreshold: Float,
        private val maxAbsVel: Float,
        private val microDeadband: Float = 0f,
        private val enableReversalShed: Boolean = false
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

        fun setPositionFromGyro(newX: Float) {
            x = newX
        }

        fun clearVelocity() {
            v = 0f
            p01 = 0f
            innovEma = 0f
        }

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

            val xPred = x + v * dt
            val vPred = (v * gamma).coerceIn(-maxAbsVel, maxAbsVel)
            val innov = meas - xPred

            var xPredEff = xPred
            var vPredEff = vPred
            var innovEff = innov
            var revBoost = 0f
            if (enableReversalShed && abs(v) > 0.06f && innov * vPred < 0f && abs(innov) > microDeadband * 2f) {
                val rawDelta = meas - x
                if (rawDelta * vPred <= 0f && abs(rawDelta) > microDeadband) {
                    // Full direction reversal: shed stale opposing velocity so the filter pivots
                    // immediately onto the reversed measurement instead of dragging past the peak.
                    vPredEff = 0f
                    xPredEff = x
                    innovEff = rawDelta
                    p01 = 0f
                    revBoost = 1.0f
                } else if (abs(rawDelta) < 0.45f * abs(vPred * dt)) {
                    // Sharp deceleration / sweep end: proportionally shed excess momentum.
                    val shed = (abs(rawDelta) / (0.45f * abs(vPred * dt)).coerceAtLeast(1e-6f)).coerceIn(0f, 1f)
                    vPredEff = vPred * shed
                    xPredEff = x + vPredEff * dt
                    innovEff = meas - xPredEff
                    p01 *= shed
                    revBoost = 1f - shed
                }
            }

            val sigmaR = baseMeasSigma * measNoiseScale.coerceAtLeast(0.5f)
            val baseRVar = sigmaR * sigmaR

            val absInnov = abs(innovEff)
            // Compute normalized innovation Z BEFORE Huber inflation so fast head sweeps immediately
            // unlock moving process noise Q instead of stalling kfRx/kfRy in stationary mode.
            val roughS = p00 + 2f * dt * p01 + dt * dt * p11 + baseRVar
            val roughZ = absInnov / sqrt(roughS.coerceAtLeast(1e-10f))

            var rVar = baseRVar
            if (absInnov > huberThreshold) {
                val ratio = absInnov / huberThreshold
                rVar *= (ratio * ratio).coerceAtMost(16f)
            }

            val activity: Float
            if (absInnov < microDeadband) {
                // Within landmark noise deadband: decay EMA calmly so tiny jitter never pumps Q up.
                innovEma *= 0.85f
                activity = maxOf(
                    smoothRamp(abs(vPredEff) / (maxAbsVel * 0.14f), 0.35f, 1.0f),
                    motionActivityHint.coerceIn(0f, 1f) * 0.5f,
                    revBoost
                )
            } else {
                innovEma = innovEma * 0.65f + roughZ * 0.35f
                val velHint = abs(vPredEff) / (maxAbsVel * 0.14f)
                activity = maxOf(
                    smoothRamp(roughZ, 2.6f, 5.2f),
                    smoothRamp(innovEma, 1.55f, 3.0f),
                    smoothRamp(velHint, 0.30f, 1.0f),
                    motionActivityHint.coerceIn(0f, 1f),
                    revBoost
                )
            }
            val qAccel = qAccelStill + (qAccelMoving - qAccelStill) * activity

            val dt2 = dt * dt
            val dt3 = dt2 * dt
            val dt4 = dt2 * dt2
            val q00 = 0.25f * dt4 * qAccel
            val q01 = 0.5f * dt3 * qAccel
            val q11 = dt2 * qAccel

            val pp00 = p00 + 2f * dt * p01 + dt2 * p11 + q00
            val pp01 = gamma * (p01 + dt * p11) + q01
            val pp11 = gamma * gamma * p11 + q11

            val s = (pp00 + rVar).coerceAtLeast(1e-10f)
            val k0 = pp00 / s
            val k1 = pp01 / s

            x = xPredEff + k0 * innovEff
            var vNext = (vPredEff + k1 * innovEff).coerceIn(-maxAbsVel, maxAbsVel)
            if (revBoost > 0f) {
                val reversalHorizonGuardSec = 0.022f
                val remToMeas = meas - x
                // Never extrapolate past an instantaneous step-to-rest reversal measurement.
                if (remToMeas * vNext > 0f && abs(vNext) * reversalHorizonGuardSec > abs(remToMeas)) {
                    vNext = (remToMeas / reversalHorizonGuardSec).coerceIn(-maxAbsVel, maxAbsVel)
                }
            }
            v = vNext

            p00 = ((1f - k0) * pp00).coerceAtLeast(1e-9f)
            p01 = (1f - k0) * pp01
            p11 = (pp11 - k1 * pp01).coerceAtLeast(1e-7f)

            return if (absInnov < microDeadband) 0f else absInnov / sqrt(s)
        }

        fun extrapolate(dtAheadSec: Float, linearHorizonSec: Float, tailTauSec: Float): Float {
            if (!initialized || dtAheadSec <= 0f) return x
            val effDt = if (dtAheadSec <= linearHorizonSec || tailTauSec <= 1e-5f) {
                minOf(dtAheadSec, linearHorizonSec)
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

    // Decoupled anisotropic Kalman filters calibrated for real mobile landmark jitter:
    //  - Lateral rays (rx, ry): sigma=0.0055 rad, calm still Q=0.006, controlled motion Q=2.6, microDeadband=0.0022 rad
    //  - Inverse depth (rho = 1/Z): heavy noise suppression, zero forward velocity extrapolation
    private val kfRx = ScalarCvKalman(
        baseMeasSigma = 0.0055f,
        qAccelStill = 0.006f,
        qAccelMoving = 2.6f,
        velDecayTauSec = 0.35f,
        huberThreshold = 0.24f,
        maxAbsVel = 3.5f,
        microDeadband = 0.0022f,
        enableReversalShed = true
    )
    private val kfRy = ScalarCvKalman(
        baseMeasSigma = 0.0055f,
        qAccelStill = 0.006f,
        qAccelMoving = 2.6f,
        velDecayTauSec = 0.35f,
        huberThreshold = 0.24f,
        maxAbsVel = 3.5f,
        microDeadband = 0.0022f,
        enableReversalShed = true
    )
    private val kfInvZ = ScalarCvKalman(
        baseMeasSigma = 0.070f,
        qAccelStill = 0.003f,
        qAccelMoving = 1.0f,
        velDecayTauSec = 0.16f,
        huberThreshold = 0.25f,
        maxAbsVel = 1.8f,
        microDeadband = 0.015f,
        enableReversalShed = false
    )

    private val maxTanAngle = tan(Math.toRadians(maxParallaxAngleDeg.toDouble())).toFloat()

    // Anchored filter state at `lastCameraExpNanos` (protected by @Synchronized).
    private var hasEverTracked = false
    private var lastCameraExpNanos = 0L
    private var lastCameraArrivalNanos = 0L
    private var lastValidCamQuat = Quat.IDENTITY
    private var lastTrackingMode = EyeTrackingMode.BINOCULAR
    private var lastYawDeg = 0f
    private var lastValidPitchDeg = Float.NaN
    private var pendingOutlierCount = 0
    private var pendingOutlierRx = 0f
    private var pendingOutlierRy = 0f
    private var pendingOutlierTimestampNanos = 0L
    private var consecutiveCorruptRejects = 0
    private var totalRejectedOutliers = 0

    // Render loop state
    private var currentRenderedEyeScreen = defaultEyeMeters
    private var renderVel = Vec3.ZERO
    private var lastRenderTimestampNanos = 0L
    private var lastRenderDeviceQuat: Quat? = null
    private var state: TrackingState = TrackingState.DEGRADING_TO_DEFAULT
    private var reacquireStartEye = defaultEyeMeters
    private var reacquireElapsedSec = 0f
    private var recentMotionActivity = 0f

    // Stream health & recovery damping for latency-aware lookahead gain scheduling.
    private var avgCameraIntervalSec = 0.033f
    private var avgPipelineLatencySec = 0.045f
    private var recoveryDampRemainingSec = 0f
    private var recoveryDampActiveDurationSec = 0f
    private var recoveryStrictOutlier = false
    private var recentDeviceGyroRadPerSec = 0f
    private var recentDeviceAngleExcursionRad = 0f
    private var deviceStillDurationSec = 0f

    // Angular limits: tiny tremor deadband (~0.07 deg) for raw gyro, wide-angle gyro clamps
    // supporting ±56° peeking during active tracking & 2.0s Edge-Hold.
    private val tremorDeadbandRad = Math.toRadians(0.07).toFloat()
    private val maxTrackingGyroDeltaRad = Math.toRadians(35.0).toFloat()
    private val maxEdgeHoldGyroDeltaRad = Math.toRadians(52.0).toFloat()
    // Minimum fraction of the exposure→render window that buffered raw gyro must cover.
    private val minRawGyroCoverage = 0.85f
    // Pipeline-stall threshold after last camera result arrival before entering EDGE_HOLD.
    private val cameraStallEdgeHoldSeconds = 0.35f
    // Depth-scaled angular visual correction limits (gyro forwarding stays 100% uncapped).
    private val maxHealthyVisualRaySpeedRadPerSec = 2.8f
    private val maxStationaryDegradedVisualRaySpeedRadPerSec = 2.20f
    private val maxHandheldDegradedVisualRaySpeedRadPerSec = 0.32f
    private val maxStationaryRecoveryRaySpeedRadPerSec = 1.85f
    private val stationaryDegradedVisualTauFloorSec = 0.020f
    private val handheldDegradedVisualTauFloorSec = 0.065f
    private val stationaryRecoveryTauFloorSec = 0.028f
    private val recoveryDampDurationSec = 0.85f
    private val stationaryRecoveryDurationSec = 0.25f
    private val recoveryDampMinSec = 0.12f
    private val stationaryRecoveryMinSec = 0.06f
    private val recoveryConvergedErrRad = 0.035f
    // Floor stays above KooimaProjection.PHYSICAL_MIN_EYE_Z_M (0.10m) so wide-angle
    // EDGE_HOLD gyro rotations up to 56 deg (Z = R * cos(56 deg)) preserve pure rigid rotation,
    // while camera filter Z keeps 0.22m floor and clampSafeEye preserves 3D radius >= 0.22m.
    private val minSafeEyeZMeters = 0.12f
    private val minSafeEyeRadiusMeters = 0.22f
    private val minFilterZMeters = 0.22f
    private val maxSafeEyeZMeters = 0.90f

    @Synchronized
    fun rejectedOutlierCount(): Int = totalRejectedOutliers

    // Photon-time prediction (Issue #7 P1): see [PredictionTuning].
    private val baseLinearHorizonSec = tuning.baseHorizonSec
    private val maxAdaptiveHorizonSec = maxOf(tuning.maxHorizonSec, tuning.baseHorizonSec)
    private val maxPhotonLeadSec = tuning.maxPhotonLeadSec.coerceAtLeast(0f)
    private val motionConfLowRadPerSec = tuning.motionConfLowRadPerSec
    private val motionConfHighRadPerSec = maxOf(tuning.motionConfHighRadPerSec, tuning.motionConfLowRadPerSec + 1e-3f)
    private val smoothTimeStillSec = tuning.smoothStillSec
    private val smoothTimeMovingSec = tuning.smoothMovingSec
    private val smoothLagCompensation = tuning.smoothLagCompensation.coerceIn(0f, 1f)

    private fun motionPredictionConfidence(raySpeedRadPerSec: Float): Float {
        if (!raySpeedRadPerSec.isFinite() || raySpeedRadPerSec <= motionConfLowRadPerSec) return 0f
        if (raySpeedRadPerSec >= motionConfHighRadPerSec) return 1f
        val u = (raySpeedRadPerSec - motionConfLowRadPerSec) / (motionConfHighRadPerSec - motionConfLowRadPerSec)
        return u * u * (3f - 2f * u)
    }

    private fun smoothRamp01(value: Float, low: Float, high: Float): Float {
        if (!value.isFinite() || value <= low) return 0f
        if (value >= high) return 1f
        val u = (value - low) / (high - low)
        return u * u * (3f - 2f * u)
    }

    /** Mirrors [ScalarCvKalman.extrapolate]'s effective time-ahead for telemetry. */
    private fun effectiveHorizonSec(dtAheadSec: Float, linearHorizonSec: Float, tailTauSec: Float): Float {
        if (dtAheadSec <= 0f) return 0f
        if (dtAheadSec <= linearHorizonSec || tailTauSec <= 1e-5f) {
            return minOf(dtAheadSec, linearHorizonSec)
        }
        val excess = dtAheadSec - linearHorizonSec
        return linearHorizonSec + tailTauSec * (1f - exp((-excess / tailTauSec).toDouble()).toFloat())
    }

    private var manualOverrideEye: Vec3? = null

    init {
        resetFiltersTo(defaultEyeMeters)
    }

    private fun resetFiltersTo(eye: Vec3) {
        val z = eye.z.coerceIn(minSafeEyeZMeters, 1.00f)
        kfRx.reset(eye.x / z)
        kfRy.reset(eye.y / z)
        kfInvZ.reset(1f / z)
    }

    private fun snapFiltersTo(eye: Vec3) {
        val z = eye.z.coerceIn(minSafeEyeZMeters, 1.00f)
        kfRx.snapTo(eye.x / z)
        kfRy.snapTo(eye.y / z)
        kfInvZ.snapTo(1f / z)
    }

    @Synchronized
    fun lastDepthMetersOrNull(): Float? {
        if (!hasEverTracked || !kfInvZ.initialized) return null
        return (1f / kfInvZ.x.coerceIn(1f / maxSafeEyeZMeters, 1f / minFilterZMeters))
            .coerceIn(minFilterZMeters, maxSafeEyeZMeters)
    }

    @Synchronized
    fun setManualOverride(eyeMeters: Vec3?) {
        manualOverrideEye = eyeMeters?.let { clampSafeEye(it) }
        renderVel = Vec3.ZERO
        lastRenderDeviceQuat = null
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
        depthNoiseScale: Float = 1.0f,
        arrivalTimestampNanos: Long = frameTimestampNanos,
        pitchDeg: Float = Float.NaN
    ) {
        if (manualOverrideEye != null) return

        if (hasEverTracked && lastCameraExpNanos > 0L && frameTimestampNanos <= lastCameraExpNanos) {
            return
        }

        val clampedRaw = clampSafeEye(rawEyeScreenMeters)
        val qCam = (deviceQuatAtFrame ?: Quat.IDENTITY).normalized()
        val safeArrivalNanos = maxOf(arrivalTimestampNanos, frameTimestampNanos)
        val pipelineLatSec = ((safeArrivalNanos - frameTimestampNanos) * 1e-9).toFloat().coerceIn(0f, 1.0f)

        val rawZ = clampedRaw.z.coerceIn(minSafeEyeZMeters, 1.00f)
        val obsRx = clampedRaw.x / rawZ
        val obsRy = clampedRaw.y / rawZ
        val obsInvZ = 1f / rawZ

        val wasDegrading = !hasEverTracked || state == TrackingState.DEGRADING_TO_DEFAULT

        if (!hasEverTracked || lastCameraExpNanos == 0L || wasDegrading) {
            snapFiltersTo(clampedRaw)
            reacquireStartEye = currentRenderedEyeScreen
            reacquireElapsedSec = 0f
            renderVel = Vec3.ZERO
            state = TrackingState.REACQUIRING
            hasEverTracked = true
            lastCameraExpNanos = frameTimestampNanos
            lastCameraArrivalNanos = safeArrivalNanos
            lastValidCamQuat = qCam
            if (lastRenderDeviceQuat == null && deviceQuatAtFrame != null) {
                lastRenderDeviceQuat = qCam
            }
            lastTrackingMode = trackingMode
            lastYawDeg = yawDeg
            lastValidPitchDeg = pitchDeg
            pendingOutlierCount = 0
            pendingOutlierTimestampNanos = 0L
            consecutiveCorruptRejects = 0
            avgCameraIntervalSec = 0.033f
            avgPipelineLatencySec = if (pipelineLatSec > 0f) pipelineLatSec else 0.045f
            recoveryDampRemainingSec = 0f
            recoveryDampActiveDurationSec = 0f
            recoveryStrictOutlier = false
            recentDeviceGyroRadPerSec = 0f
            recentDeviceAngleExcursionRad = 0f
            deviceStillDurationSec = 0f
            return
        }

        val dtSec = ((frameTimestampNanos - lastCameraExpNanos) * 1e-9).toFloat()
            .coerceIn(1e-3f, 0.50f)

        // 1. Pre-compute device-rotation-compensated filter base in LOCAL variables so any
        //    rejected outlier leaves filter state & lastCameraExpNanos strictly untouched (no
        //    double-gyro integration bug!).
        val deltaQuat = computeDeviceDeltaQuat(
            fromNanos = lastCameraExpNanos,
            toNanos = frameTimestampNanos,
            fromQuat = lastValidCamQuat,
            toQuat = deviceQuatAtFrame
        )
        val prevEye = reconstructEyeFromFilters()
        val rotatedPrev = if (deltaQuat != null) {
            clampSafeEye(deltaQuat.conjugate().rotate(prevEye))
        } else {
            prevEye
        }
        val rz = rotatedPrev.z.coerceIn(minSafeEyeZMeters, 1.00f)
        val baseRx = rotatedPrev.x / rz
        val baseRy = rotatedPrev.y / rz
        val baseInvZ = 1f / rz

        // 2. Atomic VIO consistency & velocity-scaled outlier gating.
        val predRx = baseRx + kfRx.v * dtSec.coerceAtMost(0.10f)
        val predRy = baseRy + kfRy.v * dtSec.coerceAtMost(0.10f)
        val rayJump = hypot((obsRx - predRx).toDouble(), (obsRy - predRy).toDouble()).toFloat()
        val pitchJumpDeg = if (pitchDeg.isFinite() && lastValidPitchDeg.isFinite()) {
            abs(pitchDeg - lastValidPitchDeg)
        } else {
            0f
        }
        val relDepthJump = abs(obsInvZ - baseInvZ) / baseInvZ.coerceAtLeast(1e-3f)

        // Corrupted ROI trap: MediaPipe keeps reporting inside a stale bounding box while pitch or
        // depth collapses dramatically relative to the gyro-predicted eye ray.
        val corruptedRoi = dtSec < 0.45f &&
            consecutiveCorruptRejects < 8 &&
            rayJump > 0.075f &&
            (pitchJumpDeg > 16f || relDepthJump > 0.30f)
        if (corruptedRoi) {
            consecutiveCorruptRejects++
            totalRejectedOutliers++
            return
        }

        // Physical velocity-scaled teleport gate: brisk head motion at ~10 fps legitimately moves
        // up to ~0.35 rad/frame, while stationary/short-dt single-frame spikes still trip cleanly.
        val maxAllowedRayStep = (0.16f + 2.0f * dtSec).coerceAtMost(0.60f)
        var corroboratedRecovery = false
        if (rayJump > maxAllowedRayStep) {
            val pendingDtSec = if (pendingOutlierTimestampNanos > 0L) {
                ((frameTimestampNanos - pendingOutlierTimestampNanos) * 1e-9).toFloat().coerceIn(0.01f, 0.35f)
            } else {
                0.10f
            }
            val recoverWindow = (0.16f + 2.0f * pendingDtSec).coerceAtMost(0.60f)
            val consistentWithPending = pendingOutlierCount > 0 &&
                hypot((obsRx - pendingOutlierRx).toDouble(), (obsRy - pendingOutlierRy).toDouble()).toFloat() < recoverWindow
            if (!consistentWithPending) {
                pendingOutlierRx = obsRx
                pendingOutlierRy = obsRy
                pendingOutlierTimestampNanos = frameTimestampNanos
                pendingOutlierCount = 1
                totalRejectedOutliers++
                return
            }
            corroboratedRecovery = true
        }
        val recoveringFromHold = state == TrackingState.EDGE_HOLD || state == TrackingState.OCCLUSION_HOLD
        val hadCorruptRejects = consecutiveCorruptRejects > 0
        pendingOutlierCount = 0
        pendingOutlierTimestampNanos = 0L
        consecutiveCorruptRejects = 0

        // Only now apply the gyro-rotated base to the Kalman state.
        if (deltaQuat != null) {
            kfRx.setPositionFromGyro(baseRx)
            kfRy.setPositionFromGyro(baseRy)
            kfInvZ.setPositionFromGyro(baseInvZ)
        }

        // 3. Anisotropic decoupled Kalman updates (single-layer Huber gating lives inside ScalarCvKalman).
        val confScale = (1f / confidence.coerceIn(0.35f, 1.0f))
        val effRayNoise = rayNoiseScale * confScale
        val effDepthNoise = depthNoiseScale * confScale

        val zRx = kfRx.predictAndUpdate(dtSec, obsRx, effRayNoise, recentMotionActivity)
        val zRy = kfRy.predictAndUpdate(dtSec, obsRy, effRayNoise, recentMotionActivity)
        if (corroboratedRecovery || hadCorruptRejects) {
            // Corrupted-ROI and outlier-teleport recoveries keep strict handheld-safe damping.
            kfRx.clearVelocity()
            kfRy.clearVelocity()
            recoveryDampActiveDurationSec = recoveryDampDurationSec
            recoveryDampRemainingSec = recoveryDampDurationSec
            recoveryStrictOutlier = true
        } else if (recoveringFromHold) {
            // Hold exits clear stale velocity; stationary head sweeps recover briskly while
            // active handheld rotation keeps the strict 0.32 rad/s anti-jump ceiling.
            kfRx.clearVelocity()
            kfRy.clearVelocity()
            recoveryStrictOutlier = false
            val dur = if (recentDeviceGyroRadPerSec > 0.18f && recentDeviceAngleExcursionRad > 0.12f) {
                recoveryDampDurationSec
            } else {
                stationaryRecoveryDurationSec
            }
            recoveryDampActiveDurationSec = dur
            recoveryDampRemainingSec = dur
        }
        val rayActivity = ((maxOf(zRx, zRy) - 2.0f) / 2.5f).coerceIn(0f, 1f)
        kfInvZ.predictAndUpdate(dtSec, obsInvZ, effDepthNoise, 0f)

        kfInvZ.x = kfInvZ.x.coerceIn(1f / maxSafeEyeZMeters, 1f / minFilterZMeters)
        kfRx.x = kfRx.x.coerceIn(-maxTanAngle, maxTanAngle)
        kfRy.x = kfRy.x.coerceIn(-maxTanAngle, maxTanAngle)

        val speedMag = hypot(kfRx.v.toDouble(), kfRy.v.toDouble()).toFloat()
        val instMotion = maxOf(rayActivity, ((speedMag - 0.08f) / 0.45f).coerceIn(0f, 1f))
        recentMotionActivity = recentMotionActivity * 0.75f + instMotion * 0.25f

        avgCameraIntervalSec = avgCameraIntervalSec * 0.75f + dtSec.coerceAtMost(0.25f) * 0.25f
        avgPipelineLatencySec = avgPipelineLatencySec * 0.75f + pipelineLatSec * 0.25f

        if (state == TrackingState.EDGE_HOLD || state == TrackingState.OCCLUSION_HOLD) {
            state = TrackingState.TRACKING
        } else if (state != TrackingState.REACQUIRING) {
            state = TrackingState.TRACKING
        }

        lastCameraExpNanos = frameTimestampNanos
        lastCameraArrivalNanos = safeArrivalNanos
        lastValidCamQuat = qCam
        lastTrackingMode = trackingMode
        lastYawDeg = yawDeg
        if (pitchDeg.isFinite()) {
            lastValidPitchDeg = pitchDeg
        }
    }

    /**
     * Notifies the fusion module that a camera frame completed with no valid face detection.
     * Enters 2.0s Edge-Hold with gyro continuation instead of snapping back to center.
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
     * Samples the OOSM gyro-reintegrated, critically-damped 3D eye pose for the current
     * 60fps/120fps render frame at `[renderTimestampNanos]` (`CLOCK_BOOTTIME`).
     *
     * @param photonLeadNanos expected delay from [renderTimestampNanos] until this frame's photons
     *   reach the display (vsync timestamp + pipeline depth − now). Head translation is predicted
     *   to that instant when motion is confidently detected; still heads keep the short bounded
     *   horizon so landmark noise is never amplified.
     */
    @Synchronized
    fun sampleForRender(
        renderTimestampNanos: Long,
        latestDeviceQuat: Quat? = null,
        photonLeadNanos: Long = 0L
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
        val arrivalAgeSec = if (lastCameraArrivalNanos > 0L) {
            ((renderTimestampNanos - lastCameraArrivalNanos) * 1e-9).toFloat().coerceAtLeast(0f)
        } else {
            camAgeSec
        }

        if (arrivalAgeSec > edgeHoldSeconds || camAgeSec > edgeHoldSeconds + 0.5f) {
            state = TrackingState.DEGRADING_TO_DEFAULT
        } else if (arrivalAgeSec > cameraStallEdgeHoldSeconds && state == TrackingState.TRACKING) {
            state = TrackingState.EDGE_HOLD
        }

        if (recoveryDampRemainingSec > 0f) {
            recoveryDampRemainingSec = (recoveryDampRemainingSec - dtRender).coerceAtLeast(0f)
            if (recoveryDampRemainingSec == 0f) {
                recoveryDampActiveDurationSec = 0f
                recoveryStrictOutlier = false
            }
        }

        // Stream-freshness gain scheduling: healthy <=55ms interval / <=85ms e2r keeps full
        // PR #11 photon lookahead; starved/high-latency streams smoothly taper extrapolation to 0.
        val intervalTrust = 1f - smoothRamp01(avgCameraIntervalSec, 0.055f, 0.100f)
        val latencyTrust = 1f - smoothRamp01(avgPipelineLatencySec, 0.085f, 0.145f)
        val ageTrust = 1f - smoothRamp01(camAgeSec, 0.110f, 0.175f)
        val recoveryTrust = if (recoveryDampRemainingSec > 0f) 0f else 1f
        val predictionTrust = minOf(intervalTrust, latencyTrust, ageTrust, recoveryTrust)

        // 1. Motion-gated photon-time lookahead scaled by predictionTrust. Only active during
        //    TRACKING; EDGE_HOLD & DEGRADING_TO_DEFAULT report 0 horizon.
        val isTracking = state == TrackingState.TRACKING
        val inEdgeHold = state == TrackingState.EDGE_HOLD || state == TrackingState.OCCLUSION_HOLD
        val photonLeadSec = (photonLeadNanos * 1e-9f).coerceIn(0f, maxPhotonLeadSec)
        val ageToPhotonSec = camAgeSec + photonLeadSec
        val motionConf = motionPredictionConfidence(hypot(kfRx.v.toDouble(), kfRy.v.toDouble()).toFloat())
        val lagCompSec = motionConf * smoothLagCompensation * smoothTimeMovingSec * predictionTrust
        val effBaseHorizonSec = baseLinearHorizonSec * predictionTrust
        val effMaxHorizonSec = maxAdaptiveHorizonSec * predictionTrust
        val effTailTauSec = 0.008f * predictionTrust
        val adaptiveHorizonSec = effBaseHorizonSec +
            motionConf * (minOf(ageToPhotonSec + lagCompSec, effMaxHorizonSec) - effBaseHorizonSec)
                .coerceAtLeast(0f)
        val lookaheadSec = if (lagCompSec > 0f) minOf(ageToPhotonSec + lagCompSec, effMaxHorizonSec)
            .coerceAtLeast(ageToPhotonSec) else ageToPhotonSec
        val rxExtrapolated = if (isTracking && predictionTrust > 1e-3f) {
            kfRx.extrapolate(lookaheadSec, linearHorizonSec = adaptiveHorizonSec, tailTauSec = effTailTauSec)
        } else if (isTracking) {
            kfRx.x
        } else {
            kfRx.extrapolate(camAgeSec, linearHorizonSec = 0.0f, tailTauSec = 0.015f * predictionTrust)
        }
        val ryExtrapolated = if (isTracking && predictionTrust > 1e-3f) {
            kfRy.extrapolate(lookaheadSec, linearHorizonSec = adaptiveHorizonSec, tailTauSec = effTailTauSec)
        } else if (isTracking) {
            kfRy.x
        } else {
            kfRy.extrapolate(camAgeSec, linearHorizonSec = 0.0f, tailTauSec = 0.015f * predictionTrust)
        }
        val predictionHorizonMs = if (isTracking && predictionTrust > 1e-3f) {
            effectiveHorizonSec(lookaheadSec, adaptiveHorizonSec, effTailTauSec) * 1000f
        } else {
            0f
        }
        // Zero forward velocity extrapolation on inverse depth so monocular Z jitter stays silent.
        val invZExtrapolated = kfInvZ.x.coerceIn(1f / maxSafeEyeZMeters, 1f / minFilterZMeters)
        val zAtExp = 1f / invZExtrapolated
        val eyeAtExp = clampSafeEye(Vec3(rxExtrapolated * zAtExp, ryExtrapolated * zAtExp, zAtExp))

        // 2. OOSM Fixed-Lag Raw Gyro Retro-Reintegration over [lastCameraExpNanos, renderTimestampNanos].
        var gyroPredicted = false
        var oosmGyroActive = false
        val activeGyroWindow = state != TrackingState.DEGRADING_TO_DEFAULT
        val predictedScreenEye: Vec3 = if (activeGyroWindow) {
            val maxAngle = if (inEdgeHold) maxEdgeHoldGyroDeltaRad else maxTrackingGyroDeltaRad
            val rawGyro = rawGyroBuffer
            val deltaResult = if (rawGyro != null && rawGyro.hasSamples()) {
                val res = rawGyro.integrateDeltaQuat(lastCameraExpNanos, renderTimestampNanos)
                // A truncated history (coverage < threshold) would silently under-rotate the eye
                // and snap back once the camera reacquires; prefer the absolute game-rotation
                // delta in that case and only accept partial raw coverage as a last resort.
                val coverageOk = res.coverageRatio >= minRawGyroCoverage || latestDeviceQuat == null
                if (res.intervalsIntegrated > 0 && coverageOk) {
                    oosmGyroActive = true
                    res.deltaQuat to res.angleRad
                } else {
                    null
                }
            } else {
                null
            }

            val fallbackDelta = if (deltaResult == null && latestDeviceQuat != null) {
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

        // 3. Zero-lag uncapped gyro-forwarding of BOTH rendered position and spring velocity,
        //    followed by analytic zero-overshoot C1 critically-damped spring with depth-scaled slew cap.
        var gyroForwardedCurrent = currentRenderedEyeScreen
        var gyroForwardedVel = renderVel

        var holdLastRenderQuat = false
        var stepGyroAngleRad = 0f
        if (oosmGyroActive && prevRenderNanos > 0L && renderTimestampNanos > prevRenderNanos) {
            val stepRes = rawGyroBuffer!!.integrateDeltaQuat(prevRenderNanos, renderTimestampNanos)
            stepGyroAngleRad = stepRes.angleRad
            if (stepRes.intervalsIntegrated > 0 && stepRes.angleRad > tremorDeadbandRad * 0.5f) {
                val qStepInv = stepRes.deltaQuat.conjugate()
                gyroForwardedCurrent = clampSafeEye(qStepInv.rotate(currentRenderedEyeScreen))
                gyroForwardedVel = qStepInv.rotate(renderVel)
            }
        } else if (!oosmGyroActive && latestDeviceQuat != null && activeGyroWindow) {
            val qNow = latestDeviceQuat.normalized()
            val qPrevRender = lastRenderDeviceQuat ?: lastValidCamQuat
            val stepDq = (qPrevRender.conjugate() * qNow).normalized()
            val stepAngle = stepDq.angularDistanceRad(Quat.IDENTITY)
            stepGyroAngleRad = stepAngle
            if (stepAngle > tremorDeadbandRad * 0.5f) {
                val qStepInv = stepDq.conjugate()
                gyroForwardedCurrent = clampSafeEye(qStepInv.rotate(currentRenderedEyeScreen))
                gyroForwardedVel = qStepInv.rotate(renderVel)
            } else if (lastRenderDeviceQuat != null) {
                // Keep reference quaternion anchored inside the deadband so slow continuous
                // rotation accumulates until crossing the deadband instead of being dropped.
                holdLastRenderQuat = true
            }
        }
        if (!holdLastRenderQuat && latestDeviceQuat != null) {
            lastRenderDeviceQuat = latestDeviceQuat.normalized()
        }

        val instDeviceOmegaRadPerSec = if (dtRender > 1e-4f) stepGyroAngleRad / dtRender else 0f
        val excursionDecay = exp((-dtRender / 1.00f).toDouble()).toFloat()
        recentDeviceAngleExcursionRad = recentDeviceAngleExcursionRad * excursionDecay + stepGyroAngleRad
        if (instDeviceOmegaRadPerSec >= 0.15f) {
            deviceStillDurationSec = 0f
        } else {
            deviceStillDurationSec = (deviceStillDurationSec + dtRender).coerceAtMost(2.0f)
        }
        val sustainedHandheldHold = smoothRamp01(recentDeviceAngleExcursionRad, 0.12f, 0.18f)
        val stillRelease = smoothRamp01(deviceStillDurationSec, 0.08f, 0.16f)
        val quickRelease = (1f - sustainedHandheldHold) * stillRelease
        val gyroDecayTau = 1.20f - (1.20f - 0.15f) * quickRelease
        val gyroEnvTau = if (instDeviceOmegaRadPerSec > recentDeviceGyroRadPerSec) 0.03f else gyroDecayTau
        val gyroEnvAlpha = 1f - exp((-dtRender / gyroEnvTau).toDouble()).toFloat()
        recentDeviceGyroRadPerSec += (instDeviceOmegaRadPerSec - recentDeviceGyroRadPerSec) * gyroEnvAlpha
        val handheldGyroFactor = smoothRamp01(recentDeviceGyroRadPerSec, 0.18f, 0.36f)

        val depthRef = gyroForwardedCurrent.z.coerceIn(minSafeEyeZMeters, maxSafeEyeZMeters)
        val minHold = if (recoveryStrictOutlier) recoveryDampMinSec else stationaryRecoveryMinSec
        if (recoveryDampRemainingSec > 0f &&
            recoveryDampRemainingSec <= (recoveryDampActiveDurationSec - minHold)
        ) {
            val ex = predictedScreenEye.x - gyroForwardedCurrent.x
            val ey = predictedScreenEye.y - gyroForwardedCurrent.y
            val ez = predictedScreenEye.z - gyroForwardedCurrent.z
            val errRad = sqrt(ex * ex + ey * ey + ez * ez) / depthRef
            if (errRad < recoveryConvergedErrRad) {
                recoveryDampRemainingSec = 0f
                recoveryDampActiveDurationSec = 0f
                recoveryStrictOutlier = false
            }
        }

        val headSpeed = hypot(kfRx.v.toDouble(), kfRy.v.toDouble()).toFloat()
        val moveFactor = maxOf(
            (headSpeed / 0.25f).coerceIn(0f, 1f),
            recentMotionActivity
        )
        val healthyTau = smoothTimeStillSec - (smoothTimeStillSec - smoothTimeMovingSec) * moveFactor
        val effDegradedTauFloor = stationaryDegradedVisualTauFloorSec +
            (handheldDegradedVisualTauFloorSec - stationaryDegradedVisualTauFloorSec) * handheldGyroFactor
        val effDegradedMaxRaySpeed = maxStationaryDegradedVisualRaySpeedRadPerSec +
            (maxHandheldDegradedVisualRaySpeedRadPerSec - maxStationaryDegradedVisualRaySpeedRadPerSec) * handheldGyroFactor
        val recFactor = if (recoveryStrictOutlier) 1f else handheldGyroFactor
        val recTauFloor = stationaryRecoveryTauFloorSec +
            (handheldDegradedVisualTauFloorSec - stationaryRecoveryTauFloorSec) * recFactor
        val recMaxRaySpeed = maxStationaryRecoveryRaySpeedRadPerSec +
            (maxHandheldDegradedVisualRaySpeedRadPerSec - maxStationaryRecoveryRaySpeedRadPerSec) * recFactor
        val smoothTimeSec = if (recoveryDampRemainingSec > 0f) {
            maxOf(healthyTau, recTauFloor)
        } else {
            healthyTau + (maxOf(healthyTau, effDegradedTauFloor) - healthyTau) * (1f - predictionTrust)
        }
        val maxRaySpeed = if (recoveryDampRemainingSec > 0f) {
            recMaxRaySpeed
        } else {
            effDegradedMaxRaySpeed +
                (maxHealthyVisualRaySpeedRadPerSec - effDegradedMaxRaySpeed) * predictionTrust
        }
        val maxVisualSpeedMps = maxRaySpeed * depthRef

        val targetEye: Vec3 = when (state) {
            TrackingState.TRACKING -> {
                val (pos, vel) = monotonicSmoothDamp3D(
                    current = gyroForwardedCurrent,
                    target = predictedScreenEye,
                    velocity = gyroForwardedVel,
                    dtSec = dtRender,
                    smoothTimeSec = smoothTimeSec,
                    maxSpeedMps = maxVisualSpeedMps
                )
                renderVel = vel
                pos
            }
            TrackingState.EDGE_HOLD, TrackingState.OCCLUSION_HOLD -> {
                val (pos, vel) = monotonicSmoothDamp3D(
                    current = gyroForwardedCurrent,
                    target = predictedScreenEye,
                    velocity = gyroForwardedVel,
                    dtSec = dtRender,
                    smoothTimeSec = maxOf(0.045f, smoothTimeSec),
                    maxSpeedMps = maxVisualSpeedMps
                )
                renderVel = vel
                pos
            }
            TrackingState.REACQUIRING -> {
                reacquireElapsedSec += dtRender
                val u = (reacquireElapsedSec / reacquireBlendSeconds).coerceIn(0f, 1f)
                val smoothU = u * u * (3f - 2f * u)
                if (u >= 1f) {
                    state = TrackingState.TRACKING
                }
                renderVel = Vec3.ZERO
                Vec3.lerp(reacquireStartEye, predictedScreenEye, smoothU)
            }
            TrackingState.DEGRADING_TO_DEFAULT -> {
                renderVel = Vec3.ZERO
                dampToward(
                    currentRenderedEyeScreen,
                    defaultEyeMeters,
                    dtRender,
                    degradeTimeConstantSeconds
                )
            }
            TrackingState.MANUAL_PREVIEW -> {
                renderVel = Vec3.ZERO
                currentRenderedEyeScreen
            }
        }

        currentRenderedEyeScreen = clampSafeEye(targetEye)
        return FusedEyeState(
            eyeScreenMeters = currentRenderedEyeScreen,
            state = state,
            lastCameraSampleAgeMs = camAgeSec * 1000f,
            gyroPredicted = gyroPredicted,
            trackingMode = lastTrackingMode,
            yawDeg = lastYawDeg,
            oosmGyroActive = oosmGyroActive,
            predictionHorizonMs = predictionHorizonMs
        )
    }

    @Synchronized
    fun reset() {
        resetFiltersTo(defaultEyeMeters)
        hasEverTracked = false
        lastCameraExpNanos = 0L
        lastCameraArrivalNanos = 0L
        lastRenderTimestampNanos = 0L
        lastValidCamQuat = Quat.IDENTITY
        lastRenderDeviceQuat = null
        currentRenderedEyeScreen = defaultEyeMeters
        renderVel = Vec3.ZERO
        lastTrackingMode = EyeTrackingMode.BINOCULAR
        lastYawDeg = 0f
        lastValidPitchDeg = Float.NaN
        recentMotionActivity = 0f
        pendingOutlierCount = 0
        pendingOutlierRx = 0f
        pendingOutlierRy = 0f
        pendingOutlierTimestampNanos = 0L
        consecutiveCorruptRejects = 0
        totalRejectedOutliers = 0
        avgCameraIntervalSec = 0.033f
        avgPipelineLatencySec = 0.045f
        recoveryDampRemainingSec = 0f
        recoveryDampActiveDurationSec = 0f
        recoveryStrictOutlier = false
        recentDeviceGyroRadPerSec = 0f
        recentDeviceAngleExcursionRad = 0f
        deviceStillDurationSec = 0f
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
        val z = (1f / kfInvZ.x.coerceIn(1f / maxSafeEyeZMeters, 1f / minFilterZMeters))
        return Vec3(kfRx.x * z, kfRy.x * z, z)
    }

    /**
     * C1-smooth critically-damped 2nd-order spring with analytic zero-overshoot velocity clamping
     * and visual slew-rate limiting. Handheld device rotation is forwarded ahead of this step with
     * zero cap or lag, while visual target reversals shed excess momentum without overshooting.
     */
    private fun monotonicSmoothDamp3D(
        current: Vec3,
        target: Vec3,
        velocity: Vec3,
        dtSec: Float,
        smoothTimeSec: Float,
        maxSpeedMps: Float
    ): Pair<Vec3, Vec3> {
        val tau = smoothTimeSec.coerceAtLeast(1e-3f)
        val omega = 2f / tau

        // Analytic zero-overshoot condition for a critically-damped spring:
        // dx(t) = (dx0 + (v0 + omega*dx0)*t)*exp(-omega*t) never crosses 0 iff
        // v0 lies between 0 and omega*(target - current). Steady ramps sit at
        // 0.5*omega*err, so normal tracking remains C1-smooth while stops and
        // target reversals shed excess momentum immediately with zero overshoot.
        fun clampVelAxis(v: Float, err: Float): Float =
            if (err >= 0f) v.coerceIn(0f, omega * err) else v.coerceIn(omega * err, 0f)

        val vx0 = clampVelAxis(velocity.x, target.x - current.x)
        val vy0 = clampVelAxis(velocity.y, target.y - current.y)
        val vz0 = clampVelAxis(velocity.z, target.z - current.z)

        val x = omega * dtSec
        val expFactor = 1f / (1f + x + 0.48f * x * x + 0.235f * x * x * x)

        val dx = current.x - target.x
        val dy = current.y - target.y
        val dz = current.z - target.z

        val tx = (vx0 + omega * dx) * dtSec
        val ty = (vy0 + omega * dy) * dtSec
        val tz = (vz0 + omega * dz) * dtSec

        var nvx = (vx0 - omega * tx) * expFactor
        var nvy = (vy0 - omega * ty) * expFactor
        var nvz = (vz0 - omega * tz) * expFactor

        var px = target.x + (dx + tx) * expFactor
        var py = target.y + (dy + ty) * expFactor
        var pz = target.z + (dz + tz) * expFactor

        val sx = px - current.x
        val sy = py - current.y
        val sz = pz - current.z
        val stepLen = sqrt(sx * sx + sy * sy + sz * sz)
        val maxStep = maxSpeedMps * dtSec
        if (stepLen > maxStep && stepLen > 1e-9f) {
            val scale = maxStep / stepLen
            px = current.x + sx * scale
            py = current.y + sy * scale
            pz = current.z + sz * scale
            nvx *= scale
            nvy *= scale
            nvz *= scale
        }
        return Vec3(px, py, pz) to Vec3(nvx, nvy, nvz)
    }

    private fun dampToward(current: Vec3, target: Vec3, dt: Float, tau: Float): Vec3 {
        val alpha = 1f - exp((-dt / tau.coerceAtLeast(1e-3f)).toDouble()).toFloat()
        return Vec3.lerp(current, target, alpha)
    }

    private fun clampSafeEye(eye: Vec3): Vec3 {
        var z = eye.z.coerceIn(minSafeEyeZMeters, maxSafeEyeZMeters)
        val maxLateral = z * maxTanAngle
        var x = eye.x.coerceIn(-maxLateral, maxLateral)
        var y = eye.y.coerceIn(-maxLateral, maxLateral)
        val r = sqrt(x * x + y * y + z * z)
        if (r in 1e-6f..minSafeEyeRadiusMeters) {
            val scale = minSafeEyeRadiusMeters / r
            x *= scale
            y *= scale
            z *= scale
        }
        return Vec3(x, y, z)
    }
}
