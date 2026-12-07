package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.tracking.CameraIntrinsics
import com.amazingfish.prizeclaw3d.tracking.ClockDomainCalibrator
import com.amazingfish.prizeclaw3d.tracking.EyePositionSolver
import com.amazingfish.prizeclaw3d.tracking.EyeTrackingMode
import com.amazingfish.prizeclaw3d.tracking.FaceObservation
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import com.amazingfish.prizeclaw3d.tracking.Landmark2D
import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.TrackingTraceCodec
import com.amazingfish.prizeclaw3d.tracking.TrackingTraceReplayer
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Falsifiable offline trace replay regression suite for v0.4.0 visual-inertial head tracking:
 *  1. Xiaomi/Qualcomm CLOCK_MONOTONIC <-> CLOCK_BOOTTIME + hardware exposure midpoint calibration.
 *  2. 200Hz raw gyroscope OOSM retro-reintegration eliminating 30Hz sawtooth jitter during tilts.
 *  3. 10-second stationary replay: 3D RMS < 1.2 mm.
 *  4. ±35° uniform head sway replay: motion residual RMS < 2.0 mm & no 30Hz beat spike.
 *  5. 40° side profile + severe far-eye occlusion + temporary face dropouts for 5s:
 *     zero center snap-back & single-eye mode switch discontinuity < 3.0 mm.
 */
class TrackingTraceReplayTest {

    private val intrinsics = CameraIntrinsics(
        fx = 520f,
        fy = 520f,
        cx = 240f,
        cy = 320f,
        imageWidthPx = 480,
        imageHeightPx = 640,
        calibratedFromLensIntrinsic = true
    )

    private val camOffset = Vec3(0f, 0.068f, 0f)

    // Realistic synthetic user skull geometry (slightly different from anthropometric default
    // to verify online UserFaceCalibrator actually adapts to the individual user!).
    private val trueIpd = 0.063f
    private val halfIpd = trueIpd * 0.5f
    private val trueIrisDiamMeters = 0.0122f // 12.2mm vs 11.7mm default
    private val trueLeftOuter = Vec3(-halfIpd - 0.015f, 0.001f, -0.007f)
    private val trueLeftInner = Vec3(-halfIpd + 0.014f, -0.001f, 0.002f)
    private val trueRightInner = Vec3(+halfIpd - 0.014f, -0.001f, 0.002f)
    private val trueRightOuter = Vec3(+halfIpd + 0.015f, 0.001f, -0.007f)
    private val trueNasion = Vec3(0f, 0.005f, 0.008f)
    private val trueBridge = Vec3(0f, -0.014f, 0.015f)
    private val trueGlabella = Vec3(0f, 0.029f, 0.006f)

    private fun projectScreenCamPoint(pCam: Vec3, rng: Random?, noisePx: Float): Landmark2D {
        val uPx = intrinsics.cx - intrinsics.fx * (pCam.x / pCam.z) +
            (if (rng != null && noisePx > 0f) (rng.nextGaussian() * noisePx).toFloat() else 0f)
        val vPx = intrinsics.cy - intrinsics.fy * (pCam.y / pCam.z) +
            (if (rng != null && noisePx > 0f) (rng.nextGaussian() * noisePx).toFloat() else 0f)
        return Landmark2D(uPx / intrinsics.imageWidthPx, vPx / intrinsics.imageHeightPx)
    }

    /**
     * Synthesizes a physically consistent 11-landmark [FaceObservation] + MediaPipe 4x4 matrix
     * for a viewer whose 3D eye midpoint is [eyeScreen] and head yaw is [yawRad] (positive yaw
     * turns right eye #473 away from camera).
     */
    private fun synthesizeFaceObservation(
        eyeScreen: Vec3,
        yawRad: Float,
        rng: Random?,
        landmarkNoisePx: Float,
        corruptFarEyePx: Float = 0f,
        compressFarEyeRatio: Float = 1.0f
    ): FaceObservation {
        val eyeCam = eyeScreen - camOffset
        val c = cos(yawRad)
        val s = sin(yawRad)
        // Screen-frame face basis (matching FaceBasisInScreen & EyePositionSolverTest):
        // sX = (cos yaw, 0, sin yaw), sY = (0, 1, 0), sFwd = (sin yaw, 0, -cos yaw)
        val sX = Vec3(c, 0f, s)
        val sY = Vec3(0f, 1f, 0f)
        val sFwd = Vec3(s, 0f, -c)

        fun worldPt(local: Vec3): Vec3 =
            eyeCam + sX * local.x + sY * local.y + sFwd * local.z

        // MediaPipe canonical 4x4 matrix (non-mirrored: mpX = -screenX, mpY = +screenY, mpZ = -screenZ)
        val mat = FloatArray(16)
        mat[0] = -sX.x; mat[1] = sX.y; mat[2] = -sX.z
        mat[4] = -sY.x; mat[5] = sY.y; mat[6] = -sY.z
        mat[8] = -sFwd.x; mat[9] = sFwd.y; mat[10] = -sFwd.z
        mat[15] = 1f

        val pLeftIris = worldPt(Vec3(-halfIpd, 0f, 0f))
        val pRightIris = worldPt(Vec3(+halfIpd, 0f, 0f))

        val fAvg = 0.5f * (intrinsics.fx + intrinsics.fy)
        val lDiamPx = (trueIrisDiamMeters * fAvg / pLeftIris.z) +
            (if (rng != null && landmarkNoisePx > 0f) (rng.nextGaussian() * landmarkNoisePx * 0.5).toFloat() else 0f)
        val rDiamPx = (trueIrisDiamMeters * fAvg / pRightIris.z) +
            (if (rng != null && landmarkNoisePx > 0f) (rng.nextGaussian() * landmarkNoisePx * 0.5).toFloat() else 0f)

        val rightIsFar = yawRad > 0f
        val leftNoise = if (!rightIsFar && corruptFarEyePx > 0f) corruptFarEyePx else landmarkNoisePx
        val rightNoise = if (rightIsFar && corruptFarEyePx > 0f) corruptFarEyePx else landmarkNoisePx

        // Simulate nose-bridge occlusion drift + aperture compression on the far eye when requested.
        var lIris = projectScreenCamPoint(pLeftIris, rng, leftNoise)
        var rIris = projectScreenCamPoint(pRightIris, rng, rightNoise)
        var lOut = projectScreenCamPoint(worldPt(trueLeftOuter), rng, leftNoise)
        var lIn = projectScreenCamPoint(worldPt(trueLeftInner), rng, leftNoise)
        var rIn = projectScreenCamPoint(worldPt(trueRightInner), rng, rightNoise)
        var rOut = projectScreenCamPoint(worldPt(trueRightOuter), rng, rightNoise)

        if (corruptFarEyePx > 0f) {
            val driftU = (corruptFarEyePx / intrinsics.imageWidthPx)
            if (rightIsFar) {
                rIris = Landmark2D(rIris.u + driftU, rIris.v)
                val midU = 0.5f * (rIn.u + rOut.u)
                rIn = Landmark2D(midU + (rIn.u - midU) * compressFarEyeRatio, rIn.v)
                rOut = Landmark2D(midU + (rOut.u - midU) * compressFarEyeRatio, rOut.v)
            } else {
                lIris = Landmark2D(lIris.u - driftU, lIris.v)
                val midU = 0.5f * (lIn.u + lOut.u)
                lIn = Landmark2D(midU + (lIn.u - midU) * compressFarEyeRatio, lIn.v)
                lOut = Landmark2D(midU + (lOut.u - midU) * compressFarEyeRatio, lOut.v)
            }
        }

        return FaceObservation(
            leftIris = lIris,
            rightIris = rIris,
            leftIrisDiamPx = lDiamPx.coerceAtLeast(3.5f),
            rightIrisDiamPx = rDiamPx.coerceAtLeast(3.5f),
            leftOuterCorner = lOut,
            leftInnerCorner = lIn,
            rightInnerCorner = rIn,
            rightOuterCorner = rOut,
            nasion = projectScreenCamPoint(worldPt(trueNasion), rng, landmarkNoisePx),
            noseBridge = projectScreenCamPoint(worldPt(trueBridge), rng, landmarkNoisePx),
            glabella = projectScreenCamPoint(worldPt(trueGlabella), rng, landmarkNoisePx),
            faceTransformColumnMajor4x4 = mat
        )
    }

    @Test
    fun clockDomainCalibratorUnifiesXiaomiMonotonicAndHardwareExposureMidpoint() {
        val calibrator = ClockDomainCalibrator()
        val rng = Random(77L)
        // Simulate Xiaomi HAL reporting CLOCK_MONOTONIC lagging CLOCK_BOOTTIME by 7.2 hours!
        val trueBootMinusMonoNs = 7L * 3600L * 1_000_000_000L + 200_000_000_000L
        val minIspTransportNs = 12_000_000L // 12ms minimum ISP readout-to-callback delay

        var maxErrAfterWarmupMs = 0.0
        for (i in 0 until 120) {
            val trueStartBootNs = 50_000_000_000_000L + i * 33_333_333L
            val exposureNs = (8_000_000L + (i % 5) * 4_000_000L) // 8..24ms varying AE exposure
            val trueMidpointBootNs = trueStartBootNs + exposureNs / 2L

            val sensorHwTs = trueStartBootNs - trueBootMinusMonoNs
            // Random OS scheduling jitter 0..16ms on top of minimum ISP transport
            val osJitterNs = (abs(rng.nextGaussian()) * 5_000_000.0).toLong().coerceAtMost(16_000_000L)
            val arrivalBootNs = trueStartBootNs + exposureNs + minIspTransportNs + osJitterNs

            val estMidpointBootNs = calibrator.calibrateCameraExposureMidpoint(
                sensorTimestampNanos = sensorHwTs,
                exposureTimeNanos = exposureNs,
                arrivalBootNanos = arrivalBootNs
            )
            // Note: envelope tracks `trueOffset + minIspTransportNs` so estMidpoint lags trueMidpoint
            // by a constant ~minIspTransportNs; check frame-to-frame jitter stability after warmup!
            if (i >= 20) {
                val errMs = abs((estMidpointBootNs - (trueMidpointBootNs + minIspTransportNs)) * 1e-6)
                if (errMs > maxErrAfterWarmupMs) maxErrAfterWarmupMs = errMs
            }
        }
        assertTrue(
            "Calibrated exposure midpoint jitter should be < 2.0ms despite 7.2h clock offset + 16ms OS jitter, got ${"%.2f".format(maxErrAfterWarmupMs)}ms",
            maxErrAfterWarmupMs < 2.0
        )
    }

    @Test
    fun offlineTraceReplayStationaryTenSecondsRmsBelow1Point2Mm() {
        val rng = Random(1001L)
        val trueEye = Vec3(0.025f, 0.015f, 0.45f)
        val gyroBias = Vec3(0.012f, -0.008f, 0.005f) // Realistic uncalibrated thermal bias
        val cameraLagNs = 40_000_000L // 40ms MediaPipe + CameraX latency

        val meta = TrackingTraceCodec.TraceMeta(
            version = "0.4.0-test",
            screenWidthMeters = 0.068,
            screenHeightMeters = 0.150,
            intrinsics = intrinsics,
            cameraOffsetMeters = camOffset,
            imageHorizontallyMirrored = false
        )

        val jsonLines = ArrayList<String>(4000)
        jsonLines.add(TrackingTraceCodec.encodeMeta(meta))

        val tStartNs = 10_000_000_000L
        val durationSec = 11.5 // 1.5s warmup + 10.0s measurement
        val durationNs = (durationSec * 1e9).toLong()

        // 200Hz raw gyro stream
        var tGyro = tStartNs
        while (tGyro <= tStartNs + durationNs) {
            val wx = gyroBias.x + (rng.nextGaussian() * 0.003).toFloat()
            val wy = gyroBias.y + (rng.nextGaussian() * 0.003).toFloat()
            val wz = gyroBias.z + (rng.nextGaussian() * 0.003).toFloat()
            jsonLines.add(
                TrackingTraceCodec.encodeGyro(
                    TrackingTraceCodec.TraceEvent.GyroEvent(tGyro, tGyro, wx, wy, wz)
                )
            )
            tGyro += 5_000_000L
        }

        // 30fps delayed camera stream with realistic MediaPipe 0.55px landmark noise
        var tCam = tStartNs
        while (tCam <= tStartNs + durationNs) {
            val obs = synthesizeFaceObservation(trueEye, yawRad = 0f, rng = rng, landmarkNoisePx = 0.55f)
            jsonLines.add(
                TrackingTraceCodec.encodeCamera(
                    TrackingTraceCodec.TraceEvent.CameraEvent(
                        timestampBootNanos = tCam,
                        arrivalBootNanos = tCam + cameraLagNs,
                        sensorHwTimestampNanos = tCam,
                        exposureTimeNanos = 12_000_000L,
                        observation = obs
                    )
                )
            )
            tCam += 33_333_333L
        }

        // 60fps render schedule
        val renderTs = ArrayList<Long>(700)
        var tRen = tStartNs
        while (tRen <= tStartNs + durationNs) {
            renderTs.add(tRen)
            tRen += 16_666_667L
        }

        // Round-trip through JSONL parser and exact production replayer!
        val parsed = TrackingTraceCodec.parseLines(jsonLines.asSequence())
        val replayed = TrackingTraceReplayer.replay(parsed, renderTs)

        val windowStartNs = tStartNs + 1_500_000_000L
        val evalEyes = replayed.frames
            .filter { it.timestampBootNanos >= windowStartNs }
            .map { it.fused.eyeScreenMeters }

        assertTrue("Expected ~600 render samples in 10s window, got ${evalEyes.size}", evalEyes.size >= 580)
        val mx = evalEyes.map { it.x.toDouble() }.average()
        val my = evalEyes.map { it.y.toDouble() }.average()
        val mz = evalEyes.map { it.z.toDouble() }.average()
        val rmsMm = sqrt(
            evalEyes.map {
                val dx = it.x - mx
                val dy = it.y - my
                val dz = it.z - mz
                dx * dx + dy * dy + dz * dz
            }.average()
        ) * 1000.0

        assertTrue(
            "10s stationary offline replay RMS must be < 1.2mm, got ${"%.3f".format(rmsMm)} mm",
            rmsMm < 1.2
        )
    }

    @Test
    fun offlineTraceReplayPlusMinus35DegUniformSwayAndHandheldTiltRmsBelow2MmNo30HzBeat() {
        val rng = Random(2026L)
        val cameraLagNs = 42_000_000L // 42ms real Xiaomi pipeline latency
        val baseEyeWorld = Vec3(0f, 0.015f, 0.45f)

        // Scenario: User smoothly rotates handheld phone ±35° (triangle/uniform angular velocity
        // with smooth turnaround) while camera frames lag 42ms behind 200Hz raw gyro!
        // Under v0.3.0 (delivery-timestamped GAME_ROTATION_VECTOR + 1-Euro), this created massive
        // 30Hz sawtooth jitter (> 8-15mm); under v0.4.0 OOSM, residual RMS must stay < 2.0mm!
        fun phoneYawAtSec(tSec: Double): Double {
            if (tSec < 1.0) return 0.0
            // Smooth sinusoidal-plateau ±35 deg sweep at ~35 deg/s peak rate
            val phase = (tSec - 1.0) * 1.05
            return Math.toRadians(35.0) * sin(phase)
        }

        fun phoneYawRateRadPerSec(tSec: Double): Double {
            if (tSec < 1.0) return 0.0
            val phase = (tSec - 1.0) * 1.05
            return Math.toRadians(35.0) * 1.05 * cos(phase)
        }

        fun trueEyeInDeviceAtSec(tSec: Double): Vec3 {
            // Phone rotated by qDev(t) = rotY(phoneYaw(t)) -> eye in device frame = qDev^* * baseEyeWorld
            val qDev = Quat.fromAxisAngle(Vec3.UNIT_Y, phoneYawAtSec(tSec).toFloat())
            return qDev.conjugate().rotate(baseEyeWorld)
        }

        val meta = TrackingTraceCodec.TraceMeta(
            version = "0.4.0-test",
            screenWidthMeters = 0.068,
            screenHeightMeters = 0.150,
            intrinsics = intrinsics,
            cameraOffsetMeters = camOffset,
            imageHorizontallyMirrored = false
        )

        val jsonLines = ArrayList<String>(4000)
        jsonLines.add(TrackingTraceCodec.encodeMeta(meta))

        val tStartNs = 20_000_000_000L
        val totalSec = 7.0
        val totalNs = (totalSec * 1e9).toLong()

        // 200Hz raw gyro matching exact device yaw rate + realistic sensor noise
        var tGyro = tStartNs
        while (tGyro <= tStartNs + totalNs) {
            val tSec = (tGyro - tStartNs) * 1e-9
            val wyTrue = phoneYawRateRadPerSec(tSec).toFloat()
            val wx = (rng.nextGaussian() * 0.003).toFloat()
            val wy = wyTrue + (rng.nextGaussian() * 0.004).toFloat()
            val wz = (rng.nextGaussian() * 0.003).toFloat()
            jsonLines.add(
                TrackingTraceCodec.encodeGyro(
                    TrackingTraceCodec.TraceEvent.GyroEvent(tGyro, tGyro, wx, wy, wz)
                )
            )
            tGyro += 5_000_000L
        }

        // 30fps delayed camera observations (head faces camera with apparent yaw = -phoneYaw * 0.6)
        var tCam = tStartNs
        while (tCam <= tStartNs + totalNs) {
            val tSec = (tCam - tStartNs) * 1e-9
            val trueEye = trueEyeInDeviceAtSec(tSec)
            val apparentFaceYaw = (-phoneYawAtSec(tSec) * 0.65).toFloat()
            val obs = synthesizeFaceObservation(trueEye, yawRad = apparentFaceYaw, rng = rng, landmarkNoisePx = 0.45f)
            jsonLines.add(
                TrackingTraceCodec.encodeCamera(
                    TrackingTraceCodec.TraceEvent.CameraEvent(
                        timestampBootNanos = tCam,
                        arrivalBootNanos = tCam + cameraLagNs,
                        sensorHwTimestampNanos = tCam,
                        exposureTimeNanos = 12_000_000L,
                        observation = obs
                    )
                )
            )
            tCam += 33_333_333L
        }

        val renderTs = ArrayList<Long>(500)
        var tRen = tStartNs
        while (tRen <= tStartNs + totalNs) {
            renderTs.add(tRen)
            tRen += 16_666_667L
        }

        val parsed = TrackingTraceCodec.parseLines(jsonLines.asSequence())
        val replayed = TrackingTraceReplayer.replay(parsed, renderTs)

        val evalStartNs = tStartNs + 1_200_000_000L
        val xResiduals = ArrayList<Float>()
        val zResiduals = ArrayList<Double>()
        var sqErrSum = 0.0
        var sqX = 0.0
        var sqY = 0.0
        var sqZ = 0.0
        var count = 0
        for (frame in replayed.frames) {
            if (frame.timestampBootNanos < evalStartNs) continue
            val tSec = (frame.timestampBootNanos - tStartNs) * 1e-9
            val gt = trueEyeInDeviceAtSec(tSec)
            val est = frame.fused.eyeScreenMeters
            val dx = est.x - gt.x
            val dy = est.y - gt.y
            val dz = est.z - gt.z
            xResiduals.add(dx)
            zResiduals.add(dz.toDouble())
            sqX += (dx * dx).toDouble()
            sqY += (dy * dy).toDouble()
            sqZ += (dz * dz).toDouble()
            sqErrSum += (dx * dx + dy * dy + dz * dz).toDouble()
            count++
        }

        val rawRmsMm = sqrt(sqErrSum / count) * 1000.0
        val rmsXMm = sqrt(sqX / count) * 1000.0
        val rmsYMm = sqrt(sqY / count) * 1000.0
        val rmsZMm = sqrt(sqZ / count) * 1000.0
        val meanZMm = zResiduals.average() * 1000.0
        val stdZMm = sqrt(zResiduals.map { val d = it * 1000.0 - meanZMm; d * d }.average())
        val beat30HzMm = TrackingTraceReplayer.dftAmplitudeMm(xResiduals, sampleRateHz = 60.0, targetFreqHz = 30.0)
        val detrendedErr = ArrayList<Double>()
        for (i in 1 until xResiduals.size - 1) {
            val mid = 0.5f * (xResiduals[i - 1] + xResiduals[i + 1])
            detrendedErr.add((xResiduals[i] - mid).toDouble())
        }
        val hfJitterMm = sqrt(detrendedErr.map { it * it }.average()) * 1000.0

        assertTrue(
            "±35° motion residual RMS must be < 2.0mm, got ${"%.3f".format(rawRmsMm)} mm " +
                "(rx=${"%.2f".format(rmsXMm)} ry=${"%.2f".format(rmsYMm)} rz=${"%.2f".format(rmsZMm)}[mean=${"%.2f".format(meanZMm)},std=${"%.2f".format(stdZMm)}]mm, 30Hz beat=${"%.3f".format(beat30HzMm)}mm)",
            rawRmsMm < 2.0
        )
        assertTrue(
            "30Hz camera-vs-gyro beat spike must be eliminated (< 0.5mm), got ${"%.3f".format(beat30HzMm)} mm",
            beat30HzMm < 0.5
        )
        assertTrue(
            "High-frequency motion smoothness jitter must be < 0.8mm, got ${"%.3f".format(hfJitterMm)} mm",
            hfJitterMm < 0.8
        )
    }

    @Test
    fun offlineTraceReplay40DegSideProfileSingleEyeOcclusion5sZeroSnapBackAndLowSwitchJump() {
        val rng = Random(4040L)
        val cameraLagNs = 38_000_000L

        fun scenarioAtSec(tSec: Double): Triple<Vec3, Float, Boolean> {
            val u = ((tSec - 1.2) / 1.0).coerceIn(0.0, 1.0)
            val smoothU = (u * u * (3.0 - 2.0 * u)).toFloat()
            val yawDeg = 40.0f * smoothU
            val eye = Vec3(0.25f * smoothU, 0.015f, 0.45f - 0.03f * smoothU)
            val faceDropped = tSec in 4.0..5.1
            return Triple(eye, Math.toRadians(yawDeg.toDouble()).toFloat(), faceDropped)
        }

        val meta = TrackingTraceCodec.TraceMeta(
            version = "0.4.0-test",
            screenWidthMeters = 0.068,
            screenHeightMeters = 0.150,
            intrinsics = intrinsics,
            cameraOffsetMeters = camOffset,
            imageHorizontallyMirrored = false
        )

        val jsonLines = ArrayList<String>(4000)
        jsonLines.add(TrackingTraceCodec.encodeMeta(meta))

        val tStartNs = 30_000_000_000L
        val totalNs = 7_300_000_000L

        var tGyro = tStartNs
        while (tGyro <= tStartNs + totalNs) {
            jsonLines.add(
                TrackingTraceCodec.encodeGyro(
                    TrackingTraceCodec.TraceEvent.GyroEvent(
                        tGyro, tGyro,
                        (rng.nextGaussian() * 0.002).toFloat(),
                        (rng.nextGaussian() * 0.002).toFloat(),
                        (rng.nextGaussian() * 0.002).toFloat()
                    )
                )
            )
            tGyro += 5_000_000L
        }

        var tCam = tStartNs
        while (tCam <= tStartNs + totalNs) {
            val tSec = (tCam - tStartNs) * 1e-9
            val (eye, yawRad, dropped) = scenarioAtSec(tSec)
            val obs = if (dropped) {
                null
            } else {
                val yawDeg = Math.toDegrees(yawRad.toDouble()).toFloat()
                val corruptPx = if (yawDeg > 28f) 28.0f else 0f
                val compress = if (yawDeg > 24f) 0.30f else 1.0f
                synthesizeFaceObservation(
                    eyeScreen = eye,
                    yawRad = yawRad,
                    rng = rng,
                    landmarkNoisePx = 0.45f,
                    corruptFarEyePx = corruptPx,
                    compressFarEyeRatio = compress
                )
            }
            jsonLines.add(
                TrackingTraceCodec.encodeCamera(
                    TrackingTraceCodec.TraceEvent.CameraEvent(
                        timestampBootNanos = tCam,
                        arrivalBootNanos = tCam + cameraLagNs,
                        sensorHwTimestampNanos = tCam,
                        exposureTimeNanos = 12_000_000L,
                        observation = obs
                    )
                )
            )
            tCam += 33_333_333L
        }

        val renderTs = ArrayList<Long>(500)
        var tRen = tStartNs
        while (tRen <= tStartNs + totalNs) {
            renderTs.add(tRen)
            tRen += 16_666_667L
        }

        val parsed = TrackingTraceCodec.parseLines(jsonLines.asSequence())
        val replayed = TrackingTraceReplayer.replay(parsed, renderTs)

        assertTrue(
            "Online UserFaceCalibrator must calibrate during frontal phase (count=${replayed.calibratorSampleCount})",
            replayed.calibratorSampleCount >= 15
        )
        assertTrue(
            "Single-eye tracking mode must activate at 40° side profile",
            replayed.solverModes.any { it == EyeTrackingMode.SINGLE_EYE_LEFT || it == EyeTrackingMode.SINGLE_EYE_RIGHT }
        )

        var maxSwitchDeviationMm = 0f
        var worstDetail = ""
        var prevFrameEye: Vec3? = null
        var prevGtEye: Vec3? = null
        for (frame in replayed.frames) {
            val tSec = (frame.timestampBootNanos - tStartNs) * 1e-9
            val (gtEye, _, _) = scenarioAtSec(tSec)
            if (tSec in 1.5..2.3 && prevFrameEye != null && prevGtEye != null) {
                val estStep = frame.fused.eyeScreenMeters - prevFrameEye
                val gtStep = gtEye - prevGtEye
                val jumpMm = (estStep - gtStep).length() * 1000f
                if (jumpMm > maxSwitchDeviationMm) {
                    maxSwitchDeviationMm = jumpMm
                    worstDetail = "t=${"%.3f".format(tSec)}s mode=${frame.fused.trackingMode} st=${frame.fused.state} " +
                        "yaw=${"%.1f".format(frame.fused.yawDeg)} estStep=${estStep * 1000f} gtStep=${gtStep * 1000f} est=${frame.fused.eyeScreenMeters}"
                }
            }
            prevFrameEye = frame.fused.eyeScreenMeters
            prevGtEye = gtEye
        }
        assertTrue(
            "Binocular -> Single-Eye transition discontinuity must be < 3.0mm, got ${"%.2f".format(maxSwitchDeviationMm)} mm [$worstDetail]",
            maxSwitchDeviationMm < 3.0f
        )

        // 3. Verify ZERO center snap-back across ALL 5 seconds at 40° side profile (t = 2.2..7.2s),
        //    including through severe far-eye corruption AND the 1.1s complete face dropout!
        var minSideParallaxDeg = 999.0
        var maxDepthErrorMm = 0.0
        var sawEdgeHold = false
        for (frame in replayed.frames) {
            val tSec = (frame.timestampBootNanos - tStartNs) * 1e-9
            if (tSec < 2.3 || tSec > 7.2) continue
            val e = frame.fused.eyeScreenMeters
            val parallaxDeg = Math.toDegrees(atan2(e.x.toDouble(), e.z.toDouble()))
            if (parallaxDeg < minSideParallaxDeg) minSideParallaxDeg = parallaxDeg
            val depthErrMm = abs(e.z - 0.42f) * 1000.0
            if (depthErrMm > maxDepthErrorMm) maxDepthErrorMm = depthErrMm
            if (frame.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD) sawEdgeHold = true
        }

        assertTrue("Edge-Hold must engage during 1.1s profile face dropout", sawEdgeHold)
        assertTrue(
            "40° side profile must NEVER snap back toward center over 5s (min parallax angle=${"%.1f".format(minSideParallaxDeg)} deg, expected > 26 deg)",
            minSideParallaxDeg > 26.0
        )
        assertTrue(
            "Depth must not blow up under severe far-eye occlusion (max depth err=${"%.1f".format(maxDepthErrorMm)} mm)",
            maxDepthErrorMm < 55.0
        )
    }

    @Test
    fun offlineTraceReplayPureHeadSwayPlusMinus35DegStationaryPhoneRmsBelow2Mm() {
        val rng = Random(3535L)
        val cameraLagNs = 38_000_000L

        // Stationary phone (gyro = 0) while user smoothly sways head ±35 deg in front of screen.
        fun trueHeadAtSec(tSec: Double): Pair<Vec3, Float> {
            if (tSec < 1.0) return Vec3(0f, 0.015f, 0.45f) to 0f
            val phase = (tSec - 1.0) * 0.90
            val angle = Math.toRadians(35.0) * sin(phase)
            val x = (0.45 * sin(angle)).toFloat()
            val z = (0.45 * cos(angle)).toFloat()
            // User keeps eyes pointed toward the screen as they sway sideways (mild yaw)
            val headYaw = (angle * 0.45).toFloat()
            return Vec3(x, 0.015f, z) to headYaw
        }

        val meta = TrackingTraceCodec.TraceMeta(
            version = "0.4.0-test",
            screenWidthMeters = 0.068,
            screenHeightMeters = 0.150,
            intrinsics = intrinsics,
            cameraOffsetMeters = camOffset,
            imageHorizontallyMirrored = false
        )

        val jsonLines = ArrayList<String>(4000)
        jsonLines.add(TrackingTraceCodec.encodeMeta(meta))

        val tStartNs = 40_000_000_000L
        val totalNs = 7_000_000_000L

        var tGyro = tStartNs
        while (tGyro <= tStartNs + totalNs) {
            jsonLines.add(
                TrackingTraceCodec.encodeGyro(
                    TrackingTraceCodec.TraceEvent.GyroEvent(
                        tGyro, tGyro,
                        (rng.nextGaussian() * 0.002).toFloat(),
                        (rng.nextGaussian() * 0.002).toFloat(),
                        (rng.nextGaussian() * 0.002).toFloat()
                    )
                )
            )
            tGyro += 5_000_000L
        }

        var tCam = tStartNs
        while (tCam <= tStartNs + totalNs) {
            val tSec = (tCam - tStartNs) * 1e-9
            val (eye, yawRad) = trueHeadAtSec(tSec)
            val obs = synthesizeFaceObservation(eye, yawRad = yawRad, rng = rng, landmarkNoisePx = 0.45f)
            jsonLines.add(
                TrackingTraceCodec.encodeCamera(
                    TrackingTraceCodec.TraceEvent.CameraEvent(
                        timestampBootNanos = tCam,
                        arrivalBootNanos = tCam + cameraLagNs,
                        sensorHwTimestampNanos = tCam,
                        exposureTimeNanos = 12_000_000L,
                        observation = obs
                    )
                )
            )
            tCam += 33_333_333L
        }

        val renderTs = ArrayList<Long>(500)
        var tRen = tStartNs
        while (tRen <= tStartNs + totalNs) {
            renderTs.add(tRen)
            tRen += 16_666_667L
        }

        val parsed = TrackingTraceCodec.parseLines(jsonLines.asSequence())
        val replayed = TrackingTraceReplayer.replay(parsed, renderTs)

        // Evaluate smoothness residual (detrended motion jitter + 30Hz beat) during pure ±35 deg head sway!
        val evalStartNs = tStartNs + 1_300_000_000L
        val xResiduals = ArrayList<Float>()
        val frames = replayed.frames.filter { it.timestampBootNanos >= evalStartNs }
        for (frame in frames) {
            val tSec = (frame.timestampBootNanos - tStartNs) * 1e-9
            val (gt, _) = trueHeadAtSec(tSec)
            xResiduals.add(frame.fused.eyeScreenMeters.x - gt.x)
        }
        val beat30HzMm = TrackingTraceReplayer.dftAmplitudeMm(xResiduals, sampleRateHz = 60.0, targetFreqHz = 30.0)
        val hfErr = ArrayList<Double>()
        for (i in 1 until frames.size - 1) {
            val mid = (frames[i - 1].fused.eyeScreenMeters + frames[i + 1].fused.eyeScreenMeters) * 0.5f
            hfErr.add((frames[i].fused.eyeScreenMeters - mid).length().toDouble())
        }
        val hfRmsMm = sqrt(hfErr.map { it * it }.average()) * 1000.0
        assertTrue(
            "Pure ±35° head sway high-frequency motion residual RMS must be < 2.0mm, got ${"%.3f".format(hfRmsMm)} mm",
            hfRmsMm < 2.0
        )
        assertTrue(
            "Pure ±35° head sway 30Hz beat amplitude must be < 0.5mm, got ${"%.3f".format(beat30HzMm)} mm",
            beat30HzMm < 0.5
        )
    }

    @Test
    fun clockDomainCalibratorExactBootAndMonotonicZeroTransportBias() {
        val calibrator = ClockDomainCalibrator()
        val bootMinusMonoNs = 9L * 3600L * 1_000_000_000L + 500_000_000_000L

        // Case 1: Hardware timestamp already in CLOCK_BOOTTIME with 18ms transport + 10ms exposure.
        val trueStartBootNs = 60_000_000_000_000L
        val exposureNs = 10_000_000L
        val arrivalBootNs = trueStartBootNs + exposureNs + 18_000_000L
        val arrivalMonoNs = arrivalBootNs - bootMinusMonoNs
        val mappedBoot = calibrator.calibrateCameraExposureMidpoint(
            sensorTimestampNanos = trueStartBootNs,
            exposureTimeNanos = exposureNs,
            arrivalBootNanos = arrivalBootNs,
            arrivalMonoNanos = arrivalMonoNs
        )
        assertTrue(
            "BOOTTIME hardware timestamp must retain exact midpoint with ZERO transport bias (err=${mappedBoot - (trueStartBootNs + 5_000_000L)}ns)",
            abs(mappedBoot - (trueStartBootNs + 5_000_000L)) < 1_000L
        )

        // Case 2: Xiaomi/Qualcomm HAL timestamp in CLOCK_MONOTONIC with 22ms transport + 14ms exposure.
        calibrator.reset()
        val monoHwTs = trueStartBootNs - bootMinusMonoNs
        val exposure2Ns = 14_000_000L
        val arrival2BootNs = trueStartBootNs + exposure2Ns + 22_000_000L
        val arrival2MonoNs = arrival2BootNs - bootMinusMonoNs
        val mappedMono = calibrator.calibrateCameraExposureMidpoint(
            sensorTimestampNanos = monoHwTs,
            exposureTimeNanos = exposure2Ns,
            arrivalBootNanos = arrival2BootNs,
            arrivalMonoNanos = arrival2MonoNs
        )
        assertTrue(
            "MONOTONIC hardware timestamp must convert to exact BOOTTIME midpoint with ZERO transport bias (err=${mappedMono - (trueStartBootNs + 7_000_000L)}ns)",
            abs(mappedMono - (trueStartBootNs + 7_000_000L)) < 1_000L
        )
    }

    @Test
    fun eyeballSaccadesAndBlinksDoNotJiggle3DCameraWithStationaryHead() {
        val rng = Random(9191L)
        val trueEye = Vec3(0.01f, 0.015f, 0.45f)
        val meta = TrackingTraceCodec.TraceMeta(
            version = "0.5.0-test",
            screenWidthMeters = 0.068,
            screenHeightMeters = 0.150,
            intrinsics = intrinsics,
            cameraOffsetMeters = camOffset,
            imageHorizontallyMirrored = false
        )

        val jsonLines = ArrayList<String>(2500)
        jsonLines.add(TrackingTraceCodec.encodeMeta(meta))

        val tStartNs = 70_000_000_000L
        val totalNs = 6_000_000_000L

        // Stationary phone gyro
        var tGyro = tStartNs
        while (tGyro <= tStartNs + totalNs) {
            jsonLines.add(
                TrackingTraceCodec.encodeGyro(
                    TrackingTraceCodec.TraceEvent.GyroEvent(tGyro, tGyro, 0f, 0f, 0f)
                )
            )
            tGyro += 5_000_000L
        }

        // 30fps camera: 1.5s calm calibration, then 4.5s of aggressive ±15 deg eyeball saccades (±3.5mm
        // anterior iris shift) and periodic blinks (eyelids closing + 8px iris teleport!) while skull stays still!
        val baseObs = synthesizeFaceObservation(trueEye, yawRad = 0f, rng = null, landmarkNoisePx = 0f)
        val eyeCam = trueEye - camOffset
        val trueMidBridge = Vec3(0f, -0.005f, 0.012f)
        val midBridgeLmClean = projectScreenCamPoint(eyeCam + Vec3(trueMidBridge.x, trueMidBridge.y, -trueMidBridge.z), null, 0f)

        var tCam = tStartNs
        var frameIdx = 0
        while (tCam <= tStartNs + totalNs) {
            val tSec = (tCam - tStartNs) * 1e-9
            val inSaccadePhase = tSec >= 1.5
            // Every ~0.4s eye darts horizontally/vertically, and every ~1.2s eye blinks for 4 frames!
            val isBlink = inSaccadePhase && ((frameIdx % 36) in 10..13)
            val saccadeU = if (inSaccadePhase) (0.0065 * sin(tSec * 9.5)).toFloat() else 0f // ~±3.1px = ±3mm iris shift!
            val saccadeV = if (inSaccadePhase) (0.0035 * cos(tSec * 6.2)).toFloat() else 0f
            val blinkPullV = if (isBlink) 0.012f else 0f

            // Open eyelids: gap ≈ 0.016 normalized V; closed blink: gap ≈ 0.002
            val halfLidGap = if (isBlink) 0.0012f else 0.0085f
            val lMidY = baseObs.leftIris.v
            val rMidY = baseObs.rightIris.v

            val obs = FaceObservation(
                leftIris = Landmark2D(
                    baseObs.leftIris.u + saccadeU + (rng.nextGaussian() * 0.0005).toFloat(),
                    baseObs.leftIris.v + saccadeV + blinkPullV + (rng.nextGaussian() * 0.0005).toFloat()
                ),
                rightIris = Landmark2D(
                    baseObs.rightIris.u + saccadeU + (rng.nextGaussian() * 0.0005).toFloat(),
                    baseObs.rightIris.v + saccadeV + blinkPullV + (rng.nextGaussian() * 0.0005).toFloat()
                ),
                leftIrisDiamPx = baseObs.leftIrisDiamPx,
                rightIrisDiamPx = baseObs.rightIrisDiamPx,
                leftOuterCorner = projectScreenCamPoint(eyeCam + Vec3(trueLeftOuter.x, trueLeftOuter.y, -trueLeftOuter.z), rng, 0.30f),
                leftInnerCorner = projectScreenCamPoint(eyeCam + Vec3(trueLeftInner.x, trueLeftInner.y, -trueLeftInner.z), rng, 0.30f),
                rightInnerCorner = projectScreenCamPoint(eyeCam + Vec3(trueRightInner.x, trueRightInner.y, -trueRightInner.z), rng, 0.30f),
                rightOuterCorner = projectScreenCamPoint(eyeCam + Vec3(trueRightOuter.x, trueRightOuter.y, -trueRightOuter.z), rng, 0.30f),
                nasion = projectScreenCamPoint(eyeCam + Vec3(trueNasion.x, trueNasion.y, -trueNasion.z), rng, 0.30f),
                noseBridge = projectScreenCamPoint(eyeCam + Vec3(trueBridge.x, trueBridge.y, -trueBridge.z), rng, 0.30f),
                glabella = projectScreenCamPoint(eyeCam + Vec3(trueGlabella.x, trueGlabella.y, -trueGlabella.z), rng, 0.30f),
                faceTransformColumnMajor4x4 = baseObs.faceTransformColumnMajor4x4,
                midBridge = Landmark2D(
                    midBridgeLmClean.u + (rng.nextGaussian() * 0.0006).toFloat(),
                    midBridgeLmClean.v + (rng.nextGaussian() * 0.0005).toFloat()
                ),
                leftUpperLid = Landmark2D(baseObs.leftIris.u, lMidY - halfLidGap),
                leftLowerLid = Landmark2D(baseObs.leftIris.u, lMidY + halfLidGap),
                rightUpperLid = Landmark2D(baseObs.rightIris.u, rMidY - halfLidGap),
                rightLowerLid = Landmark2D(baseObs.rightIris.u, rMidY + halfLidGap)
            )

            jsonLines.add(
                TrackingTraceCodec.encodeCamera(
                    TrackingTraceCodec.TraceEvent.CameraEvent(
                        timestampBootNanos = tCam,
                        arrivalBootNanos = tCam + 38_000_000L,
                        sensorHwTimestampNanos = tCam,
                        exposureTimeNanos = 10_000_000L,
                        observation = obs
                    )
                )
            )
            tCam += 33_333_333L
            frameIdx++
        }

        val renderTs = ArrayList<Long>(400)
        var tRen = tStartNs
        while (tRen <= tStartNs + totalNs) {
            renderTs.add(tRen)
            tRen += 16_666_667L
        }

        val parsed = TrackingTraceCodec.parseLines(jsonLines.asSequence())
        val replayed = TrackingTraceReplayer.replay(parsed, renderTs)

        val evalFrames = replayed.frames.filter { (it.timestampBootNanos - tStartNs) >= 1_500_000_000L }
            .map { it.fused.eyeScreenMeters }
        val mx = evalFrames.map { it.x.toDouble() }.average()
        val my = evalFrames.map { it.y.toDouble() }.average()
        val mz = evalFrames.map { it.z.toDouble() }.average()

        var maxExcursionMm = 0.0
        val rmsMm = sqrt(
            evalFrames.map {
                val dx = it.x - mx
                val dy = it.y - my
                val dz = it.z - mz
                val d = sqrt(dx * dx + dy * dy + dz * dz) * 1000.0
                if (d > maxExcursionMm) maxExcursionMm = d
                dx * dx + dy * dy + dz * dz
            }.average()
        ) * 1000.0

        assertTrue(
            "Eyeball saccades + blinks with stationary head must keep 3D RMS < 0.8mm, got ${"%.3f".format(rmsMm)} mm",
            rmsMm < 0.8
        )
        assertTrue(
            "Max blink/saccade excursion must stay < 2.5mm, got ${"%.3f".format(maxExcursionMm)} mm",
            maxExcursionMm < 2.5
        )
    }

    @Test
    fun stationaryPhoneMovingHeadUnderRealistic2PxMobileNoiseStaysSilkySmooth() {
        val rng = Random(2027L)
        val cameraLagNs = 42_000_000L

        fun trueHeadAtSec(tSec: Double): Pair<Vec3, Float> {
            if (tSec < 1.0) return Vec3(0f, 0.015f, 0.45f) to 0f
            val phase = (tSec - 1.0) * 1.15
            val angle = Math.toRadians(28.0) * sin(phase)
            val x = (0.45 * sin(angle)).toFloat()
            val z = (0.45 * cos(angle)).toFloat()
            val headYaw = (angle * 0.45).toFloat()
            return Vec3(x, 0.015f, z) to headYaw
        }

        val meta = TrackingTraceCodec.TraceMeta(
            version = "0.5.0-test",
            screenWidthMeters = 0.068,
            screenHeightMeters = 0.150,
            intrinsics = intrinsics,
            cameraOffsetMeters = camOffset,
            imageHorizontallyMirrored = false
        )

        val jsonLines = ArrayList<String>(4000)
        jsonLines.add(TrackingTraceCodec.encodeMeta(meta))

        val tStartNs = 80_000_000_000L
        val totalNs = 7_000_000_000L

        // Stationary phone (gyro = 0 + micro sensor noise)
        var tGyro = tStartNs
        while (tGyro <= tStartNs + totalNs) {
            jsonLines.add(
                TrackingTraceCodec.encodeGyro(
                    TrackingTraceCodec.TraceEvent.GyroEvent(
                        tGyro, tGyro,
                        (rng.nextGaussian() * 0.002).toFloat(),
                        (rng.nextGaussian() * 0.002).toFloat(),
                        (rng.nextGaussian() * 0.002).toFloat()
                    )
                )
            )
            tGyro += 5_000_000L
        }

        // Harsh mobile camera stream: irregular 25-30fps (33..45ms intervals), 2.0px iris noise,
        // 1.2px bony corner noise, and ±2 deg MediaPipe matrix yaw jitter!
        var tCam = tStartNs
        var camCount = 0
        while (tCam <= tStartNs + totalNs) {
            val tSec = (tCam - tStartNs) * 1e-9
            val (eye, yawRad) = trueHeadAtSec(tSec)
            val yawJitter = Math.toRadians(rng.nextGaussian() * 2.0).toFloat()
            val noisyBoneObs = synthesizeFaceObservation(eye, yawRad = yawRad + yawJitter, rng = rng, landmarkNoisePx = 1.2f)
            // Add extra 2.0px total noise to iris centers
            val extraIrisU = (rng.nextGaussian() * 1.6 / intrinsics.imageWidthPx).toFloat()
            val extraIrisV = (rng.nextGaussian() * 1.6 / intrinsics.imageHeightPx).toFloat()
            val eyeCam = eye - camOffset
            val c = cos(yawRad); val s = sin(yawRad)
            val mbWorld = eyeCam + Vec3(0f, -0.005f, 0f) + Vec3(s, 0f, -c) * 0.012f
            val obs = noisyBoneObs.copy(
                leftIris = Landmark2D(noisyBoneObs.leftIris.u + extraIrisU, noisyBoneObs.leftIris.v + extraIrisV),
                rightIris = Landmark2D(noisyBoneObs.rightIris.u - extraIrisU, noisyBoneObs.rightIris.v + extraIrisV),
                midBridge = projectScreenCamPoint(mbWorld, rng, 1.2f)
            )

            jsonLines.add(
                TrackingTraceCodec.encodeCamera(
                    TrackingTraceCodec.TraceEvent.CameraEvent(
                        timestampBootNanos = tCam,
                        arrivalBootNanos = tCam + cameraLagNs,
                        sensorHwTimestampNanos = tCam,
                        exposureTimeNanos = 12_000_000L,
                        observation = obs
                    )
                )
            )
            val dtCamNs = if (camCount % 5 == 3) 45_000_000L else 33_333_333L
            tCam += dtCamNs
            camCount++
        }

        val renderTs = ArrayList<Long>(500)
        var tRen = tStartNs
        while (tRen <= tStartNs + totalNs) {
            renderTs.add(tRen)
            tRen += 16_666_667L
        }

        val parsed = TrackingTraceCodec.parseLines(jsonLines.asSequence())
        val replayed = TrackingTraceReplayer.replay(parsed, renderTs)

        val evalStartNs = tStartNs + 1_300_000_000L
        val frames = replayed.frames.filter { it.timestampBootNanos >= evalStartNs }
        val xResiduals = frames.map { frame ->
            val tSec = (frame.timestampBootNanos - tStartNs) * 1e-9
            val (gt, _) = trueHeadAtSec(tSec)
            frame.fused.eyeScreenMeters.x - gt.x
        }
        val beat30HzMm = TrackingTraceReplayer.dftAmplitudeMm(xResiduals, sampleRateHz = 60.0, targetFreqHz = 30.0)

        // 2nd-difference RMS measures visible high-frequency shudder on 60fps display!
        val secondDiffErr = ArrayList<Double>()
        for (i in 1 until frames.size - 1) {
            val mid = (frames[i - 1].fused.eyeScreenMeters + frames[i + 1].fused.eyeScreenMeters) * 0.5f
            secondDiffErr.add((frames[i].fused.eyeScreenMeters - mid).length().toDouble())
        }
        val hfJitterMm = sqrt(secondDiffErr.map { it * it }.average()) * 1000.0

        assertTrue(
            "60fps 2nd-difference jitter RMS under 2px harsh noise must be < 0.45mm, got ${"%.3f".format(hfJitterMm)} mm",
            hfJitterMm < 0.45
        )
        assertTrue(
            "30Hz beat amplitude under irregular 25-30fps noise must be < 0.25mm, got ${"%.3f".format(beat30HzMm)} mm",
            beat30HzMm < 0.25
        )
    }
}
