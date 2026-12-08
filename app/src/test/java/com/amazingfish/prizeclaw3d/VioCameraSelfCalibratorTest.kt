package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.tracking.CameraIntrinsics
import com.amazingfish.prizeclaw3d.tracking.EyePositionSolver
import com.amazingfish.prizeclaw3d.tracking.FaceObservation
import com.amazingfish.prizeclaw3d.tracking.Landmark2D
import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.VioCameraSelfCalibrator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

class VioCameraSelfCalibratorTest {

    private fun quatToRotVec(dqIn: Quat): Vec3 {
        val dq = if (dqIn.w < 0f) Quat(-dqIn.x, -dqIn.y, -dqIn.z, -dqIn.w) else dqIn
        val vLen = kotlin.math.sqrt(dq.x * dq.x + dq.y * dq.y + dq.z * dq.z)
        if (vLen < 1e-8f) return Vec3(2f * dq.x, 2f * dq.y, 2f * dq.z)
        val theta = 2f * kotlin.math.atan2(vLen, dq.w)
        val s = theta / vLen
        return Vec3(dq.x * s, dq.y * s, dq.z * s)
    }

    private fun makeFakeObsFromEye(
        eyeScreen: Vec3,
        trueIntrinsics: CameraIntrinsics
    ): FaceObservation {
        // Projection matches EyePositionSolver (mirrorHorizontalX = false, cameraOffset = 0).
        val halfIpd = 0.0315f
        fun proj(p: Vec3): Landmark2D {
            val uPx = trueIntrinsics.cx - trueIntrinsics.fx * (p.x / p.z)
            val vPx = trueIntrinsics.cy - trueIntrinsics.fy * (p.y / p.z)
            return Landmark2D(uPx / trueIntrinsics.imageWidthPx, vPx / trueIntrinsics.imageHeightPx)
        }
        val mat = FloatArray(16)
        mat[0] = -1f; mat[5] = 1f; mat[10] = -1f; mat[15] = 1f
        return FaceObservation(
            leftIris = proj(Vec3(eyeScreen.x - halfIpd, eyeScreen.y, eyeScreen.z)),
            rightIris = proj(Vec3(eyeScreen.x + halfIpd, eyeScreen.y, eyeScreen.z)),
            faceTransformColumnMajor4x4 = mat
        )
    }

    @Test
    fun recovers1Point33xFocalScaleAndMinus30MsLagFromHandheldMotion() {
        val cal = VioCameraSelfCalibrator()
        val gyro = RawGyroRingBuffer(capacity = 4096)

        val nominal = CameraIntrinsics(
            fx = 540f,
            fy = 540f,
            cx = 240f,
            cy = 320f,
            imageWidthPx = 480,
            imageHeightPx = 640,
            calibratedFromLensIntrinsic = false
        )
        val trueIntr = nominal.copy(
            fx = nominal.fx * 1.33f,
            fy = nominal.fy * 1.33f
        )

        val t0Ns = 10_000_000_000L
        val totalNs = 4_500_000_000L
        val lagNs = 30_000_000L // true exposure occurs 30ms BEFORE nominal reported camera timestamp
        val worldEye = Vec3(0f, 0.01f, 0.45f)

        // Smooth time-varying handheld phone pitch + yaw so angular acceleration distinguishes -30ms lag.
        fun devQuatAt(tNs: Long): Quat {
            val s = ((tNs - t0Ns) * 1e-9).coerceAtLeast(0.0)
            val pitch = (0.24 * sin(3.4 * s)).toFloat()
            val yaw = (0.28 * cos(2.7 * s) - 0.28).toFloat()
            return (Quat.fromAxisAngle(Vec3.UNIT_Y, yaw) * Quat.fromAxisAngle(Vec3.UNIT_X, pitch)).normalized()
        }

        // Push 200Hz raw gyro samples up through end + 100ms BEFORE replaying camera callbacks
        // (matching real async delivery latency at arrival = exp + 65ms).
        var qPrev = devQuatAt(t0Ns)
        var tG = t0Ns + 5_000_000L
        while (tG <= t0Ns + totalNs + 100_000_000L) {
            val qCur = devQuatAt(tG)
            val dq = (qPrev.conjugate() * qCur).normalized()
            val rv = quatToRotVec(dq)
            gyro.push(tG, rv.x / 0.005f, rv.y / 0.005f, rv.z / 0.005f)
            qPrev = qCur
            tG += 5_000_000L
        }

        var tRep = t0Ns + 200_000_000L
        while (tRep <= t0Ns + totalNs) {
            val trueExpNs = tRep - lagNs
            val eyeInScreen = devQuatAt(trueExpNs).conjugate().rotate(worldEye)
            val obs = makeFakeObsFromEye(eyeInScreen, trueIntr)
            cal.onObservation(
                expBootNanos = tRep,
                rawObs = obs,
                nominalIntrinsics = nominal,
                imageHorizontallyMirrored = false,
                pitchDeg = 0f,
                yawDeg = 0f,
                rawGyroBuffer = gyro
            )
            tRep += 66_666_667L
        }

        val snap = cal.snapshot()
        assertEquals(snap.kfx, snap.kfy, 0f)
        assertTrue("Expected kfx in [1.25, 1.41], got ${snap.kfx}", snap.kfx in 1.25f..1.41f)
        assertTrue("Expected kfy in [1.25, 1.41], got ${snap.kfy}", snap.kfy in 1.25f..1.41f)
        assertEquals(-30f, snap.lagOffsetMs, 0.01f)
    }

    @Test
    fun leavesAccurate1Point0xZeroLagCameraUntouched() {
        val cal = VioCameraSelfCalibrator()
        val gyro = RawGyroRingBuffer(capacity = 4096)

        val calibrated = CameraIntrinsics(
            fx = 680f,
            fy = 680f,
            cx = 240f,
            cy = 320f,
            imageWidthPx = 480,
            imageHeightPx = 640,
            calibratedFromLensIntrinsic = true
        )

        val t0Ns = 20_000_000_000L
        val totalNs = 4_500_000_000L
        val worldEye = Vec3(0f, 0.01f, 0.45f)

        fun devQuatAt(tNs: Long): Quat {
            val s = ((tNs - t0Ns) * 1e-9).coerceAtLeast(0.0)
            val pitch = (0.22 * sin(3.0 * s)).toFloat()
            val yaw = (0.26 * cos(2.5 * s) - 0.26).toFloat()
            return (Quat.fromAxisAngle(Vec3.UNIT_Y, yaw) * Quat.fromAxisAngle(Vec3.UNIT_X, pitch)).normalized()
        }

        var qPrev = devQuatAt(t0Ns)
        var tG = t0Ns + 5_000_000L
        while (tG <= t0Ns + totalNs + 100_000_000L) {
            val qCur = devQuatAt(tG)
            val rv = quatToRotVec((qPrev.conjugate() * qCur).normalized())
            gyro.push(tG, rv.x / 0.005f, rv.y / 0.005f, rv.z / 0.005f)
            qPrev = qCur
            tG += 5_000_000L
        }

        var tExp = t0Ns + 200_000_000L
        while (tExp <= t0Ns + totalNs) {
            val eyeInScreen = devQuatAt(tExp).conjugate().rotate(worldEye)
            val obs = makeFakeObsFromEye(eyeInScreen, calibrated)
            cal.onObservation(
                expBootNanos = tExp,
                rawObs = obs,
                nominalIntrinsics = calibrated,
                imageHorizontallyMirrored = false,
                pitchDeg = 0f,
                yawDeg = 0f,
                rawGyroBuffer = gyro
            )
            tExp += 66_666_667L
        }

        val snap = cal.snapshot()
        assertEquals(snap.kfx, snap.kfy, 0f)
        assertEquals(1.0f, snap.kfx, 0.03f)
        assertEquals(1.0f, snap.kfy, 0.03f)
        assertEquals(0.0f, snap.lagOffsetMs, 0.01f)
    }

    @Test
    fun ignoresPureHeadTranslationWithStationaryPhoneGyroZero() {
        val cal = VioCameraSelfCalibrator()
        val gyro = RawGyroRingBuffer(capacity = 4096)
        val nominal = CameraIntrinsics(
            fx = 540f,
            fy = 540f,
            cx = 240f,
            cy = 320f,
            imageWidthPx = 480,
            imageHeightPx = 640,
            calibratedFromLensIntrinsic = false
        )

        val t0Ns = 30_000_000_000L
        var tG = t0Ns
        while (tG <= t0Ns + 4_000_000_000L) {
            gyro.push(tG, 0f, 0f, 0f)
            tG += 5_000_000L
        }

        var tExp = t0Ns + 150_000_000L
        while (tExp <= t0Ns + 3_800_000_000L) {
            val s = (tExp - t0Ns) * 1e-9
            val eye = Vec3((0.18 * sin(2.5 * s)).toFloat(), (0.10 * cos(1.9 * s)).toFloat(), 0.42f)
            val obs = makeFakeObsFromEye(eye, nominal)
            cal.onObservation(
                expBootNanos = tExp,
                rawObs = obs,
                nominalIntrinsics = nominal,
                imageHorizontallyMirrored = false,
                pitchDeg = 0f,
                yawDeg = 0f,
                rawGyroBuffer = gyro
            )
            tExp += 33_333_333L
        }

        val snap = cal.snapshot()
        assertEquals(snap.kfx, snap.kfy, 0f)
        assertEquals(1.0f, snap.kfx, 0f)
        assertEquals(1.0f, snap.kfy, 0f)
        assertEquals(0.0f, snap.lagOffsetMs, 0f)
        assertEquals(0, snap.sampleCount)
    }

    @Test
    fun ignoresMicroTremorDuringLargeHeadTranslation() {
        val cal = VioCameraSelfCalibrator()
        val gyro = RawGyroRingBuffer(capacity = 4096)
        val nominal = CameraIntrinsics(
            fx = 540f,
            fy = 540f,
            cx = 240f,
            cy = 320f,
            imageWidthPx = 480,
            imageHeightPx = 640,
            calibratedFromLensIntrinsic = false
        )

        val t0Ns = 40_000_000_000L
        val totalNs = 4_500_000_000L
        // Hand tremor ~0.025 rad (~1.4 deg) while user sweeps head ±180 mm at 0.35 m.
        fun tremorQuatAt(tNs: Long): Quat {
            val s = ((tNs - t0Ns) * 1e-9).coerceAtLeast(0.0)
            val rx = (0.024 * sin(6.5 * s)).toFloat()
            val ry = (0.026 * cos(5.2 * s)).toFloat()
            return (Quat.fromAxisAngle(Vec3.UNIT_Y, ry) * Quat.fromAxisAngle(Vec3.UNIT_X, rx)).normalized()
        }

        var qPrev = tremorQuatAt(t0Ns)
        var tG = t0Ns + 5_000_000L
        while (tG <= t0Ns + totalNs + 100_000_000L) {
            val qCur = tremorQuatAt(tG)
            val rv = quatToRotVec((qPrev.conjugate() * qCur).normalized())
            gyro.push(tG, rv.x / 0.005f, rv.y / 0.005f, rv.z / 0.005f)
            qPrev = qCur
            tG += 5_000_000L
        }

        var tExp = t0Ns + 200_000_000L
        while (tExp <= t0Ns + totalNs) {
            val s = (tExp - t0Ns) * 1e-9
            val worldEye = Vec3((0.18 * sin(3.0 * s)).toFloat(), (0.09 * cos(2.3 * s)).toFloat(), 0.35f)
            val eyeInScreen = tremorQuatAt(tExp).conjugate().rotate(worldEye)
            val obs = makeFakeObsFromEye(eyeInScreen, nominal)
            cal.onObservation(
                expBootNanos = tExp,
                rawObs = obs,
                nominalIntrinsics = nominal,
                imageHorizontallyMirrored = false,
                pitchDeg = 0f,
                yawDeg = 0f,
                rawGyroBuffer = gyro
            )
            tExp += 100_000_000L
        }

        val snap = cal.snapshot()
        assertEquals(0, snap.sampleCount)
        assertEquals(snap.kfx, snap.kfy, 0f)
        assertEquals(1.0f, snap.kfx, 0f)
        assertEquals(1.0f, snap.kfy, 0f)
        assertEquals(0.0f, snap.lagOffsetMs, 0f)
    }
}
