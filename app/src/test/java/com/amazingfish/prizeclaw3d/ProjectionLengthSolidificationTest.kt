package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.math.Vec3d
import com.amazingfish.prizeclaw3d.render.CabinetDimensions
import com.amazingfish.prizeclaw3d.tracking.CameraIntrinsics
import com.amazingfish.prizeclaw3d.tracking.DeviceCalibrationMath
import com.amazingfish.prizeclaw3d.tracking.EyePositionSolver
import com.amazingfish.prizeclaw3d.tracking.FaceObservation
import com.amazingfish.prizeclaw3d.tracking.InMemoryVioCalibrationStore
import com.amazingfish.prizeclaw3d.tracking.Landmark2D
import com.amazingfish.prizeclaw3d.tracking.PersistedVioCalibration
import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.UserFaceCalibrator
import com.amazingfish.prizeclaw3d.tracking.VioCalibrationKey
import com.amazingfish.prizeclaw3d.tracking.VioCameraSelfCalibrator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * End-to-end projection-length solidification regression gates (Issue #32, v0.7.2).
 *
 * Ensures perceived 1:1 square cabinet depth stays locked within ±5% across cold restarts,
 * stationary sessions, gentle handheld tilts, close-range 15-22 cm viewing, and OEM DPI skew.
 */
class ProjectionLengthSolidificationTest {

    private fun quatToRotVec(dqIn: Quat): Vec3 {
        val dq = if (dqIn.w < 0f) Quat(-dqIn.x, -dqIn.y, -dqIn.z, -dqIn.w) else dqIn
        val vLen = sqrt(dq.x * dq.x + dq.y * dq.y + dq.z * dq.z)
        if (vLen < 1e-8f) return Vec3(2f * dq.x, 2f * dq.y, 2f * dq.z)
        val theta = 2f * kotlin.math.atan2(vLen, dq.w)
        val s = theta / vLen
        return Vec3(dq.x * s, dq.y * s, dq.z * s)
    }

    private fun synthObs(
        eyeScreen: Vec3,
        intrinsics: CameraIntrinsics
    ): FaceObservation {
        val halfIpd = EyePositionSolver.DEFAULT_IPD_METERS * 0.5f
        fun proj(p: Vec3): Landmark2D {
            val uPx = intrinsics.cx - intrinsics.fx * (p.x / p.z)
            val vPx = intrinsics.cy - intrinsics.fy * (p.y / p.z)
            return Landmark2D(uPx / intrinsics.imageWidthPx, vPx / intrinsics.imageHeightPx)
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
    fun cabinetDimensionsKeepFrontWideArcadeFootprintAndRealProportions() {
        assertEquals(0.86f, CabinetDimensions.OUTER_WIDTH, 1e-6f)
        assertEquals(0.52f, CabinetDimensions.OUTER_DEPTH, 1e-6f)
        assertEquals(0.52f, CabinetDimensions.OUTER_FRONT_Z - CabinetDimensions.OUTER_BACK_Z, 1e-6f)
        assertTrue(
            "Cabinet front width must be clearly wider than side depth (W:D >= 1.50)",
            CabinetDimensions.OUTER_WIDTH / CabinetDimensions.OUTER_DEPTH >= 1.50f
        )
        assertEquals(1.68f, CabinetDimensions.TOTAL_HEIGHT, 1e-6f)
        assertEquals(0.80f, CabinetDimensions.INNER_WIDTH, 1e-6f)
        assertEquals(0.46f, CabinetDimensions.INNER_DEPTH, 1e-6f)
        assertEquals(0.46f, CabinetDimensions.MAX_Z - CabinetDimensions.MIN_Z, 1e-6f)
    }

    @Test
    fun sgtAl10NonSquareOemDpiNormalizesToStrictlySquarePhysicalPixels() {
        val spec = DeviceCalibrationMath.computeScreenPhysicalSpec(
            widthPx = 1320,
            heightPx = 2848,
            rawXdpi = 478.0f,
            rawYdpi = 463.0f,
            densityDpi = 480
        )
        assertFalse(spec.usedFallbackDpi)
        assertEquals(spec.xdpi, spec.ydpi, 1e-4f)
        val aperture = KooimaProjection.createScreenAperture(spec.widthMeters, spec.heightMeters)
        val expectedAspect = 2848.0 / 1320.0
        val actualAspect = aperture.height / aperture.width
        assertEquals(expectedAspect, actualAspect, 1e-9)
    }

    @Test
    fun vioPersistenceRoundTripLocksProjectionLengthAcrossColdRestartAndStationarySession() {
        val screenSpec = DeviceCalibrationMath.computeScreenPhysicalSpec(
            widthPx = 1320,
            heightPx = 2848,
            rawXdpi = 478.0f,
            rawYdpi = 463.0f,
            densityDpi = 480
        )
        val nominal = CameraIntrinsics(
            fx = 180.36f,
            fy = 180.36f,
            cx = 120f,
            cy = 160f,
            imageWidthPx = 240,
            imageHeightPx = 320,
            calibratedFromLensIntrinsic = false
        )
        val trueKf = 1.29f
        val trueIntr = nominal.copy(fx = nominal.fx * trueKf, fy = nominal.fy * trueKf)
        val hwKey = VioCalibrationKey.fromProfile(
            cameraId = "1",
            activeArrayWidth = 3584,
            activeArrayHeight = 2688,
            focalLengthMm = 3.0f,
            sensorWidthMm = 5.58f,
            sensorHeightMm = 3.81f,
            calibratedFromLensIntrinsic = false
        )
        val store = InMemoryVioCalibrationStore()

        // Phase 1: Gentle ~18 deg/s handheld tilt converges kf cleanly.
        val cal1 = VioCameraSelfCalibrator()
        val gyro1 = RawGyroRingBuffer(capacity = 4096)
        val t0 = 10_000_000_000L
        val dur = 3_000_000_000L
        fun tiltQuat(tNs: Long): Quat {
            val s = ((tNs - t0) * 1e-9).coerceAtLeast(0.0)
            val yaw = (0.28 * sin(1.1 * s)).toFloat()
            val pitch = (0.16 * (1.0 - cos(1.3 * s))).toFloat()
            return (Quat.fromAxisAngle(Vec3.UNIT_Y, yaw) * Quat.fromAxisAngle(Vec3.UNIT_X, pitch)).normalized()
        }
        var qPrev = tiltQuat(t0)
        var tg = t0 + 5_000_000L
        while (tg <= t0 + dur + 100_000_000L) {
            val qc = tiltQuat(tg)
            val rv = quatToRotVec((qPrev.conjugate() * qc).normalized())
            gyro1.push(tg, rv.x / 0.005f, rv.y / 0.005f, rv.z / 0.005f)
            qPrev = qc
            tg += 5_000_000L
        }
        var tc = t0 + 200_000_000L
        val worldEye = Vec3(0f, 0f, 0.32f)
        while (tc <= t0 + dur) {
            val eyeInCam = tiltQuat(tc).conjugate().rotate(worldEye)
            cal1.onObservation(tc, synthObs(eyeInCam, trueIntr), nominal, false, 0f, 0f, gyro1)
            tc += 33_333_333L
        }
        val snap1 = cal1.snapshot()
        assertEquals(VioCameraSelfCalibrator.CalibrationSource.CONVERGED, snap1.source)
        assertTrue("Expected converged kf near 1.29, got ${snap1.kfx}", snap1.kfx in 1.23f..1.35f)
        store.save(hwKey, PersistedVioCalibration(snap1.kfx, snap1.lagOffsetMs, 123456L))

        // Phase 2: Cold restart (fresh calibrator + zero gyro stationary session + close-to-mid range).
        val loaded = store.load(hwKey)
        assertNotNull(loaded)
        val cal2 = VioCameraSelfCalibrator()
        cal2.seedFromPrior(loaded!!.kf, loaded.lagOffsetMs, fromPersistedStore = true)
        assertEquals(VioCameraSelfCalibrator.CalibrationSource.PERSISTED, cal2.snapshot().source)

        val faceCal = UserFaceCalibrator()
        val effIntr = cal2.adjustIntrinsics(nominal)
        val stationaryGyro = RawGyroRingBuffer(capacity = 512).apply {
            push(50_000_000_000L, 0f, 0f, 0f)
            push(50_500_000_000L, 0f, 0f, 0f)
        }

        val zFront = CabinetDimensions.OUTER_FRONT_Z.toDouble()
        val zBack = CabinetDimensions.OUTER_BACK_Z.toDouble()
        val halfW = CabinetDimensions.OUTER_WIDTH * 0.5
        val side = CabinetDimensions.OUTER_DEPTH.toDouble()

        val distances = listOf(0.22, 0.25, 0.30, 0.45)
        val anglesDeg = listOf(0.0, 20.0, 35.0)
        for (distZ in distances) {
            for (deg in anglesDeg) {
                val eyeX = (distZ * tan(Math.toRadians(deg))).toFloat()
                val trueEye = Vec3(eyeX, 0f, distZ.toFloat())
                val obs = synthObs(trueEye, trueIntr)
                cal2.onObservation(50_100_000_000L, obs, nominal, false, 0f, 0f, stationaryGyro)
                val solved = EyePositionSolver.solveWithCranialPnP(effIntr, obs, faceCal, Vec3.ZERO, false)
                assertNotNull("Solve must succeed at dist=$distZ deg=$deg", solved)
                solved!!

                val matEst = KooimaProjection.computePhysicalWindow(
                    screenSpec.widthMeters,
                    screenSpec.heightMeters,
                    solved.eyeScreenMeters
                )
                val matTruth = KooimaProjection.computePhysicalWindow(
                    screenSpec.widthMeters,
                    screenSpec.heightMeters,
                    trueEye
                )

                val flEst = matEst.projectToNdc(Vec3d(-halfW, 0.0, zFront))
                val frEst = matEst.projectToNdc(Vec3d(+halfW, 0.0, zFront))
                val blEst = matEst.projectToNdc(Vec3d(-halfW, 0.0, zBack))
                val brEst = matEst.projectToNdc(Vec3d(+halfW, 0.0, zBack))
                val frontLenEst = abs(frEst.x - flEst.x)
                val backLenEst = abs(brEst.x - blEst.x)
                val backFrontRatioEst = backLenEst / frontLenEst

                val realEyeZWorld = matTruth.eyeWorld.z
                val inferredDepth = (realEyeZWorld - zFront) * (1.0 / backFrontRatioEst - 1.0)
                assertTrue(
                    "Inferred cabinet depth at Z=$distZ angle=$deg must stay within 0.74±0.035m, got $inferredDepth",
                    inferredDepth in (side - 0.035)..(side + 0.035)
                )

                if (deg > 0.0) {
                    val frTruth = matTruth.projectToNdc(Vec3d(+halfW, 0.0, zFront))
                    val flTruth = matTruth.projectToNdc(Vec3d(-halfW, 0.0, zFront))
                    val brTruth = matTruth.projectToNdc(Vec3d(+halfW, 0.0, zBack))
                    val sideRatioEst = abs(frEst.x - brEst.x) / frontLenEst
                    val sideRatioTruth = abs(frTruth.x - brTruth.x) / abs(frTruth.x - flTruth.x)
                    assertEquals(
                        "Side-wall/front projected ratio mismatch at Z=$distZ angle=$deg",
                        sideRatioTruth,
                        sideRatioEst,
                        sideRatioTruth * 0.035
                    )
                }
            }
        }

        // At 0.20m / 25 deg oblique peek (just inside the 0.22m safety guard), persisted kf keeps
        // projected side-wall/front ratio within <= 1.12x of orthoscopic truth, whereas unpersisted
        // nominal kf=1.0 stretches oblique side-wall length by > 1.35x.
        val closeEye = Vec3((0.20 * tan(Math.toRadians(25.0))).toFloat(), 0f, 0.20f)
        val closeObs = synthObs(closeEye, trueIntr)
        val solvedClosePersisted = EyePositionSolver.solveWithCranialPnP(effIntr, closeObs, faceCal, Vec3.ZERO, false)!!
        val solvedCloseNominal = EyePositionSolver.solveWithCranialPnP(nominal, closeObs, UserFaceCalibrator(), Vec3.ZERO, false)!!
        val matTruthClose = KooimaProjection.computePhysicalWindow(screenSpec.widthMeters, screenSpec.heightMeters, closeEye)
        val matPersisted = KooimaProjection.computePhysicalWindow(screenSpec.widthMeters, screenSpec.heightMeters, solvedClosePersisted.eyeScreenMeters)
        val matNominal = KooimaProjection.computePhysicalWindow(screenSpec.widthMeters, screenSpec.heightMeters, solvedCloseNominal.eyeScreenMeters)
        fun obliqueSideRatio(m: KooimaProjection.OffAxisCameraMatrices): Double {
            val fl = m.projectToNdc(Vec3d(-halfW, 0.0, zFront))
            val fr = m.projectToNdc(Vec3d(+halfW, 0.0, zFront))
            val br = m.projectToNdc(Vec3d(+halfW, 0.0, zBack))
            return abs(fr.x - br.x) / abs(fr.x - fl.x)
        }
        val truthOblique = obliqueSideRatio(matTruthClose)
        val persistedStretch = obliqueSideRatio(matPersisted) / truthOblique
        val nominalStretch = obliqueSideRatio(matNominal) / truthOblique
        assertTrue("Persisted kf at 0.20m must keep oblique stretch <= 1.12x, got $persistedStretch", persistedStretch <= 1.12)
        assertTrue("Nominal uncalibrated kf=1.0 demonstrates > 1.35x oblique stretch, got $nominalStretch", nominalStretch > 1.35)
    }

    @Test
    fun vioHardwareFingerprintInvalidatesOnCameraChangeAndRejectsCorruptValues() {
        val store = InMemoryVioCalibrationStore()
        val keyA = VioCalibrationKey.fromProfile("1", 3584, 2688, 3.0f, 5.58f, 3.81f, false)
        val keyB = VioCalibrationKey.fromProfile("1", 3584, 2688, 3.5f, 5.58f, 3.81f, false)
        val keyC = VioCalibrationKey.fromProfile("1", 3584, 2688, 3.0f, 5.58f, 3.81f, true)

        store.save(keyA, PersistedVioCalibration(1.29f, -10f, 1000L))
        assertNotNull(store.load(keyA))
        assertNull(store.load(keyB))
        assertNull(store.load(keyC))

        // Corrupt / out-of-range values must never be saved or loaded.
        store.save(keyB, PersistedVioCalibration(0.2f, 0f, 1000L))
        store.save(keyC, PersistedVioCalibration(Float.NaN, 0f, 1000L))
        store.save("bad_high", PersistedVioCalibration(3.0f, 0f, 1000L))
        assertNull(store.load(keyB))
        assertNull(store.load(keyC))
        assertNull(store.load("bad_high"))
    }

    @Test
    fun gentleHandheldTiltConvergesIsotropicKfWhileStationaryAndTremorAdmitZeroPairs() {
        val cal = VioCameraSelfCalibrator()
        val gyro = RawGyroRingBuffer(capacity = 4096)
        val nominal = CameraIntrinsics(480f, 480f, 240f, 320f, 480, 640, false)
        val trueIntr = nominal.copy(fx = nominal.fx * 1.29f, fy = nominal.fy * 1.29f)

        // 1. Stationary phone + wide head sway must admit 0 pairs even with trueIntr != nominal.
        val tStat = 2_000_000_000L
        var tgS = tStat
        while (tgS <= tStat + 3_000_000_000L) {
            gyro.push(tgS, 0f, 0f, 0f)
            tgS += 5_000_000L
        }
        var tcS = tStat + 150_000_000L
        while (tcS <= tStat + 2_900_000_000L) {
            val s = (tcS - tStat) * 1e-9
            val eye = Vec3((0.15 * sin(2.4 * s)).toFloat(), (0.06 * cos(1.7 * s)).toFloat(), 0.35f)
            cal.onObservation(tcS, synthObs(eye, trueIntr), nominal, false, 0f, 0f, gyro)
            tcS += 33_333_333L
        }
        assertEquals("Stationary phone must admit 0 pairs", 0, cal.snapshot().sampleCount)

        // 2. Hand micro-tremor (±0.025 rad) over 0.50s anchor window + head translation must admit 0 pairs.
        cal.reset()
        val gyroTremor = RawGyroRingBuffer(capacity = 4096)
        val tTr = 20_000_000_000L
        fun tremorQuat(tNs: Long): Quat {
            val s = ((tNs - tTr) * 1e-9).coerceAtLeast(0.0)
            val rx = (0.022 * sin(6.0 * s)).toFloat()
            val ry = (0.024 * cos(5.0 * s)).toFloat()
            return (Quat.fromAxisAngle(Vec3.UNIT_Y, ry) * Quat.fromAxisAngle(Vec3.UNIT_X, rx)).normalized()
        }
        var qpT = tremorQuat(tTr)
        var tgT = tTr + 5_000_000L
        while (tgT <= tTr + 3_000_000_000L) {
            val qcT = tremorQuat(tgT)
            val rvT = quatToRotVec((qpT.conjugate() * qcT).normalized())
            gyroTremor.push(tgT, rvT.x / 0.005f, rvT.y / 0.005f, rvT.z / 0.005f)
            qpT = qcT
            tgT += 5_000_000L
        }
        var tcT = tTr + 150_000_000L
        while (tcT <= tTr + 2_900_000_000L) {
            val s = (tcT - tTr) * 1e-9
            val worldEyeT = Vec3((0.14 * sin(2.8 * s)).toFloat(), (0.05 * cos(2.1 * s)).toFloat(), 0.35f)
            val eyeCamT = tremorQuat(tcT).conjugate().rotate(worldEyeT)
            cal.onObservation(tcT, synthObs(eyeCamT, trueIntr), nominal, false, 0f, 0f, gyroTremor)
            tcT += 66_666_667L
        }
        assertEquals("Hand micro-tremor must admit 0 pairs", 0, cal.snapshot().sampleCount)

        // 3. 16 deg/s gentle ramp at 30fps (~0.0093 rad per frame -> single frame < 0.025 rad,
        // requires multi-frame sliding anchor admission to converge!).
        cal.reset()
        val gyroGentle = RawGyroRingBuffer(capacity = 4096)
        val t0 = 5_000_000_000L
        val dur = 3_600_000_000L
        fun gentleQuat(tNs: Long): Quat {
            val s = ((tNs - t0) * 1e-9).coerceAtLeast(0.0)
            val yaw = (0.28 * sin(1.0 * s)).toFloat()
            return Quat.fromAxisAngle(Vec3.UNIT_Y, yaw).normalized()
        }
        var qPrev = gentleQuat(t0)
        var tg = t0 + 5_000_000L
        while (tg <= t0 + dur + 100_000_000L) {
            val qc = gentleQuat(tg)
            val rv = quatToRotVec((qPrev.conjugate() * qc).normalized())
            gyroGentle.push(tg, rv.x / 0.005f, rv.y / 0.005f, rv.z / 0.005f)
            qPrev = qc
            tg += 5_000_000L
        }
        var tc = t0 + 150_000_000L
        val worldEye = Vec3(0f, 0f, 0.35f)
        while (tc <= t0 + dur) {
            val eyeInCam = gentleQuat(tc).conjugate().rotate(worldEye)
            cal.onObservation(tc, synthObs(eyeInCam, trueIntr), nominal, false, 0f, 0f, gyroGentle)
            tc += 33_333_333L
        }
        val snap = cal.snapshot()
        assertEquals(snap.kfx, snap.kfy, 0f)
        assertTrue("Gentle 16 deg/s tilt must admit pairs, got n=${snap.sampleCount}", snap.sampleCount >= 6)
        assertEquals(1.29f, snap.kfx, 1.29f * 0.04f)
    }

    @Test
    fun faceCalibratorResetsCleanlyWhenVioKfUpdates() {
        val nominal = CameraIntrinsics(180f, 180f, 120f, 160f, 240, 320, false)
        val cal = UserFaceCalibrator()
        val eye = Vec3(0f, 0f, 0.30f)
        val obs = synthObs(eye, nominal)
        val sX = Vec3(1f, 0f, 0f)
        val sY = Vec3(0f, 1f, 0f)
        val sFwd = Vec3(0f, 0f, -1f)
        for (i in 0 until 12) {
            cal.updateFromFrontalFrame(obs, nominal, 1f, eye, sX, sY, sFwd)
        }
        assertTrue(cal.isCalibrated())
        assertEquals(12, cal.frontalSampleCount)

        // When VIO updates kf from 1.0 -> 1.29 (|Δkf| >= 0.04), reset clears stale count cleanly.
        cal.reset()
        assertFalse(cal.isCalibrated())
        assertEquals(0, cal.frontalSampleCount)

        val scaled = nominal.copy(fx = nominal.fx * 1.29f, fy = nominal.fy * 1.29f)
        val obsScaled = synthObs(eye, scaled)
        for (i in 0 until 8) {
            cal.updateFromFrontalFrame(obsScaled, scaled, 1f, eye, sX, sY, sFwd)
        }
        assertTrue(cal.isCalibrated())
        assertEquals(8, cal.frontalSampleCount)
    }
}
