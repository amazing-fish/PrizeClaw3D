package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.math.Vec3d
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase
import com.amazingfish.prizeclaw3d.render.CabinetDimensions
import com.amazingfish.prizeclaw3d.render.VerticalAimingCalculator
import com.amazingfish.prizeclaw3d.tracking.CameraIntrinsics
import com.amazingfish.prizeclaw3d.tracking.DeviceCalibrationMath
import com.amazingfish.prizeclaw3d.tracking.EyePositionSolver
import com.amazingfish.prizeclaw3d.tracking.FaceObservation
import com.amazingfish.prizeclaw3d.tracking.Landmark2D
import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.UserFaceCalibrator
import com.amazingfish.prizeclaw3d.tracking.VioCalibrationKey
import com.amazingfish.prizeclaw3d.tracking.VioCameraSelfCalibrator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * CI-enforced oblique projection & VIO anti-poisoning invariant gates (Issues #32, #49, v1.1.1).
 *
 * Prevents oblique viewing angles from drifting or distorting due to:
 *  1. Combined head+phone gameplay or wrist-pivot tilt poisoning persisted VIO focal scale `kf`;
 *  2. Nonlinear oblique-ray bias in VIO focal estimation;
 *  3. Binocular or single-eye cranial PnP angular drift across ±15°..±45° oblique viewing;
 *  4. Off-axis misalignment of cabinet 1:1 square footprint or vertical aiming plumb beam;
 *  5. Legacy v1 persisted calibration keys surviving across upgrades.
 */
class ObliqueProjectionInvariantTest {

    private val phoneW = 0.07014
    private val phoneH = 0.15624

    private fun quatToRotVec(dqIn: Quat): Vec3 {
        val dq = if (dqIn.w < 0f) Quat(-dqIn.x, -dqIn.y, -dqIn.z, -dqIn.w) else dqIn
        val vLen = sqrt(dq.x * dq.x + dq.y * dq.y + dq.z * dq.z)
        if (vLen < 1e-8f) return Vec3(2f * dq.x, 2f * dq.y, 2f * dq.z)
        val theta = 2f * atan2(vLen, dq.w)
        val s = theta / vLen
        return Vec3(dq.x * s, dq.y * s, dq.z * s)
    }

    private fun synthCranialObs(
        eyeCam: Vec3,
        intrinsics: CameraIntrinsics,
        headYawDeg: Float = 0f
    ): FaceObservation {
        val halfIpd = EyePositionSolver.DEFAULT_IPD_METERS * 0.5f
        val yr = Math.toRadians(headYawDeg.toDouble())
        val sX = Vec3(-cos(yr).toFloat(), 0f, sin(yr).toFloat())
        val sY = Vec3(0f, 1f, 0f)
        val sFwd = Vec3(-sin(yr).toFloat(), 0f, -cos(yr).toFloat())

        fun proj(local: Vec3): Landmark2D {
            val p = eyeCam + sX * local.x + sY * local.y + sFwd * local.z
            val uPx = intrinsics.cx - intrinsics.fx * (p.x / p.z)
            val vPx = intrinsics.cy - intrinsics.fy * (p.y / p.z)
            return Landmark2D(uPx / intrinsics.imageWidthPx, vPx / intrinsics.imageHeightPx)
        }

        // MediaPipe column-major 4x4 matrix consistent with FaceBasisInScreen (mir=false => mxSign=-1).
        val mat = FloatArray(16)
        mat[0] = -sX.x; mat[1] = sX.y; mat[2] = -sX.z
        mat[4] = -sY.x; mat[5] = sY.y; mat[6] = -sY.z
        mat[8] = -sFwd.x; mat[9] = sFwd.y; mat[10] = -sFwd.z
        mat[15] = 1f

        return FaceObservation(
            leftIris = proj(Vec3(-halfIpd, 0f, 0f)),
            rightIris = proj(Vec3(+halfIpd, 0f, 0f)),
            leftOuterCorner = proj(Vec3(-halfIpd - 0.0145f, 0f, -0.007f)),
            leftInnerCorner = proj(Vec3(-halfIpd + 0.0145f, -0.001f, 0.002f)),
            rightInnerCorner = proj(Vec3(+halfIpd - 0.0145f, -0.001f, 0.002f)),
            rightOuterCorner = proj(Vec3(+halfIpd + 0.0145f, 0f, -0.007f)),
            nasion = proj(Vec3(0f, 0.004f, 0.008f)),
            noseBridge = proj(Vec3(0f, -0.013f, 0.015f)),
            midBridge = proj(Vec3(0f, -0.005f, 0.012f)),
            glabella = proj(Vec3(0f, 0.028f, 0.006f)),
            faceTransformColumnMajor4x4 = mat
        )
    }

    private fun runPersistedGameplayScenario(
        persistedKf: Float,
        trueKf: Float,
        phoneQuatAt: (Double) -> Quat,
        worldEyeAt: (Double) -> Vec3
    ): VioCameraSelfCalibrator.Snapshot {
        val nominal = CameraIntrinsics(180.36f, 180.36f, 120f, 160f, 240, 320, false)
        val trueIntr = nominal.copy(fx = nominal.fx * trueKf, fy = nominal.fy * trueKf)
        val cal = VioCameraSelfCalibrator()
        cal.seedFromPrior(kf = persistedKf, lagOffsetMs = 0f, fromPersistedStore = true)

        val gyro = RawGyroRingBuffer(capacity = 4096)
        val t0 = 10_000_000_000L
        val durNs = 6_000_000_000L
        var qPrev = phoneQuatAt(0.0)
        var tg = t0 + 5_000_000L
        while (tg <= t0 + durNs + 100_000_000L) {
            val s = (tg - t0) * 1e-9
            val qc = phoneQuatAt(s)
            val rv = quatToRotVec((qPrev.conjugate() * qc).normalized())
            gyro.push(tg, rv.x / 0.005f, rv.y / 0.005f, rv.z / 0.005f)
            qPrev = qc
            tg += 5_000_000L
        }

        var tc = t0 + 200_000_000L
        while (tc <= t0 + durNs) {
            val s = (tc - t0) * 1e-9
            val eyeInCam = phoneQuatAt(s).conjugate().rotate(worldEyeAt(s))
            cal.onObservation(tc, synthCranialObs(eyeInCam, trueIntr), nominal, false, 0f, 0f, gyro)
            tc += 33_333_333L
        }
        return cal.snapshot()
    }

    @Test
    fun persistedKfSurvivesObliqueHeadPlusPhoneGameplayAndWristPivot() {
        val trueKf = 1.29f

        // 1. 22° phone tilt + head tracks phone (-35% visual ray) -> previously drifted kf to 1.55!
        val snapTrack = runPersistedGameplayScenario(
            persistedKf = trueKf,
            trueKf = trueKf,
            phoneQuatAt = { s -> Quat.fromAxisAngle(Vec3.UNIT_Y, (0.38 * sin(1.4 * s)).toFloat()) },
            worldEyeAt = { s -> Vec3((-0.045 * sin(1.4 * s)).toFloat(), 0f, 0.30f) }
        )
        assertEquals(VioCameraSelfCalibrator.CalibrationSource.PERSISTED, snapTrack.source)
        assertEquals("Head-tracking tilt must not poison persisted kf", trueKf, snapTrack.kfx, 1e-3f)

        // 2. 22° phone tilt + head peeks opposite (+35% visual ray) -> previously collapsed kf to 0.76!
        val snapOpp = runPersistedGameplayScenario(
            persistedKf = trueKf,
            trueKf = trueKf,
            phoneQuatAt = { s -> Quat.fromAxisAngle(Vec3.UNIT_Y, (0.38 * sin(1.4 * s)).toFloat()) },
            worldEyeAt = { s -> Vec3((+0.045 * sin(1.4 * s)).toFloat(), 0f, 0.30f) }
        )
        assertEquals(VioCameraSelfCalibrator.CalibrationSource.PERSISTED, snapOpp.source)
        assertEquals("Opposite head-peek tilt must not poison persisted kf", trueKf, snapOpp.kfx, 1e-3f)

        // 3. Handheld wrist pivot 6cm behind screen at Z=0.25m -> previously drifted kf to 1.55!
        val snapWrist = runPersistedGameplayScenario(
            persistedKf = trueKf,
            trueKf = trueKf,
            phoneQuatAt = { s -> Quat.fromAxisAngle(Vec3.UNIT_Y, (0.35 * sin(1.5 * s)).toFloat()) },
            worldEyeAt = { s -> Vec3((-0.06 * sin(0.35 * sin(1.5 * s))).toFloat(), 0f, 0.25f) }
        )
        assertEquals(VioCameraSelfCalibrator.CalibrationSource.PERSISTED, snapWrist.source)
        assertEquals("Wrist-pivot tilt must not poison persisted kf", trueKf, snapWrist.kfx, 1e-3f)

        // 4. 2-axis natural arcade peek (simultaneous phone tilt + head sway) -> previously dropped kf to 1.00!
        val snapArcade = runPersistedGameplayScenario(
            persistedKf = trueKf,
            trueKf = trueKf,
            phoneQuatAt = { s ->
                (Quat.fromAxisAngle(Vec3.UNIT_Y, (0.30 * sin(1.3 * s)).toFloat()) *
                    Quat.fromAxisAngle(Vec3.UNIT_X, (0.18 * cos(1.1 * s)).toFloat())).normalized()
            },
            worldEyeAt = { s ->
                Vec3((0.05 * sin(1.3 * s)).toFloat(), (0.03 * cos(1.1 * s)).toFloat(), 0.28f)
            }
        )
        assertEquals(VioCameraSelfCalibrator.CalibrationSource.PERSISTED, snapArcade.source)
        assertEquals("2-axis arcade peek must not poison persisted kf", trueKf, snapArcade.kfx, 1e-3f)
    }

    @Test
    fun obliqueViewingAngleFidelityAcrossBinocularAndSingleEyeFrom15To45Deg() {
        val screenSpec = DeviceCalibrationMath.computeScreenPhysicalSpec(
            widthPx = 1320,
            heightPx = 2848,
            rawXdpi = 478f,
            rawYdpi = 463f,
            densityDpi = 480
        )
        val nominal = CameraIntrinsics(180.36f, 180.36f, 120f, 160f, 240, 320, false)
        val trueKf = 1.29f
        val effIntr = nominal.copy(fx = nominal.fx * trueKf, fy = nominal.fy * trueKf)

        val zFront = CabinetDimensions.OUTER_FRONT_Z.toDouble()
        val zBack = CabinetDimensions.OUTER_BACK_Z.toDouble()
        val halfW = CabinetDimensions.OUTER_WIDTH * 0.5

        val distances = listOf(0.28f, 0.40f)
        val anglesDeg = listOf(-45f, -35f, -25f, -15f, 15f, 25f, 35f, 45f)
        val yawsDeg = listOf(0f, -30f, +30f)

        for (dist in distances) {
            for (viewDeg in anglesDeg) {
                val rad = Math.toRadians(viewDeg.toDouble())
                val trueEye = Vec3((dist * sin(rad)).toFloat(), 0f, (dist * cos(rad)).toFloat())
                val matTruth = KooimaProjection.computePhysicalWindow(
                    screenSpec.widthMeters,
                    screenSpec.heightMeters,
                    trueEye
                )
                for (yawDeg in yawsDeg) {
                    val obs = synthCranialObs(trueEye, effIntr, headYawDeg = yawDeg)
                    val solved = EyePositionSolver.solveWithCranialPnP(effIntr, obs, UserFaceCalibrator(), Vec3.ZERO, false)
                    assertNotNull("Solve must succeed at dist=$dist view=$viewDeg yaw=$yawDeg", solved)
                    solved!!

                    val estAngleDeg = Math.toDegrees(atan2(solved.eyeScreenMeters.x.toDouble(), solved.eyeScreenMeters.z.toDouble()))
                    assertEquals(
                        "Oblique angle mismatch at dist=$dist view=$viewDeg yaw=$yawDeg",
                        viewDeg.toDouble(),
                        estAngleDeg,
                        0.25
                    )

                    val matEst = KooimaProjection.computePhysicalWindow(
                        screenSpec.widthMeters,
                        screenSpec.heightMeters,
                        solved.eyeScreenMeters
                    )
                    // Verify oblique side-wall/front projected ratio matches orthoscopic ground truth within ±4.5%.
                    val flT = matTruth.projectToNdc(Vec3d(-halfW, -0.06, zFront))
                    val frT = matTruth.projectToNdc(Vec3d(+halfW, -0.06, zFront))
                    val sideEdgeX = if (viewDeg > 0f) +halfW else -halfW
                    val sideFrontT = if (viewDeg > 0f) frT else flT
                    val sideBackT = matTruth.projectToNdc(Vec3d(sideEdgeX, -0.06, zBack))
                    val sideRatioTruth = abs(sideBackT.x - sideFrontT.x) / abs(frT.x - flT.x)

                    val flE = matEst.projectToNdc(Vec3d(-halfW, -0.06, zFront))
                    val frE = matEst.projectToNdc(Vec3d(+halfW, -0.06, zFront))
                    val sideFrontE = if (viewDeg > 0f) frE else flE
                    val sideBackE = matEst.projectToNdc(Vec3d(sideEdgeX, -0.06, zBack))
                    val sideRatioEst = abs(sideBackE.x - sideFrontE.x) / abs(frE.x - flE.x)

                    val relTol = if (trueEye.z >= EyePositionSolver.MIN_CLAMPED_DEPTH_METERS) 0.01 else 0.06
                    assertEquals(
                        "Oblique side-wall ratio mismatch at dist=$dist view=$viewDeg yaw=$yawDeg",
                        sideRatioTruth,
                        sideRatioEst,
                        sideRatioTruth * relTol
                    )
                }
            }
        }
    }

    @Test
    fun verticalAimingPlumbBeamProjectsTrueToObliquePerspective() {
        val aim = VerticalAimingCalculator.AimingGuideState()
        VerticalAimingCalculator.compute(0.12f, 0.42f, -0.58f, GamePhase.MOVING_GANTRY, aim)
        assertTrue(aim.visible && aim.showBeam)

        val topPt = Vec3d(aim.reticleX.toDouble(), (aim.beamMidY + aim.beamHeight * 0.5f).toDouble(), aim.reticleZ.toDouble())
        val botPt = Vec3d(aim.reticleX.toDouble(), aim.reticleY.toDouble(), aim.reticleZ.toDouble())

        for (deg in listOf(-45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0)) {
            val rad = Math.toRadians(deg)
            val eye = Vec3((0.35 * sin(rad)).toFloat(), 0.02f, (0.35 * cos(rad)).toFloat())
            val m = KooimaProjection.computePhysicalWindow(phoneW, phoneH, eye)
            val topNdc = m.projectToNdc(topPt)
            val botNdc = m.projectToNdc(botPt)

            // Same X and Z in world space => projected NDC.x must be IDENTICAL (strictly vertical plumb line!).
            assertEquals("Plumb beam must project strictly vertical in screen X at deg=$deg", topNdc.x, botNdc.x, 1e-6)
            assertTrue("Top of plumb beam must project strictly above floor reticle at deg=$deg", topNdc.y > botNdc.y)
        }
    }

    @Test
    fun coldStartObliqueTiltConvergesAccuratelyEvenStartingAt30DegOffAxis() {
        val nominal = CameraIntrinsics(180.36f, 180.36f, 120f, 160f, 240, 320, false)
        val trueKf = 1.29f
        val trueIntr = nominal.copy(fx = nominal.fx * trueKf, fy = nominal.fy * trueKf)
        val cal = VioCameraSelfCalibrator()
        val gyro = RawGyroRingBuffer(capacity = 4096)

        val t0 = 5_000_000_000L
        val durNs = 3_500_000_000L
        // Start phone already tilted at +28° oblique angle and gently tilt around it.
        fun obliqueQuat(s: Double): Quat {
            val yaw = (0.48 + 0.24 * sin(1.3 * s)).toFloat()
            val pitch = (0.14 * cos(1.1 * s)).toFloat()
            return (Quat.fromAxisAngle(Vec3.UNIT_Y, yaw) * Quat.fromAxisAngle(Vec3.UNIT_X, pitch)).normalized()
        }
        var qPrev = obliqueQuat(0.0)
        var tg = t0 + 5_000_000L
        while (tg <= t0 + durNs + 100_000_000L) {
            val qc = obliqueQuat((tg - t0) * 1e-9)
            val rv = quatToRotVec((qPrev.conjugate() * qc).normalized())
            gyro.push(tg, rv.x / 0.005f, rv.y / 0.005f, rv.z / 0.005f)
            qPrev = qc
            tg += 5_000_000L
        }
        val worldEye = Vec3(0f, 0f, 0.34f)
        var tc = t0 + 200_000_000L
        while (tc <= t0 + durNs) {
            val eyeCam = obliqueQuat((tc - t0) * 1e-9).conjugate().rotate(worldEye)
            cal.onObservation(tc, synthCranialObs(eyeCam, trueIntr), nominal, false, 0f, 0f, gyro)
            tc += 33_333_333L
        }
        val snap = cal.snapshot()
        assertEquals(VioCameraSelfCalibrator.CalibrationSource.CONVERGED, snap.source)
        assertEquals("Oblique cold-start kf must converge within ±3.5% of 1.29", trueKf, snap.kfx, trueKf * 0.035f)
    }

    @Test
    fun v2PersistenceSchemaInvalidatesLegacyV1KeyAndCabinetContractIsLocked() {
        val key = VioCalibrationKey.fromProfile("1", 3584, 2688, 3.0f, 5.58f, 3.81f, false)
        assertTrue("Key must use v2 schema to clear legacy poisoned v1 entries, got $key", key.startsWith("v2|"))

        // Lock front-wide arcade cabinet (W=0.86m > D=0.52m, W:D=1.65:1) behind z=0 within Kooima depth budget.
        assertTrue(
            "Front width must exceed side depth by >= 1.50x so side never looks longer than front",
            CabinetDimensions.OUTER_WIDTH / CabinetDimensions.OUTER_DEPTH >= 1.50f
        )
        assertTrue(
            "Inner width must exceed inner depth by >= 1.50x",
            CabinetDimensions.INNER_WIDTH / (CabinetDimensions.MAX_Z - CabinetDimensions.MIN_Z) >= 1.50f
        )
        assertTrue("Cabinet front must remain behind zero-parallax plane z=0", CabinetDimensions.OUTER_FRONT_Z < 0f)
        assertTrue(
            "Cabinet back must fit within Kooima SCENE_MAX_DEPTH_VIRTUAL",
            -CabinetDimensions.OUTER_BACK_Z.toDouble() <= KooimaProjection.SCENE_MAX_DEPTH_VIRTUAL
        )

        // Even at a steep 45° oblique peek, projected interior side-wall length must remain strictly
        // shorter (< 0.65x) than the front facade width so the front always reads unmistakably wider.
        val eye45 = Vec3((0.35 * sin(Math.toRadians(45.0))).toFloat(), 0.06f, (0.35 * cos(Math.toRadians(45.0))).toFloat())
        val mat45 = KooimaProjection.computePhysicalWindow(phoneW, phoneH, eye45)
        val hw = CabinetDimensions.OUTER_WIDTH * 0.5
        val fl = mat45.projectToNdc(Vec3d(-hw, -0.06, CabinetDimensions.OUTER_FRONT_Z.toDouble()))
        val fr = mat45.projectToNdc(Vec3d(+hw, -0.06, CabinetDimensions.OUTER_FRONT_Z.toDouble()))
        val bl = mat45.projectToNdc(Vec3d(-hw, -0.06, CabinetDimensions.OUTER_BACK_Z.toDouble()))
        val aspect = phoneH / phoneW
        val frontLen = kotlin.math.hypot(fr.x - fl.x, (fr.y - fl.y) * aspect)
        val sideLen = kotlin.math.hypot(bl.x - fl.x, (bl.y - fl.y) * aspect)
        assertTrue(
            "At 45° oblique peek, projected side/front ratio must stay < 0.65, got ${sideLen / frontLen}",
            sideLen / frontLen < 0.65
        )
    }
}
