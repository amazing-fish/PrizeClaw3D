package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.render.OpticalBenchEyePreset
import com.amazingfish.prizeclaw3d.render.OpticalBenchGeometry
import com.amazingfish.prizeclaw3d.tracking.CameraIntrinsics
import com.amazingfish.prizeclaw3d.tracking.EyePositionSolver
import com.amazingfish.prizeclaw3d.tracking.FaceObservation
import com.amazingfish.prizeclaw3d.tracking.Landmark2D
import com.amazingfish.prizeclaw3d.tracking.TrackingTraceCodec
import com.amazingfish.prizeclaw3d.tracking.UserFaceCalibrator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class OpticalBenchDiagnosticsTest {

    @Test
    fun `50mm calibration cube projects to exact 50mm zero-parallax square across phones and fixed eye presets`() {
        val phones = listOf(
            0.068 to 0.150,
            0.070142 to 0.156240,
            0.075 to 0.165
        )
        for ((sw, sh) in phones) {
            val aperture = KooimaProjection.createScreenAperture(sw, sh)
            val corners = OpticalBenchGeometry.cubeCornersVirtual(aperture)
            assertEquals(8, corners.size)

            for (preset in OpticalBenchEyePreset.entries) {
                val eye = preset.fixedEyeMeters ?: Vec3(0.11f, -0.06f, 0.38f)
                val matrices = KooimaProjection.computePhysicalWindow(
                    physicalScreenWidthMeters = sw,
                    physicalScreenHeightMeters = sh,
                    eyePhysicalMeters = eye
                )
                // Front corners (0..3) sit strictly on z = 0 -> must project to exact 50.00 mm x 50.00 mm on glass
                val bl = matrices.projectToNdc(corners[0])
                val br = matrices.projectToNdc(corners[1])
                val tr = matrices.projectToNdc(corners[2])
                val tl = matrices.projectToNdc(corners[3])

                val widthMm = (br.x - bl.x) * 0.5 * sw * 1000.0
                val heightMm = (tl.y - bl.y) * 0.5 * sh * 1000.0
                assertEquals("Front width must be 50.0mm for ${preset.wireTag}", 50.0, widthMm, 0.02)
                assertEquals("Front height must be 50.0mm for ${preset.wireTag}", 50.0, heightMm, 0.02)
                assertEquals("Front square must have zero shear", bl.x, tl.x, 1e-6)
                assertEquals("Front square must have zero shear", br.x, tr.x, 1e-6)

                // Back corners (4..7) sit 50.0mm behind glass -> scale = ez / (ez + 0.050)
                val bBl = matrices.projectToNdc(corners[4])
                val bBr = matrices.projectToNdc(corners[5])
                val backWidthMm = (bBr.x - bBl.x) * 0.5 * sw * 1000.0
                val expectedBackMm = 50.0 * (eye.z.toDouble() / (eye.z.toDouble() + 0.050))
                assertEquals("Back width must match pinhole depth scale for ${preset.wireTag}", expectedBackMm, backWidthMm, 0.05)
            }
        }
    }

    @Test
    fun `EyePositionSolver reports rawSolvedDepthMeters and depthClamped accurately`() {
        val intrinsics = CameraIntrinsics(
            fx = 229.0f,
            fy = 229.0f,
            cx = 120.0f,
            cy = 160.0f,
            imageWidthPx = 240,
            imageHeightPx = 320,
            calibratedFromLensIntrinsic = false
        )
        // Case 1: Normal 35cm viewing distance -> ipdPx = 0.063 * 229 / 0.35 = 41.22 px -> unclamped
        val halfU35 = (41.22f * 0.5f) / 240f
        val obs35 = FaceObservation(
            leftIris = Landmark2D(0.5f - halfU35, 0.5f),
            rightIris = Landmark2D(0.5f + halfU35, 0.5f)
        )
        val res35 = EyePositionSolver.solveWithCranialPnP(
            intrinsics = intrinsics,
            obs = obs35,
            calibrator = UserFaceCalibrator(),
            imageHorizontallyMirrored = true
        )
        assertNotNull(res35)
        assertFalse("35cm depth should not clamp", res35!!.depthClamped)
        assertEquals(0.35f, res35.rawSolvedDepthMeters, 0.015f)
        assertEquals(res35.rawSolvedDepthMeters, res35.depthMeters, 1e-5f)

        // Case 2: Close 17cm viewing distance -> ipdPx = 0.063 * 229 / 0.17 = 84.86 px -> clamped to 0.22m
        val halfU17 = (84.86f * 0.5f) / 240f
        val obs17 = FaceObservation(
            leftIris = Landmark2D(0.5f - halfU17, 0.5f),
            rightIris = Landmark2D(0.5f + halfU17, 0.5f)
        )
        val res17 = EyePositionSolver.solveWithCranialPnP(
            intrinsics = intrinsics,
            obs = obs17,
            calibrator = UserFaceCalibrator(),
            imageHorizontallyMirrored = true
        )
        assertNotNull(res17)
        assertTrue("17cm raw depth must flag depthClamped=true", res17!!.depthClamped)
        assertTrue("rawSolvedDepthMeters should preserve ~0.17m", abs(res17.rawSolvedDepthMeters - 0.17f) < 0.02f)
        assertEquals(EyePositionSolver.MIN_CLAMPED_DEPTH_METERS, res17.depthMeters, 1e-5f)
    }

    @Test
    fun `TrackingTraceCodec round-trips SolveEvent and enriched RenderEvent with legacy compatibility`() {
        val solveEv = TrackingTraceCodec.TraceEvent.SolveEvent(
            timestampBootNanos = 123_456_789L,
            rawDepthMeters = 0.1842f,
            clampedDepthMeters = 0.2200f,
            depthClamped = true,
            eyeScreenMeters = Vec3(0.031f, 0.045f, 0.220f),
            vioKf = 1.274f,
            vioSource = "PERSISTED",
            faceCalibrated = true,
            yawDeg = -14.25f,
            pitchDeg = 6.50f,
            trackingMode = "BINOCULAR",
            ipdPx = 78.4f
        )
        val renderEv = TrackingTraceCodec.TraceEvent.RenderEvent(
            timestampBootNanos = 123_500_000L,
            eyeScreenMeters = Vec3(0.16321f, 0f, 0.35f),
            stateName = "BENCH_FIXED",
            benchMode = true,
            eyeMode = "FIX_25R_35",
            viewportWidthPx = 1320,
            viewportHeightPx = 2848,
            projDiag = floatArrayOf(9.98f, 4.48f, -4.65f, 0.0f)
        )
        val legacyRenderLine = "{\"type\":\"render\",\"t\":123600000,\"x\":0.01000,\"y\":0.02000,\"z\":0.35000,\"st\":\"TRACKING\"}"

        val encoded = listOf(
            TrackingTraceCodec.encodeSolve(solveEv),
            TrackingTraceCodec.encodeRender(renderEv),
            legacyRenderLine
        )
        val parsed = TrackingTraceCodec.parseLines(encoded.asSequence())
        assertEquals(3, parsed.events.size)

        val pSolve = parsed.events[0] as TrackingTraceCodec.TraceEvent.SolveEvent
        assertEquals(0.1842f, pSolve.rawDepthMeters, 1e-4f)
        assertEquals(0.2200f, pSolve.clampedDepthMeters, 1e-4f)
        assertTrue(pSolve.depthClamped)
        assertEquals(1.274f, pSolve.vioKf, 1e-3f)
        assertEquals("PERSISTED", pSolve.vioSource)
        assertTrue(pSolve.faceCalibrated)
        assertEquals(78.4f, pSolve.ipdPx, 0.05f)

        val pRender = parsed.events[1] as TrackingTraceCodec.TraceEvent.RenderEvent
        assertTrue(pRender.benchMode)
        assertEquals("FIX_25R_35", pRender.eyeMode)
        assertEquals(1320, pRender.viewportWidthPx)
        assertEquals(2848, pRender.viewportHeightPx)
        assertNotNull(pRender.projDiag)
        assertEquals(9.98f, pRender.projDiag!![0], 1e-2f)
        assertEquals(-4.65f, pRender.projDiag!![2], 1e-2f)

        val pLegacy = parsed.events[2] as TrackingTraceCodec.TraceEvent.RenderEvent
        assertFalse(pLegacy.benchMode)
        assertEquals("LIVE", pLegacy.eyeMode)
        assertEquals(0, pLegacy.viewportWidthPx)
        assertEquals(0.35f, pLegacy.eyeScreenMeters.z, 1e-4f)
    }
}
