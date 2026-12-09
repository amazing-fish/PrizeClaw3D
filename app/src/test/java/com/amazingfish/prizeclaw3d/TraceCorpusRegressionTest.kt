package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.tracking.CameraIntrinsics
import com.amazingfish.prizeclaw3d.tracking.EyePositionSolver
import com.amazingfish.prizeclaw3d.tracking.FaceObservation
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import com.amazingfish.prizeclaw3d.tracking.Landmark2D
import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.UserFaceCalibrator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

/**
 * Standardized 4-trace hardware replay & root-cause regression gates covering Issue #13, #23, and #29
 * (Refs #29).
 */
class TraceCorpusRegressionTest {

    @Test
    fun replayCorpusAllFourTracesMeetParetoAndIssue29Gates() {
        val results = TrackingReplayBenchmark.CORPUS.map { TrackingReplayBenchmark.evaluate(it) }
        println(TrackingReplayBenchmark.formatScorecard(results))

        for (r in results) {
            assertEquals(
                "Isotropic VIO invariant violated on ${r.entry.id}: kfx=${r.vioKfx}, kfy=${r.vioKfy}",
                r.vioKfx,
                r.vioKfy,
                1e-4f
            )
            if (r.entry.tags.contains("handheld") || r.entry.tags.contains("handheld-rotation")) {
                assertTrue(
                    "Handheld visual step must stay bounded on ${r.entry.id}, got ${r.maxHandheldVisStepPx}px",
                    r.maxHandheldVisStepPx <= 18.0
                )
            }
        }

        for (id in listOf("issue13_trace1", "issue13_trace2", "issue23_v062")) {
            val tr = results.first { it.entry.id == id }
            assertTrue(
                "Real handheld trace $id must converge VIO kf in [1.20, 1.38], got ${tr.vioKfx}",
                tr.vioKfx in 1.20f..1.38f
            )
        }

        val r29 = results.first { it.entry.id == "issue29_v070" }
        assertEquals("PHYSICAL_WINDOW", r29.trace.header?.optics)
        assertEquals(
            "Seeded VIO kf must stay anchored during stationary #29 head sweeps",
            1.270f,
            r29.vioKfx,
            0.01f
        )

        val closeRangeSpuriousEdgeHold = TrackingReplayBenchmark.countSpuriousFace1EdgeHoldInWindow(
            result = r29,
            startSec = 13.40,
            endSec = 13.95
        )
        assertEquals(
            "Issue #29 close-range peek (t=13.40..13.95s, z~0.125m) must trigger 0 spurious face=1 EDGE_HOLD frames",
            0,
            closeRangeSpuriousEdgeHold
        )

        val postEdgeYStats = TrackingReplayBenchmark.windowLagStats(
            result = r29,
            startSec = 5.00,
            endSec = 5.85,
            axis = TrackingReplayBenchmark.Axis.Y
        )
        assertTrue(
            "Issue #29 post-EDGE_HOLD Y reversal (5.00..5.85s) max lag must be < 0.16 rad (was 0.250 rad), got ${postEdgeYStats.maxAbsErrRad}",
            postEdgeYStats.maxAbsErrRad < 0.16f
        )
        assertTrue(
            "Issue #29 post-EDGE_HOLD Y reversal mean lag must be < 0.065 rad, got ${postEdgeYStats.meanAbsErrRad}",
            postEdgeYStats.meanAbsErrRad < 0.065f
        )
        val postEdgeSettledYStats = TrackingReplayBenchmark.windowLagStats(
            result = r29,
            startSec = 5.30,
            endSec = 5.85,
            axis = TrackingReplayBenchmark.Axis.Y
        )
        assertTrue(
            "Issue #29 post-EDGE_HOLD settled tail (5.30..5.85s) max lag must be < 0.09 rad (was 0.250 rad), got ${postEdgeSettledYStats.maxAbsErrRad}",
            postEdgeSettledYStats.maxAbsErrRad < 0.09f
        )

        val closeRevYStats = TrackingReplayBenchmark.windowLagStats(
            result = r29,
            startSec = 13.45,
            endSec = 14.45,
            axis = TrackingReplayBenchmark.Axis.Y
        )
        assertTrue(
            "Issue #29 close-range Y reversal (13.45..14.45s) max lag must be < 0.13 rad (was 0.329 rad), got ${closeRevYStats.maxAbsErrRad}",
            closeRevYStats.maxAbsErrRad < 0.13f
        )
        assertTrue(
            "Issue #29 close-range Y reversal mean lag must be < 0.065 rad, got ${closeRevYStats.meanAbsErrRad}",
            closeRevYStats.meanAbsErrRad < 0.065f
        )

        val xSweepLag1Ms = TrackingReplayBenchmark.estimateXcorrLagMs(
            result = r29,
            startSec = 0.70,
            endSec = 4.20,
            axis = TrackingReplayBenchmark.Axis.X
        )
        val xSweepLag2Ms = TrackingReplayBenchmark.estimateXcorrLagMs(
            result = r29,
            startSec = 7.80,
            endSec = 13.00,
            axis = TrackingReplayBenchmark.Axis.X
        )
        assertTrue("Clean X-sweep 1 total lag must stay <= 190ms, got ${xSweepLag1Ms}ms", xSweepLag1Ms <= 190)
        assertTrue("Clean X-sweep 2 total lag must stay <= 190ms, got ${xSweepLag2Ms}ms", xSweepLag2Ms <= 190)

        val rev1Overshoot = TrackingReplayBenchmark.turningOvershootRad(
            result = r29,
            startSec = 1.35,
            endSec = 1.75,
            axis = TrackingReplayBenchmark.Axis.X,
            isMinPeak = true
        )
        val rev3Overshoot = TrackingReplayBenchmark.turningOvershootRad(
            result = r29,
            startSec = 11.00,
            endSec = 11.35,
            axis = TrackingReplayBenchmark.Axis.X,
            isMinPeak = true
        )
        println(
            "Issue #29 detail: closeSpurEH=$closeRangeSpuriousEdgeHold, " +
                "postEdgeY=(max=${postEdgeYStats.maxAbsErrRad}, mean=${postEdgeYStats.meanAbsErrRad}, settledMax=${postEdgeSettledYStats.maxAbsErrRad}), " +
                "closeRevY=(max=${closeRevYStats.maxAbsErrRad}, mean=${closeRevYStats.meanAbsErrRad}), " +
                "xLag=(${xSweepLag1Ms}ms, ${xSweepLag2Ms}ms), " +
                "overshoot=(rev1=$rev1Overshoot, rev3=$rev3Overshoot)"
        )
        assertTrue("Rev1 X turning overshoot must stay <= 0.025 rad, got $rev1Overshoot", rev1Overshoot <= 0.025f)
        assertTrue("Rev3 X turning overshoot must stay <= 0.025 rad, got $rev3Overshoot", rev3Overshoot <= 0.025f)
    }

    @Test
    fun closeRangePeekPreservesExactRayWithoutVerticalOffsetKick() {
        val intrinsics = CameraIntrinsics(
            fx = 229f,
            fy = 229f,
            cx = 120f,
            cy = 160f,
            imageWidthPx = 240,
            imageHeightPx = 320,
            calibratedFromLensIntrinsic = false
        )
        val camOffset = Vec3(0f, 0.07265f, 0f)
        val cal = UserFaceCalibrator()
        val fusion = HeadPoseFusion(rawGyroBuffer = RawGyroRingBuffer())

        fun synthObs(zCam: Float, rxCam: Float, ryCam: Float): FaceObservation {
            val halfIpd = 0.0315f
            val cx = rxCam * zCam
            val cy = ryCam * zCam
            fun proj(p: Vec3): Landmark2D {
                val u = intrinsics.cx - intrinsics.fx * (p.x / p.z)
                val v = intrinsics.cy - intrinsics.fy * (p.y / p.z)
                return Landmark2D(u / intrinsics.imageWidthPx, v / intrinsics.imageHeightPx)
            }
            val mat = FloatArray(16)
            mat[0] = -1f; mat[5] = 1f; mat[10] = -1f; mat[15] = 1f
            return FaceObservation(
                leftIris = proj(Vec3(cx - halfIpd, cy, zCam)),
                rightIris = proj(Vec3(cx + halfIpd, cy, zCam)),
                faceTransformColumnMajor4x4 = mat
            )
        }

        // Verify close-range solve at z = 0.125 m succeeds and aligns clampedZ to 0.22 m without distorting ray.
        val closeObs = synthObs(zCam = 0.125f, rxCam = -0.05f, ryCam = -0.38f)
        val solvedClose = EyePositionSolver.solveWithCranialPnP(
            intrinsics = intrinsics,
            obs = closeObs,
            calibrator = cal,
            cameraOffsetFromScreenMeters = camOffset,
            imageHorizontallyMirrored = false
        )
        assertNotNull("Close-range face at z=0.125m must NOT return null", solvedClose)
        solvedClose!!
        assertEquals(EyePositionSolver.MIN_CLAMPED_DEPTH_METERS, solvedClose.depthMeters, 1e-4f)
        val rayX = (solvedClose.eyeScreenMeters.x - camOffset.x) / solvedClose.eyeScreenMeters.z
        val rayY = (solvedClose.eyeScreenMeters.y - camOffset.y) / solvedClose.eyeScreenMeters.z
        assertEquals(-0.05f, rayX, 0.002f)
        assertEquals(-0.38f, rayY, 0.002f)

        // Transition across the old 0.22m/0.18m boundary (0.22m -> 0.125m) at fixed camera ray (-0.05, -0.38):
        // because EyePositionSolver and HeadPoseFusion share the 0.22m clamp floor, rendered Y ray must
        // show zero vertical oy kick (< 0.004 rad).
        var tNs = 5_000_000_000L
        var ryBeforeLean = 0f
        for (i in 0 until 25) {
            val obs = synthObs(zCam = 0.22f, rxCam = -0.05f, ryCam = -0.38f)
            val s = EyePositionSolver.solveWithCranialPnP(intrinsics, obs, cal, camOffset, false)!!
            fusion.onCameraEyeSample(s.eyeScreenMeters, s.confidence, tNs, Quat.IDENTITY)
            val f = fusion.sampleForRender(tNs, Quat.IDENTITY)
            ryBeforeLean = (f.eyeScreenMeters.y - camOffset.y) / f.eyeScreenMeters.z
            tNs += 66_666_667L
        }
        var maxRyDriftRad = 0f
        for (i in 0 until 10) {
            val s = EyePositionSolver.solveWithCranialPnP(intrinsics, closeObs, cal, camOffset, false)!!
            fusion.onCameraEyeSample(s.eyeScreenMeters, s.confidence, tNs, Quat.IDENTITY)
            val f = fusion.sampleForRender(tNs, Quat.IDENTITY)
            val ryAfter = (f.eyeScreenMeters.y - camOffset.y) / f.eyeScreenMeters.z
            val drift = abs(ryAfter - ryBeforeLean)
            if (drift > maxRyDriftRad) maxRyDriftRad = drift
            tNs += 66_666_667L
        }
        assertTrue(
            "Leaning from 0.22m to z=0.125m with fixed ray must produce < 0.004 rad vertical oy kick, got $maxRyDriftRad",
            maxRyDriftRad < 0.004f
        )
    }

    @Test
    fun stationaryEdgeHoldExitRecoversRapidlyWhileHandheldStaysDamped() {
        fun simulateHoldExit(withHandheldGyroBeforeExit: Boolean): Float {
            val gyro = RawGyroRingBuffer(capacity = 4096)
            val fusion = HeadPoseFusion(rawGyroBuffer = gyro)
            var tNs = 10_000_000_000L
            val renderDtNs = 16_666_667L
            val e2rNs = 130_000_000L

            // Track steady at rx = -0.25 rad for 1.0 s.
            val startEye = Vec3(-0.25f * 0.35f, 0f, 0.35f)
            for (k in 0..14) {
                gyro.push(tNs, 0f, 0f, 0f)
                fusion.onCameraEyeSample(
                    rawEyeScreenMeters = startEye,
                    confidence = 1f,
                    frameTimestampNanos = tNs,
                    deviceQuatAtFrame = Quat.IDENTITY,
                    arrivalTimestampNanos = tNs + e2rNs,
                    pitchDeg = 0f
                )
                for (r in 0..3) {
                    val rt = tNs + r * renderDtNs
                    gyro.push(rt, 0f, 0f, 0f)
                    fusion.sampleForRender(rt, Quat.IDENTITY)
                }
                tNs += 66_666_667L
            }

            // Stall past cameraStallEdgeHoldSeconds (0.50 s) to enter EDGE_HOLD.
            for (r in 0 until 30) {
                tNs += renderDtNs
                // If handheld, inject a realistic 1.10 rad/s roll oscillation that settles back to 0 rad at exit.
                val wx = if (withHandheldGyroBeforeExit) {
                    (1.10 * sin(2.0 * PI * 2.0 * (r * 0.01667))).toFloat()
                } else {
                    0f
                }
                gyro.push(tNs, wx, 0f, 0f)
                fusion.sampleForRender(tNs, Quat.IDENTITY)
            }

            // Exit EDGE_HOLD with reversed head position at rx = +0.10 rad (0.35 rad reversal step).
            val reversedEye = Vec3(+0.10f * 0.35f, 0f, 0.35f)
            var tCam = tNs - e2rNs
            var lastRayX = -0.25f
            for (step in 0 until 15) { // 0.25 s window
                tNs += renderDtNs
                gyro.push(tNs, 0f, 0f, 0f)
                if (step % 4 == 0) {
                    tCam = tNs - e2rNs
                    gyro.push(tCam, 0f, 0f, 0f)
                    fusion.onCameraEyeSample(
                        rawEyeScreenMeters = reversedEye,
                        confidence = 1f,
                        frameTimestampNanos = tCam,
                        deviceQuatAtFrame = Quat.IDENTITY,
                        arrivalTimestampNanos = tNs,
                        pitchDeg = 0f
                    )
                }
                val out = fusion.sampleForRender(tNs, Quat.IDENTITY)
                lastRayX = out.eyeScreenMeters.x / out.eyeScreenMeters.z
            }
            return lastRayX
        }

        val stationaryEndRay = simulateHoldExit(withHandheldGyroBeforeExit = false)
        val handheldEndRay = simulateHoldExit(withHandheldGyroBeforeExit = true)

        assertTrue(
            "Stationary phone exiting EDGE_HOLD must converge within 0.05 rad of +0.10 target in 0.25s, got $stationaryEndRay",
            abs(stationaryEndRay - 0.10f) <= 0.05f
        )
        assertTrue(
            "Handheld phone exiting EDGE_HOLD must remain strictly speed-damped (ray <= -0.14 rad after 0.25s), got $handheldEndRay",
            handheldEndRay <= -0.14f
        )
    }

    @Test
    fun reversalMomentumSheddingPivotsOnFirstReversedFrameWithoutOvershoot() {
        val gyro = RawGyroRingBuffer(capacity = 4096)
        val fusion = HeadPoseFusion(rawGyroBuffer = gyro)
        val t0 = 20_000_000_000L
        val e2rNs = 125_000_000L
        val camPeriodNs = 83_333_333L // ~12 fps matching SGT-AL10
        val renderPeriodNs = 16_666_667L

        for (i in 0..8) {
            val exp = t0 + i * camPeriodNs
            gyro.push(exp, 0f, 0f, 0f)
            fusion.onCameraEyeSample(Vec3(0f, 0f, 0.35f), 1f, exp, Quat.IDENTITY, arrivalTimestampNanos = exp + e2rNs, pitchDeg = 0f)
            var rt = exp
            while (rt < exp + camPeriodNs) {
                gyro.push(rt, 0f, 0f, 0f)
                fusion.sampleForRender(rt, Quat.IDENTITY)
                rt += renderPeriodNs
            }
        }

        fun targetRayAt(sec: Double): Float {
            return when {
                sec < 0.35 -> (1.2 * sec).coerceAtMost(0.40).toFloat()
                sec < 0.70 -> (0.40 - 1.2 * (sec - 0.35)).coerceAtLeast(0.0).toFloat()
                else -> 0f
            }
        }

        val sweepStart = t0 + 9 * camPeriodNs
        var nextCam = sweepStart
        val pending = ArrayDeque<Pair<Long, Float>>()
        var maxRayX = Float.NEGATIVE_INFINITY
        var rayAt750Ms = 1f
        var t = sweepStart
        while (t <= sweepStart + 1_100_000_000L) {
            gyro.push(t, 0f, 0f, 0f)
            while (nextCam <= t) {
                val sec = (nextCam - sweepStart) * 1e-9
                pending.addLast(nextCam to targetRayAt(sec))
                nextCam += camPeriodNs
            }
            while (pending.isNotEmpty() && pending.first().first + e2rNs <= t) {
                val (exp, rayX) = pending.removeFirst()
                fusion.onCameraEyeSample(
                    rawEyeScreenMeters = Vec3(rayX * 0.35f, 0f, 0.35f),
                    confidence = 1f,
                    frameTimestampNanos = exp,
                    deviceQuatAtFrame = Quat.IDENTITY,
                    arrivalTimestampNanos = exp + e2rNs,
                    pitchDeg = 0f
                )
            }
            val out = fusion.sampleForRender(t, Quat.IDENTITY)
            val rx = out.eyeScreenMeters.x / out.eyeScreenMeters.z
            if (rx > maxRayX) maxRayX = rx
            val secNow = (t - sweepStart) * 1e-9
            if (secNow >= 0.74 && secNow <= 0.76) rayAt750Ms = rx
            t += renderPeriodNs
        }

        assertTrue("Reversal peak must overshoot +0.40 rad target by <= 0.015 rad, got maxRayX=$maxRayX", maxRayX <= 0.415f)
        assertTrue("Reversal must unwind rapidly by t=0.75s (ray <= 0.14 rad), got $rayAt750Ms", rayAt750Ms <= 0.14f)
    }
}
