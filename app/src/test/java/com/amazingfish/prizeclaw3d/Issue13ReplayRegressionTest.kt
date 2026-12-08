package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.ProjectionMode
import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry
import com.amazingfish.prizeclaw3d.telemetry.ScreenProbe
import com.amazingfish.prizeclaw3d.tracking.EyeTrackingMode
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.TrackingTraceCodec
import com.amazingfish.prizeclaw3d.tracking.TrackingTraceReplayer
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.BufferedReader
import java.io.InputStreamReader
import java.util.zip.GZIPInputStream
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max

/**
 * Root-cause regression & invariant gates anchored to Issue #13 SGT-AL10 real hardware traces
 * (Refs #14 #13).
 */
class Issue13ReplayRegressionTest {

    private companion object {
        const val VIEWPORT_W = 1320
        const val VIEWPORT_H = 2848
    }

    private fun loadTrace(resourcePath: String): TrackingTraceCodec.ParsedTrace {
        val stream = requireNotNull(javaClass.getResourceAsStream(resourcePath)) {
            "Missing trace resource $resourcePath"
        }
        return stream.use { raw ->
            GZIPInputStream(raw).use { gz ->
                BufferedReader(InputStreamReader(gz, Charsets.UTF_8)).useLines { lines ->
                    TrackingTraceCodec.parseLines(lines)
                }
            }
        }
    }

    private fun projectBackProbePx(
        eyeMeters: Vec3,
        screenWidthMeters: Double,
        screenHeightMeters: Double
    ): Pair<Float, Float> {
        val matrices = KooimaProjection.computeForMode(
            mode = ProjectionMode.PHYSICAL_WINDOW,
            physicalScreenWidthMeters = screenWidthMeters,
            physicalScreenHeightMeters = screenHeightMeters,
            eyePhysicalMeters = eyeMeters
        )
        val out = FloatArray(2)
        val ok = ScreenProbe.projectToPixels(
            matrices = matrices,
            zVirtual = QualityTelemetry.PROBE_BACK_Z,
            viewportWidthPx = VIEWPORT_W,
            viewportHeightPx = VIEWPORT_H,
            out = out,
            offset = 0
        )
        assertTrue("Back probe must project inside forward frustum", ok)
        return out[0] to out[1]
    }

    private fun buildRawGyroBuffer(trace: TrackingTraceCodec.ParsedTrace): Pair<RawGyroRingBuffer, List<TrackingTraceCodec.TraceEvent.GyroEvent>> {
        val list = trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.GyroEvent>()
        val buf = RawGyroRingBuffer(capacity = max(RawGyroRingBuffer.DEFAULT_CAPACITY, list.size + 64))
        for (g in list) {
            buf.push(g.timestampBootNanos, g.wx, g.wy, g.wz)
        }
        return buf to list
    }

    @Test
    fun rejectedOutlierFrameHasZeroSideEffect() {
        fun setupPair(): Pair<HeadPoseFusion, RawGyroRingBuffer> {
            val gyro = RawGyroRingBuffer()
            val fusion = HeadPoseFusion(rawGyroBuffer = gyro)
            val t0 = 10_000_000_000L
            for (i in 0..30) {
                val t = t0 + i * 33_333_333L
                gyro.push(t, 0f, 0f, 0f)
                fusion.onCameraEyeSample(
                    rawEyeScreenMeters = Vec3(0f, 0.02f, 0.45f),
                    confidence = 1f,
                    frameTimestampNanos = t,
                    deviceQuatAtFrame = Quat.IDENTITY,
                    arrivalTimestampNanos = t + 40_000_000L,
                    pitchDeg = 0f
                )
                fusion.sampleForRender(t + 16_000_000L, null)
            }
            // Apply +10 deg X rotation (tilting phone upward) at 1 rad/s over ~175ms.
            val tTiltStart = t0 + 30 * 33_333_333L + 5_000_000L
            val omegaX = Math.toRadians(10.0).toFloat() / 0.175f
            for (k in 0..35) {
                gyro.push(tTiltStart + k * 5_000_000L, omegaX, 0f, 0f)
            }
            return fusion to gyro
        }

        val (fusionWithOutlier, _) = setupPair()
        val (fusionClean, _) = setupPair()

        val tOutlierExp = 10_000_000_000L + 30 * 33_333_333L + 180_000_000L
        // Inject a huge >0.30 rad outlier that must be rejected on first occurrence.
        fusionWithOutlier.onCameraEyeSample(
            rawEyeScreenMeters = Vec3(0f, -0.25f, 0.45f),
            confidence = 1f,
            frameTimestampNanos = tOutlierExp,
            deviceQuatAtFrame = null,
            arrivalTimestampNanos = tOutlierExp + 50_000_000L,
            pitchDeg = 0f
        )
        assertEquals(1, fusionWithOutlier.rejectedOutlierCount())

        for (step in 1..10) {
            val tRender = tOutlierExp + 50_000_000L + step * 16_666_667L
            val a = fusionWithOutlier.sampleForRender(tRender, null).eyeScreenMeters
            val b = fusionClean.sampleForRender(tRender, null).eyeScreenMeters
            assertEquals("X must match bit-for-bit at step $step", b.x, a.x, 1e-6f)
            assertEquals("Y must match bit-for-bit at step $step", b.y, a.y, 1e-6f)
            assertEquals("Z must match bit-for-bit at step $step", b.z, a.z, 1e-6f)
        }
    }

    @Test
    fun corruptedRoiPitchJumpRejectedWithoutSideEffect() {
        fun setup(): Pair<HeadPoseFusion, RawGyroRingBuffer> {
            val gyro = RawGyroRingBuffer()
            val fusion = HeadPoseFusion(rawGyroBuffer = gyro)
            val t0 = 20_000_000_000L
            for (i in 0..30) {
                val t = t0 + i * 33_333_333L
                gyro.push(t, 0f, 0f, 0f)
                fusion.onCameraEyeSample(
                    rawEyeScreenMeters = Vec3(0f, 0.02f, 0.45f),
                    confidence = 1f,
                    frameTimestampNanos = t,
                    deviceQuatAtFrame = Quat.IDENTITY,
                    arrivalTimestampNanos = t + 40_000_000L,
                    pitchDeg = 15f
                )
                fusion.sampleForRender(t + 16_000_000L, null)
            }
            val tStart = t0 + 30 * 33_333_333L + 5_000_000L
            val omegaX = Math.toRadians(8.0).toFloat() / 0.14f
            for (k in 0..28) {
                gyro.push(tStart + k * 5_000_000L, omegaX, 0f, 0f)
            }
            return fusion to gyro
        }

        val (corrupted, _) = setup()
        val (baseline, _) = setup()

        val tExp = 20_000_000_000L + 30 * 33_333_333L + 145_000_000L
        // Expected gyro-predicted ray_y is ~0.044 + tan(8 deg) ~= 0.185; report 0.065 (rayJump ~= 0.12)
        // with a simultaneous -20 deg pitch jump (MediaPipe trapped ROI signature from Issue #13 cam[22]).
        corrupted.onCameraEyeSample(
            rawEyeScreenMeters = Vec3(0f, 0.065f * 0.45f, 0.45f),
            confidence = 1f,
            frameTimestampNanos = tExp,
            deviceQuatAtFrame = null,
            arrivalTimestampNanos = tExp + 40_000_000L,
            pitchDeg = -5f
        )
        assertEquals(1, corrupted.rejectedOutlierCount())

        val eCorrupted = corrupted.sampleForRender(tExp + 50_000_000L, null).eyeScreenMeters
        val eBaseline = baseline.sampleForRender(tExp + 50_000_000L, null).eyeScreenMeters
        assertEquals(eBaseline.x, eCorrupted.x, 1e-6f)
        assertEquals(eBaseline.y, eCorrupted.y, 1e-6f)
        assertEquals(eBaseline.z, eCorrupted.z, 1e-6f)
    }

    @Test
    fun delayedHealthyStreamStaysInTrackingNotEdgeHold() {
        val fusion = HeadPoseFusion()
        val t0 = 5_000_000_000L
        val e2rNs = 185_000_000L
        val camPeriodNs = 120_000_000L
        val renderPeriodNs = 16_666_667L

        var nextCamExp = t0
        val pending = ArrayDeque<Long>()
        var trackingFrames = 0
        var edgeHoldFrames = 0

        var t = t0
        var maxDegradedHorizonMs = 0f
        while (t < t0 + 3_500_000_000L) {
            while (nextCamExp <= t) {
                pending.addLast(nextCamExp)
                nextCamExp += camPeriodNs
            }
            while (pending.isNotEmpty() && pending.first() + e2rNs <= t) {
                val exp = pending.removeFirst()
                fusion.onCameraEyeSample(
                    rawEyeScreenMeters = Vec3(0.01f, 0.01f, 0.45f),
                    confidence = 1f,
                    frameTimestampNanos = exp,
                    deviceQuatAtFrame = Quat.IDENTITY,
                    arrivalTimestampNanos = exp + e2rNs,
                    pitchDeg = 0f
                )
            }
            val res = fusion.sampleForRender(t, Quat.IDENTITY, photonLeadNanos = 33_000_000L)
            if (t - t0 >= 600_000_000L) {
                when (res.state) {
                    HeadPoseFusion.TrackingState.TRACKING -> trackingFrames++
                    HeadPoseFusion.TrackingState.EDGE_HOLD -> edgeHoldFrames++
                    else -> Unit
                }
                if (res.predictionHorizonMs > maxDegradedHorizonMs) {
                    maxDegradedHorizonMs = res.predictionHorizonMs
                }
            }
            t += renderPeriodNs
        }
        assertTrue("Healthy 185ms-delayed stream must stay TRACKING, got tracking=$trackingFrames", trackingFrames > 150)
        assertEquals("Healthy delayed stream must not spuriously enter EDGE_HOLD", 0, edgeHoldFrames)
        assertTrue(
            "Starved 185ms/120ms stream must taper prediction horizon below 1.0ms, got ${"%.2f".format(maxDegradedHorizonMs)}ms",
            maxDegradedHorizonMs < 1.0f
        )
    }

    @Test
    fun abruptStopProducesZeroBackAndForthRinging() {
        val fusion = HeadPoseFusion()
        val t0 = 1_000_000_000L
        val stopNs = t0 + 900_000_000L
        val v = 0.25f
        val trueX: (Long) -> Float = { ns ->
            -0.12f + v * ((minOf(ns, stopNs) - t0) * 1e-9f)
        }

        val camDelayNs = 50_000_000L
        var nextCam = t0
        val pending = ArrayDeque<Pair<Long, Vec3>>()
        val postStopX = ArrayList<Float>()

        var t = t0
        while (t < t0 + 2_200_000_000L) {
            while (nextCam <= t) {
                pending.addLast(nextCam to Vec3(trueX(nextCam), 0.01f, 0.45f))
                nextCam += 33_333_333L
            }
            while (pending.isNotEmpty() && pending.first().first + camDelayNs <= t) {
                val (exp, eye) = pending.removeFirst()
                fusion.onCameraEyeSample(
                    rawEyeScreenMeters = eye,
                    confidence = 1f,
                    frameTimestampNanos = exp,
                    deviceQuatAtFrame = Quat.IDENTITY,
                    arrivalTimestampNanos = exp + camDelayNs,
                    pitchDeg = 0f
                )
            }
            val out = fusion.sampleForRender(t, Quat.IDENTITY, photonLeadNanos = 33_000_000L)
            if (t >= stopNs) {
                postStopX.add(out.eyeScreenMeters.x)
            }
            t += 16_666_667L
        }

        val peakIdx = postStopX.indices.maxByOrNull { postStopX[it] } ?: 0
        // Once velocity decays past the peak overshoot, settling back to target must stay smooth
        // without back-and-forth ringing (CV-Kalman single velocity settle stays < 0.5 mm).
        var minAfterPeak = Float.POSITIVE_INFINITY
        var maxReboundMm = 0f
        for (k in peakIdx until postStopX.size) {
            val x = postStopX[k]
            if (x < minAfterPeak) {
                minAfterPeak = x
            } else {
                val reboundMm = (x - minAfterPeak) * 1000f
                if (reboundMm > maxReboundMm) maxReboundMm = reboundMm
            }
        }
        assertTrue("Abrupt stop must settle smoothly without ringing, rebound=${"%.3f".format(maxReboundMm)}mm", maxReboundMm < 0.5f)
    }

    @Test
    fun targetStepReversalHasZeroSpringOvershoot() {
        val fusion = HeadPoseFusion()
        val t0 = 5_000_000_000L
        var t = t0
        for (i in 0..30) {
            fusion.onCameraEyeSample(
                rawEyeScreenMeters = Vec3(0f, 0.02f, 0.45f),
                confidence = 1f,
                frameTimestampNanos = t,
                deviceQuatAtFrame = Quat.IDENTITY,
                arrivalTimestampNanos = t + 35_000_000L,
                pitchDeg = 0f
            )
            fusion.sampleForRender(t + 16_666_667L, Quat.IDENTITY)
            t += 33_333_333L
        }
        // Step target to +60mm for 3 render frames to build visual correction motion.
        fusion.onCameraEyeSample(
            rawEyeScreenMeters = Vec3(0.06f, 0.02f, 0.45f),
            confidence = 1f,
            frameTimestampNanos = t,
            deviceQuatAtFrame = Quat.IDENTITY,
            arrivalTimestampNanos = t + 35_000_000L,
            pitchDeg = 0f
        )
        for (k in 0 until 3) {
            t += 16_666_667L
            fusion.sampleForRender(t, Quat.IDENTITY)
        }
        // Immediately reverse target back to 0.0m: 1st-order error absorption must NEVER overshoot past 0.
        fusion.onCameraEyeSample(
            rawEyeScreenMeters = Vec3(0f, 0.02f, 0.45f),
            confidence = 1f,
            frameTimestampNanos = t,
            deviceQuatAtFrame = Quat.IDENTITY,
            arrivalTimestampNanos = t + 35_000_000L,
            pitchDeg = 0f
        )
        var minX = Float.POSITIVE_INFINITY
        for (k in 0 until 25) {
            t += 16_666_667L
            val cur = fusion.sampleForRender(t, Quat.IDENTITY).eyeScreenMeters.x
            if (cur < minX) minX = cur
        }
        assertTrue("Reversal must never overshoot below 0.0m, got minX=$minX", minX >= -1e-4f)
    }

    @Test
    fun replayIssue13Trace2EliminatesViolentJumpsAndGyroOppositeReversals() {
        val trace = loadTrace("/traces/sgt_al10_trace_2.jsonl.gz")
        val meta = requireNotNull(trace.meta)
        val out = TrackingTraceReplayer.replay(trace)
        val (gyroBuf, gyros) = buildRawGyroBuffer(trace)

        val edgeHoldCount = out.frames.count { it.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD }
        val edgeHoldFrac = edgeHoldCount.toDouble() / out.frames.size.coerceAtLeast(1)
        assertTrue(
            "Issue #13 Trace 2 EDGE_HOLD fraction must drop below 0.35 (was 0.988), got ${"%.3f".format(edgeHoldFrac)}",
            edgeHoldFrac < 0.35
        )
        assertTrue("VIO outlier gate must catch MediaPipe traps in Trace 2", out.rejectedOutlierCount > 0)

        val p2 = out.frames.map { projectBackProbePx(it.fused.eyeScreenMeters, meta.screenWidthMeters, meta.screenHeightMeters) }
        var maxTotalDp2 = 0.0
        var maxTrapWindowDp2 = 0.0
        var maxVisualStepPx = 0.0
        var oppGyroReversalFrames = 0

        for (i in 1 until out.frames.size) {
            val f0 = out.frames[i - 1]
            val f1 = out.frames[i]
            val dp2 = hypot((p2[i].first - p2[i - 1].first).toDouble(), (p2[i].second - p2[i - 1].second).toDouble())

            val stepGyro = gyroBuf.integrateDeltaQuat(f0.timestampBootNanos, f1.timestampBootNanos)
            val gfEye = stepGyro.deltaQuat.conjugate().rotate(f0.fused.eyeScreenMeters)
            val p2Gf = projectBackProbePx(gfEye, meta.screenWidthMeters, meta.screenHeightMeters)
            val visStep = hypot((p2[i].first - p2Gf.first).toDouble(), (p2[i].second - p2Gf.second).toDouble())

            if (i >= 15 &&
                f1.fused.state != HeadPoseFusion.TrackingState.REACQUIRING &&
                f1.fused.state != HeadPoseFusion.TrackingState.DEGRADING_TO_DEFAULT
            ) {
                maxTotalDp2 = max(maxTotalDp2, dp2)
                maxVisualStepPx = max(maxVisualStepPx, visStep)
                if (i in 198..295 || i in 620..670) {
                    maxTrapWindowDp2 = max(maxTrapWindowDp2, dp2)
                }
            }

            // cam[22..27] window (f=198..235) and cam[73..76] window (f=620..670)
            if (i in 198..235 || i in 620..670) {
                var sumWx = 0.0
                var gCnt = 0
                for (g in gyros) {
                    if (g.timestampBootNanos > f0.timestampBootNanos && g.timestampBootNanos <= f1.timestampBootNanos) {
                        sumWx += g.wx
                        gCnt++
                    }
                }
                val meanWx = if (gCnt > 0) sumWx / gCnt else 0.0
                val dyPx = p2[i].second - p2[i - 1].second
                // Positive wx pitches screen backward -> world eye rises -> back wall probe drops on screen (dyPx < 0).
                if ((meanWx > 0.15 && dyPx > 8.0) || (meanWx < -0.15 && dyPx < -8.0)) {
                    oppGyroReversalFrames++
                }
            }
        }

        assertTrue("Trace 2 max visual-only step must be <= 20 px, got ${"%.1f".format(maxVisualStepPx)}", maxVisualStepPx <= 20.0)
        assertTrue("Trace 2 max trap-window dp2 must be <= 45 px (was 146.7 px), got ${"%.1f".format(maxTrapWindowDp2)}", maxTrapWindowDp2 <= 45.0)
        assertTrue("Trace 2 max post-warmup dp2 must be <= 55 px (was 146.7 px), got ${"%.1f".format(maxTotalDp2)}", maxTotalDp2 <= 55.0)
        assertTrue(
            "Trace 2 gyro-opposite Y reversals in cam[22..27]/cam[73..76] must be <= 2, got $oppGyroReversalFrames",
            oppGyroReversalFrames <= 2
        )
    }

    @Test
    fun replayIssue13Trace1StaysTrackingAndSmooth() {
        val trace = loadTrace("/traces/sgt_al10_trace_1.jsonl.gz")
        val meta = requireNotNull(trace.meta)
        val out = TrackingTraceReplayer.replay(trace)
        val (gyroBuf, _) = buildRawGyroBuffer(trace)

        val edgeHoldCount = out.frames.count { it.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD }
        val edgeHoldFrac = edgeHoldCount.toDouble() / out.frames.size.coerceAtLeast(1)
        assertTrue(
            "Issue #13 Trace 1 EDGE_HOLD fraction must drop below 0.30 (was 0.914), got ${"%.3f".format(edgeHoldFrac)}",
            edgeHoldFrac < 0.30
        )

        val p2 = out.frames.map { projectBackProbePx(it.fused.eyeScreenMeters, meta.screenWidthMeters, meta.screenHeightMeters) }
        var maxTotalDp2 = 0.0
        var maxVisualStepPx = 0.0
        for (i in 15 until out.frames.size) {
            val f0 = out.frames[i - 1]
            val f1 = out.frames[i]
            val st = f1.fused.state
            if (st != HeadPoseFusion.TrackingState.REACQUIRING &&
                st != HeadPoseFusion.TrackingState.DEGRADING_TO_DEFAULT
            ) {
                val dp2 = hypot((p2[i].first - p2[i - 1].first).toDouble(), (p2[i].second - p2[i - 1].second).toDouble())
                maxTotalDp2 = max(maxTotalDp2, dp2)
                val stepGyro = gyroBuf.integrateDeltaQuat(f0.timestampBootNanos, f1.timestampBootNanos)
                val gfEye = stepGyro.deltaQuat.conjugate().rotate(f0.fused.eyeScreenMeters)
                val p2Gf = projectBackProbePx(gfEye, meta.screenWidthMeters, meta.screenHeightMeters)
                val visStep = hypot((p2[i].first - p2Gf.first).toDouble(), (p2[i].second - p2Gf.second).toDouble())
                maxVisualStepPx = max(maxVisualStepPx, visStep)
            }
        }
        assertTrue("Trace 1 max visual-only step must be <= 20 px, got ${"%.1f".format(maxVisualStepPx)}", maxVisualStepPx <= 20.0)
        assertTrue("Trace 1 max tracking dp2 must be <= 40 px, got ${"%.1f".format(maxTotalDp2)}", maxTotalDp2 <= 40.0)
    }
}
