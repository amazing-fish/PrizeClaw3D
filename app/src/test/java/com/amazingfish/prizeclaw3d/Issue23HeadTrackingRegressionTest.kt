package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.ProjectionMode
import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry
import com.amazingfish.prizeclaw3d.telemetry.ScreenProbe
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
import kotlin.math.PI
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin

/**
 * Root-cause regression & head-responsiveness gates anchored to Issue #23 SGT-AL10 v0.6.2 trace
 * (Refs #24 #23 #14 #15 #13).
 */
class Issue23HeadTrackingRegressionTest {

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

    @Test
    fun replayIssue23RestoresStationaryPhoneHeadTrackingWhilePreservingSmoothHandheld() {
        val trace = loadTrace("/traces/sgt_al10_issue23_v062.jsonl.gz")
        val meta = requireNotNull(trace.meta)
        val out = TrackingTraceReplayer.replay(trace)
        val gyroList = trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.GyroEvent>()
        val gyroBuf = RawGyroRingBuffer(capacity = max(RawGyroRingBuffer.DEFAULT_CAPACITY, gyroList.size + 64))
        for (g in gyroList) gyroBuf.push(g.timestampBootNanos, g.wx, g.wy, g.wz)

        val t0 = gyroList.first().timestampBootNanos

        val cams = trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.CameraEvent>()
        var camIdx = 0
        var lastArrivedCam: TrackingTraceCodec.TraceEvent.CameraEvent? = null
        var maxRightPeakMeters = Float.NEGATIVE_INFINITY
        var minReverseCrossMeters = Float.POSITIVE_INFINITY
        var headSweepFrames = 0
        var headSweepEdgeHold = 0
        var activeFace1Frames = 0
        var spuriousFace1EdgeHold = 0
        for (f in out.frames) {
            while (camIdx < cams.size &&
                maxOf(cams[camIdx].arrivalBootNanos, cams[camIdx].timestampBootNanos) <= f.timestampBootNanos
            ) {
                lastArrivedCam = cams[camIdx]
                camIdx++
            }
            val sec = (f.timestampBootNanos - t0) * 1e-9
            if (sec in 2.75..3.15 && f.fused.eyeScreenMeters.x > maxRightPeakMeters) {
                maxRightPeakMeters = f.fused.eyeScreenMeters.x
            }
            if (sec in 3.60..5.00 && f.fused.eyeScreenMeters.x < minReverseCrossMeters) {
                minReverseCrossMeters = f.fused.eyeScreenMeters.x
            }
            if (sec in 2.00..8.90) {
                headSweepFrames++
                if (f.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD) {
                    headSweepEdgeHold++
                }
                val latest = lastArrivedCam
                if (latest != null &&
                    latest.observation != null &&
                    (f.timestampBootNanos - maxOf(latest.arrivalBootNanos, latest.timestampBootNanos)) <= 350_000_000L
                ) {
                    activeFace1Frames++
                    if (f.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD) {
                        spuriousFace1EdgeHold++
                    }
                }
            }
        }
        assertTrue(
            "Issue #23 t=2.75..3.15s right head sweep must reach >= +85mm (was +52mm), got ${"%.1f".format(maxRightPeakMeters * 1000f)}mm",
            maxRightPeakMeters >= 0.085f
        )
        assertTrue(
            "Issue #23 t=3.60..5.00s reverse sweep must cross <= -40mm (was stuck at +140..+153mm), got ${"%.1f".format(minReverseCrossMeters * 1000f)}mm",
            minReverseCrossMeters <= -0.040f
        )
        val edgeHoldFrac = headSweepEdgeHold.toDouble() / headSweepFrames.coerceAtLeast(1)
        assertTrue(
            "Issue #23 head-sweep EDGE_HOLD fraction must stay at raw face=0 floor <= 0.46 (was ~0.49), got ${"%.3f".format(edgeHoldFrac)}",
            edgeHoldFrac <= 0.46
        )
        val spuriousFace1Frac = spuriousFace1EdgeHold.toDouble() / activeFace1Frames.coerceAtLeast(1)
        assertTrue(
            "Issue #23 active face=1 frames must not be spuriously locked into EDGE_HOLD (< 0.05), got ${"%.3f".format(spuriousFace1Frac)}",
            spuriousFace1Frac < 0.05
        )

        // 2. Handheld rotation segment (t0 + 9.0s .. end) must remain smooth with zero visual steps > 18 px.
        val p2 = out.frames.map { projectBackProbePx(it.fused.eyeScreenMeters, meta.screenWidthMeters, meta.screenHeightMeters) }
        var maxHandheldVisStepPx = 0.0
        for (i in 1 until out.frames.size) {
            val f0 = out.frames[i - 1]
            val f1 = out.frames[i]
            val sec = (f1.timestampBootNanos - t0) * 1e-9
            if (sec < 9.0) continue
            if (f1.fused.state == HeadPoseFusion.TrackingState.REACQUIRING ||
                f1.fused.state == HeadPoseFusion.TrackingState.DEGRADING_TO_DEFAULT
            ) {
                continue
            }
            val e0 = f0.fused.eyeScreenMeters
            val e1 = f1.fused.eyeScreenMeters
            if (kotlin.math.abs(e0.x / e0.z) >= 1.42f || kotlin.math.abs(e0.y / e0.z) >= 1.42f ||
                kotlin.math.abs(e1.x / e1.z) >= 1.42f || kotlin.math.abs(e1.y / e1.z) >= 1.42f
            ) {
                continue
            }
            val stepGyro = gyroBuf.integrateDeltaQuat(f0.timestampBootNanos, f1.timestampBootNanos)
            val gfEye = stepGyro.deltaQuat.conjugate().rotate(f0.fused.eyeScreenMeters)
            val p2Gf = projectBackProbePx(gfEye, meta.screenWidthMeters, meta.screenHeightMeters)
            val visStep = hypot((p2[i].first - p2Gf.first).toDouble(), (p2[i].second - p2Gf.second).toDouble())
            if (visStep > maxHandheldVisStepPx) maxHandheldVisStepPx = visStep
        }
        assertTrue(
            "Issue #23 handheld rotation max visual-only step must stay <= 18 px, got ${"%.1f".format(maxHandheldVisStepPx)}",
            maxHandheldVisStepPx <= 18.0
        )
    }

    @Test
    fun briskTenFpsHeadSweepFollowsWithoutFalseOutlierLockup() {
        val gyro = RawGyroRingBuffer()
        val fusion = HeadPoseFusion(rawGyroBuffer = gyro)
        val t0 = 10_000_000_000L
        val e2rNs = 160_000_000L
        val camPeriodNs = 100_000_000L
        val renderPeriodNs = 16_666_667L

        // Warm up centered for 0.8s so REACQUIRING completes.
        for (i in 0..7) {
            val exp = t0 + i * camPeriodNs
            gyro.push(exp, 0f, 0f, 0f)
            fusion.onCameraEyeSample(
                rawEyeScreenMeters = Vec3(0f, 0f, 0.35f),
                confidence = 1f,
                frameTimestampNanos = exp,
                deviceQuatAtFrame = Quat.IDENTITY,
                arrivalTimestampNanos = exp + e2rNs,
                pitchDeg = 0f
            )
            var rt = exp + 16_000_000L
            while (rt < exp + camPeriodNs) {
                gyro.push(rt, 0f, 0f, 0f)
                fusion.sampleForRender(rt, Quat.IDENTITY)
                rt += renderPeriodNs
            }
        }

        // Sweep ±120 mm at 0.55 Hz -> peak speed ~1.2 rad/s over 3.5 seconds at starved 10fps / 160ms latency.
        var maxRenderedX = Float.NEGATIVE_INFINITY
        var minRenderedX = Float.POSITIVE_INFINITY
        var edgeHoldCount = 0

        val sweepStart = t0 + 8 * camPeriodNs
        var nextCam = sweepStart
        val pending = ArrayDeque<Pair<Long, Vec3>>()
        var t = sweepStart
        while (t < sweepStart + 3_500_000_000L) {
            gyro.push(t, 0f, 0f, 0f)
            while (nextCam <= t) {
                val sec = (nextCam - sweepStart) * 1e-9
                val trueX = (0.120 * sin(2.0 * PI * 0.55 * sec)).toFloat()
                pending.addLast(nextCam to Vec3(trueX, 0f, 0.35f))
                nextCam += camPeriodNs
            }
            while (pending.isNotEmpty() && pending.first().first + e2rNs <= t) {
                val (exp, eye) = pending.removeFirst()
                fusion.onCameraEyeSample(
                    rawEyeScreenMeters = eye,
                    confidence = 1f,
                    frameTimestampNanos = exp,
                    deviceQuatAtFrame = Quat.IDENTITY,
                    arrivalTimestampNanos = exp + e2rNs,
                    pitchDeg = 0f
                )
            }
            val out = fusion.sampleForRender(t, Quat.IDENTITY)
            if (out.eyeScreenMeters.x > maxRenderedX) maxRenderedX = out.eyeScreenMeters.x
            if (out.eyeScreenMeters.x < minRenderedX) minRenderedX = out.eyeScreenMeters.x
            if (out.state == HeadPoseFusion.TrackingState.EDGE_HOLD) edgeHoldCount++
            t += renderPeriodNs
        }

        assertEquals("Brisk 10fps head sweep must trigger 0 false outlier rejections", 0, fusion.rejectedOutlierCount())
        assertEquals("Healthy 10fps sweep must trigger 0 EDGE_HOLD frames", 0, edgeHoldCount)
        assertTrue("10fps sweep +120mm peak must reach >= +95mm, got ${maxRenderedX * 1000f}mm", maxRenderedX >= 0.095f)
        assertTrue("10fps sweep -120mm peak must reach <= -95mm, got ${minRenderedX * 1000f}mm", minRenderedX <= -0.095f)
    }
}
