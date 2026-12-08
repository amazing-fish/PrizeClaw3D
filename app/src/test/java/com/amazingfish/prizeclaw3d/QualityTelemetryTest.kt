package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.ChoreographerFrameGate
import com.amazingfish.prizeclaw3d.telemetry.EmaHighPassJitter
import com.amazingfish.prizeclaw3d.telemetry.FramePacing
import com.amazingfish.prizeclaw3d.telemetry.JsonText
import com.amazingfish.prizeclaw3d.telemetry.MonoToBootClock
import com.amazingfish.prizeclaw3d.telemetry.Percentiles
import com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry
import com.amazingfish.prizeclaw3d.telemetry.ScreenProbe
import com.amazingfish.prizeclaw3d.telemetry.TimeFractionWindow
import com.amazingfish.prizeclaw3d.telemetry.TimedSampleWindow
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.sqrt

/** JVM tests for telemetry v2 quality-loop math (Issue #6 item 3). */
class QualityTelemetryTest {

    private val ms = 1_000_000L

    @Test
    fun percentilesUseLinearInterpolation() {
        val v = floatArrayOf(40f, 10f, 30f, 20f)
        assertEquals(10f, Percentiles.of(v, 4, 0.0), 1e-6f)
        assertEquals(25f, Percentiles.of(v, 4, 0.5), 1e-6f)
        assertEquals(38.5f, Percentiles.of(v, 4, 0.95), 1e-4f)
        assertTrue(Percentiles.of(v, 0, 0.5).isNaN())
        // Input must remain untouched.
        assertEquals(40f, v[0], 0f)
    }

    @Test
    fun timedWindowDropsSamplesOlderThanWindow() {
        val w = TimedSampleWindow(capacity = 64, windowNanos = 1000 * ms)
        for (i in 0 until 20) w.add(i * 100 * ms, i.toFloat())
        val now = 1900 * ms
        // Window [900ms, 1900ms] holds samples 9..19.
        assertEquals(11, w.countInWindow(now))
        assertEquals(14f, w.percentile(now, 0.5), 1e-6f)
        assertEquals(4, w.countAbove(now, 15f))
    }

    @Test
    fun framePacingFollowsActualRefreshRate() {
        assertEquals(16_666_666L, FramePacing.vsyncPeriodNanos(60f))
        assertEquals(8_333_333L, FramePacing.vsyncPeriodNanos(120f))
        assertEquals(16_666_666L, FramePacing.vsyncPeriodNanos(Float.NaN))
        val v120 = FramePacing.vsyncPeriodNanos(120f)
        assertFalse(FramePacing.isJank(9 * ms, v120))
        assertTrue(FramePacing.isJank(17 * ms, v120)) // one missed vsync at 120 Hz
        assertFalse(FramePacing.isJank(17 * ms, FramePacing.vsyncPeriodNanos(60f)))
        assertEquals(2, FramePacing.countJank(longArrayOf(8 * ms, 17 * ms, 25 * ms, 8 * ms), 4, v120))
        assertEquals(9.17f, FramePacing.p99PassThresholdMs(120f), 0.01f)
        assertEquals(18.33f, FramePacing.p99PassThresholdMs(60f), 0.01f)
    }

    @Test
    fun monoToBootClockRecoversOffsetAndTracksSuspendJump() {
        val clock = MonoToBootClock()
        val trueOffset = 5_000_000_000L
        // Noisy brackets; the tightest one wins.
        clock.observe(trueOffset + 1000 - 400, 1000, trueOffset + 1000 + 600)
        clock.observe(trueOffset + 2000 - 20, 2000, trueOffset + 2000 + 20)
        assertTrue(clock.isCalibrated)
        assertEquals(trueOffset, clock.currentOffsetNanos())
        assertEquals(trueOffset + 123_456L, clock.monoToBoot(123_456L))
        // Device suspend: BOOTTIME advances 3 s relative to MONOTONIC.
        val jumped = trueOffset + 3_000_000_000L
        clock.observe(jumped + 3000 - 50, 3000, jumped + 3000 + 50)
        assertEquals(jumped, clock.currentOffsetNanos())
    }

    @Test
    fun highPassJitterIgnoresStaticOffsetAndMeasuresWhiteNoise() {
        val still = EmaHighPassJitter()
        var t = 0L
        repeat(600) { still.add(t, 540f, 1170f); t += 16 * ms }
        assertEquals(0f, still.rms(t), 1e-4f)

        val noisy = EmaHighPassJitter()
        val rnd = Random(7)
        val sigma = 1.5
        t = 0L
        repeat(600) {
            noisy.add(t, (540 + rnd.nextGaussian() * sigma).toFloat(), (1170 + rnd.nextGaussian() * sigma).toFloat())
            t += 16 * ms
        }
        // 2D residual RMS ≈ sigma * sqrt(2) (EMA over ~15 frames removes only a little variance).
        val rms = noisy.rms(t)
        assertTrue("rms=$rms", rms > sigma * sqrt(2.0) * 0.85 && rms < sigma * sqrt(2.0) * 1.1)
        noisy.reset()
        assertEquals(0f, noisy.rms(t), 0f)
    }

    @Test
    fun timeFractionIsTimeWeighted() {
        val w = TimeFractionWindow(capacity = 256, windowNanos = 10_000 * ms)
        var t = 1L
        repeat(30) { w.add(t, false); t += 100 * ms } // 3 s tracking
        repeat(10) { w.add(t, true); t += 100 * ms }  // 1 s lost
        assertEquals(0.25f, w.fraction(t), 0.03f)
    }

    @Test
    fun cameraLatencyStagesAreCountedOncePerFreshResult() {
        val q = QualityTelemetry()
        val exp = 1_000 * ms
        val result = exp + 40 * ms
        q.onCameraResult(exp, result)
        val render1 = result + 10 * ms
        val s1 = q.onFrame(render1, render1 + 30 * ms, 16 * ms, 60f, 1f, 1f, 2f, 2f, true, "TRACKING")
        assertTrue(s1.freshCameraResult)
        assertEquals(40f, s1.expToResultMs, 1e-3f)
        assertEquals(10f, s1.resultToSampleMs, 1e-3f)
        assertEquals(30f, s1.sampleToPresentMs, 1e-3f)
        assertEquals(80f, s1.motionToPhotonMs, 1e-3f)
        val render2 = render1 + 16 * ms
        val s2 = q.onFrame(render2, render2 + 30 * ms, 16 * ms, 60f, 1f, 1f, 2f, 2f, true, "TRACKING")
        assertFalse(s2.freshCameraResult)
        val snap = q.snapshot(render2)
        assertEquals(1, snap.latencySamples)
        assertEquals(80f, snap.m2pP50Ms, 1e-3f)
        assertEquals(0, snap.jankCount)
        // Out-of-order / invalid camera results are ignored.
        q.onCameraResult(exp, exp - 1)
        assertFalse(q.onFrame(render2 + 16 * ms, 0L, 16 * ms, 60f, 1f, 1f, 2f, 2f, true, "TRACKING").freshCameraResult)
    }

    @Test
    fun centeredProbeProjectsToViewportCenterAndShiftsWithHeadMotion() {
        val out = FloatArray(4)
        val centered = KooimaProjection.computeFromPhysicalEye(0.068, 0.150, Vec3(0f, 0f, 0.45f))
        assertTrue(ScreenProbe.projectToPixels(centered, QualityTelemetry.PROBE_BACK_Z, 1080, 2400, out, 0))
        assertEquals(540f, out[0], 1e-3f)
        assertEquals(1200f, out[1], 1e-3f)
        val right = KooimaProjection.computeFromPhysicalEye(0.068, 0.150, Vec3(0.05f, 0f, 0.45f))
        ScreenProbe.projectToPixels(right, QualityTelemetry.PROBE_BACK_Z, 1080, 2400, out, 2)
        // Eye moves right -> the ray to a point behind the glass crosses the screen further right
        // (behind-window content follows the viewer relative to the z = 0 frame).
        assertTrue(out[2] > 540f)
        assertFalse(ScreenProbe.projectToPixels(centered, -1.0, 0, 2400, out, 0))
        assertTrue(out[0].isNaN())
    }

    @Test
    fun jsonQuoteEscapesControlCharacters() {
        assertEquals("\"a\\\"b\\\\c\\nd\\u0001\"", JsonText.quote("a\"b\\c\nd\u0001"))
    }

    @Test
    fun cameraSubStagesTrackBothFaceAndFaceLossAndEncodeJson() {
        val q = QualityTelemetry()
        val exp1 = 10_000 * ms
        val analyze1 = exp1 + 25 * ms
        val submit1 = analyze1 + 4 * ms
        val res1 = submit1 + 21 * ms // e2r = 50 ms = 25 + 4 + 21
        q.onCameraPipelineStages(exp1, analyze1, submit1, res1)
        q.onCameraResult(exp1, res1)
        val f1 = q.onFrame(res1 + 5 * ms, res1 + 25 * ms, 16 * ms, 60f, 1f, 1f, 2f, 2f, true, "TRACKING")
        assertEquals(50f, f1.expToResultMs, 1e-3f)
        assertEquals(25f, f1.expToAnalyzeMs, 1e-3f)
        assertEquals(4f, f1.analyzeToSubmitMs, 1e-3f)
        assertEquals(21f, f1.submitToResultMs, 1e-3f)
        assertEquals(f1.expToResultMs, f1.expToAnalyzeMs + f1.analyzeToSubmitMs + f1.submitToResultMs, 1e-3f)

        // Simulate face=0 frame arriving BEFORE onFrame runs (only onCameraPipelineStages fires):
        // sub-stage windows MUST still record face=0, while per-frame tel for the prior face=1
        // result keeps face=1's own matching e2a/a2s/s2r (so e2a + a2s + s2r == e2r).
        val exp2 = exp1 + 100 * ms
        val analyze2 = exp2 + 55 * ms
        val submit2 = analyze2 + 6 * ms
        val res2 = submit2 + 39 * ms
        q.onCameraPipelineStages(exp2, analyze2, submit2, res2)

        val f1AfterInterleavedLoss = q.onFrame(res2 + 5 * ms, res2 + 25 * ms, 16 * ms, 60f, 1f, 1f, 2f, 2f, true, "TRACKING")
        assertEquals(50f, f1AfterInterleavedLoss.expToResultMs, 1e-3f)
        assertEquals(25f, f1AfterInterleavedLoss.expToAnalyzeMs, 1e-3f)
        assertEquals(4f, f1AfterInterleavedLoss.analyzeToSubmitMs, 1e-3f)
        assertEquals(21f, f1AfterInterleavedLoss.submitToResultMs, 1e-3f)
        assertEquals(
            f1AfterInterleavedLoss.expToResultMs,
            f1AfterInterleavedLoss.expToAnalyzeMs + f1AfterInterleavedLoss.analyzeToSubmitMs + f1AfterInterleavedLoss.submitToResultMs,
            1e-3f
        )

        val snap = q.snapshot(res2 + 10 * ms)
        assertEquals(40f, snap.e2aP50Ms, 1e-3f) // median(25, 55) = 40
        assertEquals(5f, snap.a2sP50Ms, 1e-3f)  // median(4, 6) = 5
        assertEquals(30f, snap.s2rP50Ms, 1e-3f) // median(21, 39) = 30

        val frameJson = QualityTelemetry.encodeFrame(f1)
        assertTrue(frameJson.contains("\"e2a\":25.00"))
        assertTrue(frameJson.contains("\"a2s\":4.00"))
        assertTrue(frameJson.contains("\"s2r\":21.00"))

        val summaryJson = QualityTelemetry.encodeSummary(snap, null)
        assertTrue(summaryJson.contains("\"e2a_p50\":40.00"))
        assertTrue(summaryJson.contains("\"a2s_p50\":5.00"))
        assertTrue(summaryJson.contains("\"s2r_p50\":30.00"))
    }

    @Test
    fun choreographerFrameGateSkipsImmediateDuplicateButNeverDropsLtpoNonMonotonicFrames() {
        val gate = ChoreographerFrameGate(minDuplicateGapNanos = 2_000_000L)

        // 1. Normal first frame renders with exact beginFrame timestamp.
        assertTrue(gate.shouldRender(100 * ms, 1_000 * ms))
        assertEquals(100 * ms, gate.monotonicBeginFrameNanos(100 * ms))

        // 2. Immediate duplicate (< 2 ms wall delta, identical frameTimeNanos) is suppressed.
        assertFalse(gate.shouldRender(100 * ms, 1_000 * ms + 500_000L))

        // 3. Equal frameTimeNanos >= 2 ms later renders (never starves loop) with +1 ns monotonic timestamp.
        assertTrue(gate.shouldRender(100 * ms, 1_003 * ms))
        assertEquals(100 * ms + 1L, gate.monotonicBeginFrameNanos(100 * ms))

        // 4. Backward LTPO timestamp renders with strictly increasing beginFrame timestamp (+1 ns).
        assertTrue(gate.shouldRender(95 * ms, 1_015 * ms))
        assertEquals(100 * ms + 2L, gate.monotonicBeginFrameNanos(95 * ms))

        // 5. Subsequent forward timestamp renders cleanly with exact timestamp.
        assertTrue(gate.shouldRender(120 * ms, 1_040 * ms))
        assertEquals(120 * ms, gate.monotonicBeginFrameNanos(120 * ms))

        // 6. reset() clears all tracking state so smaller timestamps are accepted fresh.
        gate.reset()
        assertTrue(gate.shouldRender(10 * ms, 2_000 * ms))
        assertEquals(10 * ms, gate.monotonicBeginFrameNanos(10 * ms))
    }
}
