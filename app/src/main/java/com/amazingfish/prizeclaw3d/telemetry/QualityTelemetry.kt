package com.amazingfish.prizeclaw3d.telemetry

import java.util.Locale

/**
 * Telemetry v2: objective on-device quality loop (Issue #6 item 3).
 *
 * All timestamps are `CLOCK_BOOTTIME` nanoseconds (the tracker timeline). Callers are responsible
 * for converting Choreographer / `System.nanoTime` timestamps via [MonoToBootClock] first.
 *
 * Tracks over a trailing window (default 10 s):
 *  - Per-stage latency of each camera result at the first render frame that consumes it:
 *    exposure-midpoint -> inference result (`e2r`), result -> render sample (`r2s`),
 *    render sample -> estimated present (`s2p`), and total estimated motion-to-photon (`m2p`).
 *  - Screen-space high-pass jitter (pixels) of two probe points (cabinet mid-depth & back wall).
 *  - Frame pacing jank count against the ACTUAL display vsync period.
 *  - Face-loss ratio (time fraction not in TRACKING state) and latest thermal status.
 *
 * Pure Kotlin (no Android deps) so every metric is JVM unit-testable.
 */
class QualityTelemetry(
    private val windowNanos: Long = 10_000_000_000L
) {
    companion object {
        /** Screen-space jitter PASS threshold (physical pixels, RMS high-pass). */
        const val SCREEN_JITTER_PASS_PX = 2.0f

        /** Virtual-world probe depths (x = y = 0): cabinet mid-depth and back wall. */
        const val PROBE_MID_Z = -0.55
        const val PROBE_BACK_Z = -2.0

        private fun num(v: Float, decimals: Int = 2): String =
            if (v.isFinite()) String.format(Locale.US, "%.${decimals}f", v) else "null"

        fun encodeFrame(s: FrameSample): String {
            val sb = StringBuilder(320)
            sb.append("{\"type\":\"tel\",\"t\":").append(s.renderBootNanos)
            sb.append(",\"pt\":").append(s.presentBootNanos)
            sb.append(",\"dt\":").append(num(s.frameIntervalMs))
            sb.append(",\"vs\":").append(num(s.vsyncMs))
            sb.append(",\"jank\":").append(if (s.jank) 1 else 0)
            sb.append(",\"e2r\":").append(num(s.expToResultMs))
            sb.append(",\"e2a\":").append(num(s.expToAnalyzeMs))
            sb.append(",\"a2s\":").append(num(s.analyzeToSubmitMs))
            sb.append(",\"s2r\":").append(num(s.submitToResultMs))
            sb.append(",\"r2s\":").append(num(s.resultToSampleMs))
            sb.append(",\"s2p\":").append(num(s.sampleToPresentMs))
            sb.append(",\"m2p\":").append(num(s.motionToPhotonMs))
            sb.append(",\"fresh\":").append(if (s.freshCameraResult) 1 else 0)
            sb.append(",\"p1\":[").append(num(s.probeMidX)).append(',').append(num(s.probeMidY)).append(']')
            sb.append(",\"p2\":[").append(num(s.probeBackX)).append(',').append(num(s.probeBackY)).append(']')
            sb.append(",\"hp1\":").append(num(s.probeMidResidualPx, 3))
            sb.append(",\"hp2\":").append(num(s.probeBackResidualPx, 3))
            sb.append(",\"trk\":").append(if (s.tracking) 1 else 0)
            sb.append(",\"st\":").append(JsonText.quote(s.stateName))
            sb.append(",\"th\":").append(JsonText.quote(s.thermal))
            sb.append(",\"ph\":").append(num(s.predictionHorizonMs, 1))
            sb.append('}')
            return sb.toString()
        }

        fun encodeSummary(q: Snapshot, o: OpticalTelemetry.Snapshot?): String {
            val sb = StringBuilder(576)
            sb.append("{\"type\":\"summary\"")
            sb.append(",\"win_s\":").append(num(q.windowSeconds, 1))
            sb.append(",\"m2p_p50\":").append(num(q.m2pP50Ms)).append(",\"m2p_p95\":").append(num(q.m2pP95Ms))
            sb.append(",\"e2r_p50\":").append(num(q.e2rP50Ms)).append(",\"e2r_p95\":").append(num(q.e2rP95Ms))
            sb.append(",\"e2a_p50\":").append(num(q.e2aP50Ms))
            sb.append(",\"a2s_p50\":").append(num(q.a2sP50Ms))
            sb.append(",\"s2r_p50\":").append(num(q.s2rP50Ms))
            sb.append(",\"r2s_p50\":").append(num(q.r2sP50Ms)).append(",\"r2s_p95\":").append(num(q.r2sP95Ms))
            sb.append(",\"s2p_p50\":").append(num(q.s2pP50Ms)).append(",\"s2p_p95\":").append(num(q.s2pP95Ms))
            sb.append(",\"lat_n\":").append(q.latencySamples)
            sb.append(",\"ph_p50\":").append(num(q.horizonP50Ms, 1))
            sb.append(",\"scr_jit_mid_px\":").append(num(q.probeMidJitterPx, 3))
            sb.append(",\"scr_jit_back_px\":").append(num(q.probeBackJitterPx, 3))
            sb.append(",\"jank\":").append(q.jankCount).append(",\"frames\":").append(q.frameCount)
            sb.append(",\"hz\":").append(num(q.refreshHz, 1))
            sb.append(",\"jank_thr_ms\":").append(num(q.jankThresholdMs))
            sb.append(",\"p99_thr_ms\":").append(num(q.p99PassThresholdMs))
            sb.append(",\"face_loss\":").append(num(q.faceLossRatio, 4))
            sb.append(",\"thermal\":").append(JsonText.quote(q.thermal))
            if (o != null) {
                sb.append(",\"eye_jit_mm\":").append(num(o.jitter10sRmsMm, 3))
                sb.append(",\"eye_jit_win_s\":").append(num(o.jitterWindowSeconds, 1))
                sb.append(",\"render_fps\":").append(num(o.renderFps, 1))
                sb.append(",\"render_p99_ms\":").append(num(o.renderP99Ms))
                sb.append(",\"track_fps\":").append(num(o.trackingFps, 1))
                sb.append(",\"mp\":").append(JsonText.quote(o.activeDelegate))
            }
            sb.append('}')
            return sb.toString()
        }
    }

    /** One per rendered frame; written as a `tel` record into trace JSONL. */
    data class FrameSample(
        val renderBootNanos: Long,
        val presentBootNanos: Long,
        val frameIntervalMs: Float,
        val vsyncMs: Float,
        val jank: Boolean,
        val expToResultMs: Float,
        val resultToSampleMs: Float,
        val sampleToPresentMs: Float,
        val motionToPhotonMs: Float,
        val freshCameraResult: Boolean,
        val probeMidX: Float,
        val probeMidY: Float,
        val probeBackX: Float,
        val probeBackY: Float,
        val probeMidResidualPx: Float,
        val probeBackResidualPx: Float,
        val tracking: Boolean,
        val stateName: String,
        val thermal: String,
        /** Effective head-translation lookahead from the camera exposure (ms, Issue #7). */
        val predictionHorizonMs: Float = Float.NaN,
        /** Camera sub-stages (Issue #15): exp->analyzeStart, analyzeStart->submit, submit->result. */
        val expToAnalyzeMs: Float = Float.NaN,
        val analyzeToSubmitMs: Float = Float.NaN,
        val submitToResultMs: Float = Float.NaN
    )

    data class Snapshot(
        val windowSeconds: Float,
        val m2pP50Ms: Float,
        val m2pP95Ms: Float,
        val e2rP50Ms: Float,
        val e2rP95Ms: Float,
        val r2sP50Ms: Float,
        val r2sP95Ms: Float,
        val s2pP50Ms: Float,
        val s2pP95Ms: Float,
        val latencySamples: Int,
        val probeMidJitterPx: Float,
        val probeBackJitterPx: Float,
        val jankCount: Int,
        val frameCount: Int,
        val refreshHz: Float,
        val vsyncMs: Float,
        val jankThresholdMs: Float,
        val p99PassThresholdMs: Float,
        val faceLossRatio: Float,
        val thermal: String,
        /** Median effective prediction horizon over fresh camera results (ms). */
        val horizonP50Ms: Float = Float.NaN,
        /** Median sub-stage camera latency breakdown across both face=0 and face=1 (ms, Issue #15). */
        val e2aP50Ms: Float = Float.NaN,
        val a2sP50Ms: Float = Float.NaN,
        val s2rP50Ms: Float = Float.NaN
    )

    private val latencyCapacity = 512
    private val frameCapacity = 1536

    private val m2pWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val e2rWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val e2aWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val a2sWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val s2rWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val r2sWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val s2pWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val horizonWin = TimedSampleWindow(latencyCapacity, windowNanos)
    private val intervalWin = TimedSampleWindow(frameCapacity, windowNanos)
    private val probeMid = EmaHighPassJitter(windowNanos = windowNanos, capacity = frameCapacity)
    private val probeBack = EmaHighPassJitter(windowNanos = windowNanos, capacity = frameCapacity)
    private val faceLoss = TimeFractionWindow(frameCapacity, windowNanos)

    private var latestExposureMidBootNanos = 0L
    private var latestResultBootNanos = 0L
    private var latestResultConsumed = true
    private var stagedExposureMidBootNanos = 0L
    private var stagedResultBootNanos = 0L
    private var stagedE2aMs = Float.NaN
    private var stagedA2sMs = Float.NaN
    private var stagedS2rMs = Float.NaN
    private var latestE2aMs = Float.NaN
    private var latestA2sMs = Float.NaN
    private var latestS2rMs = Float.NaN

    private var refreshHz = 60f
    private var thermal = "n/a"

    @Synchronized
    fun setThermalStatus(name: String) {
        thermal = name
    }

    /**
     * Records sub-stage camera timings across EVERY completed MediaPipe callback (both face=1
     * and face=0) so HAL queue delay (`e2a`), copy/rotate work (`a2s`), and inference (`s2r`)
     * can be attributed directly on device (Issue #15). Per-frame `tel` fields are promoted only
     * when [onCameraResult] matches the exact same frame timestamps so `face=0` never overwrites
     * a prior `face=1` frame's `e2a/a2s/s2r` before [onFrame] runs.
     */
    @Synchronized
    fun onCameraPipelineStages(
        exposureMidpointBootNanos: Long,
        analyzeStartBootNanos: Long,
        submitBootNanos: Long,
        resultBootNanos: Long
    ) {
        if (exposureMidpointBootNanos <= 0L || resultBootNanos < exposureMidpointBootNanos) return
        val e2a = if (analyzeStartBootNanos >= exposureMidpointBootNanos) {
            ((analyzeStartBootNanos - exposureMidpointBootNanos) / 1e6).toFloat()
        } else {
            Float.NaN
        }
        val a2s = if (analyzeStartBootNanos > 0L && submitBootNanos >= analyzeStartBootNanos) {
            ((submitBootNanos - analyzeStartBootNanos) / 1e6).toFloat()
        } else {
            Float.NaN
        }
        val s2r = if (submitBootNanos > 0L && resultBootNanos >= submitBootNanos) {
            ((resultBootNanos - submitBootNanos) / 1e6).toFloat()
        } else {
            Float.NaN
        }
        if (e2a.isFinite()) e2aWin.add(resultBootNanos, e2a)
        if (a2s.isFinite()) a2sWin.add(resultBootNanos, a2s)
        if (s2r.isFinite()) s2rWin.add(resultBootNanos, s2r)
        stagedExposureMidBootNanos = exposureMidpointBootNanos
        stagedResultBootNanos = resultBootNanos
        stagedE2aMs = e2a
        stagedA2sMs = a2s
        stagedS2rMs = s2r
    }

    @Synchronized
    fun onCameraResult(exposureMidpointBootNanos: Long, resultBootNanos: Long) {
        if (exposureMidpointBootNanos <= 0L || resultBootNanos < exposureMidpointBootNanos) return
        if (stagedExposureMidBootNanos == exposureMidpointBootNanos && stagedResultBootNanos == resultBootNanos) {
            latestE2aMs = stagedE2aMs
            latestA2sMs = stagedA2sMs
            latestS2rMs = stagedS2rMs
        } else {
            latestE2aMs = Float.NaN
            latestA2sMs = Float.NaN
            latestS2rMs = Float.NaN
        }
        latestExposureMidBootNanos = exposureMidpointBootNanos
        latestResultBootNanos = resultBootNanos
        latestResultConsumed = false
    }

    @Synchronized
    fun resetJitterWindow() {
        probeMid.reset()
        probeBack.reset()
    }

    /**
     * Records one rendered frame.
     *
     * @param renderBootNanos eye sample time passed to `sampleEyeForRender` (BOOTTIME).
     * @param presentBootNanos estimated present time on BOOTTIME (<= 0 if unknown).
     * @param frameIntervalNanos vsync-timestamp delta to the previous frame (<= 0 if unknown).
     * @param displayRefreshHz current display refresh rate.
     * @param probeMidPx / probeBackPx screen-space pixel positions of the probes (NaN if unavailable).
     * @param predictionHorizonMs effective lookahead used by fusion for this frame (NaN if unknown).
     */
    @Synchronized
    fun onFrame(
        renderBootNanos: Long,
        presentBootNanos: Long,
        frameIntervalNanos: Long,
        displayRefreshHz: Float,
        probeMidX: Float,
        probeMidY: Float,
        probeBackX: Float,
        probeBackY: Float,
        tracking: Boolean,
        stateName: String,
        predictionHorizonMs: Float = Float.NaN
    ): FrameSample {
        if (displayRefreshHz.isFinite() && displayRefreshHz >= 10f) refreshHz = displayRefreshHz
        val vsyncNanos = FramePacing.vsyncPeriodNanos(refreshHz)

        var intervalMs = Float.NaN
        var jank = false
        if (frameIntervalNanos in 1L..250_000_000L) {
            intervalMs = (frameIntervalNanos / 1e6).toFloat()
            jank = FramePacing.isJank(frameIntervalNanos, vsyncNanos)
            intervalWin.add(renderBootNanos, intervalMs)
        }

        val hasPresent = presentBootNanos > 0L
        val s2p = if (hasPresent) ((presentBootNanos - renderBootNanos) / 1e6).toFloat() else Float.NaN

        var e2r = Float.NaN
        var e2a = Float.NaN
        var a2s = Float.NaN
        var s2r = Float.NaN
        var r2s = Float.NaN
        var m2p = Float.NaN
        var fresh = false
        if (latestResultBootNanos > 0L && renderBootNanos >= latestResultBootNanos) {
            e2r = ((latestResultBootNanos - latestExposureMidBootNanos) / 1e6).toFloat()
            e2a = latestE2aMs
            a2s = latestA2sMs
            s2r = latestS2rMs
            r2s = ((renderBootNanos - latestResultBootNanos) / 1e6).toFloat()
            if (hasPresent) m2p = ((presentBootNanos - latestExposureMidBootNanos) / 1e6).toFloat()
            if (!latestResultConsumed) {
                latestResultConsumed = true
                fresh = true
                e2rWin.add(renderBootNanos, e2r)
                r2sWin.add(renderBootNanos, r2s)
                if (hasPresent) {
                    s2pWin.add(renderBootNanos, s2p)
                    m2pWin.add(renderBootNanos, m2p)
                }
                if (predictionHorizonMs.isFinite()) horizonWin.add(renderBootNanos, predictionHorizonMs)
            }
        }

        probeMid.add(renderBootNanos, probeMidX, probeMidY)
        probeBack.add(renderBootNanos, probeBackX, probeBackY)
        faceLoss.add(renderBootNanos, !tracking)

        return FrameSample(
            renderBootNanos = renderBootNanos,
            presentBootNanos = presentBootNanos,
            frameIntervalMs = intervalMs,
            vsyncMs = (vsyncNanos / 1e6).toFloat(),
            jank = jank,
            expToResultMs = e2r,
            resultToSampleMs = r2s,
            sampleToPresentMs = s2p,
            motionToPhotonMs = m2p,
            freshCameraResult = fresh,
            probeMidX = probeMidX,
            probeMidY = probeMidY,
            probeBackX = probeBackX,
            probeBackY = probeBackY,
            probeMidResidualPx = probeMid.lastResidual,
            probeBackResidualPx = probeBack.lastResidual,
            tracking = tracking,
            stateName = stateName,
            thermal = thermal,
            predictionHorizonMs = predictionHorizonMs,
            expToAnalyzeMs = e2a,
            analyzeToSubmitMs = a2s,
            submitToResultMs = s2r
        )
    }

    @Synchronized
    fun snapshot(nowNanos: Long): Snapshot {
        val vsyncNanos = FramePacing.vsyncPeriodNanos(refreshHz)
        val jankThrMs = FramePacing.jankThresholdMs(refreshHz)
        return Snapshot(
            windowSeconds = (windowNanos / 1e9).toFloat(),
            m2pP50Ms = m2pWin.percentile(nowNanos, 0.50),
            m2pP95Ms = m2pWin.percentile(nowNanos, 0.95),
            e2rP50Ms = e2rWin.percentile(nowNanos, 0.50),
            e2rP95Ms = e2rWin.percentile(nowNanos, 0.95),
            r2sP50Ms = r2sWin.percentile(nowNanos, 0.50),
            r2sP95Ms = r2sWin.percentile(nowNanos, 0.95),
            s2pP50Ms = s2pWin.percentile(nowNanos, 0.50),
            s2pP95Ms = s2pWin.percentile(nowNanos, 0.95),
            latencySamples = m2pWin.countInWindow(nowNanos),
            probeMidJitterPx = probeMid.rms(nowNanos),
            probeBackJitterPx = probeBack.rms(nowNanos),
            jankCount = intervalWin.countAbove(nowNanos, jankThrMs),
            frameCount = intervalWin.countInWindow(nowNanos),
            refreshHz = refreshHz,
            vsyncMs = (vsyncNanos / 1e6).toFloat(),
            jankThresholdMs = jankThrMs,
            p99PassThresholdMs = FramePacing.p99PassThresholdMs(refreshHz),
            faceLossRatio = faceLoss.fraction(nowNanos),
            thermal = thermal,
            horizonP50Ms = horizonWin.percentile(nowNanos, 0.50),
            e2aP50Ms = e2aWin.percentile(nowNanos, 0.50),
            a2sP50Ms = a2sWin.percentile(nowNanos, 0.50),
            s2rP50Ms = s2rWin.percentile(nowNanos, 0.50)
        )
    }
}
