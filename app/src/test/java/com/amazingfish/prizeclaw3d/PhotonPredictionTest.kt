package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Issue #7: photon-time head-translation prediction.
 *
 * Simulates a 30 fps camera whose landmark results become available [RESULT_DELAY_NS] after the
 * exposure midpoint (they are fused with the exposure timestamp, as on device), a 60 Hz render
 * loop, and a display pipeline whose photons appear [PHOTON_LEAD_NS] after the eye sample.
 */
class PhotonPredictionTest {

    private companion object {
        const val RENDER_DT_NS = 16_666_667L
        const val CAMERA_DT_NS = 33_333_333L
        const val RESULT_DELAY_NS = 50_000_000L
        const val PHOTON_LEAD_NS = 33_333_333L
        const val Z = 0.45f
    }

    private val legacy = HeadPoseFusion.PredictionTuning.LEGACY_V051

    private fun fmt(v: Double) = "%.2f".format(v)

    private class Run(val meanAbsErrMm: Double, val rmsJitterMm: Double, val maxOvershootMm: Double, val horizons: List<Float>, val maxAbsX: Double, val lastX: Double)

    /**
     * @param trueX true head x (meters) at BOOTTIME nanos.
     * @param noiseSigmaM landmark noise sigma (x/y), z gets 2x.
     */
    private fun simulate(
        photonLeadNs: Long,
        durationNs: Long,
        noiseSigmaM: Double,
        trueX: (Long) -> Float,
        scoreFromNs: Long,
        stopAtNs: Long = Long.MAX_VALUE,
        tuning: HeadPoseFusion.PredictionTuning = HeadPoseFusion.PredictionTuning()
    ): Run {
        val fusion = HeadPoseFusion(tuning = tuning)
        val rng = Random(7L)
        val t0 = 1_000_000_000L
        var nextExposure = t0
        val pending = ArrayDeque<Pair<Long, Vec3>>()
        var t = t0
        val errs = ArrayList<Double>()
        val xs = ArrayList<Double>()
        val horizons = ArrayList<Float>()
        var maxOvershoot = 0.0
        val stopX = if (stopAtNs != Long.MAX_VALUE) trueX(stopAtNs).toDouble() else Double.NaN
        while (t < t0 + durationNs) {
            while (nextExposure <= t) {
                val m = Vec3(
                    trueX(nextExposure) + (rng.nextGaussian() * noiseSigmaM).toFloat(),
                    0.01f + (rng.nextGaussian() * noiseSigmaM).toFloat(),
                    Z + (rng.nextGaussian() * noiseSigmaM * 2.0).toFloat()
                )
                pending.addLast(nextExposure to m)
                nextExposure += CAMERA_DT_NS
            }
            while (pending.isNotEmpty() && pending.first().first + RESULT_DELAY_NS <= t) {
                val (exp, m) = pending.removeFirst()
                fusion.onCameraEyeSample(m, 1.0f, exp, Quat.IDENTITY)
            }
            val fused = fusion.sampleForRender(t, Quat.IDENTITY, photonLeadNs)
            if (t - t0 >= scoreFromNs) {
                val photonT = t + PHOTON_LEAD_NS
                errs.add(abs(fused.eyeScreenMeters.x - trueX(photonT)) * 1000.0)
                xs.add(fused.eyeScreenMeters.x.toDouble())
                horizons.add(fused.predictionHorizonMs)
                if (!stopX.isNaN() && t >= stopAtNs) {
                    maxOvershoot = maxOf(maxOvershoot, (fused.eyeScreenMeters.x - stopX) * 1000.0)
                }
            }
            t += RENDER_DT_NS
        }
        val mean = xs.average()
        val rms = sqrt(xs.map { (it - mean) * (it - mean) }.average()) * 1000.0
        return Run(errs.average(), rms, maxOvershoot, horizons, xs.maxOf { abs(it) }, xs.last())
    }

    @Test
    fun constantVelocitySweepPhotonErrorIsReducedVersusV051() {
        val v = 0.15f // m/s lateral head sweep (~0.33 rad/s ray speed at 45 cm)
        val trueX: (Long) -> Float = { ns -> -0.10f + v * ((ns - 1_000_000_000L) * 1e-9f) }
        val now = simulate(PHOTON_LEAD_NS, 1_400_000_000L, 0.0, trueX, scoreFromNs = 800_000_000L)
        val noLead = simulate(0L, 1_400_000_000L, 0.0, trueX, scoreFromNs = 800_000_000L)
        val old = simulate(0L, 1_400_000_000L, 0.0, trueX, scoreFromNs = 800_000_000L, tuning = legacy)
        assertTrue(
            "photon-time error must drop >= 40% vs v0.5.1: now=${fmt(now.meanAbsErrMm)} old=${fmt(old.meanAbsErrMm)} mm",
            now.meanAbsErrMm < old.meanAbsErrMm * 0.60
        )
        assertTrue(
            "photon lead must help on top of camera-age prediction: with=${fmt(now.meanAbsErrMm)} without=${fmt(noLead.meanAbsErrMm)}",
            now.meanAbsErrMm < noLead.meanAbsErrMm * 0.85
        )
        assertTrue("steady sweep photon-time error must be < 8 mm, got ${fmt(now.meanAbsErrMm)}", now.meanAbsErrMm < 8.0)
        val medianHorizon = now.horizons.sorted()[now.horizons.size / 2]
        assertTrue("moving head must extend the horizon beyond 40 ms, got $medianHorizon", medianHorizon > 40f)
    }

    @Test
    fun naturalSinusoidalSweepErrorIsReducedVersusV051() {
        val a = 0.08f
        val w = Math.PI.toFloat() // 2 s period, peak speed ≈ 0.25 m/s
        val trueX: (Long) -> Float = { ns -> a * kotlin.math.sin(w * ((ns - 1_000_000_000L) * 1e-9f)) }
        val now = simulate(PHOTON_LEAD_NS, 6_000_000_000L, 0.0018, trueX, 1_000_000_000L)
        val old = simulate(0L, 6_000_000_000L, 0.0018, trueX, 1_000_000_000L, tuning = legacy)
        assertTrue(
            "sine sweep photon-time error must drop >= 25% vs v0.5.1: now=${fmt(now.meanAbsErrMm)} old=${fmt(old.meanAbsErrMm)}",
            now.meanAbsErrMm < old.meanAbsErrMm * 0.75
        )
        val turnOvershoot = now.maxAbsX * 1000.0 - a * 1000.0
        assertTrue("turnaround overshoot must stay < 12 mm, got ${fmt(turnOvershoot)}", turnOvershoot < 12.0)
    }

    @Test
    fun stationaryHeadStaysQuietWithPhotonLead() {
        val now = simulate(PHOTON_LEAD_NS, 11_000_000_000L, 0.0018, { 0.03f }, scoreFromNs = 1_000_000_000L)
        val old = simulate(0L, 11_000_000_000L, 0.0018, { 0.03f }, scoreFromNs = 1_000_000_000L, tuning = legacy)
        assertTrue("stationary RMS jitter must stay < 1.5 mm, got ${"%.3f".format(now.rmsJitterMm)}", now.rmsJitterMm < 1.5)
        assertTrue(
            "stationary jitter must not regress vs v0.5.1: now=${"%.3f".format(now.rmsJitterMm)} old=${"%.3f".format(old.rmsJitterMm)}",
            now.rmsJitterMm <= old.rmsJitterMm + 0.05
        )
        val medianHorizon = now.horizons.sorted()[now.horizons.size / 2]
        assertTrue("still head must keep the short horizon (< 30 ms), got $medianHorizon", medianHorizon < 30f)
    }

    /**
     * Any linear predictor overshoots an instantaneous stop by ≈ v × (time until the camera sees
     * it). Bound it to ≈ 80 ms × v and require a clean settle; real heads decelerate smoothly.
     */
    @Test
    fun abruptStopOvershootIsBoundedAndSettles() {
        val v = 0.25f
        val stopNs = 1_900_000_000L
        val trueX: (Long) -> Float = { ns -> -0.12f + v * ((minOf(ns, stopNs) - 1_000_000_000L) * 1e-9f) }
        val run = simulate(PHOTON_LEAD_NS, 2_600_000_000L, 0.0, trueX, scoreFromNs = 500_000_000L, stopAtNs = stopNs)
        assertTrue("abrupt-stop overshoot must be < 20 mm at 0.25 m/s, got ${fmt(run.maxOvershootMm)}", run.maxOvershootMm < 20.0)
        val settleErrMm = abs(run.lastX - trueX(stopNs)) * 1000.0
        assertTrue("must settle within 1 mm of the stop position, got ${fmt(settleErrMm)}", settleErrMm < 1.0)
    }
}
