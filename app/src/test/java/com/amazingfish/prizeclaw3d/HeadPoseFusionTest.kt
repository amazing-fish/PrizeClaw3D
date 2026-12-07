package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.tracking.GyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.sqrt

class HeadPoseFusionTest {

    @Test
    fun stationaryTenSecondJitterRmsStaysBelow1Point5Millimeters() {
        val fusion = HeadPoseFusion()
        val rng = Random(42L)
        val trueEye = Vec3(0.03f, 0.01f, 0.45f)

        // Warm up for 1 second, then record 10 seconds at 60fps render / 30fps camera
        // with realistic monocular MediaPipe noise (sigma XY = 1.8mm, sigma Z = 3.5mm).
        val dtRenderNs = 16_666_667L
        val samples = ArrayList<Vec3>()
        var tNs = 1_000_000_000L

        for (frame in 0 until 660) {
            if (frame % 2 == 0) {
                val noisy = Vec3(
                    trueEye.x + (rng.nextGaussian() * 0.0018).toFloat(),
                    trueEye.y + (rng.nextGaussian() * 0.0018).toFloat(),
                    trueEye.z + (rng.nextGaussian() * 0.0035).toFloat()
                )
                fusion.onCameraEyeSample(noisy, 1.0f, tNs, Quat.IDENTITY)
            }
            val fused = fusion.sampleForRender(tNs, Quat.IDENTITY)
            if (frame >= 60) {
                samples.add(fused.eyeScreenMeters)
            }
            tNs += dtRenderNs
        }

        val mx = samples.map { it.x.toDouble() }.average()
        val my = samples.map { it.y.toDouble() }.average()
        val mz = samples.map { it.z.toDouble() }.average()
        val rmsMm = sqrt(
            samples.map {
                val dx = it.x - mx
                val dy = it.y - my
                val dz = it.z - mz
                dx * dx + dy * dy + dz * dz
            }.average()
        ) * 1000.0

        assertTrue("10s stationary RMS jitter must be < 1.5mm, got ${"%.3f".format(rmsMm)} mm", rmsMm < 1.5)
    }

    @Test
    fun gyroscopeImmediatelyPredictsHandheldTiltBetweenCameraFrames() {
        val gyro = GyroRingBuffer()
        val fusion = HeadPoseFusion()
        val tCam = 2_000_000_000L
        val qCam = Quat.IDENTITY
        gyro.push(tCam, qCam)

        // Establish steady tracking at (0, 0, 0.45)
        for (i in 0..25) {
            val ts = tCam + i * 33_333_333L
            gyro.push(ts, qCam)
            fusion.onCameraEyeSample(Vec3(0f, 0f, 0.45f), 1.0f, ts, gyro.sampleAt(ts))
            fusion.sampleForRender(ts, gyro.latest())
        }

        // Between camera frames (+16ms), user tilts phone -8 deg around +Y
        // -> user's head in screen space shifts RIGHT (+X = +0.45 * sin(8 deg) ≈ +0.0626m).
        val tNextRender = tCam + 25 * 33_333_333L + 16_000_000L
        val qTilted = Quat.fromAxisAngle(Vec3.UNIT_Y, Math.toRadians(-8.0).toFloat())
        gyro.push(tNextRender, qTilted)

        val predicted = fusion.sampleForRender(tNextRender, gyro.latest())
        assertTrue(predicted.gyroPredicted)
        val expectedFullX = (0.45 * kotlin.math.sin(Math.toRadians(8.0))).toFloat()
        assertTrue(
            "Gyro prediction must immediately shift eye toward +X (> 40% of $expectedFullX), got ${predicted.eyeScreenMeters.x}",
            predicted.eyeScreenMeters.x > expectedFullX * 0.40f && predicted.eyeScreenMeters.x <= expectedFullX * 1.05f
        )
    }

    @Test
    fun occlusionHoldsEdgeFor2SecondsThenDegradesSmoothlyAndReacquiresWithoutJump() {
        val fusion = HeadPoseFusion()
        var tNs = 5_000_000_000L
        val dtRenderNs = 16_666_667L

        // Track off-center eye at (+0.20, +0.08, 0.40) for 1 second.
        val offCenter = Vec3(0.20f, 0.08f, 0.40f)
        for (i in 0 until 60) {
            if (i % 2 == 0) {
                fusion.onCameraEyeSample(offCenter, 1.0f, tNs, Quat.IDENTITY)
            }
            fusion.sampleForRender(tNs, Quat.IDENTITY)
            tNs += dtRenderNs
        }

        // Phase A: First 1.9 seconds of complete face loss -> MUST stay parked in EDGE_HOLD (no center snap-back!).
        var prev = fusion.sampleForRender(tNs, Quat.IDENTITY).eyeScreenMeters
        var maxStepMm = 0f
        for (i in 0 until 114) { // 1.9s < 2.0s edgeHoldSeconds
            tNs += dtRenderNs
            if (i % 2 == 0) fusion.onFaceLost(tNs)
            val cur = fusion.sampleForRender(tNs, Quat.IDENTITY)
            val stepMm = prev.distanceTo(cur.eyeScreenMeters) * 1000f
            if (stepMm > maxStepMm) maxStepMm = stepMm
            prev = cur.eyeScreenMeters
        }
        assertTrue(
            "During 2.0s Edge-Hold, eye must stay parked near side profile (x=${prev.x}m), not snap to center",
            prev.x > 0.16f
        )

        // Phase B: Continued complete face loss beyond 2.0s (next 5.0s) -> gently converges to default.
        for (i in 0 until 300) {
            tNs += dtRenderNs
            if (i % 2 == 0) fusion.onFaceLost(tNs)
            val cur = fusion.sampleForRender(tNs, Quat.IDENTITY)
            val stepMm = prev.distanceTo(cur.eyeScreenMeters) * 1000f
            if (stepMm > maxStepMm) maxStepMm = stepMm
            prev = cur.eyeScreenMeters
        }

        assertTrue("Post-Edge-Hold degradation must converge near default view", prev.distanceTo(fusion.defaultEyeMeters) < 0.015f)
        assertTrue("Occlusion degradation must not jump (maxStep=${maxStepMm}mm)", maxStepMm < 10f)

        // Phase C: Sudden re-acquisition far on the left (-0.18, -0.05, 0.42): smoothstep prevents single-frame pop!
        val newEye = Vec3(-0.18f, -0.05f, 0.42f)
        var maxReacquireStepMm = 0f
        for (i in 0 until 36) {
            tNs += dtRenderNs
            if (i % 2 == 0) fusion.onCameraEyeSample(newEye, 1.0f, tNs, Quat.IDENTITY)
            val cur = fusion.sampleForRender(tNs, Quat.IDENTITY)
            val stepMm = prev.distanceTo(cur.eyeScreenMeters) * 1000f
            if (stepMm > maxReacquireStepMm) maxReacquireStepMm = stepMm
            prev = cur.eyeScreenMeters
        }

        assertTrue("Reacquisition must blend smoothly without single-frame pop (maxStep=${maxReacquireStepMm}mm)", maxReacquireStepMm < 25f)
        assertTrue("Reacquisition must reach new eye position", prev.distanceTo(newEye) < 0.015f)
    }

    @Test
    fun slowContinuousFallbackRotationAccumulatesAcrossDeadband() {
        val fusion = HeadPoseFusion() // non-OOSM fallback path (rawGyroBuffer == null)
        var tNs = 3_000_000_000L
        val dtCamNs = 33_333_333L
        val dtRenderNs = 8_333_333L // 120Hz render

        // Establish steady tracking at (0, 0, 0.45) with identity device orientation.
        for (i in 0..25) {
            fusion.onCameraEyeSample(Vec3(0f, 0f, 0.45f), 1.0f, tNs, Quat.IDENTITY)
            fusion.sampleForRender(tNs, Quat.IDENTITY)
            tNs += dtCamNs
        }

        // First move past the initial deadband ramp (-1.0 deg) and let the spring settle.
        val qStart = Quat.fromAxisAngle(Vec3.UNIT_Y, Math.toRadians(-1.0).toFloat())
        var startX = 0f
        for (i in 0 until 10) {
            tNs += dtRenderNs
            startX = fusion.sampleForRender(tNs, qStart).eyeScreenMeters.x
        }

        // Slowly rotate -0.03 deg/frame (< tremorDeadbandRad * 0.5 = 0.035 deg) over 10 frames (-1.0 -> -1.3 deg).
        // Anchoring lastRenderDeviceQuat inside the deadband lets every 2 frames accumulate 0.06 deg > 0.035 deg
        // and feed forward immediately instead of dropping every sub-deadband increment.
        var endX = startX
        for (k in 1..10) {
            tNs += dtRenderNs
            val angleDeg = -1.0 - 0.03 * k
            val qNow = Quat.fromAxisAngle(Vec3.UNIT_Y, Math.toRadians(angleDeg).toFloat())
            endX = fusion.sampleForRender(tNs, qNow).eyeScreenMeters.x
        }

        val expectedDeltaX = (0.45 * (kotlin.math.sin(Math.toRadians(1.3)) - kotlin.math.sin(Math.toRadians(1.0)))).toFloat()
        val actualDeltaX = endX - startX
        assertTrue(
            "Slow continuous fallback rotation must accumulate past deadband and feed forward (>= 80% of ${"%.4f".format(expectedDeltaX)}m), got ${"%.4f".format(actualDeltaX)}m",
            actualDeltaX >= expectedDeltaX * 0.80f && actualDeltaX <= expectedDeltaX * 1.10f
        )
    }
}
