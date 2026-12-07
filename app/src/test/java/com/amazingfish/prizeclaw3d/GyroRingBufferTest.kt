package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Regression tests for raw gyro history coverage during the 2.0s Edge-Hold window (Issue #6).
 */
class GyroRingBufferTest {

    private val omegaZ = 0.4f // rad/s steady yaw-rate, well above the stationary-bias gate

    private fun fill(buffer: RawGyroRingBuffer, rateHz: Double, durationSec: Double, t0: Long = 1_000_000_000L): Long {
        val periodNs = (1e9 / rateHz).toLong()
        val n = (durationSec * rateHz).toInt()
        var t = t0
        for (i in 0 until n) {
            buffer.push(t, 0f, 0f, omegaZ)
            t += periodNs
        }
        return t - periodNs // newest timestamp
    }

    @Test
    fun defaultCapacityCoversTwoSecondEdgeHoldAtFastestRates() {
        for (rateHz in listOf(200.0, 500.0, 1000.0)) {
            val buffer = RawGyroRingBuffer()
            val newest = fill(buffer, rateHz, durationSec = 2.6)
            val from = newest - 2_000_000_000L
            val res = buffer.integrateDeltaQuat(from, newest)
            assertTrue("coverage at ${rateHz}Hz was ${res.coverageRatio}", res.coverageRatio > 0.999f)
            assertEquals("angle at ${rateHz}Hz", omegaZ * 2.0f, res.angleRad, 2e-3f)
        }
    }

    @Test
    fun legacy512CapacityTruncatesEdgeHoldHistoryAndReportsLowCoverage() {
        // Documents the original defect: 512 samples at 500Hz span only ~1.02s, so a 2.0s
        // Edge-Hold integration silently under-rotates; coverage must expose the truncation.
        val buffer = RawGyroRingBuffer(capacity = 512)
        val newest = fill(buffer, 500.0, durationSec = 2.6)
        val res = buffer.integrateDeltaQuat(newest - 2_000_000_000L, newest)
        assertTrue("coverage should be ~0.51, was ${res.coverageRatio}", res.coverageRatio < 0.6f)
        assertTrue(res.angleRad < omegaZ * 1.1f)
    }

    @Test
    fun binarySearchedWindowMatchesAnalyticRotationForArbitrarySubWindows() {
        val buffer = RawGyroRingBuffer()
        val t0 = 5_000_000_000L
        val newest = fill(buffer, 437.0, durationSec = 3.0, t0 = t0)
        val windows = listOf(
            t0 + 3_300_000L to t0 + 48_700_000L,
            t0 + 1_234_567_890L to t0 + 2_100_000_000L,
            newest - 33_000_000L to newest
        )
        for ((from, to) in windows) {
            val res = buffer.integrateDeltaQuat(from, to)
            val expected = omegaZ * ((to - from) * 1e-9).toFloat()
            assertTrue(res.coverageRatio > 0.999f)
            assertEquals(expected, res.angleRad, 1e-4f + expected * 1e-3f)
        }
    }
}
