package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.sqrt

/**
 * Thread-safe timestamped ring buffer for Android TYPE_GAME_ROTATION_VECTOR samples (100-200Hz).
 * Supports SLERP interpolation at arbitrary camera frame exposure timestamps (CLOCK_BOOTTIME).
 */
class GyroRingBuffer(private val capacity: Int = 128) {

    private val timestamps = LongArray(capacity)
    private val quats = Array(capacity) { Quat.IDENTITY }
    private var head = 0
    private var size = 0

    @Synchronized
    fun push(timestampNanos: Long, quat: Quat) {
        val normalized = quat.normalized()
        // Reject out-of-order stale sensor events.
        if (size > 0) {
            val prevIdx = (head - 1 + capacity) % capacity
            if (timestampNanos <= timestamps[prevIdx]) {
                return
            }
        }
        timestamps[head] = timestampNanos
        quats[head] = normalized
        head = (head + 1) % capacity
        if (size < capacity) size++
    }

    @Synchronized
    fun latest(): Quat? {
        if (size == 0) return null
        val idx = (head - 1 + capacity) % capacity
        return quats[idx]
    }

    @Synchronized
    fun latestTimestampNanos(): Long {
        if (size == 0) return 0L
        val idx = (head - 1 + capacity) % capacity
        return timestamps[idx]
    }

    /**
     * Returns the SLERP-interpolated device orientation at [queryTimestampNanos],
     * clamping smoothly to the oldest/newest sample if slightly outside the buffer range.
     */
    @Synchronized
    fun sampleAt(queryTimestampNanos: Long): Quat? {
        if (size == 0) return null
        if (size == 1) return quats[(head - 1 + capacity) % capacity]

        val oldestIdx = (head - size + capacity) % capacity
        val newestIdx = (head - 1 + capacity) % capacity

        if (queryTimestampNanos <= timestamps[oldestIdx]) return quats[oldestIdx]
        if (queryTimestampNanos >= timestamps[newestIdx]) return quats[newestIdx]

        // Walk backward from newest (camera timestamps are typically only 15-40ms behind latest IMU).
        var currOffset = size - 1
        while (currOffset > 0) {
            val i1 = (oldestIdx + currOffset) % capacity
            val i0 = (oldestIdx + currOffset - 1) % capacity
            val t0 = timestamps[i0]
            val t1 = timestamps[i1]
            if (queryTimestampNanos in t0..t1) {
                val span = (t1 - t0).coerceAtLeast(1L)
                val alpha = ((queryTimestampNanos - t0).toDouble() / span.toDouble()).toFloat()
                return Quat.slerp(quats[i0], quats[i1], alpha)
            }
            currOffset--
        }
        return quats[newestIdx]
    }

    @Synchronized
    fun clear() {
        head = 0
        size = 0
    }
}

/**
 * High-rate (200Hz-400Hz) raw `Sensor.TYPE_GYROSCOPE` angular velocity ring buffer (rad/s)
 * supporting exact OOSM (Out-Of-Sequence Measurement) retro-reintegration over arbitrary
 * `[fromTimestampNanos, toTimestampNanos]` windows on the unified `CLOCK_BOOTTIME` timeline.
 *
 * Includes a conservative online stationary bias estimator so thermal gyro offset does not
 * cause slow drift during 1.5s Edge-Hold windows.
 */
class RawGyroRingBuffer(private val capacity: Int = DEFAULT_CAPACITY) {

    companion object {
        /**
         * History length sized so the full 2.0s Edge-Hold window (plus camera age margin) stays
         * covered even at `SENSOR_DELAY_FASTEST` rates of up to ~1.6kHz. The previous 512-sample
         * buffer covered only ~1.1s at typical 400–500Hz FASTEST rates, silently truncating
         * rotation history during long Edge-Hold windows.
         */
        const val DEFAULT_CAPACITY: Int = 4096
    }

    data class IntegrationResult(
        /**
         * Relative rotation of the device body from `fromNanos` to `toNanos` expressed in
         * the device body frame (`q_world_from_dev(to) = q_world_from_dev(from) * deltaQuat`).
         * A world-stationary eye vector transforms into the new screen frame via:
         * `p_screen(to) = deltaQuat.conjugate().rotate(p_screen(from))`.
         */
        val deltaQuat: Quat,
        /** Shortest-arc rotation angle in radians. */
        val angleRad: Float,
        /** Fraction of requested interval covered by buffered gyro samples in [0, 1]. */
        val coverageRatio: Float,
        /** Number of gyro intervals integrated. */
        val intervalsIntegrated: Int
    )

    private val timestamps = LongArray(capacity)
    private val wxBuf = FloatArray(capacity)
    private val wyBuf = FloatArray(capacity)
    private val wzBuf = FloatArray(capacity)
    private var head = 0
    private var size = 0

    // Online stationary gyro bias estimate (rad/s), strictly clamped to ±0.05 rad/s.
    private var biasX = 0f
    private var biasY = 0f
    private var biasZ = 0f
    private var stationaryDurationSec = 0f
    private var prevSampleNanos = 0L

    // Estimated instantaneous angular rate magnitude (rad/s) for motion-adaptive smoothing.
    private var latestOmegaNormRadPerSec = 0f

    @Synchronized
    fun push(timestampBootNanos: Long, wxRadPerSec: Float, wyRadPerSec: Float, wzRadPerSec: Float) {
        if (!wxRadPerSec.isFinite() || !wyRadPerSec.isFinite() || !wzRadPerSec.isFinite()) return

        if (size > 0) {
            val prevIdx = (head - 1 + capacity) % capacity
            if (timestampBootNanos <= timestamps[prevIdx]) {
                return
            }
        }

        // Update online stationary bias only when angular rate stays tiny (< 0.035 rad/s ~ 2 deg/s)
        // for at least 0.25s continuously.
        val dtSec = if (prevSampleNanos > 0L) {
            ((timestampBootNanos - prevSampleNanos) * 1e-9).toFloat().coerceIn(0f, 0.1f)
        } else {
            0f
        }
        prevSampleNanos = timestampBootNanos

        val rawNorm = sqrt(
            wxRadPerSec * wxRadPerSec +
                wyRadPerSec * wyRadPerSec +
                wzRadPerSec * wzRadPerSec
        )
        if (rawNorm < 0.045f) {
            stationaryDurationSec = (stationaryDurationSec + dtSec).coerceAtMost(5.0f)
            if (stationaryDurationSec >= 0.25f) {
                val alpha = (dtSec * 0.6f).coerceIn(0f, 0.05f)
                biasX = (biasX + alpha * (wxRadPerSec - biasX)).coerceIn(-0.05f, 0.05f)
                biasY = (biasY + alpha * (wyRadPerSec - biasY)).coerceIn(-0.05f, 0.05f)
                biasZ = (biasZ + alpha * (wzRadPerSec - biasZ)).coerceIn(-0.05f, 0.05f)
            }
        } else {
            stationaryDurationSec = 0f
        }

        val cx = wxRadPerSec - biasX
        val cy = wyRadPerSec - biasY
        val cz = wzRadPerSec - biasZ
        latestOmegaNormRadPerSec = sqrt(cx * cx + cy * cy + cz * cz)

        timestamps[head] = timestampBootNanos
        wxBuf[head] = wxRadPerSec
        wyBuf[head] = wyRadPerSec
        wzBuf[head] = wzRadPerSec
        head = (head + 1) % capacity
        if (size < capacity) size++
    }

    @Synchronized
    fun hasSamples(): Boolean = size >= 2

    @Synchronized
    fun sampleCount(): Int = size

    @Synchronized
    fun latestTimestampNanos(): Long {
        if (size == 0) return 0L
        return timestamps[(head - 1 + capacity) % capacity]
    }

    @Synchronized
    fun latestOmegaNorm(): Float = latestOmegaNormRadPerSec

    @Synchronized
    fun estimatedBias(): Vec3 = Vec3(biasX, biasY, biasZ)

    /**
     * Computes approximate sampling frequency (Hz) over the recent buffer window for HUD diagnostics.
     */
    @Synchronized
    fun estimatedRateHz(): Float {
        if (size < 4) return 0f
        val window = minOf(size, 60)
        val newestIdx = (head - 1 + capacity) % capacity
        val olderIdx = (head - window + capacity) % capacity
        val spanSec = (timestamps[newestIdx] - timestamps[olderIdx]) * 1e-9
        return if (spanSec > 0.01) ((window - 1) / spanSec).toFloat() else 0f
    }

    /**
     * Integrates bias-corrected raw gyroscope angular velocity over `[fromNanos, toNanos]`
     * using exact midpoint (trapezoidal) SO(3) exponential map integration.
     */
    @Synchronized
    fun integrateDeltaQuat(fromNanos: Long, toNanos: Long): IntegrationResult {
        if (size == 0 || toNanos <= fromNanos) {
            return IntegrationResult(Quat.IDENTITY, 0f, 0f, 0)
        }
        val requestedSpanNs = toNanos - fromNanos
        val oldestIdx = (head - size + capacity) % capacity
        val newestIdx = (head - 1 + capacity) % capacity
        val tOldest = timestamps[oldestIdx]
        val tNewest = timestamps[newestIdx]

        if (size == 1) {
            val dt = (requestedSpanNs * 1e-9).toFloat().coerceAtMost(0.03f)
            val rotVec = Vec3(
                (wxBuf[oldestIdx] - biasX) * dt,
                (wyBuf[oldestIdx] - biasY) * dt,
                (wzBuf[oldestIdx] - biasZ) * dt
            )
            val dq = Quat.fromRotationVector(rotVec)
            return IntegrationResult(dq, dq.angularDistanceRad(Quat.IDENTITY), 1f, 1)
        }

        if (toNanos <= tOldest || fromNanos >= tNewest) {
            // Allow tiny zero-order hold extrapolation up to 15ms past latest gyro sample.
            if (fromNanos >= tNewest && requestedSpanNs <= 15_000_000L) {
                val dt = (requestedSpanNs * 1e-9).toFloat()
                val rotVec = Vec3(
                    (wxBuf[newestIdx] - biasX) * dt,
                    (wyBuf[newestIdx] - biasY) * dt,
                    (wzBuf[newestIdx] - biasZ) * dt
                )
                val dq = Quat.fromRotationVector(rotVec)
                return IntegrationResult(dq, dq.angularDistanceRad(Quat.IDENTITY), 1f, 1)
            }
            return IntegrationResult(Quat.IDENTITY, 0f, 0f, 0)
        }

        var qAcc = Quat.IDENTITY
        var coveredNs = 0L
        var intervals = 0

        // Find first logical offset whose interval [t_i, t_{i+1}] overlaps [fromNanos, toNanos]:
        // the smallest offset with t_{offset+1} > fromNanos (timestamps are strictly increasing),
        // located by binary search so the larger history buffer stays O(log n) per render frame.
        var lo = 0
        var hi = size - 1
        while (lo < hi) {
            val mid = (lo + hi) ushr 1
            if (timestamps[(oldestIdx + mid + 1) % capacity] > fromNanos) hi = mid else lo = mid + 1
        }
        var offset = lo

        while (offset < size - 1) {
            val i0 = (oldestIdx + offset) % capacity
            val i1 = (oldestIdx + offset + 1) % capacity
            val t0 = timestamps[i0]
            val t1 = timestamps[i1]
            if (t0 >= toNanos) break

            val segStart = maxOf(t0, fromNanos)
            val segEnd = minOf(t1, toNanos)
            if (segEnd > segStart) {
                val span = (t1 - t0).coerceAtLeast(1L).toDouble()
                val uMid = (((segStart + segEnd) * 0.5) - t0.toDouble()) / span
                val alpha = uMid.toFloat().coerceIn(0f, 1f)

                val wx = (wxBuf[i0] + (wxBuf[i1] - wxBuf[i0]) * alpha) - biasX
                val wy = (wyBuf[i0] + (wyBuf[i1] - wyBuf[i0]) * alpha) - biasY
                val wz = (wzBuf[i0] + (wzBuf[i1] - wzBuf[i0]) * alpha) - biasZ

                val dtSec = ((segEnd - segStart) * 1e-9).toFloat()
                val dqStep = Quat.fromRotationVector(Vec3(wx * dtSec, wy * dtSec, wz * dtSec))
                qAcc = (qAcc * dqStep).normalized()
                coveredNs += (segEnd - segStart)
                intervals++
            }
            offset++
        }

        // Handle tiny tail gap between latest gyro sample and render timestamp (<= 15ms)
        // using zero-order hold on the newest angular rate so render extrapolation never stalls.
        if (toNanos > tNewest) {
            val tailNs = (toNanos - maxOf(fromNanos, tNewest)).coerceAtMost(15_000_000L)
            if (tailNs > 0L) {
                val dtSec = (tailNs * 1e-9).toFloat()
                val wx = wxBuf[newestIdx] - biasX
                val wy = wyBuf[newestIdx] - biasY
                val wz = wzBuf[newestIdx] - biasZ
                val dqTail = Quat.fromRotationVector(Vec3(wx * dtSec, wy * dtSec, wz * dtSec))
                qAcc = (qAcc * dqTail).normalized()
                coveredNs += tailNs
                intervals++
            }
        }

        val coverage = (coveredNs.toDouble() / requestedSpanNs.toDouble()).toFloat().coerceIn(0f, 1f)
        val angleRad = qAcc.angularDistanceRad(Quat.IDENTITY)
        return IntegrationResult(qAcc, angleRad, coverage, intervals)
    }

    @Synchronized
    fun clear() {
        head = 0
        size = 0
        biasX = 0f
        biasY = 0f
        biasZ = 0f
        stationaryDurationSec = 0f
        prevSampleNanos = 0L
        latestOmegaNormRadPerSec = 0f
    }
}
