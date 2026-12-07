package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Quat

/**
 * Thread-safe timestamped ring buffer for Android TYPE_GAME_ROTATION_VECTOR samples (100-200Hz).
 * Supports SLERP interpolation at arbitrary camera frame exposure timestamps (CLOCK_MONOTONIC).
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
