package com.amazingfish.prizeclaw3d.tracking

/**
 * Chooses the front-camera `CONTROL_AE_TARGET_FPS_RANGE` (Issue #7 latency).
 *
 * Without an explicit range most HALs default to a variable `[15,30]`-style range, and in indoor
 * light AE stretches the exposure to ~66 ms: both the frame interval and the exposure midpoint
 * delay grow, adding tens of milliseconds of head-tracking lag. Locking the lower bound at 30 fps
 * caps exposure at ~33 ms (slightly noisier image, which the landmark model tolerates well).
 *
 * Preference order:
 *  1. Fixed `[30,30]`.
 *  2. Among ranges whose upper bound is >= 30: maximise the lower bound; ties prefer the smaller
 *     upper bound (no point forcing 60 fps camera work when the analyzer keeps only the latest).
 *  3. `null` = leave the HAL default untouched.
 *
 * Pure Kotlin so it can be JVM unit-tested; ranges arrive as the "[lo,hi]" strings recorded by
 * [AndroidDeviceCalibration].
 */
object AeFpsRangePicker {
    const val TARGET_FPS = 30

    data class FpsRange(val lower: Int, val upper: Int) {
        override fun toString(): String = "[$lower,$upper]"
    }

    fun parse(text: String): FpsRange? {
        val body = text.trim().removePrefix("[").removeSuffix("]")
        val parts = body.split(',')
        if (parts.size != 2) return null
        val lo = parts[0].trim().toIntOrNull() ?: return null
        val hi = parts[1].trim().toIntOrNull() ?: return null
        if (lo <= 0 || hi < lo) return null
        return FpsRange(lo, hi)
    }

    fun pick(available: List<String>, targetFps: Int = TARGET_FPS): FpsRange? {
        val ranges = available.mapNotNull(::parse)
        ranges.firstOrNull { it.lower == targetFps && it.upper == targetFps }?.let { return it }
        return ranges
            .filter { it.upper >= targetFps }
            .sortedWith(compareByDescending<FpsRange> { minOf(it.lower, targetFps) }.thenBy { it.upper })
            .firstOrNull()
    }
}
