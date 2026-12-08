package com.amazingfish.prizeclaw3d.telemetry

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Vec3d
import java.util.Arrays
import kotlin.math.exp
import kotlin.math.sqrt

/**
 * Projects virtual-world probe points through the current projection * view matrices into
 * viewport pixel coordinates (origin top-left, +y down). Used for screen-space jitter.
 */
object ScreenProbe {
    /**
     * Writes (xPx, yPx) of world point (0, 0, [zVirtual]) into [out] at [offset]; writes NaN if the
     * point is behind the eye or the viewport is empty. Returns true on success.
     */
    fun projectToPixels(
        matrices: KooimaProjection.OffAxisCameraMatrices,
        zVirtual: Double,
        viewportWidthPx: Int,
        viewportHeightPx: Int,
        out: FloatArray,
        offset: Int = 0
    ): Boolean {
        out[offset] = Float.NaN
        out[offset + 1] = Float.NaN
        if (viewportWidthPx <= 0 || viewportHeightPx <= 0) return false
        if (zVirtual >= matrices.eyeWorld.z) return false
        val ndc = matrices.projectToNdc(Vec3d(0.0, 0.0, zVirtual))
        if (!ndc.x.isFinite() || !ndc.y.isFinite()) return false
        out[offset] = ((ndc.x * 0.5 + 0.5) * viewportWidthPx).toFloat()
        out[offset + 1] = ((0.5 - ndc.y * 0.5) * viewportHeightPx).toFloat()
        return true
    }
}

/**
 * Android-framework-free math primitives for the on-device quality loop (telemetry v2).
 * Kept dependency-free so every metric reported in the HUD / trace is JVM unit-testable.
 */
object Percentiles {

    /**
     * Linear-interpolated percentile (NIST/Excel "type 7") of the first [count] values.
     * [p] is in [0, 1]. Does not modify [values]; uses [scratch] (or a fresh copy) for sorting.
     * Returns NaN for an empty input.
     */
    fun of(values: FloatArray, count: Int, p: Double, scratch: FloatArray? = null): Float {
        val n = count.coerceIn(0, values.size)
        if (n == 0) return Float.NaN
        val buf = if (scratch != null && scratch.size >= n) scratch else FloatArray(n)
        System.arraycopy(values, 0, buf, 0, n)
        Arrays.sort(buf, 0, n)
        return ofSorted(buf, n, p)
    }

    /** Same as [of] but assumes the first [count] entries of [sorted] are already ascending. */
    fun ofSorted(sorted: FloatArray, count: Int, p: Double): Float {
        if (count <= 0) return Float.NaN
        if (count == 1) return sorted[0]
        val rank = p.coerceIn(0.0, 1.0) * (count - 1)
        val lo = rank.toInt().coerceIn(0, count - 1)
        val hi = (lo + 1).coerceAtMost(count - 1)
        val frac = (rank - lo).toFloat()
        return sorted[lo] + (sorted[hi] - sorted[lo]) * frac
    }
}

/**
 * Fixed-capacity ring buffer of (timestamp, value) samples supporting percentile / count queries
 * restricted to a trailing time window ending at `nowNanos`.
 */
class TimedSampleWindow(
    capacity: Int,
    private val windowNanos: Long
) {
    private val times = LongArray(capacity)
    private val values = FloatArray(capacity)
    private val scratch = FloatArray(capacity)
    private var head = 0
    private var count = 0

    fun clear() {
        head = 0
        count = 0
    }

    fun add(timestampNanos: Long, value: Float) {
        if (!value.isFinite()) return
        times[head] = timestampNanos
        values[head] = value
        head = (head + 1) % times.size
        if (count < times.size) count++
    }

    /** Copies samples inside the window into [scratch]; returns how many were copied. */
    private fun collect(nowNanos: Long): Int {
        val cutoff = nowNanos - windowNanos
        var n = 0
        for (i in 0 until count) {
            val idx = (head - 1 - i + times.size) % times.size
            if (times[idx] < cutoff) break
            scratch[n++] = values[idx]
        }
        return n
    }

    fun countInWindow(nowNanos: Long): Int = collect(nowNanos)

    fun percentile(nowNanos: Long, p: Double): Float {
        val n = collect(nowNanos)
        if (n == 0) return Float.NaN
        Arrays.sort(scratch, 0, n)
        return Percentiles.ofSorted(scratch, n, p)
    }

    /** Number of samples in the window strictly greater than [threshold]. */
    fun countAbove(nowNanos: Long, threshold: Float): Int {
        val n = collect(nowNanos)
        var c = 0
        for (i in 0 until n) if (scratch[i] > threshold) c++
        return c
    }
}

/**
 * Screen-space high-pass jitter: tracks a 2D point (pixels) with a time-constant EMA
 * (default 250 ms) and reports the RMS magnitude of `position - EMA` over a trailing window
 * (default 10 s). Slow deliberate head motion is absorbed by the EMA; frame-to-frame shimmer
 * (what users perceive as "vibration") remains in the residual.
 */
class EmaHighPassJitter(
    private val tauNanos: Long = 250_000_000L,
    windowNanos: Long = 10_000_000_000L,
    capacity: Int = 1536,
    private val resetGapNanos: Long = 500_000_000L
) {
    private val times = LongArray(capacity)
    private val sq = FloatArray(capacity)
    private val windowNs = windowNanos
    private var head = 0
    private var count = 0

    private var hasEma = false
    private var emaX = 0.0
    private var emaY = 0.0
    private var lastT = 0L

    /** Latest residual magnitude (pixels) from the most recent [add]. */
    var lastResidual: Float = 0f
        private set

    fun reset() {
        head = 0
        count = 0
        hasEma = false
        lastResidual = 0f
    }

    fun add(timestampNanos: Long, x: Float, y: Float) {
        if (!x.isFinite() || !y.isFinite()) return
        val dt = timestampNanos - lastT
        if (!hasEma || dt <= 0L || dt > resetGapNanos) {
            emaX = x.toDouble()
            emaY = y.toDouble()
            hasEma = true
        } else {
            val alpha = 1.0 - exp(-dt.toDouble() / tauNanos.toDouble())
            emaX += alpha * (x - emaX)
            emaY += alpha * (y - emaY)
        }
        lastT = timestampNanos
        val dx = x - emaX
        val dy = y - emaY
        val r2 = dx * dx + dy * dy
        lastResidual = sqrt(r2).toFloat()
        times[head] = timestampNanos
        sq[head] = r2.toFloat()
        head = (head + 1) % times.size
        if (count < times.size) count++
    }

    /** RMS residual (pixels) over the trailing window; 0 when empty. */
    fun rms(nowNanos: Long): Float {
        val cutoff = nowNanos - windowNs
        var n = 0
        var sum = 0.0
        for (i in 0 until count) {
            val idx = (head - 1 - i + times.size) % times.size
            if (times[idx] < cutoff) break
            sum += sq[idx]
            n++
        }
        return if (n == 0) 0f else sqrt(sum / n).toFloat()
    }
}

/**
 * Frame pacing helpers parameterized by the ACTUAL display refresh rate (60/90/120/144 Hz...).
 */
object FramePacing {
    /** A frame interval longer than this multiple of the vsync period counts as a jank (missed vsync). */
    const val JANK_FACTOR = 1.5

    /** P99 frame-interval PASS threshold = vsync period * this tolerance (callback dispatch jitter). */
    const val P99_TOLERANCE = 1.10

    fun vsyncPeriodNanos(refreshHz: Float): Long {
        val hz = if (refreshHz.isFinite() && refreshHz >= 10f) refreshHz else 60f
        return (1_000_000_000.0 / hz).toLong()
    }

    fun isJank(intervalNanos: Long, vsyncPeriodNanos: Long): Boolean =
        intervalNanos > (vsyncPeriodNanos * JANK_FACTOR).toLong()

    fun countJank(intervalsNanos: LongArray, count: Int, vsyncPeriodNanos: Long): Int {
        var c = 0
        for (i in 0 until count.coerceIn(0, intervalsNanos.size)) {
            if (isJank(intervalsNanos[i], vsyncPeriodNanos)) c++
        }
        return c
    }

    fun jankThresholdMs(refreshHz: Float): Float =
        (vsyncPeriodNanos(refreshHz) * JANK_FACTOR / 1e6).toFloat()

    fun p99PassThresholdMs(refreshHz: Float): Float =
        (vsyncPeriodNanos(refreshHz) * P99_TOLERANCE / 1e6).toFloat()
}

/**
 * Deduplicates same-timestamp burst Choreographer dispatches without ever killing the render loop
 * or dropping LTPO refresh-rate switch frames (Issue #21). Also guarantees monotonic timestamps
 * for Filament's `renderer.beginFrame` across display mode changes.
 */
class ChoreographerFrameGate(
    private val minDuplicateGapNanos: Long = 2_000_000L
) {
    private var lastChoreographerNanos: Long = Long.MIN_VALUE
    private var lastWallBootNanos: Long = 0L
    private var lastBeginFrameNanos: Long = Long.MIN_VALUE

    fun reset() {
        lastChoreographerNanos = Long.MIN_VALUE
        lastWallBootNanos = 0L
        lastBeginFrameNanos = Long.MIN_VALUE
    }

    fun shouldRender(frameTimeNanos: Long, nowBootNanos: Long): Boolean {
        if (lastChoreographerNanos != Long.MIN_VALUE &&
            frameTimeNanos == lastChoreographerNanos &&
            nowBootNanos >= lastWallBootNanos &&
            (nowBootNanos - lastWallBootNanos) < minDuplicateGapNanos
        ) {
            return false
        }
        lastChoreographerNanos = frameTimeNanos
        lastWallBootNanos = nowBootNanos
        return true
    }

    fun monotonicBeginFrameNanos(frameTimeNanos: Long): Long {
        val safe = if (lastBeginFrameNanos != Long.MIN_VALUE && frameTimeNanos <= lastBeginFrameNanos) {
            lastBeginFrameNanos + 1L
        } else {
            frameTimeNanos
        }
        lastBeginFrameNanos = safe
        return safe
    }
}

/**
 * Converts `CLOCK_MONOTONIC` (`System.nanoTime`, Choreographer `frameTimeNanos`) timestamps into
 * `CLOCK_BOOTTIME` (`SystemClock.elapsedRealtimeNanos`, the tracker's timeline).
 *
 * Each observation brackets one monotonic read between two boot-time reads; the offset is the
 * bracket midpoint minus the monotonic read (error <= bracket / 2). Tight brackets are preferred,
 * but the estimate is refreshed when it gets stale or when the offset jumps (device suspend grows
 * BOOTTIME relative to MONOTONIC).
 */
class MonoToBootClock(
    private val maxStaleNanos: Long = 1_000_000_000L,
    private val jumpNanos: Long = 2_000_000L
) {
    private var hasOffset = false
    private var offsetNanos = 0L
    private var bestBracketNanos = Long.MAX_VALUE
    private var lastAcceptBootNanos = 0L

    val isCalibrated: Boolean get() = hasOffset

    fun currentOffsetNanos(): Long = offsetNanos

    fun observe(bootBeforeNanos: Long, monoNanos: Long, bootAfterNanos: Long) {
        val bracket = bootAfterNanos - bootBeforeNanos
        if (bracket < 0L) return
        val candidate = bootBeforeNanos + bracket / 2L - monoNanos
        val stale = bootAfterNanos - lastAcceptBootNanos > maxStaleNanos
        val jumped = hasOffset && kotlin.math.abs(candidate - offsetNanos) > jumpNanos + bracket
        if (!hasOffset || bracket <= bestBracketNanos || stale || jumped) {
            offsetNanos = candidate
            bestBracketNanos = if (stale || jumped) bracket else minOf(bestBracketNanos, bracket)
            lastAcceptBootNanos = bootAfterNanos
            hasOffset = true
        }
    }

    fun monoToBoot(monoNanos: Long): Long = monoNanos + offsetNanos
}

/**
 * Time-weighted fraction of a trailing window during which a boolean flag was set
 * (e.g. "not in TRACKING state"). Each sample's flag is weighted by the time elapsed since the
 * previous sample (capped to [maxDtNanos] so pauses don't dominate).
 */
class TimeFractionWindow(
    capacity: Int = 1536,
    private val windowNanos: Long = 10_000_000_000L,
    private val maxDtNanos: Long = 250_000_000L
) {
    private val times = LongArray(capacity)
    private val dts = LongArray(capacity)
    private val flags = BooleanArray(capacity)
    private var head = 0
    private var count = 0
    private var lastT = 0L

    fun clear() {
        head = 0
        count = 0
        lastT = 0L
    }

    fun add(timestampNanos: Long, flag: Boolean) {
        val dt = if (lastT == 0L) 0L else (timestampNanos - lastT).coerceIn(0L, maxDtNanos)
        lastT = timestampNanos
        times[head] = timestampNanos
        dts[head] = dt
        flags[head] = flag
        head = (head + 1) % times.size
        if (count < times.size) count++
    }

    /** Fraction in [0, 1]; NaN when the window holds no elapsed time. */
    fun fraction(nowNanos: Long): Float {
        val cutoff = nowNanos - windowNanos
        var total = 0L
        var set = 0L
        for (i in 0 until count) {
            val idx = (head - 1 - i + times.size) % times.size
            if (times[idx] < cutoff) break
            total += dts[idx]
            if (flags[idx]) set += dts[idx]
        }
        return if (total <= 0L) Float.NaN else (set.toDouble() / total.toDouble()).toFloat()
    }
}

/** Minimal JSON string escaping for trace header fields (device names, ranges, etc). */
object JsonText {
    fun quote(s: String): String {
        val sb = StringBuilder(s.length + 2)
        sb.append('"')
        for (c in s) {
            when (c) {
                '"' -> sb.append("\\\"")
                '\\' -> sb.append("\\\\")
                '\n' -> sb.append("\\n")
                '\r' -> sb.append("\\r")
                '\t' -> sb.append("\\t")
                else -> if (c < ' ') sb.append(String.format("\\u%04x", c.code)) else sb.append(c)
            }
        }
        sb.append('"')
        return sb.toString()
    }
}
