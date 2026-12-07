package com.amazingfish.prizeclaw3d.math

import kotlin.math.PI
import kotlin.math.abs

/**
 * Speed-adaptive 1-Euro Filter (Casiez, Roussel, Vogel - CHI 2012).
 *
 * Suppresses high-frequency stillness jitter via low [minCutoff] while raising
 * the effective cutoff linearly with speed ([beta]) to keep motion latency low.
 */
class OneEuroFilter(
    var minCutoff: Float = 1.2f,
    var beta: Float = 0.025f,
    var dCutoff: Float = 1.0f
) {
    private var initialized = false
    private var xPrev = 0f
    private var dxPrev = 0f

    fun reset() {
        initialized = false
        xPrev = 0f
        dxPrev = 0f
    }

    fun snapTo(value: Float) {
        initialized = true
        xPrev = value
        dxPrev = 0f
    }

    fun filter(value: Float, dtSeconds: Float): Float {
        if (!initialized) {
            snapTo(value)
            return value
        }
        val dt = dtSeconds.coerceIn(1e-4f, 0.5f)
        val dx = (value - xPrev) / dt
        val aD = smoothingFactor(dt, dCutoff)
        val dxHat = exponentialSmoothing(aD, dx, dxPrev)

        val cutoff = minCutoff + beta * abs(dxHat)
        val a = smoothingFactor(dt, cutoff)
        val xHat = exponentialSmoothing(a, value, xPrev)

        xPrev = xHat
        dxPrev = dxHat
        return xHat
    }

    private fun smoothingFactor(dt: Float, cutoffHz: Float): Float {
        val r = (2.0 * PI * cutoffHz.coerceAtLeast(1e-4f) * dt).toFloat()
        return r / (r + 1f)
    }

    private fun exponentialSmoothing(alpha: Float, current: Float, previous: Float): Float {
        return alpha * current + (1f - alpha) * previous
    }
}

/**
 * Independent 3-axis 1-Euro Filter allowing tighter Z-depth smoothing than lateral X/Y.
 */
class OneEuroFilter3D(
    minCutoffXY: Float = 1.2f,
    betaXY: Float = 0.025f,
    minCutoffZ: Float = 0.8f,
    betaZ: Float = 0.015f,
    dCutoff: Float = 1.0f
) {
    private val fx = OneEuroFilter(minCutoffXY, betaXY, dCutoff)
    private val fy = OneEuroFilter(minCutoffXY, betaXY, dCutoff)
    private val fz = OneEuroFilter(minCutoffZ, betaZ, dCutoff)

    fun reset() {
        fx.reset()
        fy.reset()
        fz.reset()
    }

    fun snapTo(v: Vec3) {
        fx.snapTo(v.x)
        fy.snapTo(v.y)
        fz.snapTo(v.z)
    }

    fun filter(v: Vec3, dtSeconds: Float): Vec3 = Vec3(
        fx.filter(v.x, dtSeconds),
        fy.filter(v.y, dtSeconds),
        fz.filter(v.z, dtSeconds)
    )
}
