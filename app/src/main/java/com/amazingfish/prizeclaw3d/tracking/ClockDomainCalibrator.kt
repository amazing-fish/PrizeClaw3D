package com.amazingfish.prizeclaw3d.tracking

import kotlin.math.abs

/**
 * Online clock-domain calibrator mapping hardware HAL timestamps (which may reside in
 * CLOCK_MONOTONIC or CLOCK_BOOTTIME on Xiaomi/Qualcomm/MediaTek devices) onto the unified
 * CLOCK_BOOTTIME (SystemClock.elapsedRealtimeNanos) timeline.
 *
 * Uses an asymmetric lower-envelope tracker on `arrivalBootNanos - hwTimestampNanos`:
 *  - Lower arrival delays pull the estimated offset down rapidly (converging to the true
 *    clock offset + minimum HAL transport latency).
 *  - Larger arrival delays (OS scheduling/binder jitter) barely move the estimate, preventing
 *    delivery jitter from contaminating exposure midpoint or 200Hz gyroscope timestamps.
 *  - Sudden discontinuities (> 50ms, e.g. after deep sleep) re-anchor immediately.
 */
class ClockDomainCalibrator(
    private val maxDiscontinuityNanos: Long = 50_000_000L,
    private val fastDownAlpha: Double = 0.25,
    private val slowUpAlpha: Double = 0.0015
) {
    private var initialized = false
    private var offsetNanos: Long = 0L
    private var sampleCount: Long = 0L

    @Synchronized
    fun reset() {
        initialized = false
        offsetNanos = 0L
        sampleCount = 0L
    }

    @Synchronized
    fun currentOffsetNanos(): Long = offsetNanos

    @Synchronized
    fun isCalibrated(): Boolean = initialized

    /**
     * Updates the clock offset from an observed `(hwTimestampNanos, arrivalBootNanos)` pair
     * and returns the hardware timestamp mapped cleanly into `CLOCK_BOOTTIME` nanoseconds.
     */
    @Synchronized
    fun toBootTimeNanos(hwTimestampNanos: Long, arrivalBootNanos: Long): Long {
        if (hwTimestampNanos <= 0L) {
            return arrivalBootNanos
        }
        val rawOffset = arrivalBootNanos - hwTimestampNanos
        if (!initialized) {
            offsetNanos = rawOffset
            initialized = true
            sampleCount = 1L
            return hwTimestampNanos + offsetNanos
        }

        val diff = rawOffset - offsetNanos
        if (abs(diff) > maxDiscontinuityNanos) {
            // Re-anchor immediately across deep sleep or HAL clock domain reset.
            offsetNanos = rawOffset
        } else if (diff < 0L) {
            // Observed a lower-latency delivery -> pull offset down quickly toward true offset.
            offsetNanos += (diff * fastDownAlpha).toLong()
        } else {
            // Delivery was delayed by OS jitter -> creep up gently only to track crystal skew.
            offsetNanos += (diff * slowUpAlpha).toLong()
        }
        sampleCount++
        return hwTimestampNanos + offsetNanos
    }

    /**
     * Converts a Camera2 `CaptureResult.SENSOR_TIMESTAMP` and `SENSOR_EXPOSURE_TIME` into
     * the hardware exposure midpoint on the unified `CLOCK_BOOTTIME` timeline, clamping
     * defensively against anomalous HAL metadata so pipeline age can never jump by hours.
     */
    @Synchronized
    fun calibrateCameraExposureMidpoint(
        sensorTimestampNanos: Long,
        exposureTimeNanos: Long,
        arrivalBootNanos: Long,
        fallbackExposureNanos: Long = 10_000_000L,
        maxPlausibleAgeNanos: Long = 150_000_000L
    ): Long {
        val safeExposureNs = when {
            exposureTimeNanos in 100_000L..120_000_000L -> exposureTimeNanos
            else -> fallbackExposureNanos
        }
        val halfExposureNs = safeExposureNs / 2L
        if (sensorTimestampNanos <= 0L) {
            return arrivalBootNanos - halfExposureNs
        }
        // Calibrate start-of-exposure timestamp against arrival minus minimum ISP transport
        // (anchored using start-of-exposure + exposureTime so the envelope tracks actual
        // readout-to-delivery latency rather than varying auto-exposure duration).
        val readoutEndHwNanos = sensorTimestampNanos + safeExposureNs
        val readoutEndBootNanos = toBootTimeNanos(readoutEndHwNanos, arrivalBootNanos)
        val midpointBootNanos = readoutEndBootNanos - halfExposureNs

        val minAllowed = arrivalBootNanos - maxPlausibleAgeNanos
        return midpointBootNanos.coerceIn(minAllowed, arrivalBootNanos)
    }
}
