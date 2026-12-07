package com.amazingfish.prizeclaw3d.tracking

import kotlin.math.abs

/**
 * Online clock-domain calibrator mapping hardware HAL timestamps (which may reside in
 * CLOCK_MONOTONIC or CLOCK_BOOTTIME on Xiaomi/Qualcomm/MediaTek devices) onto the unified
 * CLOCK_BOOTTIME (SystemClock.elapsedRealtimeNanos) timeline.
 *
 * When a hardware timestamp matches `CLOCK_BOOTTIME` (`elapsedRealtimeNanos`) or
 * `CLOCK_MONOTONIC` (`System.nanoTime`) directly within `[-5ms, 500ms]`, converts directly
 * with microsecond accuracy and ZERO absorbed ISP/transport latency. Otherwise falls back to
 * an asymmetric lower-envelope offset estimator.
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
     * Maps a hardware HAL timestamp onto `CLOCK_BOOTTIME` with zero absorbed transport delay
     * whenever the timestamp clearly lies in `CLOCK_BOOTTIME` (`arrivalBootNanos`) or
     * `CLOCK_MONOTONIC` (`arrivalMonoNanos`), falling back to the adaptive lower-envelope
     * offset estimator for unknown clock domains.
     */
    @Synchronized
    fun mapHardwareTimestampToBootNanos(
        hwTimestampNanos: Long,
        arrivalBootNanos: Long,
        arrivalMonoNanos: Long? = null
    ): Long {
        if (hwTimestampNanos <= 0L) {
            return arrivalBootNanos
        }
        val bootLag = arrivalBootNanos - hwTimestampNanos
        if (bootLag in -5_000_000L..500_000_000L) {
            offsetNanos = 0L
            initialized = true
            sampleCount++
            return hwTimestampNanos
        }
        if (arrivalMonoNanos != null) {
            val monoLag = arrivalMonoNanos - hwTimestampNanos
            if (monoLag in -5_000_000L..500_000_000L) {
                val bootMinusMono = arrivalBootNanos - arrivalMonoNanos
                offsetNanos = bootMinusMono
                initialized = true
                sampleCount++
                return hwTimestampNanos + bootMinusMono
            }
        }
        return toBootTimeNanos(hwTimestampNanos, arrivalBootNanos)
    }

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
        arrivalMonoNanos: Long? = null,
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

        val bootLag = arrivalBootNanos - sensorTimestampNanos
        val monoLag = if (arrivalMonoNanos != null) arrivalMonoNanos - sensorTimestampNanos else Long.MIN_VALUE
        val midpointBootNanos = if (
            bootLag in -5_000_000L..500_000_000L ||
            (arrivalMonoNanos != null && monoLag in -5_000_000L..500_000_000L)
        ) {
            val startBootNanos = mapHardwareTimestampToBootNanos(
                hwTimestampNanos = sensorTimestampNanos,
                arrivalBootNanos = arrivalBootNanos,
                arrivalMonoNanos = arrivalMonoNanos
            )
            startBootNanos + halfExposureNs
        } else {
            // Unknown hardware clock domain: anchor readout end via lower-envelope calibrator.
            val readoutEndHwNanos = sensorTimestampNanos + safeExposureNs
            val readoutEndBootNanos = toBootTimeNanos(readoutEndHwNanos, arrivalBootNanos)
            readoutEndBootNanos - halfExposureNs
        }

        val minAllowed = arrivalBootNanos - maxPlausibleAgeNanos
        return midpointBootNanos.coerceIn(minAllowed, arrivalBootNanos)
    }
}
