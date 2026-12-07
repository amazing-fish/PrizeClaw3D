package com.amazingfish.prizeclaw3d.telemetry

import java.util.Locale

/**
 * Device / runtime facts written as the `header` record of every trace JSONL and summarized
 * in one HUD line, so uploaded traces from arbitrary Android phones are self-describing.
 * Pure data (no Android deps); populated by [DeviceInfoCollector].
 */
data class DeviceInfo(
    val manufacturer: String,
    val model: String,
    val device: String,
    val sdkInt: Int,
    val appVersionName: String,
    val refreshHz: Float,
    val maxRefreshHz: Float,
    val supportedRefreshHz: List<Float>,
    val surfaceWidthPx: Int,
    val surfaceHeightPx: Int,
    val screenWidthMm: Double,
    val screenHeightMm: Double,
    val xdpi: Float,
    val ydpi: Float,
    val rawXdpi: Float,
    val rawYdpi: Float,
    val densityDpi: Int,
    val usedFallbackDpi: Boolean,
    val cameraId: String,
    val cameraOffsetMm: FloatArray,
    val cameraOffsetSource: String,
    val aeTargetFpsRanges: List<String>,
    val requestedAnalysisSize: String,
    val actualAnalysisSize: String,
    val mediaPipeDelegate: String,
    val thermal: String,
    /** AE target fps range actually requested (Issue #7), "default" if left to the HAL. */
    val aeSelectedRange: String = "default"
) {
    fun toHeaderJson(schema: String = "prizeclaw-trace/2"): String {
        fun f(v: Float, d: Int = 2) = if (v.isFinite()) String.format(Locale.US, "%.${d}f", v) else "null"
        fun d(v: Double, dd: Int = 2) = if (v.isFinite()) String.format(Locale.US, "%.${dd}f", v) else "null"
        val q = JsonText::quote
        val sb = StringBuilder(768)
        sb.append("{\"type\":\"header\",\"schema\":").append(q(schema))
        sb.append(",\"app\":").append(q(appVersionName))
        sb.append(",\"mfr\":").append(q(manufacturer))
        sb.append(",\"model\":").append(q(model))
        sb.append(",\"device\":").append(q(device))
        sb.append(",\"sdk\":").append(sdkInt)
        sb.append(",\"hz\":").append(f(refreshHz, 1))
        sb.append(",\"hz_max\":").append(f(maxRefreshHz, 1))
        sb.append(",\"hz_modes\":[").append(supportedRefreshHz.joinToString(",") { f(it, 1) }).append(']')
        sb.append(",\"surf_px\":[").append(surfaceWidthPx).append(',').append(surfaceHeightPx).append(']')
        sb.append(",\"screen_mm\":[").append(d(screenWidthMm)).append(',').append(d(screenHeightMm)).append(']')
        sb.append(",\"dpi\":[").append(f(xdpi, 1)).append(',').append(f(ydpi, 1)).append(']')
        sb.append(",\"raw_dpi\":[").append(f(rawXdpi, 1)).append(',').append(f(rawYdpi, 1)).append(']')
        sb.append(",\"density_dpi\":").append(densityDpi)
        sb.append(",\"dpi_fallback\":").append(if (usedFallbackDpi) 1 else 0)
        sb.append(",\"cam_id\":").append(q(cameraId))
        sb.append(",\"cam_off_mm\":[")
            .append(cameraOffsetMm.joinToString(",") { f(it, 2) }).append(']')
        sb.append(",\"cam_off_src\":").append(q(cameraOffsetSource))
        sb.append(",\"ae_fps\":[").append(aeTargetFpsRanges.joinToString(",") { q(it) }).append(']')
        sb.append(",\"ae_sel\":").append(q(aeSelectedRange))
        sb.append(",\"ana_req\":").append(q(requestedAnalysisSize))
        sb.append(",\"ana_act\":").append(q(actualAnalysisSize))
        sb.append(",\"mp\":").append(q(mediaPipeDelegate))
        sb.append(",\"thermal\":").append(q(thermal))
        sb.append('}')
        return sb.toString()
    }

    /** Compact one-line HUD summary. */
    fun hudSummary(): String = String.format(
        Locale.US,
        "%s %s A%d | %.0f/%.0fHz | %.1fx%.1fmm | cam%s %s AE%s | %s %s",
        manufacturer,
        model,
        sdkInt,
        refreshHz,
        maxRefreshHz,
        screenWidthMm,
        screenHeightMm,
        cameraId,
        cameraOffsetSource,
        aeSelectedRange,
        actualAnalysisSize,
        mediaPipeDelegate
    )
}
