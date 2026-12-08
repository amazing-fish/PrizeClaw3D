package com.amazingfish.prizeclaw3d.telemetry

import android.content.Context
import android.hardware.display.DisplayManager
import android.os.Build
import android.os.PowerManager
import android.view.Display
import com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker
import com.amazingfish.prizeclaw3d.tracking.ScreenPhysicalSpec

/**
 * Android-side collector for [DeviceInfo] and thermal status. Calls are cheap binder/system
 * service reads; invoke from the UI thread at low rate (HUD tick) or from the trace IO thread.
 */
object DeviceInfoCollector {

    private fun defaultDisplay(context: Context): Display? =
        (context.getSystemService(Context.DISPLAY_SERVICE) as? DisplayManager)
            ?.getDisplay(Display.DEFAULT_DISPLAY)

    fun currentRefreshHz(context: Context): Float =
        defaultDisplay(context)?.refreshRate ?: 60f

    /** PowerManager thermal status name on API 29+, else "n/a". */
    fun thermalStatusName(context: Context): String {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) return "n/a"
        val pm = context.getSystemService(Context.POWER_SERVICE) as? PowerManager ?: return "n/a"
        return when (pm.currentThermalStatus) {
            PowerManager.THERMAL_STATUS_NONE -> "NONE"
            PowerManager.THERMAL_STATUS_LIGHT -> "LIGHT"
            PowerManager.THERMAL_STATUS_MODERATE -> "MODERATE"
            PowerManager.THERMAL_STATUS_SEVERE -> "SEVERE"
            PowerManager.THERMAL_STATUS_CRITICAL -> "CRITICAL"
            PowerManager.THERMAL_STATUS_EMERGENCY -> "EMERGENCY"
            PowerManager.THERMAL_STATUS_SHUTDOWN -> "SHUTDOWN"
            else -> "UNKNOWN"
        }
    }

    @Suppress("DEPRECATION")
    private fun appVersionName(context: Context): String = try {
        context.packageManager.getPackageInfo(context.packageName, 0).versionName ?: "?"
    } catch (_: Exception) {
        "?"
    }

    fun collect(
        context: Context,
        screenSpec: ScreenPhysicalSpec,
        camera: FrontCameraTracker.CameraRuntimeInfo?
    ): DeviceInfo {
        val display = defaultDisplay(context)
        val modesHz = display?.supportedModes
            ?.map { it.refreshRate }
            ?.distinct()
            ?.sorted()
            ?: emptyList()
        val currentHz = display?.refreshRate ?: 60f
        val dm = context.resources.displayMetrics
        val off = camera?.cameraOffsetMeters
        return DeviceInfo(
            manufacturer = Build.MANUFACTURER ?: "?",
            model = Build.MODEL ?: "?",
            device = Build.DEVICE ?: "?",
            sdkInt = Build.VERSION.SDK_INT,
            appVersionName = appVersionName(context),
            refreshHz = currentHz,
            maxRefreshHz = modesHz.maxOrNull() ?: currentHz,
            supportedRefreshHz = modesHz,
            surfaceWidthPx = screenSpec.widthPx,
            surfaceHeightPx = screenSpec.heightPx,
            screenWidthMm = screenSpec.widthMeters * 1000.0,
            screenHeightMm = screenSpec.heightMeters * 1000.0,
            xdpi = screenSpec.xdpi,
            ydpi = screenSpec.ydpi,
            rawXdpi = dm.xdpi,
            rawYdpi = dm.ydpi,
            densityDpi = dm.densityDpi,
            usedFallbackDpi = screenSpec.usedFallbackDpi,
            cameraId = camera?.cameraId ?: "n/a",
            cameraOffsetMm = if (off != null) floatArrayOf(off.x * 1000f, off.y * 1000f, off.z * 1000f) else floatArrayOf(),
            cameraOffsetSource = camera?.cameraOffsetSource ?: "none",
            aeTargetFpsRanges = camera?.aeTargetFpsRanges ?: emptyList(),
            aeSelectedRange = camera?.aeSelectedRange ?: "default",
            requestedAnalysisSize = camera?.requestedAnalysisSize ?: "n/a",
            actualAnalysisSize = camera?.actualAnalysisSize ?: "n/a",
            mediaPipeDelegate = camera?.delegate ?: "n/a",
            activeArraySize = camera?.activeArraySize ?: "n/a",
            physicalSizeMm = camera?.physicalSizeMm ?: "n/a",
            focalLengthMm = camera?.focalLengthMm ?: Float.NaN,
            zoomRatioRange = camera?.zoomRatioRange ?: "n/a",
            timestampSource = camera?.timestampSource ?: "n/a",
            cropRegion = camera?.cropRegion ?: "n/a",
            zoomRatio = camera?.zoomRatio ?: 1.0f,
            vioKfx = camera?.vioKfx ?: 1.0f,
            vioKfy = camera?.vioKfy ?: 1.0f,
            vioLagMs = camera?.vioLagMs ?: 0.0f,
            optics = "PHYSICAL_WINDOW",
            vioSource = camera?.vioSource ?: "NOMINAL",
            thermal = thermalStatusName(context)
        )
    }
}
