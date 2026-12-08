package com.amazingfish.prizeclaw3d.tracking

import android.content.Context
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.os.Build
import android.util.DisplayMetrics
import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Physical display dimensions in SI meters for zero-parallax window calibration.
 */
data class ScreenPhysicalSpec(
    val widthPx: Int,
    val heightPx: Int,
    val xdpi: Float,
    val ydpi: Float,
    val widthMeters: Double,
    val heightMeters: Double,
    val usedFallbackDpi: Boolean
)

/**
 * Pinhole camera intrinsics expressed in the UPRIGHT portrait analysis image pixel frame.
 */
data class CameraIntrinsics(
    val fx: Float,
    val fy: Float,
    val cx: Float,
    val cy: Float,
    val imageWidthPx: Int,
    val imageHeightPx: Int,
    val calibratedFromLensIntrinsic: Boolean
)

/**
 * Active sensor crop rectangle in active-array coordinates (`CaptureResult.SCALER_CROP_REGION`).
 */
data class SensorCropRect(
    val left: Int,
    val top: Int,
    val right: Int,
    val bottom: Int
) {
    fun width(): Int = right - left
    fun height(): Int = bottom - top
    fun toCompactString(): String = "[$left,$top,$right,$bottom]"
}

/**
 * Pure calibration math helpers (Android-framework free for deterministic JVM unit testing).
 */
object DeviceCalibrationMath {
    private const val METERS_PER_INCH = 0.0254

    /**
     * Converts pixel dimensions and DPI into physical screen meters, guarding against
     * broken OEM xdpi/ydpi metadata that deviates wildly from densityDpi.
     */
    fun computeScreenPhysicalSpec(
        widthPx: Int,
        heightPx: Int,
        rawXdpi: Float,
        rawYdpi: Float,
        densityDpi: Int,
        overrideWidthMm: Float? = null
    ): ScreenPhysicalSpec {
        require(widthPx > 0 && heightPx > 0) { "Screen pixel size must be positive" }

        if (overrideWidthMm != null && overrideWidthMm > 20f && overrideWidthMm < 400f) {
            val wM = overrideWidthMm / 1000.0
            val hM = wM * (heightPx.toDouble() / widthPx.toDouble())
            val effDpi = (widthPx / (wM / METERS_PER_INCH)).toFloat()
            return ScreenPhysicalSpec(
                widthPx = widthPx,
                heightPx = heightPx,
                xdpi = effDpi,
                ydpi = effDpi,
                widthMeters = wM,
                heightMeters = hM,
                usedFallbackDpi = false
            )
        }

        val fallbackDpi = densityDpi.coerceIn(120, 800).toFloat()
        val xValid = rawXdpi in 100f..1000f && abs(rawXdpi - fallbackDpi) / fallbackDpi <= 0.35f
        val yValid = rawYdpi in 100f..1000f && abs(rawYdpi - fallbackDpi) / fallbackDpi <= 0.35f
        var xdpi = if (xValid) rawXdpi else fallbackDpi
        var ydpi = if (yValid) rawYdpi else fallbackDpi

        // Modern smartphone OLED/LCD panels have square physical pixels; slight OEM EDID/panel
        // xdpi/ydpi asymmetry (e.g., 478 vs 463 on SGT-AL10) causes ~3.2% vertical squash in
        // PHYSICAL_WINDOW unless normalized to geometric-mean isotropic DPI.
        if (xValid && yValid) {
            val maxDpi = maxOf(xdpi, ydpi)
            if (maxDpi > 0f && abs(xdpi - ydpi) / maxDpi <= 0.12f) {
                val isoDpi = sqrt(xdpi * ydpi)
                xdpi = isoDpi
                ydpi = isoDpi
            }
        }

        val widthMeters = (widthPx.toDouble() / xdpi.toDouble()) * METERS_PER_INCH
        val heightMeters = (heightPx.toDouble() / ydpi.toDouble()) * METERS_PER_INCH

        return ScreenPhysicalSpec(
            widthPx = widthPx,
            heightPx = heightPx,
            xdpi = xdpi,
            ydpi = ydpi,
            widthMeters = widthMeters,
            heightMeters = heightMeters,
            usedFallbackDpi = !(xValid && yValid)
        )
    }

    /**
     * Maps sensor active-array intrinsics through Camera2 `SCALER_CROP_REGION` / `CONTROL_ZOOM_RATIO`,
     * stream aspect center-crop, downscale to the sensor-native buffer size
     * (`bufferWidthPx x bufferHeightPx`), and clockwise rotation (`rotationDegrees`: 0, 90, 180, 270)
     * into the upright portrait analysis image frame.
     */
    fun mapSensorIntrinsicsToAnalysisImage(
        activeArrayWidth: Int,
        activeArrayHeight: Int,
        lensIntrinsic5: FloatArray?,
        focalLengthMm: Float,
        sensorWidthMm: Float,
        sensorHeightMm: Float,
        bufferWidthPx: Int,
        bufferHeightPx: Int,
        rotationDegrees: Int,
        cropRegion: SensorCropRect? = null,
        zoomRatio: Float = 1.0f
    ): CameraIntrinsics {
        require(activeArrayWidth > 0 && activeArrayHeight > 0)
        require(bufferWidthPx > 0 && bufferHeightPx > 0)

        val useCalibrated = lensIntrinsic5 != null &&
            lensIntrinsic5.size >= 4 &&
            lensIntrinsic5[0] > 10f &&
            lensIntrinsic5[1] > 10f

        val fxSensor: Float
        val fySensor: Float
        val cxSensor: Float
        val cySensor: Float

        if (useCalibrated) {
            val k = lensIntrinsic5!!
            fxSensor = k[0]
            fySensor = k[1]
            cxSensor = k[2]
            cySensor = k[3]
        } else {
            val safeSw = sensorWidthMm.coerceAtLeast(0.5f)
            val safeSh = sensorHeightMm.coerceAtLeast(0.5f)
            val safeFocal = focalLengthMm.coerceAtLeast(0.5f)
            val pitchX = safeSw / activeArrayWidth.toFloat()
            val pitchY = safeSh / activeArrayHeight.toFloat()
            // Guard broken OEM physical-size aspect metadata (Issue #16): CMOS pixels are square,
            // so when nominal fx/fy diverge > 3%, use geometric mean pixel pitch.
            if (abs(pitchX / pitchY - 1f) > 0.03f) {
                val isoPitchMm = sqrt(pitchX * pitchY)
                fxSensor = safeFocal / isoPitchMm
                fySensor = safeFocal / isoPitchMm
            } else {
                fxSensor = safeFocal / pitchX
                fySensor = safeFocal / pitchY
            }
            cxSensor = activeArrayWidth * 0.5f
            cySensor = activeArrayHeight * 0.5f
        }

        // Apply SCALER_CROP_REGION (if valid sub-rect inside active array) or centered CONTROL_ZOOM_RATIO.
        var winLeft = 0f
        var winTop = 0f
        var winW = activeArrayWidth.toFloat()
        var winH = activeArrayHeight.toFloat()
        if (cropRegion != null &&
            cropRegion.left >= 0 &&
            cropRegion.top >= 0 &&
            cropRegion.right <= activeArrayWidth &&
            cropRegion.bottom <= activeArrayHeight &&
            cropRegion.width() >= 16 &&
            cropRegion.height() >= 16
        ) {
            winLeft = cropRegion.left.toFloat()
            winTop = cropRegion.top.toFloat()
            winW = cropRegion.width().toFloat()
            winH = cropRegion.height().toFloat()
        } else if (zoomRatio.isFinite() && zoomRatio > 1.01f) {
            val safeZoom = zoomRatio.coerceAtMost(10f)
            winW = activeArrayWidth.toFloat() / safeZoom
            winH = activeArrayHeight.toFloat() / safeZoom
            winLeft = (activeArrayWidth - winW) * 0.5f
            winTop = (activeArrayHeight - winH) * 0.5f
        }

        // Camera2 center-crops the active/cropped window to match the stream aspect ratio before scaling.
        val winAspect = winW / winH
        val bufAspect = bufferWidthPx.toFloat() / bufferHeightPx.toFloat()

        val croppedW: Float
        val croppedH: Float
        val offsetX: Float
        val offsetY: Float
        if (winAspect > bufAspect) {
            croppedH = winH
            croppedW = croppedH * bufAspect
            offsetX = winLeft + (winW - croppedW) * 0.5f
            offsetY = winTop
        } else {
            croppedW = winW
            croppedH = croppedW / bufAspect
            offsetX = winLeft
            offsetY = winTop + (winH - croppedH) * 0.5f
        }

        val scaleX = bufferWidthPx.toFloat() / croppedW
        val scaleY = bufferHeightPx.toFloat() / croppedH

        val fxBuf = fxSensor * scaleX
        val fyBuf = fySensor * scaleY
        val cxBuf = (cxSensor - offsetX) * scaleX
        val cyBuf = (cySensor - offsetY) * scaleY

        // Apply clockwise image rotationDegrees into the upright analysis bitmap coordinates.
        val normRot = ((rotationDegrees % 360) + 360) % 360
        return when (normRot) {
            90 -> CameraIntrinsics(
                fx = fyBuf,
                fy = fxBuf,
                cx = bufferHeightPx - cyBuf,
                cy = cxBuf,
                imageWidthPx = bufferHeightPx,
                imageHeightPx = bufferWidthPx,
                calibratedFromLensIntrinsic = useCalibrated
            )
            180 -> CameraIntrinsics(
                fx = fxBuf,
                fy = fyBuf,
                cx = bufferWidthPx - cxBuf,
                cy = bufferHeightPx - cyBuf,
                imageWidthPx = bufferWidthPx,
                imageHeightPx = bufferHeightPx,
                calibratedFromLensIntrinsic = useCalibrated
            )
            270 -> CameraIntrinsics(
                fx = fyBuf,
                fy = fxBuf,
                cx = cyBuf,
                cy = bufferWidthPx - cxBuf,
                imageWidthPx = bufferHeightPx,
                imageHeightPx = bufferWidthPx,
                calibratedFromLensIntrinsic = useCalibrated
            )
            else -> CameraIntrinsics(
                fx = fxBuf,
                fy = fyBuf,
                cx = cxBuf,
                cy = cyBuf,
                imageWidthPx = bufferWidthPx,
                imageHeightPx = bufferHeightPx,
                calibratedFromLensIntrinsic = useCalibrated
            )
        }
    }

    /**
     * Scales upright camera intrinsics proportionally to a downscaled/resized bitmap while keeping
     * normalized principal point and field of view invariant.
     */
    fun scaleIntrinsics(
        src: CameraIntrinsics,
        newWidthPx: Int,
        newHeightPx: Int
    ): CameraIntrinsics {
        require(newWidthPx > 0 && newHeightPx > 0) { "Target dimensions must be positive" }
        if (src.imageWidthPx == newWidthPx && src.imageHeightPx == newHeightPx) return src
        val sx = newWidthPx.toFloat() / src.imageWidthPx.coerceAtLeast(1).toFloat()
        val sy = newHeightPx.toFloat() / src.imageHeightPx.coerceAtLeast(1).toFloat()
        return src.copy(
            fx = src.fx * sx,
            fy = src.fy * sy,
            cx = src.cx * sx,
            cy = src.cy * sy,
            imageWidthPx = newWidthPx,
            imageHeightPx = newHeightPx
        )
    }

    /**
     * Default physical offset of a portrait smartphone front camera relative to screen center.
     * Punch-hole / notch cameras sit near the top bezel (~46.5% of screen height above center).
     */
    fun defaultFrontCameraOffsetMeters(screenHeightMeters: Double): Vec3 {
        return Vec3(0f, (screenHeightMeters * 0.465).toFloat(), 0f)
    }
}

/**
 * Android Camera2 & DisplayMetrics calibration reader.
 */
object AndroidDeviceCalibration {

    data class FrontCameraHardwareProfile(
        val cameraId: String,
        val activeArrayWidth: Int,
        val activeArrayHeight: Int,
        val lensIntrinsic5: FloatArray?,
        val focalLengthMm: Float,
        val sensorWidthMm: Float,
        val sensorHeightMm: Float,
        val cameraOffsetFromScreenCenterMeters: Vec3,
        /** True if [cameraOffsetFromScreenCenterMeters] came from LENS_POSE_TRANSLATION (else bezel fallback). */
        val cameraOffsetFromLensPose: Boolean = false,
        /** CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES formatted as "[lo,hi]" strings. */
        val aeTargetFpsRanges: List<String> = emptyList(),
        val zoomRatioRange: String = "n/a",
        val timestampSource: String = "n/a"
    )

    fun readScreenSpec(
        context: Context,
        surfaceWidthPx: Int,
        surfaceHeightPx: Int,
        overrideWidthMm: Float? = null
    ): ScreenPhysicalSpec {
        val dm: DisplayMetrics = context.resources.displayMetrics
        val wPx = if (surfaceWidthPx > 0) surfaceWidthPx else dm.widthPixels
        val hPx = if (surfaceHeightPx > 0) surfaceHeightPx else dm.heightPixels
        return DeviceCalibrationMath.computeScreenPhysicalSpec(
            widthPx = wPx,
            heightPx = hPx,
            rawXdpi = dm.xdpi,
            rawYdpi = dm.ydpi,
            densityDpi = dm.densityDpi,
            overrideWidthMm = overrideWidthMm
        )
    }

    fun readFrontCameraProfile(
        context: Context,
        screenSpec: ScreenPhysicalSpec
    ): FrontCameraHardwareProfile? {
        val manager = context.getSystemService(Context.CAMERA_SERVICE) as? CameraManager ?: return null
        val frontId = manager.cameraIdList.firstOrNull { id ->
            val chars = manager.getCameraCharacteristics(id)
            chars.get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_FRONT
        } ?: return null

        val chars = manager.getCameraCharacteristics(frontId)
        val activeRect = chars.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)
        val activeW = activeRect?.width() ?: 1920
        val activeH = activeRect?.height() ?: 1440
        val lensIntrinsic = chars.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
        val focalLengths = chars.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)
        val focalMm = focalLengths?.firstOrNull() ?: 2.8f
        val sensorSize = chars.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
        val sensorW = sensorSize?.width ?: 4.0f
        val sensorH = sensorSize?.height ?: 3.0f

        var camOffset = DeviceCalibrationMath.defaultFrontCameraOffsetMeters(screenSpec.heightMeters)
        var offsetFromLensPose = false
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.P) {
            val poseTrans = chars.get(CameraCharacteristics.LENS_POSE_TRANSLATION)
            // Only accept LENS_POSE_TRANSLATION if non-zero and physically plausible (< 20cm).
            if (poseTrans != null && poseTrans.size >= 3) {
                val tx = poseTrans[0]
                val ty = poseTrans[1]
                val tz = poseTrans[2]
                val normSq = tx * tx + ty * ty + tz * tz
                if (normSq > 1e-5f && normSq < 0.04f) {
                    camOffset = Vec3(tx, ty, tz)
                    offsetFromLensPose = true
                }
            }
        }
        val aeRanges = chars.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES)
            ?.map { "[${it.lower},${it.upper}]" }
            ?: emptyList()
        val zoomRangeStr = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            chars.get(CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE)
                ?.let { "[${it.lower},${it.upper}]" }
                ?: "n/a"
        } else {
            "n/a"
        }
        val tsSourceStr = when (chars.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE)) {
            CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_UNKNOWN -> "UNKNOWN"
            CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME -> "REALTIME"
            else -> "OTHER"
        }

        return FrontCameraHardwareProfile(
            cameraId = frontId,
            activeArrayWidth = activeW,
            activeArrayHeight = activeH,
            lensIntrinsic5 = lensIntrinsic,
            focalLengthMm = focalMm,
            sensorWidthMm = sensorW,
            sensorHeightMm = sensorH,
            cameraOffsetFromScreenCenterMeters = camOffset,
            cameraOffsetFromLensPose = offsetFromLensPose,
            aeTargetFpsRanges = aeRanges,
            zoomRatioRange = zoomRangeStr,
            timestampSource = tsSourceStr
        )
    }
}
