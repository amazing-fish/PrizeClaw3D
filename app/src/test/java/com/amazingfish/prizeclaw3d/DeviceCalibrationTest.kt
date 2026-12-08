package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.tracking.DeviceCalibrationMath
import com.amazingfish.prizeclaw3d.tracking.SensorCropRect
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class DeviceCalibrationTest {

    @Test
    fun screenPhysicalSpecConvertsDpiToMetersAndGuardsBrokenOemMetadata() {
        // Typical 6.5" 1080x2400 phone at ~405 DPI -> ~67.7mm x 150.5mm
        val valid = DeviceCalibrationMath.computeScreenPhysicalSpec(
            widthPx = 1080,
            heightPx = 2400,
            rawXdpi = 405f,
            rawYdpi = 405f,
            densityDpi = 420
        )
        assertFalse(valid.usedFallbackDpi)
        assertEquals(0.06773, valid.widthMeters, 1e-4)
        assertEquals(0.15052, valid.heightMeters, 1e-4)

        // Broken ROM reporting xdpi = 160 on a 440 densityDpi display -> triggers fallback
        val fallback = DeviceCalibrationMath.computeScreenPhysicalSpec(
            widthPx = 1080,
            heightPx = 2400,
            rawXdpi = 160f,
            rawYdpi = 160f,
            densityDpi = 440
        )
        assertTrue(fallback.usedFallbackDpi)
        assertEquals(440f, fallback.xdpi, 1e-3f)
    }

    @Test
    fun sensorIntrinsicsMapCorrectlyThroughCropScaleAnd270Rotation() {
        // 4:3 active sensor 3264x2448 -> 640x480 stream -> 270 deg portrait -> 480x640 upright
        val intrinsics = DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
            activeArrayWidth = 3264,
            activeArrayHeight = 2448,
            lensIntrinsic5 = floatArrayOf(2611.2f, 2611.2f, 1632f, 1224f, 0f),
            focalLengthMm = 3.2f,
            sensorWidthMm = 4.0f,
            sensorHeightMm = 3.0f,
            bufferWidthPx = 640,
            bufferHeightPx = 480,
            rotationDegrees = 270
        )

        assertTrue(intrinsics.calibratedFromLensIntrinsic)
        assertEquals(480, intrinsics.imageWidthPx)
        assertEquals(640, intrinsics.imageHeightPx)
        // Scale = 640 / 3264 = 0.19607843 -> f_buf = 2611.2 * 640 / 3264 = 512.0
        assertEquals(512.0f, intrinsics.fx, 1e-2f)
        assertEquals(512.0f, intrinsics.fy, 1e-2f)
        assertEquals(240.0f, intrinsics.cx, 1e-2f)
        assertEquals(320.0f, intrinsics.cy, 1e-2f)
    }

    @Test
    fun fallbackFocalLengthMatchesCalibratedIntrinsicsWhenActiveAspectDiffers() {
        // 16:9 sensor 3840x2160 cropped to 4:3 buffer 640x480 (croppedW = 2880, scale = 480/2160 = 2/9)
        val intr = DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
            activeArrayWidth = 3840,
            activeArrayHeight = 2160,
            lensIntrinsic5 = null,
            focalLengthMm = 3.0f,
            sensorWidthMm = 4.8f,
            sensorHeightMm = 2.7f,
            bufferWidthPx = 640,
            bufferHeightPx = 480,
            rotationDegrees = 90
        )
        assertFalse(intr.calibratedFromLensIntrinsic)
        assertEquals(480, intr.imageWidthPx)
        assertEquals(640, intr.imageHeightPx)
        // f_sensor = 3.0 * (2160 / 2.7) = 2400 px; scale = 480 / 2160 = 0.22222 -> 533.33 px
        assertEquals(533.33f, intr.fx, 0.2f)
        assertEquals(533.33f, intr.fy, 0.2f)
    }

    @Test
    fun scaleIntrinsicsPreservesNormalizedPrincipalPointAndFov() {
        val full = DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
            activeArrayWidth = 3264,
            activeArrayHeight = 2448,
            lensIntrinsic5 = floatArrayOf(2611.2f, 2611.2f, 1650f, 1200f, 0f),
            focalLengthMm = 3.2f,
            sensorWidthMm = 4.0f,
            sensorHeightMm = 3.0f,
            bufferWidthPx = 960,
            bufferHeightPx = 720,
            rotationDegrees = 270
        )
        // Downscaling 720x960 upright to 360x480 must keep cx/W, cy/H, fx/W, fy/H invariant.
        val scaled = DeviceCalibrationMath.scaleIntrinsics(full, 360, 480)
        assertEquals(360, scaled.imageWidthPx)
        assertEquals(480, scaled.imageHeightPx)
        assertEquals(full.fx * 0.5f, scaled.fx, 1e-4f)
        assertEquals(full.fy * 0.5f, scaled.fy, 1e-4f)
        assertEquals(full.cx / full.imageWidthPx, scaled.cx / scaled.imageWidthPx, 1e-5f)
        assertEquals(full.cy / full.imageHeightPx, scaled.cy / scaled.imageHeightPx, 1e-5f)
        assertEquals(full.fx / full.imageWidthPx, scaled.fx / scaled.imageWidthPx, 1e-5f)
        assertEquals(full.fy / full.imageHeightPx, scaled.fy / scaled.imageHeightPx, 1e-5f)
        assertEquals(full.calibratedFromLensIntrinsic, scaled.calibratedFromLensIntrinsic)
    }

    @Test
    fun cropRegionScalesFocalLengthProportionally() {
        val uncropped = DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
            activeArrayWidth = 1920,
            activeArrayHeight = 1440,
            lensIntrinsic5 = floatArrayOf(1500f, 1500f, 960f, 720f, 0f),
            focalLengthMm = 2.8f,
            sensorWidthMm = 4.0f,
            sensorHeightMm = 3.0f,
            bufferWidthPx = 640,
            bufferHeightPx = 480,
            rotationDegrees = 270
        )
        // Centered 1.33x SCALER_CROP_REGION on 1920x1440 active array -> ~1444x1083.
        val cropW = (1920.0 / 1.33).toInt()
        val cropH = (1440.0 / 1.33).toInt()
        val left = (1920 - cropW) / 2
        val top = (1440 - cropH) / 2
        val cropped = DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
            activeArrayWidth = 1920,
            activeArrayHeight = 1440,
            lensIntrinsic5 = floatArrayOf(1500f, 1500f, 960f, 720f, 0f),
            focalLengthMm = 2.8f,
            sensorWidthMm = 4.0f,
            sensorHeightMm = 3.0f,
            bufferWidthPx = 640,
            bufferHeightPx = 480,
            rotationDegrees = 270,
            cropRegion = SensorCropRect(left, top, left + cropW, top + cropH)
        )
        assertEquals(uncropped.fx * 1.33f, cropped.fx, 1.5f)
        assertEquals(uncropped.fy * 1.33f, cropped.fy, 1.5f)
        assertEquals(240f, cropped.cx, 1.0f)
        assertEquals(320f, cropped.cy, 1.0f)
    }

    @Test
    fun uncalibratedNonSquarePhysicalSizeNormalizesToSquarePixels() {
        // Reproduces OEM metadata where sensorWidthMm/sensorHeightMm disagrees by 10% with 4:3 active array.
        val intr = DeviceCalibrationMath.mapSensorIntrinsicsToAnalysisImage(
            activeArrayWidth = 3264,
            activeArrayHeight = 2448,
            lensIntrinsic5 = null,
            focalLengthMm = 2.8f,
            sensorWidthMm = 3.60f,
            sensorHeightMm = 2.97f,
            bufferWidthPx = 640,
            bufferHeightPx = 480,
            rotationDegrees = 270
        )
        assertFalse(intr.calibratedFromLensIntrinsic)
        assertEquals(intr.fx, intr.fy, 0.05f)
    }
}
