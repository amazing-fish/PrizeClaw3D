package com.amazingfish.prizeclaw3d.tracking

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import androidx.lifecycle.LifecycleOwner
import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.OpticalTelemetry

/**
 * Coordinates TYPE_GAME_ROTATION_VECTOR IMU sampling, decoupled CameraX + MediaPipe
 * front-camera tracking, quasi-inertial 1-Euro fusion, and telemetry recording.
 */
class HeadTrackerController(
    context: Context,
    val fusion: HeadPoseFusion = HeadPoseFusion(),
    val telemetry: OpticalTelemetry = OpticalTelemetry()
) : SensorEventListener {

    private val appContext = context.applicationContext
    private val sensorManager = appContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val gameRotationSensor: Sensor? =
        sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
            ?: sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)

    private val gyroBuffer = GyroRingBuffer(capacity = 128)
    private val cameraTracker = FrontCameraTracker(appContext, fusion, gyroBuffer, telemetry)
    private val tmpQuatWxyz = FloatArray(4)
    private var imuRegistered = false

    fun start(
        lifecycleOwner: LifecycleOwner,
        screenSpec: ScreenPhysicalSpec,
        cameraPermissionGranted: Boolean
    ) {
        if (!imuRegistered && gameRotationSensor != null) {
            sensorManager.registerListener(
                this,
                gameRotationSensor,
                SensorManager.SENSOR_DELAY_GAME
            )
            imuRegistered = true
        }
        if (cameraPermissionGranted) {
            cameraTracker.start(lifecycleOwner, screenSpec)
        }
    }

    fun stop() {
        cameraTracker.stop()
        if (imuRegistered) {
            sensorManager.unregisterListener(this)
            imuRegistered = false
        }
    }

    fun setCameraOffsetMeters(offsetMeters: Vec3) {
        cameraTracker.setCameraOffsetMeters(offsetMeters)
    }

    fun setMirrorHorizontalX(mirror: Boolean) {
        cameraTracker.mirrorHorizontalX = mirror
    }

    fun sampleEyeForRender(renderTimestampNanos: Long): HeadPoseFusion.FusedEyeState {
        val fused = fusion.sampleForRender(renderTimestampNanos, gyroBuffer.latest())
        telemetry.recordRenderFrame(renderTimestampNanos, fused)
        return fused
    }

    override fun onSensorChanged(event: SensorEvent) {
        val type = event.sensor.type
        if (type == Sensor.TYPE_GAME_ROTATION_VECTOR || type == Sensor.TYPE_ROTATION_VECTOR) {
            SensorManager.getQuaternionFromVector(tmpQuatWxyz, event.values)
            // Android getQuaternionFromVector outputs [w, x, y, z].
            val q = Quat(
                x = tmpQuatWxyz[1],
                y = tmpQuatWxyz[2],
                z = tmpQuatWxyz[3],
                w = tmpQuatWxyz[0]
            )
            // Always use elapsedRealtimeNanos() so IMU, CameraX, and Choreographer share
            // the exact same clock domain even on Xiaomi/Qualcomm ROMs where Sensor/Camera
            // hardware timestamps use CLOCK_MONOTONIC instead of CLOCK_BOOTTIME.
            gyroBuffer.push(android.os.SystemClock.elapsedRealtimeNanos(), q)
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // No-op
    }
}
