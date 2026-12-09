package com.amazingfish.prizeclaw3d.tracking

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.SystemClock
import android.util.Log
import androidx.lifecycle.LifecycleOwner
import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.DeviceInfo
import com.amazingfish.prizeclaw3d.telemetry.DeviceInfoCollector
import com.amazingfish.prizeclaw3d.telemetry.OpticalTelemetry
import com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry
import java.io.File

/**
 * Coordinates 200Hz+ raw `TYPE_GYROSCOPE` OOSM sampling (with `TYPE_GAME_ROTATION_VECTOR`
 * fallback), decoupled CameraX/Camera2 + MediaPipe front-camera cranial tracking,
 * anisotropic ray/inverse-depth Kalman fusion, telemetry, and 15-second trace recording.
 */
class HeadTrackerController(
    context: Context,
    val rawGyroBuffer: RawGyroRingBuffer = RawGyroRingBuffer(capacity = RawGyroRingBuffer.DEFAULT_CAPACITY),
    val fusion: HeadPoseFusion = HeadPoseFusion(rawGyroBuffer = rawGyroBuffer),
    val telemetry: OpticalTelemetry = OpticalTelemetry(),
    val traceRecorder: TrackingTraceRecorder = TrackingTraceRecorder(durationSeconds = 15.0f)
) : SensorEventListener {

    companion object {
        private const val TAG = "HeadTrackerController"
        private const val FALLBACK_GYRO_PERIOD_US = 5_000 // 200Hz cap fallback if FASTEST denied
    }

    private val appContext = context.applicationContext
    private val sensorManager = appContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val rawGyroSensor: Sensor? =
        sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private val gameRotationSensor: Sensor? =
        sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
            ?: sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)

    private val gyroBuffer = GyroRingBuffer(capacity = 128)
    private val rawGyroClockCalibrator = ClockDomainCalibrator()
    private val rotVecClockCalibrator = ClockDomainCalibrator()
    private val cameraTracker = FrontCameraTracker(
        context = appContext,
        fusion = fusion,
        gyroRingBuffer = gyroBuffer,
        rawGyroRingBuffer = rawGyroBuffer,
        telemetry = telemetry,
        traceRecorder = traceRecorder
    )
    private val tmpQuatWxyz = FloatArray(4)
    private var imuRegistered = false

    @Volatile
    private var lastScreenSpec: ScreenPhysicalSpec? = null

    fun start(
        lifecycleOwner: LifecycleOwner,
        screenSpec: ScreenPhysicalSpec,
        cameraPermissionGranted: Boolean
    ) {
        lastScreenSpec = screenSpec
        if (!imuRegistered) {
            rawGyroClockCalibrator.reset()
            rotVecClockCalibrator.reset()

            rawGyroSensor?.let { gyro ->
                try {
                    sensorManager.registerListener(this, gyro, SensorManager.SENSOR_DELAY_FASTEST)
                } catch (se: SecurityException) {
                    // Android 12+ fallback if HIGH_SAMPLING_RATE_SENSORS is restricted.
                    Log.w(TAG, "SENSOR_DELAY_FASTEST rejected; falling back to 200Hz raw gyro", se)
                    sensorManager.registerListener(this, gyro, FALLBACK_GYRO_PERIOD_US)
                }
            }
            gameRotationSensor?.let { rot ->
                sensorManager.registerListener(this, rot, SensorManager.SENSOR_DELAY_GAME)
            }
            imuRegistered = true
        }
        if (cameraPermissionGranted) {
            cameraTracker.start(lifecycleOwner, screenSpec)
        }
    }

    fun stop() {
        if (traceRecorder.isRecording()) {
            traceRecorder.stopAndFlushAsync()
        }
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

    fun preferredDelegate(): FrontCameraTracker.PreferredDelegate = cameraTracker.preferredDelegate()

    fun setPreferredDelegate(pref: FrontCameraTracker.PreferredDelegate) {
        cameraTracker.setPreferredDelegate(pref)
    }

    fun vioSelfCalSnapshot(): VioCameraSelfCalibrator.Snapshot = cameraTracker.vioSelfCalSnapshot()

    fun lastRawSolvedDepthMeters(): Float = cameraTracker.lastRawSolvedDepthMeters

    fun lastDepthClamped(): Boolean = cameraTracker.lastDepthClamped

    fun startTraceRecording(
        targetFile: File,
        onComplete: (TrackingTraceRecorder.FinishSummary?, Throwable?) -> Unit
    ): Boolean {
        return traceRecorder.start(
            nowBootNanos = SystemClock.elapsedRealtimeNanos(),
            targetFile = targetFile,
            initialMeta = null,
            onComplete = onComplete,
            headerProvider = { deviceInfo()?.toHeaderJson() },
            summaryProvider = {
                val now = SystemClock.elapsedRealtimeNanos()
                QualityTelemetry.encodeSummary(telemetry.quality.snapshot(now), telemetry.snapshot(now))
            }
        )
    }

    /** Device / display / camera facts for the trace header and HUD (null before the first start()). */
    fun deviceInfo(): DeviceInfo? {
        val spec = lastScreenSpec ?: return null
        return DeviceInfoCollector.collect(appContext, spec, cameraTracker.runtimeInfo())
    }

    fun stopTraceRecording() {
        traceRecorder.stopAndFlushAsync()
    }

    /**
     * @param photonLeadNanos expected time from [renderTimestampNanos] until this frame is lit on
     *   the panel (Issue #7 photon-time prediction). 0 keeps the legacy "predict to now" behaviour.
     */
    fun sampleEyeForRender(
        renderTimestampNanos: Long,
        photonLeadNanos: Long = 0L,
        recordToTrace: Boolean = true
    ): HeadPoseFusion.FusedEyeState {
        val fused = fusion.sampleForRender(renderTimestampNanos, gyroBuffer.latest(), photonLeadNanos)
        telemetry.recordRenderFrame(renderTimestampNanos, fused)
        if (recordToTrace && traceRecorder.isRecording()) {
            traceRecorder.recordRender(renderTimestampNanos, fused.eyeScreenMeters, fused.state.name)
        }
        return fused
    }

    fun recordRenderedOpticalFrame(
        renderTimestampNanos: Long,
        eyeScreenMeters: Vec3,
        stateName: String,
        benchMode: Boolean,
        eyeMode: String,
        viewportWidthPx: Int,
        viewportHeightPx: Int,
        projDiag: FloatArray?
    ) {
        if (traceRecorder.isRecording()) {
            traceRecorder.recordRender(
                renderBootNanos = renderTimestampNanos,
                eyeScreenMeters = eyeScreenMeters,
                stateName = stateName,
                benchMode = benchMode,
                eyeMode = eyeMode,
                viewportWidthPx = viewportWidthPx,
                viewportHeightPx = viewportHeightPx,
                projDiag = projDiag
            )
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
        val arrivalBootNanos = SystemClock.elapsedRealtimeNanos()
        val arrivalMonoNanos = System.nanoTime()
        when (event.sensor.type) {
            Sensor.TYPE_GYROSCOPE -> {
                val bootNanos = rawGyroClockCalibrator.mapHardwareTimestampToBootNanos(
                    hwTimestampNanos = event.timestamp,
                    arrivalBootNanos = arrivalBootNanos,
                    arrivalMonoNanos = arrivalMonoNanos
                )
                val wx = event.values[0]
                val wy = event.values[1]
                val wz = event.values[2]
                rawGyroBuffer.push(bootNanos, wx, wy, wz)
                if (traceRecorder.isRecording()) {
                    traceRecorder.recordGyro(bootNanos, event.timestamp, wx, wy, wz)
                }
            }
            Sensor.TYPE_GAME_ROTATION_VECTOR, Sensor.TYPE_ROTATION_VECTOR -> {
                SensorManager.getQuaternionFromVector(tmpQuatWxyz, event.values)
                val q = Quat(
                    x = tmpQuatWxyz[1],
                    y = tmpQuatWxyz[2],
                    z = tmpQuatWxyz[3],
                    w = tmpQuatWxyz[0]
                )
                val bootNanos = rotVecClockCalibrator.mapHardwareTimestampToBootNanos(
                    hwTimestampNanos = event.timestamp,
                    arrivalBootNanos = arrivalBootNanos,
                    arrivalMonoNanos = arrivalMonoNanos
                )
                gyroBuffer.push(bootNanos, q)
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // No-op
    }
}
