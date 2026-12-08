package com.amazingfish.prizeclaw3d.tracking

import android.content.Context
import java.util.Locale

data class PersistedVioCalibration(
    val kf: Float,
    val lagOffsetMs: Float,
    val updatedEpochMs: Long
)

interface VioCalibrationStore {
    fun load(hardwareKey: String): PersistedVioCalibration?
    fun save(hardwareKey: String, value: PersistedVioCalibration)
}

object VioCalibrationKey {
    internal const val MIN_KF = 0.75f
    internal const val MAX_KF = 1.55f
    internal const val MIN_LAG_MS = -50.0f
    internal const val MAX_LAG_MS = 20.0f

    fun isValid(value: PersistedVioCalibration): Boolean {
        return value.kf.isFinite() &&
            value.kf in MIN_KF..MAX_KF &&
            value.lagOffsetMs.isFinite() &&
            value.lagOffsetMs in MIN_LAG_MS..MAX_LAG_MS
    }

    fun fromProfile(
        cameraId: String,
        activeArrayWidth: Int,
        activeArrayHeight: Int,
        focalLengthMm: Float,
        sensorWidthMm: Float,
        sensorHeightMm: Float,
        calibratedFromLensIntrinsic: Boolean
    ): String {
        val flStr = if (focalLengthMm.isFinite()) String.format(Locale.US, "%.3f", focalLengthMm) else "nan"
        val swStr = if (sensorWidthMm.isFinite()) String.format(Locale.US, "%.3f", sensorWidthMm) else "nan"
        val shStr = if (sensorHeightMm.isFinite()) String.format(Locale.US, "%.3f", sensorHeightMm) else "nan"
        val calBit = if (calibratedFromLensIntrinsic) 1 else 0
        return "v2|id=$cameraId|act=${activeArrayWidth}x${activeArrayHeight}|fl=$flStr|phys=${swStr}x${shStr}|cal=$calBit"
    }

    fun fromProfile(profile: AndroidDeviceCalibration.FrontCameraHardwareProfile): String {
        val k = profile.lensIntrinsic5
        val hasCal = k != null && k.size >= 4 && k[0] > 10f && k[1] > 10f
        return fromProfile(
            cameraId = profile.cameraId,
            activeArrayWidth = profile.activeArrayWidth,
            activeArrayHeight = profile.activeArrayHeight,
            focalLengthMm = profile.focalLengthMm,
            sensorWidthMm = profile.sensorWidthMm,
            sensorHeightMm = profile.sensorHeightMm,
            calibratedFromLensIntrinsic = hasCal
        )
    }
}

class InMemoryVioCalibrationStore : VioCalibrationStore {
    private val map = HashMap<String, PersistedVioCalibration>()

    @Synchronized
    override fun load(hardwareKey: String): PersistedVioCalibration? {
        val raw = map[hardwareKey] ?: return null
        return raw.takeIf { VioCalibrationKey.isValid(it) }
    }

    @Synchronized
    override fun save(hardwareKey: String, value: PersistedVioCalibration) {
        if (!VioCalibrationKey.isValid(value)) return
        map[hardwareKey] = value
    }
}

class SharedPreferencesVioCalibrationStore(context: Context) : VioCalibrationStore {
    companion object {
        // v2 schema invalidates any pre-v1.1.1 entries that could have been drifted by combined head+phone gameplay.
        private const val PREFS_NAME = "prizeclaw_vio_cal_v2"
        private const val SUFFIX_KF = "__kf"
        private const val SUFFIX_LAG = "__lag"
        private const val SUFFIX_TS = "__ts"
    }

    private val prefs = context.applicationContext.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)

    override fun load(hardwareKey: String): PersistedVioCalibration? {
        val kfKey = hardwareKey + SUFFIX_KF
        val lagKey = hardwareKey + SUFFIX_LAG
        if (!prefs.contains(kfKey) || !prefs.contains(lagKey)) return null
        val kf = prefs.getFloat(kfKey, Float.NaN)
        val lag = prefs.getFloat(lagKey, Float.NaN)
        val ts = prefs.getLong(hardwareKey + SUFFIX_TS, 0L)
        val candidate = PersistedVioCalibration(kf = kf, lagOffsetMs = lag, updatedEpochMs = ts)
        return candidate.takeIf { VioCalibrationKey.isValid(it) }
    }

    override fun save(hardwareKey: String, value: PersistedVioCalibration) {
        if (!VioCalibrationKey.isValid(value)) return
        prefs.edit()
            .putFloat(hardwareKey + SUFFIX_KF, value.kf)
            .putFloat(hardwareKey + SUFFIX_LAG, value.lagOffsetMs)
            .putLong(hardwareKey + SUFFIX_TS, value.updatedEpochMs)
            .apply()
    }
}
