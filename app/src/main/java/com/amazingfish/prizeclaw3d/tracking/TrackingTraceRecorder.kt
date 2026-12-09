package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.util.Locale
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Lightweight, zero-external-dependency JSONL trace format and 15-second in-memory capture
 * recorder for falsifiable offline regression testing of visual-inertial head tracking.
 *
 * Captures:
 *  - Device / display / camera / delegate facts (`header`, first line; telemetry v2)
 *  - Device/camera calibration metadata (`meta`)
 *  - High-rate 200Hz+ raw gyroscope angular velocity samples (`gyro`)
 *  - Front-camera landmark frames + hardware exposure midpoint timestamps (`cam`)
 *  - 60fps rendered eye poses (`render`)
 *  - Per-frame quality telemetry (`tel`) and an end-of-trace quality `summary` (telemetry v2)
 *
 * Buffering in memory (~0.4 MB for 15 seconds) avoids disk I/O jitter during capture;
 * the JSONL file is flushed once on a background thread when the 15s window completes.
 */
object TrackingTraceCodec {

    data class TraceMeta(
        val version: String,
        val screenWidthMeters: Double,
        val screenHeightMeters: Double,
        val intrinsics: CameraIntrinsics,
        val cameraOffsetMeters: Vec3,
        val imageHorizontallyMirrored: Boolean
    )

    sealed class TraceEvent {
        abstract val timestampBootNanos: Long

        data class GyroEvent(
            override val timestampBootNanos: Long,
            val hwTimestampNanos: Long,
            val wx: Float,
            val wy: Float,
            val wz: Float
        ) : TraceEvent()

        data class CameraEvent(
            override val timestampBootNanos: Long, // Calibrated exposure midpoint on CLOCK_BOOTTIME
            val arrivalBootNanos: Long,
            val sensorHwTimestampNanos: Long,
            val exposureTimeNanos: Long,
            val observation: FaceObservation?
        ) : TraceEvent()

        data class RenderEvent(
            override val timestampBootNanos: Long,
            val eyeScreenMeters: Vec3,
            val stateName: String,
            val benchMode: Boolean = false,
            val eyeMode: String = "LIVE",
            val viewportWidthPx: Int = 0,
            val viewportHeightPx: Int = 0,
            val projDiag: FloatArray? = null
        ) : TraceEvent()

        /**
         * Raw, pre-Kalman, pre-clamp geometric solver output per camera frame (Issue #55).
         * Lets offline optical-bench audits separate depth clamping, VIO kf drift, and radial
         * distortion directly from the live trace without guessing.
         */
        data class SolveEvent(
            override val timestampBootNanos: Long,
            val rawDepthMeters: Float,
            val clampedDepthMeters: Float,
            val depthClamped: Boolean,
            val eyeScreenMeters: Vec3,
            val vioKf: Float,
            val vioSource: String,
            val faceCalibrated: Boolean,
            val yawDeg: Float,
            val pitchDeg: Float,
            val trackingMode: String,
            val ipdPx: Float
        ) : TraceEvent()
    }

    data class TraceHeader(
        val app: String = "",
        val optics: String = "",
        val model: String = "",
        val surfaceWidthPx: Int = 1320,
        val surfaceHeightPx: Int = 2848,
        val vioKfx: Float = 1.0f,
        val vioKfy: Float = 1.0f,
        val vioLagMs: Float = 0.0f
    )

    data class ParsedTrace(
        val meta: TraceMeta?,
        val events: List<TraceEvent>,
        val header: TraceHeader? = null
    )

    fun encodeMeta(meta: TraceMeta): String {
        val k = meta.intrinsics
        val o = meta.cameraOffsetMeters
        return String.format(
            Locale.US,
            "{\"type\":\"meta\",\"v\":\"%s\",\"sw\":%.6f,\"sh\":%.6f," +
                "\"fx\":%.3f,\"fy\":%.3f,\"cx\":%.3f,\"cy\":%.3f,\"iw\":%d,\"ih\":%d,\"cal\":%d," +
                "\"ox\":%.5f,\"oy\":%.5f,\"oz\":%.5f,\"mir\":%d}",
            meta.version,
            meta.screenWidthMeters,
            meta.screenHeightMeters,
            k.fx, k.fy, k.cx, k.cy, k.imageWidthPx, k.imageHeightPx,
            if (k.calibratedFromLensIntrinsic) 1 else 0,
            o.x, o.y, o.z,
            if (meta.imageHorizontallyMirrored) 1 else 0
        )
    }

    fun encodeGyro(e: TraceEvent.GyroEvent): String {
        return String.format(
            Locale.US,
            "{\"type\":\"gyro\",\"t\":%d,\"hw\":%d,\"wx\":%.6f,\"wy\":%.6f,\"wz\":%.6f}",
            e.timestampBootNanos, e.hwTimestampNanos, e.wx, e.wy, e.wz
        )
    }

    fun encodeCamera(e: TraceEvent.CameraEvent): String {
        val sb = StringBuilder(384)
        sb.append(
            String.format(
                Locale.US,
                "{\"type\":\"cam\",\"t\":%d,\"arr\":%d,\"hw\":%d,\"exp\":%d,\"face\":%d",
                e.timestampBootNanos,
                e.arrivalBootNanos,
                e.sensorHwTimestampNanos,
                e.exposureTimeNanos,
                if (e.observation != null) 1 else 0
            )
        )
        val obs = e.observation
        if (obs != null) {
            appendLm(sb, "li", obs.leftIris)
            appendLm(sb, "ri", obs.rightIris)
            obs.leftIrisDiamPx?.let { sb.append(String.format(Locale.US, ",\"ld\":%.3f", it)) }
            obs.rightIrisDiamPx?.let { sb.append(String.format(Locale.US, ",\"rd\":%.3f", it)) }
            obs.leftOuterCorner?.let { appendLm(sb, "lo", it) }
            obs.leftInnerCorner?.let { appendLm(sb, "ln", it) }
            obs.rightInnerCorner?.let { appendLm(sb, "rn", it) }
            obs.rightOuterCorner?.let { appendLm(sb, "ro", it) }
            obs.nasion?.let { appendLm(sb, "na", it) }
            obs.noseBridge?.let { appendLm(sb, "nb", it) }
            obs.midBridge?.let { appendLm(sb, "mb", it) }
            obs.glabella?.let { appendLm(sb, "gl", it) }
            obs.leftUpperLid?.let { appendLm(sb, "lu", it) }
            obs.leftLowerLid?.let { appendLm(sb, "ll", it) }
            obs.rightUpperLid?.let { appendLm(sb, "ru", it) }
            obs.rightLowerLid?.let { appendLm(sb, "rl", it) }
            val mat = obs.faceTransformColumnMajor4x4
            if (mat != null && mat.size >= 16) {
                sb.append(",\"m\":[")
                for (i in 0 until 16) {
                    if (i > 0) sb.append(',')
                    sb.append(String.format(Locale.US, "%.5f", mat[i]))
                }
                sb.append(']')
            }
        }
        sb.append('}')
        return sb.toString()
    }

    fun encodeRender(e: TraceEvent.RenderEvent): String {
        val sb = StringBuilder(192)
        sb.append(
            String.format(
                Locale.US,
                "{\"type\":\"render\",\"t\":%d,\"x\":%.5f,\"y\":%.5f,\"z\":%.5f,\"st\":\"%s\"",
                e.timestampBootNanos,
                e.eyeScreenMeters.x,
                e.eyeScreenMeters.y,
                e.eyeScreenMeters.z,
                e.stateName
            )
        )
        if (e.benchMode) {
            sb.append(",\"bench\":1")
        }
        if (e.eyeMode != "LIVE") {
            sb.append(",\"mode\":\"").append(e.eyeMode).append('"')
        }
        if (e.viewportWidthPx > 0 && e.viewportHeightPx > 0) {
            sb.append(String.format(Locale.US, ",\"vp\":[%d,%d]", e.viewportWidthPx, e.viewportHeightPx))
        }
        val pd = e.projDiag
        if (pd != null && pd.size >= 4) {
            sb.append(
                String.format(
                    Locale.US,
                    ",\"p\":[%.5f,%.5f,%.5f,%.5f]",
                    pd[0], pd[1], pd[2], pd[3]
                )
            )
        }
        sb.append('}')
        return sb.toString()
    }

    fun encodeSolve(e: TraceEvent.SolveEvent): String {
        return String.format(
            Locale.US,
            "{\"type\":\"solve\",\"t\":%d,\"raw_z\":%.5f,\"z\":%.5f,\"clmp\":%d," +
                "\"ex\":%.5f,\"ey\":%.5f,\"ez\":%.5f,\"kf\":%.4f,\"vsrc\":\"%s\"," +
                "\"fcal\":%d,\"yaw\":%.2f,\"pit\":%.2f,\"mode\":\"%s\",\"ipd_px\":%.2f}",
            e.timestampBootNanos,
            e.rawDepthMeters,
            e.clampedDepthMeters,
            if (e.depthClamped) 1 else 0,
            e.eyeScreenMeters.x,
            e.eyeScreenMeters.y,
            e.eyeScreenMeters.z,
            e.vioKf,
            e.vioSource,
            if (e.faceCalibrated) 1 else 0,
            e.yawDeg,
            e.pitchDeg,
            e.trackingMode,
            e.ipdPx
        )
    }

    private fun appendLm(sb: StringBuilder, key: String, lm: Landmark2D) {
        sb.append(String.format(Locale.US, ",\"%s\":[%.5f,%.5f]", key, lm.u, lm.v))
    }

    /**
     * Parses a JSONL trace produced by [TrackingTraceRecorder] back into typed events for
     * deterministic offline JVM replay.
     */
    fun parseLines(lines: Sequence<String>): ParsedTrace {
        var header: TraceHeader? = null
        var meta: TraceMeta? = null
        val events = ArrayList<TraceEvent>(1024)
        for (rawLine in lines) {
            val line = rawLine.trim()
            if (line.isEmpty() || !line.startsWith("{")) continue
            when (extractString(line, "type")) {
                "header" -> {
                    val surf = extractFloatArray(line, "surf_px", 2)
                    val kfx = extractFloat(line, "vio_kfx") ?: 1.0f
                    header = TraceHeader(
                        app = extractString(line, "app") ?: "",
                        optics = extractString(line, "optics") ?: "",
                        model = extractString(line, "model") ?: "",
                        surfaceWidthPx = surf?.get(0)?.toInt() ?: 1320,
                        surfaceHeightPx = surf?.get(1)?.toInt() ?: 2848,
                        vioKfx = kfx,
                        vioKfy = extractFloat(line, "vio_kfy") ?: kfx,
                        vioLagMs = extractFloat(line, "vio_lag_ms") ?: 0.0f
                    )
                }
                "meta" -> {
                    val intr = CameraIntrinsics(
                        fx = extractFloat(line, "fx") ?: 520f,
                        fy = extractFloat(line, "fy") ?: 520f,
                        cx = extractFloat(line, "cx") ?: 240f,
                        cy = extractFloat(line, "cy") ?: 320f,
                        imageWidthPx = (extractLong(line, "iw") ?: 480L).toInt(),
                        imageHeightPx = (extractLong(line, "ih") ?: 640L).toInt(),
                        calibratedFromLensIntrinsic = (extractLong(line, "cal") ?: 0L) != 0L
                    )
                    meta = TraceMeta(
                        version = extractString(line, "v") ?: "0.5.0",
                        screenWidthMeters = extractDouble(line, "sw") ?: 0.068,
                        screenHeightMeters = extractDouble(line, "sh") ?: 0.150,
                        intrinsics = intr,
                        cameraOffsetMeters = Vec3(
                            extractFloat(line, "ox") ?: 0f,
                            extractFloat(line, "oy") ?: 0f,
                            extractFloat(line, "oz") ?: 0f
                        ),
                        imageHorizontallyMirrored = (extractLong(line, "mir") ?: 0L) != 0L
                    )
                }
                "gyro" -> {
                    events.add(
                        TraceEvent.GyroEvent(
                            timestampBootNanos = extractLong(line, "t") ?: 0L,
                            hwTimestampNanos = extractLong(line, "hw") ?: 0L,
                            wx = extractFloat(line, "wx") ?: 0f,
                            wy = extractFloat(line, "wy") ?: 0f,
                            wz = extractFloat(line, "wz") ?: 0f
                        )
                    )
                }
                "cam" -> {
                    val hasFace = (extractLong(line, "face") ?: 0L) != 0L
                    val obs = if (hasFace) {
                        val li = extractLandmark(line, "li")
                        val ri = extractLandmark(line, "ri")
                        if (li != null && ri != null) {
                            FaceObservation(
                                leftIris = li,
                                rightIris = ri,
                                leftIrisDiamPx = extractFloat(line, "ld"),
                                rightIrisDiamPx = extractFloat(line, "rd"),
                                leftOuterCorner = extractLandmark(line, "lo"),
                                leftInnerCorner = extractLandmark(line, "ln"),
                                rightInnerCorner = extractLandmark(line, "rn"),
                                rightOuterCorner = extractLandmark(line, "ro"),
                                nasion = extractLandmark(line, "na"),
                                noseBridge = extractLandmark(line, "nb"),
                                glabella = extractLandmark(line, "gl"),
                                faceTransformColumnMajor4x4 = extractFloatArray(line, "m", 16),
                                midBridge = extractLandmark(line, "mb"),
                                leftUpperLid = extractLandmark(line, "lu"),
                                leftLowerLid = extractLandmark(line, "ll"),
                                rightUpperLid = extractLandmark(line, "ru"),
                                rightLowerLid = extractLandmark(line, "rl")
                            )
                        } else null
                    } else null
                    events.add(
                        TraceEvent.CameraEvent(
                            timestampBootNanos = extractLong(line, "t") ?: 0L,
                            arrivalBootNanos = extractLong(line, "arr") ?: 0L,
                            sensorHwTimestampNanos = extractLong(line, "hw") ?: 0L,
                            exposureTimeNanos = extractLong(line, "exp") ?: 0L,
                            observation = obs
                        )
                    )
                }
                "render" -> {
                    val vp = extractFloatArray(line, "vp", 2)
                    events.add(
                        TraceEvent.RenderEvent(
                            timestampBootNanos = extractLong(line, "t") ?: 0L,
                            eyeScreenMeters = Vec3(
                                extractFloat(line, "x") ?: 0f,
                                extractFloat(line, "y") ?: 0f,
                                extractFloat(line, "z") ?: 0.45f
                            ),
                            stateName = extractString(line, "st") ?: "TRACKING",
                            benchMode = (extractLong(line, "bench") ?: 0L) != 0L,
                            eyeMode = extractString(line, "mode") ?: "LIVE",
                            viewportWidthPx = vp?.get(0)?.toInt() ?: 0,
                            viewportHeightPx = vp?.get(1)?.toInt() ?: 0,
                            projDiag = extractFloatArray(line, "p", 4)
                        )
                    )
                }
                "solve" -> {
                    val clampedZ = extractFloat(line, "z") ?: 0.45f
                    events.add(
                        TraceEvent.SolveEvent(
                            timestampBootNanos = extractLong(line, "t") ?: 0L,
                            rawDepthMeters = extractFloat(line, "raw_z") ?: clampedZ,
                            clampedDepthMeters = clampedZ,
                            depthClamped = (extractLong(line, "clmp") ?: 0L) != 0L,
                            eyeScreenMeters = Vec3(
                                extractFloat(line, "ex") ?: 0f,
                                extractFloat(line, "ey") ?: 0f,
                                extractFloat(line, "ez") ?: clampedZ
                            ),
                            vioKf = extractFloat(line, "kf") ?: 1.0f,
                            vioSource = extractString(line, "vsrc") ?: "NOMINAL",
                            faceCalibrated = (extractLong(line, "fcal") ?: 0L) != 0L,
                            yawDeg = extractFloat(line, "yaw") ?: 0f,
                            pitchDeg = extractFloat(line, "pit") ?: 0f,
                            trackingMode = extractString(line, "mode") ?: "BINOCULAR",
                            ipdPx = extractFloat(line, "ipd_px") ?: 0f
                        )
                    )
                }
            }
        }
        return ParsedTrace(meta, events, header)
    }

    private fun findValueStart(json: String, key: String): Int {
        val needle = "\"$key\":"
        val idx = json.indexOf(needle)
        return if (idx < 0) -1 else idx + needle.length
    }

    private fun extractString(json: String, key: String): String? {
        val start = findValueStart(json, key)
        if (start < 0 || start >= json.length || json[start] != '"') return null
        val end = json.indexOf('"', start + 1)
        return if (end > start) json.substring(start + 1, end) else null
    }

    private fun extractNumberToken(json: String, key: String): String? {
        val start = findValueStart(json, key)
        if (start < 0 || start >= json.length) return null
        var end = start
        while (end < json.length) {
            val c = json[end]
            if (c == ',' || c == '}' || c == ']') break
            end++
        }
        return json.substring(start, end).trim().takeIf { it.isNotEmpty() }
    }

    private fun extractLong(json: String, key: String): Long? =
        extractNumberToken(json, key)?.toLongOrNull()

    private fun extractFloat(json: String, key: String): Float? =
        extractNumberToken(json, key)?.toFloatOrNull()

    private fun extractDouble(json: String, key: String): Double? =
        extractNumberToken(json, key)?.toDoubleOrNull()

    private fun extractLandmark(json: String, key: String): Landmark2D? {
        val arr = extractFloatArray(json, key, 2) ?: return null
        return Landmark2D(arr[0], arr[1])
    }

    private fun extractFloatArray(json: String, key: String, expectedLen: Int): FloatArray? {
        val start = findValueStart(json, key)
        if (start < 0 || start >= json.length || json[start] != '[') return null
        val end = json.indexOf(']', start + 1)
        if (end <= start) return null
        val parts = json.substring(start + 1, end).split(',')
        if (parts.size < expectedLen) return null
        val out = FloatArray(expectedLen)
        for (i in 0 until expectedLen) {
            out[i] = parts[i].trim().toFloatOrNull() ?: return null
        }
        return out
    }
}

/**
 * Thread-safe 15-second in-memory trace recorder that flushes captured JSONL traces to disk
 * once recording stops or expires, avoiding disk stalls on the camera/render/sensor threads.
 */
class TrackingTraceRecorder(
    private val durationSeconds: Float = 15.0f
) {
    data class FinishSummary(
        val file: File,
        val gyroCount: Int,
        val cameraCount: Int,
        val renderCount: Int,
        val telemetryCount: Int = 0
    )

    private var active = false
    private var startBootNanos = 0L
    private var endBootNanos = 0L
    private var outputFile: File? = null
    private var onCompleteCallback: ((FinishSummary?, Throwable?) -> Unit)? = null

    private var meta: TrackingTraceCodec.TraceMeta? = null
    private val events = ArrayList<TrackingTraceCodec.TraceEvent>(4500)
    private var gyroCount = 0
    private var cameraCount = 0
    private var renderCount = 0

    // Telemetry v2: device `header` (first line), per-frame `tel` samples, final `summary`.
    private var headerProvider: (() -> String?)? = null
    private var summaryProvider: (() -> String?)? = null
    private val frameSamples = ArrayList<QualityTelemetry.FrameSample>(2048)

    @Synchronized
    fun isRecording(): Boolean = active

    @Synchronized
    fun remainingSeconds(nowBootNanos: Long): Float {
        if (!active) return 0f
        return ((endBootNanos - nowBootNanos) * 1e-9).toFloat().coerceAtLeast(0f)
    }

    /**
     * @param headerProvider builds the device `header` JSON line; evaluated on the flush thread
     *   so it reflects fully-initialized camera/delegate state.
     * @param summaryProvider builds the end-of-trace quality `summary` JSON line (flush thread).
     */
    @Synchronized
    fun start(
        nowBootNanos: Long,
        targetFile: File,
        initialMeta: TrackingTraceCodec.TraceMeta? = null,
        onComplete: ((FinishSummary?, Throwable?) -> Unit)? = null,
        headerProvider: (() -> String?)? = null,
        summaryProvider: (() -> String?)? = null
    ): Boolean {
        if (active) return false
        active = true
        startBootNanos = nowBootNanos
        endBootNanos = nowBootNanos + (durationSeconds * 1_000_000_000.0).toLong()
        outputFile = targetFile
        onCompleteCallback = onComplete
        meta = initialMeta
        events.clear()
        frameSamples.clear()
        this.headerProvider = headerProvider
        this.summaryProvider = summaryProvider
        gyroCount = 0
        cameraCount = 0
        renderCount = 0
        return true
    }

    /** Appends one per-frame telemetry v2 sample (`tel` record); ignored once the window expires. */
    @Synchronized
    fun recordFrameTelemetry(sample: QualityTelemetry.FrameSample) {
        if (!active || sample.renderBootNanos >= endBootNanos) return
        frameSamples.add(sample)
    }

    @Synchronized
    fun updateMetaIfMissing(traceMeta: TrackingTraceCodec.TraceMeta) {
        if (active && meta == null) {
            meta = traceMeta
        }
    }

    fun recordGyro(timestampBootNanos: Long, hwTimestampNanos: Long, wx: Float, wy: Float, wz: Float) {
        var shouldFlush = false
        synchronized(this) {
            if (!active) return
            if (timestampBootNanos >= endBootNanos) {
                shouldFlush = true
            } else {
                events.add(TrackingTraceCodec.TraceEvent.GyroEvent(timestampBootNanos, hwTimestampNanos, wx, wy, wz))
                gyroCount++
            }
        }
        if (shouldFlush) stopAndFlushAsync()
    }

    fun recordCamera(
        exposureMidpointBootNanos: Long,
        arrivalBootNanos: Long,
        sensorHwTimestampNanos: Long,
        exposureTimeNanos: Long,
        observation: FaceObservation?
    ) {
        var shouldFlush = false
        synchronized(this) {
            if (!active) return
            if (arrivalBootNanos >= endBootNanos) {
                shouldFlush = true
            } else {
                events.add(
                    TrackingTraceCodec.TraceEvent.CameraEvent(
                        timestampBootNanos = exposureMidpointBootNanos,
                        arrivalBootNanos = arrivalBootNanos,
                        sensorHwTimestampNanos = sensorHwTimestampNanos,
                        exposureTimeNanos = exposureTimeNanos,
                        observation = observation
                    )
                )
                cameraCount++
            }
        }
        if (shouldFlush) stopAndFlushAsync()
    }

    fun recordSolve(
        timestampBootNanos: Long,
        rawDepthMeters: Float,
        clampedDepthMeters: Float,
        depthClamped: Boolean,
        eyeScreenMeters: Vec3,
        vioKf: Float,
        vioSource: String,
        faceCalibrated: Boolean,
        yawDeg: Float,
        pitchDeg: Float,
        trackingMode: String,
        ipdPx: Float
    ) {
        var shouldFlush = false
        synchronized(this) {
            if (!active) return
            if (timestampBootNanos >= endBootNanos) {
                shouldFlush = true
            } else {
                events.add(
                    TrackingTraceCodec.TraceEvent.SolveEvent(
                        timestampBootNanos = timestampBootNanos,
                        rawDepthMeters = rawDepthMeters,
                        clampedDepthMeters = clampedDepthMeters,
                        depthClamped = depthClamped,
                        eyeScreenMeters = eyeScreenMeters,
                        vioKf = vioKf,
                        vioSource = vioSource,
                        faceCalibrated = faceCalibrated,
                        yawDeg = yawDeg,
                        pitchDeg = pitchDeg,
                        trackingMode = trackingMode,
                        ipdPx = ipdPx
                    )
                )
            }
        }
        if (shouldFlush) stopAndFlushAsync()
    }

    fun recordRender(
        renderBootNanos: Long,
        eyeScreenMeters: Vec3,
        stateName: String,
        benchMode: Boolean = false,
        eyeMode: String = "LIVE",
        viewportWidthPx: Int = 0,
        viewportHeightPx: Int = 0,
        projDiag: FloatArray? = null
    ) {
        var shouldFlush = false
        synchronized(this) {
            if (!active) return
            if (renderBootNanos >= endBootNanos) {
                shouldFlush = true
            } else {
                events.add(
                    TrackingTraceCodec.TraceEvent.RenderEvent(
                        timestampBootNanos = renderBootNanos,
                        eyeScreenMeters = eyeScreenMeters,
                        stateName = stateName,
                        benchMode = benchMode,
                        eyeMode = eyeMode,
                        viewportWidthPx = viewportWidthPx,
                        viewportHeightPx = viewportHeightPx,
                        projDiag = projDiag
                    )
                )
                renderCount++
            }
        }
        if (shouldFlush) stopAndFlushAsync()
    }

    fun stopAndFlushAsync() {
        val capturedMeta: TrackingTraceCodec.TraceMeta?
        val capturedEvents: List<TrackingTraceCodec.TraceEvent>
        val capturedSamples: List<QualityTelemetry.FrameSample>
        val header: (() -> String?)?
        val summary: (() -> String?)?
        val file: File
        val cb: ((FinishSummary?, Throwable?) -> Unit)?
        val gCount: Int
        val cCount: Int
        val rCount: Int

        synchronized(this) {
            if (!active) return
            active = false
            capturedMeta = meta
            capturedEvents = ArrayList(events)
            events.clear()
            capturedSamples = ArrayList(frameSamples)
            frameSamples.clear()
            header = headerProvider
            summary = summaryProvider
            headerProvider = null
            summaryProvider = null
            file = outputFile ?: return
            cb = onCompleteCallback
            onCompleteCallback = null
            gCount = gyroCount
            cCount = cameraCount
            rCount = renderCount
        }

        val ioThread = Thread({
            try {
                val summaryLine = runCatching { summary?.invoke() }.getOrNull()
                val headerLine = runCatching { header?.invoke() }.getOrNull()
                file.parentFile?.mkdirs()
                BufferedWriter(FileWriter(file, false)).use { writer ->
                    headerLine?.let {
                        writer.write(it)
                        writer.newLine()
                    }
                    capturedMeta?.let {
                        writer.write(TrackingTraceCodec.encodeMeta(it))
                        writer.newLine()
                    }
                    var si = 0
                    for (ev in capturedEvents) {
                        // Interleave per-frame `tel` records (approximately) by timestamp.
                        while (si < capturedSamples.size &&
                            capturedSamples[si].renderBootNanos <= ev.timestampBootNanos
                        ) {
                            writer.write(QualityTelemetry.encodeFrame(capturedSamples[si++]))
                            writer.newLine()
                        }
                        val line = when (ev) {
                            is TrackingTraceCodec.TraceEvent.GyroEvent -> TrackingTraceCodec.encodeGyro(ev)
                            is TrackingTraceCodec.TraceEvent.CameraEvent -> TrackingTraceCodec.encodeCamera(ev)
                            is TrackingTraceCodec.TraceEvent.RenderEvent -> TrackingTraceCodec.encodeRender(ev)
                            is TrackingTraceCodec.TraceEvent.SolveEvent -> TrackingTraceCodec.encodeSolve(ev)
                        }
                        writer.write(line)
                        writer.newLine()
                    }
                    while (si < capturedSamples.size) {
                        writer.write(QualityTelemetry.encodeFrame(capturedSamples[si++]))
                        writer.newLine()
                    }
                    summaryLine?.let {
                        writer.write(it)
                        writer.newLine()
                    }
                }
                cb?.invoke(FinishSummary(file, gCount, cCount, rCount, capturedSamples.size), null)
            } catch (t: Throwable) {
                cb?.invoke(null, t)
            }
        }, "PrizeClaw-TraceFlush")
        ioThread.isDaemon = true
        ioThread.start()
    }
}

/**
 * Deterministic offline replay engine that feeds parsed JSONL trace streams (raw gyro +
 * delayed camera landmark observations with exposure midpoints) through the exact
 * production `UserFaceCalibrator -> EyePositionSolver.solveWithCranialPnP -> RawGyroRingBuffer
 * -> HeadPoseFusion` pipeline for falsifiable JVM regression verification.
 */
object TrackingTraceReplayer {

    data class ReplayedFrame(
        val timestampBootNanos: Long,
        val fused: HeadPoseFusion.FusedEyeState
    )

    data class ReplayOutput(
        val frames: List<ReplayedFrame>,
        val solverModes: List<EyeTrackingMode>,
        val calibratorSampleCount: Int,
        val rejectedOutlierCount: Int = 0,
        val vioKfx: Float = 1.0f,
        val vioKfy: Float = 1.0f,
        val vioLagMs: Float = 0.0f
    )

    /**
     * Replays a [TrackingTraceCodec.ParsedTrace] in chronological delivery order:
     *  - Gyro events are pushed at their `timestampBootNanos`.
     *  - Camera events are DELIVERED to `HeadPoseFusion` at `arrivalBootNanos` (simulating real
     *    35-55ms pipeline latency!) while tagged with their calibrated exposure midpoint.
     *  - Render frames sample `HeadPoseFusion.sampleForRender(tRender)` at each `RenderEvent`
     *    timestamp (or synthetic 60fps timestamps if the trace has no explicit render events).
     */
    fun replay(
        trace: TrackingTraceCodec.ParsedTrace,
        renderTimestampsNanos: List<Long>? = null,
        enableVioSelfCal: Boolean = true,
        seedVioFromHeader: Boolean = false
    ): ReplayOutput {
        val meta = requireNotNull(trace.meta) { "Trace must include a meta header" }
        val rawGyro = RawGyroRingBuffer(capacity = RawGyroRingBuffer.DEFAULT_CAPACITY)
        val calibrator = UserFaceCalibrator()
        val vioSelfCal = VioCameraSelfCalibrator()
        if (enableVioSelfCal && seedVioFromHeader) {
            trace.header?.let { h ->
                if (h.vioKfx > 0f) {
                    vioSelfCal.seedFromPrior(h.vioKfx, h.vioLagMs)
                }
            }
        }
        val fusion = HeadPoseFusion(rawGyroBuffer = rawGyro)

        val scheduled = ArrayList<Pair<Long, Any>>(trace.events.size + (renderTimestampsNanos?.size ?: 0))
        for (ev in trace.events) {
            when (ev) {
                is TrackingTraceCodec.TraceEvent.GyroEvent -> scheduled.add(ev.timestampBootNanos to ev)
                is TrackingTraceCodec.TraceEvent.CameraEvent -> {
                    val deliverAt = maxOf(ev.arrivalBootNanos, ev.timestampBootNanos)
                    scheduled.add(deliverAt to ev)
                }
                is TrackingTraceCodec.TraceEvent.RenderEvent -> {
                    if (renderTimestampsNanos == null) {
                        scheduled.add(ev.timestampBootNanos to ev)
                    }
                }
                is TrackingTraceCodec.TraceEvent.SolveEvent -> Unit
            }
        }
        if (renderTimestampsNanos != null) {
            for (t in renderTimestampsNanos) {
                scheduled.add(t to t)
            }
        }
        // Sort by delivery time; at equal timestamps process gyro -> camera -> render.
        scheduled.sortWith(
            compareBy<Pair<Long, Any>>({ it.first }, {
                when (it.second) {
                    is TrackingTraceCodec.TraceEvent.GyroEvent -> 0
                    is TrackingTraceCodec.TraceEvent.CameraEvent -> 1
                    else -> 2
                }
            })
        )

        val outFrames = ArrayList<ReplayedFrame>(1024)
        val modes = ArrayList<EyeTrackingMode>(512)
        var lastAdjExpNs = 0L
        var lastFaceCalKf = vioSelfCal.snapshot().kfx

        for ((_, item) in scheduled) {
            when (item) {
                is TrackingTraceCodec.TraceEvent.GyroEvent -> {
                    rawGyro.push(item.timestampBootNanos, item.wx, item.wy, item.wz)
                }
                is TrackingTraceCodec.TraceEvent.CameraEvent -> {
                    val obs = item.observation
                    if (obs == null) {
                        vioSelfCal.onFaceLost()
                        val rawExp = item.timestampBootNanos
                        val adjExp = if (enableVioSelfCal) vioSelfCal.adjustExposureNanos(rawExp) else rawExp
                        fusion.onFaceLost(if (lastAdjExpNs > 0L && adjExp <= lastAdjExpNs) lastAdjExpNs else adjExp)
                    } else {
                        if (enableVioSelfCal) {
                            vioSelfCal.onObservation(
                                expBootNanos = item.timestampBootNanos,
                                rawObs = obs,
                                nominalIntrinsics = meta.intrinsics,
                                imageHorizontallyMirrored = meta.imageHorizontallyMirrored,
                                rawGyroBuffer = rawGyro
                            )
                            val vioSnap = vioSelfCal.snapshot()
                            if (kotlin.math.abs(vioSnap.kfx - lastFaceCalKf) >= 0.04f) {
                                calibrator.reset()
                                lastFaceCalKf = vioSnap.kfx
                            }
                        }
                        val effIntrinsics = if (enableVioSelfCal) {
                            vioSelfCal.adjustIntrinsics(meta.intrinsics)
                        } else {
                            meta.intrinsics
                        }
                        val rawAdjExp = if (enableVioSelfCal) {
                            vioSelfCal.adjustExposureNanos(item.timestampBootNanos)
                        } else {
                            item.timestampBootNanos
                        }
                        val effExpNs = if (lastAdjExpNs > 0L && rawAdjExp <= lastAdjExpNs) {
                            lastAdjExpNs + 1_000_000L
                        } else {
                            rawAdjExp
                        }
                        lastAdjExpNs = effExpNs

                        val solved = EyePositionSolver.solveWithCranialPnP(
                            intrinsics = effIntrinsics,
                            obs = obs,
                            calibrator = calibrator,
                            cameraOffsetFromScreenMeters = meta.cameraOffsetMeters,
                            imageHorizontallyMirrored = meta.imageHorizontallyMirrored,
                            priorDepthMeters = fusion.lastDepthMetersOrNull()
                        )
                        if (solved != null) {
                            modes.add(solved.trackingMode)
                            fusion.onCameraEyeSample(
                                rawEyeScreenMeters = solved.eyeScreenMeters,
                                confidence = solved.confidence,
                                frameTimestampNanos = effExpNs,
                                deviceQuatAtFrame = null,
                                trackingMode = solved.trackingMode,
                                yawDeg = solved.yawDeg,
                                rayNoiseScale = solved.rayNoiseScale,
                                depthNoiseScale = solved.depthNoiseScale,
                                arrivalTimestampNanos = maxOf(item.arrivalBootNanos, item.timestampBootNanos),
                                pitchDeg = solved.pitchDeg
                            )
                        } else {
                            vioSelfCal.onFaceLost()
                            fusion.onFaceLost(effExpNs)
                        }
                    }
                }
                is TrackingTraceCodec.TraceEvent.RenderEvent -> {
                    outFrames.add(
                        ReplayedFrame(
                            timestampBootNanos = item.timestampBootNanos,
                            fused = fusion.sampleForRender(item.timestampBootNanos, null)
                        )
                    )
                }
                is Long -> {
                    outFrames.add(
                        ReplayedFrame(
                            timestampBootNanos = item,
                            fused = fusion.sampleForRender(item, null)
                        )
                    )
                }
            }
        }

        val vioSnap = vioSelfCal.snapshot()
        return ReplayOutput(
            frames = outFrames,
            solverModes = modes,
            calibratorSampleCount = calibrator.frontalSampleCount,
            rejectedOutlierCount = fusion.rejectedOutlierCount(),
            vioKfx = vioSnap.kfx,
            vioKfy = vioSnap.kfy,
            vioLagMs = vioSnap.lagOffsetMs
        )
    }

    /**
     * Computes single-frequency DFT amplitude (in millimeters) of a 1D residual signal sampled
     * uniformly at [sampleRateHz] at target frequency [targetFreqHz] (e.g. 30Hz camera beat).
     */
    fun dftAmplitudeMm(residualsMeters: List<Float>, sampleRateHz: Double, targetFreqHz: Double): Double {
        if (residualsMeters.size < 8) return 0.0
        val n = residualsMeters.size
        var re = 0.0
        var im = 0.0
        val omega = 2.0 * PI * targetFreqHz / sampleRateHz
        for (k in 0 until n) {
            val v = residualsMeters[k].toDouble()
            re += v * cos(omega * k)
            im -= v * sin(omega * k)
        }
        return (2.0 * sqrt(re * re + im * im) / n) * 1000.0
    }
}
