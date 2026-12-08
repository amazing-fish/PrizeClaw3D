package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry
import com.amazingfish.prizeclaw3d.telemetry.ScreenProbe
import com.amazingfish.prizeclaw3d.tracking.HeadPoseFusion
import com.amazingfish.prizeclaw3d.tracking.RawGyroRingBuffer
import com.amazingfish.prizeclaw3d.tracking.TrackingTraceCodec
import com.amazingfish.prizeclaw3d.tracking.TrackingTraceReplayer
import java.io.BufferedReader
import java.io.InputStreamReader
import java.util.Locale
import java.util.zip.GZIPInputStream
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Standardized 4-trace hardware replay benchmark & A/B scorecard harness anchored on real SGT-AL10
 * captures (#13 traces 1 & 2, #23 v0.6.2, and #29 v0.7.0).
 */
object TrackingReplayBenchmark {

    enum class Axis { X, Y }

    data class CorpusEntry(
        val id: String,
        val resourcePath: String,
        val seedVioFromHeader: Boolean,
        val tags: Set<String>
    )

    data class LagWindowStats(
        val maxAbsErrRad: Float,
        val meanAbsErrRad: Float,
        val sampleCount: Int
    )

    data class CorpusResult(
        val entry: CorpusEntry,
        val trace: TrackingTraceCodec.ParsedTrace,
        val replay: TrackingTraceReplayer.ReplayOutput,
        val vioKfx: Float,
        val vioKfy: Float,
        val vioLagMs: Float,
        val rejectedOutliers: Int,
        val edgeHoldFraction: Double,
        val spuriousFace1EdgeHoldCount: Int,
        val maxHandheldVisStepPx: Double,
        val maxOverallVisStepPx: Double,
        val stationaryRmsMm: Double
    )

    val CORPUS: List<CorpusEntry> = listOf(
        CorpusEntry(
            id = "issue13_trace1",
            resourcePath = "/traces/sgt_al10_trace_1.jsonl.gz",
            seedVioFromHeader = false,
            tags = setOf("handheld", "smooth")
        ),
        CorpusEntry(
            id = "issue13_trace2",
            resourcePath = "/traces/sgt_al10_trace_2.jsonl.gz",
            seedVioFromHeader = false,
            tags = setOf("handheld", "hard-stops", "corrupted-roi")
        ),
        CorpusEntry(
            id = "issue23_v062",
            resourcePath = "/traces/sgt_al10_issue23_v062.jsonl.gz",
            seedVioFromHeader = false,
            tags = setOf("stationary-sweep", "handheld-rotation")
        ),
        CorpusEntry(
            id = "issue29_v070",
            resourcePath = "/traces/sgt_al10_issue29_v070.jsonl.gz",
            seedVioFromHeader = true,
            tags = setOf("stationary-multiaxis", "reversals", "close-range-peek", "edge-recovery")
        )
    )

    fun loadGzipTrace(resourcePath: String): TrackingTraceCodec.ParsedTrace {
        val stream = requireNotNull(TrackingReplayBenchmark::class.java.getResourceAsStream(resourcePath)) {
            "Missing trace resource $resourcePath"
        }
        return stream.use { raw ->
            GZIPInputStream(raw).use { gz ->
                BufferedReader(InputStreamReader(gz, Charsets.UTF_8)).useLines { lines ->
                    TrackingTraceCodec.parseLines(lines)
                }
            }
        }
    }

    fun evaluate(entry: CorpusEntry): CorpusResult {
        val trace = loadGzipTrace(entry.resourcePath)
        val meta = requireNotNull(trace.meta)
        val replay = TrackingTraceReplayer.replay(
            trace = trace,
            seedVioFromHeader = entry.seedVioFromHeader
        )
        val gyroList = trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.GyroEvent>()
        val gyroBuf = RawGyroRingBuffer(capacity = max(RawGyroRingBuffer.DEFAULT_CAPACITY, gyroList.size + 64))
        for (g in gyroList) gyroBuf.push(g.timestampBootNanos, g.wx, g.wy, g.wz)

        val cams = trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.CameraEvent>()
        val surfW = trace.header?.surfaceWidthPx ?: 1320
        val surfH = trace.header?.surfaceHeightPx ?: 2848

        val probes = replay.frames.map { frame ->
            val matrices = KooimaProjection.computePhysicalWindow(
                physicalScreenWidthMeters = meta.screenWidthMeters,
                physicalScreenHeightMeters = meta.screenHeightMeters,
                eyePhysicalMeters = frame.fused.eyeScreenMeters
            )
            val out = FloatArray(2)
            val ok = ScreenProbe.projectToPixels(
                matrices = matrices,
                zVirtual = QualityTelemetry.PROBE_BACK_Z,
                viewportWidthPx = surfW,
                viewportHeightPx = surfH,
                out = out,
                offset = 0
            )
            if (ok) (out[0] to out[1]) else (Float.NaN to Float.NaN)
        }

        var edgeHoldCount = 0
        var activeFace1Count = 0
        var spuriousFace1EdgeHold = 0
        var camIdx = 0
        var lastCam: TrackingTraceCodec.TraceEvent.CameraEvent? = null
        var maxOverallVisStepPx = 0.0
        var maxHandheldVisStepPx = 0.0

        val gyroStart = gyroList.firstOrNull()?.timestampBootNanos ?: 0L

        for (i in replay.frames.indices) {
            val f1 = replay.frames[i]
            while (camIdx < cams.size &&
                maxOf(cams[camIdx].arrivalBootNanos, cams[camIdx].timestampBootNanos) <= f1.timestampBootNanos
            ) {
                lastCam = cams[camIdx++]
            }
            if (f1.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD) {
                edgeHoldCount++
            }
            val latest = lastCam
            if (latest != null &&
                latest.observation != null &&
                (f1.timestampBootNanos - maxOf(latest.arrivalBootNanos, latest.timestampBootNanos)) <= 350_000_000L
            ) {
                activeFace1Count++
                if (f1.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD) {
                    spuriousFace1EdgeHold++
                }
            }

            if (i > 0) {
                val f0 = replay.frames[i - 1]
                if (f1.fused.state != HeadPoseFusion.TrackingState.REACQUIRING &&
                    f1.fused.state != HeadPoseFusion.TrackingState.DEGRADING_TO_DEFAULT
                ) {
                    val e0 = f0.fused.eyeScreenMeters
                    val e1 = f1.fused.eyeScreenMeters
                    val clamped = abs(e0.x / e0.z) >= 1.42f || abs(e0.y / e0.z) >= 1.42f ||
                        abs(e1.x / e1.z) >= 1.42f || abs(e1.y / e1.z) >= 1.42f
                    if (!clamped && probes[i].first.isFinite() && probes[i - 1].first.isFinite()) {
                        val stepGyro = gyroBuf.integrateDeltaQuat(f0.timestampBootNanos, f1.timestampBootNanos)
                        val gfEye = stepGyro.deltaQuat.conjugate().rotate(e0)
                        val gfMat = KooimaProjection.computePhysicalWindow(
                            meta.screenWidthMeters,
                            meta.screenHeightMeters,
                            gfEye
                        )
                        val gfPx = FloatArray(2)
                        if (ScreenProbe.projectToPixels(gfMat, QualityTelemetry.PROBE_BACK_Z, surfW, surfH, gfPx, 0)) {
                            val visStep = hypot(
                                (probes[i].first - gfPx[0]).toDouble(),
                                (probes[i].second - gfPx[1]).toDouble()
                            )
                            if (visStep > maxOverallVisStepPx) maxOverallVisStepPx = visStep
                            val secFromGyro = (f1.timestampBootNanos - gyroStart) * 1e-9
                            val isHandheldFrame = entry.tags.contains("handheld") ||
                                (entry.tags.contains("handheld-rotation") && secFromGyro >= 9.0)
                            if (isHandheldFrame && visStep > maxHandheldVisStepPx) {
                                maxHandheldVisStepPx = visStep
                            }
                        }
                    }
                }
            }
        }

        val camStart = cams.firstOrNull()?.timestampBootNanos ?: gyroStart
        val stationaryEyes = replay.frames.filter {
            val s = (it.timestampBootNanos - camStart) * 1e-9
            s in 0.10..0.65 && it.fused.state == HeadPoseFusion.TrackingState.TRACKING
        }.map { it.fused.eyeScreenMeters }
        val stationaryRmsMm = if (stationaryEyes.size >= 4) {
            val mx = stationaryEyes.map { it.x.toDouble() }.average()
            val my = stationaryEyes.map { it.y.toDouble() }.average()
            val mz = stationaryEyes.map { it.z.toDouble() }.average()
            sqrt(
                stationaryEyes.map {
                    val dx = it.x - mx
                    val dy = it.y - my
                    val dz = it.z - mz
                    dx * dx + dy * dy + dz * dz
                }.average()
            ) * 1000.0
        } else {
            0.0
        }

        val edgeFrac = edgeHoldCount.toDouble() / replay.frames.size.coerceAtLeast(1)
        return CorpusResult(
            entry = entry,
            trace = trace,
            replay = replay,
            vioKfx = replay.vioKfx,
            vioKfy = replay.vioKfy,
            vioLagMs = replay.vioLagMs,
            rejectedOutliers = replay.rejectedOutlierCount,
            edgeHoldFraction = edgeFrac,
            spuriousFace1EdgeHoldCount = spuriousFace1EdgeHold,
            maxHandheldVisStepPx = maxHandheldVisStepPx,
            maxOverallVisStepPx = maxOverallVisStepPx,
            stationaryRmsMm = stationaryRmsMm
        )
    }

    fun rawCamRaySeries(
        result: CorpusResult,
        axis: Axis
    ): List<Triple<Double, Double, Float>> {
        val meta = requireNotNull(result.trace.meta)
        val intr = meta.intrinsics
        val fx = intr.fx * result.vioKfx
        val fy = intr.fy * result.vioKfy
        val xSign = if (meta.imageHorizontallyMirrored) 1f else -1f
        val cams = result.trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.CameraEvent>()
        val t0 = cams.firstOrNull()?.timestampBootNanos ?: return emptyList()
        val out = ArrayList<Triple<Double, Double, Float>>(cams.size)
        for (c in cams) {
            val obs = c.observation ?: continue
            val tExpSec = (c.timestampBootNanos - t0) * 1e-9
            val tArrSec = (maxOf(c.arrivalBootNanos, c.timestampBootNanos) - t0) * 1e-9
            val value = if (axis == Axis.X) {
                val u = 0.5f * (obs.leftIris.u + obs.rightIris.u) * intr.imageWidthPx
                xSign * ((u - intr.cx) / fx)
            } else {
                val v = 0.5f * (obs.leftIris.v + obs.rightIris.v) * intr.imageHeightPx
                -((v - intr.cy) / fy)
            }
            out.add(Triple(tExpSec, tArrSec, value))
        }
        return out
    }

    fun replayedRenderRaySeries(
        result: CorpusResult,
        axis: Axis
    ): List<Pair<Double, Float>> {
        val meta = requireNotNull(result.trace.meta)
        val cams = result.trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.CameraEvent>()
        val t0 = cams.firstOrNull()?.timestampBootNanos ?: return emptyList()
        return result.replay.frames.map { f ->
            val tSec = (f.timestampBootNanos - t0) * 1e-9
            val eye = f.fused.eyeScreenMeters
            val z = eye.z.coerceAtLeast(1e-3f)
            val r = if (axis == Axis.X) {
                (eye.x - meta.cameraOffsetMeters.x) / z
            } else {
                (eye.y - meta.cameraOffsetMeters.y) / z
            }
            tSec to r
        }
    }

    fun interpSeries(series: List<Pair<Double, Float>>, tQuery: Double): Float {
        if (series.isEmpty()) return 0f
        if (tQuery <= series.first().first) return series.first().second
        if (tQuery >= series.last().first) return series.last().second
        var lo = 0
        var hi = series.lastIndex
        while (lo + 1 < hi) {
            val mid = (lo + hi) ushr 1
            if (series[mid].first <= tQuery) lo = mid else hi = mid
        }
        val (t1, v1) = series[lo]
        val (t2, v2) = series[hi]
        val alpha = ((tQuery - t1) / max(t2 - t1, 1e-9)).toFloat()
        return v1 + (v2 - v1) * alpha
    }

    fun countSpuriousFace1EdgeHoldInWindow(
        result: CorpusResult,
        startSec: Double,
        endSec: Double
    ): Int {
        val cams = result.trace.events.filterIsInstance<TrackingTraceCodec.TraceEvent.CameraEvent>()
        val t0 = cams.firstOrNull()?.timestampBootNanos ?: return 0
        var camIdx = 0
        var lastCam: TrackingTraceCodec.TraceEvent.CameraEvent? = null
        var spurious = 0
        for (f in result.replay.frames) {
            while (camIdx < cams.size &&
                maxOf(cams[camIdx].arrivalBootNanos, cams[camIdx].timestampBootNanos) <= f.timestampBootNanos
            ) {
                lastCam = cams[camIdx++]
            }
            val s = (f.timestampBootNanos - t0) * 1e-9
            if (s !in startSec..endSec) continue
            val latest = lastCam ?: continue
            if (latest.observation != null &&
                (f.timestampBootNanos - maxOf(latest.arrivalBootNanos, latest.timestampBootNanos)) <= 350_000_000L &&
                f.fused.state == HeadPoseFusion.TrackingState.EDGE_HOLD
            ) {
                spurious++
            }
        }
        return spurious
    }

    fun estimateXcorrLagMs(
        result: CorpusResult,
        startSec: Double,
        endSec: Double,
        axis: Axis
    ): Int {
        val raw = rawCamRaySeries(result, axis).filter { it.first in startSec..endSec }
        val ren = replayedRenderRaySeries(result, axis)
        if (raw.isEmpty() || ren.isEmpty()) return 0
        var bestRmse = Double.POSITIVE_INFINITY
        var bestLag = 0
        var lag = 0
        while (lag <= 450) {
            val lagSec = lag * 1e-3
            var sumSq = 0.0
            for ((tExp, _, rawR) in raw) {
                val e = (rawR - interpSeries(ren, tExp + lagSec)).toDouble()
                sumSq += e * e
            }
            val rmse = sqrt(sumSq / raw.size)
            if (rmse < bestRmse) {
                bestRmse = rmse
                bestLag = lag
            }
            lag += 5
        }
        return bestLag
    }

    fun windowLagStats(
        result: CorpusResult,
        startSec: Double,
        endSec: Double,
        axis: Axis
    ): LagWindowStats {
        val raw = rawCamRaySeries(result, axis).filter { it.first in startSec..endSec }
        val ren = replayedRenderRaySeries(result, axis)
        if (raw.isEmpty() || ren.isEmpty()) return LagWindowStats(0f, 0f, 0)
        var maxErr = 0f
        var sumErr = 0.0
        for ((_, tArr, rawR) in raw) {
            val e = abs(rawR - interpSeries(ren, tArr + 0.016))
            if (e > maxErr) maxErr = e
            sumErr += e
        }
        return LagWindowStats(
            maxAbsErrRad = maxErr,
            meanAbsErrRad = (sumErr / raw.size).toFloat(),
            sampleCount = raw.size
        )
    }

    fun turningOvershootRad(
        result: CorpusResult,
        startSec: Double,
        endSec: Double,
        axis: Axis,
        isMinPeak: Boolean
    ): Float {
        val raw = rawCamRaySeries(result, axis).filter { it.first in startSec..endSec }
        val ren = replayedRenderRaySeries(result, axis).filter { it.first in (startSec - 0.05)..(endSec + 0.25) }
        if (raw.isEmpty() || ren.isEmpty()) return 0f
        return if (isMinPeak) {
            val rawMin = raw.minOf { it.third }
            val renMin = ren.minOf { it.second }
            (rawMin - renMin).coerceAtLeast(0f)
        } else {
            val rawMax = raw.maxOf { it.third }
            val renMax = ren.maxOf { it.second }
            (renMax - rawMax).coerceAtLeast(0f)
        }
    }

    fun formatScorecard(results: List<CorpusResult>): String {
        val sb = StringBuilder()
        sb.appendLine("=== PrizeClaw3D 4-Trace Replay Corpus Scorecard ===")
        sb.appendLine(
            String.format(
                Locale.US,
                "%-20s | %6s | %6s | %5s | %6s | %7s | %7s | %8s | %8s",
                "Trace", "kfX", "kfY", "LagMs", "Reject", "EH_Frac", "SpurEH", "HhStep", "StillMm"
            )
        )
        for (r in results) {
            val visStepCell = if (r.entry.tags.contains("handheld")) {
                String.format(Locale.US, "%6.1fpx", r.maxOverallVisStepPx)
            } else if (r.entry.tags.contains("handheld-rotation")) {
                String.format(Locale.US, "%6.1fpx", r.maxHandheldVisStepPx)
            } else {
                "     n/a"
            }
            sb.appendLine(
                String.format(
                    Locale.US,
                    "%-20s | %6.3f | %6.3f | %5.1f | %6d | %7.3f | %7d | %8s | %6.2fmm",
                    r.entry.id,
                    r.vioKfx,
                    r.vioKfy,
                    r.vioLagMs,
                    r.rejectedOutliers,
                    r.edgeHoldFraction,
                    r.spuriousFace1EdgeHoldCount,
                    visStepCell,
                    r.stationaryRmsMm
                )
            )
        }
        return sb.toString()
    }
}
