package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Quat
import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.min

/**
 * Online cross-device Visual-Inertial Camera Self-Calibrator (Issues #16 / #25 / #32).
 *
 * Uses high-rate gyroscope deltas ([RawGyroRingBuffer]) as an angular ground-truth reference
 * over clean handheld-rotation face detections to jointly estimate:
 *  1. Single isotropic focal-length multiplier `kf` (`kfx == kfy == kf`) so optical aspect ratio
 *     stays strictly 1:1 (never stretching squares into rectangles);
 *  2. Effective exposure timestamp offset `lagOffsetMs` relative to the nominal camera timestamp.
 *
 * Strictly zero device allowlists:
 *  - Stationary / pure-head-translation / small-tremor segments (`angle < 0.025 rad`, tremor
 *    cycles, or `vis/gyro` mismatch) are never admitted.
 *  - Multi-frame sliding anchor admission (`MIN_ANCHOR_ANGLE_RAD = 0.075 rad`, `cos >= 0.88`)
 *    allows gentle ~15–25 deg/s handheld tilts to converge within ~2 seconds while remaining
 *    strictly immune to sustained hand tremor.
 *  - Factory-calibrated lenses (`calibratedFromLensIntrinsic == true`) require more samples and a
 *    tighter deadband around `1.0f` to avoid drifting away from accurate calibrations.
 */
class VioCameraSelfCalibrator {

    enum class CalibrationSource {
        NOMINAL,
        FACTORY_CALIBRATED,
        PERSISTED,
        CONVERGED
    }

    companion object {
        val SHIFTS_MS = intArrayOf(-50, -40, -30, -20, -10, 0, 10, 20)
        private val ZERO_SHIFT_INDEX = SHIFTS_MS.indexOf(0).also { check(it >= 0) }
        private const val MAX_PAIRS = 64
        private const val MIN_DT_SEC = 0.025f
        private const val MAX_DT_SEC = 0.35f
        private const val MAX_ANCHOR_DT_SEC = 0.50f
        private const val MAX_PITCH_STEP_DEG = 9.0f
        private const val MAX_YAW_STEP_DEG = 12.0f
        private const val MIN_ADMIT_ANGLE_RAD = 0.025f
        private const val MIN_ANCHOR_ANGLE_RAD = 0.075f
        private const val MIN_ANCHOR_COS_ALIGN = 0.88f
        private const val ANCHOR_MIN_VIS_GYRO_RATIO = 0.55f
        private const val ANCHOR_MAX_VIS_GYRO_RATIO = 1.85f
        private const val MIN_EXCITED_RAY_RAD = 0.025f
        private const val ADMIT_MIN_VIS_GYRO_RATIO = 0.45f
        private const val ADMIT_MAX_VIS_GYRO_RATIO = 2.05f
        private const val MIN_RATIO = 0.65f
        private const val MAX_RATIO = 1.65f
        private const val K_MIN = 0.75f
        private const val K_MAX = 1.55f
        private const val HUBER_RAD = 0.08f
        private const val MIN_GYRO_COVERAGE = 0.85f
    }

    data class Snapshot(
        val kfx: Float,
        val kfy: Float,
        val lagOffsetMs: Float,
        val sampleCount: Int,
        val source: CalibrationSource = CalibrationSource.NOMINAL
    )

    private data class PrevFrame(
        val expBootNanos: Long,
        val rxNom: Float,
        val ryNom: Float,
        val pitchDeg: Float,
        val yawDeg: Float,
        val calibratedFromLensIntrinsic: Boolean
    )

    private class MotionPair(
        val rx0: Float,
        val ry0: Float,
        val drxNom: Float,
        val dryNom: Float,
        val shiftInvQuats: Array<Quat>
    )

    private var prevFrame: PrevFrame? = null
    private var anchorFrame: PrevFrame? = null
    private val pairs = ArrayDeque<MotionPair>(MAX_PAIRS)

    private var currentKf = 1.0f
    private var currentLagOffsetMs = 0.0f
    private var currentCalibratedLens = false
    private var currentSource: CalibrationSource = CalibrationSource.NOMINAL

    @Synchronized
    fun snapshot(): Snapshot = Snapshot(
        kfx = currentKf,
        kfy = currentKf,
        lagOffsetMs = currentLagOffsetMs,
        sampleCount = pairs.size,
        source = currentSource
    )

    @Synchronized
    fun onFaceLost() {
        prevFrame = null
        anchorFrame = null
    }

    @Synchronized
    fun reset() {
        prevFrame = null
        anchorFrame = null
        pairs.clear()
        currentKf = 1.0f
        currentLagOffsetMs = 0.0f
        currentCalibratedLens = false
        currentSource = CalibrationSource.NOMINAL
    }

    @Synchronized
    fun markFactoryCalibrated() {
        currentCalibratedLens = true
        if (currentSource == CalibrationSource.NOMINAL) {
            currentSource = CalibrationSource.FACTORY_CALIBRATED
        }
    }

    /**
     * Seeds online VIO calibration from a persisted hardware calibration store or a recorded trace
     * header (used by cold-start lock-in and offline stationary-phone replay).
     */
    @Synchronized
    fun seedFromPrior(
        kf: Float,
        lagOffsetMs: Float = 0.0f,
        fromPersistedStore: Boolean = false
    ) {
        if (kf.isFinite() && kf in K_MIN..K_MAX) {
            currentKf = kf
        }
        if (lagOffsetMs.isFinite()) {
            currentLagOffsetMs = lagOffsetMs.coerceIn(-50f, 20f)
        }
        if (fromPersistedStore) {
            currentSource = CalibrationSource.PERSISTED
        } else if (currentKf != 1.0f && currentSource == CalibrationSource.NOMINAL) {
            currentSource = CalibrationSource.CONVERGED
        }
    }

    @Synchronized
    fun adjustIntrinsics(nominal: CameraIntrinsics): CameraIntrinsics {
        if (currentKf == 1.0f) return nominal
        return nominal.copy(
            fx = nominal.fx * currentKf,
            fy = nominal.fy * currentKf
        )
    }

    @Synchronized
    fun adjustExposureNanos(rawExpBootNanos: Long): Long {
        if (currentLagOffsetMs == 0.0f) return rawExpBootNanos
        return rawExpBootNanos + (currentLagOffsetMs * 1_000_000.0).toLong()
    }

    @Synchronized
    fun onObservation(
        expBootNanos: Long,
        rawObs: FaceObservation,
        nominalIntrinsics: CameraIntrinsics,
        imageHorizontallyMirrored: Boolean,
        pitchDeg: Float = Float.NaN,
        yawDeg: Float = Float.NaN,
        rawGyroBuffer: RawGyroRingBuffer?
    ) {
        if (nominalIntrinsics.fx <= 10f || nominalIntrinsics.fy <= 10f) return
        val xSign = if (imageHorizontallyMirrored) 1f else -1f
        val midU = 0.5f * (rawObs.leftIris.u + rawObs.rightIris.u)
        val midV = 0.5f * (rawObs.leftIris.v + rawObs.rightIris.v)
        val rxNom = xSign * ((midU * nominalIntrinsics.imageWidthPx - nominalIntrinsics.cx) / nominalIntrinsics.fx)
        val ryNom = -((midV * nominalIntrinsics.imageHeightPx - nominalIntrinsics.cy) / nominalIntrinsics.fy)
        if (!rxNom.isFinite() || !ryNom.isFinite()) return

        var effPitch = pitchDeg
        var effYaw = yawDeg
        if (!effPitch.isFinite() || !effYaw.isFinite()) {
            val rayLx = xSign * ((rawObs.leftIris.u * nominalIntrinsics.imageWidthPx - nominalIntrinsics.cx) / nominalIntrinsics.fx)
            val rayRx = xSign * ((rawObs.rightIris.u * nominalIntrinsics.imageWidthPx - nominalIntrinsics.cx) / nominalIntrinsics.fx)
            val basis = FaceBasisInScreen.extract(
                faceTransformColumnMajor4x4 = rawObs.faceTransformColumnMajor4x4,
                obsDeltaRayX = rayRx - rayLx,
                imageHorizontallyMirrored = imageHorizontallyMirrored,
                calibrator = null
            )
            if (!effPitch.isFinite()) effPitch = basis.pitchDeg
            if (!effYaw.isFinite()) effYaw = basis.yawDeg
        }

        val prev = prevFrame
        val cur = PrevFrame(
            expBootNanos = expBootNanos,
            rxNom = rxNom,
            ryNom = ryNom,
            pitchDeg = effPitch,
            yawDeg = effYaw,
            calibratedFromLensIntrinsic = nominalIntrinsics.calibratedFromLensIntrinsic
        )
        prevFrame = cur
        currentCalibratedLens = nominalIntrinsics.calibratedFromLensIntrinsic
        if (currentCalibratedLens && currentSource == CalibrationSource.NOMINAL) {
            currentSource = CalibrationSource.FACTORY_CALIBRATED
        }

        if (rawGyroBuffer == null || !rawGyroBuffer.hasSamples()) {
            if (anchorFrame == null) anchorFrame = cur
            return
        }

        var admittedPair = if (prev != null) {
            tryBuildMotionPair(
                from = prev,
                to = cur,
                rawGyroBuffer = rawGyroBuffer,
                maxDtSec = MAX_DT_SEC,
                minAngleRad = MIN_ADMIT_ANGLE_RAD,
                minCosAlign = 0f,
                minVisGyroRatio = ADMIT_MIN_VIS_GYRO_RATIO,
                maxVisGyroRatio = ADMIT_MAX_VIS_GYRO_RATIO
            )
        } else {
            null
        }

        val anchor = anchorFrame
        if (admittedPair == null && anchor != null && anchor !== prev) {
            val anchorDt = ((cur.expBootNanos - anchor.expBootNanos) * 1e-9).toFloat()
            if (anchorDt > MAX_ANCHOR_DT_SEC ||
                abs(cur.pitchDeg - anchor.pitchDeg) >= MAX_PITCH_STEP_DEG ||
                abs(cur.yawDeg - anchor.yawDeg) >= MAX_YAW_STEP_DEG
            ) {
                anchorFrame = cur
            } else if (anchorDt >= MIN_DT_SEC) {
                admittedPair = tryBuildMotionPair(
                    from = anchor,
                    to = cur,
                    rawGyroBuffer = rawGyroBuffer,
                    maxDtSec = MAX_ANCHOR_DT_SEC,
                    minAngleRad = MIN_ANCHOR_ANGLE_RAD,
                    minCosAlign = MIN_ANCHOR_COS_ALIGN,
                    minVisGyroRatio = ANCHOR_MIN_VIS_GYRO_RATIO,
                    maxVisGyroRatio = ANCHOR_MAX_VIS_GYRO_RATIO
                )
            }
        }

        if (anchorFrame == null) {
            anchorFrame = cur
        }

        val pair = admittedPair ?: return
        anchorFrame = cur
        if (pairs.size >= MAX_PAIRS) {
            pairs.removeFirst()
        }
        pairs.addLast(pair)

        solveParameters()
    }

    private fun tryBuildMotionPair(
        from: PrevFrame,
        to: PrevFrame,
        rawGyroBuffer: RawGyroRingBuffer,
        maxDtSec: Float,
        minAngleRad: Float,
        minCosAlign: Float,
        minVisGyroRatio: Float,
        maxVisGyroRatio: Float
    ): MotionPair? {
        val dtSec = ((to.expBootNanos - from.expBootNanos) * 1e-9).toFloat()
        if (dtSec !in MIN_DT_SEC..maxDtSec) return null
        if (abs(to.pitchDeg - from.pitchDeg) >= MAX_PITCH_STEP_DEG) return null
        if (abs(to.yawDeg - from.yawDeg) >= MAX_YAW_STEP_DEG) return null

        // Require sufficient gyro buffer coverage across EVERY candidate shift so boundary
        // truncation never biases lagOffsetMs selection, and check gyro-ray consistency so
        // head-translation sweeps with hand micro-tremor are rejected cleanly.
        val drxNom = to.rxNom - from.rxNom
        val dryNom = to.ryNom - from.ryNom
        val visNorm = hypot(drxNom.toDouble(), dryNom.toDouble()).toFloat()
        if (visNorm < 1e-4f) return null

        var maxAngleRad = 0f
        var maxShiftGyroRayNorm = 0f
        var anyShiftAligned = false
        var bestShiftCos = -1f
        val startVec = Vec3(from.rxNom, from.ryNom, 1.0f)
        val shiftInvQuats = Array(SHIFTS_MS.size) { si ->
            val shiftNs = SHIFTS_MS[si] * 1_000_000L
            val fromNs = from.expBootNanos + shiftNs
            val toNs = to.expBootNanos + shiftNs
            if (fromNs <= 0L || toNs <= fromNs) return null
            val res = rawGyroBuffer.integrateDeltaQuat(fromNs, toNs)
            if (res.intervalsIntegrated <= 0 || res.coverageRatio < MIN_GYRO_COVERAGE) {
                return null
            }
            if (res.angleRad > maxAngleRad) maxAngleRad = res.angleRad
            val qConj = res.deltaQuat.conjugate()
            val vRot = qConj.rotate(startVec)
            if (vRot.z > 0.1f) {
                val drxG = vRot.x / vRot.z - from.rxNom
                val dryG = vRot.y / vRot.z - from.ryNom
                val dot = drxNom * drxG + dryNom * dryG
                if (dot > 0f) {
                    anyShiftAligned = true
                }
                val gyroRayNorm = hypot(drxG.toDouble(), dryG.toDouble()).toFloat()
                if (gyroRayNorm > maxShiftGyroRayNorm) maxShiftGyroRayNorm = gyroRayNorm
                if (gyroRayNorm > 1e-3f) {
                    val cosAlign = dot / (visNorm * gyroRayNorm)
                    if (cosAlign > bestShiftCos) bestShiftCos = cosAlign
                }
            }
            qConj
        }
        if (maxAngleRad < minAngleRad || !anyShiftAligned) {
            return null
        }
        if (maxShiftGyroRayNorm < 1e-3f) return null
        if (minCosAlign > 0f && bestShiftCos < minCosAlign) return null
        val visGyroRatio = visNorm / maxShiftGyroRayNorm
        if (visGyroRatio !in minVisGyroRatio..maxVisGyroRatio) {
            return null
        }

        return MotionPair(
            rx0 = from.rxNom,
            ry0 = from.ryNom,
            drxNom = drxNom,
            dryNom = dryNom,
            shiftInvQuats = shiftInvQuats
        )
    }

    private fun solveForShift(shiftIdx: Int): Pair<Float, Double> {
        var kf = 1.0f
        val ratios = FloatArray(pairs.size * 2)

        for (iter in 0 until 2) {
            var n = 0
            for (p in pairs) {
                val qc = p.shiftInvQuats[shiftIdx]
                val rxStart = p.rx0 / kf
                val ryStart = p.ry0 / kf
                val v1 = qc.rotate(Vec3(rxStart, ryStart, 1.0f))
                if (v1.z <= 0.1f) continue
                val drxG = v1.x / v1.z - rxStart
                val dryG = v1.y / v1.z - ryStart
                if (abs(drxG) >= MIN_EXCITED_RAY_RAD && p.drxNom * drxG > 0f) {
                    val ratio = p.drxNom / drxG
                    if (ratio in MIN_RATIO..MAX_RATIO) {
                        ratios[n++] = ratio
                    }
                }
                if (abs(dryG) >= MIN_EXCITED_RAY_RAD && p.dryNom * dryG > 0f) {
                    val ratio = p.dryNom / dryG
                    if (ratio in MIN_RATIO..MAX_RATIO) {
                        ratios[n++] = ratio
                    }
                }
            }
            if (n >= 4) {
                kf = median(ratios, n).coerceIn(K_MIN, K_MAX)
            }
        }

        var sumErr = 0.0
        var count = 0
        for (p in pairs) {
            val qc = p.shiftInvQuats[shiftIdx]
            val rxStart = p.rx0 / kf
            val ryStart = p.ry0 / kf
            val v1 = qc.rotate(Vec3(rxStart, ryStart, 1.0f))
            if (v1.z <= 0.1f) continue
            val drxG = v1.x / v1.z - rxStart
            val dryG = v1.y / v1.z - ryStart
            if (hypot(drxG.toDouble(), dryG.toDouble()) >= MIN_EXCITED_RAY_RAD) {
                val ex = p.drxNom / kf - drxG
                val ey = p.dryNom / kf - dryG
                val e = min(hypot(ex.toDouble(), ey.toDouble()), HUBER_RAD.toDouble())
                sumErr += e
                count++
            }
        }
        val score = if (count >= 4) sumErr / count else Double.POSITIVE_INFINITY
        return kf to score
    }

    private fun solveParameters() {
        val minPairs = if (currentCalibratedLens) 10 else 6
        if (pairs.size < minPairs) return

        val results = Array(SHIFTS_MS.size) { si -> solveForShift(si) }
        val zeroScore = results[ZERO_SHIFT_INDEX].second

        var bestIdx = ZERO_SHIFT_INDEX
        var bestScore = zeroScore
        for (si in results.indices) {
            val sc = results[si].second
            if (sc < bestScore) {
                bestScore = sc
                bestIdx = si
            }
        }

        // Hysteresis: require >= 10% improvement over 0 ms before adopting a non-zero lag offset.
        val chosenIdx = if (bestIdx != ZERO_SHIFT_INDEX &&
            zeroScore.isFinite() &&
            bestScore < zeroScore * 0.90
        ) {
            bestIdx
        } else {
            ZERO_SHIFT_INDEX
        }

        val chosen = results[chosenIdx]
        if (!chosen.second.isFinite()) return

        val deadband = if (currentCalibratedLens) 0.04f else 0.025f
        val newKf = if (abs(chosen.first - 1.0f) <= deadband) 1.0f else chosen.first

        currentLagOffsetMs = SHIFTS_MS[chosenIdx].toFloat()
        currentKf = newKf
        currentSource = CalibrationSource.CONVERGED
    }

    private fun median(buf: FloatArray, count: Int): Float {
        val copy = buf.copyOf(count)
        copy.sort()
        val mid = count / 2
        return if (count % 2 == 1) copy[mid] else 0.5f * (copy[mid - 1] + copy[mid])
    }
}
