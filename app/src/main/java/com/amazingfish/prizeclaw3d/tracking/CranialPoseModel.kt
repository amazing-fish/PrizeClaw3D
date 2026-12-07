package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.abs
import kotlin.math.asin

/**
 * Normalized `[0, 1]` 2D image coordinate in the upright portrait analysis frame.
 */
data class Landmark2D(val u: Float, val v: Float)

/**
 * High-level tracking regime reported by [EyePositionSolver] for HUD diagnostics and
 * anisotropic EKF noise scaling.
 */
enum class EyeTrackingMode {
    BINOCULAR,
    SINGLE_EYE_LEFT,
    SINGLE_EYE_RIGHT,
    CRANIAL_PNP
}

/**
 * Compact cranial + iris + eyelid landmark bundle extracted from MediaPipe Face Landmarker (478 pts).
 * Pure Kotlin (no Android/MediaPipe dependency) so real-device traces can be replayed
 * deterministically inside JVM unit tests.
 *
 * Canonical MediaPipe indices:
 *  - Left eye group  (group A): iris #468 (#469..#472), outer #33, inner #133, lids #159/#145
 *  - Right eye group (group B): iris #473 (#474..#477), inner #362, outer #263, lids #386/#374
 *  - Rigid cranial anchors: nasion #168, nose bridge #6, mid-bridge #197, glabella #151
 */
data class FaceObservation(
    val leftIris: Landmark2D,
    val rightIris: Landmark2D,
    val leftIrisDiamPx: Float? = null,
    val rightIrisDiamPx: Float? = null,
    val leftOuterCorner: Landmark2D? = null,
    val leftInnerCorner: Landmark2D? = null,
    val rightInnerCorner: Landmark2D? = null,
    val rightOuterCorner: Landmark2D? = null,
    val nasion: Landmark2D? = null,
    val noseBridge: Landmark2D? = null,
    val glabella: Landmark2D? = null,
    val faceTransformColumnMajor4x4: FloatArray? = null,
    val midBridge: Landmark2D? = null,
    val leftUpperLid: Landmark2D? = null,
    val leftLowerLid: Landmark2D? = null,
    val rightUpperLid: Landmark2D? = null,
    val rightLowerLid: Landmark2D? = null
) {
    companion object {
        const val LM_LEFT_OUTER_CORNER = 33
        const val LM_LEFT_INNER_CORNER = 133
        const val LM_RIGHT_INNER_CORNER = 362
        const val LM_RIGHT_OUTER_CORNER = 263
        const val LM_NASION = 168
        const val LM_NOSE_BRIDGE = 6
        const val LM_GLABELLA = 151
        const val LM_MID_BRIDGE = 197
        const val LM_LEFT_UPPER_LID = 159
        const val LM_LEFT_LOWER_LID = 145
        const val LM_RIGHT_UPPER_LID = 386
        const val LM_RIGHT_LOWER_LID = 374
    }
}

/**
 * Online user-specific anatomical calibrator.
 *
 * During frontal viewing (`|yaw| < 12 deg`, `|pitch| < 12 deg`, eyes open), measures and smoothly
 * converges each user's:
 *  1. Physical iris diameter (compensating individual anatomy + MediaPipe contour bias),
 *  2. Baseline left/right eye-socket widths (for detecting side-profile aperture collapse),
 *  3. Rigid 3D cranial anchor coordinates (`#33, #133, #362, #263, #168, #6, #197, #151`) in
 *     face-local metric coordinates relative to the 3D bony eye-corner midpoint.
 *
 * Also maintains an EMA-smoothed orthonormal face basis `(sX, sY, sFwd)` so noisy single-frame
 * MediaPipe rotation jitter does not whip cranial lever arms or single-eye weights.
 */
class UserFaceCalibrator(
    val ipdMeters: Float = EyePositionSolver.DEFAULT_IPD_METERS
) {
    private val halfIpd = ipdMeters * 0.5f

    // Anthropometric default face-local anchors (meters), refined online during frontal frames.
    var irisDiameterMeters: Float = EyePositionSolver.DEFAULT_IRIS_DIAMETER_METERS
        private set

    var leftEyeSpanMeters: Float = 0.029f
        private set
    var rightEyeSpanMeters: Float = 0.029f
        private set

    var leftOuterAnchor: Vec3 = Vec3(-halfIpd - 0.0145f, 0.000f, -0.007f)
        private set
    var leftInnerAnchor: Vec3 = Vec3(-halfIpd + 0.0145f, -0.001f, 0.002f)
        private set
    var rightInnerAnchor: Vec3 = Vec3(+halfIpd - 0.0145f, -0.001f, 0.002f)
        private set
    var rightOuterAnchor: Vec3 = Vec3(+halfIpd + 0.0145f, 0.000f, -0.007f)
        private set
    var nasionAnchor: Vec3 = Vec3(0.0f, 0.004f, 0.008f)
        private set
    var noseBridgeAnchor: Vec3 = Vec3(0.0f, -0.013f, 0.015f)
        private set
    var midBridgeAnchor: Vec3 = Vec3(0.0f, -0.005f, 0.012f)
        private set
    var glabellaAnchor: Vec3 = Vec3(0.0f, 0.028f, 0.006f)
        private set

    var frontalSampleCount: Int = 0
        private set

    /**
     * Sign (+1 or -1) aligning MediaPipe canonical column-0 to `leftIris (#468) -> rightIris (#473)`.
     * Locked only during clear frontal binocular frames so an occluded far eye crossing the
     * nose bridge at 40 deg side profile can NEVER invert the face basis or yaw sign!
     */
    var faceAxisSign: Float = 1f
        private set
    private var faceAxisSignLocked: Boolean = false

    // Smoothed orthonormal face basis across camera frames to suppress rotation jitter.
    private var smoothedSx: Vec3 = Vec3.UNIT_X
    private var smoothedSy: Vec3 = Vec3.UNIT_Y
    private var hasSmoothedBasis: Boolean = false

    fun isCalibrated(): Boolean = frontalSampleCount >= 8

    fun reset() {
        irisDiameterMeters = EyePositionSolver.DEFAULT_IRIS_DIAMETER_METERS
        leftEyeSpanMeters = 0.029f
        rightEyeSpanMeters = 0.029f
        leftOuterAnchor = Vec3(-halfIpd - 0.0145f, 0.000f, -0.007f)
        leftInnerAnchor = Vec3(-halfIpd + 0.0145f, -0.001f, 0.002f)
        rightInnerAnchor = Vec3(+halfIpd - 0.0145f, -0.001f, 0.002f)
        rightOuterAnchor = Vec3(+halfIpd + 0.0145f, 0.000f, -0.007f)
        nasionAnchor = Vec3(0.0f, 0.004f, 0.008f)
        noseBridgeAnchor = Vec3(0.0f, -0.013f, 0.015f)
        midBridgeAnchor = Vec3(0.0f, -0.005f, 0.012f)
        glabellaAnchor = Vec3(0.0f, 0.028f, 0.006f)
        frontalSampleCount = 0
        faceAxisSign = 1f
        faceAxisSignLocked = false
        smoothedSx = Vec3.UNIT_X
        smoothedSy = Vec3.UNIT_Y
        hasSmoothedBasis = false
    }

    internal fun lockFaceAxisSignIfFrontal(rawSxX: Float, rawSxZ: Float, obsDeltaRayX: Float) {
        if (faceAxisSignLocked) return
        if (abs(rawSxZ) < 0.30f && abs(rawSxX) > 0.70f && abs(obsDeltaRayX) > 0.04f) {
            faceAxisSign = if (rawSxX * obsDeltaRayX >= 0f) 1f else -1f
            faceAxisSignLocked = true
        }
    }

    /**
     * Smooths the extracted [FaceBasisInScreen] rotation via vector EMA + Gram-Schmidt
     * re-orthonormalization to attenuate single-frame MediaPipe matrix jitter before
     * projecting rigid cranial lever arms or evaluating far-eye yaw attenuation.
     */
    internal fun smoothBasis(
        rawBasis: FaceBasisInScreen,
        stillAlpha: Float = 0.35f,
        movingAlpha: Float = 0.92f
    ): FaceBasisInScreen {
        if (!rawBasis.fromFaceMatrix) return rawBasis
        if (!hasSmoothedBasis) {
            smoothedSx = rawBasis.sX
            smoothedSy = rawBasis.sY
            hasSmoothedBasis = true
            return rawBasis
        }

        val chord = maxOf(
            (rawBasis.sX - smoothedSx).length(),
            (rawBasis.sY - smoothedSy).length()
        )
        val deltaDeg = Math.toDegrees(chord.toDouble()).toFloat()
        val u = ((deltaDeg - 0.30f) / 0.80f).coerceIn(0f, 1f)
        val s = u * u * (3f - 2f * u)
        val alpha = stillAlpha + (movingAlpha - stillAlpha) * s

        val sx = Vec3.lerp(smoothedSx, rawBasis.sX, alpha).normalized()
        val syRaw = Vec3.lerp(smoothedSy, rawBasis.sY, alpha)
        val syOrtho = (syRaw - sx * syRaw.dot(sx))
        val sy = if (syOrtho.lengthSquared() > 1e-6f) syOrtho.normalized() else rawBasis.sY
        var sfwd = sx.cross(sy).normalized()
        if (sfwd.z > 0f) sfwd = -sfwd

        smoothedSx = sx
        smoothedSy = sy

        val yawRad = asin(sx.z.coerceIn(-0.98f, 0.98f))
        val pitchRad = asin(sy.z.coerceIn(-0.98f, 0.98f))
        return FaceBasisInScreen(
            sX = sx,
            sY = sy,
            sFwd = sfwd,
            yawDeg = Math.toDegrees(yawRad.toDouble()).toFloat(),
            pitchDeg = Math.toDegrees(pitchRad.toDouble()).toFloat(),
            fromFaceMatrix = true
        )
    }

    /**
     * Updates the user's rigid cranial model from a verified frontal binocular observation.
     */
    internal fun updateFromFrontalFrame(
        obs: FaceObservation,
        intrinsics: CameraIntrinsics,
        xSign: Float,
        eyeMidCam: Vec3,
        sX: Vec3,
        sY: Vec3,
        sFwd: Vec3
    ) {
        val alpha = if (frontalSampleCount < 15) 0.22f else 0.03f
        val zMid = eyeMidCam.z

        // 1. Calibrate user's effective iris diameter in meters against binocular IPD depth.
        val fAvg = 0.5f * (intrinsics.fx + intrinsics.fy)
        val diamSamples = ArrayList<Float>(2)
        obs.leftIrisDiamPx?.takeIf { it in 3.0f..60.0f }?.let { dPx ->
            val dM = (dPx * zMid) / fAvg
            if (dM in 0.0095f..0.0145f) diamSamples.add(dM)
        }
        obs.rightIrisDiamPx?.takeIf { it in 3.0f..60.0f }?.let { dPx ->
            val dM = (dPx * zMid) / fAvg
            if (dM in 0.0095f..0.0145f) diamSamples.add(dM)
        }
        if (diamSamples.isNotEmpty()) {
            val meanDiam = diamSamples.sum() / diamSamples.size
            irisDiameterMeters = lerpClamp(irisDiameterMeters, meanDiam, alpha, 0.0102f, 0.0134f)
        }

        // Helper: project a 2D frontal landmark onto the tilted face plane `(P - eyeMidCam) · sFwd = pzFixed`.
        fun projectLandmarkToFaceLocal(lm: Landmark2D, pzFixed: Float): Vec3? {
            val rayX = xSign * ((lm.u * intrinsics.imageWidthPx - intrinsics.cx) / intrinsics.fx)
            val rayY = -((lm.v * intrinsics.imageHeightPx - intrinsics.cy) / intrinsics.fy)
            val denom = rayX * sFwd.x + rayY * sFwd.y + sFwd.z
            if (!denom.isFinite() || denom > -0.25f) return null
            val zPt = ((eyeMidCam.dot(sFwd) + pzFixed) / denom).coerceIn(0.15f, 1.50f)
            val relScreen = Vec3(
                rayX * zPt - eyeMidCam.x,
                rayY * zPt - eyeMidCam.y,
                zPt - zMid
            )
            val px = relScreen.dot(sX)
            val py = relScreen.dot(sY)
            if (!px.isFinite() || !py.isFinite() || abs(px) > 0.09f || abs(py) > 0.09f) return null
            return Vec3(px, py, pzFixed)
        }

        obs.leftOuterCorner?.let { lm ->
            projectLandmarkToFaceLocal(lm, leftOuterAnchor.z)?.let { p ->
                if (p.x in (-halfIpd - 0.026f)..(-halfIpd - 0.005f)) {
                    leftOuterAnchor = Vec3.lerp(leftOuterAnchor, p, alpha)
                }
            }
        }
        obs.leftInnerCorner?.let { lm ->
            projectLandmarkToFaceLocal(lm, leftInnerAnchor.z)?.let { p ->
                if (p.x in (-halfIpd + 0.005f)..(-0.004f)) {
                    leftInnerAnchor = Vec3.lerp(leftInnerAnchor, p, alpha)
                }
            }
        }
        obs.rightInnerCorner?.let { lm ->
            projectLandmarkToFaceLocal(lm, rightInnerAnchor.z)?.let { p ->
                if (p.x in (0.004f)..(halfIpd - 0.005f)) {
                    rightInnerAnchor = Vec3.lerp(rightInnerAnchor, p, alpha)
                }
            }
        }
        obs.rightOuterCorner?.let { lm ->
            projectLandmarkToFaceLocal(lm, rightOuterAnchor.z)?.let { p ->
                if (p.x in (halfIpd + 0.005f)..(halfIpd + 0.026f)) {
                    rightOuterAnchor = Vec3.lerp(rightOuterAnchor, p, alpha)
                }
            }
        }
        obs.nasion?.let { lm ->
            projectLandmarkToFaceLocal(lm, nasionAnchor.z)?.let { p ->
                if (abs(p.x) < 0.012f && p.y in -0.015f..0.025f) {
                    nasionAnchor = Vec3.lerp(nasionAnchor, p, alpha)
                }
            }
        }
        obs.noseBridge?.let { lm ->
            projectLandmarkToFaceLocal(lm, noseBridgeAnchor.z)?.let { p ->
                if (abs(p.x) < 0.014f && p.y in -0.035f..0.005f) {
                    noseBridgeAnchor = Vec3.lerp(noseBridgeAnchor, p, alpha)
                }
            }
        }
        obs.midBridge?.let { lm ->
            projectLandmarkToFaceLocal(lm, midBridgeAnchor.z)?.let { p ->
                if (abs(p.x) < 0.014f && p.y in -0.025f..0.015f) {
                    midBridgeAnchor = Vec3.lerp(midBridgeAnchor, p, alpha)
                }
            }
        }
        obs.glabella?.let { lm ->
            projectLandmarkToFaceLocal(lm, glabellaAnchor.z)?.let { p ->
                if (abs(p.x) < 0.016f && p.y in 0.010f..0.055f) {
                    glabellaAnchor = Vec3.lerp(glabellaAnchor, p, alpha)
                }
            }
        }

        // 2. Calibrate baseline eye-socket widths for occlusion ratio detection.
        val spanL = abs(leftInnerAnchor.x - leftOuterAnchor.x)
        val spanR = abs(rightOuterAnchor.x - rightInnerAnchor.x)
        if (spanL in 0.018f..0.042f) {
            leftEyeSpanMeters = lerpClamp(leftEyeSpanMeters, spanL, alpha, 0.018f, 0.042f)
        }
        if (spanR in 0.018f..0.042f) {
            rightEyeSpanMeters = lerpClamp(rightEyeSpanMeters, spanR, alpha, 0.018f, 0.042f)
        }

        frontalSampleCount++
    }

    private fun lerpClamp(cur: Float, target: Float, alpha: Float, minVal: Float, maxVal: Float): Float {
        return (cur + (target - cur) * alpha).coerceIn(minVal, maxVal)
    }
}

/**
 * Pure-Kotlin 3x3 symmetric positive-definite linear system solver (Cramer's rule in Double)
 * used by the weighted linear cranial PnP solver (~40 FLOPs, zero allocations).
 */
internal object SymmetricSolver3x3 {
    /**
     * Solves `H * x = g` where `H` is symmetric:
     * `[h00 h01 h02; h01 h11 h12; h02 h12 h22]`.
     */
    fun solve(
        h00: Double, h01: Double, h02: Double,
        h11: Double, h12: Double, h22: Double,
        g0: Double, g1: Double, g2: Double
    ): Vec3? {
        val c00 = h11 * h22 - h12 * h12
        val c01 = h02 * h12 - h01 * h22
        val c02 = h01 * h12 - h02 * h11
        val det = h00 * c00 + h01 * c01 + h02 * c02
        if (!det.isFinite() || abs(det) < 1e-12) return null

        val c11 = h00 * h22 - h02 * h02
        val c12 = h01 * h02 - h00 * h12
        val c22 = h00 * h11 - h01 * h01

        val invDet = 1.0 / det
        val x = (c00 * g0 + c01 * g1 + c02 * g2) * invDet
        val y = (c01 * g0 + c11 * g1 + c12 * g2) * invDet
        val z = (c02 * g0 + c12 * g1 + c22 * g2) * invDet
        if (!x.isFinite() || !y.isFinite() || !z.isFinite()) return null
        return Vec3(x.toFloat(), y.toFloat(), z.toFloat())
    }
}

/**
 * Helper to extract an orthonormal face basis `(sX, sY, sFwd)` in physical screen-camera
 * right-handed coordinates (`+X` viewer right, `+Y` viewer up, `+Z` toward viewer) from
 * MediaPipe's column-major 4x4 facial transformation matrix.
 */
internal data class FaceBasisInScreen(
    /** Unit vector from left iris (#468) to right iris (#473) in screen frame. */
    val sX: Vec3,
    /** Cranial up unit vector in screen frame. */
    val sY: Vec3,
    /** Unit vector pointing out of the face toward the camera (negative Z_screen head-on). */
    val sFwd: Vec3,
    /** Signed yaw in degrees: positive -> right iris (#473) farther from camera; negative -> left iris (#468) farther. */
    val yawDeg: Float,
    /** Signed pitch in degrees. */
    val pitchDeg: Float,
    /** True when extracted from a valid MediaPipe 4x4 matrix. */
    val fromFaceMatrix: Boolean
) {
    companion object {
        fun extract(
            faceTransformColumnMajor4x4: FloatArray?,
            obsDeltaRayX: Float,
            imageHorizontallyMirrored: Boolean,
            calibrator: UserFaceCalibrator? = null
        ): FaceBasisInScreen {
            if (faceTransformColumnMajor4x4 != null && faceTransformColumnMajor4x4.size >= 16) {
                val mxSign = if (imageHorizontallyMirrored) 1f else -1f
                val rawX = Vec3(
                    mxSign * faceTransformColumnMajor4x4[0],
                    faceTransformColumnMajor4x4[1],
                    -faceTransformColumnMajor4x4[2]
                )
                val rawY = Vec3(
                    mxSign * faceTransformColumnMajor4x4[4],
                    faceTransformColumnMajor4x4[5],
                    -faceTransformColumnMajor4x4[6]
                )
                val lenX = rawX.length()
                val lenY = rawY.length()
                if (lenX in 0.5f..1.5f && lenY in 0.5f..1.5f) {
                    val unitRawX = rawX / lenX
                    calibrator?.lockFaceAxisSignIfFrontal(unitRawX.x, unitRawX.z, obsDeltaRayX)
                    val axisSign = calibrator?.faceAxisSign ?: (if (abs(unitRawX.z) < 0.30f && unitRawX.x * obsDeltaRayX < 0f) -1f else 1f)
                    val sx = unitRawX * axisSign
                    var sy = rawY / lenY
                    if (sy.y < 0f) sy = -sy
                    sy = (sy - sx * sy.dot(sx)).normalized()
                    var sfwd = sx.cross(sy).normalized()
                    if (sfwd.z > 0f) sfwd = -sfwd

                    val yawRad = asin(sx.z.coerceIn(-0.98f, 0.98f))
                    val pitchRad = asin(sy.z.coerceIn(-0.98f, 0.98f))
                    return FaceBasisInScreen(
                        sX = sx,
                        sY = sy,
                        sFwd = sfwd,
                        yawDeg = Math.toDegrees(yawRad.toDouble()).toFloat(),
                        pitchDeg = Math.toDegrees(pitchRad.toDouble()).toFloat(),
                        fromFaceMatrix = true
                    )
                }
            }

            val dirX = calibrator?.faceAxisSign ?: (if (obsDeltaRayX < 0f) -1f else 1f)
            val sx = Vec3(dirX, 0f, 0f)
            val sy = Vec3(0f, 1f, 0f)
            val sfwd = Vec3(0f, 0f, -1f)
            return FaceBasisInScreen(sx, sy, sfwd, 0f, 0f, fromFaceMatrix = false)
        }
    }
}
