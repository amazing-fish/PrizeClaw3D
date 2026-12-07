package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * Monocular 3D eye-position solver from MediaPipe Face Landmarker Iris centers
 * (#468, #473), calibrated front-camera intrinsics, and anthropometric IPD (63mm).
 *
 * Includes yaw/pitch foreshortening compensation via MediaPipe's facial transformation
 * rotation matrix so viewing at ±35° does not cause artificial Z-depth inflation.
 */
object EyePositionSolver {

    /** Average human adult interpupillary distance in meters (63mm). */
    const val DEFAULT_IPD_METERS: Float = 0.063f

    /** Average human iris diameter in meters (11.7mm), used as fallback/sanity reference. */
    const val DEFAULT_IRIS_DIAMETER_METERS: Float = 0.0117f

    const val LEFT_IRIS_CENTER_INDEX: Int = 468
    const val RIGHT_IRIS_CENTER_INDEX: Int = 473

    data class EyeSolveResult(
        /** 3D eye midpoint in physical screen-center right-handed coordinates (meters). */
        val eyeScreenMeters: Vec3,
        /** Raw solved depth along camera optical axis Z_c (meters). */
        val depthMeters: Float,
        /** Confidence in [0, 1] reflecting geometric conditioning. */
        val confidence: Float,
        /** True when MediaPipe face rotation matrix was used to undo yaw foreshortening. */
        val usedForeshorteningCompensation: Boolean
    )

    /**
     * Solves physical 3D eye position relative to the screen center.
     *
     * @param intrinsics Calibrated pinhole intrinsics in the upright analysis image frame.
     * @param leftIrisNormU Normalized X in [0, 1] of iris #468 in the analysis image.
     * @param leftIrisNormV Normalized Y in [0, 1] of iris #468 in the analysis image.
     * @param rightIrisNormU Normalized X in [0, 1] of iris #473 in the analysis image.
     * @param rightIrisNormV Normalized Y in [0, 1] of iris #473 in the analysis image.
     * @param faceTransformColumnMajor4x4 Optional 4x4 column-major MediaPipe facial transformation matrix.
     * @param avgIrisDiameterPx Optional average iris diameter in pixels (from landmarks 469-472 / 474-477).
     * @param cameraOffsetFromScreenMeters Physical front-camera offset relative to screen center (meters).
     * @param imageHorizontallyMirrored True if the analysis image was mirrored like a selfie preview.
     * @param ipdMeters Anthropometric IPD in meters (default 0.063m).
     */
    fun solve(
        intrinsics: CameraIntrinsics,
        leftIrisNormU: Float,
        leftIrisNormV: Float,
        rightIrisNormU: Float,
        rightIrisNormV: Float,
        faceTransformColumnMajor4x4: FloatArray? = null,
        avgIrisDiameterPx: Float? = null,
        cameraOffsetFromScreenMeters: Vec3 = Vec3.ZERO,
        imageHorizontallyMirrored: Boolean = false,
        ipdMeters: Float = DEFAULT_IPD_METERS
    ): EyeSolveResult? {
        val uL = leftIrisNormU * intrinsics.imageWidthPx
        val vL = leftIrisNormV * intrinsics.imageHeightPx
        val uR = rightIrisNormU * intrinsics.imageWidthPx
        val vR = rightIrisNormV * intrinsics.imageHeightPx

        // Normalized camera rays (image-plane coordinates before depth scaling)
        val rxL = (uL - intrinsics.cx) / intrinsics.fx
        val ryL = (vL - intrinsics.cy) / intrinsics.fy
        val rxR = (uR - intrinsics.cx) / intrinsics.fx
        val ryR = (vR - intrinsics.cy) / intrinsics.fy

        val rxMid = 0.5f * (rxL + rxR)
        val ryMid = 0.5f * (ryL + ryR)

        val ax = rxR - rxL
        val ay = ryR - ryL
        val raySpan = hypot(ax.toDouble(), ay.toDouble()).toFloat()
        if (raySpan < 1e-4f) {
            return null
        }

        // Compute depth Z_c with optional head-yaw foreshortening compensation.
        var usedForeshortening = false
        var zCam: Float

        val eyeUnitAxis = extractInterOcularUnitVector(faceTransformColumnMajor4x4)
        if (eyeUnitAxis != null) {
            // In image space, P_R - P_L = IPD * u_eye.
            // Perspective projection yields:
            //   Z * (r_R,xy - r_L,xy) ≈ IPD * (u_eye,xy - u_eye,z * r_mid,xy)
            // Note: MediaPipe's canonical face transform uses Y-up, -Z-forward; convert to
            // image-down (+v), +Z-depth frame: ux_img = ux, uy_img = -uy, uz_img = -uz.
            val uxImg = if (imageHorizontallyMirrored) -eyeUnitAxis.x else eyeUnitAxis.x
            val uyImg = -eyeUnitAxis.y
            val uzImg = -eyeUnitAxis.z

            val bx = ipdMeters * (uxImg - uzImg * rxMid)
            val by = ipdMeters * (uyImg - uzImg * ryMid)
            val bNorm = hypot(bx.toDouble(), by.toDouble()).toFloat()

            // Guard against extreme profile (> 60° yaw) where projected IPD collapses.
            val projectedRatio = bNorm / ipdMeters
            if (projectedRatio > 0.45f) {
                zCam = bNorm / raySpan
                usedForeshortening = true
            } else {
                zCam = ipdMeters / raySpan
            }
        } else {
            zCam = ipdMeters / raySpan
        }

        // Cross-check with iris diameter when available (guards against wild landmark glitches).
        var confidence = 1.0f
        if (avgIrisDiameterPx != null && avgIrisDiameterPx > 2.5f) {
            val fAvg = 0.5f * (intrinsics.fx + intrinsics.fy)
            val zIris = (DEFAULT_IRIS_DIAMETER_METERS * fAvg) / avgIrisDiameterPx
            val relDiff = kotlin.math.abs(zCam - zIris) / zCam.coerceAtLeast(0.1f)
            if (relDiff > 0.35f) {
                // Blend cautiously if IPD and iris estimates disagree significantly.
                zCam = 0.75f * zCam + 0.25f * zIris
                confidence *= 0.75f
            }
        }

        if (!zCam.isFinite() || zCam < 0.12f || zCam > 1.80f) {
            return null
        }
        val clampedZ = zCam.coerceIn(0.18f, 1.20f)

        // Convert normalized image midpoint into physical camera-frame right-handed coordinates:
        // +X: viewer's right, +Y: viewer's up, +Z: out of screen toward viewer.
        // Non-mirrored front camera: moving viewer RIGHT (+X) shifts image left (u < cx) -> negate X.
        // Moving viewer UP (+Y) shifts image up (v < cy) -> negate Y.
        val xSign = if (imageHorizontallyMirrored) 1f else -1f
        val xCam = xSign * rxMid * clampedZ
        val yCam = -ryMid * clampedZ

        val eyeScreen = Vec3(xCam, yCam, clampedZ) + cameraOffsetFromScreenMeters
        return EyeSolveResult(
            eyeScreenMeters = eyeScreen,
            depthMeters = clampedZ,
            confidence = confidence.coerceIn(0.1f, 1.0f),
            usedForeshorteningCompensation = usedForeshortening
        )
    }

    private fun extractInterOcularUnitVector(matrix4x4: FloatArray?): Vec3? {
        if (matrix4x4 == null || matrix4x4.size < 16) return null
        // Column 0 of column-major 4x4 facial transformation matrix is canonical face +X (left->right).
        val vx = matrix4x4[0]
        val vy = matrix4x4[1]
        val vz = matrix4x4[2]
        val len = sqrt(vx * vx + vy * vy + vz * vz)
        if (!len.isFinite() || len < 0.5f || len > 1.5f) return null
        return Vec3(vx / len, vy / len, vz / len)
    }
}
