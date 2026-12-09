package com.amazingfish.prizeclaw3d.tracking

import com.amazingfish.prizeclaw3d.math.Vec3
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * Monocular 3D eye-position solver from MediaPipe Face Landmarker rigid cranial anchors
 * (#33, #133, #362, #263, #168, #6, #197, #151), eyelid blink gates (#159/#145, #386/#374),
 * iris centers (#468, #473), calibrated front-camera intrinsics, and online user anatomical calibration.
 *
 * Key v0.5.0 first-principles upgrades:
 *  1. **Rigid Cranial Bone Anchors Primary**: Once calibrated, bony orbital corners & nasal
 *     bridge/glabella anchors carry dominant weight (2.0–3.2) while anterior iris centers
 *     are demoted to 0.45 * blinkWeight, eliminating 3D jitter from eyeball saccades and blinks
 *     even when the phone and head are completely stationary.
 *  2. **Continuous Per-Eye Occlusion + Blink Weighting**: Eyelid Aspect Ratio (EAR) blink gate,
 *     head-yaw falloff, palpebral aperture compression, nose-bridge crossing, and 1-pass rigid
 *     cranial IRLS residual guard smoothly hand off to visible near-side bone + single iris up to ±45°.
 *  3. **Smoothed Orthonormal Face Basis**: Suppresses single-frame MediaPipe matrix yaw jitter
 *     before projecting cranial lever arms.
 */
object EyePositionSolver {

    /** Average human adult interpupillary distance in meters (63mm). */
    const val DEFAULT_IPD_METERS: Float = 0.063f

    /** Average human iris diameter in meters (11.7mm), used as fallback/sanity reference. */
    const val DEFAULT_IRIS_DIAMETER_METERS: Float = 0.0117f

    const val LEFT_IRIS_CENTER_INDEX: Int = 468
    const val RIGHT_IRIS_CENTER_INDEX: Int = 473

    /** Lowest physically plausible camera distance before rejecting as degenerate PnP (7 cm). */
    const val MIN_SANITY_DEPTH_METERS: Float = 0.07f

    /** Depth floor aligned with HeadPoseFusion.minFilterZMeters so close peeks keep ray-exact oy offsets. */
    const val MIN_CLAMPED_DEPTH_METERS: Float = 0.22f

    data class EyeSolveResult(
        /** 3D eye midpoint in physical screen-center right-handed coordinates (meters). */
        val eyeScreenMeters: Vec3,
        /** Raw solved depth along camera optical axis Z_c (meters). */
        val depthMeters: Float,
        /** Confidence in [0, 1] reflecting geometric conditioning. */
        val confidence: Float,
        /** True when MediaPipe face rotation matrix was used to undo yaw foreshortening. */
        val usedForeshorteningCompensation: Boolean,
        /** Active geometric regime (Binocular vs Single-Eye Left/Right vs Cranial PnP). */
        val trackingMode: EyeTrackingMode = EyeTrackingMode.BINOCULAR,
        /** Estimated head yaw angle in degrees (positive = right eye turning away). */
        val yawDeg: Float = 0f,
        /** Continuous visibility weight of left eye (#468) in [0, 1]. */
        val leftEyeWeight: Float = 1f,
        /** Continuous visibility weight of right eye (#473) in [0, 1]. */
        val rightEyeWeight: Float = 1f,
        /** Relative depth measurement noise multiplier (>= 1.0) for the anisotropic EKF. */
        val depthNoiseScale: Float = 1f,
        /** Relative ray measurement noise multiplier (>= 1.0) for the anisotropic EKF. */
        val rayNoiseScale: Float = 1f,
        /** Estimated head pitch angle in degrees from smoothed cranial basis. */
        val pitchDeg: Float = 0f,
        /** Unclamped raw depth Z_c directly from geometric solver before [MIN_CLAMPED_DEPTH_METERS] clamp. */
        val rawSolvedDepthMeters: Float = depthMeters,
        /** True when [rawSolvedDepthMeters] hit the lower/upper depth clamp bounds. */
        val depthClamped: Boolean = false
    )

    /**
     * Backward-compatible binocular 2-iris solver (preserved for existing callers & unit tests).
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

        var usedForeshortening = false
        var zCam: Float

        val eyeUnitAxis = extractInterOcularUnitVector(faceTransformColumnMajor4x4)
        if (eyeUnitAxis != null) {
            val uxImg = if (imageHorizontallyMirrored) -eyeUnitAxis.x else eyeUnitAxis.x
            val uyImg = -eyeUnitAxis.y
            val uzImg = -eyeUnitAxis.z

            val bx = ipdMeters * (uxImg - uzImg * rxMid)
            val by = ipdMeters * (uyImg - uzImg * ryMid)
            val bNorm = hypot(bx.toDouble(), by.toDouble()).toFloat()

            val projectedRatio = bNorm / ipdMeters
            if (projectedRatio > 0.45f) {
                val safeRatio = projectedRatio.coerceIn(0.55f, 1.15f)
                zCam = (ipdMeters * safeRatio) / raySpan
                usedForeshortening = true
            } else {
                zCam = ipdMeters / raySpan
            }
        } else {
            zCam = ipdMeters / raySpan
        }

        var confidence = 1.0f
        if (avgIrisDiameterPx != null && avgIrisDiameterPx > 2.5f) {
            val fAvg = 0.5f * (intrinsics.fx + intrinsics.fy)
            val zIris = (DEFAULT_IRIS_DIAMETER_METERS * fAvg) / avgIrisDiameterPx
            val relDiff = abs(zCam - zIris) / zCam.coerceAtLeast(0.1f)
            if (relDiff > 0.35f) {
                zCam = 0.75f * zCam + 0.25f * zIris
                confidence *= 0.75f
            }
        }

        if (!zCam.isFinite() || zCam < MIN_SANITY_DEPTH_METERS || zCam > 1.80f) {
            return null
        }
        val clampedZ = zCam.coerceIn(MIN_CLAMPED_DEPTH_METERS, 1.20f)

        val xSign = if (imageHorizontallyMirrored) 1f else -1f
        val xCam = xSign * rxMid * clampedZ
        val yCam = -ryMid * clampedZ

        val eyeScreen = Vec3(xCam, yCam, clampedZ) + cameraOffsetFromScreenMeters
        return EyeSolveResult(
            eyeScreenMeters = eyeScreen,
            depthMeters = clampedZ,
            confidence = confidence.coerceIn(0.1f, 1.0f),
            usedForeshorteningCompensation = usedForeshortening,
            rawSolvedDepthMeters = zCam,
            depthClamped = clampedZ != zCam
        )
    }

    /**
     * Unified gaze/blink-immune rigid cranial PnP + single-eye occlusion-aware 3D eye solver.
     */
    fun solveWithCranialPnP(
        intrinsics: CameraIntrinsics,
        obs: FaceObservation,
        calibrator: UserFaceCalibrator,
        cameraOffsetFromScreenMeters: Vec3 = Vec3.ZERO,
        imageHorizontallyMirrored: Boolean = false,
        priorDepthMeters: Float? = null
    ): EyeSolveResult? {
        val xSign = if (imageHorizontallyMirrored) 1f else -1f

        fun toScreenRay(lm: Landmark2D): Pair<Float, Float> {
            val ax = xSign * ((lm.u * intrinsics.imageWidthPx - intrinsics.cx) / intrinsics.fx)
            val ay = -((lm.v * intrinsics.imageHeightPx - intrinsics.cy) / intrinsics.fy)
            return ax to ay
        }

        val (rayLx, rayLy) = toScreenRay(obs.leftIris)
        val (rayRx, rayRy) = toScreenRay(obs.rightIris)
        val obsDeltaRayX = rayRx - rayLx

        // 1. Extract and EMA-smooth orthonormal face basis in screen-camera coordinates.
        val rawBasis = FaceBasisInScreen.extract(
            faceTransformColumnMajor4x4 = obs.faceTransformColumnMajor4x4,
            obsDeltaRayX = obsDeltaRayX,
            imageHorizontallyMirrored = imageHorizontallyMirrored,
            calibrator = calibrator
        )
        val basis = calibrator.smoothBasis(rawBasis)

        val yawDeg = basis.yawDeg
        val absYawDeg = abs(yawDeg)

        // 2. Compute continuous per-eye visibility weights (wL for left, wR for right).
        var wL = 1.0f
        var wR = 1.0f

        // 2a. Yaw-driven smooth attenuation on the far eye (20 deg -> 1.0, 32 deg -> 0.0).
        val farEyeYawWeight = smoothFalloff(absYawDeg, startFade = 20f, zeroAt = 32f)
        if (yawDeg > 0f) {
            wR = minOf(wR, farEyeYawWeight)
        } else if (yawDeg < 0f) {
            wL = minOf(wL, farEyeYawWeight)
        }

        // 2b. Eye-socket horizontal width compression check.
        val spanL = if (obs.leftOuterCorner != null && obs.leftInnerCorner != null) {
            val (a1, b1) = toScreenRay(obs.leftOuterCorner)
            val (a2, b2) = toScreenRay(obs.leftInnerCorner)
            hypot((a2 - a1).toDouble(), (b2 - b1).toDouble()).toFloat()
        } else {
            null
        }
        val spanR = if (obs.rightOuterCorner != null && obs.rightInnerCorner != null) {
            val (a1, b1) = toScreenRay(obs.rightOuterCorner)
            val (a2, b2) = toScreenRay(obs.rightInnerCorner)
            hypot((a2 - a1).toDouble(), (b2 - b1).toDouble()).toFloat()
        } else {
            null
        }
        if (spanL != null && spanR != null && maxOf(spanL, spanR) > 1e-4f) {
            val normL = spanL / calibrator.leftEyeSpanMeters.coerceAtLeast(0.015f)
            val normR = spanR / calibrator.rightEyeSpanMeters.coerceAtLeast(0.015f)
            val maxNorm = maxOf(normL, normR)
            val ratioL = normL / maxNorm
            val ratioR = normR / maxNorm
            if (ratioL < 0.72f) {
                wL = minOf(wL, smoothRamp(ratioL, zeroAt = 0.42f, oneAt = 0.72f))
            }
            if (ratioR < 0.72f) {
                wR = minOf(wR, smoothRamp(ratioR, zeroAt = 0.42f, oneAt = 0.72f))
            }
        }

        // 2c. Eyelid Aspect Ratio (EAR) blink gate for iris centers (#468/#473).
        fun computeBlinkOpenWeight(upperLid: Landmark2D?, lowerLid: Landmark2D?, eyeSpan: Float?): Float {
            if (upperLid == null || lowerLid == null || eyeSpan == null || eyeSpan < 1e-4f) {
                return 1f
            }
            val (ux, uy) = toScreenRay(upperLid)
            val (lx, ly) = toScreenRay(lowerLid)
            val lidGap = hypot((lx - ux).toDouble(), (ly - uy).toDouble()).toFloat()
            val ear = lidGap / eyeSpan
            return smoothRamp(ear, zeroAt = 0.11f, oneAt = 0.19f)
        }
        val blinkWeightL = computeBlinkOpenWeight(obs.leftUpperLid, obs.leftLowerLid, spanL)
        val blinkWeightR = computeBlinkOpenWeight(obs.rightUpperLid, obs.rightLowerLid, spanR)

        // 2d. Nose-bridge proximity / crossing check.
        val bridgeLm = obs.nasion ?: obs.noseBridge
        if (bridgeLm != null) {
            val (rayNx, _) = toScreenRay(bridgeLm)
            val dirSign = if (basis.sX.x >= 0f) 1f else -1f
            val distL = (rayNx - rayLx) * dirSign
            val distR = (rayRx - rayNx) * dirSign
            val maxDist = maxOf(distL, distR, 1e-4f)
            if (distL <= 0.15f * maxDist) {
                wL = 0f
            } else if (distL < 0.40f * maxDist) {
                wL = minOf(wL, smoothRamp(distL / maxDist, zeroAt = 0.15f, oneAt = 0.40f))
            }
            if (distR <= 0.15f * maxDist) {
                wR = 0f
            } else if (distR < 0.40f * maxDist) {
                wR = minOf(wR, smoothRamp(distR / maxDist, zeroAt = 0.15f, oneAt = 0.40f))
            }
        }

        if (wL < 0.2f && wR < 0.2f) {
            if (yawDeg >= 0f) wL = 1.0f else wR = 1.0f
        }

        var cranialCount = 0
        if (obs.leftOuterCorner != null) cranialCount++
        if (obs.leftInnerCorner != null) cranialCount++
        if (obs.rightInnerCorner != null) cranialCount++
        if (obs.rightOuterCorner != null) cranialCount++
        if (obs.nasion != null) cranialCount++
        if (obs.noseBridge != null) cranialCount++
        if (obs.midBridge != null) cranialCount++
        if (obs.glabella != null) cranialCount++
        val hasRichCranial = cranialCount >= 4

        val halfIpd = calibrator.ipdMeters * 0.5f
        val fAvg = 0.5f * (intrinsics.fx + intrinsics.fy)
        // Smooth transition of iris weight from 2.2 (initial IPD scale lock) -> 0.45 (post-calibration bone dominance).
        val calBlend = ((calibrator.frontalSampleCount - 4) / 8f).coerceIn(0f, 1f)

        fun solveWeightedSystem(weightL: Float, weightR: Float): Vec3? {
            val minW = minOf(weightL, weightR)
            var h00 = 0.0
            var h01 = 0.0
            var h02 = 0.0
            var h11 = 0.0
            var h12 = 0.0
            var h22 = 0.0
            var g0 = 0.0
            var g1 = 0.0
            var g2 = 0.0
            var activeLandmarkCount = 0

            fun addLandmarkEquation(lm: Landmark2D?, faceLocal: Vec3, weight: Float) {
                if (lm == null || weight <= 1e-4f) return
                val (akF, bkF) = toScreenRay(lm)
                val ak = akF.toDouble()
                val bk = bkF.toDouble()
                val dx = (basis.sX.x * faceLocal.x + basis.sY.x * faceLocal.y + basis.sFwd.x * faceLocal.z).toDouble()
                val dy = (basis.sX.y * faceLocal.x + basis.sY.y * faceLocal.y + basis.sFwd.y * faceLocal.z).toDouble()
                val dz = (basis.sX.z * faceLocal.x + basis.sY.z * faceLocal.y + basis.sFwd.z * faceLocal.z).toDouble()

                val rhsX = ak * dz - dx
                val rhsY = bk * dz - dy
                val w = weight.toDouble()

                h00 += w
                h02 += -w * ak
                h22 += w * ak * ak
                g0 += w * rhsX
                g2 += -w * ak * rhsX

                h11 += w
                h12 += -w * bk
                h22 += w * bk * bk
                g1 += w * rhsY
                g2 += -w * bk * rhsY

                activeLandmarkCount++
            }

            if (hasRichCranial) {
                val irisBaseWeight = 2.2f + (0.45f - 2.2f) * calBlend
                addLandmarkEquation(obs.leftIris, Vec3(-halfIpd, 0f, 0f), irisBaseWeight * weightL * blinkWeightL)
                addLandmarkEquation(obs.rightIris, Vec3(+halfIpd, 0f, 0f), irisBaseWeight * weightR * blinkWeightR)

                val cranialBoost = if (minW > 0.85f && !calibrator.isCalibrated()) {
                    0.45f
                } else {
                    1.0f + (1.0f - minW) * 1.4f
                }
                addLandmarkEquation(obs.leftOuterCorner, calibrator.leftOuterAnchor, 3.0f * weightL * cranialBoost)
                addLandmarkEquation(obs.leftInnerCorner, calibrator.leftInnerAnchor, 3.2f * weightL * cranialBoost)
                addLandmarkEquation(obs.rightInnerCorner, calibrator.rightInnerAnchor, 3.2f * weightR * cranialBoost)
                addLandmarkEquation(obs.rightOuterCorner, calibrator.rightOuterAnchor, 3.0f * weightR * cranialBoost)
                addLandmarkEquation(obs.nasion, calibrator.nasionAnchor, 3.0f * cranialBoost)
                addLandmarkEquation(obs.glabella, calibrator.glabellaAnchor, 2.0f * cranialBoost)
                addLandmarkEquation(obs.noseBridge, calibrator.noseBridgeAnchor, 2.0f * cranialBoost)
                addLandmarkEquation(obs.midBridge, calibrator.midBridgeAnchor, 2.0f * cranialBoost)
            } else {
                addLandmarkEquation(obs.leftIris, Vec3(-halfIpd, 0f, 0f), 4.5f * weightL * blinkWeightL)
                addLandmarkEquation(obs.rightIris, Vec3(+halfIpd, 0f, 0f), 4.5f * weightR * blinkWeightR)

                val cranialBoost = if (minW > 0.85f && !calibrator.isCalibrated()) {
                    0.25f
                } else {
                    1.0f + (1.0f - minW) * 1.4f
                }
                addLandmarkEquation(obs.leftOuterCorner, calibrator.leftOuterAnchor, 1.15f * weightL * cranialBoost)
                addLandmarkEquation(obs.leftInnerCorner, calibrator.leftInnerAnchor, 0.75f * weightL * cranialBoost)
                addLandmarkEquation(obs.rightInnerCorner, calibrator.rightInnerAnchor, 0.75f * weightR * cranialBoost)
                addLandmarkEquation(obs.rightOuterCorner, calibrator.rightOuterAnchor, 1.15f * weightR * cranialBoost)
                addLandmarkEquation(obs.nasion, calibrator.nasionAnchor, 1.35f * cranialBoost)
                addLandmarkEquation(obs.glabella, calibrator.glabellaAnchor, 1.10f * cranialBoost)
                addLandmarkEquation(obs.noseBridge, calibrator.noseBridgeAnchor, 0.85f * cranialBoost)
                addLandmarkEquation(obs.midBridge, calibrator.midBridgeAnchor, 0.85f * cranialBoost)
            }

            // Visible near-eye iris diameter depth prior (only active during open-eye single-eye profile).
            var irisDepthWeightedSum = 0.0
            var irisDepthWeightSum = 0.0
            if (obs.leftIrisDiamPx != null && obs.leftIrisDiamPx > 3.0f && weightL > 0.25f && blinkWeightL > 0.5f) {
                val zIrisL = (calibrator.irisDiameterMeters * fAvg) / obs.leftIrisDiamPx
                if (zIrisL in 0.10f..1.40f) {
                    val zMidFromL = zIrisL + halfIpd * basis.sX.z
                    irisDepthWeightedSum += zMidFromL * weightL
                    irisDepthWeightSum += weightL
                }
            }
            if (obs.rightIrisDiamPx != null && obs.rightIrisDiamPx > 3.0f && weightR > 0.25f && blinkWeightR > 0.5f) {
                val zIrisR = (calibrator.irisDiameterMeters * fAvg) / obs.rightIrisDiamPx
                if (zIrisR in 0.10f..1.40f) {
                    val zMidFromR = zIrisR - halfIpd * basis.sX.z
                    irisDepthWeightedSum += zMidFromR * weightR
                    irisDepthWeightSum += weightR
                }
            }
            if (irisDepthWeightSum > 0.0) {
                val zIrisMid = irisDepthWeightedSum / irisDepthWeightSum
                val singleEyeFrac = (1.0 - minW.toDouble()).coerceIn(0.0, 1.0)
                val ramp = ((singleEyeFrac - 0.15) / 0.85).coerceIn(0.0, 1.0)
                val wIrisZ = 0.095 * ramp
                if (wIrisZ > 1e-6) {
                    h22 += wIrisZ
                    g2 += wIrisZ * zIrisMid
                }
            }

            if (priorDepthMeters != null && priorDepthMeters in 0.20f..1.10f && activeLandmarkCount <= 2) {
                val wPriorZ = 0.08
                h22 += wPriorZ
                g2 += wPriorZ * priorDepthMeters.toDouble()
            }

            return SymmetricSolver3x3.solve(h00, h01, h02, h11, h12, h22, g0, g1, g2)
        }

        // 2e. 1-pass rigid cranial residual guard on the far eye whenever head yaw > 14 deg.
        if (absYawDeg > 14f && minOf(wL, wR) > 0.01f) {
            val nearOnly = if (yawDeg >= 0f) {
                solveWeightedSystem(weightL = wL, weightR = 0f)
            } else {
                solveWeightedSystem(weightL = 0f, weightR = wR)
            }
            if (nearOnly != null && nearOnly.z in 0.10f..1.40f) {
                val farLocal = if (yawDeg >= 0f) Vec3(+halfIpd, 0f, 0f) else Vec3(-halfIpd, 0f, 0f)
                val farLm = if (yawDeg >= 0f) obs.rightIris else obs.leftIris
                val predPt = nearOnly + basis.sX * farLocal.x + basis.sY * farLocal.y + basis.sFwd * farLocal.z
                if (predPt.z > 0.12f) {
                    val predRayX = predPt.x / predPt.z
                    val predRayY = predPt.y / predPt.z
                    val (obsRayX, obsRayY) = toScreenRay(farLm)
                    val rayErr = hypot((obsRayX - predRayX).toDouble(), (obsRayY - predRayY).toDouble()).toFloat()
                    val gate = smoothFalloff(rayErr, startFade = 0.012f, zeroAt = 0.025f)
                    if (yawDeg >= 0f) wR *= gate else wL *= gate
                }
            }
        }

        val minEyeWeight = minOf(wL, wR)
        val solvedCam = solveWeightedSystem(wL, wR) ?: return null

        if (!solvedCam.z.isFinite() || solvedCam.z < MIN_SANITY_DEPTH_METERS || solvedCam.z > 1.60f) {
            return null
        }

        val clampedZ = solvedCam.z.coerceIn(MIN_CLAMPED_DEPTH_METERS, 1.20f)
        val scaleFix = clampedZ / solvedCam.z
        val eyeCam = Vec3(solvedCam.x * scaleFix, solvedCam.y * scaleFix, clampedZ)

        // 6. Online frontal anatomical calibration when viewing head-on with both eyes open & healthy.
        //    When all 4 bony orbital corners exist, compute (rxMid, ryMid) from the gaze-invariant
        //    bony orbital midpoint instead of iris centers so eye saccades cannot bias anchors!
        if (rawBasis.fromFaceMatrix &&
            abs(rawBasis.yawDeg) < 12f &&
            abs(rawBasis.pitchDeg) < 12f &&
            wL > 0.95f &&
            wR > 0.95f &&
            blinkWeightL > 0.7f &&
            blinkWeightR > 0.7f
        ) {
            val raySpanIpd = hypot((rayRx - rayLx).toDouble(), (rayRy - rayLy).toDouble()).toFloat()
            if (raySpanIpd > 1e-3f) {
                val (rxMid, ryMid) = if (
                    obs.leftOuterCorner != null && obs.leftInnerCorner != null &&
                    obs.rightInnerCorner != null && obs.rightOuterCorner != null
                ) {
                    val (ax1, ay1) = toScreenRay(obs.leftOuterCorner)
                    val (ax2, ay2) = toScreenRay(obs.leftInnerCorner)
                    val (ax3, ay3) = toScreenRay(obs.rightInnerCorner)
                    val (ax4, ay4) = toScreenRay(obs.rightOuterCorner)
                    0.25f * (ax1 + ax2 + ax3 + ax4) to 0.25f * (ay1 + ay2 + ay3 + ay4)
                } else {
                    0.5f * (rayLx + rayRx) to 0.5f * (rayLy + rayRy)
                }
                val bx = rawBasis.sX.x - rawBasis.sX.z * rxMid
                val by = rawBasis.sX.y - rawBasis.sX.z * ryMid
                val projRatio = hypot(bx.toDouble(), by.toDouble()).toFloat().coerceIn(0.85f, 1.15f)
                val zIpd = ((calibrator.ipdMeters * projRatio) / raySpanIpd).coerceIn(0.14f, 1.20f)
                val eyeMidFromIpd = Vec3(rxMid * zIpd, ryMid * zIpd, zIpd)
                calibrator.updateFromFrontalFrame(
                    obs = obs,
                    intrinsics = intrinsics,
                    xSign = xSign,
                    eyeMidCam = eyeMidFromIpd,
                    sX = rawBasis.sX,
                    sY = rawBasis.sY,
                    sFwd = rawBasis.sFwd
                )
            }
        }

        // 7. Classify tracking mode & anisotropic noise scales for the EKF.
        val mode = when {
            wL > 0.55f && wR > 0.55f -> EyeTrackingMode.BINOCULAR
            wL >= wR && wR <= 0.55f -> EyeTrackingMode.SINGLE_EYE_LEFT
            wR > wL && wL <= 0.55f -> EyeTrackingMode.SINGLE_EYE_RIGHT
            else -> EyeTrackingMode.CRANIAL_PNP
        }

        val singleEyeBlend = 1f - minEyeWeight
        val depthNoiseScale = 1.0f + 1.6f * singleEyeBlend + (if (calibrator.isCalibrated()) 0f else 0.4f * singleEyeBlend)
        val rayNoiseScale = 1.0f + 0.30f * singleEyeBlend
        val confidence = (0.55f + 0.45f * minEyeWeight).coerceIn(0.35f, 1.0f)

        val eyeScreen = eyeCam + cameraOffsetFromScreenMeters
        return EyeSolveResult(
            eyeScreenMeters = eyeScreen,
            depthMeters = clampedZ,
            confidence = confidence,
            usedForeshorteningCompensation = basis.fromFaceMatrix,
            trackingMode = mode,
            yawDeg = yawDeg,
            leftEyeWeight = wL,
            rightEyeWeight = wR,
            depthNoiseScale = depthNoiseScale,
            rayNoiseScale = rayNoiseScale,
            pitchDeg = basis.pitchDeg,
            rawSolvedDepthMeters = solvedCam.z,
            depthClamped = clampedZ != solvedCam.z
        )
    }

    private fun smoothFalloff(value: Float, startFade: Float, zeroAt: Float): Float {
        if (value <= startFade) return 1f
        if (value >= zeroAt) return 0f
        val u = (value - startFade) / (zeroAt - startFade)
        return 1f - u * u * (3f - 2f * u)
    }

    private fun smoothRamp(value: Float, zeroAt: Float, oneAt: Float): Float {
        if (value <= zeroAt) return 0f
        if (value >= oneAt) return 1f
        val u = (value - zeroAt) / (oneAt - zeroAt)
        return u * u * (3f - 2f * u)
    }

    private fun extractInterOcularUnitVector(matrix4x4: FloatArray?): Vec3? {
        if (matrix4x4 == null || matrix4x4.size < 16) return null
        val vx = matrix4x4[0]
        val vy = matrix4x4[1]
        val vz = matrix4x4[2]
        val len = sqrt(vx * vx + vy * vy + vz * vz)
        if (!len.isFinite() || len < 0.5f || len > 1.5f) return null
        return Vec3(vx / len, vy / len, vz / len)
    }
}
