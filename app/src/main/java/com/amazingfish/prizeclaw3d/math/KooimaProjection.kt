package com.amazingfish.prizeclaw3d.math

import kotlin.math.min
import kotlin.math.tan
import kotlin.math.tanh

/**
 * Exact Robert Kooima (2009) Generalized Off-Axis Perspective Projection.
 *
 * Treats the physical smartphone screen plane (z = 0 in right-handed screen space)
 * as the Zero-Parallax Plane and builds a per-frame asymmetric frustum so that:
 *  1) Any geometry on z = 0 maps to fixed NDC coordinates regardless of eye movement.
 *  2) Geometry behind the screen (z < 0) exhibits true optical window parallax.
 *  3) Uniform diorama scale S = virtualWidth / physicalScreenWidth preserves exact
 *     frustum angles while keeping physics bodies in Jolt's optimal metric range.
 */
object KooimaProjection {

    const val DEFAULT_VIRTUAL_WIDTH_M: Double = 1.0

    data class ScreenAperture(
        val pa: Vec3d, // Bottom-left corner
        val pb: Vec3d, // Bottom-right corner
        val pc: Vec3d, // Top-left corner
        val width: Double,
        val height: Double,
        val scaleFactor: Double
    )

    data class OffAxisCameraMatrices(
        /** Column-major 4x4 OpenGL/Filament projection matrix P (clip Z in [-1, 1]). */
        val projectionMatrix: DoubleArray,
        /** Column-major 4x4 world-to-camera view matrix V = M_T * T(-pe). */
        val viewMatrix: DoubleArray,
        /** Column-major 4x4 camera-to-world model matrix M_cam = V^-1 for Filament Camera.setModelMatrix. */
        val cameraModelMatrix: DoubleArray,
        val near: Double,
        val far: Double,
        val left: Double,
        val right: Double,
        val bottom: Double,
        val top: Double,
        val eyeWorld: Vec3d,
        val aperture: ScreenAperture
    ) {
        /**
         * Projects a 3D world point through P * V and performs perspective division to NDC [-1, 1]^3.
         */
        fun projectToNdc(worldPoint: Vec3d): Vec3d {
            val vx = viewMatrix[0] * worldPoint.x + viewMatrix[4] * worldPoint.y + viewMatrix[8] * worldPoint.z + viewMatrix[12]
            val vy = viewMatrix[1] * worldPoint.x + viewMatrix[5] * worldPoint.y + viewMatrix[9] * worldPoint.z + viewMatrix[13]
            val vz = viewMatrix[2] * worldPoint.x + viewMatrix[6] * worldPoint.y + viewMatrix[10] * worldPoint.z + viewMatrix[14]
            val vw = viewMatrix[3] * worldPoint.x + viewMatrix[7] * worldPoint.y + viewMatrix[11] * worldPoint.z + viewMatrix[15]

            val cx = projectionMatrix[0] * vx + projectionMatrix[4] * vy + projectionMatrix[8] * vz + projectionMatrix[12] * vw
            val cy = projectionMatrix[1] * vx + projectionMatrix[5] * vy + projectionMatrix[9] * vz + projectionMatrix[13] * vw
            val cz = projectionMatrix[2] * vx + projectionMatrix[6] * vy + projectionMatrix[10] * vz + projectionMatrix[14] * vw
            val cw = projectionMatrix[3] * vx + projectionMatrix[7] * vy + projectionMatrix[11] * vz + projectionMatrix[15] * vw

            return Vec3d(cx / cw, cy / cw, cz / cw)
        }
    }

    /**
     * Builds the screen-aligned virtual aperture on z = 0 preserving the exact physical aspect ratio.
     */
    fun createScreenAperture(
        physicalWidthMeters: Double,
        physicalHeightMeters: Double,
        virtualWidthMeters: Double = DEFAULT_VIRTUAL_WIDTH_M
    ): ScreenAperture {
        require(physicalWidthMeters > 1e-4 && physicalHeightMeters > 1e-4) {
            "Physical screen dimensions must be positive: ${physicalWidthMeters}m x ${physicalHeightMeters}m"
        }
        require(virtualWidthMeters > 1e-4) {
            "Virtual aperture width must be positive: $virtualWidthMeters"
        }
        val scale = virtualWidthMeters / physicalWidthMeters
        val virtualHeight = physicalHeightMeters * scale
        val halfW = virtualWidthMeters * 0.5
        val halfH = virtualHeight * 0.5
        return ScreenAperture(
            pa = Vec3d(-halfW, -halfH, 0.0),
            pb = Vec3d(+halfW, -halfH, 0.0),
            pc = Vec3d(-halfW, +halfH, 0.0),
            width = virtualWidthMeters,
            height = virtualHeight,
            scaleFactor = scale
        )
    }

    /** Legacy v0.5.1 diorama tuning (kept verbatim for [ProjectionMode.DIORAMA_LEGACY] A/B comparison). */
    const val LEGACY_WINDOW_DEPTH_RATIO: Double = 1.78
    const val LEGACY_PARALLAX_ANGLE_GAIN_X: Double = 1.65
    const val LEGACY_PARALLAX_ANGLE_GAIN_Y: Double = 1.40
    const val LEGACY_MAX_VIRTUAL_ANGLE_DEG: Double = 62.0
    const val LEGACY_NEAR_VIRTUAL: Double = 0.05
    const val LEGACY_FAR_VIRTUAL: Double = 25.0

    /** Physical-window eye distance guard (meters); tracker output is normally 0.2–1.0 m. */
    const val PHYSICAL_MIN_EYE_Z_M: Double = 0.10
    const val PHYSICAL_MAX_EYE_Z_M: Double = 2.00

    /** Deepest scene geometry behind z = 0 (studio room back wall at z = -2.05); far adds 2x this as margin. */
    const val SCENE_MAX_DEPTH_VIRTUAL: Double = 2.05
    const val PHYSICAL_MIN_FAR_VIRTUAL: Double = 40.0

    /**
     * Single entry point used by the renderer: maps the tracked physical eye to an off-axis camera
     * according to [mode]. Both modes keep the exact z = 0 zero-parallax lock.
     */
    fun computeForMode(
        mode: ProjectionMode,
        physicalScreenWidthMeters: Double,
        physicalScreenHeightMeters: Double,
        eyePhysicalMeters: Vec3,
        virtualWidthMeters: Double = DEFAULT_VIRTUAL_WIDTH_M
    ): OffAxisCameraMatrices = when (mode) {
        ProjectionMode.PHYSICAL_WINDOW -> computePhysicalWindow(
            physicalScreenWidthMeters = physicalScreenWidthMeters,
            physicalScreenHeightMeters = physicalScreenHeightMeters,
            eyePhysicalMeters = eyePhysicalMeters,
            virtualWidthMeters = virtualWidthMeters
        )
        ProjectionMode.DIORAMA_LEGACY -> computeForDioramaWindow(
            physicalScreenWidthMeters = physicalScreenWidthMeters,
            physicalScreenHeightMeters = physicalScreenHeightMeters,
            eyePhysicalMeters = eyePhysicalMeters,
            virtualWidthMeters = virtualWidthMeters,
            windowDepthRatio = LEGACY_WINDOW_DEPTH_RATIO,
            parallaxAngleGain = LEGACY_PARALLAX_ANGLE_GAIN_X,
            parallaxAngleGainY = LEGACY_PARALLAX_ANGLE_GAIN_Y,
            maxVirtualAngleDeg = LEGACY_MAX_VIRTUAL_ANGLE_DEG,
            nearVirtual = LEGACY_NEAR_VIRTUAL,
            farVirtual = LEGACY_FAR_VIRTUAL
        )
    }

    /**
     * Physically correct ("real photographic") window: eyeWorld = eyePhysical * S with
     * S = virtualWidth / physicalWidth, so every ray from the real eye through the glass hits the
     * same scene point the renderer draws (orthoscopic, no depth/angle amplification).
     *
     * With a ~68 mm phone at ~0.45 m the virtual eye sits ~6.6 virtual units in front of z = 0, so
     * near/far are derived from the eye distance d: near = d / 2 (nothing lives in front of z = 0),
     * far covers d + full scene depth (and at least [PHYSICAL_MIN_FAR_VIRTUAL]).
     */
    fun computePhysicalWindow(
        physicalScreenWidthMeters: Double,
        physicalScreenHeightMeters: Double,
        eyePhysicalMeters: Vec3,
        virtualWidthMeters: Double = DEFAULT_VIRTUAL_WIDTH_M
    ): OffAxisCameraMatrices {
        val aperture = createScreenAperture(
            physicalWidthMeters = physicalScreenWidthMeters,
            physicalHeightMeters = physicalScreenHeightMeters,
            virtualWidthMeters = virtualWidthMeters
        )
        val eyePhys = eyePhysicalMeters.toVec3d()
        val ezPhys = eyePhys.z.coerceIn(PHYSICAL_MIN_EYE_Z_M, PHYSICAL_MAX_EYE_Z_M)
        val eyeWorld = Vec3d(eyePhys.x, eyePhys.y, ezPhys) * aperture.scaleFactor
        val d = eyeWorld.z
        val far = maxOf(PHYSICAL_MIN_FAR_VIRTUAL, d + SCENE_MAX_DEPTH_VIRTUAL * 2.0)
        return computeGeneral(
            aperture = aperture,
            eyeWorld = eyeWorld,
            nearRequested = d * 0.5,
            farRequested = far
        )
    }

    /**
     * Computes generalized off-axis projection from physical eye coordinates (in meters, screen-center frame)
     * using strict 1:1 physical viewing ratio (d / W_s).
     */
    fun computeFromPhysicalEye(
        physicalScreenWidthMeters: Double,
        physicalScreenHeightMeters: Double,
        eyePhysicalMeters: Vec3,
        virtualWidthMeters: Double = DEFAULT_VIRTUAL_WIDTH_M,
        nearVirtual: Double = 0.05,
        farVirtual: Double = 30.0
    ): OffAxisCameraMatrices {
        val aperture = createScreenAperture(
            physicalWidthMeters = physicalScreenWidthMeters,
            physicalHeightMeters = physicalScreenHeightMeters,
            virtualWidthMeters = virtualWidthMeters
        )
        val eyeWorld = eyePhysicalMeters.toVec3d() * aperture.scaleFactor
        return computeGeneral(
            aperture = aperture,
            eyeWorld = eyeWorld,
            nearRequested = nearVirtual,
            farRequested = farVirtual
        )
    }

    /**
     * Computes exact Robert Kooima off-axis projection calibrated for a smartphone diorama window.
     *
     * On a ~68mm wide phone held at ~450mm, raw d/W = 6.6 yields an 8.6 deg telephoto frustum
     * that perceives as flat oblique shearing. By preserving the viewer's EXACT physical viewing
     * angles (ex/ez, ey/ez) and physical depth modulation (ez / nominalViewingDistMeters) at a
     * natural showcase window distance (windowDepthRatio * W_v, ~30 deg HFoV), this produces
     * rich vanishing-point 3D depth while maintaining mathematically EXACT zero-parallax lock on z = 0.
     */
    fun computeForDioramaWindow(
        physicalScreenWidthMeters: Double,
        physicalScreenHeightMeters: Double,
        eyePhysicalMeters: Vec3,
        virtualWidthMeters: Double = DEFAULT_VIRTUAL_WIDTH_M,
        nominalViewingDistanceMeters: Double = 0.45,
        windowDepthRatio: Double = 1.85,
        parallaxAngleGain: Double = 1.0,
        parallaxAngleGainY: Double = parallaxAngleGain,
        maxVirtualAngleDeg: Double = 62.0,
        nearVirtual: Double = 0.05,
        farVirtual: Double = 25.0
    ): OffAxisCameraMatrices {
        val aperture = createScreenAperture(
            physicalWidthMeters = physicalScreenWidthMeters,
            physicalHeightMeters = physicalScreenHeightMeters,
            virtualWidthMeters = virtualWidthMeters
        )
        val ezPhys = eyePhysicalMeters.z.toDouble().coerceIn(0.20, 1.00)
        val rawTanX = (eyePhysicalMeters.x.toDouble() / ezPhys) * parallaxAngleGain
        val rawTanY = (eyePhysicalMeters.y.toDouble() / ezPhys) * parallaxAngleGainY

        // Smooth tanh soft-saturation allows wide ergonomic peeking (up to maxVirtualAngleDeg)
        // within a compact portrait front-camera FoV while preserving exact z = 0 lock!
        val maxTan = tan(Math.toRadians(maxVirtualAngleDeg.coerceIn(30.0, 75.0)))
        val tanX = maxTan * tanh(rawTanX / maxTan)
        val tanY = maxTan * tanh(rawTanY / maxTan)

        // Real physical lean-in / lean-back modulates virtual eye distance naturally around d0.
        val depthRatio = (ezPhys / nominalViewingDistanceMeters).coerceIn(0.60, 1.65)
        val ezWorld = virtualWidthMeters * windowDepthRatio * depthRatio
        val exWorld = ezWorld * tanX
        val eyWorld = ezWorld * tanY

        return computeGeneral(
            aperture = aperture,
            eyeWorld = Vec3d(exWorld, eyWorld, ezWorld),
            nearRequested = nearVirtual,
            farRequested = farVirtual
        )
    }

    /**
     * General Kooima formulation for an arbitrary oriented rectangular window (pa, pb, pc).
     */
    fun computeGeneral(
        aperture: ScreenAperture,
        eyeWorld: Vec3d,
        nearRequested: Double = 0.05,
        farRequested: Double = 30.0
    ): OffAxisCameraMatrices {
        // 1. Orthonormal screen basis (vr = right, vu = up, vn = normal out toward viewer)
        val vr = (aperture.pb - aperture.pa).normalized()
        val vu = (aperture.pc - aperture.pa).normalized()
        val vn = vr.cross(vu).normalized()

        // 2. Vectors from eye to screen corners
        val va = aperture.pa - eyeWorld
        val vb = aperture.pb - eyeWorld
        val vc = aperture.pc - eyeWorld

        // 3. Perpendicular distance from eye to screen plane (must be strictly positive)
        val d = -(va.dot(vn))
        require(d > 1e-4) {
            "Eye must be in front of the screen plane (+vn side), got d=$d for eye=$eyeWorld"
        }

        // Guard near plane so near < d and far > near
        val near = min(nearRequested, d * 0.5).coerceAtLeast(1e-3)
        val far = farRequested.coerceAtLeast(near + 1.0)

        // 4. Asymmetric frustum extents on the near plane
        val left = (vr.dot(va) * near) / d
        val right = (vr.dot(vb) * near) / d
        val bottom = (vu.dot(va) * near) / d
        val top = (vu.dot(vc) * near) / d

        // 5. Column-major asymmetric OpenGL projection matrix P
        val rl = right - left
        val tb = top - bottom
        val fn = far - near
        val p = DoubleArray(16)
        p[0] = (2.0 * near) / rl
        p[5] = (2.0 * near) / tb
        p[8] = (right + left) / rl
        p[9] = (top + bottom) / tb
        p[10] = -(far + near) / fn
        p[11] = -1.0
        p[14] = -(2.0 * far * near) / fn
        p[15] = 0.0

        // 6. Column-major camera-to-world matrix M_cam (columns are vr, vu, vn, eyeWorld)
        val camModel = doubleArrayOf(
            vr.x, vr.y, vr.z, 0.0,
            vu.x, vu.y, vu.z, 0.0,
            vn.x, vn.y, vn.z, 0.0,
            eyeWorld.x, eyeWorld.y, eyeWorld.z, 1.0
        )

        // 7. Column-major world-to-camera view matrix V = M_T * T(-eyeWorld)
        val view = doubleArrayOf(
            vr.x, vu.x, vn.x, 0.0,
            vr.y, vu.y, vn.y, 0.0,
            vr.z, vu.z, vn.z, 0.0,
            -vr.dot(eyeWorld), -vu.dot(eyeWorld), -vn.dot(eyeWorld), 1.0
        )

        return OffAxisCameraMatrices(
            projectionMatrix = p,
            viewMatrix = view,
            cameraModelMatrix = camModel,
            near = near,
            far = far,
            left = left,
            right = right,
            bottom = bottom,
            top = top,
            eyeWorld = eyeWorld,
            aperture = aperture
        )
    }
}
