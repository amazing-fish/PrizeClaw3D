package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.tracking.CameraIntrinsics
import com.amazingfish.prizeclaw3d.tracking.EyePositionSolver
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

class EyePositionSolverTest {

    private val intrinsics = CameraIntrinsics(
        fx = 520f,
        fy = 520f,
        cx = 240f,
        cy = 320f,
        imageWidthPx = 480,
        imageHeightPx = 640,
        calibratedFromLensIntrinsic = true
    )

    /**
     * Projects a physical 3D point in camera-centered right-handed screen coordinates
     * (+X viewer right, +Y viewer up, +Z toward viewer) onto non-mirrored front-cam normalized UV.
     */
    private fun projectToNonMirroredUv(pCam: Vec3): Pair<Float, Float> {
        val uPx = intrinsics.cx - intrinsics.fx * (pCam.x / pCam.z)
        val vPx = intrinsics.cy - intrinsics.fy * (pCam.y / pCam.z)
        return (uPx / intrinsics.imageWidthPx) to (vPx / intrinsics.imageHeightPx)
    }

    @Test
    fun recoversExact3dEyeCoordinatesAndCameraOffsetHeadOn() {
        val trueMidCam = Vec3(0.11f, -0.05f, 0.46f)
        val halfIpd = EyePositionSolver.DEFAULT_IPD_METERS * 0.5f
        val leftCam = Vec3(trueMidCam.x - halfIpd, trueMidCam.y, trueMidCam.z)
        val rightCam = Vec3(trueMidCam.x + halfIpd, trueMidCam.y, trueMidCam.z)

        val (uL, vL) = projectToNonMirroredUv(leftCam)
        val (uR, vR) = projectToNonMirroredUv(rightCam)
        val camOffset = Vec3(0f, 0.068f, 0f)

        val res = EyePositionSolver.solve(
            intrinsics = intrinsics,
            leftIrisNormU = uL,
            leftIrisNormV = vL,
            rightIrisNormU = uR,
            rightIrisNormV = vR,
            cameraOffsetFromScreenMeters = camOffset,
            imageHorizontallyMirrored = false
        )
        assertNotNull(res)
        val expectedScreen = trueMidCam + camOffset
        assertEquals(expectedScreen.x, res!!.eyeScreenMeters.x, 0.0005f)
        assertEquals(expectedScreen.y, res.eyeScreenMeters.y, 0.0005f)
        assertEquals(expectedScreen.z, res.eyeScreenMeters.z, 0.0005f)
    }

    @Test
    fun foreshorteningCompensationEliminatesDepthInflationAt35DegYaw() {
        val yawRad = Math.toRadians(35.0).toFloat()
        val trueMidCam = Vec3(0.14f, 0.02f, 0.45f)
        val halfIpd = EyePositionSolver.DEFAULT_IPD_METERS * 0.5f

        // Rotate inter-ocular axis by 35 deg yaw around +Y in camera space:
        // In screen frame (+X viewer right, +Z toward viewer): u_eye = (cos(yaw), 0, sin(yaw))
        val dx = halfIpd * cos(yawRad)
        val dz = halfIpd * sin(yawRad)
        val leftCam = Vec3(trueMidCam.x - dx, trueMidCam.y, trueMidCam.z - dz)
        val rightCam = Vec3(trueMidCam.x + dx, trueMidCam.y, trueMidCam.z + dz)

        val (uL, vL) = projectToNonMirroredUv(leftCam)
        val (uR, vR) = projectToNonMirroredUv(rightCam)

        // MediaPipe canonical face transform column 0 in image-X-right, Y-up, -Z-depth convention:
        // u_img_x = -cos(yaw) (viewer right is -u), u_img_z = +sin(yaw) -> MediaPipe uz = -u_img_z
        val faceMat = FloatArray(16)
        faceMat[0] = -cos(yawRad)
        faceMat[1] = 0f
        faceMat[2] = -sin(yawRad)
        faceMat[5] = 1f
        faceMat[10] = 1f
        faceMat[15] = 1f

        val naive = EyePositionSolver.solve(
            intrinsics = intrinsics,
            leftIrisNormU = uL,
            leftIrisNormV = vL,
            rightIrisNormU = uR,
            rightIrisNormV = vR,
            faceTransformColumnMajor4x4 = null,
            imageHorizontallyMirrored = false
        )!!
        val compensated = EyePositionSolver.solve(
            intrinsics = intrinsics,
            leftIrisNormU = uL,
            leftIrisNormV = vL,
            rightIrisNormU = uR,
            rightIrisNormV = vR,
            faceTransformColumnMajor4x4 = faceMat,
            imageHorizontallyMirrored = false
        )!!

        assertTrue(compensated.usedForeshorteningCompensation)
        val naiveErrMm = kotlin.math.abs(naive.depthMeters - trueMidCam.z) * 1000f
        val compErrMm = kotlin.math.abs(compensated.depthMeters - trueMidCam.z) * 1000f

        assertTrue("Naive depth should be inflated (> 30mm error), was $naiveErrMm mm", naiveErrMm > 30f)
        assertTrue("Compensated depth error should be < 5mm, was $compErrMm mm", compErrMm < 5f)
    }
}
