package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.math.Vec3d
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class KooimaProjectionTest {

    private val phoneW = 0.068 // 68 mm portrait phone width
    private val phoneH = 0.148 // 148 mm portrait phone height

    @Test
    fun zeroParallaxPlaneLocksToExactNdcAcrossViewingAngles() {
        val testEyes = listOf(
            Vec3(0f, 0f, 0.45f),
            Vec3(0.28f, 0f, 0.40f),      // +35 deg right
            Vec3(-0.28f, 0f, 0.40f),     // -35 deg left
            Vec3(0f, 0.25f, 0.36f),      // +35 deg up
            Vec3(0f, -0.25f, 0.36f),     // -35 deg down
            Vec3(0.32f, -0.22f, 0.35f),  // diagonal extreme
            Vec3(-0.15f, 0.18f, 0.80f)   // far oblique
        )

        for (eye in testEyes) {
            val m = KooimaProjection.computeFromPhysicalEye(phoneW, phoneH, eye)
            val hw = m.aperture.width * 0.5
            val hh = m.aperture.height * 0.5

            val corners = listOf(
                Vec3d(-hw, -hh, 0.0) to Pair(-1.0, -1.0),
                Vec3d(+hw, -hh, 0.0) to Pair(+1.0, -1.0),
                Vec3d(-hw, +hh, 0.0) to Pair(-1.0, +1.0),
                Vec3d(+hw, +hh, 0.0) to Pair(+1.0, +1.0),
                Vec3d(0.0, 0.0, 0.0) to Pair(0.0, 0.0)
            )

            for ((pt, expected) in corners) {
                val ndc = m.projectToNdc(pt)
                assertEquals("X drift at eye=$eye pt=$pt", expected.first, ndc.x, 1e-6)
                assertEquals("Y drift at eye=$eye pt=$pt", expected.second, ndc.y, 1e-6)
            }
        }
    }

    @Test
    fun dioramaScaleInvariancePreservesExactOpticalProjection() {
        val eye = Vec3(0.16f, -0.09f, 0.42f)
        val mPhysical = KooimaProjection.computeFromPhysicalEye(phoneW, phoneH, eye, virtualWidthMeters = phoneW)
        val mDiorama = KooimaProjection.computeFromPhysicalEye(phoneW, phoneH, eye, virtualWidthMeters = 1.0)
        val mLarge = KooimaProjection.computeFromPhysicalEye(phoneW, phoneH, eye, virtualWidthMeters = 2.5)

        val physPoint = Vec3d(0.012, -0.025, -0.055)
        val ndcPhys = mPhysical.projectToNdc(physPoint)
        val ndcDiorama = mDiorama.projectToNdc(physPoint * mDiorama.aperture.scaleFactor)
        val ndcLarge = mLarge.projectToNdc(physPoint * mLarge.aperture.scaleFactor)

        assertEquals(ndcPhys.x, ndcDiorama.x, 1e-6)
        assertEquals(ndcPhys.y, ndcDiorama.y, 1e-6)
        assertEquals(ndcPhys.x, ndcLarge.x, 1e-6)
        assertEquals(ndcPhys.y, ndcLarge.y, 1e-6)
    }

    @Test
    fun depthParallaxMatchesRealWindowOpticsAndRevealsOccludedRearObject() {
        val frontObj = Vec3d(0.0, 0.0, -0.34)
        val rearObj = Vec3d(0.0, 0.0, -0.74)

        // Straight-on: rear object is directly occluded behind front object at NDC (0, 0).
        val mCenter = KooimaProjection.computeFromPhysicalEye(phoneW, phoneH, Vec3(0f, 0f, 0.45f))
        assertEquals(0.0, mCenter.projectToNdc(frontObj).x, 1e-6)
        assertEquals(0.0, mCenter.projectToNdc(rearObj).x, 1e-6)

        // Move viewer RIGHT (+X = +0.20m): through a physical window, deeper objects shift
        // further RIGHT in screen NDC than shallower objects, revealing the occluded rear target!
        val mRight = KooimaProjection.computeFromPhysicalEye(phoneW, phoneH, Vec3(0.20f, 0f, 0.45f))
        val ndcFront = mRight.projectToNdc(frontObj)
        val ndcRear = mRight.projectToNdc(rearObj)

        assertTrue("Front object should shift +X in NDC when eye moves +X", ndcFront.x > 0.0)
        assertTrue(
            "Rear object must shift further +X than front object to reveal occlusion",
            ndcRear.x > ndcFront.x + 0.15
        )
    }

    @Test
    fun cameraModelMatrixIsExactInverseOfViewMatrix() {
        val m = KooimaProjection.computeFromPhysicalEye(phoneW, phoneH, Vec3(0.11f, 0.07f, 0.48f))
        // Multiply V * M_cam (both column-major) and assert identity.
        for (col in 0..3) {
            for (row in 0..3) {
                var sum = 0.0
                for (k in 0..3) {
                    sum += m.viewMatrix[k * 4 + row] * m.cameraModelMatrix[col * 4 + k]
                }
                val expected = if (row == col) 1.0 else 0.0
                assertTrue("Entry ($row,$col) = $sum", abs(sum - expected) < 1e-9)
            }
        }
    }

    @Test
    fun dioramaWindowPreservesZeroParallaxAndTruePerspectiveForeshortening() {
        val eye = Vec3(0.22f, -0.10f, 0.45f)
        val m = KooimaProjection.computeForDioramaWindow(phoneW, phoneH, eye)
        val hw = m.aperture.width * 0.5
        val hh = m.aperture.height * 0.5

        // Exact zero-parallax lock on z = 0
        assertEquals(-1.0, m.projectToNdc(Vec3d(-hw, -hh, 0.0)).x, 1e-6)
        assertEquals(+1.0, m.projectToNdc(Vec3d(+hw, +hh, 0.0)).x, 1e-6)
        assertEquals(+1.0, m.projectToNdc(Vec3d(+hw, +hh, 0.0)).y, 1e-6)

        // True vanishing-point foreshortening (rear edge of cabinet visibly smaller than front edge)
        val mCenter = KooimaProjection.computeForDioramaWindow(phoneW, phoneH, Vec3(0f, 0f, 0.45f))
        val frontHalfSpan = mCenter.projectToNdc(Vec3d(0.36, 0.0, -0.22)).x
        val backHalfSpan = mCenter.projectToNdc(Vec3d(0.36, 0.0, -0.88)).x
        val ratio = backHalfSpan / frontHalfSpan
        assertTrue("Expected natural perspective shrinkage (ratio < 0.80), got $ratio", ratio < 0.80)
    }

    @Test
    fun dioramaWindowExpandsComfortableHeadAngleToWideVirtualPeekWhileLockingZeroParallax() {
        // ±25 deg comfortable physical turn -> >= 36 deg virtual diorama peek
        val phys25 = Vec3((0.45 * kotlin.math.tan(Math.toRadians(25.0))).toFloat(), 0f, 0.45f)
        val m25 = KooimaProjection.computeForDioramaWindow(
            physicalScreenWidthMeters = phoneW,
            physicalScreenHeightMeters = phoneH,
            eyePhysicalMeters = phys25,
            windowDepthRatio = 1.78,
            parallaxAngleGain = 1.65,
            parallaxAngleGainY = 1.40,
            maxVirtualAngleDeg = 62.0
        )
        val virtAngle25 = Math.toDegrees(kotlin.math.atan2(m25.eyeWorld.x, m25.eyeWorld.z))
        assertTrue("±25° physical turn must produce >= 36° virtual peek, got $virtAngle25°", virtAngle25 >= 36.0)

        // ±45 deg deep side profile -> >= 52 deg virtual peek (without violating tanh soft limit)
        val phys45 = Vec3(0.45f, 0.20f, 0.45f)
        val m45 = KooimaProjection.computeForDioramaWindow(
            physicalScreenWidthMeters = phoneW,
            physicalScreenHeightMeters = phoneH,
            eyePhysicalMeters = phys45,
            windowDepthRatio = 1.78,
            parallaxAngleGain = 1.65,
            parallaxAngleGainY = 1.40,
            maxVirtualAngleDeg = 62.0
        )
        val virtAngle45 = Math.toDegrees(kotlin.math.atan2(m45.eyeWorld.x, m45.eyeWorld.z))
        assertTrue("±45° physical turn must produce >= 52° virtual peek, got $virtAngle45°", virtAngle45 >= 52.0 && virtAngle45 < 62.1)

        // Verify exact z=0 zero-parallax lock remains invariant at extreme ±45° virtual peek
        val hw = m45.aperture.width * 0.5
        val hh = m45.aperture.height * 0.5
        assertEquals(-1.0, m45.projectToNdc(Vec3d(-hw, -hh, 0.0)).x, 1e-6)
        assertEquals(+1.0, m45.projectToNdc(Vec3d(+hw, +hh, 0.0)).x, 1e-6)
        assertEquals(+1.0, m45.projectToNdc(Vec3d(+hw, +hh, 0.0)).y, 1e-6)
    }
}
