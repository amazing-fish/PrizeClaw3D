package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.ProjectionMode
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.math.Vec3d
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

/**
 * Issue #7: physically correct ("real photographic") window projection.
 *
 * PHYSICAL_WINDOW must be orthoscopic: what the renderer draws at each pixel equals what the real
 * eye would see through the glass. A square footprint therefore keeps its true depth when peeking,
 * whereas DIORAMA_LEGACY (virtual eye at ~1.78 widths + angle gain) over-converges and makes
 * receding surfaces read exaggeratedly elongated.
 */
class PhysicalWindowProjectionTest {

    private val phoneW = 0.068 // 68 mm portrait phone width
    private val phoneH = 0.148 // 148 mm portrait phone height

    private fun eyeAt(angleDeg: Double, distanceM: Double, yM: Double = 0.0): Vec3 {
        val a = Math.toRadians(angleDeg)
        return Vec3((distanceM * sin(a)).toFloat(), yM.toFloat(), (distanceM * cos(a)).toFloat())
    }

    private fun physical(eye: Vec3) =
        KooimaProjection.computeForMode(ProjectionMode.PHYSICAL_WINDOW, phoneW, phoneH, eye)

    private fun legacy(eye: Vec3) =
        KooimaProjection.computeForMode(ProjectionMode.DIORAMA_LEGACY, phoneW, phoneH, eye)

    /** Ground-truth window NDC: intersect ray (eye -> point) with z = 0, normalize by aperture half extents. */
    private fun rayPlaneNdc(eyeWorld: Vec3d, p: Vec3d, halfW: Double, halfH: Double): Pair<Double, Double> {
        val t = eyeWorld.z / (eyeWorld.z - p.z)
        val qx = eyeWorld.x + t * (p.x - eyeWorld.x)
        val qy = eyeWorld.y + t * (p.y - eyeWorld.y)
        return Pair(qx / halfW, qy / halfH)
    }

    @Test
    fun physicalModeIsOrthoscopicRayPlaneIntersectionFromScaledPhysicalEye() {
        val eyes = listOf(
            eyeAt(0.0, 0.45),
            eyeAt(35.0, 0.45),
            eyeAt(-35.0, 0.45),
            eyeAt(40.0, 0.25, yM = 0.05),
            eyeAt(-40.0, 0.80, yM = -0.08),
            eyeAt(30.0, 0.60, yM = 0.12),
            Vec3(0.05f, -0.10f, 0.30f)
        )
        val points = listOf(
            Vec3d(0.0, 0.0, -0.22),
            Vec3d(0.36, -0.16, -0.25),
            Vec3d(-0.36, 0.44, -0.88),
            Vec3d(0.21, -0.56, -1.40),
            Vec3d(-1.2, 1.0, -2.05),
            Vec3d(0.9, -0.3, -0.01)
        )
        for (eye in eyes) {
            val m = physical(eye)
            val scale = m.aperture.scaleFactor
            val expectedEye = eye.toVec3d() * scale
            assertEquals(expectedEye.x, m.eyeWorld.x, 1e-9)
            assertEquals(expectedEye.y, m.eyeWorld.y, 1e-9)
            assertEquals(expectedEye.z, m.eyeWorld.z, 1e-9)

            val hw = m.aperture.width * 0.5
            val hh = m.aperture.height * 0.5
            for (p in points) {
                val ndc = m.projectToNdc(p)
                val (ex, ey) = rayPlaneNdc(expectedEye, p, hw, hh)
                assertEquals("NDC.x eye=$eye p=$p", ex, ndc.x, 1e-6)
                assertEquals("NDC.y eye=$eye p=$p", ey, ndc.y, 1e-6)
            }
        }
    }

    @Test
    fun squareFootprintKeepsTrueDepthWhenPeekingInPhysicalModeButLegacyStretchesIt() {
        // Cabinet-like square footprint: side 0.72, front edge z = -0.22, back edge z = -0.94.
        val side = 0.72
        val zFront = -0.22
        val zBack = zFront - side
        val eye = eyeAt(35.0, 0.45)

        fun edgeLengthNdc(m: KooimaProjection.OffAxisCameraMatrices, z: Double): Double {
            val a = m.projectToNdc(Vec3d(-side / 2, -0.16, z))
            val b = m.projectToNdc(Vec3d(+side / 2, -0.16, z))
            return abs(b.x - a.x)
        }

        // Real viewer distance to the glass, in virtual units (what the brain uses to decode depth).
        val realEyeZ = eye.z.toDouble() * KooimaProjection.createScreenAperture(phoneW, phoneH).scaleFactor
        val truthRatio = (realEyeZ - zFront) / (realEyeZ - zBack) // D/(D+depth) style ground truth

        // Depth the real viewer infers from the projected back/front edge ratio.
        fun inferredDepth(ratio: Double): Double = (realEyeZ - zFront) * (1.0 / ratio - 1.0)

        val mPhys = physical(eye)
        val physRatio = edgeLengthNdc(mPhys, zBack) / edgeLengthNdc(mPhys, zFront)
        assertEquals("Physical back/front ratio must equal ground truth", truthRatio, physRatio, 1e-6)
        assertEquals("Square must stay square (depth == side)", side, inferredDepth(physRatio), 1e-5)
        assertTrue("Physical convergence should be gentle (~0.89), got $physRatio", physRatio > 0.85)

        // Documents the Issue #7 bug: legacy diorama over-converges -> footprint reads >2x too deep.
        val mLegacy = legacy(eye)
        val legacyRatio = edgeLengthNdc(mLegacy, zBack) / edgeLengthNdc(mLegacy, zFront)
        assertTrue(
            "Legacy diorama should deviate from ground truth ($legacyRatio vs $truthRatio)",
            truthRatio - legacyRatio > 0.12
        )
        val legacyAspect = inferredDepth(legacyRatio) / side
        assertTrue("Legacy should make the square read elongated (aspect=$legacyAspect)", legacyAspect > 2.0)
    }

    @Test
    fun zeroParallaxCornersStayLockedInBothModes() {
        val eyes = listOf(
            eyeAt(0.0, 0.45),
            eyeAt(38.0, 0.40, yM = 0.10),
            eyeAt(-38.0, 0.30, yM = -0.12),
            eyeAt(20.0, 0.80)
        )
        for (mode in ProjectionMode.entries) {
            for (eye in eyes) {
                val m = KooimaProjection.computeForMode(mode, phoneW, phoneH, eye)
                val hw = m.aperture.width * 0.5
                val hh = m.aperture.height * 0.5
                for (sx in listOf(-1.0, 1.0)) {
                    for (sy in listOf(-1.0, 1.0)) {
                        val ndc = m.projectToNdc(Vec3d(sx * hw, sy * hh, 0.0))
                        assertEquals("$mode eye=$eye corner x", sx, ndc.x, 1e-6)
                        assertEquals("$mode eye=$eye corner y", sy, ndc.y, 1e-6)
                    }
                }
            }
        }
    }

    @Test
    fun physicalModeNearFarCoverWholeSceneFromDistantVirtualEye() {
        for (eye in listOf(eyeAt(0.0, 0.25), eyeAt(35.0, 0.45), eyeAt(-40.0, 0.80), Vec3(0f, 0f, 1.5f))) {
            val m = physical(eye)
            val d = m.eyeWorld.z
            assertTrue("near ${m.near} must be in front of z=0 (d=$d)", m.near < d)
            assertTrue("far ${m.far} must cover back wall at d+2.05 (d=$d)", m.far >= d + 2.05)
            assertTrue("far ${m.far} should be >= 40", m.far >= 40.0)
            // Back wall corner must land inside clip depth [-1, 1].
            val z = m.projectToNdc(Vec3d(1.2, -1.0, -2.05)).z
            assertTrue("Back wall depth NDC $z out of range", z > -1.0 && z < 1.0)
        }
    }

    @Test
    fun projectionModeDefaultsToPhysicalAndCyclesAndParsesPersistedValues() {
        assertEquals(ProjectionMode.PHYSICAL_WINDOW, ProjectionMode.DEFAULT)
        assertEquals(ProjectionMode.DIORAMA_LEGACY, ProjectionMode.PHYSICAL_WINDOW.next())
        assertEquals(ProjectionMode.PHYSICAL_WINDOW, ProjectionMode.DIORAMA_LEGACY.next())
        assertEquals(ProjectionMode.DIORAMA_LEGACY, ProjectionMode.fromPersisted("DIORAMA_LEGACY"))
        assertEquals(ProjectionMode.PHYSICAL_WINDOW, ProjectionMode.fromPersisted(null))
        assertEquals(ProjectionMode.PHYSICAL_WINDOW, ProjectionMode.fromPersisted("bogus"))
    }
}
