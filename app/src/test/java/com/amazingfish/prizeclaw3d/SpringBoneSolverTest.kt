package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
import com.amazingfish.prizeclaw3d.physics.SpringBoneSolver
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class SpringBoneSolverTest {

    @Test
    fun springBonesDeflectUnderAccelerationAndDampBackToRest() {
        val solver = SpringBoneSolver()
        val buf = FloatArray(ClawSnapshotLayout.OUTPUT_FLOAT_COUNT)

        // Apply sudden lateral acceleration impulse on plush 1 (Lop Bunny) and plush 5 (Octo Star)
        for (plushIdx in listOf(1, 5)) {
            val base = ClawSnapshotLayout.accelOffsetFor(plushIdx)
            buf[base] = 12.0f // ax
        }
        for (i in 0 until 8) {
            solver.stepFromSnapshot(buf, 1f / 60f)
        }
        for (plushIdx in listOf(1, 5)) {
            val peakDeflection = abs(solver.deflectionZDeg(plushIdx))
            assertTrue("Plush $plushIdx spring bone must deflect visibly under accel, got $peakDeflection deg", peakDeflection > 3.0f)
            assertTrue("Deflection must stay safely bounded", peakDeflection <= 28.01f)
        }

        // Release acceleration and let springs damp back toward 0
        for (plushIdx in listOf(1, 5)) {
            buf[ClawSnapshotLayout.accelOffsetFor(plushIdx)] = 0.0f
        }
        for (i in 0 until 120) {
            solver.stepFromSnapshot(buf, 1f / 60f)
        }
        for (plushIdx in listOf(1, 5)) {
            val settledDeflection = abs(solver.deflectionZDeg(plushIdx))
            assertTrue("Spring bone $plushIdx must damp back near rest (< 0.5 deg), got $settledDeflection deg", settledDeflection < 0.5f)
        }
    }
}
