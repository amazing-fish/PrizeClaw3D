package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics
import com.amazingfish.prizeclaw3d.physics.SpringBoneSolver
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class SpringBoneSolverTest {

    @Test
    fun springBonesDeflectUnderAccelerationAndDampBackToRest() {
        val solver = SpringBoneSolver()
        val buf = FloatArray(NativeClawPhysics.OUTPUT_FLOAT_COUNT)

        // Apply sudden lateral acceleration impulse on plush 1 (Lop Bunny)
        buf[63 + 1 * 3 + 0] = 12.0f // ax
        for (i in 0 until 8) {
            solver.stepFromSnapshot(buf, 1f / 60f)
        }
        val peakDeflection = abs(solver.deflectionZDeg(1))
        assertTrue("Bunny ears must deflect visibly under acceleration, got $peakDeflection deg", peakDeflection > 3.0f)
        assertTrue("Deflection must stay safely bounded", peakDeflection <= 28.01f)

        // Release acceleration and let spring damp back toward 0
        buf[63 + 1 * 3 + 0] = 0.0f
        for (i in 0 until 120) {
            solver.stepFromSnapshot(buf, 1f / 60f)
        }
        val settledDeflection = abs(solver.deflectionZDeg(1))
        assertTrue("Spring bone must damp back near rest (< 0.5 deg), got $settledDeflection deg", settledDeflection < 0.5f)
    }
}
