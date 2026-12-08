package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase
import com.amazingfish.prizeclaw3d.render.CabinetDimensions
import com.amazingfish.prizeclaw3d.render.VerticalAimingCalculator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class VerticalAimingCalculatorTest {

    @Test
    fun projectsDirectlyOntoPlayfieldAndTightensRingDuringDescent() {
        val stateHigh = VerticalAimingCalculator.AimingGuideState()
        VerticalAimingCalculator.compute(
            hubX = 0.12f,
            hubY = 0.44f,
            hubZ = -0.58f,
            phase = GamePhase.MOVING_GANTRY,
            out = stateHigh
        )

        assertTrue(stateHigh.visible)
        assertFalse(stateHigh.overChute)
        assertEquals(0.12f, stateHigh.reticleX, 1e-4f)
        assertEquals(-0.58f, stateHigh.reticleZ, 1e-4f)
        assertEquals(CabinetDimensions.FLOOR_Y + 0.003f, stateHigh.reticleY, 1e-4f)
        assertTrue(stateHigh.showBeam)
        assertTrue(stateHigh.beamHeight > 0.40f)

        val stateLow = VerticalAimingCalculator.AimingGuideState()
        VerticalAimingCalculator.compute(
            hubX = 0.12f,
            hubY = 0.08f,
            hubZ = -0.58f,
            phase = GamePhase.DROPPING_CLAW,
            out = stateLow
        )

        assertTrue(stateLow.visible)
        assertTrue(stateLow.showBeam)
        assertTrue("Plumb beam must shorten as claw drops", stateLow.beamHeight < stateHigh.beamHeight)
        assertTrue("Reticle ring must tighten as claw nears floor", stateLow.ringScale < stateHigh.ringScale)
    }

    @Test
    fun dropsToLowerTrayElevationOverOpenChuteAndHidesDuringLiftAndReturn() {
        val state = VerticalAimingCalculator.AimingGuideState()
        VerticalAimingCalculator.compute(
            hubX = -0.22f,
            hubY = 0.42f,
            hubZ = -0.35f,
            phase = GamePhase.IDLE_OBSERVE,
            out = state
        )

        assertTrue(state.visible)
        assertTrue(state.overChute)
        assertEquals(CabinetDimensions.TRAY_Y + 0.003f, state.reticleY, 1e-4f)

        for (hiddenPhase in listOf(
            GamePhase.CLOSING_GRIP,
            GamePhase.LIFTING_CLAW,
            GamePhase.RETURNING_TO_CHUTE,
            GamePhase.RELEASING,
            GamePhase.RESULT_COOLDOWN
        )) {
            VerticalAimingCalculator.compute(0.05f, 0.35f, -0.55f, hiddenPhase, state)
            assertFalse("Guide must hide during $hiddenPhase", state.visible)
            assertFalse("Plumb beam must hide during $hiddenPhase", state.showBeam)
        }
    }
}
