package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.audio.AudioEventPlanner
import com.amazingfish.prizeclaw3d.audio.AudioEventPlanner.OneShotKind
import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class AudioEventPlannerTest {

    @Test
    fun gantryAndWinchContinuousFieldsRampSmoothlyAndShiftPitchByLoad() {
        val planner = AudioEventPlanner()
        val plan = AudioEventPlanner.AudioFramePlan()

        // Gantry accelerates during MOVING_GANTRY: volume & pitch ramp up smoothly.
        var prevVol = 0f
        var nowMs = 1000L
        repeat(6) {
            planner.planFrame(0.016f, nowMs, GamePhase.MOVING_GANTRY, 0, motorSpeedNorm = 0.9f, contactImpulseNorm = 0f, out = plan)
            assertTrue("Gantry volume should ramp monotonically", plan.gantryVolume >= prevVol)
            prevVol = plan.gantryVolume
            nowMs += 16L
        }
        assertTrue(plan.gantryVolume > 0.30f)
        assertTrue(plan.gantryPitch > 1.0f)
        assertEquals(0f, plan.winchVolume, 1e-5f)

        // Transition to DROPPING_CLAW: gantry decays to 0 while winch engages at lower drop pitch.
        repeat(15) {
            planner.planFrame(0.016f, nowMs, GamePhase.DROPPING_CLAW, 0, motorSpeedNorm = 0f, contactImpulseNorm = 0f, out = plan)
            nowMs += 16L
        }
        assertEquals(0f, plan.gantryVolume, 1e-5f)
        assertTrue(plan.winchVolume > 0.28f)
        val dropPitch = plan.winchPitch

        // Transition to LIFTING_CLAW: winch shifts up to loaded pitch.
        repeat(15) {
            planner.planFrame(0.016f, nowMs, GamePhase.LIFTING_CLAW, 0, motorSpeedNorm = 0f, contactImpulseNorm = 0f, out = plan)
            nowMs += 16L
        }
        assertTrue("Lift winch pitch must exceed drop pitch", plan.winchPitch > dropPitch + 0.15f)
    }

    @Test
    fun discreteEventsDebounceScaleByImpulseAndSuppressBrakeCloseClash() {
        val planner = AudioEventPlanner()
        val plan = AudioEventPlanner.AudioFramePlan()

        // Mid-descent stop sets both HAPTIC_STOP_DESCENT and HAPTIC_GRIP_CLOSE: only STOP_BRAKE should fire.
        val stopBits = ClawSnapshotLayout.HAPTIC_STOP_DESCENT or ClawSnapshotLayout.HAPTIC_GRIP_CLOSE
        planner.planFrame(0.016f, 1000L, GamePhase.CLOSING_GRIP, stopBits, 0f, 0.4f, plan)
        assertEquals(1, plan.oneShotCount)
        assertEquals(OneShotKind.STOP_BRAKE, plan.oneShotKinds[0])

        // Soft vs hard acrylic impact scales volume & pitch and respects 110ms debounce.
        planner.planFrame(0.016f, 1200L, GamePhase.DROPPING_CLAW, ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH, 0f, 0.1f, plan)
        assertEquals(1, plan.oneShotCount)
        assertEquals(OneShotKind.TOUCH_ACRYLIC, plan.oneShotKinds[0])
        val softVol = plan.oneShotVolumes[0]

        // Within 110ms window -> debounced
        planner.planFrame(0.016f, 1260L, GamePhase.DROPPING_CLAW, ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH, 0f, 0.9f, plan)
        assertEquals(0, plan.oneShotCount)

        // After 110ms window -> fires louder
        planner.planFrame(0.016f, 1340L, GamePhase.DROPPING_CLAW, ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH, 0f, 0.95f, plan)
        assertEquals(1, plan.oneShotCount)
        assertTrue(plan.oneShotVolumes[0] > softVol + 0.35f)
    }

    @Test
    fun mutePauseAndNonFiniteInputsProduceZeroResidualAudio() {
        val planner = AudioEventPlanner()
        val plan = AudioEventPlanner.AudioFramePlan()

        // Ramp motor up first
        repeat(10) { i ->
            planner.planFrame(0.016f, 1000L + i * 16L, GamePhase.MOVING_GANTRY, 0, 1.0f, 0f, plan)
        }
        assertTrue(plan.gantryVolume > 0.3f)

        // Mute silences continuous loops immediately and blocks all discrete events & coin sounds.
        planner.muted = true
        planner.planFrame(0.016f, 2000L, GamePhase.MOVING_GANTRY, ClawSnapshotLayout.HAPTIC_WIN, 1.0f, 1.0f, plan)
        assertEquals(0f, plan.gantryVolume, 1e-6f)
        assertEquals(0f, plan.winchVolume, 1e-6f)
        assertEquals(0, plan.oneShotCount)
        assertFalse(planner.shouldPlayCoinInsert(2000L))

        // Unmute and test pause + non-finite input safety
        planner.muted = false
        assertTrue(planner.shouldPlayCoinInsert(2050L))
        assertFalse("Coin sound should debounce within 80ms", planner.shouldPlayCoinInsert(2090L))

        planner.paused = true
        planner.planFrame(0.016f, 2200L, GamePhase.LIFTING_CLAW, ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH, 1.0f, 1.0f, plan)
        assertEquals(0f, plan.winchVolume, 1e-6f)
        assertEquals(0, plan.oneShotCount)

        planner.paused = false
        planner.planFrame(Float.NaN, 2500L, GamePhase.DROPPING_CLAW, ClawSnapshotLayout.HAPTIC_FLOOR_TOUCH, Float.NaN, Float.NaN, plan)
        assertEquals(1, plan.oneShotCount)
        assertTrue(plan.oneShotVolumes[0].isFinite() && plan.oneShotVolumes[0] in 0.26f..0.80f)
        assertTrue(plan.gantryVolume.isFinite() && plan.winchVolume.isFinite())
    }
}
