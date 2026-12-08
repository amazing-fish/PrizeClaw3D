package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.haptics.HapticPatternPlanner
import com.amazingfish.prizeclaw3d.haptics.HapticPatternPlanner.PatternKind
import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class HapticPatternPlannerTest {

    @Test
    fun priorityHierarchyPreemptsLowerEventsCleanly() {
        val planner = HapticPatternPlanner()
        val plan = HapticPatternPlanner.HapticPlan()

        // Prize win preempts everything else on the same tick.
        val allBits = ClawSnapshotLayout.HAPTIC_WIN or
            ClawSnapshotLayout.HAPTIC_STOP_DESCENT or
            ClawSnapshotLayout.HAPTIC_GRIP_CLOSE or
            ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH or
            ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH
        planner.plan(nowMs = 1000L, hapticBits = allBits, motorSpeedNorm = 0.9f, contactImpulseNorm = 1.0f, out = plan)
        assertEquals(PatternKind.PRIZE_WIN, plan.kind)

        // Stop descent preempts same-step grip close (ClawWorld sets both when stopping mid-air).
        val stopAndClose = ClawSnapshotLayout.HAPTIC_STOP_DESCENT or ClawSnapshotLayout.HAPTIC_GRIP_CLOSE
        planner.plan(nowMs = 1050L, hapticBits = stopAndClose, motorSpeedNorm = 0f, contactImpulseNorm = 0.3f, out = plan)
        assertEquals(PatternKind.STOP_DESCENT, plan.kind)

        // Grip close preempts material contact and stepper motor.
        val closeAndPlush = ClawSnapshotLayout.HAPTIC_GRIP_CLOSE or ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH
        planner.plan(nowMs = 1100L, hapticBits = closeAndPlush, motorSpeedNorm = 0.8f, contactImpulseNorm = 0.8f, out = plan)
        assertEquals(PatternKind.GRIP_CLOSE, plan.kind)
    }

    @Test
    fun materialContactsScaleMonotonicallyWithImpulseAndRespectPerMaterialDebounce() {
        val planner = HapticPatternPlanner()
        val softPlan = HapticPatternPlanner.HapticPlan()
        val hardPlan = HapticPatternPlanner.HapticPlan()

        // Soft vs hard plush touch scales smoothly and respects 140ms debounce.
        planner.plan(1000L, ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH, 0f, 0.05f, softPlan)
        assertEquals(PatternKind.TOUCH_PLUSH, softPlan.kind)

        val debounced = HapticPatternPlanner.HapticPlan()
        planner.plan(1080L, ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH, 0f, 0.95f, debounced)
        assertEquals(PatternKind.NONE, debounced.kind)

        // Acrylic contact has its own independent 110ms channel and fires immediately even while plush is debounced.
        val acrylic = HapticPatternPlanner.HapticPlan()
        planner.plan(1080L, ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH, 0f, 0.90f, acrylic)
        assertEquals(PatternKind.TOUCH_ACRYLIC, acrylic.kind)

        // After plush debounce expires, hard plush impact produces strictly stronger scale & amplitude.
        planner.plan(1200L, ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH, 0f, 0.95f, hardPlan)
        assertEquals(PatternKind.TOUCH_PLUSH, hardPlan.kind)
        assertTrue(hardPlan.primitiveScale > softPlan.primitiveScale)
        assertTrue(hardPlan.fallbackAmplitude > softPlan.fallbackAmplitude)
        assertTrue(hardPlan.primitiveScale in 0.22f..0.78f)
    }

    @Test
    fun stepperCadenceAdaptsToSpeedAndDisabledPlannerEmitsNothing() {
        val planner = HapticPatternPlanner()
        val plan = HapticPatternPlanner.HapticPlan()

        // Below deadzone emits nothing.
        planner.plan(1000L, 0, 0.08f, 0f, plan)
        assertEquals(PatternKind.NONE, plan.kind)

        // Full speed fires and retriggers within 85ms.
        planner.plan(1000L, 0, 1.0f, 0f, plan)
        assertEquals(PatternKind.GANTRY_STEPPER, plan.kind)
        val fastScale = plan.primitiveScale

        planner.plan(1050L, 0, 1.0f, 0f, plan)
        assertEquals(PatternKind.NONE, plan.kind)

        planner.plan(1085L, 0, 1.0f, 0f, plan)
        assertEquals(PatternKind.GANTRY_STEPPER, plan.kind)

        // Slow speed has lower intensity than fast speed.
        planner.plan(1300L, 0, 0.20f, 0f, plan)
        assertEquals(PatternKind.GANTRY_STEPPER, plan.kind)
        assertTrue(plan.primitiveScale < fastScale)

        // Disabled planner emits NONE even on prize win.
        planner.enabled = false
        planner.plan(2000L, ClawSnapshotLayout.HAPTIC_WIN, 1.0f, 1.0f, plan)
        assertEquals(PatternKind.NONE, plan.kind)
    }

    @Test
    fun nonFiniteInputsAreSanitizedSafelyWithoutNaNScaleOrZeroAmplitude() {
        val planner = HapticPatternPlanner()
        val plan = HapticPatternPlanner.HapticPlan()

        planner.plan(1000L, ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH, Float.NaN, Float.NaN, plan)
        assertEquals(PatternKind.TOUCH_PLUSH, plan.kind)
        assertTrue("primitiveScale must stay finite and bounded", plan.primitiveScale.isFinite() && plan.primitiveScale in 0.22f..0.78f)
        assertTrue("fallbackAmplitude must stay valid 1..255", plan.fallbackAmplitude in 34..135)

        planner.plan(1500L, 0, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY, plan)
        assertEquals(PatternKind.NONE, plan.kind)
    }
}
