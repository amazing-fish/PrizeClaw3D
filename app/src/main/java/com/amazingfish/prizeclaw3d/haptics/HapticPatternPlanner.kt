package com.amazingfish.prizeclaw3d.haptics

import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout

/**
 * Pure-Kotlin priority, debounce, and impulse-scaling planner for Haptics v2 (Issue #37).
 *
 * Uses a reusable [HapticPlan] output object so the 60/120Hz render thread performs zero
 * heap allocations while emitting nuanced material-specific tactile feedback.
 */
class HapticPatternPlanner {

    enum class PatternKind {
        NONE,
        PRIZE_WIN,
        STOP_DESCENT,
        GRIP_CLOSE,
        GRIP_RELEASE,
        TOUCH_ACRYLIC,
        TOUCH_PLUSH,
        TOUCH_FLOOR,
        GANTRY_STEPPER
    }

    class HapticPlan {
        var kind: PatternKind = PatternKind.NONE
        var primitiveScale: Float = 0f
        var fallbackAmplitude: Int = 0
        var fallbackDurationMs: Long = 0L

        fun clear() {
            kind = PatternKind.NONE
            primitiveScale = 0f
            fallbackAmplitude = 0
            fallbackDurationMs = 0L
        }
    }

    var enabled: Boolean = true

    private var lastWinTickMs: Long = -10_000L
    private var lastAcrylicTickMs: Long = -10_000L
    private var lastPlushTickMs: Long = -10_000L
    private var lastFloorTickMs: Long = -10_000L
    private var lastMotorTickMs: Long = -10_000L

    fun reset() {
        lastWinTickMs = -10_000L
        lastAcrylicTickMs = -10_000L
        lastPlushTickMs = -10_000L
        lastFloorTickMs = -10_000L
        lastMotorTickMs = -10_000L
    }

    fun plan(
        nowMs: Long,
        hapticBits: Int,
        motorSpeedNorm: Float,
        contactImpulseNorm: Float,
        out: HapticPlan
    ) {
        out.clear()
        if (!enabled) return

        val imp = if (contactImpulseNorm.isFinite()) contactImpulseNorm.coerceIn(0f, 1f) else 0f
        val speed = if (motorSpeedNorm.isFinite()) motorSpeedNorm.coerceIn(0f, 1f) else 0f

        // Priority 1: Prize won celebration (debounced 220ms against adjacent double frames)
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_WIN) != 0 &&
            (nowMs - lastWinTickMs) >= WIN_DEBOUNCE_MS
        ) {
            lastWinTickMs = nowMs
            out.kind = PatternKind.PRIZE_WIN
            out.primitiveScale = 1.0f
            out.fallbackAmplitude = 165
            out.fallbackDurationMs = 65L
            return
        }

        // Priority 2: Mid-descent emergency brake snap (preempts same-step grip close)
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_STOP_DESCENT) != 0) {
            out.kind = PatternKind.STOP_DESCENT
            out.primitiveScale = 0.95f
            out.fallbackAmplitude = 140
            out.fallbackDurationMs = 26L
            return
        }

        // Priority 3: Mechanical hinge solenoid latch / release click
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_GRIP_CLOSE) != 0) {
            out.kind = PatternKind.GRIP_CLOSE
            out.primitiveScale = 0.80f
            out.fallbackAmplitude = 90
            out.fallbackDurationMs = 22L
            return
        }
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_GRIP_RELEASE) != 0) {
            out.kind = PatternKind.GRIP_RELEASE
            out.primitiveScale = 0.48f
            out.fallbackAmplitude = 56
            out.fallbackDurationMs = 15L
            return
        }

        // Priority 4: Per-material contact collisions scaled continuously by contactImpulseNorm
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH) != 0 &&
            (nowMs - lastAcrylicTickMs) >= ACRYLIC_DEBOUNCE_MS
        ) {
            lastAcrylicTickMs = nowMs
            out.kind = PatternKind.TOUCH_ACRYLIC
            out.primitiveScale = (0.28f + 0.67f * imp).coerceIn(0.28f, 0.95f)
            out.fallbackAmplitude = (48 + (imp * 137f).toInt()).coerceIn(48, 185)
            out.fallbackDurationMs = 12L
            return
        }
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH) != 0 &&
            (nowMs - lastPlushTickMs) >= PLUSH_DEBOUNCE_MS
        ) {
            lastPlushTickMs = nowMs
            out.kind = PatternKind.TOUCH_PLUSH
            out.primitiveScale = (0.22f + 0.56f * imp).coerceIn(0.22f, 0.78f)
            out.fallbackAmplitude = (34 + (imp * 101f).toInt()).coerceIn(34, 135)
            out.fallbackDurationMs = 18L
            return
        }
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_FLOOR_TOUCH) != 0 &&
            (nowMs - lastFloorTickMs) >= FLOOR_DEBOUNCE_MS
        ) {
            lastFloorTickMs = nowMs
            out.kind = PatternKind.TOUCH_FLOOR
            out.primitiveScale = (0.25f + 0.60f * imp).coerceIn(0.25f, 0.85f)
            out.fallbackAmplitude = (40 + (imp * 115f).toInt()).coerceIn(40, 155)
            out.fallbackDurationMs = 15L
            return
        }

        // Priority 5: Subtle gantry stepper micro-pulse with speed-adaptive cadence
        if (speed > MOTOR_DEADZONE) {
            val intervalMs = (132f - 52f * speed).toLong().coerceIn(78L, 132L)
            if ((nowMs - lastMotorTickMs) >= intervalMs) {
                lastMotorTickMs = nowMs
                out.kind = PatternKind.GANTRY_STEPPER
                out.primitiveScale = (0.14f + 0.20f * speed).coerceIn(0.14f, 0.34f)
                out.fallbackAmplitude = (22 + (speed * 26f).toInt()).coerceIn(22, 48)
                out.fallbackDurationMs = 9L
            }
        }
    }

    companion object {
        const val WIN_DEBOUNCE_MS = 220L
        const val ACRYLIC_DEBOUNCE_MS = 110L
        const val PLUSH_DEBOUNCE_MS = 140L
        const val FLOOR_DEBOUNCE_MS = 140L
        const val MOTOR_DEADZONE = 0.12f
    }
}
