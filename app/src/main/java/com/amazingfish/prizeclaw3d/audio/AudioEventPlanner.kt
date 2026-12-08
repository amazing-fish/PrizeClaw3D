package com.amazingfish.prizeclaw3d.audio

import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase
import kotlin.math.abs

/**
 * Pure-Kotlin, zero-allocation mechanical audio planner (Issue #36).
 *
 * Computes smooth continuous loop targets (gantry stepper motor & winch steel cable)
 * and debounced, impulse-scaled discrete one-shot SFX triggers inside a caller-owned
 * [AudioFramePlan] buffer so the 60/120Hz render thread incurs zero GC pressure.
 */
class AudioEventPlanner {

    enum class OneShotKind {
        PRIZE_WIN,
        STOP_BRAKE,
        CLAW_CLOSE,
        CLAW_RELEASE,
        TOUCH_ACRYLIC,
        TOUCH_PLUSH,
        TOUCH_FLOOR,
        COIN_INSERT
    }

    class AudioFramePlan {
        var gantryVolume: Float = 0f
        var gantryPitch: Float = 1f
        var winchVolume: Float = 0f
        var winchPitch: Float = 1f

        var oneShotCount: Int = 0
        val oneShotKinds: Array<OneShotKind> = Array(MAX_ONE_SHOTS_PER_FRAME) { OneShotKind.PRIZE_WIN }
        val oneShotVolumes: FloatArray = FloatArray(MAX_ONE_SHOTS_PER_FRAME)
        val oneShotPitches: FloatArray = FloatArray(MAX_ONE_SHOTS_PER_FRAME)

        fun clearOneShots() {
            oneShotCount = 0
        }

        internal fun addOneShot(kind: OneShotKind, volume: Float, pitch: Float) {
            if (oneShotCount >= MAX_ONE_SHOTS_PER_FRAME) return
            val i = oneShotCount++
            oneShotKinds[i] = kind
            oneShotVolumes[i] = volume
            oneShotPitches[i] = pitch
        }
    }

    var muted: Boolean = false
    var paused: Boolean = false

    private var currentGantryVol: Float = 0f
    private var currentGantryPitch: Float = 0.86f
    private var currentWinchVol: Float = 0f
    private var currentWinchPitch: Float = 0.92f

    private var lastWinMs: Long = -10_000L
    private var lastStopBrakeMs: Long = -10_000L
    private var lastGripCloseMs: Long = -10_000L
    private var lastGripReleaseMs: Long = -10_000L
    private var lastAcrylicMs: Long = -10_000L
    private var lastPlushMs: Long = -10_000L
    private var lastFloorMs: Long = -10_000L
    private var lastCoinMs: Long = -10_000L
    private var prevPhase: GamePhase = GamePhase.IDLE_OBSERVE

    fun reset() {
        currentGantryVol = 0f
        currentGantryPitch = 0.86f
        currentWinchVol = 0f
        currentWinchPitch = 0.92f
        lastWinMs = -10_000L
        lastStopBrakeMs = -10_000L
        lastGripCloseMs = -10_000L
        lastGripReleaseMs = -10_000L
        lastAcrylicMs = -10_000L
        lastPlushMs = -10_000L
        lastFloorMs = -10_000L
        lastCoinMs = -10_000L
        prevPhase = GamePhase.IDLE_OBSERVE
    }

    /**
     * Checks whether a discrete coin-insert chime should play (debounced and muted/paused aware).
     */
    fun shouldPlayCoinInsert(nowMs: Long): Boolean {
        if (muted || paused) return false
        if ((nowMs - lastCoinMs) < COIN_DEBOUNCE_MS) return false
        lastCoinMs = nowMs
        return true
    }

    fun planFrame(
        dtSeconds: Float,
        nowMs: Long,
        phase: GamePhase,
        hapticBits: Int,
        motorSpeedNorm: Float,
        contactImpulseNorm: Float,
        out: AudioFramePlan
    ) {
        out.clearOneShots()

        if (muted || paused) {
            currentGantryVol = 0f
            currentWinchVol = 0f
            out.gantryVolume = 0f
            out.gantryPitch = currentGantryPitch
            out.winchVolume = 0f
            out.winchPitch = currentWinchPitch
            prevPhase = phase
            return
        }

        val dt = if (dtSeconds.isFinite()) dtSeconds.coerceIn(0f, 0.05f) else 0f
        val speed = if (motorSpeedNorm.isFinite()) motorSpeedNorm.coerceIn(0f, 1f) else 0f
        val imp = if (contactImpulseNorm.isFinite()) contactImpulseNorm.coerceIn(0f, 1f) else 0f

        // 1. Continuous Gantry Stepper Motor sound field
        val gantryActive = speed > MOTOR_DEADZONE &&
            (phase == GamePhase.MOVING_GANTRY || phase == GamePhase.RETURNING_TO_CHUTE)
        val targetGantryVol = if (gantryActive) {
            (0.14f + 0.34f * speed).coerceIn(0f, 0.48f)
        } else {
            0f
        }
        val targetGantryPitch = (0.84f + 0.44f * speed).coerceIn(0.84f, 1.28f)
        currentGantryVol = slew(currentGantryVol, targetGantryVol, dt, attackRate = 7.5f, releaseRate = 11.0f)
        currentGantryPitch = slew(currentGantryPitch, targetGantryPitch, dt, attackRate = 6.0f, releaseRate = 6.0f)

        // 2. Continuous Winch Steel Cable sound field (lower pitch on descent, loaded higher pitch on lift)
        val targetWinchVol: Float
        val targetWinchPitch: Float
        when (phase) {
            GamePhase.DROPPING_CLAW -> {
                targetWinchVol = 0.32f
                targetWinchPitch = 0.90f
            }
            GamePhase.LIFTING_CLAW -> {
                targetWinchVol = 0.38f
                targetWinchPitch = 1.18f
            }
            else -> {
                targetWinchVol = 0f
                targetWinchPitch = currentWinchPitch
            }
        }
        currentWinchVol = slew(currentWinchVol, targetWinchVol, dt, attackRate = 9.0f, releaseRate = 14.0f)
        currentWinchPitch = slew(currentWinchPitch, targetWinchPitch, dt, attackRate = 8.0f, releaseRate = 8.0f)

        out.gantryVolume = if (currentGantryVol < SILENCE_EPSILON) 0f else currentGantryVol
        out.gantryPitch = currentGantryPitch
        out.winchVolume = if (currentWinchVol < SILENCE_EPSILON) 0f else currentWinchVol
        out.winchPitch = currentWinchPitch

        // 3. Discrete one-shot events (edge-triggered, debounced, impulse-scaled)
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_WIN) != 0 &&
            (nowMs - lastWinMs) >= WIN_DEBOUNCE_MS
        ) {
            lastWinMs = nowMs
            out.addOneShot(OneShotKind.PRIZE_WIN, volume = 0.90f, pitch = 1.0f)
        }

        var brakeFiredThisTick = false
        if ((hapticBits and ClawSnapshotLayout.HAPTIC_STOP_DESCENT) != 0 &&
            (nowMs - lastStopBrakeMs) >= MECHANISM_DEBOUNCE_MS
        ) {
            lastStopBrakeMs = nowMs
            brakeFiredThisTick = true
            out.addOneShot(OneShotKind.STOP_BRAKE, volume = 0.82f, pitch = 1.0f)
        }

        if (!brakeFiredThisTick &&
            (hapticBits and ClawSnapshotLayout.HAPTIC_GRIP_CLOSE) != 0 &&
            (nowMs - lastGripCloseMs) >= MECHANISM_DEBOUNCE_MS
        ) {
            lastGripCloseMs = nowMs
            out.addOneShot(OneShotKind.CLAW_CLOSE, volume = 0.72f, pitch = 1.0f)
        }

        if ((hapticBits and ClawSnapshotLayout.HAPTIC_GRIP_RELEASE) != 0 &&
            (nowMs - lastGripReleaseMs) >= MECHANISM_DEBOUNCE_MS
        ) {
            lastGripReleaseMs = nowMs
            out.addOneShot(OneShotKind.CLAW_RELEASE, volume = 0.60f, pitch = 1.0f)
        }

        if ((hapticBits and ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH) != 0 &&
            (nowMs - lastAcrylicMs) >= ACRYLIC_DEBOUNCE_MS
        ) {
            lastAcrylicMs = nowMs
            val vol = (0.30f + 0.62f * imp).coerceIn(0.30f, 0.92f)
            val pitch = (0.94f + 0.14f * imp).coerceIn(0.94f, 1.08f)
            out.addOneShot(OneShotKind.TOUCH_ACRYLIC, volume = vol, pitch = pitch)
        }

        if ((hapticBits and ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH) != 0 &&
            (nowMs - lastPlushMs) >= PLUSH_DEBOUNCE_MS
        ) {
            lastPlushMs = nowMs
            val vol = (0.28f + 0.54f * imp).coerceIn(0.28f, 0.82f)
            val pitch = (0.92f + 0.12f * imp).coerceIn(0.92f, 1.04f)
            out.addOneShot(OneShotKind.TOUCH_PLUSH, volume = vol, pitch = pitch)
        }

        if ((hapticBits and ClawSnapshotLayout.HAPTIC_FLOOR_TOUCH) != 0 &&
            (nowMs - lastFloorMs) >= FLOOR_DEBOUNCE_MS
        ) {
            lastFloorMs = nowMs
            val vol = (0.26f + 0.54f * imp).coerceIn(0.26f, 0.80f)
            val pitch = (0.95f + 0.10f * imp).coerceIn(0.95f, 1.05f)
            out.addOneShot(OneShotKind.TOUCH_FLOOR, volume = vol, pitch = pitch)
        }

        prevPhase = phase
    }

    private fun slew(current: Float, target: Float, dt: Float, attackRate: Float, releaseRate: Float): Float {
        val diff = target - current
        if (abs(diff) < 1e-5f) return target
        val maxStep = (if (diff > 0f) attackRate else releaseRate) * dt
        return if (abs(diff) <= maxStep) target else current + (if (diff > 0f) maxStep else -maxStep)
    }

    companion object {
        const val MAX_ONE_SHOTS_PER_FRAME = 6
        const val MOTOR_DEADZONE = 0.08f
        const val SILENCE_EPSILON = 0.005f
        const val WIN_DEBOUNCE_MS = 250L
        const val MECHANISM_DEBOUNCE_MS = 120L
        const val ACRYLIC_DEBOUNCE_MS = 110L
        const val PLUSH_DEBOUNCE_MS = 140L
        const val FLOOR_DEBOUNCE_MS = 140L
        const val COIN_DEBOUNCE_MS = 80L
    }
}
