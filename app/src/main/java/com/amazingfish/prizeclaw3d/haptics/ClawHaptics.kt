package com.amazingfish.prizeclaw3d.haptics

import android.content.Context
import android.os.Build
import android.os.SystemClock
import android.os.VibrationEffect
import android.os.Vibrator
import android.os.VibratorManager
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics

/**
 * Restrained Android tactile feedback (VibrationEffect) synchronized with gantry motor
 * motion, claw plush/floor contact, mechanical hinge latch, and prize chute wins.
 */
class ClawHaptics(context: Context) {

    private val vibrator: Vibrator? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        (context.getSystemService(Context.VIBRATOR_MANAGER_SERVICE) as? VibratorManager)?.defaultVibrator
    } else {
        @Suppress("DEPRECATION")
        context.getSystemService(Context.VIBRATOR_SERVICE) as? Vibrator
    }

    private val hasAmplitude: Boolean = vibrator?.hasAmplitudeControl() == true
    private var lastMotorTickMs = 0L
    private var lastTouchTickMs = 0L

    fun processPhysicsEvents(hapticBits: Int, motorSpeedNorm: Float) {
        val vib = vibrator ?: return
        if (!vib.hasVibrator()) return
        val nowMs = SystemClock.uptimeMillis()

        // Priority 1: Cozy prize won double-tap celebration
        if ((hapticBits and NativeClawPhysics.HAPTIC_WIN) != 0) {
            val timings = longArrayOf(0, 32, 60, 65)
            val amps = if (hasAmplitude) intArrayOf(0, 95, 0, 155) else intArrayOf(0, 255, 0, 255)
            vib.vibrate(VibrationEffect.createWaveform(timings, amps, -1))
            return
        }

        // Priority 2: Mechanical hinge close / release click
        if ((hapticBits and NativeClawPhysics.HAPTIC_GRIP_CLOSE) != 0) {
            pulse(vib, 24L, 78)
            return
        }
        if ((hapticBits and NativeClawPhysics.HAPTIC_GRIP_RELEASE) != 0) {
            pulse(vib, 16L, 50)
            return
        }

        // Priority 3: Soft plush / floor touch thud (debounced 140ms)
        if ((hapticBits and NativeClawPhysics.HAPTIC_PLUSH_TOUCH) != 0 && nowMs - lastTouchTickMs > 140L) {
            lastTouchTickMs = nowMs
            pulse(vib, 18L, 55)
            return
        }
        if ((hapticBits and NativeClawPhysics.HAPTIC_FLOOR_TOUCH) != 0 && nowMs - lastTouchTickMs > 140L) {
            lastTouchTickMs = nowMs
            pulse(vib, 14L, 42)
            return
        }

        // Priority 4: Subtle gantry stepper motor hum ticks while moving
        if (motorSpeedNorm > 0.12f && nowMs - lastMotorTickMs > 95L) {
            lastMotorTickMs = nowMs
            val amp = (24 + motorSpeedNorm * 22f).toInt().coerceIn(22, 48)
            pulse(vib, 10L, amp)
        }
    }

    private fun pulse(vib: Vibrator, durationMs: Long, amplitude: Int) {
        val amp = if (hasAmplitude) amplitude.coerceIn(1, 255) else VibrationEffect.DEFAULT_AMPLITUDE
        vib.vibrate(VibrationEffect.createOneShot(durationMs, amp))
    }
}
