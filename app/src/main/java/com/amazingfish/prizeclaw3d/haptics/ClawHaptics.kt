package com.amazingfish.prizeclaw3d.haptics

import android.content.Context
import android.os.Build
import android.os.SystemClock
import android.os.VibrationEffect
import android.os.Vibrator
import android.os.VibratorManager
import androidx.annotation.RequiresApi
import com.amazingfish.prizeclaw3d.haptics.HapticPatternPlanner.PatternKind

/**
 * Tactile feedback v2 (Issue #37):
 * Uses API 30+ [VibrationEffect.Composition] hardware primitives (`PRIMITIVE_LOW_TICK`,
 * `PRIMITIVE_TICK`, `PRIMITIVE_CLICK`, plus API 31+ `PRIMITIVE_THUD` / `PRIMITIVE_QUICK_RISE`)
 * scaled continuously by Jolt `contactImpulseNorm`, with seamless fallback to `OneShot`/`Waveform`
 * on API 26–29 or devices without primitive support.
 */
class ClawHaptics(context: Context) {

    private val vibrator: Vibrator? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        (context.getSystemService(Context.VIBRATOR_MANAGER_SERVICE) as? VibratorManager)?.defaultVibrator
    } else {
        @Suppress("DEPRECATION")
        context.getSystemService(Context.VIBRATOR_SERVICE) as? Vibrator
    }

    private val hasAmplitude: Boolean = vibrator?.hasAmplitudeControl() == true
    private val supportsClick: Boolean
    private val supportsTick: Boolean
    private val supportsLowTick: Boolean
    private val supportsThud: Boolean
    private val supportsQuickRise: Boolean

    private val planner = HapticPatternPlanner()
    private val planBuffer = HapticPatternPlanner.HapticPlan()

    var enabled: Boolean
        get() = planner.enabled
        set(value) {
            planner.enabled = value
        }

    init {
        val vib = vibrator
        if (vib != null && Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            supportsClick = safeSupportsPrimitive(vib, VibrationEffect.Composition.PRIMITIVE_CLICK)
            supportsTick = safeSupportsPrimitive(vib, VibrationEffect.Composition.PRIMITIVE_TICK)
            supportsLowTick = safeSupportsPrimitive(vib, VibrationEffect.Composition.PRIMITIVE_LOW_TICK)
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                supportsThud = safeSupportsPrimitive(vib, VibrationEffect.Composition.PRIMITIVE_THUD)
                supportsQuickRise = safeSupportsPrimitive(vib, VibrationEffect.Composition.PRIMITIVE_QUICK_RISE)
            } else {
                supportsThud = false
                supportsQuickRise = false
            }
        } else {
            supportsClick = false
            supportsTick = false
            supportsLowTick = false
            supportsThud = false
            supportsQuickRise = false
        }
    }

    fun processPhysicsEvents(
        hapticBits: Int,
        motorSpeedNorm: Float,
        contactImpulseNorm: Float = 0.5f
    ) {
        val vib = vibrator ?: return
        if (!vib.hasVibrator()) return

        planner.plan(
            nowMs = SystemClock.uptimeMillis(),
            hapticBits = hapticBits,
            motorSpeedNorm = motorSpeedNorm,
            contactImpulseNorm = contactImpulseNorm,
            out = planBuffer
        )

        when (planBuffer.kind) {
            PatternKind.NONE -> return
            PatternKind.PRIZE_WIN -> emitWinCelebration(vib)
            PatternKind.STOP_DESCENT -> emitStopDescentSnap(vib, planBuffer)
            PatternKind.GRIP_CLOSE -> emitSinglePrimitiveOrFallback(
                vib,
                supported = supportsClick,
                primitiveId = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) VibrationEffect.Composition.PRIMITIVE_CLICK else 0,
                plan = planBuffer
            )
            PatternKind.GRIP_RELEASE -> emitSinglePrimitiveOrFallback(
                vib,
                supported = supportsTick,
                primitiveId = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) VibrationEffect.Composition.PRIMITIVE_TICK else 0,
                plan = planBuffer
            )
            PatternKind.TOUCH_ACRYLIC -> emitSinglePrimitiveOrFallback(
                vib,
                supported = supportsTick,
                primitiveId = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) VibrationEffect.Composition.PRIMITIVE_TICK else 0,
                plan = planBuffer
            )
            PatternKind.TOUCH_PLUSH -> emitSinglePrimitiveOrFallback(
                vib,
                supported = supportsLowTick,
                primitiveId = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) VibrationEffect.Composition.PRIMITIVE_LOW_TICK else 0,
                plan = planBuffer
            )
            PatternKind.TOUCH_FLOOR -> {
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && supportsThud) {
                    emitCompositionPrimitive(vib, VibrationEffect.Composition.PRIMITIVE_THUD, planBuffer.primitiveScale)
                } else {
                    emitSinglePrimitiveOrFallback(
                        vib,
                        supported = supportsLowTick,
                        primitiveId = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) VibrationEffect.Composition.PRIMITIVE_LOW_TICK else 0,
                        plan = planBuffer
                    )
                }
            }
            PatternKind.GANTRY_STEPPER -> emitSinglePrimitiveOrFallback(
                vib,
                supported = supportsLowTick,
                primitiveId = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) VibrationEffect.Composition.PRIMITIVE_LOW_TICK else 0,
                plan = planBuffer
            )
        }
    }

    private fun emitWinCelebration(vib: Vibrator) {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && supportsClick) {
            val comp = VibrationEffect.startComposition()
                .addPrimitive(VibrationEffect.Composition.PRIMITIVE_CLICK, 0.55f, 0)
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && supportsQuickRise) {
                comp.addPrimitive(VibrationEffect.Composition.PRIMITIVE_QUICK_RISE, 0.90f, 55)
            } else {
                comp.addPrimitive(VibrationEffect.Composition.PRIMITIVE_CLICK, 0.95f, 60)
            }
            vib.vibrate(comp.compose())
            return
        }
        val timings = longArrayOf(0, 32, 60, 65)
        val amps = if (hasAmplitude) intArrayOf(0, 95, 0, 165) else intArrayOf(0, 255, 0, 255)
        vib.vibrate(VibrationEffect.createWaveform(timings, amps, -1))
    }

    private fun emitStopDescentSnap(vib: Vibrator, plan: HapticPatternPlanner.HapticPlan) {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && supportsClick) {
            val comp = VibrationEffect.startComposition()
                .addPrimitive(VibrationEffect.Composition.PRIMITIVE_CLICK, plan.primitiveScale, 0)
            if (supportsTick) {
                comp.addPrimitive(VibrationEffect.Composition.PRIMITIVE_TICK, 0.62f, 18)
            }
            vib.vibrate(comp.compose())
            return
        }
        pulse(vib, plan.fallbackDurationMs, plan.fallbackAmplitude)
    }

    private fun emitSinglePrimitiveOrFallback(
        vib: Vibrator,
        supported: Boolean,
        primitiveId: Int,
        plan: HapticPatternPlanner.HapticPlan
    ) {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && supported) {
            emitCompositionPrimitive(vib, primitiveId, plan.primitiveScale)
            return
        }
        pulse(vib, plan.fallbackDurationMs, plan.fallbackAmplitude)
    }

    @RequiresApi(Build.VERSION_CODES.R)
    private fun emitCompositionPrimitive(vib: Vibrator, primitiveId: Int, scale: Float) {
        val safeScale = if (scale.isFinite()) scale.coerceIn(0.05f, 1.0f) else 0.5f
        val effect = VibrationEffect.startComposition()
            .addPrimitive(primitiveId, safeScale)
            .compose()
        vib.vibrate(effect)
    }

    @RequiresApi(Build.VERSION_CODES.R)
    private fun safeSupportsPrimitive(vib: Vibrator, primitiveId: Int): Boolean {
        return try {
            vib.areAllPrimitivesSupported(primitiveId)
        } catch (_: Throwable) {
            false
        }
    }

    private fun pulse(vib: Vibrator, durationMs: Long, amplitude: Int) {
        val amp = if (hasAmplitude) amplitude.coerceIn(1, 255) else VibrationEffect.DEFAULT_AMPLITUDE
        vib.vibrate(VibrationEffect.createOneShot(durationMs, amp))
    }
}
