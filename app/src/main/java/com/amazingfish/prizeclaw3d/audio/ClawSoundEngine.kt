package com.amazingfish.prizeclaw3d.audio

import android.content.Context
import android.media.AudioAttributes
import android.media.SoundPool
import android.os.SystemClock
import com.amazingfish.prizeclaw3d.R
import com.amazingfish.prizeclaw3d.audio.AudioEventPlanner.OneShotKind
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.abs

/**
 * Low-latency, zero-GC mechanical & cozy arcade SoundPool engine (Issue #36).
 *
 * Preloads all 10 procedural WAV assets asynchronously once on startup and drives continuous
 * stepper-motor & steel-winch loops plus impulse-scaled impact one-shots from [AudioEventPlanner]
 * with zero per-frame allocations on the render thread.
 */
class ClawSoundEngine(context: Context) {

    private val soundPool: SoundPool
    private val planner = AudioEventPlanner()
    private val planBuffer = AudioEventPlanner.AudioFramePlan()

    private val loadedMask = AtomicInteger(0)

    private val idGantry: Int
    private val idWinch: Int
    private val idClawClose: Int
    private val idClawRelease: Int
    private val idStopBrake: Int
    private val idTouchPlush: Int
    private val idTouchFloor: Int
    private val idTouchAcrylic: Int
    private val idCoinInsert: Int
    private val idPrizeWin: Int

    private var gantryStreamId: Int = 0
    private var winchStreamId: Int = 0
    private var appliedGantryVol: Float = -1f
    private var appliedGantryPitch: Float = -1f
    private var appliedWinchVol: Float = -1f
    private var appliedWinchPitch: Float = -1f

    @Volatile
    private var released: Boolean = false

    var muted: Boolean
        get() = planner.muted
        set(value) {
            planner.muted = value
            if (value) {
                silenceActiveLoops()
            }
        }

    init {
        val attrs = AudioAttributes.Builder()
            .setUsage(AudioAttributes.USAGE_GAME)
            .setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION)
            .build()

        soundPool = SoundPool.Builder()
            .setMaxStreams(8)
            .setAudioAttributes(attrs)
            .build()

        val appCtx = context.applicationContext
        idGantry = soundPool.load(appCtx, R.raw.sfx_gantry_motor, 1)
        idWinch = soundPool.load(appCtx, R.raw.sfx_winch_cable, 1)
        idClawClose = soundPool.load(appCtx, R.raw.sfx_claw_close, 1)
        idClawRelease = soundPool.load(appCtx, R.raw.sfx_claw_release, 1)
        idStopBrake = soundPool.load(appCtx, R.raw.sfx_stop_brake, 1)
        idTouchPlush = soundPool.load(appCtx, R.raw.sfx_touch_plush, 1)
        idTouchFloor = soundPool.load(appCtx, R.raw.sfx_touch_floor, 1)
        idTouchAcrylic = soundPool.load(appCtx, R.raw.sfx_touch_acrylic, 1)
        idCoinInsert = soundPool.load(appCtx, R.raw.sfx_coin_insert, 1)
        idPrizeWin = soundPool.load(appCtx, R.raw.sfx_prize_win, 1)

        soundPool.setOnLoadCompleteListener { _, sampleId, status ->
            if (status != 0) return@setOnLoadCompleteListener
            val bit = bitForSampleId(sampleId)
            if (bit != 0) {
                loadedMask.accumulateAndGet(bit) { acc, b -> acc or b }
            }
        }
    }

    fun processPhysicsFrame(
        dtSeconds: Float,
        phase: GamePhase,
        hapticBits: Int,
        motorSpeedNorm: Float,
        contactImpulseNorm: Float
    ) {
        if (released) return
        val nowMs = SystemClock.uptimeMillis()

        planner.planFrame(
            dtSeconds = dtSeconds,
            nowMs = nowMs,
            phase = phase,
            hapticBits = hapticBits,
            motorSpeedNorm = motorSpeedNorm,
            contactImpulseNorm = contactImpulseNorm,
            out = planBuffer
        )

        updateGantryLoop(planBuffer.gantryVolume, planBuffer.gantryPitch)
        updateWinchLoop(planBuffer.winchVolume, planBuffer.winchPitch)

        for (i in 0 until planBuffer.oneShotCount) {
            playOneShot(
                kind = planBuffer.oneShotKinds[i],
                volume = planBuffer.oneShotVolumes[i],
                pitch = planBuffer.oneShotPitches[i]
            )
        }
    }

    fun playCoinInsert() {
        if (released) return
        val nowMs = SystemClock.uptimeMillis()
        if (!planner.shouldPlayCoinInsert(nowMs)) return
        playOneShot(OneShotKind.COIN_INSERT, volume = 0.78f, pitch = 1.0f)
    }

    fun pause() {
        if (released) return
        planner.paused = true
        silenceActiveLoops()
        try {
            soundPool.autoPause()
        } catch (_: Throwable) {
        }
    }

    fun resume() {
        if (released) return
        planner.paused = false
        try {
            soundPool.autoResume()
        } catch (_: Throwable) {
        }
    }

    fun release() {
        if (released) return
        released = true
        planner.paused = true
        try {
            if (gantryStreamId != 0) soundPool.stop(gantryStreamId)
            if (winchStreamId != 0) soundPool.stop(winchStreamId)
            gantryStreamId = 0
            winchStreamId = 0
            soundPool.release()
        } catch (_: Throwable) {
        }
    }

    private fun silenceActiveLoops() {
        if (released) return
        if (gantryStreamId != 0 && appliedGantryVol != 0f) {
            soundPool.setVolume(gantryStreamId, 0f, 0f)
            appliedGantryVol = 0f
        }
        if (winchStreamId != 0 && appliedWinchVol != 0f) {
            soundPool.setVolume(winchStreamId, 0f, 0f)
            appliedWinchVol = 0f
        }
    }

    private fun updateGantryLoop(vol: Float, pitch: Float) {
        if (vol <= 0f) {
            if (gantryStreamId != 0 && appliedGantryVol != 0f) {
                soundPool.setVolume(gantryStreamId, 0f, 0f)
                appliedGantryVol = 0f
            }
            return
        }
        if ((loadedMask.get() and BIT_GANTRY) == 0) return
        if (gantryStreamId == 0) {
            val sid = soundPool.play(idGantry, vol, vol, 1, -1, pitch)
            if (sid != 0) {
                gantryStreamId = sid
                appliedGantryVol = vol
                appliedGantryPitch = pitch
            }
            return
        }
        if (abs(vol - appliedGantryVol) >= PARAM_EPSILON || appliedGantryVol == 0f) {
            soundPool.setVolume(gantryStreamId, vol, vol)
            appliedGantryVol = vol
        }
        if (abs(pitch - appliedGantryPitch) >= PARAM_EPSILON) {
            soundPool.setRate(gantryStreamId, pitch)
            appliedGantryPitch = pitch
        }
    }

    private fun updateWinchLoop(vol: Float, pitch: Float) {
        if (vol <= 0f) {
            if (winchStreamId != 0 && appliedWinchVol != 0f) {
                soundPool.setVolume(winchStreamId, 0f, 0f)
                appliedWinchVol = 0f
            }
            return
        }
        if ((loadedMask.get() and BIT_WINCH) == 0) return
        if (winchStreamId == 0) {
            val sid = soundPool.play(idWinch, vol, vol, 1, -1, pitch)
            if (sid != 0) {
                winchStreamId = sid
                appliedWinchVol = vol
                appliedWinchPitch = pitch
            }
            return
        }
        if (abs(vol - appliedWinchVol) >= PARAM_EPSILON || appliedWinchVol == 0f) {
            soundPool.setVolume(winchStreamId, vol, vol)
            appliedWinchVol = vol
        }
        if (abs(pitch - appliedWinchPitch) >= PARAM_EPSILON) {
            soundPool.setRate(winchStreamId, pitch)
            appliedWinchPitch = pitch
        }
    }

    private fun playOneShot(kind: OneShotKind, volume: Float, pitch: Float) {
        val sampleId: Int
        val bit: Int
        val priority: Int
        when (kind) {
            OneShotKind.PRIZE_WIN -> { sampleId = idPrizeWin; bit = BIT_PRIZE_WIN; priority = 3 }
            OneShotKind.STOP_BRAKE -> { sampleId = idStopBrake; bit = BIT_STOP_BRAKE; priority = 2 }
            OneShotKind.CLAW_CLOSE -> { sampleId = idClawClose; bit = BIT_CLAW_CLOSE; priority = 2 }
            OneShotKind.CLAW_RELEASE -> { sampleId = idClawRelease; bit = BIT_CLAW_RELEASE; priority = 2 }
            OneShotKind.TOUCH_ACRYLIC -> { sampleId = idTouchAcrylic; bit = BIT_TOUCH_ACRYLIC; priority = 1 }
            OneShotKind.TOUCH_PLUSH -> { sampleId = idTouchPlush; bit = BIT_TOUCH_PLUSH; priority = 1 }
            OneShotKind.TOUCH_FLOOR -> { sampleId = idTouchFloor; bit = BIT_TOUCH_FLOOR; priority = 1 }
            OneShotKind.COIN_INSERT -> { sampleId = idCoinInsert; bit = BIT_COIN_INSERT; priority = 2 }
        }
        if ((loadedMask.get() and bit) == 0) return
        soundPool.play(sampleId, volume, volume, priority, 0, pitch)
    }

    private fun bitForSampleId(sampleId: Int): Int = when (sampleId) {
        idGantry -> BIT_GANTRY
        idWinch -> BIT_WINCH
        idClawClose -> BIT_CLAW_CLOSE
        idClawRelease -> BIT_CLAW_RELEASE
        idStopBrake -> BIT_STOP_BRAKE
        idTouchPlush -> BIT_TOUCH_PLUSH
        idTouchFloor -> BIT_TOUCH_FLOOR
        idTouchAcrylic -> BIT_TOUCH_ACRYLIC
        idCoinInsert -> BIT_COIN_INSERT
        idPrizeWin -> BIT_PRIZE_WIN
        else -> 0
    }

    companion object {
        private const val PARAM_EPSILON = 0.015f

        private const val BIT_GANTRY = 1 shl 0
        private const val BIT_WINCH = 1 shl 1
        private const val BIT_CLAW_CLOSE = 1 shl 2
        private const val BIT_CLAW_RELEASE = 1 shl 3
        private const val BIT_STOP_BRAKE = 1 shl 4
        private const val BIT_TOUCH_PLUSH = 1 shl 5
        private const val BIT_TOUCH_FLOOR = 1 shl 6
        private const val BIT_TOUCH_ACRYLIC = 1 shl 7
        private const val BIT_COIN_INSERT = 1 shl 8
        private const val BIT_PRIZE_WIN = 1 shl 9
    }
}
