package com.amazingfish.prizeclaw3d.physics

/**
 * Zero-allocation JNI bridge to the native C++17 Jolt Physics [ClawWorld] simulation.
 */
class NativeClawPhysics(seed: Int = 2026) {

    companion object {
        const val BODY_COUNT = 9
        const val PLUSH_COUNT = 4
        const val OUTPUT_FLOAT_COUNT = 86

        const val BODY_GANTRY = 0
        const val BODY_CLAW_HUB = 1
        const val BODY_PRONG_0 = 2
        const val BODY_PRONG_1 = 3
        const val BODY_PRONG_2 = 4
        const val BODY_PLUSH_0 = 5
        const val BODY_PLUSH_1 = 6
        const val BODY_PLUSH_2 = 7
        const val BODY_PLUSH_3 = 8

        const val HAPTIC_PLUSH_TOUCH = 1 shl 0
        const val HAPTIC_FLOOR_TOUCH = 1 shl 1
        const val HAPTIC_GRIP_CLOSE = 1 shl 2
        const val HAPTIC_GRIP_RELEASE = 1 shl 3
        const val HAPTIC_WIN = 1 shl 4

        init {
            System.loadLibrary("prizeclaw_physics")
        }
    }

    enum class GamePhase(val label: String) {
        IDLE_OBSERVE("OBSERVE"),
        MOVING_GANTRY("MOVING"),
        DROPPING_CLAW("DROPPING"),
        CLOSING_GRIP("GRIPPING"),
        LIFTING_CLAW("LIFTING"),
        RETURNING_TO_CHUTE("TO CHUTE"),
        RELEASING("RELEASING"),
        RESULT_COOLDOWN("RESULT");

        companion object {
            fun fromInt(v: Int): GamePhase = entries.getOrElse(v) { IDLE_OBSERVE }
        }
    }

    private var nativeHandle: Long = nativeCreate(seed)
    val snapshotBuffer = FloatArray(OUTPUT_FLOAT_COUNT)

    fun setJoystick(moveX: Float, moveZ: Float) {
        val h = nativeHandle
        if (h != 0L) nativeSetJoystick(h, moveX, moveZ)
    }

    fun triggerDrop() {
        val h = nativeHandle
        if (h != 0L) nativeTriggerDrop(h)
    }

    fun resetPlushies(seed: Int) {
        val h = nativeHandle
        if (h != 0L) nativeResetPlushies(h, seed)
    }

    fun step(dtSeconds: Float): FloatArray {
        val h = nativeHandle
        if (h != 0L) {
            nativeStep(h, dtSeconds, snapshotBuffer)
        }
        return snapshotBuffer
    }

    fun phase(): GamePhase = GamePhase.fromInt(snapshotBuffer[75].toInt())
    fun cableLength(): Float = snapshotBuffer[76]
    fun totalAttempts(): Int = snapshotBuffer[77].toInt()
    fun totalWins(): Int = snapshotBuffer[78].toInt()
    fun lastWonPlushIndex(): Int = snapshotBuffer[79].toInt()
    fun hapticBits(): Int = snapshotBuffer[80].toInt()
    fun motorSpeedNorm(): Float = snapshotBuffer[81]

    fun destroy() {
        val h = nativeHandle
        if (h != 0L) {
            nativeHandle = 0L
            nativeDestroy(h)
        }
    }

    private external fun nativeCreate(seed: Int): Long
    private external fun nativeDestroy(handle: Long)
    private external fun nativeSetJoystick(handle: Long, moveX: Float, moveZ: Float)
    private external fun nativeTriggerDrop(handle: Long)
    private external fun nativeResetPlushies(handle: Long, seed: Int)
    private external fun nativeStep(handle: Long, dtSeconds: Float, outBuffer: FloatArray)
}
