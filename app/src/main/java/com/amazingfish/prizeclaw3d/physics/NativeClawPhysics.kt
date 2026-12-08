package com.amazingfish.prizeclaw3d.physics

/**
 * Zero-allocation JNI bridge to the native C++17 Jolt Physics [ClawWorld] simulation.
 */
class NativeClawPhysics(seed: Int = 2026) {

    companion object {
        const val BODY_COUNT = ClawSnapshotLayout.BODY_COUNT
        const val PLUSH_COUNT = ClawSnapshotLayout.PLUSH_COUNT
        const val OUTPUT_FLOAT_COUNT = ClawSnapshotLayout.OUTPUT_FLOAT_COUNT

        const val BODY_GANTRY = ClawSnapshotLayout.BODY_GANTRY
        const val BODY_CLAW_HUB = ClawSnapshotLayout.BODY_CLAW_HUB
        const val BODY_PRONG_0 = ClawSnapshotLayout.BODY_PRONG_0
        const val BODY_PRONG_1 = ClawSnapshotLayout.BODY_PRONG_1
        const val BODY_PRONG_2 = ClawSnapshotLayout.BODY_PRONG_2
        const val BODY_PLUSH_0 = ClawSnapshotLayout.BODY_PLUSH_0
        const val BODY_PLUSH_1 = ClawSnapshotLayout.BODY_PLUSH_1
        const val BODY_PLUSH_2 = ClawSnapshotLayout.BODY_PLUSH_2
        const val BODY_PLUSH_3 = ClawSnapshotLayout.BODY_PLUSH_3
        const val BODY_PLUSH_4 = ClawSnapshotLayout.BODY_PLUSH_4
        const val BODY_PLUSH_5 = ClawSnapshotLayout.BODY_PLUSH_5

        const val HAPTIC_PLUSH_TOUCH = ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH
        const val HAPTIC_FLOOR_TOUCH = ClawSnapshotLayout.HAPTIC_FLOOR_TOUCH
        const val HAPTIC_GRIP_CLOSE = ClawSnapshotLayout.HAPTIC_GRIP_CLOSE
        const val HAPTIC_GRIP_RELEASE = ClawSnapshotLayout.HAPTIC_GRIP_RELEASE
        const val HAPTIC_WIN = ClawSnapshotLayout.HAPTIC_WIN
        const val HAPTIC_ACRYLIC_TOUCH = ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH
        const val HAPTIC_STOP_DESCENT = ClawSnapshotLayout.HAPTIC_STOP_DESCENT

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

    fun triggerStopDescent(): Boolean {
        val h = nativeHandle
        return if (h != 0L) nativeTriggerStopDescent(h) else false
    }

    fun resetPlushies(seed: Int) {
        val h = nativeHandle
        if (h != 0L) nativeResetPlushies(h, seed)
    }

    fun restockWonPlushies(seed: Int): Int {
        val h = nativeHandle
        return if (h != 0L) nativeRestockWonPlushies(h, seed) else 0
    }

    fun step(dtSeconds: Float): FloatArray {
        val h = nativeHandle
        if (h != 0L) {
            nativeStep(h, dtSeconds, snapshotBuffer)
        }
        return snapshotBuffer
    }

    fun phase(): GamePhase = GamePhase.fromInt(snapshotBuffer[ClawSnapshotLayout.IDX_PHASE].toInt())
    fun cableLength(): Float = snapshotBuffer[ClawSnapshotLayout.IDX_CABLE_LENGTH]
    fun totalAttempts(): Int = snapshotBuffer[ClawSnapshotLayout.IDX_TOTAL_ATTEMPTS].toInt()
    fun totalWins(): Int = snapshotBuffer[ClawSnapshotLayout.IDX_TOTAL_WINS].toInt()
    fun lastWonPlushIndex(): Int = snapshotBuffer[ClawSnapshotLayout.IDX_LAST_WON_PLUSH].toInt()
    fun hapticBits(): Int = snapshotBuffer[ClawSnapshotLayout.IDX_HAPTIC_BITS].toInt()
    fun motorSpeedNorm(): Float = snapshotBuffer[ClawSnapshotLayout.IDX_MOTOR_SPEED_NORM]
    fun contactImpulseNorm(): Float = snapshotBuffer[ClawSnapshotLayout.IDX_CONTACT_IMPULSE_NORM]
    fun newlyWonPlushMask(): Int = snapshotBuffer[ClawSnapshotLayout.IDX_NEWLY_WON_MASK].toInt()
    fun playfieldPlushMask(): Int = snapshotBuffer[ClawSnapshotLayout.IDX_PLAYFIELD_MASK].toInt()
    fun activeGripTorqueNorm(): Float = snapshotBuffer[ClawSnapshotLayout.IDX_GRIP_TORQUE_NORM]
    fun plushWins(index: Int): Int = snapshotBuffer[ClawSnapshotLayout.plushWinsIndex(index)].toInt()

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
    private external fun nativeTriggerStopDescent(handle: Long): Boolean
    private external fun nativeResetPlushies(handle: Long, seed: Int)
    private external fun nativeRestockWonPlushies(handle: Long, seed: Int): Int
    private external fun nativeStep(handle: Long, dtSeconds: Float, outBuffer: FloatArray)
}
