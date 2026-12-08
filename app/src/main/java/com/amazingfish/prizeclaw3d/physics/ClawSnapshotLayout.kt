package com.amazingfish.prizeclaw3d.physics

/**
 * Frozen JniBridge v2 flat float-buffer layout contract.
 *
 * Strictly mirrors `prizeclaw::SnapshotLayout` in `app/src/main/cpp/ClawWorld.h`
 * and its compile-time `static_assert`s in `app/src/main/cpp/JniBridge.cpp`.
 * Kept in a standalone pure-Kotlin object so JVM unit tests can validate layout
 * invariants without loading `libprizeclaw_physics.so`.
 */
object ClawSnapshotLayout {
    const val LAYOUT_VERSION = 2

    const val FIXED_CLAW_BODY_COUNT = 5 // 0: Gantry, 1: ClawHub, 2..4: Prongs 0..2
    const val PLUSH_COUNT = 6
    const val BODY_COUNT = FIXED_CLAW_BODY_COUNT + PLUSH_COUNT // 11
    const val FLOATS_PER_POSE = 7
    const val FLOATS_PER_ACCEL = 3

    const val BODY_GANTRY = 0
    const val BODY_CLAW_HUB = 1
    const val BODY_PRONG_0 = 2
    const val BODY_PRONG_1 = 3
    const val BODY_PRONG_2 = 4
    const val BODY_PLUSH_0 = FIXED_CLAW_BODY_COUNT + 0
    const val BODY_PLUSH_1 = FIXED_CLAW_BODY_COUNT + 1
    const val BODY_PLUSH_2 = FIXED_CLAW_BODY_COUNT + 2
    const val BODY_PLUSH_3 = FIXED_CLAW_BODY_COUNT + 3
    const val BODY_PLUSH_4 = FIXED_CLAW_BODY_COUNT + 4
    const val BODY_PLUSH_5 = FIXED_CLAW_BODY_COUNT + 5

    const val POSES_OFFSET = 0
    const val POSES_FLOATS = BODY_COUNT * FLOATS_PER_POSE // 77
    const val ACCEL_OFFSET = POSES_OFFSET + POSES_FLOATS // 77
    const val ACCEL_FLOATS = PLUSH_COUNT * FLOATS_PER_ACCEL // 18
    const val META_OFFSET = ACCEL_OFFSET + ACCEL_FLOATS // 95

    const val IDX_PHASE = META_OFFSET + 0
    const val IDX_CABLE_LENGTH = META_OFFSET + 1
    const val IDX_TOTAL_ATTEMPTS = META_OFFSET + 2
    const val IDX_TOTAL_WINS = META_OFFSET + 3
    const val IDX_LAST_WON_PLUSH = META_OFFSET + 4
    const val IDX_HAPTIC_BITS = META_OFFSET + 5
    const val IDX_MOTOR_SPEED_NORM = META_OFFSET + 6
    const val IDX_CONTACT_IMPULSE_NORM = META_OFFSET + 7
    const val IDX_NEWLY_WON_MASK = META_OFFSET + 8
    const val IDX_PLAYFIELD_MASK = META_OFFSET + 9
    const val IDX_GRIP_TORQUE_NORM = META_OFFSET + 10
    const val META_FLOATS = 11

    const val PLUSH_WINS_OFFSET = META_OFFSET + META_FLOATS // 106
    const val PLUSH_WINS_FLOATS = PLUSH_COUNT // 6
    const val OUTPUT_FLOAT_COUNT = PLUSH_WINS_OFFSET + PLUSH_WINS_FLOATS // 112

    const val HAPTIC_PLUSH_TOUCH = 1 shl 0
    const val HAPTIC_FLOOR_TOUCH = 1 shl 1
    const val HAPTIC_GRIP_CLOSE = 1 shl 2
    const val HAPTIC_GRIP_RELEASE = 1 shl 3
    const val HAPTIC_WIN = 1 shl 4
    const val HAPTIC_ACRYLIC_TOUCH = 1 shl 5
    const val HAPTIC_STOP_DESCENT = 1 shl 6

    const val ALL_PLUSH_MASK = (1 shl PLUSH_COUNT) - 1

    fun poseOffsetFor(bodyIndex: Int): Int {
        require(bodyIndex in 0 until BODY_COUNT) { "bodyIndex out of bounds: $bodyIndex" }
        return POSES_OFFSET + bodyIndex * FLOATS_PER_POSE
    }

    fun accelOffsetFor(plushIndex: Int): Int {
        require(plushIndex in 0 until PLUSH_COUNT) { "plushIndex out of bounds: $plushIndex" }
        return ACCEL_OFFSET + plushIndex * FLOATS_PER_ACCEL
    }

    fun plushWinsIndex(plushIndex: Int): Int {
        require(plushIndex in 0 until PLUSH_COUNT) { "plushIndex out of bounds: $plushIndex" }
        return PLUSH_WINS_OFFSET + plushIndex
    }
}
