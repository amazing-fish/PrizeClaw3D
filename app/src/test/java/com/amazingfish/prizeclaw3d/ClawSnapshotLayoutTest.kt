package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * Verifies exact Kotlin <-> C++ parity for the frozen JniBridge v2 snapshot layout
 * (`SnapshotLayout` in `ClawWorld.h` & `static_assert`s in `JniBridge.cpp`).
 */
class ClawSnapshotLayoutTest {

    @Test
    fun layoutVersionAndOffsetsMatchNativeStaticAsserts() {
        assertEquals(2, ClawSnapshotLayout.LAYOUT_VERSION)
        assertEquals(5, ClawSnapshotLayout.FIXED_CLAW_BODY_COUNT)
        assertEquals(6, ClawSnapshotLayout.PLUSH_COUNT)
        assertEquals(11, ClawSnapshotLayout.BODY_COUNT)

        assertEquals(0, ClawSnapshotLayout.POSES_OFFSET)
        assertEquals(77, ClawSnapshotLayout.ACCEL_OFFSET)
        assertEquals(95, ClawSnapshotLayout.META_OFFSET)
        assertEquals(106, ClawSnapshotLayout.PLUSH_WINS_OFFSET)
        assertEquals(112, ClawSnapshotLayout.OUTPUT_FLOAT_COUNT)
    }

    @Test
    fun helperOffsetsSpanContiguouslyWithoutOverlap() {
        assertEquals(0, ClawSnapshotLayout.poseOffsetFor(0))
        assertEquals(70, ClawSnapshotLayout.poseOffsetFor(ClawSnapshotLayout.BODY_COUNT - 1))
        assertEquals(77, ClawSnapshotLayout.accelOffsetFor(0))
        assertEquals(92, ClawSnapshotLayout.accelOffsetFor(ClawSnapshotLayout.PLUSH_COUNT - 1))
        assertEquals(106, ClawSnapshotLayout.plushWinsIndex(0))
        assertEquals(111, ClawSnapshotLayout.plushWinsIndex(ClawSnapshotLayout.PLUSH_COUNT - 1))
        assertEquals(0b111111, ClawSnapshotLayout.ALL_PLUSH_MASK)
    }

    @Test
    fun hapticBitflagsAreDistinctPowersOfTwo() {
        val bits = listOf(
            ClawSnapshotLayout.HAPTIC_PLUSH_TOUCH,
            ClawSnapshotLayout.HAPTIC_FLOOR_TOUCH,
            ClawSnapshotLayout.HAPTIC_GRIP_CLOSE,
            ClawSnapshotLayout.HAPTIC_GRIP_RELEASE,
            ClawSnapshotLayout.HAPTIC_WIN,
            ClawSnapshotLayout.HAPTIC_ACRYLIC_TOUCH,
            ClawSnapshotLayout.HAPTIC_STOP_DESCENT
        )
        assertEquals(bits.size, bits.toSet().size)
        var combined = 0
        for (b in bits) {
            assertEquals("Each haptic flag must be a single bit", 1, Integer.bitCount(b))
            combined = combined or b
        }
        assertEquals(0b111_1111, combined)
    }
}
