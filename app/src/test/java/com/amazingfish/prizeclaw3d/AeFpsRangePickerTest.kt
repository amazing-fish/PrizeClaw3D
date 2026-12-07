package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.tracking.AeFpsRangePicker
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class AeFpsRangePickerTest {

    @Test
    fun prefersFixedThirty() {
        val r = AeFpsRangePicker.pick(listOf("[15,30]", "[30,30]", "[24,30]", "[7,60]"))
        assertEquals("[30,30]", r.toString())
    }

    @Test
    fun maximisesLowerBoundThenSmallestUpper() {
        assertEquals("[24,30]", AeFpsRangePicker.pick(listOf("[15,30]", "[24,30]", "[7,30]")).toString())
        assertEquals("[30,60]", AeFpsRangePicker.pick(listOf("[15,30]", "[30,60]", "[60,60]")).toString())
    }

    @Test
    fun returnsNullWhenNothingReachesThirtyOrInputInvalid() {
        assertNull(AeFpsRangePicker.pick(listOf("[15,15]", "[10,24]")))
        assertNull(AeFpsRangePicker.pick(listOf("garbage", "[30]", "[40,20]")))
        assertNull(AeFpsRangePicker.pick(emptyList()))
    }

    @Test
    fun parsesWhitespace() {
        assertEquals(AeFpsRangePicker.FpsRange(15, 30), AeFpsRangePicker.parse(" [ 15 , 30 ] "))
    }
}
