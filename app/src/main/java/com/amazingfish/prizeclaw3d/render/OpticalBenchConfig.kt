package com.amazingfish.prizeclaw3d.render

import com.amazingfish.prizeclaw3d.math.KooimaProjection
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.math.Vec3d
import kotlin.math.PI
import kotlin.math.tan

/**
 * Fixed-eye bypass presets for isolating static Kooima/Filament projection & physical glass scale
 * (Stage A) from camera intrinsics, radial distortion, and eye-depth tracking (Stages B/C).
 *
 * Coordinates are in the physical right-handed screen-center frame (SI meters):
 *  - +X = screen right, +Y = screen up, +Z = out of screen toward viewer.
 */
enum class OpticalBenchEyePreset(
    val buttonLabel: String,
    val wireTag: String,
    val fixedEyeMeters: Vec3?
) {
    LIVE(
        buttonLabel = "Eye: LIVE",
        wireTag = "LIVE",
        fixedEyeMeters = null
    ),
    FIXED_CENTER_35CM(
        buttonLabel = "Fix 0°",
        wireTag = "FIX_0_35",
        fixedEyeMeters = Vec3(0f, 0f, 0.35f)
    ),
    FIXED_RIGHT_25DEG_35CM(
        buttonLabel = "Fix 25°R",
        wireTag = "FIX_25R_35",
        fixedEyeMeters = Vec3((0.35 * tan(25.0 * PI / 180.0)).toFloat(), 0f, 0.35f)
    ),
    FIXED_RIGHT_35DEG_35CM(
        buttonLabel = "Fix 35°R",
        wireTag = "FIX_35R_35",
        fixedEyeMeters = Vec3((0.35 * tan(35.0 * PI / 180.0)).toFloat(), 0f, 0.35f)
    ),
    FIXED_UP_25DEG_35CM(
        buttonLabel = "Fix 25°U",
        wireTag = "FIX_25U_35",
        fixedEyeMeters = Vec3(0f, (0.35 * tan(25.0 * PI / 180.0)).toFloat(), 0.35f)
    );

    fun next(): OpticalBenchEyePreset {
        val all = entries
        return all[(ordinal + 1) % all.size]
    }
}

/**
 * Pure metric geometry for the Optical Bench physical calibration rig (Issue #55).
 *
 * Defines an exact 50.0 x 50.0 x 50.0 mm physical cube whose front face lies strictly on the
 * zero-parallax screen plane (`z = 0`) and whose back face lies 50.0 mm behind the OLED glass.
 * Because `virtualUnits = physicalMeters * aperture.scaleFactor`, the cube's `z = 0` square must
 * align with a real millimeter ruler laid on the phone glass to `< 0.5 mm` on every device.
 */
object OpticalBenchGeometry {
    /** Exact physical cube edge length in meters (50.0 mm in X, Y, and Z). */
    const val CUBE_EDGE_METERS: Double = 0.050

    /** Exact physical ruler tick spacing in meters (10.0 mm). */
    const val TICK_SPACING_METERS: Double = 0.010

    /** Converts physical SI meters to virtual scene units for a given screen aperture scale factor. */
    fun physicalMetersToVirtual(physicalMeters: Double, apertureScaleFactor: Double): Float {
        require(apertureScaleFactor > 1e-4) { "Aperture scale factor must be positive: $apertureScaleFactor" }
        return (physicalMeters * apertureScaleFactor).toFloat()
    }

    /** Returns the 50.0 mm cube edge length in virtual scene units. */
    fun virtualCubeEdge(apertureScaleFactor: Double): Float =
        physicalMetersToVirtual(CUBE_EDGE_METERS, apertureScaleFactor)

    /**
     * Returns the 8 calibration cube corners in virtual coordinates:
     *  - Indices 0..3: Front face (`z = 0`, BL, BR, TR, TL)
     *  - Indices 4..7: Back face (`z = -edge`, BL, BR, TR, TL)
     */
    fun cubeCornersVirtual(aperture: KooimaProjection.ScreenAperture): List<Vec3d> {
        val edge = CUBE_EDGE_METERS * aperture.scaleFactor
        val h = edge * 0.5
        return listOf(
            Vec3d(-h, -h, 0.0),
            Vec3d(+h, -h, 0.0),
            Vec3d(+h, +h, 0.0),
            Vec3d(-h, +h, 0.0),
            Vec3d(-h, -h, -edge),
            Vec3d(+h, -h, -edge),
            Vec3d(+h, +h, -edge),
            Vec3d(-h, +h, -edge)
        )
    }
}
