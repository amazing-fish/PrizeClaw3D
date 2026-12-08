package com.amazingfish.prizeclaw3d.render

/**
 * Single authoritative cabinet geometry constants (in virtual arcade meters behind `z = 0`).
 *
 * Strictly matches `CabinetDims` in `app/src/main/cpp/ClawWorld.h` (`0.74m x 0.74m x 1.68m`
 * 1:1 square footprint floor-standing arcade cabinet). Zero-parallax front glass screen plane
 * sits at `z = 0`.
 */
object CabinetDimensions {
    const val INNER_WIDTH: Float = 0.68f          // Inner X: [-0.34, +0.34]
    const val OUTER_WIDTH: Float = 0.74f          // Exterior X: [-0.37, +0.37]

    const val MIN_Z: Float = -0.91f               // Inner back wall
    const val MAX_Z: Float = -0.23f               // Inner front glass
    const val OUTER_BACK_Z: Float = -0.94f        // Exterior back plane
    const val OUTER_FRONT_Z: Float = -0.20f       // Exterior front plane
    const val OUTER_DEPTH: Float = OUTER_FRONT_Z - OUTER_BACK_Z // 0.74m (strict 1:1 square footprint)

    const val FLOOR_Y: Float = -0.06f             // Waist-high playfield deck (0.82m above studio floor)
    const val TRAY_Y: Float = -0.56f              // Lower prize retrieval bin floor
    const val PLINTH_TOP_Y: Float = -0.80f        // Bottom of main cabinet body
    const val STUDIO_FLOOR_Y: Float = -0.88f      // Grounded studio floor supporting toe-kick plinth
    const val RAIL_Y: Float = 0.55f               // Overhead gantry rail height
    const val CEIL_Y: Float = 0.62f               // Inner showcase ceiling below marquee crown
    const val ROOF_TOP_Y: Float = 0.80f           // Top of marquee crown
    const val TOTAL_HEIGHT: Float = ROOF_TOP_Y - STUDIO_FLOOR_Y // 1.68m

    const val CHUTE_MAX_X: Float = -0.10f
    const val CHUTE_MIN_Z: Float = -0.47f
}
