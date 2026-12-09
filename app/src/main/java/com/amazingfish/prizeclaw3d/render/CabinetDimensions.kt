package com.amazingfish.prizeclaw3d.render

/**
 * Single authoritative cabinet geometry constants (in virtual arcade meters behind `z = 0`).
 *
 * Strictly matches `CabinetDims` in `app/src/main/cpp/ClawWorld.h` (`0.86m x 0.52m x 1.68m`
 * front-wide floor-standing arcade cabinet, `W : D = 1.65 : 1` so front showcase reads clearly
 * wider than side depth at all oblique viewing angles). Zero-parallax front glass sits at `z = 0`.
 */
object CabinetDimensions {
    const val INNER_WIDTH: Float = 0.80f          // Inner X: [-0.40, +0.40]
    const val OUTER_WIDTH: Float = 0.86f          // Exterior X: [-0.43, +0.43]

    const val MIN_Z: Float = -0.67f               // Inner back wall
    const val MAX_Z: Float = -0.21f               // Inner front glass
    const val INNER_DEPTH: Float = MAX_Z - MIN_Z  // 0.46m (inner W:D = 1.74:1)
    const val OUTER_BACK_Z: Float = -0.70f        // Exterior back plane
    const val OUTER_FRONT_Z: Float = -0.18f       // Exterior front plane
    const val OUTER_DEPTH: Float = OUTER_FRONT_Z - OUTER_BACK_Z // 0.52m (front-wide W:D = 1.65:1)

    const val FLOOR_Y: Float = -0.06f             // Waist-high playfield deck (0.82m above studio floor)
    const val TRAY_Y: Float = -0.56f              // Lower prize retrieval bin floor
    const val PLINTH_TOP_Y: Float = -0.80f        // Bottom of main cabinet body
    const val STUDIO_FLOOR_Y: Float = -0.88f      // Grounded studio floor supporting toe-kick plinth
    const val RAIL_Y: Float = 0.55f               // Overhead gantry rail height
    const val CEIL_Y: Float = 0.62f               // Inner showcase ceiling below marquee crown
    const val ROOF_TOP_Y: Float = 0.80f           // Top of marquee crown
    const val TOTAL_HEIGHT: Float = ROOF_TOP_Y - STUDIO_FLOOR_Y // 1.68m

    const val CHUTE_MAX_X: Float = -0.16f         // Exact 0.24m wide chute: x in [-0.40, -0.16]
    const val CHUTE_MIN_Z: Float = -0.45f         // Exact 0.24m deep chute: z in [-0.45, -0.21]
}
