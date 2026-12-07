package com.amazingfish.prizeclaw3d.math

/**
 * Optical projection style used to turn the tracked physical eye into a virtual off-axis camera.
 *
 * Both modes keep the exact z = 0 zero-parallax lock (screen bezel never drifts); they differ only
 * in where the virtual eye is placed behind the window.
 */
enum class ProjectionMode(val hudLabel: String) {
    /**
     * Physically correct ("real photographic") window: virtual eye = physical eye * aperture scale.
     * The rendered image is orthoscopic for the real viewer, so a square footprint stays square
     * when peeking from the side (Issue #7).
     */
    PHYSICAL_WINDOW("Physical"),

    /**
     * Legacy v0.5.x diorama look: virtual eye pinned to ~1.78 screen widths with amplified
     * (x1.65 / x1.40) and tanh-saturated viewing angles. Stronger vanishing-point convergence,
     * but receding surfaces read exaggeratedly elongated. Kept only for on-device A/B comparison.
     */
    DIORAMA_LEGACY("Diorama");

    /** Next mode for the HUD cycle button. */
    fun next(): ProjectionMode = entries[(ordinal + 1) % entries.size]

    companion object {
        val DEFAULT: ProjectionMode = PHYSICAL_WINDOW

        /** Parses a persisted [name]; unknown / missing values fall back to [DEFAULT]. */
        fun fromPersisted(name: String?): ProjectionMode =
            entries.firstOrNull { it.name == name } ?: DEFAULT
    }
}
