package com.amazingfish.prizeclaw3d.render

import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase

/**
 * Pure-Kotlin vertical aiming geometry calculator for the claw's floor drop reticle
 * and vertical plumb sight-line. Uses a mutable [AimingGuideState] output for zero
 * per-frame allocations on the render thread.
 */
object VerticalAimingCalculator {

    private const val INNER_MARGIN_METERS = 0.03f
    private const val SURFACE_OFFSET_METERS = 0.003f
    private const val HUB_BOTTOM_OFFSET_METERS = 0.032f
    private const val MIN_BEAM_HEIGHT_METERS = 0.025f
    private const val NOMINAL_CLEARANCE_METERS = 0.45f

    class AimingGuideState {
        var visible: Boolean = false
        var overChute: Boolean = false
        var reticleX: Float = 0f
        var reticleY: Float = CabinetDimensions.FLOOR_Y + SURFACE_OFFSET_METERS
        var reticleZ: Float = 0f
        var ringScale: Float = 1f
        var showBeam: Boolean = false
        var beamMidY: Float = 0f
        var beamHeight: Float = 0f
    }

    fun compute(
        hubX: Float,
        hubY: Float,
        hubZ: Float,
        phase: GamePhase,
        out: AimingGuideState
    ) {
        val showForPhase = (phase == GamePhase.IDLE_OBSERVE ||
            phase == GamePhase.MOVING_GANTRY ||
            phase == GamePhase.DROPPING_CLAW) &&
            hubX.isFinite() && hubY.isFinite() && hubZ.isFinite()

        out.visible = showForPhase
        if (!showForPhase) {
            out.showBeam = false
            out.beamHeight = 0f
            return
        }

        val halfInnerW = CabinetDimensions.INNER_WIDTH * 0.5f - INNER_MARGIN_METERS
        val clampedX = hubX.coerceIn(-halfInnerW, halfInnerW)
        val clampedZ = hubZ.coerceIn(
            CabinetDimensions.MIN_Z + INNER_MARGIN_METERS,
            CabinetDimensions.MAX_Z - INNER_MARGIN_METERS
        )

        val overChute = clampedX <= CabinetDimensions.CHUTE_MAX_X &&
            clampedZ >= CabinetDimensions.CHUTE_MIN_Z
        val surfaceY = (if (overChute) CabinetDimensions.TRAY_Y else CabinetDimensions.FLOOR_Y) +
            SURFACE_OFFSET_METERS

        val beamTopY = hubY - HUB_BOTTOM_OFFSET_METERS
        val beamHeight = (beamTopY - surfaceY).coerceAtLeast(0f)

        // Ring subtly tightens as claw descends closer to the playfield for tactile height feedback.
        val heightFrac = (beamHeight / NOMINAL_CLEARANCE_METERS).coerceIn(0f, 1f)
        out.overChute = overChute
        out.reticleX = clampedX
        out.reticleY = surfaceY
        out.reticleZ = clampedZ
        out.ringScale = 0.68f + 0.32f * heightFrac
        out.showBeam = beamHeight > MIN_BEAM_HEIGHT_METERS
        out.beamHeight = beamHeight
        out.beamMidY = surfaceY + beamHeight * 0.5f
    }
}
