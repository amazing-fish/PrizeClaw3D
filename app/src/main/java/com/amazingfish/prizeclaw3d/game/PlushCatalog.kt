package com.amazingfish.prizeclaw3d.game

import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout

/**
 * Single source of truth for the 6 physical plush toys in PrizeClaw3D v1.0.
 *
 * Indices `0..5` strictly mirror `prizeclaw::PlushType` in `ClawWorld.h` and
 * `BODY_PLUSH_0..5` in [ClawSnapshotLayout].
 */
data class PlushSpec(
    val id: String,
    val index: Int,
    val displayName: String,
    val subtitle: String,
    val difficultyTag: String
)

object PlushCatalog {
    val all: List<PlushSpec> = listOf(
        PlushSpec(
            id = "mochi_cat",
            index = 0,
            displayName = "Mochi Cat",
            subtitle = "Round Smooth Ball",
            difficultyTag = "★★☆"
        ),
        PlushSpec(
            id = "lop_bunny",
            index = 1,
            displayName = "Lop Bunny",
            subtitle = "Velvet Droop Ears",
            difficultyTag = "★★☆"
        ),
        PlushSpec(
            id = "chubby_bear",
            index = 2,
            displayName = "Chubby Bear",
            subtitle = "Heavy Limbed Teddy",
            difficultyTag = "★★★"
        ),
        PlushSpec(
            id = "flat_whale",
            index = 3,
            displayName = "Pancake Whale",
            subtitle = "Flat Cushion Boss",
            difficultyTag = "★★★★"
        ),
        PlushSpec(
            id = "shiba_loaf",
            index = 4,
            displayName = "Shiba Loaf",
            subtitle = "Curled-Tail Pup",
            difficultyTag = "★☆☆"
        ),
        PlushSpec(
            id = "octo_star",
            index = 5,
            displayName = "Octo Star",
            subtitle = "Splayed Tentacles",
            difficultyTag = "★☆☆"
        )
    )

    val count: Int = all.size

    private val byIdMap: Map<String, PlushSpec> = all.associateBy { it.id }

    init {
        require(all.size == ClawSnapshotLayout.PLUSH_COUNT) {
            "PlushCatalog size (${all.size}) must match ClawSnapshotLayout.PLUSH_COUNT (${ClawSnapshotLayout.PLUSH_COUNT})"
        }
        all.forEachIndexed { idx, spec ->
            require(spec.index == idx) { "PlushSpec index mismatch at $idx: ${spec.index}" }
        }
    }

    fun byIndex(index: Int): PlushSpec? = all.getOrNull(index)

    fun byId(id: String): PlushSpec? = byIdMap[id]

    fun decodeBitmask(mask: Int): List<PlushSpec> {
        if (mask == 0) return emptyList()
        val out = ArrayList<PlushSpec>(2)
        for (spec in all) {
            if ((mask and (1 shl spec.index)) != 0) {
                out.add(spec)
            }
        }
        return out
    }
}
