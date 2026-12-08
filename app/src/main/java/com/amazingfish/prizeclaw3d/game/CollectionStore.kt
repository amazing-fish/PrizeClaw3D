package com.amazingfish.prizeclaw3d.game

/**
 * Immutable persisted snapshot of a player's arcade credits, prize collection, and streak records.
 */
data class CollectionSnapshot(
    val credits: Int = DEFAULT_INITIAL_CREDITS,
    val caughtCounts: Map<String, Int> = emptyMap(),
    val totalAttempts: Int = 0,
    val totalWins: Int = 0,
    val currentStreak: Int = 0,
    val bestStreak: Int = 0
) {
    val distinctCaughtCount: Int
        get() = PlushCatalog.all.count { (caughtCounts[it.id] ?: 0) > 0 }

    val totalCaughtCount: Int
        get() = caughtCounts.values.sum()

    fun countFor(plushId: String): Int = caughtCounts[plushId] ?: 0

    fun sanitized(): CollectionSnapshot {
        val cleanCounts = LinkedHashMap<String, Int>()
        for (spec in PlushCatalog.all) {
            val c = (caughtCounts[spec.id] ?: 0).coerceAtLeast(0)
            if (c > 0) cleanCounts[spec.id] = c
        }
        val cleanAttempts = totalAttempts.coerceAtLeast(0)
        val cleanWins = totalWins.coerceAtLeast(cleanCounts.values.sum())
        val cleanStreak = currentStreak.coerceAtLeast(0)
        val cleanBest = bestStreak.coerceAtLeast(cleanStreak)
        return CollectionSnapshot(
            credits = credits.coerceIn(0, MAX_CREDITS),
            caughtCounts = cleanCounts,
            totalAttempts = cleanAttempts,
            totalWins = cleanWins,
            currentStreak = cleanStreak,
            bestStreak = cleanBest
        )
    }

    companion object {
        const val SCHEMA_VERSION = 1
        const val DEFAULT_INITIAL_CREDITS = 5
        const val MAX_CREDITS = 999
    }
}

interface CollectionStore {
    fun load(): CollectionSnapshot
    fun save(snapshot: CollectionSnapshot)
}

class InMemoryCollectionStore(
    initial: CollectionSnapshot = CollectionSnapshot()
) : CollectionStore {
    private var current: CollectionSnapshot = initial.sanitized()

    override fun load(): CollectionSnapshot = current

    override fun save(snapshot: CollectionSnapshot) {
        current = snapshot.sanitized()
    }
}

/**
 * Zero-dependency, corrupt-safe versioned JSON codec for [CollectionSnapshot].
 * Runs identically on JVM unit tests and Android without `org.json` runtime stubs.
 */
object CollectionJsonCodec {
    private val INT_FIELD_REGEX = Regex(""""([a-zA-Z0-9_]+)"\s*:\s*(-?\d+)""")
    private val COUNTS_OBJECT_REGEX = Regex(""""caughtCounts"\s*:\s*\{([^}]*)\}""")

    fun encode(snapshot: CollectionSnapshot): String {
        val clean = snapshot.sanitized()
        val sb = StringBuilder(256)
        sb.append('{')
        sb.append("\"schemaVersion\":").append(CollectionSnapshot.SCHEMA_VERSION).append(',')
        sb.append("\"credits\":").append(clean.credits).append(',')
        sb.append("\"totalAttempts\":").append(clean.totalAttempts).append(',')
        sb.append("\"totalWins\":").append(clean.totalWins).append(',')
        sb.append("\"currentStreak\":").append(clean.currentStreak).append(',')
        sb.append("\"bestStreak\":").append(clean.bestStreak).append(',')
        sb.append("\"caughtCounts\":{")
        var first = true
        for (spec in PlushCatalog.all) {
            val count = clean.caughtCounts[spec.id] ?: 0
            if (count > 0) {
                if (!first) sb.append(',')
                sb.append('"').append(spec.id).append("\":").append(count)
                first = false
            }
        }
        sb.append("}}")
        return sb.toString()
    }

    /**
     * Decodes a persisted JSON payload; falls back cleanly to [fallback] on null,
     * blank, malformed, truncated, or future-incompatible payloads.
     */
    fun decodeOrDefault(
        raw: String?,
        fallback: CollectionSnapshot = CollectionSnapshot()
    ): CollectionSnapshot {
        if (raw.isNullOrBlank()) return fallback.sanitized()
        val trimmed = raw.trim()
        if (!trimmed.startsWith('{') || !trimmed.endsWith('}')) return fallback.sanitized()

        val countsMatch = COUNTS_OBJECT_REGEX.find(trimmed)
        val countsBody = countsMatch?.groupValues?.get(1).orEmpty()
        val topLevelText = if (countsMatch != null) {
            trimmed.removeRange(countsMatch.range)
        } else {
            trimmed
        }

        val topFields = HashMap<String, Int>()
        for (m in INT_FIELD_REGEX.findAll(topLevelText)) {
            val key = m.groupValues[1]
            val value = m.groupValues[2].toIntOrNull() ?: continue
            topFields[key] = value
        }

        val version = topFields["schemaVersion"] ?: return fallback.sanitized()
        if (version != CollectionSnapshot.SCHEMA_VERSION) return fallback.sanitized()

        val counts = LinkedHashMap<String, Int>()
        if (countsBody.isNotBlank()) {
            for (m in INT_FIELD_REGEX.findAll(countsBody)) {
                val id = m.groupValues[1]
                val count = m.groupValues[2].toIntOrNull() ?: continue
                if (PlushCatalog.byId(id) != null && count > 0) {
                    counts[id] = count
                }
            }
        }

        return CollectionSnapshot(
            credits = topFields["credits"] ?: fallback.credits,
            caughtCounts = counts,
            totalAttempts = topFields["totalAttempts"] ?: 0,
            totalWins = topFields["totalWins"] ?: counts.values.sum(),
            currentStreak = topFields["currentStreak"] ?: 0,
            bestStreak = topFields["bestStreak"] ?: 0
        ).sanitized()
    }
}
