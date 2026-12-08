package com.amazingfish.prizeclaw3d.game

import android.content.Context
import android.content.SharedPreferences

/**
 * Android SharedPreferences-backed [CollectionStore] storing versioned JSON under
 * `prizeclaw3d_collection_v1`. Corrupt or truncated storage gracefully falls back to defaults.
 */
class SharedPreferencesCollectionStore(
    private val prefs: SharedPreferences
) : CollectionStore {

    constructor(context: Context) : this(
        context.applicationContext.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
    )

    override fun load(): CollectionSnapshot {
        val raw = prefs.getString(KEY_SNAPSHOT_JSON, null)
        return CollectionJsonCodec.decodeOrDefault(raw)
    }

    override fun save(snapshot: CollectionSnapshot) {
        val encoded = CollectionJsonCodec.encode(snapshot)
        prefs.edit().putString(KEY_SNAPSHOT_JSON, encoded).apply()
    }

    companion object {
        const val PREFS_NAME = "prizeclaw3d_collection_v1"
        const val KEY_SNAPSHOT_JSON = "collection_snapshot_json"
    }
}
