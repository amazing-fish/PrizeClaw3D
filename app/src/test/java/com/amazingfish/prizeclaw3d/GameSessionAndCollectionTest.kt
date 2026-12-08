package com.amazingfish.prizeclaw3d

import com.amazingfish.prizeclaw3d.game.CollectionJsonCodec
import com.amazingfish.prizeclaw3d.game.CollectionSnapshot
import com.amazingfish.prizeclaw3d.game.GameSessionController
import com.amazingfish.prizeclaw3d.game.GameSessionController.ActionButtonMode
import com.amazingfish.prizeclaw3d.game.GameSessionController.PhysicsCommand
import com.amazingfish.prizeclaw3d.game.GameSessionController.SessionStage
import com.amazingfish.prizeclaw3d.game.InMemoryCollectionStore
import com.amazingfish.prizeclaw3d.game.PlushCatalog
import com.amazingfish.prizeclaw3d.physics.ClawSnapshotLayout
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class GameSessionAndCollectionTest {

    @Test
    fun catalogMatchesAllSixPhysicsPlushiesAndDecodesBitmasks() {
        assertEquals(ClawSnapshotLayout.PLUSH_COUNT, PlushCatalog.count)
        for (i in 0 until ClawSnapshotLayout.PLUSH_COUNT) {
            val spec = PlushCatalog.byIndex(i)
            assertTrue("Missing catalog entry at $i", spec != null)
            assertEquals(i, spec!!.index)
        }
        val decoded = PlushCatalog.decodeBitmask((1 shl 0) or (1 shl 4) or (1 shl 5))
        assertEquals(listOf("mochi_cat", "shiba_loaf", "octo_star"), decoded.map { it.id })
    }

    @Test
    fun collectionJsonRoundTripsAndRecoversSafelyFromCorruption() {
        val original = CollectionSnapshot(
            credits = 3,
            caughtCounts = mapOf("mochi_cat" to 2, "flat_whale" to 1, "octo_star" to 4),
            totalAttempts = 12,
            totalWins = 7,
            currentStreak = 2,
            bestStreak = 4
        )
        val encoded = CollectionJsonCodec.encode(original)
        val restored = CollectionJsonCodec.decodeOrDefault(encoded)
        assertEquals(original, restored)
        assertEquals(3, restored.distinctCaughtCount)
        assertEquals(7, restored.totalCaughtCount)

        // Corrupt, truncated, wrong-version, and hostile payloads fall back cleanly without throwing.
        val defaults = CollectionSnapshot()
        assertEquals(defaults, CollectionJsonCodec.decodeOrDefault(null))
        assertEquals(defaults, CollectionJsonCodec.decodeOrDefault(""))
        assertEquals(defaults, CollectionJsonCodec.decodeOrDefault("{truncated"))
        assertEquals(defaults, CollectionJsonCodec.decodeOrDefault("""{"schemaVersion":99,"credits":50}"""))

        val negativeAndUnknown = """{"schemaVersion":1,"credits":-7,"totalAttempts":-3,"totalWins":0,"currentStreak":-2,"bestStreak":1,"caughtCounts":{"mochi_cat":2,"fake_toy":9,"flat_whale":-5}}"""
        val sanitized = CollectionJsonCodec.decodeOrDefault(negativeAndUnknown)
        assertEquals(0, sanitized.credits)
        assertEquals(0, sanitized.totalAttempts)
        assertEquals(2, sanitized.totalWins) // clamped up to valid caughtCounts sum
        assertEquals(mapOf("mochi_cat" to 2), sanitized.caughtCounts)
        assertEquals(0, sanitized.currentStreak)
        assertEquals(1, sanitized.bestStreak)
    }

    @Test
    fun coinEconomySpendsRefillsAndJoystickAutoStartsOnlyWhenFunded() {
        val store = InMemoryCollectionStore(CollectionSnapshot(credits = 1))
        val ctrl = GameSessionController(store)

        // Dragging joystick while funded automatically spends 1 credit and enters AIMING.
        assertTrue(ctrl.onJoystickInput(0.6f, 0f))
        assertEquals(SessionStage.AIMING, ctrl.snapshot().stage)
        assertEquals(0, ctrl.snapshot().credits)
        assertEquals(0, store.load().credits)

        // Complete a missed turn so credits remain 0.
        assertEquals(PhysicsCommand.TRIGGER_DROP, ctrl.onPrimaryActionPressed())
        ctrl.onPhysicsTick(0.1f, GamePhase.DROPPING_CLAW, 0)
        ctrl.onPhysicsTick(0.1f, GamePhase.RESULT_COOLDOWN, 0)
        ctrl.onPhysicsTick(0.1f, GamePhase.IDLE_OBSERVE, 0)

        assertEquals(SessionStage.INSERT_COIN, ctrl.snapshot().stage)
        assertEquals(ActionButtonMode.REFILL_COINS, ctrl.snapshot().actionMode)

        // With 0 credits, joystick must NOT forward input.
        assertFalse(ctrl.onJoystickInput(0.8f, 0.2f))
        assertEquals(SessionStage.INSERT_COIN, ctrl.snapshot().stage)

        // Pressing primary button grants +5 free coins and persists immediately.
        assertEquals(PhysicsCommand.NONE, ctrl.onPrimaryActionPressed())
        assertEquals(5, ctrl.snapshot().credits)
        assertEquals(5, store.load().credits)
        assertEquals(ActionButtonMode.INSERT_COIN, ctrl.snapshot().actionMode)
    }

    @Test
    fun aimTimerFreezesOnPauseClampsSpikeAndAutoDropsAtZero() {
        val store = InMemoryCollectionStore(CollectionSnapshot(credits = 3))
        val ctrl = GameSessionController(store, aimTimeoutSeconds = 2.0f)

        assertEquals(PhysicsCommand.NONE, ctrl.onPrimaryActionPressed()) // INSERT_COIN -> AIMING
        assertEquals(SessionStage.AIMING, ctrl.snapshot().stage)

        // Advance 0.5s in 0.25s steps.
        repeat(2) {
            assertEquals(PhysicsCommand.NONE, ctrl.onPhysicsTick(0.25f, GamePhase.IDLE_OBSERVE, 0))
        }
        assertEquals(1.5f, ctrl.snapshot().aimSecondsRemaining, 1e-4f)

        // Pause must freeze countdown completely even across many ticks.
        ctrl.onPause()
        repeat(20) {
            assertEquals(PhysicsCommand.NONE, ctrl.onPhysicsTick(0.25f, GamePhase.IDLE_OBSERVE, 0))
        }
        assertEquals(1.5f, ctrl.snapshot().aimSecondsRemaining, 1e-4f)
        assertTrue(ctrl.snapshot().statusBanner.startsWith("PAUSED"))

        // Resume with a huge 10s frame spike must clamp to 0.25s (never instant-drop on resume!).
        ctrl.onResume()
        assertEquals(PhysicsCommand.NONE, ctrl.onPhysicsTick(10.0f, GamePhase.IDLE_OBSERVE, 0))
        assertEquals(1.25f, ctrl.snapshot().aimSecondsRemaining, 1e-4f)

        // Remaining 1.25s drains cleanly and emits TRIGGER_DROP on timeout.
        var autoDropped = false
        repeat(6) {
            if (ctrl.onPhysicsTick(0.25f, GamePhase.IDLE_OBSERVE, 0) == PhysicsCommand.TRIGGER_DROP) {
                autoDropped = true
            }
        }
        assertTrue("Aim timeout must emit TRIGGER_DROP", autoDropped)
        assertEquals(SessionStage.DROPPING, ctrl.snapshot().stage)
    }

    @Test
    fun midDescentStopHonorsAntiBounceRejectionAndBlocksDuplicateAfterAccept() {
        val ctrl = GameSessionController(InMemoryCollectionStore())
        ctrl.onPrimaryActionPressed() // INSERT_COIN -> AIMING
        assertEquals(PhysicsCommand.TRIGGER_DROP, ctrl.onPrimaryActionPressed()) // AIMING -> DROPPING

        // Before physics enters DROPPING_CLAW, STOP must not fire.
        assertEquals(PhysicsCommand.NONE, ctrl.onPrimaryActionPressed())

        // Once in DROPPING_CLAW, button becomes STOP_DESCENT.
        ctrl.onPhysicsTick(0.05f, GamePhase.DROPPING_CLAW, 0)
        assertEquals(ActionButtonMode.STOP_DESCENT, ctrl.snapshot().actionMode)

        // If native rejects inside 80ms anti-bounce window, player may press STOP! again.
        assertEquals(PhysicsCommand.TRIGGER_STOP_DESCENT, ctrl.onPrimaryActionPressed())
        ctrl.onStopDescentResult(accepted = false)
        assertEquals(SessionStage.DROPPING, ctrl.snapshot().stage)
        assertEquals(ActionButtonMode.STOP_DESCENT, ctrl.snapshot().actionMode)

        // Second press accepted: moves to RESOLVING and ignores rapid duplicate taps.
        assertEquals(PhysicsCommand.TRIGGER_STOP_DESCENT, ctrl.onPrimaryActionPressed())
        ctrl.onStopDescentResult(accepted = true)
        assertEquals(SessionStage.RESOLVING, ctrl.snapshot().stage)
        assertEquals(ActionButtonMode.BUSY, ctrl.snapshot().actionMode)
        assertEquals(PhysicsCommand.NONE, ctrl.onPrimaryActionPressed())
    }

    @Test
    fun multiWinBitmaskCreditsEveryPlushAndTracksStreaksAcrossRestart() {
        val store = InMemoryCollectionStore(CollectionSnapshot(credits = 5))
        val ctrl = GameSessionController(store)

        // Turn 1: Double win (Mochi Cat bit 0 + Octo Star bit 5) across RELEASING & RESULT_COOLDOWN.
        ctrl.onPrimaryActionPressed() // AIMING
        ctrl.onPrimaryActionPressed() // DROPPING
        ctrl.onPhysicsTick(0.1f, GamePhase.DROPPING_CLAW, 0)
        ctrl.onPhysicsTick(0.1f, GamePhase.RELEASING, (1 shl 0) or (1 shl 5))
        ctrl.onPhysicsTick(0.1f, GamePhase.RESULT_COOLDOWN, 0)

        val snap1 = ctrl.snapshot()
        assertEquals(SessionStage.RESULT, snap1.stage)
        assertEquals(2, snap1.distinctCaught)
        assertEquals(2, snap1.totalWins)
        assertEquals(1, snap1.totalAttempts)
        assertEquals(1, snap1.currentStreak)
        assertEquals(1, snap1.bestStreak)
        assertTrue(snap1.statusBanner.contains("MULTI WIN"))
        ctrl.onPhysicsTick(0.1f, GamePhase.IDLE_OBSERVE, 0)

        // Turn 2: Single win (Shiba Loaf bit 4) -> streak = 2, best = 2.
        ctrl.onPrimaryActionPressed()
        ctrl.onPrimaryActionPressed()
        ctrl.onPhysicsTick(0.1f, GamePhase.DROPPING_CLAW, 0)
        ctrl.onPhysicsTick(0.1f, GamePhase.RELEASING, 1 shl 4)
        ctrl.onPhysicsTick(0.1f, GamePhase.RESULT_COOLDOWN, 0)
        assertEquals(2, ctrl.snapshot().currentStreak)
        assertEquals(2, ctrl.snapshot().bestStreak)
        ctrl.onPhysicsTick(0.1f, GamePhase.IDLE_OBSERVE, 0)

        // Turn 3: Miss -> currentStreak resets to 0, bestStreak remains 2.
        ctrl.onPrimaryActionPressed()
        ctrl.onPrimaryActionPressed()
        ctrl.onPhysicsTick(0.1f, GamePhase.DROPPING_CLAW, 0)
        ctrl.onPhysicsTick(0.1f, GamePhase.RESULT_COOLDOWN, 0)
        assertEquals(0, ctrl.snapshot().currentStreak)
        assertEquals(2, ctrl.snapshot().bestStreak)
        assertTrue(ctrl.snapshot().lastTurnMissed)
        ctrl.onPhysicsTick(0.1f, GamePhase.IDLE_OBSERVE, 0)

        // Cold restart from persisted JSON restores exact collection & streaks.
        val encoded = CollectionJsonCodec.encode(store.load())
        val restarted = GameSessionController(InMemoryCollectionStore(CollectionJsonCodec.decodeOrDefault(encoded)))
        val rSnap = restarted.snapshot()
        assertEquals(2, rSnap.credits)
        assertEquals(3, rSnap.distinctCaught)
        assertEquals(3, rSnap.totalWins)
        assertEquals(3, rSnap.totalAttempts)
        assertEquals(0, rSnap.currentStreak)
        assertEquals(2, rSnap.bestStreak)
    }

    @Test
    fun buzzerBeaterLateChuteDropDuringResultRestoresStreakAndCreditsPrize() {
        val store = InMemoryCollectionStore(CollectionSnapshot(credits = 4, currentStreak = 2, bestStreak = 2))
        val ctrl = GameSessionController(store)

        ctrl.onPrimaryActionPressed()
        ctrl.onPrimaryActionPressed()
        ctrl.onPhysicsTick(0.1f, GamePhase.DROPPING_CLAW, 0)
        // Enter RESULT_COOLDOWN initially with 0 wins (plush still teetering on chute rim).
        ctrl.onPhysicsTick(0.1f, GamePhase.RESULT_COOLDOWN, 0)
        assertEquals(0, ctrl.snapshot().currentStreak)
        assertTrue(ctrl.snapshot().lastTurnMissed)

        // 0.3s later during RESULT_COOLDOWN, Flat Whale (bit 3) tumbles into the chute!
        ctrl.onPhysicsTick(0.1f, GamePhase.RESULT_COOLDOWN, 1 shl 3)
        val snap = ctrl.snapshot()
        assertFalse(snap.lastTurnMissed)
        assertEquals(1, snap.totalWins)
        assertEquals(3, snap.currentStreak)
        assertEquals(3, snap.bestStreak)
        assertEquals(1, ctrl.currentCollection().countFor("flat_whale"))
        assertTrue(snap.statusBanner.contains("PANCAKE WHALE"))
    }
}
