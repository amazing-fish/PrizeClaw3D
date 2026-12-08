package com.amazingfish.prizeclaw3d.game

import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics.GamePhase
import java.util.Locale
import kotlin.math.ceil

/**
 * Pure-Kotlin arcade gameplay session state machine governing credits, 25s aiming countdown,
 * single-shot mid-descent emergency stop, multi-win bitmask settlement, streaks, and pause safety.
 *
 * Strictly decoupled from Android framework APIs so every boundary condition can be verified
 * deterministically on the JVM.
 */
class GameSessionController(
    private val store: CollectionStore,
    private val aimTimeoutSeconds: Float = DEFAULT_AIM_TIMEOUT_SECONDS,
    private val refillGrantCredits: Int = DEFAULT_REFILL_GRANT
) {
    enum class SessionStage {
        INSERT_COIN,
        AIMING,
        DROPPING,
        RESOLVING,
        RESULT
    }

    enum class ActionButtonMode {
        INSERT_COIN,
        REFILL_COINS,
        DROP,
        STOP_DESCENT,
        BUSY
    }

    enum class PhysicsCommand {
        NONE,
        TRIGGER_DROP,
        TRIGGER_STOP_DESCENT
    }

    data class SessionUiSnapshot(
        val stage: SessionStage,
        val actionMode: ActionButtonMode,
        val credits: Int,
        val aimSecondsRemaining: Float,
        val currentStreak: Int,
        val bestStreak: Int,
        val distinctCaught: Int,
        val totalCatalog: Int,
        val totalWins: Int,
        val totalAttempts: Int,
        val lastTurnWonPlush: List<PlushSpec>,
        val lastTurnMissed: Boolean,
        val statusBanner: String,
        val shouldForwardJoystick: Boolean
    )

    private var collection: CollectionSnapshot = store.load().sanitized()
    private var stage: SessionStage = SessionStage.INSERT_COIN
    private var aimRemainingSec: Float = aimTimeoutSeconds
    private var paused: Boolean = false
    private var stopRequestedThisTurn: Boolean = false
    private var activeTurnPendingSettlement: Boolean = false
    private var sawNonIdleSinceDrop: Boolean = false
    private var turnWonMask: Int = 0
    private var preTurnStreak: Int = 0
    private var lastTurnWon: List<PlushSpec> = emptyList()
    private var lastTurnMissed: Boolean = false
    private var lastPhysicsPhase: GamePhase = GamePhase.IDLE_OBSERVE

    fun currentCollection(): CollectionSnapshot = collection

    fun onPause() {
        paused = true
    }

    fun onResume() {
        paused = false
    }

    fun isPaused(): Boolean = paused

    /**
     * Grants a free pack of arcade credits (used when credits hit 0 or from the Prize Collection modal).
     */
    fun grantFreeRefill(): SessionUiSnapshot {
        val updatedCredits = (collection.credits + refillGrantCredits)
            .coerceAtMost(CollectionSnapshot.MAX_CREDITS)
        collection = collection.copy(credits = updatedCredits).sanitized()
        store.save(collection)
        return snapshot()
    }

    /**
     * Spends 1 credit and enters [SessionStage.AIMING] if currently awaiting coin insertion.
     * Returns `true` if a new turn started.
     */
    fun startTurnIfReady(): Boolean {
        if (stage != SessionStage.INSERT_COIN) return false
        if (!isPhysicsReadyForNewTurn(lastPhysicsPhase)) return false
        if (collection.credits <= 0) return false

        collection = collection.copy(credits = collection.credits - 1).sanitized()
        store.save(collection)
        stage = SessionStage.AIMING
        aimRemainingSec = aimTimeoutSeconds
        stopRequestedThisTurn = false
        activeTurnPendingSettlement = false
        sawNonIdleSinceDrop = false
        turnWonMask = 0
        lastTurnWon = emptyList()
        lastTurnMissed = false
        return true
    }

    /**
     * Called when the player drags the arcade joystick. If the machine is awaiting a coin and
     * the player has credits, automatically inserts 1 coin so gameplay feels effortless.
     * Returns `true` if joystick motion should be forwarded to the physics gantry.
     */
    fun onJoystickInput(moveX: Float, moveZ: Float): Boolean {
        val activeMag = moveX * moveX + moveZ * moveZ
        if (activeMag > 0.01f && stage == SessionStage.INSERT_COIN && collection.credits > 0) {
            startTurnIfReady()
        }
        return stage == SessionStage.AIMING
    }

    /**
     * Handles a tap on the primary arcade button (`INSERT COIN` / `+5 COINS` / `DROP` / `STOP!`).
     * Returns the native physics command to invoke, if any.
     */
    fun onPrimaryActionPressed(): PhysicsCommand {
        return when (stage) {
            SessionStage.INSERT_COIN -> {
                if (collection.credits <= 0) {
                    grantFreeRefill()
                } else {
                    startTurnIfReady()
                }
                PhysicsCommand.NONE
            }
            SessionStage.AIMING -> {
                launchDrop()
                PhysicsCommand.TRIGGER_DROP
            }
            SessionStage.DROPPING -> {
                if (!stopRequestedThisTurn && lastPhysicsPhase == GamePhase.DROPPING_CLAW) {
                    PhysicsCommand.TRIGGER_STOP_DESCENT
                } else {
                    PhysicsCommand.NONE
                }
            }
            SessionStage.RESOLVING, SessionStage.RESULT -> PhysicsCommand.NONE
        }
    }

    /**
     * Reports whether the native `triggerStopDescent()` call succeeded (passed the 80ms anti-bounce guard).
     */
    fun onStopDescentResult(accepted: Boolean) {
        if (accepted && stage == SessionStage.DROPPING) {
            stopRequestedThisTurn = true
            stage = SessionStage.RESOLVING
        }
    }

    /**
     * Advances session timers and settles physics phase transitions & multi-win bitmasks.
     * Returns [PhysicsCommand.TRIGGER_DROP] if the 25s aiming timer expired on this tick.
     */
    fun onPhysicsTick(
        dtSeconds: Float,
        physicsPhase: GamePhase,
        newlyWonPlushMask: Int
    ): PhysicsCommand {
        val dt = dtSeconds.coerceIn(0f, MAX_TICK_DT_SECONDS)
        lastPhysicsPhase = physicsPhase

        // 1. Capture every newly won plush bit immediately so late chute drops are NEVER lost.
        if (newlyWonPlushMask != 0) {
            if (activeTurnPendingSettlement || stage == SessionStage.DROPPING || stage == SessionStage.RESOLVING) {
                turnWonMask = turnWonMask or newlyWonPlushMask
            } else {
                // Late chute drop after RESULT already settled (e.g. plush teetered over divider edge).
                applyLateBonusWinMask(newlyWonPlushMask)
            }
        }

        // 2. Track whether physics has entered active claw-cycle phases since drop command.
        if (activeTurnPendingSettlement &&
            physicsPhase != GamePhase.IDLE_OBSERVE &&
            physicsPhase != GamePhase.MOVING_GANTRY
        ) {
            sawNonIdleSinceDrop = true
        }

        // 3. Advance session stage according to countdown and physics state machine.
        var command = PhysicsCommand.NONE
        when (stage) {
            SessionStage.INSERT_COIN -> {
                // Stay in INSERT_COIN awaiting coin/joystick input.
            }
            SessionStage.AIMING -> {
                if (!paused) {
                    aimRemainingSec = (aimRemainingSec - dt).coerceAtLeast(0f)
                    if (aimRemainingSec <= 0f) {
                        launchDrop()
                        command = PhysicsCommand.TRIGGER_DROP
                    }
                }
            }
            SessionStage.DROPPING -> {
                when (physicsPhase) {
                    GamePhase.CLOSING_GRIP,
                    GamePhase.LIFTING_CLAW,
                    GamePhase.RETURNING_TO_CHUTE,
                    GamePhase.RELEASING -> stage = SessionStage.RESOLVING
                    GamePhase.RESULT_COOLDOWN -> settleActiveTurnAndEnterResult()
                    GamePhase.IDLE_OBSERVE -> {
                        if (sawNonIdleSinceDrop) {
                            settleActiveTurnAndReturnToInsertCoin()
                        }
                    }
                    GamePhase.MOVING_GANTRY, GamePhase.DROPPING_CLAW -> Unit
                }
            }
            SessionStage.RESOLVING -> {
                when (physicsPhase) {
                    GamePhase.RESULT_COOLDOWN -> settleActiveTurnAndEnterResult()
                    GamePhase.IDLE_OBSERVE -> {
                        if (sawNonIdleSinceDrop) {
                            settleActiveTurnAndReturnToInsertCoin()
                        }
                    }
                    else -> Unit
                }
            }
            SessionStage.RESULT -> {
                if (physicsPhase == GamePhase.IDLE_OBSERVE || physicsPhase == GamePhase.MOVING_GANTRY) {
                    stage = SessionStage.INSERT_COIN
                }
            }
        }

        return command
    }

    fun snapshot(): SessionUiSnapshot {
        val actionMode = when (stage) {
            SessionStage.INSERT_COIN -> {
                if (collection.credits <= 0) ActionButtonMode.REFILL_COINS else ActionButtonMode.INSERT_COIN
            }
            SessionStage.AIMING -> ActionButtonMode.DROP
            SessionStage.DROPPING -> {
                if (!stopRequestedThisTurn && lastPhysicsPhase == GamePhase.DROPPING_CLAW) {
                    ActionButtonMode.STOP_DESCENT
                } else {
                    ActionButtonMode.BUSY
                }
            }
            SessionStage.RESOLVING, SessionStage.RESULT -> ActionButtonMode.BUSY
        }

        val banner = buildStatusBanner()
        return SessionUiSnapshot(
            stage = stage,
            actionMode = actionMode,
            credits = collection.credits,
            aimSecondsRemaining = aimRemainingSec,
            currentStreak = collection.currentStreak,
            bestStreak = collection.bestStreak,
            distinctCaught = collection.distinctCaughtCount,
            totalCatalog = PlushCatalog.count,
            totalWins = collection.totalWins,
            totalAttempts = collection.totalAttempts,
            lastTurnWonPlush = lastTurnWon,
            lastTurnMissed = lastTurnMissed,
            statusBanner = banner,
            shouldForwardJoystick = stage == SessionStage.AIMING
        )
    }

    private fun launchDrop() {
        stage = SessionStage.DROPPING
        stopRequestedThisTurn = false
        activeTurnPendingSettlement = true
        sawNonIdleSinceDrop = false
        turnWonMask = 0
        lastTurnWon = emptyList()
        lastTurnMissed = false
    }

    private fun settleActiveTurnAndEnterResult() {
        settleActiveTurnCore()
        stage = SessionStage.RESULT
    }

    private fun settleActiveTurnAndReturnToInsertCoin() {
        settleActiveTurnCore()
        stage = SessionStage.INSERT_COIN
    }

    private fun settleActiveTurnCore() {
        if (!activeTurnPendingSettlement) return
        activeTurnPendingSettlement = false
        sawNonIdleSinceDrop = false

        val wonList = PlushCatalog.decodeBitmask(turnWonMask)
        turnWonMask = 0

        val updatedCounts = LinkedHashMap(collection.caughtCounts)
        for (spec in wonList) {
            updatedCounts[spec.id] = (updatedCounts[spec.id] ?: 0) + 1
        }
        preTurnStreak = collection.currentStreak
        val nextStreak = if (wonList.isNotEmpty()) preTurnStreak + 1 else 0
        val nextBest = maxOf(collection.bestStreak, nextStreak)
        collection = collection.copy(
            caughtCounts = updatedCounts,
            totalAttempts = collection.totalAttempts + 1,
            totalWins = collection.totalWins + wonList.size,
            currentStreak = nextStreak,
            bestStreak = nextBest
        ).sanitized()
        store.save(collection)

        lastTurnWon = wonList
        lastTurnMissed = wonList.isEmpty()
    }

    private fun applyLateBonusWinMask(mask: Int) {
        val wonList = PlushCatalog.decodeBitmask(mask)
        if (wonList.isEmpty()) return

        val updatedCounts = LinkedHashMap(collection.caughtCounts)
        for (spec in wonList) {
            updatedCounts[spec.id] = (updatedCounts[spec.id] ?: 0) + 1
        }
        val nextStreak = if (lastTurnMissed) {
            preTurnStreak + 1
        } else if (collection.currentStreak == 0) {
            1
        } else {
            collection.currentStreak
        }
        val nextBest = maxOf(collection.bestStreak, nextStreak)
        collection = collection.copy(
            caughtCounts = updatedCounts,
            totalWins = collection.totalWins + wonList.size,
            currentStreak = nextStreak,
            bestStreak = nextBest
        ).sanitized()
        store.save(collection)

        lastTurnWon = (lastTurnWon + wonList).distinctBy { it.id }
        lastTurnMissed = false
    }

    private fun buildStatusBanner(): String {
        return when (stage) {
            SessionStage.INSERT_COIN -> {
                if (collection.credits <= 0) {
                    "OUT OF COINS · TAP +5"
                } else if (lastTurnWon.size >= 2) {
                    "DOUBLE WIN! (${lastTurnWon.size}) · READY"
                } else if (lastTurnWon.size == 1) {
                    "WON ${lastTurnWon[0].displayName.uppercase(Locale.US)}! · READY"
                } else {
                    "TAP PLAY OR MOVE STICK"
                }
            }
            SessionStage.AIMING -> {
                val sec = ceil(aimRemainingSec.toDouble()).toInt().coerceAtLeast(0)
                if (paused) "PAUSED · ${sec}s" else "AIM · ${sec}s"
            }
            SessionStage.DROPPING -> {
                if (!stopRequestedThisTurn && lastPhysicsPhase == GamePhase.DROPPING_CLAW) {
                    "DROPPING · TAP STOP!"
                } else {
                    "DROPPING"
                }
            }
            SessionStage.RESOLVING -> lastPhysicsPhase.label
            SessionStage.RESULT -> {
                when {
                    lastTurnWon.size >= 2 -> "MULTI WIN! x${lastTurnWon.size}!"
                    lastTurnWon.size == 1 -> "GOT ${lastTurnWon[0].displayName.uppercase(Locale.US)}!"
                    else -> "ALMOST! TRY AGAIN"
                }
            }
        }
    }

    private fun isPhysicsReadyForNewTurn(phase: GamePhase): Boolean =
        phase == GamePhase.IDLE_OBSERVE || phase == GamePhase.MOVING_GANTRY

    companion object {
        const val DEFAULT_AIM_TIMEOUT_SECONDS = 25f
        const val DEFAULT_REFILL_GRANT = 5
        private const val MAX_TICK_DT_SECONDS = 0.25f
    }
}
