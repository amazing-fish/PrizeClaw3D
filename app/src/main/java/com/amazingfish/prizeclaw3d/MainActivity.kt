package com.amazingfish.prizeclaw3d

import android.content.res.ColorStateList
import android.graphics.Color
import android.Manifest
import android.annotation.SuppressLint
import android.content.pm.PackageManager
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.view.MotionEvent
import android.view.SurfaceView
import android.view.View
import android.view.WindowManager
import android.widget.Button
import android.widget.LinearLayout
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.amazingfish.prizeclaw3d.game.GameSessionController
import com.amazingfish.prizeclaw3d.game.PlushCatalog
import com.amazingfish.prizeclaw3d.game.SharedPreferencesCollectionStore
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.render.FilamentRenderer
import com.amazingfish.prizeclaw3d.render.OpticalBenchEyePreset
import com.amazingfish.prizeclaw3d.tracking.EyeTrackingMode
import com.amazingfish.prizeclaw3d.tracking.HeadTrackerController
import com.amazingfish.prizeclaw3d.ui.JoystickView
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * Full Vertical Slice Entry Activity:
 * Combines real Kooima off-axis head tracking, 120Hz Jolt Physics 3-prong claw mechanics,
 * 6 structurally distinct plush toys, arcade coin/countdown/mid-descent-stop session loop,
 * persistent prize collection, Spring Bone elasticity, cozy Filament rendering,
 * Android VibrationEffect haptics, and real-time optical/performance telemetry HUD.
 */
class MainActivity : AppCompatActivity() {

    private lateinit var surfaceView: SurfaceView
    private lateinit var hudCard: LinearLayout
    private lateinit var hudText: TextView
    private lateinit var scoreBadge: TextView
    private lateinit var phaseLabel: TextView
    private lateinit var joystick: JoystickView
    private lateinit var controlDeckContainer: View
    private lateinit var btnDropClaw: Button
    private lateinit var btnResetJitter: Button
    private lateinit var btnResetPlush: Button
    private lateinit var btnRecordTrace: Button
    private lateinit var btnToggleSim: Button
    private lateinit var btnToggleHud: Button
    private lateinit var btnToggleAudio: Button
    private lateinit var btnToggleDelegate: Button
    private lateinit var btnToggleBench: Button
    private lateinit var btnCycleEyePreset: Button

    private lateinit var trackerController: HeadTrackerController
    private lateinit var filamentRenderer: FilamentRenderer
    private lateinit var sessionController: GameSessionController

    private val mainHandler = Handler(Looper.getMainLooper())
    private var hudVisible = true
    private var audioMuted = false
    private var touchSimEnabled = false
    private var opticalBenchEnabled = false
    private var opticalBenchEyePreset = OpticalBenchEyePreset.LIVE
    private var simEyeMeters = Vec3(0f, 0.02f, 0.45f)
    private var cameraPermissionGranted = false
    private var initialized = false
    private var lastTraceStatus: String = ""
    private var lastTraceFile: File? = null
    private var hudTick = 0
    private var lastSessionTickMs = 0L
    private var deviceSummary: String = ""
    private var lastScoreText: String = ""
    private var lastPhaseText: String = ""
    private var lastHudText: String = ""
    private var lastActionMode: GameSessionController.ActionButtonMode? = null
    private var collectionDialog: AlertDialog? = null

    private val cameraPermissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestPermission()
    ) { granted ->
        cameraPermissionGranted = granted
        if (!initialized) return@registerForActivityResult
        if (granted) {
            trackerController.start(this, filamentRenderer.screenSpec, cameraPermissionGranted = true)
        } else {
            setTouchSimMode(true)
        }
    }

    private val hudRefreshRunnable = object : Runnable {
        override fun run() {
            if (!initialized) return
            filamentRenderer.ensureLoopAlive()
            updateHudAndGameUi()
            mainHandler.postDelayed(this, 100L)
        }
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        try {
            WindowCompat.setDecorFitsSystemWindows(window, false)
            window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
            setContentView(R.layout.activity_main)
            hideSystemBars()
            requestHighestRefreshRate()

            surfaceView = findViewById(R.id.filamentSurfaceView)
            hudCard = findViewById(R.id.telemetryHudCard)
            hudText = findViewById(R.id.hudTelemetryText)
            scoreBadge = findViewById(R.id.scoreBadge)
            phaseLabel = findViewById(R.id.phaseLabel)
            joystick = findViewById(R.id.clawJoystick)
            btnDropClaw = findViewById(R.id.btnDropClaw)
            btnResetJitter = findViewById(R.id.btnResetJitter)
            btnResetPlush = findViewById(R.id.btnResetPlush)
            btnRecordTrace = findViewById(R.id.btnRecordTrace)
            btnToggleSim = findViewById(R.id.btnToggleSim)
            btnToggleHud = findViewById(R.id.btnToggleHud)
            btnToggleAudio = findViewById(R.id.btnToggleAudio)

            sessionController = GameSessionController(SharedPreferencesCollectionStore(this))
            lastSessionTickMs = SystemClock.uptimeMillis()

            trackerController = HeadTrackerController(this)
            filamentRenderer = FilamentRenderer(
                context = this,
                surfaceView = surfaceView,
                trackerController = trackerController,
                onScreenSpecUpdated = { spec ->
                    if (cameraPermissionGranted) {
                        trackerController.start(this, spec, cameraPermissionGranted = true)
                    }
                }
            )
            filamentRenderer.init()
            initialized = true

            scoreBadge.setOnClickListener {
                showPrizeCollectionDialog()
            }

            joystick.onMoveListener = { mx, mz ->
                val prevStage = sessionController.snapshot().stage
                if (sessionController.onJoystickInput(mx, mz)) {
                    filamentRenderer.setJoystickInput(mx, mz)
                } else {
                    filamentRenderer.setJoystickInput(0f, 0f)
                }
                val nextSnap = sessionController.snapshot()
                if (prevStage == GameSessionController.SessionStage.INSERT_COIN &&
                    nextSnap.stage == GameSessionController.SessionStage.AIMING
                ) {
                    filamentRenderer.playCoinInsertSound()
                }
                renderSessionUi(nextSnap)
            }

            btnDropClaw.setOnClickListener {
                val prevStage = sessionController.snapshot().stage
                val prevCredits = sessionController.snapshot().credits
                when (sessionController.onPrimaryActionPressed()) {
                    GameSessionController.PhysicsCommand.TRIGGER_DROP -> {
                        filamentRenderer.setJoystickInput(0f, 0f)
                        filamentRenderer.triggerDrop()
                    }
                    GameSessionController.PhysicsCommand.TRIGGER_STOP_DESCENT -> {
                        val accepted = filamentRenderer.triggerStopDescent()
                        sessionController.onStopDescentResult(accepted)
                    }
                    GameSessionController.PhysicsCommand.NONE -> Unit
                }
                val nextSnap = sessionController.snapshot()
                if (prevStage == GameSessionController.SessionStage.INSERT_COIN &&
                    (nextSnap.stage == GameSessionController.SessionStage.AIMING || nextSnap.credits > prevCredits)
                ) {
                    filamentRenderer.playCoinInsertSound()
                }
                renderSessionUi(nextSnap)
            }

            btnResetJitter.setOnClickListener {
                trackerController.telemetry.resetJitterWindow()
            }

            btnResetPlush.setOnClickListener {
                filamentRenderer.resetPlushies()
            }

            btnRecordTrace.setOnClickListener {
                toggleTraceRecording()
            }
            btnRecordTrace.setOnLongClickListener {
                val f = lastTraceFile
                if (f != null && f.exists()) shareTrace(f)
                true
            }

            btnToggleSim.setOnClickListener {
                setTouchSimMode(!touchSimEnabled)
            }

            btnToggleHud.setOnClickListener {
                hudVisible = !hudVisible
                hudCard.visibility = if (hudVisible) View.VISIBLE else View.GONE
                btnToggleHud.setText(if (hudVisible) R.string.hud_toggle_hide else R.string.hud_toggle_show)
            }

            btnToggleAudio.setOnClickListener {
                audioMuted = !audioMuted
                filamentRenderer.setAudioMuted(audioMuted)
                btnToggleAudio.setText(if (audioMuted) R.string.btn_sfx_off else R.string.btn_sfx_on)
            }

            // MediaPipe GPU/CPU delegate toggle (Issue #15): always start on faster GPU; session-only A/B toggle.
            btnToggleDelegate = findViewById(R.id.btnToggleDelegate)
            applyPreferredDelegate(
                com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate.GPU
            )
            btnToggleDelegate.setOnClickListener {
                applyPreferredDelegate(trackerController.preferredDelegate().next())
            }

            controlDeckContainer = findViewById(R.id.controlDeckContainer)
            btnToggleBench = findViewById(R.id.btnToggleBench)
            btnCycleEyePreset = findViewById(R.id.btnCycleEyePreset)
            btnToggleBench.setOnClickListener {
                setOpticalBenchMode(!opticalBenchEnabled)
            }
            btnCycleEyePreset.setOnClickListener {
                applyOpticalBenchEyePreset(opticalBenchEyePreset.next())
            }

            // Touch-drag eye simulation on open viewport when Touch Sim mode is active
            surfaceView.setOnTouchListener { v, event ->
                if (!touchSimEnabled) return@setOnTouchListener false
                when (event.actionMasked) {
                    MotionEvent.ACTION_DOWN, MotionEvent.ACTION_MOVE -> {
                        val nx = ((event.x / v.width.coerceAtLeast(1)) - 0.5f) * 2f
                        val ny = (0.5f - (event.y / v.height.coerceAtLeast(1))) * 2f
                        val z = 0.45f
                        val maxLat = z * 1.05f // ~±46° physical -> ~±56° diorama peek
                        simEyeMeters = Vec3(
                            (nx * maxLat).coerceIn(-maxLat, maxLat),
                            (ny * maxLat).coerceIn(-maxLat, maxLat),
                            z
                        )
                        trackerController.fusion.setManualOverride(simEyeMeters)
                        true
                    }
                    else -> false
                }
            }

            cameraPermissionGranted = ContextCompat.checkSelfPermission(
                this,
                Manifest.permission.CAMERA
            ) == PackageManager.PERMISSION_GRANTED

            if (!cameraPermissionGranted) {
                cameraPermissionLauncher.launch(Manifest.permission.CAMERA)
            }
        } catch (t: Throwable) {
            showStartupErrorScreen(t)
        }
    }

    private fun toggleTraceRecording() {
        if (trackerController.traceRecorder.isRecording()) {
            trackerController.stopTraceRecording()
            return
        }
        val baseDir = getExternalFilesDir(null) ?: filesDir
        val traceDir = File(baseDir, "traces")
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        // JSONL content, `.txt` extension so it can be attached to GitHub Issues straight from a phone.
        val model = android.os.Build.MODEL.replace(Regex("[^A-Za-z0-9]+"), "-").trim('-').take(24)
        val outFile = File(traceDir, "trace_${stamp}_${model}.jsonl.txt")
        val started = trackerController.startTraceRecording(outFile) { summary, err ->
            mainHandler.post {
                btnRecordTrace.setText(R.string.btn_record_trace)
                if (summary != null) {
                    lastTraceFile = summary.file
                    lastTraceStatus = "Saved ${summary.file.name} (G:${summary.gyroCount} C:${summary.cameraCount} T:${summary.telemetryCount}) · long-press Rec to re-share"
                    android.widget.Toast.makeText(
                        this@MainActivity,
                        "Trace saved: ${summary.file.name}\n(gyro=${summary.gyroCount}, cam=${summary.cameraCount})",
                        android.widget.Toast.LENGTH_LONG
                    ).show()
                    shareTrace(summary.file)
                } else {
                    lastTraceStatus = "Trace error: ${err?.message}"
                    android.widget.Toast.makeText(
                        this@MainActivity,
                        "Trace save failed: ${err?.message}",
                        android.widget.Toast.LENGTH_SHORT
                    ).show()
                }
            }
        }
        if (started) {
            lastTraceStatus = "Recording 15s JSONL..."
            android.widget.Toast.makeText(
                this,
                "Recording 15s raw VIO trace...",
                android.widget.Toast.LENGTH_SHORT
            ).show()
        }
    }

    /** Opens the Android share sheet for a recorded trace (FileProvider URI, no adb needed). */
    private fun shareTrace(file: File) {
        try {
            val uri = androidx.core.content.FileProvider.getUriForFile(
                this,
                "$packageName.fileprovider",
                file
            )
            val send = android.content.Intent(android.content.Intent.ACTION_SEND).apply {
                type = "text/plain"
                putExtra(android.content.Intent.EXTRA_STREAM, uri)
                putExtra(android.content.Intent.EXTRA_SUBJECT, "PrizeClaw3D trace ${file.name}")
                addFlags(android.content.Intent.FLAG_GRANT_READ_URI_PERMISSION)
            }
            startActivity(android.content.Intent.createChooser(send, "Share trace ${file.name}"))
        } catch (t: Throwable) {
            android.util.Log.w("PrizeClaw3D", "Trace share failed", t)
            android.widget.Toast.makeText(this, "Share failed: ${t.message}", android.widget.Toast.LENGTH_SHORT).show()
        }
    }

    private fun showStartupErrorScreen(t: Throwable) {
        val trace = android.util.Log.getStackTraceString(t)
        android.util.Log.e("PrizeClaw3D", "Startup failure", t)
        val scroll = android.widget.ScrollView(this).apply {
            setBackgroundColor(android.graphics.Color.parseColor("#1B1816"))
            setPadding(36, 96, 36, 48)
        }
        val tv = TextView(this).apply {
            text = "PrizeClaw3D Startup Error (tap to copy):\n\n$trace"
            setTextColor(android.graphics.Color.parseColor("#FFD2C4"))
            textSize = 12f
            typeface = android.graphics.Typeface.MONOSPACE
            setOnClickListener {
                val cm = getSystemService(android.content.Context.CLIPBOARD_SERVICE) as? android.content.ClipboardManager
                cm?.setPrimaryClip(android.content.ClipData.newPlainText("PrizeClaw3D Crash", trace))
                android.widget.Toast.makeText(this@MainActivity, "Copied crash log", android.widget.Toast.LENGTH_SHORT).show()
            }
        }
        scroll.addView(tv)
        setContentView(scroll)
    }

    override fun onResume() {
        super.onResume()
        if (!initialized) return
        hideSystemBars()
        lastSessionTickMs = SystemClock.uptimeMillis()
        if (collectionDialog?.isShowing != true) {
            sessionController.onResume()
        }
        filamentRenderer.resume()
        trackerController.start(this, filamentRenderer.screenSpec, cameraPermissionGranted)
        mainHandler.post(hudRefreshRunnable)
    }

    override fun onPause() {
        super.onPause()
        if (!initialized) return
        sessionController.onPause()
        filamentRenderer.setJoystickInput(0f, 0f)
        mainHandler.removeCallbacks(hudRefreshRunnable)
        trackerController.stop()
        filamentRenderer.pause()
    }

    override fun onDestroy() {
        super.onDestroy()
        collectionDialog?.dismiss()
        collectionDialog = null
        if (initialized) {
            filamentRenderer.destroy()
        }
    }

    private fun applyPreferredDelegate(
        pref: com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate
    ) {
        trackerController.setPreferredDelegate(pref)
        btnToggleDelegate.setText(
            when (pref) {
                com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate.GPU -> R.string.btn_delegate_gpu
                com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate.CPU -> R.string.btn_delegate_cpu
            }
        )
    }

    private fun setTouchSimMode(enabled: Boolean) {
        touchSimEnabled = enabled
        if (enabled) {
            trackerController.fusion.setManualOverride(simEyeMeters)
            btnToggleSim.setText(R.string.btn_cam_track)
        } else {
            trackerController.fusion.setManualOverride(null)
            btnToggleSim.setText(R.string.btn_touch_sim)
        }
    }

    private fun setOpticalBenchMode(enabled: Boolean) {
        opticalBenchEnabled = enabled
        filamentRenderer.setOpticalBenchMode(enabled)
        btnToggleBench.setText(if (enabled) R.string.btn_bench_on else R.string.btn_bench_off)
        btnCycleEyePreset.visibility = if (enabled) View.VISIBLE else View.GONE
        controlDeckContainer.visibility = if (enabled) View.GONE else View.VISIBLE
        if (!enabled) {
            applyOpticalBenchEyePreset(OpticalBenchEyePreset.LIVE)
        }
    }

    private fun applyOpticalBenchEyePreset(preset: OpticalBenchEyePreset) {
        opticalBenchEyePreset = preset
        filamentRenderer.setOpticalBenchEyePreset(preset)
        btnCycleEyePreset.text = preset.buttonLabel
    }

    private fun showPrizeCollectionDialog() {
        collectionDialog?.dismiss()
        sessionController.onPause()

        val col = sessionController.currentCollection()
        val playfieldMask = filamentRenderer.gameStatus.playfieldPlushMask
        val lines = StringBuilder()
        lines.append(
            String.format(
                Locale.US,
                "Credits: %d  |  Wins: %d / %d  |  Streak: %d (Best %d)\n\n",
                col.credits,
                col.totalWins,
                col.totalAttempts,
                col.currentStreak,
                col.bestStreak
            )
        )
        for (spec in PlushCatalog.all) {
            val count = col.countFor(spec.id)
            val statusMark = if (count > 0) "★ x$count" else "○ Locked"
            val locTag = if ((playfieldMask and (1 shl spec.index)) != 0) "On Stage" else "In Tray"
            lines.append(
                String.format(
                    Locale.US,
                    "%s  %s (%s)\n    %s · %s\n",
                    statusMark.padEnd(8),
                    spec.displayName,
                    spec.difficultyTag,
                    spec.subtitle,
                    locTag
                )
            )
        }

        collectionDialog = AlertDialog.Builder(this)
            .setTitle("Prize Collection (${col.distinctCaughtCount}/${PlushCatalog.count})")
            .setMessage(lines.toString().trimEnd())
            .setPositiveButton("Close", null)
            .setNeutralButton("Restock Tray") { _, _ ->
                val count = filamentRenderer.restockWonPlushies()
                val msg = if (count > 0) "Restocked $count plushies to playfield" else "Playfield is already full"
                android.widget.Toast.makeText(this, msg, android.widget.Toast.LENGTH_SHORT).show()
            }
            .setNegativeButton("+5 Coins") { _, _ ->
                filamentRenderer.playCoinInsertSound()
                renderSessionUi(sessionController.grantFreeRefill())
            }
            .setOnDismissListener {
                collectionDialog = null
                lastSessionTickMs = SystemClock.uptimeMillis()
                if (!isDestroyed && !isFinishing) {
                    sessionController.onResume()
                    hideSystemBars()
                }
            }
            .show()
    }

    private fun renderSessionUi(snap: GameSessionController.SessionUiSnapshot) {
        val streakSuffix = if (snap.currentStreak > 0) " · x${snap.currentStreak}" else ""
        val newScore = String.format(
            Locale.US,
            "COINS %d · PRIZES %d/%d%s",
            snap.credits,
            snap.distinctCaught,
            snap.totalCatalog,
            streakSuffix
        )
        if (newScore != lastScoreText) {
            lastScoreText = newScore
            scoreBadge.text = newScore
        }

        if (snap.statusBanner != lastPhaseText) {
            lastPhaseText = snap.statusBanner
            phaseLabel.text = snap.statusBanner
        }

        if (snap.actionMode != lastActionMode) {
            lastActionMode = snap.actionMode
            val (labelRes, tintHex, enabled) = when (snap.actionMode) {
                GameSessionController.ActionButtonMode.INSERT_COIN -> Triple(R.string.btn_insert_coin, "#E28473", true)
                GameSessionController.ActionButtonMode.REFILL_COINS -> Triple(R.string.btn_refill_coins, "#D49A42", true)
                GameSessionController.ActionButtonMode.DROP -> Triple(R.string.btn_drop_claw, "#E06B58", true)
                GameSessionController.ActionButtonMode.STOP_DESCENT -> Triple(R.string.btn_stop_descent, "#E5952F", true)
                GameSessionController.ActionButtonMode.BUSY -> Triple(R.string.btn_busy_wait, "#8F7B72", false)
            }
            btnDropClaw.setText(labelRes)
            btnDropClaw.backgroundTintList = ColorStateList.valueOf(Color.parseColor(tintHex))
            btnDropClaw.isEnabled = enabled
            btnDropClaw.alpha = if (enabled) 1.0f else 0.55f
        }
    }

    private fun updateHudAndGameUi() {
        val nowMs = SystemClock.uptimeMillis()
        val dtSec = ((nowMs - lastSessionTickMs).coerceAtLeast(0L)) * 0.001f
        lastSessionTickMs = nowMs

        val gs = filamentRenderer.gameStatus
        val newlyWonMask = filamentRenderer.drainNewlyWonPlushMask()
        val autoCmd = sessionController.onPhysicsTick(
            dtSeconds = dtSec,
            physicsPhase = gs.phase,
            newlyWonPlushMask = newlyWonMask
        )
        if (autoCmd == GameSessionController.PhysicsCommand.TRIGGER_DROP) {
            filamentRenderer.setJoystickInput(0f, 0f)
            filamentRenderer.triggerDrop()
        }
        renderSessionUi(sessionController.snapshot())

        val nowNanos = SystemClock.elapsedRealtimeNanos()
        if (trackerController.traceRecorder.isRecording()) {
            val remSec = trackerController.traceRecorder.remainingSeconds(nowNanos)
            val recLabel = String.format(Locale.US, "Stop %.0fs", remSec)
            if (btnRecordTrace.text != recLabel) {
                btnRecordTrace.text = recLabel
            }
        } else if (btnRecordTrace.text != getString(R.string.btn_record_trace)) {
            btnRecordTrace.setText(R.string.btn_record_trace)
        }

        // Thermal poll at ~1 Hz runs even with the HUD hidden so trace `tel`/`summary` stay populated.
        if (hudTick % 10 == 0) {
            trackerController.telemetry.quality.setThermalStatus(
                com.amazingfish.prizeclaw3d.telemetry.DeviceInfoCollector.thermalStatusName(this)
            )
        }
        val refreshDeviceSummary = hudTick % 30 == 0
        hudTick++

        if (!hudVisible) return
        if (refreshDeviceSummary || deviceSummary.isEmpty()) {
            deviceSummary = trackerController.deviceInfo()?.hudSummary() ?: ""
        }
        val snap = trackerController.telemetry.snapshot(nowNanos)
        val q = trackerController.telemetry.quality.snapshot(nowNanos)
        val vioCal = trackerController.vioSelfCalSnapshot()
        val spec = filamentRenderer.screenSpec
        val jitterOk = if (snap.jitter10sRmsMm < 1.2f) "PASS" else "HIGH"
        val p99Ok = if (snap.renderP99Ms <= q.p99PassThresholdMs || snap.renderP99Ms == 0f) "PASS" else "OVER"
        val modeTag = when (snap.trackingMode) {
            EyeTrackingMode.BINOCULAR -> "BINOC"
            EyeTrackingMode.SINGLE_EYE_LEFT -> "1EYE-L"
            EyeTrackingMode.SINGLE_EYE_RIGHT -> "1EYE-R"
            EyeTrackingMode.CRANIAL_PNP -> "PNP"
        }
        val gyroTag = if (snap.oosmGyroActive) {
            String.format(Locale.US, "OOSM %.0fHz", snap.gyroRateHz)
        } else if (snap.gyroPredicted) {
            "QUAT"
        } else {
            "OFF"
        }
        val traceSuffix = if (lastTraceStatus.isNotEmpty()) "\nTrace  : $lastTraceStatus" else ""
        val rawZ = trackerController.lastRawSolvedDepthMeters()
        val rawZStr = if (rawZ.isFinite()) {
            val clampTag = if (trackerController.lastDepthClamped()) " [CLAMP!]" else ""
            String.format(Locale.US, "%.0fmm%s", rawZ * 1000f, clampTag)
        } else {
            "n/a"
        }
        val opticsSuffix = String.format(
            Locale.US,
            "\nOptics : Physical | Bench:%s (%s) | RawZ:%s",
            if (opticalBenchEnabled) "50mm" else "OFF",
            opticalBenchEyePreset.wireTag,
            rawZStr
        )
        val scrJitOk = if (q.probeBackJitterPx <= com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry.SCREEN_JITTER_PASS_PX) "PASS" else "HIGH"
        val vioSrcTag = when (vioCal.source) {
            com.amazingfish.prizeclaw3d.tracking.VioCameraSelfCalibrator.CalibrationSource.CONVERGED -> "LOCKED"
            com.amazingfish.prizeclaw3d.tracking.VioCameraSelfCalibrator.CalibrationSource.PERSISTED -> "SAVED"
            com.amazingfish.prizeclaw3d.tracking.VioCameraSelfCalibrator.CalibrationSource.FACTORY_CALIBRATED -> "LENS"
            com.amazingfish.prizeclaw3d.tracking.VioCameraSelfCalibrator.CalibrationSource.NOMINAL -> "TILT-2S"
        }
        val qualitySuffix = String.format(
            Locale.US,
            "\nM2P    : p50 %.0f / p95 %.0f ms (n=%d)" +
                "\nPred   : horizon %.0f ms | residual≈%.0f ms" +
                "\nStages : exp→res %.0f | res→smp %.0f | smp→pres %.0f ms" +
                "\nCam    : e2a %.0f | a2s %.0f | s2r %.0f ms" +
                "\nVioCal : kf %.2f [%s] lag %+.0fms (n=%d)" +
                "\nScrJit : mid %.2f / back %.2f px [%s]" +
                "\nFrames : jank %d/%d @%.0fHz | FaceLoss %.0f%% | Therm %s" +
                "\nDevice : %s",
            q.m2pP50Ms, q.m2pP95Ms, q.latencySamples,
            q.horizonP50Ms, q.m2pP50Ms - q.horizonP50Ms,
            q.e2rP50Ms, q.r2sP50Ms, q.s2pP50Ms,
            q.e2aP50Ms, q.a2sP50Ms, q.s2rP50Ms,
            vioCal.kfx, vioSrcTag, vioCal.lagOffsetMs, vioCal.sampleCount,
            q.probeMidJitterPx, q.probeBackJitterPx, scrJitOk,
            q.jankCount, q.frameCount, q.refreshHz, q.faceLossRatio * 100f, q.thermal,
            deviceSummary.ifEmpty { "..." }
        )

        val newHudText = String.format(
            Locale.US,
            "Track  : %s (%s) | Yaw:%+4.1f°\n" +
                "Gyro   : %s | MP:%s | FCal:%s\n" +
                "Eye(mm): X=%+5.1f Y=%+5.1f Z=%5.1f\n" +
                "EyeJit : %.2f mm (%.1fs) [%s]\n" +
                "Render : %.1f fps | P99=%.2fms [%s]\n" +
                "CamFPS : %.1f fps | ExpLag=%.1fms\n" +
                "Calib  : %.1fx%.1fmm (%s)%s",
            snap.trackingState.name,
            modeTag,
            snap.yawDeg,
            gyroTag,
            snap.activeDelegate,
            if (snap.faceCalibrated) "OK" else "...",
            snap.eyeScreenMm.x,
            snap.eyeScreenMm.y,
            snap.eyeScreenMm.z,
            snap.jitter10sRmsMm,
            snap.jitterWindowSeconds,
            jitterOk,
            snap.renderFps,
            snap.renderP99Ms,
            p99Ok,
            snap.trackingFps,
            if (snap.cameraAgeMs.isFinite()) snap.cameraAgeMs else -1f,
            spec.widthMeters * 1000.0,
            spec.heightMeters * 1000.0,
            if (snap.calibratedFromLensIntrinsic) "LENS" else "PHYS",
            opticsSuffix + qualitySuffix + traceSuffix
        )
        if (newHudText != lastHudText) {
            lastHudText = newHudText
            hudText.text = newHudText
        }
    }

    private fun hideSystemBars() {
        val controller = WindowInsetsControllerCompat(window, window.decorView)
        controller.systemBarsBehavior =
            WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        controller.hide(WindowInsetsCompat.Type.systemBars())
    }

    /**
     * Issue #7: a 90/120 Hz panel halves the vsync + compositor share of motion-to-photon latency.
     * Many OEMs keep apps at 60 Hz unless a mode is requested, so pick the highest refresh mode
     * at the current physical resolution (never switches resolution).
     */
    private fun requestHighestRefreshRate() {
        try {
            @Suppress("DEPRECATION")
            val display = windowManager.defaultDisplay ?: return
            val current = display.mode
            val best = display.supportedModes
                .filter {
                    it.physicalWidth == current.physicalWidth &&
                        it.physicalHeight == current.physicalHeight
                }
                .maxByOrNull { it.refreshRate } ?: return
            if (window.attributes.preferredDisplayModeId != best.modeId) {
                val lp = window.attributes
                lp.preferredDisplayModeId = best.modeId
                window.attributes = lp
            }
        } catch (e: Exception) {
            android.util.Log.w("PrizeClaw3D", "High refresh request failed", e)
        }
    }
}
