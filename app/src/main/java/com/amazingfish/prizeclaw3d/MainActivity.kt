package com.amazingfish.prizeclaw3d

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
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.amazingfish.prizeclaw3d.math.ProjectionMode
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.physics.NativeClawPhysics
import com.amazingfish.prizeclaw3d.render.FilamentRenderer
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
 * 4 structurally distinct plush toys, Spring Bone elasticity, cozy Filament rendering,
 * Android VibrationEffect haptics, and real-time optical/performance telemetry HUD.
 */
class MainActivity : AppCompatActivity() {

    private lateinit var surfaceView: SurfaceView
    private lateinit var hudCard: LinearLayout
    private lateinit var hudText: TextView
    private lateinit var scoreBadge: TextView
    private lateinit var phaseLabel: TextView
    private lateinit var joystick: JoystickView
    private lateinit var btnDropClaw: Button
    private lateinit var btnResetJitter: Button
    private lateinit var btnResetPlush: Button
    private lateinit var btnRecordTrace: Button
    private lateinit var btnToggleSim: Button
    private lateinit var btnToggleHud: Button
    private lateinit var btnToggleOptics: Button
    private lateinit var btnToggleDelegate: Button

    private lateinit var trackerController: HeadTrackerController
    private lateinit var filamentRenderer: FilamentRenderer

    private val mainHandler = Handler(Looper.getMainLooper())
    private var hudVisible = true
    private var touchSimEnabled = false
    private var simEyeMeters = Vec3(0f, 0.02f, 0.45f)
    private var cameraPermissionGranted = false
    private var initialized = false
    private var lastTraceStatus: String = ""
    private var lastTraceFile: File? = null
    private var hudTick = 0
    private var deviceSummary: String = ""
    private var lastScoreText: String = ""
    private var lastPhaseText: String = ""
    private var lastHudText: String = ""

    private val plushDisplayNames = arrayOf("Mochi Cat", "Lop Bunny", "Chubby Bear", "Pancake Whale")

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

            joystick.onMoveListener = { mx, mz ->
                filamentRenderer.setJoystickInput(mx, mz)
            }

            btnDropClaw.setOnClickListener {
                filamentRenderer.triggerDrop()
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

            // Optics A/B toggle (Issue #7): physical window (default) <-> legacy diorama, persisted.
            btnToggleOptics = findViewById(R.id.btnToggleOptics)
            applyProjectionMode(
                ProjectionMode.fromPersisted(
                    getSharedPreferences(PREFS_NAME, MODE_PRIVATE).getString(PREF_PROJECTION_MODE, null)
                ),
                persist = false
            )
            btnToggleOptics.setOnClickListener {
                applyProjectionMode(filamentRenderer.projectionMode.next(), persist = true)
            }

            // MediaPipe GPU/CPU delegate toggle (Issue #15): allows on-device GPU vs CPU A/B.
            btnToggleDelegate = findViewById(R.id.btnToggleDelegate)
            applyPreferredDelegate(
                com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate.fromPersisted(
                    getSharedPreferences(PREFS_NAME, MODE_PRIVATE).getString(PREF_MP_DELEGATE, null)
                ),
                persist = false
            )
            btnToggleDelegate.setOnClickListener {
                applyPreferredDelegate(trackerController.preferredDelegate().next(), persist = true)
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
        filamentRenderer.resume()
        trackerController.start(this, filamentRenderer.screenSpec, cameraPermissionGranted)
        mainHandler.post(hudRefreshRunnable)
    }

    override fun onPause() {
        super.onPause()
        if (!initialized) return
        mainHandler.removeCallbacks(hudRefreshRunnable)
        trackerController.stop()
        filamentRenderer.pause()
    }

    override fun onDestroy() {
        super.onDestroy()
        if (initialized) {
            filamentRenderer.destroy()
        }
    }

    private fun applyProjectionMode(mode: ProjectionMode, persist: Boolean) {
        filamentRenderer.projectionMode = mode
        btnToggleOptics.setText(
            when (mode) {
                ProjectionMode.PHYSICAL_WINDOW -> R.string.btn_optics_physical
                ProjectionMode.DIORAMA_LEGACY -> R.string.btn_optics_diorama
            }
        )
        if (persist) {
            getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                .putString(PREF_PROJECTION_MODE, mode.name)
                .apply()
        }
    }

    private fun applyPreferredDelegate(
        pref: com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate,
        persist: Boolean
    ) {
        trackerController.setPreferredDelegate(pref)
        btnToggleDelegate.setText(
            when (pref) {
                com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate.GPU -> R.string.btn_delegate_gpu
                com.amazingfish.prizeclaw3d.tracking.FrontCameraTracker.PreferredDelegate.CPU -> R.string.btn_delegate_cpu
            }
        )
        if (persist) {
            getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                .putString(PREF_MP_DELEGATE, pref.name)
                .apply()
        }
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

    private fun updateHudAndGameUi() {
        val gs = filamentRenderer.gameStatus
        val newScore = String.format(Locale.US, "WINS %d / %d", gs.totalWins, gs.totalAttempts)
        if (newScore != lastScoreText) {
            lastScoreText = newScore
            scoreBadge.text = newScore
        }

        val isReady = gs.phase == NativeClawPhysics.GamePhase.IDLE_OBSERVE ||
            gs.phase == NativeClawPhysics.GamePhase.MOVING_GANTRY
        if (btnDropClaw.isEnabled != isReady) {
            btnDropClaw.isEnabled = isReady
            btnDropClaw.alpha = if (isReady) 1.0f else 0.55f
        }

        val newPhase = if (gs.phase == NativeClawPhysics.GamePhase.RESULT_COOLDOWN && gs.lastWonPlushIndex in plushDisplayNames.indices) {
            "GOT ${plushDisplayNames[gs.lastWonPlushIndex].uppercase(Locale.US)}!"
        } else {
            gs.phase.label
        }
        if (newPhase != lastPhaseText) {
            lastPhaseText = newPhase
            phaseLabel.text = newPhase
        }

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
        val opticsSuffix = "\nOptics : ${filamentRenderer.projectionMode.hudLabel}"
        val scrJitOk = if (q.probeBackJitterPx <= com.amazingfish.prizeclaw3d.telemetry.QualityTelemetry.SCREEN_JITTER_PASS_PX) "PASS" else "HIGH"
        val qualitySuffix = String.format(
            Locale.US,
            "\nM2P    : p50 %.0f / p95 %.0f ms (n=%d)" +
                "\nPred   : horizon %.0f ms | residual≈%.0f ms" +
                "\nStages : exp→res %.0f | res→smp %.0f | smp→pres %.0f ms" +
                "\nCam    : e2a %.0f | a2s %.0f | s2r %.0f ms" +
                "\nVioCal : kfx %.2f kfy %.2f lag %+.0fms (n=%d)" +
                "\nScrJit : mid %.2f / back %.2f px [%s]" +
                "\nFrames : jank %d/%d @%.0fHz | FaceLoss %.0f%% | Therm %s" +
                "\nDevice : %s",
            q.m2pP50Ms, q.m2pP95Ms, q.latencySamples,
            q.horizonP50Ms, q.m2pP50Ms - q.horizonP50Ms,
            q.e2rP50Ms, q.r2sP50Ms, q.s2pP50Ms,
            q.e2aP50Ms, q.a2sP50Ms, q.s2rP50Ms,
            vioCal.kfx, vioCal.kfy, vioCal.lagOffsetMs, vioCal.sampleCount,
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

    private companion object {
        const val PREFS_NAME = "prizeclaw3d_prefs"
        const val PREF_PROJECTION_MODE = "projection_mode"
        const val PREF_MP_DELEGATE = "mp_delegate"
    }
}
