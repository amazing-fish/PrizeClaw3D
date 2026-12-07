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
import com.amazingfish.prizeclaw3d.math.Vec3
import com.amazingfish.prizeclaw3d.render.FilamentRenderer
import com.amazingfish.prizeclaw3d.tracking.HeadTrackerController
import java.util.Locale

/**
 * Phase 1 Optical Verification Entry Activity.
 *
 * Hosts the edge-to-edge Filament SurfaceView, front-camera + gyro head-tracking pipeline,
 * real-time telemetry HUD, and optional touch-simulated eye preview fallback.
 */
class MainActivity : AppCompatActivity() {

    private lateinit var surfaceView: SurfaceView
    private lateinit var hudCard: LinearLayout
    private lateinit var hudText: TextView
    private lateinit var btnResetJitter: Button
    private lateinit var btnToggleSim: Button
    private lateinit var btnToggleHud: Button

    private lateinit var trackerController: HeadTrackerController
    private lateinit var filamentRenderer: FilamentRenderer

    private val mainHandler = Handler(Looper.getMainLooper())
    private var hudVisible = true
    private var touchSimEnabled = false
    private var simEyeMeters = Vec3(0f, 0.02f, 0.45f)
    private var cameraPermissionGranted = false

    private val cameraPermissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestPermission()
    ) { granted ->
        cameraPermissionGranted = granted
        if (granted) {
            trackerController.start(this, filamentRenderer.screenSpec, cameraPermissionGranted = true)
        } else {
            // Smooth fallback to touch-drag parallax inspection if user declines camera permission.
            setTouchSimMode(true)
        }
    }

    private val hudRefreshRunnable = object : Runnable {
        override fun run() {
            updateHud()
            mainHandler.postDelayed(this, 100L)
        }
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        // Fullscreen edge-to-edge immersive mode so z=0 bezel matches physical display rim.
        WindowCompat.setDecorFitsSystemWindows(window, false)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        setContentView(R.layout.activity_main)
        hideSystemBars()

        surfaceView = findViewById(R.id.filamentSurfaceView)
        hudCard = findViewById(R.id.telemetryHudCard)
        hudText = findViewById(R.id.hudTelemetryText)
        btnResetJitter = findViewById(R.id.btnResetJitter)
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

        btnResetJitter.setOnClickListener {
            trackerController.telemetry.resetJitterWindow()
        }

        btnToggleSim.setOnClickListener {
            setTouchSimMode(!touchSimEnabled)
        }

        btnToggleHud.setOnClickListener {
            hudVisible = !hudVisible
            hudCard.visibility = if (hudVisible) View.VISIBLE else View.GONE
            btnToggleHud.setText(if (hudVisible) R.string.hud_toggle_hide else R.string.hud_toggle_show)
        }

        // Touch-drag eye simulation when Touch Sim mode is active (covers ±35° optical test)
        surfaceView.setOnTouchListener { v, event ->
            if (!touchSimEnabled) return@setOnTouchListener false
            when (event.actionMasked) {
                MotionEvent.ACTION_DOWN, MotionEvent.ACTION_MOVE -> {
                    val nx = ((event.x / v.width.coerceAtLeast(1)) - 0.5f) * 2f
                    val ny = (0.5f - (event.y / v.height.coerceAtLeast(1))) * 2f
                    val z = 0.45f
                    val maxLat = z * 0.70f // ~±35°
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
    }

    override fun onResume() {
        super.onResume()
        hideSystemBars()
        filamentRenderer.resume()
        trackerController.start(this, filamentRenderer.screenSpec, cameraPermissionGranted)
        mainHandler.post(hudRefreshRunnable)
    }

    override fun onPause() {
        super.onPause()
        mainHandler.removeCallbacks(hudRefreshRunnable)
        trackerController.stop()
        filamentRenderer.pause()
    }

    override fun onDestroy() {
        super.onDestroy()
        filamentRenderer.destroy()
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

    private fun updateHud() {
        if (!hudVisible) return
        val snap = trackerController.telemetry.snapshot(SystemClock.elapsedRealtimeNanos())
        val spec = filamentRenderer.screenSpec
        val jitterOk = if (snap.jitter10sRmsMm < 1.5f) "PASS" else "HIGH"
        val p99Ok = if (snap.renderP99Ms <= 16.6f || snap.renderP99Ms == 0f) "PASS" else "OVER"

        hudText.text = String.format(
            Locale.US,
            "State   : %s | Gyro:%s | MP:%s\n" +
                "Eye (mm): X=%+6.1f  Y=%+6.1f  Z=%5.1f\n" +
                "Jitter  : %.2f mm (%.1fs) [%s <1.5mm]\n" +
                "Render  : %.1f fps | P99=%.2f ms [%s]\n" +
                "Tracker : %.1f fps | CamAge=%.1f ms\n" +
                "Calib   : %.1fx%.1f mm (%s) | YawComp:%s",
            snap.trackingState.name,
            if (snap.gyroPredicted) "ON" else "OFF",
            snap.activeDelegate,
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
            if (snap.usedForeshortening) "ON" else "OFF"
        )
    }

    private fun hideSystemBars() {
        val controller = WindowInsetsControllerCompat(window, window.decorView)
        controller.systemBarsBehavior =
            WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        controller.hide(WindowInsetsCompat.Type.systemBars())
    }
}
