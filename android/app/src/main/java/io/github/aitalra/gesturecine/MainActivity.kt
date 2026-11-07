package io.github.aitalra.gesturecine

import android.Manifest
import android.app.Activity
import android.content.Intent
import android.content.pm.PackageManager
import android.media.projection.MediaProjectionManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.provider.Settings
import android.view.View
import android.widget.Button
import android.widget.CheckBox
import android.widget.EditText
import android.widget.RadioGroup
import android.widget.TextView
import android.widget.Toast
import androidx.activity.ComponentActivity
import androidx.activity.result.contract.ActivityResultContracts
import androidx.core.content.ContextCompat
import java.io.File
import java.util.Locale

/**
 * Path A prototype screen: choose the frame source (the phone's own screen with DJI Fly showing the live view
 * shared by the goggles, or the phone's own camera), the laptop address, download the models, start/stop,
 * see the landmarks, the measurements and what the laptop decided. No command is ever sent to a drone.
 */
class MainActivity : ComponentActivity() {

    private lateinit var host: EditText
    private lateinit var port: EditText
    private lateinit var source: RadioGroup
    private lateinit var poseModel: RadioGroup
    private lateinit var maxSide: RadioGroup
    private lateinit var badge: CheckBox
    private lateinit var startStop: Button
    private lateinit var models: Button
    private lateinit var warning: TextView
    private lateinit var laptop: TextView
    private lateinit var stats: TextView
    private lateinit var modelStatus: TextView
    private lateinit var preview: LandmarkPreview
    private lateinit var cropMode: RadioGroup
    private lateinit var cropFields: List<EditText>

    private var camera: CameraCapture? = null
    private var cameraPipeline: FramePipeline? = null
    private var pendingConfig: PipelineConfig? = null
    @Volatile private var downloading = false

    private val listener: (Snapshot) -> Unit = { s -> render(s) }

    private val projectionLauncher = registerForActivityResult(ActivityResultContracts.StartActivityForResult()) { res ->
        val cfg = pendingConfig
        pendingConfig = null
        if (res.resultCode == Activity.RESULT_OK && res.data != null && cfg != null) {
            ScreenCaptureService.start(this, res.resultCode, res.data!!, cfg, badge.isChecked)
            setRunningUi(true)
        } else {
            toast("Screen capture was not allowed")
        }
    }

    private val cameraPermission = registerForActivityResult(ActivityResultContracts.RequestPermission()) { ok ->
        val cfg = pendingConfig
        pendingConfig = null
        if (ok && cfg != null) startCamera(cfg) else toast("Camera permission is needed for the camera mode")
    }

    private val notificationPermission = registerForActivityResult(ActivityResultContracts.RequestPermission()) { _ ->
        // the capture works without it; the notification (with the Stop button) may just be hidden
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        host = findViewById(R.id.host)
        port = findViewById(R.id.port)
        source = findViewById(R.id.source)
        poseModel = findViewById(R.id.pose_model)
        maxSide = findViewById(R.id.max_side)
        badge = findViewById(R.id.badge)
        startStop = findViewById(R.id.start_stop)
        models = findViewById(R.id.models)
        warning = findViewById(R.id.warning)
        laptop = findViewById(R.id.laptop)
        stats = findViewById(R.id.stats)
        modelStatus = findViewById(R.id.model_status)
        preview = findViewById(R.id.preview)
        cropMode = findViewById(R.id.crop_mode)
        cropFields = listOf(R.id.crop_l, R.id.crop_t, R.id.crop_r, R.id.crop_b).map { findViewById<EditText>(it) }

        val prefs = getSharedPreferences("settings", MODE_PRIVATE)
        host.setText(prefs.getString("host", ""))
        port.setText(prefs.getInt("port", 5005).toString())
        source.check(
            when (prefs.getString("source", "screen")) {
                "camera-front" -> R.id.source_front
                "camera-back" -> R.id.source_back
                else -> R.id.source_screen
            },
        )
        poseModel.check(if (prefs.getString("pose", "lite") == "full") R.id.pose_full else R.id.pose_lite)
        maxSide.check(if (prefs.getInt("max_side", 960) == 640) R.id.size_640 else R.id.size_960)
        badge.isChecked = prefs.getBoolean("badge", false)
        cropMode.check(
            when (prefs.getString("crop_mode", "off")) {
                "manual" -> R.id.crop_manual
                "auto" -> R.id.crop_auto
                else -> R.id.crop_off
            },
        )
        listOf("crop_l", "crop_t", "crop_r", "crop_b").forEachIndexed { i, k ->
            val v = prefs.getFloat(k, 0f)
            cropFields[i].setText(if (v == 0f) "" else String.format(Locale.US, "%.1f", v))
        }
        cropMode.setOnCheckedChangeListener { _, _ -> applyCrop() }
        findViewById<Button>(R.id.crop_apply).setOnClickListener { applyCrop() }

        models.setOnClickListener { downloadModels() }
        startStop.setOnClickListener { if (isRunning()) stopAll() else startSelected() }
        findViewById<Button>(R.id.stopwatch).setOnClickListener {
            startActivity(Intent(this, StopwatchActivity::class.java))
        }
        badge.setOnCheckedChangeListener { _, checked ->
            if (checked && !Settings.canDrawOverlays(this)) {
                toast("Allow \"Display over other apps\" for this app, then come back")
                startActivity(Intent(Settings.ACTION_MANAGE_OVERLAY_PERMISSION, Uri.parse("package:$packageName")))
            }
        }
        if (Build.VERSION.SDK_INT >= 33 &&
            ContextCompat.checkSelfPermission(this, Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED
        ) {
            notificationPermission.launch(Manifest.permission.POST_NOTIFICATIONS)
        }
        updateModelStatus()
    }

    override fun onStart() {
        super.onStart()
        PipelineHub.appVisible = true
        PipelineHub.addListener(listener)
        setRunningUi(isRunning())
    }

    override fun onStop() {
        PipelineHub.appVisible = false
        PipelineHub.removeListener(listener)
        // the camera mode only runs while this screen is visible; the screen capture keeps running in its service
        if (camera != null) stopCamera()
        super.onStop()
    }

    private fun isRunning(): Boolean = ScreenCaptureService.running || camera != null

    private fun selectedSource(): String = when (source.checkedRadioButtonId) {
        R.id.source_front -> "camera-front"
        R.id.source_back -> "camera-back"
        else -> "screen"
    }

    private fun readCrop(): CropSettings {
        val mode = when (cropMode.checkedRadioButtonId) {
            R.id.crop_manual -> "manual"
            R.id.crop_auto -> "auto"
            else -> "off"
        }
        val p = cropFields.map { it.text.toString().trim().replace(',', '.').toDoubleOrNull() ?: 0.0 }
        return CropSettings(mode, CropFractions.fromPercent(p[0], p[1], p[2], p[3]))
    }

    private fun saveCrop(c: CropSettings) {
        val m = c.manual
        getSharedPreferences("settings", MODE_PRIVATE).edit()
            .putString("crop_mode", c.mode)
            .putFloat("crop_l", (m.left * 100).toFloat()).putFloat("crop_t", (m.top * 100).toFloat())
            .putFloat("crop_r", (m.right * 100).toFloat()).putFloat("crop_b", (m.bottom * 100).toFloat())
            .apply()
    }

    /** Takes effect immediately, also while capturing; the box is shown on the frozen preview right away. */
    private fun applyCrop() {
        val c = readCrop()
        saveCrop(c)
        PipelineHub.pipeline?.setCrop(c)
        if (c.mode == "manual") preview.showCrop(c.manual)
        else if (c.mode == "off") preview.showCrop(CropFractions.NONE)
    }

    private fun readConfig(): PipelineConfig? {
        val h = host.text.toString().trim()
        val p = port.text.toString().trim().toIntOrNull()
        if (h.isEmpty()) {
            toast("Type the laptop IP address (python3 -m bench.receive prints it)")
            return null
        }
        if (p == null || p !in 1..65535) {
            toast("Port must be 1-65535")
            return null
        }
        val cfg = PipelineConfig(
            host = h, port = p, source = selectedSource(),
            poseVariant = if (poseModel.checkedRadioButtonId == R.id.pose_full) "full" else "lite",
            maxSide = if (maxSide.checkedRadioButtonId == R.id.size_640) 640 else 960,
            crop = readCrop().also { saveCrop(it) },
        )
        getSharedPreferences("settings", MODE_PRIVATE).edit()
            .putString("host", cfg.host).putInt("port", cfg.port).putString("source", cfg.source)
            .putString("pose", cfg.poseVariant).putInt("max_side", cfg.maxSide).putBoolean("badge", badge.isChecked)
            .apply()
        return cfg
    }

    private fun modelDir() = File(filesDir, "models")

    private fun modelsReady(cfg: PipelineConfig): Boolean =
        ModelStore.isReady(modelDir(), Models.HAND) && ModelStore.isReady(modelDir(), Models.pose(cfg.poseVariant))

    private fun startSelected() {
        val cfg = readConfig() ?: return
        if (!modelsReady(cfg)) {
            toast("Download the models first (needs internet once)")
            return
        }
        pendingConfig = cfg
        if (cfg.source == "screen") {
            val mpm = getSystemService(MediaProjectionManager::class.java)
            projectionLauncher.launch(mpm.createScreenCaptureIntent())
        } else if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
            pendingConfig = null
            startCamera(cfg)
        } else {
            cameraPermission.launch(Manifest.permission.CAMERA)
        }
    }

    private fun startCamera(cfg: PipelineConfig) {
        val p = FramePipeline(applicationContext, cfg)
        cameraPipeline = p
        PipelineHub.pipeline = p
        p.start()
        camera = CameraCapture(this, cfg.source == "camera-front", p).also { cam ->
            cam.start { msg -> runOnUiThread { toast(msg); stopCamera() } }
        }
        setRunningUi(true)
    }

    private fun stopCamera() {
        camera?.stop()
        camera = null
        cameraPipeline?.stop()
        if (PipelineHub.pipeline === cameraPipeline) PipelineHub.pipeline = null
        cameraPipeline = null
        setRunningUi(false)
    }

    private fun stopAll() {
        if (camera != null) stopCamera()
        if (ScreenCaptureService.running) ScreenCaptureService.stop(this)
        setRunningUi(false)
    }

    private fun setRunningUi(running: Boolean) {
        startStop.setText(if (running) R.string.stop else R.string.start)
        for (v in listOf<View>(host, port, source, poseModel, maxSide, badge, models)) v.isEnabled = !running
        for (i in 0 until source.childCount) source.getChildAt(i).isEnabled = !running
        for (i in 0 until poseModel.childCount) poseModel.getChildAt(i).isEnabled = !running
        for (i in 0 until maxSide.childCount) maxSide.getChildAt(i).isEnabled = !running
    }

    private fun downloadModels() {
        if (downloading) return
        val variant = if (poseModel.checkedRadioButtonId == R.id.pose_full) "full" else "lite"
        downloading = true
        models.isEnabled = false
        Thread {
            val specs = listOf(Models.HAND, Models.pose(variant))
            var message: String
            try {
                for (spec in specs) {
                    ModelStore.ensure(modelDir(), spec) { got, total ->
                        if (got % (1 shl 20) < 65536) {
                            runOnUiThread { modelStatus.text = "${spec.name}: ${got / 1_000_000}/${total / 1_000_000} MB" }
                        }
                    }
                }
                message = "Models downloaded and verified (SHA-256)"
            } catch (e: Exception) {
                message = "Model download failed: ${e.message}"
            }
            runOnUiThread {
                downloading = false
                models.isEnabled = !isRunning()
                toast(message)
                updateModelStatus()
            }
        }.start()
    }

    private fun updateModelStatus() {
        val dir = modelDir()
        modelStatus.text = listOf(Models.HAND, Models.POSE_LITE, Models.POSE_FULL).joinToString("\n") { spec ->
            "${spec.name}: " + if (ModelStore.isReady(dir, spec)) "ready (sha256 ${spec.sha256.take(12)}…)" else "not downloaded"
        }
    }

    private fun render(s: Snapshot) {
        preview.set(s)
        fun f(v: Double?, unit: String, d: Int) = FramePipeline.fmt(v, unit, d)
        val warn = when {
            s.black -> "Captured frames are black (mean brightness ${"%.1f".format(Locale.US, s.luma)} of 255). " +
                "The app on the screen probably blocks screen capture (FLAG_SECURE), or the screen is really dark. " +
                "This app does not work around that protection."
            s.error != null -> s.error
            else -> null
        }
        warning.visibility = if (warn == null) View.GONE else View.VISIBLE
        warning.text = warn ?: ""

        val r = s.laptop
        laptop.text = if (r == null) {
            "Laptop: no answer yet"
        } else {
            buildString {
                append("FSM: ").append(r.fsmState ?: "-")
                if (r.fsmState == "PRE_COMMAND" && r.fsmTimer != null) append(String.format(Locale.US, "  hold %.1f/3.0 s", r.fsmTimer))
                append("   LAND: ").append(r.landState ?: "-").append('\n')
                append("last gesture: ").append(r.lastGesture ?: "-")
                r.lastGestureAgeS?.let { append(String.format(Locale.US, "  (%.1f s ago)", it)) }
                append('\n')
                append("DRONE WOULD RECEIVE: ").append(r.lastCommand ?: "-")
                r.lastCommandAgeS?.let { append(String.format(Locale.US, "  (%.1f s ago)", it)) }
                s.laptopAgeMs?.let { if (it > 1000) append(String.format(Locale.US, "\n(last answer %.1f s ago)", it / 1000)) }
            }
        }
        stats.text = buildString {
            append("capture ").append(f(s.captureFps, " fps", 1))
            append("   processed ").append(f(s.procFps, " fps", 1))
            append("   dropped ").append(s.dropped).append('\n')
            append("inference median ").append(f(s.inferMedianMs, " ms", 0))
            append("  p90 ").append(f(s.inferP90Ms, " ms", 0))
            append("  (hand ").append(f(s.handMs, "", 0)).append(", pose ").append(f(s.poseMs, "", 0)).append(")\n")
            append("round trip median ").append(f(s.rttMedianMs, " ms", 0))
            append("  p90 ").append(f(s.rttP90Ms, " ms", 0))
            append("  network ").append(f(s.netMedianMs, " ms", 0)).append('\n')
            append("capture -> laptop answer median ").append(f(s.e2eMedianMs, " ms", 0)).append('\n')
            append("captured ").append(s.fullWidth).append('x').append(s.fullHeight)
            append(" -> MediaPipe ").append(s.frameWidth).append('x').append(s.frameHeight)
            append("   crop ").append(s.cropMode)
            if (!s.crop.isNone) append(": ").append(s.crop.describe())
            append('\n')
            append("sent ").append(s.sent).append("   answers ").append(s.replies)
            append("   laptop drops ").append(s.laptopDrops)
        }
        if (!s.running && camera == null && !ScreenCaptureService.running) setRunningUi(false)
    }

    private fun toast(msg: String) = Toast.makeText(this, msg, Toast.LENGTH_LONG).show()
}
