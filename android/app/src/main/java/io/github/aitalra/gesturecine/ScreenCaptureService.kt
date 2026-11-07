package io.github.aitalra.gesturecine

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.graphics.PixelFormat
import android.hardware.display.DisplayManager
import android.hardware.display.VirtualDisplay
import android.media.ImageReader
import android.media.projection.MediaProjection
import android.media.projection.MediaProjectionManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.os.IBinder
import android.os.Looper
import android.util.DisplayMetrics
import android.util.Log
import android.view.Display
import android.view.WindowManager
import java.nio.ByteBuffer

/**
 * Captures the phone's own screen with the standard MediaProjection API (the user approves it in the system
 * dialog every time) and feeds the frames to [FramePipeline].
 *
 * Android requires a foreground service of type `mediaProjection` for this; the notification shows the frame
 * rate and the laptop's last answer and has a Stop button. If the app on the screen (for example DJI Fly)
 * protects its window with FLAG_SECURE, Android delivers black frames; the pipeline detects that and the app
 * reports it. Nothing here tries to get around it.
 */
class ScreenCaptureService : Service() {

    private val main = Handler(Looper.getMainLooper())
    private var projection: MediaProjection? = null
    private var virtualDisplay: VirtualDisplay? = null
    private var reader: ImageReader? = null
    private var captureThread: HandlerThread? = null
    private var captureHandler: Handler? = null
    private var pipeline: FramePipeline? = null
    private var badge: FloatingBadge? = null
    private var config: PipelineConfig? = null
    private var densityDpi = DisplayMetrics.DENSITY_DEFAULT
    private var tight: ByteBuffer? = null
    private var stopping = false
    private var lastNotifyMs = 0L

    private val snapshotListener: (Snapshot) -> Unit = { s -> onSnapshot(s) }

    private val projectionCallback = object : MediaProjection.Callback() {
        override fun onStop() {
            // the user stopped sharing from the system UI, or another app took the projection
            main.post { stopCaptureAndSelf() }
        }

        override fun onCapturedContentResize(width: Int, height: Int) {
            // Android 14+: the shared content (whole screen or a single app) changed size or orientation
            captureHandler?.post { resizeToAspect(width, height) }
        }
    }

    private val displayListener = object : DisplayManager.DisplayListener {
        override fun onDisplayAdded(displayId: Int) {}
        override fun onDisplayRemoved(displayId: Int) {}
        override fun onDisplayChanged(displayId: Int) {
            if (displayId == Display.DEFAULT_DISPLAY) {
                val (w, h) = realDisplaySize()
                resizeToAspect(w, h)
            }
        }
    }

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        when (intent?.action) {
            ACTION_STOP -> {
                stopCaptureAndSelf()
                return START_NOT_STICKY
            }
            ACTION_START -> {
                if (projection != null) return START_NOT_STICKY
                createChannel()
                startForegroundCompat(notification("starting…"))
                val code = intent.getIntExtra(EXTRA_RESULT_CODE, 0)
                val data: Intent? = if (Build.VERSION.SDK_INT >= 33) {
                    intent.getParcelableExtra(EXTRA_RESULT_DATA, Intent::class.java)
                } else {
                    @Suppress("DEPRECATION")
                    intent.getParcelableExtra(EXTRA_RESULT_DATA)
                }
                val cfg = PipelineConfig(
                    host = intent.getStringExtra(EXTRA_HOST) ?: "",
                    port = intent.getIntExtra(EXTRA_PORT, 5005),
                    source = "screen",
                    poseVariant = intent.getStringExtra(EXTRA_POSE) ?: "lite",
                    maxSide = intent.getIntExtra(EXTRA_MAX_SIDE, 960),
                    crop = cropFromExtras(intent),
                )
                val wantBadge = intent.getBooleanExtra(EXTRA_BADGE, false)
                if (data == null) {
                    Log.e(TAG, "no MediaProjection consent data")
                    stopCaptureAndSelf()
                    return START_NOT_STICKY
                }
                try {
                    startCapture(code, data, cfg, wantBadge)
                } catch (e: Exception) {
                    Log.e(TAG, "capture failed", e)
                    PipelineHub.publish(errorSnapshot("screen capture failed: ${e.message}"))
                    stopCaptureAndSelf()
                }
            }
        }
        return START_NOT_STICKY
    }

    private fun startForegroundCompat(n: Notification) {
        startForeground(NOTIFICATION_ID, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_MEDIA_PROJECTION)
    }

    private fun startCapture(code: Int, data: Intent, cfg: PipelineConfig, wantBadge: Boolean) {
        val mpm = getSystemService(MediaProjectionManager::class.java)
        val mp = mpm.getMediaProjection(code, data) ?: throw IllegalStateException("permission was not granted")
        projection = mp
        config = cfg
        mp.registerCallback(projectionCallback, main)   // must be registered before createVirtualDisplay (Android 14)

        val p = FramePipeline(applicationContext, cfg)
        pipeline = p
        PipelineHub.pipeline = p
        p.start()
        PipelineHub.addListener(snapshotListener)
        if (wantBadge) badge = FloatingBadge(this).also { it.show() }

        val thread = HandlerThread("gcc-capture").also { it.start() }
        captureThread = thread
        val handler = Handler(thread.looper)
        captureHandler = handler

        densityDpi = resources.displayMetrics.densityDpi
        val (rw, rh) = realDisplaySize()
        val (w, h) = scaled(rw, rh, cfg.maxSide)
        val r = newReader(w, h, handler)
        reader = r
        virtualDisplay = mp.createVirtualDisplay(
            "gesture-cine-capture", w, h, densityDpi,
            DisplayManager.VIRTUAL_DISPLAY_FLAG_AUTO_MIRROR, r.surface, null, handler,
        )
        getSystemService(DisplayManager::class.java).registerDisplayListener(displayListener, handler)
        running = true
    }

    private fun newReader(w: Int, h: Int, handler: Handler): ImageReader =
        ImageReader.newInstance(w, h, PixelFormat.RGBA_8888, 3).also { r ->
            r.setOnImageAvailableListener({ onImage(it) }, handler)
        }

    private fun onImage(r: ImageReader) {
        val image = try {
            r.acquireLatestImage()
        } catch (e: IllegalStateException) {
            null
        } ?: return
        try {
            val p = pipeline ?: return
            val w = image.width
            val h = image.height
            val plane = image.planes[0]
            val src = plane.buffer
            val rowBytes = w * 4
            val bmp = p.pool.obtain(w, h)
            if (plane.pixelStride == 4 && plane.rowStride == rowBytes) {
                src.rewind()
                bmp.copyPixelsFromBuffer(src)
            } else {
                // rows are padded: copy them into a tight buffer first
                var dst = tight
                if (dst == null || dst.capacity() != rowBytes * h) {
                    dst = ByteBuffer.allocateDirect(rowBytes * h)
                    tight = dst
                }
                dst!!.clear()
                for (y in 0 until h) {
                    val start = y * plane.rowStride
                    src.limit(start + rowBytes)
                    src.position(start)
                    dst.put(src)
                    src.limit(src.capacity())
                }
                dst.flip()
                bmp.copyPixelsFromBuffer(dst)
            }
            p.submit(bmp, System.nanoTime())
        } catch (e: Exception) {
            Log.w(TAG, "frame copy failed: ${e.message}")
        } finally {
            image.close()
        }
    }

    /** Recreates the reader when the captured content changes its aspect (rotation, single-app capture). */
    private fun resizeToAspect(contentW: Int, contentH: Int) {
        val cfg = config ?: return
        val vd = virtualDisplay ?: return
        val handler = captureHandler ?: return
        if (contentW <= 0 || contentH <= 0) return
        val (w, h) = scaled(contentW, contentH, cfg.maxSide)
        val old = reader
        if (old != null && old.width == w && old.height == h) return
        val r = newReader(w, h, handler)
        vd.resize(w, h, densityDpi)
        vd.surface = r.surface
        reader = r
        old?.close()
        Log.i(TAG, "capture resized to ${w}x$h")
    }

    private fun realDisplaySize(): Pair<Int, Int> {
        val wm = getSystemService(WindowManager::class.java)
        return if (Build.VERSION.SDK_INT >= 30) {
            val b = wm.maximumWindowMetrics.bounds
            b.width() to b.height()
        } else {
            val m = DisplayMetrics()
            @Suppress("DEPRECATION")
            wm.defaultDisplay.getRealMetrics(m)
            m.widthPixels to m.heightPixels
        }
    }

    private fun onSnapshot(s: Snapshot) {
        val reply = s.laptop
        val text = buildString {
            append(FramePipeline.fmt(s.captureFps, " fps", 1))
            append(" · infer ").append(FramePipeline.fmt(s.inferMedianMs, " ms"))
            append(" · rtt ").append(FramePipeline.fmt(s.rttMedianMs, " ms"))
            if (s.black) append(" · BLACK FRAMES")
            if (reply?.lastCommand != null) append(" · ").append(reply.lastGesture ?: "").append(" → ").append(reply.lastCommand)
        }
        badge?.update(
            buildString {
                append(reply?.fsmState ?: "no laptop")
                reply?.lastGesture?.let { append("  last: ").append(it) }
                if (s.black) append("\nBLACK FRAMES: capture blocked?")
                append("\n").append(FramePipeline.fmt(s.procFps, " fps", 0))
                append("  rtt ").append(FramePipeline.fmt(s.rttMedianMs, " ms"))
            },
        )
        val now = System.currentTimeMillis()
        if (now - lastNotifyMs > 1000) {
            lastNotifyMs = now
            getSystemService(NotificationManager::class.java).notify(NOTIFICATION_ID, notification(text))
        }
    }

    private fun stopCaptureAndSelf() {
        if (stopping) return
        stopping = true
        try {
            getSystemService(DisplayManager::class.java).unregisterDisplayListener(displayListener)
        } catch (e: Exception) {
            // not registered
        }
        PipelineHub.removeListener(snapshotListener)
        virtualDisplay?.release()
        virtualDisplay = null
        reader?.close()
        reader = null
        projection?.let {
            it.unregisterCallback(projectionCallback)
            it.stop()
        }
        projection = null
        pipeline?.stop()
        if (PipelineHub.pipeline === pipeline) PipelineHub.pipeline = null
        pipeline = null
        captureThread?.quitSafely()
        captureThread = null
        captureHandler = null
        badge?.hide()
        badge = null
        running = false
        stopForeground(STOP_FOREGROUND_REMOVE)
        stopSelf()
    }

    override fun onDestroy() {
        stopCaptureAndSelf()
        super.onDestroy()
    }

    private fun createChannel() {
        val nm = getSystemService(NotificationManager::class.java)
        if (nm.getNotificationChannel(CHANNEL) == null) {
            nm.createNotificationChannel(
                NotificationChannel(CHANNEL, getString(R.string.channel_name), NotificationManager.IMPORTANCE_LOW),
            )
        }
    }

    private fun notification(text: String): Notification {
        val open = PendingIntent.getActivity(
            this, 0, Intent(this, MainActivity::class.java).addFlags(Intent.FLAG_ACTIVITY_SINGLE_TOP),
            PendingIntent.FLAG_IMMUTABLE,
        )
        val stop = PendingIntent.getService(
            this, 1, Intent(this, ScreenCaptureService::class.java).setAction(ACTION_STOP),
            PendingIntent.FLAG_IMMUTABLE,
        )
        return Notification.Builder(this, CHANNEL)
            .setSmallIcon(R.drawable.ic_launcher)
            .setContentTitle("Capturing the screen for gestures")
            .setContentText(text)
            .setStyle(Notification.BigTextStyle().bigText(text))
            .setOngoing(true)
            .setOnlyAlertOnce(true)
            .setContentIntent(open)
            .addAction(Notification.Action.Builder(null, getString(R.string.stop), stop).build())
            .build()
    }

    companion object {
        private const val TAG = "ScreenCapture"
        private const val CHANNEL = "capture"
        private const val NOTIFICATION_ID = 1
        const val ACTION_START = "io.github.aitalra.gesturecine.START"
        const val ACTION_STOP = "io.github.aitalra.gesturecine.STOP"
        const val EXTRA_RESULT_CODE = "result_code"
        const val EXTRA_RESULT_DATA = "result_data"
        const val EXTRA_HOST = "host"
        const val EXTRA_PORT = "port"
        const val EXTRA_POSE = "pose"
        const val EXTRA_MAX_SIDE = "max_side"
        const val EXTRA_BADGE = "badge"
        const val EXTRA_CROP_MODE = "crop_mode"
        const val EXTRA_CROP = "crop"

        private fun cropFromExtras(i: Intent): CropSettings {
            val f = i.getDoubleArrayExtra(EXTRA_CROP)
            val manual = if (f != null && f.size == 4) CropFractions(f[0], f[1], f[2], f[3]) else CropFractions.NONE
            return CropSettings(i.getStringExtra(EXTRA_CROP_MODE) ?: "off", manual)
        }

        @Volatile var running = false
            private set

        /** Longer side scaled to [maxSide], both sides even (some encoders and readers prefer that). */
        fun scaled(w: Int, h: Int, maxSide: Int): Pair<Int, Int> {
            val long = maxOf(w, h)
            val k = if (long > maxSide) maxSide.toDouble() / long else 1.0
            val sw = maxOf(2, (w * k).toInt() and 1.inv())
            val sh = maxOf(2, (h * k).toInt() and 1.inv())
            return sw to sh
        }

        fun start(ctx: Context, resultCode: Int, data: Intent, cfg: PipelineConfig, badge: Boolean) {
            val i = Intent(ctx, ScreenCaptureService::class.java)
                .setAction(ACTION_START)
                .putExtra(EXTRA_RESULT_CODE, resultCode)
                .putExtra(EXTRA_RESULT_DATA, data)
                .putExtra(EXTRA_HOST, cfg.host)
                .putExtra(EXTRA_PORT, cfg.port)
                .putExtra(EXTRA_POSE, cfg.poseVariant)
                .putExtra(EXTRA_MAX_SIDE, cfg.maxSide)
                .putExtra(EXTRA_BADGE, badge)
                .putExtra(EXTRA_CROP_MODE, cfg.crop.mode)
                .putExtra(EXTRA_CROP, cfg.crop.manual.let { doubleArrayOf(it.left, it.top, it.right, it.bottom) })
            ctx.startForegroundService(i)
        }

        fun stop(ctx: Context) {
            ctx.startService(Intent(ctx, ScreenCaptureService::class.java).setAction(ACTION_STOP))
        }

        fun errorSnapshot(message: String) = Snapshot(
            preview = null, landmarks = null, landmarksCrop = CropFractions.NONE, crop = CropFractions.NONE,
            cropMode = "off", frameWidth = 0, frameHeight = 0, fullWidth = 0, fullHeight = 0,
            captureFps = null, procFps = null,
            inferMedianMs = null, inferP90Ms = null, handMs = null, poseMs = null, rttMedianMs = null,
            rttP90Ms = null, netMedianMs = null, e2eMedianMs = null, black = false, luma = 0.0, sent = 0,
            replies = 0, dropped = 0, laptopDrops = 0, laptop = null, laptopAgeMs = null, error = message,
            running = false,
        )
    }
}
