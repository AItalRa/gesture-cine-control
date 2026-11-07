package io.github.aitalra.gesturecine

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Rect
import android.os.Handler
import android.os.Looper
import android.util.Log
import java.io.File
import java.util.ArrayDeque
import java.util.Locale
import java.util.UUID
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicLong

data class PipelineConfig(
    val host: String,
    val port: Int,
    /** "screen" | "camera-front" | "camera-back" */
    val source: String,
    /** "lite" | "full" */
    val poseVariant: String,
    /** longer side of the captured frame, px (the crop is taken from this frame) */
    val maxSide: Int,
    /** crop to the video area before MediaPipe; can be changed while running ([FramePipeline.setCrop]) */
    val crop: CropSettings = CropSettings.OFF,
)

/** What the UI shows: the latest processed frame, the measurements and the laptop's last answer. */
class Snapshot(
    /** downscaled FULL captured frame; the landmarks are drawn inside [landmarksCrop] of it */
    val preview: Bitmap?,
    val landmarks: FrameLandmarks?,
    val landmarksCrop: CropFractions,
    /** the crop that applies now (drawn as a box; may differ from [landmarksCrop] while the preview is frozen) */
    val crop: CropFractions,
    val cropMode: String,
    /** size of the image given to MediaPipe (after the crop) */
    val frameWidth: Int,
    val frameHeight: Int,
    /** size of the captured frame (before the crop) */
    val fullWidth: Int,
    val fullHeight: Int,
    val captureFps: Double?,
    val procFps: Double?,
    val inferMedianMs: Double?,
    val inferP90Ms: Double?,
    val handMs: Double?,
    val poseMs: Double?,
    val rttMedianMs: Double?,
    val rttP90Ms: Double?,
    val netMedianMs: Double?,
    val e2eMedianMs: Double?,
    val black: Boolean,
    val luma: Double,
    val sent: Long,
    val replies: Long,
    val dropped: Long,
    val laptopDrops: Long,
    val laptop: LaptopReply?,
    val laptopAgeMs: Double?,
    val error: String?,
    val running: Boolean,
)

/** Process-wide hand-off between the capture (service or camera) and the screen. */
object PipelineHub {
    private val main = Handler(Looper.getMainLooper())
    private val listeners = CopyOnWriteArrayList<(Snapshot) -> Unit>()
    @Volatile var pipeline: FramePipeline? = null
    /** true while this app's own screen is in front: then a screen capture shows this app, not DJI Fly */
    @Volatile var appVisible = false
    @Volatile var last: Snapshot? = null
        private set

    fun addListener(l: (Snapshot) -> Unit) {
        listeners.add(l)
        last?.let { s -> main.post { l(s) } }
    }

    fun removeListener(l: (Snapshot) -> Unit) {
        listeners.remove(l)
    }

    fun publish(s: Snapshot) {
        last = s
        main.post { for (l in listeners) l(s) }
    }
}

/** Reuses frame bitmaps of one size (screen capture produces one every frame). */
class BitmapPool(private val max: Int = 4) {
    private val free = ArrayDeque<Bitmap>()

    @Synchronized
    fun obtain(width: Int, height: Int): Bitmap {
        while (free.isNotEmpty()) {
            val b = free.removeFirst()
            if (!b.isRecycled && b.width == width && b.height == height) return b
            b.recycle()
        }
        return Bitmap.createBitmap(width, height, Bitmap.Config.ARGB_8888)
    }

    @Synchronized
    fun release(b: Bitmap) {
        if (b.isRecycled) return
        if (free.size < max) free.addLast(b) else b.recycle()
    }

    @Synchronized
    fun clear() {
        while (free.isNotEmpty()) free.removeFirst().recycle()
    }
}

/**
 * One capture run. The capture side calls [submit] with frames; a single worker thread keeps only the newest
 * frame (older ones are dropped and counted), checks for black frames, runs MediaPipe, sends the landmarks to
 * the laptop and publishes a [Snapshot] for the UI.
 */
class FramePipeline(appContext: Context, val config: PipelineConfig) {

    private val context: Context = appContext.applicationContext

    val pool = BitmapPool()
    private val session = UUID.randomUUID().toString().substring(0, 8)
    private val startNs = System.nanoTime()
    private val lock = Object()
    private var pending: Bitmap? = null
    private var pendingNs = 0L
    @Volatile private var running = false
    private var worker: Thread? = null

    private val captureFps = FpsMeter()
    private val procFps = FpsMeter()
    private val infer = RollingStat()
    private val handStat = RollingStat()
    private val poseStat = RollingStat()
    private val rtt = RollingStat()
    private val net = RollingStat()
    private val e2e = RollingStat()
    private val black = BlackFrameDetector()
    private val dropped = AtomicLong()
    private val replies = AtomicLong()
    private val laptopDrops = AtomicLong()
    private var sent = 0L
    @Volatile private var laptop: LaptopReply? = null
    @Volatile private var laptopAtMs = 0.0
    @Volatile private var error: String? = null

    // capture time of recent frames by seq, for capture -> laptop answer delay
    private val seqRing = LongArray(256) { -1L }
    private val captureRing = LongArray(256)

    private var landmarkers: Landmarkers? = null
    private var link: UdpLink? = null
    private var lastHeaderNs = 0L
    private var lastPublishNs = 0L
    private var lastPreviewNs = 0L
    private var lastPreview: Bitmap? = null
    private var lastLandmarks: FrameLandmarks? = null
    private var lastLandmarksCrop = CropFractions.NONE
    private var lastSize = 0 to 0
    private var lastFullSize = 0 to 0
    private var headerKey = ""

    @Volatile private var cropSettings: CropSettings = config.crop
    @Volatile private var appliedCrop: CropFractions = CropFractions.NONE
    @Volatile private var autoCrop: CropFractions? = null
    private var lastAutoNs = 0L
    private var cropBitmap: Bitmap? = null
    private var cropCanvas: Canvas? = null
    private val srcRect = Rect()
    private val dstRect = Rect()
    private var frameIndex = 0L
    private var seq = 0L
    private val sample = IntArray(SAMPLES * SAMPLES)

    fun nowMs(): Double = (System.nanoTime() - startNs) / 1e6

    /** Changes the crop while running (from the UI thread); the next frame and header use it. */
    fun setCrop(settings: CropSettings) {
        cropSettings = settings
        if (settings.mode != "auto") autoCrop = null
        publish(force = true)
    }

    private fun currentCrop(): CropFractions {
        val s = cropSettings
        return when (s.mode) {
            "manual" -> s.manual
            "auto" -> autoCrop ?: CropFractions.NONE
            else -> CropFractions.NONE
        }
    }

    /** Auto mode: look for dark bars about once a second on a 160 px wide copy of the full frame. */
    private fun updateAutoCrop(frame: Bitmap, nowNs: Long) {
        if (nowNs - lastAutoNs < AUTO_EVERY_NS) return
        lastAutoNs = nowNs
        val gw = AUTO_GRID_WIDTH
        val gh = maxOf(4, (frame.height.toLong() * gw / frame.width).toInt())
        val small = Bitmap.createScaledBitmap(frame, gw, gh, false)
        val argb = IntArray(gw * gh)
        small.getPixels(argb, 0, gw, 0, 0, gw, gh)
        if (small !== frame) small.recycle()
        val found = BarDetector.detect(BarDetector.luma(argb), gw, gh) ?: return   // almost black: keep the last one
        autoCrop = BarDetector.stable(autoCrop, found)
    }

    /** The image MediaPipe gets: the frame itself, or the crop drawn into a reused bitmap. */
    private fun cropped(frame: Bitmap, r: IntArray): Bitmap {
        if (r[0] == 0 && r[1] == 0 && r[2] == frame.width && r[3] == frame.height) return frame
        val cw = r[2] - r[0]
        val ch = r[3] - r[1]
        var b = cropBitmap
        if (b == null || b.width != cw || b.height != ch) {
            b?.recycle()
            b = Bitmap.createBitmap(cw, ch, Bitmap.Config.ARGB_8888)
            cropBitmap = b
            cropCanvas = Canvas(b)
        }
        srcRect.set(r[0], r[1], r[2], r[3])
        dstRect.set(0, 0, cw, ch)
        cropCanvas!!.drawBitmap(frame, srcRect, dstRect, null)
        return b!!
    }

    fun start() {
        running = true
        worker = Thread({ run() }, "gcc-pipeline").apply { start() }
    }

    fun stop() {
        running = false
        synchronized(lock) { lock.notifyAll() }
        worker?.join(2000)
        worker = null
        synchronized(lock) {
            pending?.let { pool.release(it) }
            pending = null
        }
        pool.clear()
        publish(force = true)
    }

    /** Takes ownership of [bitmap] (returned to [pool] after use). [captureNs] is `System.nanoTime()`. */
    fun submit(bitmap: Bitmap, captureNs: Long) {
        captureFps.tick(captureNs)
        synchronized(lock) {
            pending?.let {
                pool.release(it)
                dropped.incrementAndGet()
            }
            pending = bitmap
            pendingNs = captureNs
            lock.notifyAll()
        }
    }

    private fun run() {
        try {
            val dir = File(context.filesDir, "models")
            val handFile = File(dir, Models.HAND.fileName)
            val poseSpec = Models.pose(config.poseVariant)
            val poseFile = File(dir, poseSpec.fileName)
            ModelStore.verify(handFile, Models.HAND)
            ModelStore.verify(poseFile, poseSpec)
            landmarkers = Landmarkers(context, handFile, poseFile)
            link = UdpLink(config.host, config.port, ::nowMs, ::onReply)
        } catch (e: Exception) {
            error = "start failed: ${e.message}"
            Log.e(TAG, "start failed", e)
            running = false
            publish(force = true)
            return
        }
        while (running) {
            val frame: Bitmap?
            val ns: Long
            synchronized(lock) {
                if (pending == null && running) lock.wait(1000)
                frame = pending
                ns = pendingNs
                pending = null
            }
            if (!running) {
                frame?.let { pool.release(it) }
                break
            }
            if (frame == null) {
                // nothing captured for a second (static screen or stopped camera): keep the link alive
                link?.send(LinkProtocol.pingJson(session, ++seq, nowMs()))
                publish(force = true)
                continue
            }
            try {
                process(frame, ns)
            } catch (e: Exception) {
                error = "frame failed: ${e.message}"
                Log.e(TAG, "frame failed", e)
            } finally {
                pool.release(frame)
            }
        }
        landmarkers?.close()
        landmarkers = null
        link?.close()
        link = null
        cropBitmap?.recycle()
        cropBitmap = null
        cropCanvas = null
    }

    private fun process(frame: Bitmap, captureNs: Long) {
        val w = frame.width
        val h = frame.height
        // black-frame check on a coarse grid (FLAG_SECURE windows are captured as black)
        for (j in 0 until SAMPLES) {
            val y = ((j + 0.5) * h / SAMPLES).toInt().coerceIn(0, h - 1)
            for (i in 0 until SAMPLES) {
                val x = ((i + 0.5) * w / SAMPLES).toInt().coerceIn(0, w - 1)
                sample[j * SAMPLES + i] = frame.getPixel(x, y)
            }
        }
        val (mean, std) = BlackFrameDetector.lumaStats(sample, SAMPLES, SAMPLES, SAMPLES)
        val isBlack = black.update(mean, std, captureNs)

        // A screen capture while this app is in front shows this app: do not learn the auto crop from it,
        // and keep the preview on the last frame of the other app (DJI Fly) so the crop can be checked on it.
        val showsOtherApp = config.source != "screen" || !PipelineHub.appVisible
        if (!isBlack && showsOtherApp && cropSettings.mode == "auto") updateAutoCrop(frame, captureNs)
        val crop = currentCrop()
        appliedCrop = crop
        val r = crop.rect(w, h)
        val input = cropped(frame, r)
        val cw = input.width
        val ch = input.height

        val tS = (captureNs - startNs) / 1e9
        val idx = frameIndex++
        val lm: FrameLandmarks
        if (isBlack) {
            lm = FrameLandmarks(emptyList(), null)   // nothing to recognize; the laptop sees "no person"
        } else {
            val det = landmarkers!!.detect(input, (tS * 1000).toLong())
            lm = det.landmarks
            handStat.add(det.handMs)
            poseStat.add(det.poseMs)
            infer.add(det.handMs + det.poseMs)
        }
        val now = System.nanoTime()
        procFps.tick(now)

        val key = "${cw}x$ch ${crop.describe()} ${cropSettings.mode}"
        if (now - lastHeaderNs > HEADER_EVERY_NS || key != headerKey) {
            link?.send(header(cw, ch, w, h, crop))
            lastHeaderNs = now
            headerKey = key
        }
        val s = ++seq
        seqRing[(s % seqRing.size).toInt()] = s
        captureRing[(s % captureRing.size).toInt()] = captureNs
        val metrics = FrameMetrics(
            captureFps = captureFps.fps(now), procFps = procFps.fps(now), inferMs = infer.median(),
            handMs = handStat.median(), poseMs = poseStat.median(), rttMs = rtt.median(),
            black = isBlack, dropped = dropped.get(),
        )
        if (link?.send(LinkProtocol.frameJson(session, s, idx, tS, nowMs(), lm, metrics)) == true) sent++

        lastSize = cw to ch
        lastFullSize = w to h
        if (showsOtherApp) {
            lastLandmarks = lm
            lastLandmarksCrop = crop
            if (now - lastPreviewNs > PREVIEW_EVERY_NS) {
                lastPreviewNs = now
                val pw = PREVIEW_WIDTH
                val ph = maxOf(1, (h.toLong() * pw / w).toInt())
                lastPreview = Bitmap.createScaledBitmap(frame, pw, ph, true)
            }
        }
        publish(force = false)
    }

    private fun header(w: Int, h: Int, fullW: Int, fullH: Int, crop: CropFractions): String {
        val poseSpec = Models.pose(config.poseVariant)
        val extract = mapOf(
            "backend" to "mediapipe-android",
            "tasks_vision_version" to TASKS_VISION_VERSION,
            "source_kind" to config.source,
            "max_side" to config.maxSide,
            "num_hands" to 2,
            "mode" to "video",
            "min_hand_detection_confidence" to 0.5,
            "min_hand_presence_confidence" to 0.5,
            "min_tracking_confidence" to 0.5,
            "min_pose_detection_confidence" to 0.5,
            "min_pose_presence_confidence" to 0.5,
            "coordinates" to when {
                !crop.isNone -> "normalized to the crop of the captured ${if (config.source == "screen") "screen" else "camera frame"}"
                config.source == "screen" -> "normalized to the captured screen"
                else -> "normalized to the camera frame"
            },
            "crop" to crop.toMap(cropSettings.mode),
            "captured_width" to fullW,
            "captured_height" to fullH,
            "hand_model" to mapOf("name" to Models.HAND.name, "file" to Models.HAND.fileName,
                "sha256" to Models.HAND.sha256, "url" to Models.HAND.url),
            "pose_model" to mapOf("name" to poseSpec.name, "file" to poseSpec.fileName,
                "sha256" to poseSpec.sha256, "url" to poseSpec.url),
            "app_version" to BuildInfo.VERSION,
        )
        return LinkProtocol.headerJson(session, "android-${config.source}", w, h, null, extract)
    }

    private fun onReply(reply: LaptopReply, rttMs: Double?) {
        replies.incrementAndGet()
        if (reply.type == "drop") laptopDrops.incrementAndGet()
        if (rttMs != null && rttMs >= 0) {
            rtt.add(rttMs)
            net.add(rttMs - (reply.laptopMs ?: 0.0))
        }
        if (reply.type == "state") {
            val slot = (reply.seq % seqRing.size).toInt()
            if (reply.seq >= 0 && seqRing[slot] == reply.seq) {
                e2e.add((System.nanoTime() - captureRing[slot]) / 1e6)
            }
            laptop = reply
            laptopAtMs = nowMs()
        }
    }

    private fun publish(force: Boolean) {
        val now = System.nanoTime()
        if (!force && now - lastPublishNs < PUBLISH_EVERY_NS) return
        lastPublishNs = now
        val reply = laptop
        PipelineHub.publish(
            Snapshot(
                preview = lastPreview, landmarks = lastLandmarks, landmarksCrop = lastLandmarksCrop,
                crop = if (cropSettings.mode == "manual") cropSettings.manual else appliedCrop, cropMode = cropSettings.mode,
                frameWidth = lastSize.first, frameHeight = lastSize.second,
                fullWidth = lastFullSize.first, fullHeight = lastFullSize.second,
                captureFps = captureFps.fps(now), procFps = procFps.fps(now),
                inferMedianMs = infer.median(), inferP90Ms = infer.p90(),
                handMs = handStat.median(), poseMs = poseStat.median(),
                rttMedianMs = rtt.median(), rttP90Ms = rtt.p90(), netMedianMs = net.median(),
                e2eMedianMs = e2e.median(),
                black = black.isBlack, luma = black.lastMean,
                sent = sent, replies = replies.get(), dropped = dropped.get(), laptopDrops = laptopDrops.get(),
                laptop = reply, laptopAgeMs = if (reply == null) null else nowMs() - laptopAtMs,
                error = error ?: link?.lastError?.takeIf { replies.get() == 0L }
                    ?: "no answer from ${config.host}:${config.port} yet (is bench.receive running? same Wi-Fi? firewall?)"
                        .takeIf { running && replies.get() == 0L && sent > 60 },
                running = running,
            ),
        )
    }

    companion object {
        private const val TAG = "FramePipeline"
        private const val SAMPLES = 32
        private const val HEADER_EVERY_NS = 2_000_000_000L
        private const val PUBLISH_EVERY_NS = 66_000_000L
        private const val PREVIEW_EVERY_NS = 100_000_000L
        private const val PREVIEW_WIDTH = 480
        private const val AUTO_EVERY_NS = 1_000_000_000L
        private const val AUTO_GRID_WIDTH = 160
        const val TASKS_VISION_VERSION = "1.2.2"

        fun fmt(v: Double?, unit: String, decimals: Int = 0): String =
            if (v == null) "-" else String.format(Locale.US, "%.${decimals}f%s", v, unit)
    }
}

object BuildInfo {
    const val VERSION = "0.1.0-path-a"
}
