package io.github.aitalra.gesturecine

import android.graphics.Bitmap
import android.graphics.Matrix
import android.util.Log
import android.util.Size
import androidx.activity.ComponentActivity
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.core.content.ContextCompat
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors

/**
 * "Own phone camera" mode: the same pipeline without a drone. CameraX ImageAnalysis frames are rotated upright
 * and NOT mirrored (like a drone camera facing the person), scaled to the pipeline's max side.
 * Runs only while the activity is visible (bound to its lifecycle).
 */
class CameraCapture(
    private val activity: ComponentActivity,
    private val front: Boolean,
    private val pipeline: FramePipeline,
) {
    private val executor: ExecutorService = Executors.newSingleThreadExecutor()
    private var provider: ProcessCameraProvider? = null

    fun start(onError: (String) -> Unit) {
        val future = ProcessCameraProvider.getInstance(activity)
        future.addListener({
            try {
                val p = future.get()
                provider = p
                val side = pipeline.config.maxSide
                val selector = ResolutionSelector.Builder()
                    .setResolutionStrategy(
                        ResolutionStrategy(Size(side, side * 3 / 4), ResolutionStrategy.FALLBACK_RULE_CLOSEST_HIGHER_THEN_LOWER),
                    )
                    .build()
                val analysis = ImageAnalysis.Builder()
                    .setResolutionSelector(selector)
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
                    .build()
                analysis.setAnalyzer(executor) { proxy -> onFrame(proxy) }
                val camera = if (front) CameraSelector.DEFAULT_FRONT_CAMERA else CameraSelector.DEFAULT_BACK_CAMERA
                p.unbindAll()
                p.bindToLifecycle(activity, camera, analysis)
            } catch (e: Exception) {
                Log.e(TAG, "camera start failed", e)
                onError("camera start failed: ${e.message}")
            }
        }, ContextCompat.getMainExecutor(activity))
    }

    private fun onFrame(proxy: ImageProxy) {
        val captureNs = System.nanoTime()
        try {
            val raw = proxy.toBitmap()
            val rotation = proxy.imageInfo.rotationDegrees
            val side = pipeline.config.maxSide
            val long = maxOf(raw.width, raw.height)
            val k = if (long > side) side.toFloat() / long else 1f
            val m = Matrix()
            m.postScale(k, k)
            m.postRotate(rotation.toFloat())
            val out = if (rotation == 0 && k == 1f) raw else Bitmap.createBitmap(raw, 0, 0, raw.width, raw.height, m, true)
            if (out !== raw) raw.recycle()
            pipeline.submit(out, captureNs)
        } catch (e: Exception) {
            Log.w(TAG, "frame failed: ${e.message}")
        } finally {
            proxy.close()
        }
    }

    fun stop() {
        provider?.unbindAll()
        provider = null
        executor.shutdown()
    }

    companion object {
        private const val TAG = "CameraCapture"
    }
}
