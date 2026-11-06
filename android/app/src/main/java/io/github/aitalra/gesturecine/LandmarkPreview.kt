package io.github.aitalra.gesturecine

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View

/**
 * The last processed frame (downscaled copy) with the landmarks MediaPipe found on the phone.
 * Hand colour follows the RAW MediaPipe label ("Left" orange, "Right" green); the person's side is decided on
 * the laptop (by the pose wrists, as in the bench), so the colours may disagree with what the laptop shows.
 */
class LandmarkPreview @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null,
) : View(context, attrs) {

    private var bitmap: Bitmap? = null
    private var landmarks: FrameLandmarks? = null
    private var frameW = 0
    private var frameH = 0
    private val dst = RectF()
    private val bmpPaint = Paint(Paint.FILTER_BITMAP_FLAG)
    private val posePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.WHITE }
    private val leftPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(255, 160, 40) }
    private val rightPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(40, 220, 40) }
    private val otherPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.GRAY }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.LTGRAY; textSize = 32f }

    fun set(preview: Bitmap?, lm: FrameLandmarks?, width: Int, height: Int) {
        bitmap = preview
        landmarks = lm
        frameW = width
        frameH = height
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.BLACK)
        val bmp = bitmap
        val aspect = when {
            bmp != null -> bmp.width.toFloat() / bmp.height
            frameW > 0 && frameH > 0 -> frameW.toFloat() / frameH
            else -> {
                canvas.drawText("no frames yet", 24f, height / 2f, textPaint)
                return
            }
        }
        // fit the frame into the view, keep the aspect
        val vw = width.toFloat()
        val vh = height.toFloat()
        if (vw / vh > aspect) {
            val w = vh * aspect
            dst.set((vw - w) / 2, 0f, (vw + w) / 2, vh)
        } else {
            val h = vw / aspect
            dst.set(0f, (vh - h) / 2, vw, (vh + h) / 2)
        }
        if (bmp != null && !bmp.isRecycled) canvas.drawBitmap(bmp, null, dst, bmpPaint)
        val lm = landmarks ?: return
        val r = maxOf(2f, dst.width() / 160f)
        lm.pose?.let { pose ->
            for (p in 0 until POSE_POINTS) {
                if (pose.lm[p * 5 + 3] < 0.5f) continue
                canvas.drawCircle(dst.left + pose.lm[p * 5] * dst.width(), dst.top + pose.lm[p * 5 + 1] * dst.height(), r, posePaint)
            }
        }
        for (h in lm.hands) {
            val paint = when (h.label.lowercase()) {
                "left" -> leftPaint
                "right" -> rightPaint
                else -> otherPaint
            }
            for (p in 0 until HAND_POINTS) {
                canvas.drawCircle(dst.left + h.lm[p * 3] * dst.width(), dst.top + h.lm[p * 3 + 1] * dst.height(), r, paint)
            }
        }
    }
}
