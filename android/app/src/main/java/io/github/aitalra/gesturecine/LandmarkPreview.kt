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
 * The last captured frame (downscaled copy of the FULL frame) with:
 * - the crop box (yellow) that applies now: MediaPipe sees only what is inside it;
 * - the landmarks MediaPipe found, placed inside the crop they were found in.
 * In screen mode the picture is the last frame of the other app (DJI Fly): while this app is in front the
 * preview stays frozen, so the crop can be adjusted against the live view.
 * Hand colour follows the RAW MediaPipe label ("Left" orange, "Right" green); the person's side is decided on
 * the laptop (by the pose wrists, as in the bench), so the colours may disagree with what the laptop shows.
 */
class LandmarkPreview @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null,
) : View(context, attrs) {

    private var bitmap: Bitmap? = null
    private var landmarks: FrameLandmarks? = null
    private var landmarksCrop = CropFractions.NONE
    private var crop = CropFractions.NONE
    private var frameW = 0
    private var frameH = 0
    private val dst = RectF()
    private val box = RectF()
    private val bmpPaint = Paint(Paint.FILTER_BITMAP_FLAG)
    private val posePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.WHITE }
    private val leftPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(255, 160, 40) }
    private val rightPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.rgb(40, 220, 40) }
    private val otherPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.GRAY }
    private val boxPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.YELLOW
        style = Paint.Style.STROKE
        strokeWidth = 3f
    }
    private val shadePaint = Paint().apply { color = Color.argb(140, 0, 0, 0) }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.LTGRAY; textSize = 32f }

    fun set(s: Snapshot) {
        bitmap = s.preview
        landmarks = s.landmarks
        landmarksCrop = s.landmarksCrop
        crop = s.crop
        frameW = s.fullWidth
        frameH = s.fullHeight
        invalidate()
    }

    /** Shows a crop box right away (before the pipeline confirms it), e.g. after the user typed new values. */
    fun showCrop(c: CropFractions) {
        crop = c
        invalidate()
    }

    private fun boxOf(c: CropFractions, out: RectF) {
        out.set(
            dst.left + c.left.toFloat() * dst.width(), dst.top + c.top.toFloat() * dst.height(),
            dst.right - c.right.toFloat() * dst.width(), dst.bottom - c.bottom.toFloat() * dst.height(),
        )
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
        // fit the full frame into the view, keep the aspect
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
        if (!crop.isNone) {
            boxOf(crop, box)
            // shade what MediaPipe does not see
            canvas.drawRect(dst.left, dst.top, dst.right, box.top, shadePaint)
            canvas.drawRect(dst.left, box.bottom, dst.right, dst.bottom, shadePaint)
            canvas.drawRect(dst.left, box.top, box.left, box.bottom, shadePaint)
            canvas.drawRect(box.right, box.top, dst.right, box.bottom, shadePaint)
            canvas.drawRect(box, boxPaint)
        }
        val lm = landmarks ?: return
        boxOf(landmarksCrop, box)
        val r = maxOf(2f, dst.width() / 160f)
        lm.pose?.let { pose ->
            for (p in 0 until POSE_POINTS) {
                if (pose.lm[p * 5 + 3] < 0.5f) continue
                canvas.drawCircle(box.left + pose.lm[p * 5] * box.width(), box.top + pose.lm[p * 5 + 1] * box.height(), r, posePaint)
            }
        }
        for (h in lm.hands) {
            val paint = when (h.label.lowercase()) {
                "left" -> leftPaint
                "right" -> rightPaint
                else -> otherPaint
            }
            for (p in 0 until HAND_POINTS) {
                canvas.drawCircle(box.left + h.lm[p * 3] * box.width(), box.top + h.lm[p * 3 + 1] * box.height(), r, paint)
            }
        }
    }
}
