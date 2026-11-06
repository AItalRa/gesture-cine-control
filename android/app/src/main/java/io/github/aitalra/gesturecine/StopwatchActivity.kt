package io.github.aitalra.gesturecine

import android.app.Activity
import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Typeface
import android.os.Bundle
import android.view.Choreographer
import android.view.MotionEvent
import android.view.View
import android.view.WindowManager
import java.util.Locale

/**
 * Stopwatch for the glass-to-glass delay of issue #8. Run it on a SECOND device (phone or tablet) placed in
 * front of the O4 Pro camera. Then one photo that shows both this stopwatch and the phone with DJI Fly gives
 * delay = (time on this screen) - (time in the live view). Repeat about 10 times, take the median and the max.
 *
 * The time is redrawn on every display refresh (Choreographer), with the hundreds of milliseconds also shown
 * as a lit cell of a 10-cell bar (readable when the digits are blurred) and a square that flips every frame.
 * Resolution is one display refresh (about 8-17 ms) plus the camera exposure time. Tap to restart from zero.
 */
class StopwatchActivity : Activity() {

    private lateinit var view: StopwatchView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        view = StopwatchView(this)
        setContentView(view)
    }

    override fun onResume() {
        super.onResume()
        view.startTicking()
    }

    override fun onPause() {
        view.stopTicking()
        super.onPause()
    }
}

class StopwatchView(context: Context) : View(context), Choreographer.FrameCallback {
    private var startNs = System.nanoTime()
    private var frameNs = startNs
    private var frames = 0L
    private var ticking = false

    private val big = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.WHITE
        typeface = Typeface.MONOSPACE
        textAlign = Paint.Align.CENTER
    }
    private val small = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.LTGRAY
        typeface = Typeface.MONOSPACE
        textAlign = Paint.Align.CENTER
    }
    private val on = Paint().apply { color = Color.rgb(0, 230, 118) }
    private val off = Paint().apply { color = Color.rgb(40, 40, 40) }
    private val white = Paint().apply { color = Color.WHITE }

    fun startTicking() {
        if (ticking) return
        ticking = true
        Choreographer.getInstance().postFrameCallback(this)
    }

    fun stopTicking() {
        ticking = false
        Choreographer.getInstance().removeFrameCallback(this)
    }

    override fun doFrame(frameTimeNanos: Long) {
        if (!ticking) return
        frameNs = frameTimeNanos
        frames++
        invalidate()
        Choreographer.getInstance().postFrameCallback(this)
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        if (event.action == MotionEvent.ACTION_DOWN) {
            startNs = System.nanoTime()
            frames = 0
            performClick()
        }
        return true
    }

    override fun performClick(): Boolean = super.performClick()

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.BLACK)
        val ms = maxOf(0L, (frameNs - startNs) / 1_000_000L)
        val text = String.format(Locale.US, "%d:%02d.%03d", ms / 60000, (ms / 1000) % 60, ms % 1000)
        val w = width.toFloat()
        val h = height.toFloat()
        big.textSize = minOf(w / 5.2f, h / 2.6f)
        canvas.drawText(text, w / 2, h * 0.45f, big)
        // hundreds of milliseconds as a 10-cell bar
        val hundreds = ((ms / 100) % 10).toInt()
        val cell = w * 0.8f / 10f
        val top = h * 0.58f
        for (i in 0 until 10) {
            val left = w * 0.1f + i * cell
            canvas.drawRect(left + 4, top, left + cell - 4, top + cell * 0.6f, if (i == hundreds) on else off)
        }
        // a square that flips every displayed frame: shows whether the photo caught a single frame
        val sq = cell * 0.6f
        if (frames % 2L == 0L) canvas.drawRect(w * 0.1f, h * 0.8f, w * 0.1f + sq, h * 0.8f + sq, white)
        small.textSize = minOf(w, h) / 22f
        canvas.drawText("frame $frames   tap to reset", w / 2, h * 0.95f, small)
    }
}
