package io.github.aitalra.gesturecine

import java.util.Locale

/**
 * Cropping the captured frame to the video area.
 *
 * A screen capture contains the whole display: the DJI Fly interface and, when the video's aspect differs from
 * the screen's, black bars. MediaPipe coordinates are normalized to the image it gets, so without a crop the
 * person looks smaller than in the drone's own video and the size-based gesture thresholds see smaller hands.
 * The crop is applied on the phone before MediaPipe; the header sent to the laptop carries the cropped size and
 * the crop, so the landmarks are normalized to the video area.
 *
 * Fractions are the part removed from each edge (0.10 = 10 % of that dimension).
 */
data class CropFractions(val left: Double, val top: Double, val right: Double, val bottom: Double) {

    val isNone: Boolean get() = left <= 0.0 && top <= 0.0 && right <= 0.0 && bottom <= 0.0

    /** Pixel rectangle (x0, y0, x1, y1) in a [width] x [height] frame; at least [minSide] px per side. */
    fun rect(width: Int, height: Int, minSide: Int = 32): IntArray {
        var x0 = Math.round(left * width).toInt()
        var x1 = width - Math.round(right * width).toInt()
        var y0 = Math.round(top * height).toInt()
        var y1 = height - Math.round(bottom * height).toInt()
        x0 = x0.coerceIn(0, width)
        x1 = x1.coerceIn(0, width)
        y0 = y0.coerceIn(0, height)
        y1 = y1.coerceIn(0, height)
        if (x1 - x0 < minSide || y1 - y0 < minSide) return intArrayOf(0, 0, width, height)
        return intArrayOf(x0, y0, x1, y1)
    }

    fun describe(): String = if (isNone) "none" else String.format(
        Locale.US, "L %.1f%% T %.1f%% R %.1f%% B %.1f%%", left * 100, top * 100, right * 100, bottom * 100,
    )

    fun toMap(mode: String): Map<String, Any?> = mapOf(
        "mode" to mode, "left" to round4(left), "top" to round4(top), "right" to round4(right), "bottom" to round4(bottom),
    )

    companion object {
        val NONE = CropFractions(0.0, 0.0, 0.0, 0.0)
        const val MAX_EDGE = 0.45

        private fun round4(v: Double) = Math.round(v * 10000.0) / 10000.0

        /** From percentages typed by the user; each edge 0..45 %, so at least 10 % of each dimension remains. */
        fun fromPercent(left: Double, top: Double, right: Double, bottom: Double): CropFractions {
            fun f(p: Double) = if (p.isNaN()) 0.0 else (p / 100.0).coerceIn(0.0, MAX_EDGE)
            return CropFractions(f(left), f(top), f(right), f(bottom))
        }
    }
}

/** What the user chose: "off", "manual" (the fractions below) or "auto" (trim uniform dark bars). */
data class CropSettings(val mode: String, val manual: CropFractions) {
    companion object {
        val OFF = CropSettings("off", CropFractions.NONE)
    }
}

/**
 * Finds uniform dark bars at the edges of a frame (letterbox / pillarbox around the video).
 *
 * Input is luma (0..255) on a small grid, row-major. A column (or row) belongs to a bar when at least
 * [darkShare] of its samples are at most [maxLuma]: a few bright samples (small interface text over a bar) are
 * tolerated. Bars are counted from each edge inwards until the first non-bar line. Returns null when the
 * remaining area would be less than [minContent] of the frame (an almost black frame: do not guess), and
 * [CropFractions.NONE] when there are no bars.
 */
object BarDetector {

    fun detect(
        luma: IntArray, width: Int, height: Int,
        maxLuma: Int = 20, darkShare: Double = 0.97, minContent: Double = 0.25,
    ): CropFractions? {
        require(luma.size >= width * height) { "luma: ${luma.size} < $width x $height" }
        if (width < 4 || height < 4) return CropFractions.NONE
        fun darkColumn(x: Int): Boolean {
            var dark = 0
            for (y in 0 until height) if (luma[y * width + x] <= maxLuma) dark++
            return dark >= darkShare * height
        }
        fun darkRow(y: Int): Boolean {
            var dark = 0
            val base = y * width
            for (x in 0 until width) if (luma[base + x] <= maxLuma) dark++
            return dark >= darkShare * width
        }
        var left = 0
        while (left < width && darkColumn(left)) left++
        if (left == width) return null                     // every column dark: no content to keep
        var right = 0
        while (right < width - left && darkColumn(width - 1 - right)) right++
        var top = 0
        while (top < height && darkRow(top)) top++
        var bottom = 0
        while (bottom < height - top && darkRow(height - 1 - bottom)) bottom++
        val contentW = (width - left - right).toDouble() / width
        val contentH = (height - top - bottom).toDouble() / height
        if (contentW * contentH < minContent) return null
        return CropFractions(
            left.toDouble() / width, top.toDouble() / height, right.toDouble() / width, bottom.toDouble() / height,
        )
    }

    /** ARGB pixels -> luma 0..255 (Rec. 601 weights, integer). */
    fun luma(argb: IntArray, out: IntArray = IntArray(argb.size)): IntArray {
        for (i in argb.indices) {
            val p = argb[i]
            out[i] = (299 * ((p shr 16) and 0xFF) + 587 * ((p shr 8) and 0xFF) + 114 * (p and 0xFF)) / 1000
        }
        return out
    }

    /** Keeps [prev] unless some edge moved by more than [tolerance]: avoids a crop that jitters by a pixel. */
    fun stable(prev: CropFractions?, next: CropFractions, tolerance: Double = 0.01): CropFractions {
        if (prev == null) return next
        val moved = Math.abs(prev.left - next.left) > tolerance || Math.abs(prev.top - next.top) > tolerance ||
            Math.abs(prev.right - next.right) > tolerance || Math.abs(prev.bottom - next.bottom) > tolerance
        return if (moved) next else prev
    }
}
