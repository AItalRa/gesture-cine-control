package io.github.aitalra.gesturecine

import java.util.ArrayDeque

/** Frames per second over a sliding time window (timestamps in nanoseconds, monotonic). */
class FpsMeter(private val windowNs: Long = 2_000_000_000L) {
    private val times = ArrayDeque<Long>()

    @Synchronized
    fun tick(nowNs: Long) {
        times.addLast(nowNs)
        while (times.size > 2 && nowNs - times.peekFirst()!! > windowNs) times.removeFirst()
    }

    /** null until there are two frames inside the window. */
    @Synchronized
    fun fps(nowNs: Long): Double? {
        while (times.size > 0 && nowNs - times.peekFirst()!! > windowNs) times.removeFirst()
        if (times.size < 2) return null
        val span = times.peekLast()!! - times.peekFirst()!!
        return if (span <= 0) null else (times.size - 1) * 1e9 / span
    }
}

/** Last N samples: median, 90th percentile, max (for inference time and network delay). */
class RollingStat(private val capacity: Int = 120) {
    private val values = ArrayDeque<Double>()

    @Synchronized
    fun add(v: Double) {
        if (v.isNaN() || v.isInfinite()) return
        values.addLast(v)
        while (values.size > capacity) values.removeFirst()
    }

    @Synchronized
    fun count(): Int = values.size

    @Synchronized
    fun quantile(q: Double): Double? {
        if (values.isEmpty()) return null
        val sorted = values.sorted()
        val idx = Math.round(q * (sorted.size - 1)).toInt().coerceIn(0, sorted.size - 1)
        return sorted[idx]
    }

    fun median(): Double? = quantile(0.5)
    fun p90(): Double? = quantile(0.9)
    fun max(): Double? = quantile(1.0)

    @Synchronized
    fun clear() = values.clear()
}

/**
 * Detects captured frames that are uniformly black.
 *
 * When an app on the screen sets `FLAG_SECURE` (DRM, banking apps, some video apps), Android replaces its
 * window with black in a MediaProjection capture. This app must not work around that; it only notices it and
 * tells the user. A frame counts as black when its mean luma is below [maxMean] and its spread below [maxStd]
 * (0..255). The state switches to black only after [minBlackNs] of consecutive black frames (a dark scene cut
 * should not trigger it) and back after one non-black frame.
 */
class BlackFrameDetector(
    private val maxMean: Double = 8.0,
    private val maxStd: Double = 4.0,
    private val minBlackNs: Long = 1_500_000_000L,
) {
    private var blackSinceNs: Long = -1L
    var isBlack: Boolean = false
        private set
    var lastMean: Double = 0.0
        private set
    var lastStd: Double = 0.0
        private set

    /** Feeds the statistics of one frame; returns the (possibly changed) state. */
    fun update(mean: Double, std: Double, nowNs: Long): Boolean {
        lastMean = mean
        lastStd = std
        val black = mean <= maxMean && std <= maxStd
        if (!black) {
            blackSinceNs = -1L
            isBlack = false
        } else {
            if (blackSinceNs < 0) blackSinceNs = nowNs
            if (nowNs - blackSinceNs >= minBlackNs) isBlack = true
        }
        return isBlack
    }

    fun reset() {
        blackSinceNs = -1L
        isBlack = false
    }

    companion object {
        /**
         * Mean and standard deviation of luma over a coarse grid of ARGB pixels (row-major, [width] x [height]).
         * About [samples] x [samples] pixels are read, so the cost does not depend on the frame size.
         */
        fun lumaStats(argb: IntArray, width: Int, height: Int, samples: Int = 32): Pair<Double, Double> {
            if (width <= 0 || height <= 0 || argb.isEmpty()) return 0.0 to 0.0
            val nx = minOf(samples, width)
            val ny = minOf(samples, height)
            var sum = 0.0
            var sumSq = 0.0
            var n = 0
            for (j in 0 until ny) {
                val y = ((j + 0.5) * height / ny).toInt().coerceIn(0, height - 1)
                for (i in 0 until nx) {
                    val x = ((i + 0.5) * width / nx).toInt().coerceIn(0, width - 1)
                    val p = argb[y * width + x]
                    val r = (p shr 16) and 0xFF
                    val g = (p shr 8) and 0xFF
                    val b = p and 0xFF
                    val luma = 0.299 * r + 0.587 * g + 0.114 * b
                    sum += luma
                    sumSq += luma * luma
                    n++
                }
            }
            val mean = sum / n
            val variance = maxOf(sumSq / n - mean * mean, 0.0)
            return mean to Math.sqrt(variance)
        }
    }
}
