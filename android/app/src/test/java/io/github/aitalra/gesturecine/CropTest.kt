package io.github.aitalra.gesturecine

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

class CropTest {

    /** A [w] x [h] luma frame: bright, textured content inside [x0, x1) x [y0, y1), black elsewhere. */
    private fun frame(w: Int, h: Int, x0: Int, y0: Int, x1: Int, y1: Int): IntArray =
        IntArray(w * h) { i ->
            val x = i % w
            val y = i / w
            if (x in x0 until x1 && y in y0 until y1) 60 + (x * 7 + y * 13) % 150 else 3
        }

    @Test
    fun pillarboxIsTrimmed() {
        // 16:9 video in the middle of a ~20:9 screen: bars of 20 of 200 columns on each side
        val c = BarDetector.detect(frame(200, 90, 20, 0, 180, 90), 200, 90)!!
        assertEquals(0.10, c.left, 1e-9)
        assertEquals(0.10, c.right, 1e-9)
        assertEquals(0.0, c.top, 1e-9)
        assertEquals(0.0, c.bottom, 1e-9)
    }

    @Test
    fun letterboxIsTrimmed() {
        val c = BarDetector.detect(frame(160, 120, 0, 15, 160, 105), 160, 120)!!
        assertEquals(15.0 / 120, c.top, 1e-9)
        assertEquals(15.0 / 120, c.bottom, 1e-9)
        assertEquals(0.0, c.left, 1e-9)
    }

    @Test
    fun smallTextOverABarIsTolerated() {
        val w = 200
        val h = 100
        val f = frame(w, h, 20, 0, 180, 100)
        f[50 * w + 5] = 255                                   // one bright sample (a digit of the interface) in the left bar
        val c = BarDetector.detect(f, w, h)!!
        assertEquals(0.10, c.left, 1e-9)
    }

    @Test
    fun noBarsMeansNoCrop() {
        val c = BarDetector.detect(frame(100, 50, 0, 0, 100, 50), 100, 50)!!
        assertTrue(c.isNone)
    }

    @Test
    fun almostBlackFrameIsNotCropped() {
        assertNull(BarDetector.detect(IntArray(100 * 50) { 2 }, 100, 50))       // FLAG_SECURE or lens cap
        assertNull(BarDetector.detect(frame(100, 50, 45, 20, 55, 30), 100, 50)) // 2 % left: do not guess
    }

    @Test
    fun lumaOfArgb() {
        val l = BarDetector.luma(intArrayOf(0xFF000000.toInt(), 0xFFFFFFFF.toInt(), 0xFF00FF00.toInt()))
        assertArrayEquals(intArrayOf(0, 255, 149), l)
    }

    @Test
    fun stableIgnoresOnePixelJitter() {
        val a = CropFractions(0.10, 0.0, 0.10, 0.0)
        assertSame(a, BarDetector.stable(a, CropFractions(0.105, 0.0, 0.10, 0.0)))
        val b = CropFractions(0.20, 0.0, 0.10, 0.0)
        assertSame(b, BarDetector.stable(a, b))
    }

    @Test
    fun rectFromFractions() {
        assertArrayEquals(intArrayOf(96, 0, 864, 432), CropFractions(0.1, 0.0, 0.1, 0.0).rect(960, 432))
        assertArrayEquals(intArrayOf(0, 0, 960, 432), CropFractions.NONE.rect(960, 432))
        // a crop that would leave less than 32 px falls back to the whole frame
        assertArrayEquals(intArrayOf(0, 0, 100, 100), CropFractions(0.45, 0.45, 0.45, 0.45).rect(100, 100))
    }

    @Test
    fun percentInputIsClamped() {
        val c = CropFractions.fromPercent(-5.0, 80.0, Double.NaN, 12.5)
        assertEquals(CropFractions(0.0, 0.45, 0.0, 0.125), c)
        assertEquals("L 0.0% T 45.0% R 0.0% B 12.5%", c.describe())
        assertEquals("none", CropFractions.NONE.describe())
        assertEquals(0.125, c.toMap("manual")["bottom"])
    }
}
